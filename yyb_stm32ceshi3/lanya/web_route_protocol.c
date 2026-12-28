#include "web_route_protocol.h"
#include "usart5.h"
#include "chassis_control.h"
#include "PWM.h"
#include "delay.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define WEB_ROUTE_MAX_COMMANDS       64U
#define WEB_ROUTE_MAX_DISTANCE_MM    10000
#define WEB_ROUTE_MAX_TURN_DEG       360
#define WEB_ROUTE_MAX_CAMERA_DEG     180
#define WEB_ROUTE_CAMERA_CENTER_DEG  75.0f
#define WEB_ROUTE_RX_IMU_QUEUE_SIZE  80U
#define WEB_ROUTE_LEG_SETTLE_MS      3000U

/* Change these signs after the first bench test if the installed axes differ. */
#define WEB_ROUTE_FORWARD_SIGN       1.0f
#define WEB_ROUTE_X_SIGN             1.0f
#define WEB_ROUTE_RIGHT_TURN_SIGN   -1.0f

typedef struct
{
    char type;       /* C=camera aim, X/Y=translation, F=forward alias, L/R=chassis turn */
    int value;       /* signed millimetres, relative turn degrees, or camera angle */
    uint8_t leg;     /* logical route leg; all commands in one leg run together */
} WebRouteCommand;

typedef enum
{
    RX_IMU_CFG,
    RX_IMU_LEG_BEGIN,
    RX_IMU_ROUTE_BEGIN,
    RX_IMU_CMD,
    RX_IMU_LEG_END,
    RX_IMU_ROUTE_END,
    RX_IMU_START,
    RX_IMU_STEP,
    RX_IMU_STOP
} WebRouteRxKind;

typedef struct
{
    uint32_t route;
    uint32_t sample_sequence;
    long yaw_tenths;
    long yaw_rate_tenths;
    uint16_t command_sequence;
    uint8_t leg;
    uint8_t kind;
    uint8_t valid;
} WebRouteRxImu;

static WebRouteCommand commands[WEB_ROUTE_MAX_COMMANDS];
static WebRouteCommand pending_chunk_commands[WEB_ROUTE_MAX_COMMANDS];
static uint16_t command_count;
static uint16_t command_index;
static uint32_t route_id;
static uint16_t expected_count;
static uint16_t pending_chunk_count;
static uint16_t pending_chunk_expected_count;
static uint16_t pending_chunk_index;
static uint16_t pending_chunk_first_sequence;
static uint16_t last_completed_chunk;
static uint16_t last_chunk_count;
static uint16_t last_chunk_first_sequence;
static uint8_t route_receiving;
static uint8_t chunked_upload;
static uint8_t chunk_active;
static uint8_t chunk_invalid;
static uint8_t chunk_duplicate;
static volatile uint8_t route_ready;
static volatile uint8_t route_running;
static volatile uint8_t stop_requested;
static volatile uint8_t odometry_pending;
static volatile uint8_t step_mode;
/* Full-route manual mode: all commands are loaded once, then a bare
 * completed-leg number releases the next logical leg. */
static uint8_t manual_step_route;
static uint8_t step_active_leg;
static uint8_t staged_route;
static uint8_t staged_leg;
static uint8_t staged_total_legs;
/* In staged mode this is the last leg that reached the physical stop point.
 * It is deliberately separate from step_active_leg: the latter is the leg
 * currently being executed, while this value gates loading the next leg. */
static uint8_t staged_completed_leg;
static uint8_t route_done_pending;
static float route_start_x_mm;
static float route_start_y_mm;
static float route_start_heading_deg;
/* Map heading is anchored to the IMU yaw observed when execution starts.
 * The IMU reports an absolute yaw, while the web route uses its own map
 * heading origin (0=east, 90=south). */
static float odometry_imu_reference_yaw;
static uint8_t odometry_imu_valid;
static float actual_x_mm;
static float actual_y_mm;
static float actual_heading_deg;
static float total_distance_mm;
static float total_turn_deg;

/* Filled in the UART5 interrupt and sent from the main loop. */
static volatile uint8_t reply_pending;
static char reply_line[64];
static char input_line[256];
static uint16_t input_length;
static uint8_t discard_input_line;
static volatile WebRouteRxImu rx_imu_queue[WEB_ROUTE_RX_IMU_QUEUE_SIZE];
static volatile uint8_t rx_imu_read_index;
static volatile uint8_t rx_imu_write_index;
static volatile uint16_t rx_imu_dropped;
static void queue_error(const char *kind, uint32_t id);
static uint8_t start_next_leg(void);

/* Each accepted action returns a readable OK frame to the computer. */
static void queue_ok(const char *kind, uint32_t id)
{
    (void)snprintf(reply_line, sizeof(reply_line), "OK,%s,%lu\r\n",
                   kind, (unsigned long)id);
    reply_pending = 1U;
}

static void queue_error(const char *kind, uint32_t id)
{
    (void)snprintf(reply_line, sizeof(reply_line), "ERR,%s,%lu\r\n",
                   kind, (unsigned long)id);
    reply_pending = 1U;
}

static void queue_step_reply(const char *kind, uint8_t leg)
{
    (void)snprintf(reply_line, sizeof(reply_line), "OK,%s,%lu,%u\r\n",
                   kind, (unsigned long)route_id, (unsigned int)leg);
    reply_pending = 1U;
}

static void queue_indexed_reply(const char *kind, uint32_t id, uint16_t index)
{
    (void)snprintf(reply_line, sizeof(reply_line), "OK,%s,%lu,%u\r\n",
                   kind, (unsigned long)id, (unsigned int)index);
    reply_pending = 1U;
}

static void queue_chunk_error(uint32_t id, uint16_t index)
{
    (void)snprintf(reply_line, sizeof(reply_line), "ERR,CHUNK,%lu,%u\r\n",
                   (unsigned long)id, (unsigned int)index);
    reply_pending = 1U;
}

static void clear_pending_chunk(void)
{
    pending_chunk_count = 0U;
    pending_chunk_expected_count = 0U;
    pending_chunk_index = 0U;
    pending_chunk_first_sequence = 0U;
    chunk_active = 0U;
    chunk_invalid = 0U;
    chunk_duplicate = 0U;
}

static void queue_command_error(const char *kind, uint8_t leg,
                                uint16_t sequence)
{
    (void)snprintf(reply_line, sizeof(reply_line),
                   "ERR,%s,%lu,%u,%u\r\n",
                   kind, (unsigned long)route_id,
                   (unsigned int)leg, (unsigned int)sequence);
    reply_pending = 1U;
}

/* Release the next staged leg from the compact numeric protocol.  The PC
 * sends the number of the leg that has just completed (for example, "1" to
 * release leg 2).  Repeated digits are harmless: once the leg is running we
 * repeat the RUN acknowledgement instead of starting it twice. */
static void release_staged_leg_by_number(int completed_leg)
{
    int next_leg;

    if (!staged_route || (completed_leg <= 0) ||
        (completed_leg >= (int)staged_total_legs)) {
        return;
    }
    next_leg = completed_leg + 1;
    if (route_running) {
        if (step_mode && (step_active_leg == (uint8_t)next_leg)) {
            queue_step_reply("RUN", step_active_leg);
        }
        return;
    }
    if (manual_step_route) {
        if (!route_ready || (staged_completed_leg != (uint8_t)completed_leg) ||
            (command_index >= command_count) ||
            (commands[command_index].leg != (uint8_t)next_leg)) {
            return;
        }
        if (start_next_leg()) {
            staged_leg = step_active_leg;
            queue_step_reply("RUN", step_active_leg);
        }
        return;
    }
    if (!route_ready || (staged_completed_leg != (uint8_t)completed_leg) ||
        (staged_leg != (uint8_t)next_leg)) {
        return;
    }
    if (start_next_leg()) {
        queue_step_reply("RUN", step_active_leg);
    }
}

static int parse_int(char *value)
{
    return (value != 0) ? atoi(value) : 0;
}

static float normalize_heading(float heading)
{
    while (heading >= 360.0f) {
        heading -= 360.0f;
    }
    while (heading < 0.0f) {
        heading += 360.0f;
    }
    return heading;
}

static float normalize_signed_angle(float angle)
{
    while (angle > 180.0f) {
        angle -= 360.0f;
    }
    while (angle < -180.0f) {
        angle += 360.0f;
    }
    return angle;
}

static long round_float(float value)
{
    return (long)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

static const char *rx_kind_name(uint8_t kind)
{
    static const char *const names[] = {
        "CFG", "LEG_BEGIN", "ROUTE_BEGIN", "CMD", "LEG_END",
        "ROUTE_END", "START", "STEP", "STOP"
    };

    return (kind <= (uint8_t)RX_IMU_STOP) ? names[kind] : "UNKNOWN";
}

static void queue_rx_imu(WebRouteRxKind kind, uint32_t id,
                         uint8_t leg, uint16_t sequence)
{
    WebRouteRxImu item;
    float yaw = 0.0f;
    float yaw_rate = 0.0f;
    uint8_t next_index;

    item.valid = Chassis_ReadYawSample(&yaw, &yaw_rate,
                                       &item.sample_sequence);
    item.route = id;
    item.yaw_tenths = round_float(yaw * 10.0f);
    item.yaw_rate_tenths = round_float(yaw_rate * 10.0f);
    item.command_sequence = sequence;
    item.leg = leg;
    item.kind = (uint8_t)kind;

    next_index = (uint8_t)((rx_imu_write_index + 1U) %
                           WEB_ROUTE_RX_IMU_QUEUE_SIZE);
    if (next_index == rx_imu_read_index) {
        rx_imu_dropped++;
        return;
    }
    rx_imu_queue[rx_imu_write_index] = item;
    rx_imu_write_index = next_index;
}

static void send_pending_rx_imu(void)
{
    char line[128];
    uint8_t sent = 0U;

    /* Diagnostics are deliberately rate-limited.  A route can contain many
     * CMD frames; never let their telemetry occupy UART5 for a whole loop. */
    while ((rx_imu_read_index != rx_imu_write_index) && (sent < 4U)) {
        WebRouteRxImu item;
        uint32_t interrupt_state = __get_PRIMASK();

        __disable_irq();
        item.route = rx_imu_queue[rx_imu_read_index].route;
        item.sample_sequence = rx_imu_queue[rx_imu_read_index].sample_sequence;
        item.yaw_tenths = rx_imu_queue[rx_imu_read_index].yaw_tenths;
        item.yaw_rate_tenths = rx_imu_queue[rx_imu_read_index].yaw_rate_tenths;
        item.command_sequence = rx_imu_queue[rx_imu_read_index].command_sequence;
        item.leg = rx_imu_queue[rx_imu_read_index].leg;
        item.kind = rx_imu_queue[rx_imu_read_index].kind;
        item.valid = rx_imu_queue[rx_imu_read_index].valid;
        rx_imu_read_index = (uint8_t)((rx_imu_read_index + 1U) %
                                      WEB_ROUTE_RX_IMU_QUEUE_SIZE);
        if (interrupt_state == 0U) {
            __enable_irq();
        }

        (void)snprintf(line, sizeof(line),
                       "TEL,RX_IMU,%lu,%s,%u,%u,%ld,%ld,%lu,%u\r\n",
                       (unsigned long)item.route, rx_kind_name(item.kind),
                       (unsigned int)item.leg,
                       (unsigned int)item.command_sequence,
                       item.yaw_tenths, item.yaw_rate_tenths,
                       (unsigned long)item.sample_sequence,
                       (unsigned int)item.valid);
        UART5_SendString(line);
        sent++;
    }
}

static void send_pose_telemetry(uint16_t sequence, char type, int requested,
                                float actual_distance, float actual_turn,
                                const char *source)
{
    char line[160];

    (void)snprintf(line, sizeof(line),
                   "TEL,POSE,%lu,%u,%c,%d,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%s\r\n",
                   (unsigned long)route_id, (unsigned int)sequence, type, requested,
                   round_float(actual_x_mm), round_float(actual_y_mm),
                   round_float(actual_heading_deg * 10.0f),
                   round_float(actual_distance), round_float(total_distance_mm),
                   round_float(actual_turn * 10.0f),
                   round_float(total_turn_deg * 10.0f), source);
    UART5_SendString(line);
}

static void send_execution_telemetry(uint16_t sequence,
                                     const WebRouteCommand *command,
                                     const char *state)
{
    char line[96];

    (void)snprintf(line, sizeof(line),
                   "TEL,EXEC,%lu,%u,%u,%s,%c,%d\r\n",
                   (unsigned long)route_id,
                   (unsigned int)command->leg,
                   (unsigned int)sequence,
                   state, command->type, command->value);
    UART5_SendString(line);
}

static void begin_odometry(void)
{
    float yaw_rate;

    actual_x_mm = route_start_x_mm;
    actual_y_mm = route_start_y_mm;
    actual_heading_deg = normalize_heading(route_start_heading_deg);
    odometry_imu_valid = Chassis_ReadYaw(&odometry_imu_reference_yaw,
                                         &yaw_rate);
    total_distance_mm = 0.0f;
    total_turn_deg = 0.0f;
    send_pose_telemetry(0U, 'S', 0, 0.0f, 0.0f, "MAP");
}

static void update_odometry(const WebRouteCommand *command, uint16_t sequence)
{
    ChassisMotionResult result;
    float body_x = 0.0f;
    float body_y = 0.0f;
    float distance = 0.0f;
    float map_turn = 0.0f;
    float projection_heading;
    float radians;
    const char *source = "IMU";

    if (command->type == 'C') {
        send_pose_telemetry(sequence, command->type, command->value,
                            0.0f, 0.0f, "SERVO");
        return;
    }

    Chassis_GetLastMotionResult(&result);
    if (result.imu_valid) {
        if (odometry_imu_valid) {
            float imu_delta = normalize_signed_angle(result.end_yaw_deg -
                                                     odometry_imu_reference_yaw);
            float imu_heading = normalize_heading(route_start_heading_deg +
                                                   imu_delta *
                                                   WEB_ROUTE_RIGHT_TURN_SIGN);
            /* Use the absolute IMU orientation to prevent small translation
             * yaw offsets from accumulating into a slanted map trajectory. */
            map_turn = normalize_signed_angle(imu_heading - actual_heading_deg);
        } else {
            map_turn = result.yaw_change_deg * WEB_ROUTE_RIGHT_TURN_SIGN;
        }
    }
    projection_heading = normalize_heading(actual_heading_deg + map_turn * 0.5f);
    radians = projection_heading * 3.14159265358979323846f / 180.0f;

    if (command->type == 'X') {
        body_x = result.body_x_mm * WEB_ROUTE_X_SIGN;
        distance = body_x;
        source = result.encoder_valid ? "ENC" : "EST";
    } else if ((command->type == 'Y') || (command->type == 'F')) {
        body_y = result.body_y_mm * WEB_ROUTE_FORWARD_SIGN;
        distance = body_y;
        source = result.encoder_valid ? "ENC" : "EST";
    } else {
        source = result.imu_valid ? "IMU" : "EST";
    }

    actual_x_mm += body_y * cosf(radians) - body_x * sinf(radians);
    actual_y_mm += body_y * sinf(radians) + body_x * cosf(radians);
    actual_heading_deg = normalize_heading(actual_heading_deg + map_turn);
    total_distance_mm += sqrtf(body_x * body_x + body_y * body_y);
    total_turn_deg += (map_turn < 0.0f) ? -map_turn : map_turn;
    send_pose_telemetry(sequence, command->type, command->value,
                        distance, map_turn, source);
}

static uint8_t abort_requested(void)
{
    /* UART5 parses STOP immediately in its receive interrupt, including while
     * WebRoute_Poll is synchronously executing a move or turn. */
    return stop_requested;
}

static uint8_t wait_after_leg_alignment(const WebRouteCommand *last_command,
                                        uint16_t sequence)
{
    WebRouteCommand wait_command = *last_command;
    uint32_t elapsed = 0U;

    /* The chassis has already completed the final translation/turn.  Keep it
     * stopped while the operator/IMU has time to confirm the corrected angle
     * before the next logical leg is released. */
    Chassis_Stop();
    wait_command.type = 'W';
    wait_command.value = (int)(WEB_ROUTE_LEG_SETTLE_MS / 1000U);
    send_execution_telemetry(sequence, &wait_command, "WAIT");
    while (elapsed < WEB_ROUTE_LEG_SETTLE_MS) {
        if (abort_requested()) {
            return 0U;
        }
        delay_ms1(20U);
        elapsed += 20U;
    }
    return 1U;
}

static uint8_t start_next_leg(void)
{
    if (!route_ready || route_running || (command_index >= command_count)) {
        return 0U;
    }

    step_mode = 1U;
    step_active_leg = (staged_route && !manual_step_route) ?
                      staged_leg : commands[command_index].leg;
    stop_requested = 0U;
    route_done_pending = 0U;
    /* The route origin is established once, before command 1.  In a full
     * STEP_CHUNKED upload later numeric releases must continue from the last
     * segment's pose instead of resetting odometry to the original start. */
    if (command_index == 0U) {
        odometry_pending = 1U;
    }
    route_running = 1U;
    return 1U;
}

static void send_pending_reply(void)
{
    char line[sizeof(reply_line)];
    uint32_t interrupt_state;
    uint8_t have_reply = 0U;

    /* Copy atomically because UART5 may receive another command meanwhile. */
    interrupt_state = __get_PRIMASK();
    __disable_irq();
    if (reply_pending) {
        memcpy(line, reply_line, sizeof(line));
        line[sizeof(line) - 1U] = '\0';
        reply_pending = 0U;
        have_reply = 1U;
    }
    if (interrupt_state == 0U) {
        __enable_irq();
    }

    if (have_reply) {
        UART5_SendString(line);
    }
}

void WebRoute_Init(void)
{
    command_count = 0U;
    command_index = 0U;
    route_id = 0U;
    expected_count = 0U;
    pending_chunk_count = 0U;
    pending_chunk_expected_count = 0U;
    pending_chunk_index = 0U;
    last_completed_chunk = 0U;
    last_chunk_count = 0U;
    last_chunk_first_sequence = 0U;
    route_receiving = 0U;
    chunked_upload = 0U;
    chunk_active = 0U;
    chunk_invalid = 0U;
    chunk_duplicate = 0U;
    route_ready = 0U;
    route_running = 0U;
    stop_requested = 0U;
    odometry_pending = 0U;
    step_mode = 0U;
    manual_step_route = 0U;
    step_active_leg = 0U;
    staged_route = 0U;
    staged_leg = 0U;
    staged_total_legs = 0U;
    staged_completed_leg = 0U;
    route_done_pending = 0U;
    reply_pending = 0U;
    input_length = 0U;
    discard_input_line = 0U;
    rx_imu_read_index = 0U;
    rx_imu_write_index = 0U;
    rx_imu_dropped = 0U;
}

/* Called once for every UART5 RX byte. Motor control never runs in the ISR. */
void WebRoute_OnByte(uint8_t byte)
{
    if ((byte == '\r') || (byte == '\n')) {
        if (discard_input_line) {
            discard_input_line = 0U;
            input_length = 0U;
        } else if (input_length > 0U) {
            input_line[input_length] = '\0';
            WebRoute_OnLine(input_line);
            input_length = 0U;
        }
        return;
    }

    if (discard_input_line) {
        return;
    }
    if (input_length < (sizeof(input_line) - 1U)) {
        input_line[input_length++] = (char)byte;
    } else {
        input_length = 0U;
        discard_input_line = 1U;
        queue_error("LINE_TOO_LONG", route_id);
    }
}

/* Parses one LOGI_UART_V1 line. This is called by the short UART5 ISR. */
void WebRoute_OnLine(char *line)
{
    char *head;
    char *kind;
    char *field;
    uint32_t id;
    int value;
    int sequence;
    int leg;
    int requested_leg;
    char *leg_field;
    char *number_end;
    long completed_leg_number;

    if ((line == 0) || (line[0] == '\0')) {
        return;
    }

    /* A bare decimal line is the operator release for the next staged leg.
     * It is intentionally accepted before LOGI parsing so the compact
     * protocol remains usable from a terminal or a simple serial script. */
    completed_leg_number = strtol(line, &number_end, 10);
    if ((number_end != line) && (*number_end == '\0')) {
        release_staged_leg_by_number((int)completed_leg_number);
        return;
    }

    head = strtok(line, ",");
    if ((head == 0) || (strcmp(head, "LOGI") != 0)) {
        return;
    }
    kind = strtok(0, ",");
    if (kind == 0) {
        return;
    }

    /* CFG is informational; the UART is already fixed at 115200 / 8-N-1. */
    if (strcmp(kind, "CFG") == 0) {
        return;
    }

    if (strcmp(kind, "LEG_BEGIN") == 0) {
        int total_legs;
        uint8_t duplicate_loaded_leg;

        id = (uint32_t)parse_int(strtok(0, ","));
        leg = parse_int(strtok(0, ","));
        total_legs = parse_int(strtok(0, ","));
        value = parse_int(strtok(0, ","));
        duplicate_loaded_leg = (uint8_t)(route_ready && staged_route &&
                                         (leg == (int)staged_leg) &&
                                         (command_index == 0U));
        if (route_running) {
            queue_error("BUSY", id);
            return;
        }
        if ((id == 0U) || (leg <= 0) || (total_legs <= 0) ||
            (leg > total_legs) || (total_legs > (int)WEB_ROUTE_MAX_COMMANDS) ||
            (value <= 0) || (value > (int)WEB_ROUTE_MAX_COMMANDS) ||
            ((leg == 1) && (id == route_id) &&
             (staged_completed_leg != 0U)) ||
            ((leg > 1) && ((id != route_id) ||
                           (leg != ((int)staged_completed_leg + 1)) ||
                           ((command_index < command_count) &&
                            !duplicate_loaded_leg)))) {
            route_receiving = 0U;
            route_ready = 0U;
            queue_error("LEG_ORDER", id);
            return;
        }

        route_id = id;
        expected_count = (uint16_t)value;
        route_start_x_mm = (float)parse_int(strtok(0, ","));
        route_start_y_mm = (float)parse_int(strtok(0, ","));
        route_start_heading_deg = (float)parse_int(strtok(0, ","));
        (void)strtok(0, ","); /* fixed camera marker */
        chunked_upload = 0U;
        manual_step_route = 0U;
        last_completed_chunk = 0U;
        last_chunk_count = 0U;
        last_chunk_first_sequence = 0U;
        clear_pending_chunk();
        command_count = 0U;
        command_index = 0U;
        route_receiving = 2U;
        route_ready = 0U;
        stop_requested = 0U;
        step_mode = 1U;
        if (leg == 1) {
            step_active_leg = 0U;
            staged_completed_leg = 0U;
            route_done_pending = 0U;
        }
        staged_route = 1U;
        staged_leg = (uint8_t)leg;
        staged_total_legs = (uint8_t)total_legs;
        return;
    }

    if (strcmp(kind, "ROUTE_BEGIN") == 0) {
        char *mode;

        id = (uint32_t)parse_int(strtok(0, ","));
        value = parse_int(strtok(0, ","));

        if (route_running) {
            queue_error("BUSY", id);
            return;
        }
        if ((id == 0U) || (value < 0) || (value > (int)WEB_ROUTE_MAX_COMMANDS)) {
            route_receiving = 0U;
            route_ready = 0U;
            queue_error("ROUTE_SIZE", id);
            return;
        }

        route_id = id;
        expected_count = (uint16_t)value;
        route_start_x_mm = (float)parse_int(strtok(0, ","));
        route_start_y_mm = (float)parse_int(strtok(0, ","));
        route_start_heading_deg = (float)parse_int(strtok(0, ","));
        (void)strtok(0, ","); /* fixed camera marker */
        (void)strtok(0, ","); /* task code */
        mode = strtok(0, ",");
        chunked_upload = (uint8_t)((mode != 0) &&
                                   ((strcmp(mode, "CHUNKED") == 0) ||
                                    (strcmp(mode, "STEP_CHUNKED") == 0)));
        manual_step_route = (uint8_t)((mode != 0) &&
                                      (strcmp(mode, "STEP_CHUNKED") == 0));
        last_completed_chunk = 0U;
        last_chunk_count = 0U;
        last_chunk_first_sequence = 0U;
        clear_pending_chunk();
        command_count = 0U;
        command_index = 0U;
        route_receiving = 1U;
        route_ready = 0U;
        stop_requested = 0U;
        step_mode = manual_step_route;
        step_active_leg = 0U;
        staged_route = manual_step_route;
        staged_leg = manual_step_route ? 1U : 0U;
        staged_total_legs = 0U;
        staged_completed_leg = 0U;
        route_done_pending = 0U;
        if (chunked_upload) {
            queue_ok("BEGIN", route_id);
        }
        return;
    }

    if (strcmp(kind, "CHUNK_BEGIN") == 0) {
        int chunk_index;
        int first_sequence;
        int chunk_count;

        id = (uint32_t)parse_int(strtok(0, ","));
        chunk_index = parse_int(strtok(0, ","));
        first_sequence = parse_int(strtok(0, ","));
        chunk_count = parse_int(strtok(0, ","));
        if ((chunk_index <= 0) || (chunk_index > 65535)) {
            queue_chunk_error(id, 0U);
            clear_pending_chunk();
            return;
        }
        if (!chunked_upload || (route_receiving != 1U) ||
            (id != route_id) || route_running) {
            queue_chunk_error(id, (uint16_t)chunk_index);
            clear_pending_chunk();
            return;
        }
        if (chunk_active) {
            uint16_t rejected_index = pending_chunk_index;
            clear_pending_chunk();
            queue_chunk_error(id, rejected_index);
            return;
        }

        chunk_duplicate = (uint8_t)((chunk_index == (int)last_completed_chunk) &&
                                    (chunk_index != 0) &&
                                    (first_sequence == (int)last_chunk_first_sequence) &&
                                    (chunk_count == (int)last_chunk_count));
        if (!chunk_duplicate &&
            ((chunk_index != ((int)last_completed_chunk + 1)) ||
             (first_sequence != ((int)command_count + 1)) ||
             (chunk_count <= 0) ||
             (chunk_count > (int)WEB_ROUTE_MAX_COMMANDS) ||
             (chunk_count > ((int)expected_count - (int)command_count)) ||
             ((command_count + (uint16_t)chunk_count) > WEB_ROUTE_MAX_COMMANDS))) {
            clear_pending_chunk();
            queue_chunk_error(id, (uint16_t)chunk_index);
            return;
        }

        pending_chunk_index = (uint16_t)chunk_index;
        pending_chunk_first_sequence = (uint16_t)first_sequence;
        pending_chunk_expected_count = (uint16_t)chunk_count;
        pending_chunk_count = 0U;
        chunk_invalid = 0U;
        chunk_duplicate = (uint8_t)(chunk_duplicate != 0U);
        chunk_active = 1U;
        return;
    }

    if (strcmp(kind, "CHUNK_END") == 0) {
        uint16_t index;
        uint16_t append_index;

        id = (uint32_t)parse_int(strtok(0, ","));
        sequence = parse_int(strtok(0, ","));
        if ((sequence <= 0) || (sequence > 65535)) {
            queue_chunk_error(id, 0U);
            clear_pending_chunk();
            return;
        }
        index = (uint16_t)sequence;
        if (!chunked_upload || (route_receiving != 1U) ||
            (id != route_id) || !chunk_active ||
            (index != pending_chunk_index)) {
            queue_chunk_error(id, index);
            clear_pending_chunk();
            return;
        }
        if (chunk_duplicate) {
            clear_pending_chunk();
            queue_indexed_reply("CHUNK", id, index);
            return;
        }
        if (chunk_invalid ||
            (pending_chunk_count != pending_chunk_expected_count) ||
            (command_count + pending_chunk_count > expected_count) ||
            (command_count + pending_chunk_count > WEB_ROUTE_MAX_COMMANDS)) {
            clear_pending_chunk();
            queue_chunk_error(id, index);
            return;
        }

        for (append_index = 0U; append_index < pending_chunk_count; append_index++) {
            commands[command_count + append_index] = pending_chunk_commands[append_index];
        }
        command_count = (uint16_t)(command_count + pending_chunk_count);
        last_completed_chunk = index;
        last_chunk_count = pending_chunk_expected_count;
        last_chunk_first_sequence = pending_chunk_first_sequence;
        clear_pending_chunk();
        queue_indexed_reply("CHUNK", id, index);
        return;
    }

    if (strcmp(kind, "CMD") == 0) {
        int previous_leg;

        id = (uint32_t)parse_int(strtok(0, ","));
        sequence = parse_int(strtok(0, ","));
        field = strtok(0, ",");
        value = parse_int(strtok(0, ","));
        leg_field = strtok(0, ",");
        leg = (leg_field != 0) ? parse_int(leg_field) : ((int)command_count + 1);
        if (!route_receiving || (id != route_id)) {
            return;
        }

        if (chunked_upload) {
            if (!chunk_active) {
                queue_chunk_error(id, (uint16_t)(last_completed_chunk + 1U));
                return;
            }
            if (chunk_duplicate) {
                return;
            }
            previous_leg = (pending_chunk_count > 0U)
                         ? (int)pending_chunk_commands[pending_chunk_count - 1U].leg
                         : ((command_count > 0U)
                            ? (int)commands[command_count - 1U].leg : 0);
            if ((sequence != ((int)pending_chunk_first_sequence +
                              (int)pending_chunk_count)) ||
                (field == 0) ||
                ((field[0] != 'C') && (field[0] != 'F') && (field[0] != 'X') &&
                 (field[0] != 'Y') && (field[0] != 'L') &&
                 (field[0] != 'R')) ||
                ((field[0] == 'C') && (abs(value) > WEB_ROUTE_MAX_CAMERA_DEG)) ||
                ((field[0] == 'F') && ((value <= 0) || (value > WEB_ROUTE_MAX_DISTANCE_MM))) ||
                (((field[0] == 'X') || (field[0] == 'Y')) &&
                 ((value == 0) || (abs(value) > WEB_ROUTE_MAX_DISTANCE_MM))) ||
                (((field[0] == 'L') || (field[0] == 'R')) &&
                 ((value <= 0) || (value > WEB_ROUTE_MAX_TURN_DEG))) ||
                (leg <= 0) || (leg > (int)WEB_ROUTE_MAX_COMMANDS) ||
                (leg < previous_leg) ||
                (pending_chunk_count >= pending_chunk_expected_count)) {
                chunk_invalid = 1U;
                return;
            }
            pending_chunk_commands[pending_chunk_count].type = field[0];
            pending_chunk_commands[pending_chunk_count].value = value;
            pending_chunk_commands[pending_chunk_count].leg = (uint8_t)leg;
            pending_chunk_count++;
            return;
        }

        if ((sequence != ((int)command_count + 1)) ||
            (field == 0) ||
            ((field[0] != 'C') && (field[0] != 'F') && (field[0] != 'X') &&
             (field[0] != 'Y') && (field[0] != 'L') &&
             (field[0] != 'R')) ||
            ((field[0] == 'C') && (abs(value) > WEB_ROUTE_MAX_CAMERA_DEG)) ||
            ((field[0] == 'F') && ((value <= 0) || (value > WEB_ROUTE_MAX_DISTANCE_MM))) ||
            (((field[0] == 'X') || (field[0] == 'Y')) &&
             ((value == 0) || (abs(value) > WEB_ROUTE_MAX_DISTANCE_MM))) ||
            (((field[0] == 'L') || (field[0] == 'R')) &&
             ((value <= 0) || (value > WEB_ROUTE_MAX_TURN_DEG))) ||
            ((route_receiving == 2U) && (leg != (int)staged_leg)) ||
            (leg <= 0) || (leg > (int)WEB_ROUTE_MAX_COMMANDS) ||
            ((command_count > 0U) && (leg < (int)commands[command_count - 1U].leg)) ||
            (command_count >= WEB_ROUTE_MAX_COMMANDS)) {
            route_receiving = 0U;
            route_ready = 0U;
            queue_error("BAD_CMD", route_id);
            return;
        }

        commands[command_count].type = field[0];
        commands[command_count].value = value;
        commands[command_count].leg = (uint8_t)leg;
        command_count++;
        return;
    }

    if (strcmp(kind, "ROUTE_END") == 0) {
        id = (uint32_t)parse_int(strtok(0, ","));
        queue_rx_imu(RX_IMU_ROUTE_END, id, 0U, 0U);
        if (((route_receiving == 1U) ||
             (route_ready && !staged_route)) && !chunk_active &&
            (id == route_id) && (command_count == expected_count)) {
            route_receiving = 0U;
            route_ready = 1U;
            if (manual_step_route) {
                uint16_t index;
                staged_total_legs = 0U;
                for (index = 0U; index < command_count; index++) {
                    if (commands[index].leg > staged_total_legs) {
                        staged_total_legs = commands[index].leg;
                    }
                }
                staged_leg = 1U;
                staged_completed_leg = 0U;
                step_mode = 1U;
            }
            queue_ok("ROUTE", route_id);
        } else if (id == route_id) {
            route_receiving = 0U;
            route_ready = 0U;
            clear_pending_chunk();
            queue_error("ROUTE_INCOMPLETE", route_id);
        }
        return;
    }

    if (strcmp(kind, "LEG_END") == 0) {
        id = (uint32_t)parse_int(strtok(0, ","));
        leg = parse_int(strtok(0, ","));
        queue_rx_imu(RX_IMU_LEG_END, id, (uint8_t)leg, 0U);
        if ((route_receiving == 2U) && (id == route_id) &&
            (leg == (int)staged_leg) &&
            (command_count == expected_count)) {
            route_receiving = 0U;
            route_ready = 1U;
            queue_step_reply("LEG", staged_leg);
        } else if (id == route_id) {
            route_receiving = 0U;
            route_ready = 0U;
            queue_error("LEG_INCOMPLETE", route_id);
        }
        return;
    }

    if (strcmp(kind, "START") == 0) {
        id = (uint32_t)parse_int(strtok(0, ","));
        queue_rx_imu(RX_IMU_START, id, 0U, 0U);
        if (route_ready && !staged_route && (id == route_id)) {
            command_index = 0U;
            stop_requested = 0U;
            odometry_pending = 1U;
            step_mode = 0U;
            step_active_leg = 0U;
            route_done_pending = 0U;
            route_running = 1U;
            queue_ok("START", route_id);
        } else {
            queue_error(staged_route ? "FULL_ROUTE_REQUIRED" : "NO_ROUTE", id);
        }
        return;
    }

    if (strcmp(kind, "STEP") == 0) {
        id = (uint32_t)parse_int(strtok(0, ","));
        requested_leg = parse_int(strtok(0, ","));
        queue_rx_imu(RX_IMU_STEP, id, (uint8_t)requested_leg, 0U);
        if (id != route_id) {
            queue_error("ROUTE_ID", id);
        } else if (staged_route && (requested_leg > 0) &&
                   (requested_leg <= (int)staged_completed_leg)) {
            /* Idempotent retry after a lost OK,STEP.  The completed segment
             * has already been cleared and must not be started again. */
            queue_step_reply("STEP", (uint8_t)requested_leg);
        } else if (!route_ready) {
            queue_error("NO_ROUTE", id);
        } else if (route_running) {
            if (step_mode && (requested_leg > 0) &&
                (requested_leg == (int)step_active_leg)) {
                /* A repeated request means the RUN reply was lost. */
                queue_step_reply("RUN", step_active_leg);
            } else {
                queue_error("BUSY", id);
            }
        } else if (command_index >= command_count) {
            if ((requested_leg > 0) &&
                (requested_leg <= (int)step_active_leg)) {
                queue_step_reply("STEP", (uint8_t)requested_leg);
            } else {
                queue_error("ROUTE_DONE", id);
            }
        } else if ((requested_leg > 0) &&
                   (requested_leg < (int)commands[command_index].leg)) {
            /* The segment ran but its STEP reply was lost. */
            queue_step_reply("STEP", (uint8_t)requested_leg);
        } else if ((requested_leg > 0) &&
                   (requested_leg != (int)commands[command_index].leg)) {
            queue_error("LEG_ORDER", id);
        } else {
            if (staged_route && (requested_leg > 0) &&
                (requested_leg != (int)staged_leg)) {
                queue_error("LEG_ORDER", id);
                return;
            }
            if (start_next_leg()) {
                /* Confirm that this leg was actually released before the PC
                 * changes its UI from waiting to running. */
                queue_step_reply("RUN", step_active_leg);
            } else {
                queue_error("STEP_START", id);
            }
        }
        return;
    }

    if (strcmp(kind, "STOP") == 0) {
        id = (uint32_t)parse_int(strtok(0, ","));
        queue_rx_imu(RX_IMU_STOP, id, staged_route ? staged_leg : 0U, 0U);
        if ((id == route_id) || (id == 0U)) {
            /* Cancelable chassis waits inspect this volatile flag every 10 ms. */
            stop_requested = 1U;
            route_running = 0U;
            step_mode = 0U;
            route_done_pending = 0U;
        } else {
            queue_error("ROUTE_ID", id);
        }
    }
}

static uint8_t execute_command(const WebRouteCommand *command)
{
    float turn_degrees;
    float camera_target;
    float camera_time;

    if (command->type == 'C') {
        /* C is a signed angle relative to the vehicle heading.  The servo's
         * calibrated centre is 75 degrees; wrap the command into one turn. */
        camera_target = WEB_ROUTE_CAMERA_CENTER_DEG + (float)command->value;
        while (camera_target < 0.0f) {
            camera_target += 360.0f;
        }
        while (camera_target >= 360.0f) {
            camera_target -= 360.0f;
        }
        camera_time = 300.0f + 4.0f * (float)abs(command->value);
        if (camera_time > 1200.0f) {
            camera_time = 1200.0f;
        }
        set_yuantai_Angle(camera_target, camera_time);
        /* PWM interpolation is updated every 20 ms from TIM2. Keep polling
         * the stop flag while allowing the configured servo travel to finish. */
        {
            uint32_t elapsed = 0U;
            while (elapsed < (uint32_t)camera_time + 50U) {
                if (abort_requested()) {
                    Chassis_Stop();
                    return 0U;
                }
                delay_ms1(20U);
                elapsed += 20U;
            }
        }
        return 1U;
    }

    if ((command->type == 'F') || (command->type == 'Y')) {
        return Chassis_MoveYCancelable(WEB_ROUTE_FORWARD_SIGN * (float)command->value,
                                       &CHASSIS_MOTION_DEFAULT,
                                       abort_requested);
    }

    if (command->type == 'X') {
        return Chassis_MoveXCancelable(WEB_ROUTE_X_SIGN * (float)command->value,
                                       &CHASSIS_MOTION_DEFAULT,
                                       abort_requested);
    }

    /* Position-mode translation and velocity-mode turning are different
     * driver operations.  Make the transition explicit so a pending stop or
     * position frame cannot consume the first turn command. */
    Chassis_Stop();
    delay_ms1(120U);
    turn_degrees = WEB_ROUTE_RIGHT_TURN_SIGN * (float)command->value;
    if (command->type == 'L') {
        turn_degrees = -turn_degrees;
    }
    return Chassis_TurnRelativeCancelable(turn_degrees,
                                          &CHASSIS_TURN_DEFAULT,
                                          abort_requested);
}

void WebRoute_Poll(void)
{
    WebRouteCommand command;
    uint8_t command_completed;
    uint8_t leg_completed;

    if (stop_requested) {
        Chassis_Stop();
        stop_requested = 0U;
        queue_ok("STOP", route_id);
    }
    /* A protocol acknowledgement is higher priority than optional IMU
     * receive diagnostics.  This prevents a large route upload from making
     * the PC time out while the MCU is still printing telemetry. */
    send_pending_reply();
    send_pending_rx_imu();

    /* The final step must report both frames in order.  STEP is sent by the
     * call above; DONE is queued for the following main-loop iteration so the
     * single reply buffer cannot overwrite the step-complete notification. */
    if (route_done_pending) {
        route_done_pending = 0U;
        queue_ok("DONE", route_id);
    }

    if (!route_running) {
        return;
    }
    if (odometry_pending) {
        begin_odometry();
        odometry_pending = 0U;
    }
    if (command_index >= command_count) {
        route_running = 0U;
        queue_ok("DONE", route_id);
        return;
    }

    command = commands[command_index];
    send_execution_telemetry((uint16_t)(command_index + 1U),
                             &command, "START");
    command_completed = execute_command(&command);
    update_odometry(&command, (uint16_t)(command_index + 1U));
    if (!command_completed) {
        route_running = 0U;
        Chassis_Stop();
        if (stop_requested) {
            stop_requested = 0U;
            queue_ok("STOP", route_id);
        } else if ((command.type == 'L') || (command.type == 'R')) {
            queue_command_error("TURN_IMU", command.leg,
                                (uint16_t)(command_index + 1U));
        } else {
            queue_command_error("MOTION", command.leg,
                                (uint16_t)(command_index + 1U));
        }
        return;
    }

    send_execution_telemetry((uint16_t)(command_index + 1U),
                             &command, "DONE");

    command_index++;
    leg_completed = (uint8_t)((command_index >= command_count) ||
                              (commands[command_index].leg != command.leg));
    if (leg_completed &&
        ((command_index < command_count) ||
         (staged_route && (step_active_leg < staged_total_legs)))) {
        if (!wait_after_leg_alignment(&command,
                                      (uint16_t)command_index)) {
            route_running = 0U;
            Chassis_Stop();
            if (stop_requested) {
                stop_requested = 0U;
                queue_ok("STOP", route_id);
            } else {
                queue_command_error("SETTLE", command.leg,
                                    (uint16_t)command_index);
            }
            return;
        }
    }
    if (step_mode && leg_completed) {
        /* A step contains the camera command and every motion command carrying
         * the same leg number.  Stop here until the computer releases the next
         * leg with its completed-leg number; never fall through automatically. */
        Chassis_Stop();
        route_running = 0U;
        if (staged_route) {
            /* Keep a full manual route resident for numeric release. Legacy
             * one-leg uploads still invalidate the loaded segment here. */
            staged_completed_leg = step_active_leg;
            if (!manual_step_route) {
                route_ready = 0U;
            }
        }
        queue_step_reply("STEP", step_active_leg);
        if ((command_index >= command_count) &&
            (!staged_route || (step_active_leg >= staged_total_legs))) {
            route_done_pending = 1U;
        }
    }
}

uint8_t WebRoute_StartFromButton(void)
{
    /* The physical start button owns only the first leg.  Later legs are
     * released explicitly by the completed-leg number from the computer. */
    if (!route_ready || route_running || (command_index != 0U) ||
        (staged_route && !manual_step_route && (staged_leg != 1U))) {
        return 0U;
    }

    if (!start_next_leg()) {
        return 0U;
    }
    queue_ok("START", route_id);
    return 1U;
}

uint8_t WebRoute_IsRunning(void)
{
    return route_running;
}
