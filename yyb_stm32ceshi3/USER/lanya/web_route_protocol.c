//#include "web_route_protocol.h"
//#include "usart5.h"
//#include "chassis_control.h"
//#include <stdio.h>
//#include <stdlib.h>
//#include <string.h>

//#define WEB_ROUTE_MAX_COMMANDS       64U
//#define WEB_ROUTE_MAX_DISTANCE_MM    10000
//#define WEB_ROUTE_MAX_TURN_DEG       360

///* Change these signs after the first bench test if the installed axes differ. */
//#define WEB_ROUTE_FORWARD_SIGN       1.0f
//#define WEB_ROUTE_RIGHT_TURN_SIGN   -1.0f

//typedef struct
//{
//    char type;       /* F=forward, L=turn left, R=turn right */
//    int value;       /* millimetres for F, degrees for L/R */
//} WebRouteCommand;

//static WebRouteCommand commands[WEB_ROUTE_MAX_COMMANDS];
//static uint16_t command_count;
//static uint16_t command_index;
//static uint32_t route_id;
//static uint16_t expected_count;
//static uint8_t route_receiving;
//static volatile uint8_t route_ready;
//static volatile uint8_t route_running;
//static volatile uint8_t stop_requested;

///* Filled in the UART5 interrupt and sent from the main loop. */
//static volatile uint8_t reply_pending;
//static char reply_line[64];
//static char input_line[256];
//static uint16_t input_length;
//static uint8_t discard_input_line;

///* Each accepted action returns a readable OK frame to the computer. */
//static void queue_ok(const char *kind, uint32_t id)
//{
//    (void)snprintf(reply_line, sizeof(reply_line), "OK,%s,%lu\r\n",
//                   kind, (unsigned long)id);
//    reply_pending = 1U;
//}

//static void queue_error(const char *kind, uint32_t id)
//{
//    (void)snprintf(reply_line, sizeof(reply_line), "ERR,%s,%lu\r\n",
//                   kind, (unsigned long)id);
//    reply_pending = 1U;
//}

//static int parse_int(char *value)
//{
//    return (value != 0) ? atoi(value) : 0;
//}

//static uint8_t abort_requested(void)
//{
//    return stop_requested;
//}

//static void send_pending_reply(void)
//{
//    char line[sizeof(reply_line)];
//    uint32_t interrupt_state;
//    uint8_t have_reply = 0U;

//    /* Copy atomically because UART5 may receive another command meanwhile. */
//    interrupt_state = __get_PRIMASK();
//    __disable_irq();
//    if (reply_pending) {
//        memcpy(line, reply_line, sizeof(line));
//        line[sizeof(line) - 1U] = '\0';
//        reply_pending = 0U;
//        have_reply = 1U;
//    }
//    if (interrupt_state == 0U) {
//        __enable_irq();
//    }

//    if (have_reply) {
//        UART5_SendString(line);
//    }
//}

//void WebRoute_Init(void)
//{
//    command_count = 0U;
//    command_index = 0U;
//    route_id = 0U;
//    expected_count = 0U;
//    route_receiving = 0U;
//    route_ready = 0U;
//    route_running = 0U;
//    stop_requested = 0U;
//    reply_pending = 0U;
//    input_length = 0U;
//    discard_input_line = 0U;
//}

///* Called once for every UART5 RX byte. Motor control never runs in the ISR. */
//void WebRoute_OnByte(uint8_t byte)
//{
//    if ((byte == '\r') || (byte == '\n')) {
//        if (discard_input_line) {
//            discard_input_line = 0U;
//            input_length = 0U;
//        } else if (input_length > 0U) {
//            input_line[input_length] = '\0';
//            WebRoute_OnLine(input_line);
//            input_length = 0U;
//        }
//        return;
//    }

//    if (discard_input_line) {
//        return;
//    }
//    if (input_length < (sizeof(input_line) - 1U)) {
//        input_line[input_length++] = (char)byte;
//    } else {
//        input_length = 0U;
//        discard_input_line = 1U;
//        queue_error("LINE_TOO_LONG", route_id);
//    }
//}

///* Parses one LOGI_UART_V1 line. This is called by the short UART5 ISR. */
//void WebRoute_OnLine(char *line)
//{
//    char *head;
//    char *kind;
//    char *field;
//    uint32_t id;
//    int value;
//    int sequence;

//    if ((line == 0) || (line[0] == '\0')) {
//        return;
//    }
//    head = strtok(line, ",");
//    if ((head == 0) || (strcmp(head, "LOGI") != 0)) {
//        return;
//    }
//    kind = strtok(0, ",");
//    if (kind == 0) {
//        return;
//    }

//    /* CFG is informational; the UART is already fixed at 115200 / 8-N-1. */
//    if (strcmp(kind, "CFG") == 0) {
//        return;
//    }

//    if (strcmp(kind, "ROUTE_BEGIN") == 0) {
//        id = (uint32_t)parse_int(strtok(0, ","));
//        value = parse_int(strtok(0, ","));
//        if (route_running) {
//            queue_error("BUSY", id);
//            return;
//        }
//        if ((id == 0U) || (value < 0) || (value > (int)WEB_ROUTE_MAX_COMMANDS)) {
//            route_receiving = 0U;
//            route_ready = 0U;
//            queue_error("ROUTE_SIZE", id);
//            return;
//        }

//        route_id = id;
//        expected_count = (uint16_t)value;
//        (void)strtok(0, ","); /* start x */
//        (void)strtok(0, ","); /* start y */
//        (void)strtok(0, ","); /* map heading: metadata only */
//        (void)strtok(0, ","); /* camera angle */
//        command_count = 0U;
//        command_index = 0U;
//        route_receiving = 1U;
//        route_ready = 0U;
//        stop_requested = 0U;
//        return;
//    }

//    if (strcmp(kind, "CMD") == 0) {
//        id = (uint32_t)parse_int(strtok(0, ","));
//        sequence = parse_int(strtok(0, ","));
//        field = strtok(0, ",");
//        value = parse_int(strtok(0, ","));

//        if (!route_receiving || (id != route_id)) {
//            return;
//        }
//        if ((sequence != ((int)command_count + 1)) ||
//            (field == 0) ||
//            ((field[0] != 'F') && (field[0] != 'L') && (field[0] != 'R')) ||
//            (value <= 0) ||
//            ((field[0] == 'F') && (value > WEB_ROUTE_MAX_DISTANCE_MM)) ||
//            ((field[0] != 'F') && (value > WEB_ROUTE_MAX_TURN_DEG)) ||
//            (command_count >= WEB_ROUTE_MAX_COMMANDS)) {
//            route_receiving = 0U;
//            route_ready = 0U;
//            queue_error("BAD_CMD", route_id);
//            return;
//        }

//        commands[command_count].type = field[0];
//        commands[command_count].value = value;
//        command_count++;
//        return;
//    }

//    if (strcmp(kind, "ROUTE_END") == 0) {
//        id = (uint32_t)parse_int(strtok(0, ","));
//        if (route_receiving && (id == route_id) &&
//            (command_count == expected_count)) {
//            route_receiving = 0U;
//            route_ready = 1U;
//            queue_ok("ROUTE", route_id);
//        } else if (id == route_id) {
//            route_receiving = 0U;
//            route_ready = 0U;
//            queue_error("ROUTE_INCOMPLETE", route_id);
//        }
//        return;
//    }

//    if (strcmp(kind, "START") == 0) {
//        id = (uint32_t)parse_int(strtok(0, ","));
//        if (route_ready && (id == route_id)) {
//            command_index = 0U;
//            stop_requested = 0U;
//            route_running = 1U;
//            queue_ok("START", route_id);
//        } else {
//            queue_error("NO_ROUTE", id);
//        }
//        return;
//    }

//    if (strcmp(kind, "STOP") == 0) {
//        id = (uint32_t)parse_int(strtok(0, ","));
//        if ((id == route_id) || (id == 0U)) {
//            /* Cancelable chassis waits inspect this volatile flag every 10 ms. */
//            stop_requested = 1U;
//            route_running = 0U;
//        } else {
//            queue_error("ROUTE_ID", id);
//        }
//    }
//}

//static uint8_t execute_command(const WebRouteCommand *command)
//{
//    float turn_degrees;

//    if (command->type == 'F') {
//        return Chassis_MoveYCancelable(WEB_ROUTE_FORWARD_SIGN * (float)command->value,
//                                       &CHASSIS_MOTION_DEFAULT,
//                                       abort_requested);
//    }

//    turn_degrees = WEB_ROUTE_RIGHT_TURN_SIGN * (float)command->value;
//    if (command->type == 'L') {
//        turn_degrees = -turn_degrees;
//    }
//    return Chassis_TurnRelativeCancelable(turn_degrees,
//                                          &CHASSIS_TURN_DEFAULT,
//                                          abort_requested);
//}

//void WebRoute_Poll(void)
//{
//    WebRouteCommand command;
//    uint16_t active_sequence;

//    if (stop_requested) {
//        Chassis_Stop();
//        stop_requested = 0U;
//        queue_ok("STOP", route_id);
//    }
//    send_pending_reply();

//    if (!route_running) {
//        return;
//    }
//    if (command_index >= command_count) {
//        route_running = 0U;
//        queue_ok("DONE", route_id);
//        return;
//    }

//    command = commands[command_index];
//    active_sequence = (uint16_t)(command_index + 1U);
//    if (!execute_command(&command)) {
//        route_running = 0U;
//        Chassis_Stop();
//        if (stop_requested) {
//            stop_requested = 0U;
//            queue_ok("STOP", route_id);
//        } else {
//            (void)snprintf(reply_line, sizeof(reply_line),
//                           "ERR,TURN_TIMEOUT,%lu,%u\r\n",
//                           (unsigned long)route_id, active_sequence);
//            reply_pending = 1U;
//        }
//        return;
//    }

//    command_index++;
//}

//uint8_t WebRoute_StartFromButton(void)
//{
//    if (!route_ready || route_running) {
//        return 0U;
//    }

//    command_index = 0U;
//    stop_requested = 0U;
//    route_running = 1U;
//    queue_ok("START", route_id);
//    return 1U;
//}

//uint8_t WebRoute_IsRunning(void)
//{
//    return route_running;
//}
