#include "web_chassis_motion.h"
#include "yyb_move.h"
#include "imu.h"
#include "motion_clock.h"
#include <math.h>
/* Avoid resolving this include to can_ZDT/delay.h. */
#include "../SYSTEM/delay/delay.h"

#define CHASSIS_ABORT_POLL_MS 10U
#define CHASSIS_ENCODER_TIMEOUT_MS 20U
#define CHASSIS_ENCODER_SETTLE_MS 10U
#define CHASSIS_IMU_POLL_MS 2U
#define CHASSIS_IMU_STALE_MS 500U

const ChassisMotionConfig CHASSIS_MOTION_DEFAULT = {50U, 70U};
const ChassisTurnConfig CHASSIS_TURN_DEFAULT = {
    3.0f, 0.65f, 22, 5, 0.10f, 8.0f, 3U
};

typedef struct
{
    float wheel_pulses[4];
    uint8_t valid;
} ChassisWheelSnapshot;

static ChassisMotionResult last_motion_result;

static float normalize_angle(float angle)
{
    while (angle > 180.0f) {
        angle -= 360.0f;
    }
    while (angle < -180.0f) {
        angle += 360.0f;
    }
    return angle;
}

static float abs_float(float value)
{
    return (value < 0.0f) ? -value : value;
}

static void clear_motion_result(void)
{
    ChassisMotionResult empty = {0};
    last_motion_result = empty;
}

static ChassisWheelSnapshot read_wheel_snapshot(void)
{
    static const uint8_t motor_address[4] = {2U, 1U, 3U, 4U};
    static const float logical_sign[4] = {1.0f, -1.0f, 1.0f, -1.0f};
    ChassisWheelSnapshot snapshot = {{0.0f, 0.0f, 0.0f, 0.0f}, 0U};
    uint8_t i;

    for (i = 0U; i < 4U; i++) {
        int32_t position_tenths;
        if (!Emm_V5_Read_Current_Position(motor_address[i], &position_tenths,
                                          CHASSIS_ENCODER_TIMEOUT_MS)) {
            return snapshot;
        }
        snapshot.wheel_pulses[i] = logical_sign[i] * (float)position_tenths *
                                   CHASSIS_MOTOR_PULSES_PER_REV /
                                   CHASSIS_MOTOR_POSITION_UNITS_PER_REV;
    }
    snapshot.valid = 1U;
    return snapshot;
}

static void finish_translation_result(float requested_distance_mm, uint8_t direct,
                                      const ChassisWheelSnapshot *before,
                                      const ChassisWheelSnapshot *after,
                                      uint8_t start_imu_valid, float start_yaw,
                                      uint8_t completed)
{
    float end_yaw = start_yaw;
    float yaw_rate;

    clear_motion_result();
    last_motion_result.requested_distance_mm = requested_distance_mm;
    last_motion_result.completed = completed;
    if ((before != 0) && (after != 0) && before->valid && after->valid) {
        float w1 = after->wheel_pulses[0] - before->wheel_pulses[0];
        float w2 = after->wheel_pulses[1] - before->wheel_pulses[1];
        float w3 = after->wheel_pulses[2] - before->wheel_pulses[2];
        float w4 = after->wheel_pulses[3] - before->wheel_pulses[3];
        last_motion_result.body_x_mm = (w1 - w2 - w3 + w4) /
                                       (4.0f * CHASSIS_X_PULSES_PER_MM);
        last_motion_result.body_y_mm = (w1 + w2 + w3 + w4) /
                                       (4.0f * CHASSIS_Y_PULSES_PER_MM);
        last_motion_result.encoder_valid = 1U;
    } else if (direct == 0U) {
        last_motion_result.body_x_mm = requested_distance_mm;
    } else {
        last_motion_result.body_y_mm = requested_distance_mm;
    }

    last_motion_result.start_yaw_deg = start_yaw;
    if (start_imu_valid && Chassis_ReadYaw(&end_yaw, &yaw_rate)) {
        last_motion_result.end_yaw_deg = end_yaw;
        last_motion_result.yaw_change_deg = normalize_angle(end_yaw - start_yaw);
        last_motion_result.imu_valid = 1U;
    } else {
        last_motion_result.end_yaw_deg = start_yaw;
    }
}

static const ChassisMotionConfig *motion_or_default(const ChassisMotionConfig *config)
{
    return (config == 0) ? &CHASSIS_MOTION_DEFAULT : config;
}

static const ChassisTurnConfig *turn_or_default(const ChassisTurnConfig *config)
{
    return (config == 0) ? &CHASSIS_TURN_DEFAULT : config;
}

static void apply_motion_config(const ChassisMotionConfig *config)
{
    change_SNA1(config->acceleration, config->speed_rpm);
}

static uint32_t move_duration_ms(float distance_mm,
                                 const ChassisMotionConfig *config,
                                 uint8_t direct)
{
    float pulses;
    float acceleration = (config->acceleration == 0U) ? 256.0f : (float)config->acceleration;
    float speed = (float)config->speed_rpm;
    float ramp_pulses;
    float ramp_time_ms;
    float duration_ms;

    if (speed <= 0.0f) {
        return 0U;
    }

    pulses = fabsf(distance_mm) * ((direct == 0U) ?
             CHASSIS_X_PULSES_PER_MM : CHASSIS_Y_PULSES_PER_MM);
    ramp_pulses = 320.0f * speed * speed / (acceleration * 6.0f);
    ramp_time_ms = 2000.0f * speed / acceleration;
    if (ramp_pulses >= pulses) {
        duration_ms = ramp_time_ms * sqrtf(pulses / ramp_pulses);
    } else {
        duration_ms = 1000.0f * (pulses - ramp_pulses) /
                      (320.0f * speed / 6.0f) + ramp_time_ms;
    }

    if (fabsf(distance_mm) <= 2.0f) {
        duration_ms = 200.0f;
    }
    return (uint32_t)(duration_ms + 0.5f);
}

static uint8_t wait_cancelable(uint32_t duration_ms, ChassisAbortCheck abort_check)
{
    uint32_t elapsed_ms = 0U;

    while (elapsed_ms < duration_ms) {
        uint32_t slice_ms = duration_ms - elapsed_ms;
        if ((abort_check != 0) && abort_check()) {
            Chassis_Stop();
            return 0U;
        }
        if (slice_ms > CHASSIS_ABORT_POLL_MS) {
            slice_ms = CHASSIS_ABORT_POLL_MS;
        }
        delay_ms1(slice_ms);
        elapsed_ms += slice_ms;
    }
    if ((abort_check != 0) && abort_check()) {
        Chassis_Stop();
        return 0U;
    }
    return 1U;
}

void Chassis_MoveVelocity(int vx, int vy, int omega)
{
    car_move(vx, vy, omega);
}

void Chassis_Stop(void)
{
    car_move(0, 0, 0);
    /* Position-mode commands keep running until their pulse target is met. */
    Emm_V5_Stop_Now(1U, false);
    Emm_V5_Stop_Now(2U, false);
    Emm_V5_Stop_Now(3U, false);
    Emm_V5_Stop_Now(4U, false);
}

uint8_t Chassis_ReadYaw(float *yaw_deg, float *yaw_rate_dps)
{
    uint32_t sequence;
    return imu_get_yaw_sample(yaw_deg, 0, yaw_rate_dps, &sequence);
}

uint8_t Chassis_ReadYawSample(float *yaw_deg, float *yaw_rate_dps,
                              uint32_t *sample_sequence)
{
    return imu_get_yaw_sample(yaw_deg, 0, yaw_rate_dps, sample_sequence);
}

void Chassis_GetLastMotionResult(ChassisMotionResult *result)
{
    if (result != 0) {
        *result = last_motion_result;
    }
}

void Chassis_MoveX(float distance_mm, const ChassisMotionConfig *config)
{
    (void)Chassis_MoveXCancelable(distance_mm, config, 0);
}

uint8_t Chassis_MoveXCancelable(float distance_mm,
                                const ChassisMotionConfig *config,
                                ChassisAbortCheck abort_check)
{
    const ChassisMotionConfig *motion = motion_or_default(config);
    uint32_t duration_ms;
    float start_yaw = 0.0f;
    float yaw_rate;
    uint8_t start_imu_valid;
    uint8_t completed;

    if (distance_mm == 0.0f) {
        clear_motion_result();
        last_motion_result.completed = 1U;
        return 1U;
    }

    start_imu_valid = Chassis_ReadYaw(&start_yaw, &yaw_rate);
    apply_motion_config(motion);
    car_move_distance_x(distance_mm);
    duration_ms = move_duration_ms(distance_mm, motion, 0U);
    completed = wait_cancelable(duration_ms, abort_check);
    Chassis_Stop();
    finish_translation_result(distance_mm, 0U, 0, 0,
                              start_imu_valid, start_yaw, completed);
    return completed;
}

void Chassis_MoveY(float distance_mm, const ChassisMotionConfig *config)
{
    (void)Chassis_MoveYCancelable(distance_mm, config, 0);
}

uint8_t Chassis_MoveYCancelable(float distance_mm,
                                const ChassisMotionConfig *config,
                                ChassisAbortCheck abort_check)
{
    const ChassisMotionConfig *motion = motion_or_default(config);
    uint32_t duration_ms;
    float start_yaw = 0.0f;
    float yaw_rate;
    uint8_t start_imu_valid;
    uint8_t completed;

    if (distance_mm == 0.0f) {
        clear_motion_result();
        last_motion_result.completed = 1U;
        return 1U;
    }

    start_imu_valid = Chassis_ReadYaw(&start_yaw, &yaw_rate);
    apply_motion_config(motion);
    car_move_distance_y(distance_mm);
    duration_ms = move_duration_ms(distance_mm, motion, 1U);
    completed = wait_cancelable(duration_ms, abort_check);
    Chassis_Stop();
    finish_translation_result(distance_mm, 1U, 0, 0,
                              start_imu_valid, start_yaw, completed);
    return completed;
}

void Chassis_Left(float distance_mm)
{
    Chassis_MoveX(-distance_mm, 0);
}

void Chassis_Right(float distance_mm)
{
    Chassis_MoveX(distance_mm, 0);
}

void Chassis_Forward(float distance_mm)
{
    Chassis_MoveY(distance_mm, 0);
}

void Chassis_Backward(float distance_mm)
{
    Chassis_MoveY(-distance_mm, 0);
}

void Chassis_MoveYThenX(float y_distance_mm, float x_distance_mm,
                         const ChassisMotionConfig *config)
{
    Chassis_MoveY(y_distance_mm, config);
    delay_ms1(100);
    Chassis_MoveX(x_distance_mm, config);
}

uint8_t Chassis_TurnRelative(float delta_yaw_deg, const ChassisTurnConfig *config)
{
    return Chassis_TurnRelativeCancelable(delta_yaw_deg, config, 0);
}

uint8_t Chassis_TurnRelativeCancelable(float delta_yaw_deg,
                                       const ChassisTurnConfig *config,
                                       ChassisAbortCheck abort_check)
{
    const ChassisTurnConfig *turn = turn_or_default(config);
    float start_yaw = 0.0f;
    float current_yaw = 0.0f;
    float previous_yaw = 0.0f;
    float yaw_rate = 0.0f;
    float accumulated_turn = 0.0f;
    uint32_t sample_sequence = 0U;
    uint32_t previous_sequence = 0U;
    uint32_t elapsed_ms = 0U;
    uint32_t stale_ms = 0U;
    uint8_t stable_samples = 0U;
    uint8_t motors_stopped = 1U;

    clear_motion_result();
    last_motion_result.requested_turn_deg = delta_yaw_deg;
    if (delta_yaw_deg == 0.0f) {
        last_motion_result.completed = 1U;
        return 1U;
    }

    while (!imu_get_yaw_sample(&current_yaw, 0, &yaw_rate, &sample_sequence)) {
        if ((abort_check != 0) && abort_check()) {
            Chassis_Stop();
            return 0U;
        }
        if (elapsed_ms >= CHASSIS_IMU_STALE_MS) {
            Chassis_Stop();
            return 0U;
        }
        delay_ms1(CHASSIS_IMU_POLL_MS);
        elapsed_ms += CHASSIS_IMU_POLL_MS;
    }

    start_yaw = current_yaw;
    previous_yaw = current_yaw;
    previous_sequence = sample_sequence;
    last_motion_result.start_yaw_deg = start_yaw;
    last_motion_result.imu_valid = 1U;
    while (1) {
        float error;
        float absolute_error;
        float speed_limit;
        float turn_command;
        int turn_speed;
        uint8_t target_reached;

        if ((abort_check != 0) && abort_check()) {
            Chassis_Stop();
            last_motion_result.end_yaw_deg = current_yaw;
            last_motion_result.actual_turn_deg = accumulated_turn;
            last_motion_result.yaw_change_deg = accumulated_turn;
            return 0U;
        }

        delay_ms1(CHASSIS_IMU_POLL_MS);
        stale_ms += CHASSIS_IMU_POLL_MS;
        if (!imu_get_yaw_sample(&current_yaw, 0, &yaw_rate, &sample_sequence) ||
            (sample_sequence == previous_sequence)) {
            if (stale_ms >= CHASSIS_IMU_STALE_MS) {
                Chassis_Stop();
                last_motion_result.end_yaw_deg = current_yaw;
                last_motion_result.actual_turn_deg = accumulated_turn;
                last_motion_result.yaw_change_deg = accumulated_turn;
                return 0U;
            }
            continue;
        }
        stale_ms = 0U;
        previous_sequence = sample_sequence;
        accumulated_turn += normalize_angle(current_yaw - previous_yaw);
        previous_yaw = current_yaw;
        error = delta_yaw_deg - accumulated_turn;
        absolute_error = abs_float(error);
        /* Entering the tolerance window from the short side is not enough:
         * a nominal 90-degree command must not finish at 87~89 degrees.  The
         * measured turn must first reach or cross the requested target, then
         * settle inside the tolerance window. */
        target_reached = (delta_yaw_deg >= 0.0f) ?
                         (uint8_t)(accumulated_turn >= delta_yaw_deg) :
                         (uint8_t)(accumulated_turn <= delta_yaw_deg);

        if (target_reached && (absolute_error <= turn->tolerance_deg)) {
            if (!motors_stopped) {
                Chassis_Stop();
                motors_stopped = 1U;
            }
            if (abs_float(yaw_rate) <= turn->settle_rate_dps) {
                stable_samples++;
            } else {
                stable_samples = 0U;
            }
            /* Do not release the next route command on a wall-clock deadline.
             * The turn is complete only after the measured angle is inside
             * the tolerance and the chassis has remained below the settle
             * angular-rate threshold for the configured number of samples.
             * The separate IMU-stale guard above remains the only failure
             * escape when feedback is actually lost. */
            if (stable_samples >= turn->settle_samples) {
                last_motion_result.end_yaw_deg = current_yaw;
                last_motion_result.actual_turn_deg = accumulated_turn;
                last_motion_result.yaw_change_deg = accumulated_turn;
                last_motion_result.completed = 1U;
                return 1U;
            }
            continue;
        }

        stable_samples = 0U;
        /* Do not apply the anticipatory brake while still short of the target
         * but already inside the tolerance window; that would stop the motors
         * permanently before 90 degrees and leave no command to nudge across
         * the target. */
        if (target_reached && (error * yaw_rate > 0.0f) &&
            (absolute_error <= abs_float(yaw_rate) * turn->braking_time_s +
                               turn->tolerance_deg)) {
            if (!motors_stopped) {
                Chassis_Stop();
                motors_stopped = 1U;
            }
            continue;
        }

        speed_limit = (float)turn->max_turn_speed;
        if ((absolute_error < 20.0f) &&
            (speed_limit > (float)(turn->min_turn_speed + 6))) {
            speed_limit = (float)(turn->min_turn_speed + 6);
        }
        if ((absolute_error < 7.0f) &&
            (speed_limit > (float)(turn->min_turn_speed + 2))) {
            speed_limit = (float)(turn->min_turn_speed + 2);
        }
        turn_command = error * turn->kp;
        if (turn_command > speed_limit) {
            turn_command = speed_limit;
        } else if (turn_command < -speed_limit) {
            turn_command = -speed_limit;
        }
        turn_speed = (int)turn_command;
        if ((turn_speed >= 0) && (turn_speed < turn->min_turn_speed)) {
            turn_speed = turn->min_turn_speed;
        } else if ((turn_speed < 0) && (turn_speed > -turn->min_turn_speed)) {
            turn_speed = -turn->min_turn_speed;
        }

        Chassis_MoveVelocity(0, 0, turn_speed);
        motors_stopped = 0U;
    }
}

uint8_t Chassis_BackTurnForward(float back_distance_mm, float turn_delta_deg,
                                float forward_distance_mm,
                                const ChassisMotionConfig *motion_config,
                                const ChassisTurnConfig *turn_config)
{
    Chassis_MoveY(back_distance_mm, motion_config);
    delay_ms1(200);

    if (Chassis_TurnRelative(turn_delta_deg, turn_config) == 0U) {
        return 0U;
    }

    delay_ms1(200);
    Chassis_MoveY(forward_distance_mm, motion_config);
    return 1U;
}


/* Encoder-verified translation for the web segment runner. A missing encoder or
 * a target not reached by the deadline is an error, never an assumed success. */
static uint8_t move_axis_with_encoders(uint8_t axis_y, float distance_mm,
                                       const ChassisMotionConfig *config,
                                       ChassisAbortCheck abort_check,
                                       float tolerance_mm, uint8_t max_missed_reads)
{
    const ChassisMotionConfig *motion = motion_or_default(config);
    ChassisWheelSnapshot before, after, sample;
    uint32_t started, deadline;
    float measured = 0.0f;
    uint8_t success = 0U, missed_reads = 0U;
    if (distance_mm == 0.0f) return 0U;
    clear_motion_result();
    do {
        if (abort_check && abort_check()) { Chassis_Stop(); return 0U; }
        before = read_wheel_snapshot();
    } while (!before.valid && ++missed_reads < max_missed_reads);
    if (!before.valid) { Chassis_Stop(); return 0U; }
    if (abort_check && abort_check()) { Chassis_Stop(); return 0U; }
    apply_motion_config(motion);
    if (axis_y) car_move_distance_y(distance_mm);
    else car_move_distance_x(distance_mm);
    started = MotionClock_Millis();
    deadline = move_duration_ms(distance_mm, motion, axis_y) + 2500U;
    after = before;
    after.valid = 0U;
    missed_reads = 0U;
    while ((uint32_t)(MotionClock_Millis() - started) < deadline) {
        if (abort_check && abort_check()) break;
        sample = read_wheel_snapshot();
        if (!sample.valid) {
            if (++missed_reads >= max_missed_reads) break;
            delay_ms1(20U);
            continue;
        }
        after = sample;
        missed_reads = 0U;
        if (axis_y)
            measured = ((after.wheel_pulses[0]-before.wheel_pulses[0]) +
                        (after.wheel_pulses[1]-before.wheel_pulses[1]) +
                        (after.wheel_pulses[2]-before.wheel_pulses[2]) +
                        (after.wheel_pulses[3]-before.wheel_pulses[3])) /
                       (4.0f * CHASSIS_Y_PULSES_PER_MM);
        else
            measured = ((after.wheel_pulses[0]-before.wheel_pulses[0]) -
                        (after.wheel_pulses[1]-before.wheel_pulses[1]) -
                        (after.wheel_pulses[2]-before.wheel_pulses[2]) +
                        (after.wheel_pulses[3]-before.wheel_pulses[3])) /
                       (4.0f * CHASSIS_X_PULSES_PER_MM);
        if ((distance_mm > 0.0f && measured >= distance_mm - tolerance_mm) ||
            (distance_mm < 0.0f && measured <= distance_mm + tolerance_mm)) {
            success = 1U;
            break;
        }
        delay_ms1(20U);
    }
    Chassis_Stop();
    if (!after.valid || (max_missed_reads==1U && missed_reads!=0U)) {
        clear_motion_result();
        return 0U;
    }
    finish_translation_result(distance_mm, axis_y, &before, &after,
                              0U, 0.0f, success);
    return success;
}

uint8_t Chassis_MoveAxisEncoderCancelable(uint8_t axis_y, float distance_mm,
                                          const ChassisMotionConfig *config,
                                          ChassisAbortCheck abort_check)
{
    return move_axis_with_encoders(axis_y, distance_mm, config, abort_check, 3.0f, 1U);
}

uint8_t Chassis_MoveAlignmentAxis(uint8_t axis_y, float distance_mm,
                                  ChassisAbortCheck abort_check)
{
    return move_axis_with_encoders(axis_y, distance_mm, &CHASSIS_MOTION_DEFAULT,
                                   abort_check, CHASSIS_ALIGNMENT_TOLERANCE_MM, 3U);
}
