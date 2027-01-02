#ifndef __WEB_CHASSIS_MOTION_H
#define __WEB_CHASSIS_MOTION_H

#include "stm32f4xx.h"

/* 底盘位置运动参数：速度单位为RPM，加速度范围通常为0~255。 */
typedef struct
{
    uint16_t speed_rpm;
    uint8_t acceleration;
} ChassisMotionConfig;

/* IMU相对转角参数：角度单位为度，转速使用底盘 car_move() 的 w 单位。 */
typedef struct
{
    float tolerance_deg;
    float kp;
    int max_turn_speed;
    int min_turn_speed;
    float braking_time_s;
    float settle_rate_dps;
    uint8_t settle_samples;
} ChassisTurnConfig;

typedef struct
{
    float requested_distance_mm;
    float body_x_mm;
    float body_y_mm;
    float requested_turn_deg;
    float actual_turn_deg;
    float start_yaw_deg;
    float end_yaw_deg;
    float yaw_change_deg;
    uint8_t encoder_valid;
    uint8_t imu_valid;
    uint8_t completed;
} ChassisMotionResult;

/* Return non-zero to abort the active movement immediately. */
typedef uint8_t (*ChassisAbortCheck)(void);

extern const ChassisMotionConfig CHASSIS_MOTION_DEFAULT;
extern const ChassisTurnConfig CHASSIS_TURN_DEFAULT;

/* 速度控制：vx为X方向，vy为Y方向，omega为原地旋转分量。 */
void Chassis_MoveVelocity(int vx, int vy, int omega);
void Chassis_Stop(void);
uint8_t Chassis_ReadYaw(float *yaw_deg, float *yaw_rate_dps);
uint8_t Chassis_ReadYawSample(float *yaw_deg, float *yaw_rate_dps,
                              uint32_t *sample_sequence);
void Chassis_GetLastMotionResult(ChassisMotionResult *result);

/* 定距控制：单位mm。正负号决定方向；传入0时不发送运动指令。 */
void Chassis_MoveX(float distance_mm, const ChassisMotionConfig *config);
uint8_t Chassis_MoveXCancelable(float distance_mm,
                                const ChassisMotionConfig *config,
                                ChassisAbortCheck abort_check);
void Chassis_MoveY(float distance_mm, const ChassisMotionConfig *config);
uint8_t Chassis_MoveYCancelable(float distance_mm,
                                const ChassisMotionConfig *config,
                                ChassisAbortCheck abort_check);
void Chassis_MoveYThenX(float y_distance_mm, float x_distance_mm,
                         const ChassisMotionConfig *config);

/* 简单定距方向控制，使用默认速度和加速度；单位：mm。 */
void Chassis_Left(float distance_mm);
void Chassis_Right(float distance_mm);
void Chassis_Forward(float distance_mm);
void Chassis_Backward(float distance_mm);

/*
 * 相对转向：positive/negative which side depends on IMU installation.
 * Return 1 when the target angle is reached and stable, 0 when the movement is
 * manually aborted or IMU feedback is lost.
 */
uint8_t Chassis_TurnRelative(float delta_yaw_deg, const ChassisTurnConfig *config);
uint8_t Chassis_TurnRelativeCancelable(float delta_yaw_deg,
                                       const ChassisTurnConfig *config,
                                       ChassisAbortCheck abort_check);
/* 组合动作：后退/前进方向由Y距离的正负号决定。 */
uint8_t Chassis_BackTurnForward(float back_distance_mm, float turn_delta_deg,
                                float forward_distance_mm,
                                const ChassisMotionConfig *motion_config,
                                const ChassisTurnConfig *turn_config);

#define CHASSIS_ALIGNMENT_TOLERANCE_MM 0.5f
uint8_t Chassis_MoveAlignmentAxis(uint8_t axis_y, float distance_mm,
                                  ChassisAbortCheck abort_check);

/* Uses four wheel encoders to verify travel before returning success. */
uint8_t Chassis_MoveAxisEncoderCancelable(uint8_t axis_y, float distance_mm,
                                          const ChassisMotionConfig *config,
                                          ChassisAbortCheck abort_check);

#endif
