#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdbool.h>
#include <stdint.h>

#define CHASSIS_WHEEL_COUNT 4U

/* Ozone-friendly feedback arrays: LF, RF, LB, RB. */
extern volatile int32_t chassis_wheel_position_units[CHASSIS_WHEEL_COUNT];
extern volatile float chassis_wheel_angle_deg[CHASSIS_WHEEL_COUNT];
extern volatile uint32_t chassis_wheel_feedback_count[CHASSIS_WHEEL_COUNT];
extern volatile int16_t chassis_wheel_target_rpm[CHASSIS_WHEEL_COUNT];
extern volatile float chassis_wheel_measured_rpm[CHASSIS_WHEEL_COUNT];

/**
 * @brief 底盘应用初始化,请在开启rtos之前调用(目前会被RobotInit()调用)
 * 
 */
void ChassisInit(void);
void ChassisSetVelocity(float x, float y, float yaw);
bool ChassisFault(void);
void ChassisDiagnostics(void);

/**
 * @brief 底盘应用任务,放入实时系统以一定频率运行
 * 
 */
void ChassisTask(void);

bool ChassisStartRelativeWheelMove(
    const int32_t wheel_pulses[CHASSIS_WHEEL_COUNT],
    uint16_t max_rpm, uint8_t acceleration);
void ChassisSetSpeedAcceleration(uint8_t acceleration);
void ChassisSetSoftBrakeActive(bool active);
void ChassisCancelPositionMove(void);
bool ChassisPositionMoveIsActive(void);

#endif // CHASSIS_H
