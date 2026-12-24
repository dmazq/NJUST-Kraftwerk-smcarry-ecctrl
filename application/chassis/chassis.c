#include "chassis.h"
#include "robot_def.h"
#include "serial_cmd.h"
#include "step_motor.h"
#include <limits.h>

enum
{
    WHEEL_LF = 0,
    WHEEL_RF,
    WHEEL_LB,
    WHEEL_RB,
    WHEEL_COUNT = CHASSIS_WHEEL_COUNT,
};

#define CHASSIS_MOTOR_ACCELERATION 245U
#define CHASSIS_MAX_WHEEL_RPM 300.0f
#define CHASSIS_POWER_ON_DELAY_MS 1000U
#define CHASSIS_ENABLE_SETTLE_MS 100U
#define CHASSIS_CMD_TIMEOUT_MS 100U
#define CHASSIS_COMMAND_REFRESH_MS 100U
#define CHASSIS_STOP_BURST_INTERVAL_MS 5U
#define CHASSIS_STOP_BURST_COUNT 3U
#define CHASSIS_FEEDBACK_INTERVAL_MS 20U
#define CHASSIS_FEEDBACK_CONFIG_GAP_MS 5U

// Adjust only these flags if a wheel rotates opposite to the expected direction.
#define CHASSIS_LF_REVERSE false
#define CHASSIS_RF_REVERSE true
#define CHASSIS_LB_REVERSE false
#define CHASSIS_RB_REVERSE true

typedef enum
{
    CHASSIS_WAIT_POWER_ON,
    CHASSIS_ENABLE_MOTORS,
    CHASSIS_WAIT_ENABLE,
    CHASSIS_CONFIGURE_FEEDBACK,
    CHASSIS_RUNNING,
} ChassisState_e;

static ZDTMotorInstance *wheel_motor[WHEEL_COUNT];
static uint32_t tx_success, tx_errors, nonzero_tx;
static bool tx_fault;
static Chassis_Ctrl_Cmd_s chassis_cmd;
static ChassisState_e chassis_state;
static uint32_t state_time_ms;
static uint32_t last_cmd_time_ms;
static uint8_t enable_index;
static uint8_t feedback_config_index;
static uint32_t feedback_config_time_ms;
static int16_t last_wheel_ref[WHEEL_COUNT];
static uint32_t last_wheel_command_ms[WHEEL_COUNT];
static uint8_t stop_burst_remaining[WHEEL_COUNT];
static bool position_move_active;
static bool soft_brake_active;
static uint8_t speed_command_acceleration;

volatile int32_t chassis_wheel_position_units[CHASSIS_WHEEL_COUNT];
volatile float chassis_wheel_angle_deg[CHASSIS_WHEEL_COUNT];
volatile uint32_t chassis_wheel_feedback_count[CHASSIS_WHEEL_COUNT];
volatile int16_t chassis_wheel_target_rpm[CHASSIS_WHEEL_COUNT];
volatile float chassis_wheel_measured_rpm[CHASSIS_WHEEL_COUNT];

static int32_t speed_debug_last_position[WHEEL_COUNT];
static uint32_t speed_debug_last_count[WHEEL_COUNT];
static uint32_t speed_debug_last_time_ms[WHEEL_COUNT];

static void ChassisUpdateFeedbackDebug(uint32_t now)
{
    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        if (wheel_motor[i] == NULL)
            continue;

        int32_t position = wheel_motor[i]->measure.position_pulses;
        chassis_wheel_position_units[i] = position;
        chassis_wheel_angle_deg[i] =
            (float)position * 360.0f / (float)ZDT_EMM_POSITION_UNITS_PER_REV;
        uint32_t count = wheel_motor[i]->measure.position_rx_count;
        chassis_wheel_feedback_count[i] = count;

        if (count != speed_debug_last_count[i])
        {
            uint32_t dt_ms = now - speed_debug_last_time_ms[i];
            if (speed_debug_last_count[i] != 0U && dt_ms > 0U)
            {
                int32_t delta = (int32_t)((uint32_t)position -
                                          (uint32_t)speed_debug_last_position[i]);
                float rpm = (float)delta * 60000.0f /
                            ((float)ZDT_EMM_POSITION_UNITS_PER_REV * (float)dt_ms);
                chassis_wheel_measured_rpm[i] =
                    wheel_motor[i]->reverse ? -rpm : rpm;
            }
            speed_debug_last_position[i] = position;
            speed_debug_last_count[i] = count;
            speed_debug_last_time_ms[i] = now;
        }
    }
}

static int16_t FloatToRpm(float value)
{
    if (value > (float)INT16_MAX)
        return INT16_MAX;
    if (value < (float)INT16_MIN)
        return INT16_MIN;
    return (int16_t)value;
}

static void ChassisInverseKinematics(const Chassis_Ctrl_Cmd_s *cmd,
                                     int16_t wheel_ref[WHEEL_COUNT])
{
    // X-pattern mecanum: vx forward, vy right, wz clockwise.
    float raw[WHEEL_COUNT] = {
        cmd->vx + cmd->vy + cmd->wz,
        cmd->vx - cmd->vy - cmd->wz,
        cmd->vx - cmd->vy + cmd->wz,
        cmd->vx + cmd->vy - cmd->wz,
    };

    float max_abs = 0.0f;
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i)
    {
        float magnitude = raw[i] >= 0.0f ? raw[i] : -raw[i];
        if (magnitude > max_abs)
            max_abs = magnitude;
    }

    float scale = max_abs > CHASSIS_MAX_WHEEL_RPM ?
                  CHASSIS_MAX_WHEEL_RPM / max_abs : 1.0f;
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i)
        wheel_ref[i] = FloatToRpm(raw[i] * scale);
}

static void ChassisApplyWheelRefs(const int16_t wheel_ref[WHEEL_COUNT], uint32_t now)
{
    // Direct speed frames do not depend on a subsequent broadcast start.
    // Keep coordinated position moves separate from the velocity path.
    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        chassis_wheel_target_rpm[i] = wheel_ref[i];
        if (!soft_brake_active && wheel_ref[i] == 0 &&
            last_wheel_ref[i] != 0 &&
            stop_burst_remaining[i] == 0U)
            stop_burst_remaining[i] = CHASSIS_STOP_BURST_COUNT;
        else if (soft_brake_active || wheel_ref[i] != 0)
            stop_burst_remaining[i] = 0U;

        bool changed = wheel_ref[i] != last_wheel_ref[i];
        bool refresh_due = now - last_wheel_command_ms[i] >= CHASSIS_COMMAND_REFRESH_MS;
        bool stop_burst_due = wheel_ref[i] == 0 && stop_burst_remaining[i] > 0U &&
                              now - last_wheel_command_ms[i] >=
                                  CHASSIS_STOP_BURST_INTERVAL_MS;
        if (!changed && !refresh_due && !stop_burst_due)
            continue;

        bool sent;
        if (wheel_ref[i] == 0 && !soft_brake_active)
            sent = ZDTMotorStop(wheel_motor[i], false);
        else
            sent = ZDTMotorSetSpeed(wheel_motor[i], wheel_ref[i],
                                    speed_command_acceleration, false);
        if (sent)
        {
            ++tx_success;
            if (wheel_ref[i]) ++nonzero_tx;
            last_wheel_ref[i] = wheel_ref[i];
            last_wheel_command_ms[i] = now;
            if (wheel_ref[i] == 0 && stop_burst_remaining[i] > 0U)
                --stop_burst_remaining[i];
        }
        else
        {
            ++tx_errors;
            tx_fault = true;
            last_wheel_ref[i] = INT16_MIN;
        }
    }
}

void ChassisSetVelocity(float x, float y, float yaw)
{
    chassis_cmd = (Chassis_Ctrl_Cmd_s){
        .chassis_mode = (x || y || yaw) ? CHASSIS_MOVE : CHASSIS_STOP,
        .vx=x, .vy=y, .wz=yaw
    };
    last_cmd_time_ms = HAL_GetTick();
}

bool ChassisFault(void) { return tx_fault; }

void ChassisDiagnostics(void)
{
    HostPrintf("diag ready=%u fault=%u tx=%lu nonzero=%lu errors=%lu",
               (unsigned)(chassis_state==CHASSIS_RUNNING), (unsigned)tx_fault,
               (unsigned long)tx_success,(unsigned long)nonzero_tx,(unsigned long)tx_errors);
    for (unsigned i=0; i<WHEEL_COUNT; ++i)
        HostPrintf(" w%u=%d/%d/%lu",i+1,(int)chassis_wheel_target_rpm[i],
                   (int)chassis_wheel_measured_rpm[i],(unsigned long)chassis_wheel_feedback_count[i]);
    HostWrite("\r\n");
}

static void ChassisStopAll(uint32_t now)
{
    const int16_t stop_ref[WHEEL_COUNT] = {0};
    ChassisApplyWheelRefs(stop_ref, now);
}

bool ChassisStartRelativeWheelMove(
    const int32_t wheel_pulses[CHASSIS_WHEEL_COUNT],
    uint16_t max_rpm, uint8_t acceleration)
{
    if (tx_fault || wheel_pulses == NULL || chassis_state != CHASSIS_RUNNING || max_rpm == 0U)
        return false;

    uint32_t max_pulses = 0U;
    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        int64_t value = wheel_pulses[i];
        uint32_t magnitude = value < 0 ? (uint32_t)-value : (uint32_t)value;
        if (magnitude > max_pulses)
            max_pulses = magnitude;
    }
    if (max_pulses == 0U)
        return false;

    position_move_active = false;
    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        int64_t value = wheel_pulses[i];
        uint32_t magnitude = value < 0 ? (uint32_t)-value : (uint32_t)value;
        uint32_t scaled_rpm = magnitude == 0U ? 1U :
                              ((uint32_t)max_rpm * magnitude + max_pulses - 1U) /
                                  max_pulses;
        if (scaled_rpm == 0U)
            scaled_rpm = 1U;
        if (scaled_rpm > max_rpm)
            scaled_rpm = max_rpm;

        if (!ZDTMotorSetPosition(wheel_motor[i], wheel_pulses[i],
                                 (uint16_t)scaled_rpm, acceleration,
                                 false, true))
        {
            ChassisCancelPositionMove();
            return false;
        }
    }

    if (!ZDTMotorSyncStart(wheel_motor[0]))
    {
        ChassisCancelPositionMove();
        return false;
    }
    position_move_active = true;
    return true;
}

void ChassisSetSpeedAcceleration(uint8_t acceleration)
{
    speed_command_acceleration = acceleration == 0U ? 1U : acceleration;
    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
        last_wheel_ref[i] = INT16_MIN;
}

void ChassisSetSoftBrakeActive(bool active)
{
    if (soft_brake_active == active)
        return;

    soft_brake_active = active;
    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        last_wheel_ref[i] = INT16_MIN;
        stop_burst_remaining[i] = 0U;
    }
}

void ChassisCancelPositionMove(void)
{
    tx_fault = false;
    position_move_active = false;
    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
        last_wheel_ref[i] = INT16_MIN;
    ChassisStopAll(HAL_GetTick());
}

bool ChassisPositionMoveIsActive(void)
{
    return position_move_active;
}

void ChassisInit(void)
{
    const ZDTMotorInitConfig_s wheel_config[WHEEL_COUNT] = {
        {.can_handle = &hcan2, .address = 1, .reverse = CHASSIS_LF_REVERSE,
         .default_acceleration = CHASSIS_MOTOR_ACCELERATION, .tx_timeout_ms = 2},
        {.can_handle = &hcan2, .address = 2, .reverse = CHASSIS_RF_REVERSE,
         .default_acceleration = CHASSIS_MOTOR_ACCELERATION, .tx_timeout_ms = 2},
        {.can_handle = &hcan2, .address = 3, .reverse = CHASSIS_LB_REVERSE,
         .default_acceleration = CHASSIS_MOTOR_ACCELERATION, .tx_timeout_ms = 2},
        {.can_handle = &hcan2, .address = 4, .reverse = CHASSIS_RB_REVERSE,
         .default_acceleration = CHASSIS_MOTOR_ACCELERATION, .tx_timeout_ms = 2},
    };

    for (uint8_t i = 0; i < WHEEL_COUNT; ++i)
    {
        wheel_motor[i] = ZDTMotorInit(&wheel_config[i]);
        last_wheel_ref[i] = INT16_MIN;
        last_wheel_command_ms[i] = 0U;
        stop_burst_remaining[i] = 0U;
    }

    tx_fault = false;
    chassis_cmd.chassis_mode = CHASSIS_STOP;
    enable_index = 0U;
    feedback_config_index = 0U;
    state_time_ms = HAL_GetTick();
    last_cmd_time_ms = state_time_ms;
    feedback_config_time_ms = state_time_ms;
    position_move_active = false;
    soft_brake_active = false;
    speed_command_acceleration = CHASSIS_MOTOR_ACCELERATION;
    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        chassis_wheel_position_units[i] = 0;
        chassis_wheel_angle_deg[i] = 0.0f;
        chassis_wheel_feedback_count[i] = 0U;
        chassis_wheel_target_rpm[i] = 0;
        chassis_wheel_measured_rpm[i] = 0.0f;
        speed_debug_last_position[i] = 0;
        speed_debug_last_count[i] = 0U;
        speed_debug_last_time_ms[i] = state_time_ms;
    }
    chassis_state = CHASSIS_WAIT_POWER_ON;
}

void ChassisTask(void)
{
    uint32_t now = HAL_GetTick();
    ChassisUpdateFeedbackDebug(now);

    switch (chassis_state)
    {
    case CHASSIS_WAIT_POWER_ON:
        if (now - state_time_ms >= CHASSIS_POWER_ON_DELAY_MS)
            chassis_state = CHASSIS_ENABLE_MOTORS;
        break;

    case CHASSIS_ENABLE_MOTORS:
        if (wheel_motor[enable_index] != NULL &&
            ZDTMotorEnable(wheel_motor[enable_index], true, false))
        {
            ++enable_index;
            if (enable_index == WHEEL_COUNT)
            {
                state_time_ms = now;
                chassis_state = CHASSIS_WAIT_ENABLE;
            }
        }
        break;

    case CHASSIS_WAIT_ENABLE:
        if (now - state_time_ms >= CHASSIS_ENABLE_SETTLE_MS)
        {
            ChassisStopAll(now);
            feedback_config_index = 0U;
            feedback_config_time_ms = now;
            chassis_state = CHASSIS_CONFIGURE_FEEDBACK;
        }
        break;

    case CHASSIS_CONFIGURE_FEEDBACK:
        if (now - feedback_config_time_ms >= CHASSIS_FEEDBACK_CONFIG_GAP_MS &&
            ZDTMotorStartTimedReport(wheel_motor[feedback_config_index],
                                     ZDT_REPORT_REALTIME_POSITION,
                                     CHASSIS_FEEDBACK_INTERVAL_MS))
        {
            feedback_config_time_ms = now;
            if (++feedback_config_index >= WHEEL_COUNT)
                chassis_state = CHASSIS_RUNNING;
        }
        break;

    case CHASSIS_RUNNING:
        if (position_move_active)
            break;
        if (tx_fault || chassis_cmd.chassis_mode == CHASSIS_STOP ||
            now - last_cmd_time_ms > CHASSIS_CMD_TIMEOUT_MS)
        {
            ChassisStopAll(now);
        }
        else
        {
            int16_t wheel_ref[WHEEL_COUNT];
            ChassisInverseKinematics(&chassis_cmd, wheel_ref);
            ChassisApplyWheelRefs(wheel_ref, now);
            if (tx_fault)
                ChassisStopAll(now);
        }
        break;
    }
}
