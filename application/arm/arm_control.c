#include "arm_control.h"
#include "dm_motor.h"
#include "step_motor.h"
#include "pwm_servo.h"
#include "message_center.h"
#include "robot_def.h"
#include <limits.h>

#define ARM_YAW_CAN_ID 0x08U
#define ARM_YAW_MASTER_ID 0x00U
#define ARM_YAW_P_MAX 12.5f
#define ARM_YAW_V_MAX 50.0f
#define ARM_YAW_T_MAX 10.0f
#define ARM_YAW_VELOCITY_LIMIT 1.5f
#define ARM_YAW_VELOCITY_KD 1.0f

#define ARM_Z_CAN_ID 5U
#define ARM_X_CAN_ID 6U
#define ARM_Z_SPEED_RPM 2500
#define ARM_X_SPEED_RPM 100
#define ARM_Z_ACCELERATION 250U
#define ARM_X_ACCELERATION 100U
#define ARM_Z_REVERSE true
#define ARM_X_REVERSE true

#define ARM_GRIPPER_OPEN_ANGLE_DEG 125.0f
#define ARM_GRIPPER_CLOSED_ANGLE_DEG 80.0f
#define ARM_GRIPPER_MIN_PULSE_US 500U
#define ARM_GRIPPER_MAX_PULSE_US 2500U

#define ARM_POWER_ON_DELAY_MS 1000U
#define ARM_ENABLE_DELAY_MS 100U
#define ARM_ENABLE_RETRY_INTERVAL_MS 10U
#define ARM_YAW_ENABLE_FRAME_COUNT 10U
#define ARM_STEP_ENABLE_FRAME_COUNT 3U
#define ARM_CMD_TIMEOUT_MS 100U

typedef enum
{
    ARM_WAIT_POWER_ON,
    ARM_ENABLE_YAW,
    ARM_ENABLE_Z,
    ARM_ENABLE_X,
    ARM_WAIT_ENABLE,
    ARM_RUNNING,
} ArmState_e;

static DMMotorInstance *yaw_motor;
static ZDTMotorInstance *z_motor;
static ZDTMotorInstance *x_motor;
static PWMServoInstance *gripper_servo;
static Subscriber_t *arm_cmd_sub;
static Arm_Ctrl_Cmd_s arm_cmd;
static ArmState_e arm_state;
static uint32_t state_time_ms;
static uint32_t last_cmd_time_ms;
static uint8_t yaw_enable_frame_count;
static uint8_t z_enable_frame_count;
static uint8_t x_enable_frame_count;
static int16_t last_z_ref;
static int16_t last_x_ref;
static uint8_t last_gripper_closed;

// 1:1 output axis. Commissioning limits, not mechanical end stops.
#define ARM_YAW_DEG_PER_RAD 57.2957795f
#define ARM_YAW_TEST_LIMIT_DEG 30.0f
#define ARM_YAW_POSITION_KP 4.8f
#define ARM_YAW_POSITION_MAX_RAD_S 0.60f
#define ARM_YAW_DEADBAND_DEG 0.12f
// Limited MIT position correction, including while holding (2 deg * 6 Nm/rad ~ 0.21 Nm).
#define ARM_YAW_HOLD_KP 6.0f
#define ARM_YAW_CORRECTION_LIMIT_DEG 2.0f
#define ARM_YAW_SETTLE_SPEED_RAD_S 0.05f
#define ARM_YAW_SETTLE_MS 200U
static uint32_t yaw_settle_started_ms;
static bool yaw_settling;
static const float yaw_zero_rad = -2.4416f; // DM output position (rad) at mechanical zero
static uint32_t yaw_move_started_ms;
static bool yaw_reached;
static bool jog_reference_valid, relative_yaw;
static float jog_reference_deg;
#define ARM_YAW_JOG_MAX_DEG 3.0f
#define ARM_YAW_TRAVEL_DEG 180.0f
#define ARM_YAW_JOG_RATE 0.14f
static bool yaw_wait_stick_neutral;
volatile float arm_yaw_angle_deg, arm_yaw_target_deg;
volatile unsigned arm_yaw_zero_valid, arm_yaw_angle_active;

static bool YawReady(void)
{
    return arm_state == ARM_RUNNING && DMMotorIsOnline(yaw_motor, 100U) &&
           yaw_motor->measure.state == 1U; // DM enabled, no drive fault
}

// UART commands are serialized with ArmControlTask by RobotTask.
// Command pulses and 0x36 feedback counts use different units.
#define ARM_FEEDBACK_MS 180U
#define ARM_POLL_MS 25U
#define ARM_JOG_TIMEOUT_MS 1200U
#define ARM_JOG_SETTLE_MS 100U
#define ARM_X_JOG_LIMIT 320
#define ARM_Z_JOG_LIMIT 800

typedef struct
{
    ZDTMotorInstance *motor;
    uint32_t received, updated_ms;
    int32_t position;
} ArmAxis;

static ArmAxis axes[2];
static ArmAxis *moving;
static uint32_t poll_ms, jog_ms, stable_ms;
static int32_t jog_start, jog_delta;
static unsigned poll_axis;
static bool settling, serial_closed, stop_pending;
static const char *jog_state = "idle";

static bool Fresh(const ArmAxis *a, uint32_t now)
{
    return a->received && now - a->updated_ms <= ARM_FEEDBACK_MS;
}

bool ArmJogBusy(void)
{
    return moving != NULL || (arm_yaw_angle_active && !yaw_reached);
}

static void StopJog(const char *reason)
{
    if (moving && !ZDTMotorStop(moving->motor, false))
    {
        stop_pending = true;
        jog_state = "stop_retry";
        return;
    }
    stop_pending = false;
    moving = NULL;
    jog_state = reason;
}

const char *ArmStopAll(void)
{
    ArmYawStop();
    StopJog("stopped");
    return moving ? "ERR: CAN stop retry\r\n" : "arm stop requested\r\n";
}

static void PollAxes(uint32_t now)
{
    for (unsigned i = 0; i < 2; i++)
    {
        ArmAxis *a = &axes[i];
        uint32_t count = a->motor->measure.position_rx_count;
        if (a->received != count)
        {
            a->position = a->motor->measure.position_pulses;
            a->received = count;
            a->updated_ms = now;
        }
    }
    if (now - poll_ms >= ARM_POLL_MS)
    {
        poll_ms = now;
        ZDTMotorRequestPosition(axes[poll_axis].motor);
        poll_axis ^= 1U;
    }

    if (!moving) return;
    if (!Fresh(moving, now) || !YawReady() || arm_cmd.remote_online ||
        now - jog_ms > ARM_JOG_TIMEOUT_MS || stop_pending)
    {
        StopJog("aborted");
        return;
    }
    int32_t delta = (int32_t)((uint32_t)moving->position - (uint32_t)jog_start);
    int64_t error = (int64_t)delta - jog_delta;
    if ((jog_delta > 0 && (delta < -80 || error > 160)) ||
        (jog_delta < 0 && (delta > 80 || error < -160)))
    {
        StopJog("travel_fault");
        return;
    }
    if (error < -75 || error > 75)
        settling = false;
    else if (!settling)
    {
        stable_ms = now;
        settling = true;
    }
    else if (now - stable_ms >= ARM_JOG_SETTLE_MS &&
             now - moving->updated_ms < ARM_POLL_MS * 2U)
    {
        moving = NULL;
        jog_state = "reached";
    }
}

static bool ManualReady(void)
{
    return YawReady() && !arm_cmd.remote_online && !moving &&
           (!arm_yaw_angle_active || yaw_reached);
}

const char *ArmJog(char axis, int pulses)
{
    if (axis != 'x' && axis != 'z') return "ERR: axis x or z\r\n";
    const bool x = axis == 'x';
    const int limit = x ? ARM_X_JOG_LIMIT : ARM_Z_JOG_LIMIT;
    if (pulses == 0 || pulses < -limit || pulses > limit)
        return "ERR: relative pulses x +/-320, z +/-800, nonzero\r\n";
    ArmAxis *a = &axes[x ? 0 : 1];
    uint32_t now = HAL_GetTick();
    if (!ManualReady() || !Fresh(a, now)) return "ERR: arm busy or feedback stale\r\n";
    int32_t requested = (int32_t)((int64_t)pulses * ZDT_EMM_POSITION_UNITS_PER_REV /
                                  ZDT_X42_COMMAND_PULSES_PER_REV);
    jog_delta = a->motor->reverse ? -requested : requested;
    jog_start = a->position;
    jog_ms = now;
    moving = a;
    settling = false;
    if (!ZDTMotorSetPosition(a->motor, pulses, x ? 30U : 90U,
                             a->motor->default_acceleration, false, false))
    {
        StopJog("send_failed");
        return "ERR: jog transmit failed\r\n";
    }
    jog_state = "moving";
    return "arm jog accepted\r\n";
}

const char *ArmGrip(bool closed)
{
    if (!ManualReady()) return "ERR: arm busy or feedback stale\r\n";
    if (!PWMServoSetAngle(gripper_servo, closed ? ARM_GRIPPER_CLOSED_ANGLE_DEG :
                                               ARM_GRIPPER_OPEN_ANGLE_DEG))
        return "ERR: gripper unavailable\r\n";
    serial_closed = closed;
    last_gripper_closed = closed;
    return closed ? "arm grip close commanded\r\n" : "arm grip open commanded\r\n";
}

void ArmGetStatus(ArmStatus *s)
{
    uint32_t now = HAL_GetTick();
    s->yaw_reached = arm_yaw_angle_active && yaw_reached;
    s->x = axes[0].position;
    s->z = axes[1].position;
    s->x_valid = Fresh(&axes[0], now);
    s->z_valid = Fresh(&axes[1], now);
    s->grip_closed = last_gripper_closed;
    s->moving = !moving ? '-' : moving == &axes[0] ? 'x' : 'z';
    s->result = jog_state;
}

void ArmYawStop(void)
{
    arm_yaw_angle_active = 0U;
    yaw_wait_stick_neutral = true;
}

const char *ArmYawZero(void)
{
    return "arm zero fixed at -2.4416 rad; use arm yaw 0 to move there\r\n";
}

const char *ArmYawTarget(float degrees)
{
    if (!(degrees >= -ARM_YAW_TEST_LIMIT_DEG && degrees <= ARM_YAW_TEST_LIMIT_DEG))
        return "ERR: yaw range -30..30 deg\r\n";
    if (!YawReady() || !arm_yaw_zero_valid) return "ERR: yaw feedback not ready\r\n";
    if (ArmJogBusy() || arm_yaw_angle_deg < -ARM_YAW_TEST_LIMIT_DEG - 2.0f ||
        arm_yaw_angle_deg > ARM_YAW_TEST_LIMIT_DEG + 2.0f)
        return "ERR: busy or outside yaw commissioning range\r\n";
    if (arm_cmd.yaw_velocity != 0.0f) return "ERR: center yaw stick first\r\n";
    float target = yaw_zero_rad + degrees / ARM_YAW_DEG_PER_RAD;
    if (target >= ARM_YAW_P_MAX || target <= -ARM_YAW_P_MAX)
        return "ERR: target outside encoder range\r\n";
    relative_yaw = false;
    arm_yaw_target_deg = degrees;
    arm_yaw_angle_active = 1U;
    yaw_move_started_ms = HAL_GetTick();
    yaw_settling = false;
    yaw_reached = false;
    return "arm yaw accepted\r\n";
}

// Relative jog is independent of the stored absolute reference. It never wraps.
const char *ArmYawJog(float delta)
{
    if (!ManualReady() || !jog_reference_valid || !arm_yaw_zero_valid)
        return "ERR: arm busy or yaw feedback stale\r\n";
    if (!(delta >= -ARM_YAW_JOG_MAX_DEG && delta <= ARM_YAW_JOG_MAX_DEG) || delta == 0.0f)
        return "ERR: dyaw nonzero +/-3 deg\r\n";
    float target = arm_yaw_angle_deg + delta;
    float offset = target - jog_reference_deg;
    float rad = yaw_zero_rad + target / ARM_YAW_DEG_PER_RAD;
    if (offset < -ARM_YAW_TRAVEL_DEG || offset > ARM_YAW_TRAVEL_DEG ||
        rad <= -ARM_YAW_P_MAX || rad >= ARM_YAW_P_MAX)
        return "ERR: yaw travel limit\r\n";
    relative_yaw = true;
    arm_yaw_target_deg = target;
    arm_yaw_angle_active = 1U;
    yaw_move_started_ms = HAL_GetTick();
    yaw_settling = false;
    yaw_reached = false;
    return "arm dyaw accepted\r\n";
}

static float LimitYawVelocity(float velocity)
{
    if (velocity > ARM_YAW_VELOCITY_LIMIT)
        return ARM_YAW_VELOCITY_LIMIT;
    if (velocity < -ARM_YAW_VELOCITY_LIMIT)
        return -ARM_YAW_VELOCITY_LIMIT;
    return velocity;
}

static void UpdateStepAxis(ZDTMotorInstance *motor, int8_t direction,
                           int16_t speed_rpm, int16_t *last_ref)
{
    int16_t target = direction > 0 ? speed_rpm : direction < 0 ? -speed_rpm : 0;
    if (target == *last_ref)
        return;

    bool sent = target == 0 ? ZDTMotorStop(motor, false) : ZDTMotorSetRef(motor, target);
    if (sent)
        *last_ref = target;
}

void ArmControlInit(void)
{
    const DMMotorInitConfig_s yaw_config = {
        .can_handle = &hcan2,
        .can_id = ARM_YAW_CAN_ID,
        .master_id = ARM_YAW_MASTER_ID,
        .position_max = ARM_YAW_P_MAX,
        .velocity_max = ARM_YAW_V_MAX,
        .torque_max = ARM_YAW_T_MAX,
        .tx_timeout_ms = 2U,
    };
    const ZDTMotorInitConfig_s z_config = {
        .can_handle = &hcan2,
        .address = ARM_Z_CAN_ID,
        .reverse = ARM_Z_REVERSE,
        .default_acceleration = ARM_Z_ACCELERATION,
        .tx_timeout_ms = 2U,
    };
    const ZDTMotorInitConfig_s x_config = {
        .can_handle = &hcan2,
        .address = ARM_X_CAN_ID,
        .reverse = ARM_X_REVERSE,
        .default_acceleration = ARM_X_ACCELERATION,
        .tx_timeout_ms = 2U,
    };
    const PWMServoInitConfig_s gripper_config = {
        .htim = &htim2,
        .channel = TIM_CHANNEL_1,
        .min_pulse_us = ARM_GRIPPER_MIN_PULSE_US,
        .max_pulse_us = ARM_GRIPPER_MAX_PULSE_US,
        .min_angle_deg = 0.0f,
        .max_angle_deg = 180.0f,
        .initial_angle_deg = ARM_GRIPPER_OPEN_ANGLE_DEG,
    };

    yaw_motor = DMMotorInit(&yaw_config);
    z_motor = ZDTMotorInit(&z_config);
    x_motor = ZDTMotorInit(&x_config);
    axes[0].motor = x_motor;
    axes[1].motor = z_motor;
    gripper_servo = PWMServoInit(&gripper_config);
    arm_cmd_sub = SubRegister("arm_cmd", sizeof(Arm_Ctrl_Cmd_s));

    arm_cmd.yaw_velocity = 0.0f;
    arm_cmd.z_direction = 0;
    arm_cmd.x_direction = 0;
    arm_cmd.gripper_closed = 0U;
    arm_cmd.remote_online = 0U;
    last_z_ref = INT16_MIN;
    last_x_ref = INT16_MIN;
    last_gripper_closed = 0U;
    yaw_enable_frame_count = 0U;
    z_enable_frame_count = 0U;
    x_enable_frame_count = 0U;
    state_time_ms = HAL_GetTick();
    last_cmd_time_ms = state_time_ms;
    arm_state = ARM_WAIT_POWER_ON;
}

void ArmControlTask(void)
{
    if (yaw_motor == NULL || z_motor == NULL || x_motor == NULL || gripper_servo == NULL)
        return;

    uint32_t now = HAL_GetTick();
    if (SubGetMessage(arm_cmd_sub, &arm_cmd))
        last_cmd_time_ms = now;

    switch (arm_state)
    {
    case ARM_WAIT_POWER_ON:
        if (now - state_time_ms >= ARM_POWER_ON_DELAY_MS)
            arm_state = ARM_ENABLE_YAW;
        break;

    case ARM_ENABLE_YAW:
        if (now - state_time_ms >= ARM_ENABLE_RETRY_INTERVAL_MS && DMMotorEnable(yaw_motor))
        {
            state_time_ms = now;
            if (++yaw_enable_frame_count >= ARM_YAW_ENABLE_FRAME_COUNT)
                arm_state = ARM_ENABLE_Z;
        }
        break;

    case ARM_ENABLE_Z:
        if (now - state_time_ms >= ARM_ENABLE_RETRY_INTERVAL_MS &&
            ZDTMotorEnable(z_motor, true, false))
        {
            state_time_ms = now;
            if (++z_enable_frame_count >= ARM_STEP_ENABLE_FRAME_COUNT)
                arm_state = ARM_ENABLE_X;
        }
        break;

    case ARM_ENABLE_X:
        if (now - state_time_ms >= ARM_ENABLE_RETRY_INTERVAL_MS &&
            ZDTMotorEnable(x_motor, true, false))
        {
            state_time_ms = now;
            if (++x_enable_frame_count >= ARM_STEP_ENABLE_FRAME_COUNT)
                arm_state = ARM_WAIT_ENABLE;
        }
        break;

    case ARM_WAIT_ENABLE:
        if (now - state_time_ms >= ARM_ENABLE_DELAY_MS)
        {
            ZDTMotorStop(z_motor, false);
            ZDTMotorStop(x_motor, false);
            last_z_ref = 0;
            last_x_ref = 0;
            arm_state = ARM_RUNNING;
        }
        break;

    case ARM_RUNNING:
    {
        bool command_valid = arm_cmd.remote_online &&
                             now - last_cmd_time_ms <= ARM_CMD_TIMEOUT_MS;
        float yaw_velocity = command_valid ? LimitYawVelocity(arm_cmd.yaw_velocity) : 0.0f;
        int8_t z_direction = command_valid ? arm_cmd.z_direction : 0;
        int8_t x_direction = command_valid ? arm_cmd.x_direction : 0;

        if (YawReady()) arm_yaw_zero_valid = 1U;
        else if (arm_yaw_zero_valid)
        {
            ArmYawStop();
            arm_yaw_zero_valid = 0U; // drive may have reset; never resume an old target
        }
        if (arm_yaw_zero_valid)
        {
            arm_yaw_angle_deg = (yaw_motor->measure.position - yaw_zero_rad) * ARM_YAW_DEG_PER_RAD;
            if (!jog_reference_valid)
            {
                jog_reference_deg = arm_yaw_angle_deg;
                jog_reference_valid = true;
            }
        }
        if (arm_yaw_angle_active)
        {
            float error = arm_yaw_target_deg - arm_yaw_angle_deg;
            yaw_velocity = error * (ARM_YAW_POSITION_KP / ARM_YAW_DEG_PER_RAD);
            float limit = relative_yaw ? ARM_YAW_JOG_RATE : ARM_YAW_POSITION_MAX_RAD_S;
            if (yaw_velocity > limit) yaw_velocity = limit;
            if (yaw_velocity < -limit) yaw_velocity = -limit;
            bool near = error >= -ARM_YAW_DEADBAND_DEG && error <= ARM_YAW_DEADBAND_DEG;
            if (near) yaw_velocity = 0.0f; // position correction remains active
            if (near && yaw_motor->measure.velocity >= -ARM_YAW_SETTLE_SPEED_RAD_S &&
                yaw_motor->measure.velocity <= ARM_YAW_SETTLE_SPEED_RAD_S)
            {
                if (!yaw_settling) yaw_settle_started_ms = now;
                yaw_settling = true;
                if (now - yaw_settle_started_ms >= ARM_YAW_SETTLE_MS) yaw_reached = true;
            }
            else
            {
                if (yaw_reached) yaw_move_started_ms = now;
                yaw_reached = false;
                yaw_settling = false;
            }
            float offset = arm_yaw_angle_deg - jog_reference_deg;
            if ((!relative_yaw && (arm_yaw_angle_deg < -ARM_YAW_TEST_LIMIT_DEG - 2.0f ||
                                   arm_yaw_angle_deg > ARM_YAW_TEST_LIMIT_DEG + 2.0f)) ||
                (relative_yaw && (offset < -ARM_YAW_TRAVEL_DEG || offset > ARM_YAW_TRAVEL_DEG ||
                                  error < -4.0f || error > 4.0f)) ||
                (!yaw_reached && now - yaw_move_started_ms > (relative_yaw ? 2500U : 10000U)) ||
                (command_valid && arm_cmd.yaw_velocity != 0.0f))
                ArmYawStop();
        }
        if (yaw_wait_stick_neutral)
        {
            yaw_velocity = 0.0f;
            if (arm_cmd.yaw_velocity == 0.0f) yaw_wait_stick_neutral = false;
        }
        if (arm_yaw_angle_active)
        {
            float correction = arm_yaw_target_deg - arm_yaw_angle_deg;
            if (correction > ARM_YAW_CORRECTION_LIMIT_DEG) correction = ARM_YAW_CORRECTION_LIMIT_DEG;
            if (correction < -ARM_YAW_CORRECTION_LIMIT_DEG) correction = -ARM_YAW_CORRECTION_LIMIT_DEG;
            float position_ref = yaw_zero_rad + (arm_yaw_angle_deg + correction) / ARM_YAW_DEG_PER_RAD;
            if (!DMMotorSetMIT(yaw_motor, position_ref, yaw_velocity, ARM_YAW_HOLD_KP,
                               ARM_YAW_VELOCITY_KD, 0.0f)) ArmYawStop();
        }
        else DMMotorSetVelocity(yaw_motor, yaw_velocity, ARM_YAW_VELOCITY_KD);
        PollAxes(now);
        UpdateStepAxis(z_motor, z_direction, ARM_Z_SPEED_RPM, &last_z_ref);
        UpdateStepAxis(x_motor, x_direction, ARM_X_SPEED_RPM, &last_x_ref);
        if (command_valid) serial_closed = arm_cmd.gripper_closed;
        if (serial_closed != last_gripper_closed)
        {
            PWMServoSetAngle(gripper_servo,
                             serial_closed ? ARM_GRIPPER_CLOSED_ANGLE_DEG
                                                   : ARM_GRIPPER_OPEN_ANGLE_DEG);
            last_gripper_closed = serial_closed;
        }
        break;
    }
    }
}
