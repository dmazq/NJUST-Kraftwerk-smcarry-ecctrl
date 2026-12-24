#include "motion.h"
#include "serial_cmd.h"
#include "chassis.h"
#include "step_motor.h"
#include "mpu6500.h"
#include <stddef.h>
#include <stdbool.h>
#include <math.h>

#define CTRL_WHEEL_RADIUS_CM 4.0f
#define CTRL_LATERAL_DISTANCE_SCALE 0.90f
#define CTRL_POSITION_TO_CM \
    (2.0f * 3.14159265358979323846f * CTRL_WHEEL_RADIUS_CM / \
     (float)ZDT_EMM_POSITION_UNITS_PER_REV)
#define CTRL_WHEEL_TOLERANCE_UNITS 2200
#define CTRL_MAX_COMPONENT_RPM 120.0f
#define CTRL_DISTANCE_KP_RPM_PER_CM 6.0f
#define CTRL_POSITION_TOLERANCE_CM 0.30f
#define CTRL_PROFILE_ACCEL_CM_S2 30.0f
#define CTRL_WHEEL_CM_PER_RPM_S \
    (2.0f * 3.14159265358979323846f * CTRL_WHEEL_RADIUS_CM / 60.0f)
#define CTRL_YAW_LONGITUDINAL_KP_RPM_PER_DEG 2.6066f
#define CTRL_YAW_LONGITUDINAL_KI_RPM_PER_DEG_S 0.0f
#define CTRL_YAW_LONGITUDINAL_KD_RPM_PER_RAD_S 0.05878f
#define CTRL_YAW_LONGITUDINAL_D_LPF_CUTOFF_HZ 4.5f
#define CTRL_YAW_LATERAL_KP_RPM_PER_DEG 2.5066f
#define CTRL_YAW_LATERAL_KI_RPM_PER_DEG_S 0.04f
#define CTRL_YAW_LATERAL_KD_RPM_PER_RAD_S 2.95478f
#define CTRL_YAW_LATERAL_D_LPF_CUTOFF_HZ 4.5f
#define CTRL_YAW_INTEGRAL_LIMIT_RPM 6.1f
#define CTRL_MAX_YAW_CORRECTION_RPM 50.0f
#define CTRL_YAW_TOLERANCE_DEG 0.80f
#define CTRL_DISTANCE_ACCELERATION 80U
#define CTRL_RAD_TO_DEG 57.295779513f
#define CTRL_YAW_DRIFT_FILTER_ALPHA 0.0025f
#define CTRL_YAW_DRIFT_MAX_STILL_GYRO_RAD_S 0.02f
#define CTRL_FEEDBACK_TIMEOUT_MS 250U
#define CTRL_SYNC_BRAKE_TIME_MS 40U
#define CTRL_SETTLE_TIME_MS 200U
#define CTRL_FORWARD_VELOCITY_KP_RPM_PER_CM_S 1.00f
#define CTRL_FORWARD_VELOCITY_MAX_RPM 150.0f
#define CTRL_FORWARD_COMP_MIN_PROFILE_SPEED_CM_S 8.0f
#define CTRL_FORWARD_VELOCITY_LEAK_TIME_S 0.75f
#define CTRL_FORWARD_VELOCITY_TRUST_LIMIT_CM_S 40.0f
#define CTRL_FORWARD_COMP_RELEASE_TIME_S 0.015f
#define CTRL_FORWARD_VELOCITY_KF_Q 0.02f
#define CTRL_FORWARD_BIAS_KF_Q 0.0005f
#define CTRL_FORWARD_ZUPT_KF_R 0.0004f
#define CTRL_FORWARD_ZUPT_ACCEL_MAX_MPS2 0.50f
enum
{
    CTRL_WHEEL_LF = 0,
    CTRL_WHEEL_RF,
    CTRL_WHEEL_LB,
    CTRL_WHEEL_RB,
};

volatile float motion_target_x_cm;
volatile float motion_target_y_cm;
volatile MotionState_e motion_state;
volatile float motion_measured_x_cm;
volatile float motion_measured_y_cm;
volatile float motion_error_x_cm;
volatile float motion_error_y_cm;
volatile float motion_target_yaw_deg;
volatile float motion_actual_yaw_deg;
volatile float motion_yaw_rate_raw_rad_s;
volatile float motion_yaw_rate_filtered_rad_s;
volatile float motion_yaw_correction_rpm;
volatile float motion_forward_linear_accel_mps2;
volatile float motion_forward_accel_bias_mps2;
volatile float motion_forward_velocity_cm_s;
volatile float motion_forward_velocity_correction_rpm;
volatile float motion_forward_velocity_correction_plot_rpm;

static int32_t start_position[CHASSIS_WHEEL_COUNT];
static int32_t target_delta_units[CHASSIS_WHEEL_COUNT];
static uint32_t last_feedback_count[CHASSIS_WHEEL_COUNT];
static uint32_t wheel_feedback_time_ms[CHASSIS_WHEEL_COUNT];
static uint32_t settle_start_time_ms;
static float max_component_rpm;
static attitude_t *imu_data;
static bool imu_stream_enabled;
static uint32_t imu_last_print_time_ms;
static bool distance_speed_control_active;
static bool turn_active, turn_settling;
static uint32_t turn_start_ms, turn_settle_ms, turn_progress_ms;
static float turn_best_error;
#define TURN_MAX_RPM 45.0f
#define TURN_KP_RPM_PER_DEG 1.5f
#define TURN_KD_RPM_PER_RAD_S 4.0f
static float move_start_yaw_deg;
static float move_yaw_error_deg;
static float move_yaw_integral_rpm;
static float move_yaw_rate_filtered_rad_s;
static uint32_t move_yaw_update_time_ms;
static uint32_t move_start_time_ms;
static float yaw_drift_rate_dps;
static float move_yaw_drift_rate_dps;
static float move_lateral_weight;
static float profile_path_length_cm;
static float profile_unit_x;
static float profile_unit_y;
static float profile_position_cm;
static float profile_velocity_cm_s;
static float profile_max_velocity_cm_s;
static bool profile_complete;
static bool profile_decelerating;
static const float *motion_accel_body;
static float forward_velocity_mps;
static float forward_accel_bias_mps2;
static float forward_velocity_kf_p00;
static float forward_velocity_kf_p01;
static float forward_velocity_kf_p10;
static float forward_velocity_kf_p11;
static uint32_t forward_velocity_update_time_ms;
static void PrintWheelDeltas(void);
static uint32_t heartbeat_ms, progress_ms;
static float best_remaining;
static bool FeedbackIsFresh(uint32_t now);
static bool TurnImuReady(void);

static int32_t RoundToInt32(float value)
{
    return (int32_t)(value >= 0.0f ? value + 0.5f : value - 0.5f);
}

static int32_t PositionDelta(int32_t current, int32_t start)
{
    return (int32_t)((uint32_t)current - (uint32_t)start);
}

static float AbsFloat(float value)
{
    return value >= 0.0f ? value : -value;
}

static float ClampFloat(float value, float limit)
{
    if (value > limit)
        return limit;
    if (value < -limit)
        return -limit;
    return value;
}

static void UpdateForwardVelocityEstimator(uint32_t now)
{
    if (motion_accel_body == NULL || imu_data == NULL)
        return;

    float dt = (float)(now - forward_velocity_update_time_ms) * 0.001f;
    forward_velocity_update_time_ms = now;
    if (dt <= 0.0f || dt > 0.05f)
        return;

    float accel = motion_accel_body[1];
    motion_forward_linear_accel_mps2 = accel;

    forward_velocity_mps += (accel - forward_accel_bias_mps2) * dt;
    float velocity_leak = dt / (CTRL_FORWARD_VELOCITY_LEAK_TIME_S + dt);
    forward_velocity_mps *= 1.0f - velocity_leak;
    forward_velocity_mps = ClampFloat(
        forward_velocity_mps,
        CTRL_FORWARD_VELOCITY_TRUST_LIMIT_CM_S * 0.01f);

    float p00 = forward_velocity_kf_p00;
    float p01 = forward_velocity_kf_p01;
    float p10 = forward_velocity_kf_p10;
    float p11 = forward_velocity_kf_p11;
    forward_velocity_kf_p00 = p00 - dt * (p01 + p10) +
                              dt * dt * p11 +
                              CTRL_FORWARD_VELOCITY_KF_Q * dt;
    forward_velocity_kf_p01 = p01 - dt * p11;
    forward_velocity_kf_p10 = p10 - dt * p11;
    forward_velocity_kf_p11 = p11 + CTRL_FORWARD_BIAS_KF_Q * dt;

    bool zero_velocity_update =
        !distance_speed_control_active &&
        (motion_state == MOTION_IDLE ||
         motion_state == MOTION_DONE) &&
        AbsFloat(accel) <= CTRL_FORWARD_ZUPT_ACCEL_MAX_MPS2;
    if (zero_velocity_update)
    {
        float innovation_covariance = forward_velocity_kf_p00 +
                                      CTRL_FORWARD_ZUPT_KF_R;
        float k0 = forward_velocity_kf_p00 / innovation_covariance;
        float k1 = forward_velocity_kf_p10 / innovation_covariance;
        float innovation = -forward_velocity_mps;
        forward_velocity_mps += k0 * innovation;
        forward_accel_bias_mps2 += k1 * innovation;
        forward_accel_bias_mps2 =
            ClampFloat(forward_accel_bias_mps2, 1.0f);

        p00 = forward_velocity_kf_p00;
        p01 = forward_velocity_kf_p01;
        p10 = forward_velocity_kf_p10;
        p11 = forward_velocity_kf_p11;
        forward_velocity_kf_p00 = (1.0f - k0) * p00;
        forward_velocity_kf_p01 = (1.0f - k0) * p01;
        forward_velocity_kf_p10 = p10 - k1 * p00;
        forward_velocity_kf_p11 = p11 - k1 * p01;
    }

    motion_forward_accel_bias_mps2 = forward_accel_bias_mps2;
    motion_forward_velocity_cm_s = forward_velocity_mps * 100.0f;
    if (!distance_speed_control_active)
    {
        motion_forward_velocity_correction_rpm = 0.0f;
        motion_forward_velocity_correction_plot_rpm = 0.0f;
    }
}

static void PublishChassisCommand(float vx, float vy, float wz)
{
    ChassisSetVelocity(vx,vy,wz);
}

static bool FeedbackIsReady(void)
{
    for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        if (chassis_wheel_feedback_count[i] == 0U)
            return false;
    }
    return true;
}

static void StartMove(uint32_t now)
{
    if (!FeedbackIsReady())
    {
        motion_state = MOTION_FEEDBACK_LOST;
        PublishChassisCommand(0.0f, 0.0f, 0.0f);
        return;
    }
    if (imu_data == NULL)
    {
        motion_state = MOTION_FEEDBACK_LOST;
        HostWrite("ERR: IMU not initialized\r\n");
        return;
    }

    for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        start_position[i] = chassis_wheel_position_units[i];
        last_feedback_count[i] = chassis_wheel_feedback_count[i];
        wheel_feedback_time_ms[i] = now;
    }
    motion_measured_x_cm = 0.0f;
    motion_measured_y_cm = 0.0f;
    motion_error_x_cm = motion_target_x_cm;
    motion_error_y_cm = motion_target_y_cm;
    move_start_yaw_deg = imu_data->YawTotalAngle;
    motion_target_yaw_deg = move_start_yaw_deg;
    motion_actual_yaw_deg = move_start_yaw_deg;
    move_yaw_error_deg = 0.0f;
    move_yaw_integral_rpm = 0.0f;
    move_yaw_update_time_ms = now;
    move_start_time_ms = now;
    move_yaw_drift_rate_dps = yaw_drift_rate_dps;
    move_yaw_rate_filtered_rad_s =
        imu_data->Gyro[2] - move_yaw_drift_rate_dps / CTRL_RAD_TO_DEG;
    motion_yaw_rate_raw_rad_s = move_yaw_rate_filtered_rad_s;
    motion_yaw_rate_filtered_rad_s = move_yaw_rate_filtered_rad_s;
    motion_yaw_correction_rpm = 0.0f;
    forward_velocity_mps = 0.0f;
    forward_velocity_kf_p00 = 0.0025f;
    forward_velocity_kf_p01 = 0.0f;
    forward_velocity_kf_p10 = 0.0f;
    motion_forward_velocity_cm_s = 0.0f;
    motion_forward_velocity_correction_rpm = 0.0f;
    motion_forward_velocity_correction_plot_rpm = 0.0f;

    if (ChassisPositionMoveIsActive())
        ChassisCancelPositionMove();
    float x = motion_target_x_cm;
    float y = motion_target_y_cm;
    profile_path_length_cm = sqrtf(x * x + y * y);
    if (profile_path_length_cm <= CTRL_POSITION_TOLERANCE_CM)
    {
        motion_state = MOTION_DONE;
        return;
    }
    profile_unit_x = x / profile_path_length_cm;
    profile_unit_y = y / profile_path_length_cm;
    move_lateral_weight = AbsFloat(profile_unit_y);
    profile_position_cm = 0.0f;
    profile_velocity_cm_s = 0.0f;
    float wheel_factor = AbsFloat(profile_unit_x + profile_unit_y);
    if (AbsFloat(profile_unit_x - profile_unit_y) > wheel_factor)
        wheel_factor = AbsFloat(profile_unit_x - profile_unit_y);
    if (wheel_factor < 1.0f)
        wheel_factor = 1.0f;
    profile_max_velocity_cm_s = max_component_rpm *
                                CTRL_WHEEL_CM_PER_RPM_S / wheel_factor;
    profile_complete = false;
    profile_decelerating = false;
    ChassisSetSpeedAcceleration(CTRL_DISTANCE_ACCELERATION);
    distance_speed_control_active = true;
    motion_state = MOTION_RUNNING;
}

static void StartWheelTurns(uint32_t now, float turns)
{
    if (!FeedbackIsReady())
    {
        motion_state = MOTION_FEEDBACK_LOST;
        HostWrite("ERR: wheel feedback not ready\r\n");
        return;
    }
    distance_speed_control_active = false;
    ChassisSetSpeedAcceleration(245U);
    PublishChassisCommand(0.0f, 0.0f, 0.0f);
    if (ChassisPositionMoveIsActive())
        ChassisCancelPositionMove();

    int32_t pulses = RoundToInt32(turns *
                                  (float)ZDT_X42_COMMAND_PULSES_PER_REV);
    if (pulses == 0)
    {
        motion_state = MOTION_DONE;
        return;
    }
    int32_t wheel_pulses[CHASSIS_WHEEL_COUNT];
    int32_t target_units = RoundToInt32(
        (float)pulses * (float)ZDT_EMM_POSITION_UNITS_PER_REV /
        (float)ZDT_X42_COMMAND_PULSES_PER_REV);
    for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        start_position[i] = chassis_wheel_position_units[i];
        last_feedback_count[i] = chassis_wheel_feedback_count[i];
        wheel_feedback_time_ms[i] = now;
        wheel_pulses[i] = pulses;
        target_delta_units[i] = target_units;
    }
    motion_target_x_cm = turns * 2.0f * 3.14159265358979323846f *
                               CTRL_WHEEL_RADIUS_CM;
    motion_target_y_cm = 0.0f;
    motion_measured_x_cm = 0.0f;
    motion_measured_y_cm = 0.0f;

    if (!ChassisStartRelativeWheelMove(wheel_pulses,
                                       (uint16_t)max_component_rpm, 245U))
    {
        motion_state = MOTION_FEEDBACK_LOST;
        HostWrite("ERR: wheel turn command failed\r\n");
        return;
    }
    motion_state = MOTION_RUNNING;
}

static bool FeedbackIsFresh(uint32_t now)
{
    bool all_fresh = true;
    for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        uint32_t count = chassis_wheel_feedback_count[i];
        if (count != last_feedback_count[i])
        {
            last_feedback_count[i] = count;
            wheel_feedback_time_ms[i] = now;
        }
        if (now - wheel_feedback_time_ms[i] > CTRL_FEEDBACK_TIMEOUT_MS)
            all_fresh = false;
    }
    return all_fresh;
}

static bool TurnImuReady(void)
{
    return imu_data && INS_AttitudeIsFresh(100U) && isfinite(imu_data->YawTotalAngle) && isfinite(imu_data->Gyro[2]);
}

static void StartTurn(uint32_t now, float clockwise_deg)
{
    if (motion_state == MOTION_RUNNING ||
        motion_state == MOTION_SETTLING || ChassisPositionMoveIsActive())
    {
        HostWrite("ERR: chassis busy; stop first\r\n");
        return;
    }
    if (!TurnImuReady() || !FeedbackIsReady() || !FeedbackIsFresh(now))
    {
        HostWrite("ERR: turn requires fresh IMU and wheel feedback\r\n");
        return;
    }
    move_start_yaw_deg = imu_data->YawTotalAngle;
    // Positive wheel wz is clockwise, opposite to positive IMU yaw.
    motion_target_yaw_deg = move_start_yaw_deg - clockwise_deg;
    motion_actual_yaw_deg = move_start_yaw_deg;
    move_yaw_error_deg = clockwise_deg;
    turn_best_error = AbsFloat(clockwise_deg);
    turn_start_ms = turn_progress_ms = now;
    turn_settling = false;
    turn_active = true;
    distance_speed_control_active = false;
    motion_state = MOTION_RUNNING;
    ChassisSetSpeedAcceleration(CTRL_DISTANCE_ACCELERATION);
    HostWrite("turn accepted\r\n");
}

static void FinishTurn(bool success, const char *message)
{
    turn_active = false;
    motion_state = success ? MOTION_DONE : MOTION_IDLE;
    ChassisSetSpeedAcceleration(245U);
    PublishChassisCommand(0.0f, 0.0f, 0.0f);
    HostWrite(message);
}

static void RunTurn(uint32_t now)
{
    if (!TurnImuReady() || !FeedbackIsFresh(now))
    {
        FinishTurn(false, "ERR: turn feedback lost, stopped\r\n");
        return;
    }
    motion_actual_yaw_deg = imu_data->YawTotalAngle;
    move_yaw_error_deg = motion_actual_yaw_deg - motion_target_yaw_deg;
    float error = AbsFloat(move_yaw_error_deg);
    float rate = imu_data->Gyro[2];
    if (error < turn_best_error - 0.25f) { turn_best_error = error; turn_progress_ms = now; }
    if (now - turn_start_ms > 15000U || (error > 2.0f && now - turn_progress_ms > 1500U))
    {
        FinishTurn(false, "ERR: turn timeout/no progress, stopped\r\n");
        return;
    }
    if (error <= 1.0f && AbsFloat(rate) <= 0.05f)
    {
        if (!turn_settling) turn_settle_ms = now;
        turn_settling = true;
        if (now - turn_settle_ms >= 200U) FinishTurn(true, "turn done\r\n");
        else PublishChassisCommand(0.0f, 0.0f, 0.0f);
        return;
    }
    turn_settling = false;
    float limit = fminf(max_component_rpm, TURN_MAX_RPM);
    float wz = ClampFloat(TURN_KP_RPM_PER_DEG * move_yaw_error_deg + TURN_KD_RPM_PER_RAD_S * rate, limit);
    PublishChassisCommand(0.0f, 0.0f, wz);
}

static void PrintFeedbackTimeout(uint32_t now)
{
    HostWrite("ERR: wheel feedback timeout, stopped");
    for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        uint32_t age = now - wheel_feedback_time_ms[i];
        if (age <= CTRL_FEEDBACK_TIMEOUT_MS)
            continue;
        HostPrintf(" wheel%u(age=%ums,count=%u)",
                          (unsigned)(i + 1U), (unsigned)age,
                          (unsigned)chassis_wheel_feedback_count[i]);
    }
    HostWrite("\r\n");
}

static void UpdateMeasuredPosition(void)
{
    float lf = (float)PositionDelta(chassis_wheel_position_units[CTRL_WHEEL_LF],
                                    start_position[CTRL_WHEEL_LF]) * CTRL_POSITION_TO_CM;
    float rf = -(float)PositionDelta(chassis_wheel_position_units[CTRL_WHEEL_RF],
                                     start_position[CTRL_WHEEL_RF]) * CTRL_POSITION_TO_CM;
    float lb = (float)PositionDelta(chassis_wheel_position_units[CTRL_WHEEL_LB],
                                    start_position[CTRL_WHEEL_LB]) * CTRL_POSITION_TO_CM;
    float rb = -(float)PositionDelta(chassis_wheel_position_units[CTRL_WHEEL_RB],
                                     start_position[CTRL_WHEEL_RB]) * CTRL_POSITION_TO_CM;

    motion_measured_x_cm =
        (lf + rf + lb + rb) * 0.25f;
    motion_measured_y_cm =
        (lf - rf - lb + rb) * 0.25f * CTRL_LATERAL_DISTANCE_SCALE;
    motion_error_x_cm = motion_target_x_cm - motion_measured_x_cm;
    motion_error_y_cm = motion_target_y_cm - motion_measured_y_cm;
}

static bool DistanceTargetReached(void)
{
    return profile_complete &&
           AbsFloat(motion_error_x_cm) <= CTRL_POSITION_TOLERANCE_CM &&
           AbsFloat(motion_error_y_cm) <= CTRL_POSITION_TOLERANCE_CM &&
           AbsFloat(move_yaw_error_deg) <= CTRL_YAW_TOLERANCE_DEG;
}

static void RunDistanceSpeedControl(uint32_t now)
{
    float elapsed = (float)(now - move_start_time_ms) * 0.001f;
    float expected_yaw = move_start_yaw_deg +
                         move_yaw_drift_rate_dps * elapsed;
    motion_target_yaw_deg = expected_yaw;
    motion_actual_yaw_deg = imu_data->YawTotalAngle;
    move_yaw_error_deg = motion_actual_yaw_deg -
                         motion_target_yaw_deg;
    float dt = (float)(now - move_yaw_update_time_ms) * 0.001f;
    move_yaw_update_time_ms = now;
    float yaw_kp = CTRL_YAW_LONGITUDINAL_KP_RPM_PER_DEG +
                   move_lateral_weight *
                       (CTRL_YAW_LATERAL_KP_RPM_PER_DEG -
                        CTRL_YAW_LONGITUDINAL_KP_RPM_PER_DEG);
    float yaw_ki = CTRL_YAW_LONGITUDINAL_KI_RPM_PER_DEG_S +
                   move_lateral_weight *
                       (CTRL_YAW_LATERAL_KI_RPM_PER_DEG_S -
                        CTRL_YAW_LONGITUDINAL_KI_RPM_PER_DEG_S);
    float yaw_kd = CTRL_YAW_LONGITUDINAL_KD_RPM_PER_RAD_S +
                   move_lateral_weight *
                       (CTRL_YAW_LATERAL_KD_RPM_PER_RAD_S -
                        CTRL_YAW_LONGITUDINAL_KD_RPM_PER_RAD_S);
    float yaw_d_lpf_cutoff_hz =
        CTRL_YAW_LONGITUDINAL_D_LPF_CUTOFF_HZ +
        move_lateral_weight *
            (CTRL_YAW_LATERAL_D_LPF_CUTOFF_HZ -
             CTRL_YAW_LONGITUDINAL_D_LPF_CUTOFF_HZ);
    if (dt > 0.0f && dt <= 0.05f)
    {
        move_yaw_integral_rpm += move_yaw_error_deg *
                                 yaw_ki * dt;
        move_yaw_integral_rpm = ClampFloat(move_yaw_integral_rpm,
                                           CTRL_YAW_INTEGRAL_LIMIT_RPM);
    }

    float corrected_gyro_z = imu_data->Gyro[2] -
                             move_yaw_drift_rate_dps / CTRL_RAD_TO_DEG;
    motion_yaw_rate_raw_rad_s = corrected_gyro_z;
    if (dt > 0.0f && dt <= 0.05f)
    {
        const float rc = 1.0f /
                         (2.0f * 3.14159265358979323846f *
                          yaw_d_lpf_cutoff_hz);
        float alpha = dt / (rc + dt);
        move_yaw_rate_filtered_rad_s +=
            alpha * (corrected_gyro_z - move_yaw_rate_filtered_rad_s);
    }
    else
        move_yaw_rate_filtered_rad_s = corrected_gyro_z;
    motion_yaw_rate_filtered_rad_s =
        move_yaw_rate_filtered_rad_s;
    float wz = move_yaw_error_deg * yaw_kp +
               move_yaw_integral_rpm +
               move_yaw_rate_filtered_rad_s * yaw_kd;
    wz = ClampFloat(wz, CTRL_MAX_YAW_CORRECTION_RPM);
    motion_yaw_correction_rpm = wz;

    if (motion_state == MOTION_SETTLING)
    {
        uint32_t settle_elapsed_ms = now - settle_start_time_ms;
        if (settle_elapsed_ms < CTRL_SYNC_BRAKE_TIME_MS)
            PublishChassisCommand(0.0f, 0.0f, 0.0f);
        else
            PublishChassisCommand(0.0f, 0.0f, wz);

        if (settle_elapsed_ms < CTRL_SETTLE_TIME_MS)
            return;
        if (DistanceTargetReached())
        {
            PublishChassisCommand(0.0f, 0.0f, 0.0f);
            distance_speed_control_active = false;
            ChassisSetSpeedAcceleration(245U);
            motion_state = MOTION_DONE;
            HostWrite("move done: ");
            MotionStatus();
            PrintWheelDeltas();
            return;
        }
        motion_state = MOTION_RUNNING;
    }

    if (!profile_complete && dt > 0.0f && dt <= 0.05f)
    {
        float remaining = profile_path_length_cm - profile_position_cm;
        float braking_distance = profile_velocity_cm_s * profile_velocity_cm_s /
                                 (2.0f * CTRL_PROFILE_ACCEL_CM_S2);
        float old_velocity = profile_velocity_cm_s;
        profile_decelerating = braking_distance >= remaining;
        if (profile_decelerating)
        {
            profile_velocity_cm_s -= CTRL_PROFILE_ACCEL_CM_S2 * dt;
            if (profile_velocity_cm_s < 0.0f)
                profile_velocity_cm_s = 0.0f;
        }
        else
        {
            profile_velocity_cm_s += CTRL_PROFILE_ACCEL_CM_S2 * dt;
            if (profile_velocity_cm_s > profile_max_velocity_cm_s)
                profile_velocity_cm_s = profile_max_velocity_cm_s;
        }
        profile_position_cm += 0.5f *
                               (old_velocity + profile_velocity_cm_s) * dt;
        if (profile_position_cm >= profile_path_length_cm)
        {
            profile_position_cm = profile_path_length_cm;
            profile_velocity_cm_s = 0.0f;
            profile_complete = true;
            profile_decelerating = true;
        }
    }

    if (DistanceTargetReached())
    {
        PublishChassisCommand(0.0f, 0.0f, 0.0f);
        motion_state = MOTION_SETTLING;
        settle_start_time_ms = now;
        return;
    }

    float desired_x = profile_unit_x * profile_position_cm;
    float desired_y = profile_unit_y * profile_position_cm;
    float feedforward_rpm = profile_velocity_cm_s / CTRL_WHEEL_CM_PER_RPM_S;
    float vx = profile_unit_x * feedforward_rpm +
               (desired_x - motion_measured_x_cm) *
                   CTRL_DISTANCE_KP_RPM_PER_CM;
    float vy = (profile_unit_y * feedforward_rpm +
                (desired_y - motion_measured_y_cm) *
                    CTRL_DISTANCE_KP_RPM_PER_CM) /
               CTRL_LATERAL_DISTANCE_SCALE;

    float forward_velocity_correction_target_rpm = 0.0f;
    bool forward_velocity_compensation_enabled =
        motion_state == MOTION_RUNNING &&
        !profile_complete &&
        !profile_decelerating &&
        profile_velocity_cm_s >
            CTRL_FORWARD_COMP_MIN_PROFILE_SPEED_CM_S;
    if (forward_velocity_compensation_enabled)
    {
        float forward_velocity_target_cm_s =
            vx * CTRL_WHEEL_CM_PER_RPM_S;
        float trusted_forward_velocity_cm_s =
            ClampFloat(motion_forward_velocity_cm_s,
                       CTRL_FORWARD_VELOCITY_TRUST_LIMIT_CM_S);
        forward_velocity_correction_target_rpm =
            CTRL_FORWARD_VELOCITY_KP_RPM_PER_CM_S *
            (forward_velocity_target_cm_s -
             trusted_forward_velocity_cm_s) *
            move_lateral_weight;
        forward_velocity_correction_target_rpm =
            ClampFloat(forward_velocity_correction_target_rpm,
                       CTRL_FORWARD_VELOCITY_MAX_RPM);
    }
    float forward_velocity_correction_rpm =
        forward_velocity_correction_target_rpm;
    if (!forward_velocity_compensation_enabled && dt > 0.0f && dt <= 0.05f)
    {
        float release_alpha =
            dt / (CTRL_FORWARD_COMP_RELEASE_TIME_S + dt);
        forward_velocity_correction_rpm =
            motion_forward_velocity_correction_rpm *
            (1.0f - release_alpha);
        if (AbsFloat(forward_velocity_correction_rpm) < 0.5f)
            forward_velocity_correction_rpm = 0.0f;
    }
    motion_forward_velocity_correction_rpm =
        forward_velocity_correction_rpm;
    motion_forward_velocity_correction_plot_rpm =
        -forward_velocity_correction_rpm;
    vx += forward_velocity_correction_rpm;

    float translation_max = AbsFloat(vx + vy);
    if (AbsFloat(vx - vy) > translation_max)
        translation_max = AbsFloat(vx - vy);
    if (translation_max > max_component_rpm)
    {
        float scale = max_component_rpm / translation_max;
        vx *= scale;
        vy *= scale;
    }

    PublishChassisCommand(vx, vy, wz);
}

static bool AllWheelsReachedTarget(void)
{
    const int8_t feedback_sign[CHASSIS_WHEEL_COUNT] = {1, -1, 1, -1};
    for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        int32_t delta = PositionDelta(chassis_wheel_position_units[i],
                                      start_position[i]);
        delta *= feedback_sign[i];
        int32_t error = target_delta_units[i] - delta;
        if (error > CTRL_WHEEL_TOLERANCE_UNITS ||
            error < -CTRL_WHEEL_TOLERANCE_UNITS)
            return false;
    }
    return true;
}

static void PrintWheelDeltas(void)
{
    const int8_t feedback_sign[CHASSIS_WHEEL_COUNT] = {1, -1, 1, -1};
    HostWrite("wheel_units=(");
    for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        int32_t delta = PositionDelta(chassis_wheel_position_units[i],
                                      start_position[i]);
        delta *= feedback_sign[i];
        HostPrintf("%d", (int)delta);
        HostWrite(i + 1U < CHASSIS_WHEEL_COUNT ? ", " : ")\r\n");
    }
}

static void PrintIMUData(void)
{
    if (imu_data == NULL)
    {
        HostWrite("ERR: IMU not initialized\r\n");
        return;
    }
    HostWrite("imu gyro=(");
    HostDecimal(imu_data->Gyro[0]);
    HostWrite(", ");
    HostDecimal(imu_data->Gyro[1]);
    HostWrite(", ");
    HostDecimal(imu_data->Gyro[2]);
    HostWrite(")rad/s accel=(");
    HostDecimal(imu_data->Accel[0]);
    HostWrite(", ");
    HostDecimal(imu_data->Accel[1]);
    HostWrite(", ");
    HostDecimal(imu_data->Accel[2]);
    HostWrite(")m/s2 rpy=(");
    HostDecimal(imu_data->Roll);
    HostWrite(", ");
    HostDecimal(imu_data->Pitch);
    HostWrite(", ");
    HostDecimal(imu_data->Yaw);
    HostWrite(")deg yaw_total=");
    HostDecimal(imu_data->YawTotalAngle);
    HostWrite("deg\r\n");
}

void MotionStatus(void)
{
    uint32_t now = HAL_GetTick();
    if (!MotionBusy() || now - heartbeat_ms <= 900U) heartbeat_ms = now;
    if (turn_active)
    {
        HostWrite("turn target_yaw="); HostDecimal(motion_target_yaw_deg);
        HostWrite(" actual_yaw="); HostDecimal(motion_actual_yaw_deg);
        HostWrite(" error="); HostDecimal(move_yaw_error_deg);
        HostWrite(" deg\r\n"); return;
    }
    HostPrintf("state=%u target=(", (unsigned)motion_state);
    HostDecimal(motion_target_x_cm);
    HostWrite(", ");
    HostDecimal(motion_target_y_cm);
    HostWrite(")cm measured=(");
    HostDecimal(motion_measured_x_cm);
    HostWrite(", ");
    HostDecimal(motion_measured_y_cm);
    HostWrite(")cm speed=");
    HostDecimal(max_component_rpm);
    float current_yaw = imu_data != NULL ? imu_data->YawTotalAngle : 0.0f;
    HostWrite("rpm yaw=(");
    HostDecimal(move_start_yaw_deg);
    HostWrite(" -> ");
    HostDecimal(current_yaw);
    HostWrite(")deg error=");
    HostDecimal(move_yaw_error_deg);
    HostWrite("deg drift=");
    HostDecimal(move_yaw_drift_rate_dps);
    HostWrite("deg/s profile=(");
    HostDecimal(profile_position_cm);
    HostWrite("/");
    HostDecimal(profile_path_length_cm);
    HostWrite("cm, ");
    HostDecimal(profile_velocity_cm_s);
    HostWrite("cm/s)\r\n");
}

bool MotionBusy(void)
{
    return turn_active || distance_speed_control_active || ChassisPositionMoveIsActive() ||
           motion_state == MOTION_RUNNING ||
           motion_state == MOTION_SETTLING;
}

void MotionStop(void)
{
    turn_active = false;
    distance_speed_control_active = false;
    ChassisSetSoftBrakeActive(false);
    ChassisSetSpeedAcceleration(245U);
    ChassisCancelPositionMove();
    PublishChassisCommand(0,0,0);
    motion_state = MOTION_IDLE;
}

void MotionImu(int stream)
{
    if (stream < 0) PrintIMUData();
    else
    {
        imu_stream_enabled = stream != 0;
        HostWrite(stream ? "IMU stream on (10 Hz)\r\n" : "IMU stream off\r\n");
    }
}

void MotionSpeed(float rpm)
{
    if (!(rpm>=10 && rpm<=CTRL_MAX_COMPONENT_RPM)) { HostWrite("ERR: speed 10..120 rpm\r\n"); return; }
    max_component_rpm = rpm;
    HostWrite("speed set to ");
    HostDecimal(rpm);
    HostWrite(" rpm\r\n");
}

static bool Ready(uint32_t now)
{
    if (MotionBusy() || ChassisFault() || motion_state == MOTION_FEEDBACK_LOST || !FeedbackIsReady() || !FeedbackIsFresh(now) || !TurnImuReady())
    {
        HostWrite("ERR: busy, fault or stale feedback; check diag and stop\r\n");
        return false;
    }
    heartbeat_ms = progress_ms = now;
    best_remaining = 1e6f;
    return true;
}

void MotionMove(float x, float y)
{
    if (!(fabsf(x)<=200 && fabsf(y)<=200 && hypotf(x,y)>=0.5f && hypotf(x,y)<=200))
    {
        HostWrite("ERR: move length 0.5..200 cm\r\n");
        return;
    }
    uint32_t now = HAL_GetTick();
    if (!Ready(now)) return;
    motion_target_x_cm = x;
    motion_target_y_cm = y;
    StartMove(now);
    HostWrite("move accepted: x=");
    HostDecimal(x);
    HostWrite(" y=");
    HostDecimal(y);
    HostWrite(" cm\r\n");
}

void MotionWheels(float turns)
{
    if (!(fabsf(turns)>=0.05f && fabsf(turns)<=10))
    {
        HostWrite("ERR: wheels magnitude 0.05..10 turns\r\n");
        return;
    }
    uint32_t now = HAL_GetTick();
    if (!Ready(now)) return;
    StartWheelTurns(now,turns);
    if (ChassisPositionMoveIsActive()) HostWrite("wheel turn accepted\r\n");
}

void MotionTurn(float angle)
{
    if (!(fabsf(angle)>=2 && fabsf(angle)<=90))
    {
        HostWrite("ERR: turn magnitude 2..90 deg\r\n");
        return;
    }
    uint32_t now = HAL_GetTick();
    if (Ready(now)) StartTurn(now,angle);
}

void MotionInit(void)
{
    motion_target_x_cm = 0.0f;
    motion_target_y_cm = 0.0f;
    motion_state = MOTION_IDLE;
    motion_measured_x_cm = 0.0f;
    motion_measured_y_cm = 0.0f;
    motion_error_x_cm = 0.0f;
    motion_error_y_cm = 0.0f;
    uint32_t now = HAL_GetTick();
    for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
        wheel_feedback_time_ms[i] = now;
    max_component_rpm = 30.0f;
    imu_data = INS_Init();
    motion_accel_body = INS_GetMotionAccelBody();
    imu_stream_enabled = false;
    imu_last_print_time_ms = HAL_GetTick();
    distance_speed_control_active = false;
    move_start_yaw_deg = 0.0f;
    motion_target_yaw_deg = 0.0f;
    motion_actual_yaw_deg =
        imu_data != NULL ? imu_data->YawTotalAngle : 0.0f;
    move_yaw_error_deg = 0.0f;
    move_yaw_integral_rpm = 0.0f;
    move_yaw_rate_filtered_rad_s = 0.0f;
    motion_yaw_rate_raw_rad_s = 0.0f;
    motion_yaw_rate_filtered_rad_s = 0.0f;
    motion_yaw_correction_rpm = 0.0f;
    move_yaw_update_time_ms = HAL_GetTick();
    move_start_time_ms = move_yaw_update_time_ms;
    yaw_drift_rate_dps = 0.0f;
    move_yaw_drift_rate_dps = 0.0f;
    move_lateral_weight = 0.0f;
    profile_path_length_cm = 0.0f;
    profile_unit_x = 0.0f;
    profile_unit_y = 0.0f;
    profile_position_cm = 0.0f;
    profile_velocity_cm_s = 0.0f;
    profile_max_velocity_cm_s = 0.0f;
    profile_complete = true;
    profile_decelerating = false;
    forward_velocity_mps = 0.0f;
    forward_accel_bias_mps2 = 0.0f;
    forward_velocity_kf_p00 = 0.01f;
    forward_velocity_kf_p01 = 0.0f;
    forward_velocity_kf_p10 = 0.0f;
    forward_velocity_kf_p11 = 0.04f;
    forward_velocity_update_time_ms = HAL_GetTick();
    motion_forward_linear_accel_mps2 = 0.0f;
    motion_forward_accel_bias_mps2 = 0.0f;
    motion_forward_velocity_cm_s = 0.0f;
    motion_forward_velocity_correction_rpm = 0.0f;
    motion_forward_velocity_correction_plot_rpm = 0.0f;
}

void MotionTask(void)
{
    if (!turn_active && motion_state != MOTION_RUNNING &&
        motion_state != MOTION_SETTLING)
        (void)FeedbackIsFresh(HAL_GetTick()); // track real feedback age even between commands
    uint32_t now = HAL_GetTick();
    UpdateForwardVelocityEstimator(now);
    if (imu_data != NULL)
        motion_actual_yaw_deg = imu_data->YawTotalAngle;
    if (imu_stream_enabled && now - imu_last_print_time_ms >= 100U)
    {
        imu_last_print_time_ms = now;
        PrintIMUData();
    }
    if (imu_data != NULL && !distance_speed_control_active &&
        (motion_state == MOTION_IDLE ||
         motion_state == MOTION_DONE) &&
        AbsFloat(imu_data->Gyro[2]) <= CTRL_YAW_DRIFT_MAX_STILL_GYRO_RAD_S)
    {
        float sample_dps = imu_data->Gyro[2] * CTRL_RAD_TO_DEG;
        yaw_drift_rate_dps += CTRL_YAW_DRIFT_FILTER_ALPHA *
                              (sample_dps - yaw_drift_rate_dps);
    }

    if (MotionBusy() && (now-heartbeat_ms > 900U || !TurnImuReady() || ChassisFault()))
    {
        MotionStop();
        motion_state = MOTION_FEEDBACK_LOST;
        HostWrite("ERR: host timeout, IMU or CAN fault, stopped\r\n");
        return;
    }
    if (turn_active)
    {
        RunTurn(now);
        return;
    }
    if (motion_state != MOTION_RUNNING &&
        motion_state != MOTION_SETTLING)
        return;

    if (!FeedbackIsFresh(now))
    {
        MotionStop();
        motion_state = MOTION_FEEDBACK_LOST;
        PrintFeedbackTimeout(now);
        return;
    }

    UpdateMeasuredPosition();
    float left = hypotf(motion_target_x_cm - motion_measured_x_cm,
                        motion_target_y_cm - motion_measured_y_cm);
    if (left < best_remaining - 0.10f)
    {
        best_remaining = left;
        progress_ms = now;
    }
    if (now-progress_ms > 3000U)
    {
        MotionStop();
        motion_state = MOTION_FEEDBACK_LOST;
        HostWrite("ERR: no distance progress, stopped\r\n");
        return;
    }
    if (distance_speed_control_active)
    {
        RunDistanceSpeedControl(now);
        return;
    }

    if (motion_state == MOTION_SETTLING)
    {
        if (now - settle_start_time_ms < CTRL_SETTLE_TIME_MS)
            return;

        if (AllWheelsReachedTarget())
        {
            ChassisCancelPositionMove();
            motion_state = MOTION_DONE;
            HostWrite("move done: ");
            MotionStatus();
            PrintWheelDeltas();
            return;
        }
        motion_state = MOTION_RUNNING;
        return;
    }

    if (AllWheelsReachedTarget())
    {
        motion_state = MOTION_SETTLING;
        settle_start_time_ms = now;
        return;
    }
}
