#include "chassis_distance_test.h"
#include "chassis.h"
#include "arm/arm_control.h"
#include "message_center.h"
#include "robot_def.h"
#include "step_motor.h"
#include "mpu6500.h"
#include "SEGGER_RTT.h"
#include "bsp_usart.h"
#include "usart.h"
#include <stdbool.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define TEST_WHEEL_RADIUS_CM 4.0f
#define TEST_LATERAL_DISTANCE_SCALE 0.90f
#define TEST_POSITION_TO_CM \
    (2.0f * 3.14159265358979323846f * TEST_WHEEL_RADIUS_CM / \
     (float)ZDT_EMM_POSITION_UNITS_PER_REV)
#define TEST_COMMAND_PULSES_PER_CM \
    ((float)ZDT_X42_COMMAND_PULSES_PER_REV / \
     (2.0f * 3.14159265358979323846f * TEST_WHEEL_RADIUS_CM))
#define TEST_WHEEL_TOLERANCE_UNITS 2200
#define TEST_MAX_COMPONENT_RPM 120.0f
#define TEST_DISTANCE_KP_RPM_PER_CM 6.0f
#define TEST_POSITION_TOLERANCE_CM 0.30f
#define TEST_PROFILE_ACCEL_CM_S2 30.0f
#define TEST_WHEEL_CM_PER_RPM_S \
    (2.0f * 3.14159265358979323846f * TEST_WHEEL_RADIUS_CM / 60.0f)
#define TEST_YAW_LONGITUDINAL_KP_RPM_PER_DEG 2.6066f
#define TEST_YAW_LONGITUDINAL_KI_RPM_PER_DEG_S 0.0f
#define TEST_YAW_LONGITUDINAL_KD_RPM_PER_RAD_S 0.05878f
#define TEST_YAW_LONGITUDINAL_D_LPF_CUTOFF_HZ 4.5f
#define TEST_YAW_LATERAL_KP_RPM_PER_DEG 2.5066f
#define TEST_YAW_LATERAL_KI_RPM_PER_DEG_S 0.04f
#define TEST_YAW_LATERAL_KD_RPM_PER_RAD_S 2.95478f
#define TEST_YAW_LATERAL_D_LPF_CUTOFF_HZ 4.5f
#define TEST_YAW_INTEGRAL_LIMIT_RPM 6.1f
#define TEST_MAX_YAW_CORRECTION_RPM 50.0f
#define TEST_YAW_TOLERANCE_DEG 0.80f
#define TEST_DISTANCE_ACCELERATION 80U
#define TEST_RAD_TO_DEG 57.295779513f
#define TEST_YAW_DRIFT_FILTER_ALPHA 0.0025f
#define TEST_YAW_DRIFT_MAX_STILL_GYRO_RAD_S 0.02f
#define TEST_FEEDBACK_TIMEOUT_MS 250U
#define TEST_SYNC_BRAKE_TIME_MS 40U
#define TEST_SETTLE_TIME_MS 200U
#define TEST_FORWARD_VELOCITY_KP_RPM_PER_CM_S 1.00f
#define TEST_FORWARD_VELOCITY_MAX_RPM 150.0f
#define TEST_FORWARD_COMP_MIN_PROFILE_SPEED_CM_S 8.0f
#define TEST_FORWARD_VELOCITY_LEAK_TIME_S 0.75f
#define TEST_FORWARD_VELOCITY_TRUST_LIMIT_CM_S 40.0f
#define TEST_FORWARD_COMP_RELEASE_TIME_S 0.015f
#define TEST_FORWARD_VELOCITY_KF_Q 0.02f
#define TEST_FORWARD_BIAS_KF_Q 0.0005f
#define TEST_FORWARD_ZUPT_KF_R 0.0004f
#define TEST_FORWARD_ZUPT_ACCEL_MAX_MPS2 0.50f
#define TEST_RTT_LINE_SIZE 48U
#define TEST_UART_RX_DMA_SIZE 64U
#define TEST_UART_FIFO_SIZE 128U
#define TEST_OUTPUT_BUFFER_SIZE 128U

enum
{
    TEST_WHEEL_LF = 0,
    TEST_WHEEL_RF,
    TEST_WHEEL_LB,
    TEST_WHEEL_RB,
};

volatile float chassis_test_target_x_cm;
volatile float chassis_test_target_y_cm;
volatile uint32_t chassis_test_command_seq;
volatile ChassisDistanceTestState_e chassis_test_state;
volatile float chassis_test_measured_x_cm;
volatile float chassis_test_measured_y_cm;
volatile float chassis_test_error_x_cm;
volatile float chassis_test_error_y_cm;
volatile float chassis_test_target_yaw_deg;
volatile float chassis_test_actual_yaw_deg;
volatile float chassis_test_yaw_rate_raw_rad_s;
volatile float chassis_test_yaw_rate_filtered_rad_s;
volatile float chassis_test_yaw_correction_rpm;
volatile float chassis_test_forward_linear_accel_mps2;
volatile float chassis_test_forward_accel_bias_mps2;
volatile float chassis_test_forward_velocity_cm_s;
volatile float chassis_test_forward_velocity_correction_rpm;
volatile float chassis_test_forward_velocity_correction_plot_rpm;

static Publisher_t *chassis_test_pub;
static uint32_t handled_command_seq;
static int32_t start_position[CHASSIS_WHEEL_COUNT];
static int32_t target_delta_units[CHASSIS_WHEEL_COUNT];
static uint32_t last_feedback_count[CHASSIS_WHEEL_COUNT];
static uint32_t wheel_feedback_time_ms[CHASSIS_WHEEL_COUNT];
static uint32_t settle_start_time_ms;
static char rtt_line[TEST_RTT_LINE_SIZE];
static uint8_t rtt_line_length;
static float test_max_component_rpm;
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
static USARTInstance *test_terminal_uart;
static volatile uint16_t test_uart_fifo_head;
static volatile uint16_t test_uart_fifo_tail;
static uint8_t test_uart_fifo[TEST_UART_FIFO_SIZE];

static void PrintTestStatus(void);
static void PrintWheelDeltas(void);

static void TestWriteString(const char *text)
{
    SEGGER_RTT_WriteString(0U, text);
    if (test_terminal_uart != NULL)
        USARTSend(test_terminal_uart, (uint8_t *)text,
                  (uint16_t)strlen(text), USART_TRANSFER_BLOCKING);
}

static void TestPrintf(const char *format, ...)
{
    char buffer[TEST_OUTPUT_BUFFER_SIZE];
    va_list args;
    va_start(args, format);
    int length = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    if (length <= 0)
        return;
    if (length >= (int)sizeof(buffer))
        length = (int)sizeof(buffer) - 1;
    buffer[length] = '\0';
    TestWriteString(buffer);
}

static void TestPutChar(char character)
{
    char text[2] = {character, '\0'};
    TestWriteString(text);
}

#define SEGGER_RTT_WriteString(index, text) TestWriteString(text)
#define SEGGER_RTT_printf(index, format, ...) TestPrintf(format, __VA_ARGS__)
#define SEGGER_RTT_PutChar(index, character) TestPutChar(character)

static void TestTerminalRxCallback(void)
{
    if (test_terminal_uart == NULL)
        return;

    for (uint16_t i = 0U; i < test_terminal_uart->recv_data_len; ++i)
    {
        uint16_t next_head =
            (uint16_t)((test_uart_fifo_head + 1U) % TEST_UART_FIFO_SIZE);
        if (next_head == test_uart_fifo_tail)
            break;
        test_uart_fifo[test_uart_fifo_head] = test_terminal_uart->recv_buff[i];
        test_uart_fifo_head = next_head;
    }
}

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
    chassis_test_forward_linear_accel_mps2 = accel;

    forward_velocity_mps += (accel - forward_accel_bias_mps2) * dt;
    float velocity_leak = dt / (TEST_FORWARD_VELOCITY_LEAK_TIME_S + dt);
    forward_velocity_mps *= 1.0f - velocity_leak;
    forward_velocity_mps = ClampFloat(
        forward_velocity_mps,
        TEST_FORWARD_VELOCITY_TRUST_LIMIT_CM_S * 0.01f);

    float p00 = forward_velocity_kf_p00;
    float p01 = forward_velocity_kf_p01;
    float p10 = forward_velocity_kf_p10;
    float p11 = forward_velocity_kf_p11;
    forward_velocity_kf_p00 = p00 - dt * (p01 + p10) +
                              dt * dt * p11 +
                              TEST_FORWARD_VELOCITY_KF_Q * dt;
    forward_velocity_kf_p01 = p01 - dt * p11;
    forward_velocity_kf_p10 = p10 - dt * p11;
    forward_velocity_kf_p11 = p11 + TEST_FORWARD_BIAS_KF_Q * dt;

    bool zero_velocity_update =
        !distance_speed_control_active &&
        (chassis_test_state == CHASSIS_DISTANCE_TEST_IDLE ||
         chassis_test_state == CHASSIS_DISTANCE_TEST_DONE) &&
        AbsFloat(accel) <= TEST_FORWARD_ZUPT_ACCEL_MAX_MPS2;
    if (zero_velocity_update)
    {
        float innovation_covariance = forward_velocity_kf_p00 +
                                      TEST_FORWARD_ZUPT_KF_R;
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

    chassis_test_forward_accel_bias_mps2 = forward_accel_bias_mps2;
    chassis_test_forward_velocity_cm_s = forward_velocity_mps * 100.0f;
    if (!distance_speed_control_active)
    {
        chassis_test_forward_velocity_correction_rpm = 0.0f;
        chassis_test_forward_velocity_correction_plot_rpm = 0.0f;
    }
}

static void PublishChassisCommand(float vx, float vy, float wz)
{
    Chassis_Ctrl_Cmd_s command = {
        .chassis_mode = (vx == 0.0f && vy == 0.0f && wz == 0.0f) ?
                            CHASSIS_STOP : CHASSIS_MOVE,
        .vx = vx,
        .vy = vy,
        .wz = wz,
    };
    PubPushMessage(chassis_test_pub, &command);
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
        chassis_test_state = CHASSIS_DISTANCE_TEST_FEEDBACK_LOST;
        PublishChassisCommand(0.0f, 0.0f, 0.0f);
        return;
    }
    if (imu_data == NULL)
    {
        chassis_test_state = CHASSIS_DISTANCE_TEST_FEEDBACK_LOST;
        SEGGER_RTT_WriteString(0U, "ERR: IMU not initialized\r\n");
        return;
    }

    for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        start_position[i] = chassis_wheel_position_units[i];
        last_feedback_count[i] = chassis_wheel_feedback_count[i];
        wheel_feedback_time_ms[i] = now;
    }
    chassis_test_measured_x_cm = 0.0f;
    chassis_test_measured_y_cm = 0.0f;
    chassis_test_error_x_cm = chassis_test_target_x_cm;
    chassis_test_error_y_cm = chassis_test_target_y_cm;
    move_start_yaw_deg = imu_data->YawTotalAngle;
    chassis_test_target_yaw_deg = move_start_yaw_deg;
    chassis_test_actual_yaw_deg = move_start_yaw_deg;
    move_yaw_error_deg = 0.0f;
    move_yaw_integral_rpm = 0.0f;
    move_yaw_update_time_ms = now;
    move_start_time_ms = now;
    move_yaw_drift_rate_dps = yaw_drift_rate_dps;
    move_yaw_rate_filtered_rad_s =
        imu_data->Gyro[2] - move_yaw_drift_rate_dps / TEST_RAD_TO_DEG;
    chassis_test_yaw_rate_raw_rad_s = move_yaw_rate_filtered_rad_s;
    chassis_test_yaw_rate_filtered_rad_s = move_yaw_rate_filtered_rad_s;
    chassis_test_yaw_correction_rpm = 0.0f;
    forward_velocity_mps = 0.0f;
    forward_velocity_kf_p00 = 0.0025f;
    forward_velocity_kf_p01 = 0.0f;
    forward_velocity_kf_p10 = 0.0f;
    chassis_test_forward_velocity_cm_s = 0.0f;
    chassis_test_forward_velocity_correction_rpm = 0.0f;
    chassis_test_forward_velocity_correction_plot_rpm = 0.0f;

    if (ChassisPositionMoveIsActive())
        ChassisCancelPositionMove();
    float x = chassis_test_target_x_cm;
    float y = chassis_test_target_y_cm;
    profile_path_length_cm = sqrtf(x * x + y * y);
    if (profile_path_length_cm <= TEST_POSITION_TOLERANCE_CM)
    {
        chassis_test_state = CHASSIS_DISTANCE_TEST_DONE;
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
    profile_max_velocity_cm_s = test_max_component_rpm *
                                TEST_WHEEL_CM_PER_RPM_S / wheel_factor;
    profile_complete = false;
    profile_decelerating = false;
    float wheel_distance_cm[CHASSIS_WHEEL_COUNT] = {
        x + y, x - y, x - y, x + y,
    };
    int32_t wheel_pulses[CHASSIS_WHEEL_COUNT];
    for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        wheel_pulses[i] = RoundToInt32(wheel_distance_cm[i] *
                                       TEST_COMMAND_PULSES_PER_CM);
        target_delta_units[i] = RoundToInt32(
            (float)wheel_pulses[i] * (float)ZDT_EMM_POSITION_UNITS_PER_REV /
            (float)ZDT_X42_COMMAND_PULSES_PER_REV);
    }
    ChassisSetSpeedAcceleration(TEST_DISTANCE_ACCELERATION);
    distance_speed_control_active = true;
    chassis_test_state = CHASSIS_DISTANCE_TEST_RUNNING;
}

static void StartWheelTurns(uint32_t now, float turns)
{
    if (!FeedbackIsReady())
    {
        chassis_test_state = CHASSIS_DISTANCE_TEST_FEEDBACK_LOST;
        SEGGER_RTT_WriteString(0U, "ERR: wheel feedback not ready\r\n");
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
        chassis_test_state = CHASSIS_DISTANCE_TEST_DONE;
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
    chassis_test_target_x_cm = turns * 2.0f * 3.14159265358979323846f *
                               TEST_WHEEL_RADIUS_CM;
    chassis_test_target_y_cm = 0.0f;
    chassis_test_measured_x_cm = 0.0f;
    chassis_test_measured_y_cm = 0.0f;

    if (!ChassisStartRelativeWheelMove(wheel_pulses,
                                       (uint16_t)test_max_component_rpm, 245U))
    {
        chassis_test_state = CHASSIS_DISTANCE_TEST_FEEDBACK_LOST;
        SEGGER_RTT_WriteString(0U, "ERR: wheel turn command failed\r\n");
        return;
    }
    chassis_test_state = CHASSIS_DISTANCE_TEST_RUNNING;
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
        if (now - wheel_feedback_time_ms[i] > TEST_FEEDBACK_TIMEOUT_MS)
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
    if (chassis_test_state == CHASSIS_DISTANCE_TEST_RUNNING ||
        chassis_test_state == CHASSIS_DISTANCE_TEST_SETTLING || ChassisPositionMoveIsActive() ||
        handled_command_seq != chassis_test_command_seq)
    {
        TestWriteString("ERR: chassis busy; stop first\r\n");
        return;
    }
    if (!TurnImuReady() || !FeedbackIsReady() || !FeedbackIsFresh(now))
    {
        TestWriteString("ERR: turn requires fresh IMU and wheel feedback\r\n");
        return;
    }
    move_start_yaw_deg = imu_data->YawTotalAngle;
    // Positive wheel wz is clockwise, opposite to positive IMU yaw.
    chassis_test_target_yaw_deg = move_start_yaw_deg - clockwise_deg;
    chassis_test_actual_yaw_deg = move_start_yaw_deg;
    move_yaw_error_deg = clockwise_deg;
    turn_best_error = AbsFloat(clockwise_deg);
    turn_start_ms = turn_progress_ms = now;
    turn_settling = false;
    turn_active = true;
    distance_speed_control_active = false;
    chassis_test_state = CHASSIS_DISTANCE_TEST_RUNNING;
    ChassisSetSpeedAcceleration(TEST_DISTANCE_ACCELERATION);
    TestWriteString("turn accepted\r\n");
}

static void FinishTurn(bool success, const char *message)
{
    turn_active = false;
    chassis_test_state = success ? CHASSIS_DISTANCE_TEST_DONE : CHASSIS_DISTANCE_TEST_IDLE;
    ChassisSetSpeedAcceleration(245U);
    PublishChassisCommand(0.0f, 0.0f, 0.0f);
    TestWriteString(message);
}

static void RunTurn(uint32_t now)
{
    if (!TurnImuReady() || !FeedbackIsFresh(now))
    {
        FinishTurn(false, "ERR: turn feedback lost, stopped\r\n");
        return;
    }
    chassis_test_actual_yaw_deg = imu_data->YawTotalAngle;
    move_yaw_error_deg = chassis_test_actual_yaw_deg - chassis_test_target_yaw_deg;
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
    float limit = fminf(test_max_component_rpm, TURN_MAX_RPM);
    float wz = ClampFloat(TURN_KP_RPM_PER_DEG * move_yaw_error_deg + TURN_KD_RPM_PER_RAD_S * rate, limit);
    PublishChassisCommand(0.0f, 0.0f, wz);
}

static void PrintFeedbackTimeout(uint32_t now)
{
    SEGGER_RTT_WriteString(0U, "ERR: wheel feedback timeout, stopped");
    for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        uint32_t age = now - wheel_feedback_time_ms[i];
        if (age <= TEST_FEEDBACK_TIMEOUT_MS)
            continue;
        SEGGER_RTT_printf(0U, " wheel%u(age=%ums,count=%u)",
                          (unsigned)(i + 1U), (unsigned)age,
                          (unsigned)chassis_wheel_feedback_count[i]);
    }
    SEGGER_RTT_WriteString(0U, "\r\n");
}

static void UpdateMeasuredPosition(void)
{
    float lf = (float)PositionDelta(chassis_wheel_position_units[TEST_WHEEL_LF],
                                    start_position[TEST_WHEEL_LF]) * TEST_POSITION_TO_CM;
    float rf = -(float)PositionDelta(chassis_wheel_position_units[TEST_WHEEL_RF],
                                     start_position[TEST_WHEEL_RF]) * TEST_POSITION_TO_CM;
    float lb = (float)PositionDelta(chassis_wheel_position_units[TEST_WHEEL_LB],
                                    start_position[TEST_WHEEL_LB]) * TEST_POSITION_TO_CM;
    float rb = -(float)PositionDelta(chassis_wheel_position_units[TEST_WHEEL_RB],
                                     start_position[TEST_WHEEL_RB]) * TEST_POSITION_TO_CM;

    chassis_test_measured_x_cm =
        (lf + rf + lb + rb) * 0.25f;
    chassis_test_measured_y_cm =
        (lf - rf - lb + rb) * 0.25f * TEST_LATERAL_DISTANCE_SCALE;
    chassis_test_error_x_cm = chassis_test_target_x_cm - chassis_test_measured_x_cm;
    chassis_test_error_y_cm = chassis_test_target_y_cm - chassis_test_measured_y_cm;
}

static bool DistanceTargetReached(void)
{
    return profile_complete &&
           AbsFloat(chassis_test_error_x_cm) <= TEST_POSITION_TOLERANCE_CM &&
           AbsFloat(chassis_test_error_y_cm) <= TEST_POSITION_TOLERANCE_CM &&
           AbsFloat(move_yaw_error_deg) <= TEST_YAW_TOLERANCE_DEG;
}

static void RunDistanceSpeedControl(uint32_t now)
{
    float elapsed = (float)(now - move_start_time_ms) * 0.001f;
    float expected_yaw = move_start_yaw_deg +
                         move_yaw_drift_rate_dps * elapsed;
    chassis_test_target_yaw_deg = expected_yaw;
    chassis_test_actual_yaw_deg = imu_data->YawTotalAngle;
    move_yaw_error_deg = chassis_test_actual_yaw_deg -
                         chassis_test_target_yaw_deg;
    float dt = (float)(now - move_yaw_update_time_ms) * 0.001f;
    move_yaw_update_time_ms = now;
    float yaw_kp = TEST_YAW_LONGITUDINAL_KP_RPM_PER_DEG +
                   move_lateral_weight *
                       (TEST_YAW_LATERAL_KP_RPM_PER_DEG -
                        TEST_YAW_LONGITUDINAL_KP_RPM_PER_DEG);
    float yaw_ki = TEST_YAW_LONGITUDINAL_KI_RPM_PER_DEG_S +
                   move_lateral_weight *
                       (TEST_YAW_LATERAL_KI_RPM_PER_DEG_S -
                        TEST_YAW_LONGITUDINAL_KI_RPM_PER_DEG_S);
    float yaw_kd = TEST_YAW_LONGITUDINAL_KD_RPM_PER_RAD_S +
                   move_lateral_weight *
                       (TEST_YAW_LATERAL_KD_RPM_PER_RAD_S -
                        TEST_YAW_LONGITUDINAL_KD_RPM_PER_RAD_S);
    float yaw_d_lpf_cutoff_hz =
        TEST_YAW_LONGITUDINAL_D_LPF_CUTOFF_HZ +
        move_lateral_weight *
            (TEST_YAW_LATERAL_D_LPF_CUTOFF_HZ -
             TEST_YAW_LONGITUDINAL_D_LPF_CUTOFF_HZ);
    if (dt > 0.0f && dt <= 0.05f)
    {
        move_yaw_integral_rpm += move_yaw_error_deg *
                                 yaw_ki * dt;
        move_yaw_integral_rpm = ClampFloat(move_yaw_integral_rpm,
                                           TEST_YAW_INTEGRAL_LIMIT_RPM);
    }

    float corrected_gyro_z = imu_data->Gyro[2] -
                             move_yaw_drift_rate_dps / TEST_RAD_TO_DEG;
    chassis_test_yaw_rate_raw_rad_s = corrected_gyro_z;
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
    chassis_test_yaw_rate_filtered_rad_s =
        move_yaw_rate_filtered_rad_s;
    float wz = move_yaw_error_deg * yaw_kp +
               move_yaw_integral_rpm +
               move_yaw_rate_filtered_rad_s * yaw_kd;
    wz = ClampFloat(wz, TEST_MAX_YAW_CORRECTION_RPM);
    chassis_test_yaw_correction_rpm = wz;

    if (chassis_test_state == CHASSIS_DISTANCE_TEST_SETTLING)
    {
        uint32_t settle_elapsed_ms = now - settle_start_time_ms;
        if (settle_elapsed_ms < TEST_SYNC_BRAKE_TIME_MS)
            PublishChassisCommand(0.0f, 0.0f, 0.0f);
        else
            PublishChassisCommand(0.0f, 0.0f, wz);

        if (settle_elapsed_ms < TEST_SETTLE_TIME_MS)
            return;
        if (DistanceTargetReached())
        {
            PublishChassisCommand(0.0f, 0.0f, 0.0f);
            distance_speed_control_active = false;
            ChassisSetSpeedAcceleration(245U);
            chassis_test_state = CHASSIS_DISTANCE_TEST_DONE;
            SEGGER_RTT_WriteString(0U, "move done: ");
            PrintTestStatus();
            PrintWheelDeltas();
            return;
        }
        chassis_test_state = CHASSIS_DISTANCE_TEST_RUNNING;
    }

    if (!profile_complete && dt > 0.0f && dt <= 0.05f)
    {
        float remaining = profile_path_length_cm - profile_position_cm;
        float braking_distance = profile_velocity_cm_s * profile_velocity_cm_s /
                                 (2.0f * TEST_PROFILE_ACCEL_CM_S2);
        float old_velocity = profile_velocity_cm_s;
        profile_decelerating = braking_distance >= remaining;
        if (profile_decelerating)
        {
            profile_velocity_cm_s -= TEST_PROFILE_ACCEL_CM_S2 * dt;
            if (profile_velocity_cm_s < 0.0f)
                profile_velocity_cm_s = 0.0f;
        }
        else
        {
            profile_velocity_cm_s += TEST_PROFILE_ACCEL_CM_S2 * dt;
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
        chassis_test_state = CHASSIS_DISTANCE_TEST_SETTLING;
        settle_start_time_ms = now;
        return;
    }

    float desired_x = profile_unit_x * profile_position_cm;
    float desired_y = profile_unit_y * profile_position_cm;
    float feedforward_rpm = profile_velocity_cm_s / TEST_WHEEL_CM_PER_RPM_S;
    float vx = profile_unit_x * feedforward_rpm +
               (desired_x - chassis_test_measured_x_cm) *
                   TEST_DISTANCE_KP_RPM_PER_CM;
    float vy = (profile_unit_y * feedforward_rpm +
                (desired_y - chassis_test_measured_y_cm) *
                    TEST_DISTANCE_KP_RPM_PER_CM) /
               TEST_LATERAL_DISTANCE_SCALE;

    float forward_velocity_correction_target_rpm = 0.0f;
    bool forward_velocity_compensation_enabled =
        chassis_test_state == CHASSIS_DISTANCE_TEST_RUNNING &&
        !profile_complete &&
        !profile_decelerating &&
        profile_velocity_cm_s >
            TEST_FORWARD_COMP_MIN_PROFILE_SPEED_CM_S;
    if (forward_velocity_compensation_enabled)
    {
        float forward_velocity_target_cm_s =
            vx * TEST_WHEEL_CM_PER_RPM_S;
        float trusted_forward_velocity_cm_s =
            ClampFloat(chassis_test_forward_velocity_cm_s,
                       TEST_FORWARD_VELOCITY_TRUST_LIMIT_CM_S);
        forward_velocity_correction_target_rpm =
            TEST_FORWARD_VELOCITY_KP_RPM_PER_CM_S *
            (forward_velocity_target_cm_s -
             trusted_forward_velocity_cm_s) *
            move_lateral_weight;
        forward_velocity_correction_target_rpm =
            ClampFloat(forward_velocity_correction_target_rpm,
                       TEST_FORWARD_VELOCITY_MAX_RPM);
    }
    float forward_velocity_correction_rpm =
        forward_velocity_correction_target_rpm;
    if (!forward_velocity_compensation_enabled && dt > 0.0f && dt <= 0.05f)
    {
        float release_alpha =
            dt / (TEST_FORWARD_COMP_RELEASE_TIME_S + dt);
        forward_velocity_correction_rpm =
            chassis_test_forward_velocity_correction_rpm *
            (1.0f - release_alpha);
        if (AbsFloat(forward_velocity_correction_rpm) < 0.5f)
            forward_velocity_correction_rpm = 0.0f;
    }
    chassis_test_forward_velocity_correction_rpm =
        forward_velocity_correction_rpm;
    chassis_test_forward_velocity_correction_plot_rpm =
        -forward_velocity_correction_rpm;
    vx += forward_velocity_correction_rpm;

    float translation_max = AbsFloat(vx + vy);
    if (AbsFloat(vx - vy) > translation_max)
        translation_max = AbsFloat(vx - vy);
    if (translation_max > test_max_component_rpm)
    {
        float scale = test_max_component_rpm / translation_max;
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
        if (error > TEST_WHEEL_TOLERANCE_UNITS ||
            error < -TEST_WHEEL_TOLERANCE_UNITS)
            return false;
    }
    return true;
}

static void PrintWheelDeltas(void)
{
    const int8_t feedback_sign[CHASSIS_WHEEL_COUNT] = {1, -1, 1, -1};
    SEGGER_RTT_WriteString(0U, "wheel_units=(");
    for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        int32_t delta = PositionDelta(chassis_wheel_position_units[i],
                                      start_position[i]);
        delta *= feedback_sign[i];
        SEGGER_RTT_printf(0U, "%d", (int)delta);
        SEGGER_RTT_WriteString(0U,
                               i + 1U < CHASSIS_WHEEL_COUNT ? ", " : ")\r\n");
    }
}

static void RTTPrintCentimeters(float value)
{
    int32_t scaled = (int32_t)(value * 100.0f);
    if (scaled < 0)
    {
        SEGGER_RTT_PutChar(0U, '-');
        scaled = -scaled;
    }
    SEGGER_RTT_printf(0U, "%d.%02d", (int)(scaled / 100), (int)(scaled % 100));
}

static void PrintIMUData(void)
{
    if (imu_data == NULL)
    {
        SEGGER_RTT_WriteString(0U, "ERR: IMU not initialized\r\n");
        return;
    }
    SEGGER_RTT_WriteString(0U, "imu gyro=(");
    RTTPrintCentimeters(imu_data->Gyro[0]);
    SEGGER_RTT_WriteString(0U, ", ");
    RTTPrintCentimeters(imu_data->Gyro[1]);
    SEGGER_RTT_WriteString(0U, ", ");
    RTTPrintCentimeters(imu_data->Gyro[2]);
    SEGGER_RTT_WriteString(0U, ")rad/s accel=(");
    RTTPrintCentimeters(imu_data->Accel[0]);
    SEGGER_RTT_WriteString(0U, ", ");
    RTTPrintCentimeters(imu_data->Accel[1]);
    SEGGER_RTT_WriteString(0U, ", ");
    RTTPrintCentimeters(imu_data->Accel[2]);
    SEGGER_RTT_WriteString(0U, ")m/s2 rpy=(");
    RTTPrintCentimeters(imu_data->Roll);
    SEGGER_RTT_WriteString(0U, ", ");
    RTTPrintCentimeters(imu_data->Pitch);
    SEGGER_RTT_WriteString(0U, ", ");
    RTTPrintCentimeters(imu_data->Yaw);
    SEGGER_RTT_WriteString(0U, ")deg yaw_total=");
    RTTPrintCentimeters(imu_data->YawTotalAngle);
    SEGGER_RTT_WriteString(0U, "deg\r\n");
}

static bool ParseNextNumber(const char **cursor, float *value)
{
    const char *text = *cursor;
    while (*text != '\0' &&
           !(*text == '+' || *text == '-' || *text == '.' ||
             (*text >= '0' && *text <= '9')))
        ++text;
    if (*text == '\0')
        return false;

    float sign = 1.0f;
    if (*text == '+' || *text == '-')
    {
        if (*text++ == '-')
            sign = -1.0f;
    }

    float result = 0.0f;
    bool has_digit = false;
    while (*text >= '0' && *text <= '9')
    {
        result = result * 10.0f + (float)(*text++ - '0');
        has_digit = true;
    }
    if (*text == '.')
    {
        float place = 0.1f;
        ++text;
        while (*text >= '0' && *text <= '9')
        {
            result += (float)(*text++ - '0') * place;
            place *= 0.1f;
            has_digit = true;
        }
    }
    if (!has_digit)
        return false;

    *cursor = text;
    *value = sign * result;
    return true;
}

static void PrintTestStatus(void)
{
    if (turn_active)
    {
        TestWriteString("turn target_yaw="); RTTPrintCentimeters(chassis_test_target_yaw_deg);
        TestWriteString(" actual_yaw="); RTTPrintCentimeters(chassis_test_actual_yaw_deg);
        TestWriteString(" error="); RTTPrintCentimeters(move_yaw_error_deg);
        TestWriteString(" deg\r\n"); return;
    }
    SEGGER_RTT_printf(0U, "state=%u target=(", (unsigned)chassis_test_state);
    RTTPrintCentimeters(chassis_test_target_x_cm);
    SEGGER_RTT_WriteString(0U, ", ");
    RTTPrintCentimeters(chassis_test_target_y_cm);
    SEGGER_RTT_WriteString(0U, ")cm measured=(");
    RTTPrintCentimeters(chassis_test_measured_x_cm);
    SEGGER_RTT_WriteString(0U, ", ");
    RTTPrintCentimeters(chassis_test_measured_y_cm);
    SEGGER_RTT_WriteString(0U, ")cm speed=");
    RTTPrintCentimeters(test_max_component_rpm);
    float current_yaw = imu_data != NULL ? imu_data->YawTotalAngle : 0.0f;
    SEGGER_RTT_WriteString(0U, "rpm yaw=(");
    RTTPrintCentimeters(move_start_yaw_deg);
    SEGGER_RTT_WriteString(0U, " -> ");
    RTTPrintCentimeters(current_yaw);
    SEGGER_RTT_WriteString(0U, ")deg error=");
    RTTPrintCentimeters(move_yaw_error_deg);
    SEGGER_RTT_WriteString(0U, "deg drift=");
    RTTPrintCentimeters(move_yaw_drift_rate_dps);
    SEGGER_RTT_WriteString(0U, "deg/s profile=(");
    RTTPrintCentimeters(profile_position_cm);
    SEGGER_RTT_WriteString(0U, "/");
    RTTPrintCentimeters(profile_path_length_cm);
    SEGGER_RTT_WriteString(0U, "cm, ");
    RTTPrintCentimeters(profile_velocity_cm_s);
    SEGGER_RTT_WriteString(0U, "cm/s)\r\n");
}

static bool ChassisBusy(void)
{
    return turn_active || distance_speed_control_active || ChassisPositionMoveIsActive() ||
           handled_command_seq != chassis_test_command_seq ||
           chassis_test_state == CHASSIS_DISTANCE_TEST_RUNNING ||
           chassis_test_state == CHASSIS_DISTANCE_TEST_SETTLING;
}

static const char *ParseArmJog(const char *line)
{
    // No decimal points, trailing tokens or partial numbers.
    const char *p = line + 6;
    int sign = 1, pulses = 0;
    if (*p == '-' || *p == '+') sign = *p++ == '-' ? -1 : 1;
    if (*p < '0' || *p > '9') return "ERR: expected signed pulses\r\n";
    while (*p >= '0' && *p <= '9')
    {
        pulses = pulses * 10 + (*p++ - '0');
        if (pulses > 800) return "ERR: jog too large\r\n";
    }
    if (*p) return "ERR: unexpected jog suffix\r\n";
    return ArmJog(line[4], sign * pulses);
}

static void HandleRTTCommand(char *line)
{
    while (*line == ' ') ++line;
    size_t len = strlen(line);
    while (len && line[len - 1U] == ' ') line[--len] = '\0';
    for (size_t i = 0; i < len; ++i)
        if (line[i] >= 'A' && line[i] <= 'Z') line[i] += 'a' - 'A';
    if (ArmJogBusy() && strncmp(line, "arm ", 4U) != 0 &&
        strcmp(line, "stop") != 0 && strcmp(line, "status") != 0 && strcmp(line, "help") != 0)
    {
        TestWriteString("ERR: arm moving\r\n");
        return;
    }
    if (strncmp(line, "turn", 4U) == 0)
    {
        const char *p = line + 4U;
        float angle;
        bool spaced = *p == ' ';
        while (*p == ' ') ++p;
        if (!spaced || !(*p == '+' || *p == '-' || *p == '.' || (*p >= '0' && *p <= '9')) ||
            !ParseNextNumber(&p, &angle) || *p || !(AbsFloat(angle) >= 2.0f && AbsFloat(angle) <= 90.0f))
            TestWriteString("ERR: turn <degrees>, magnitude 2..90, positive clockwise\r\n");
        else StartTurn(HAL_GetTick(), angle);
        return;
    }
    if (turn_active && (line[0] == 'w' || strncmp(line, "move", 4U) == 0 ||
        line[0] == '+' || line[0] == '-' || line[0] == '.' || (line[0] >= '0' && line[0] <= '9')))
    {
        TestWriteString("ERR: turn active; stop first\r\n");
        return;
    }
    if (strncmp(line, "arm", 3U) == 0)
    {
        const char *reply = "ERR: arm status|stop|zero|yaw <deg>|x <pulses>|z <pulses>|grip open|grip close\r\n";
        if (strcmp(line, "arm zero") == 0) reply = ArmYawZero();
        else if (strcmp(line, "arm stop") == 0) reply = ArmStopAll();
        else if (strcmp(line, "arm status") == 0)
        {
            SEGGER_RTT_printf(0U, "yaw zero=%u active=%u actual=", arm_yaw_zero_valid, arm_yaw_angle_active);
            RTTPrintCentimeters(arm_yaw_angle_deg);
            SEGGER_RTT_WriteString(0U, " target=");
            RTTPrintCentimeters(arm_yaw_target_deg);
            ArmStatus arm;
            ArmGetStatus(&arm);
            TestPrintf(" deg settled=%u x=%ld x_ok=%u z=%ld z_ok=%u grip_cmd=%s jog=%c:%s\r\n",
                       (unsigned)arm.yaw_reached, (long)arm.x, (unsigned)arm.x_valid, (long)arm.z, (unsigned)arm.z_valid,
                       arm.grip_closed ? "close" : "open", arm.moving, arm.result);
            return;
        }
        else if (ChassisBusy()) reply = "ERR: chassis moving\r\n";
        else if (strcmp(line, "arm grip open") == 0) reply = ArmGrip(false);
        else if (strcmp(line, "arm grip close") == 0) reply = ArmGrip(true);
        else if (strncmp(line, "arm x ", 6U) == 0 || strncmp(line, "arm z ", 6U) == 0)
            reply = ParseArmJog(line);
        else if (strncmp(line, "arm yaw ", 8U) == 0 || strncmp(line, "arm dyaw ", 9U) == 0)
        {
            bool relative = line[4] == 'd';
            const char *p = line + (relative ? 9U : 8U);
            while (*p == ' ') ++p;
            float degrees;
            if ((*p == '+' || *p == '-' || *p == '.' || (*p >= '0' && *p <= '9')) &&
                ParseNextNumber(&p, &degrees) && *p == '\0') reply = relative ? ArmYawJog(degrees) : ArmYawTarget(degrees);
        }
        SEGGER_RTT_WriteString(0U, reply);
        return;
    }
    if (line[0] == 'i' || line[0] == 'I')
    {
        if (line[3] == ' ' &&
            (line[4] == 'o' || line[4] == 'O') &&
            (line[5] == 'n' || line[5] == 'N'))
        {
            imu_stream_enabled = true;
            SEGGER_RTT_WriteString(0U, "IMU stream on (10 Hz)\r\n");
        }
        else if (line[3] == ' ' &&
                 (line[4] == 'o' || line[4] == 'O') &&
                 (line[5] == 'f' || line[5] == 'F'))
        {
            imu_stream_enabled = false;
            SEGGER_RTT_WriteString(0U, "IMU stream off\r\n");
        }
        else
            PrintIMUData();
        return;
    }
    if ((line[0] == 'h' || line[0] == 'H') &&
        (line[1] == 'e' || line[1] == 'E'))
    {
        SEGGER_RTT_WriteString(0U, "move <x_cm> <y_cm> | turn <deg> | wheels <turns> | speed <rpm> | stop | status | imu [on|off] | arm zero | arm yaw <deg> | arm dyaw <deg> | arm status | arm stop | arm x <pulses> | arm z <pulses> | arm grip open|close\r\n");
        return;
    }
    if (line[0] == 'w' || line[0] == 'W')
    {
        const char *cursor = line;
        float turns;
        if (!ParseNextNumber(&cursor, &turns) || turns < -10.0f || turns > 10.0f)
        {
            SEGGER_RTT_WriteString(0U, "ERR: wheels range is -10..10 turns\r\n");
            return;
        }
        StartWheelTurns(HAL_GetTick(), turns);
        SEGGER_RTT_WriteString(0U, "wheel turn accepted\r\n");
        return;
    }
    if ((line[0] == 's' || line[0] == 'S') &&
        (line[1] == 'p' || line[1] == 'P'))
    {
        const char *cursor = line;
        float rpm;
        if (!ParseNextNumber(&cursor, &rpm) || rpm < 10.0f || rpm > 120.0f)
        {
            SEGGER_RTT_WriteString(0U, "ERR: speed range is 10..120 rpm\r\n");
            return;
        }
        test_max_component_rpm = rpm;
        SEGGER_RTT_WriteString(0U, "speed set to ");
        RTTPrintCentimeters(rpm);
        SEGGER_RTT_WriteString(0U, " rpm\r\n");
        return;
    }
    if ((line[0] == 's' || line[0] == 'S') &&
        (line[1] == 't' || line[1] == 'T'))
    {
        if (line[2] == 'a' || line[2] == 'A')
        {
            PrintTestStatus();
            return;
        }
        ArmStopAll();
        turn_active = false;
        handled_command_seq = chassis_test_command_seq;
        distance_speed_control_active = false;
        ChassisSetSpeedAcceleration(245U);
        ChassisCancelPositionMove();
        PublishChassisCommand(0.0f, 0.0f, 0.0f);
        chassis_test_state = CHASSIS_DISTANCE_TEST_IDLE;
        SEGGER_RTT_WriteString(0U, "stop accepted\r\n");
        return;
    }

    // Keep legacy numeric wheel/move shortcuts, but never treat e.g. "yaw 5" as wheel turns.
    if (strncmp(line, "move ", 5U) != 0 && !(line[0] >= '0' && line[0] <= '9') &&
        line[0] != '+' && line[0] != '-' && line[0] != '.')
    {
        SEGGER_RTT_WriteString(0U, "ERR: unknown command, type help\r\n");
        return;
    }
    const char *cursor = line;
    float x;
    float y;
    if (!ParseNextNumber(&cursor, &x))
    {
        SEGGER_RTT_WriteString(0U, "ERR: use 'move <x_cm> <y_cm>'\r\n");
        return;
    }
    if (!ParseNextNumber(&cursor, &y))
    {
        if (x < -10.0f || x > 10.0f)
            SEGGER_RTT_WriteString(0U, "ERR: bare wheel turns range is -10..10\r\n");
        else
            StartWheelTurns(HAL_GetTick(), x);
        return;
    }
    chassis_test_target_x_cm = x;
    chassis_test_target_y_cm = y;
    ++chassis_test_command_seq;
    SEGGER_RTT_WriteString(0U, "move accepted: x=");
    RTTPrintCentimeters(x);
    SEGGER_RTT_WriteString(0U, " y=");
    RTTPrintCentimeters(y);
    SEGGER_RTT_WriteString(0U, " cm\r\n");
}

static void AcceptTerminalCharacter(char character)
{
    static bool invalid;
    if (invalid)
    {
        if (character == '\r' || character == '\n')
        {
            invalid = false;
            rtt_line_length = 0;
            TestWriteString("ERR: invalid input line\r\n");
        }
        return;
    }
    if (character == '\r' || character == '\n')
    {
        if (rtt_line_length > 0U)
        {
            rtt_line[rtt_line_length] = '\0';
            HandleRTTCommand(rtt_line);
            rtt_line_length = 0U;
        }
    }
    else if ((character == '\b' || character == 0x7FU) && rtt_line_length > 0U)
        --rtt_line_length;
    else if (character >= ' ' && character <= '~' &&
             rtt_line_length < TEST_RTT_LINE_SIZE - 1U)
        rtt_line[rtt_line_length++] = character;
    else invalid = true;
}

static void ProcessTerminalInput(void)
{
    char character;
    while (SEGGER_RTT_Read(0U, &character, 1U) == 1U)
        AcceptTerminalCharacter(character);

    while (test_uart_fifo_tail != test_uart_fifo_head)
    {
        character = (char)test_uart_fifo[test_uart_fifo_tail];
        test_uart_fifo_tail =
            (uint16_t)((test_uart_fifo_tail + 1U) % TEST_UART_FIFO_SIZE);
        AcceptTerminalCharacter(character);
    }

    if (test_terminal_uart != NULL && test_terminal_uart->rx_restart_pending)
        USARTRestartReceive(test_terminal_uart);
}

void ChassisDistanceTestInit(void)
{
    chassis_test_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_test_target_x_cm = 0.0f;
    chassis_test_target_y_cm = 0.0f;
    chassis_test_command_seq = 0U;
    handled_command_seq = 0U;
    chassis_test_state = CHASSIS_DISTANCE_TEST_IDLE;
    chassis_test_measured_x_cm = 0.0f;
    chassis_test_measured_y_cm = 0.0f;
    chassis_test_error_x_cm = 0.0f;
    chassis_test_error_y_cm = 0.0f;
    uint32_t now = HAL_GetTick();
    for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
        wheel_feedback_time_ms[i] = now;
    rtt_line_length = 0U;
    test_max_component_rpm = TEST_MAX_COMPONENT_RPM;
    SEGGER_RTT_Init();
    test_uart_fifo_head = 0U;
    test_uart_fifo_tail = 0U;
    USART_Init_Config_s terminal_uart_config = {
        .recv_buff_size = TEST_UART_RX_DMA_SIZE,
        .usart_handle = &huart7,
        .module_callback = TestTerminalRxCallback,
    };
    test_terminal_uart = USARTRegister(&terminal_uart_config);
    imu_data = INS_Init();
    motion_accel_body = INS_GetMotionAccelBody();
    imu_stream_enabled = false;
    imu_last_print_time_ms = HAL_GetTick();
    distance_speed_control_active = false;
    move_start_yaw_deg = 0.0f;
    chassis_test_target_yaw_deg = 0.0f;
    chassis_test_actual_yaw_deg =
        imu_data != NULL ? imu_data->YawTotalAngle : 0.0f;
    move_yaw_error_deg = 0.0f;
    move_yaw_integral_rpm = 0.0f;
    move_yaw_rate_filtered_rad_s = 0.0f;
    chassis_test_yaw_rate_raw_rad_s = 0.0f;
    chassis_test_yaw_rate_filtered_rad_s = 0.0f;
    chassis_test_yaw_correction_rpm = 0.0f;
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
    chassis_test_forward_linear_accel_mps2 = 0.0f;
    chassis_test_forward_accel_bias_mps2 = 0.0f;
    chassis_test_forward_velocity_cm_s = 0.0f;
    chassis_test_forward_velocity_correction_rpm = 0.0f;
    chassis_test_forward_velocity_correction_plot_rpm = 0.0f;
    SEGGER_RTT_WriteString(0U, "Chassis distance test ready. Type 'help'.\r\n");
}

void ChassisDistanceTestTask(void)
{
    if (!turn_active && chassis_test_state != CHASSIS_DISTANCE_TEST_RUNNING &&
        chassis_test_state != CHASSIS_DISTANCE_TEST_SETTLING)
        (void)FeedbackIsFresh(HAL_GetTick()); // track real feedback age even between commands
    ProcessTerminalInput();
    uint32_t now = HAL_GetTick();
    UpdateForwardVelocityEstimator(now);
    if (imu_data != NULL)
        chassis_test_actual_yaw_deg = imu_data->YawTotalAngle;
    if (imu_stream_enabled && now - imu_last_print_time_ms >= 100U)
    {
        imu_last_print_time_ms = now;
        PrintIMUData();
    }
    if (imu_data != NULL && !distance_speed_control_active &&
        (chassis_test_state == CHASSIS_DISTANCE_TEST_IDLE ||
         chassis_test_state == CHASSIS_DISTANCE_TEST_DONE) &&
        AbsFloat(imu_data->Gyro[2]) <= TEST_YAW_DRIFT_MAX_STILL_GYRO_RAD_S)
    {
        float sample_dps = imu_data->Gyro[2] * TEST_RAD_TO_DEG;
        yaw_drift_rate_dps += TEST_YAW_DRIFT_FILTER_ALPHA *
                              (sample_dps - yaw_drift_rate_dps);
    }

    if (turn_active)
    {
        handled_command_seq = chassis_test_command_seq; // do not queue debug moves behind a turn
        RunTurn(now);
        return;
    }
    if (chassis_test_command_seq != handled_command_seq)
    {
        handled_command_seq = chassis_test_command_seq;
        StartMove(now);
    }

    if (chassis_test_state != CHASSIS_DISTANCE_TEST_RUNNING &&
        chassis_test_state != CHASSIS_DISTANCE_TEST_SETTLING)
        return;

    if (!FeedbackIsFresh(now))
    {
        chassis_test_state = CHASSIS_DISTANCE_TEST_FEEDBACK_LOST;
        distance_speed_control_active = false;
        ChassisSetSpeedAcceleration(245U);
        ChassisCancelPositionMove();
        PublishChassisCommand(0.0f, 0.0f, 0.0f);
        PrintFeedbackTimeout(now);
        return;
    }

    UpdateMeasuredPosition();
    if (distance_speed_control_active)
    {
        RunDistanceSpeedControl(now);
        return;
    }

    if (chassis_test_state == CHASSIS_DISTANCE_TEST_SETTLING)
    {
        if (now - settle_start_time_ms < TEST_SETTLE_TIME_MS)
            return;

        if (AllWheelsReachedTarget())
        {
            ChassisCancelPositionMove();
            chassis_test_state = CHASSIS_DISTANCE_TEST_DONE;
            SEGGER_RTT_WriteString(0U, "move done: ");
            PrintTestStatus();
            PrintWheelDeltas();
            return;
        }
        chassis_test_state = CHASSIS_DISTANCE_TEST_RUNNING;
        return;
    }

    if (AllWheelsReachedTarget())
    {
        chassis_test_state = CHASSIS_DISTANCE_TEST_SETTLING;
        settle_start_time_ms = now;
        return;
    }
}
