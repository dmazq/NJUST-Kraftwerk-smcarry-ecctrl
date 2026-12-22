#ifndef CHASSIS_DISTANCE_TEST_H
#define CHASSIS_DISTANCE_TEST_H

#include <stdint.h>

typedef enum
{
    CHASSIS_DISTANCE_TEST_IDLE = 0,
    CHASSIS_DISTANCE_TEST_RUNNING,
    CHASSIS_DISTANCE_TEST_SETTLING,
    CHASSIS_DISTANCE_TEST_DONE,
    CHASSIS_DISTANCE_TEST_FEEDBACK_LOST,
} ChassisDistanceTestState_e;

/* Ozone: write x/y, then increment command_seq to start a relative move. */
extern volatile float chassis_test_target_x_cm;
extern volatile float chassis_test_target_y_cm;
extern volatile uint32_t chassis_test_command_seq;

extern volatile ChassisDistanceTestState_e chassis_test_state;
extern volatile float chassis_test_measured_x_cm;
extern volatile float chassis_test_measured_y_cm;
extern volatile float chassis_test_error_x_cm;
extern volatile float chassis_test_error_y_cm;
extern volatile float chassis_test_target_yaw_deg;
extern volatile float chassis_test_actual_yaw_deg;
extern volatile float chassis_test_yaw_rate_raw_rad_s;
extern volatile float chassis_test_yaw_rate_filtered_rad_s;
extern volatile float chassis_test_yaw_correction_rpm;
extern volatile float chassis_test_forward_linear_accel_mps2;
extern volatile float chassis_test_forward_accel_bias_mps2;
extern volatile float chassis_test_forward_velocity_cm_s;
extern volatile float chassis_test_forward_velocity_correction_rpm;
extern volatile float chassis_test_forward_velocity_correction_plot_rpm;

void ChassisDistanceTestInit(void);
void ChassisDistanceTestTask(void);

#endif
