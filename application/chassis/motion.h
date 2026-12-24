#ifndef MOTION_H
#define MOTION_H

#include <stdint.h>
#include <stdbool.h>
bool MotionBusy(void);
void MotionStatus(void);
void MotionStop(void);
void MotionSpeed(float rpm);
void MotionImu(int stream);
void MotionMove(float x, float y);
void MotionTurn(float angle);
void MotionWheels(float turns);

typedef enum
{
    MOTION_IDLE = 0,
    MOTION_RUNNING,
    MOTION_SETTLING,
    MOTION_DONE,
    MOTION_FEEDBACK_LOST,
} MotionState_e;

extern volatile float motion_target_x_cm;
extern volatile float motion_target_y_cm;


extern volatile MotionState_e motion_state;
extern volatile float motion_measured_x_cm;
extern volatile float motion_measured_y_cm;
extern volatile float motion_error_x_cm;
extern volatile float motion_error_y_cm;
extern volatile float motion_target_yaw_deg;
extern volatile float motion_actual_yaw_deg;
extern volatile float motion_yaw_rate_raw_rad_s;
extern volatile float motion_yaw_rate_filtered_rad_s;
extern volatile float motion_yaw_correction_rpm;
extern volatile float motion_forward_linear_accel_mps2;
extern volatile float motion_forward_accel_bias_mps2;
extern volatile float motion_forward_velocity_cm_s;
extern volatile float motion_forward_velocity_correction_rpm;
extern volatile float motion_forward_velocity_correction_plot_rpm;

void MotionInit(void);
void MotionTask(void);

#endif
