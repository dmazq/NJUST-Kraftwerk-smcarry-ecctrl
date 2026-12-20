#ifndef ARM_CONTROL_H
#define ARM_CONTROL_H

void ArmControlInit(void);
void ArmControlTask(void);
// Terminal yaw commands use a fixed software zero; no drive EEPROM write.
const char *ArmYawZero(void);
const char *ArmYawTarget(float degrees);
void ArmYawStop(void);
extern volatile float arm_yaw_angle_deg, arm_yaw_target_deg;
extern volatile unsigned arm_yaw_zero_valid, arm_yaw_angle_active;

#endif
