#ifndef ARM_CONTROL_H
#define ARM_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    int32_t x, z;
    bool x_valid, z_valid, grip_closed, yaw_reached;
    char moving;
    const char *result;
} ArmStatus;

void ArmWatch(void);
const char *ArmRun(char axis, int pulses);
const char *ArmRotate(float delta);
bool ArmJogBusy(void);
const char *ArmJog(char axis, int pulses);
const char *ArmGrip(bool closed);
const char *ArmStopAll(void);
void ArmGetStatus(ArmStatus *s);

void ArmControlInit(void);
void ArmControlTask(void);
// Terminal yaw commands use a fixed software zero; no drive EEPROM write.
const char *ArmYawZero(void);
const char *ArmYawTarget(float degrees);
const char *ArmYawJog(float delta);
void ArmYawStop(void);
extern volatile float arm_yaw_angle_deg, arm_yaw_target_deg;
extern volatile unsigned arm_yaw_zero_valid, arm_yaw_angle_active;

#endif
