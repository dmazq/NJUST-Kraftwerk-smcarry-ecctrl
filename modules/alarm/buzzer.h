#ifndef BUZZER_H
#define BUZZER_H

#include "bsp_pwm.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BUZZER_DEVICE_CNT 5U

typedef enum
{
    ALARM_LEVEL_HIGH = 0,
    ALARM_LEVEL_ABOVE_MEDIUM,
    ALARM_LEVEL_MEDIUM,
    ALARM_LEVEL_BELOW_MEDIUM,
    ALARM_LEVEL_LOW,
} AlarmLevel_e;

typedef enum
{
    ALARM_OFF = 0,
    ALARM_ON,
} AlarmState_e;

typedef struct
{
    AlarmLevel_e alarm_level;
    uint16_t frequency_hz;
    float loudness;
} Buzzer_config_s;

typedef struct
{
    float loudness;
    uint16_t frequency_hz;
    AlarmLevel_e alarm_level;
    AlarmState_e alarm_state;
} BuzzzerInstance;

typedef struct
{
    uint16_t frequency_hz; /* 0 means rest. */
    uint16_t duration_ms;
} BuzzerNote_s;

void buzzer_init(void);
void BuzzerTask(void);

BuzzzerInstance *BuzzerRegister(const Buzzer_config_s *config);
void AlarmSetStatus(BuzzzerInstance *instance, AlarmState_e state);

bool BuzzerPlay(const BuzzerNote_s *notes, size_t note_count, bool repeat);
void BuzzerStop(void);
bool BuzzerIsPlaying(void);

#endif
