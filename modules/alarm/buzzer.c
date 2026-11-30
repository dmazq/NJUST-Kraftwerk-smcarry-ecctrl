#include "buzzer.h"
#include <stdlib.h>

#define BUZZER_DUTY_PERCENT 12.0f
#define BUZZER_NOTE_ON_PERCENT 90U

static PWMInstance *buzzer_pwm;
static BuzzzerInstance *alarm_list[BUZZER_DEVICE_CNT];

static const BuzzerNote_s *melody;
static size_t melody_count;
static size_t melody_index;
static uint32_t note_start_ms;
static bool melody_repeat;
static bool melody_playing;
static bool note_sounding;

static void BuzzerSilence(void)
{
    if (buzzer_pwm != NULL)
        PWMSetDutyRatio(buzzer_pwm, 0.0f);
    note_sounding = false;
}

static void BuzzerSetFrequency(uint16_t frequency_hz, float duty_percent)
{
    if (buzzer_pwm == NULL || frequency_hz == 0U)
    {
        BuzzerSilence();
        return;
    }

    PWMSetPeriod(buzzer_pwm, 1000.0f / (float)frequency_hz);
    PWMSetDutyRatio(buzzer_pwm, duty_percent);
    note_sounding = true;
}

void buzzer_init(void)
{
    if (buzzer_pwm != NULL)
        return;

    PWM_Init_Config_s config = {
        .htim = &htim12,
        .channel = TIM_CHANNEL_1,
        .dutyratio = 0.0f,
        .period = 1.0f,
    };
    buzzer_pwm = PWMRegister(&config);
    BuzzerSilence();
}

BuzzzerInstance *BuzzerRegister(const Buzzer_config_s *config)
{
    if (config == NULL || config->alarm_level >= BUZZER_DEVICE_CNT)
        return NULL;

    BuzzzerInstance *instance = malloc(sizeof(*instance));
    if (instance == NULL)
        return NULL;

    instance->alarm_level = config->alarm_level;
    instance->frequency_hz = config->frequency_hz;
    instance->loudness = config->loudness;
    instance->alarm_state = ALARM_OFF;
    alarm_list[config->alarm_level] = instance;
    return instance;
}

void AlarmSetStatus(BuzzzerInstance *instance, AlarmState_e state)
{
    if (instance != NULL)
        instance->alarm_state = state;
}

bool BuzzerPlay(const BuzzerNote_s *notes, size_t note_count, bool repeat)
{
    if (buzzer_pwm == NULL || notes == NULL || note_count == 0U)
        return false;

    melody = notes;
    melody_count = note_count;
    melody_index = 0U;
    melody_repeat = repeat;
    melody_playing = true;
    note_start_ms = HAL_GetTick();
    BuzzerSetFrequency(melody[0].frequency_hz, BUZZER_DUTY_PERCENT);
    return true;
}

void BuzzerStop(void)
{
    melody_playing = false;
    melody = NULL;
    melody_count = 0U;
    melody_index = 0U;
    BuzzerSilence();
}

bool BuzzerIsPlaying(void)
{
    return melody_playing;
}

static void BuzzerMelodyTask(uint32_t now)
{
    const BuzzerNote_s *note = &melody[melody_index];
    uint32_t elapsed = now - note_start_ms;
    uint32_t sound_time = (uint32_t)note->duration_ms * BUZZER_NOTE_ON_PERCENT / 100U;

    if (note_sounding && elapsed >= sound_time)
        BuzzerSilence();

    if (elapsed < note->duration_ms)
        return;

    ++melody_index;
    if (melody_index >= melody_count)
    {
        if (!melody_repeat)
        {
            BuzzerStop();
            return;
        }
        melody_index = 0U;
    }

    note_start_ms = now;
    BuzzerSetFrequency(melody[melody_index].frequency_hz, BUZZER_DUTY_PERCENT);
}

static void BuzzerAlarmTask(void)
{
    for (size_t i = 0; i < BUZZER_DEVICE_CNT; ++i)
    {
        BuzzzerInstance *alarm = alarm_list[i];
        if (alarm != NULL && alarm->alarm_state == ALARM_ON)
        {
            BuzzerSetFrequency(alarm->frequency_hz, alarm->loudness);
            return;
        }
    }
    BuzzerSilence();
}

void BuzzerTask(void)
{
    if (buzzer_pwm == NULL)
        return;

    if (melody_playing)
        BuzzerMelodyTask(HAL_GetTick());
    else
        BuzzerAlarmTask();
}
