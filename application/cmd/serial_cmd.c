#include "serial_cmd.h"
#include "serial_remote.h"
#include "message_center.h"
#include "robot_def.h"
#include "buzzer.h"
#include "display/tjc_screen.h"
#include "music/one_last_kiss.h"
#include "usart.h"

#define SERIAL_CMD_UART_HANDLE (&huart7)
#define SERIAL_CMD_STICK_DEADZONE 8
#define SERIAL_CMD_MAX_TRANSLATION_RPM 300.0f
#define SERIAL_CMD_MAX_ROTATION_RPM 180.0f
#define SERIAL_CMD_FORWARD_SIGN 1.0f
#define SERIAL_CMD_RIGHT_SIGN 1.0f
#define SERIAL_CMD_CLOCKWISE_SIGN 1.0f
#define SERIAL_CMD_ARM_YAW_MAX_RAD_S 1.5f
#define SERIAL_CMD_ARM_YAW_SIGN 1.0f
#define SERIAL_CMD_BUTTON_A_MASK 0x01U
#define SERIAL_CMD_BUTTON_B_MASK 0x02U
#define SERIAL_CMD_BUTTON_Y_MASK 0x10U

static const uint8_t screen_text_0[] = {
    0xB9U, 0xF6U, 0xC4U, 0xBEU, 0xB3U, 0xF5U, 0xBAU, 0xC5U, 0xBBU, 0xFAU,
}; /* 滚木初号机 (GB2312) */
static const uint8_t screen_text_1[] = {
    0xB9U, 0xF6U, 0xC4U, 0xBEU, 0xB9U, 0xF6U, 0xC4U, 0xBEU,
}; /* 滚木滚木 (GB2312) */
static const uint8_t screen_text_2[] = {
    0xBBU, 0xFAU, 0xBBU, 0xFAU,
}; /* 机机 (GB2312) */

typedef struct
{
    const uint8_t *data;
    uint16_t length;
} ScreenText_s;

static const ScreenText_s screen_texts[] = {
    {screen_text_0, sizeof(screen_text_0)},
    {screen_text_1, sizeof(screen_text_1)},
    {screen_text_2, sizeof(screen_text_2)},
};

static const SerialRemoteData_s *remote_data;
static Publisher_t *chassis_cmd_pub;
static Publisher_t *arm_cmd_pub;
static Chassis_Ctrl_Cmd_s chassis_cmd;
static Arm_Ctrl_Cmd_s arm_cmd;
static uint8_t last_button_a;
static uint8_t last_button_b;
static uint8_t last_button_y;
static uint8_t screen_text_index;
static uint8_t screen_text_pending;

static void UpdateScreenText(void)
{
    if (!screen_text_pending)
        return;

    const ScreenText_s *text = &screen_texts[screen_text_index];
    if (TJCScreenSetText("t0", text->data, text->length))
        screen_text_pending = 0U;
}

static void DecodeDPad(uint8_t button_1, int8_t *z_direction, int8_t *x_direction)
{
    *z_direction = 0;
    *x_direction = 0;

    switch (button_1 & 0x0FU)
    {
    case 1U: // up
        *z_direction = 1;
        break;
    case 2U: // up-right
        *z_direction = 1;
        *x_direction = 1;
        break;
    case 3U: // right
        *x_direction = 1;
        break;
    case 4U: // down-right
        *z_direction = -1;
        *x_direction = 1;
        break;
    case 5U: // down
        *z_direction = -1;
        break;
    case 6U: // down-left
        *z_direction = -1;
        *x_direction = -1;
        break;
    case 7U: // left
        *x_direction = -1;
        break;
    case 8U: // up-left
        *z_direction = 1;
        *x_direction = -1;
        break;
    default: // released
        break;
    }
}

static float MapAxis(int8_t axis, float max_output, float direction_sign)
{
    int16_t input = axis;
    int16_t magnitude = input >= 0 ? input : -input;

    if (magnitude <= SERIAL_CMD_STICK_DEADZONE)
        return 0.0f;

    float normalized = (float)(magnitude - SERIAL_CMD_STICK_DEADZONE) /
                       (127.0f - SERIAL_CMD_STICK_DEADZONE);
    float direction = input >= 0 ? 1.0f : -1.0f;
    return direction * normalized * max_output * direction_sign;
}

void SerialCMDInit(void)
{
    buzzer_init();
    TJCScreenInit(&huart6);
    /* UART7 is now the USB-to-TTL text terminal used by the chassis test. */
    remote_data = NULL;
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    arm_cmd_pub = PubRegister("arm_cmd", sizeof(Arm_Ctrl_Cmd_s));
    chassis_cmd.chassis_mode = CHASSIS_STOP;
    chassis_cmd.vx = 0.0f;
    chassis_cmd.vy = 0.0f;
    chassis_cmd.wz = 0.0f;
    arm_cmd.yaw_velocity = 0.0f;
    arm_cmd.z_direction = 0;
    arm_cmd.x_direction = 0;
    arm_cmd.gripper_closed = 0U;
    arm_cmd.remote_online = 0U;
    last_button_a = 0U;
    last_button_b = 0U;
    last_button_y = 0U;
    screen_text_index = 0U;
    screen_text_pending = 0U;
}

void SerialCMDTask(void)
{
    if (remote_data != NULL && SerialRemoteIsOnline())
    {
        chassis_cmd.vx = MapAxis(remote_data->left_y, SERIAL_CMD_MAX_TRANSLATION_RPM,
                                 SERIAL_CMD_FORWARD_SIGN);
        chassis_cmd.vy = MapAxis(remote_data->left_x, SERIAL_CMD_MAX_TRANSLATION_RPM,
                                 SERIAL_CMD_RIGHT_SIGN);
        chassis_cmd.wz = MapAxis(remote_data->right_x, SERIAL_CMD_MAX_ROTATION_RPM,
                                 SERIAL_CMD_CLOCKWISE_SIGN);
        arm_cmd.yaw_velocity = MapAxis(remote_data->right_y, SERIAL_CMD_ARM_YAW_MAX_RAD_S,
                                       SERIAL_CMD_ARM_YAW_SIGN);
        DecodeDPad(remote_data->button_1, &arm_cmd.z_direction, &arm_cmd.x_direction);
        uint8_t button_a = (remote_data->button_2 & SERIAL_CMD_BUTTON_A_MASK) != 0U;
        if (button_a && !last_button_a)
            arm_cmd.gripper_closed = !arm_cmd.gripper_closed;
        last_button_a = button_a;

        uint8_t button_b = (remote_data->button_2 & SERIAL_CMD_BUTTON_B_MASK) != 0U;
        if (button_b && !last_button_b)
        {
            screen_text_index = (uint8_t)((screen_text_index + 1U) %
                                          (sizeof(screen_texts) / sizeof(screen_texts[0])));
            screen_text_pending = 1U;
        }
        last_button_b = button_b;

        uint8_t button_y = (remote_data->button_2 & SERIAL_CMD_BUTTON_Y_MASK) != 0U;
        if (button_y && !last_button_y)
        {
            if (BuzzerIsPlaying())
                BuzzerStop();
            else
                BuzzerPlay(ONE_LAST_KISS_NOTES, ONE_LAST_KISS_NOTE_COUNT, false);
        }
        last_button_y = button_y;
        arm_cmd.remote_online = 1U;
    }
    else
    {
        chassis_cmd.vx = 0.0f;
        chassis_cmd.vy = 0.0f;
        chassis_cmd.wz = 0.0f;
        arm_cmd.yaw_velocity = 0.0f;
        arm_cmd.z_direction = 0;
        arm_cmd.x_direction = 0;
        arm_cmd.remote_online = 0U;
        last_button_a = 0U;
        last_button_b = 0U;
        last_button_y = 0U;
    }
    chassis_cmd.chassis_mode =
        (chassis_cmd.vx == 0.0f && chassis_cmd.vy == 0.0f && chassis_cmd.wz == 0.0f) ?
        CHASSIS_STOP : CHASSIS_MOVE;
    PubPushMessage(chassis_cmd_pub, &chassis_cmd);
    PubPushMessage(arm_cmd_pub, &arm_cmd);
    BuzzerTask();
    UpdateScreenText();
}
