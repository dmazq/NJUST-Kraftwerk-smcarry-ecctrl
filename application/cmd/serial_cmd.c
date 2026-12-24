#include "serial_cmd.h"
#include "motion.h"
#include "chassis.h"
#include "arm_control.h"
#include "display/tjc_screen.h"
#include "bsp_usart.h"
#include "usart.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

#define HOST_LINE_SIZE 48U
#define HOST_UART_RX_DMA_SIZE 64U
#define HOST_UART_FIFO_SIZE 128U
#define HOST_OUTPUT_BUFFER_SIZE 128U

static char host_line[HOST_LINE_SIZE];
static uint8_t host_line_length;
static USARTInstance *host_uart;
static volatile uint16_t fifo_head;
static volatile uint16_t fifo_tail;
static uint8_t fifo[HOST_UART_FIFO_SIZE];

static volatile bool fifo_overflow;
static bool invalid;

void HostWrite(const char *text)
{
    if (host_uart != NULL)
        USARTSend(host_uart, (uint8_t *)text,
                  (uint16_t)strlen(text), USART_TRANSFER_BLOCKING);
}

void HostPrintf(const char *format, ...)
{
    char buffer[HOST_OUTPUT_BUFFER_SIZE];
    va_list args;
    va_start(args, format);
    int length = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    if (length <= 0)
        return;
    if (length >= (int)sizeof(buffer))
        length = (int)sizeof(buffer) - 1;
    buffer[length] = '\0';
    HostWrite(buffer);
}

static void HostReceive(void)
{
    if (host_uart == NULL)
        return;

    for (uint16_t i = 0U; i < host_uart->recv_data_len; ++i)
    {
        uint16_t next_head =
            (uint16_t)((fifo_head + 1U) % HOST_UART_FIFO_SIZE);
        if (next_head == fifo_tail) { fifo_overflow = true; break; }
        fifo[fifo_head] = host_uart->recv_buff[i];
        fifo_head = next_head;
    }
}

void HostDecimal(float value)
{
    if (!isfinite(value) || fabsf(value) > 20000000.0f)
    {
        HostWrite("invalid");
        return;
    }
    int32_t scaled = (int32_t)roundf(value * 100.0f);
    if (scaled < 0)
    {
        HostWrite("-");
        scaled = -scaled;
    }
    HostPrintf("%d.%02d", (int)(scaled / 100), (int)(scaled % 100));
}

static bool ParseNextNumber(const char **cursor, float *value)
{
    const char *text = *cursor;
    while (*text == ' ') ++text;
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

static const char *ParseArmJog(const char *line)
{
    // No decimal points, trailing tokens or partial numbers.
    bool run = strncmp(line, "arm run ", 8) == 0;
    const char axis = line[run ? 8 : 4];
    const char *p = line + (run ? 10 : 6);
    int sign = 1, pulses = 0;
    if (*p == '-' || *p == '+') sign = *p++ == '-' ? -1 : 1;
    if (*p < '0' || *p > '9') return "ERR: expected signed pulses\r\n";
    while (*p >= '0' && *p <= '9')
    {
        pulses = pulses * 10 + (*p++ - '0');
        if (pulses > 32000) return "ERR: jog too large\r\n";
    }
    if (*p) return "ERR: unexpected jog suffix\r\n";
    return run ? ArmRun(axis, sign * pulses) : ArmJog(axis, sign * pulses);
}

static void HandleArm(const char *line)
{
    const char *reply = "ERR: unknown arm command\r\n";
    if (strcmp(line, "arm status")==0 || strcmp(line, "arm watch")==0)
    {
        if (strcmp(line, "arm watch")==0) ArmWatch();
        HostPrintf("yaw zero=%u active=%u actual=",arm_yaw_zero_valid,arm_yaw_angle_active);
        HostDecimal(arm_yaw_angle_deg);
        HostWrite(" target=");
        HostDecimal(arm_yaw_target_deg);
        ArmStatus arm;
        ArmGetStatus(&arm);
        HostPrintf(" deg settled=%u x=%ld x_ok=%u z=%ld z_ok=%u grip_cmd=%s jog=%c:%s\r\n",
                   (unsigned)arm.yaw_reached,(long)arm.x,(unsigned)arm.x_valid,
                   (long)arm.z,(unsigned)arm.z_valid,arm.grip_closed ? "close":"open",arm.moving,arm.result);
        return;
    }
    if (!strcmp(line,"arm stop")) reply = ArmStopAll();
    else if (!strcmp(line,"arm zero")) reply = ArmYawZero();
    else if (MotionBusy()) reply = "ERR: chassis moving\r\n";
    else if (!strcmp(line,"arm grip open")) reply = ArmGrip(false);
    else if (!strcmp(line,"arm grip close")) reply = ArmGrip(true);
    else if (!strncmp(line,"arm run x ",10) || !strncmp(line,"arm run z ",10) ||
             !strncmp(line,"arm x ",6) || !strncmp(line,"arm z ",6))
        reply = ParseArmJog(line);
    else
    {
        bool rotate = !strncmp(line,"arm rotate ",11);
        bool jog = !strncmp(line,"arm dyaw ",9);
        if (rotate || jog || !strncmp(line,"arm yaw ",8))
        {
            const char *p = line + (rotate ? 11 : jog ? 9 : 8);
            float deg;
            if (ParseNextNumber(&p,&deg) && !*p)
                reply = rotate ? ArmRotate(deg) : jog ? ArmYawJog(deg) : ArmYawTarget(deg);
        }
    }
    HostWrite(reply);
}

static bool ValidCode(const char *s)
{
    size_t len = strlen(s);
    if (len != 7 && len != 15) return false;
    unsigned first = 0;
    for (size_t i = 0; i<len; i+=4)
    {
        if (i && s[i-1]!='+') return false;
        unsigned mask = 0;
        for (unsigned j = 0; j<3; ++j)
        {
            char digit = s[i+j];
            if (digit < '1' || digit > (i%8 ? '3':'6')) return false;
            unsigned bit = 1U << (digit-'1');
            if (mask & bit) return false;
            mask |= bit;
        }
        if (!i) first = mask;
        if (i==8 && first!=mask) return false;
    }
    return true;
}

static void HandleLine(char *line)
{
    while (*line==' ') ++line;
    size_t len = strlen(line);
    while (len && line[len-1]==' ') line[--len] = 0;
    for (size_t i=0;i<len;i++)
        if (line[i]>='A' && line[i]<='Z') line[i]+='a'-'A';
    if (!strcmp(line,"stop"))
    {
        const char *arm = ArmStopAll();
        MotionStop();
        HostWrite(!strncmp(arm,"ERR:",4) ? arm : "stop accepted\r\n");
    }
    else if (!strcmp(line,"status")) MotionStatus();
    else if (!strcmp(line,"diag")) ChassisDiagnostics();
    else if (!strcmp(line,"help"))
        HostWrite("move <x_cm> <y_cm> | turn <deg> | wheels <turns> | speed <rpm> | stop | status | diag | imu [on|off] | display <code> | arm zero | arm yaw <deg> | arm dyaw <deg> | arm rotate <deg> | arm status | arm watch | arm stop | arm x <pulses> | arm z <pulses> | arm run x|z <pulses> | arm grip open|close\r\n");
    else if (!strncmp(line,"arm ",4)) HandleArm(line);
    else if (ArmJogBusy() || MotionBusy()) HostWrite("ERR: motion busy\r\n");
    else if (!strcmp(line,"imu") || !strcmp(line,"imu on") || !strcmp(line,"imu off"))
        MotionImu(line[3] ? (line[5]=='n' ? 1:0) : -1);
    else if (!strncmp(line,"display ",8))
    {
        const char *code = line+8;
        HostWrite(ValidCode(code) && TJCScreenSetText("t0",(const uint8_t *)code,strlen(code)) ?
                  "display sent\r\n":"ERR: display code or transmit\r\n");
    }
    else
    {
        const char *cursor = strchr(line,' ');
        float a,b;
        if (!cursor || !ParseNextNumber(&cursor,&a)) goto invalid;
        if (!strncmp(line,"move ",5))
        {
            if (*cursor!=' ' || !ParseNextNumber(&cursor,&b) || *cursor) goto invalid;
            MotionMove(a,b);
        }
        else if (*cursor) goto invalid;
        else if (!strncmp(line,"turn ",5)) MotionTurn(a);
        else if (!strncmp(line,"wheels ",7)) MotionWheels(a);
        else if (!strncmp(line,"speed ",6)) MotionSpeed(a);
        else goto invalid;
    }
    return;
invalid:
    HostWrite("ERR: invalid command or arguments\r\n");
}

static void AcceptTerminalCharacter(char character)
{
    if (invalid)
    {
        if (character == '\r' || character == '\n')
        {
            invalid = false;
            host_line_length = 0;
            HostWrite("ERR: invalid input line\r\n");
        }
        return;
    }
    if (character == '\r' || character == '\n')
    {
        if (host_line_length > 0U)
        {
            host_line[host_line_length] = '\0';
            HandleLine(host_line);
            host_line_length = 0U;
        }
    }
    else if ((character == '\b' || character == 0x7FU) && host_line_length > 0U)
        --host_line_length;
    else if (character >= ' ' && character <= '~' &&
             host_line_length < HOST_LINE_SIZE - 1U)
        host_line[host_line_length++] = character;
    else invalid = true;
}

void HostTask(void)
{
    char character;
    if (fifo_overflow || (host_uart && host_uart->rx_restart_pending))
    {
        fifo_tail = fifo_head;
        fifo_overflow = false;
        invalid = true;
        ArmStopAll();
        MotionStop();
        HostWrite("ERR: serial receive fault, stopped\r\n");
    }
    unsigned remaining = HOST_UART_FIFO_SIZE;
    while (remaining-- && fifo_tail != fifo_head && !fifo_overflow)
    {
        character = (char)fifo[fifo_tail];
        fifo_tail =
            (uint16_t)((fifo_tail + 1U) % HOST_UART_FIFO_SIZE);
        AcceptTerminalCharacter(character);
        if (character=='\n' || character=='\r')
        {
            if (fifo_tail!=fifo_head && character=='\r' && fifo[fifo_tail]=='\n')
                fifo_tail = (uint16_t)((fifo_tail+1U)%HOST_UART_FIFO_SIZE);
            break;
        }
    }

    if (host_uart != NULL && host_uart->rx_restart_pending)
        USARTRestartReceive(host_uart);
}

void HostInit(void)
{
    TJCScreenInit(&huart6);
    fifo_head = 0U;
    fifo_tail = 0U;
    USART_Init_Config_s terminal_uart_config = {
        .recv_buff_size = HOST_UART_RX_DMA_SIZE,
        .usart_handle = &huart7,
        .module_callback = HostReceive,
    };
    host_uart = USARTRegister(&terminal_uart_config);
    HostWrite("A-board host control ready. Type help.\r\n");
}
