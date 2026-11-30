#include "display/tjc_screen.h"
#include <string.h>

#define TJC_SCREEN_COMMAND_BUFFER_SIZE 64U

static UART_HandleTypeDef *screen_uart;

bool TJCScreenInit(UART_HandleTypeDef *uart_handle)
{
    if (screen_uart != NULL)
        return true;
    if (uart_handle == NULL)
        return false;

    screen_uart = uart_handle;
    return true;
}

bool TJCScreenSetText(const char *component,
                      const uint8_t *text,
                      uint16_t text_length)
{
    if (screen_uart == NULL || component == NULL || text == NULL)
        return false;

    static const uint8_t suffix[] = {'"', 0xFFU, 0xFFU, 0xFFU};
    const char property[] = ".txt=\"";
    uint16_t component_length = (uint16_t)strlen(component);
    uint16_t property_length = (uint16_t)(sizeof(property) - 1U);
    uint16_t command_length = component_length + property_length +
                              text_length + (uint16_t)sizeof(suffix);
    if (command_length > TJC_SCREEN_COMMAND_BUFFER_SIZE)
        return false;

    uint8_t command[TJC_SCREEN_COMMAND_BUFFER_SIZE];
    uint16_t offset = 0U;
    memcpy(&command[offset], component, component_length);
    offset += component_length;
    memcpy(&command[offset], property, property_length);
    offset += property_length;
    memcpy(&command[offset], text, text_length);
    offset += text_length;
    memcpy(&command[offset], suffix, sizeof(suffix));

    return HAL_UART_Transmit(screen_uart, command, command_length, 100U) == HAL_OK;
}
