#ifndef TJC_SCREEN_H
#define TJC_SCREEN_H

#include "bsp_usart.h"
#include <stdbool.h>
#include <stdint.h>

bool TJCScreenInit(UART_HandleTypeDef *uart_handle);
bool TJCScreenSetText(const char *component,
                      const uint8_t *text,
                      uint16_t text_length);

#endif
