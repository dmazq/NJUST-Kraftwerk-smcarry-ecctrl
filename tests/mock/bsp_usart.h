#pragma once
#include <stdbool.h>
#include <stdint.h>
#define USART_TRANSFER_BLOCKING 1
typedef struct {
    uint8_t recv_buff[64];
    uint16_t recv_data_len;
    bool rx_restart_pending;
} USARTInstance;
typedef struct {
    int recv_buff_size;
    int *usart_handle;
    void (*module_callback)(void);
} USART_Init_Config_s;
USARTInstance *USARTRegister(USART_Init_Config_s *);
void USARTSend(USARTInstance *,uint8_t *,int,int);
void USARTRestartReceive(USARTInstance *);
