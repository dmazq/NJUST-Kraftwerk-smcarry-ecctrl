#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#define CAN_ID_EXT 1
typedef int CAN_HandleTypeDef;
extern CAN_HandleTypeDef hcan2;
uint32_t HAL_GetTick(void);
typedef struct {
    struct { uint32_t ExtId,DLC; } txconf;
    uint8_t tx_buff[8],rx_buff[8],rx_len;
    void *id;
} CANInstance;
typedef struct {
    CAN_HandleTypeDef *can_handle;
    uint32_t tx_id,rx_id,rx_id_mask,id_type;
    void (*can_module_callback)(CANInstance*);
    void *id;
} CAN_Init_Config_s;
CANInstance *CANRegister(CAN_Init_Config_s *);
int CANTransmit(CANInstance *, int);
