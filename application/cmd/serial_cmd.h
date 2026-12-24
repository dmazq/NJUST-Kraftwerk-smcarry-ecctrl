#pragma once
#include <stdint.h>
void HostInit(void);
void HostTask(void);
void HostWrite(const char *text);
void HostPrintf(const char *format, ...);
void HostDecimal(float value);
