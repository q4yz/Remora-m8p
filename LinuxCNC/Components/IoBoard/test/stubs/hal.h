/* PC stand-in for LinuxCNC's hal.h: pins are plain memory, found by name (node_test.cpp) */
#pragma once
#include <stdlib.h>
typedef volatile unsigned char hal_bit_t;
typedef volatile double hal_float_t;
typedef volatile int hal_s32_t;
typedef volatile unsigned int hal_u32_t;
#define HAL_IN 16
#define HAL_OUT 32
#ifdef __cplusplus
extern "C" {
#endif
int hal_init(const char* name);
int hal_exit(int id);
int hal_ready(int id);
void* hal_malloc(long size);
int hal_pin_bit_newf(int dir, hal_bit_t** pin, int id, const char* fmt, ...);
int hal_pin_float_newf(int dir, hal_float_t** pin, int id, const char* fmt, ...);
int hal_pin_s32_newf(int dir, hal_s32_t** pin, int id, const char* fmt, ...);
int hal_pin_u32_newf(int dir, hal_u32_t** pin, int id, const char* fmt, ...);
#ifdef __cplusplus
}
#endif
