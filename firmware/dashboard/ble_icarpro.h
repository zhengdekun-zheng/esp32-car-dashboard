#pragma once
#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

typedef struct {
  int rpm;
  int speed;
  int coolant_temp;
  bool connected;
  bool elm_ready;
} ObdData_t;

extern ObdData_t g_obd_data;

void ble_icarpro_start(void);

#ifdef __cplusplus
}
#endif
