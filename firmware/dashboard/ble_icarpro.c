#include "ble_icarpro.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "esp_log.h"
#include <string.h>
#include <stdio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static const char *TAG = "ICARPRO";
static const char *TARGET_NAME = "iCar Pro";
static const ble_uuid16_t SERVICE_UUID = BLE_UUID16_INIT(0xffe0);
static const ble_uuid16_t CHAR_WRITE_UUID = BLE_UUID16_INIT(0xffe1);
static const ble_uuid16_t CHAR_NOTIFY_UUID = BLE_UUID16_INIT(0xffe2);

static uint16_t conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t write_handle, notify_handle;
static bool subscribed = false;

// ELM 状态
typedef enum {
  ELM_RESET,
  ELM_WAIT_ATZ,
  ELM_WAIT_ATE0,
  ELM_WAIT_ATL0,
  ELM_WAIT_ATSP,
  ELM_RUN_PID,
} ElmState;

static ElmState elm_state = ELM_RESET;
static char rx_buf[256];
static int rx_ptr = 0;

ObdData_t g_obd_data = {0};

static void parse_elm_line(const char *line)
{
  if (strstr(line, "OK"))
  {
    switch (elm_state)
    {
      case ELM_WAIT_ATZ: elm_state = ELM_WAIT_ATE0; break;
      case ELM_WAIT_ATE0: elm_state = ELM_WAIT_ATL0; break;
      case ELM_WAIT_ATL0: elm_state = ELM_WAIT_ATSP; break;
      case ELM_WAIT_ATSP:
        g_obd_data.elm_ok = true;
        elm_state = ELM_RUN_PID;
        break;
      default: break;
    }
    return;
  }
  if (!g_obd_data.elm_ok) return;

  if (strstr(line, "41 0C"))
  {
    unsigned int a,b;
    if (sscanf(line, "41 0C %02X %02X", &a, &b) == 2)
      g_obd_data.rpm = (a * 256 + b) / 4;
  }
  else if (strstr(line, "41 0D"))
  {
    unsigned int s;
    if (sscanf(line, "41 0D %02X", &s) == 1)
      g_obd_data.speed = s;
  }
  else if (strstr(line, "41 05"))
  {
    unsigned int t;
    if (sscanf(line, "41 05 %02X", &t) == 1)
      g_obd_data.coolant_temp = t - 40;
  }
}

static void send_cmd(const char *cmd)
{
  if (conn_handle == BLE_HS_CONN_HANDLE_NONE) return;
  char tx[32];
  snprintf(tx, sizeof(tx), "%s\r", cmd);
  ble_gattc_write_flat(conn_handle, write_handle,
                       (uint8_t *)tx, strlen(tx), BLE_GATT_WRITE_FLAT, NULL, NULL);
}

static void elm_task(void *arg)
{
  vTaskDelay(pdMS_TO_TICKS(1000));
  while (1)
  {
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE)
    {
      g_obd_data.connected = false;
      g_obd_data.elm_ok = false;
      elm_state = ELM_RESET;
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    g_obd_data.connected = true;

    switch (elm_state)
    {
      case ELM_RESET:
        send_cmd("ATZ");
        elm_state = ELM_WAIT_ATZ;
        break;
      case ELM_WAIT_ATZ:
      case ELM_WAIT_ATE0:
      case ELM_WAIT_ATL0:
      case ELM_WAIT_ATSP:
        break;
      case ELM_RUN_PID:
        send_cmd("010C");
        vTaskDelay(pdMS_TO_TICKS(200));
        send_cmd("010D");
        vTaskDelay(pdMS_TO_TICKS(200));
        send_cmd("0105");
        vTaskDelay(pdMS_TO_TICKS(200));
        break;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

static int notify_cb(uint16_t conn, const struct ble_gatt_error *err,
                     struct ble_gatt_attr *attr, void *arg)
{
  if (err->status != 0) return 0;
  for (int i = 0; i < attr->om_len; i++)
  {
    char ch = ((uint8_t *)attr->om_data)[i];
    if (ch == '\r' || ch == '\n')
    {
      rx_buf[rx_ptr] = 0;
      parse_elm_line(rx_buf);
      rx_ptr = 0;
    }
    else
    {
      if (rx_ptr < (int)sizeof(rx_buf)-1) rx_buf[rx_ptr++] = ch;
    }
  }
  return 0;
}

static void subscribe_notify(void)
{
  if (subscribed) return;
  ble_gattc_write_flat(conn_handle, notify_handle + 1,
                       (uint8_t[]){0x01,0x00}, 2, BLE_GATT_WRITE_FLAT, NULL, NULL);
  subscribed = true;
}

static int service_disc_cb(uint16_t conn, const struct ble_gatt_error *err,
                            struct ble_gattc_disc *disc, void *arg)
{
  if (err->status != 0) return 0;
  if (disc->chrc.def.uuid.u16 == CHAR_WRITE_UUID.u16)
    write_handle = disc->chrc.def.val_handle;
  if (disc->chrc.def.uuid.u16 == CHAR_NOTIFY_UUID.u16)
    notify_handle = disc->chrc.def.val_handle;
  return 0;
}

static int gap_event_cb(const struct ble_gap_event *event, void *arg)
{
  if (event->type == BLE_GAP_EVENT_CONNECT)
  {
    if (event->connect.status == 0)
    {
      conn_handle = event->connect.conn_handle;
      subscribed = false;
      ESP_LOGI(TAG, "Connected to iCar Pro");
      ble_gattc_disc_all_chrc(conn_handle, 0, 0xffff, service_disc_cb, NULL);
      vTaskDelay(pdMS_TO_TICKS(200));
      subscribe_notify();
    }
    else
    {
      conn_handle = BLE_HS_CONN_HANDLE_NONE;
      ESP_LOGW(TAG, "Connect failed");
    }
  }
  else if (event->type == BLE_GAP_EVENT_DISCONNECT)
  {
    conn_handle = BLE_HS_CONN_HANDLE_NONE;
    subscribed = false;
    ESP_LOGW(TAG, "Disconnect");
  }
  return 0;
}

static int scan_cb(const struct ble_gap_event *event, void *arg)
{
  if (event->type != BLE_GAP_EVENT_ADV_REPORT) return 0;
  const struct ble_gap_adv_report *r = &event->adv_report;
  char name[32];
  int len = ble_hs_adv_parse_by_type(r->data, r->length,
                                     BLE_HS_ADV_TYPE_COMPLETE_NAME,
                                     (uint8_t *)name, sizeof(name));
  if (len > 0 && strcmp(name, TARGET_NAME) == 0)
  {
    ble_gap_disc_cancel();
    ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &r->addr, 3000, NULL, gap_event_cb, NULL);
  }
  return 0;
}

static void ble_on_reset(int reason)
{
  ESP_LOGE(TAG, "NimBLE reset %d", reason);
  conn_handle = BLE_HS_CONN_HANDLE_NONE;
}

static void ble_on_sync(void)
{
  ble_gap_disc(0, BLE_GAP_DISC_DURATION_FOREVER, NULL, scan_cb, NULL);
}

static void nimble_task(void *arg)
{
  nimble_port_run();
  vTaskDelete(NULL);
}

void ble_icarpro_start(void)
{
  nimble_port_init();
  ble_hs_cfg.sync_cb = ble_on_sync;
  ble_hs_cfg.reset_cb = ble_on_reset;
  nimble_port_freertos_init(nimble_task);
  xTaskCreate(elm_task, "elm_task", 4096, NULL, 5, NULL);
}
