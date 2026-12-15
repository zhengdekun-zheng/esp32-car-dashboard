#include "ble_icarpro.h"
#include <NimBLEDevice.h>
#include <Arduino.h>

#define TARGET_BLE_NAME "iCar Pro"
#define SERVICE_UUID    "0000ffe0-0000-1000-8000-00805f9b34fb"
#define CHAR_WRITE_UUID "0000ffe1-0000-1000-8000-00805f9b34fb"
#define CHAR_NOTIFY_UUID "0000ffe2-0000-1000-8000-00805f9b34fb"

static NimBLEClient *pClient = nullptr;
static NimBLECharacteristic *pCharWrite = nullptr;
static NimBLECharacteristic *pCharNotify = nullptr;

static bool doConnect = false;
static bool isConnected = false;
static String rxBuffer = "";

ObdData_t g_obd_data = {0};

enum ElmPhase {
  ELM_ATZ,
  ELM_ATE0,
  ELM_ATL0,
  ELM_ATSP0,
  ELM_RUN_PID
};
static ElmPhase elmPhase = ELM_ATZ;

// 通知回调，接收 ELM 返回
static void notifyCallback(NimBLECharacteristic *pChar, NimBLEClient *pClient) {
  String data = pChar->getValue();
  for (size_t i = 0; i < data.length(); i++) {
    char ch = data[i];
    if (ch == '\r' || ch == '\n') {
      if (rxBuffer.length() > 0) {
        String line = rxBuffer;
        rxBuffer = "";

        if (line.indexOf("OK") >= 0) {
          switch (elmPhase) {
            case ELM_ATZ:
              elmPhase = ELM_ATE0;
              break;
            case ELM_ATE0:
              elmPhase = ELM_ATL0;
              break;
            case ELM_ATL0:
              elmPhase = ELM_ATSP0;
              break;
            case ELM_ATSP0:
              g_obd_data.elm_ready = true;
              elmPhase = ELM_RUN_PID;
              break;
            default: break;
          }
        }

        if (g_obd_data.elm_ready) {
          // 转速 010C
          if (line.indexOf("41 0C") >= 0) {
            unsigned int a, b;
            if (sscanf(line.c_str(), "41 0C %02X %02X", &a, &b) == 2) {
              g_obd_data.rpm = (a * 256 + b) / 4;
            }
          }
          // 车速 010D
          if (line.indexOf("41 0D") >= 0) {
            unsigned int s;
            if (sscanf(line.c_str(), "41 0D %02X", &s) == 1) {
              g_obd_data.speed = s;
            }
          }
          // 水温 0105
          if (line.indexOf("41 05") >= 0) {
            unsigned int t;
            if (sscanf(line.c_str(), "41 05 %02X", &t) == 1) {
              g_obd_data.coolant_temp = t - 40;
            }
          }
        }
      }
    } else {
      rxBuffer += ch;
    }
  }
}

// 扫描回调
static void scanCallback(NimBLEAdvertisedDevice *advDevice) {
  if (advDevice->getName() == TARGET_BLE_NAME) {
    Serial.println("Found iCar Pro, stopping scan");
    NimBLEDevice::getScan()->stop();
    if (pClient) delete pClient;
    pClient = NimBLEDevice::createClient(advDevice->getAddress());
    doConnect = true;
  }
}

static void onDisconnect(NimBLEClient *pClient) {
  Serial.println("iCar Pro disconnected");
  isConnected = false;
  g_obd_data.connected = false;
  g_obd_data.elm_ready = false;
  elmPhase = ELM_ATZ;
}

static void sendElmCmd(const char *cmd) {
  if (!isConnected || !pCharWrite) return;
  String tx = String(cmd) + "\r";
  pCharWrite->writeValue(tx.c_str(), tx.length(), false);
}

static void bleClientTask(void *pvParam) {
  while (1) {
    if (doConnect && pClient) {
      doConnect = false;
      if (pClient->connect()) {
        isConnected = true;
        g_obd_data.connected = true;
        Serial.println("BLE connected to iCar Pro");

        NimBLEService *pService = pClient->getService(SERVICE_UUID);
        if (pService) {
          pCharWrite = pService->getCharacteristic(CHAR_WRITE_UUID);
          pCharNotify = pService->getCharacteristic(CHAR_NOTIFY_UUID);
          if (pCharNotify && pCharNotify->canNotify()) {
            pCharNotify->registerNotify(notifyCallback);
            pCharNotify->subscribe();
          }
        }
        pClient->setDisconnectCallback(onDisconnect);
      } else {
        Serial.println("Connect fail");
      }
    }

    if (isConnected && pCharWrite) {
      switch (elmPhase) {
        case ELM_ATZ:
          sendElmCmd("ATZ");
          break;
        case ELM_ATE0:
          sendElmCmd("ATE0");
          break;
        case ELM_ATL0:
          sendElmCmd("ATL0");
          break;
        case ELM_ATSP0:
          sendElmCmd("ATSP0");
          break;
        case ELM_RUN_PID:
          sendElmCmd("010C");
          vTaskDelay(pdMS_TO_TICKS(200));
          sendElmCmd("010D");
          vTaskDelay(pdMS_TO_TICKS(200));
          sendElmCmd("0105");
          vTaskDelay(pdMS_TO_TICKS(200));
          break;
      }
    }

    // 断开后重新扫描
    if (!isConnected) {
      Serial.println("Scan for iCar Pro...");
      NimBLEDevice::getScan()->start(5, false);
      vTaskDelay(pdMS_TO_TICKS(1000));
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

void ble_icarpro_start(void) {
  NimBLEDevice::init("ESP32_DASH");
  NimBLEScan *pScan = NimBLEDevice::getScan();
  pScan->setAdvertisedDeviceCallbacks(scanCallback);
  pScan->setActiveScan(true);
  xTaskCreate(bleClientTask, "ble_icar", 4096, NULL, 5, NULL);
}
