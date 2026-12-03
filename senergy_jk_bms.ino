#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEClient.h>
#include <time.h>
#include "driver/twai.h"

// ================= CẤU HÌNH WIFI & AP DỰ PHÒNG =================
const char* WIFI_SSID = "TUAN BIEN";
const char* WIFI_PASS = "76767676";

const char* AP_SSID   = "ESP32-SENERGY-AP";
const char* AP_PASS   = "12345678";

const char* NTP_SERVER = "vn.pool.ntp.org";
const long  GMT_OFFSET_SEC = 7 * 3600;
const int   DAYLIGHT_OFFSET_SEC = 0;

// ================= CẤU HÌNH CHÂN GIAO TIẾP =================
#define CAN_TX_PIN GPIO_NUM_21
#define CAN_RX_PIN GPIO_NUM_22

#define INV_RX_PIN 16
#define INV_TX_PIN 17
#define INV_BAUD   9600
#define INV_SLAVE_ID 1
#define INV_REG_SET_EXPORT_W 0x0100 // Đổi đúng thanh ghi nếu Senergy của bạn dùng địa chỉ khác

#define BMS_RX_PIN 25
#define BMS_TX_PIN 26
#define BMS_BAUD   115200

// Địa chỉ MAC BLE JK BMS của bạn
static const char* JK_BMS_MAC = "c8:47:8c:10:79:7a";

// UUID phổ biến trên JK BMS BLE
static BLEUUID JK_SERVICE_UUID("0000ffe0-0000-1000-8000-00805f9b34fb");
static BLEUUID JK_NOTIFY_UUID("0000ffe1-0000-1000-8000-00805f9b34fb");

WebServer server(80);
HardwareSerial BmsSerial(1);
Preferences prefs;

// ================= TRẠNG THÁI HỆ THỐNG =================
float invPvPowerW = 0.0;
float invGridPowerW = 0.0;
float invLoadPowerW = 0.0;
float invBatVoltageV = 0.0;
float invBatCurrentA = 0.0;
int   invSocPct = 0;

int   gridTiePowerW = 1000;
int   maxExportPowerW = 1500;
int   activeDischargePowerW = 1000;
float chargeVoltageV = 28.4;
float maxChargeCurrentA = 60.0;
float dischargeCutoffV = 23.2; // ~2.90V/cell x 8S

// Lịch xả 1: 18:00 - 21:30, xả 1500W
bool  sched1Enabled = true;
int   sched1StartMin = 18 * 60;
int   sched1EndMin   = 21 * 60 + 30;
int   sched1PowerW   = 1500;

// Lịch xả 2: 21:30 - 23:30, xả 900W
bool  sched2Enabled = true;
int   sched2StartMin = 21 * 60 + 30;
int   sched2EndMin   = 23 * 60 + 30;
int   sched2PowerW   = 900;

bool  canReady = false;
unsigned long canTxCount = 0;
unsigned long modbusOkCount = 0;
unsigned long modbusErrCount = 0;

// ================= THỐNG KÊ THU / PHÁT / ĐẨY THEO NGÀY (kWh) =================
float dailyThuKwh = 0.0f;
float dailyPhatKwh = 0.0f;
float dailyDayKwh = 0.0f;
int   currentDayKey = -1;
unsigned long lastEnergyTickMs = 0;
unsigned long lastPrefsSaveMs = 0;

// ================= TRẠNG THÁI JK BMS (UART GPS + BLE) =================
float bmsVoltageV = 0.0;
float bmsCurrentA = 0.0;
int   bmsSocPct = 0;
float bmsCellMinV = 0.0;
float bmsCellMaxV = 0.0;
bool  bmsOnline = false;
String bmsSource = "Chưa có";
unsigned long bmsFrameCount = 0;
unsigned long lastBmsFrameMs = 0;

uint8_t bmsRxBuf[512];
int bmsRxIdx = 0;
unsigned long lastBmsPollMs = 0;
unsigned long lastCanSendMs = 0;
unsigned long lastModbusPollMs = 0;

// ================= BIẾN BLE JK BMS =================
bool bleEnabled = true;
bool bleConnected = false;
bool bleDoConnect = false;
unsigned long lastBleScanMs = 0;
BLEAdvertisedDevice* bleTargetDevice = nullptr;
BLERemoteCharacteristic* bleNotifyChar = nullptr;

// ================= HÀM PHỤ TRỢ =================
String formatMinutes(int mins) {
  mins = ((mins % 1440) + 1440) % 1440;
  char buf[6];
  snprintf(buf, sizeof(buf), "%02d:%02d", mins / 60, mins % 60);
  return String(buf);
}

int parseTimeToMinutes(const String& s) {
  int colon = s.indexOf(':');
  if (colon < 0) return 0;
  int h = s.substring(0, colon).toInt();
  int m = s.substring(colon + 1).toInt();
  h = constrain(h, 0, 23);
  m = constrain(m, 0, 59);
  return h * 60 + m;
}

uint16_t modbusCRC(const uint8_t* buf, uint8_t len) {
  uint16_t crc = 0xFFFF;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}

uint8_t jkChecksum(const uint8_t* data, int len) {
  uint8_t sum = 0;
  for (int i = 0; i < len; i++) sum += data[i];
  return sum;
}

// ================= LƯU & RESET THỐNG KÊ THEO NGÀY =================
void saveDailyStats(bool force = false) {
  unsigned long now = millis();
  if (!force && (now - lastPrefsSaveMs < 30000UL)) return;
  lastPrefsSaveMs = now;

  prefs.putInt("dayKey", currentDayKey);
  prefs.putFloat("thu", dailyThuKwh);
  prefs.putFloat("phat", dailyPhatKwh);
  prefs.putFloat("day", dailyDayKwh);
}

void resetDailyStats(int newDayKey) {
  currentDayKey = newDayKey;
  dailyThuKwh = 0.0f;
  dailyPhatKwh = 0.0f;
  dailyDayKwh = 0.0f;
  saveDailyStats(true);
}

void updateDailyEnergy() {
  unsigned long now = millis();
  if (lastEnergyTickMs == 0) {
    lastEnergyTickMs = now;
    return;
  }
  float dtHours = (now - lastEnergyTickMs) / 3600000.0f;
  lastEnergyTickMs = now;
  if (dtHours <= 0.0f || dtHours > 0.1f) return;

  struct tm timeinfo;
  if (getLocalTime(&timeinfo, 5)) {
    int todayKey = (timeinfo.tm_year + 1900) * 10000 + (timeinfo.tm_mon + 1) * 100 + timeinfo.tm_mday;
    if (currentDayKey != -1 && todayKey != currentDayKey) {
      resetDailyStats(todayKey);
    } else if (currentDayKey == -1) {
      currentDayKey = todayKey;
    }
  }

  float pvW = max(0.0f, invPvPowerW);
  float batChargeW = (bmsCurrentA > 0.0f && bmsVoltageV > 10.0f) ? (bmsCurrentA * bmsVoltageV) : 0.0f;
  float thuW = max(pvW, batChargeW);

  float phatW = max(0.0f, invGridPowerW);

  float dayW = 0.0f;
  if (bmsCurrentA < 0.0f && bmsVoltageV > 10.0f) {
    dayW = fabsf(bmsCurrentA) * bmsVoltageV;
  } else if (invBatCurrentA < 0.0f && invBatVoltageV > 10.0f) {
    dayW = fabsf(invBatCurrentA) * invBatVoltageV;
  }

  dailyThuKwh  += (thuW * dtHours) / 1000.0f;
  dailyPhatKwh += (phatW * dtHours) / 1000.0f;
  dailyDayKwh  += (dayW * dtHours) / 1000.0f;

  saveDailyStats(false);
}

// ================= PHÂN TÍCH KHUNG DỮ LIỆU JK BMS =================
void parseJkBmsFrame(const uint8_t* frame, int len, const char* srcLabel) {
  if (len < 20 || frame[0] != 0x4E || frame[1] != 0x57) return;

  uint16_t frameLen = ((uint16_t)frame[2] << 8) | frame[3];
  int totalExpected = (int)frameLen + 4;
  if (totalExpected > len || totalExpected < 20) return;

  int idx = 11;
  float minCell = 99.0f;
  float maxCell = 0.0f;
  bool foundCell = false;

  while (idx + 2 < totalExpected - 1) {
    uint8_t id = frame[idx];
    if (id == 0x79 && idx + 2 < totalExpected - 1) {
      uint16_t rawV = ((uint16_t)frame[idx + 1] << 8) | frame[idx + 2];
      bmsVoltageV = rawV * 0.01f;
      idx += 3;
    } else if (id == 0x80 && idx + 2 < totalExpected - 1) {
      uint16_t rawI = ((uint16_t)frame[idx + 1] << 8) | frame[idx + 2];
      int16_t signedI = (rawI & 0x8000) ? -(int16_t)(rawI & 0x7FFF) : (int16_t)rawI;
      bmsCurrentA = signedI * 0.01f;
      idx += 3;
    } else if (id == 0x85 && idx + 1 < totalExpected - 1) {
      bmsSocPct = constrain((int)frame[idx + 1], 0, 100);
      idx += 2;
    } else if (id == 0x01 && idx + 3 < totalExpected - 1) {
      int cellCnt = frame[idx + 1];
      int p = idx + 2;
      for (int c = 0; c < cellCnt && p + 2 < totalExpected - 1; c++) {
        uint16_t mv = ((uint16_t)frame[p + 1] << 8) | frame[p + 2];
        float cv = mv / 1000.0f;
        if (cv > 1.5f && cv < 4.5f) {
          if (cv < minCell) minCell = cv;
          if (cv > maxCell) maxCell = cv;
          foundCell = true;
        }
        p += 3;
      }
      idx = p;
    } else {
      idx++;
    }
  }

  if (foundCell) {
    bmsCellMinV = minCell;
    bmsCellMaxV = maxCell;
  }

  if (bmsVoltageV > 10.0f && bmsVoltageV < 100.0f) {
    invBatVoltageV = bmsVoltageV;
    invBatCurrentA = bmsCurrentA;
    invSocPct = bmsSocPct;
  }

  bmsSource = String(srcLabel);
  bmsFrameCount++;
  lastBmsFrameMs = millis();
  bmsOnline = true;
}

// ================= GỬI LỆNH & ĐỌC JK BMS QUA CỔNG GPS UART =================
void requestJkBmsStatus() {
  uint8_t req[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x68, 0x00, 0x00, 0x01, 0x00
  };
  req[20] = jkChecksum(req, 20);
  BmsSerial.write(req, sizeof(req));
}

void pollJkBmsSerial() {
  while (BmsSerial.available() > 0) {
    uint8_t b = (uint8_t)BmsSerial.read();
    if (bmsRxIdx == 0 && b != 0x4E) continue;
    if (bmsRxIdx == 1 && b != 0x57) {
      bmsRxIdx = 0;
      continue;
    }
    bmsRxBuf[bmsRxIdx++] = b;
    if (bmsRxIdx >= (int)sizeof(bmsRxBuf)) {
      bmsRxIdx = 0;
    }

    if (bmsRxIdx >= 4) {
      uint16_t payloadLen = ((uint16_t)bmsRxBuf[2] << 8) | bmsRxBuf[3];
      int fullLen = (int)payloadLen + 4;
      if (fullLen > 0 && fullLen <= (int)sizeof(bmsRxBuf) && bmsRxIdx >= fullLen) {
        parseJkBmsFrame(bmsRxBuf, fullLen, "GPS UART");
        bmsRxIdx = 0;
      }
    }
  }

  if (bmsOnline && (millis() - lastBmsFrameMs > 15000UL)) {
    bmsOnline = false;
    bmsSource = "Mất tín hiệu";
  }
}

// ================= HỖ TRỢ ĐỌC JK BMS QUA BLE (ĐÃ GÁN MAC) =================
static void bleNotifyCallback(BLERemoteCharacteristic*, uint8_t* pData, size_t length, bool) {
  if (pData && length >= 20) {
    parseJkBmsFrame(pData, (int)length, "BLE");
  }
}

class JkBleScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) {
    String addr = advertisedDevice.getAddress().toString().c_str();
    addr.toLowerCase();
    String targetMac = String(JK_BMS_MAC);
    targetMac.toLowerCase();

    String devName = advertisedDevice.getName().c_str();
    String upper = devName;
    upper.toUpperCase();

    bool matchMac = (addr == targetMac);
    bool matchService = advertisedDevice.haveServiceUUID() && advertisedDevice.isAdvertisingService(JK_SERVICE_UUID);
    bool matchName = upper.indexOf("JK") >= 0 || upper.indexOf("BMS") >= 0;

    if (matchMac || matchService || matchName) {
      BLEDevice::getScan()->stop();
      bleTargetDevice = new BLEAdvertisedDevice(advertisedDevice);
      bleDoConnect = true;
    }
  }
};

void initBleBms() {
  if (!bleEnabled) return;
  BLEDevice::init("ESP32-SENERGY-BMS");
  BLEScan* pScan = BLEDevice::getScan();
  pScan->setAdvertisedDeviceCallbacks(new JkBleScanCallbacks());
  pScan->setActiveScan(true);
  pScan->setInterval(1349);
  pScan->setWindow(449);
}

void pollBleBms() {
  if (!bleEnabled) return;

  if (bleDoConnect && bleTargetDevice != nullptr) {
    bleDoConnect = false;
    BLEClient* pClient = BLEDevice::createClient();
    if (pClient->connect(bleTargetDevice)) {
      BLERemoteService* pSvc = pClient->getService(JK_SERVICE_UUID);
      if (pSvc != nullptr) {
        bleNotifyChar = pSvc->getCharacteristic(JK_NOTIFY_UUID);
        if (bleNotifyChar != nullptr && bleNotifyChar->canNotify()) {
          bleNotifyChar->registerForNotify(bleNotifyCallback);
          bleConnected = true;
        }
      }
    }
    if (!bleConnected) {
      pClient->disconnect();
    }
  }

  if (!bleConnected && (millis() - lastBleScanMs > 12000UL)) {
    lastBleScanMs = millis();
    BLEDevice::getScan()->start(3, false);
  }
}

// ================= KHỞI TẠO CAN 500KBPS =================
void initCanBus() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK &&
      twai_start() == ESP_OK) {
    canReady = true;
  } else {
    canReady = false;
  }
}

void sendCanBmsTelemetry() {
  if (!canReady) return;

  uint16_t vRaw = (uint16_t)constrain((int)roundf(chargeVoltageV * 10.0f), 0, 1000);
  int16_t  iRaw = (int16_t)constrain((int)roundf(maxChargeCurrentA * 10.0f), -3000, 3000);
  uint16_t socRaw = (uint16_t)constrain(bmsOnline ? bmsSocPct : invSocPct, 0, 100);

  twai_message_t msg;
  memset(&msg, 0, sizeof(msg));
  msg.identifier = 0x351;
  msg.extd = 0;
  msg.data_length_code = 8;
  msg.data[0] = vRaw & 0xFF;
  msg.data[1] = (vRaw >> 8) & 0xFF;
  msg.data[2] = iRaw & 0xFF;
  msg.data[3] = (iRaw >> 8) & 0xFF;
  if (twai_transmit(&msg, pdMS_TO_TICKS(10)) == ESP_OK) canTxCount++;

  memset(&msg, 0, sizeof(msg));
  msg.identifier = 0x355;
  msg.extd = 0;
  msg.data_length_code = 8;
  msg.data[0] = socRaw & 0xFF;
  msg.data[1] = (socRaw >> 8) & 0xFF;
  msg.data[2] = 100;
  if (twai_transmit(&msg, pdMS_TO_TICKS(10)) == ESP_OK) canTxCount++;
}

// ================= MODBUS RTU BIẾN TẦN =================
void writeInverterPowerW(int watts) {
  uint16_t val = (uint16_t)constrain(watts, 0, 4000);
  uint8_t frame[8] = {
    INV_SLAVE_ID,
    0x06,
    (uint8_t)((INV_REG_SET_EXPORT_W >> 8) & 0xFF),
    (uint8_t)(INV_REG_SET_EXPORT_W & 0xFF),
    (uint8_t)((val >> 8) & 0xFF),
    (uint8_t)(val & 0xFF),
    0x00,
    0x00
  };
  uint16_t crc = modbusCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = (crc >> 8) & 0xFF;

  while (Serial2.available()) Serial2.read();
  Serial2.write(frame, sizeof(frame));
  Serial2.flush();
}

void pollInverterModbus() {
  uint8_t frame[8] = {INV_SLAVE_ID, 0x03, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00};
  uint16_t crc = modbusCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = (crc >> 8) & 0xFF;

  while (Serial2.available()) Serial2.read();
  Serial2.write(frame, sizeof(frame));
  Serial2.flush();

  unsigned long startWait = millis();
  uint8_t resp[32];
  int idx = 0;
  while (millis() - startWait < 120) {
    while (Serial2.available()) {
      if (idx < (int)sizeof(resp)) resp[idx++] = Serial2.read();
      else Serial2.read();
    }
    if (idx >= 13) break;
    delay(2);
  }

  if (idx >= 13 && resp[0] == INV_SLAVE_ID && resp[1] == 0x03) {
    uint16_t recvCrc = ((uint16_t)resp[idx - 1] << 8) | resp[idx - 2];
    if (recvCrc == modbusCRC(resp, idx - 2)) {
      invPvPowerW   = ((uint16_t)resp[3] << 8) | resp[4];
      invGridPowerW = (int16_t)(((uint16_t)resp[5] << 8) | resp[6]);
      invLoadPowerW = ((uint16_t)resp[7] << 8) | resp[8];
      if (!bmsOnline) {
        float rawBatV = (((uint16_t)resp[9] << 8) | resp[10]) * 0.1f;
        if (rawBatV > 10.0f) invBatVoltageV = rawBatV;
      }
      modbusOkCount++;
      return;
    }
  }
  modbusErrCount++;
}

// ================= LỊCH XẢ TỰ ĐỘNG THEO NTP =================
void applyScheduledDischarge() {
  int targetW = gridTiePowerW;

  // Bảo vệ khi áp pin 8S chạm hoặc thấp hơn ngưỡng ngắt xả cài đặt
  if (invBatVoltageV > 10.0f && invBatVoltageV <= dischargeCutoffV) {
    targetW = 0;
  } else {
    struct tm timeinfo;
    if (getLocalTime(&timeinfo, 10)) {
      int nowMin = timeinfo.tm_hour * 60 + timeinfo.tm_min;

      auto inWindow = [&](int startM, int endM) -> bool {
        if (startM == endM) return false;
        if (startM < endM) return (nowMin >= startM && nowMin < endM);
        return (nowMin >= startM || nowMin < endM);
      };

      if (sched1Enabled && inWindow(sched1StartMin, sched1EndMin)) {
        targetW = sched1PowerW;
      } else if (sched2Enabled && inWindow(sched2StartMin, sched2EndMin)) {
        targetW = sched2PowerW;
      }
    }
  }

  if (targetW != activeDischargePowerW) {
    activeDischargePowerW = targetW;
    writeInverterPowerW(activeDischargePowerW);
  }
}

// ================= GIAO DIỆN WEB HIỆN ĐẠI & ĐẸP MẮT =================
String buildHtmlPage() {
  struct tm timeinfo;
  char timeStr[16] = "--:--:--";
  if (getLocalTime(&timeinfo, 10)) {
    snprintf(timeStr, sizeof(timeStr), "%02d:%02d:%02d", timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
  }

  bool staOk = (WiFi.status() == WL_CONNECTED);
  String staBadge = staOk
    ? ("<span class='pill pill-ok'>STA: " + WiFi.localIP().toString() + "</span>")
    : "<span class='pill pill-warn'>STA: Chưa nối router</span>";
  String apBadge = "<span class='pill pill-info'>AP: " + WiFi.softAPIP().toString() + "</span>";
  String bmsBadge = bmsOnline
    ? ("<span class='pill pill-ok'>BMS: " + bmsSource + "</span>")
    : "<span class='pill pill-err'>BMS Offline</span>";

  int socShown = constrain(invSocPct, 0, 100);
  String cellDiffStr = (bmsOnline && bmsCellMaxV >= bmsCellMinV && bmsCellMinV > 1.0f)
    ? (String((bmsCellMaxV - bmsCellMinV) * 1000.0f, 0) + " mV")
    : "-- mV";

  String html = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Senergy 4kW + JK BMS 8S</title>
<style>
:root{
  --bg:#0b1120;
  --card:#131c31;
  --card-2:#1a2642;
  --border:#263659;
  --text:#f1f5f9;
  --muted:#94a3b8;
  --accent:#38bdf8;
  --ok:#10b981;
  --warn:#f59e0b;
  --err:#ef4444;
}
*{box-sizing:border-box}
body{
  margin:0;
  padding:14px;
  font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,Arial,sans-serif;
  background:radial-gradient(circle at top,#172544 0%,var(--bg) 55%);
  color:var(--text);
  line-height:1.45;
}
.wrap{max-width:680px;margin:0 auto}
.hero{
  background:linear-gradient(135deg,#17294b 0%,#121d34 100%);
  border:1px solid var(--border);
  border-radius:16px;
  padding:16px;
  margin-bottom:14px;
  box-shadow:0 10px 25px rgba(0,0,0,.28);
}
.hero-top{display:flex;justify-content:space-between;align-items:flex-start;gap:10px;flex-wrap:wrap}
.title{margin:0;font-size:19px;font-weight:700;color:#fff}
.sub{font-size:12px;color:var(--muted);margin-top:3px}
.clock{
  background:var(--card);
  border:1px solid var(--border);
  padding:6px 11px;
  border-radius:10px;
  font-size:13px;
  font-weight:700;
  color:var(--accent);
}
.badges{display:flex;flex-wrap:wrap;gap:6px;margin-top:12px}
.pill{
  font-size:11.5px;
  font-weight:600;
  padding:4px 10px;
  border-radius:999px;
  border:1px solid transparent;
}
.pill-ok{background:rgba(16,185,129,.14);color:#34d399;border-color:rgba(16,185,129,.35)}
.pill-warn{background:rgba(245,158,11,.14);color:#fbbf24;border-color:rgba(245,158,11,.35)}
.pill-err{background:rgba(239,68,68,.14);color:#f87171;border-color:rgba(239,68,68,.35)}
.pill-info{background:rgba(56,189,248,.14);color:#7dd3fc;border-color:rgba(56,189,248,.35)}
.card{
  background:var(--card);
  border:1px solid var(--border);
  border-radius:16px;
  padding:16px;
  margin-bottom:14px;
  box-shadow:0 8px 20px rgba(0,0,0,.2);
}
.sec-title{
  margin:0 0 12px 0;
  font-size:14px;
  font-weight:700;
  text-transform:uppercase;
  letter-spacing:.6px;
  color:var(--accent);
  display:flex;
  align-items:center;
  justify-content:space-between;
}
.grid-3{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}
.grid-2{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}
@media(max-width:520px){
  .grid-3{grid-template-columns:1fr}
  .grid-2{grid-template-columns:1fr}
}
.metric{
  background:var(--card-2);
  border:1px solid var(--border);
  border-radius:12px;
  padding:12px;
}
.m-lbl{font-size:11.5px;color:var(--muted);margin-bottom:4px}
.m-val{font-size:18px;font-weight:700;color:#fff}
.m-sub{font-size:11px;color:var(--muted);margin-top:3px}
.soc-box{
  margin-top:12px;
  background:var(--card-2);
  border:1px solid var(--border);
  border-radius:12px;
  padding:12px;
}
.soc-head{display:flex;justify-content:space-between;font-size:12.5px;margin-bottom:7px}
.bar-bg{height:10px;background:#0b1120;border-radius:999px;overflow:hidden;border:1px solid var(--border)}
.bar-fill{
  height:100%;
  width:)rawliteral" + String(socShown) + R"rawliteral(%;
  background:linear-gradient(90deg,#0ea5e9,#10b981);
  border-radius:999px;
}
.field{margin-top:10px}
label{display:block;font-size:12.5px;color:#cbd5e1;margin-bottom:5px;font-weight:500}
input[type="number"],input[type="time"],input[type="file"]{
  width:100%;
  padding:10px 11px;
  border-radius:10px;
  border:1px solid var(--border);
  background:#0c1426;
  color:#fff;
  font-size:14px;
}
input:focus{outline:none;border-color:var(--accent)}
.sched-box{
  background:var(--card-2);
  border:1px solid var(--border);
  border-radius:12px;
  padding:12px;
  margin-top:12px;
}
.chk-row{display:flex;align-items:center;gap:8px;margin-bottom:8px}
.chk-row input{width:17px;height:17px;accent-color:var(--accent);margin:0}
.chk-row label{margin:0;font-weight:700;color:#fff;font-size:13.5px}
.btn{
  width:100%;
  margin-top:14px;
  padding:12px 14px;
  border:none;
  border-radius:12px;
  font-size:14.5px;
  font-weight:700;
  color:#fff;
  background:linear-gradient(135deg,#0284c7,#0ea5e9);
  cursor:pointer;
}
.btn-ota{background:linear-gradient(135deg,#059669,#10b981)}
.btn-sm{
  display:inline-block;
  margin-top:10px;
  padding:8px 12px;
  border:1px solid var(--border);
  border-radius:10px;
  background:var(--card-2);
  color:#e2e8f0;
  font-size:12.5px;
  font-weight:600;
  cursor:pointer;
}
.foot-note{font-size:11.5px;color:var(--muted);margin-top:8px}
</style>
</head>
<body>
<div class="wrap">
  <div class="hero">
    <div class="hero-top">
      <div>
        <h1 class="title">SENERGY 4kW &bull; JK BMS 8S</h1>
        <div class="sub">Mức xả đang áp dụng: <b>)rawliteral" + String(activeDischargePowerW) + R"rawliteral( W</b> &bull; MAC: <b>C8:47:8C:10:79:7A</b></div>
      </div>
      <div class="clock">)rawliteral" + String(timeStr) + R"rawliteral(</div>
    </div>
    <div class="badges">
      )rawliteral" + staBadge + apBadge + bmsBadge + R"rawliteral(
      <span class="pill pill-info">Khung BMS: )rawliteral" + String(bmsFrameCount) + R"rawliteral(</span>
    </div>
  </div>

  <div class="card">
    <div class="sec-title"><span>Thu / Phát / Đẩy theo ngày</span><span>Tự reset 00:00</span></div>
    <div class="grid-3">
      <div class="metric">
        <div class="m-lbl">Thu ngày</div>
        <div class="m-val">)rawliteral" + String(dailyThuKwh, 2) + R"rawliteral( kWh</div>
        <div class="m-sub">PV &amp; năng lượng sạc</div>
      </div>
      <div class="metric">
        <div class="m-lbl">Phát ngày</div>
        <div class="m-val">)rawliteral" + String(dailyPhatKwh, 2) + R"rawliteral( kWh</div>
        <div class="m-sub">Phát / xuất lưới</div>
      </div>
      <div class="metric">
        <div class="m-lbl">Đẩy ngày</div>
        <div class="m-val">)rawliteral" + String(dailyDayKwh, 2) + R"rawliteral( kWh</div>
        <div class="m-sub">Xả / đẩy từ ắc quy</div>
      </div>
    </div>
    <form method="POST" action="/reset-daily">
      <button type="submit" class="btn-sm">Đặt lại thống kê ngày</button>
    </form>
  </div>

  <div class="card">
    <div class="sec-title"><span>Công suất thời gian thực</span><span>Modbus RTU</span></div>
    <div class="grid-3">
      <div class="metric">
        <div class="m-lbl">Công suất PV</div>
        <div class="m-val">)rawliteral" + String((int)invPvPowerW) + R"rawliteral( W</div>
        <div class="m-sub">Tấm pin mặt trời</div>
      </div>
      <div class="metric">
        <div class="m-lbl">Công suất Lưới</div>
        <div class="m-val">)rawliteral" + String((int)invGridPowerW) + R"rawliteral( W</div>
        <div class="m-sub">Nhập / Xuất lưới</div>
      </div>
      <div class="metric">
        <div class="m-lbl">Công suất Tải</div>
        <div class="m-val">)rawliteral" + String((int)invLoadPowerW) + R"rawliteral( W</div>
        <div class="m-sub">Tiêu thụ thực tế</div>
      </div>
    </div>
  </div>

  <div class="card">
    <div class="sec-title"><span>Ắc quy LiFePO4 8S</span><span>CAN 500kbps</span></div>
    <div class="grid-2">
      <div class="metric">
        <div class="m-lbl">Điện áp &amp; Dòng Pin</div>
        <div class="m-val">)rawliteral" + String(invBatVoltageV, 2) + " V / " + String(invBatCurrentA, 1) + R"rawliteral( A</div>
        <div class="m-sub">Dương: sạc &bull; Âm: xả</div>
      </div>
      <div class="metric">
        <div class="m-lbl">Cell Min - Max (Chênh lệch)</div>
        <div class="m-val">)rawliteral" + (bmsOnline ? (String(bmsCellMinV, 3) + "V - " + String(bmsCellMaxV, 3) + "V") : "--V - --V") + R"rawliteral(</div>
        <div class="m-sub">Độ lệch: )rawliteral" + cellDiffStr + " &bull; CAN TX: " + String(canTxCount) + R"rawliteral(</div>
      </div>
    </div>
    <div class="soc-box">
      <div class="soc-head">
        <span>Dung lượng pin (SOC)</span>
        <b>)rawliteral" + String(socShown) + R"rawliteral(%</b>
      </div>
      <div class="bar-bg"><div class="bar-fill"></div></div>
      <div class="m-sub" style="margin-top:6px">RS485 thành công: )rawliteral" + String(modbusOkCount) + " &bull; Lỗi: " + String(modbusErrCount) + R"rawliteral(</div>
    </div>
  </div>

  <form class="card" method="POST" action="/save">
    <div class="sec-title"><span>Thông số Sạc / Xả &amp; Lịch Xả</span><span>NTP</span></div>
    <div class="grid-2">
      <div class="field">
        <label>Mức xả mặc định ngoài lịch (W)</label>
        <input type="number" name="gridTie" value=")rawliteral" + String(gridTiePowerW) + R"rawliteral(">
      </div>
      <div class="field">
        <label>Phát lên lưới tối đa (W)</label>
        <input type="number" name="maxExport" value=")rawliteral" + String(maxExportPowerW) + R"rawliteral(">
      </div>
      <div class="field">
        <label>Điện áp sạc đầy 8S (V)</label>
        <input type="number" step="0.1" name="chgV" value=")rawliteral" + String(chargeVoltageV, 1) + R"rawliteral(">
      </div>
      <div class="field">
        <label>Dòng sạc tối đa (A)</label>
        <input type="number" step="0.5" name="chgA" value=")rawliteral" + String(maxChargeCurrentA, 1) + R"rawliteral(">
      </div>
    </div>
    <div class="field">
      <label>Ngưỡng ngắt xả thấp 8S (V)</label>
      <input type="number" step="0.1" name="disV" value=")rawliteral" + String(dischargeCutoffV, 1) + R"rawliteral(">
    </div>

    <div class="sched-box">
      <div class="chk-row">
        <input type="checkbox" id="s1En" name="s1En" )rawliteral" + String(sched1Enabled ? "checked" : "") + R"rawliteral(>
        <label for="s1En">Lịch xả 1 (Giờ cao điểm / tối đầu)</label>
      </div>
      <div class="grid-2">
        <div><label>Bắt đầu</label><input type="time" name="s1Start" value=")rawliteral" + formatMinutes(sched1StartMin) + R"rawliteral("></div>
        <div><label>Kết thúc</label><input type="time" name="s1End" value=")rawliteral" + formatMinutes(sched1EndMin) + R"rawliteral("></div>
      </div>
      <div class="field"><label>Công suất xả Lịch 1 (W)</label><input type="number" name="s1Pwr" value=")rawliteral" + String(sched1PowerW) + R"rawliteral("></div>
    </div>

    <div class="sched-box">
      <div class="chk-row">
        <input type="checkbox" id="s2En" name="s2En" )rawliteral" + String(sched2Enabled ? "checked" : "") + R"rawliteral(>
        <label for="s2En">Lịch xả 2 (Tối muộn dự phòng)</label>
      </div>
      <div class="grid-2">
        <div><label>Bắt đầu</label><input type="time" name="s2Start" value=")rawliteral" + formatMinutes(sched2StartMin) + R"rawliteral("></div>
        <div><label>Kết thúc</label><input type="time" name="s2End" value=")rawliteral" + formatMinutes(sched2EndMin) + R"rawliteral("></div>
      </div>
      <div class="field"><label>Công suất xả Lịch 2 (W)</label><input type="number" name="s2Pwr" value=")rawliteral" + String(sched2PowerW) + R"rawliteral("></div>
    </div>

    <button type="submit" class="btn">Lưu cấu hình</button>
  </form>

  <form class="card" method="POST" action="/update" enctype="multipart/form-data">
    <div class="sec-title"><span>Cập nhật Firmware OTA</span><span>Qua Wi-Fi</span></div>
    <div class="field">
      <label>Chọn file <code>.ino.bin</code> mới nhất</label>
      <input type="file" name="firmware" accept=".bin" required>
    </div>
    <div class="foot-note">Chỉ chọn 1 file ứng dụng <code>.ino.bin</code> (không chọn <code>bootloader.bin</code> hay <code>partitions.bin</code>).</div>
    <button type="submit" class="btn btn-ota">Nạp OTA ngay</button>
  </form>
</div>
</body>
</html>
)rawliteral";
  return html;
}

void handleRoot() {
  server.send(200, "text/html", buildHtmlPage());
}

void handleSave() {
  if (server.hasArg("gridTie")) gridTiePowerW = server.arg("gridTie").toInt();
  if (server.hasArg("maxExport")) maxExportPowerW = server.arg("maxExport").toInt();
  if (server.hasArg("chgV")) chargeVoltageV = server.arg("chgV").toFloat();
  if (server.hasArg("chgA")) maxChargeCurrentA = server.arg("chgA").toFloat();
  if (server.hasArg("disV")) dischargeCutoffV = server.arg("disV").toFloat();

  sched1Enabled = server.hasArg("s1En");
  if (server.hasArg("s1Start")) sched1StartMin = parseTimeToMinutes(server.arg("s1Start"));
  if (server.hasArg("s1End")) sched1EndMin = parseTimeToMinutes(server.arg("s1End"));
  if (server.hasArg("s1Pwr")) sched1PowerW = server.arg("s1Pwr").toInt();

  sched2Enabled = server.hasArg("s2En");
  if (server.hasArg("s2Start")) sched2StartMin = parseTimeToMinutes(server.arg("s2Start"));
  if (server.hasArg("s2End")) sched2EndMin = parseTimeToMinutes(server.arg("s2End"));
  if (server.hasArg("s2Pwr")) sched2PowerW = server.arg("s2Pwr").toInt();

  activeDischargePowerW = -1;
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleResetDaily() {
  resetDailyStats(currentDayKey);
  server.sendHeader("Location", "/");
  server.send(303);
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(INV_BAUD, SERIAL_8N1, INV_RX_PIN, INV_TX_PIN);
  BmsSerial.begin(BMS_BAUD, SERIAL_8N1, BMS_RX_PIN, BMS_TX_PIN);

  prefs.begin("solar_daily", false);
  currentDayKey = prefs.getInt("dayKey", -1);
  dailyThuKwh   = prefs.getFloat("thu", 0.0f);
  dailyPhatKwh  = prefs.getFloat("phat", 0.0f);
  dailyDayKwh   = prefs.getFloat("day", 0.0f);

  initCanBus();
  initBleBms();

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  configTime(GMT_OFFSET_SEC, DAYLIGHT_OFFSET_SEC, NTP_SERVER);

  server.on("/", handleRoot);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/reset-daily", HTTP_POST, handleResetDaily);

  server.on("/update", HTTP_POST, []() {
    bool ok = !Update.hasError();
    server.send(200, "text/plain; charset=UTF-8",
      ok ? "Cập nhật OTA thành công! ESP32 đang khởi động lại..." : "Cập nhật OTA thất bại!");
    delay(800);
    if (ok) ESP.restart();
  }, []() {
    HTTPUpload& upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      Update.begin(UPDATE_SIZE_UNKNOWN);
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      Update.write(upload.buf, upload.currentSize);
    } else if (upload.status == UPLOAD_FILE_END) {
      Update.end(true);
    }
  });

  server.begin();
  requestJkBmsStatus();
}

void loop() {
  server.handleClient();
  pollJkBmsSerial();
  pollBleBms();
  updateDailyEnergy();

  unsigned long now = millis();
  if (now - lastBmsPollMs >= 2000UL) {
    lastBmsPollMs = now;
    requestJkBmsStatus();
  }

  if (now - lastCanSendMs >= 1000UL) {
    lastCanSendMs = now;
    applyScheduledDischarge();
    sendCanBmsTelemetry();
  }

  if (now - lastModbusPollMs >= 1500UL) {
    lastModbusPollMs = now;
    pollInverterModbus();
  }

  delay(2);
}
