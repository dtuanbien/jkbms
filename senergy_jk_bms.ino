// ==========================================
// 1. CẤU HÌNH WIFI, THỜI GIAN & CAN BUS
// ==========================================
#include <WiFi.h>
#include <Preferences.h>
#include <WebServer.h>
#include <Update.h>
#include <HardwareSerial.h>
#include <time.h>
#include <math.h>
#include "driver/twai.h"

const char* DEFAULT_WIFI_SSID = "TUAN BIEN";
const char* DEFAULT_WIFI_PASS = "76767676";

const char* AP_SSID = "ESP32_SolarBMS";
const char* AP_PASS = "12345678";

const unsigned long POLL_MS = 3000;  // 3s đọc BMS & Inverter
const unsigned long CAN_MS  = 1000;  // 1s gửi khung CAN cho Senergy

// ==========================================
// 2. CHÂN GIAO TIẾP PHẦN CỨNG
// ==========================================
// UART1 -> RS485 Senergy 4kW
#define RS485_RX_PIN 25
#define RS485_TX_PIN 26
#define RS485_BAUD   9600
#define SENERGY_ID   1

// UART2 -> JK-BMS (chân 16/17, KHÔNG nối chân VBAT ~25V)
#define BMS_RX_PIN   16
#define BMS_TX_PIN   17
#define BMS_BAUD     115200

// CAN Bus (TWAI 500kbps) -> Senergy 4kW
#define CAN_TX_PIN   21
#define CAN_RX_PIN   22

HardwareSerial Serial485(1);
HardwareSerial SerialBMS(2);
WebServer server(80);
Preferences prefs;

// ==========================================
// 3. DỮ LIỆU ĐO ĐẠC & CÀI ĐẶT
// ==========================================
struct SystemState {
  float gridV = 230.0f;
  float gridHz = 50.0f;
  float pvW = 0.0f;
  float gridW = 0.0f;
  float loadW = 0.0f;
  float backupLoadW = 0.0f;
  float batW = 0.0f;
  float batV = 0.0f;
  float batA = 0.0f;
  int   soc = 0;
  float cellV[8] = {0};
  float cellMinV = 0.0f;
  float cellMaxV = 0.0f;
  float cellDeltaMv = 0.0f;
  float invTempC = 35.0f;
  float bmsTempC = 38.0f;
  float capacityAh = 280.0f;
  bool  canReady = false;
  bool  rs485Ok = false;
  uint16_t rs485Base = 0;

  // Cài đặt Inverter Senergy 4kW
  int   invChargeMaxW = 2000;
  int   invDischargeMaxW = 2000;
  float invChargeVolt = 27.6f;
  float invDischargeCutV = 23.2f;
  int   chgStartHour = 9;
  int   chgEndHour = 15;
  int   disStartHour = 18;
  int   disEndHour = 23;
  int   gridExportLimitW = 0;

  // Cài đặt JK-BMS
  float bmsMaxChargeA = 100.0f;
  float bmsMaxDischargeA = 100.0f;

  // Trạng thái mạng
  String wifiSsid = "";
  String wifiPass = "";
  bool   staConnected = false;
  String activeIp = "";
};

SystemState st;
unsigned long lastPoll = 0;
unsigned long lastCan  = 0;

// ==========================================
// 4. CAN BUS 500KBPS CHO SENERGY 4KW
// ==========================================
void initCanBus() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
    (gpio_num_t)CAN_TX_PIN,
    (gpio_num_t)CAN_RX_PIN,
    TWAI_MODE_NORMAL
  );
  g_config.tx_queue_len = 16;
  g_config.rx_queue_len = 8;

  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK &&
      twai_start() == ESP_OK) {
    st.canReady = true;
  } else {
    st.canReady = false;
  }
}

void sendCanFrame(uint32_t id, const uint8_t* data, uint8_t len) {
  if (!st.canReady) return;
  twai_status_info_t status;
  if (twai_get_status_info(&status) == ESP_OK && status.state == TWAI_STATE_BUS_OFF) {
    twai_initiate_recovery();
    return;
  }
  twai_message_t msg = {};
  msg.identifier = id;
  msg.extd = 0;
  msg.rtr = 0;
  msg.data_length_code = (len > 8) ? 8 : len;
  for (uint8_t i = 0; i < msg.data_length_code; i++) {
    msg.data[i] = data[i];
  }
  twai_transmit(&msg, pdMS_TO_TICKS(20));
}

void sendSenergyCanFrames() {
  if (!st.canReady) return;

  uint16_t chg_v = (uint16_t)(max(20.0f, st.invChargeVolt) * 10.0f);
  uint16_t chg_i = (uint16_t)(max(0.0f, st.bmsMaxChargeA) * 10.0f);
  uint16_t dis_i = (uint16_t)(max(0.0f, st.bmsMaxDischargeA) * 10.0f);
  uint16_t dis_v = (uint16_t)(max(18.0f, st.invDischargeCutV) * 10.0f);

  uint8_t d351[8] = {
    (uint8_t)(chg_v & 0xFF), (uint8_t)(chg_v >> 8),
    (uint8_t)(chg_i & 0xFF), (uint8_t)(chg_i >> 8),
    (uint8_t)(dis_i & 0xFF), (uint8_t)(dis_i >> 8),
    (uint8_t)(dis_v & 0xFF), (uint8_t)(dis_v >> 8)
  };
  sendCanFrame(0x351, d351, 8);

  uint16_t soc_u16 = (uint16_t)max(0, min(100, st.soc));
  uint16_t soh_u16 = 100;
  uint8_t d355[8] = {
    (uint8_t)(soc_u16 & 0xFF), (uint8_t)(soc_u16 >> 8),
    (uint8_t)(soh_u16 & 0xFF), (uint8_t)(soh_u16 >> 8),
    0x00, 0x00, 0x00, 0x00
  };
  sendCanFrame(0x355, d355, 8);

  float v_use = (st.batV >= 18.0f && st.batV <= 36.0f) ? st.batV : 27.0f;
  float i_use = (fabs(st.batA) <= 250.0f) ? st.batA : 0.0f;
  float t_use = (st.bmsTempC >= -20.0f && st.bmsTempC <= 90.0f) ? st.bmsTempC : 35.0f;

  int16_t v_real = (int16_t)(v_use * 100.0f);
  int16_t i_real = (int16_t)(i_use * 10.0f);
  int16_t t_real = (int16_t)(t_use * 10.0f);
  uint8_t d356[8] = {
    (uint8_t)(v_real & 0xFF), (uint8_t)(v_real >> 8),
    (uint8_t)(i_real & 0xFF), (uint8_t)(i_real >> 8),
    (uint8_t)(t_real & 0xFF), (uint8_t)(t_real >> 8),
    0x00, 0x00
  };
  sendCanFrame(0x356, d356, 8);

  uint8_t d359[8] = {0x00, 0x00, 0x00, 0x00, 0x01, 0x50, 0x4E, 0x00};
  uint8_t d35c[2] = {0xC0, 0x00};
  uint8_t d35e[8] = {'P', 'Y', 'L', 'O', 'N', ' ', ' ', ' '};
  sendCanFrame(0x359, d359, 8);
  sendCanFrame(0x35C, d35c, 2);
  sendCanFrame(0x35E, d35e, 8);
}

// ==========================================
// 5. MODBUS RTU CHO SENERGY 4KW
// ==========================================
uint16_t modbusCRC(const uint8_t* p, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= p[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
    }
  }
  return crc;
}

bool readRegs(uint8_t id, uint16_t reg, uint16_t count, uint16_t* out) {
  while (Serial485.available()) Serial485.read();
  uint8_t frame[8] = {
    id, 0x03,
    (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF),
    (uint8_t)(count >> 8), (uint8_t)(count & 0xFF),
    0, 0
  };
  uint16_t crc = modbusCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = crc >> 8;

  Serial485.write(frame, 8);
  Serial485.flush();

  size_t need = 5 + count * 2;
  uint8_t resp[160];
  size_t idx = 0;
  unsigned long t0 = millis();
  while (idx < need && (millis() - t0) < 400) {
    if (Serial485.available()) {
      resp[idx++] = Serial485.read();
      t0 = millis();
    }
  }
  if (idx < need || resp[0] != id || resp[1] != 0x03) return false;
  uint16_t rCrc = ((uint16_t)resp[need - 1] << 8) | resp[need - 2];
  if (modbusCRC(resp, need - 2) != rCrc) return false;

  for (uint16_t i = 0; i < count; i++) {
    out[i] = ((uint16_t)resp[3 + i * 2] << 8) | resp[4 + i * 2];
  }
  return true;
}

bool writeSingleReg(uint8_t id, uint16_t reg, uint16_t val) {
  while (Serial485.available()) Serial485.read();
  uint8_t frame[8] = {
    id, 0x06,
    (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF),
    (uint8_t)(val >> 8), (uint8_t)(val & 0xFF),
    0, 0
  };
  uint16_t crc = modbusCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = crc >> 8;

  Serial485.write(frame, 8);
  Serial485.flush();

  uint8_t resp[8];
  size_t idx = 0;
  unsigned long t0 = millis();
  while (idx < 8 && (millis() - t0) < 400) {
    if (Serial485.available()) {
      resp[idx++] = Serial485.read();
      t0 = millis();
    }
  }
  return (idx == 8 && resp[0] == id && resp[1] == 0x06);
}

void applySenergySettings() {
  const uint16_t REG_CHG_MAX_W      = 0x0100;
  const uint16_t REG_DISCHG_MAX_W   = 0x0101;
  const uint16_t REG_CHG_VOLT_X10   = 0x0102;
  const uint16_t REG_DISCHG_CUT_X10 = 0x0103;
  const uint16_t REG_CHG_START_H    = 0x0104;
  const uint16_t REG_CHG_END_H      = 0x0105;
  const uint16_t REG_DIS_START_H    = 0x0106;
  const uint16_t REG_DIS_END_H      = 0x0107;
  const uint16_t REG_EXPORT_LIMIT_W = 0x0108;

  writeSingleReg(SENERGY_ID, REG_CHG_MAX_W,      (uint16_t)max(0, min(4000, st.invChargeMaxW)));
  writeSingleReg(SENERGY_ID, REG_DISCHG_MAX_W,   (uint16_t)max(0, min(4000, st.invDischargeMaxW)));
  writeSingleReg(SENERGY_ID, REG_CHG_VOLT_X10,   (uint16_t)(st.invChargeVolt * 10.0f));
  writeSingleReg(SENERGY_ID, REG_DISCHG_CUT_X10, (uint16_t)(st.invDischargeCutV * 10.0f));
  writeSingleReg(SENERGY_ID, REG_CHG_START_H,    (uint16_t)max(0, min(23, st.chgStartHour)));
  writeSingleReg(SENERGY_ID, REG_CHG_END_H,      (uint16_t)max(0, min(23, st.chgEndHour)));
  writeSingleReg(SENERGY_ID, REG_DIS_START_H,    (uint16_t)max(0, min(23, st.disStartHour)));
  writeSingleReg(SENERGY_ID, REG_DIS_END_H,      (uint16_t)max(0, min(23, st.disEndHour)));
  writeSingleReg(SENERGY_ID, REG_EXPORT_LIMIT_W, (uint16_t)max(0, min(4000, st.gridExportLimitW)));
}

void pollSenergy() {
  uint16_t r[12] = {0};
  const uint16_t bases[] = {0x0000, 0x0100, 0x0400, 0x1000};
  bool ok = false;
  uint16_t usedBase = 0;

  for (size_t k = 0; k < sizeof(bases) / sizeof(bases[0]); k++) {
    if (readRegs(SENERGY_ID, bases[k], 6, r)) {
      ok = true;
      usedBase = bases[k];
      break;
    }
    delay(30);
  }

  st.rs485Ok = ok;
  if (!ok) return;
  st.rs485Base = usedBase;

  float pv = (float)r[0];
  float gr = (float)((int16_t)r[1]);
  float ld = (float)r[2];
  float bk = (float)r[3];
  float bt = (float)((int16_t)r[4]);

  // Nếu giá trị có vẻ theo đơn vị 0.1W (VD: > 12000 cho biến tần 4kW) thì chia 10
  if (fabs(pv) > 12000.0f || fabs(gr) > 12000.0f || fabs(ld) > 12000.0f) {
    pv *= 0.1f;
    gr *= 0.1f;
    ld *= 0.1f;
    bk *= 0.1f;
    bt *= 0.1f;
  }

  st.pvW = pv;
  st.gridW = gr;
  st.loadW = ld;
  st.backupLoadW = bk;
  if (fabs(bt) > 0.5f && fabs(bt) <= 8000.0f) {
    st.batW = bt;
  }
}

// ==========================================
// 6. ĐỌC & GHI DÒNG SẠC/XẢ JK-BMS (CHÂN 16/17)
// ==========================================
void sendJKFrameWithCrc(uint8_t* frame, size_t lenWithoutCrc) {
  uint32_t sum = 0;
  for (size_t i = 0; i < lenWithoutCrc; i++) sum += frame[i];
  frame[lenWithoutCrc]     = (sum >> 8) & 0xFF;
  frame[lenWithoutCrc + 1] = sum & 0xFF;
  while (SerialBMS.available()) SerialBMS.read();
  SerialBMS.write(frame, lenWithoutCrc + 2);
  SerialBMS.flush();
}

void applyJKBmsCurrentLimits() {
  uint16_t chgA = (uint16_t)max(0.0f, min(200.0f, st.bmsMaxChargeA));
  uint16_t disA = (uint16_t)max(0.0f, min(200.0f, st.bmsMaxDischargeA));

  uint8_t cmdChg[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x02, 0x03, 0x01,
    (uint8_t)(chgA >> 8), (uint8_t)(chgA & 0xFF),
    0x00, 0x00, 0x00, 0x00, 0x68, 0x00, 0x00
  };
  sendJKFrameWithCrc(cmdChg, 19);
  delay(120);

  uint8_t cmdDis[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x02, 0x03, 0x02,
    (uint8_t)(disA >> 8), (uint8_t)(disA & 0xFF),
    0x00, 0x00, 0x00, 0x00, 0x68, 0x00, 0x00
  };
  sendJKFrameWithCrc(cmdDis, 19);
}

// Chuyển đổi dòng điện JK-BMS (xử lý cả mã bù 2 và bit dấu MSB 0x8000)
float decodeJKCurrentRaw(int32_t raw) {
  float a = raw * 0.01f;
  if (fabs(a) > 250.0f) {
    // Một số bản JK dùng bit 15 làm dấu (0x8000 = âm) thay vì số âm 16-bit
    uint16_t u16 = (uint16_t)(raw & 0xFFFF);
    if (u16 & 0x8000) {
      int32_t mag = (int32_t)(u16 & 0x7FFF);
      a = -(mag * 0.01f);
    }
  }
  if (fabs(a) > 250.0f) {
    a = raw * 0.001f;
  }
  return a;
}

void pollJKBMS() {
  uint8_t req[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x68, 0x00, 0x00, 0x01, 0x29
  };
  while (SerialBMS.available()) SerialBMS.read();
  SerialBMS.write(req, sizeof(req));
  SerialBMS.flush();

  uint8_t buf[320];
  size_t len = 0;
  unsigned long t0 = millis();
  while (len < sizeof(buf) && (millis() - t0) < 500) {
    if (SerialBMS.available()) {
      buf[len++] = SerialBMS.read();
      t0 = millis();
    }
  }
  if (len < 60 || buf[0] != 0x4E || buf[1] != 0x57) return;

  float mn = 99.0f, mx = 0.0f;
  float sumCells = 0.0f;
  int validCells = 0;
  float rawBatV = 0.0f;
  int parsedSoc = -1;
  bool gotCurrent = false;
  float parsedCurrent = 0.0f;

  for (size_t i = 10; i + 2 < len; i++) {
    if (buf[i] == 0x79 && i + 1 < len) {
      int nCells = min(8, (int)(buf[i + 1] / 3));
      sumCells = 0.0f;
      validCells = 0;
      for (int c = 0; c < nCells; c++) {
        size_t pos = i + 2 + c * 3;
        if (pos + 2 < len) {
          float v = (((uint16_t)buf[pos + 1] << 8) | buf[pos + 2]) / 1000.0f;
          st.cellV[c] = v;
          if (v > 0.5f) {
            sumCells += v;
            validCells++;
            if (v < mn) mn = v;
            if (v > mx) mx = v;
          }
        }
      }
      i += 1 + buf[i + 1];
    } else if (buf[i] == 0x80 && i + 2 < len) {
      int16_t rawT = (int16_t)(((uint16_t)buf[i + 1] << 8) | buf[i + 2]);
      if (rawT > 100) st.bmsTempC = (float)(rawT - 100);
      else st.bmsTempC = (float)rawT;
      i += 2;
    } else if (buf[i] == 0x83 && i + 2 < len) {
      uint16_t u16 = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]);
      float vCandidate = u16 * 0.01f;
      if (vCandidate >= 18.0f && vCandidate <= 36.0f) {
        rawBatV = vCandidate;
      } else if (u16 * 0.001f >= 18.0f && u16 * 0.001f <= 36.0f) {
        rawBatV = u16 * 0.001f;
      }
      i += 2;
    } else if (buf[i] == 0x84 && i + 2 < len) {
      int16_t rawI16 = (int16_t)(((uint16_t)buf[i + 1] << 8) | buf[i + 2]);
      float amp = decodeJKCurrentRaw((int32_t)rawI16);
      if (fabs(amp) <= 250.0f) {
        parsedCurrent = amp;
        gotCurrent = true;
      }
      i += 2;
    } else if (buf[i] == 0x85 && i + 1 < len) {
      uint8_t s = buf[i + 1];
      if (s <= 100) {
        parsedSoc = (int)s;
      }
      i += 1;
    }
  }

  if (parsedSoc >= 0) {
    st.soc = parsedSoc;
  }

  if (rawBatV >= 18.0f && rawBatV <= 36.0f) {
    st.batV = rawBatV;
  } else if (validCells >= 8 && sumCells >= 18.0f && sumCells <= 36.0f) {
    st.batV = sumCells;
  }

  if (gotCurrent && fabs(parsedCurrent) <= 250.0f) {
    st.batA = parsedCurrent;
  }

  if (mn < 90.0f && mx > 0.0f) {
    st.cellMinV = mn;
    st.cellMaxV = mx;
    st.cellDeltaMv = (mx - mn) * 1000.0f;
  }

  if (st.batV > 1.0f && fabs(st.batA) <= 250.0f) {
    st.batW = st.batV * st.batA;
  } else if (!st.rs485Ok) {
    st.batW = 0.0f;
  }
}

// ==========================================
// 7. LƯU & ĐỔI WIFI QUA AP DỰ PHÒNG + NTP
// ==========================================
void loadSavedWifi() {
  prefs.begin("solar_wifi", true);
  st.wifiSsid = prefs.getString("ssid", DEFAULT_WIFI_SSID);
  st.wifiPass = prefs.getString("pass", DEFAULT_WIFI_PASS);
  prefs.end();
}

void saveWifiToFlash(const String& ssid, const String& pass) {
  prefs.begin("solar_wifi", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
}

String getClockString() {
  struct tm tmInfo;
  if (!getLocalTime(&tmInfo, 100)) return "--:--:--";
  char buf[16];
  snprintf(buf, sizeof(buf), "%02d:%02d:%02d", tmInfo.tm_hour, tmInfo.tm_min, tmInfo.tm_sec);
  return String(buf);
}

void initWifiWithFallback() {
  loadSavedWifi();
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  st.activeIp = WiFi.softAPIP().toString();

  WiFi.begin(st.wifiSsid.c_str(), st.wifiPass.c_str());
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 15000) {
    delay(300);
  }

  if (WiFi.status() == WL_CONNECTED) {
    st.staConnected = true;
    st.activeIp = WiFi.localIP().toString();
    configTzTime("ICT-7", "0.pool.ntp.org", "1.pool.ntp.org");
  } else {
    st.staConnected = false;
  }
}

// ==========================================
// 8. WEB GIÁM SÁT, CÀI ĐẶT, ĐỔI WIFI & OTA
// ==========================================
String buildStateJson() {
  float remAh = (st.soc > 0) ? (st.soc * st.capacityAh / 100.0f) : 0.0f;
  float vRef = (st.batV > 10.0f) ? st.batV : 27.16f;
  float totalKwh = (st.capacityAh * vRef) / 1000.0f;
  float remKwh = (remAh * vRef) / 1000.0f;

  String j = "{";
  j += "\"clock\":\"" + getClockString() + "\",";
  j += "\"sta\":" + String(st.staConnected ? "true" : "false") + ",";
  j += "\"can\":" + String(st.canReady ? "true" : "false") + ",";
  j += "\"rs485\":" + String(st.rs485Ok ? "true" : "false") + ",";
  j += "\"rs485Base\":" + String(st.rs485Base) + ",";
  j += "\"ssid\":\"" + st.wifiSsid + "\",";
  j += "\"ip\":\"" + st.activeIp + "\",";
  j += "\"gridV\":" + String(st.gridV, 0) + ",";
  j += "\"gridHz\":" + String(st.gridHz, 2) + ",";
  j += "\"pvW\":" + String(st.pvW, 0) + ",";
  j += "\"backupW\":" + String(st.backupLoadW, 0) + ",";
  j += "\"gridW\":" + String(st.gridW, 0) + ",";
  j += "\"loadW\":" + String(st.loadW, 0) + ",";
  j += "\"batW\":" + String(st.batW, 0) + ",";
  j += "\"batV\":" + String(st.batV, 2) + ",";
  j += "\"batA\":" + String(st.batA, 2) + ",";
  j += "\"soc\":" + String(st.soc) + ",";
  j += "\"invTemp\":" + String(st.invTempC, 1) + ",";
  j += "\"bmsTemp\":" + String(st.bmsTempC, 1) + ",";
  j += "\"deltaMv\":" + String(st.cellDeltaMv, 0) + ",";
  j += "\"chgCutV\":" + String(st.invChargeVolt, 2) + ",";
  j += "\"capAh\":" + String(st.capacityAh, 0) + ",";
  j += "\"remAh\":" + String(remAh, 1) + ",";
  j += "\"totalKwh\":" + String(totalKwh, 1) + ",";
  j += "\"remKwh\":" + String(remKwh, 1) + ",";
  j += "\"cells\":[";
  for (int i = 0; i < 8; i++) {
    if (i > 0) j += ",";
    j += String(st.cellV[i], 3);
  }
  j += "]}";
  return j;
}

String renderMainPage() {
  String h = R"rawliteral(
<!doctype html><html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Senergy 4kW & JK-BMS</title>
<style>
*{box-sizing:border-box}
body{font-family:system-ui,-apple-system,sans-serif;background:#080e1a;color:#f1f5f9;margin:0;padding:12px}
.topbar{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:12px}
.pill-live{background:#111c30;border:1px solid #1e2d4a;color:#cbd5e1;padding:6px 12px;border-radius:999px;font-size:13px;font-weight:600;display:inline-flex;align-items:center;gap:6px}
.dot{width:8px;height:8px;border-radius:50%;background:#10b981;display:inline-block}
.netbar{background:#0f172a;border:1px solid #1e293b;border-radius:12px;padding:10px 12px;margin-bottom:12px;display:flex;justify-content:space-between;align-items:center;gap:8px;font-size:12px;color:#94a3b8}
.grid3{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-bottom:8px}
.grid2{display:grid;grid-template-columns:repeat(2,1fr);gap:8px;margin-bottom:12px}
.card{background:#0d1526;border:1.5px solid #23324d;border-radius:14px;padding:12px 8px;text-align:center}
.c-red{border-color:#991b1b}
.c-green{border-color:#065f46}
.c-amber{border-color:#92400e}
.val{font-size:18px;font-weight:800;line-height:1.2}
.lbl{font-size:10px;letter-spacing:.4px;color:#94a3b8;margin-top:4px;text-transform:uppercase}
.sub{font-size:12px;color:#cbd5e1;margin-top:2px}
.t-red{color:#ef4444}.t-green{color:#10b981}.t-amber{color:#f59e0b}.t-cyan{color:#38bdf8}
.panel{background:#0d1526;border:1.5px solid #15803d;border-radius:16px;padding:14px;margin-bottom:12px}
.p-head{display:flex;justify-content:space-between;align-items:baseline;margin-bottom:10px}
.p-title{font-size:13px;font-weight:800;letter-spacing:.5px}
.p-sub{font-size:12px;color:#94a3b8}
.bms-top{display:grid;grid-template-columns:1fr 1fr;gap:12px;align-items:center;margin-bottom:12px}
.ring-wrap{display:flex;flex-direction:column;align-items:center;justify-content:center}
.ring{width:108px;height:108px;border-radius:50%;background:conic-gradient(#10b981 calc(var(--soc,0)*1%),#1e293b 0);display:grid;place-items:center;position:relative}
.ring::before{content:"";width:88px;height:88px;border-radius:50%;background:#0d1526;position:absolute}
.ring-txt{position:relative;text-align:center}
.ring-num{font-size:22px;font-weight:800;color:#10b981}
.ring-lbl{font-size:10px;color:#94a3b8}
.badge{margin-top:8px;background:rgba(16,185,129,.14);color:#34d399;border:1px solid rgba(16,185,129,.35);padding:3px 10px;border-radius:999px;font-size:11px;font-weight:600}
.stat-col div{margin-bottom:10px}
.stat-big{font-size:17px;font-weight:800}
.stat-lbl{font-size:10px;color:#94a3b8;text-transform:uppercase}
.stat-row{display:flex;justify-content:space-between;gap:8px;padding-top:10px;border-top:1px solid #1e293b;margin-bottom:10px}
.cells{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}
.cell{background:#080e1a;border:1px solid #1e293b;border-radius:10px;padding:8px 4px;text-align:center}
.cell-id{font-size:11px;color:#94a3b8}
.cell-v{font-size:13px;font-weight:700;color:#38bdf8;margin-top:2px}
.form-box{background:#0d1526;border:1px solid #1e293b;border-radius:14px;padding:12px;margin-bottom:12px}
.row{display:flex;justify-content:space-between;align-items:center;margin:8px 0;gap:8px;font-size:13px}
input{width:92px;padding:6px 8px;border-radius:8px;border:1px solid #334155;background:#080e1a;color:#fff;text-align:right}
button,a.btn{display:block;width:100%;text-align:center;text-decoration:none;padding:10px 12px;border-radius:10px;border:0;background:#0284c7;color:#fff;font-weight:700;margin-top:10px;font-size:13px}
a.sec{background:#1e293b;color:#e2e8f0;padding:6px 10px;width:auto;margin-top:0;font-size:12px}
</style></head><body>

<div class="topbar">
  <a class="btn sec" href="/wifi">Wi-Fi / Cài đặt</a>
  <div class="pill-live"><span class="dot"></span><span id="clock">--:--:--</span></div>
</div>

<div class="netbar">
  <span id="net-txt">Đang tải trạng thái mạng...</span>
  <a class="btn sec" href="#cfg">Cấu hình</a>
</div>

<div class="grid3">
  <div class="card c-red">
    <div class="val t-red" id="grid-v">230 V</div>
    <div class="lbl">ĐIỆN ÁP LƯỚI</div>
  </div>
  <div class="card c-green">
    <div class="val t-green" id="pv-w">0 W</div>
    <div class="lbl">CÔNG SUẤT PV</div>
  </div>
  <div class="card c-amber">
    <div class="val t-amber" id="backup-w">0 W</div>
    <div class="lbl">CÔNG SUẤT UPS</div>
  </div>
</div>

<div class="grid2">
  <div class="card c-red">
    <div class="val t-red" id="grid-w">0 W</div>
    <div class="sub" id="grid-a">0.0 A</div>
    <div class="lbl">CÔNG SUẤT LƯỚI</div>
  </div>
  <div class="card c-amber">
    <div class="val t-amber" id="load-w">0 W</div>
    <div class="sub" id="load-a">0.0 A</div>
    <div class="lbl">CÔNG SUẤT SỬ DỤNG</div>
  </div>
</div>

<div class="card c-green" style="margin-bottom:12px">
  <div class="val t-green" id="bat-w">0 W</div>
  <div class="lbl">CÔNG SUẤT PIN</div>
</div>

<div class="panel">
  <div class="p-head">
    <span class="p-title t-green">BMS PIN LƯU TRỮ (8S 280Ah)</span>
    <span class="p-sub">1 khối</span>
  </div>
  <div style="text-align:center;color:#94a3b8;font-size:12px;font-weight:700;margin-bottom:8px">JK-BMS</div>

  <div class="bms-top">
    <div class="ring-wrap">
      <div class="ring" id="soc-ring" style="--soc:0">
        <div class="ring-txt">
          <div class="ring-num" id="soc-txt">0%</div>
          <div class="ring-lbl">SOC</div>
        </div>
      </div>
      <div class="badge" id="bat-mode">Chờ / 0.00A</div>
    </div>

    <div class="stat-col">
      <div>
        <div class="stat-big t-cyan" id="bat-v">0.00 V</div>
        <div class="stat-lbl">ĐIỆN ÁP</div>
      </div>
      <div>
        <div class="stat-big t-green" id="bat-a">0.00 A</div>
        <div class="stat-lbl">DÒNG ĐIỆN</div>
      </div>
      <div>
        <div class="stat-big t-amber" id="bms-temp">38.0 °C</div>
        <div class="stat-lbl">NHIỆT ĐỘ</div>
      </div>
    </div>
  </div>

  <div class="stat-row">
    <div>
      <div style="font-size:13px;font-weight:700" id="cap-total">7.6 kWh · 280 Ah</div>
      <div class="stat-lbl">TỔNG DUNG LƯỢNG</div>
    </div>
    <div style="text-align:right">
      <div style="font-size:13px;font-weight:700;color:#34d399" id="cap-rem">0.0 kWh · 0 Ah</div>
      <div class="stat-lbl">CÒN LẠI / DỰ KIẾN</div>
    </div>
  </div>

  <div style="text-align:center;font-size:12px;color:#94a3b8;margin-bottom:10px">
    Lệch cell <b id="delta-mv" style="color:#e2e8f0">0 mV</b> | Ngưỡng cắt sạc: <b id="chg-cut" style="color:#e2e8f0">27.60V</b>
  </div>

  <div class="cells" id="cells-grid"></div>
</div>

<form id="cfg" class="form-box" action="/save" method="POST">
  <div style="font-weight:800;margin-bottom:8px">Cài đặt Inverter Senergy 4kW &amp; JK-BMS</div>
  <div class="row"><span>CS sạc tối đa (W)</span><input type="number" name="chg_w" value=")rawliteral";
  h += String(st.invChargeMaxW) + R"rawliteral("></div>
  <div class="row"><span>CS xả tối đa (W)</span><input type="number" name="dis_w" value=")rawliteral";
  h += String(st.invDischargeMaxW) + R"rawliteral("></div>
  <div class="row"><span>Áp sạc (V)</span><input type="number" step="0.1" name="chg_v" value=")rawliteral";
  h += String(st.invChargeVolt, 1) + R"rawliteral("></div>
  <div class="row"><span>Áp xả cắt (V)</span><input type="number" step="0.1" name="dis_v" value=")rawliteral";
  h += String(st.invDischargeCutV, 1) + R"rawliteral("></div>
  <div class="row"><span>Giờ sạc (từ - đến)</span><div><input type="number" min="0" max="23" name="cs_h" value=")rawliteral";
  h += String(st.chgStartHour) + R"rawliteral(" style="width:45px"> <input type="number" min="0" max="23" name="ce_h" value=")rawliteral";
  h += String(st.chgEndHour) + R"rawliteral(" style="width:45px"></div></div>
  <div class="row"><span>Giờ xả (từ - đến)</span><div><input type="number" min="0" max="23" name="ds_h" value=")rawliteral";
  h += String(st.disStartHour) + R"rawliteral(" style="width:45px"> <input type="number" min="0" max="23" name="de_h" value=")rawliteral";
  h += String(st.disEndHour) + R"rawliteral(" style="width:45px"></div></div>
  <div class="row"><span>CS đẩy lưới (W)</span><input type="number" name="exp_w" value=")rawliteral";
  h += String(st.gridExportLimitW) + R"rawliteral("></div>
  <div class="row"><span>Dòng sạc BMS (A)</span><input type="number" step="1" name="bms_ca" value=")rawliteral";
  h += String(st.bmsMaxChargeA, 0) + R"rawliteral("></div>
  <div class="row"><span>Dòng xả BMS (A)</span><input type="number" step="1" name="bms_da" value=")rawliteral";
  h += String(st.bmsMaxDischargeA, 0) + R"rawliteral("></div>
  <button type="submit">Lưu &amp; Gửi xuống thiết bị</button>
</form>

<form class="form-box" method="POST" action="/update" enctype="multipart/form-data">
  <div style="font-weight:800;margin-bottom:6px">Cập nhật OTA (.bin)</div>
  <input type="file" name="update" accept=".bin" required style="width:100%;text-align:left">
  <button type="submit">Nạp OTA</button>
</form>

<script>
function renderCells(arr){
  const el=document.getElementById('cells-grid');
  el.innerHTML=arr.map((v,i)=>`<div class="cell"><div class="cell-id">C${i+1}</div><div class="cell-v">${Number(v).toFixed(3)}V</div></div>`).join('');
}
async function refreshData(){
  try{
    const r=await fetch('/api/state',{cache:'no-store'});
    if(!r.ok) return;
    const d=await r.json();
    document.getElementById('clock').textContent=d.clock;
    const canTag=d.can?'CAN 500k OK':'CAN OFF';
    const rsTag=d.rs485?`RS485 OK(0x${Number(d.rs485Base).toString(16)})`:'RS485 NO';
    document.getElementById('net-txt').textContent=d.sta
      ? `Wi-Fi: ${d.ssid} (${d.ip}) · ${canTag} · ${rsTag}`
      : `AP: ESP32_SolarBMS (192.168.4.1) · ${canTag} · ${rsTag}`;
    document.getElementById('grid-v').textContent=`${Number(d.gridV).toFixed(0)} V`;
    document.getElementById('pv-w').textContent=`${Number(d.pvW).toFixed(0)} W`;
    document.getElementById('backup-w').textContent=`${Number(d.backupW).toFixed(0)} W`;
    document.getElementById('grid-w').textContent=`${Number(d.gridW).toFixed(0)} W`;
    document.getElementById('load-w').textContent=`${Number(d.loadW).toFixed(0)} W`;
    const vRef=d.gridV>100?d.gridV:230;
    document.getElementById('grid-a').textContent=`${(Math.abs(d.gridW)/vRef).toFixed(1)} A`;
    document.getElementById('load-a').textContent=`${(Math.abs(d.loadW)/vRef).toFixed(1)} A`;
    document.getElementById('bat-w').textContent=`${Number(d.batW).toFixed(0)} W`;

    const soc=Math.max(0,Math.min(100,Number(d.soc)||0));
    document.getElementById('soc-ring').style.setProperty('--soc',soc);
    document.getElementById('soc-txt').textContent=`${soc}%`;

    const amp=Number(d.batA)||0;
    document.getElementById('bat-mode').textContent=amp>=0.1
      ? `Đang sạc +${amp.toFixed(2)}A`
      : (amp<=-0.1 ? `Đang xả ${amp.toFixed(2)}A` : `Chờ / 0.00A`);

    document.getElementById('bat-v').textContent=`${Number(d.batV).toFixed(2)} V`;
    document.getElementById('bat-a').textContent=`${amp>=0?'+':''}${amp.toFixed(2)} A`;
    document.getElementById('bms-temp').textContent=`${Number(d.bmsTemp).toFixed(1)} °C`;
    document.getElementById('cap-total').textContent=`${Number(d.totalKwh).toFixed(1)} kWh · ${Number(d.capAh).toFixed(0)} Ah`;
    document.getElementById('cap-rem').textContent=`${Number(d.remKwh).toFixed(1)} kWh · ${Number(d.remAh).toFixed(1)} Ah`;
    document.getElementById('delta-mv').textContent=`${Number(d.deltaMv).toFixed(0)} mV`;
    document.getElementById('chg-cut').textContent=`${Number(d.chgCutV).toFixed(2)}V`;
    renderCells(d.cells||[0,0,0,0,0,0,0,0]);
  }catch(e){}
}
refreshData();
setInterval(refreshData,2000);
</script>
</body></html>)rawliteral";
  return h;
}

String renderWifiPage() {
  String h = R"rawliteral(
<!doctype html><html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Cài đặt Wi-Fi</title>
<style>
body{font-family:system-ui,sans-serif;background:#080e1a;color:#f1f5f9;margin:0;padding:12px}
.box{background:#0d1526;border:1px solid #1e293b;border-radius:14px;padding:14px}
label{display:block;font-size:13px;color:#94a3b8;margin-top:10px}
input{width:100%;box-sizing:border-box;padding:8px;margin-top:4px;border-radius:8px;border:1px solid #334155;background:#080e1a;color:#fff}
button,a{display:block;text-align:center;text-decoration:none;padding:10px 12px;border-radius:10px;border:0;background:#0284c7;color:#fff;font-weight:700;width:100%;box-sizing:border-box;margin-top:12px}
a{background:#1e293b}
</style></head><body>
<h3>Cài lại Wi-Fi nhà cho ESP32</h3>
<form class="box" method="POST" action="/wifi-save">
  <div style="font-size:12px;color:#38bdf8">Wi-Fi nội bộ dự phòng: ESP32_SolarBMS (192.168.4.1)</div>
  <label>Tên Wi-Fi mới (SSID)</label>
  <input type="text" name="ssid" value=")rawliteral";
  h += st.wifiSsid + R"rawliteral(" required>
  <label>Mật khẩu Wi-Fi mới</label>
  <input type="text" name="pass" value=")rawliteral";
  h += st.wifiPass + R"rawliteral(">
  <button type="submit">Lưu Wi-Fi &amp; Khởi động lại</button>
  <a href="/">Quay lại trang giám sát</a>
</form>
</body></html>)rawliteral";
  return h;
}

void setupWeb() {
  server.on("/", HTTP_GET, []() {
    server.send(200, "text/html; charset=utf-8", renderMainPage());
  });

  server.on("/api/state", HTTP_GET, []() {
    server.send(200, "application/json; charset=utf-8", buildStateJson());
  });

  server.on("/save", HTTP_POST, []() {
    if (server.hasArg("chg_w"))  st.invChargeMaxW = server.arg("chg_w").toInt();
    if (server.hasArg("dis_w"))  st.invDischargeMaxW = server.arg("dis_w").toInt();
    if (server.hasArg("chg_v"))  st.invChargeVolt = server.arg("chg_v").toFloat();
    if (server.hasArg("dis_v"))  st.invDischargeCutV = server.arg("dis_v").toFloat();
    if (server.hasArg("cs_h"))   st.chgStartHour = server.arg("cs_h").toInt();
    if (server.hasArg("ce_h"))   st.chgEndHour = server.arg("ce_h").toInt();
    if (server.hasArg("ds_h"))   st.disStartHour = server.arg("ds_h").toInt();
    if (server.hasArg("de_h"))   st.disEndHour = server.arg("de_h").toInt();
    if (server.hasArg("exp_w"))  st.gridExportLimitW = server.arg("exp_w").toInt();
    if (server.hasArg("bms_ca")) st.bmsMaxChargeA = server.arg("bms_ca").toFloat();
    if (server.hasArg("bms_da")) st.bmsMaxDischargeA = server.arg("bms_da").toFloat();

    applySenergySettings();
    applyJKBmsCurrentLimits();

    server.sendHeader("Location", "/");
    server.send(303);
  });

  server.on("/wifi", HTTP_GET, []() {
    server.send(200, "text/html; charset=utf-8", renderWifiPage());
  });

  server.on("/wifi-save", HTTP_POST, []() {
    String newSsid = server.arg("ssid");
    String newPass = server.arg("pass");
    newSsid.trim();
    if (newSsid.length() > 0) {
      saveWifiToFlash(newSsid, newPass);
      server.send(200, "text/html; charset=utf-8",
        "<h3>Đã lưu Wi-Fi mới! ESP32 đang khởi động lại...</h3><p>Hãy đợi 10-15 giây rồi kiểm tra kết nối.</p>");
      delay(1000);
      ESP.restart();
    } else {
      server.send(400, "text/plain; charset=utf-8", "Tên Wi-Fi không được để trống.");
    }
  });

  server.on("/update", HTTP_POST, []() {
    server.send(200, "text/plain; charset=utf-8", Update.hasError() ? "OTA Lỗi" : "OTA Thành công, đang khởi động lại...");
    delay(1000);
    ESP.restart();
  }, []() {
    HTTPUpload& up = server.upload();
    if (up.status == UPLOAD_FILE_START) Update.begin(UPDATE_SIZE_UNKNOWN);
    else if (up.status == UPLOAD_FILE_WRITE) Update.write(up.buf, up.currentSize);
    else if (up.status == UPLOAD_FILE_END) Update.end(true);
  });

  server.begin();
}

void setup() {
  Serial.begin(115200);
  Serial485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  SerialBMS.begin(BMS_BAUD, SERIAL_8N1, BMS_RX_PIN, BMS_TX_PIN);
  initCanBus();

  initWifiWithFallback();
  setupWeb();
}

void loop() {
  server.handleClient();

  unsigned long now = millis();
  if (now - lastCan >= CAN_MS) {
    lastCan = now;
    sendSenergyCanFrames();
  }
  if (now - lastPoll >= POLL_MS) {
    lastPoll = now;
    pollJKBMS();
    pollSenergy();
    st.staConnected = (WiFi.status() == WL_CONNECTED);
    st.activeIp = st.staConnected ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  }
}
