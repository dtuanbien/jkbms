#include <WiFi.h>
#include <WebServer.h>
#include <time.h>
#include "driver/twai.h"

// ================= CẤU HÌNH WIFI & NTP =================
const char* WIFI_SSID = "TUAN BIEN";
const char* WIFI_PASS = "76767686";
const char* NTP_SERVER = "vn.pool.ntp.org";
const long  GMT_OFFSET_SEC = 7 * 3600;
const int   DAYLIGHT_OFFSET_SEC = 0;

// ================= CẤU HÌNH CHÂN GIAO TIẾP =================
// CAN Bus (SN65HVD230 -> Senergy 500kbps)
#define CAN_TX_PIN GPIO_NUM_21
#define CAN_RX_PIN GPIO_NUM_22

// RS485 Senergy Inverter (Serial2)
#define INV_RX_PIN 16
#define INV_TX_PIN 17
#define INV_BAUD   9600
#define INV_SLAVE_ID 1

// JK BMS GPS Port UART (Serial1) - KHÔNG nối VCC lên ESP32
#define BMS_RX_PIN 25
#define BMS_TX_PIN 26
#define BMS_BAUD   115200

WebServer server(80);
HardwareSerial BmsSerial(1);

// ================= TRẠNG THÁI HỆ THỐNG =================
float invPvPowerW = 0.0;
float invGridPowerW = 0.0;
float invLoadPowerW = 0.0;
float invBatVoltageV = 0.0;
float invBatCurrentA = 0.0;
int   invSocPct = 0;

int   gridTiePowerW = 1500;
int   maxExportPowerW = 1000;
float chargeVoltageV = 28.4;
float maxChargeCurrentA = 60.0;
float dischargeCutoffV = 24.0;

bool  sched1Enabled = true;
int   sched1StartMin = 18 * 60;
int   sched1EndMin   = 22 * 60;
int   sched1PowerW   = 1200;

bool  sched2Enabled = false;
int   sched2StartMin = 6 * 60;
int   sched2EndMin   = 8 * 60;
int   sched2PowerW   = 800;

unsigned long canTxCount = 0;
unsigned long modbusOkCount = 0;
unsigned long modbusErrCount = 0;

// ================= TRẠNG THÁI JK BMS (CỔNG GPS) =================
float bmsVoltageV = 0.0;
float bmsCurrentA = 0.0;
int   bmsSocPct = 0;
float bmsCellMinV = 0.0;
float bmsCellMaxV = 0.0;
bool  bmsOnline = false;
unsigned long bmsFrameCount = 0;
unsigned long lastBmsFrameMs = 0;

uint8_t bmsRxBuf[512];
int bmsRxIdx = 0;
unsigned long lastBmsPollMs = 0;
unsigned long lastCanSendMs = 0;
unsigned long lastModbusPollMs = 0;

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

// ================= GỬI LỆNH ĐỌC TRẠNG THÁI JK BMS =================
void requestJkBmsStatus() {
  // Khung đọc thông tin thiết bị/trạng thái phổ biến của JK BMS (0x4E 0x57 ...)
  uint8_t req[21];
  req[0] = 0x4E;
  req[1] = 0x57;
  req[2] = 0x00;
  req[3] = 0x13; // Độ dài khung từ sau byte độ dài đến hết checksum
  req[4] = 0x00;
  req[5] = 0x00;
  req[6] = 0x00;
  req[7] = 0x00;
  req[8] = 0x06; // Đọc dữ liệu trạng thái
  req[9] = 0x03; // Nguồn dữ liệu
  req[10] = 0x00;
  req[11] = 0x00;
  req[12] = 0x00;
  req[13] = 0x00;
  req[14] = 0x00;
  req[15] = 0x00;
  req[16] = 0x68; // Thông tin trạng thái
  req[17] = 0x00;
  req[18] = 0x00;
  req[19] = 0x01; // Mã lệnh
  req[20] = jkChecksum(req, 20);

  BmsSerial.write(req, sizeof(req));
}

// ================= PHÂN TÍCH KHUNG DỮ LIỆU JK BMS =================
void parseJkBmsFrame(const uint8_t* frame, int len) {
  if (len < 20 || frame[0] != 0x4E || frame[1] != 0x57) return;

  // Kiểm tra tổng byte nếu đủ độ dài khung
  uint16_t frameLen = ((uint16_t)frame[2] << 8) | frame[3];
  int totalExpected = (int)frameLen + 4;
  if (totalExpected > len || totalExpected < 20) return;

  // Quét các bản ghi ID phổ biến trong payload JK BMS (bắt đầu từ sau header 11 byte)
  int idx = 11;
  float minCell = 99.0f;
  float maxCell = 0.0f;
  bool foundCell = false;

  while (idx + 2 < totalExpected - 1) {
    uint8_t id = frame[idx];
    if (id == 0x79 && idx + 2 < totalExpected - 1) {
      // Tổng điện áp pack (0.01V)
      uint16_t rawV = ((uint16_t)frame[idx + 1] << 8) | frame[idx + 2];
      bmsVoltageV = rawV * 0.01f;
      idx += 3;
    } else if (id == 0x80 && idx + 2 < totalExpected - 1) {
      // Dòng điện pack (0.01A, bit cao nhất là dấu)
      uint16_t rawI = ((uint16_t)frame[idx + 1] << 8) | frame[idx + 2];
      int16_t signedI = (rawI & 0x8000) ? -(int16_t)(rawI & 0x7FFF) : (int16_t)rawI;
      bmsCurrentA = signedI * 0.01f;
      idx += 3;
    } else if (id == 0x85 && idx + 1 < totalExpected - 1) {
      // SOC (%)
      bmsSocPct = constrain((int)frame[idx + 1], 0, 100);
      idx += 2;
    } else if (id == 0x01 && idx + 3 < totalExpected - 1) {
      // Điện áp từng cell (mỗi cell 3 byte: cell_id, v_high, v_low đơn vị mV)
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

  bmsFrameCount++;
  lastBmsFrameMs = millis();
  bmsOnline = true;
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
        parseJkBmsFrame(bmsRxBuf, fullLen);
        bmsRxIdx = 0;
      }
    }
  }

  if (bmsOnline && (millis() - lastBmsFrameMs > 15000UL)) {
    bmsOnline = false;
  }
}

// ================= KHỞI TẠO CAN 500KBPS =================
void initCanBus() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
    twai_start();
  }
}

void sendCanBmsTelemetry() {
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
  msg.data[4] = 0;
  msg.data[5] = 0;
  msg.data[6] = 0;
  msg.data[7] = 0;
  if (twai_transmit(&msg, pdMS_TO_TICKS(20)) == ESP_OK) canTxCount++;

  memset(&msg, 0, sizeof(msg));
  msg.identifier = 0x355;
  msg.extd = 0;
  msg.data_length_code = 8;
  msg.data[0] = socRaw & 0xFF;
  msg.data[1] = (socRaw >> 8) & 0xFF;
  msg.data[2] = 100;
  msg.data[3] = 0;
  if (twai_transmit(&msg, pdMS_TO_TICKS(20)) == ESP_OK) canTxCount++;
}

// ================= MODBUS RTU BIẾN TẦN =================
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
  while (millis() - startWait < 200) {
    while (Serial2.available()) {
      if (idx < (int)sizeof(resp)) resp[idx++] = Serial2.read();
      else Serial2.read();
    }
    if (idx >= 13) break;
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
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 20)) return;
  int nowMin = timeinfo.tm_hour * 60 + timeinfo.tm_min;

  auto inWindow = [&](int startM, int endM) -> bool {
    if (startM == endM) return false;
    if (startM < endM) return (nowMin >= startM && nowMin < endM);
    return (nowMin >= startM || nowMin < endM);
  };

  if (sched1Enabled && inWindow(sched1StartMin, sched1EndMin)) {
    gridTiePowerW = sched1PowerW;
  } else if (sched2Enabled && inWindow(sched2StartMin, sched2EndMin)) {
    gridTiePowerW = sched2PowerW;
  }
}

// ================= GIAO DIỆN WEB =================
String buildHtmlPage() {
  struct tm timeinfo;
  char timeStr[16] = "--:--:--";
  if (getLocalTime(&timeinfo, 10)) {
    snprintf(timeStr, sizeof(timeStr), "%02d:%02d:%02d", timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
  }

  String html = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>SENERGY 4kW + JK BMS 8S</title>
<style>
body{font-family:Arial,sans-serif;background:#111827;color:#f9fafb;margin:0;padding:12px}
.card{background:#1f2937;border-radius:10px;padding:14px;margin-bottom:12px}
h2,h3{margin:0 0 10px 0;color:#38bdf8}
.grid{display:grid;grid-template-columns:repeat(2,1fr);gap:8px}
.box{background:#111827;padding:10px;border-radius:8px}
.lbl{font-size:12px;color:#9ca3af}
.val{font-size:18px;font-weight:bold;margin-top:4px}
label{display:block;margin-top:8px;font-size:13px;color:#d1d5db}
input,button{width:100%;padding:8px;margin-top:4px;border-radius:6px;border:1px solid #374151;box-sizing:border-box}
input{background:#111827;color:#fff}
button{background:#0284c7;color:#fff;font-weight:bold;border:none;margin-top:12px;cursor:pointer}
.ok{color:#34d399}.err{color:#f87171}
</style>
</head>
<body>
<div class="card">
  <h2>SENERGY 4kW + JK BMS 8S (GPS UART)</h2>
  <div>Giờ NTP: <b id="ntpTime">)rawliteral" + String(timeStr) + R"rawliteral(</b> | IP: <b>)rawliteral" + WiFi.localIP().toString() + R"rawliteral(</b></div>
  <div style="margin-top:6px">Trạng thái GPS BMS: <b class=")rawliteral" + String(bmsOnline ? "ok" : "err") + R"rawliteral(">)rawliteral" + String(bmsOnline ? "Đang nhận dữ liệu" : "Chưa có khung tin") + R"rawliteral(</b> (Khung: )rawliteral" + String(bmsFrameCount) + R"rawliteral()</div>
</div>

<div class="card">
  <h3>Năng lượng & Pin 8S</h3>
  <div class="grid">
    <div class="box"><div class="lbl">PV / Lưới / Tải</div><div class="val">)rawliteral" + String((int)invPvPowerW) + "W / " + String((int)invGridPowerW) + "W / " + String((int)invLoadPowerW) + R"rawliteral(W</div></div>
    <div class="box"><div class="lbl">Áp Pin / Dòng / SOC</div><div class="val">)rawliteral" + String(invBatVoltageV, 2) + "V / " + String(invBatCurrentA, 1) + "A / " + String(invSocPct) + R"rawliteral(%</div></div>
    <div class="box"><div class="lbl">Cell Min - Max</div><div class="val">)rawliteral" + (bmsOnline ? (String(bmsCellMinV, 3) + "V - " + String(bmsCellMaxV, 3) + "V") : "--V - --V") + R"rawliteral(</div></div>
    <div class="box"><div class="lbl">CAN TX / 485 OK-ERR</div><div class="val">)rawliteral" + String(canTxCount) + " / " + String(modbusOkCount) + "-" + String(modbusErrCount) + R"rawliteral(</div></div>
  </div>
</div>

<form class="card" method="POST" action="/save">
  <h3>Thông số Sạc / Xả & Lịch Xả</h3>
  <label>Công suất hòa lưới (W)</label>
  <input type="number" name="gridTie" value=")rawliteral" + String(gridTiePowerW) + R"rawliteral(">
  <label>Công suất phát lên lưới tối đa (W)</label>
  <input type="number" name="maxExport" value=")rawliteral" + String(maxExportPowerW) + R"rawliteral(">
  <label>Điện áp sạc đầy 8S (V)</label>
  <input type="number" step="0.1" name="chgV" value=")rawliteral" + String(chargeVoltageV, 1) + R"rawliteral(">
  <label>Dòng sạc tối đa (A)</label>
  <input type="number" step="0.5" name="chgA" value=")rawliteral" + String(maxChargeCurrentA, 1) + R"rawliteral(">
  <label>Ngưỡng ngắt xả thấp 8S (V)</label>
  <input type="number" step="0.1" name="disV" value=")rawliteral" + String(dischargeCutoffV, 1) + R"rawliteral(">

  <label><input type="checkbox" style="width:auto" name="s1En" )rawliteral" + String(sched1Enabled ? "checked" : "") + R"rawliteral(> Lịch xả 1</label>
  <div class="grid">
    <div><label>Bắt đầu</label><input type="time" name="s1Start" value=")rawliteral" + formatMinutes(sched1StartMin) + R"rawliteral("></div>
    <div><label>Kết thúc</label><input type="time" name="s1End" value=")rawliteral" + formatMinutes(sched1EndMin) + R"rawliteral("></div>
  </div>
  <label>Công suất xả Lịch 1 (W)</label>
  <input type="number" name="s1Pwr" value=")rawliteral" + String(sched1PowerW) + R"rawliteral(">

  <label><input type="checkbox" style="width:auto" name="s2En" )rawliteral" + String(sched2Enabled ? "checked" : "") + R"rawliteral(> Lịch xả 2</label>
  <div class="grid">
    <div><label>Bắt đầu</label><input type="time" name="s2Start" value=")rawliteral" + formatMinutes(sched2StartMin) + R"rawliteral("></div>
    <div><label>Kết thúc</label><input type="time" name="s2End" value=")rawliteral" + formatMinutes(sched2EndMin) + R"rawliteral("></div>
  </div>
  <label>Công suất xả Lịch 2 (W)</label>
  <input type="number" name="s2Pwr" value=")rawliteral" + String(sched2PowerW) + R"rawliteral(">

  <button type="submit">Lưu cấu hình</button>
</form>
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

  server.sendHeader("Location", "/");
  server.send(303);
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(INV_BAUD, SERIAL_8N1, INV_RX_PIN, INV_TX_PIN);
  BmsSerial.begin(BMS_BAUD, SERIAL_8N1, BMS_RX_PIN, BMS_TX_PIN);

  initCanBus();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000UL) {
    delay(250);
  }

  configTime(GMT_OFFSET_SEC, DAYLIGHT_OFFSET_SEC, NTP_SERVER);

  server.on("/", handleRoot);
  server.on("/save", HTTP_POST, handleSave);
  server.begin();

  requestJkBmsStatus();
}

void loop() {
  server.handleClient();
  pollJkBmsSerial();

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
}
