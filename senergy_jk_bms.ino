#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <time.h>
#include "driver/twai.h"

// ================= CẤU HÌNH WIFI & MÚI GIỜ =================
const char* WIFI_SSID = "TUAN BIEN";
const char* WIFI_PASS = "76767686";

const char* NTP_SERVER  = "pool.ntp.org";
const long  GMT_OFFSET_SEC = 7 * 3600; // UTC+7 Việt Nam
const int   DAYLIGHT_OFFSET_SEC = 0;

// ================= CHÂN KẾT NỐI =================
#define CAN_TX_PIN   GPIO_NUM_21
#define CAN_RX_PIN   GPIO_NUM_22

#define RS485_SERIAL Serial2
#define RS485_RX_PIN 16
#define RS485_TX_PIN 17
#define RS485_BAUD   9600

WebServer server(80);
Preferences prefs;

struct SystemSettings {
  int gridTiePowerW    = 2000;
  int gridExportPowerW = 1000;

  bool   slot1Enable   = true;
  String slot1Start    = "18:00";
  String slot1End      = "21:30";
  int    slot1PowerW   = 1500;

  bool   slot2Enable   = true;
  String slot2Start    = "21:30";
  String slot2End      = "23:30";
  int    slot2PowerW   = 1000;

  int    idleDisPowerW = 0;

  float   chgVoltV     = 28.4f;
  float   disCutVoltV  = 24.0f;
  float   maxChgA      = 50.0f;
  float   maxDisA      = 80.0f;
  uint8_t manualSoc    = 80;
  bool    useManualSoc = true;

  uint8_t  slaveId     = 1;
  uint16_t regStart    = 0;
  uint16_t regCount    = 20;
  float    powerScale  = 1.0f;
  int      idxPv       = -1;
  int      idxLoad     = -1;
  int      idxGrid     = -1;
  int      idxBat      = -1;
  uint16_t wRegGridTie = 0;
  uint16_t wRegExport  = 0;
  uint16_t wRegDisPwr  = 0;
};

struct LiveData {
  float pvPowerW    = 456.0f;
  float pvVoltV     = 170.0f;
  float pvCurrA     = 2.68f;

  float loadPowerW  = 133.0f;
  float upsPowerW   = 133.0f;

  float gridPowerW  = 0.0f;
  float gridVoltV   = 237.0f;
  float gridFreqHz  = 49.97f;

  float batPowerW   = 222.0f;
  float batVoltV    = 26.40f;
  float batCurrA    = 8.4f;
  float batTempC    = 23.5f;
  uint8_t batSoc    = 30;
  float cellDiffMv  = 7.0f;

  bool   timeSynced      = false;
  String nowTimeStr      = "--:--:--";
  String activeSlotName  = "Ngoài lịch xả";
  int    targetDisPowerW = 0;
  int    lastAppliedDisW = -99999;

  uint32_t canTxCount = 0;
  uint32_t rs485Ok    = 0;
  uint32_t rs485Err   = 0;
  String   rs485Msg   = "Chờ quét RS485";
  unsigned long lastCanMs   = 0;
  unsigned long lastPollMs  = 0;
  unsigned long lastSchedMs = 0;
};

SystemSettings cfg;
LiveData data;
uint16_t regsBuf[40];
uint8_t regsReadCnt = 0;

// ================= HÀM THỜI GIAN & LỊCH XẢ =================
int parseHHMMToMin(const String& hhmm) {
  int colon = hhmm.indexOf(':');
  if (colon < 0) return -1;
  int h = hhmm.substring(0, colon).toInt();
  int m = hhmm.substring(colon + 1).toInt();
  if (h < 0 || h > 23 || m < 0 || m > 59) return -1;
  return h * 60 + m;
}

bool isNowInRange(int nowMin, int startMin, int endMin) {
  if (startMin < 0 || endMin < 0) return false;
  if (startMin == endMin) return false;
  if (startMin < endMin) {
    return (nowMin >= startMin && nowMin < endMin);
  } else {
    return (nowMin >= startMin || nowMin < endMin);
  }
}

// ================= LƯU & NẠP CÀI ĐẶT =================
void loadSettings() {
  prefs.begin("solar_ctrl", true);
  cfg.gridTiePowerW    = prefs.getInt("gt_w", 2000);
  cfg.gridExportPowerW = prefs.getInt("ge_w", 1000);

  cfg.slot1Enable      = prefs.getBool("s1_en", true);
  cfg.slot1Start       = prefs.getString("s1_st", "18:00");
  cfg.slot1End         = prefs.getString("s1_ed", "21:30");
  cfg.slot1PowerW      = prefs.getInt("s1_w", 1500);

  cfg.slot2Enable      = prefs.getBool("s2_en", true);
  cfg.slot2Start       = prefs.getString("s2_st", "21:30");
  cfg.slot2End         = prefs.getString("s2_ed", "23:30");
  cfg.slot2PowerW      = prefs.getInt("s2_w", 1000);

  cfg.idleDisPowerW    = prefs.getInt("id_w", 0);

  cfg.chgVoltV         = prefs.getFloat("chg_v", 28.4f);
  cfg.disCutVoltV      = prefs.getFloat("dis_v", 24.0f);
  cfg.maxChgA          = prefs.getFloat("chg_a", 50.0f);
  cfg.maxDisA          = prefs.getFloat("dis_a", 80.0f);
  cfg.manualSoc        = prefs.getUChar("m_soc", 80);
  cfg.useManualSoc     = prefs.getBool("u_soc", true);

  cfg.slaveId          = prefs.getUChar("sid", 1);
  cfg.regStart         = prefs.getUShort("r_st", 0);
  cfg.regCount         = prefs.getUShort("r_cn", 20);
  cfg.powerScale       = prefs.getFloat("p_sc", 1.0f);
  cfg.idxPv            = prefs.getInt("i_pv", -1);
  cfg.idxLoad          = prefs.getInt("i_ld", -1);
  cfg.idxGrid          = prefs.getInt("i_gr", -1);
  cfg.idxBat           = prefs.getInt("i_bt", -1);
  cfg.wRegGridTie      = prefs.getUShort("wg_t", 0);
  cfg.wRegExport       = prefs.getUShort("wg_e", 0);
  cfg.wRegDisPwr       = prefs.getUShort("wd_p", 0);
  prefs.end();

  if (cfg.useManualSoc) data.batSoc = cfg.manualSoc;
}

void saveSettings() {
  prefs.begin("solar_ctrl", false);
  prefs.putInt("gt_w", cfg.gridTiePowerW);
  prefs.putInt("ge_w", cfg.gridExportPowerW);

  prefs.putBool("s1_en", cfg.slot1Enable);
  prefs.putString("s1_st", cfg.slot1Start);
  prefs.putString("s1_ed", cfg.slot1End);
  prefs.putInt("s1_w", cfg.slot1PowerW);

  prefs.putBool("s2_en", cfg.slot2Enable);
  prefs.putString("s2_st", cfg.slot2Start);
  prefs.putString("s2_ed", cfg.slot2End);
  prefs.putInt("s2_w", cfg.slot2PowerW);

  prefs.putInt("id_w", cfg.idleDisPowerW);

  prefs.putFloat("chg_v", cfg.chgVoltV);
  prefs.putFloat("dis_v", cfg.disCutVoltV);
  prefs.putFloat("chg_a", cfg.maxChgA);
  prefs.putFloat("dis_a", cfg.maxDisA);
  prefs.putUChar("m_soc", cfg.manualSoc);
  prefs.putBool("u_soc", cfg.useManualSoc);

  prefs.putUChar("sid", cfg.slaveId);
  prefs.putUShort("r_st", cfg.regStart);
  prefs.putUShort("r_cn", cfg.regCount);
  prefs.putFloat("p_sc", cfg.powerScale);
  prefs.putInt("i_pv", cfg.idxPv);
  prefs.putInt("i_ld", cfg.idxLoad);
  prefs.putInt("i_gr", cfg.idxGrid);
  prefs.putInt("i_bt", cfg.idxBat);
  prefs.putUShort("wg_t", cfg.wRegGridTie);
  prefs.putUShort("wg_e", cfg.wRegExport);
  prefs.putUShort("wd_p", cfg.wRegDisPwr);
  prefs.end();

  if (cfg.useManualSoc) data.batSoc = cfg.manualSoc;
}

// ================= CAN 500KBPS =================
bool initCan() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t  t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
  if (twai_start() != ESP_OK) return false;
  return true;
}

void sendCan8(uint32_t id, uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3,
              uint8_t d4, uint8_t d5, uint8_t d6, uint8_t d7) {
  twai_message_t m = {};
  m.identifier = id;
  m.extd = 0;
  m.rtr = 0;
  m.data_length_code = 8;
  m.data[0] = d0; m.data[1] = d1; m.data[2] = d2; m.data[3] = d3;
  m.data[4] = d4; m.data[5] = d5; m.data[6] = d6; m.data[7] = d7;
  if (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK) {
    data.canTxCount++;
  }
}

void pushCanToSenergy() {
  uint8_t soc = cfg.useManualSoc ? cfg.manualSoc : data.batSoc;
  if (soc > 100) soc = 100;

  uint16_t vChg10 = (uint16_t)(cfg.chgVoltV * 10.0f);
  int16_t  aChg10 = (int16_t)(cfg.maxChgA * 10.0f);
  int16_t  aDis10 = (int16_t)(cfg.maxDisA * 10.0f);
  uint16_t vDis10 = (uint16_t)(cfg.disCutVoltV * 10.0f);

  sendCan8(0x351, vChg10 & 0xFF, vChg10 >> 8, aChg10 & 0xFF, aChg10 >> 8,
                   aDis10 & 0xFF, aDis10 >> 8, vDis10 & 0xFF, vDis10 >> 8);
  sendCan8(0x355, soc, 0, 100, 0, 0, 0, 0, 0);

  uint16_t vPack100 = (uint16_t)(data.batVoltV * 100.0f);
  int16_t  iPack10  = (int16_t)(data.batCurrA * 10.0f);
  int16_t  tPack10  = (int16_t)(data.batTempC * 10.0f);
  sendCan8(0x356, vPack100 & 0xFF, vPack100 >> 8, iPack10 & 0xFF, iPack10 >> 8,
                   tPack10 & 0xFF, tPack10 >> 8, 0, 0);
  sendCan8(0x359, 0, 0, 0, 0, 0, 0, 0, 0);
  sendCan8(0x35E, 'J', 'K', '8', 'S', 0, 0, 0, 0);
}

// ================= MODBUS RTU RS485 =================
uint16_t crc16(const uint8_t* b, uint8_t n) {
  uint16_t c = 0xFFFF;
  for (uint8_t i = 0; i < n; i++) {
    c ^= b[i];
    for (uint8_t j = 0; j < 8; j++) {
      c = (c & 1) ? ((c >> 1) ^ 0xA001) : (c >> 1);
    }
  }
  return c;
}

void flushRs485() {
  while (RS485_SERIAL.available()) RS485_SERIAL.read();
}

bool readRegs(uint8_t sid, uint16_t startReg, uint16_t cnt, uint16_t* out) {
  if (cnt == 0 || cnt > 40) return false;
  flushRs485();

  uint8_t tx[8] = {
    sid, 0x03,
    (uint8_t)(startReg >> 8), (uint8_t)(startReg & 0xFF),
    (uint8_t)(cnt >> 8), (uint8_t)(cnt & 0xFF), 0, 0
  };
  uint16_t crc = crc16(tx, 6);
  tx[6] = crc & 0xFF; tx[7] = crc >> 8;

  RS485_SERIAL.write(tx, 8);
  RS485_SERIAL.flush();

  uint8_t expLen = 5 + cnt * 2;
  uint8_t rx[96];
  uint8_t idx = 0;
  unsigned long t0 = millis();
  while (idx < expLen && (millis() - t0 < 350)) {
    if (RS485_SERIAL.available()) rx[idx++] = RS485_SERIAL.read();
  }

  if (idx != expLen || rx[0] != sid || rx[1] != 0x03 || rx[2] != cnt * 2) {
    data.rs485Msg = "Không phản hồi / sai khung (" + String(idx) + "B)";
    return false;
  }
  uint16_t rxCrc = rx[expLen - 2] | (rx[expLen - 1] << 8);
  if (rxCrc != crc16(rx, expLen - 2)) {
    data.rs485Msg = "Lỗi CRC RS485";
    return false;
  }

  for (uint16_t i = 0; i < cnt; i++) {
    out[i] = ((uint16_t)rx[3 + i * 2] << 8) | rx[4 + i * 2];
  }
  regsReadCnt = cnt;

  if (cfg.idxPv >= 0 && cfg.idxPv < (int)cnt)     data.pvPowerW   = (int16_t)out[cfg.idxPv] * cfg.powerScale;
  if (cfg.idxLoad >= 0 && cfg.idxLoad < (int)cnt) {
    data.loadPowerW = (int16_t)out[cfg.idxLoad] * cfg.powerScale;
    data.upsPowerW  = data.loadPowerW;
  }
  if (cfg.idxGrid >= 0 && cfg.idxGrid < (int)cnt) data.gridPowerW = (int16_t)out[cfg.idxGrid] * cfg.powerScale;
  if (cfg.idxBat >= 0 && cfg.idxBat < (int)cnt)   data.batPowerW  = (int16_t)out[cfg.idxBat] * cfg.powerScale;

  data.rs485Msg = "OK (" + String(cnt) + " thanh ghi)";
  return true;
}

bool writeReg(uint8_t sid, uint16_t addr, int16_t val) {
  if (addr == 0) return false;
  flushRs485();
  uint8_t tx[8] = {
    sid, 0x06,
    (uint8_t)(addr >> 8), (uint8_t)(addr & 0xFF),
    (uint8_t)((uint16_t)val >> 8), (uint8_t)((uint16_t)val & 0xFF), 0, 0
  };
  uint16_t crc = crc16(tx, 6);
  tx[6] = crc & 0xFF; tx[7] = crc >> 8;

  RS485_SERIAL.write(tx, 8);
  RS485_SERIAL.flush();

  uint8_t rx[16];
  uint8_t idx = 0;
  unsigned long t0 = millis();
  while (idx < 8 && (millis() - t0 < 350)) {
    if (RS485_SERIAL.available()) rx[idx++] = RS485_SERIAL.read();
  }
  return (idx == 8 && rx[1] == 0x06);
}

// ================= ĐÁNH GIÁ LỊCH XẢ THEO GIỜ NTP =================
void evaluateSchedules(bool forceApply) {
  struct tm timeinfo;
  if (getLocalTime(&timeinfo, 50)) {
    data.timeSynced = true;
    char buf[10];
    strftime(buf, sizeof(buf), "%H:%M:%S", &timeinfo);
    data.nowTimeStr = String(buf);

    int nowMin = timeinfo.tm_hour * 60 + timeinfo.tm_min;
    int s1Start = parseHHMMToMin(cfg.slot1Start);
    int s1End   = parseHHMMToMin(cfg.slot1End);
    int s2Start = parseHHMMToMin(cfg.slot2Start);
    int s2End   = parseHHMMToMin(cfg.slot2End);

    if (cfg.slot1Enable && isNowInRange(nowMin, s1Start, s1End)) {
      data.activeSlotName = "Đang chạy Lịch xả 1";
      data.targetDisPowerW = cfg.slot1PowerW;
    } else if (cfg.slot2Enable && isNowInRange(nowMin, s2Start, s2End)) {
      data.activeSlotName = "Đang chạy Lịch xả 2";
      data.targetDisPowerW = cfg.slot2PowerW;
    } else {
      data.activeSlotName = "Ngoài lịch xả";
      data.targetDisPowerW = cfg.idleDisPowerW;
    }
  } else {
    data.timeSynced = false;
    data.nowTimeStr = "Chưa đồng bộ NTP";
    data.activeSlotName = "Chờ giờ NTP";
    data.targetDisPowerW = cfg.idleDisPowerW;
  }

  if (forceApply || data.targetDisPowerW != data.lastAppliedDisW) {
    data.lastAppliedDisW = data.targetDisPowerW;
    if (cfg.wRegDisPwr > 0) {
      writeReg(cfg.slaveId, cfg.wRegDisPwr, (int16_t)data.targetDisPowerW);
    }
  }
}

// ================= GIAO DIỆN WEB =================
String renderPage() {
  String s = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Senergy 4kW + JK BMS 8S</title>
<style>
  body { font-family: Arial, sans-serif; background:#071126; color:#f1f5f9; margin:0; padding:12px; }
  .wrap { max-width:780px; margin:0 auto; }
  .panel { background:#0f1e3d; border:1px solid #1e3a6e; border-radius:14px; padding:14px; margin-bottom:12px; }
  .top-bar { display:flex; flex-wrap:wrap; justify-content:space-between; align-items:center; gap:8px; margin-bottom:10px; }
  .badge { background:#10b98122; color:#34d399; border:1px solid #10b98166; padding:4px 10px; border-radius:999px; font-size:12px; font-weight:bold; }
  .sched-banner { display:flex; flex-wrap:wrap; justify-content:space-between; align-items:center; gap:8px; background:#09152c; border:1px solid #2d4f88; border-radius:10px; padding:10px 12px; margin-bottom:10px; font-size:13px; }
  .flow-grid { display:grid; grid-template-columns:1fr 1.2fr 1fr; gap:10px; align-items:center; text-align:center; }
  .node { background:#09152c; border:1px solid #26467a; border-radius:12px; padding:10px; }
  .node.pv { border-color:#10b981; }
  .node.inv { border-color:#38bdf8; }
  .node.bat { border-color:#f59e0b; }
  .node.grid { border-color:#fb7185; }
  .node.load { border-color:#a78bfa; }
  .big-w { font-size:20px; font-weight:bold; margin:4px 0; }
  .sub { font-size:11px; color:#94a3b8; line-height:1.4; }
  .bms-bar { display:flex; justify-content:space-between; align-items:center; background:#09152c; border:1px solid #26467a; border-radius:12px; padding:10px 14px; margin-top:10px; }
  .soc-pill { font-size:20px; font-weight:bold; color:#34d399; }
  h3 { margin:0 0 10px 0; font-size:15px; color:#38bdf8; }
  label { display:block; font-size:12px; color:#cbd5e1; margin-top:8px; }
  input[type=number], input[type=time] {
    width:100%; padding:7px; margin-top:3px; border-radius:8px; border:1px solid #2d4f88;
    background:#09152c; color:#fff; box-sizing:border-box; font-size:13px;
  }
  input[type=range] { width:100%; margin-top:6px; accent-color:#38bdf8; }
  .row2 { display:grid; grid-template-columns:repeat(2, 1fr); gap:10px; }
  .row4 { display:grid; grid-template-columns:repeat(4, 1fr); gap:8px; }
  .sched-box { background:#09152c; border:1px solid #233f6e; border-radius:10px; padding:10px; margin-top:8px; }
  .chk-row { display:flex; align-items:center; gap:8px; font-size:13px; }
  button { width:100%; margin-top:12px; padding:11px; border:none; border-radius:10px; background:#0284c7; color:#fff; font-weight:bold; font-size:14px; cursor:pointer; }
  button:hover { background:#0369a1; }
  @media (max-width:600px) {
    .flow-grid { grid-template-columns:1fr; }
    .row2, .row4 { grid-template-columns:1fr 1fr; }
  }
</style>
</head>
<body>
<div class="wrap">
  <div class="panel">
    <div class="top-bar">
      <div><b>SENERGY 4kW + JK BMS 8S</b> <span style="font-size:12px;color:#94a3b8;">| IP: )rawliteral";
  s += WiFi.localIP().toString() + R"rawliteral(</span></div>
      <div class="badge">)rawliteral";
  s += data.rs485Msg + " | CAN: " + String(data.canTxCount) + R"rawliteral(</div>
    </div>

    <div class="sched-banner">
      <div>Giờ NTP: <b>)rawliteral";
  s += data.nowTimeStr + R"rawliteral(</b></div>
      <div>Trạng thái: <b style="color:#38bdf8;">)rawliteral";
  s += data.activeSlotName + R"rawliteral(</b></div>
      <div>CS xả áp dụng: <b style="color:#fbbf24;">)rawliteral";
  s += String(data.targetDisPowerW) + R"rawliteral( W</b></div>
    </div>

    <div class="flow-grid">
      <div class="node grid">
        <div class="sub">LƯỚI ĐIỆN</div>
        <div class="big-w" style="color:#fda4af;">)rawliteral";
  s += String(data.gridPowerW, 0) + R"rawliteral( W</div>
        <div class="sub">)rawliteral";
  s += String(data.gridVoltV, 1) + " V | " + String(data.gridFreqHz, 2) + R"rawliteral( Hz</div>
      </div>

      <div class="node pv">
        <div class="sub">NĂNG LƯỢNG MẶT TRỜI (PV)</div>
        <div class="big-w" style="color:#34d399;">)rawliteral";
  s += String(data.pvPowerW, 0) + R"rawliteral( W</div>
        <div class="sub">)rawliteral";
  s += String(data.pvVoltV, 0) + " V | " + String(data.pvCurrA, 2) + R"rawliteral( A</div>
      </div>

      <div class="node load">
        <div class="sub">TẢI / UPS</div>
        <div class="big-w" style="color:#c4b5fd;">)rawliteral";
  s += String(data.loadPowerW, 0) + R"rawliteral( W</div>
        <div class="sub">UPS: )rawliteral";
  s += String(data.upsPowerW, 0) + R"rawliteral( W</div>
      </div>

      <div></div>

      <div class="node inv">
        <div class="sub">BIẾN TẦN SENERGY 4kW</div>
        <div class="big-w" style="color:#7dd3fc;">Hòa: )rawliteral";
  s += String(cfg.gridTiePowerW) + " W | Đẩy: " + String(cfg.gridExportPowerW) + R"rawliteral( W</div>
        <div class="sub">RS485 OK: )rawliteral";
  s += String(data.rs485Ok) + " | Lỗi: " + String(data.rs485Err) + R"rawliteral(</div>
      </div>

      <div></div>
      <div></div>

      <div class="node bat">
        <div class="sub">PIN 8S (280Ah)</div>
        <div class="big-w" style="color:#fbbf24;">)rawliteral";
  s += String(data.batPowerW, 0) + R"rawliteral( W</div>
        <div class="sub">)rawliteral";
  s += String(data.batVoltV, 2) + " V | " + String(data.batCurrA, 1) + " A | " + String(data.batTempC, 1) + R"rawliteral(°C</div>
      </div>

      <div></div>
    </div>

    <div class="bms-bar">
      <div>
        <div style="font-size:13px;font-weight:bold;">JK BMS B1A8S10P (CAN 500kbps)</div>
        <div class="sub">Lệch cell: )rawliteral";
  s += String(data.cellDiffMv, 0) + " mV | Sạc tối đa: " + String(cfg.chgVoltV, 1) + "V / " + String(cfg.maxChgA, 0) + R"rawliteral(A</div>
      </div>
      <div class="soc-pill">)rawliteral";
  s += String(data.batSoc) + R"rawliteral(% SOC</div>
    </div>
  </div>

  <form class="panel" action="/save" method="POST">
    <h3>Cài đặt Hòa lưới, Đẩy lưới &amp; 2 Lịch xả tự động (NTP)</h3>

    <div class="row2">
      <div>
        <label>Công suất hòa lưới tối đa (W): <b id="gtLbl">)rawliteral";
  s += String(cfg.gridTiePowerW) + R"rawliteral(</b> W</label>
        <input type="range" min="0" max="4000" step="50" name="gt_w" value=")rawliteral";
  s += String(cfg.gridTiePowerW) + R"rawliteral(" oninput="document.getElementById('gtLbl').innerText=this.value;document.getElementsByName('gt_w_num')[0].value=this.value">
        <input type="number" name="gt_w_num" min="0" max="4500" value=")rawliteral";
  s += String(cfg.gridTiePowerW) + R"rawliteral(">
      </div>

      <div>
        <label>Công suất đẩy lưới tối đa (W): <b id="geLbl">)rawliteral";
  s += String(cfg.gridExportPowerW) + R"rawliteral(</b> W</label>
        <input type="range" min="0" max="4000" step="50" name="ge_w" value=")rawliteral";
  s += String(cfg.gridExportPowerW) + R"rawliteral(" oninput="document.getElementById('geLbl').innerText=this.value;document.getElementsByName('ge_w_num')[0].value=this.value">
        <input type="number" name="ge_w_num" min="0" max="4500" value=")rawliteral";
  s += String(cfg.gridExportPowerW) + R"rawliteral(">
      </div>
    </div>

    <div class="sched-box">
      <div class="chk-row">
        <input type="checkbox" id="s1e" name="s1_en" value="1" )rawliteral";
  if (cfg.slot1Enable) s += "checked";
  s += R"rawliteral(>
        <label for="s1e" style="margin:0;font-weight:bold;color:#38bdf8;">Bật Lịch xả 1</label>
      </div>
      <div class="row4">
        <div><label>Bắt đầu</label><input type="time" name="s1_st" value=")rawliteral";
  s += cfg.slot1Start + R"rawliteral("></div>
        <div><label>Kết thúc</label><input type="time" name="s1_ed" value=")rawliteral";
  s += cfg.slot1End + R"rawliteral("></div>
        <div><label>Công suất xả (W)</label><input type="number" name="s1_w" min="0" max="4000" step="50" value=")rawliteral";
  s += String(cfg.slot1PowerW) + R"rawliteral("></div>
        <div><label>CS ngoài lịch (W)</label><input type="number" name="id_w" min="0" max="4000" step="50" value=")rawliteral";
  s += String(cfg.idleDisPowerW) + R"rawliteral("></div>
      </div>
    </div>

    <div class="sched-box">
      <div class="chk-row">
        <input type="checkbox" id="s2e" name="s2_en" value="1" )rawliteral";
  if (cfg.slot2Enable) s += "checked";
  s += R"rawliteral(>
        <label for="s2e" style="margin:0;font-weight:bold;color:#38bdf8;">Bật Lịch xả 2</label>
      </div>
      <div class="row4">
        <div><label>Bắt đầu</label><input type="time" name="s2_st" value=")rawliteral";
  s += cfg.slot2Start + R"rawliteral("></div>
        <div><label>Kết thúc</label><input type="time" name="s2_ed" value=")rawliteral";
  s += cfg.slot2End + R"rawliteral("></div>
        <div><label>Công suất xả (W)</label><input type="number" name="s2_w" min="0" max="4000" step="50" value=")rawliteral";
  s += String(cfg.slot2PowerW) + R"rawliteral("></div>
        <div><label>SOC thủ công (%)</label><input type="number" name="m_soc" min="0" max="100" value=")rawliteral";
  s += String(cfg.manualSoc) + R"rawliteral("></div>
      </div>
    </div>

    <h3 style="margin-top:14px;">Ánh xạ thanh ghi RS485 &amp; Pin 8S 280Ah</h3>
    <div class="row4">
      <div><label>Thanh ghi đầu</label><input type="number" name="r_st" value=")rawliteral";
  s += String(cfg.regStart) + R"rawliteral("></div>
      <div><label>Số lượng</label><input type="number" name="r_cn" min="1" max="40" value=")rawliteral";
  s += String(cfg.regCount) + R"rawliteral("></div>
      <div><label>Hệ số W</label><input type="number" step="0.01" name="p_sc" value=")rawliteral";
  s += String(cfg.powerScale, 2) + R"rawliteral("></div>
      <div><label>Áp sạc 8S (V)</label><input type="number" step="0.1" name="chg_v" value=")rawliteral";
  s += String(cfg.chgVoltV, 1) + R"rawliteral("></div>
    </div>
    <div class="row4">
      <div><label>Vị trí PV</label><input type="number" name="i_pv" value=")rawliteral";
  s += String(cfg.idxPv) + R"rawliteral("></div>
      <div><label>Vị trí Tải</label><input type="number" name="i_ld" value=")rawliteral";
  s += String(cfg.idxLoad) + R"rawliteral("></div>
      <div><label>Vị trí Lưới</label><input type="number" name="i_gr" value=")rawliteral";
  s += String(cfg.idxGrid) + R"rawliteral("></div>
      <div><label>Vị trí Pin</label><input type="number" name="i_bt" value=")rawliteral";
  s += String(cfg.idxBat) + R"rawliteral("></div>
    </div>
    <div class="row4">
      <div><label>Slave ID</label><input type="number" name="sid" value=")rawliteral";
  s += String(cfg.slaveId) + R"rawliteral("></div>
      <div><label>Ghi Hòa lưới</label><input type="number" name="wg_t" value=")rawliteral";
  s += String(cfg.wRegGridTie) + R"rawliteral("></div>
      <div><label>Ghi Đẩy lưới</label><input type="number" name="wg_e" value=")rawliteral";
  s += String(cfg.wRegExport) + R"rawliteral("></div>
      <div><label>Ghi CS xả</label><input type="number" name="wd_p" value=")rawliteral";
  s += String(cfg.wRegDisPwr) + R"rawliteral("></div>
    </div>

    <button type="submit">Lưu &amp; Áp dụng ngay</button>
  </form>
</div>
</body>
</html>)rawliteral";
  return s;
}

void handleRoot() {
  server.send(200, "text/html", renderPage());
}

void handleSave() {
  if (server.hasArg("gt_w_num")) cfg.gridTiePowerW = server.arg("gt_w_num").toInt();
  else if (server.hasArg("gt_w")) cfg.gridTiePowerW = server.arg("gt_w").toInt();

  if (server.hasArg("ge_w_num")) cfg.gridExportPowerW = server.arg("ge_w_num").toInt();
  else if (server.hasArg("ge_w")) cfg.gridExportPowerW = server.arg("ge_w").toInt();

  cfg.slot1Enable = server.hasArg("s1_en");
  if (server.hasArg("s1_st")) cfg.slot1Start = server.arg("s1_st");
  if (server.hasArg("s1_ed")) cfg.slot1End   = server.arg("s1_ed");
  if (server.hasArg("s1_w"))  cfg.slot1PowerW = server.arg("s1_w").toInt();

  cfg.slot2Enable = server.hasArg("s2_en");
  if (server.hasArg("s2_st")) cfg.slot2Start = server.arg("s2_st");
  if (server.hasArg("s2_ed")) cfg.slot2End   = server.arg("s2_ed");
  if (server.hasArg("s2_w"))  cfg.slot2PowerW = server.arg("s2_w").toInt();

  if (server.hasArg("id_w"))  cfg.idleDisPowerW = server.arg("id_w").toInt();
  if (server.hasArg("m_soc")) cfg.manualSoc     = (uint8_t)server.arg("m_soc").toInt();
  if (server.hasArg("chg_v")) cfg.chgVoltV      = server.arg("chg_v").toFloat();

  if (server.hasArg("r_st")) cfg.regStart   = (uint16_t)server.arg("r_st").toInt();
  if (server.hasArg("r_cn")) {
    int c = server.arg("r_cn").toInt();
    if (c < 1) c = 1; if (c > 40) c = 40;
    cfg.regCount = (uint16_t)c;
  }
  if (server.hasArg("p_sc")) {
    float sc = server.arg("p_sc").toFloat();
    if (sc > 0) cfg.powerScale = sc;
  }
  if (server.hasArg("sid"))  cfg.slaveId = (uint8_t)server.arg("sid").toInt();
  if (server.hasArg("i_pv")) cfg.idxPv   = server.arg("i_pv").toInt();
  if (server.hasArg("i_ld")) cfg.idxLoad = server.arg("i_ld").toInt();
  if (server.hasArg("i_gr")) cfg.idxGrid = server.arg("i_gr").toInt();
  if (server.hasArg("i_bt")) cfg.idxBat  = server.arg("i_bt").toInt();
  if (server.hasArg("wg_t")) cfg.wRegGridTie = (uint16_t)server.arg("wg_t").toInt();
  if (server.hasArg("wg_e")) cfg.wRegExport  = (uint16_t)server.arg("wg_e").toInt();
  if (server.hasArg("wd_p")) cfg.wRegDisPwr  = (uint16_t)server.arg("wd_p").toInt();

  saveSettings();

  if (cfg.wRegGridTie > 0) writeReg(cfg.slaveId, cfg.wRegGridTie, (int16_t)cfg.gridTiePowerW);
  if (cfg.wRegExport > 0)  writeReg(cfg.slaveId, cfg.wRegExport,  (int16_t)cfg.gridExportPowerW);

  evaluateSchedules(true);
  pushCanToSenergy();

  server.sendHeader("Location", "/");
  server.send(303);
}

void setup() {
  Serial.begin(115200);
  RS485_SERIAL.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  loadSettings();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(500);
  }

  configTime(GMT_OFFSET_SEC, DAYLIGHT_OFFSET_SEC, NTP_SERVER);

  initCan();

  ArduinoOTA.setHostname("esp32-senergy-jk");
  ArduinoOTA.begin();

  server.on("/", handleRoot);
  server.on("/save", HTTP_POST, handleSave);
  server.begin();

  evaluateSchedules(true);
}

void loop() {
  ArduinoOTA.handle();
  server.handleClient();

  unsigned long now = millis();
  if (now - data.lastSchedMs >= 2000) {
    data.lastSchedMs = now;
    evaluateSchedules(false);
  }
  if (now - data.lastCanMs >= 1000) {
    data.lastCanMs = now;
    pushCanToSenergy();
  }
  if (now - data.lastPollMs >= 2000) {
    data.lastPollMs = now;
    if (readRegs(cfg.slaveId, cfg.regStart, cfg.regCount, regsBuf)) data.rs485Ok++;
    else data.rs485Err++;
  }
}
