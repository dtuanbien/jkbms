// ==========================================
// BƯỚC 1: TEST CAN PYLON 500KBPS (NHỊP 500MS)
// ==========================================
#include <WiFi.h>
#include <Preferences.h>
#include <WebServer.h>
#include <Update.h>
#include <HardwareSerial.h>
#include <math.h>
#include "driver/twai.h"

const char* DEFAULT_WIFI_SSID = "TUAN BIEN";
const char* DEFAULT_WIFI_PASS = "76767676";

const char* AP_SSID = "ESP32_SolarBMS";
const char* AP_PASS = "12345678";

#define BMS_RX_PIN 16
#define BMS_TX_PIN 17
#define BMS_BAUD   115200

#define CAN_TX_PIN 21
#define CAN_RX_PIN 22

// Thông số hệ 8S 280Ah
const float INV_CHG_VOLT    = 27.6f;   // ~3.45V x 8 cell
const float INV_DISCHG_CUTV = 23.2f;   // ~2.90V x 8 cell
const float BMS_MAX_CHG_A   = 80.0f;
const float BMS_MAX_DIS_A   = 100.0f;

HardwareSerial SerialBMS(2);
WebServer server(80);
Preferences prefs;

struct CanStep1State {
  bool canReady = false;
  uint32_t txOk = 0;
  uint32_t txFail = 0;
  uint32_t busOff = 0;
  uint32_t cnt351 = 0;
  uint32_t cnt355 = 0;
  uint32_t cnt356 = 0;
  float batV = 27.16f;
  float batA = 0.0f;
  int soc = 75;
  float bmsTempC = 35.0f;
  String wifiSsid = "";
  String wifiPass = "";
  bool staConnected = false;
  String activeIp = "";
};

CanStep1State st;
unsigned long lastPoll = 0;
unsigned long lastCan  = 0;

void initCanBus() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
    (gpio_num_t)CAN_TX_PIN,
    (gpio_num_t)CAN_RX_PIN,
    TWAI_MODE_NORMAL
  );
  g_config.tx_queue_len = 32;
  g_config.rx_queue_len = 16;

  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK &&
      twai_start() == ESP_OK) {
    st.canReady = true;
  } else {
    st.canReady = false;
  }
}

bool sendOneFrame(uint32_t id, const uint8_t* data, uint8_t len) {
  if (!st.canReady) return false;

  twai_status_info_t info;
  if (twai_get_status_info(&info) == ESP_OK && info.state == TWAI_STATE_BUS_OFF) {
    st.busOff++;
    twai_initiate_recovery();
    delay(50);
    twai_start();
    return false;
  }

  twai_message_t msg = {};
  msg.identifier = id;
  msg.extd = 0;
  msg.rtr = 0;
  msg.data_length_code = (len > 8) ? 8 : len;
  for (uint8_t i = 0; i < msg.data_length_code; i++) {
    msg.data[i] = data[i];
  }

  if (twai_transmit(&msg, pdMS_TO_TICKS(50)) == ESP_OK) {
    st.txOk++;
    return true;
  } else {
    st.txFail++;
    return false;
  }
}

void sendCanStep1() {
  if (!st.canReady) return;

  // 0x351: Charge V (0.1V), Charge I (0.1A), Discharge I (0.1A), Discharge Cut V (0.1V)
  uint16_t chg_v = (uint16_t)(INV_CHG_VOLT * 10.0f);
  uint16_t chg_i = (uint16_t)(BMS_MAX_CHG_A * 10.0f);
  uint16_t dis_i = (uint16_t)(BMS_MAX_DIS_A * 10.0f);
  uint16_t dis_v = (uint16_t)(INV_DISCHG_CUTV * 10.0f);

  uint8_t d351[8] = {
    (uint8_t)(chg_v & 0xFF), (uint8_t)(chg_v >> 8),
    (uint8_t)(chg_i & 0xFF), (uint8_t)(chg_i >> 8),
    (uint8_t)(dis_i & 0xFF), (uint8_t)(dis_i >> 8),
    (uint8_t)(dis_v & 0xFF), (uint8_t)(dis_v >> 8)
  };
  if (sendOneFrame(0x351, d351, 8)) st.cnt351++;
  delay(8);

  // 0x355: SOC (%), SOH (%)
  uint16_t soc_u16 = (uint16_t)max(0, min(100, st.soc));
  uint16_t soh_u16 = 100;
  uint8_t d355[8] = {
    (uint8_t)(soc_u16 & 0xFF), (uint8_t)(soc_u16 >> 8),
    (uint8_t)(soh_u16 & 0xFF), (uint8_t)(soh_u16 >> 8),
    0x00, 0x00, 0x00, 0x00
  };
  if (sendOneFrame(0x355, d355, 8)) st.cnt355++;
  delay(8);

  // 0x356: Pack V (0.01V), Current (0.1A), Temp (0.1C)
  float v_use = (st.batV >= 18.0f && st.batV <= 36.0f) ? st.batV : 27.16f;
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
  if (sendOneFrame(0x356, d356, 8)) st.cnt356++;
  delay(8);

  // 0x359: Trạng thái / cờ cảnh báo & bảo vệ
  uint8_t d359[8] = {0x00, 0x00, 0x00, 0x00, 0x01, 0x50, 0x4E, 0x00};
  sendOneFrame(0x359, d359, 8);
}

float decodeJKCurrentRaw(int32_t raw) {
  float a = raw * 0.01f;
  if (fabs(a) > 250.0f) {
    uint16_t u16 = (uint16_t)(raw & 0xFFFF);
    if (u16 & 0x8000) {
      a = -((int32_t)(u16 & 0x7FFF) * 0.01f);
    }
  }
  if (fabs(a) > 250.0f) a = raw * 0.001f;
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

  for (size_t i = 10; i + 2 < len; i++) {
    if (buf[i] == 0x79 && i + 1 < len) {
      i += 1 + buf[i + 1];
    } else if (buf[i] == 0x80 && i + 2 < len) {
      int16_t rawT = (int16_t)(((uint16_t)buf[i + 1] << 8) | buf[i + 2]);
      st.bmsTempC = (rawT > 100) ? (float)(rawT - 100) : (float)rawT;
      i += 2;
    } else if (buf[i] == 0x83 && i + 2 < len) {
      uint16_t u16 = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]);
      if (u16 * 0.01f >= 18.0f && u16 * 0.01f <= 36.0f) st.batV = u16 * 0.01f;
      else if (u16 * 0.001f >= 18.0f && u16 * 0.001f <= 36.0f) st.batV = u16 * 0.001f;
      i += 2;
    } else if (buf[i] == 0x84 && i + 2 < len) {
      int16_t rawI = (int16_t)(((uint16_t)buf[i + 1] << 8) | buf[i + 2]);
      float amp = decodeJKCurrentRaw((int32_t)rawI);
      if (fabs(amp) <= 250.0f) st.batA = amp;
      i += 2;
    } else if (buf[i] == 0x85 && i + 1 < len) {
      if (buf[i + 1] <= 100) st.soc = (int)buf[i + 1];
      i += 1;
    }
  }
}

void initWifi() {
  prefs.begin("solar_wifi", true);
  st.wifiSsid = prefs.getString("ssid", DEFAULT_WIFI_SSID);
  st.wifiPass = prefs.getString("pass", DEFAULT_WIFI_PASS);
  prefs.end();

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
  }
}

String buildJson() {
  String j = "{";
  j += "\"can\":" + String(st.canReady ? "true" : "false") + ",";
  j += "\"txOk\":" + String(st.txOk) + ",";
  j += "\"txFail\":" + String(st.txFail) + ",";
  j += "\"busOff\":" + String(st.busOff) + ",";
  j += "\"c351\":" + String(st.cnt351) + ",";
  j += "\"c355\":" + String(st.cnt355) + ",";
  j += "\"c356\":" + String(st.cnt356) + ",";
  j += "\"batV\":" + String(st.batV, 2) + ",";
  j += "\"batA\":" + String(st.batA, 2) + ",";
  j += "\"soc\":" + String(st.soc) + ",";
  j += "\"ip\":\"" + st.activeIp + "\",";
  j += "\"ssid\":\"" + st.wifiSsid + "\"";
  j += "}";
  return j;
}

String renderPage() {
  return R"rawliteral(
<!doctype html><html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Bước 1 - Test CAN 500k</title>
<style>
body{font-family:system-ui,sans-serif;background:#080e1a;color:#f1f5f9;margin:0;padding:14px}
.box{background:#0d1526;border:1px solid #1e293b;border-radius:14px;padding:14px;margin-bottom:12px}
.row{display:flex;justify-content:space-between;padding:8px 0;border-bottom:1px solid #1e293b;font-size:14px}
.row:last-child{border-bottom:0}
b{color:#38bdf8}
input,button{width:100%;box-sizing:border-box;padding:10px;border-radius:10px;margin-top:8px}
input{border:1px solid #334155;background:#080e1a;color:#fff}
button{border:0;background:#0284c7;color:#fff;font-weight:700}
</style></head><body>
<div class="box">
  <h3 style="margin-top:0">Bước 1: Đổi cách phát CAN (500ms)</h3>
  <div class="row"><span>Trạng thái CAN</span><b id="can">--</b></div>
  <div class="row"><span>Gửi thành công</span><b id="txOk">0</b></div>
  <div class="row"><span>Lỗi gửi / Bus-Off</span><b id="txFail">0 / 0</b></div>
  <div class="row"><span>Đếm 0x351 / 0x355 / 0x356</span><b id="ids">0 / 0 / 0</b></div>
  <div class="row"><span>Pin (V / A / SOC)</span><b id="bms">--</b></div>
  <div class="row"><span>Mạng</span><b id="net">--</b></div>
</div>
<form class="box" method="POST" action="/update" enctype="multipart/form-data">
  <div style="font-weight:700">Nạp OTA (.bin)</div>
  <input type="file" name="update" accept=".bin" required>
  <button type="submit">Nạp OTA</button>
</form>
<script>
async function tick(){
  try{
    const r=await fetch('/api/state',{cache:'no-store'});
    if(!r.ok) return;
    const d=await r.json();
    document.getElementById('can').textContent=d.can?'500kbps ACTIVE':'OFF';
    document.getElementById('txOk').textContent=d.txOk;
    document.getElementById('txFail').textContent=`${d.txFail} / ${d.busOff}`;
    document.getElementById('ids').textContent=`${d.c351} / ${d.c355} / ${d.c356}`;
    document.getElementById('bms').textContent=`${Number(d.batV).toFixed(2)}V · ${Number(d.batA).toFixed(2)}A · ${d.soc}%`;
    document.getElementById('net').textContent=`${d.ssid} (${d.ip})`;
  }catch(e){}
}
tick();
setInterval(tick,1500);
</script>
</body></html>)rawliteral";
}

void setupWeb() {
  server.on("/", HTTP_GET, []() {
    server.send(200, "text/html; charset=utf-8", renderPage());
  });
  server.on("/api/state", HTTP_GET, []() {
    server.send(200, "application/json; charset=utf-8", buildJson());
  });
  server.on("/update", HTTP_POST, []() {
    server.send(200, "text/plain; charset=utf-8", Update.hasError() ? "OTA Lỗi" : "OTA OK, khởi động lại...");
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
  SerialBMS.begin(BMS_BAUD, SERIAL_8N1, BMS_RX_PIN, BMS_TX_PIN);
  initCanBus();
  initWifi();
  setupWeb();
}

void loop() {
  server.handleClient();
  unsigned long now = millis();
  if (now - lastCan >= 500) {
    lastCan = now;
    sendCanStep1();
  }
  if (now - lastPoll >= 3000) {
    lastPoll = now;
    pollJKBMS();
    st.staConnected = (WiFi.status() == WL_CONNECTED);
    st.activeIp = st.staConnected ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  }
}
