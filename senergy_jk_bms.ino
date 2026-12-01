#include <WiFi.h>
#include <WebServer.h>

const char* WIFI_SSID = "TUAN BIEN";
const char* WIFI_PASS = "76767686";

const char* AP_SSID   = "ESP32-TEST-AP";
const char* AP_PASS   = "12345678";

WebServer server(80);

void handleRoot() {
  String staInfo = (WiFi.status() == WL_CONNECTED)
    ? ("Da ket noi TUAN BIEN - IP: " + WiFi.localIP().toString())
    : "Chua ket noi router TUAN BIEN";

  String page = "<!DOCTYPE html><html><head><meta charset='UTF-8'>"
                "<meta name='viewport' content='width=device-width,initial-scale=1'>"
                "<title>ESP32 WiFi Test</title></head>"
                "<body style='font-family:Arial;padding:16px;background:#111827;color:#f9fafb'>"
                "<h2>ESP32 Wi-Fi & AP Test OK</h2>"
                "<p><b>" + staInfo + "</b></p>"
                "<p><b>AP IP:</b> " + WiFi.softAPIP().toString() + "</p>"
                "<p><b>Uptime:</b> " + String(millis() / 1000) + " s</p>"
                "</body></html>";
  server.send(200, "text/html", page);
}

void setup() {
  Serial.begin(115200);

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  server.on("/", handleRoot);
  server.begin();
}

void loop() {
  server.handleClient();
  delay(2);
}
