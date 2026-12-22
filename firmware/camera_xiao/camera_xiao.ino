// XIAO ESP32-S3 Sense: MJPEG stream for the PC, on the drone's own Wi-Fi.
//
//   http://<ip>:81/stream    MJPEG, newest frame only
//   http://<ip>/capture      one JPEG
//   http://<ip>/etat         JSON: fps, rssi, temperature, heap, mode
//
// Board: XIAO_ESP32S3, PSRAM "OPI PSRAM". Two servers because a stream
// holds its server task: /etat must still answer while the PC streams.

#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"

// The drone's access point hands out no DHCP lease (seen from the PC, which
// stayed on 169.254.x.x), so the address is fixed, next to the PC's .100.
// Both are the drone's own, set before flashing: the name ends with its MAC.
const char *SSID_DRONE = "LiteWing_XXXXXXXXXXXX";
const char *MDP_DRONE = "********";
const IPAddress IP_FIXE(192, 168, 43, 50), PASSERELLE(192, 168, 43, 42),
    MASQUE(255, 255, 255, 0);

// Bench fallback: with the drone off, the board opens its own network so
// the stream can be tested. The PC then reaches it at 192.168.4.1.
const char *SSID_BANC = "LiteWing-CAM";
const char *MDP_BANC = "litewing";
const uint32_t ATTENTE_DRONE_MS = 15000;

// Seeed's pin map for the Sense expansion board (OV2640 / OV3660 socket).
camera_config_t configuration() {
  camera_config_t c = {};
  c.pin_pwdn = -1;  c.pin_reset = -1;  c.pin_xclk = 10;
  c.pin_sccb_sda = 40;  c.pin_sccb_scl = 39;
  c.pin_d7 = 48;  c.pin_d6 = 11;  c.pin_d5 = 12;  c.pin_d4 = 14;
  c.pin_d3 = 16;  c.pin_d2 = 18;  c.pin_d1 = 17;  c.pin_d0 = 15;
  c.pin_vsync = 38;  c.pin_href = 47;  c.pin_pclk = 13;
  c.xclk_freq_hz = 20000000;
  c.ledc_timer = LEDC_TIMER_0;  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_JPEG;
  // 640x480: the PC shrinks it for the models, but reads markers at full
  // size. At 320x240 a 15 cm marker blurred out beyond about 60 cm.
  c.frame_size = FRAMESIZE_VGA;
  c.jpeg_quality = 10;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  // Stale frames are worse than dropped ones for a moving drone.
  c.grab_mode = CAMERA_GRAB_LATEST;
  return c;
}

volatile float fps = 0;
const char *mode_reseau = "?";
const char *capteur = "?";

esp_err_t flux(httpd_req_t *req) {
  static const char *LIMITE = "\r\n--trame\r\n";
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=trame");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  uint32_t t0 = millis(), n = 0;
  char entete[96];
  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) return ESP_FAIL;
    // Capture time on the board's clock, for latency measurements on the PC.
    int l = snprintf(entete, sizeof entete,
                     "Content-Type: image/jpeg\r\nContent-Length: %u\r\n"
                     "X-Timestamp-ms: %lu\r\n\r\n",
                     fb->len, (unsigned long)(fb->timestamp.tv_sec * 1000 +
                                              fb->timestamp.tv_usec / 1000));
    esp_err_t r = httpd_resp_send_chunk(req, LIMITE, strlen(LIMITE));
    if (r == ESP_OK) r = httpd_resp_send_chunk(req, entete, l);
    if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (r != ESP_OK) break;  // client gone
    if (++n == 30) {
      fps = 30000.0f / (millis() - t0);
      t0 = millis();
      n = 0;
    }
  }
  fps = 0;
  return ESP_OK;
}

esp_err_t capture(httpd_req_t *req) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return httpd_resp_send_500(req);
  httpd_resp_set_type(req, "image/jpeg");
  esp_err_t r = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return r;
}

// USB frames are counted here too, so fps means frames served either way.
volatile uint32_t images_usb = 0;

int etat_json(char *j, size_t n) {
  return snprintf(j, n,
                  "{\"mode\":\"%s\",\"capteur\":\"%s\",\"fps\":%.1f,\"rssi\":%d,"
                  "\"temperature_c\":%.1f,\"heap_libre\":%u,\"psram_libre\":%u,"
                  "\"uptime_s\":%lu,\"images_usb\":%lu}",
                  mode_reseau, capteur, fps, WiFi.RSSI(), temperatureRead(),
                  ESP.getFreeHeap(), ESP.getFreePsram(), millis() / 1000,
                  (unsigned long)images_usb);
}

esp_err_t etat(httpd_req_t *req) {
  char j[288];
  int l = etat_json(j, sizeof j);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, j, l);
}

void serveurs() {
  httpd_handle_t h = nullptr;
  httpd_config_t c = HTTPD_DEFAULT_CONFIG();
  if (httpd_start(&h, &c) == ESP_OK) {
    httpd_uri_t u1 = {"/capture", HTTP_GET, capture, nullptr};
    httpd_uri_t u2 = {"/etat", HTTP_GET, etat, nullptr};
    httpd_register_uri_handler(h, &u1);
    httpd_register_uri_handler(h, &u2);
  }
  c.server_port = 81;
  c.ctrl_port += 1;
  if (httpd_start(&h, &c) == ESP_OK) {
    httpd_uri_t u = {"/stream", HTTP_GET, flux, nullptr};
    httpd_register_uri_handler(h, &u);
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  if (!psramFound()) Serial.println("PSRAM absente : choisir OPI PSRAM a la compilation");

  camera_config_t cfg = configuration();
  esp_err_t e = esp_camera_init(&cfg);
  if (e != ESP_OK) {
    Serial.printf("camera : echec 0x%x (nappe, carte Sense bien clipsee ?)\n", e);
    return;
  }
  sensor_t *s = esp_camera_sensor_get();
  capteur = s->id.PID == OV2640_PID ? "OV2640"
          : s->id.PID == OV3660_PID ? "OV3660"
          : s->id.PID == OV5640_PID ? "OV5640" : "inconnu";
  // This module comes out mirrored left-right, and a mirrored ArUco code is
  // a different code: markers went unread until this was flipped.
  s->set_hmirror(s, !s->status.hmirror);
  Serial.printf("camera : %s\n", capteur);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // power save adds tens of ms of jitter per frame
  WiFi.config(IP_FIXE, PASSERELLE, MASQUE);
  WiFi.begin(SSID_DRONE, MDP_DRONE);
  Serial.printf("wifi : recherche de %s", SSID_DRONE);
  uint32_t t = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t < ATTENTE_DRONE_MS) {
    delay(250);
    Serial.print('.');
  }
  if (WiFi.status() == WL_CONNECTED) {
    mode_reseau = "drone";
    Serial.printf("\nwifi : sur le drone, %s, rssi %d\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
  } else {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(SSID_BANC, MDP_BANC);
    mode_reseau = "banc";
    Serial.printf("\nwifi : drone absent, reseau de banc %s / %s, %s\n", SSID_BANC,
                  MDP_BANC, WiFi.softAPIP().toString().c_str());
  }
  serveurs();
  Serial.println("pret : /stream sur le port 81, /capture et /etat sur le port 80");
}

// Bench path over the USB cable, so the camera can be tested and calibrated
// without leaving the PC's own network: 'j' returns one frame as
// "JPG" + 4-byte little-endian length + the JPEG; 'e' returns the /etat
// JSON as one "ETAT{...}" line.
void loop() {
  int c = Serial.available() ? Serial.read() : -1;
  if (c == 'e') {
    char j[288];
    etat_json(j, sizeof j);
    Serial.printf("ETAT%s\n", j);
  }
  if (c == 'j') {
    images_usb++;
    camera_fb_t *fb = esp_camera_fb_get();
    uint32_t n = fb ? fb->len : 0;
    Serial.write((const uint8_t *)"JPG", 3);
    Serial.write((const uint8_t *)&n, 4);
    if (fb) {
      Serial.write(fb->buf, fb->len);
      esp_camera_fb_return(fb);
    }
  }
  delay(1);
}
