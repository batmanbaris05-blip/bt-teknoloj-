// Gradyometre v4.0 - cift FGM-3 / ESP32-S3
// Pinler: S1=GPIO5, S2=GPIO6, Pil=GPIO1 (18k+2,2k ust, 10k alt)
// Wi-Fi: "Gradyo" / 12345678  ->  http://192.168.4.1
// Kablosuz guncelleme: http://192.168.4.1/update  veya Arduino IDE ag portu "gradyo"

#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include "driver/pcnt.h"
#include "esp_timer.h"

// ---------- Ayarlar ----------
const int   PIN_S1  = 5;
const int   PIN_S2  = 6;
const int   PIN_BAT = 1;
const float BAT_DIV = (18.0 + 2.2 + 10.0) / 10.0;  // 3.02
const float BAT_CAL = 1.0;                          // multimetreyle olcup duzelt
const char* AP_SSID = "Gradyo";
const char* AP_PASS = "12345678";

const int      SAMPLE_MS = 20;      // sayaci 20 ms'de bir oku
const int      WINDOW    = 50;      // 50 x 20 ms = 1 sn olcum penceresi
const int      RING      = 64;      // WINDOW'dan buyuk olmali
const int32_t  PCNT_MOD  = 32767;   // sayac 0..32766 doner

const float AUTO_TAU_S  = 40.0;     // oto-denge zaman sabiti (sn)
const float AUTO_BAND   = 6.0;      // sadece |fark| bu degerin altindayken kaymayi takip et (Hz)
const float SMOOTH      = 0.35;     // ekran yumusatma (0..1, kucuk = daha yumusak)
const float PEAK_DECAY  = 0.998;    // tepe degeri her 20 ms de azalir
const float VOLT_PER_HZ = 0.002;    // arayuz olcegi: 50 Hz fark = tam sapma

// ---------- Durum ----------
WebServer server(80);
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// olcum gorevi tarafindan yazilir, mux ile korunur
volatile float outF1 = 0, outF2 = 0, outD = 0, outPeak = 0;
volatile bool  outOk = false;
volatile bool  autoOn = true;
float zeroOffset = 0;
float rawDiff = 0;                 // medyan filtreli S1-S2

float battV = 0;
int   battPct = 0;
uint32_t lastBat = 0;

// ---------- Sayac ----------
void setupPcnt(pcnt_unit_t unit, int pin) {
  pcnt_config_t cfg = {};
  cfg.pulse_gpio_num = pin;
  cfg.ctrl_gpio_num  = PCNT_PIN_NOT_USED;
  cfg.channel   = PCNT_CHANNEL_0;
  cfg.unit      = unit;
  cfg.pos_mode  = PCNT_COUNT_INC;
  cfg.neg_mode  = PCNT_COUNT_DIS;
  cfg.lctrl_mode = PCNT_MODE_KEEP;
  cfg.hctrl_mode = PCNT_MODE_KEEP;
  cfg.counter_h_lim = PCNT_MOD;
  cfg.counter_l_lim = 0;
  pcnt_unit_config(&cfg);
  pcnt_set_filter_value(unit, 40);   // ~0,5 us'den kisa girisleri yok say
  pcnt_filter_enable(unit);
  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);
}

float med5(const float *x) {
  float a[5];
  for (int i = 0; i < 5; i++) a[i] = x[i];
  for (int i = 1; i < 5; i++) {
    float v = a[i]; int j = i - 1;
    while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
    a[j + 1] = v;
  }
  return a[2];
}

// ---------- Olcum gorevi (ayri gorev, Wi-Fi'dan etkilenmez) ----------
void sampleTask(void *) {
  static uint64_t cum1[RING], cum2[RING];
  static int64_t  ts[RING];
  uint64_t tot1 = 0, tot2 = 0;
  int16_t prev1 = 0, prev2 = 0;
  uint32_t n = 0;
  float h1[5] = {0}, h2[5] = {0};
  int hi = 0, hFilled = 0;
  float smooth = 0, peak = 0;
  int silent = 0;

  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(SAMPLE_MS));

    // iki sayaci ve zamani ayni anda oku (zaman kaymasi parazit yapar)
    int16_t c1 = 0, c2 = 0;
    int64_t t;
    portENTER_CRITICAL(&mux);
    pcnt_get_counter_value(PCNT_UNIT_0, &c1);
    pcnt_get_counter_value(PCNT_UNIT_1, &c2);
    t = esp_timer_get_time();
    portEXIT_CRITICAL(&mux);

    int32_t d1 = (int32_t)c1 - prev1; if (d1 < 0) d1 += PCNT_MOD;
    int32_t d2 = (int32_t)c2 - prev2; if (d2 < 0) d2 += PCNT_MOD;
    prev1 = c1; prev2 = c2;
    tot1 += d1; tot2 += d2;

    n++;
    int idx = n % RING;
    cum1[idx] = tot1; cum2[idx] = tot2; ts[idx] = t;
    if (n <= (uint32_t)WINDOW) continue;

    int old = (n - WINDOW) % RING;
    double dt = (double)(ts[idx] - ts[old]) * 1e-6;
    if (dt <= 0) continue;
    float f1 = (float)((cum1[idx] - cum1[old]) / dt);
    float f2 = (float)((cum2[idx] - cum2[old]) / dt);

    bool ok = (f1 > 5000 && f2 > 5000);
    if (!ok) { silent++; } else { silent = 0; }

    // medyan filtre: tek seferlik parazitleri atar
    h1[hi] = f1; h2[hi] = f2;
    hi = (hi + 1) % 5;
    if (hFilled < 5) hFilled++;
    float m1 = f1, m2 = f2;
    if (hFilled == 5) { m1 = med5(h1); m2 = med5(h2); }
    float diff = m1 - m2;

    portENTER_CRITICAL(&mux);
    rawDiff = diff;
    float g = diff - zeroOffset;
    if (ok && autoOn && fabsf(g) < AUTO_BAND) {
      zeroOffset += g * ((SAMPLE_MS / 1000.0f) / AUTO_TAU_S);
      g = diff - zeroOffset;
    }
    smooth += SMOOTH * (g - smooth);
    peak *= PEAK_DECAY;
    if (fabsf(smooth) > peak) peak = fabsf(smooth);
    outF1 = m1; outF2 = m2;
    outD = ok ? smooth : 0;
    outPeak = ok ? peak : 0;
    outOk = (silent < 50);
    portEXIT_CRITICAL(&mux);
  }
}

// ---------- Pil ----------
void readBattery() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(PIN_BAT);
  float v = (sum / 16.0f) / 1000.0f * BAT_DIV * BAT_CAL;
  battV = (battV == 0) ? v : battV * 0.7f + v * 0.3f;
  float c = battV / 2.0f;  // 2S: hucre basina
  static const float tv[] = {3.30, 3.50, 3.65, 3.75, 3.85, 3.95, 4.05, 4.20};
  static const int   tp[] = {0, 5, 20, 40, 55, 70, 85, 100};
  if (c <= tv[0]) battPct = 0;
  else if (c >= tv[7]) battPct = 100;
  else {
    for (int i = 0; i < 7; i++) {
      if (c < tv[i + 1]) {
        battPct = tp[i] + (int)((c - tv[i]) / (tv[i + 1] - tv[i]) * (tp[i + 1] - tp[i]));
        break;
      }
    }
  }
}

// ---------- Web sayfasi ----------
#include "page.h"

const char UPDATE_PAGE[] PROGMEM = R"rawliteral(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"></head>
<body style="background:#111;color:#eee;font-family:sans-serif;padding:60px 20px;text-align:center">
<h2>Kablosuz güncelleme</h2>
<form method="POST" action="/update" enctype="multipart/form-data">
<input type="file" name="firmware" accept=".bin"><br><br>
<button style="font-size:22px;padding:14px 26px">YÜKLE</button></form>
</body></html>)rawliteral";

void handleData() {
  float f1, f2, d, pk; bool ok, au;
  portENTER_CRITICAL(&mux);
  f1 = outF1; f2 = outF2; d = outD; pk = outPeak; ok = outOk; au = autoOn;
  portEXIT_CRITICAL(&mux);
  // SURUM-42 arayuzu "volt" bekler: 8,5 taban + fark(Hz) x 0,002  (50 Hz = tam skala)
  float volt = 8.5f + d * VOLT_PER_HZ;
  char buf[260];
  snprintf(buf, sizeof(buf),
           "{\"f1\":%.2f,\"f2\":%.2f,\"d\":%.2f,\"pk\":%.2f,\"ok\":%s,\"auto\":%s,\"bat\":%d,\"v\":%.2f,\"volt\":%.5f,\"raw\":%.2f,\"cal\":0}",
           f1, f2, d, pk, ok ? "true" : "false", au ? "true" : "false", battPct, battV, volt, d);
  server.send(200, "application/json", buf);
}


// ---- Eski BT arayuzu uyumu ----
void handleIonic() {
  float d; bool ok;
  portENTER_CRITICAL(&mux);
  d = outD; ok = outOk;
  portEXIT_CRITICAL(&mux);
  float volt = fabsf(d) / 40.0f; if (volt > 5.0f) volt = 5.0f;   // 1 Hz ~ %1 (hassasiyet 20'de)
  char buf[220];
  snprintf(buf, sizeof(buf),
           "{\"volt\":%.3f,\"adc\":%d,\"pil\":%d,\"sd\":%.2f,\"fluxdev\":%.4f,\"groundvolt\":%.3f,\"ok\":%s}",
           volt, (int)(volt / 5.0f * 4095), battPct, d, d / 40.0f, volt, ok ? "true" : "false");
  server.send(200, "application/json", buf);
}

void handleCalibrate() {
  portENTER_CRITICAL(&mux);
  zeroOffset = rawDiff;
  outD = 0; outPeak = 0;
  portEXIT_CRITICAL(&mux);
  server.send(200, "application/json", "{\"ok\":true,\"offset\":0.0}");
}

void handleOk() { server.send(200, "application/json", "{\"ok\":true}"); }


String lastCsv;
void handleSaveScan() {
  lastCsv = server.arg("plain");
  if (lastCsv.length() > 60000) lastCsv = lastCsv.substring(0, 60000);
  server.send(200, "text/plain", "ok");
}
void handleExport() {
  server.sendHeader("Content-Disposition", "attachment; filename=\"tarama.csv\"");
  server.send(200, "text/csv", lastCsv.length() ? lastCsv : String("x,y,deger,derinlik\n"));
}

void handleZero() {
  portENTER_CRITICAL(&mux);
  zeroOffset = rawDiff;
  outD = 0; outPeak = 0;
  portEXIT_CRITICAL(&mux);
  server.send(200, "text/plain", "ok");
}

void handleAuto() {
  portENTER_CRITICAL(&mux);
  autoOn = !autoOn;
  portEXIT_CRITICAL(&mux);
  server.send(200, "text/plain", "ok");
}

void setupUpdate() {
  server.on("/update", HTTP_GET, []() { server.send_P(200, "text/html", UPDATE_PAGE); });
  server.on("/update", HTTP_POST, []() {
    bool ok = !Update.hasError();
    server.send(200, "text/plain", ok ? "Tamam, yeniden basliyor..." : "HATA, tekrar dene");
    delay(500);
    if (ok) ESP.restart();
  }, []() {
    HTTPUpload &up = server.upload();
    if (up.status == UPLOAD_FILE_START) {
      Update.begin(UPDATE_SIZE_UNKNOWN);
    } else if (up.status == UPLOAD_FILE_WRITE) {
      Update.write(up.buf, up.currentSize);
    } else if (up.status == UPLOAD_FILE_END) {
      Update.end(true);
    }
  });
}

// ---------- Ana ----------
void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BAT, ADC_11db);
  setupPcnt(PCNT_UNIT_0, PIN_S1);
  setupPcnt(PCNT_UNIT_1, PIN_S2);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);

  auto sendPage = []() {
    server.sendHeader("Content-Encoding", "gzip");
    server.sendHeader("Cache-Control", "no-cache");
    server.send_P(200, "text/html", (const char*)PAGE_GZ, PAGE_GZ_LEN);
  };
  server.on("/", sendPage);
  server.on("/index.html", sendPage);
  server.on("/savescan", HTTP_POST, handleSaveScan);
  server.on("/export.csv", handleExport);
  server.on("/data", handleData);
  server.on("/zero", handleZero);
  server.on("/auto", handleAuto);
  server.on("/ionic", handleIonic);
  server.on("/calibrate", handleCalibrate);
  server.on("/status", handleOk);
  server.on("/ping", handleOk);
  server.on("/stop", handleOk);
  setupUpdate();
  server.begin();

  ArduinoOTA.setHostname("gradyo");
  ArduinoOTA.begin();

  readBattery();
  xTaskCreatePinnedToCore(sampleTask, "samp", 4096, NULL, 5, NULL, 1);
  Serial.println("Gradyometre v4.0 hazir. 192.168.4.1");
}

void loop() {
  server.handleClient();
  ArduinoOTA.handle();
  if (millis() - lastBat > 2000) {
    lastBat = millis();
    readBattery();
    Serial.printf("S1=%.1f S2=%.1f fark=%.2f pil=%.2fV %d%%\n",
                  outF1, outF2, outD, battV, battPct);
  }
  delay(1);
}
