// BT Gradyometre v7.2 - cift FGM-3 Pro / ESP32-S3 mini
// Pinler: S1=GPIO5, S2=GPIO6, Pil=GPIO1 (18k+2,2k ust, 10k alt, 2S)
// Wi-Fi: "Gradyo" / 12345678  ->  http://192.168.4.1
// Guncelleme: http://192.168.4.1/update
//
// Olcum: iki sayac (PCNT) her iki kenari sayar (2x cozunurluk).
// 10 ms'de bir okunur; son 0,4 sn icin en kucuk kareler egimi ile frekans
// hesaplanir (uc nokta farkindan ~2 kat daha az kuantalama gurultusu).
// Sonra 5'li medyan ile tek seferlik parazitler atilir.

#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <Preferences.h>
#include "driver/pcnt.h"
#include "esp_timer.h"
#include "page.h"
#include "snd.h"           // acilis sesleri
#include "icon.h"          // ana ekran simgesi

#define FW_VER "7.2"

// ---------- Donanim ----------
const int   PIN_S1  = 5;
const int   PIN_S2  = 6;
const int   PIN_BAT = 1;
const float BAT_DIV = (18.0f + 2.2f + 10.0f) / 10.0f;   // 3,02
const char* AP_SSID = "Gradyo";
const char* AP_PASS = "12345678";

// ---------- Olcum ayarlari ----------
const int     SAMPLE_MS = 10;       // sayac okuma araligi
const int     WIN_N     = 40;       // normal: 40 x 10 ms = 0,4 sn olcum penceresi
const int     WIN_D     = 150;      // derin mod: 1,5 sn (gurultu ~5 kat daha az, tepki yavas)
const int     RING      = 160;      // en buyuk pencereden buyuk
volatile int  WIN       = WIN_N;
volatile bool deepOn    = false;
const int32_t PCNT_MOD  = 32767;    // sayac 0..32766 doner
const float   F_MIN     = 40000;    // gecerli sensor frekans araligi (Hz)
const float   F_MAX     = 300000;

const float AUTO_TAU_S  = 60.0f;    // oto-denge (varsayilan KAPALI)
const float AUTO_BAND   = 3.0f;
const float VOLT_PER_HZ = 0.002f;   // arayuz olcegi (8,5 taban)

// ---------- Paylasilan durum ----------
WebServer server(80);
Preferences prefs;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

volatile float outF1 = 0, outF2 = 0, outD = 0;
volatile bool  outS1 = false, outS2 = false;
volatile bool  autoOn = false;
volatile bool  zeroReq = false;
float zeroOffset = 0;

float battV = 0;
int   battPct = 0;
uint32_t lastBat = 0;
String lastCsv;

// ---------- Sayac ----------
void setupPcnt(pcnt_unit_t unit, int pin) {
  pcnt_config_t c = {};
  c.pulse_gpio_num = pin;
  c.ctrl_gpio_num  = PCNT_PIN_NOT_USED;
  c.channel   = PCNT_CHANNEL_0;
  c.unit      = unit;
  c.pos_mode  = PCNT_COUNT_INC;     // yukselen kenar
  c.neg_mode  = PCNT_COUNT_INC;     // dusen kenar  -> 2 x frekans
  c.lctrl_mode = PCNT_MODE_KEEP;
  c.hctrl_mode = PCNT_MODE_KEEP;
  c.counter_h_lim = PCNT_MOD;
  c.counter_l_lim = 0;
  pcnt_unit_config(&c);
  pcnt_set_filter_value(unit, 40);  // 0,5 us'den kisa darbeleri yok say
  pcnt_filter_enable(unit);
  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);
}

static float med5(const float* x) {
  float a[5];
  for (int i = 0; i < 5; i++) a[i] = x[i];
  for (int i = 1; i < 5; i++) {
    float v = a[i]; int j = i - 1;
    while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
    a[j + 1] = v;
  }
  return a[2];
}

// En kucuk kareler egimi: pencere icindeki (zaman, toplam kenar) noktalari
static double lsSlope(const uint64_t* cum, const int64_t* ts, int newest) {
  const int WIN = ::WIN;
  int oldest = (newest - WIN + 1 + RING) % RING;
  double sx = 0, sy = 0, sxx = 0, sxy = 0;
  for (int k = 0; k < WIN; k++) {
    int i = (oldest + k) % RING;
    double x = (double)(ts[i] - ts[oldest]) * 1e-6;
    double y = (double)(cum[i] - cum[oldest]);
    sx += x; sy += y; sxx += x * x; sxy += x * y;
  }
  double den = WIN * sxx - sx * sx;
  if (den <= 0) return 0;
  return (WIN * sxy - sx * sy) / den;   // kenar / sn
}

// ---------- Olcum gorevi (cekirdek 1, Wi-Fi'dan bagimsiz) ----------
void sampleTask(void*) {
  static uint64_t c1[RING], c2[RING];
  static int64_t  ts[RING];
  uint64_t tot1 = 0, tot2 = 0;
  int16_t p1 = 0, p2 = 0;
  uint32_t n = 0;
  float h1[5] = {0}, h2[5] = {0};
  int hi = 0, hn = 0;

  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(SAMPLE_MS));

    int16_t a = 0, b = 0; int64_t t;
    portENTER_CRITICAL(&mux);
    pcnt_get_counter_value(PCNT_UNIT_0, &a);
    pcnt_get_counter_value(PCNT_UNIT_1, &b);
    t = esp_timer_get_time();
    portEXIT_CRITICAL(&mux);

    int32_t d1 = (int32_t)a - p1; if (d1 < 0) d1 += PCNT_MOD;
    int32_t d2 = (int32_t)b - p2; if (d2 < 0) d2 += PCNT_MOD;
    p1 = a; p2 = b;
    tot1 += d1; tot2 += d2;

    int idx = n % RING;
    c1[idx] = tot1; c2[idx] = tot2; ts[idx] = t;
    n++;
    if (n < (uint32_t)WIN) continue;

    float f1 = (float)(lsSlope(c1, ts, idx) * 0.5);
    float f2 = (float)(lsSlope(c2, ts, idx) * 0.5);
    bool ok1 = f1 > F_MIN && f1 < F_MAX;
    bool ok2 = f2 > F_MIN && f2 < F_MAX;

    h1[hi] = f1; h2[hi] = f2; hi = (hi + 1) % 5;
    if (hn < 5) hn++;
    float m1 = (hn == 5) ? med5(h1) : f1;
    float m2 = (hn == 5) ? med5(h2) : f2;
    float raw = m1 - m2;

    portENTER_CRITICAL(&mux);
    if (zeroReq) { zeroOffset = raw; zeroReq = false; }
    float g = raw - zeroOffset;
    if (ok1 && ok2 && autoOn && fabsf(g) < AUTO_BAND) {
      zeroOffset += g * ((SAMPLE_MS / 1000.0f) / AUTO_TAU_S);
      g = raw - zeroOffset;
    }
    outF1 = m1; outF2 = m2;
    outS1 = ok1; outS2 = ok2;
    outD = (ok1 && ok2) ? g : 0;
    portEXIT_CRITICAL(&mux);
  }
}

// ---------- Pil (2S Li-ion) ----------
void readBattery() {
  uint32_t s = 0;
  for (int i = 0; i < 32; i++) s += analogReadMilliVolts(PIN_BAT);
  float v = (s / 32.0f) / 1000.0f * BAT_DIV;
  battV = (battV < 1.0f) ? v : battV * 0.8f + v * 0.2f;
  float c = battV / 2.0f;
  static const float tv[] = {3.30f, 3.50f, 3.65f, 3.73f, 3.80f, 3.87f, 3.95f, 4.05f, 4.18f};
  static const int   tp[] = {0, 5, 15, 30, 45, 60, 75, 90, 100};
  int p;
  if (c <= tv[0]) p = 0;
  else if (c >= tv[8]) p = 100;
  else {
    p = 0;
    for (int i = 0; i < 8; i++)
      if (c < tv[i + 1]) { p = tp[i] + (int)((c - tv[i]) / (tv[i + 1] - tv[i]) * (tp[i + 1] - tp[i])); break; }
  }
  if (battV < 4.0f) p = -1;          // pil bagli degil / USB
  battPct = p;
}

// ---------- Web ----------
const char UPDATE_PAGE[] PROGMEM = R"rawliteral(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Güncelleme</title></head>
<body style="background:#05070b;color:#e8eef6;font-family:system-ui,sans-serif;padding:56px 22px;text-align:center">
<div style="font-weight:800;letter-spacing:3px;color:#2f8cff">BT TEKNOLOJİ</div>
<h2 style="margin:10px 0 28px">Yazılım Güncelleme</h2>
<form method="POST" action="/update" enctype="multipart/form-data">
<input type="file" name="firmware" accept=".bin" style="font-size:16px"><br><br>
<button style="font-size:20px;padding:14px 34px;border:0;border-radius:14px;background:#2f8cff;color:#fff">YÜKLE</button></form>
<p style="color:#7d8896;margin-top:26px">Yükleme bitince cihaz yeniden başlar.</p>
</body></html>)rawliteral";

void sendPage() {
  server.sendHeader("Content-Encoding", "gzip");
  server.sendHeader("Cache-Control", "no-cache");
  server.send_P(200, "text/html", (const char*)PAGE_GZ, PAGE_GZ_LEN);
}

void handleData() {
  float f1, f2, d; bool s1, s2, au;
  portENTER_CRITICAL(&mux);
  f1 = outF1; f2 = outF2; d = outD; s1 = outS1; s2 = outS2; au = autoOn;
  portEXIT_CRITICAL(&mux);
  bool ok = s1 && s2;
  char buf[300];
  snprintf(buf, sizeof(buf),
    "{\"volt\":%.5f,\"raw\":%.2f,\"cal\":0,\"d\":%.2f,\"f1\":%.1f,\"f2\":%.1f,"
    "\"s1\":%s,\"s2\":%s,\"ok\":%s,\"auto\":%s,\"bat\":%d,\"v\":%.2f,\"up\":%lu,\"deep\":%s,\"ver\":\"" FW_VER "\"}",
    8.5f + d * VOLT_PER_HZ, d, d, f1, f2,
    s1 ? "true" : "false", s2 ? "true" : "false", ok ? "true" : "false", au ? "true" : "false",
    battPct, battV, (unsigned long)(millis() / 1000), deepOn ? "true" : "false");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
}

void sendSnd(const unsigned char* d, unsigned int n) {
  server.sendHeader("Cache-Control", "max-age=86400");
  server.send_P(200, "audio/mpeg", (const char*)d, n);
}

void handleZero() {
  portENTER_CRITICAL(&mux);
  zeroReq = true;
  portEXIT_CRITICAL(&mux);
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleDeep() {
  bool d = !deepOn;
  if (server.hasArg("on")) d = server.arg("on") == "1";
  deepOn = d;
  WIN = d ? WIN_D : WIN_N;
  prefs.putBool("deep", d);
  server.send(200, "application/json", d ? "{\"deep\":true}" : "{\"deep\":false}");
}

void handleAuto() {
  portENTER_CRITICAL(&mux);
  autoOn = !autoOn;
  bool a = autoOn;
  portEXIT_CRITICAL(&mux);
  prefs.putBool("auto", a);
  server.send(200, "application/json", a ? "{\"auto\":true}" : "{\"auto\":false}");
}

void handleSaveScan() {
  lastCsv = server.arg("plain");
  if (lastCsv.length() > 60000) lastCsv = lastCsv.substring(0, 60000);
  server.send(200, "text/plain", "ok");
}

void handleExport() {
  server.sendHeader("Content-Disposition", "attachment; filename=\"tarama.csv\"");
  server.send(200, "text/csv", lastCsv.length() ? lastCsv : String("x,y,deger,derinlik\n"));
}

void setupUpdate() {
  server.on("/update", HTTP_GET, []() { server.send_P(200, "text/html", UPDATE_PAGE); });
  server.on("/update", HTTP_POST, []() {
    bool ok = !Update.hasError();
    server.send(200, "text/html; charset=utf-8",
      ok ? "<meta charset=utf-8><body style='background:#05070b;color:#28c355;font:20px sans-serif;text-align:center;padding:80px'>✓ Güncellendi, yeniden başlıyor…</body>"
         : "<meta charset=utf-8><body style='background:#05070b;color:#e8554a;font:20px sans-serif;text-align:center;padding:80px'>✗ Hata — tekrar deneyin</body>");
    delay(600);
    if (ok) ESP.restart();
  }, []() {
    HTTPUpload& up = server.upload();
    if (up.status == UPLOAD_FILE_START)      Update.begin(UPDATE_SIZE_UNKNOWN);
    else if (up.status == UPLOAD_FILE_WRITE) Update.write(up.buf, up.currentSize);
    else if (up.status == UPLOAD_FILE_END)   Update.end(true);
  });
}

// ---------- Ana ----------
void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BAT, ADC_11db);

  prefs.begin("gradyo", false);
  autoOn = prefs.getBool("auto", false);
  deepOn = prefs.getBool("deep", false);
  WIN = deepOn ? WIN_D : WIN_N;

  setupPcnt(PCNT_UNIT_0, PIN_S1);
  setupPcnt(PCNT_UNIT_1, PIN_S2);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 3);
  WiFi.setSleep(false);

  server.on("/", sendPage);
  server.on("/index.html", sendPage);
  server.on("/data", handleData);
  server.on("/zero", handleZero);
  server.on("/calibrate", handleZero);
  server.on("/auto", handleAuto);
  server.on("/deep", handleDeep);
  server.on("/savescan", HTTP_POST, handleSaveScan);
  server.on("/manifest.json", []() {
    server.sendHeader("Cache-Control", "max-age=86400");
    server.send(200, "application/manifest+json",
      "{\"name\":\"BT Gradyometre\",\"short_name\":\"BT Gradyo\",\"start_url\":\"/\",\"display\":\"standalone\",\"orientation\":\"portrait\","
      "\"background_color\":\"#03050a\",\"theme_color\":\"#03050a\",\"icons\":[{\"src\":\"/icon192.png\",\"sizes\":\"192x192\",\"type\":\"image/png\"},"
      "{\"src\":\"/icon512.png\",\"sizes\":\"512x512\",\"type\":\"image/png\",\"purpose\":\"any maskable\"}]}");
  });
  server.on("/icon192.png", []() { server.sendHeader("Cache-Control", "max-age=86400"); server.send_P(200, "image/png", (const char*)icon192_png, icon192_png_len); });
  server.on("/icon512.png", []() { server.sendHeader("Cache-Control", "max-age=86400"); server.send_P(200, "image/png", (const char*)icon512_png, icon512_png_len); });
  server.on("/snd/ready.mp3", []() { sendSnd(snd_ready_mp3, snd_ready_mp3_len); });
  server.on("/snd/wait.mp3",  []() { sendSnd(snd_wait_mp3,  snd_wait_mp3_len);  });
  server.on("/export.csv", handleExport);
  server.onNotFound(sendPage);
  setupUpdate();
  server.begin();

  ArduinoOTA.setHostname("gradyo");
  ArduinoOTA.begin();

  readBattery();
  xTaskCreatePinnedToCore(sampleTask, "samp", 4096, NULL, 5, NULL, 1);
  Serial.println("BT Gradyometre v" FW_VER " hazir. 192.168.4.1");
}

void loop() {
  server.handleClient();
  ArduinoOTA.handle();
  if (millis() - lastBat > 1000) {
    lastBat = millis();
    readBattery();
  }
  delay(1);
}
