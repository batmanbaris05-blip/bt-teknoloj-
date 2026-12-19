// BT Technology - ESP32 ekranli (1.9" ST7789 320x170) surum
// Menu: FREKANS ve IYONIK. Encoder: 25 (CLK), 26 (DT), 27 (SW).
// Sensor: GPIO36 (iyonik = analog voltaj, frekans = kare dalga sayimi).
// Pil: GPIO34 (100k + 47k bolucu). Buzzer: GPIO33 (pasif).
// Ekran: ST7789 (CS 15, DC 2, RST 4, BL 32, MOSI 23, SCK 18).
// Wi-Fi: BT-TECHNOLOGY / 12345678, adres 192.168.4.1
//
// UYARI: Bu kod derlenip cihazda test edilmedi.

#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <driver/pcnt.h>

// Her guncellemede bu surum numarasini artir (ornek: v2, v3).
#define FW_VERSION "v1"

// ---------- Pinler ----------
#define PIN_TFT_CS   15
#define PIN_TFT_DC    2
#define PIN_TFT_RST   4
#define PIN_TFT_BL   21
#define PIN_TFT_MOSI 13
#define PIN_TFT_SCLK 14
#define PIN_ENC_A    25
#define PIN_ENC_B    26
#define PIN_ENC_SW   27
#define PIN_SENSOR   36
#define PIN_BAT      34
#define PIN_BUZZER   33

// ---------- Ayarlar ----------
const char *AP_SSID = "BT-TECHNOLOGY";
const char *AP_PASS = "12345678";
const float ESIK_V  = 0.8;       // iyonik esik (volt)
const float VBAT_LO = 3.3, VBAT_HI = 4.2;

SPIClass tftSPI(HSPI);
Adafruit_ST7789 tft(&tftSPI, PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
WebServer server(80);

// ---------- Durum ----------
enum Screen { MENU, IONIC, FREKANS };
Screen screen = MENU;
int menuSel = 0;                  // 0 FREKANS, 1 IONIC
int metalSel = 0;
const char *METALLER[] = {"ALTIN","GUMUS","BRONZ","BOSLUK","KURSUN","ALIMINYUM","BAKIR","ELMAS","SU","MERMER","MUCEVHER"};
const int FREKANSLAR[] = {5100,8700,11300,700,4000,7000,11700,12700,10000,2300,5500};
const int N_METAL = 11;

float volt = 0;                   // iyonik icin pin voltaji (V)
float freqHz = 0;                 // frekans modu icin Hz
int   batPct = 0;
float batV = 0;
uint32_t lastSample = 0, lastBat = 0, lastBeep = 0;

// Encoder
volatile int encDelta = 0;
volatile uint8_t lastAB = 0;

// Dosya: encoder kesmesi (CLK degisince DT okunur)
void IRAM_ATTR encISR() {
  uint8_t a = digitalRead(PIN_ENC_A);
  uint8_t b = digitalRead(PIN_ENC_B);
  uint8_t ab = (a << 1) | b;
  if (ab == lastAB) return;
  // basit yon tespiti
  if ((lastAB == 0b00 && ab == 0b01) || (lastAB == 0b01 && ab == 0b11) ||
      (lastAB == 0b11 && ab == 0b10) || (lastAB == 0b10 && ab == 0b00)) encDelta++;
  else if ((lastAB == 0b00 && ab == 0b10) || (lastAB == 0b10 && ab == 0b11) ||
           (lastAB == 0b11 && ab == 0b01) || (lastAB == 0b01 && ab == 0b00)) encDelta--;
  lastAB = ab;
}

// ---------- Frekans sayaci (PCNT, 36 pini) ----------
// Iyonik modunda ADC kullanilir, frekans modunda bu sayac calisir.
bool pcntOn = false;
void pcntStart() {
  if (pcntOn) return;
  pcnt_config_t c = {};
  c.pulse_gpio_num = PIN_SENSOR;
  c.ctrl_gpio_num  = PCNT_PIN_NOT_USED;
  c.channel   = PCNT_CHANNEL_0;
  c.unit      = PCNT_UNIT_0;
  c.pos_mode  = PCNT_COUNT_INC;
  c.neg_mode  = PCNT_COUNT_DIS;
  c.lctrl_mode = PCNT_MODE_KEEP;
  c.hctrl_mode = PCNT_MODE_KEEP;
  c.counter_h_lim = 32000;
  c.counter_l_lim = 0;
  pcnt_unit_config(&c);
  pcnt_set_filter_value(PCNT_UNIT_0, 40);
  pcnt_filter_enable(PCNT_UNIT_0);
  pcnt_counter_pause(PCNT_UNIT_0);
  pcnt_counter_clear(PCNT_UNIT_0);
  pcnt_counter_resume(PCNT_UNIT_0);
  pcntOn = true;
}
void pcntStop() {
  if (!pcntOn) return;
  pcnt_counter_pause(PCNT_UNIT_0);
  pcnt_counter_clear(PCNT_UNIT_0);
  pcntOn = false;
}
uint32_t pcntLastTs = 0;
int16_t pcntLastCnt = 0;
void sampleFreq() {
  if (!pcntOn) return;
  int16_t cnt = 0;
  pcnt_get_counter_value(PCNT_UNIT_0, &cnt);
  uint32_t now = millis();
  float dt = (now - pcntLastTs) / 1000.0;
  if (dt > 0.2) {
    freqHz = (cnt - pcntLastCnt) / dt;
    pcntLastCnt = cnt;
    pcntLastTs = now;
  }
}

// ---------- Okuma ----------
void readSensors() {
  volt = analogReadMilliVolts(PIN_SENSOR) / 1000.0;
  if (millis() - lastBat > 2000) {
    lastBat = millis();
    batV = analogReadMilliVolts(PIN_BAT) / 1000.0 * (147.0 / 47.0);
    float p = (batV - VBAT_LO) / (VBAT_HI - VBAT_LO) * 100.0;
    batPct = constrain((int)p, 0, 100);
  }
}

// ---------- Ekran cizim ----------
const uint16_t COL_ON[] = {0x9D44, 0xBB82, 0xE249};    // ZAYIF sari-yesil, GUCLU kehribar, COK GUCLU kirmizi
const uint16_t COL_GRAY = 0x2104;

void drawHeader(const char *title) {
  tft.fillRect(0, 0, 320, 22, ST77XX_BLACK);
  tft.setTextColor(ST77XX_CYAN);
  tft.setTextSize(1);
  tft.setCursor(6, 6);
  tft.print("BT");
  tft.setCursor(40, 6);
  tft.print(title);
  // pil
  int bx = 268;
  tft.drawRect(bx, 5, 36, 12, ST77XX_WHITE);
  uint16_t c = batPct > 50 ? ST77XX_GREEN : batPct > 20 ? ST77XX_YELLOW : ST77XX_RED;
  tft.fillRect(bx + 2, 7, (32 * batPct) / 100, 8, c);
  tft.fillRect(bx + 2 + (32 * batPct) / 100, 7, 32 - (32 * batPct) / 100, 8, ST77XX_BLACK);
}

int ionLevel(float v) {
  if (v < ESIK_V) return 0;
  if (v < 1.5) return 1;
  if (v < 3.0) return 2;
  return 3;
}
const char *ION_ETIKET[] = {"YOK", "ZAYIF", "GUCLU", "COK GUCLU"};
const int ION_DOLU[] = {0, 2, 5, 8};

void drawRing(int lvl) {
  const int cx = 160, cy = 96, rOut = 70, rIn = 58;
  const int n = 8;
  for (int i = 0; i < n; i++) {
    float a0 = -M_PI / 2 + i * (2 * M_PI / n) + 0.06;
    float a1 = a0 + 2 * M_PI / n - 0.12;
    uint16_t col = (i < ION_DOLU[lvl]) ? COL_ON[lvl > 0 ? lvl - 1 : 0] : COL_GRAY;
    // yay ciz (basit poligon)
    const int steps = 10;
    for (int s = 0; s < steps; s++) {
      float ta = a0 + (a1 - a0) * s / steps;
      float tb = a0 + (a1 - a0) * (s + 1) / steps;
      int x1o = cx + cos(ta) * rOut, y1o = cy + sin(ta) * rOut;
      int x2o = cx + cos(tb) * rOut, y2o = cy + sin(tb) * rOut;
      int x1i = cx + cos(ta) * rIn,  y1i = cy + sin(ta) * rIn;
      int x2i = cx + cos(tb) * rIn,  y2i = cy + sin(tb) * rIn;
      tft.fillTriangle(x1o, y1o, x2o, y2o, x2i, y2i, col);
      tft.fillTriangle(x1o, y1o, x2i, y2i, x1i, y1i, col);
    }
  }
}

void drawIonic() {
  int lvl = ionLevel(volt);
  tft.fillRect(0, 22, 320, 148, ST77XX_BLACK);
  drawRing(lvl);
  tft.setTextSize(2);
  tft.setTextColor(lvl == 0 ? ST77XX_WHITE : COL_ON[lvl - 1]);
  const char *t = ION_ETIKET[lvl];
  int w = strlen(t) * 12;
  tft.setCursor(160 - w / 2, 89);
  tft.print(t);
  tft.setTextSize(1);
  tft.setTextColor(0x7BEF);
  tft.setCursor(6, 160);
  tft.printf("Sensor: %.2f V", volt);
}

void drawFreq() {
  tft.fillRect(0, 22, 320, 148, ST77XX_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_YELLOW);
  tft.setCursor(10, 40);
  tft.print(METALLER[metalSel]);
  tft.setTextSize(4);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(10, 80);
  tft.printf("%d", (int)freqHz);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(10, 130);
  tft.print("Hz");
  tft.setTextSize(1);
  tft.setTextColor(0x7BEF);
  tft.setCursor(10, 160);
  tft.printf("Hedef: %d Hz", FREKANSLAR[metalSel]);
}

void drawMenu() {
  tft.fillRect(0, 0, 320, 170, ST77XX_BLACK);
  drawHeader("MENU");
  const char *items[] = {"FREKANS", "IYONIK"};
  for (int i = 0; i < 2; i++) {
    int y = 50 + i * 55;
    uint16_t bg = (i == menuSel) ? ST77XX_BLUE : COL_GRAY;
    tft.fillRoundRect(40, y, 240, 42, 8, bg);
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(70, y + 12);
    tft.print(items[i]);
  }
}

void redraw() {
  if (screen == MENU) { drawMenu(); return; }
  drawHeader(screen == IONIC ? "IYONIK" : "FREKANS");
  if (screen == IONIC) drawIonic(); else drawFreq();
}

// ---------- Buzzer (iyonik) ----------
void ionicBeep() {
  if (screen != IONIC) return;
  int lvl = ionLevel(volt);
  uint32_t interval = (lvl == 0) ? 0 : (lvl == 1 ? 400 : lvl == 2 ? 180 : 80);
  if (lvl == 3) { tone(PIN_BUZZER, 1120); return; }
  if (lvl == 0) { noTone(PIN_BUZZER); return; }
  if (millis() - lastBeep > interval) {
    lastBeep = millis();
    tone(PIN_BUZZER, 1120, 80);
  }
}

// ---------- Encoder ve dugme ----------
uint32_t swDownAt = 0;
bool swWasDown = false;
void handleInput() {
  noInterrupts();
  int d = encDelta; encDelta = 0;
  interrupts();
  if (d != 0) {
    if (screen == MENU) menuSel = (menuSel + (d > 0 ? 1 : -1) + 2) % 2;
    else if (screen == FREKANS) metalSel = (metalSel + (d > 0 ? 1 : -1) + N_METAL) % N_METAL;
    redraw();
  }
  bool down = digitalRead(PIN_ENC_SW) == LOW;
  if (down && !swWasDown) swDownAt = millis();
  if (!down && swWasDown) {
    uint32_t held = millis() - swDownAt;
    if (screen == MENU) {
      screen = (menuSel == 0) ? FREKANS : IONIC;
      if (screen == FREKANS) pcntStart(); else pcntStop();
    } else if (held > 800) {
      screen = MENU; pcntStop();
    }
    redraw();
  }
  swWasDown = down;
}

// ---------- Web (telefon) ----------
const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="tr"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>BT Technology</title></head>
<body style="background:#0a0d13;color:#e8eef7;font-family:Arial;text-align:center;margin:0;padding:16px">
<h2 style="font-weight:500">BT Technology</h2>
<div id="m" style="font-size:18px;margin:10px"></div>
<div id="v" style="font-size:40px;font-weight:500;margin:14px"></div>
<div id="b" style="color:#8fb6ff"></div>
<script>
async function tick(){try{const r=await fetch('/data',{cache:'no-store'});const j=await r.json();
document.getElementById('m').textContent=j.mode;
document.getElementById('v').textContent=j.mode==='IYONIK'?j.lvl:j.hz+' Hz';
document.getElementById('b').textContent='Pil: '+j.bat+'% ('+j.v.toFixed(2)+' V)';}catch(e){}
setTimeout(tick,300);}
tick();
</script></body></html>
)rawliteral";

void handleRoot() { server.send_P(200, "text/html", PAGE); }
void handleData() {
  char buf[240];
  const char *mode = screen == IONIC ? "IYONIK" : screen == FREKANS ? "FREKANS" : "MENU";
  snprintf(buf, sizeof(buf),
           "{\"mode\":\"%s\",\"lvl\":\"%s\",\"hz\":%d,\"v\":%.2f,\"bat\":%d,\"ver\":\"%s\"}",
           mode, ION_ETIKET[ionLevel(volt)], (int)freqHz, volt, batPct, FW_VERSION);
  server.send(200, "application/json", buf);
}

// ---------- Kablosuz guncelleme (/update) ----------
// Telefonda 192.168.4.1/update ac, .bin dosyasini sec ve yukle.
// Yukleme bitince cihaz kendini yeniden baslatir.
const char UPDATE_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="tr"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Guncelleme</title></head>
<body style="background:#0a0d13;color:#e8eef7;font-family:Arial;text-align:center;padding:20px">
<h2 style="font-weight:500">Yazilim guncelleme</h2>
<p>Mevcut surum: FW_VERSION_HERE</p>
<form method="POST" action="/update" enctype="multipart/form-data">
<input type="file" name="firmware" accept=".bin" required><br><br>
<input type="submit" value="Yukle" style="padding:10px 20px;font-size:16px">
</form>
</body></html>
)rawliteral";

void handleUpdatePage() {
  String page = FPSTR(UPDATE_PAGE);
  page.replace("FW_VERSION_HERE", FW_VERSION);
  server.send(200, "text/html", page);
}

void handleUpdateDone() {
  bool ok = !Update.hasError();
  server.send(200, "text/html", ok
    ? "<html><body style='font-family:Arial;text-align:center;background:#0a0d13;color:#e8eef7'><h2>Guncelleme tamam. Cihaz yeniden basliyor.</h2></body></html>"
    : "<html><body style='font-family:Arial;text-align:center;background:#0a0d13;color:#ff6b6b'><h2>Guncelleme basarisiz.</h2></body></html>");
  if (ok) { delay(500); ESP.restart(); }
}

void handleUpdateUpload() {
  HTTPUpload &up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    Serial.printf("Guncelleme basladi: %s\n", up.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf, up.currentSize) != up.currentSize) Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_END) {
    if (Update.end(true)) Serial.printf("Guncelleme bitti: %u byte\n", up.totalSize);
    else Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
  }
}

// ---------- Acilis logosu (beyaz daire, yesil 3D "BT", TECHNOLOGY, ilerleme cubugu) ----------
// Logo RAM'deki tuvalde cizilir, ekrana tek seferde basilir (titreme/yirtilma olmaz).
static GFXcanvas16 *logoTuval = nullptr;
static uint16_t logoKaris(uint16_t p, float t) {   // pikseli acik mavi parlamaya dogru karistir
  float r = ((p >> 11) & 0x1F) * 255.0f / 31.0f, g = ((p >> 5) & 0x3F) * 255.0f / 63.0f, b = (p & 0x1F) * 255.0f / 31.0f;
  r += (180.0f - r) * t; g += (240.0f - g) * t; b += (255.0f - b) * t;
  return tft.color565((uint8_t)r, (uint8_t)g, (uint8_t)b);
}
void logoCiz(int parlaX) {   // parlaX: parlama bandinin ekran x konumu, -1 = parlamasiz
  const int OX = 100, OY = 8, W = 120, H = 120, CX = 60, CY = 60, R = 58;
  if (!logoTuval) logoTuval = new GFXcanvas16(W, H);
  GFXcanvas16 &c = *logoTuval;
  c.fillScreen(ST77XX_BLACK);
  c.fillCircle(CX, CY, R, ST77XX_WHITE);
  c.setFont(); c.setTextSize(7);
  int tx = CX - 42, ty = CY - 28;                  // "BT" ortala (84x56)
  c.setTextColor(0x4208); c.setCursor(tx + 3, ty + 3); c.print("BT");   // gri golge (3D)
  c.setTextColor(0x07E0); c.setCursor(tx, ty);         c.print("BT");   // yesil BT
  if (parlaX >= OX && parlaX < OX + W) {
    static const float alfa[7] = {0.15f, 0.30f, 0.45f, 0.55f, 0.45f, 0.30f, 0.15f};
    for (int k = 0; k < 7; k++) {
      int x = parlaX - 3 + k - OX, dx = x - CX;
      if (x < 0 || x >= W || dx < -R || dx > R) continue;
      int h = (int)sqrtf((float)(R * R - dx * dx));
      for (int y = CY - h; y <= CY + h; y++) c.drawPixel(x, y, logoKaris(c.getPixel(x, y), alfa[k]));
    }
  }
  tft.drawRGBBitmap(OX, OY, c.getBuffer(), W, H);
}
void acilisLogosu() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setFont(); tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK); tft.setTextSize(2);
  tft.setCursor(100, 136); tft.print("TECHNOLOGY");
  tft.drawRect(70, 158, 180, 8, ST77XX_WHITE);
  logoCiz(-1);
  static const int NOTA[6] = {1000, 1150, 1320, 1520, 1750, 2000};
  for (int i = 0; i < 6; i++) {
    tone(PIN_BUZZER, NOTA[i], 55);
    for (int s = 0; s < 2; s++) {
      int idx = i * 2 + s;
      logoCiz(100 + idx * 120 / 13);
      tft.fillRect(71, 159, (int)(178.0 * (idx + 1) / 12.0), 6, 0x07FF);
      delay(70);
    }
  }
  tone(PIN_BUZZER, 1760, 95);  logoCiz(185); delay(200);
  tone(PIN_BUZZER, 2093, 200); logoCiz(210); delay(250);
  noTone(PIN_BUZZER);
  logoCiz(-1);
  tft.fillRect(71, 159, 178, 6, 0x07FF);
  delay(400);
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, LOW);
}

// ---------- Kurulum ----------
void setup() {
  Serial.begin(115200);
  pinMode(PIN_TFT_BL, OUTPUT);
  digitalWrite(PIN_TFT_BL, HIGH);

  tftSPI.begin(PIN_TFT_SCLK, -1, PIN_TFT_MOSI, PIN_TFT_CS);
  tft.init(170, 320);
  tft.setRotation(1);
  tft.fillScreen(ST77XX_BLACK);
  pinMode(PIN_BUZZER, OUTPUT);
  acilisLogosu();

  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
  lastAB = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encISR, CHANGE);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SENSOR, ADC_11db);
  analogSetPinAttenuation(PIN_BAT, ADC_11db);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/update", HTTP_GET, handleUpdatePage);
  server.on("/update", HTTP_POST, handleUpdateDone, handleUpdateUpload);
  server.begin();

  drawMenu();
}

// ---------- Ana dongu ----------
void loop() {
  server.handleClient();
  handleInput();
  readSensors();
  sampleFreq();
  if (millis() - lastSample > 150) {
    lastSample = millis();
    if (screen == IONIC) { drawIonic(); ionicBeep(); }
    else if (screen == FREKANS) { drawFreq(); }
  }
}
