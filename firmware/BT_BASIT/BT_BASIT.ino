// BT TEKNOLOJI - basit surum
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Adafruit_ADS1X15.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>

#define SURUM "B1"
#define TFT_MOSI 13
#define TFT_SCLK 14
#define TFT_CS   15
#define TFT_DC    2
#define TFT_RST   4
#define TFT_BL   21
#define SDA_PIN  19
#define SCL_PIN  18
#define ENC_A    33
#define ENC_B    25
#define BTN_PIN  26
#define TRIG_PIN 32
#define BUZ_PIN  27
#define BAT_PIN  34
#define BAT_ORAN (10.0f / 38.0f)
#define DIV_ORAN 0.6429f

#define AP_ADI   "BT TEKNOLOJI"
#define AP_SIFRE "12345678"
#define GUNC_KUL "bt"
#define GUNC_SIF "2580"          // guncelleme sayfasi sifresi

SPIClass hspi(HSPI);
Adafruit_ST7789 tft = Adafruit_ST7789(&hspi, TFT_CS, TFT_DC, TFT_RST);
Adafruit_ADS1115 ads;
WebServer server(80);
bool adsOk = false;

float g_d = 0, g_ref = 0, g_sm = 0;
bool g_ilk = true;
int g_kaz = 2;                               // 0..4
const float KAZ[5] = {1, 2, 4, 8, 16};
int g_pil = 0; float g_batV = 0;

uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) { return tft.color565(r, g, b); }

void bip(int hz, int ms) {
  long per = 1000000L / hz, hi = per / 3;
  for (unsigned long t = millis(); millis() - t < (unsigned long)ms; ) {
    digitalWrite(BUZ_PIN, HIGH); delayMicroseconds(hi); digitalWrite(BUZ_PIN, LOW); delayMicroseconds(per - hi);
  }
}

float oku(int ch) {
  long t = 0; for (int i = 0; i < 4; i++) t += ads.readADC_SingleEnded(ch);
  return ads.computeVolts(t / 4) / DIV_ORAN;
}

void pilOku() {
  long t = 0; for (int i = 0; i < 16; i++) t += analogReadMilliVolts(BAT_PIN);
  float v = (t / 16.0f) / 1000.0f / BAT_ORAN;
  g_batV = (g_batV < 1) ? v : g_batV * 0.8f + v * 0.2f;
  g_pil = constrain((int)((g_batV / 2.0f - 3.3f) / 0.9f * 100.0f), 0, 100);
}

void pilCiz() {
  int x = 286, y = 4;
  uint16_t c = g_pil > 30 ? rgb(40, 230, 90) : g_pil > 15 ? rgb(255, 200, 30) : rgb(255, 50, 40);
  tft.fillRect(x - 2, 0, 36, 28, ST77XX_BLACK);
  tft.drawRect(x, y, 26, 11, ST77XX_WHITE); tft.fillRect(x + 26, y + 3, 2, 5, ST77XX_WHITE);
  tft.fillRect(x + 2, y + 2, g_pil * 22 / 100, 7, c);
  tft.setTextSize(1); tft.setTextColor(c, ST77XX_BLACK); tft.setCursor(x + 4, y + 15); tft.printf("%3d%%", g_pil);
}

void baslik() {
  tft.fillScreen(ST77XX_BLACK);
  tft.fillCircle(14, 14, 11, rgb(200, 25, 30));
  tft.setTextColor(ST77XX_WHITE); tft.setTextSize(1); tft.setCursor(9, 11); tft.print("BT");
  tft.setTextSize(2); tft.setCursor(32, 7); tft.print("BT TEKNOLOJI");
  tft.drawFastHLine(0, 30, 320, rgb(60, 60, 70));
  tft.setTextSize(1); tft.setTextColor(rgb(120, 120, 130));
  tft.setCursor(4, 160); tft.print("Bas: REFERANS   Cevir: HASSASIYET");
  pilCiz();
}

void ekran() {
  float v = (g_sm - g_ref) * 1000.0f * KAZ[g_kaz];      // mV x kazanc
  int s = constrain((int)(v / 2.0f), -99, 99);
  uint16_t c = s > 8 ? rgb(255, 80, 40) : s < -8 ? rgb(60, 150, 255) : rgb(40, 230, 90);
  tft.setTextSize(6); tft.setTextColor(c, ST77XX_BLACK);
  tft.setCursor(100, 48); tft.printf("%+3d ", s);
  int cx = 160, w = 140, y = 112;
  tft.fillRect(cx - w, y, 2 * w + 1, 18, rgb(25, 25, 30));
  int L = s * w / 99;
  if (L > 0) tft.fillRect(cx, y, L, 18, c); else if (L < 0) tft.fillRect(cx + L, y, -L, 18, c);
  tft.drawFastVLine(cx, y - 4, 26, ST77XX_WHITE);
  tft.setTextSize(1); tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(4, 140); tft.printf("Hassasiyet: %d   ", g_kaz + 1);
  static unsigned long sonBip = 0;
  int a = abs(s);
  if (a > 10 && millis() - sonBip > (unsigned long)(600 - a * 5)) { sonBip = millis(); bip(s > 0 ? 2400 : 900, 30); }
}

void referans() {
  tft.setTextSize(2); tft.setTextColor(rgb(255, 200, 30), ST77XX_BLACK); tft.setCursor(80, 140); tft.print("REFERANS...");
  double t = 0; for (int i = 0; i < 40; i++) { t += oku(0) - oku(1); delay(10); }
  g_ref = t / 40.0; g_sm = g_ref;
  bip(2000, 80);
  tft.fillRect(80, 140, 160, 16, ST77XX_BLACK);
}

volatile int encSay = 0;
void IRAM_ATTR encISR() { if (digitalRead(ENC_B) != digitalRead(ENC_A)) encSay++; else encSay--; }

void handleUpdatePage() {
  if (!server.authenticate(GUNC_KUL, GUNC_SIF)) return server.requestAuthentication();
  server.send(200, "text/html",
    "<meta name=viewport content='width=device-width'><h3>BT guncelleme</h3>"
    "<form method=POST enctype=multipart/form-data><input type=file name=f><br><br><input type=submit value=YUKLE></form>");
}

void setup() {
  pinMode(TFT_BL, OUTPUT); digitalWrite(TFT_BL, HIGH);
  pinMode(BUZ_PIN, OUTPUT); digitalWrite(BUZ_PIN, LOW);
  pinMode(BTN_PIN, INPUT_PULLUP); pinMode(TRIG_PIN, INPUT_PULLUP);
  pinMode(ENC_A, INPUT_PULLUP); pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encISR, CHANGE);
  analogSetPinAttenuation(BAT_PIN, ADC_11db);
  hspi.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(170, 320); tft.setRotation(1); tft.fillScreen(ST77XX_BLACK);
  tft.fillCircle(160, 70, 40, rgb(200, 25, 30));
  tft.setTextColor(ST77XX_WHITE); tft.setTextSize(4); tft.setCursor(137, 56); tft.print("BT");
  tft.setTextSize(2); tft.setCursor(88, 125); tft.print("BT TEKNOLOJI");
  bip(1300, 90); bip(1750, 90); bip(2300, 180);
  Wire.begin(SDA_PIN, SCL_PIN);
  adsOk = ads.begin(0x48, &Wire);
  if (adsOk) { ads.setGain(GAIN_ONE); ads.setDataRate(RATE_ADS1115_860SPS); }
  WiFi.mode(WIFI_AP); WiFi.softAP(AP_ADI, AP_SIFRE);
  server.on("/update", HTTP_GET, handleUpdatePage);
  server.on("/update", HTTP_POST, []() {
    if (!server.authenticate(GUNC_KUL, GUNC_SIF)) return server.requestAuthentication();
    server.send(200, "text/plain", Update.hasError() ? "HATA" : "TAMAM, yeniden basliyor");
    delay(500); ESP.restart();
  }, []() {
    if (!server.authenticate(GUNC_KUL, GUNC_SIF)) return;
    HTTPUpload& u = server.upload();
    if (u.status == UPLOAD_FILE_START) Update.begin(UPDATE_SIZE_UNKNOWN);
    else if (u.status == UPLOAD_FILE_WRITE) Update.write(u.buf, u.currentSize);
    else if (u.status == UPLOAD_FILE_END) Update.end(true);
  });
  server.begin();
  for (int i = 0; i < 5; i++) pilOku();
  delay(800);
  baslik();
  if (!adsOk) { tft.setTextSize(2); tft.setTextColor(rgb(255, 60, 50)); tft.setCursor(40, 80); tft.print("SENSOR KARTI YOK"); }
  else referans();
}

void loop() {
  server.handleClient();
  if (!adsOk) return;
  g_d = oku(0) - oku(1);
  g_sm = g_ilk ? g_d : g_sm + (g_d - g_sm) * 0.12f; g_ilk = false;
  static int sonEnc = 0;
  int e = encSay / 4;
  if (e != sonEnc) { g_kaz = constrain(g_kaz + (e > sonEnc ? 1 : -1), 0, 4); sonEnc = e; bip(1500, 6); }
  static bool bas = false;
  bool b = !digitalRead(BTN_PIN) || !digitalRead(TRIG_PIN);
  if (b && !bas) referans();
  bas = b;
  static unsigned long sonE = 0, sonP = 0;
  if (millis() - sonE > 120) { sonE = millis(); ekran(); }
  if (millis() - sonP > 5000) { sonP = millis(); pilOku(); pilCiz(); }
}
