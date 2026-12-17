// Gradyometre v3 - cift FGM-3 / ESP32-S3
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
const float PEAK_DECAY  = 0.998;    // tepe degeri her 20 ms'de bu oranda azalir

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
const char PAGE[] PROGMEM = R"rawliteral(<!doctype html>
<html lang="tr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>Gradyo</title>
<style>
body{margin:0;background:#111;color:#eee;font-family:system-ui,Roboto,sans-serif;text-align:center;
padding:calc(env(safe-area-inset-top,0px) + 48px) 12px 28px}
.top{display:flex;justify-content:space-between;gap:6px;color:#8fa0d8;font-size:15px;line-height:1.25}
.top b{color:#9fb0ee}
#d{font-size:96px;font-weight:700;font-variant-numeric:tabular-nums;margin-top:6px}
#lbl{font-size:20px;margin-bottom:6px}
#st{font-size:16px;min-height:22px;color:#e67e22}
.bar{position:relative;height:30px;background:#222;margin:8px 4px}
.bar i{position:absolute;left:50%;top:0;width:1px;height:100%;background:#444}
#m{position:absolute;top:0;width:5px;height:100%;background:#e67e22;left:50%}
canvas{width:100%;height:210px;border:2px solid #333;background:#000;display:block}
.row{display:flex;gap:8px;justify-content:center;margin-top:14px;flex-wrap:wrap}
button{background:#2e7d32;color:#fff;border:0;border-radius:12px;font-size:22px;padding:14px 26px}
button.b2{background:#37474f;font-size:16px;padding:12px 16px}
#pk{color:#999;margin-top:10px;font-size:15px}
</style></head><body>
<div class="top">
<div>Pil <b id="bat">--</b></div>
<div>S1<br><b id="f1">--</b> Hz</div>
<div>S2<br><b id="f2">--</b> Hz</div>
</div>
<div id="d">0.0</div>
<div id="lbl">Fark (Hz) - sıfırlamaya göre</div>
<div id="st"></div>
<div class="bar"><i></i><div id="m"></div></div>
<canvas id="cv" width="600" height="420"></canvas>
<div id="pk"></div>
<div class="row"><button onclick="zero()">SIFIRLA</button></div>
<div class="row">
<button class="b2" id="aut" onclick="auto()">OTO-DENGE: --</button>
<button class="b2" id="snd" onclick="sound()">SES: KAPALI</button>
</div>
<script>
const $=id=>document.getElementById(id);
const N=200;let hist=[],scale=10,au=null,osc,gn,snd=false;
function draw(){
 const c=$('cv'),g=c.getContext('2d'),W=c.width,H=c.height;
 let m=10;for(const v of hist)m=Math.max(m,Math.abs(v));
 scale+=(m*1.15-scale)*0.3;
 g.fillStyle='#000';g.fillRect(0,0,W,H);
 g.strokeStyle='#333';g.lineWidth=1;g.beginPath();g.moveTo(0,H/2);g.lineTo(W,H/2);g.stroke();
 g.fillStyle='#777';g.font='22px sans-serif';
 g.fillText('+'+scale.toFixed(0),6,24);g.fillText('-'+scale.toFixed(0),6,H-8);
 g.strokeStyle='#e67e22';g.lineWidth=3;g.beginPath();
 hist.forEach((v,i)=>{const x=i*W/(N-1),y=H/2-v/scale*(H/2-8);i?g.lineTo(x,y):g.moveTo(x,y)});
 g.stroke();
}
function beep(d){
 if(!snd||!au)return;const a=Math.abs(d),t=au.currentTime;
 if(a<3){gn.gain.setTargetAtTime(0,t,0.05);return}
 osc.frequency.setTargetAtTime(250+Math.min(a,300)*4,t,0.05);
 osc.type=d<0?'square':'sine';
 gn.gain.setTargetAtTime(0.15,t,0.05);
}
function sound(){
 if(!au){au=new(window.AudioContext||window.webkitAudioContext)();osc=au.createOscillator();
  gn=au.createGain();gn.gain.value=0;osc.connect(gn);gn.connect(au.destination);osc.start();}
 snd=!snd;if(!snd)gn.gain.value=0;if(au.state==='suspended')au.resume();
 $('snd').textContent='SES: '+(snd?'AÇIK':'KAPALI');
}
async function zero(){try{await fetch('/zero');hist=[];}catch(e){}}
async function auto(){try{await fetch('/auto');}catch(e){}}
async function tick(){
 const ctl=new AbortController(),to=setTimeout(()=>ctl.abort(),1500);
 try{
  const r=await fetch('/data',{cache:'no-store',signal:ctl.signal});const j=await r.json();
  $('bat').textContent=j.bat+'% ('+j.v.toFixed(2)+'V)';
  $('f1').textContent=j.f1.toFixed(1);$('f2').textContent=j.f2.toFixed(1);
  $('aut').textContent='OTO-DENGE: '+(j.auto?'AÇIK':'KAPALI');
  if(j.ok){
   $('d').textContent=j.d.toFixed(1);$('st').textContent='';
   hist.push(j.d);if(hist.length>N)hist.shift();draw();
   $('m').style.left=(50+Math.max(-50,Math.min(50,j.d/scale*50)))+'%';
   $('pk').textContent='Tepe (son ~10 sn): '+j.pk.toFixed(1)+' Hz';
   beep(j.d);
  }else{$('st').textContent='SİNYAL YOK - sensör bağlantısını kontrol et';beep(0);}
 }catch(e){$('st').textContent='Cihaza bağlanılamadı';}
 clearTimeout(to);setTimeout(tick,200);
}
tick();
</script></body></html>)rawliteral";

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
  char buf[200];
  snprintf(buf, sizeof(buf),
           "{\"f1\":%.2f,\"f2\":%.2f,\"d\":%.2f,\"pk\":%.2f,\"ok\":%s,\"auto\":%s,\"bat\":%d,\"v\":%.2f}",
           f1, f2, d, pk, ok ? "true" : "false", au ? "true" : "false", battPct, battV);
  server.send(200, "application/json", buf);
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

  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/data", handleData);
  server.on("/zero", handleZero);
  server.on("/auto", handleAuto);
  setupUpdate();
  server.begin();

  ArduinoOTA.setHostname("gradyo");
  ArduinoOTA.begin();

  readBattery();
  xTaskCreatePinnedToCore(sampleTask, "samp", 4096, NULL, 5, NULL, 1);
  Serial.println("Gradyometre v3 hazir. 192.168.4.1");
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
