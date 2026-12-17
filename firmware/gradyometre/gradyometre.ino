// Gradyometre v3.1 - cift FGM-3 / ESP32-S3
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
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="theme-color" content="#0d0f14">
<title>BT Gradyometre</title>
<style>
*{margin:0;padding:0;box-sizing:border-box;-webkit-tap-highlight-color:transparent}
:root{--bg:#0d0f14;--card:#161a22;--blue:#3d7eff;--cy:#35e0ff;--txt:#e8eefc;--mut:#7d8aa5;--pos:#ff7a3d;--neg:#35a8ff;--ok:#2ecc71;--line:rgba(61,126,255,.22)}
body{background:var(--bg);color:var(--txt);font-family:'Rajdhani','Segoe UI',Roboto,system-ui,sans-serif;min-height:100vh;display:flex;justify-content:center;overflow-x:hidden}
body::before{content:'';position:fixed;inset:0;pointer-events:none;background-image:linear-gradient(rgba(61,126,255,.04) 1px,transparent 1px),linear-gradient(90deg,rgba(61,126,255,.04) 1px,transparent 1px);background-size:40px 40px}
.app{width:100%;max-width:420px;padding:calc(env(safe-area-inset-top,0px) + 44px) 14px 30px;position:relative}
.screen{display:none}.screen.on{display:block;animation:fi .3s ease}
@keyframes fi{from{opacity:0;transform:translateY(8px)}to{opacity:1;transform:none}}
.card{background:var(--card);border:1px solid var(--line);border-radius:22px;padding:18px 16px;position:relative;overflow:hidden;box-shadow:0 0 40px rgba(61,126,255,.06)}
.card::after{content:'';position:absolute;top:0;left:0;right:0;height:1px;background:linear-gradient(90deg,transparent,var(--blue),transparent);opacity:.5}
.mono{font-family:'Orbitron','Rajdhani',ui-monospace,monospace}
/* menü */
.top{display:flex;flex-direction:column;align-items:center;gap:10px;margin:6px 0 22px}
.ring{width:190px;height:190px;border-radius:50%;border:3.5px solid var(--blue);display:flex;align-items:center;justify-content:center;background:radial-gradient(circle at 38% 33%,#1b2240,#060810);box-shadow:0 0 50px rgba(61,126,255,.7),0 0 100px rgba(61,126,255,.3),inset 0 0 30px rgba(61,126,255,.2);animation:rp 2.5s ease-in-out infinite}
@keyframes rp{0%,100%{box-shadow:0 0 50px rgba(61,126,255,.7),0 0 100px rgba(61,126,255,.3)}50%{box-shadow:0 0 70px rgba(61,126,255,.95),0 0 140px rgba(61,126,255,.5)}}
.ring b{font-family:'Orbitron',ui-monospace,monospace;font-size:68px;font-weight:900;color:#fff;text-shadow:0 0 30px var(--blue),3px 3px 0 rgba(61,126,255,.4);letter-spacing:4px}
.sub{font-family:'Orbitron',ui-monospace,monospace;font-size:12px;letter-spacing:6px;color:rgba(255,255,255,.45);text-align:center}
.modes{display:grid;grid-template-columns:1fr 1fr;gap:12px}
.mode{border:none;border-radius:50%;width:100%;aspect-ratio:1/1;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:4px;color:#fff;position:relative;overflow:hidden;cursor:pointer;transition:transform .2s}
.mode::before{content:'';position:absolute;inset:0;background:radial-gradient(circle at 40% 30%,rgba(255,255,255,.2),transparent 65%)}
.mode:active{transform:scale(.93)}
.mode svg{width:46px;height:46px;stroke:#fff;fill:none;stroke-width:1.8;stroke-linecap:round;stroke-linejoin:round;position:relative}
.mode b{font-family:'Orbitron',ui-monospace,monospace;font-size:13px;letter-spacing:2px;position:relative;text-shadow:0 1px 6px rgba(0,0,0,.6)}
.mode i{font-style:normal;font-size:13px;opacity:.85;position:relative}
.m1{background:radial-gradient(circle at 50% 40%,#1a6bff,#0a1f55 80%);box-shadow:0 0 28px rgba(61,126,255,.5)}
.m2{background:radial-gradient(circle at 50% 40%,#b341ff,#2a0e55 80%);box-shadow:0 0 28px rgba(179,65,255,.4)}
.m3{background:radial-gradient(circle at 50% 40%,#12b5a0,#06302b 80%);box-shadow:0 0 28px rgba(18,181,160,.4)}
.m4{background:radial-gradient(circle at 50% 40%,#5a6a8a,#1a2030 80%);box-shadow:0 0 28px rgba(90,106,138,.4)}
.pill{margin-top:16px;display:flex;align-items:center;gap:8px;background:#0e1118;border:1px solid var(--line);border-radius:12px;padding:9px 12px;font-size:14px;letter-spacing:1px;color:var(--mut)}
.pill .dot{width:9px;height:9px;border-radius:50%;background:#e6a700}
.pill .dot.ok{background:var(--ok);box-shadow:0 0 8px var(--ok)}
.pill span:last-child{margin-left:auto;font-size:12px}
/* ortak */
.hdr{display:flex;align-items:center;gap:10px;margin-bottom:12px}
.back{background:#10141c;border:1px solid var(--line);color:var(--cy);border-radius:12px;padding:8px 14px;font:700 15px 'Rajdhani',sans-serif;letter-spacing:1px}
.ttl{font-family:'Orbitron',ui-monospace,monospace;font-size:14px;letter-spacing:3px;color:#fff}
.strip{display:flex;justify-content:space-between;gap:6px;color:#8fa0d8;font-size:14px;line-height:1.2;margin-bottom:10px}
.strip b{color:#a9b8f5;font-variant-numeric:tabular-nums}
.big{font-family:'Orbitron',ui-monospace,monospace;font-size:64px;font-weight:700;text-align:center;font-variant-numeric:tabular-nums;text-shadow:0 0 24px rgba(61,126,255,.5);line-height:1.1}
.lbl{text-align:center;color:var(--mut);font-size:16px;margin:2px 0 6px}
.st{text-align:center;font-size:15px;min-height:20px;color:#e6a700}
.bar{position:relative;height:22px;background:#0e1118;border-radius:11px;margin:8px 0;overflow:hidden}
.bar i{position:absolute;left:50%;top:0;width:1px;height:100%;background:#334}
.bar b{position:absolute;top:0;width:6px;height:100%;background:var(--pos);border-radius:3px;left:50%;transition:left .15s}
canvas{width:100%;display:block;border-radius:12px;background:#000;border:1px solid #1f2633}
.row{display:flex;gap:8px;margin-top:10px}
.btn{flex:1;border:none;border-radius:14px;padding:14px 8px;font:700 17px 'Orbitron',ui-monospace,monospace;letter-spacing:1px;color:#fff;background:linear-gradient(180deg,#2f8f4a,#1f6b35);box-shadow:0 0 14px rgba(46,204,113,.25)}
.btn:active{transform:scale(.97)}
.btn.ghost{background:#1c2331;border:1px solid var(--line);font-size:13px;color:#b7c4e6;box-shadow:none;padding:13px 6px}
.btn.blue{background:linear-gradient(180deg,#3d7eff,#2150b8);box-shadow:0 0 14px rgba(61,126,255,.35)}
.btn.red{background:linear-gradient(180deg,#a83a3a,#702222);box-shadow:none}
.btn:disabled{opacity:.45}
.mut{color:var(--mut);font-size:14px;text-align:center;margin-top:8px}
/* tarama */
.form{display:grid;gap:12px}
.fr{display:flex;align-items:center;justify-content:space-between;gap:10px;font-size:17px}
.stp{display:flex;align-items:center;gap:10px}
.stp button{width:38px;height:38px;border-radius:50%;border:1px solid var(--line);background:#1c2331;color:#fff;font-size:22px}
.stp b{min-width:32px;text-align:center;font-family:'Orbitron',monospace;font-size:20px}
.chip{border:1px solid var(--line);background:#1c2331;color:#b7c4e6;border-radius:20px;padding:8px 14px;font:700 14px 'Rajdhani',sans-serif}
.chip.on{background:var(--blue);color:#fff;border-color:var(--blue)}
.tabs{display:flex;gap:8px;margin-bottom:10px}.tabs .chip{flex:1;text-align:center}
.gw{display:grid;gap:4px}
.cell{aspect-ratio:1/1;border-radius:50%;background:#1b2230;display:flex;align-items:center;justify-content:center;font-size:11px;font-weight:700;color:#fff;text-shadow:0 1px 3px #000;border:2px solid transparent;font-variant-numeric:tabular-nums}
.cell.cur{border-color:var(--cy);box-shadow:0 0 12px var(--cy);animation:cp 1.2s ease-in-out infinite}
@keyframes cp{50%{box-shadow:0 0 2px var(--cy)}}
.leg{height:10px;border-radius:5px;margin-top:10px;background:linear-gradient(90deg,#35a8ff,#1b2230,#ff7a3d)}
.legl{display:flex;justify-content:space-between;font-size:13px;color:var(--mut);margin-top:3px}
.info{display:flex;justify-content:space-between;font-size:16px;margin:0 2px 8px;color:#b7c4e6}
.info b{color:#fff;font-variant-numeric:tabular-nums}
.prog{height:4px;background:#0e1118;border-radius:2px;margin:6px 0 10px;overflow:hidden}.prog i{display:block;height:100%;background:var(--blue);width:0}
.sv{display:flex;align-items:center;gap:8px;padding:10px 0;border-bottom:1px solid #1f2633}
.sv div:first-child{flex:1;font-size:16px}.sv small{display:block;color:var(--mut);font-size:13px}
.sv button{border:1px solid var(--line);background:#1c2331;color:#cfe0ff;border-radius:10px;padding:8px 10px;font:700 13px 'Rajdhani',sans-serif}
a.btn{display:block;text-align:center;text-decoration:none}
#toast{position:fixed;left:50%;bottom:28px;transform:translateX(-50%);background:#202a40;border:1px solid var(--blue);color:#fff;padding:10px 18px;border-radius:14px;font-size:16px;opacity:0;pointer-events:none;transition:opacity .25s;z-index:9;max-width:90%;text-align:center}
#toast.on{opacity:1}
</style></head><body>
<div class="app">

<div id="strip" class="strip" style="display:none">
<div>Pil <b id="sBat">--</b></div><div>S1<br><b id="sF1">--</b> Hz</div><div>S2<br><b id="sF2">--</b> Hz</div>
</div>

<!-- MENÜ -->
<div id="s-menu" class="screen on"><div class="card">
 <div class="top"><div class="ring"><b>BT</b></div><div class="sub">GRADYOMETRE</div></div>
 <div class="modes">
  <button class="mode m1" onclick="go('live')"><svg viewBox="0 0 48 48"><path d="M4 26h8l4-12 6 24 6-20 4 8h12"/></svg><b>CANLI</b><i>Anlık Tarama</i></button>
  <button class="mode m2" onclick="go('scan')"><svg viewBox="0 0 48 48"><rect x="6" y="6" width="36" height="36" rx="4"/><path d="M18 6v36M30 6v36M6 18h36M6 30h36"/></svg><b>ZEMİN</b><i>Alan Tarama</i></button>
  <button class="mode m3" onclick="go('saved')"><svg viewBox="0 0 48 48"><path d="M6 14h14l4 5h18v21H6z"/></svg><b>KAYITLAR</b><i>Eski Taramalar</i></button>
  <button class="mode m4" onclick="go('set')"><svg viewBox="0 0 48 48"><circle cx="24" cy="24" r="7"/><path d="M24 5v6M24 37v6M5 24h6M37 24h6M10 10l4 4M34 34l4 4M38 10l-4 4M14 34l-4 4"/></svg><b>AYARLAR</b><i>Ses · Güncelle</i></button>
 </div>
 <div class="pill"><span id="pDot" class="dot"></span><span id="pTxt">BAĞLANIYOR...</span><span>192.168.4.1</span></div>
</div></div>

<!-- CANLI -->
<div id="s-live" class="screen">
 <div class="hdr"><button class="back" onclick="go('menu')">‹ GERİ</button><div class="ttl">CANLI TARAMA</div></div>
 <div class="card">
  <div id="lv" class="big">0.0</div><div class="lbl">Fark (Hz) · sıfırlamaya göre</div>
  <div id="lst" class="st"></div>
  <div class="bar"><i></i><b id="lm"></b></div>
  <canvas id="lcv" width="600" height="340"></canvas>
  <div id="lpk" class="mut"></div>
  <div class="row"><button class="btn" onclick="zero()">SIFIRLA</button></div>
  <div class="row"><button class="btn ghost" onclick="resetMax()">TEPE SİL</button><button class="btn ghost" id="lSnd" onclick="toggleSound()">SES: KAPALI</button><button class="btn ghost" id="lAuto" onclick="autoT()">OTO: --</button></div>
 </div>
</div>

<!-- ZEMİN TARAMA -->
<div id="s-scan" class="screen">
 <div class="hdr"><button class="back" onclick="go('menu')">‹ GERİ</button><div class="ttl">ZEMİN TARAMA</div></div>
 <div id="sc-setup" class="card"><div class="form">
  <div class="fr"><span>Sütun (yan)</span><div class="stp"><button onclick="stp('cols',-1)">−</button><b id="vCols">8</b><button onclick="stp('cols',1)">+</button></div></div>
  <div class="fr"><span>Satır (ileri)</span><div class="stp"><button onclick="stp('rows',-1)">−</button><b id="vRows">8</b><button onclick="stp('rows',1)">+</button></div></div>
  <div class="fr"><span>Yön</span><div><button id="chZig" class="chip on" onclick="chip('zig')">YILAN</button> <button id="chOne" class="chip" onclick="chip('one')">TEK YÖN</button></div></div>
  <div class="fr"><span>Satır sonunda dur</span><button id="chPause" class="chip on" onclick="chip('pause')">AÇIK</button></div>
  <div class="mut" style="text-align:left">Her noktada gradyometreyi sabit tut ve NOKTA AL'a bas. Cihaz 1 saniye ortalama alır. Başlamadan önce sensörü temiz bir yerde SIFIRLA.</div>
  <button class="btn blue" onclick="startScan()">TARAMAYI BAŞLAT</button>
 </div></div>
 <div id="sc-run" style="display:none"><div class="card">
  <div class="info"><span>Anlık <b id="scNow">0.0</b> Hz</span><span id="scPos">Satır 1 · Sütun 1</span></div>
  <div class="prog"><i id="scProg"></i></div>
  <div class="tabs"><button id="tG" class="chip on" onclick="setView('grid')">IZGARA</button><button id="tH" class="chip" onclick="setView('heat')">ISI HARİTASI</button></div>
  <div id="gw" class="gw"></div>
  <canvas id="hcv" width="360" height="360" style="display:none"></canvas>
  <div class="leg"></div><div class="legl"><span id="lgN">−</span><span>0</span><span id="lgP">+</span></div>
  <div id="scMsg" class="mut"></div>
  <div class="row"><button id="bTake" class="btn" onclick="takeOrContinue()">NOKTA AL</button></div>
  <div class="row"><button class="btn ghost" onclick="undo()">GERİ AL</button><button class="btn ghost" onclick="zero()">SIFIRLA</button><button class="btn ghost" onclick="saveScan(false)">KAYDET</button><button class="btn ghost" onclick="newScan()">YENİ</button></div>
 </div></div>
</div>

<!-- KAYITLAR -->
<div id="s-saved" class="screen">
 <div class="hdr"><button class="back" onclick="go('menu')">‹ GERİ</button><div class="ttl">KAYITLAR</div></div>
 <div class="card"><div id="svList"></div></div>
</div>

<!-- AYARLAR -->
<div id="s-set" class="screen">
 <div class="hdr"><button class="back" onclick="go('menu')">‹ GERİ</button><div class="ttl">AYARLAR</div></div>
 <div class="card"><div class="form">
  <div class="fr"><span>Ses (ton)</span><button id="stSnd" class="chip" onclick="toggleSound()">KAPALI</button></div>
  <div class="fr"><span>Oto-denge (kayma düzeltme)</span><button id="stAuto" class="chip" onclick="autoT()">--</button></div>
  <div class="mut" style="text-align:left">Oto-denge açıkken küçük, yavaş kaymalar sıfır noktasına kendiliğinden çekilir. Zemin taramada kapalı tutmak daha doğru olur.</div>
  <a class="btn blue" href="/update">YAZILIM GÜNCELLE</a>
  <div class="mut">BT Gradyometre v3.1</div>
 </div></div>
</div>

</div>
<div id="toast"></div>
<script>
const $=id=>document.getElementById(id);
let cur={d:0,f1:0,f2:0,ok:false,bat:0,v:0,pk:0,auto:true},link=false,scr='menu';
let hist=[],scale=10,maxHold=0,samples=[];
const N=200;
function toast(t){const e=$('toast');e.textContent=t;e.classList.add('on');clearTimeout(toast.t);toast.t=setTimeout(()=>e.classList.remove('on'),2200)}
function go(id){
 scr=id;document.querySelectorAll('.screen').forEach(s=>s.classList.remove('on'));$('s-'+id).classList.add('on');
 $('strip').style.display=(id==='live'||id==='scan')?'flex':'none';
 if(id==='saved')renderSaved();
 if(id==='scan')syncScan();
 if(id!=='live'&&id!=='scan')beepOff();
 window.scrollTo(0,0);
}
/* ---- veri ---- */
async function poll(){
 const ctl=new AbortController(),to=setTimeout(()=>ctl.abort(),1500);
 try{const r=await fetch('/data',{cache:'no-store',signal:ctl.signal});cur=await r.json();link=true;
  samples.push([performance.now(),cur.d]);if(samples.length>40)samples.shift();onData();}
 catch(e){link=false;onData();}
 clearTimeout(to);setTimeout(poll,200);
}
function onData(){
 $('pDot').className='dot'+(link?' ok':'');
 $('pTxt').textContent=link?('BAĞLI · PİL '+cur.bat+'%'):'BAĞLANTI YOK';
 $('sBat').textContent=link?cur.bat+'% ('+cur.v.toFixed(2)+'V)':'--';
 $('sF1').textContent=link?cur.f1.toFixed(1):'--';$('sF2').textContent=link?cur.f2.toFixed(1):'--';
 const au=cur.auto?'AÇIK':'KAPALI';
 $('lAuto').textContent='OTO: '+au;$('stAuto').textContent=au;$('stAuto').className='chip'+(cur.auto?' on':'');
 if(cur.ok)maxHold=Math.max(maxHold,Math.abs(cur.d));
 if(scr==='live')liveUpdate();
 if(scr==='scan')$('scNow').textContent=cur.ok?cur.d.toFixed(1):'--';
 if(cur.ok&&scr!=='menu')beep(cur.d);
}
async function zero(){try{await fetch('/zero');hist=[];maxHold=0;toast('Sıfırlandı')}catch(e){toast('Bağlantı yok')}}
async function autoT(){try{await fetch('/auto')}catch(e){}}
function resetMax(){maxHold=0;hist=[]}
/* ---- canlı ---- */
function liveUpdate(){
 const lv=$('lv'),st=$('lst');
 if(!link){st.textContent='Cihaza bağlanılamadı';return}
 if(!cur.ok){st.textContent='SİNYAL YOK - sensör bağlantısını kontrol et';return}
 st.textContent='';lv.textContent=cur.d.toFixed(1);
 hist.push(cur.d);if(hist.length>N)hist.shift();
 drawLive();
 $('lm').style.left=(50+Math.max(-50,Math.min(50,cur.d/scale*50)))+'%';
 $('lpk').textContent='Tepe (10 sn): '+cur.pk.toFixed(1)+' Hz · Maks: '+maxHold.toFixed(1)+' Hz';
}
function drawLive(){
 const c=$('lcv'),g=c.getContext('2d'),W=c.width,H=c.height;
 let m=10;for(const v of hist)m=Math.max(m,Math.abs(v));scale+=(m*1.15-scale)*.3;
 g.fillStyle='#000';g.fillRect(0,0,W,H);
 g.strokeStyle='#26304a';g.lineWidth=1;g.beginPath();g.moveTo(0,H/2);g.lineTo(W,H/2);g.stroke();
 g.fillStyle='#6b7794';g.font='20px sans-serif';g.fillText('+'+scale.toFixed(0),6,22);g.fillText('-'+scale.toFixed(0),6,H-8);
 g.strokeStyle='#35e0ff';g.lineWidth=3;g.shadowColor='#35e0ff';g.shadowBlur=8;g.beginPath();
 hist.forEach((v,i)=>{const x=i*W/(N-1),y=H/2-v/scale*(H/2-8);i?g.lineTo(x,y):g.moveTo(x,y)});g.stroke();g.shadowBlur=0;
}
/* ---- ses ---- */
let au=null,osc,gn,snd=false;
function toggleSound(){
 if(!au){au=new(window.AudioContext||window.webkitAudioContext)();osc=au.createOscillator();gn=au.createGain();gn.gain.value=0;osc.connect(gn);gn.connect(au.destination);osc.start();}
 snd=!snd;if(!snd)gn.gain.value=0;if(au.state==='suspended')au.resume();
 $('lSnd').textContent='SES: '+(snd?'AÇIK':'KAPALI');$('stSnd').textContent=snd?'AÇIK':'KAPALI';$('stSnd').className='chip'+(snd?' on':'');
}
function beep(d){
 if(!snd||!au)return;const a=Math.abs(d),t=au.currentTime;
 if(a<3){gn.gain.setTargetAtTime(0,t,.05);return}
 osc.frequency.setTargetAtTime(250+Math.min(a,300)*4,t,.05);osc.type=d<0?'square':'sine';gn.gain.setTargetAtTime(.15,t,.05);
}
function beepOff(){if(au&&gn)gn.gain.value=0}
/* ---- zemin tarama ---- */
let cfg={cols:8,rows:8,zig:true,pause:true};
let sc=null,view='grid',busy=false;
function stp(k,d){cfg[k]=Math.max(2,Math.min(20,cfg[k]+d));$('vCols').textContent=cfg.cols;$('vRows').textContent=cfg.rows}
function chip(k){
 if(k==='zig'||k==='one'){cfg.zig=(k==='zig');$('chZig').className='chip'+(cfg.zig?' on':'');$('chOne').className='chip'+(cfg.zig?'':' on')}
 if(k==='pause'){cfg.pause=!cfg.pause;$('chPause').className='chip'+(cfg.pause?' on':'');$('chPause').textContent=cfg.pause?'AÇIK':'KAPALI'}
}
function order(k){const r=Math.floor(k/sc.cols),i=k%sc.cols;return[r,(sc.zig&&r%2)?sc.cols-1-i:i]}
function startScan(){
 if(!link||!cur.ok){toast('Önce sensör sinyali gelmeli');return}
 sc={cols:cfg.cols,rows:cfg.rows,zig:cfg.zig,pause:cfg.pause,cells:Array.from({length:cfg.rows},()=>Array(cfg.cols).fill(null)),k:0,wait:false,done:false,ts:Date.now()};
 view='grid';syncScan();
}
function newScan(){if(sc&&sc.cells.some(r=>r.some(v=>v!==null))&&!sc.saved&&!confirm('Kaydedilmemiş tarama silinecek. Devam?'))return;sc=null;syncScan()}
function syncScan(){
 $('sc-setup').style.display=sc?'none':'block';$('sc-run').style.display=sc?'block':'none';
 if(sc)renderScan();
}
function setView(v){view=v;renderScan()}
function maxAbs(){let m=5;sc.cells.forEach(r=>r.forEach(v=>{if(v!==null)m=Math.max(m,Math.abs(v))}));return m}
function colorOf(v,S){
 if(v===null)return'#1b2230';
 const t=Math.min(1,Math.abs(v)/S),a=[27,34,48],b=v<0?[53,168,255]:[255,122,61];
 return'rgb('+a.map((x,i)=>Math.round(x+(b[i]-x)*t)).join(',')+')';
}
function renderScan(){
 if(!sc)return;
 const S=maxAbs(),[cr,cc]=sc.done?[-1,-1]:order(sc.k),total=sc.cols*sc.rows;
 const done=sc.cells.reduce((n,r)=>n+r.filter(v=>v!==null).length,0);
 $('scProg').style.width=(done/total*100)+'%';
 $('scPos').textContent=sc.done?'TAMAM':('Satır '+(cr+1)+'/'+sc.rows+' · Sütun '+(cc+1)+'/'+sc.cols);
 $('lgN').textContent='−'+S.toFixed(0);$('lgP').textContent='+'+S.toFixed(0);
 $('tG').className='chip'+(view==='grid'?' on':'');$('tH').className='chip'+(view==='heat'?' on':'');
 const gw=$('gw'),hc=$('hcv');
 gw.style.display=view==='grid'?'grid':'none';hc.style.display=view==='heat'?'block':'none';
 if(view==='grid'){
  gw.style.gridTemplateColumns='repeat('+sc.cols+',1fr)';gw.innerHTML='';
  for(let r=0;r<sc.rows;r++)for(let c=0;c<sc.cols;c++){
   const v=sc.cells[r][c],d=document.createElement('div');
   d.className='cell'+((r===cr&&c===cc)?' cur':'');d.style.background=colorOf(v,S);
   if(sc.cols<=9&&v!==null)d.textContent=(Math.round(v)||0);
   d.onclick=()=>{for(let k=0;k<total;k++){const o=order(k);if(o[0]===r&&o[1]===c){sc.k=k;sc.done=false;sc.wait=false;renderScan();break}}};
   gw.appendChild(d);
  }
 }else drawHeat(S);
 const b=$('bTake');
 if(sc.done){b.textContent='TARAMA TAMAM';b.disabled=true;$('scMsg').textContent='Kaydedildi. Haritaya dokunarak bir hücreyi yeniden ölçebilirsin.'}
 else if(sc.wait){b.textContent='DEVAM';b.disabled=false;b.className='btn blue';$('scMsg').textContent='Satır '+(Math.floor((sc.k-1)/sc.cols)+1)+' bitti. Yeni satırın başına geç, sonra DEVAM\'a bas.'}
 else{b.textContent='NOKTA AL';b.disabled=false;b.className='btn';$('scMsg').textContent='Sensörü sabit tut, 1 sn ortalama alınır.'}
}
function drawHeat(S){
 const c=$('hcv'),W=c.width=300,H=c.height=Math.round(300*sc.rows/sc.cols),g=c.getContext('2d');
 const pts=[];sc.cells.forEach((row,r)=>row.forEach((v,i)=>{if(v!==null)pts.push([(i+.5)/sc.cols*W,(r+.5)/sc.rows*H,v])}));
 g.fillStyle='#000';g.fillRect(0,0,W,H);
 if(pts.length){
  const img=g.createImageData(W,H),st=3;
  for(let y=0;y<H;y+=st)for(let x=0;x<W;x+=st){
   let num=0,den=0,exact=null,md=1e9;
   for(const p of pts){const dx=x-p[0],dy=y-p[1],d2=dx*dx+dy*dy;if(d2<md)md=d2;if(d2<1){exact=p[2];break}const w=1/d2;num+=w*p[2];den+=w}
   const v=exact!==null?exact:num/den,cs=W/sc.cols,f=Math.max(0,Math.min(1,(1.8*cs-Math.sqrt(md))/(.8*cs))),col=colorOf(v,S).match(/\d+/g).map(n=>Number(n)*f);
   for(let yy=0;yy<st&&y+yy<H;yy++)for(let xx=0;xx<st&&x+xx<W;xx++){const i=((y+yy)*W+x+xx)*4;img.data[i]=col[0];img.data[i+1]=col[1];img.data[i+2]=col[2];img.data[i+3]=255}
  }
  g.putImageData(img,0,0);
 }
 g.strokeStyle='rgba(255,255,255,.35)';g.lineWidth=1.5;
 for(let r=0;r<sc.rows;r++)for(let i=0;i<sc.cols;i++){g.beginPath();g.arc((i+.5)/sc.cols*W,(r+.5)/sc.rows*H,3,0,6.3);g.stroke()}
 if(!sc.done){const[cr,cc]=order(sc.k);g.strokeStyle='#35e0ff';g.lineWidth=3;g.beginPath();g.arc((cc+.5)/sc.cols*W,(cr+.5)/sc.rows*H,9,0,6.3);g.stroke()}
}
async function takeOrContinue(){
 if(!sc||sc.done||busy)return;
 if(sc.wait){sc.wait=false;renderScan();return}
 if(!link||!cur.ok){toast('Sinyal yok');return}
 busy=true;const b=$('bTake');b.disabled=true;b.textContent='ÖLÇÜLÜYOR...';
 const t0=performance.now();
 await new Promise(r=>setTimeout(r,1000));
 const a=samples.filter(s=>s[0]>=t0).map(s=>s[1]);
 busy=false;
 if(a.length<2){toast('Veri alınamadı, tekrar dene');renderScan();return}
 const v=a.reduce((x,y)=>x+y,0)/a.length,[r,c]=order(sc.k);
 sc.cells[r][c]=v;sc.k++;
 if(sc.k>=sc.cols*sc.rows){sc.done=true;saveScan(true);view='heat'}
 else if(sc.pause&&sc.k%sc.cols===0)sc.wait=true;
 renderScan();
}
function undo(){
 if(!sc||busy)return;
 if(sc.done){sc.done=false;sc.k=sc.cols*sc.rows}
 if(sc.wait){sc.wait=false}
 if(sc.k===0)return;
 sc.k--;const[r,c]=order(sc.k);sc.cells[r][c]=null;sc.wait=false;renderScan();
}
/* ---- kayıt ---- */
function loadAll(){try{return JSON.parse(localStorage.getItem('gradyo_scans')||'[]')}catch(e){return[]}}
function saveScan(auto){
 if(!sc)return;
 const all=loadAll(),d=new Date(sc.ts),p=n=>String(n).padStart(2,'0');
 const name='Tarama '+p(d.getDate())+'.'+p(d.getMonth()+1)+' '+p(d.getHours())+':'+p(d.getMinutes());
 const rec={name,ts:sc.ts,cols:sc.cols,rows:sc.rows,zig:sc.zig,cells:sc.cells},i=all.findIndex(x=>x.ts===sc.ts);
 if(i>=0)all[i]=rec;else all.unshift(rec);
 try{localStorage.setItem('gradyo_scans',JSON.stringify(all.slice(0,30)));sc.saved=true;toast(auto?'Tarama tamam, kaydedildi':'Kaydedildi')}catch(e){toast('Kaydedilemedi')}
}
function stats(rec){let m=0,n=0;rec.cells.forEach(r=>r.forEach(v=>{if(v!==null){n++;m=Math.max(m,Math.abs(v))}}));return[n,m]}
function renderSaved(){
 const all=loadAll(),el=$('svList');
 if(!all.length){el.innerHTML='<div class="mut">Henüz kayıtlı tarama yok.</div>';return}
 el.innerHTML='';
 all.forEach((rec,i)=>{
  const[n,m]=stats(rec),d=document.createElement('div');d.className='sv';
  d.innerHTML='<div>'+rec.name+'<small>'+rec.cols+'×'+rec.rows+' · '+n+' nokta · maks '+m.toFixed(0)+' Hz</small></div>';
  [['AÇ',()=>openSaved(i)],['CSV',()=>csv(i)],['SİL',()=>del(i)]].forEach(([t,f])=>{const b=document.createElement('button');b.textContent=t;b.onclick=f;d.appendChild(b)});
  el.appendChild(d);
 });
}
function openSaved(i){const r=loadAll()[i];sc={cols:r.cols,rows:r.rows,zig:r.zig,pause:cfg.pause,cells:r.cells,k:r.cols*r.rows,wait:false,done:true,ts:r.ts,saved:true};view='heat';go('scan')}
function del(i){if(!confirm('Silinsin mi?'))return;const a=loadAll();a.splice(i,1);localStorage.setItem('gradyo_scans',JSON.stringify(a));renderSaved()}
function csv(i){
 const r=loadAll()[i];let t='satir,sutun,fark_hz\n';
 r.cells.forEach((row,a)=>row.forEach((v,b)=>{if(v!==null)t+=(a+1)+','+(b+1)+','+v.toFixed(2)+'\n'}));
 const u=URL.createObjectURL(new Blob([t],{type:'text/csv'})),l=document.createElement('a');l.href=u;l.download=r.name.replace(/[ :.]/g,'_')+'.csv';l.click();
}
poll();
</script></body></html>
)rawliteral";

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
  Serial.println("Gradyometre v3.1 hazir. 192.168.4.1");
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
