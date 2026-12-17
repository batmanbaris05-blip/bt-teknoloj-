// Gradyometre v3.2 - cift FGM-3 / ESP32-S3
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
const char PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="tr">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1.0,maximum-scale=1.0,user-scalable=no">
<meta http-equiv="Cache-Control" content="no-cache">
<title>BT Technology</title>
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="theme-color" content="#0d0f14">
<link rel="manifest" href="/manifest.json">
<style>
@import url('https://fonts.googleapis.com/css2?family=Orbitron:wght@400;700;900&family=Rajdhani:wght@300;400;600;700&display=swap');
*{margin:0;padding:0;box-sizing:border-box;-webkit-tap-highlight-color:transparent;}
body{background:#0d0f14;font-family:'Rajdhani',sans-serif;min-height:100vh;display:flex;align-items:center;justify-content:center;overflow-x:hidden;}
body::before{content:'';position:fixed;inset:0;pointer-events:none;background-image:linear-gradient(rgba(61,126,255,.04)1px,transparent 1px),linear-gradient(90deg,rgba(61,126,255,.04)1px,transparent 1px);background-size:40px 40px;}
.app{width:100%;max-width:420px;padding:16px 14px;}
.screen{display:none;}.screen.active{display:block;animation:fi .3s ease;}
@keyframes fi{from{opacity:0;transform:translateY(8px)}to{opacity:1;transform:none}}
.card{background:#161a22;border:1px solid rgba(61,126,255,.2);border-radius:22px;padding:22px 18px 20px;position:relative;overflow:hidden;box-shadow:0 0 40px rgba(61,126,255,.06);}
.card::after{content:'';position:absolute;top:0;left:0;right:0;height:1px;background:linear-gradient(90deg,transparent,#3d7eff,transparent);opacity:.5;}
.mn-top{display:flex;flex-direction:column;align-items:center;gap:10px;margin-bottom:22px;}
.mn-ring{width:200px;height:200px;border-radius:50%;border:3.5px solid #3d7eff;display:flex;align-items:center;justify-content:center;background:radial-gradient(circle at 38% 33%,#1b2240,#060810);box-shadow:0 0 50px rgba(61,126,255,.7),0 0 100px rgba(61,126,255,.3),inset 0 0 30px rgba(61,126,255,.2);animation:rp 2.5s ease-in-out infinite;}
@keyframes rp{0%,100%{box-shadow:0 0 50px rgba(61,126,255,.7),0 0 100px rgba(61,126,255,.3);}50%{box-shadow:0 0 70px rgba(61,126,255,.95),0 0 140px rgba(61,126,255,.5);}}
.mn-bt{font-family:'Orbitron',monospace;font-size:72px;font-weight:900;color:#fff;text-shadow:0 0 30px #3d7eff,3px 3px 0 rgba(61,126,255,.4);letter-spacing:4px;}
.mn-tech{font-family:'Orbitron',monospace;font-size:13px;letter-spacing:8px;color:rgba(255,255,255,.4);}
.mode-grid{display:grid;grid-template-columns:1fr 1fr;gap:12px;}
.btn-mode{border:none;border-radius:50%;cursor:pointer;width:100%;aspect-ratio:1/1;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:5px;transition:transform .2s;position:relative;overflow:hidden;}
.btn-mode::before{content:'';position:absolute;inset:0;background:radial-gradient(circle at 40% 30%,rgba(255,255,255,.18),transparent 65%);pointer-events:none;}
.btn-mode:active{transform:scale(.93);}
.mode-icon{font-size:28px;}.mode-lbl{font-family:'Orbitron',monospace;font-size:11px;font-weight:700;letter-spacing:2px;color:#fff;}
.mode-desc{font-size:10px;color:rgba(255,255,255,.5);}
.btn-freq{background:linear-gradient(145deg,#1a4aee,#3d7eff);border:2px solid rgba(61,126,255,.6);box-shadow:0 4px 24px rgba(61,126,255,.5);}
.btn-ion{background:linear-gradient(145deg,#0d2a18,#1a5a28);border:2px solid rgba(46,204,113,.5);box-shadow:0 4px 24px rgba(46,204,113,.3);}
.btn-data{background:linear-gradient(145deg,#2a1045,#4a1a70);border:2px solid rgba(155,89,182,.5);box-shadow:0 4px 24px rgba(155,89,182,.3);}
.btn-sonar{background:linear-gradient(145deg,#0a2035,#103050);border:2px solid rgba(0,200,255,.45);box-shadow:0 4px 24px rgba(0,200,255,.25);}
.conn-band{display:flex;align-items:center;gap:8px;background:rgba(0,0,0,.22);border:1px solid rgba(255,255,255,.05);border-radius:9px;padding:7px 12px;margin-top:14px;}
.mn-ota{width:100%;margin-top:10px;padding:12px;border:1px solid rgba(61,126,255,.4);background:rgba(61,126,255,.12);color:#5ab0ff;border-radius:12px;font-family:'Orbitron',monospace;font-size:11px;font-weight:700;letter-spacing:1px;cursor:pointer;transition:transform .1s;}
.mn-ota:active{transform:scale(.98);}
.cdot{width:7px;height:7px;border-radius:50%;flex-shrink:0;}
.cdot.g{background:#2ecc71;box-shadow:0 0 7px #2ecc71;animation:blk 1.5s infinite;}
.cdot.r{background:#e74c3c;box-shadow:0 0 7px #e74c3c;}
.cdot.y{background:#f1c40f;box-shadow:0 0 7px #f1c40f;animation:blk .8s infinite;}
@keyframes blk{0%,100%{opacity:1}50%{opacity:.3}}
.c-txt{font-size:10px;letter-spacing:2px;color:rgba(255,255,255,.35);}
.c-raw{font-family:'Orbitron',monospace;font-size:9px;color:rgba(255,255,255,.22);margin-left:auto;}

/* IONIC */
#s-ionic .card{display:none!important;}
.ionic-full{position:fixed;inset:0;background:#0a0a0a;display:flex;flex-direction:column;z-index:100;}
.ionic-top{display:flex;align-items:center;justify-content:space-between;padding:10px 14px;background:#111;flex-shrink:0;}
.ion-btn{border:none;border-radius:10px;color:#fff;padding:8px 16px;font-size:13px;font-weight:700;cursor:pointer;}
.ion-btn.red{background:#e74c3c;}.ion-btn.blue{background:#3d7eff;}
.ionic-title{font-family:'Orbitron',monospace;font-size:14px;color:#fff;letter-spacing:3px;}
.gauge-wrap{flex:1;display:flex;align-items:center;justify-content:center;position:relative;padding:2px;background:#0a0a0a;min-height:55vh;}
#ionicGauge{display:block;}
.center-val{position:absolute;font-family:'Orbitron',monospace;font-weight:900;color:#1a1a1a;text-align:center;pointer-events:none;transition:color .3s;line-height:1;}
.ion-info{display:flex;background:#111;border-top:1px solid rgba(255,255,255,.08);flex-shrink:0;}
.ion-box{flex:1;text-align:center;padding:7px 4px;border-right:1px solid rgba(255,255,255,.08);}
.ion-box:last-child{border-right:none;}
.ion-val{font-family:'Orbitron',monospace;font-size:13px;font-weight:700;color:#fff;transition:color .3s;}
.ion-lbl{font-size:8px;letter-spacing:2px;color:rgba(255,255,255,.3);margin-top:2px;}
.ion-ctrl{display:flex;align-items:center;justify-content:space-between;padding:10px 18px;background:#111;border-top:1px solid rgba(255,255,255,.08);flex-shrink:0;}
.ctrl-grp{display:flex;flex-direction:column;align-items:center;gap:6px;}
.ctrl-lbl{font-size:10px;color:rgba(255,255,255,.45);letter-spacing:1px;}
.ctrl-btn{width:38px;height:38px;border:none;border-radius:8px;background:#3d7eff;color:#fff;font-size:18px;font-weight:700;cursor:pointer;}
.ctrl-val{font-family:'Orbitron',monospace;font-size:16px;font-weight:700;color:#fff;}
.calib-btn{width:74px;height:74px;border:none;border-radius:12px;background:#2ecc71;color:#fff;font-size:10px;font-weight:700;cursor:pointer;text-align:center;line-height:1.5;box-shadow:0 4px 16px rgba(46,204,113,.4);}
.ion-conn{display:flex;align-items:center;gap:7px;background:#0d0d0d;padding:5px 14px;border-top:1px solid rgba(255,255,255,.05);flex-shrink:0;}

/* PAGE HEADER */
.ph{display:flex;align-items:center;gap:12px;margin-bottom:16px;}
.btn-bk{width:36px;height:36px;border:1px solid rgba(255,255,255,.1);background:rgba(255,255,255,.05);border-radius:50%;cursor:pointer;flex-shrink:0;display:flex;align-items:center;justify-content:center;font-size:15px;color:rgba(255,255,255,.55);}
.back-bar .btn-bk{border:1.5px solid #3d9eff;background:rgba(61,126,255,.2);color:#5ab0ff;}
.btn-geri{display:block;width:100%;margin-top:12px;padding:13px;border:1.5px solid #3d9eff;background:linear-gradient(135deg,#2a5fe8,#3d7eff);border-radius:12px;color:#fff;font-family:'Orbitron',monospace;font-size:12px;font-weight:700;letter-spacing:1.5px;cursor:pointer;box-shadow:0 3px 12px rgba(61,126,255,.3);}
.btn-geri:active{transform:scale(.98);}
.ph-t{font-family:'Orbitron',monospace;font-size:14px;font-weight:900;letter-spacing:2px;}
.ph-t.cb{color:#3d7eff;}.ph-t.cp{color:#9b59b6;}
.ph-s{font-size:9px;letter-spacing:3px;color:rgba(255,255,255,.26);margin-top:2px;}

/* FREKANS */
.freq-box{background:rgba(0,0,0,.35);border:1px solid rgba(61,126,255,.25);border-radius:14px;padding:14px 16px;margin-bottom:12px;text-align:center;transition:border-color .4s;}
.freq-name{font-family:'Orbitron',monospace;font-size:22px;font-weight:900;color:#3d7eff;letter-spacing:3px;margin-bottom:5px;}
.freq-hz{font-family:'Orbitron',monospace;font-size:34px;font-weight:700;color:#fff;line-height:1;display:flex;align-items:baseline;justify-content:center;gap:7px;}
.freq-unit{font-size:16px;opacity:.5;}
.freq-bar{height:3px;border-radius:2px;margin-top:10px;background:rgba(255,255,255,.06);overflow:hidden;}
.freq-prog{height:100%;width:0%;border-radius:2px;background:linear-gradient(90deg,#3d7eff,#80c4ff);transition:width .4s;}
.tab-row{display:flex;gap:8px;margin-bottom:12px;}
.btn-tab{flex:1;padding:8px;border:1px solid rgba(255,255,255,.09);background:rgba(255,255,255,.04);border-radius:9px;color:rgba(255,255,255,.45);font-family:'Orbitron',monospace;font-size:9px;letter-spacing:1px;cursor:pointer;transition:all .2s;}
.btn-tab.active{background:rgba(61,126,255,.16);border-color:rgba(61,126,255,.45);color:#3d7eff;}
.tab-c{display:none;}.tab-c.active{display:block;}
.metal-list{display:flex;flex-direction:column;gap:6px;max-height:300px;overflow-y:auto;}
.btn-metal{width:100%;padding:12px 14px;border:1px solid rgba(255,255,255,.07);border-radius:12px;background:rgba(255,255,255,.03);display:flex;align-items:center;justify-content:space-between;cursor:pointer;transition:all .2s;position:relative;}
.btn-metal.active{border-color:rgba(61,126,255,.6);background:rgba(61,126,255,.12);}
.btn-metal.active::after{content:'◆';position:absolute;right:14px;font-size:9px;color:#3d7eff;}
.m-name{font-family:'Orbitron',monospace;font-size:12px;font-weight:700;color:#fff;letter-spacing:2px;}
.m-hz{font-family:'Orbitron',monospace;font-size:11px;color:rgba(255,255,255,.4);}
.btn-metal.active .m-name{color:#3d7eff;}
.manuel-sec{background:rgba(0,0,0,.3);border:1px solid rgba(61,126,255,.18);border-radius:13px;padding:13px 14px;}
.man-lbl{font-size:9px;letter-spacing:3px;color:rgba(255,255,255,.28);margin-bottom:10px;}
.man-disp{font-family:'Orbitron',monospace;font-size:28px;font-weight:700;color:#3d7eff;text-align:center;background:rgba(0,0,0,.3);border:1px solid rgba(61,126,255,.2);border-radius:9px;padding:9px;margin-bottom:9px;min-height:52px;display:flex;align-items:center;justify-content:center;}
.man-disp span{opacity:.35;font-size:14px;}
.numpad{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-bottom:7px;}
.btn-num{padding:12px 4px;border:1px solid rgba(255,255,255,.09);background:rgba(255,255,255,.04);border-radius:10px;color:#fff;font-family:'Orbitron',monospace;font-size:15px;font-weight:700;cursor:pointer;text-align:center;}
.btn-num:active{transform:scale(.92);}
.btn-del{background:rgba(231,76,60,.07);border-color:rgba(231,76,60,.2);color:#e74c3c;}
.btn-zero{grid-column:span 2;}
.btn-send{width:100%;padding:13px;font-size:12px;letter-spacing:2px;background:linear-gradient(135deg,#2e5fe8,#3d7eff);border-color:rgba(61,126,255,.5);}
.man-range{font-size:9px;letter-spacing:2px;color:rgba(255,255,255,.2);text-align:center;margin-top:4px;}
.stat-row{display:flex;align-items:center;justify-content:center;gap:8px;margin-top:10px;}
.sdot{width:7px;height:7px;border-radius:50%;background:#2ecc71;box-shadow:0 0 7px #2ecc71;animation:blk 1.5s infinite;}
.sdot.off{background:#e74c3c;box-shadow:0 0 7px #e74c3c;animation:none;}
.s-txt{font-size:10px;letter-spacing:2px;color:rgba(255,255,255,.32);}

/* IZGARA */
.data-card{padding:18px 16px!important;}
.gs-row{display:flex;align-items:center;gap:8px;margin-bottom:16px;}
.gs-lbl{font-family:'Orbitron',monospace;font-size:11px;letter-spacing:2px;color:rgba(255,255,255,.6);width:60px;flex-shrink:0;}
.gs-btns{display:flex;gap:10px;flex-wrap:wrap;}
.gs-btn{padding:12px 16px;border:1px solid rgba(255,255,255,.15);background:rgba(255,255,255,.07);border-radius:12px;color:rgba(255,255,255,.7);font-family:'Orbitron',monospace;font-size:12px;letter-spacing:1px;cursor:pointer;transition:all .2s;}
.gs-btn.active{background:rgba(155,89,182,.2);border-color:rgba(155,89,182,.6);color:#9b59b6;}
.gs-start{width:100%;padding:22px;margin-top:20px;border:none;border-radius:12px;background:linear-gradient(135deg,#2e5fe8,#9b59b6);color:#fff;font-family:'Orbitron',monospace;font-size:18px;font-weight:700;letter-spacing:4px;cursor:pointer;box-shadow:0 4px 20px rgba(155,89,182,.4);}
.data-stats{display:flex;gap:6px;margin-bottom:10px;}
.ds-box{flex:1;background:rgba(0,0,0,.25);border-radius:8px;border:1px solid rgba(255,255,255,.06);padding:6px 3px;text-align:center;}
.ds-val{font-family:'Orbitron',monospace;font-size:12px;font-weight:700;color:#2ecc71;transition:color .4s;}
.ds-lbl{font-size:8px;letter-spacing:1px;color:rgba(255,255,255,.25);margin-top:2px;}
.grid-wrap{margin-bottom:10px;border-radius:10px;overflow:hidden;background:#080810;border:1px solid rgba(155,89,182,.2);}
#gridCanvas{display:block;width:100%;}
.gpr-live{display:flex;align-items:center;gap:8px;background:rgba(0,0,0,.3);border:1px solid rgba(155,89,182,.12);border-radius:9px;padding:6px 10px;margin-bottom:8px;}
.gpr-volt{font-family:'Orbitron',monospace;font-size:18px;font-weight:900;color:#9b59b6;transition:color .3s;min-width:76px;}
.gpr-pos{font-family:'Orbitron',monospace;font-size:9px;color:rgba(255,255,255,.3);}
.gpr-adc{font-family:'Orbitron',monospace;font-size:8px;color:rgba(255,255,255,.2);margin-left:auto;}
.grid-ctrl{display:flex;gap:10px;margin-top:0;}
.btn-gpr{flex:1;padding:14px 8px;border:1px solid rgba(255,255,255,.15);background:rgba(255,255,255,.07);border-radius:12px;color:rgba(255,255,255,.7);font-family:'Orbitron',monospace;font-size:12px;letter-spacing:1px;cursor:pointer;text-align:center;}
.btn-gpr.act{background:rgba(155,89,182,.2);border-color:rgba(155,89,182,.55);color:#9b59b6;}
.dc-mini{display:flex;align-items:center;gap:6px;background:rgba(0,0,0,.2);border:1px solid rgba(255,255,255,.06);border-radius:8px;padding:5px 9px;}

/* SONAR - YENİ: yukarıdan aşağı */
#s-sonar{position:fixed!important;inset:0;display:none;z-index:200;background:#000018;padding:0!important;max-width:none!important;width:100%!important;}
#s-sonar.active{display:block!important;}
.sonar-fs{position:absolute;inset:0;}
#sonarCanvas{position:absolute;top:0;left:0;width:100%;height:100%;display:block;}
.sonar-back{position:absolute;bottom:24px;left:50%;transform:translateX(-50%);z-index:300;padding:10px 32px;background:rgba(0,0,0,.65);border:1px solid rgba(255,255,255,.25);border-radius:30px;color:rgba(255,255,255,.8);font-family:'Orbitron',monospace;font-size:11px;letter-spacing:2px;cursor:pointer;}

/* 3D MODAL */
#modal3d{display:none;position:fixed;inset:0;background:#000010;z-index:500;}
.m3d-top{position:absolute;top:10px;left:10px;right:10px;display:flex;justify-content:space-between;align-items:center;z-index:10;}
.m3d-title{font-family:'Orbitron',monospace;font-size:11px;color:#9b59b6;letter-spacing:2px;}
.m3d-close{background:rgba(231,76,60,.3);border:1px solid #e74c3c;border-radius:8px;color:#e74c3c;padding:6px 14px;font-family:'Orbitron',monospace;font-size:10px;cursor:pointer;}
#canvas3d{display:block;width:100%;height:100%;touch-action:none;}

/* TOAST */
.toast{position:fixed;bottom:24px;left:50%;transform:translateX(-50%) translateY(80px);background:rgba(14,18,28,.96);border:1px solid rgba(255,255,255,.1);color:#fff;padding:8px 18px;border-radius:50px;font-size:11px;letter-spacing:1px;transition:transform .28s;pointer-events:none;white-space:nowrap;z-index:999;}
.toast.show{transform:translateX(-50%) translateY(0);}

/* ══ DEDSİS STİL — İYONİK ══ */
.dedsis-wrap{position:fixed;inset:0;background:linear-gradient(180deg,#0d1520 0%,#0a1018 60%,#080c12 100%);display:flex;flex-direction:column;z-index:100;font-family:'Rajdhani',sans-serif;overflow:hidden;}
.ded-topbar{display:flex;align-items:center;justify-content:space-between;padding:10px 16px;background:rgba(0,0,0,.5);border-bottom:1px solid rgba(255,255,255,.07);flex-shrink:0;}
.ded-back{background:rgba(231,76,60,.15);border:1px solid rgba(231,76,60,.5);color:#e74c3c;padding:7px 16px;border-radius:6px;font-size:12px;font-weight:700;cursor:pointer;letter-spacing:1px;}
.ded-title{font-family:'Orbitron',monospace;font-size:13px;color:#aac8ff;letter-spacing:4px;}
.ded-snd{background:rgba(61,126,255,.15);border:1px solid rgba(61,126,255,.4);color:#3d7eff;padding:7px 12px;border-radius:6px;font-size:15px;cursor:pointer;}
.ded-main{flex:1;display:flex;flex-direction:column;padding:8px 8px 4px;gap:4px;min-height:0;}
.ded-tri-wrap{flex:1.6;position:relative;display:flex;align-items:center;justify-content:center;min-height:0;}
#ionicTriangle{display:block;width:100%;height:100%;}
.ded-volt-lbl{position:absolute;bottom:4px;left:50%;transform:translateX(-50%);font-family:'Orbitron',monospace;font-size:12px;color:rgba(200,220,255,.6);letter-spacing:2px;}
.ded-graph-wrap{flex:0.7;position:relative;background:rgba(0,0,0,.4);border:1px solid rgba(255,255,255,.07);border-radius:6px;overflow:hidden;min-height:0;}
#ionicGraph{display:block;width:100%;height:100%;}
.ded-graph-lbl{position:absolute;bottom:2px;left:50%;transform:translateX(-50%);font-size:8px;color:rgba(255,255,255,.2);white-space:nowrap;letter-spacing:1px;}
.ded-bottom{display:flex;align-items:stretch;background:rgba(5,8,15,.95);border-top:2px solid rgba(40,60,100,.6);flex-shrink:0;}
.ded-ctrl-grp{display:flex;flex-direction:column;align-items:center;justify-content:center;padding:12px 0;width:88px;flex-shrink:0;border-right:1px solid rgba(255,255,255,.07);}
.ded-ctrl-grp:last-child{border-right:none;border-left:1px solid rgba(255,255,255,.07);}
.ded-ctrl-lbl{font-size:10px;font-weight:700;letter-spacing:3px;color:rgba(180,200,255,.55);margin-bottom:6px;}
.ded-ctrl-val{font-family:'Orbitron',monospace;font-size:28px;font-weight:900;color:#fff;line-height:1;margin:6px 0;}
.ded-arrow-btn{width:66px;height:46px;border:none;cursor:pointer;background:transparent;position:relative;display:block;}
.ded-arrow-btn.up::before{content:'';position:absolute;inset:0;clip-path:polygon(50% 4%,96% 96%,4% 96%);background:linear-gradient(180deg,#6aafff 0%,#1a50cc 100%);}
.ded-arrow-btn.dn::before{content:'';position:absolute;inset:0;clip-path:polygon(4% 4%,96% 4%,50% 96%);background:linear-gradient(180deg,#1a50cc 0%,#6aafff 100%);}
.ded-arrow-btn:active::before{filter:brightness(1.5);}
.ded-center{flex:1;display:flex;flex-direction:column;align-items:center;justify-content:center;padding:8px 4px;gap:5px;}
.ded-logo{font-family:'Orbitron',monospace;font-size:12px;font-weight:900;color:#fff;letter-spacing:2px;text-align:center;line-height:1.2;}
.ded-logo-circle{width:48px;height:48px;border-radius:50%;background:#fff;display:flex;align-items:center;justify-content:center;font-family:'Orbitron',monospace;font-size:21px;font-weight:900;color:#157a3a;border:2px solid #2ecc71;box-shadow:0 0 16px rgba(46,204,113,.55);}
.ded-logo span{display:block;font-size:8px;letter-spacing:4px;color:#4a8cff;margin-top:2px;}
.ded-batt-row{display:flex;align-items:center;gap:8px;}
.ded-batt-icon{display:flex;align-items:center;}
.ded-batt-body{width:28px;height:13px;border:1.5px solid #2ecc71;border-radius:2px;display:flex;align-items:center;padding:2px;gap:1px;}
.ded-batt-fill{height:100%;border-radius:1px;background:#2ecc71;}
.ded-batt-tip{width:3px;height:6px;background:#2ecc71;border-radius:0 1px 1px 0;margin-left:1px;}
.ded-vval{font-family:'Orbitron',monospace;font-size:12px;color:#2ecc71;font-weight:700;}
.ded-btns-row{display:flex;gap:8px;margin-top:2px;}
.ded-main-btn{padding:9px 14px;background:#2ecc71;border:none;border-radius:10px;color:#fff;font-family:'Orbitron',monospace;font-size:9px;font-weight:700;cursor:pointer;letter-spacing:1px;line-height:1.4;text-align:center;}
.ded-reset-btn{padding:9px 14px;background:#e74c3c;border:none;border-radius:10px;color:#fff;font-family:'Orbitron',monospace;font-size:9px;font-weight:700;cursor:pointer;letter-spacing:1px;}
.ded-conn{display:flex;align-items:center;gap:7px;background:#050810;padding:4px 14px;border-top:1px solid rgba(255,255,255,.04);flex-shrink:0;}

.back-bar{
  display:flex;
  align-items:center;
  padding:8px 14px;
  background:#000;
  border-top:2px solid #1a1a1a;
  flex-shrink:0;
  order:999;
  margin-top:auto;
}

/* baslik (.ph) icindeki geri dugmesi: alt cubuk zemini olmadan, yeri ayni */
.ph .back-bar{background:transparent;border-top:none;padding:0;margin-top:0;}
.grid-legend{display:flex;align-items:center;gap:8px;padding:8px 4px 2px;}
.gl-bar{flex:1;height:10px;border-radius:5px;background:linear-gradient(to right,rgb(0,80,255) 0%,rgb(0,220,60) 20%,rgb(230,220,0) 50%,rgb(255,60,0) 60%,rgb(255,0,0) 100%);position:relative;}
.gl-lbl{font-size:10px;color:#888;font-family:monospace;letter-spacing:.5px;}
.gl-mid{position:absolute;top:-14px;left:50%;transform:translateX(-50%);font-size:9px;color:#666;font-family:monospace;}
@keyframes pulse3d{0%{box-shadow:0 0 0 0 rgba(155,89,182,.7);}70%{box-shadow:0 0 0 14px rgba(155,89,182,0);}100%{box-shadow:0 0 0 0 rgba(155,89,182,0);}}
.btn3d-pulse{animation:pulse3d 1.4s infinite;}

/* ══ GEOSCAN PRO CSS ══ */
#scan-modal{display:none;position:fixed;inset:0;background:rgba(0,0,0,.92);z-index:300;align-items:center;justify-content:center;}
#scan-modal.show{display:flex;}
#save-modal{display:none;position:fixed;inset:0;background:rgba(0,0,0,.92);z-index:310;align-items:center;justify-content:center;}
#save-modal.show{display:flex;}
.smd{background:#1e1e1e;border:2px solid #ff6a00;border-radius:16px;padding:20px;width:92%;max-width:320px;}
.smd-ttl{font-size:12px;font-weight:700;color:#ff6a00;text-align:center;letter-spacing:2px;margin-bottom:14px;}
.smd-row{display:flex;gap:8px;margin-bottom:10px;}
.smd-f{flex:1;}
.smd-f label{font-size:8px;color:#555;letter-spacing:1px;display:block;margin-bottom:3px;}
.smd-f input,.smd-f select{width:100%;background:#111;border:1px solid #333;color:#eee;padding:8px;border-radius:7px;font-family:monospace;font-size:12px;}
.smd-f input:focus{outline:none;border-color:#ff6a00;}
.smd-prev{background:#111;border:1px solid #2a2a2a;border-radius:7px;padding:8px;text-align:center;font-family:monospace;font-size:9px;color:#ff6a00;line-height:1.8;margin:10px 0;}
.smd-btns{display:flex;gap:8px;}
.smd-btns button{flex:1;padding:11px;border:none;border-radius:8px;font-size:11px;font-weight:700;cursor:pointer;}
.smd-ok{background:#ff6a00;color:#fff;}
.smd-cancel{background:#2a2a2a;color:#666;}
#scan-sbar{height:8px;flex-shrink:0;background:linear-gradient(to right,#0000cc,#00aaff,#00ff88,#aaff00,#ffcc00,#ff6a00,#ff0000);}
#scan-tabs{display:flex;background:#1a1a1a;border-bottom:1px solid #222;flex-shrink:0;padding-top:8px;}
.stab{flex:1;padding:7px 2px;text-align:center;font-size:9px;font-weight:700;color:#444;cursor:pointer;border-bottom:2px solid transparent;letter-spacing:.5px;}
.stab.on{color:#ff6a00;border-bottom-color:#ff6a00;}
#scan-view{flex:1;background:#000;position:relative;overflow:hidden;}
#scan-cv{position:absolute;top:0;left:0;}
#scan-btns{display:flex;gap:5px;padding:6px 8px;background:#1a1a1a;border-top:1px solid #222;flex-shrink:0;}
.sbtn{flex:1;border:none;border-radius:10px;font-size:10px;font-weight:900;padding:13px 1px;cursor:pointer;color:#fff;letter-spacing:.5px;text-shadow:0 1px 3px rgba(0,0,0,.4);box-shadow:0 -2px 6px rgba(0,0,0,.25) inset;}
.sbtn.stop{background:#e0392b;}
.sbtn.step{background:#2a6ac0;}
.sbtn.auto{background:#2a8a2a;}
#heat-filter{display:none;align-items:center;gap:8px;padding:8px 12px;background:#1a1a1a;border-top:1px solid #222;flex-shrink:0;}
#heat-filter input{flex:1;accent-color:#ff6a00;}
.hf-l{font-family:'Orbitron',monospace;font-size:8px;font-weight:700;color:#888;letter-spacing:.5px;white-space:nowrap;}
.hf-cur{font-family:'Orbitron',monospace;font-size:8px;font-weight:700;color:#ff8a3d;min-width:52px;text-align:right;}
#scan-top-btns{display:flex;gap:6px;padding:6px 8px;background:#1a1a1a;border-bottom:1px solid #222;flex-shrink:0;}
.sbtn-top{flex:1;border:none;border-radius:12px;font-size:11px;font-weight:900;padding:11px 2px;cursor:pointer;color:#fff;letter-spacing:.5px;text-shadow:0 1px 3px rgba(0,0,0,.4);box-shadow:0 2px 6px rgba(0,0,0,.3);transition:transform .1s;}
.sbtn-top:active{transform:scale(.95);}
.sbtn-top.stop{background:#e0392b;}
.sbtn-top.auto{background:#2a8a2a;}
.sbtn-top.dep{background:#7a4a00;}
#scan-step-wrap{display:flex;justify-content:center;align-items:center;padding:12px 0 18px;background:#1a1a1a;border-top:1px solid #222;flex-shrink:0;}
.sbtn-step{width:122px;height:122px;border-radius:50%;border:3px solid #5ab0ff;background:radial-gradient(circle at 50% 38%,#3d8ae0,#1f4f9c);color:#fff;font-size:17px;font-weight:900;letter-spacing:1px;line-height:1.15;cursor:pointer;box-shadow:0 6px 20px rgba(42,106,192,.5),0 0 0 6px rgba(42,106,192,.12);text-shadow:0 1px 4px rgba(0,0,0,.5);transition:transform .1s;}
.sbtn-step:active{transform:scale(.93);}
.sbtn-step:disabled{opacity:.4;filter:grayscale(.5);cursor:default;}
.sbtn:disabled{opacity:.25;pointer-events:none;}
#scan-info{background:#1a1a1a;border-top:1px solid #222;display:flex;align-items:center;padding:3px 8px;height:22px;gap:8px;flex-shrink:0;font-size:8px;color:#333;}
.siv{color:#666;font-family:monospace;}
#spbw{flex:1;height:2px;background:#222;border-radius:1px;overflow:hidden;}
#spb{height:100%;width:0%;background:linear-gradient(90deg,#ff6a00,#ffb347);}
#td-bar{position:absolute;top:6px;left:0;right:0;display:flex;align-items:stretch;padding:8px 10px;gap:8px;z-index:10;}
.tdb3{flex:1;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:3px;height:54px;border:1.5px solid rgba(255,255,255,.2);border-radius:16px;background:rgba(30,34,44,.92);backdrop-filter:blur(4px);color:#fff;cursor:pointer;box-shadow:0 2px 8px rgba(0,0,0,.45);transition:transform .12s;}
.tdb3:active{transform:scale(.94);}
.tdb3 .t3i{font-size:18px;line-height:1;}
.tdb3 .t3l{font-family:'Orbitron',monospace;font-size:8px;font-weight:700;letter-spacing:1px;opacity:.9;}
.tdb3.dep{border-color:#ff8a3d;background:rgba(58,42,0,.92);}
.tdb3.home{border-color:#ff8a3d;background:rgba(122,58,0,.9);}
.tdb3.back{border-color:#3d9eff;background:rgba(26,58,106,.9);}
.tdb3.save{border-color:#2ecc71;background:rgba(26,74,42,.92);}
#td-filter{position:absolute;bottom:10px;left:10px;right:10px;display:flex;align-items:center;gap:8px;background:rgba(10,14,20,.88);backdrop-filter:blur(4px);border:1px solid rgba(61,126,255,.35);border-radius:12px;padding:9px 12px;z-index:11;}
#td-filter input{flex:1;accent-color:#ff6a00;}
.tf-l{font-family:'Orbitron',monospace;font-size:8px;font-weight:700;color:#9fb4d0;white-space:nowrap;}
.tf-cur{font-family:'Orbitron',monospace;font-size:8px;font-weight:700;color:#ff8a3d;min-width:50px;text-align:right;}
#td-bar::-webkit-scrollbar{display:none;}
.tdb{width:34px;height:34px;background:rgba(34,34,34,.85);border:1px solid #2a2a2a;border-radius:8px;display:flex;align-items:center;justify-content:center;font-size:13px;cursor:pointer;flex-shrink:0;}
.tdb.on{border-color:#ff6a00;background:rgba(255,106,0,.15);}
.tdb.onai{border-color:#c084fc;background:rgba(168,85,247,.28);box-shadow:0 0 10px rgba(168,85,247,.6);}
#tdb-ai{width:40px;height:40px;font-size:17px;border-width:2px;border-color:rgba(168,85,247,.5)!important;}
#td-area{position:absolute;inset:0;background:#000;overflow:hidden;}
#td-cv{display:block;width:100%;height:100%;touch-action:none;cursor:grab;}
#panel-4d{position:absolute;top:58px;left:0;right:0;display:none;background:rgba(20,20,20,.72);backdrop-filter:blur(4px);border-top:1px solid rgba(255,106,0,.5);padding:3px 10px;z-index:10;}
#panel-4d.on{display:block;}
.p4-row{display:flex;align-items:center;gap:8px;}
.p4-lbl{font-size:8px;color:#ff6a00;letter-spacing:1px;white-space:nowrap;}
.p4-marks{display:none;}
#layer-sl{flex:1;accent-color:#ff6a00;height:3px;}
#layer-lbl{font-size:9px;color:#ff6a00;font-family:monospace;min-width:50px;text-align:right;}
#panel-ai{position:absolute;top:58px;left:0;right:0;display:none;background:rgba(20,20,20,.72);backdrop-filter:blur(4px);border-top:1px solid rgba(168,85,247,.5);padding:1px 8px;max-height:42px;overflow-y:auto;z-index:9;}
#panel-ai.on{display:block;}
#panel-ai::-webkit-scrollbar{width:2px;}
#td-scale{position:absolute;bottom:0;left:0;right:0;height:3px;background:linear-gradient(to right,#0000cc,#00aaff,#00ff88,#aaff00,#ffcc00,#ff6a00,#ff0000);z-index:10;}
#td-back-float{position:absolute;bottom:16px;left:50%;transform:translateX(-50%);width:44px;height:44px;
  background:rgba(26,58,106,.85);backdrop-filter:blur(4px);border:2px solid #2a6ac0;border-radius:12px;
  display:flex;align-items:center;justify-content:center;font-size:20px;color:#fff;z-index:11;
  box-shadow:0 2px 10px rgba(0,0,0,.5);}
#td-slbl{display:none;}
#td-nav{display:flex;flex-shrink:0;}
.tnav{flex:1;padding:16px;border:none;font-size:14px;font-weight:900;cursor:pointer;color:#fff;letter-spacing:1.5px;text-shadow:0 1px 3px rgba(0,0,0,.4);box-shadow:0 -2px 6px rgba(0,0,0,.25) inset;}
.tnav.bk{background:#2a6ac0;}
.tnav.hm{background:#ff8a00;}
#scan-view{height:50vh;}
#s-3d{position:fixed!important;inset:0;display:none;z-index:250;background:#000;width:100%!important;}
#s-3d.active{display:block!important;}
.hidden{display:none!important;}
.fdial-name{font-family:'Orbitron',monospace;font-size:20px;font-weight:900;letter-spacing:3px;text-align:center;color:#3d7eff;margin:6px 0 2px;}
.fdial-sub{font-size:9px;letter-spacing:3px;color:rgba(255,255,255,.3);text-align:center;margin-bottom:10px;}
.fdial-wrap{position:relative;width:min(260px,72vw);aspect-ratio:1/1;margin:4px auto 8px;}
#freqDialCv{display:block;width:100%;height:100%;}
.fdial-center{position:absolute;top:50%;left:50%;transform:translate(-50%,-50%);text-align:center;pointer-events:none;background:rgba(5,12,20,.9);padding:10px 20px;border-radius:40px;border:1px solid rgba(61,126,255,.55);box-shadow:0 4px 18px rgba(0,0,0,.65),inset 0 0 14px rgba(61,126,255,.12);}
.fdial-hz{font-family:'Orbitron',monospace;font-size:30px;font-weight:900;line-height:1;color:#eaf4ff;text-shadow:0 0 10px rgba(61,126,255,.5);}
.fdial-u{font-size:13px;opacity:.5;font-weight:400;margin-left:2px;}
.fdial-stat{display:flex;align-items:center;justify-content:center;gap:7px;margin-top:6px;}
.fdial-back{width:100%;margin-top:16px;padding:13px;border:1.5px solid #3d9eff;background:linear-gradient(135deg,#2a5fe8,#3d7eff);border-radius:12px;color:#fff;font-family:'Orbitron',monospace;font-size:12px;font-weight:700;letter-spacing:1.5px;cursor:pointer;box-shadow:0 3px 12px rgba(61,126,255,.3);}
.fdial-back:active{transform:scale(.98);}
.dalga-row{display:flex;align-items:center;gap:8px;margin:10px 0 2px}
.dalga-lbl{font-size:11px;color:#8a93a0;font-weight:800;letter-spacing:1px;flex-shrink:0}
.dalga-seg{flex:1;padding:10px 6px;border:1px solid #2a3340;background:#0f0f0f;color:#7a8794;border-radius:9px;font-size:13px;font-weight:800;cursor:pointer;transition:.12s}
.dalga-seg.on{border-color:#2ecc71;background:rgba(46,204,113,.14);color:#2ecc71;box-shadow:0 0 10px rgba(46,204,113,.25)}
</style>
</head>
<body>
<div class="app">

<!-- MENÜ -->
<div class="screen active" id="s-menu">
  <div class="card">
    <div class="mn-top">
      <div class="mn-ring"><span class="mn-bt">BT</span></div>
      <div class="mn-tech">GRADYOMETRE</div>
    </div>
    <div class="mode-grid">
      <button class="btn-mode btn-freq" style="border:none;box-shadow:none;" onclick="doZeroBtn()"><img src="data:image/jpeg;base64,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" style="position:absolute;inset:0;width:100%;height:100%;object-fit:cover;z-index:0;" alt="frekans"><span class="mode-lbl" style="position:relative;z-index:2;text-shadow:0 1px 3px rgba(0,0,0,1),0 0 6px rgba(0,0,0,.9);">SIFIRLA</span><span class="mode-desc" style="position:relative;z-index:2;text-shadow:0 1px 3px rgba(0,0,0,1),0 0 6px rgba(0,0,0,.9);color:rgba(255,255,255,.85);">Dengele · Sıfırla</span></button>
      <button class="btn-mode btn-ion" style="border:none;box-shadow:none;" onclick="goPage('ionic')"><img src="data:image/jpeg;base64,/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAMCAgMCAgMDAwMEAwMEBQgFBQQEBQoHBwYIDAoMDAsKCwsNDhIQDQ4RDgsLEBYQERMUFRUVDA8XGBYUGBIUFRT/2wBDAQMEBAUEBQkFBQkUDQsNFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBT/wAARCAFAAOQDASIAAhEBAxEB/8QAHQAAAQUBAQEBAAAAAAAAAAAABgMEBQcIAAIBCf/EAFgQAAEDAgQEAwQGBgQKBgcJAAECAwQFEQAGEiEHEzFBIlFhFDJxgQgVQlKRoRYjYrHB0SQzcoIJJkNjkqKywuHwFyU0ZsPTGDVTc3R18TY5VmSDk5Wj0v/EABsBAAIDAQEBAAAAAAAAAAAAAAMEAQIFBgAH/8QAPBEAAgIBAwEFBQYEBAcBAAAAAQIAAxEEEiExBRNBUWEiMnGBoRSRscHR8DNC4fFTYnOyFSMkQ1JygpL/2gAMAwEAAhEDEQA/APyqwT5cyI/mKkyZ6JjEdtjVqS4lZUbC/YEYGMXpwdy59Y8Mq9UDMSyxGLvMBQ6dH6sW1FKCkX9Tg1Sb2xFNTaaa9wPiJRmn1wolgq+1jgk33w+jR9Z622xRRmMM2BCjiDwokZAgZflPVBmYKvE9rSlptSS0NvCb9Tv2wEKYKe+NY/S+4fJyrlXhI8maqT7dl9L5SWgnl+5t1N+uMzppC3lWTc/AYatp7t9uJlaDWfadOLWOc5+hIkJyz549ojlere1hfE4/lt9lOpSSO/TDRqGU88E20tk9PhgPd+k0hardDI3knQpV+hAx8Dd++HiWP6M6q/RSR+/CXLtiNkvuiPIPnjuQfMYccvH0Nk48EkFo25B8xjuQfMYdck47leuJ2SN8a8g+Yx3IPmMOuT6/lj5yrYjZJ3xsWSO+PJbt3w6LZx5Ld8Rtk5jfl+uO5frhYt274+cs4jbJzEuX644othXlnHzTj22ezEtPrh/RqQaxOEYPJZJQtepQJHhSVW+drYa8u5FsGHDLLD2Y6+/HYdS24zBlSfEOobZUoj42BxKJuYCDtsFaFiek5HDCQvhc5nT29oMImiF7Jy1aySPe1dLYEY8PnqWOc21pQV3cNr27D1ONPMZESfoJTMye2qunMyI/s3L2Ow31X/higcsU4zHqiAqSOXBecvFih87Ae8Psp819sGsq2leOomfpdX3wtJPusR92ILnbHY47HHYUmtOx2Ox2PT06xHbFwcMuItIyzkGo06oVaosSHFvhqDHjtrQouNBAXrUk2AsrUn7XgtaxOKxrraGpwCEpQOS2bJFhfQN8RyeuCqxqbiL2VremG6RdG5Hna2JanovbESzscTdNTcpxesSLTxNl/TjY15L4KKPbLKR+SMVFwGyvQK/xPocLMDzTFHektoklatACSBfftfzxc304k2yTwZV0/wAW0/uRjJKqq7Tp6ltqKVDSQQfQY2LyFuJPpOL7LRruzginBO7n/wCjNxfTh4UcOsm0miOZWTCgT3QsOxo72sKbAGlZ3Nje+/fGCpLCUOS7EEcpViPiMSlVzjNqaAH5Dju32lE4hGXeb7SSf8ir94wC51sbKjE1ezNHboqBXY5YjxMZJRaE9/bT/HDYJucP0pvAf2+2j/ew2CfIXwpN3M8BFsfQkY96SdibY+hrfzxOJ7M82GO0+mFQkeQGOIx7EjMR0i3THxSQe2FtOPmj5Y9iezEFJwmU7nDhSfMXx80DEESwMQCCo2GHLcBaxcC+HEKOHHBfGiqLSOGHD6lxY2am5VZqk6HHnhSIqwmOl1sKCAUvJ1ddyRi9dO/xieo1XcYABJPgJnBVNWBexGE1QF+X5Y0RmKo8GqvBYZp6apRn0G7j7MFTpcFullv2G++2BtdI4YqTtmWu/wD8Mj/zsEOnA6ERdNcSMlGHylL+xkHph/R5kukyHHoklcV0tqaK21FKilQ0qTcdiCQfTFmu0ThoTtmatgf/ACZH/nY81XIWWHsoVSuZers2eqnvMNvMTKeGLh0qAIUHFdCny74H3JHIML9rVuGB59DLnZbI/wAG7UABt+lyD+7GYMnJQp+raktKH1bIID04xd7bWI98+Tf2sambcLP+DgnpAB1ZsANxe3TGW8nOBt6sXWhOqmvpGqH7TfYbAfYP7f2cHv8AeT4CZfZh9nU/6jflAlXU4+Y5WxOOxjzrZ2Ox2Ox6eknmI/8AWI2t+pa/2BiOQMSWYh/1gm3/ALBr/YGI5AwVveMGnuCLtDxYnaWg6k4hWB4sGGXKWiZBlSlSmWlRy2EsL1a3dRIOmwttbe5HXa+DVjJi17bVmvfpvo/xH4Mg9suI/cjGMag6XHlKPU+X4Y2r9ONFsmcHRbYZdSB+CMYrmIPMO2NPVfxDOX7CP/Rr8W/3GR6tz1w4gIJEs+TKv3jCegk9MO4LRLMxVjpDBufLcWwmo5nSZ4iKB/1c+Lbcxv8A3sNrWOHbY/oL47a0f72Eg1qOPYk5iVr9Bj6En4YccgptcY9BoXxYLKl42CDfrj7ysO0tEn0wu1DU5awOLbZUviRvLtffbHnTb1xNyKWW9JRrI0i+oW3729MMHI9jvsceKzwcGMNPpjyUDDpTGC6i8Is0ZhprE+n01MiI/wD1bntTKb7kbhSwRuD1GKhCegktaiDLHEF6am7gxY/GoKFfoY6f4v0zp/8ADpxC1PhxXcm+zOViB7GiQSGjzm3NRAufdUfPvgv4xUd6VmCiBppa1CgU7wpSST/R09hg6oQpBEz3tVrlYHIwfylXQYTs6Uyw2AXHVpQkE23JsP340o39ALigtKCWqQjULgKqAv8AD3cUZQKU9FrEF5xpYaafbWs6D4UhYJJ/DH6kPfSh4VstqP6b0zmJb8IJWd7bfZw1pqa3BNkwe2dfrNMUGjXdnOeCfLyn5+8TvoiZ64VZOl5mrhpiafFcbacTHlcxy61aU2FvP1wK5ObK+Euex1PtNN/23ca4rP0jMn8RY0+h5szHT5VCmkNrYCCgBOoeK4TcKHUK7HfGWqExGb4fcRUwla4YnwUtKve6A69pP4WxW6pEYGs8Yh9FqtTdUV1a4YEeGBjI+std9BR/g5Zo/wC9yf3DGXskqkJfrPs6ako/VsjX9WOhtQTYXLhPVv7w741ZNat/g5pu3XNiT+7GT8qQUTHqtqRFXyqe+4BKdW2AQBYp09V+STse+Fb/AHk+AjXZZymoz/iN+UCV7KOPmPTnvY84xp2E7HY7HY9PSRrMtqZMS4yVFIZbQdQsbhAB/MHDMEKtsBYW2x5CT+OPSB0xfqcmVxgYjhj3hg6y5UfYabNp62nQuQtpV+YUhJQSfEi3i67X6fPAMyDfBRRebId5iitdyNS1XP4nDVUR1AyvM2j9ONJGTeEO+/6PJ/cjGTpDFYzBmlFKpYflS31hpiM0d1GwsB2xrT6b/wD9iuEB/wC7w/cjGOcyqLVXkFJKVBV7j4DGrqffJnKdh5OjUD/N/uMlmeH+epDYW1SKo4kulgKSjYrCikp69bgj44gcwQK1RXxCq7cqI6UhwMSLgkHobfjhiJb6CNLzot0AWRjyrW+q61qWfNRucKHBHE6NQ4PtEY/frPrCLwn/AO0j/ewV8NsiTc/ZlhUiA2HJMhYQhJIA/E4H4rB9if7+JH8cTWXJb9KnsSGFFt1CgQryIOLoBkZgrmYodh5hrxz4LVHhJm6XSaghsaVnluMkFC0+YsTbFYpikk+HFhZ6zFUs4ZhnTak9z5LrylrWDcE4gGaYVG2nBmUFjt6ROh7FqUWnLeMhWYJURtizeDuQY2b810+nylKSy85Zei2ogAnSm/c2sPUjA7Go5JB04Msoc+jzWZDJU2tKgpKk7EYsqjMDqLSUIU4MsjP/AAlpbeTKhUG6C7QH4YZW0VurWl9K1FNjq+1te42IB2GMw1Oncp9QGNecfczV2uwaCxUZEhxhVKjuoQ6o2USk3Vv1J88ZtqFGWpxRKD+GL2gE8RHs22zu82HrAJUYg9NsJcop8tsFEikqSb6SB8MMXKeRfb1wqVm8ts+UJnVJTsPwxqKBmWJkjibR586U3DgO5ZhR3nltvLWUKYRqSjlEKSsgbHp54zLTFexvpURsPPFyr4zUyqQoSKplSk1GRGjNRQ+6XkqUhtOlNwlYF7DywaogDkzL1qtYwwMjBHEtSbxa4ax6a7HpT8yBT5FIVAkwlNvCQpKSVthDiLAOqcWtSyoqSR+GMdzGHSrYG1vLFxu8TcsHrkKhKN/vyB/4mGrvEzK1yTkGhH/9SSP/ABcWsIc5JgdKG02dqMc+ZH6ymPZXNXQ4s/JUVTfCXO5I6yad/tu4k4vE7J/tTQf4eUdbRUNQZekhZF+gu5a/xwlnTirSXqVVaDQcrRcvQ5TzSnvG4t8lrVZKtSyNio9AMBAVecxx7LbcJ3ZHI548/jLYqACf8HRLH/esfvGMq5GccZdrwaRNWpVKkBXsT6WiE2Fysq95HmkbnGppznM/wdEon/8AFY/hjLWSqWzVFVzn6NLNMfdBVEdkWUALEBv3D+2rwjvit/vJ8BAdlnFeoz/iN+Ur55ICjY3HnhPCzwscI4xTOzE7HY7HYiTL7y3w24Q12fS2ZufZdBZehapMiRH5iUPpSgq02G6SVKSB5pJvgyb4AcBiN+OYv/8AL/8Ahip01xEzL2WIv1quQIkVxJjojJb5BKx4dYUkruB3Jt88JiaAolL7wF+zlv8Axsa6lAPcH1/Wc9ZTc5yL2X/8+fqssHPfBXhDl3JVVquX+MDVerUZoLjUr2LQZCtQGnV22JPyxVWXazMjQ36e3JWmDJcQ48wD4VqRfST6jUbfHElWpnMokxIcdUCjoXb9x25p/ccDNKd5biCTbzxRyNwwMfv1haq3Woixy/xx+QE279OFYOSeD1un6Pp/cjGPsxjXVpX9r+Axo36VXF3LHEfLPDWHl+o+3O0iipjTAGlI5btk+Hcb9D0xn6bCXMrkhsA6tdiCN+mHdQQznb6TE7HRqdKq2DB9rr/7SDbiqXbbDhuGbfHGhMmcAqzXsrIqkbJi5rCUKJfDziS7pHiUlOre3fSLDFbVTKTtNkKQtvQQfdPbFO7IGY6utqsYqp5EGYUAmK9t1Unt164k4VKKtOxvgho9HfeQqIywHS6pJtouq4vax6jri2MncEpM4Nuzv1CD/k07qP8ALBFQnpFr9WlQyxlSwMvreIGm5J8sGlD4XVWqAFqE5o+8saR+eNNZK4MtNFLcCma3PvlGpX44t+kcDprbKVznI8FvzeVv+GGVqzOW1PbaIcLMgUvgJUHkpLrrLB8hdRwW0z6P+jSVzFEj7rX/ABxrmDw0y9BQC9PU+R15KNvxxJoouUogALhuPvvIT/HBhUZhWdt2N7v4TMeeOCxq6KZrnO/qYLDQugHYJ+OK2qf0eZBCizOQfRxoj92N5PxMryQ2HltDSgJTeQ2Nh074bryBl2pi7DpF+mlQUPyxJqzAVdsW1DBn5wVfgZWYhOiO3IH+aXufkcA9XyLNpOtMmK5HUrbxpIuMfp3UeCrMjV7JKacP3V+E4Bcz8HJEZlSZMEPNkd0BScAanHhNmjt/PDT81plBW0SdJBxDSYzjV+uNoZ14DQ5QcXDb9ie+6BdBPw7YoDN/C+qUWXyXYil6zZC290qPxwu1ZE6rS9oV39DzKZkLWknrbDF2QvzOCmp0dTRUCOhwOyoZQThUibyMrCRy5Kge+OZfUte5JxzzRHXCbXhXgJzGuMTXko3/AMHHIPT/ABsTihODKm0/phreislVCkpBlVJcIKO2ydP9YrybOxxfUn/7t91XY5sTviieCT62kZ1KC6NWXpIPLXHRtt15wNx6I8flhq330+AnOaL+Bqf9RvxEpx5NzthLkqtfScPW0BTqQrF6uUfhkOAftCJMz9NjNtyilGjRo+N9Pr1vjMWrfnnpOpv1I0+3Kk5OOJnvT8cdhWRpDygk+HtjsLYj0JWeIlSTS6XTnEtLjU1txuOGxylgLVqVqUmxVv5479N5BFixcf8AxDv88C4BG9xj2EnBlsbzgu6QdBCWVmx6dEcjrY0hwWJ57ivyJscR8dZTYjDBoXIubeuJRLUYKITIUU9jyrfxwYEtyYJlC8CPWZStI36YOslVONBzNHlz2RNZS8lbrTijZ0AgkE9d+mAJlDAO8hVv/d/8cTa0llQfZXzoyzs6kWsfukdj6YaQkTOtQOCvnP2U4dcV8j13h9Tq5T5dKpcCJHUn2ZxSUrhgAeC3Xt267YxHxYfpfE/iHOmZfpzdPgOLJujcL33XbsT1sMZqolcmKTyUPKSi11EqskDzOLQ4XcSY1BrkdqS0p+l6wXyAOZp7qBOw27fjjT77vAAROFp7F/4c9l1TFieg/fWaB4XcGVuOtNQYSn5CvecKdz8+wxouk8N8v5Rihytykuym061xmVAaQOtyeg9dsV1nH6SuUuHGVo6MtrWGZLKXG3lJ0yZQI6pB9xP7Z/ug4yVnX6SFezNUC57QY0dK9SYzSjo/vHqonuTguUr4PJmOuk1vaTFm9lfrNo5y+k5l/JkVTFKS0EA6Utw7G/qXD16HoDuOuKK4jfSsrq3GTTg5AaeSSHnmSVOeqVrvfr2tjO9YzbyoZahU9h1EsF1E14la2Uk7ti5snSbi/XocM5KX6xIYfzVmH2RkJAQt9Rec0EXGhtNyRa33R64szkjgza03YmnpwzDPx5+kPKnx5zBVXCZVWkuk/edNvwviQoGdqmosTJCnDFVpXrKxunVpv1v12xWaa5kOl/1cGr1xxJ9995EVo/JIWr8xiRi8R6a1dMLIkBKGm+afaHpDxCLjxG6wLbje3fA19TNJtIu3CV/gPzmwOPucYdMcyaKTlqTBkrioWqO6i3tJABIABN7b3PritoX0kqK1VW5Eihvxm0tqSURJASNRKbKttf3T374BK1xmXS5FKL2R6LKBpjUxClNO8xDRSSSFBy4A3xDI4mcPKopCKvw7XTlOJ1h6k1B1pWk9wlepJGC7h4GZVWg21gPWT6gj9ZbuWPpZ1ulLdJqklY5hLTT9nWwm+wN9+l/wGL7yp9L+iSFsxauG3EOJBMiLfT/eQrp8MYwYyfkHNu+Ws6LpExe7cHMrIaST5B9u6f8ASAxA5oybmnh24lVWgOMxXD+qmsqDsd0dih1JKT+OI3uo8xBW9l6LUnbja33H+s/T1FOynxNp3tVLlMOKUL8yMenopHbFScQ+EUmnNOhyOHozgKdaRdCh5enwxjbInGSq5TntyIU1yO4k9UKI/wDrjavBn6U1Lz3HRTMypaYfcSECQR+rcPksdj64jcj8HgzAv7P1fZx31+0v1mReIvBNyHzpNNZUtpO62bXKfhih6vl5ba1DQRY9xj9XeIPCluTBXLpFlxiNamQb/MeYxlriZwqZoIcqsWKh6r21JjFIKEf5xQ6FXcJ+Z8sL2VGdB2b2yLAFY8/vrMa1rKzdGp2qcVoqLwCmoqQP1aPvOeRPZPXucB7zWlXS2LNzTT3X5T7r6lOvLUVLWs3UT3JwCVGIWydrYznHlO6os3DkxrIzPVVUQUc1CSaUHeeIPOVyeZ016L2v62wR8J885fyY/XTXqdUagifBXDbFOeZbUnV71+YhfUW3TYjzwGSGrXxHumxwvvZTujvdV2IUI4PlPLqCFKWkEIB2/hhF2Y5oKdRt5XwVx+IFRZ4dTcoIbgimPTUVBbio6PaS4kaQEuW1ad76RgMcNzhd8DpHEyc7h8PhPBUScdj5c47AIxNKwqvxUj1fLeXV0TLSJdYpxlxESoETSqMlJup1Z2TZLRJ1G4tv1xXjHDvMXFPiRVKbBeoMmtuOhRTEnR2Iry1WASwbhKt7eFF++CSj50pSqZkaTTM7HKeYaHTTTlPOwVutp5r0lTpuEquAhSAbA35nocEdGznlCBxtYzrSs1UiBFBCJjUyiuArQhDTbzjSEoIQ4/8ArlJ06Sm/VJONLKtgE8ZnPjvKdxRADg+B65/AjEqbNfCivZGo8Ko1dMGO1MAUyyiey4+UnUAstJUVBJ0myiLYFm+2Lp4jZ1oGYeFqIrtTpVWqbMthuhtQ4KmpdOgI5upmQ6UJ17KbAF1bpJvilk9RijBVPsx2iyyxCbBg5+H7/WOUHfEpTJrsR0lNlNqGlba90rHkR/yRiKR72H8dKiQlI1KUbADucEXjmeeEyXEzW0Nwk8iOka3i4q5T5qUfIdv5nBIxKi5SpbU2YgPy3wHINOcHvp7SJA+6fsN/a6nbrFUFiLR6eurz2kSYjC9DMVd9M6UkX0q82m7gq8zYd9hqbUJuYKm9MlurlzZLmtayLlaj2AH4ADpsBhsHHxiJQOceAkxPzPUK/Pcky5DsqU8RqWo3J7AD9wA6dsWlS+HtFyFAbqvEKQv29TYejZVYWUSHAd0qkrAJZSRuEgayPujfCDUKL9HqltSprDUziRLaDseM6kLbobZHhWsHZUkjcJOzexPitavkuSpgfrtUmumRIC3mJTyuYZDoNnEle5S5ZWoX6/A3wdfZ97rE8G/+Hwnn4n4eQ9fuk3mvPdUz24yoMRqZRoK0sMtQo4bjw0OK2skb72uVElRt1xCPQIFOEtFQlKcqLEpyOtts6kqToOlxJ72WN9+ihhnVKy5Wqi6qnxPYEzEIQ9Ei35bixa5SnsFKSFBPYk2wdQOCK6JFanZ7rUbJkV1PMbiyEl6oPJ/YjJ8QB81lIx4EueIUmvTqAePTxgUvMiEQmWWYbTJ9jXDeWd+aC5rSs/tDYX9BhP8ASicogF4AeyphHSkeJoWsD+A39MT2cm8ozExYeS6fW5DzSjz51RWgl4W20stiyBe53UcC4ocxKwHGwyb9HFpSfwJxJyDCoVdckY+MKM2ZwlyFUhTKlMgUJmCu9jqRZSVfC+INGa5Y1awhw+w+wIJHuN+Y9eo+ZxN8QctSaeMu/wBH5IcpEcm5CdS/Fq69TgVNBqZeS0IMha1e6lDZUTtfa1+2+PNuEhAhXIk/JzHTJrbrhYXEWxBajx22/tup0hTiiP76vUkDBnlbinmfh4/Jh0yoorVFajtuVGmzEh6EvUE3bKFEgm6gm4sSQbdMU0Vb+WH0USmOejmLjsJTzHD9lWm4TbsTc2HrigsYdJ59NXYu1hkesvh6v8NM4O0R5EiXk1El9bc6Ahn2pEMkX5rK7hRbKrAoVcjci+DJFJOQGo9HrXs/sEoqk0nNFOJWxKBtspXdPTbYoPUYzbKrNPrcaDFYZTTWafD0ICUhb8yQo3USQO6jsPspSALk72Lw54oyMgIl5QzdAVVMsy3B7bTlrBXFXb+tYV9h1N9/O2lQwVbBnmZWo0bhPYJIHgevyPn8c5m5OCPF+tZQgRoWZ23FUVxwstSFqupojy80/wDIxYfFLh5GqdOVWqTZ6M4nWpLe4AP2h6Yx/Rar+hq28v1SqvVTJNZa51Eq7CvCqxGkKP2dJslSD7p7WOL/APo9cXTR6m7k6vvNrYUrlNucwLQhR7X+6b4bBBG0z5/rdG1THU0fEgeI/UeMzNxf4bcp52fFQEgn9cLWA/a/nigMyQGGGi0y3rN/E8obn0A7D88fpbxt4bNwHnHWWguBIB0i2w804whxPyacv1N5oIPKX4mz6eXywhcmJ1XZGvF6gEyhaiwUq90CwtsMQklFvTBhWYZbWrbbAvMbtfGW6zu6XzIlZIwkvzwu6LHCDlwLX2wo00RHcWLDcZCnpRaX3TpJx2GGo+eOxTI8pODFAuxwold/h5YbjrhVPbErPGLoUbYcNncdsNkbYXa7YMsE0fs7kXwS5Uo79XnsMsqDTr6i224r3WkgXcdPohIJwMNBS1JQjdSiAB5nB07ITl7J0h9BtKql6bGI2KYyCC+sf21kJv5BQw5X5nwiNueg6mSlC4rtZXzk3Pp1LjT6VDirgQYs1N9LR6uf21m6lGxvqIwU5FjRuHWV18SKnGjrrEt5xvLdNKByw6D+slqR05bRNkDoV27JxXfCvJC+IGdadR+cI0ZxSnZko+7HjoBW64f7KQT8bYJ875ja4lZ6tFbMOhRkph02ElxKOTDbFkITq8Osi6t+qlHDdZON33TMvRS/dL0x7Xw8B8+flmRUPXVZkqsV55xanv6VrleMylqUbr0mxcQTdKtJ1C9+2EsuZQqXELNLdJy/AcU5IWVNxy7dDCALlS3DYBCRe61dAN8SX1fOzBVYlApanaiwXw1EYS0Wy4tVgFcu5CVnYG2xIv64P+Js+Lwhy3I4f5YfS9UHABmWsMG6n3Bv7Kg9mUHY299QN9gBgoTPJ6Sj3FSK6/ePTyA8zIqTnahcFULgZIW1V8zpBRKzY62FJaV0KISCPCO3NUNR7aRio6nWJVXmPS5kh2VKeUVuvvLK1rUepJO5OGrzhUf44smhcJYbOWRWsy1ZdPTLbBpkCCgPyJhUm6VJAPug9fIpUDY4rlrDhYcJXp/aY5Y+Pif35dBK+iVF9hp5lt1baHQNaUqICrdL+ffHllwpcBFrg33xJt0in0hYNYqJS8k7w6egPOjz1KJCE/C5PphrW5NIcqKTRGpjMIIQNM5xC3Cu3iN0gCxPQW2xTOBGOD0EuDjRWM85+ZysxWGHZjbNKjvJS20hNlrTZRsnrslOKznyqpl+uTpbftdMdTrS2tOpk2I0Cx27E4JeN06mPOZMVTYCab/i1CLqEvKc1Lsq6rnpe3QYAoWa6pTUFDUx1TJ95l08xpXxQq4P4YK7jd1iumrxUAFAHl+8xk0+thxLiDuk3FwCL/A9cTtcqsZyis05DamJTS+a6hs3ZKiOgB3Rp8hsST0th5TajluoUmpSJjT1IrDLYciiG1zY0lzshSSf1X3rgkGwFhgNUu5JJJJN7nvgBOBwescHtHkYxPqHFNLStCihaTcKSbEHzwRUiQ3V4Qp2iOxK5ipDlQkrsdIHTUdkoG6iBdSlEfDA1e+PlyhYIO43B9cCBxCEZl88G8+096I9kTM762suVRYUzMcFzTpnRuQkdkHZKx3Sb9QME8B2q5BzdJpVRSWJsJ4tqAVcXHRQPcEWIPcEYoJUpVVjplNMtsCOA2pKLDUfUk6nFncnyHkBi9o1UPEnhjErRXrzDldDcOfvdb8FRsw6fMtq/Vk+RRhxG3DHlOf1lArbd/K3B+Pgfn0Pyn6C8Ks1McZOGaoExaV1OK2Eaj1Jt4VfwOMv8d8mOOxpDbjVpEUkja3TqPwwv9FbiX+jeaoaXXP6PIIZdF+x/li+vpE5UQ3KTPbQC1KRcm22rDTYsTPjPnqg9na7YPdPI/OfmBmaFy1LsOmACoN6ScXhxMoP1XWZjIT4ArUn4HfFOVdjS4odMY9q4n1XR27lBEF3hucNnNzh9KSATbDJeM5hibyniJWx2PpJx2AwsMVVfJ1QXd7L0+l3Nyqn1DmJH911J/2sfBRMrTgTFzJIhr7N1Knq0/6bSlf7OA8G5wogm/XBQ3mIDu8dCfx/HMMk8OpkgA0ypUir36JiT0JWf7jmlX5YZ1LKNboKAuoUmZEbHV1xlWj/AEun54Hgq/Xf44fN1KSiMqOmQ8I67amQ4Qg+V03tgwK+UqQ/nmO6YVrnNNsJ5khZ0NIHUrOyfzIwS8TpTSM0CkRVBUOisN0tojootj9Yv+84XDjzwrqK2M2wnFtMvRoIdqK0PNJV/UtqcG5Fxukd8Qb9Yi1KS5IkU5KHnFFxao7qk3UdybG464OCNkWIJt+A/H+0tfKDasl8F6rWEEIqma5Jo8Uk2KYbQDklQP7Si2j5KGHnD3Krs+muckNOOTLNqb1AqSO2pCk7juFJ6HDLjG6ukVnK2TogUU0Oixoi2gjUTIeHtD233tToG2/hAxa/A7NGXqJmeK3KpyXGW9IUnnOoAV3Ole6T5jGnXjdt8pzuosdKGuUZLc/Lw+mJZWS+DT/CPI9Uz48xermOYtHBH9U6sELf+KU3A9TjHmakSIdSdcUtQdKiSo7kk9b+d8frPxq4jZOTwppccU9oh6KFoa5xSbG9j59jj8uuJEqOmvuSW4aVR0PA8pxRKVb30k7He3bB7gNoxxMbsa+y6x3s5z4/lz5fjAmLl+VXnGvYWCl50qAbPhQrSLqUlR2skbkdhj5U8xinxlU2kyFrZSjlOzjcLeHdKO6Grk7CxV1V1th5mSvKbhgMMiGqc2Ahhs3EeKFHS2D18agVE9SAPPA7TKcutSloK0stNILr8hXuoQOqj5ncADuSB3wgxwcCdooyMt0iVOp8qrSAxEZW+6RfSgdB5k9APU7Ymm8vQYTjSahWo6HVm3KhJMgje26hZP5nEdUq6HWfq+AgxKan7HRbx+86R7x9Og7eeGDCXHUaEoUsoPQC9r4qCB6whUn0l18WssUGns5SVPrLsVbtCjNtEMpdSQjULq0LUR18t+2ASocNpgjrkUqZErUdABcMRzxN3FwFJNinr3AxLcSqU6X8lNLZWG10CCpZt9kJWVflfFeMVSVFqBqrDrkV/mKU042opOryB8hf+GLWMM8iL6dG2AhpIUTMM/Ksx7lJSUuJ5UmHJb1NvJvuhaD1/IjqCDiarWVmKhQl5loQIpCVpblRHV3cguq6IJ+2hW+lfoQdxvIU8QuJNHeU42iNXoaNZS2NKXkffHkAfeT2vqTYBQwMUKvv5cqa0vtqXFWDGmQjsHWifGgjz2uD2IB7Y8MfKEOSSRww6yIsQo+WJWi0tqZIQmWp1iO4FJQ8hNxzLeEb9bnbr3x2ZKL9R1t6K257SwoJdjPD/LNLAU2r5pIv63waVuvGdw/gZeRImwqfT1omRm6ipCQmQu4f0BIuUnwqF7kWPniqrnOZDMeNvjAejVWRSZzhivGNzkqZUu4QoIPUFViU+tt7XGLL4LZkRkbiHGaq+pFDqTSoM8LbUlK4rw0qWEqFyEmygbfYxVlUejKkuuMuLcWohWpCdCQruRffrc9sTD5dktRalyn1pX4HZSw4oKX5FxWxPXYbDEo20yL6hahVvGX9lqW3l7MvsTC3dUZ5Tbjjvh1kK6pT1AIsd998foPNlI4gcEoVQtzH2WwFHqbjwn+GPzolVSLmWrwKzDltOSXabGcmspJ1okISG3L7d9IVe/2sb0+i3UxmLhhVaY4dRbuQD+0n+Yxp1csV858y7dr2ol/ip5mLuPFH5EpqQE2vdsn8x/HGaq+zpdUcbK+kJSh7DMOndpwEem9v44yFmNrxr2+eM64TruybN9QgJMT4jhitIF97/DEnOTY9O+IxzvjJYTs0OQIla/b88dj0XVDYWsMdgENE0W1b3t6Y9p2JthPHpBx4TxiyN8KJNhhNBw/pLUd+a03LcW3HVcLU3p1DY2tq26264MOsoYR5IUY1JzfLBAW1SS0knzdebQfyKsM8jUf9Is6UKnXSBLnx2Fa1AbKdSD1+OJnIq6CMsZpRVpNSZccYYH9CZbWNIeSftKG98TnDBnKQ4o5KFOlVl1/66i6hNYZQjTzU23Ssm98NKM7f34zPscqLMA/d6CfeJU5WYuOOZpCXE6XatJLa7BQ0JWpKdiodkja4xBMZlfp1SkOJeUpSVnxbi9viSe3mcdVHKKrPlRVPcnLgmVIU4WUNB0rLiugWSm1/PEROVSvbJPsjk1MS55fOQ2V29dJtf4YY3ckwS1goqEeAl8cXuI82JUafR1PurEKkwWla1k+MsJWr814qBVYmViazDQ6SJDyUBCvECSQL2PxwY8cF0U5xqKkSJ6qipTBILaORyfZWtBBvfV6Wta2BDKz8dzMFKbDi2wHkjUllN1G5I1G++9sMOxL4zEtNSldQZRjiMM1KRMrk55iQ04ylwobRfSQhPhSLH0A6Y9zAKXlOLH1FD1QV7U8q3VsEpbT8LhSvmPLEO4llRJLjpUTc3QOv44Kc60rlMUmUkrEVcNhpolI6pZQVd/NX54BjOTNHhSqmCsWMlwqUtVmkDUVDe/kPS/TEjGU5PcS20nlNE2S2n+PmfU4bhtApyyhSlK5wCtSQNtJ9cE/D2JElVyG3Nc5UdTqQ4sC9k33P4YmtckLK2vtUt5Qy495cl0YZKdWVoUrLMKygbW2VipHnfrRLbLiSZDSSGyj/ACg62I8+pv3xvT6deQ8g5Uyxkd/LVXNQlu0lDJZcTfSyBdC/Qm52xgphsisRkpBVd5AIT1PiG2CXAbsjoYh2bcbaQT1nUepO0Coxp6Hg28wsLDadyod0m21iLg388FPE6mxmK7FqMEf0GospfQFK6bDb8CkfI4GZbcZE6S02hTKeYoABgKIFz5qwZZxm0Z/JeUIQly1VBiMXXQYqQlKFbIAOvc2Tc7YEg9lgZoWHDqR4/wB59rVYcl5Dy9OiJRDXGcfpjhjiyikaXW7qPi2Dih17YDaa8yKxDdnJMiMH0F9ClG7iNQ1AnruL4PqLEy8rhJOXPn1BpYrAEdLMVCgXPZldbr2HTcYBVMUw+9Kmb/djp/8A94u3gYKsj2l8iY84g0JGXM5VunsJ0xY055pne/gCzp9elsJRIjbtA9pM9zntO6UxCnwgfeCir16BOLa+kBGy0mO0pEgJrP1zOTL5LKOdoCI+jWNV7X16b/tYq+C1lv6qfBk1VVQv+rHJYDfa17q1+fTFWQI+MytNve0q+DNKcKKM3mDhJDQyxHFR+v34nNskKWl2IFpCleQUg2v0uca4+iJTpeXajU6XNCUvORUOFCVarb+fzxjXhg7Gp/A6e5FmTGZX6VQksLaaSFpdLCwNN1eo3xff0f8AinB4Y5/TDrM2ZVHJbQjtkIR4SpXUnWbi4ONWogbSZ8/7XpsurtVOeTx9xkf9ItSG/ruGW0eFxZ128WxO2MkVLLtPmQUyH6/AgrWTdhxLqnE/EJQR+eNF8ceItJzXOrciKJDZeWpTSVpTaxJvq3xk2vPlRO5thC48za7HqdaQDwYwqNBoDZPMzMhZ8mKe6r8zpxFOwMpM+9Vqq+ruGoDaR+KnMR9RJ33xEunc4ynbnpO1qQ494/T9ISXyWnbRX1n72thP5WP78dgVKsdgG/0EPs/zGPU5cqyztTJh+Edf8sLO5UrTEdx9ykT2mG06luLjLCUjzJI2xy82Vpz36vUFX85S/wCeEXK9UXwQ7UJToPULfWoH8TiBtEt7fjiINx3le604fgk4cIgyTuI7v+gcJe2vrO77h/vnH0PLUd1qV8STi4xJOYRZepM16BW2hFcs5C1JJ2F0OIV39AcK5MD+Xs4UKpvFlhEKcxIUpx5HRDiVHofIYh6MQKg2hSrB4KYI9FAj95GFaUYzzjMWW3HZbQpSnH1lSVHa2klIO1xsAOp64YXwMXZchgeh/tCrMRcofFCqmA9GVqqMjlOL0KbCVOKIJLgKRsRuRtgbnx3nKnKGpMpfNN3I5C0KJ7ggAEfAAYmM5r9rqEOsMApRNjNSdvFZaRy3Ov7SL7+eIyqOSHimXypLcR3wpccUpSXFAb+KwBPTYdMHbrAoPZHwhlxPYNSfoNXSpCEy6JD5mtYClOtI5LgA63u2Pxw1yrlFcmjnMgqtPa9hlAGnuSAmSsJAWVpQeqbX39DiMcqEaoZJjx3XgmfTpagy2b3cYdF1W/srTf8Av4j6VOMGey+BrSg+JH3knZQ+YJGDAjdkxcKwTaDjH4f2ktWqNSqZWZjLs9x5PNKkIitXGk+JPiVbsR2OCyr5ko1T4UQITFD1TI0wIVUX5JWtACCEp0gBNlJI3/zeBuv0lbkMSGrumGhCFrt78dX9S78N9B9QMM8v1FuC48xKQp6nyk8uQ2n3rXuFJ8lJO4/DoTgoO1iJRl3qCTyI2ZcDrS2FW0LtY2sEkdDYfP8AHE5lmA63OYCkkArSNu+4x9cyu9DkslKkyob5/o8pv3HR5eivNJ3H542Fwd4KZeo+RqbWMyRFNvuOFaEpcOt4ahbUN0hIULJKd1b9LXwemosZm67W16avLc5lW/SQqD9Tp2W+alxS2oLaErI62SdvyxndEJVNUJj6RzLEsNqNjfso+Vu1+px+mOaMv5BzfKp9PqNPfpqzHSluUyd0AgjbVqF7X8j1I3xir6Q3C6RkrOsmA3BbiAEIaZjKW7zU9UKKz76lAg7fhg+oqPvmZnZHaFbgUY2nrKXgGfMeTT4jinnJagwlpYCiCo2Fr9OvUeuFc0LZfrb7cdfMjMJRFaWnopLaQm/zIJ+eCAQkZJiOl5d8wvJLaW02PsTZBCio/wDtSDYAe6Cb7kAReWcquZhrDMQK9ni6S9IlEXQwwndxw+iR+dh3xmbT7vjOq3j3vAQkn0tMLhdQmCWw7JXJqig4dJsopYZ67f5JxQ3wN5TyrMrWa6NTlMLDcyayyVgXSElYuSRtYC+JXiJWkVColDDSorGlCW4x/wAiwhOhhsjzCBqPqs47hnmSkZTl1eo1FVSRUEwHW6WqnqQAiSsaQpzV9kJUo7b3AxY43AeUCCy1MwHJ/OQvECspzHnfMFSbN25U95xH9krOn8rYUpwUmisR0uIX7Q+FFKHGlKTv3SU60nbqDbCDeY5Up1LMiLGqhWoJCX44Lij2AUmyt/jglhTIEie00KRIpTtOQt11ovqWhJAt7ridaTftc4ooDNkQrEogXHSXLlGnMv8ACbLsGW4qKzVs4vPqeCilSWmI6UlQIBt4l9fPDOlSUf8ATc4lqQqSxFkuOc0qCtSWmyokkAA+71thHiHXqjw8gcPKPTZi4VTpNH9sfcZ95L8tReUDfvoUgYgOHb78uXmetSHFOPohOILyjup59Yb3PnYrPyw8xAws5xULI1vgc/U8fTETrtRUYrizc6kE74BZ2YoqY6Wl0aG6tIsXVrdClepsq34DBdm+MKfTAVPtl5WpCmEklTdiLX7bg3FicVdPdurCVpxNPSoCJH16RHkSnFRWCwyVXQgquQPInEGvqcPpa9RxHr6HGY5yZ0NYwIkTvjseT1x2AZh8TscOuOxw64rJize+Lo4PcG6HxBo0qVUqrJgymJHKKGJMBCCnSCD+vfQonfsCPXFLIOL1+j9xBVlRVXuZCmnkoUEN1mNAIKepJdaXqv2At88O6cKXw8ztcbRQTT1gVnvK1HoeaPqrLUyoTH4zim5C6glhKUuJO2hbS1IUn9q9vLA/Opz0uruJjthwvgvBKCCALEq36bEK/DFkZ841O5kzQ7VqNMr9H5kZMVxDs9t5agkk21pbQNPiNhbz3wEtmnVClKZKJIkRtTiSkoBWg+8Om9uvwvg7BSfZg6Wt2KbBziEeW8o1fMmWFwUQy47BcU+1ZaN2XLBwdeyghXzOPdVyDWhl5TtYnOCVGIYg00uc0lI62srSgAdAm6ie1t8S9L4nZhy1TaLMezHPl050KbTS0S0H9SkaChxIHhBBIF/K+PjvEGUyoxkVWqexFJDb5Lbr6I67aylRFwqw0myh0I6E4dC1lYoWv3kjGP3mVckEHT0OHLASHE6gSkEXANiR3w+rEdlcl2VT4b0emFQSjmr5qkm2wWsADUQCqw6YZJHTC4GDGyc8wxGep8qBEpLSGGKfFWox4xTcEK2UhajuoH17na2I2rUpmI825HJQh1Or2Z0/rWD91XmPI9x1scQ7Yv64NKdMpc6k8qtB1NQWAI89kalNoHQOp+2D0BHiAHcWGHF9oYMVbCcqIrkioyKdOSG1jkG3NZWApDh6C6T1+PXH6LZDotMzrlrJzxfYZhNttNPIQfC2pAUkjvbex3+9j82aMrkykuBIPL8Q+PbF/cM+NlU4euiMw4OT4UrZc3SfMkee53xo0NtnL9saV9SoNR5E35xG4cUN+BFfjaBKaCUMtgglzyAA9e/TGMPph5mTTsxRoFMWwmdDiNRpE1sXe1BNikK+za9trHBrmb6TtZm0UrpcJiMWYbbz0hn3glStJ3J23IxmJ6tUur1SRIzH7XI5iwUmK4kXuTq1Eg2Fje4vuPXB7Wyu2YXY+gupcWXHOPCVY1RpVVn8iM3zXVXUbmwSO6lKOwA7k4lRmY5SbTBor6XdLiXJMhSNSJCk7hASerQPY+8dyNhZ9VKpqRIpjYai0xavdY6KUCdK1KO6vntY9MCUqE4y6pC0kKBsRjJYbPdn0FTvHtdIxqMpyfLfkukFx5anFW8ybnDFewwYMcPazNyZUM0sxQaLBkIivvKcSClax4bJO6h5kXtcX64GWIT859LEZlb7y76W20lSld9gOuFHUg8xpHU9D0i1HorlQmPMCVGhSWUlaEy3OWHVD7CVdAruLkXt1vi0+C+V3c+5tp4rEp12K8r2yoyn1lamoEYa3CVE3sQnSL+YwB02ls1OM1A9jYbcaJfcqTS1bsncpWOht22BHTfFyVNSeFnC1TISY2Ys4sN3ZJsuHSUm6EnyU8oaiPupHng1KY9oxLW2nHdp7zcD9fzgBxDze9nrO1YrrqeWJ8lTrbQ6Nt3shA9EpCR8sEcFv6i4fQ2j4ZFWkKmrHcMt3bb/ABUXD+GArLFBezTmCHTGVBtUhwJW6r3WkDdaz6JSCflgszZXGZ1YddjM6KewlMeIyvsygaUA+thc+pOJyeWMXdQNtS9B+xBqssSJsRxbVi234lC9sRjHDTNFap7M6FSlyYryQptxDrfiBJ7FV+x64Y1qpuFxxtLi0tkWUkKNlfEd8DEp6+E7GHjNGmtgBtMUzJQKhlmorg1SMqFKSAotLIJsRcHYnEGrocLurJJN8IK6HGe3pNhcgcxEi5x2PuOwCFnnHDrj6EEny+OF0w3CkKCFEE6QbdT5DEgSCYkDbCza9v54IIvDXM0qtU2k/Us1ioVEExGJLJZLwF7lOuwsNJ39MNKrSZeVKnKps1hLU5lQS6NSHAk2vsUkg9RuDgwUjkwQdWOAcmIR2luJuhJV56dyPU4dRn1x3kOtmykm48jhB2e6FrQ3JcW0bgH3bj4DHxpy56jB1MEwMIm3EGIYIURAkr5zG1y270KSfy9Rb449LZLUduBJQtiQBrbU5sEk+v3VfhsDfriOhvI0KZeuWHOoHVJ7KHr/AAxNZgzJUKzBpsKdyXRAbKGZCUeNxB6XV3AAsP54cUgjMVbOeIjCeenrh0ubN9lgtOFI55Vyo+o+NZSncn8SemPM6mCKousc1yA44tMd95AQp0JNr6bm3w7dMfIxTMCUuK0vAWSs9D5BX88F+XYMtVLkMqhgvSkIjpmzBduHHJJUpII2vY+IdEhVtzhhEzAO+2BzTd98PmgpxdySTa2Jaq0FkLkSqUXHaSmV7LHce2dfNr3CR8jbtqSNzhCFEcEoNhJDoXp0qG4N7dPjgyr5wLOCMiTVBpZ9pgtuJILy9agR0QNyfyVhUSS6+t376yr8TfBlKzM7merVWtVdRlOMxEQ0ONBLRJIDYNgm3uhR6YHURoSydLrze9vE2D+44fC4HEzd5J9oQ+hSqa9RK63TpEl8mhAOiQ0EaVIeaPhso3HXyxVspBuQL3xZPDilQ5s2rw3KmxAafpT6DKmJUlpuxQbmwJ7eWHTuTMi0peqo50XUwD/U0WnrJV6Bx0pA+Nji5TIiq2rUxXk/IynlQVPKAtck4ubLfA6lM5M/SHO8qRRUR0qkM05vT7dUmEpvZptW6AD1WoW0k2Bthq9xJpGU0EZMy0zT5Y2FVqqhMlp9UAgNtn1CSfXFczp1dzTWHpr0t+dPWStciQ6VKUbE7qPmAbD5YDgL4QxN144OwfX+kQ4g54l59qEKBDiN0yjRDyKbRop/UsAm3f33FH3lndR9LAQVLy/Kcmx4kRp81xT2hDKApDjSwdikj5gg2IIwd0vI7k+tsQMsxxX1VOOlSErQPAhYs426n7CkLFwoHsD0ONH5W4eUPgNl93MOap4k115Ol6UqzjuoJ/qWAfeX0BPRPVR6AgWk2Hc3SWu1tekQV1jLHoPH5yr6Lwph5GYkZize8JVLhqD8xsKs5VJx8SIif2R7ziuw+IxTmec01HPmZqhWqivnS5Sy4sJFkoSNglI7JSAAB2AGCripxJqHESrB5xAh02OCiHTmieXHQTc/2lE7qUd1H5DA9lBTMCsNz5KnA3HSVpbR/lVDognsk9/S474iwqTtXpJoV1HfXct+Hp+/ykvRov6HZYdfdGmrVlrSlPdiITcn0LhH+iP2sD1frq36ZHjlpoJjatC0NALVqN/Eobqt2v07Yd5kzA9V5702QpPOdN1lIsm/oOwAsABsABgHqFVcU4ShxSB0uk2wnYwHEbqrLHc3WRc1/UpRvucRbiStXQnbsMSz1QP6pS1c83utpxItbtv133wUZcoGYqLl+Tm+jlpiEllbLzqZTK3ENuEskFpR1b3IG17b+uESN54mtuFa5MrVwWJwis2GCGVlCrtyYbJp0pL0xlMiM2WVanmlX0rQLeJJsdx5YhZcF6I6pp9tTLidihYsR8QcKspEdV1bgGNLY7HrQR1FsdhfMPg+UM8ocS1ZMkpkQ8vUKS+IoildQhe0gnUVc2yyQFkHTcACyRth9nvjhmziLS6fTKtLjCnQFpcjxoUNqOltaU6QrwJBJt3JxPweBjCpzVMVUJNRrchJUxTqdH1rIG5UQNRsAD2GPuXOGmWU1xuNV6q61HUst8xyzIBA6EHcdDuSPxxpLVdjbnAmQ1ukL97jLD05+Uruu5orua5iJdZqk6rPoBCXpb6nFpBNyAVHbffEUhwtOXCE+VlC4xqpMTg7lFCSVR6q8nf9S2t8j5qun88UPnePl+rVqXJy829BjuOksxn9JRbyvc2PkD+OJt05QZ3AmTptYtx2qhUfDEHKvWna1VJk99qM29KUVqRGYS02k7e6hNgkbdBhSjU1dTk6EqS02kXW6u+lI6b28zYAdycRjiVocUlaShQNiki1jiVoVXNLfUVMplR3BpdjrUUhYvcbjcEEbEdMAQ88x5hhfZkhOpLlMcbu4l9py+h1AIvpNlAg7gg9RheEUvp5L39V1Cu6D5j+WFn5juYVIUPZ4ceOFctkumyApVzudzcn8sIBvlOFOpK7G2pBuD8Dh5QAeOkRY+fWEWVcqOVrMlNpZfYjpmvoYRKeXpZTqUBqUrsBe5xoDNNUp3Dee5w5zPIZzhS6eCwis0p0c2KFWISyo7LQnu2va97FOKlpcWFUaXHfaSKepRDCW31gNSVJSNRSSboVv1Phueo6YbzaDJjPLBQtC0bqju7OD1H3h6jGlX7I4mJevfONxwB4evnmG87hHMipRmDJlQbzJTYyw8lyIkl2Meo5rJ8SCNt7FO3XEBTHGI7sYVGnKKYbb7ilp96Q+q5QVK62B09+iT54haDX6hlyoImU6XIgy2z4X2HChYPxG/ywdzuK8zNDbSa9AhznkXvNjtJjyHP7akCyvmm/rhlApMA3fJwfaH3H9PwjWj0iDMoUeE3MSh91D02WtQ9wthQbbHS5I3/vDywrDyVKfaQttxpV43tRGrdKdWmx9en44WgOUGfJaBU7CSpQBLiAoAdzdP8ALFjU7hPTZqWnIecKCtCwCUKmKaWAeoIUkb4cVAYlbqBX72Rn0gf+ismlISGwhRl0pxa1KVtZQubD0A+eIpOTChp0vymmymGJbYB9/wAVij0IFz8sXZWeCy5JhrOaMvtNIioaSpdQA8Iv2t64j08JMtwk6qlnmloA6ogMuyVfLYD88XNcSXXJjhvoZUEqi0llEppKXJqnYza2HE7Fp06SpJ/1x8gcWHw84GSOKi3KnImNUik6g05GiI1OurCU67JHuglIVvsCTbE5zuHWWv8As1OqWZ5Cei5zgisE/wBhF1EfFQxAZp4p1isU9dMjcmi0i+0Clthhs/2rbr/vE4juwOTJa+60bavZ9T+QlkVXOuRuBFP+qstRmqlVEiy+Q5cBX+eeH+yg37EjpirOL2X6pXcm0XPlQzDDqDdTdXGZprawHYSU76eWNkp+Hoe+AFUKROeIaaKz+Q9TglpOS22I7MysyRFhLVZtTgvzD+wj7Xx2SO5wJ8ng9JauhdOQ4bLeJPJPp6QHoOSpFbdK1hLUdA1qW4dKEp+8o9h+/oMLZjl0ohMKO1y22hZM4g63FftJ7J6WA3HXzGCTNtbQtAp0BtcSG2ohce4UpSwbBSlj3zb4AdAO5rStE69N9PqTsMIWeyOJsVFrDlo3zJlqVEbeb9oZcmNAl2I2SVJskKICraVEJIJAO3rY4r192+DCr5z57Dv9CQioOFQMwOq2ChZWlHQEjv2ubAYB312BxlXEZ4m7QhA9qJuK1G2FY8N51AKEk+ox7gwzKPMdVyYyVeJzTck+SR3PpjSPBnN/CqlZXTTMw05S56lqLkl+OHAoX2BIJKbDyH44HTULDycT2q1B0yblUt6CUPl7OWZMlZhp1bpdRkw6rTtoskK1KZFiLJ1XAFiRbpvibrfHjMuY63UKpmFik5hlzg2H11KnNrKuWnSmxABTse3Xri/s4ZM4P1ahPzqVUmm3wQA1EfKV3JsP1a7m3yxXDXCXJU6Ept2s1BmWonS/ykllI7C2kk+puMHbT2KMK31mfXq9Pd/zHrIPTpz5yh8wVZqs1NyUzT4tKQsC8aIkhsHuQCTa+OxbLv0bX5K+bBzFAlRVbodItcfJRx2Ejp7s9JsrrdMAAG/GQuRvpH5xyLnhOaoclh2ppjri2dYTo5agdrC3Qm4+GA+PWXq5X3ZtSkKddlPKeecUdypSrqP4k4GbnHtDhSdsLd85wGORDjTVKSyKASMZ9BNa1HMnBjh7IQmlRJmcUrYYdL0llpsod0/rUXWFWF+lknFBcS82w825um1Wn09FKjSFJ0xEK1JQAkDrYdbX6DAb7UtexUcfEqJOGLLy4wBgRTT6FdOdxYsfUyYloMumsLsFPB5TYUTY6dIIBPph3likP5hqEenQoDUqY9cISp3l6iASdyoAbA4YybmjN+khX+wMeqC1JlT47UVkvyVrCW2ko1lajsAE2Nzv0xXjcMxtiQhxLGb4VZkiNym3KRGYUEo1ET2SU3Vt/lDfoemIOqUSTQ6i9DlpQmQyqy0ocS4AfRSSQfkcO5+QswZaYS9V6LOprZVoCpcVbQJte11Ab23w1QyV7dPhjTRRjpMjeTzuBHp/eLwtchTLDTRLhOgWuSok7C38sGcPNDlLYi0+Sy1UI6EfrGH9y2rUfcUN0bW2Bt5jDLL1PgHMtPW1MSy37SyUpcbVsdSbgn498ISKDM+tC24yY4dkltLr3gQCVbXUdgPXyw6oIGRFnKucGFyomXswLPsU8R3b7MVL9WT/AGXR4T/ethKTkiZBN1IcbQfdUtN0H4LTcHAm9EXBlvR1LbWppakFbSwpBINrpI6jbY98TmX8xVDL76HYcl1oBQUptDhCF+igNiMMqfOKsrKPZMkGKLNYUP1WsDuggjBDRS+w6hTrSwARcKBwzj8Q57qryY0CYo7kuRQlX+kjScTsTN7Wlpb1CaTrGpJQ+6gEX6i5PlhpCIhZvxyJcPGHMeWKzGy6MsUswFtwEJleEi6/Le97b7974A4kk/U8qIaYp995xtTcre7QF9SfUKuPwxNZrzvDCqOU0FCAqmsKsJSwNwfT0+eIP9PlJRZmkQmx/nS47+9Vvyw0CMTIqrZKwoH3mIforPeSlzl6UrUUgk3JO1xYfEYdLyM1T2w9VpLUFs73lK0Ej0QLqP4YayM/1t9nktyjEZvfRESGh/qgH88DMxbkhSluKUtZNypRuT88QYyq2H3jiTU/NtLooLVHhiU6npLlosgeqWunzUT8MBNUrU6sTVSZb633VbFSzfby9B6DCz8fUemEkwiVAWvhVgSY6iqnMdIDNWTFZU2zC5LZSt9CSS5uTqVvue21ugwCZnZDa1BJKhc7nFixqK++j9W0tVvJJxC1zJk+QvSmK6VHtyzha5Dt6Q9Nqq/JlJ1NJDh2tiMab5rzYVYoK0g726nBpmjLEqmPlL7SmvMqHTAhIjGHVUsFSFlDoBUhQUk7joRtjAtUg8zpqHDLkGLV6UtM51KNKUpUUIQnZKE7bAdsQaZjjZFlHEjmH/1g+OnjP8MQrmFLDhuI7WoKjMeqqr6k6dZt8cSWXM81nKklUimzFR3CQTdKVgkdNiDgdBsQe2CuZmDL7uQolKaoam683KW85VfaSQ42UgBHLtYWIPfA1c9c4kui4C7cgyRj8bc1RWg2ie3oBJAMdG3p0x2AIAHtjsR3z+Znvs1P/gPpPGOHXCzzKG0khwLN7WSNvxwiOuAdIzFEi+FCgoNlAg+RGCnh1khzPOaqfRWZLEdyY7yg++ohtGxJUogE2ABOwxY/FTgjT8n5ciVmBnKmZtMiQqM+aal08lYQFC6lgarjy8sNJSzLuHSIW6yqu0VMeTKkhOty4JhOKCHC5zG1KOxNgLHyO2x6YUiyZlGmIWypcd5lYWhxvwrQoG4II3BBxHLiupc2QbeZ2GCKkZgmQYEuIZrTLcppLLurSvWgKCghQsSRcD1xZeTzCv045zJuXn6v5qShFWq86pJSq4EuQtwA9L7k74lcuU9FSqUeO4tKEOrCCpSwgC/cqOw+JwJUqK3zrc7Vc3GhGx+BwbUmCi6B4ifwxr0At1mNcFrG1eJ6rVJVSZLrClIWpBtraUFJPwI2Iw0h1KRC1obUChZBUlaAoEjpsR6nFj5vysWKeif+oUjS23o5v6y/LSb6etvXzxX60aVizCB8QcPspUxKqwWLHLdbkLbLelkJV1swgH8bYXjeIXP4d8N45VewQ0D/AGRiYhpeUbJQkn9lAP8ADBEBPWQ5AisNvUpIttizqlT0/VmVVHoaam3/AO87gJgRppUkhhw7gCzX/DFjzJD86nUNthqQVxIQZcvHUAF8xarDbyUMaFaTJ1D8jEIeKdDhw3cvJiu8w/U0QrAFrHQcBLcRaW1oGyF21Dzsb4LYcepV6VGTOW82lDSWQ44wohCEiwFgL7YkKplWVSJrsZQLobNg4logK2BvuPXDqoJlrZ3YCE8wOg0IylKTqQ2Akq8Zte3YeuPc7KrjVPRJ2KFrUi3fYD+eCQQnmbkt2uLboGJh6Op3LsdKkpP69zt6JxJrE8byCJUcmm2VYC487YdwMuPvhLmjltHfmL6ADrg6j5fL7inFMpKEeI3R13w6ep3tjxtFSw0VFXLaGlIPwwPuoQ6jwEQyVX2coTEvthx9sG6kLYQtJ+AVcD44lI3GCDQcxxJ81qWuOlYcLS0p0qTfpubEYcs5XjmkVB0trStloLFj+0B/HFG8SGkMsnU8tGkHT4L2F/jhTUZReIOmurVOQfhJf6TXHbL2eq2t6kQ105ggAJERlSunW4tjND0WFCcMlSpQ0npIbSg6utkgE3P5DqfLDusK5Ev2hU5AcSdSEG6VE/htgflvypjSW1oZcSlWpK29JUBa2m43t6ee+OUvsLNkzu9BpE01QrTpGdQeVPkvPJRpClagkG9hiPWg2N8WLk+jOTqVXzyAkNU26iE/51vc+uBTMFHVSX1sqcadNkq1MrC07i/Ud99x2OEXU43GaVdylig8IOk9scbi3bHK9449IstaQtRCelwL2wnHp51HHYcqgoCiBJb2++Ck/hbHYtgyMiIN2WsJUbAkC+PctgR5TraF8xCFlKVgEarHrbtj0xEdXZeghN/eOw/HDpiMZUteglSlEmyE6sSFzIJxJ/hfm5nJmdKVVZbbz0SM6VPNx7cwpKFJOm+1/FffBXmnPtFdylGoWW49XDYmGY9KqjjZWs8sICUpbFkjvuTgNg0JLklKLF9Z20our5X/AJXxamWOE9VqsASUNNwYo6yVt2SPS/2j6JBONCpHK7RMfVPQrix+spv6qmzFFSY7qrn3ik2/E4l6bw9qkx1KCqKwVdEuSE6j/dTdX5Yt6XwxSwgKbZdqBHWRNSUNX9EA3PzPyws5w5cpUYKnPKVJO6adFRy7A9LhO6fha/wwddL5wR7QUjCmOeGH0cZVVYVKqNbjQITW63HGSEj4KWUi+LEgcO+HtGk8l+sVWqOoPSGloIP94a8fOGWVZ01idMqVKYcitAByZOUrlx7dQSDuv9nxEdwMFEuTRYo5seMuVvZLrw0hR/ZTvt6nHTaXS+wDjHxnJ6rVWWWsNxPwxJesUPKLktpqPlCZUwGGyVS5zgChywfdTpthgabSoSGlMZHoEIueJHtDJfUU/BRV19bYlZWY/b1Ge+08zFDKG0RwrTzlBABSLfZ23PkbdcDpqXOdXPeaJdUohtJGwP4dEi35Y1hp6hyeZlobMYOfvP6wjp9TMWUhpmlUJlQUE8uPR2QQfiUXwVUeozanWG47by48bV41xmG2/CN1EAegOK9pB5bbknSoKvy0KKdyT1PTsP34uXhZlWRVg6phpxxxSAnwNe6D17eW3zw0lVKjOIlqWFaljG1RjVaKzTFtT6jrlBTmkvEaU6ylI2PexOFoEPMSm1OuOT1oUUlAU+5ZQ1fH92LUrGTmHqk0lL2gMNIbShxafCALXNgbbn88fY2SUaRHbqLd020o5pURv5adsFQ6faDMM6sYgdHdnKkoStmQguJslPtCzpN/VW+CfMcGWA+pL0tt4LTp0OmxHLBA6+YOJ5WRUxVRy7JRqSkbkkd79dOJ2o5a+sW0OMuhdwgnQUqFwLYHZZQWXHSItqBuBEqh2FVURmn3FyTckELsrT8cPkQFPQGEuobI1leoxkKJBA/ZPcHBTXqTKi60JKh4Uq5ZRYqNrHa2/Y4iYDy3GVMup8SPEm6LbdxgwRHTcBCd6WGZGxqNoafQ/SadJGnr7IlOrceQGGD+XqUFXeyyygfeZU4m34KwdQGVvskJBS4npYdU4m2YqHUjWgEjrdPXC7hVPSCOoZTKsXlugPUWpAQ5McKaSDy3tR94feGM88VuFtGnQ0qarUiKpIVoE2NdI36ApIGNvyMu0+bDfbWjlh1IBWBfe+Kj4pcKarFpSnKYEzGgDpbWNSTv0AOx/I4zLtrAiaWg13d2j2scz80M6cH5TMtxcarQpg6lQStIHxUAU/niuJWWKhDe0KQ2+bXvHeQ6P9U/ljUudKDSJ9dXTqlElZbqvMCESG21La1HoFA/rEfIqHpinczMTcuVZ2n1lmPVg2rwS27KLqeykOgeIfH4bY5a6hQc9J9e0esZ1A6n9/KCdFrlVoMaoRY7z8REuPyH0bp5iNSTpN+ouAfliFqcaQ5HW4pBIJ6kYtjKAgVSbIQh9QCm/wDs0yyAPENgdx+A+WDjiZ+jUXh/Fpy8kKpVYKlKFU9oWW30dgNtJse4wsaMr1ljq+6tChOT8JktaCk7i2Pa2koYbWFEqUTcW6WxNVWGltwtqDrHSwWm4t6HywwfhLSwgJspIvdQ6b4yimDOhD5AjAqJNyTjseltFCrKFjjsDhIYt5cjSHS7PzFTQBvy1PuBR+H6s2x7mwokd1plmbEkR1jUUwHF2HooqQCo/lhCdQpknQWKZISsHxBLKEbfInfzvgoylw/qtRfffnQjSYrKNRcdFlKPUBCbkqUQLAmw8yMOKpJxiZ9jbBuLS6vox8HKTnzOVKhP62Ii1hTxLgK1IG5F9PfpjW1YyrBRKDEXLDIYZ8DbchDi9AHRISLAD4YxFlTjFPoDjLFKQumRWFXQLpLqiPtLWOp9BsOwxdND+lNnaoRGYkeoSHFF0DnNjU4SqwSj136JAuTjd09laLjHM+e9p6XWXXd4p48szRTvDSi1rLzMirUeDDlOKcbS5pW2iMhCdV9JVuTvYd8ZU4lZpp1CnBdKZgQkKfLaXljU8gbXcKr++QTvbbtgg4hfSDrNLYVT3phqFf06HrlLiIPnfsp7rf7KOm6txmWqv1eozHFOtrlNPL1GziAFG/vXKtjv19cGtuXook9mdn3Alrm48BNh5oS1X8jwItG0qp7KEONxmFhIdAG4vbrff1xTyXS4+8qUsMpZ/rCXAA2m9gkDT8gP+OIThrmDMGUoKvZ1lcRkKdcalvBYKdtKEJTfcHulV99xti26fxjyRmuMmj5norcSSqy1lawhxK/VZ0kKH3d7X+ONoauq5Vz7JA+U8dPbpCVVd658Ov3QI+vWqlMS2HW22gNLaOeNLSR5+D4knD6NpqzqERVF1KPChttWo28zZHc74OmuEOV680tWXM2OwVPbcmchKxYdgo2NvXfDqBwQ4iZccUujVtqXGWBr+rpQaU4BuAQq19/XBFYj1gG1NI4ztPrkflG9Iy1WJLzbcWkuyIjISFuqSbj7RVZQT5Hr2GNB8K8yy8jR3mSlt+I+0ZCy+UNk2+Cie9t/PGdHcrcUKW46JNOrxK7lXJ0rSoHr7pxNok5kjUeay5TKz40tsBxbCRsg6lbept+GGgyuCrTK1VQvXbuBHoZpKJnvKlSlKfLrtPebAJ0qDidiLb7bXt1xKMVDJ859TyKg3zlHUpSUrQST6JNsZEiZlnRQtt76wacW4lvStlI36/ywc0l2opBC3nmiOoWWj+5WGBWrchiJl2dnhOjTUbs6hPtxy9UuYlKPBqU4drnffvh0nM1Cp0VAakJUgm+lAA1W8z1xn41dxEVu0l66UEIR+rurc2v4tsR83N1RiMIbKJpN9QKEJOoKG1rXBFwcV+y1ke05mf8AYS3jLwzFnFmtPshshSWibJbBJJ62v1/LEHPqbEF9BdSnnKXzQb6QkHtb/npitaXmKvTW3WmolUVdFxpYFgR8vjiQhUHNlWdbJpVRKAduYhKdsHVaqsAHgS/2YJwxH3ywI1ZQ08hbS0hJstJ1Dp+GCWNOEhSFt2IX909D3HTAnRMjZsWwG5CY0NjoFLCNY39MHdGy5HpLRTNqaHVEXKEC9jhW66rGQeYhaEHAOZz6nFtWbF/TVt8MTcBkRKEsVDSlopUpxLnQJPY4iKhmyh5ebJ1pU4kXGs3P4dfyxSXFHjsuWBEiP+ztrP8AWqISEjuQFbX9ST6DGXZYWGMcSKdNbqWCqMDzmfvpLuUtdafebXHckxlNAOqV4l6tWptXmUgJPpc4owZNiVF9+O04w7GWyl/kK3UypXcX/wDoR1wc8WZNJaC3GqhMnzioOoQGAlk6vtaibqJ87WNsU6K9WadMRUWJEpp9K76khPh9Phb5YybWXdzzPregqdaAqnp5y9oH0W4H1M3IbrFMmqeZCtMBKnC3v0V3Sr0tiIzzw4zjw74eS5USpxZOX3VhpcacltagrpdLTidVt7aki/rgKfrM/NdOel0xydGqDadT0NKQQ4B1W0e3qjqOo22FfVTNdbaWgSnJbgBuPaE3SR5EdxgFj1heFxDU0alnG+wHB6EQQkVNdLkKhz4UeSwhZ1xnCU2/sqHun1GONCi1JZfy7KW44BqVT31gSEjvpIGlwfDf0wpVKxIfLiH4LZbdc5l0IGobW8KiTt3+OIZ5p5qz0dbykJ6GyQpJ9R/HGG4545nYJnHkZ6TPitXTIgNOOg7kuqbP+iMdjw5V5D6tchT7jvdV07/iDjsByP2Ibb6fWSVPkUSkTEILr8le/MmsJCi2bbBpCyATf7SvkMKsKyy5LcL02taVL3cSy0paha5Juvz/AOe2BhyO623rLelsm3MUkgH4HHpsiOsK8BX909sSGwekg1gjgw+p0WKhDjsKbLYoqUp9rdl6EqUu5IQhKVHUdhYfM2GPtUza/UnW0RUCFEZVqabQ74gr76lC11nz7dBYYGqnX3q480OXGiRWE6WYzIPLaHc77lRO5J3Jx9YcKQLFm3r3w0GzwIk1WOW6wgfrSnqSILUNhC1LKnZIcJde8km5sAOth1PW+GKIy0r0IS0V/bIdH4dcPJWY5xo7FNclNLjMkqaYO6Wr9SNupuceKJHLyJMv2iLGRESFqVZQUQTbwkd9/MYY6kCCA2iTdEaZp0ZFQeZa5yifZUpcFisdXCO4T28z8Dj05EXIKnDyH9XiUouWUT1JJviPiSV1OQhSkxdKEhCEdkoHQDE0+1y4/LSmKlSt1H07DD1YBETfIaOss5gjUeotrloqcWOi/wD6vkae232k99zviwMu8Wqol+9LzUulpbSSDUnCpLqriyRdJIIFybkjpvisIMhyJLbKTHAvpUE7Ep7i/qMe3KmtyQdTUFTQUdKS0LdfPrgykqItZUlnUZ+s1JlnjbnUww+nN+XpHLSVONLllCxY2F7m25t+OJGk/S0z/wA15pEWHVAxu4ph3ULXte+g7X7+uKuyHlmmScpMmdBhNuVAvznpCStPKhxxa4CTuVOEgeqRjwiVk6KrVEg1JtVvfRO5X5WV+/GjWrMM5nOPpdMzMDWD8hLw/wDS2zHCjx1zstMOOugqspbdgL2B3TiTl/S2ejrZS7k2G44tpDi9mb3ULj8iMUzXMx0tuY0wzLrDKY8dtkBNRBFwkE9UeeJavZsoLlXUtmpVVxKWmU8xmQ3Y6W0g2unzBwwEJ8Yk2h05we6/GWxN+lcYcOC+MlxFh1sqOzPhsojT+X54fZa+llVKs28hihUunBm2kPSG2hY36eH/AJvioH82Up+NB11GtkIC1o/pbQsokgn3OpG2F6fmeipKtUuvuWTcAz2xuDfsjF+6J8YudDp9v8Ln5y23vpbZiaqbUZyFDRH5oStyM6F3TfcpOixwrnzjrnjLwYWmdDcjLcW0XW0ndQAULXI2UhaSPnioalOokyaV6ZtQbQf1S5kwldtjbYbb4Ky7GznEqVFapwUpMITIpUpawHGQSNR7XbK03/ZGLGnAyYE6XToVYVjHjHcbjVnOrvDVOLo2NmkJ6Hp54naVnCtrlJ9sW65uLtOOK/cMVBRKwYKmltMwULaV/V6TpWO2oX3xZOXs3P1OmvQz7MiQDzWS0nSV2HiRt123Hw9cFStfGTfQqD2UGIb1vNr60qZFKZab0kKW6oJQvyIKtx8sZ94kw1yNanJDUgE7pZWbJ9Ln9+LRrLzcmCxKZS0WXU2Ook6HB7yL/CxHocVhmeI9zdorakrG6Sg7g9/44FdWCOJbRKK2yOIA0Vym1WO9QqspiI2kKXCnLcuYznkruUK6EdjYjvetqrSJDUtTSIyHHblOjm3Kj5dd8WRmjJNRorEWoSIbCIU1KlRnzYh0A2NrHa3kcBFSmvJbcQlUdtwp0FSNlFPlfGJYuB7U67TsCcocgywvo9pqiHqjS2KpFgwJNlKhPu85Lz43ShCU3PMNjbdOqxG5FsSvF7MlM4mUh6lTlCly4hQl992ChsqIUSFpBWAARtcbCxHcgUCJFTypUESW20shxsKU26lQS82dxfzBtcEdxcG4wQ1rj5Uq0iKatSKJV0tWSZUhlftKx31rSpN1W6qtva5ub4UNqhdjQx0jNeLk5/L9Z7/6BITVSFKk132Se+0HosWoxFMCUki4W05rKVD1ST8Dviqc65IqmQ605CqMRcR9HiGtWy0nopJvZST5i4OLDzhxHkv+zVR6hUOt002ZizH0yCWgNw0Rzjy1Drp6dxcYF888YqtnbL0SjzIlLbhRXlPtqZYPNSpQsUlalKUEn7oIBO9r4zbTVjjgzZ041QYFuQev9P6wXhu5fcYSZsGUmR0UYzyQhXrY9PhjsQupCiTqbR6EE47CO8j9j9JsbfjLte+kxmClwpzcqlUep1OShTLUmbTm1ogoIsUstj9Wk2PUDbzOKagRXarLLbTCSogrUoqIShPdSj0AHngvr5q/EjN8hMBFTTAU4tyOmrSecqM0Bcqcd0gGwG5t8sRtXfcYjKpFHYkGCFAvSVtkOS1j7RH2UD7KPmd+hnZrDljkCKU111e4ACesYyTAiSy1DHtrCQBzlhTetXcgX6X6Xw/gsKebU41Ti8E7gI1qt6n02P4YbU+jz1J5hjSCm9rBs+I+WJRqHW0A6I8xvUACEIUARgqg+Uixh0BjKMn6wltR2IIfkPLCUIS4q6lH54O5cXJUfLUqIKtIFUibpjMRFuMzXrC6i9rGlI3SNj0J+1iIFIrWXaeFphS01CYjwkMm7LJ69veV+SfjiIZotYW6hCYUoqUbAco7/lhhQV4xFWw/O7AHrDrhWzl9U6TUMxRyKPAZLqmWXVJXIdOzbKT2udyewBwb07ihk+nSlvt5DhuLWhSCmROdcTZXXY9/XqMB2RMkzs3zZMEyXafR6ZHXJlTeQpYK7WSAALkqVZIHkCcOovDGqTnAxEmokSVGyG1xnmwo+WpSAB8SQMaVRZVwBMm5anc72P3mFw4wZTSlav8Ao4ozlha65DvfUP8AeP4DyGK1rNep9Wqz78akR6dGccJbjNPOFthJ+ym5vYYLJfArPrcMKTTUuAAqUG5LaiSBewAO5t28zgArFFruX6lIgzoMmNLjL0OtKb3QryNu++Jsd/5h9JOnSjJ7tsn45/OaQFYyurLNbZp1dozQdaiUmAJMh1H9FaGt5R8BsVuWNvU4D2KfTUPIBrOWXLkC31i8L/6mKidRUUussKakpbbCQpQaJtfc9vX8sOqm2uFXH26dImT6c1ctyX4hYUsBN76De2+3XB/tBHhArowucN15lwyXqfLmuvfWeW7rWTcVV0flo2xJOKb5SXvrbLKEOXCLVZRtbbpouPniu8iqyC5RSvNkrNLFX5hsilxmVMcvaxuux1db4E8yz47dalpoSp7lJDh9nXObCXlJ/bCdr/DBftJUZghpt7lBnj04+U0pSqtFZZpJeruX2mEhYdDc8KUfEdwSnfrifhVihlAK80UwOFA9yUDc6N/s9NQ/PGSPrioCFEFnft/Y/a+GHUKs1DmoCQ+VX+5/wwZdaRxiLv2bnndNVOZjox5ls5RE2QopAcUqyvsjZPfv5YYO1kz4BWM1QVMhJCwJUkXTe24Cem4HzxTETJ2aq1JhmBQ6w3Ed0IW+uKpxNybKWCEjbvbBhlfJGc4FTlUqbQamuIX1RVPCEvSpCwUFYOnoCEKwb7ST4RRtLXWM7+flJ+J9UNuJV9d0hQOxs8/c/wCpiSg1SHTpLbzFbpLTzSgpJ5r2xB/sYqeRkPO0R9xCsvVe6FlKiIi7bH4Y9/opnJzSRQKtfpb2Vf8ALEfaT0xLnTI388vWo5lgspeMHMVEaiTCh/kuuO3ZdBudJCNrG/yOIyp8UKktaVfphQ/CpK0K1u7KSoqFrN+ZPyJHTbFSHKmcS0WnKFVADuCYquv4YWynwxzHmWvxKbLiyqSxKc5ftkuMvlNHzNhe3bA3vY8CCGkpQbnYcfCFEyvN1SA5TJeZ8uORXHzIDet8aHD1KTy/CD3AsNh5Yr6tQMvKWq+YKClQ8npW3/8AXh5xH4NZwyVX51J+rZk5UVZRz4rClNr9Um24OK2n5Czm/fTQKqpff+iq3/LGdda3Qia2lqrIDI/B+EKpEWjS4rriM2UYtoZ5LqedMWQ0T0A0e7fsOnzwNLy1lEKUTm6hhJ6p0Tf/AC8RDXDrPrEhK2cuVYLH/wCVO47i3kRthzI4L56lAPxsrVblq6t+zm7Z8vh5HGY7s38n4zYVUr/7uPmJM5Wp2UaFNqDsnMUev0pMZa36NTWH+bMFvCgc1KUixN9YuUgEgHFNyJTIeUpmOEtkmyVLJNvI+eLPjcJKtBRFkSvrqmSwq6gikrWWlC+4UFC9iB5dfTEPUcj5gq8eRKTSZcWeyCt5tTHLTIT99A7K7lPzHlhSxXIA24jtL1hid+cwCLkdW5asfIEn+OOxI/o3XV7iny7f+7OOwphvL6TR3L5z/9k=" style="position:absolute;inset:0;width:100%;height:100%;object-fit:cover;z-index:0;" alt="lrl"><span class="mode-lbl" style="position:relative;z-index:2;text-shadow:0 1px 3px rgba(0,0,0,1),0 0 6px rgba(0,0,0,.9);">IONIC</span><span class="mode-desc" style="position:relative;z-index:2;text-shadow:0 1px 3px rgba(0,0,0,1),0 0 6px rgba(0,0,0,.9);color:rgba(255,255,255,.85);">Metal Sensör</span></button>
      <button class="btn-mode btn-data" style="border:none;box-shadow:none;" onclick="goPage('data')"><img src="data:image/jpeg;base64,/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAMCAgICAgMCAgIDAwMDBAYEBAQEBAgGBgUGCQgKCgkICQkKDA8MCgsOCwkJDRENDg8QEBEQCgwSExIQEw8QEBD/2wBDAQMDAwQDBAgEBAgQCwkLEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBAQEBD/wAARCAEoAUADASIAAhEBAxEB/8QAHQAAAgIDAQEBAAAAAAAAAAAABQYEBwIDCAABCf/EAFEQAAEDAwMCBAQCBwQGBAwHAAECAwQABREGEiExQQcTUWEUInGBMpEIFSNCobHBJDNS0RZDYnKC4ZKistIXGCUmNFNkc8Li8PE1RmOEk5Xy/8QAHAEAAgMBAQEBAAAAAAAAAAAAAwQCBQYBAAcI/8QANREAAgICAgECBAQFAwQDAAAAAQIAAwQREiExBUETIlFxYYGRoRQjMrHwQsHRBhXh8TNykv/aAAwDAQACEQMRAD8A/P5EdDcdSSd2c4pcWP2ivrR74pJSR6UFfSA8oD1q6vKkDUSr63uYIHtmtoHPIFfWXFtpWlBA8wYVkVsaZLnHQYofFToiT3NfPatrbK3OAMVuENY/DyK3IZdQBlJHviphZAt9JqEF0c4rAtEHG3mi8Zl1RHOalKt4c5U2M+1ECA9wTW6MABBOM8HNFFw7pLjQWFNOlvYssbyNu0HJIrztsKHAM7UnqT2qai3pd8liRdk+U2lYScKKUY6AD3o1IHYPvIM4PiBojjsKUzLYCfMYWHElQyNwOeR3FSbtcZd7uL91n7C9IOVbEhKfsBWwQiOhr78IemKIrsFKb6J3r/edJXlyk5EPT7dkbluTULn4JDAQccnGFH171AfYgBiMuM4tbqk5eQpOADnpmpMZmRF3KSwlQdQpGXEZGD3Ge9ELdB+MPlTHGmkJaVsccB4xyAMdfSmAeXQGoENw7J3IUttyShyZFaRBjqCQI4WfnHqAetaBb4ot6ZIlgvlZSWdvIT/izU9bL6tiVJUQnhPB4HtRaxC6xUzFwITbocjqQ8XGQvag9xnoaOpVz4/9zxfiOjF632uTcJbUKK3veeWENpyBk+mTRVSEJeYt15gJ2wN7S0M4StRyeqh1walNWpLBL/lOKb24SogjCvqK81CWMFKFZPUk5zXQhUa95FrQx3BiYCgkLSPkJ455qXEt4U+gKQCCrBBOB+dFo1uUpXKT7DFGbbZ8SWlqQOFd0Z/h3oqp7QT5AAiyi2qKvlTxnjFTW7csHBRVr+G3grqLxIubke2NojxI5Bky3gQ2yFHA6dSewFWfqf8ARZ09paWiLL8To7KgP2xftrvp+7tzmjhQPMrLvWKKrPhM3c5ot1im3KU3Dt8N2Q+6QlDbSCpSiewA5NOs/wACvFCzxUzbloS7NsqH4hHKsfXbnafrV12yHpbQsaDZtFXda5El0/H3JDG2S4OyUE/3afYc9zVu6A1S5CnBqNFkKSlzYpxJ2n65zucV35Joiga6lZletX1/NWvX4+ZwdOsi23lIMZbSkDBQ5+IH+lDnrTjIKDXffjr+jk94irb1xoiKx+snG8ToacI89Q/1iO271Fc0XvwW17aIbs+46QuseMzkOOriqCU/U4oicX9+47hetV5CBt6P0lFyLcUfu9Oa1OwQm37/AC+fN/Fv9v8AD/WnO4WYtkjZ0oPKgj4TBSkEOE52nd09aZrrOz9poacgNFFTOOP4Vhsx2ow9DKSeM1GVEWD/AHavrigmsyyrsHvNFvbcEr9nvzsXgpx6e9RDHdQlJcbKQoZBPcUWiRkB0+YvyxsVgqSTzj0qP8OsnHX0ojrqsD7/AO0KH73IIaPYVips79pI5omIjmOKjuR1IIOOnqKDx15kw4J1IriVoASpOMcD3rWEqUcJGTUhe7JyBz3I6V88kbjtUT6EDFd0D4hgZFIwSD1FfNxFbXWwn1UfWtYz3waG3UmBufQtVbEvVpIzzXk5BoYsk+MAtc4IGRUOQhQdUSOOoqa6kxUkEnPpUXzCVcjOfWsmy7lMPrMEYNTGygJBQe9YNMeYd6U9e1bfg3xyEY9q4qkTxIhGC4hfGMmiqI3nDBAz70Jt6fhXdrqSDTXa2IMyPIdfuDcZbKdzaFJJLh9BTisqJyeJ3Pw7mNqtDT0lpt1WxClgKVjO0dzXTF+8FvASzaMZuadayFXJ6MlaU787lkdNuKqHwxt7N4u8a1jT5uElbyXN28gJbTyoYHam/X2rfi9TBxrSDYiwh5KGSlW1QHGazvqvxrcla6WK67OiO5Q5b223BEYjXnxFJOgtFTpHkxr9JcJBOEtZOPyqdO8KbKiwt3FubPMSMpaXXPhsBHPc4rbaNRSILz8pGhm3RIO5JCVjy/YY7U7yJVymWmBaGNNuiXOcLi7dtcwsduvWl7cvKocDkdfcQdl1yEDl+4lSNaK0U6oIav8AKKj0Aa60Xtnh1pRL640y9SmELQVEuMckD04ozqK4CwXBdumaAYiSmMb21JUlSSemRXrLPfXbbndV6VS4HU+S3uKlbSfSmlyMl0DKTo/aEa60rvZ/aKc/T+mlJbhtaidcYYKggFvGBmnSNoFeqtOx709JCrRZ9sIvNNNoKMnIyBhSjz1pZYtjylj/AM3yPQYVTVpeyy5N2jRv1Gvy94WpO5QScVYWi7QZT2PczltzIvTdj7QbctF6ThzFRWtQP7WU4G9nnpWqBo22yUqYiXF9ZxklDR/D74q9PDXwcRr+7zbpc4ca22iGSuVMkFWxA7JHqfanqzaD/R+0m69NkXW7Xh1sEpaZY8hCsdsnmriqi4oCWO5U2erivaAkmUJbdB2WZZhZJl9dERsKfAbYBWlzHfvigrfhxptTrbf68WnccKUpo4T7mun7dfPCBqOEM+GrwZeWfMcdmEu4PpR6PpbwLfjvXZWnbsyw0grCA6k59uasFD8QGO9RI+rWVk7BAP2nKcfw5sHmlpq6uuKCtoKGSc/TvVu6W/RnsSTFkai1QIy3WvPTEQjL5T247E+lWBA1MxdUm16T0Db7XBZwUueQHJK+eMrIz19Ka9N6ft1gu8rW2s7k0t5pO5ENKtykp4GVeg56UyqFR33Fcn1PII0CV/uYf0/obRfhtpmPGtUZxqMVh9519fJeIwlayOmOcDoKrrUTN+uMhNu1Bphi/wBubd3MS2XEl1Lec4P/AN6dNZ6yW+EKjqY+HcQUArUkMyWTykjd8h47Eggiq8NotEjzHU29KEq5Pwzq2wkexbWQK6lZI7lZRyJNlnmVrryN5N1UnyJFnwshpoRQhAT2AKe/3NN9hs8u4W+1qYmXCf5DfmKeaZO1o+mBycdya2u2a5RnEtW/UQegqPEe6siS19A7jI+4+9XHpGSzY9PIBVEbGBj4YBDQPsTgE/TNS4so6ljkZRWtVXsw5oV+4rskPcy46FEguHIKSDznPUGm2cA9vjSGw/HcaUl9tXKVJPG0j3BNV63rhqOktl6SlAOdqEKIP/VSP40bsuuYNzUlDK2y7+FLaSkrUe3CSf40Nq23siLY2HZbZzYaE5T8bfBK16M1G6ofEt2mcS/DdCMgA87M9iOn5VUM/Sel24hQ5eZKUl38Hl8DjrX6H68u0NuzFT9riz2IwSXmX2g4g9lDB/mK5u8YNK6duNtXctIWKHDej4+JhtDIVnotIPQ+1W+GWsrHJfzmuwlym0E2dTm5zROjFWpyeL7J8xteNvl8YoT/AKOaTKCW787wOQUgU522U80ZNqcs7O55JACm8HI+tKj7dwff8huzthaTtAQipCkgnZltSbtlWYibLDpHS0pUiQnUD6FtNnhLQJII9xXjoPQzSULOo3wCM8td/wAqYtP3G+wpbKE6TjpSseStfldc+ta9VXPVjrL1ie0swhtpQw42zzjqMUk/xi3FDsfcTxsv+JxDHX3EYfDPwp8E9RRJKdRa0eYlNq/Zp3BG5P5c1VHiTpvTtk1BMt+m7iZ0FlwpaePVQo9+tLzJudtMXSjEdyMQgJaQR53+9W3xW0Td4rzN/FrTFj3BG4IQoYSoDkUvjo9eRuxyeXhetCSxviVZI+I503gEymn2mgvGCcdqjKWQs+UClPpU59KG3FB1vfwQBnGD61CUCDR7To9TXVDqaStzaU7jitJSB0qQpODWChzxS7diGE0AHoBWYQeDWeE54FZhsVEIISapVhKxvxkVEVZ0hsq8sE/SnPyApIG3GaxEBGCFAfeqxsZfOplRcQImW6EoL+ZGOeBRxi0iQn504xUxdvShZU319hUyNltPzpqKUqonHsJ7EHpsTaSNycg9KkRbNtVhKeKPWxlD6xvAI7Zpu07ZbfJuDUeTCXIS8dgShW05PvUnrCqXA8RLIyfhgkzLREJvTmnJ2oxdPhJr4MWKnByQfxKyKBSEy3gpa9RLdOehKsmrc1XF0jOfh2ez2CQ21b2vKUEvZ3r7qrRG8O2lGPJToq5vslR3pClYX7AgcVSV47uTaUOz9pTJmICbG6J+0RdOWmTcblEg/wCl5DaljckFfygcmj9yXPnX8yo+slNJjq2sP71gpSOBjHIq3vDLwAvt0dlT2dJzYLamy2h6Ury0ICuqsqxwB3qwYmlvB7w+WzZF6Ziakn/6+bJUfJC/RGO3vU6/Sxexazr27AiGT6oiv8nf6TmBOhLzqK5AxdSOXWbJVzsQ444s9s1cFv8A0ZPEOdYLZCRDetpUpS5T8ySltHsraeRV1jWNo09b1I01Z7FYHl/L5saONwB/2+cUjakvbzduE2ZqUrdccUlbry1KSoHn5c09Vg0UEA968f8AoSvb1PJvIVBxH23/AGgL/wAUjVDyQdO6yt15eQnLzTL5StH03fiH0pq0j+jJO03MXcNVa4tcVlDRCtkguuIURyNo7it2mNQNOQ2I0CeFvEY8wKxn6UTf1XaLe+3EmSICpJyhTewk/cjinxSjfT9IvZl5JHAncgax1xoPQugpXh/plE+5fEvhx6dIRtQlQ6lCR/Wqat11v824IftViKkNrBK1nORnrirNuN00yy85KudoQpsHKuchPvg8VX/ih4sWiJZXLHpKyN/rG5Nlpl9sjKEHjIx0PXFGXSjQh8VC2kVdk+8NXTVuhIrjir7emG5EZALjUcbio/4Rjgmkif41uJSWLHEV8O9hDYk8qT33YHB47VS9x/Wgaj2pTADhVzhPzdeST3o1ao631+WUpb8pxKt7p2/KBjjuc9qYxlNlg4jqaHF9KqUhrPmH7CXXZPETULhaRGc3KMFb4UngHAJ/h/nQ/Uutr9GtNplvF6VDfYeamltRPKlcpUeysbSM0ljWDFghxBa0CemI29DklHVKV5yR6Dng+1LtvvjbUhb1l1g7b1OnKmZSVJB9iRlJ+4p9hokQY9P+JYbNdb6/z2j5atUSgx8NpvxISw2o5MK4BTac+h3BTZ+tFFaivtmU3N1RYIzsRagBcbU4G1A+ocaO3PsoUmImTpbZcvGmrRe2QPmkwsJcA9SprBB+qalwW/1c0u66MW/MhuJxOtMn9orZ3yB+NH+0BuT/ABrwrEk2Kvgj/Pv/AMyzrVq3USnA7p+52m7R3OUuuyBGkp9nE7k5I9efrTgjVTjVt8zUmoY7bqx8sS1K8+Qsehcydo+hrnSOvSkqQVpsl8ZcJ/uW3ULSD6AqG7H1qyLDKdt0Dzo0NrT7G3HxsxfmSl+zSe31A+9Goo+IdGR/7ajEEiHblqN4LD0bQC1JSch25T1kn3IJAolpTxFvMCaUB/TlgZX+NUYpU5j2IKj+WKr6ZBtjqzJftc+cF/MH50oNBY9cEjj71oZuNrhuIMWJpqHg9XH/ADlj7ZNOfwSr5l5j+n1dBV/z9Z1HbtcW522OpYSuXBQgpLjqcfEOKPIx6YJ460maw02y+3Jm2yUGm3m0tvt7v7tR/AfqD1pV0vrBmS2C5d/i32gUtltkojRx3WcgDgcgY60rao1uYq1sJkLTDbIWQD8zpV0H+8rqT2zXQqY/jxND6V6Pct/Os6A87iNrq66n0zKU85DS+Ej5/Ob3KbUOMg/cGgWlljW8KUxJkIh3KKvch4fKFpV2Vj+YpjuHiDbdSTFMyIwStLSlOKUrKOByPpjioFj0tbm703cNNT0pU81uciqVwtpQyCPoeMUoLC1nxEbY+hmvf0+q89gFT5+siO6I1ayH/h7o0+qN860sS9ygPXA5rRe7Tc7mzFuDl98lTqPLe3vKA3CmWRbrxY7rHv8AaRtcaV+1aUOcf1SRmrDuXhy5qqxOXzStvjvsyUpfcbbRuLDv7ySByKYQV2seXR/vKr1D/p0VoLcUdjyPJ19ZzkLcpqQrz78tBbVkKSVKz7g0xrNrvWmZVplahlTJUdPnxgrJ57jmjl70lqCAoeZZWlcYI8rn7g0Mjm826VHkpsTI8jhQ+GzlJ65rtuGrDeu/rqUd3pzsASNEeP8ANSlbpHQ28oI6ZwM0IeSBVsa7slzg3NbrFuaMaViQyfhuNpHSkGQ/IZJSY8c/KpPLI6Hv9aRyaUXsnX5Szp0ygiLalck56VhuyetFHZj5PzMx/wAHl/3Q6ev1rSq4vpOUsR+W/L/uh09fr70gRUf9X7Qux4kMc9+TWQUPWpf61kcDyoww35f9yOnr9fes27pISQoNRshvy+WU9P8AP3oiio9cv2ndxicY2KJHFR3BleQeKMGMtakZZdws5GAckd8VqkwYpLpisyvmUPJCgDx3zjv0pNqzMQHAOpBZjApKj17UScsV1t8SPMuNrksx5g3R3XGilLo9Uk9awi2114LdbjSVtMpy8UjO0npyBgDPrTNM1FqXUNrt9kvUmW/GtqcRGtgAQ3jr0yeO9CKPscda9/8AxJh6eLcyeXtr6/jFqM04l1PlJwKuDwwZg29qTe7jATIU0jy44Kin9oodftSpY7DGfdaBhzFDconb/g/L171bFq06GW4VtZgSv2aA4vI4K1c+nTFRtpLjh9ZQeoZCleEuj9HrRtql3pOp5+lI/wABCBW6+8reELI+U4V1PtTveL1rOXMks2i7SY0dK1FtTLLbaNueuMcUQ0zMOjPCNMfUJbjLeIehNhQ3lHP4wO1VPfPFkSPMZisredSo7WuUjHrmh6G9HoCZK34uQ3yjYhnUytRXOOYF011OGedqiFoKvcJPSkHUGm9ToeFpVqOGvlIKksqVgEZB3DihDurr3JekiQw0lWwryF42D0APU0Kjak1FYlKWucl6M8f2idgPGc8elDNIbsMY9TjWJ4I3GgW2VpOK/Evk/wCNmpUFN/J8jaAfmPPCvbtSpd7DI1ElyY3qwyG3FbQH2VEJH/DwMegohL8TtFXdos3Zt9C2EfiaSCSO/fitbOpbfAt7eobdFCLS295amk4U46oc/P0CAR0JPNBalaSXJOzGa1uT5iPm/aLK9N600g5B8vUTK7dKyts5JTgHBBCsEVtnX++QJ7TFidSmOobn3eN5V6DNLGtdbvaikLuF61A4hkAeVGZSMoSDwgH0+goI/wCKLESEh+NaVqDJG1Ulzd5/twB+dGR+CgOe5aLi22KGcAmWF8deH7PPGpLnHcgoSXHXVEpcwOxPSqhleJlgj3Vs2vT5Ww2nZveX8wVnqAO3SlzVGvb9ekLTcJREdxRUiMgkNpPbjvilmzwXLg+prKgkIKt+OAQO9TGQeY4CWWH6eKgXt/T2jlqHW16kqflKWWHnSG/LbRsS2kfu++aFN32UtpxQWpUd5aV+aOVMrT0Cu+OTWi5odVFQ+9wXEgqGf3hxn71Bt8OWGVzm3VsoScbwcbvbHenK8lg3fj8JdUvWq8WXqGxPEh34lHmodI5fhOZz7lOc1MjXKbIUEJfhXEjq0+gNu/xx/OluNIQ8H3ZsNhRaV1QC2v8ANNS3HSGkuObpMcY3tvD9q1noUqHJHvTi2BuwY2tNNg+XzHWzSGviC9bHZFpuccglBWQAffPIHv788UTlX+HPniY5MXY7kj+/CUkNqcHVQ28oJ7jpSMxcpLa0o3mTIhcNFXV+MofhPrgfwPtW4XtqYoD4qOtIGQiajC0j0Cx1+9NLcCNHzAv6ds7EfTqm4oSkPeICSg921LWv/s5/jU606jSypUyIlchY/HcLir9m37pSep+ufpVfRrqyysFMS3JUeh83eB9gCTUqXcpDi0qmOq3gAgvN4DYPTYyP5qpqu9UXYjWL6VyPJhG+8asacc+IdcMt53pImJK1Of8Au2h0HuaHjVEuK6Cy88ylQGQQwx/PJpHl3xW9Yjtuh1R2uOuqy6r2/wBkfSh8uE+2Q7Oebi7/AJghWVOYP+yOR96Svz33tRNAlNdXyoNiWtH1oW15lz0Og87HriFIz2ylA5qU9rC03RAhSZCZTzrm9bqE7UJwMBKc84FUu09bEqIXNkE/7LIH81UTt0qAle5iJcJawcgfhB+u0E0A+oNZ0dS0xskgcFAEsaRpjy2cQ3NyX3suEfiLeMgD75+9Ldtm3yPfDcWt0ZqKRnI4Q2Oifcn+dGbdqiZAYckXQIZWpvZHjAfMPQ4/dA688mmKDGhXuOqOFCM7JR8QlKk5BJGCCP4j2oZVXIZDqWgxw+mU6Mkac8V4XkGFqCGpYw4sLxn5QchI+1W3ovWumZsKO5p27Ow/M4QtsqbUFd0q9/rVGJ0i3LK7Zc4aIzwBDDjZISpXt9aj2LTurrO+5HtilrYS6lSgggqSod8Uwl1q9N2IRLLa9chsTq9zVd3izWH7pfvPaR+BEhhCt/tkjB+9RNfaIGqtPw9V6OtLjMlxxbUyPFUFDPUK2p/Dn8qStFjWmpGXLPM03LkpPy/I0rafQgnoasiweD+vlstyIM2RDcQ7tSh1zy1fmKYF4qYOrahL668lCGGhKF1dpnVa7GpmdHmtv28nahxKgotK4PB7VSN505ckLUk29/OR+53PSu+PGptqy6Ws1n1GsTrm4FB6YHASlsjHl5HJx1ya4s1xBkW2e/FL7n7NXykLPI7H8qK1wyqubg6+8zFtNWNYaxKylWS6JOf1e/03fgPTOM/nQ9yzXbeEG3v7ivywNnJV1x9aKXF6WVFKZDvTgbz0zmgrsiUpWVSXQd27JcPX1+tVDNQD4b9R/wARVvh+25Jg6bv1ydQzAtMl9bgUUpQnOQnr+VfLTpzUF8M39T2t+V+rmVSJQbAPlNpOCo+wNaWZEuKhT8e6racaO1KUOqCiD1wR29ajx7jOgl74Oa+x56C275ThT5iT1SrHUe1dNtI1xU/qJAFARvcsRyRKQElLzgKBxhR4B9KjInOhwJK1p9Dk1LKVqAAZWoq4ACTk1AkiQr5UxHMKBUDsPIHX8qG5YDcwa68Q1bXZCG3WWZDiG3wA6lKiAsA5GR35pjtsV94pIcXkJ2g7j09Pp7UlW79YoVn4Z8JACjls/hPQ/SrB00qaopDkN0YODls1wNuJZR49iWf4VaLfvN0YS7KMWMghK3VZ2oSTzx/Sui06H0tpe1xb9qO9TZCZW8tNRmwPlScDJUeO3FD/AAC03a5MVuLdYrQWI/nBtYIL7p5SjJxjit/iI7qq+yF2xdvhxo0BBQhnaEIaT3xk5yaXsYluImLyLjbYWY9eIq+KfiNFvdtg2m0REw7fASW2y4ve4rPUlX9BxVOTdTWu2yFyi4mU9twUKScZ7HNOc7SN7ljahq1gZIAcIzn6VFt3hvIGZt3h2dSByWkt7lkfyTn1NAfipjtDUovzGVvK1jcH2n5yoYbiqy0Cj8W/GRilZzV12kFMaVNcLQPQJBIz1PvV5zYERqN8CmyW74ZRytgMfISD1J7n3GKX5mh9Lz47seLafgk+b5wIKXXcbcbcqx8v3oZtKjsGWNGRUBspEWXY9Mv2mLNAmtMvurKJrrY810JxuT5YJAAJwD3ovooxhHvSdL26bLmx4ZU1Gdc3IebOUrUpIGCUg5CfrjpWi5quAubDH6sZZs8LDSdrCVLSjucn8Sickmp1gkKeaXKtzcZolRQl1toJUU54zg0OwNenEeYdwSnfcrwaXunlG5XDTjimU5T5jjasJ564/wDoUv3Kyvy31SiPN2KBBA+VI7JwOBVyvT7nBfW3FmIbkrbVtK8DI6kZP8qztVzuF5kN22XFhb5W1ClPMI2nHOcYGT/OiDko2wHUZTJsUcgB+s5/l6bYXLDr6VvZA2ttjCR7E0wRbE5GYQBESyhxBSCnGOexFWhqRVnlSilm0tR1MjDucoJx1O3936c0HmQouommmmHUgMg7WmyEAE9+Oe3emK1J0wGtw4yXcDYlZPWlBlrYuKgEs4HzcJI7cVscbYc+VuOQhOEsggAqJ749Kcr3oND6AtWUObcEl0np/OhQ0y8zMS48lSmmkbUkrCR9cU3WmowlqsPMRZViDM5cVLwKnPnc/wBkVg6hxDxiuZSl1vyyVcDjp9ORRi+u2+xvn+0NfPlZSAVOHHQbu1QbNrGLLvMSNJhttxMFBKwCpayOCo9PaiLwVgrHUtsRnU89dSNHgS34wVKgvbI/ypktrCSkdgc8Gt9x/wDIyA7Ie+MA25CkpXtz/i/+9GdRSJ6Qj4eSwiMseWmQ2NpaV2CscY9c1W82RNanPmTs3qUd6UgBC/fA4qWTcKel7lqLydalkIl2B+A3JskpEN/YFqcSlJIPQ5BHAzRVu1zbvbmbnNWh6ekKbcdTj9skHgH14/lVQQ1SGyuRGyAkELA/wHggj0qwfDbUseKo2y5SFtx/xN7lcJV7HqB7HipY2Wtr6sGtxui3ZAJ6kpVrksPobgxQZT4z5qhkoHoPTHrUJ+2MocCWm1XGSo/MVA+Xu/mr69Ks6Gi2SnFvhad7QPI4I3cEH2Oc1vc0emfGQ0wva2UBTpSkAqIJBH0plsPk34S9qrV15CVH5kuOstLuMSP8xyhllJx9MD+tTYrMyWAgTrm+PRhkp49uafWtHNNPq8hhtLYHLiztST6ZwVK+owKn2jR0iW95eMoTyVYWUf8AWUAaGMEp7yddfzeYhw7eYjmYtpCHByX58hOR77emfrmmrT8pDEtDjzjj5Wr9tLxtSP8AZRnrTAjQi0n4pthgbF8LUEjcfbAI4+tFm7Zb4TwN8jtIyCckF3zPYE8JP0FSWkqdy0x3K/1GMirc1PYYSI6FDaF7k5SrGOoI71MsmmzadV27U4ZM0MqSoxX07PMA6AkcEjrz1qZYWENLb+EfdfaQEr2NRytISf3d3GPyq3bBoaVeWmpL9rfhM8OiTMSEICQO+eor1roo+aWgsrI2Z81R4mXLT8aE9YUswmrkyXT5TYLqXM4WFE+h9KQ3PFK8ustxZmppyPnPmB1WAn3zmiPixqexs21Om9PwEvmI6XHJbxwor7kf4U1SV6uM18LjOz4DTEhQcypxOR9D1x14omGta1bK9/jKTLz68d/MPar1Bb7rMfS7fsoSRlTqt276HBzSTr+1aeuFgav8a8odfa3RnUj95Q5SRx1xUS7RbMiAtMe+x5Uta07UoOEpT35P+VZ6WssO5NTLBcZrKf1gjaytMhBSh1PKCR9ePvRMrK+FXyHt59+phvUM4u5vDEaO9fhKauSbehZK2JCh3AUAelAHDbB1Zk574Un/ACpx1HahBkvRFqQpbSilRScjI4pTTb35kxqHFb3vPuJbQj1UTgDn3NU2TlAEtoa8wtWSLE5E9SGtVrHRiV/00/5VHUq2k5DUn/pp/wAqK6s0pfdGXl2w6jhGLNZSlS2itKsBQyDlJIxigahx1zSqZYdeagdw6OHXanqOKLpM+VwSHAU9MKIxX1u4SVOAfEOjg4+c9+tQ42Hug61mpAaWMnFR+I3ncyfFfpGm2SnyMLlOHgJ5WenYVYOipa5Fza+IkufDtZefO88ISMn88AfeqrhPp25SftTzaro3ZtNlx2Kl167ObE7lEFLCDz09Vf8AZNSbJKgLvzKvMT5dD3nTnhRqc3q8sIlXVTKHnUnJcOEDt+XFdOan0cm/SW5CZ0FDLbIQ285ISVO8dVH1r869Ia1Yt0xl8xkoQk8hLigftVuRvGCYuGkM4c8tWPMW+STkcDGelSdlfWjqZPKwWVzpdg/lOlEeG1niOolSNS2ht1OSEFZVgjp2waA3rQ7+nWRMcW1It8kKIW26C2s59R0wTnFVKz4kXBL7BeZbWnaMkLPCjye9Xu8lGtvDCLNhOnzIR8vyWgVA7uSVAdD796Cy6GwdxNkK9FddfWVJMtUBtYUqfGWlQOUAhRFBHWYi2HUtjOzOEhPP50ThaA1Reb98NHiPrHKUJSnAB9SfypqY8FNb/EJZZhvMrSoeYp0hKPoCev1oTroxxHCqO5zZrN4hh1JXIaQv5NiEglWT/CiOndOtfqVPwlqbilxKVYVuUtJA6k8deuK6Mc/R4seArVt2tKX1nhK38FPPA+WomofCl7SLaXlnzLe6drTrKg6ngcfNn+ddU6GzGmz14cQPEoF9mcln+1w2Uuo+VSgTtV6EZ6V8slvhrufxBg+YUtqWCTlDKwMhZBOCAR071YeodMMR1qEkuunbuU0wkZAxkZUePTpSLMbUUJjQEBiOgEqaGcqOepJ/FUgxf5ddGMVXfFXqJV5hzJ8wvSZzYkOqU55gBLhJOSSBxigitAsRpX60fv8AMQ8s7lrbWGv5U7Ijvuvqb+GWyP8AEeefWhF50rdZSj8LKBQRhSV/Nj/aAPH2pxVGhLKq0r8u9RduF8sltbUlNyU/IaGEh14rUo+x6VXmo9X3G5IbixlJQ6CVqU0sk+w9Pyo7dNBXJ2apopcbVkFx5SOv0PQD2pYd0bPjOuMLkoZSr5d2M7h9uldLWalrjipO97MWLj57xD1wlKdeUOEb84HqT/SnvS2loWpdIMONthMqMpYQ6nqhYOcH/ZP8KUptkTCKUuOFau6UjoParI8KluMQ34K3E/CrO9IxyCeoJHI/lRMGvncefexLQWgjzFU2u5NpmxFtLZkJIcSg8oWB1H9aUpsAuPrWhgNLKvmaHr6j2roKfbfI+Z0JebH4FK/EnPbNK0+wNofSWssh1JcW4G8qznhIPbIp18HY+Yxmtwez4lWQbDdlKDjEN767cDH3phtunJK3Uqetigcc+W8lP8DmnBOmEZ2ykDzOCkPlTq1e20dKN2vTEELSFttpPP4oSU/zXXasSse0Zrya16EEWdp62llLwQwwVBRR5nmPPYP4QB0q1dIrW+hwzEBBeWpbjR/1aDwlJ9z6Vph6KaNmbdib0LQ8rzAy0BgKAxkpyccHuKmwrQ/CAYiuBrn58jkH1Cckk+5NWaLrqaWrJWusEfSMMqwIu7aZERCSCnAKBjcAMBPt0NZ6S8O9TSr1tgWB2WhPyqS02QgnHGVYOOe5Pajum2WoMUtvIVsbAHXOwDPU+pJ6Cn6a1er5otI0o/JiuWxtbkmOhZSp5tRyVAjrj/D+VCyHKAD69bPiNIeQ5+8BRvDG1eSYGoNTwYksLA2x0l9LZzyCUjFQE+EWm3HH5E7Vltkx2XE7nA4oKG7gbgcYH24qsrle3mZCENzU7z1LpKdqs+uf41Gi66lxFuJk29a2nEkJWkB5IPPPJ/rQnxnB2bf2EC/qaVn5llsX7xFj6VT/AKN+HSUsQ4hDS5bR8xySvHUqIzt9BQFGtdTXeG81eL3KbZx+Nx3O31G3NIi9U3lUdXyxUIkIUWcspQSUHrg846jNJU7VV6S8pn4ZO8qxhJCv5Hmu/AqqUDWz9fMCvrQ5b1v8Nxq15dXW22xCly3G1ow48rO1wemB/WlVh+K9AS/Oiia3EWQpAK0ZQrvn2NapuqLsi2ssSbJFS628pa1kBLqh2GCee9EY+pZrNxFrVHjeaqMWXkKbCcbuR1VyRkc1MqGG9yjz897yW49+Yo3JpcJlYREbdafVuRITkqSP8Pt9CK0MXqY4tC24zfnIUlSXUIwobRx0poafuzUd+8SIS46g4UZcaSfMGPmCe6j9AeKyf19pxRaet1oVFVGQGyyDt8zPVQIHHOeD60pdXpTKt7y3XHcC68sbtwVH1PCiqSxdGvMcSlPCHk8OD8+fvVX3OMphZI3JUO44NdY2Hx5k3LTU+xt6VtC32IKiwHG9wcSBheR/i28574rl7UR895xaEbcqJwO1ZWizJsd6704gdDvexFPT7buZqsXWv7RQmvuurLjzqnFdypWVfmag+apaiBjPPU1LmMr3kY5NQ1RXMbiP40UIy9KOpo6wABqMECSW0bsnI96m+aiV16jvQNhanE5Srg9aM2+O48oeS2tQyASBkZ+tDV3I6mbdfpGLS9mfvdyj2qHsDslYSkrUEgDPUk/nTBq2M85d1x4Dkb4WElMZjEhGNiBjPXucn70W0bpWfbLJP1QuPh5oGJGx8xDqhhRGM9E5/wCkKULxDTAeUlbL3zgFHmfJj1ynv6Uilxe0sWGh1+cqj/NtPfib4zFxbOA9G+nxCOf405aVtV0mTVJkPxGEREl94uyUJwlPJHJ6k4GKrNyU8orSgIbQshSkIThORRVt9y32EukkO3F3aCTk+Ujkn7qIH2rtuSQNAz1lPIaHmWrarg2i4pU9cW3EOH59roThR+5zir/8N/EbUOmISW7VLZDjWQtrzUnzUZ4JBOD964jjXVxtQ+c5FNVs1k+yri4uJVwkKA6j35pmnJ9jKzM9MNuiDO2n/wBIHVcxxcOJFhRVLIQpTexB575FKd+8QtdT1LmG9AMIcKUKRJzjFc1W3WzzQlv7kK+GQpQd3HKlKO1I9O5P2rUzra6usFlD8g5G3Cc4Unvn70wLyT8vUrv+0MDLql6pmvywXtSpXgj5vnVVz+FPija2bO9p7WQMyBKUHGnUHlKhxnn+VcdW+8SVqC3gtO71HWrS0DOlOPJZaSHEuEEoUncCfXFGX+YNN3A5OGKV2PadTydJeHeuZDjFovLyZkjJbC2gEKOOE8H7VR2qtLCzzZENWxKmlFBwOnNXdZbdC8PbVE1FMPm3R9jzY8ZtGEt5GApR/jiqi1VITcZL8yW6re6oqXz1zRUAG9HqIUuwI/z7SuZcmLAA8/aU5IKgcfagL+q4AK/JwtbSghTYHzDJxx60Wvj1qinb8Ot5KjnCBkn60MfVFkISqHGdaKEBWBgKI+lGr5eBL+rWhuSPjoi2viFJQUHjJ6DPrUGRp62XcLzCaU28nAUB37YI61rlaWuLjgkwLjKW27820qyPoQR9qO2qHcrQyyy3Gbfj4wpSeClXc/SrClOX9QjisKwW3Knv/hgwme2G3HE+erCCBuSD71J0/pwabddS1CUVKG1Tq0ZO72HQD+NXI/Zm7sxtW2Qo8hTZwQfaiVm0JPkhpuO27JdyOFtBW/6jvTKgKdjqNJ6gxHERJiQIlzhty2oPCgNyVAnaodakO6RafTGmpjlY+bnGEpWP3le/t0q5bR4OankJVLNmMSKtQSFqyhIUfQHk0aZ8N778WmztRHsLIS7vAIUO5wO1GF9bjthHq3vdCSDo+PvKDiaPi7d62ltNLV8pAwVnP4lK64z2FTzoGYiUpDUJCFhWAopSnnP+1kmr/OiNMx3/AIGXd4rjwxtbjtKcIUOACeBxUZ3w5k3PzZ1tvsZ9qO8ELbe/Z7D9+o4qS3VKOjr8jHMfHtPXn8xEjR+gbrcmHrUhl0qUpAW4Ul1CeeMpHH3o614c6esrvm6h1DEZLJIcZjsl1zI7dAkH+VFNZ6tu2kY/6mgT1wmoSWlAMKSC6SPmWoj17Z9qoO/+Id7luPOJmuhClFRwepz3rta2Wjk7aU/TzL3+Nrxl+Go2R1Lzt138K4ZdSFXZgqChn9m5vPYnIG0/SsNU+LVvi2l626TbRGYdYLZekfM6sgcnPQcZ6VzGvWt4bUHjOUQoqTjfkj147UPl6jllcZx2YFocPKQvJQnOCCO3+VQamgNybbfc9RpPUrfhk+JI1PLhvPqcYnNA/vAqP+VLtulrZusZxEth0pdSfKDh+fnp0oBdZbqZLrJUcoWpOfvUi0Lh2uP+tbi8HESkLaQlkHzWVA9QroFf0NEeweQIhfcXGyd7jPIfZGpAhu6NSyZHl+UpeCQeNucbe5HHFKd5DltuMiIgW9CmVlvek5IweoJ79OaBzJLan3Phi75RPyeYRvx7kcE1uuE+Sl6Fd2VJ8x1kbioZHmI+VXH2BoBu35kFrKkdzW44txwuOS2lrPJJcJJ/hUlx2XcSgyJ7PmMJ2oW47hWOoGT19qmaecjJ+Lu6IYipjx9yJLx8wNvdilJwCSfrjrQl+/rfdQmb/b2kJ2hTidjiQeSAoc4BJx1rxUe5ngxc8QPEO3pmaj4V5N5beQ+2HsCSSEL6K+hyKixfIVJSu4tR5Qz821/Ys/8AEBz96IWi76WcsclgtyzJjOJkoS4yhzDecLSCccHg9M8UMmX2y+aTbrHkkklTyiE/8KEnjv3qK1Bh53AKHPygR40zYn2tQ2iNZ5EFS5K0vMqccCVKCuPLWeRjAI+9ZeKngfd9LxntQIEdVvekFDSEuZWncCRkeg5GfalmZqqJcrZCYbtaok2HhCHmnTt8rkhOD82QenPei0y4ztRaJElcp5yTY3NjgKySYyzwf+FWR/xVU5OLcMlLK3ATww1uI2Y+TVatoOh4IlMXWPKjNuMNITscUM/KCcj0Pagb0aSlRbcThSeop8lWwywVHpnvQG7WtEUbkrJUDzmi34ZHze00NWyO4HgvtNp2MRUghzehxw7lgdgR+E/lTRbVynyUOOEh5QUUIGElXb5RxQ67aXuOmLu/Y7ohtMqMra6EOJWkHr+JJIPXtT74U2VqTezerg3ut9jZVPkZHCin+7R/xL2isLkerbq5qepmMm8cNg9Rtu8Ca5IsXh1AyVxEBclAeDYVIWNzmVHgYThIJ9Kn6i8PrJAtzj509MQ8spabKrwy5hauE5Snk81o0Xbl3q4XDUl1Vp6SpxxSCzdpKmyVqO4rSE8n0zTVFs9quWqYkQRtEMNQmjLWr4pYjP54DalE53DrgVlbsl0sADEa8/eUzHh0D48wZD8AZTjLfnadfW7gBRTeI4BV7DH8Kha48IJ9qgO3B2zbLdaY4Tn9bsKWEA8naBkkqParjiWaytpcliF4aER0bwUzXPlX0Rnn1qv9QeEbmqbq/dG9YaHtrTxTiNGnKDaMDsDk5PU0vR6jc1nKx9KPzg67yW2zShXBZEHIgyvp8QP+7WCZVjQcG3zAPaSP+7Vv3H9H0xIj8pXiHpNYabUvYmcSpW0ZwBjqe1VBItbqHC2lOecAetaXF9Qqyf6W3r8pYJalngwwubYI9hbSmBNDkx0rOZKSNiBgfu+pNRW7rblYDjMxX1kf8qh35pbM5NvZSVJhtoYAAzyB83/WJqKxEkqSpZQEhGM7lAdaucUHjs+8kKwRsxxtFytYWCmNIwD/AOv/AOVXZ4S3q2s3iM8lp4Fkl0nzegSM+lc8RITrakI+IYysZyHMhPsfen7Rt1dgsy5KVFGyP5Y5/eUQM/lmraolF5GVudiixCJ3x4ba8g6yZGl77A89tQ2pS5guN57pV1+1KGvvDyJar7LhFbq2kKIRtPB+p7VUPhdrV9NzjSoslRltlIKeTvFdUs6+01cmWJuo7Kyt1YAU6leFEj1xxnpTWjvkg6PkTJ2L/DNwY6Pt58fSc6ydFPuLeEK2IabUOUA7t33PNCZGgnoCUSlRAF5+ZJGQgHpn611kiBpHWUZcfT5MKUQSkJUMOe2eoNI9y0FPbWqGEOZdG1xJTyFA8E0xRYo3vo/Qw38a1OmHe/f2lJ/6KzpcBSY7rja04cbVjjHcflWuJZbkxIW0p0ABPDgHB9tvvXRdl8K72whh24yGWUbcAyXABtI9OtYDwaUXwlGoLa4zk52u4I+2KmMxAdcoQZGQx+Yb+8p/T2nfiX20OIS1vWEEjhJye9W5cHLJ4b2p20wgtdzyFPzEEoUE9dqSe3vR21+HVg06pEu83CM7tIKWsKLax/vD+QqvvF7VVvkXVx6Oy2sIR5aUr5GB0rwuGS4A7UfpuFfJepNA/O3X4ge/2ixc/FtxVwW9IdlOKzuUtx7cSfyqFcfGOTd5ZkbVs+W3sK2V+UNo7EpHWqyvF6HmuebAjqB6bcpP5g0oXC63OUTuJ8scJQn8KR7CnRagO9eJY4r3cOIc/rLVumuYMGM1JZdKnHzuyh45TjqDx16UJkeKC2YQU0+8kOLJOHCOAKr+7+cI8eIplS3PJQoK3Y2lRyeO+Rihs+LKSGoyUk7UhP370z/GHfUexwF0eXcsSJqyNfVTQ9HeeHkLVtL3JIGc8j2pLevdsZ+IS+xJjqcOc7UrGOwxgVqtvm2tUeOvhc1eFj0Rgjn6k0AjxZHxD6nnnER2CfOIG7AzjGOnNd/iWcxmvTOdnr7zzlzsBVhxh4qPBcSEjHrx3/Ooy4EW4LWIafNAA2+UMFXsBgnNYuKjSXnG4lvistvK5W7k7B2OT+H7VHuF6muBqLAUqHGjEllDKik5PVRUOSTXiWbzLSsN/p2Pzk+66UiQZv64uRXGjFKHyk4cWcjBHl49RjnApS1FdLfPdTEt8F5MJg5ZSFJSpRPUqwOT29h0picsl61FbYsiC1IkuMJcafwSdqQdwKj6YPepGntO22zTn1Xqewwr4RS23HAUOMLKScoB/EodvXPFeCluhDV3Kg2x2w9ont2BZTvlWqRGQDtK35AbAOM9x6UTTZ9LmyONS7p5bsSQFktLL6dqxjqE9MgUEnxI6Wm30XUynHVr3tKQoFAB+VRJ4Ofbp3rbY4/nvuQFD5ZjK2hnsv8AEk/mP41L4fHzHOLOobl4m3Vt30/c3YqYTc+QqKyI6nVqS0FhPQhIHH1POOtAUi2LP/4fJJ/9+P8Au0XhxUtqUXI7bm5JSQsEgH1+oqbHspJygZJxUvhcxuN11qoAkKxLs8W4NLftUktOZac/tI/CoYJ/D75+1blW23MTHYq7bJ3NLKD/AGgev0ol+pnYzqo8hnYtPCgeoo1LtLkhMS6oRkvI8p3j/WI4z9xg1JKOJ2ZMVKHGj0YIj2i3qb81Nqkcdf7R/wDLTJo/9UQrp8PKtr4jT21RJGZHGxfGSNvODg/apFttktwBCGFKz2Cant2VyM4A8ypB68pqT0K6lDCWY9bqUMQNS6Ql2ifKt724GM6Ucd8Hr/I0EVpttbQckNlRJ710RfrA1ebPA1EUblqR8HL/APeIHyqP1Tj8qr++WhDaChLQI9KItIsQFv8ADJYx2mveUdb7e88QpQKifvVutBvSfhzFtBjt/GageE6QpQIUmOglLKevc7lflVk+Av6PFr1zp16/3qVIaZDgaZSykErUOVE57UZ8c/CexQ7jETB1FEjPrZCSxNeS2lppACWwnjOODX50u9RqtyBj99GfP7s1LHFf0lTnXNs05BYsjGldL3QtNDdNS04payefmJI+YZx0xxX3T/irEszst13w+05cjLd8wCWwpSWRjG1AB4H9a1L8NE7s/wCl2mh9bgP8qd/C3wdh3a8vRZVz03cmksFxSEOqkLRggAhKSnueuanc2PVWXbv6+ZF7KUUsZhI8cbZCtMbd4U6QQuaS6tCYqseWk4RnnrncagHx8tieEeFekE//ALQ/50W8YPCm2w9Rot8G/adgliO2FNLeUytvjhJSoq6Dn70gDwuTjP8Aprpj6frD/wCWoY1WJbWHIPf3ka/4dl5GNQ/SChI4Phdo8+3wZ/zrTK8XIOq2lQHPDvS8BmOPjXXo0Ta5ta+YJzngE4BpaHhck/8A5z0z/wD2A/7tGoPhnFjWOd/58aYL8xaGMCePlbB3KP4e5CRTS4uKjBlU+fxkmNAHyysrldxNlPSha4yfOUVqSgKA5P1qM0nzzlu1MqOCrCQokDuevSrEjeEqlyUJja00ypa1YGJ//KiTfh5DiNKaGq9Nebn9o4JnXtgcdK1+K9RXZ8fnDDJqQb9pXkOZCQpDCrYwljfkuKQvP1ICu3YU52252qLpzL1oZJkydqVAK3bEJ6jKvVVSx4XrlAuo1fpopB7TgP6UfneHbDMC2RI2tNN5jsEuf20f3i1Eq7fSjm9C6jv94pfk1WEbMg2vXLiChq3wY8VtsBISkYUoDuSD19asvTniJ5kREcxWVKScnIyVD86r+F4bq3bk610unH/to/yprtuhHgQ6xrLTO5OCdkwY/lVnVlqPeVmSuO4lt6T1+iHJRJh5a6A88Jq5oXi3cpEXCGmXJDSQdziEkgHvk1zhZtOuR/mTrDT/AJayPNSmWCDg/Snldvlx5KXl6rtAhvcpT8V8qkHjjimviVXf1jco7h8Ft0sRv7x0vviAXVF+ZORJdKsKCHD8ooTN8RI0NxpxMRKkOoCh8x+hpNm6OlJkrCNV2jy3PmbKpONyT0PStj+jXZFmGdTWgqjO5KhJyAlXrx60wLF1xAi3wKyeTNsmF754qpmtNs/DZQj8IK1YHNVxq3UhmXOQgwkAFw/vH/OjiNCF1afM1TaD0PEj/lUq6+HSH5bj6dTWhIWcgKkc9PpU1YgajtS01NKbnSpEl1YRBQQP97/OtUSJJlSWo/wKQVrCeiu/3q0//BqhtSv/ADos4yc/+k/8qK2Pw8jC4tyHNS2lwMguHEjPQdeld+8sDmIi9SqbjDcevbv9jRsbUQDz+FIx/Soka0P3SUlotNoy4MgqVnHcj6CrcHh/EJfeVqezkuf+09P4Vtt+hW7JAeuA1BZ1OylBplReBGB+LGR9qmNdanl9QVFldN6MuN4vIat9iQ64yhLrYO7Plg8Hg1F11o26wZ70Bm2xmYxd/utwCio87lAnJ/FxVoWqHLsM9Exm+WBwp3FbbsnYFBXYlODjuBS9rSzzdQzVXRy+afjurQG0oal4CUjvk5JzQa2yVy9MB8LXn33GMfM+cbOhKkl6RXHUmM2m3rbyStaZAwpQHI/FUado9mzrS3PiwgtTQdwJAUMHkdCcH2p1c8OVxEh1zUFlC1DcjdLABHrURWg3U5ce1LYHN4IO6aCfr0qyDgHZlxVmKf8AV1E8/qg6YfiW5ShLWtLjwUlaEIGSnghXzDBB6UiTspkuNqjR5AQopDgLhCgO4yeldLaG8H7VflXDzLvAOWA0WoavNIB/fPIxyKTtT+EbFovEuBF1BaghtWw+bICFEdcEY4oVGfj25L4yn5ho+D/eOYvqNCuysTKUTHbcOTbGf+t/nRa0Kiw32pRtTClsuJWlJ3bTjnnmrCa8OGmzuOorBx2VLH+VTYXh3CSQFajsROe0rP8ASrUKre8tBn47gjlK+1FDSm9vlm2R0MuKDjQSFYCFfMMc+9ZwbctwpAt7Rzx+9/nV73fwi06bLAmN6ztrj4SlojenBTgkHrnjpQG26Qk2SaxMjahtDD7Kg404JIOD2I4xXcayvJq5Ve3XuOx94fH9QoeoEHx17xHh2Za8FVrSonvtUf601We1qkW+TbFWVkrCfiGiUK/EkfN37pP8KsGPddY5ynxAtn/8zY/+CmXSLuqbneozEnxBgbVHhLakLUsgfhACR16daBkW3VVlmVdDvyd/2kLPUBxJ0OvxP/Eq3SmoLjo65IukOzRfMCSja80opUD7E0T1Vq+brWVHmXK0W9pyO2WwWWyncM5555qwPEPRF3U9FFy1ZGeZVvWymUQ0UewGOeKVW9FtJwP19avtI/5ULHXHy+OaAOR9xvxGsXMxLgLz/V+ci6aDE6LL027EZQme3+yUM5S8nlHfjPI+9IdzsXlurTIbyQSMHjBq8dCaBt06+sx5d+igfib+GdBWVjkDkUxeK3g5aI9mmajtzznmoc3utkDaAepH3rz59OPkignttexkB6pRj5HAb004AsPiNqSyxBEt95lx2uuxp5SU59cA1ovGsbteHTIuFwfkOYxvcWVHA9zSwopbwQeB2rQuShS+Bgd6+fD0XHV+eu5SDGTewJLkXaUF8LUQTU+23+6wz5kWU8yo8bm1lJx9RQZyS0QEjHFeVcPJb+XacUVvTKmGjCmoEa1HCyRtRa1vsazQni/NnL8tBedxuPupR/nUbXFhv2iL7J09eHWviopT5nkvJcTyAeFJOO9KAv0llYdae2kHgg4IqNPvz8lW+Q4pxR6nOSaUHpbJfyVhw1417/eRGO4bfWoSdustkJIf5PvWLV7uDy0MsKWt1xQSlCepJ6AUru3BK18qWkDpkVLVLYiRf2a2JD8ltKg4CoKindyOw3HHvxVlVhofm11GlxQfIjI7qWZAaXFYkLDziS3KQ42P2ZCvwpOSc8cn7VBOqpWD+1Vx70qqkO7sFw4zX0oLg8xtzGeoolhU/KvidOOh8iN0TVVwaVuRIUAe2etEW9TPSxhDxS53ST1+lV+0++lwBZOPc1ORKbAG0/MPSiVMPBHUG+Im/EeouopTSxlaknPQ0ZiarksEPNPlJHUZpBhTDJHlyQQBwHB2+vrU7YuP8zj6Np/CoHINPLUGHJIs+Kh6IlnQdeSI6g828VIXw4gmnHTniC9OT+oHphCJHzQXVK/A7/gUfRXT64qg2bqyyrcFhR7jsRRWJd229pSo+Qo5JB5Qr1oqgeDEL/T0YeJf8XXF0n26Ra3VLbuNo3ONoJwpTYPzo+o6/TNStGeIbky6OWl90hq6sLYTk9HDyj8lDH3qvGLxLu0dnWEAhd0tJQLggdH2uiXsdwR8qvqDWm4sqt9xj3O1FQiSCJkRWfwYPzIPulXFTHmVhw6yCpGj/vHMa8mMuKaW4pLjailQz0IOMUYvGv5KXWXA8cPMNrH5c/xFIOsYv/lsXSKnEe6tImt46AqHzD7KCqwuTb7trtTuTnyVNn/hWf8AOjoRueGNU3E68xvXrx4qKfNPWi1p1vIYst1uBcP4W4yDnutWT/AVVKmXisknnOOtM0iM5E0jboozvmyXZSsd0pAQj/4qISCdSVmLVoDXmGzrO5S349uiKUt6U6lpsA9STj+tbtYeIqGrgu3xZJVDs7YjoVnhxwfiP3VmliyFdlj3LVi07l29AhW4dd0pwYyP91OT9cUg3Vx0uJgpXu8s7nVZ/E53z9KnWvIw1GFXZZ0PEdE+IEl9S3HnlYByvnr7V8c1o+pBuU54hB+VpvP4yO30FIMdCFNKny1KRAjHA5wp9z0H/wBcCh0+5y5rvxD429mmkjhKewHtTa1hZc1YFbnSiO0jWj0ta3pEhWf3U+v/ACqI5q2Sol1cnPIGM849celKNruAiTA/KhNzEkKT5LhUE5IwDxzkda0yZUeFzJXlwchoHn7+lMLo9a0PrLNcKtF6lgtazlxG0ORbktO9GXCkqTsVk/KT39eK0f6dXV8vohrW+S2pTqiNx2Dkqyen1pAalS50KZMEuK2iOlKSy4rC1BR/1aT1I9aGmW6EhQ+TAwopJG7nvSz2V1tyVfPvDV+nVE8nEsY6ylSEoQhw7ByN2Op680Qh6ncRjLv8aqw3qb5DcUvEtMqJQn0J60SddudtdbauUZxlTiEuBKuCUHoaLXkEqWI6EaGJWo0BLXj6tkLUENFa1YJASCT78VuTrFafkccyhRTu6ZGP8J7VX0HVKRGt8S0QFRLmyp0OzW3zufSocDB4TgZHHXNa7dcJL89hmGUKfcWEICyMEnj97j86JXm8QfpDJiVrrjLPb1HI8sPtubmyCobTlSBn94DpROBq15na4mRtUT2OCPeqsjzJUdyQhcwNutqDamQThwZ5GRxgYom3LXcXf7CgJkOLOIyAcBOM5SSfrxRvji3xCjER+tS2v9Mpsnb58px303rKsfnWatTONDKnf41U8a8P7SgK5HvUpF1fkJ2KWcChizj8ohFxa16AltWzWy2HgtD6kEcgpVzUq8+I9wdjKZXcpCkEcpU6og/bNVGhx9lCZBkJOTwkK5H2rcJrj5CXArBFSDA9kTv8BUzciIP1V+jtqq0efKtF4gT4Ta/xKKm3UJPQqTg8H1HpSZI8NLy3HVJF7sykt/3gD6tyB0yQUjiulNP+JGnfEixouMOUqz35hAQpxWfLGeShYA/CeyiCKy123fJFvSu22m33chATIYQ6nnjqD/Q1nTi1uOSz56mbkI3CwdzmD/wXX2SZDcW+Wlx2O2HPL81SSvPoSMd6RbmxcrZMdttzjuMSGVbVtrGCKv2fYZPnqdNuYszDow7Bcc2Egdx1HFRNZxLBfrO3Im2aLJucNIb3ulQDqB0+dHTj14pSzEBU8ToyzqyiGHIbEoVxflJ3Z98VFeuJKMJSN3an1qwWK5OKal6dbipSfmXEuoUsDOOEr6/ShF00k5o98T5jcW4Ry4tMdhwKytG3hxQHQDPr1HpSwxnPftLGt1c6gVCX7UhMqS3KbuavLfihISUpQc/MrPc9hULc+TueQU7jkqUoD61pDy3FqT56snjrW9VsLqcqGeOpOaC9m+k8Q7EePaZKk29CSPiR7jqaiu3OI2D5RdUex6Ch8mO6w5sCPpionkLUNy3QCTjb7Um9x+k6tQhU3QKVuSyn/iOa3Iuz45G1P+6MUCWytr/WJAzjGea8AtPVRPvQ/itJmsGHk3VQzlaufepUa/OM/s/xoV+JB6UBjgK/FzUpPl9BTFWQ6HYME9anyI1xEtz2vOtyisp5W0fxpHr7ii0BLwGQnckjkeopPhOrjrS6w4ptaeQpJwRTjZrzDnuJZnrRGkk4D3Rtw/7Xoferam5Lej0YjdWVGx2I7aMvEiw3Jiax+0ZJKVIXylaFcKaX7EZ/nVro09Ffjm2w1b4NwSZtoWrkocHC2Feh4wfUhJ71U0CG40vy1tYKgCU9lDsQatrw8mpdZ/UM50hp1YciPH/UvjofbPQ07rXRmbzjx/mLNq7Iq56LZyg/EWWUUHP4vId5H5KH8a0GyOPWRnKT+xfWkfRQB/pVnW2yBU91LzHlIubao0hvHCHf/wDWCPrWqPp5bcCVGcawptxJIxznkGuKdGU/8Zrx9ZU7lkUFK/ZnPamjUlmUzJiQG2yf1fAZaCR3cUNxH/SVTVG0t8Rc47OzhTqQRj35o0LU25d5N8kICm46lSQCOCsEhofnz9qmvZ6nrM3sGVFrWKiyxI1kawf1Y2d4H78xwAuKP+6MJ+1Vn+rULLpkuFuM180h48nHZCf9o1aF+iO3S4PFbgCBuWt1fRIJypZ9yen2pQvsJtxtLTDRRHZz5TZ6k91r9VH+FN16TzLnCt4gDfZiZcJnxzqAWQywynZHjjo2n1PqT1J7mtIjtONqWdqQnlbizgD6msL/ACoNlRvnOnzFjKGU/wB4v3P+EfWk+VqR2cP2iwhpJ+VpJwkf5mm/jVUjdnn6TU4q816hqZJDe5u2kjPV8jk/7o7fWgKor5eH7UqWpQ2knqc8cn3ryLswsZ80H1G6h0+8tbSEqGPTNIZGYLOyfylqlYWFJDzqpLrs1zc8VELJxncOO1bFzIbyY8aEpxTzwAcSvAG8nACT6fWlIXJS8k5P0Na13JB+Xk5NKfxoUHXvDBYyPzWjIKJbu1SDsJx0xxjisv1kuS5lySt3aAkFaiSEjp1pbTIQ6z5S/KYCNyw6QdzhwMI4/hW1uZGaWCwlzbgA5Vnn1rgyy/W/3/vJhRGyM7FUy4Xn1h1BSW0BOUq9cntRGFLssq8pduLTsOAskrbhDepAx0TvPPOM59TSe5IU6C5FDikoSCvjO36+1Zs3OSlrywCptSgo8dxXWuUns668iEXY8R8hTYqT/ecZ4z1x70TTKQsJWycnPJBqvIkh551KgCEp69qeNL6e1FqQFVpt61NIUltx5SghtBV0ypRAFP0XaGyZNVZm+WHP1hElo2T9zS2WNjC2WwN6gePM9fr1rYlx6G8qNIICx1woKBHsR1rbN05ZbJNXAuGpkS320/P+r2/NbC/TeSAfqKN23/QmO2uGtV1nMrW2sJCENdOFc8kdeO3rTQuVvMaRNnTESLBU26tChz60yQbe29g7c57CvjTujrVHEqLZH5janlBtUiXg7R2UhPIPPXoanRPEKXb2UMMQo8ZopwksITvxnPU5JonPXeoda1HkymW77Z7c43erW1dIjrB8iUgPbnGBn8C0HGU+ihj86aY+sLi/CN1h3P41LCOHUn51s55adSf3k9QT19aTLRbnH4yW766XZTYBbfYSd5bz8yFqVhK049eRTnYtC2+GpF9gl2zxQk5efkBaHOegRj5hj93ms9i1W2n5ZgDUrnQGzNbtxs12bZujcx9lvflTbylLQ256j95IOOoyOvFSoS5vnOpZtzMxp9O5CFAjIHVSHEHGR7ii8Bel3X3oVvsDC44SVSFrbKvNI/wpScN5PPU1LYdszjRs1skm3tuK3qiO7cEnqUrPQn3xVqMB+tsJD4Ck8KyCfp/5gt21aClxXHbraG2JI27FqdBVuz6pHPQ5z+dRnITtznokxpS3bYp5tuU2thPktg9kgjA4HGKw1Fd49nWY96LMfyAAmMkJWsgdCEp4HruJ596Sbz4t3VSlRbWEMR8jaFALI+34R+VDvevHHF4I12seC+BFHVFsRHvNyaj2xLAalLwnjKBk4HX+VQGSVMZX8vFR7jMdly1S5RU44pRUonrms0yAtvG3HtWadgzkiWiqQoBge5KBUc8gGl155Ry3nIB4J7UyyIYcWtQWMYzycULXbkOAryQEnABIqutUkxusgQWnfu5479KnMoS4gKcfA5/DXhBcU6EJKdp4BKuBXjDZDh2u5A6nPU+1BAIkyQfE2IV5SuuQelSWkuBO8JyFDPWtBbijCEHJxySqp8NvcnBcSnjGc80RdyDGfUEAALd59E1MYeZCRkLKsY5IrH4NkEJbKVFXXnmp8a3oABKclPWmaywi7lYz6P1jJtK0RJqFSoWeEn8bXug/0roXQ6rfdo6JdvfS82ojpwpJ9x2Nc5WyI0gghCcE9qfNJXmdYZzcy2ulCwfmT2UPQjvVtj5BHyv4mf8AUsYWglBoztTTUJV3tyFOD+0MhKVK7qA/Cv6joaYn9M+a8t9KCPiWwsjHRQPP8aRfBnxDtGoFNsK2xZ4GFsqPC/dP+VdCMWtDzLboT8vXp69adZh/UPE+eZPxKLCrDUq6BphxqWqR5fLbaik4/eIwP50N1falQraLZHR87mFK/L+g/nVxm2IaSpe0c/0qqfE7Utp0yy9MuDyVPqB8tlPK1fbsK8jc+4Omx7HAA7lJ6jtrNsiuF9aAgftFlRwCf8Ss9vQVQOt/EdhlbkSxFK3ASFSSPlT/ALoP8zTF4kawu+qZjiZKy1D3HDCDx7bvWqunQIjy1HarA6n0rtuSVGkm+9Lw+AD3dmLj8t2c8t2Q6pbjnKlrOSTQ2Sw22VFSiR7UZmRI7CiE7vUZoHLdCeOT161WXXFu2mtp8deINkK2n5CcVHynGFFWe9bXipQxjjNR1ZTwRg1Wm5iZYL0JMbTHACkuEqP7prJySHFJUtpv5UhIIA6D2oduIJOa8gha8KOKmMg61CKNwkt9koCkBCnOh3Dt9K3wWFTX8n5M908VB+GSnnJPGcDmtzL8ljKWjtHXpzTKP3/MHUmBDjVtktIUgKOFcK2nhQ9/WsmWnWHkp+HIA61hBuL6knzG1HjORyM0cglMtO7YMeuatqK6rO16k5ItrIVtIZJwd2FDg+1X0plV58HX73bWoFsjw324Uy3qSFFwqOUvMnqk54IP2qqbXFQhCd5BRjpVjaF1S7pqdERJeffswkJflQflLb2OOUq+Un61ZtjFqgV7IP6wtL8Tr6xBTEkNPJ8vGzpRWOtTa0tI4X3UaZdZWKW3MGpEMpTb7uXH4iksBpO0KwU7Bwkg8YHFLzMYSVcle8nA2jrXax0CJ3RBkuM/IirMhhwpXgpyADkEYPX2qYzDjSwXIv7Ettp3NLXkuKzglHH8KMWTRd8lxlSG7VJLDeNzikYAz9afLL4dwLahqRfXEoeeUAywleOf8Sj7egprQ46aHrs15nOkZKIgAUhbW/jK9rO77qJWfzo5qmdEYZtQfkR8OwW1p3LKgBkjIAzVSsTmAfOkALUnt1xTtJZGu7NZzpe4RHbhbofwr9uccDb6iFE7m93Cxg9Ac1W+m2L8N1Xzroe8yWPim0OoPf8AeS1a0jQ2FW9M59LYTuCUI8tJV/OgMjUgcLiWnlhtYI+Xqfqe9Kl0YuMCW5FucZ+PIQcKQ8kpUMexo1ZdG3GbFF3vMxixWjGfi5pKfMH/AOk3+Jw/QY9698a61ta8QtPpxDdDubfEufsvjboc5cgRVZz1/Zikpq5Mbz5h47c0X8Rb7ZrzfQ/ZviFRI0VmKhx5O1bnlpxvKe2fSkaTJJOArFUnquUBcxXsRm6oNYSIzO3iKkkIGSe4Ga1C6NbtyuKVhKdaO3f09KxXIcVkk1RPmbkRQPeH7hd0KSS3gJPBxQQy3A5lKsYPaopUVHnp6VknPpmlmuZoVawBCTEhtwKCkHcAD9Tmt7jpdSEstIIA5Kf60MSs9M4HtWxtxST8qiDUkfY7kWABknOwleQB2SKkJkkq3JQEj/COlRC7uOXAVHHXoaZNFaE1Zr65ItWlLI/OdUdpWlJCEfVVEDAdkz3HfgSC1NKSCB+dG7ZMlT1pYiRXH3DxsZQVE/YVbEDwZ8PtFJI1XNkaxvzWPMtVpUERI6vR+QflGO4BzWN7uWpY8LybREtmmYH4RGtDIKwD/ifXyo/Sj1i9hyrXY+p6Eg+N1toBt+kNRtIEm4Ro1rZ4JXcJKGf+qSVH8qMxZ+k7a75cvWEd1xPVMKOt78lHANJMy121uUt25TnJThHC33S4SfoakxrpZoOEsM5x6ICc0VbLQez+0r7qK28Dcu3RusNNx5LT1uiXyQ82QUrG1rkfma7N8LPGNm+2xuFOt5bcbSAC698yvrwK/Pew6tUlxK4kVwJPAxnird8P9WXue/Hi29PzSHQ0jHUrOOP4irDGNjnjMh6vgmxSwAGp2brHxJj2CA4oWtLq9hKQh3nNcgeIviBb75cnpNzsl1SpajlTb4VgewKasy4aT1HdUliZqmAlSVKbIDilYWPxJyBgkd6VZXg0/IX+01jDKlZOAHM8de1XK4FxHXUR9LxHq+Z0LH6hT/sJzzeJmmpTqwi4XOJk/wCujhYH12mgDlhjS9yrZqS3vHPCHVqaUfsoYq5tVeEd7g3R63NmPKSjGVKUlIORnorB70vnwSvT5yqNbmvf4ptP9a7Z6NfrkGn0TB9Ny7aw60tr7GU3d9MX2IC89b3vJ/8AWtnzEf8ASTml15hgEtrJUM88YNdIQvA7VMZYVCucWOTz8k5OD9RnB+lBNfeE93stvbu2o7VFmRXVFHxcFSUrCh1BKeCRkHBFV2RgXULybWpZPg34687UKj8ROeJccZ2IBAzkZ4oeWygBahkZ6Zp7uukHHEqmaflC5NpGVsqTtkNj0KT1+1J8hwAqSU7Vg4UCnBT9ap2UeZ1R1IGxJH4gMcY9a95JSeoP06fnWSuvTA968FKVwonYewoUMo1NzICSNyyCODj0opBBWNvBBVjOOaDoODnB9qJQXlNH5QAeKcxmHgycZGY2EpbAAzxmjVosE190BkFasEgDjgDJNAoTr75bSkZIPA70/aUeuzk5hmBHUt+SAyhPlhRUSR+EHv71osdUJBboSLFgPl8yTp6xXAycKClJP7oGRV4aUtWnNE6dY1fd4Hx12lOr+AYkMEx2kp48xWeHOTwAO3NOdtsll8L5se5a2jSLjflxkLLEaOAzGCk42OZwFK25BSKrzX19Xqac2TIc8pKVfCsKbLbcdBV0SgcAf1ogvOV8tX/x/X6/gIYfyxs/1fSSZku86pcD8y9xltNndvQSpKc87QMYGPQYrSu7WpiVCtzZ+KmNEttqKNiwSeeE8/mRQaTZLlGajrZdedZWymQFhYSnHPG0d8g8H0pbXBvQkuyBdY8TzCQdvClZ688DH3ptrWQBVWB+Js73LaXdLfbZrjq7iWYcJIQ2grCW1Kxkgnk7ieST9BSrdte6fi3Fi6TbzJkyJKQErbR8jCORhIVzgc896VblbZ0yMiXd23WbZDjlbA3pKn15+Zak5ztH+WOtJE64WxM5LsmDJkDcF/EeePKIA4ACRjHtStuWVPQ/We5Mx6MpUylBRIWRuPI6VtamBtSVodIUOQoHBB9c0CdlFS8A8Zr4mRWQqzTX4lcqa8Sz4fi/qaPDTEnot938kf2Z25Rg+7HI6bVnk/RWRStetT3S/S1z71cXpchX7zis4HokdAPYUuCUTnJHTvWovqV1JxxTdnrFrpwJjDW2MvEnqTJcvOcGhbjhUSc8VksqUeMkHt6Vm20R8xJGfXiqa65rTqQA1NGOOfrWSG1ufhQT7gVuKm8H5UpOcdM/wrUfMwFHdtzxxilyNSQM8lon8RwPU9KywAMpX2rEPbTgpPt7V9QlxaiUoUoZz8or2t+J2fUkkjFSG2XepAGPU1kyopypUcqOe5/ypr0rZU3qcy05GShtTiWwD++snv7AZJqfSKWaCYxl8IPBx7XUoXS/vqh2VgF1xRVs3tp5Uoq/cQB1V17Dk10np/ybhaFaf0JANk0u2PLW42nyXpw9VqHzIbPZtJ3KHKjSm+gIjR9IMYjW9ptqTcin5StOMtME+gHzn1KuegqDqbxTlsQ0Wy0MmJDQPLS40ghJA7A9/rV56ZiVKn8Vl+/gQ1Nir5h7Vd50tpJkQmEtOOI/A2lIwk+yOg+pyapTW+qL7Ll+TIbMVh35kqSd3mI9UnoR7Cj8uM1qMhnTsZ2U87y5IeJAa9So+vsM16c1pfQ8FP8ApJck3B3PmIh7Qr5z3Sk9Pqacyctr+l+VZG682RRRp+NNirXaGrlPkE8PFvDWOO5+/FG0aGuDkBhu7yokMsgrbeKxgtdSg+46j7il+7+Ll9mrLVjZTb2VDYChIUtSR0BHQfYUrrmXe5r82ZLeeJ6lxwn/AO1VgKL47iZUnzLbgq07b4vkzNX73EFJCWcEfKcc49v5VYvhlqDS8G/24WuTIekB9pTe4YG7cM5H2rnCDFUnaSvnuMVbXgfB+M1tBAypMZLkhef9lPH8SKsvT7f5ygiIZGKlvyP49/tOum/EOwW11TJtt2bdRKdU+60+AyCon5h8hKev3rG269s05uQ9PlX9+Q26tLDkVKVN+WfUlGQemaqTXt5vVqvabfFvK4UO6tNrcBWQ2SPlKlYB9KM+HdxuTNtcab8SIdsbL7mWlhSsngbxx0P58VqXyWJIH+8zvqVGT6ZY9aWsFB0Oz49oW1fr23xnozzDt9jpeWTJfdQgqUAAMJyMEj69MUH094gJn6sTAjrvN1hPtuIaZCB5+/YcHa31we3THND/ABTU/JtUNpzXzN1QySpDAQQEfIPbv+H7UmeHExuBrG3SpF5lW1tD6d0qKkKcbB4yAo4x65qg9c9UyKKGVTrr841gZWW1XxPjP/8AppdOl9VypNpjOSLReZj6JfkvONOEIdBJAQDkfMCRxjt1FT/FSO474YXZmRbn4pYuUd5LMhzetKVx+DuyeCUkjk4zikdyRbLVAubR1lNCIt1S4wzFVzIQFj9skbfmOMnAIqyL8u2Xzw91Gm1TZdyShqHIK5iTv4K0gYwOACO3FfNbvWMh7AWckEg+/wCH1gcjMynQF7GI39TOH73GUiSZUN1bLzZJStBwof5iorbNm12FWq8pagX9I/ss9Iw1IPZDo9+m7qO9FNSR3Y0lwlWHSo/IAcild5pTyw62ny5LZ3J4xk1tPiC4Bh0f7zaYLkIAfEWrraJ9omu2u6RPhpUdRStKxg/n3B7GohZTjgc9Per6naXT4m+HkW/NoQbraf2Div3nG/3Qfvx+VVU3bGk5Q435akkgjIyDTSYXxhyEsrENej7GLzAbSrDrfA7iprIZVyCoehPQUUctrYPI4x6Vki3sM4HlLBzz8p4phMNl6kNzbbNm0ELBPqDTnpfUM6x3KFMjSS2uM8lba8/gIIOfYUvw4cZSQSnIxjOKKMRGVAJwdoxxmrVKG4a1JfjOqNQeLNn1XdzB1jbZcNyU0wtyW1J80KVj+8QhXASQegNKmoNL3BTrkzSy418gsqCW3UZcdHGcFs/MPsCPeqrbvrqZyGBHQ+yhKUJQvkjAxweoqzfB2JLuWq4irfcpEFSCpaClYSoqCSQgKyB8x459anTj1V4gcfKVH46khzts4j3gaVeNSWe2+Rc1tOxZqBhsvHc2B0ICTlJ9qGM3XT9ujOzXGpLj7hHkl1G9tCh6nOT9PpTr4n6eusm/zpc6HFhkrBU2kpSE8DjA4J7nHvVcTINpgoWJbjkxRyEtsrKEJ9ySM/kKUXIbiCSDDWYoB8T7ctRz7ogzHnlqZBwVsL3hpPu2fmSnvgcUvM21bb7lzlzhGh78KdWyQ28D02Y/Ef8AhHvUlFzj259uTZ7WGHkcqU8sunPsDxj61pmamN6lKdvCXY0hwYVKZO5C8D99o/KR/u4oT2LafmPc4Kis5vS04r5gOtbksLOB60QTDPVSCD7mtwi4PTn1xWPFcpPiQSWVA19CE8dT60RdjnHTp6ioLgcSr8IHvivceMmr7mSUoRwRg+nesXlMISAcAnjJOcVgUPLWMqJyOdx6VJTB8xISFYPfCckmvaJniQO9yOqUylG1pCT2C8Y/jWlSn1pwlGQOnNFE25hpIC2irPdXJrYllYIwnGOmBk4r3wifMiHA8QH5D5O5TZHPVRxU6KiQ6rb5nA9Ek0RSwB8ywM9ysZqQ0psjaSOPQ11aQPecayamUFISRgnPUpAJp+0Q5CbvdqiqxkPbVYPdWAf+0aTE/DIyU7c44x1rG33Z+3XgS/wqadS6PYHBoeQvQB8TiDn2JfPiJcVx7zLtERza5JeW68c/ug4SOO2AKVosC+OS2IEWaGkvH59ju4BIGSSD7e1Erw7e73dW9WacW2EXCKh1a1KSEoWnhafm4yFc496y0kibOnTp1zWl2UhSWytO3AGOxHFX62C0AjxJ7IE3au1LH0BYkRrbhVwlk+UAQAnspxQHX296pmS3LuUlc66SVyH3juUpSs5P1o/rOY5M1VcHnlk+Q58O0COEpTxx6f8AOhrsSfGaDz8N1tvj5in5fbmlbWLk/QTwPUlacuMOyS0SJFoZlhCipJJ2rGRjGehHsR9KnRYk3VbzbcBuAJbYKUxkgNOupzxgnhZx96Dsx5b5CWIchwnpsaUf5CjUDRmqp6h8Npa8rUeimoi/6ihrvx7SB15mtVtmW6UYdziPwngcbXUFJz757VcfgNB/Vq7pfrglTTRbTEaWRnKtwKsfkKkaJZ8QBETZdd6Al3m1DgPT2EoeZT67lH5gPz96WNZ6uumiNQPMaajw27QgJaMEq3eWocZweRkd+aK1tmLqyjz+MEgWxuLS4/EawP6kssS62dHnuW3zPO2kZ8ogEH3we1ffClm9SI2IOh7ddPhFqcW5IT8ygQDg5PIHsO9aPArVupNew5dkNutFviPBKnZzqiFoQk5UEZPfHp2p4VpHRMa8TnH9QPsslZUwG2znafU+/PFWOHn5LYz5FyElT/pG/wBof1D0ceqgOzBd6Gz0OoJ8Sk35uwbLhoe021re2nzGUDzEkp+UZB7gZ6darOwIeFyjOMsMhTbqSDtA5zxk1dD+lvDyXHkp/wBIZq1+Wr4crGUqX+7uGOK06P8AD/RLypadQasagOJbzG2oyla/RXGQKyvq3qt2SpBqcD/6mU2b6dR6NUKg4Yn6bMYW7VqwXfVrbWnLOlx5Db8gqWSmPlG5JbOBuyATyMZpsni8OWC9KvDMMLdtKloMYqIVseQo5J5P4uMcY4FRhp/wuE5DzmuYi2CwhtxsyXtylBJBO7GcfhIHTqK2XK6+FumrNKNv1hEedctsiM62FuLU6pSQEhIIwMKBJ7dK+a3u4I0p2Nf6SPH3+0zZsNq8FB8zkHxGsqg6u5RQFrJK+D1T9qq2TFnh0SHY6W0pwc5xkevJzV5PJRdYMlSFJUhD60Jz6EZqr5GnA/vLEhCnd5ShkAlSueB9a+v+ng2Uhj9JvvS62esSzfAq1mXp+9NkEsvOlKAPUoz/ADqtfEmwpsuqS6lrY3cGhJ27cYXkpX9PmBP3rrfwO8Ipll0lEXLYKENpVMkrKeCvGdv2GBVDfpAwGWr3Zlg4MiG9Jxj9xb6tn5gE1f4VqtYKhNZm4oqw0J8iU95YyDxxW3Z64rb5AJ68GtgZCgcHBFXaJ7SkM0oSlOAkYxUxhaeMGo+zaKzU2ppW1Sk5GOUqyOaMFAGjOgQzGWkqSsZ3Yx9qtnwtmTrVcY9wtTCQ+wpLhK0hYJB64NVNZGW33G071eYV4xj5cev1rsX9G/R+n13BMe8SWWg80QUqCStzuEpJ4BPrVd6k2Vj4j20V8hLbAoXlzb2lh27TGnfETRNwu+pLPEgSYrW4So6dpW5g/KpBOCT6iuRvEDTrMKc61EjuHBOMIPSus/F/W1ugaYXpa2WAQUNucLKyHkqHrjgk+tcfaqnzZMkgSnSoZx+0ORWL9NwchScjIBUE9LvccyDsHQiHL8thZLoUDg5+tC3FkFtxcVb7CidgUkgEjryOaZZM64qGHViQk/iQ+hK0H/nQ9yZc0gphtxo4Gf8A0dlKVfnya0AK70DK3g24FTofwOYTue8Vb6+e4YsOB/1l0TsXhj4PawmGwaY17fGLzIQoQVXSC2zGeex8ralJUSnd0B9arNsHJIIAHrUluUtJQttXlqbIUlSeDkdOarUNRPazBtXaBtXO/wAv+IP1DYbppq7SrDfYLsSbCcLTzLgwpKh/SgchgElRH2rpXUUIeMfg9L1/qaN+r7/pNCI4uzo2NXhnoGif3nk9iOo61zu8gbSTgk8etAvxuB68e0YxMg3L35HRgsNkKJIx71IYJSQrKs5+1fFDKuAce9bUIHGRShGo4TNu7jOCe2BWBcKVYLYSPc8mtgCzjZgVuQ3xyvP2rshvUjrQ4vqAAf8Aa/5VHbjPlxRA6Ht0x9aKBAIANbA2CPavcdz3KQWbetatzisdhg1jCjokPlajuMZRbdHct54V9ulFAkJHH8agQEOt3Jx2MsIcSoqSrGR7gjuDUHrDahEc9ywbMqRpmJ+r7zEVNsMspdBTypg9lp/kRTlppiOxM3xG44iXJI+H+FUtwEpP72ehI/lVe2zWwt0ddumRiqIRlbGcrZJ6lsn8SD6dRQqNriZpSaZun5DciA6rc5FWTsP0HVJqdV/8Mde0IvKwaMYPEy23GxXx1wLcEK5DeAR8pX+8k++eaCSdV3OcwyxhlgR1hbamkkKBAwOasW3eJvh74j2v9Q6mcFvfcPBe+XavsULHAx2zSlqjwyv+nQZluSm7W0nKJMU78A9lBPQ4o7Wq55Vme46GjIMfX2t4Y/suq7kzjpsexRiP4xeJ0VOV+IM9IHZRDh/lS+dHXw2z9aNoaWjr5aXMrOBk4Hc+3WvlpuVo0+4JTlqFzuSDlKJaSmOwrtlHVwj3wKkpfetzhC66G5aWn9TeMeoLeq8z9RriWZI5kzo7YLvrsTgZ+pOKWRYWvEu7TIsO8okz4DW9CwnG9vdgpJ74z1pSv2rdRasfS5qC7vvtjADSTtbQn0SgcDFH/CC8s2bxLtaygNRJijCUnPRKxgZ++KaxhXbeqWdgnUC6siF18y19D6Ri+FdmVqXVc9tCX324jKlpUpDalZJUQOegqwrlO1zc7X+ufDjWDF4jpTuXEihsuAdfkyMn/dODSb+kxcBabXpWwN7PMUt6e4hXII4QkEenWqVt16m2O4C46cuEm2uH5h5DpSUn046j61obclMFjjU9KP8ANwmFZbdSGYyz3fGjXKHlxntTS47zZ2raeaDSkkdjgVrV4s6yfOHNSTFfR3ilm6+IDOr2QnXFsakTUp2ou0NAakj08wfhdH1wfehNntFzubjq4PzxmV7S+sbAOMjI6iq+7NvPSncaKM/kmPsbXN4VLEyRLckLxg+aonIqPetVTbq8ncn9orCQEd+elA7ZarzJmG3Rbc+4+k4PHH59MV0D4Ofozayvspu5PWjJcA2yH9zaGCf8IP4zWVyzWH+LkMFH4ztPpaM3IDZiPBtz9ps6ImfMfcGSlIJK3Fdh6+ldAfo6fonT9QT2NZ6vtioUNBCmWinBUf8AFg966J8Kf0XdH6MLN51GE3e5Njclb6Alpo98J/qafr9raK0y9atJKYWWRsfmrwmLEH16KV/silh6wuSfhYvj6y7xa/gHjWNn9hEfxPNjsmnVaHsaWYiPhlLmyRgCHFA+daj6kcAdya/MHxx1UNS+IM+dHZLUNpDcaE0f9XHQnDY+uOT7muvvHzXjsyI/o/TrjzjEh0KnS3P72asHqr0QOya4a8RpcYauntR17kNbGlHrlYSAr+Naj0Wr4HznyY7nIwxxy+sAGW6k5BOBxit7U4rBzwe3NB3JiQeMViJZUc7hV8t+j5lJx1DKpYAJOeOmO5rV+skHCFfKfc1CQ6hYwrHPHPesHWWHhgpOB0Oehovxn8ieA1GuwXBhEppbriw2D8xRgkV1Z+jvqfQD05EHWXnhSlD4aQ2+Q3nslwDt7jmuMYx+FAWyBng9Kc9J6yftlxalICGdhG5G3KSO/BqxbPR8F8a0leQ8jz+scx7OLgGd9eLWgtWa+lI/Uz8R2M2ynyW2lfIccABXOTj1Irl/UGi7xbJjkYtuIfG5DiSjkHPIFNvhV+kHcdP6jEpuc2GilQAeQVIxjunNPMr9Kb45KXJWnLE5cGHFLakKhJKyT654P5ViqfTc/wCL8KpwyAdHeiN/XzLe2xAvI9yirb4R6xv6kN2yzS3kOr2BYaVt3e6sYqJqHwl1TpZUlV1sz/lxXCy44EnYlfsoVauoP0jfEN8CPFuDsJhKi4GoYS2hJPUhKKL2L9Ip/UNrFg19FZu8Rbg3/FpIVjGNwUnB3CkMnE9QxnDIwJ+nfj8CYKu2ph2OvvOIovh1ryVgx9F3twYxhMFz/Kn/AEj4ORNOwDrrxpTJs1jjq/s9sI2zbm4P9WhJ5SnPVRpYk+Pni2//AHniJeAD2Q/sH8KV9Qa1vuqHUv3+/S7jIQNqXJTxcIHoCTxTqilO1/efMOGVd02gPw3uMvij4o3HXrrUZLKLZY7ePLt1ojcMR0euP3l+qjzmqykP7vlR29KwlTnCT8+RnFQluqPOQD9aUyLuZ3LHHxhUoUTcFqwQeQO/pWxte4Z9KgheMjj61tbd4wKSLgGMMIQQpPGa2B1PTFQkKUrityMg9zXQ24MrJe9J6CtyVD6faoiVdq3NJWedxx6VMGRI1NxWkYORQCDeEsXx5Ly9qHHMAnselHVNoCAdoOPWkObhb72E8pcV+WaDe3DRhqFDbEe720h5kq/eSNySDz9jSa64rcUqJ+o4P3rZCvr6GfhZKi4lIwhR6itD7wcXuHOe9LWOH7EZqUp0Z88txzlCg57Dg0YsWtNWaXdH6nvcuHt/1e87P+ieKB59KkMy5DZ/EFgn8LidwP50HZHiH1uWZb/Hq+JCWr1ZoM4Aj9o2PJc49COKns658JbzlV3sdygOrIKnEHzfc5V1JPrVVCTCdP7e2JB9WVlP8DkVtDVnUBslSmT6LbCgPyqYyrF954Uq0tpNr8I7iQqBrxcfO3KZDRBHr/SpcTRWnW3Wpts8Q7Wt5jDzQKwnLqVZSD6cDrVMrYjIGWrk0v2KCDX0TPKISVNr9xRUzbNhl9p04y+DOrvFZux+JF+jXc6ztMZES3RorWZCSkLAJdJH+8eKUY+h9DsKAneIcNQGMhnnGR/Q1R8MvSVfIltJ7buAaLqjTogB+PiJOM8Ek/wqeR6tfYxckbMLRhrWoVR0JeMCzeFEXC/1o9NcTjdhpSk9OeuO/NPNhuPh7HKHUw31KSjZ5iiEbkehx1rlti6S2gfMvLoOMgNNEkn05qQq928OpMg3SY3sIUl1/wAsBfrhPaq+7JzLhpbCB+EaSpU8id2aS8W/CzSykq3WxDiVAYCQtZHTg8mrks/6WsBEJtvS2mtzKT5ap00iNGQfUrVz07AV+YNt8RLjbovwlogQoqgpCg8hgF3ck5B3qyR9qNWi9ah1BKQmZc3Xd6wdi3SUk+uOlVJ9EW5viXuWP4mOV3bHHU/R1X6SjWppqoEi6uX53GBCt5UxCSvOMLX+N0D2wDTkxbtW6mt7Uq4ykQgyUqYjMNhLDST2CB39zzXLH6NsOHDvSXJLwcUtG4rIwgc8gk1f/i1+kn4feEWn1GXJbn3MpPw0FpXzOK7E+ifep1Fq7xTir+cfq0g5mVz+kPcdP+FWnXJz6/Oucjc3GQ4R5jrpH/ZHUmuBr68/+sHlyFKU46fNUo9yrkmnvWGv9WeNOqpetNUvkstHDbSMhpoE/Iygfz+5qt9RPEXiS2X/ADditm76Dt7VvsdbMXGDuezA5jm5QT4kN2QEkk96xRLG4EGorqgvitCtwJweldXIcmVVgEPMyxjPesnpPloJKiQew6UvNSXQDtHIr78S+dwUo4+ucU8MvQgDDDl0CUhPmkEDOKkwL0yqQPiQojacFJ5zjilOQ5uVkq+btnvWDUpxpQWlxSSOMg0ndns21kwdHcumwOsFHxMefICmmlOugtpUE8cY55oWvWLzTp2PlYz0quYt4ksBSEvHav8AEk9DW1EhUkFUV39p/wCqUeSPb1pHGyMmmwsrmF+MePEyw29UhSg556kknGBxRqJreRGbCDIKiem7Chj3zVPpuT4VtVwocbT2qY3d3Snyz+Lvmnq8sveLSdGDDdaiwZjyv3vvX34jjlYPtUFTgBwFE1835PJqgFv1lNw/CTDJB59KwK81GBPcCs0uAHpmvfE3O8SJJSSoY6Gt7TQ+9RmnUkFJ6jrUuOtIO3OTXV7kDJbaQO1bU8ng1rTW1CB1ooEETNg2jqOp9K3oRx6Y9KwRnIrZvCSAe9EEGTM8dvWq6mKWiY8lWQoOKz+dWKhST0NJmqbeY08y0t4afOT/AL3eg5IJAIjGMdNr6wQcK5SMeor6hwp4zWAx2r7SJjs3ocBOCea3BeKhZrIOKT0NcBnQZOQsZya3B1j94UOD5xhSQa++a2r1FeOjJq+pKckA/I1+9146Ue01AckvITBgfEuKPK1jCQaAMW+dJbVJaYIbTyVq+UfmaMWy+SbGtAgyEuJABOegV3qJ7UhZJdk9zsvwn8NrRedITJmv/D9Eq2ttYMyC4A8xxwvHf7VT2t7RZrNdptrgSkS40TC4z5QErcZUeAr3FWB+jt+l8bFBc8Odf2xl2x3JJaEpkAOx1EYB+lU34n22/p1ZdblbLmi8wkPqSiREUFnyxyncgcjAqsOI5U8j2TLeq9VHUAXVTbXKAEtnpQZLoCvXPFQX781IWfinn1lJzt24wfvWP64jNcsQN6uxcX/SnqKWrXR7grshGO/EY7ZElzJbcaLGLrqyEBKBn8z0FPNsttvtrjcrUeoIdnYQMqTu854kE8BCe5qpl6qvRR5MeSIrZ6pYG0n71hGg3KeS9tWrpudcVgDPqTTIpezydCRS8D+kbl9Sv0h42nof6v8AD2E+p4I2G4zyCQfVtofKD9c0q2S16i8Q5z2otRXVxEQuf2m4ylFRWf8AA2Oq1egFCdE6OF0uLcSFbV36ZnHlJJRFbPYrX1UM9q628PPCFiyMx7/rF9u43KOkfCxW2wmJD9kI6Z96tMBMeqwAkSyxKbMltt4ld3fSDWnNJR5XwDkRjGIkdY/aYJwXXD3cV6dhVEasbKrzKfSU4K8BABBAHGSDXXXjzL8nR7s4rabLakpaChkbifT2FcYTZDkqQ7Idc3rcWVFXTJz/AAq2zMuvJ0tfgQnq3GsBFmjJPHFfVIB4yc1ilRR0wfYitiHW8qKhj0HUUvXpepQO25j5SA3lKvmzyMdBWsoWlJIIJI/Othdyfwc9sc1rcfzu8tQJT8xBGMUYsoHciDBcoOKcBXwTwAO1ahuyEc5qYpxK3MuJVgA4CRjcahhagpTiSQc4+bnNVlug3U5vUzypI+YEVtQ+sJ2AgDIVnvmonmFR5NZhXrQOejsTu4SRPakJ8q4NleOEvI/vE/X/ABCsXmXGAHEOeYyro6g9fY+hqCVAVIiSVsqJR8wP4knkKFNV3Bun/We3APzccHmvp39Sk8e1er1VfGV3tNg3ngNnOM19bQ53QrmvV6uhRuc3NwQ5neG1HPB4qZGZdB5SfX6V6vUZVEGxhJJwkHFbkEEZr1eowgGm5B4rbtykgnFer1SkJ9Q1juST3ziod3tTc6ItO0qcSMoBVjmvV6uONr3JIdNK/Wlbay2sFKknBB65r6DmvV6qw9NqWfsDPtfCcV6vV6enzqTmrm/R08NNEasvMrU/ihdTB0vY2VSpAB+Z8pGQ2PqRivV6lcxitR0YWn+sRI8QtV23U2pJkjTsD9X2VLyhBi5/A1n5c++KXWnUJI3HFer1MIoVQB9JxieRhCDdG4j6Hw0lwtnISehrZEvd0t8z9Y264ONPFRWQngdenuK9XqIFEIGJlhvabheJ2jJerLRFRGv9mTvntNJwmS13cwOhFVy3GZSAVrWr6cZr1eqVXQI/GFsUHTe8kNOojjLMdtJHdQ3H+NSokqS9JQVoMgAgqbVnar2OO1er1GJKqSJJPadi+CGmFW+0RXHm2fnQFhLeMc88EdQPer4S3FQ0lx9agEp5HSvV6vnj5l4yWAYianGPFOvpOX/0kPE633QStMWOM28mKoNypJUP2aj+6gdz6mucHHOuf4V6vV9I9OQLjA/WZ/MsZ7CTNYyazHGM16vVYrETPKOMlPXFDZTwB25B98dK9Xqhf0JwSGp5w4SHVkduelfcqKMEnGa9XqQbucnwJ5zWWFdBXq9UQJ6bGmVqX0rc6gJXlKvyGMV6vUZQAskJ/9k=" style="position:absolute;inset:0;width:100%;height:100%;object-fit:contain;z-index:0;" alt="izgara"><span class="mode-lbl" style="position:relative;z-index:2;text-shadow:0 1px 3px rgba(0,0,0,1),0 0 6px rgba(0,0,0,.9);">ANALIZ</span><span class="mode-desc" style="position:relative;z-index:2;text-shadow:0 1px 3px rgba(0,0,0,1),0 0 6px rgba(0,0,0,.9);color:rgba(255,255,255,.85);">Yer Altı Tarama</span></button>
      <button class="btn-mode btn-sonar" style="border:none;box-shadow:none;" onclick="goPage('sonar')"><img src="data:image/jpeg;base64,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" style="position:absolute;inset:0;width:100%;height:100%;object-fit:cover;z-index:0;" alt="sonar"><span class="mode-lbl" style="position:relative;z-index:2;text-shadow:0 1px 3px rgba(0,0,0,1),0 0 6px rgba(0,0,0,.9);">SONAR</span><span class="mode-desc" style="position:relative;z-index:2;text-shadow:0 1px 3px rgba(0,0,0,1),0 0 6px rgba(0,0,0,.9);color:rgba(255,255,255,.85);">Sinyal Tarama</span></button>
    </div>
    <div class="conn-band">
      <div class="cdot y" id="mnDot"></div>
      <span class="c-txt" id="mnTxt">BAĞLANIYOR...</span>
      <span class="c-raw">192.168.4.1</span>
    </div>
    <a class="mn-ota" href="/update" target="_blank" rel="noopener" style="display:block;text-align:center;text-decoration:none;box-sizing:border-box;">↻ YAZILIM GÜNCELLE</a>
  </div>
</div>

<!-- İYONİK — Dedsis Stili -->
<div class="screen" id="s-ionic">
  <div class="dedsis-wrap">
    <!-- Üst bar -->
    <div class="ded-topbar">
      <button class="ded-snd" onclick="goBack()" title="Menu" style="font-size:17px;line-height:1">⌂</button><span class="ded-title">LRL</span>
      <button class="ded-snd" id="sndTgl" onclick="toggleSnd()">🔊</button>
    </div>
    <!-- Ana alan: üçgen + grafik -->
    <div class="ded-main">
      <!-- Ters üçgen canvas -->
      <div class="ded-tri-wrap">
        <canvas id="ionicTriangle"></canvas>
        <div class="ded-volt-lbl" id="ionVolt">0.00V</div>
      </div>
      <!-- Sinyal grafiği -->
      <div class="ded-graph-wrap">
        <canvas id="ionicGraph"></canvas>
        <div class="ded-graph-lbl">Signal Strength Time Graph</div>
      </div>
    </div>
    <!-- Alt kontrol -->
    <div class="ded-bottom">
      <!-- Sol: THRES -->
      <div class="ded-ctrl-grp">
        <div class="ded-ctrl-lbl">THRES</div>
        <button class="ded-arrow-btn up" onclick="chThresh(1)">▲</button>
        <div class="ded-ctrl-val" id="threshVal">5</div>
        <button class="ded-arrow-btn dn" onclick="chThresh(-1)">▼</button>
      </div>
      <!-- Orta: logo + voltaj + butonlar -->
      <div class="ded-center">
        <div class="ded-logo-circle">BT</div>
        <div class="ded-batt-row" style="display:none">
          <div class="ded-batt-icon">
            <div class="ded-batt-body"><div class="ded-batt-fill" id="battFill" style="width:70%"></div></div>
            <div class="ded-batt-tip"></div>
          </div>
          <div class="ded-vval" id="ionLvl">0.0V</div>
        </div>
        <div style="font-family:Orbitron,monospace;font-size:8px;color:rgba(255,255,255,.25)" id="ionAdc">––</div>
      </div>
      <!-- Sağ: GAIN -->
      <div class="ded-ctrl-grp">
        <div class="ded-ctrl-lbl">GAIN</div>
        <button class="ded-arrow-btn up" onclick="chSens(1)">▲</button>
        <div class="ded-ctrl-val" id="sensVal">20</div>
        <button class="ded-arrow-btn dn" onclick="chSens(-1)">▼</button>
      </div>
    </div>
    <!-- Ses Modları + Geri -->
    <div style="display:flex;gap:4px;padding:4px 8px;flex-shrink:0;">
      <button id="smb0" onclick="setSndM(0)" style="flex:1;padding:5px 2px;border:1px solid #ff6a00;background:rgba(255,106,0,.1);border-radius:8px;color:#ff6a00;font-size:9px;font-weight:700;cursor:pointer;">🔔 KLASİK</button>
      <button id="smb1" onclick="setSndM(1)" style="flex:1;padding:5px 2px;border:1px solid #1a1a1a;background:#0f0f0f;border-radius:8px;color:#666;font-size:9px;font-weight:700;cursor:pointer;">🎯 RADAR</button>
      <button id="smb2" onclick="setSndM(2)" style="flex:1;padding:5px 2px;border:1px solid #1a1a1a;background:#0f0f0f;border-radius:8px;color:#666;font-size:9px;font-weight:700;cursor:pointer;">💣 BOMBA</button>
      <button id="smb3" onclick="setSndM(3)" style="flex:1;padding:5px 2px;border:1px solid #1a1a1a;background:#0f0f0f;border-radius:8px;color:#666;font-size:9px;font-weight:700;cursor:pointer;">🎵 MELODİ</button>
      <button onclick="goBack()" style="flex:0 0 auto;padding:6px 14px;border:1px solid #3d9eff;background:linear-gradient(135deg,#2a5fe8,#3d7eff);border-radius:10px;color:#fff;font-family:'Orbitron',monospace;font-size:10px;font-weight:700;letter-spacing:.5px;cursor:pointer;">↩ GERİ</button>
    </div>
    <!-- Bağlantı -->
    <div class="ded-conn">
      <div class="cdot y" id="iDot"></div>
      <span class="c-txt" id="iTxt">BEKLENIYOR</span>
      <span class="c-raw" id="iRaw">–</span>
    </div>
  </div>
</div>

<!-- FREKANS -->
<div class="screen" id="s-freq">
  <div class="card">
    <div id="freqListView">
    <div class="ph">
      <div><div class="ph-t cb">FREKANS</div><div class="ph-s">METAL REZONANS</div></div>
    </div>
    <div class="freq-box" id="freqBox">
      <div class="freq-name" id="freqName">GUMUS</div>
      <div class="freq-hz"><span id="freqHz">8700</span><span class="freq-unit">Hz</span></div>
      <div class="freq-bar"><div class="freq-prog" id="freqProg"></div></div>
    </div>
    <div class="dalga-row">
      <span class="dalga-lbl">DALGA</span>
      <button class="dalga-seg on" id="dalgaKare" onclick="setDalga(0)">⎍ KARE</button>
      <button class="dalga-seg" id="dalgaSinus" onclick="setDalga(1)">∿ SİNÜS</button>
    </div>
    <div class="tab-row">
      <button class="btn-tab active" id="tabL" onclick="switchTab('list')">📋 METAL LİSTESİ</button>
      <button class="btn-tab" id="tabM" onclick="switchTab('manuel')">✌️ MANUEL</button>
    </div>
    <div class="tab-c active" id="tabList"><div class="metal-list" id="metalList"></div></div>
    <div class="tab-c" id="tabManuel">
      <div class="manuel-sec">
        <div class="man-lbl">FREKANS GİR (Hz)</div>
        <div class="man-disp" id="manDisp"><span>100 – 50000 Hz</span></div>
        <div class="numpad">
          <button class="btn-num" onclick="nPad(1)">1</button><button class="btn-num" onclick="nPad(2)">2</button><button class="btn-num" onclick="nPad(3)">3</button>
          <button class="btn-num" onclick="nPad(4)">4</button><button class="btn-num" onclick="nPad(5)">5</button><button class="btn-num" onclick="nPad(6)">6</button>
          <button class="btn-num" onclick="nPad(7)">7</button><button class="btn-num" onclick="nPad(8)">8</button><button class="btn-num" onclick="nPad(9)">9</button>
          <button class="btn-num btn-zero" onclick="nPad(0)">0</button><button class="btn-num btn-del" onclick="nDel()">⌫</button>
        </div>
        <button class="btn-num btn-send" onclick="manSend()">GÖNDER ▶</button>
        <div class="man-range">100 Hz – 50000 Hz</div>
      </div>
    </div>
    <div class="stat-row"><div class="sdot" id="fDot"></div><span class="s-txt" id="fTxt">TRANSMITTING</span></div>
    <button class="btn-geri" onclick="goBack()">↩ GERİ</button>
    </div>
    <div id="freqDialView" class="hidden">
      <div class="ph">
        <div class="back-bar"><button class="btn-bk" onclick="backToFreqList()">↩</button></div>
        <div><div class="ph-t cb">YAYIN AKTİF</div><div class="ph-s">TRANSMITTING</div></div>
        <button class="btn-bk" id="fdSndTgl" onclick="toggleFdSnd()" style="margin-left:auto">🔊</button>
      </div>
      <div class="fdial-name" id="fdName">ALTIN</div>
      <div class="fdial-sub">METAL REZONANS FREKANSI</div>
      <div class="fdial-wrap"><canvas id="freqDialCv"></canvas>
        <div class="fdial-center"><div class="fdial-hz"><span id="fdHz">5100</span><span class="fdial-u">Hz</span></div></div>
      </div>
      <div class="dalga-row" style="margin:6px 14px 0;">
        <span class="dalga-lbl">DALGA</span>
        <button class="dalga-seg on" id="dalgaKare2" onclick="setDalga(0)">⎍ KARE</button>
        <button class="dalga-seg" id="dalgaSinus2" onclick="setDalga(1)">∿ SİNÜS</button>
      </div>
      <div class="fdial-stat"><div class="sdot" id="fdDot"></div><span class="s-txt" id="fdTxt">FREKANS YAYINDA</span></div>
      <button class="fdial-back" onclick="backToFreqList()">↩ GERİ · METAL LİSTESİ</button>
    </div>
  </div>
</div>

<!-- IZGARA TARAMA -->
<div class="screen" id="s-data">
  <div class="card data-card">
    <div class="ph">
      <div class="back-bar"><button class="btn-bk" onclick="goBack()">↩</button></div>
      <div style="flex:1"><div class="ph-t cp">IZGARA TARAMA</div><div class="ph-s">YER ALTI HARITASI</div></div>
      <div class="dc-mini"><span class="c-txt" id="sz-btn" style="font-weight:700;color:#ff6a00">8×6</span></div>

    </div>
    <div id="save-modal">
      <div class="smd">
        <div class="smd-ttl">TARAMAYI KAYDET</div>
        <div class="smd-row">
          <div class="smd-f"><label>İSİM</label><input type="text" id="save-name" placeholder="Tarama 1, Deneme A..." maxlength="40"></div>
        </div>
        <div class="smd-prev" id="save-info">—</div>
        <div class="smd-btns">
          <button class="smd-cancel" onclick="closeSaveScan()">İPTAL</button>
          <button class="smd-ok" id="save-ok-btn" onclick="doSaveScan()">KAYDET</button>
        </div>
      </div>
    </div>
    <div id="scan-modal">
      <div class="smd">
        <div class="smd-ttl">TARAMA AYARLARI</div>
        <div class="smd-row">
          <div class="smd-f"><label>SÜTUN</label><input type="number" id="sm-c" value="8" min="2" max="20" oninput="smP()"></div>
          <div class="smd-f"><label>SATIR</label><input type="number" id="sm-r" value="6" min="2" max="20" oninput="smP()"></div>
        </div>
        <div class="smd-row">
          <div class="smd-f"><label>ADIM cm</label><input type="number" id="sm-a" value="50" min="10" max="500" step="10" oninput="smP()"></div>
          <div class="smd-f"><label>MOD</label><select id="sm-m"><option value="manuel">Manuel</option><option value="auto">Otomatik</option></select></div>
        </div>
        <div class="smd-prev" id="sm-p">—</div>
        <button id="sm-cal" onclick="doGroundCalib()" style="width:100%;padding:10px;margin-bottom:8px;border:1px solid #2a6ac0;background:rgba(42,106,192,.12);color:#5ab0ff;border-radius:8px;font-size:11px;font-weight:700;cursor:pointer;letter-spacing:.5px;">📍 ZEMİN KALİBRASYONU</button>
        <button onclick="closeSM();openSavedScans();" style="width:100%;padding:10px;margin-bottom:10px;border:1px solid #2ecc71;background:rgba(46,204,113,.12);color:#7dffaa;border-radius:8px;font-size:11px;font-weight:700;cursor:pointer;letter-spacing:.5px;">📂 GEÇMİŞ TARAMALAR</button>
        <div class="smd-btns">
          <button class="smd-cancel" onclick="closeSM()">İPTAL</button>
          <button class="smd-ok" onclick="startScan()">BAŞLAT</button>
        </div>
      </div>
    </div>
    <div id="scan-sbar"></div>
    <div id="scan-tabs">
      <div class="stab on" id="st-grid" onclick="setV('grid')">⊞ IZGARA</div>
      <div class="stab" id="st-heat" onclick="setV('heat')">🌡 ANALİZ</div>
      <div class="stab" id="st-3d" onclick="setV('3d')">🗺 3D/4D</div>
    </div>
    <div id="scan-top-btns">
      <button class="sbtn-top stop" onclick="doStop()">⏹ STOP</button>
      <button class="sbtn-top auto" id="btn-auto" onclick="toggleAuto()">▶ OTO</button>
      <button class="sbtn-top dep" id="btn-dep" onclick="toggleDepthView()">▼ DERİNLİK</button>
    </div>
    <div id="scan-view"><canvas id="scan-cv"></canvas></div>
    <div id="heat-filter">
      <span class="hf-l">◀ BOŞLUK</span>
      <input type="range" id="heat-sl" min="-100" max="100" value="0" step="1" oninput="setHeatF(this.value)">
      <span class="hf-l">VERİ ▶</span>
      <span class="hf-cur" id="heat-lbl">TÜMÜ</span>
    </div>
    <div id="scan-info">
      <span>ADM:<span class="siv" id="si-s">0/0</span></span>
      <span>🔴<span class="siv" id="si-m">0</span></span>
      <span>🔵<span class="siv" id="si-v">0</span></span>
      <div id="spbw"><div id="spb"></div></div>
      <span class="siv" id="si-p">0%</span>
    </div>
    <div id="scan-step-wrap">
      <button class="sbtn-step" id="btn-step" onclick="doStep()" disabled>⊕<br>VERİ AL</button>
    </div>
  </div>
</div>

<!-- 3D/4D -->
<div class="screen" id="s-3d">
  <div id="td-area"><canvas id="td-cv"></canvas></div>
  <div id="panel-4d" class="on">
    <div class="p4-row">
      <div class="p4-lbl">4D KATMAN</div>
      <input type="range" id="layer-sl" min="0" max="3" step="1" value="0" oninput="setLayer(this.value)">
      <div id="layer-lbl">YÜZEY</div>
    </div>
    <div class="p4-marks"><span>Yüzey</span><span>0.5m</span><span>1.0m</span><span>2.0m</span></div>
  </div>
  <div id="panel-ai" style="max-height:42px;"></div>
  <div id="td-bar">
    <button class="tdb3" onclick="go3DBasit()"><span class="t3i">◈</span><span class="t3l">3D ANALİZ</span></button>
    <button class="tdb3 dep" onclick="goDerinlik()"><span class="t3i">▼</span><span class="t3l">DERİNLİK</span></button>
    <button class="tdb3 save" onclick="quickSave(this)"><span class="t3i">💾</span><span class="t3l">KAYDET</span></button>
    <button class="tdb3 back" onclick="gp3dBack()"><span class="t3i">↩</span><span class="t3l">GERİ</span></button>
  </div>
  <div id="td-filter">
    <span class="tf-l">◀ BOŞLUK</span>
    <input type="range" id="td3-sl" min="-100" max="100" value="0" step="1" oninput="setTd3F(this.value)">
    <span class="tf-l">VERİ ▶</span>
    <span class="tf-cur" id="td3-lbl">TÜMÜ</span>
  </div>
  <div id="td-scale"></div>
</div>

<!-- GEÇMİŞ TARAMALAR -->
<div class="screen" id="s-saved">
  <div class="card data-card">
    <div class="ph">
      <div class="back-bar"><button class="btn-bk" onclick="goBack()">↩</button></div>
      <div style="flex:1"><div class="ph-t cp">GEÇMİŞ TARAMALAR</div><div class="ph-s">KAYITLI ÖLÇÜMLER</div></div>
    </div>
    <div id="saved-list" style="overflow-y:auto;max-height:70vh;"></div>
  </div>
</div>

<!-- SONAR -->
<div id="s-sonar">
  <div class="sonar-fs">
    <canvas id="sonarCanvas"></canvas>
    <div style="position:absolute;left:0;right:0;bottom:0;background:rgba(5,8,16,.88);">
      <div style="display:flex;gap:5px;padding:8px;align-items:stretch;">
        <button id="smb0s" onclick="setSndM(0,'sonar')" style="flex:1;padding:10px 2px;border:1px solid #ff6a00;background:rgba(255,106,0,.1);border-radius:10px;color:#ff6a00;font-size:11px;font-weight:700;cursor:pointer;">🔔 KLASİK</button>
        <button id="smb1s" onclick="setSndM(1,'sonar')" style="flex:1;padding:10px 2px;border:1px solid #1a1a1a;background:#0f0f0f;border-radius:10px;color:#666;font-size:11px;font-weight:700;cursor:pointer;">🎯 RADAR</button>
        <button id="smb2s" onclick="setSndM(2,'sonar')" style="flex:1;padding:10px 2px;border:1px solid #1a1a1a;background:#0f0f0f;border-radius:10px;color:#666;font-size:11px;font-weight:700;cursor:pointer;">💣 BOMBA</button>
        <button id="smb3s" onclick="setSndM(3,'sonar')" style="flex:1;padding:10px 2px;border:1px solid #1a1a1a;background:#0f0f0f;border-radius:10px;color:#666;font-size:11px;font-weight:700;cursor:pointer;">🎵 MELODİ</button>
        <button onclick="goBack()" style="flex:0 0 auto;padding:10px 16px;border:1px solid #3d9eff;background:linear-gradient(135deg,#2a5fe8,#3d7eff);border-radius:10px;color:#fff;font-family:'Orbitron',monospace;font-size:11px;font-weight:700;letter-spacing:.5px;cursor:pointer;">↩ GERİ</button>
      </div>
    </div>
  </div>
</div>

<!-- 3D MODAL -->
<div id="modal3d">
  <div class="m3d-top">
    <div class="m3d-title">3D ANALİZ</div>
    <button class="m3d-close" onclick="close3D()">✕ KAPAT</button>
  </div>
  <canvas id="canvas3d"></canvas>
</div>

</div>
<div class="toast" id="toast"></div>


<script>
/* --- BT Gradyometre: tarama kayitlari telefonda (localStorage) --- */
(function(){
  const K='gradyo_scans_v2';
  const L=()=>{try{return JSON.parse(localStorage.getItem(K)||'[]')}catch(e){return[]}};
  const S=a=>{try{localStorage.setItem(K,JSON.stringify(a))}catch(e){}};
  const rf=window.fetch.bind(window);
  const J=o=>new Response(JSON.stringify(o),{headers:{'Content-Type':'application/json'}});
  window.fetch=function(u,o){
    if(typeof u==='string'){
      if(u.indexOf('/savescan')===0){
        const p=new URLSearchParams(o&&o.body||'');let sc={};try{sc=JSON.parse(p.get('data')||'{}')}catch(e){}
        const a=L();const id='s'+Date.now();sc._id=id;a.unshift(sc);S(a.slice(0,30));return Promise.resolve(J({ok:true,file:id}));}
      if(u.indexOf('/listscans')===0)return Promise.resolve(J(L().map(s=>({file:s._id}))));
      if(u.indexOf('/loadscan')===0){const f=decodeURIComponent(u.split('file=')[1]||'');return Promise.resolve(J(L().find(s=>s._id===f)||{}));}
      if(u.indexOf('/deletescan')===0){const f=decodeURIComponent(u.split('file=')[1]||'');S(L().filter(s=>s._id!==f));return Promise.resolve(J({ok:true}));}
    }
    return rf(u,o);
  };
  window.doZeroBtn=function(){fetch('/calibrate').then(r=>r.json()).then(()=>{try{toast('✅ Sıfırlandı');bpD();}catch(e){}}).catch(()=>{try{toast('❌ Cihaz yok');}catch(e){}});};
})();
</script>
<script>
/* ══ NAVİGASYON ══ */
function goPage(id){
  document.getElementById('s-sonar').classList.remove('active');
  document.querySelectorAll('.screen').forEach(s=>s.classList.remove('active'));
  if(id==='sonar'){document.getElementById('s-sonar').classList.add('active');startSonar();return;}
  document.getElementById('s-'+id).classList.add('active');
  if(id==='ionic')startIonic();
  if(id==='freq')startFreq();
  if(id==='menu')startMenu();
  if(id==='data'){startPing();openScanModal();}
}
function goBack(){
  try{if(curOsc){curOsc.stop();curOsc=null;}
    if(aCTX){aCTX.close();aCTX=null;}}catch(e){}
  stopIonic();stopFreqTx();stopData();stopSonar();
  document.getElementById('s-sonar').classList.remove('active');
  goPage('menu');
}

/* ══ PING ══ */
let pingIv=null;
setInterval(()=>{ if(!pingIv) startPing(); }, 5000); // GUVENLIK AGI: ping herhangi bir sebeple durmussa, 5sn icinde kendiliginden yeniden baslar
function startPing(){stopPing();fetch('/ping').catch(()=>{});pingIv=setInterval(()=>fetch('/ping',{signal:AbortSignal.timeout(500)}).catch(()=>{}),800);}
function stopPing(){if(pingIv){clearInterval(pingIv);pingIv=null;}}

/* ══ MENÜ ══ */
let menuStatusIv=null;
function startMenu(){
  startPing();
  checkMenuStatus();
  if(menuStatusIv) clearInterval(menuStatusIv);
  menuStatusIv=setInterval(checkMenuStatus,1000);
}
function stopMenu(){
  if(menuStatusIv){clearInterval(menuStatusIv);menuStatusIv=null;}
}
function checkMenuStatus(){
  fetch('/status',{signal:AbortSignal.timeout(2000)}).then(r=>r.json())
    .then(()=>{document.getElementById('mnDot').className='cdot g';document.getElementById('mnTxt').textContent='BAĞLI';})
    .catch(()=>{document.getElementById('mnDot').className='cdot r';document.getElementById('mnTxt').textContent='BAĞLANTI YOK';});
}

/* ══ İYONİK ══ */
let ionPoll=null,ionVolt=0,sensitivity=20,threshold=5,calibOffset=0;
let waveRings=[]; // dalga animasyonu için
let waveAnimId=null;
function addWave(score){
  if(score<=threshold)return;
  waveRings.push({r:0,alpha:0.9,score:score});
  if(waveRings.length>6)waveRings.shift();
}
function animateWaves(cv,ctx,cx,cy,score){
  waveRings=waveRings.filter(w=>w.alpha>0.02);
  waveRings.forEach(w=>{
    w.r+=1.8;
    w.alpha*=0.93;
    const hue=Math.max(0,120-(w.score*1.2));
    ctx.beginPath();ctx.arc(cx,cy,w.r,0,Math.PI*2);
    ctx.strokeStyle=`hsla(${hue},90%,60%,${w.alpha})`;
    ctx.lineWidth=2.5;ctx.shadowColor=`hsl(${hue},100%,65%)`;ctx.shadowBlur=8;
    ctx.stroke();ctx.shadowBlur=0;
  });
}
let sndOn=true,aCTX=null,curOsc=null;
let lastBipTime=0,bipTimer=null;

function vToScore(v){return Math.min(100,Math.round((Math.max(0,v-calibOffset)/5)*100*(sensitivity/10)));}
function scoreColor(s){
  if(s<20)return'#3498db';if(s<40)return'#2ecc71';
  if(s<60)return'#f1c40f';if(s<80)return'#e67e22';return'#e74c3c';
}
// Sinyal grafiği için geçmiş veriler
let graphData=[];
const GRAPH_MAX=120;

function drawTriangle(score){
  // SONAR — ICI DOLU konsantrik halkalar (ic mavi -> dis kirmizi), sinyal kadar dolar
  const cv=document.getElementById('ionicTriangle'); if(!cv)return;
  const wrap=cv.parentElement; const W=wrap.offsetWidth||300,H=wrap.offsetHeight||220;
  cv.width=W;cv.height=H;cv.style.width=W+'px';cv.style.height=H+'px';
  const ctx=cv.getContext('2d'); ctx.clearRect(0,0,W,H);
  const cx=W/2, cy=H/2, maxR=Math.min(W,H)*0.52;
  const s=Math.max(0,Math.min(100,score));
  const sc=(v)=>{ if(v<20)return'#2a7bff'; if(v<38)return'#13d04a'; if(v<56)return'#8fd400'; if(v<72)return'#e8d400'; if(v<88)return'#ff7a1a'; return'#ff2d2d'; };
  const N=8;
  // dolu halkalar: distan ice ciz (ic ustte kalsin)
  for(let i=N-1;i>=0;i--){
    const rO=maxR*(i+1)/N, rI=maxR*i/N, pct=(i+0.5)/N*100, on=pct<=s+(50/N);
    ctx.beginPath();ctx.arc(cx,cy,rO,0,Math.PI*2);ctx.arc(cx,cy,rI,0,Math.PI*2,true);
    ctx.fillStyle = on ? sc(pct) : 'rgba(45,60,82,0.30)';
    if(on){ctx.shadowColor=sc(pct);ctx.shadowBlur=6;} ctx.fill(); ctx.shadowBlur=0;
  }
  // bandlar arasi ince koyu ayirici + dis cerceve
  for(let i=1;i<N;i++){ ctx.beginPath();ctx.arc(cx,cy,maxR*i/N,0,7);ctx.strokeStyle='rgba(0,0,0,0.5)';ctx.lineWidth=1.4;ctx.stroke(); }
  ctx.beginPath();ctx.arc(cx,cy,maxR,0,7);ctx.strokeStyle='rgba(120,160,210,0.45)';ctx.lineWidth=1.6;ctx.stroke();
  // merkez koyu disk + yuzde (okunakli)
  ctx.beginPath();ctx.arc(cx,cy,maxR/N*1.05,0,7);ctx.fillStyle='rgba(5,8,12,0.85)';ctx.fill();
  ctx.fillStyle=sc(s);ctx.font='bold '+Math.round(maxR*0.26)+'px system-ui';ctx.textAlign='center';ctx.textBaseline='middle';
  ctx.fillText(Math.round(s)+'%',cx,cy); ctx.textBaseline='alphabetic';
  const cel=document.getElementById('centerVal'); if(cel){cel.style.display='none';}
}

function drawGraph(score){
  graphData.push(score);
  if(graphData.length>GRAPH_MAX)graphData.shift();
  const cv=document.getElementById('ionicGraph');
  if(!cv)return;
  const W=cv.offsetWidth||300,H=cv.offsetHeight||80;
  cv.width=W;cv.height=H;
  const ctx=cv.getContext('2d');
  ctx.fillStyle='rgba(0,0,0,0.6)';ctx.fillRect(0,0,W,H);
  // Grid çizgileri
  ctx.strokeStyle='rgba(255,255,255,0.06)';ctx.lineWidth=1;
  [0.25,0.5,0.75].forEach(y=>{ctx.beginPath();ctx.moveTo(0,H*y);ctx.lineTo(W,H*y);ctx.stroke();});
  // Eşik çizgisi (kırmızı kesikli)
  const thY=H-(threshold/100)*H;
  ctx.setLineDash([4,4]);ctx.strokeStyle='rgba(255,50,50,0.6)';ctx.lineWidth=1.2;
  ctx.beginPath();ctx.moveTo(0,thY);ctx.lineTo(W,thY);ctx.stroke();ctx.setLineDash([]);
  // Sinyal çizgisi
  if(graphData.length<2)return;
  const grad=ctx.createLinearGradient(0,H,0,0);
  grad.addColorStop(0,'rgba(0,100,255,0.8)');
  grad.addColorStop(0.5,'rgba(0,220,60,0.8)');
  grad.addColorStop(0.8,'rgba(255,200,0,0.8)');
  grad.addColorStop(1,'rgba(255,0,0,0.8)');
  ctx.beginPath();
  graphData.forEach((v,i)=>{
    const x=(i/(GRAPH_MAX-1))*W;
    const y=H-(v/100)*H;
    i===0?ctx.moveTo(x,y):ctx.lineTo(x,y);
  });
  ctx.strokeStyle=grad;ctx.lineWidth=1.8;
  ctx.shadowColor=scoreColor(score);ctx.shadowBlur=4;
  ctx.stroke();ctx.shadowBlur=0;
}

function drawGauge(score){
  const cv=document.getElementById('ionicGauge');if(!cv)return;
  const dpr=window.devicePixelRatio||1;
  const wrap=cv.parentElement;
  const size=Math.min(wrap.offsetWidth,wrap.offsetHeight)-8;
  if(size<=0)return;
  cv.width=size*dpr;cv.height=size*dpr;cv.style.width=size+'px';cv.style.height=size+'px';
  const ctx=cv.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);
  const W=size,H=size,cx=W/2,cy=H/2,Ro=W*0.44,Ri=W*0.27;
  ctx.clearRect(0,0,W,H);
  const bg=ctx.createRadialGradient(cx,cy*0.8,0,cx,cy,W*0.65);
  bg.addColorStop(0,'#1e1e2e');bg.addColorStop(1,'#080808');
  ctx.fillStyle=bg;ctx.fillRect(0,0,W,H);
  const SA=135*Math.PI/180,TA=270*Math.PI/180,N=200;
  for(let i=0;i<N;i++){
    const t=i/N,a0=SA+t*TA,a1=SA+(i+1)/N*TA;
    ctx.beginPath();ctx.arc(cx,cy,Ro,a0,a1);ctx.arc(cx,cy,Ri,a1,a0,true);ctx.closePath();
    ctx.fillStyle='rgba(255,255,255,0.05)';ctx.fill();
  }
  for(let i=0;i<N;i++){
    const t=i/N;if(t*100>score)continue;
    const a0=SA+t*TA,a1=SA+(i+1)/N*TA;
    let h;if(t<.2)h=210;else if(t<.4)h=Math.round(210-(t-.2)/.2*90);
    else if(t<.6)h=Math.round(120-(t-.4)/.2*60);else if(t<.8)h=Math.round(60-(t-.6)/.2*30);else h=Math.round(30-(t-.8)/.2*30);
    ctx.beginPath();ctx.arc(cx,cy,Ro,a0,a1);ctx.arc(cx,cy,Ri,a1,a0,true);ctx.closePath();
    ctx.fillStyle=`hsl(${h},90%,55%)`;ctx.shadowColor=`hsl(${h},100%,60%)`;ctx.shadowBlur=10;ctx.fill();ctx.shadowBlur=0;
  }
  for(let i=0;i<=100;i++){
    const ang=SA+(i/100)*TA,maj=(i%10===0),mid=(i%5===0);
    const r1=Ro+3,r2=Ro+(maj?18:mid?11:6),act=i<=score;
    ctx.beginPath();ctx.moveTo(cx+r1*Math.cos(ang),cy+r1*Math.sin(ang));ctx.lineTo(cx+r2*Math.cos(ang),cy+r2*Math.sin(ang));
    ctx.strokeStyle=act?'rgba(255,255,255,.9)':'rgba(255,255,255,.18)';ctx.lineWidth=maj?2.5:mid?1.5:0.8;ctx.stroke();
    if(maj){const lr=Ro+32,lx=cx+lr*Math.cos(ang),ly=cy+lr*Math.sin(ang);
      ctx.fillStyle=act?'rgba(255,255,255,.9)':'rgba(255,255,255,.3)';ctx.font=`bold ${Math.round(W*.038)}px Arial`;
      ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillText(i,lx,ly);}
  }
  const ta=SA+(threshold/100)*TA;
  ctx.save();ctx.shadowColor='white';ctx.shadowBlur=14;
  ctx.beginPath();ctx.moveTo(cx+(Ri-6)*Math.cos(ta),cy+(Ri-6)*Math.sin(ta));ctx.lineTo(cx+(Ro+6)*Math.cos(ta),cy+(Ro+6)*Math.sin(ta));
  ctx.strokeStyle='white';ctx.lineWidth=3;ctx.stroke();ctx.restore();
  const ig=ctx.createRadialGradient(cx-W*.04,cy-W*.04,0,cx,cy,Ri-2);
  ig.addColorStop(0,'#fff');ig.addColorStop(1,'#e0e0e0');
  ctx.beginPath();ctx.arc(cx,cy,Ri-3,0,Math.PI*2);ctx.fillStyle=ig;ctx.shadowColor='rgba(0,0,0,.4)';ctx.shadowBlur=18;ctx.fill();ctx.shadowBlur=0;
  ctx.beginPath();ctx.arc(cx,cy,Ri-3,0,Math.PI*2);ctx.strokeStyle='rgba(0,0,0,.12)';ctx.lineWidth=2;ctx.stroke();
  const cel=document.getElementById('centerVal');
  if(cel){cel.textContent=score;const col=score>threshold?scoreColor(score):'#1a1a1a';
    cel.style.color=col;cel.style.textShadow=score>threshold?`0 2px 8px ${col}44`:'none';cel.style.fontSize=Math.floor(Ri*.78)+'px';}
  // Dalga animasyonu
  animateWaves(cv,ctx,cx,cy,score);
}

/* ── İYONİK SES: Hoş, modern melodik bip ── */
function getAC(){if(!aCTX)aCTX=new(window.AudioContext||window.webkitAudioContext)();return aCTX;}

// Son çalınan voltajı takip et (interval yönetimi)
let _lastSoundVolt=0;
let _ionIv=0;
function updateIonicSound(volt){
  if(!sndOn||volt<0.35){if(bipTimer){clearInterval(bipTimer);bipTimer=null;}_ionIv=0;return;}
  _lastSoundVolt=volt;
  // Cihazla AYNI ritim: <1.2V 400ms, <2.1V 180ms, <2.6V 80ms, >=2.6V surekli (40ms ust uste)
  const interval = volt>=2.6 ? 40 : volt<1.2 ? 400 : volt<2.1 ? 180 : 80;
  if(bipTimer && interval===_ionIv) return;           // ayni kademe: ritmi bozma, sadece voltaj guncellendi
  if(bipTimer){clearInterval(bipTimer);bipTimer=null;}
  _ionIv=interval;
  playModernBip(volt);
  bipTimer=setInterval(()=>playModernBip(_lastSoundVolt),interval);
}

function updateIonic(volt,adc){
  ionVolt=volt;const score=vToScore(volt),col=scoreColor(score);
  if(score>threshold)addWave(score);
  // Üçgen veya gauge — hangi ekran aktif?
  const tri=document.getElementById('ionicTriangle');
  if(tri&&tri.offsetParent!==null){drawTriangle(score);drawGraph(score);}
  else{drawGauge(score);}
  document.getElementById('ionVolt').textContent=(window.__sd===undefined?volt.toFixed(2)+'V':((window.__sd>=0?'+':'−')+Math.abs(window.__sd).toFixed(1)+' Hz'));document.getElementById('ionVolt').style.color=col;
  document.getElementById('ionLvl').textContent=volt.toFixed(2)+'V';document.getElementById('ionLvl').style.color=col;
  document.getElementById('ionAdc').textContent='ADC:'+adc;
  document.getElementById('ionLvl').textContent=score<20?'DÜŞÜK':score<40?'NORMAL':score<70?'YÜKSEK':'ALARM';document.getElementById('ionLvl').style.color=col;
  document.getElementById('ionAdc').textContent=adc;
  if(score>threshold)updateIonicSound(volt);
  else{if(bipTimer){clearInterval(bipTimer);bipTimer=null;}}
}

function startIonic(){
  startPing();stopIonic();
  requestAnimationFrame(()=>requestAnimationFrame(()=>{drawGauge(0);ionPoll=setInterval(fetchIonic,250);fetchIonic();}));
}
function stopIonic(){
  waveRings=[];graphData=[];if(ionPoll){clearInterval(ionPoll);ionPoll=null;}
  if(bipTimer){clearInterval(bipTimer);bipTimer=null;}
  try{if(curOsc){curOsc.stop();curOsc=null;}
    if(aCTX){aCTX.close();aCTX=null;}}catch(e){}
  sndOn=true;
}
let ionFetching=false;
function fetchIonic(){
  if(ionFetching)return;
  ionFetching=true;
  fetch('/ionic',{signal:AbortSignal.timeout(700)}).then(r=>r.json())
    .then(d=>{window.__sd=(d.sd!==undefined?parseFloat(d.sd):undefined);updateIonic(parseFloat(d.volt)||0,parseInt(d.adc)||0);
      document.getElementById('iDot').className='cdot g';document.getElementById('iTxt').textContent='BAĞLI';document.getElementById('iRaw').textContent='ADC:'+d.adc;
      if(d.pil!==undefined){
        const pct=Math.max(0,Math.min(100,parseInt(d.pil)));
        const bf=document.getElementById('battFill');
        if(bf){
          bf.style.width=pct+'%';
          bf.style.background=pct>50?'#2ecc71':pct>20?'#ffee00':'#ff3b30';
        }
      }
    })
    .catch(()=>{
      const t=Date.now()/1000;const v=Math.abs(Math.sin(t*.4)*2.8+Math.sin(t*.9)*.8+Math.random()*.2);
      updateIonic(Math.min(5,v),Math.round(Math.min(5,v)/5*4095));
      document.getElementById('iDot').className='cdot r';document.getElementById('iTxt').textContent='DEMO';document.getElementById('iRaw').textContent='–';
    })
    .finally(()=>{ionFetching=false;});
}
function chSens(d){sensitivity=Math.max(1,Math.min(20,sensitivity+d));document.getElementById('sensVal').textContent=sensitivity;}
function chThresh(d){
  threshold=Math.max(1,Math.min(99,threshold+d));
  // Score'u voltaja çevir (score = volt/5*100*sens/10)
  const vEsik=(threshold/100*5*(10/sensitivity)).toFixed(2);
  document.getElementById('threshVal').textContent=vEsik+'V';
}
function calibrate(){calibOffset=ionVolt;toast('Kalibrasyon yapıldı!');}
function toggleSnd(){sndOn=!sndOn;document.getElementById('sndTgl').textContent=sndOn?'🔊 Sound':'🔇 Sound';
  if(!sndOn&&bipTimer){clearInterval(bipTimer);bipTimer=null;}}

/* ══ FREKANS ══ */
const METALLER=[
  {ad:'ALTIN',hz:5100},{ad:'GUMUS',hz:8700},{ad:'BRONZ',hz:11300},{ad:'BOSLUK',hz:700},
  {ad:'KURSUN',hz:4000},{ad:'ALIMINYUM',hz:7000},{ad:'BAKIR',hz:11700},{ad:'ELMAS',hz:12700},
  {ad:'SU',hz:10000},{ad:'MERMER',hz:2300},{ad:'MUCEVHER',hz:5500}
];
const HZ_MAX=13000;let secilenIdx=1,frqTx=false,manStr='';

function hzCol(hz){
  const t=Math.min(1,Math.max(0,(hz-700)/12000));
  const stops=[{t:0,r:61,g:126,b:255},{t:.45,r:46,g:204,b:113},{t:.75,r:230,g:126,b:34},{t:1,r:231,g:76,b:60}];
  for(let i=0;i<stops.length-1;i++){const a=stops[i],b=stops[i+1];
    if(t>=a.t&&t<=b.t){const f=(t-a.t)/(b.t-a.t);return`rgb(${Math.round(a.r+(b.r-a.r)*f)},${Math.round(a.g+(b.g-a.g)*f)},${Math.round(a.b+(b.b-a.b)*f)})`;}}
  return'#e74c3c';
}
function buildMetals(){
  const el=document.getElementById('metalList');el.innerHTML='';
  METALLER.forEach((m,i)=>{const b=document.createElement('button');b.className='btn-metal'+(i===secilenIdx?' active':'');
    b.innerHTML=`<span class="m-name">${m.ad}</span><span class="m-hz">${m.hz.toLocaleString()} Hz</span>`;
    b.onclick=()=>openDial(i);el.appendChild(b);});
}
function applyMetal(idx){
  secilenIdx=idx;const m=METALLER[idx];
  document.getElementById('freqName').textContent=m.ad;document.getElementById('freqHz').textContent=m.hz.toLocaleString();
  document.getElementById('freqProg').style.width=Math.min(100,Math.round(m.hz/HZ_MAX*100))+'%';
  const hc=hzCol(m.hz);document.getElementById('freqName').style.color=hc;document.getElementById('freqBox').style.borderColor=hc+'50';
  if(frqTx)sendFreq(m.hz);
}
function selectMetal(idx){applyMetal(idx);}
function showFreqList(){stopDial();const d=document.getElementById('freqDialView');if(d)d.classList.add('hidden');const l=document.getElementById('freqListView');if(l)l.classList.remove('hidden');}
function openDial(idx){
  applyMetal(idx);const m=METALLER[idx],hc=hzCol(m.hz);fdCol=hc;fdRGB=(hc.match(/\d+/g)||['61','126','255']).join(',');fdHz=m.hz;
  document.getElementById('fdName').textContent=m.ad;document.getElementById('fdName').style.color=hc;
  document.getElementById('fdHz').textContent=m.hz.toLocaleString();
  document.getElementById('freqListView').classList.add('hidden');document.getElementById('freqDialView').classList.remove('hidden');
  startDial();toast(m.ad+' · '+m.hz.toLocaleString()+' Hz');
}
function backToFreqList(){showFreqList();}
function toggleFdSnd(){sndOn=!sndOn;document.getElementById('fdSndTgl').textContent=sndOn?'🔊':'🔇';if(sndOn){try{getAC().resume();}catch(e){}}}
/* ── Yayin kadrani: donen ibre + saat skalasi ── */
let fdRAF=null,fdAng=0,fdCol='#3d7eff',fdRGB='61,126,255',fdHz=5100,fdArm=[false,false,false],fdTick=0;
function startDial(){stopDial();fdAng=0;fdArm=[false,false,false];bp(1400,70,.14);spinDial();}
function stopDial(){if(fdRAF){cancelAnimationFrame(fdRAF);fdRAF=null;}}
function spinDial(){
  const cv=document.getElementById('freqDialCv');if(!cv){return;}
  const dpr=window.devicePixelRatio||1,W=cv.clientWidth||240,H=cv.clientHeight||240;
  if(cv.width!==Math.round(W*dpr)){cv.width=Math.round(W*dpr);cv.height=Math.round(H*dpr);}
  const ctx=cv.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);
  const cx=W/2,cy=H/2,R=W*0.46,TP=Math.PI*2;ctx.clearRect(0,0,W,H);
  /* radar diski */
  ctx.beginPath();ctx.arc(cx,cy,R,0,TP);ctx.fillStyle='#05121c';ctx.fill();
  ctx.strokeStyle='rgba('+fdRGB+',.35)';ctx.lineWidth=2;ctx.stroke();
  ctx.save();ctx.beginPath();ctx.arc(cx,cy,R,0,TP);ctx.clip();
  /* menzil halkalari */
  for(let i=1;i<=4;i++){ctx.beginPath();ctx.arc(cx,cy,R*i/4,0,TP);ctx.strokeStyle='rgba('+fdRGB+',.16)';ctx.lineWidth=1;ctx.stroke();}
  /* isinsal cizgiler */
  for(let k=0;k<12;k++){const a=k*Math.PI/6;ctx.beginPath();ctx.moveTo(cx,cy);ctx.lineTo(cx+R*Math.cos(a),cy+R*Math.sin(a));ctx.strokeStyle=k%3===0?'rgba('+fdRGB+',.22)':'rgba('+fdRGB+',.1)';ctx.lineWidth=1;ctx.stroke();}
  /* tarama huzmesi + sonen iz */
  const beam=Math.PI*0.6,seg=46;
  for(let s=0;s<seg;s++){const a0=fdAng-(s/seg)*beam,a1=fdAng-((s+1)/seg)*beam,al=0.4*(1-s/seg);ctx.beginPath();ctx.moveTo(cx,cy);ctx.arc(cx,cy,R,a0,a1,true);ctx.closePath();ctx.fillStyle='rgba('+fdRGB+','+al.toFixed(3)+')';ctx.fill();}
  /* on cizgi */
  ctx.beginPath();ctx.moveTo(cx,cy);ctx.lineTo(cx+R*Math.cos(fdAng),cy+R*Math.sin(fdAng));ctx.strokeStyle='rgba('+fdRGB+',.95)';ctx.lineWidth=2.5;ctx.shadowColor=fdCol;ctx.shadowBlur=14;ctx.stroke();ctx.shadowBlur=0;
  /* hedef blipleri (frekansa gore) */
  const blips=[{a:(fdHz*0.0013)%TP,r:R*0.56},{a:(fdHz*0.0031+1.7)%TP,r:R*0.8},{a:(fdHz*0.0007+3.4)%TP,r:R*0.4}];
  blips.forEach((bl,ix)=>{let d=Math.abs(((fdAng-bl.a)%TP+TP)%TP);if(d>Math.PI)d=TP-d;const gl=Math.max(0,1-d/0.85);if(gl>0.82&&!fdArm[ix]){fdArm[ix]=true;}else if(gl<0.3){fdArm[ix]=false;}const bx=cx+bl.r*Math.cos(bl.a),by=cy+bl.r*Math.sin(bl.a);ctx.beginPath();ctx.arc(bx,by,3+gl*2,0,TP);ctx.fillStyle='rgba('+fdRGB+','+(0.18+gl*0.8).toFixed(3)+')';if(gl>0.05){ctx.shadowColor=fdCol;ctx.shadowBlur=10*gl;}ctx.fill();ctx.shadowBlur=0;});
  ctx.restore();
  /* merkez goktasi (Hz yazisi icin koyu alan) */
  ctx.beginPath();ctx.arc(cx,cy,R*0.3,0,TP);ctx.fillStyle='rgba(4,12,20,.85)';ctx.fill();ctx.strokeStyle='rgba('+fdRGB+',.5)';ctx.lineWidth=1.5;ctx.stroke();
  ctx.beginPath();ctx.arc(cx,cy,4,0,TP);ctx.fillStyle='#fff';ctx.shadowColor='#fff';ctx.shadowBlur=8;ctx.fill();ctx.shadowBlur=0;
  // dönen radarın atım sesi — hız İKİSİNDE AYNI, sadece ton farkı: KARE ince(tiz), SİNÜS kalın(pes)
  const _n=performance.now(); const _ti=800;
  if(_n-fdTick>_ti){fdTick=_n;bp(dalgaSinus?1250:2100,42,.12,'square');}
  fdAng+=0.012;fdRAF=requestAnimationFrame(spinDial);
}
function startFreq(){buildMetals();frqTx=true;startPing();showFreqList();applyMetal(secilenIdx);}
function stopFreqTx(){stopDial();if(frqTx){fetch('/stop').catch(()=>{});frqTx=false;}}
function sendFreq(hz){fetch('/setfreq?hz='+hz).then(r=>{document.getElementById('fDot').classList.toggle('off',!r.ok);document.getElementById('fTxt').textContent=r.ok?'TRANSMITTING':'ERROR';}).catch(()=>{document.getElementById('fDot').classList.add('off');document.getElementById('fTxt').textContent='BAĞLANTI YOK';});}
function setDalga(m){ dalgaSinus=m?1:0;
  [['dalgaKare','dalgaSinus'],['dalgaKare2','dalgaSinus2']].forEach(function(p){
    var k=document.getElementById(p[0]), sn=document.getElementById(p[1]);
    if(k)k.classList.toggle('on',!dalgaSinus); if(sn)sn.classList.toggle('on',!!dalgaSinus);
  });
  fetch('/dalga?m='+dalgaSinus).catch(function(){});
  playDalgaDemo();
}
// butona basinca TEK "tit" onay sesi (KARE ince, SINUS kalin)
function playDalgaDemo(){ try{ if(aCTX&&aCTX.state=='suspended')aCTX.resume(); }catch(e){} bp(dalgaSinus?1250:2100, 90, .3, 'square'); }
var dalgaSinus=0;
function switchTab(t){
  document.getElementById('tabList').classList.toggle('active',t==='list');document.getElementById('tabManuel').classList.toggle('active',t==='manuel');
  document.getElementById('tabL').classList.toggle('active',t==='list');document.getElementById('tabM').classList.toggle('active',t==='manuel');
  if(t==='manuel')manReset();
}
function nPad(n){if(manStr.length>=5)return;manStr+=String(n);manUpdate();}
function nDel(){manStr=manStr.slice(0,-1);manUpdate();}
function manReset(){manStr='';document.getElementById('manDisp').innerHTML='<span>100 – 50000 Hz</span>';}
function manUpdate(){const el=document.getElementById('manDisp');if(!manStr){el.innerHTML='<span>100 – 50000 Hz</span>';return;}
  const v=parseInt(manStr),ok=v>=100&&v<=50000;el.style.color=ok?'#3d7eff':'#e74c3c';el.textContent=parseInt(manStr).toLocaleString()+' Hz';}
function manSend(){if(!manStr)return;const hz=parseInt(manStr);if(hz<100||hz>50000){toast('⚠️ 100–50000 Hz arası!');return;}
  document.getElementById('freqName').textContent='MANUEL';document.getElementById('freqHz').textContent=hz.toLocaleString();
  document.getElementById('freqProg').style.width=Math.min(100,Math.round(hz/HZ_MAX*100))+'%';if(frqTx)sendFreq(hz);
  fdCol='#3d7eff';fdRGB='61,126,255';fdHz=hz;document.getElementById('fdName').textContent='MANUEL';document.getElementById('fdName').style.color='#3d7eff';document.getElementById('fdHz').textContent=hz.toLocaleString();
  document.getElementById('freqListView').classList.add('hidden');document.getElementById('freqDialView').classList.remove('hidden');startDial();
  toast('MANUEL · '+hz.toLocaleString()+' Hz');manReset();}

/* ══ GEOSCAN PRO — TARAMA MODÜLÜ ══ */
let cMode=0,sens=5,thr=2;
function bp(f,d,v,t='sine'){if(!sndOn)return;try{if(!aCTX)aCTX=new(window.AudioContext||window.webkitAudioContext)();const o=aCTX.createOscillator(),g=aCTX.createGain();o.type=t;o.frequency.value=f;g.gain.setValueAtTime(v,aCTX.currentTime);g.gain.exponentialRampToValueAtTime(.001,aCTX.currentTime+d/1000);o.connect(g);g.connect(aCTX.destination);o.start();o.stop(aCTX.currentTime+d/1000);}catch(e){}}
function bpM(){bp(1400,120,.22,'square');setTimeout(()=>bp(1800,80,.12,'square'),110);}
function bpV(){bp(180,200,.18,'sine');setTimeout(()=>bp(120,150,.10,'sine'),170);}
function bpS(){bp(500,20,.03,'sine');}
function bpD(){bp(440,150,.25);setTimeout(()=>bp(660,150,.25),170);setTimeout(()=>bp(880,300,.25),340);}
function hRGB(t){const s=[[0,[0,0,220]],[.2,[0,170,255]],[.4,[0,255,120]],[.55,[180,255,0]],[.7,[255,200,0]],[.85,[255,80,0]],[1,[255,0,0]]];for(let i=0;i<s.length-1;i++){const[t0,c0]=s[i],[t1,c1]=s[i+1];if(t>=t0&&t<=t1){const f=(t-t0)/(t1-t0);return[Math.round(c0[0]+(c1[0]-c0[0])*f),Math.round(c0[1]+(c1[1]-c0[1])*f),Math.round(c0[2]+(c1[2]-c0[2])*f)];}}return[255,0,0];}
function dRGB(t){const s=[[0,[0,0,100]],[.3,[0,80,200]],[.6,[0,200,200]],[.8,[200,255,0]],[1,[255,255,200]]];for(let i=0;i<s.length-1;i++){const[t0,c0]=s[i],[t1,c1]=s[i+1];if(t>=t0&&t<=t1){const f=(t-t0)/(t1-t0);return[Math.round(c0[0]+(c1[0]-c0[0])*f),Math.round(c0[1]+(c1[1]-c0[1])*f),Math.round(c0[2]+(c1[2]-c0[2])*f)];}}return[255,255,200];}
function getC(t){if(cMode===1)return dRGB(t);if(cMode===2){const v=Math.round(t*230+15);return[v,v,v];}return hRGB(t);}
// Derinlik tahmini: anomalinin yayılma genişliğine (FWHM benzeri) dayalı.
// Derin hedefler sinyali daha geniş bir alana yayar ve tepe daha az belirgin olur;
// yüzeye yakın hedefler daha dar ve daha keskin bir tepe verir.
// cells: o anomaliye ait {r,c,v} hücreleri, avg: zemin ortalaması, adimCm: ızgara adım aralığı (cm)
function clusterDepth(cells,avg,adimCm){
  if(!cells||!cells.length)return null;
  const peakV=cells.reduce((m,p)=>Math.abs(p.v-avg)>Math.abs(m-avg)?p.v:m,cells[0].v);
  const peakDiff=Math.abs(peakV-avg);
  if(peakDiff<2)return null;
  const half=peakDiff/2;
  // Yarı-genlik eşiğini geçen hücre sayısı -> yayılma genişliği (hücre cinsinden)
  const spreadCells=cells.filter(p=>Math.abs(p.v-avg)>=half).length;
  const spreadM=Math.sqrt(spreadCells)*adimCm/100; // metre cinsinden yaklaşık yayılma yarıçapı
  // Derinlik ≈ yayılma yarıçapı (geniş+zayıf tepe = derin; dar+keskin tepe = yüzeysel)
  // ve tepe şiddetiyle ters orantılı küçük bir düzeltme
  const sharpness=Math.max(.15,Math.min(1,40/peakDiff));
  const dep=spreadM*0.6+sharpness*0.35;
  return Math.max(.05,Math.min(3.5,dep));
}
// Tek hücre için: çevresindeki 3x3 bloktan local spread tahmini
function vDep(v,r,c,avg){
  const d=Math.abs(v-(avg!==undefined?avg:80));
  if(d<5)return null;
  if(typeof sData==='undefined'||r===undefined||c===undefined)return Math.max(.05,4-d*.07);
  const cells=[];
  for(let dr=-1;dr<=1;dr++)for(let dc=-1;dc<=1;dc++){
    const rr=r+dr,cc=c+dc;
    if(rr>=0&&rr<ROWS&&cc>=0&&cc<COLS&&!isNaN(sData[rr][cc]))cells.push({r:rr,c:cc,v:sData[rr][cc]});
  }
  return clusterDepth(cells,avg!==undefined?avg:80,ADIM);
}
function aT(v){const d=v-80;return d>thr*2?'metal':d<-thr*2?'void':null;}

// SCAN SETUP
let COLS=8,ROWS=6,ADIM=50,SMODE='manuel';
function openScanModal(){smP();document.getElementById('scan-modal').classList.add('show');}
function closeSM(){document.getElementById('scan-modal').classList.remove('show');goBack();}
function smP(){
  const c=parseInt(document.getElementById('sm-c').value)||8;
  const r=parseInt(document.getElementById('sm-r').value)||6;
  const a=parseInt(document.getElementById('sm-a').value)||50;
  const m=document.getElementById('sm-m').value;
  document.getElementById('sm-p').innerHTML=`${c}×${r}=<b>${c*r}</b>pt · <b>${(c*a/100).toFixed(1)}m×${(r*a/100).toFixed(1)}m</b> · <b>${m==='auto'?'OTO':'MANUEL'}</b>`;
}
async function doGroundCalib(){
  const btn=document.getElementById('sm-cal');
  const orig=btn.textContent;
  btn.textContent='⏳ KALİBRE EDİLİYOR...';btn.disabled=true;
  try{
    const res=await fetch('/calibrate',{signal:AbortSignal.timeout(2000)});
    const d=await res.json();
    bpD();
    btn.textContent='✅ ZEMİN AYARLANDI ('+(d.offset!==undefined?d.offset.toFixed(2)+'V)':'OK)');
    btn.style.borderColor='#2ecc71';btn.style.color='#2ecc71';btn.style.background='rgba(46,204,113,.12)';
  }catch(e){
    btn.textContent='❌ HATA — TEKRAR DENE';
    btn.style.borderColor='#e74c3c';btn.style.color='#e74c3c';
  }
  setTimeout(()=>{btn.textContent=orig;btn.disabled=false;btn.style.borderColor='#2a6ac0';btn.style.color='#5ab0ff';btn.style.background='rgba(42,106,192,.12)';},2200);
}
function startScan(){
  COLS=parseInt(document.getElementById('sm-c').value)||8;
  ROWS=parseInt(document.getElementById('sm-r').value)||6;
  ADIM=parseInt(document.getElementById('sm-a').value)||50;
  SMODE=document.getElementById('sm-m').value;
  document.getElementById('scan-modal').classList.remove('show');
  fetch('/calibrate').catch(()=>{}); // FLUXGATE: tarama basinda zemin referansini sifirla (sensor temiz zeminde)
  setTimeout(initScan,350);
}

// GROUND SCAN
let sData,sRow,sCol,sDir,sDone,sRun=false,sAuto=false,sTimer=null;
let sMin=Infinity,sMax=-Infinity,sMet=0,sVoi=0;
const FLUXGAIN=40; // FLUXGATE tarama kazanci (sapma->izgara); hassasiyet icin ayarlanabilir
let sCv,sCtx,sCW,sCH,sView='grid';
let depthView=false,heatF=0;

function initScan(){
  sData=Array.from({length:ROWS},()=>new Array(COLS).fill(NaN));
  sRow=ROWS-1;sCol=0;sDir=1;sDone=0;sMin=Infinity;sMax=-Infinity;sMet=0;sVoi=0;
  sRun=false;sAuto=false;clearTimeout(sTimer);
  document.getElementById('sz-btn').textContent=`${COLS}×${ROWS}`;
  document.getElementById('si-s').textContent=`0/${COLS*ROWS}`;
  document.getElementById('si-m').textContent='0';
  document.getElementById('si-v').textContent='0';
  document.getElementById('si-p').textContent='0%';
  document.getElementById('spb').style.width='0%';
  document.getElementById('btn-step').disabled=true;
  document.getElementById('btn-step').style.display='';
  document.getElementById('btn-auto').textContent='▶ OTO';
  document.getElementById('btn-auto').style.background='#1a6a1a';
  document.getElementById('btn-auto').disabled=false;
  document.getElementById('btn-auto').style.opacity='1';
  setV('grid');
  setTimeout(()=>{
    const wrap=document.getElementById('scan-view');
    sCv=document.getElementById('scan-cv');
    const sw=wrap.offsetWidth||window.innerWidth;
    const sh=wrap.offsetHeight||Math.round(window.innerHeight*.45);
    sCv.width=sw;sCv.height=sh;sCv.style.width=sw+'px';sCv.style.height=sh+'px';
    sCW=sw/COLS;sCH=sh/ROWS;
    sCtx=sCv.getContext('2d');sCtx.fillStyle='#000';sCtx.fillRect(0,0,sw,sh);
    drawSGrid();sRun=true;
    if(SMODE==='auto')startAuto();
    else document.getElementById('btn-step').disabled=false;
  },80);
}

function setV(v){
  sView=v;
  ['grid','heat','3d'].forEach(id=>document.getElementById('st-'+id).classList.toggle('on',id===v));
  var hf=document.getElementById('heat-filter');if(hf)hf.style.display=(v==='heat')?'flex':'none';
  if(v==='3d'){goPage('3d');setTimeout(()=>open3D(),50);return;}
  if(sCv&&sCtx)drawScan();
}
function setHeatF(v){heatF=parseInt(v)||0;var l=document.getElementById('heat-lbl');if(l)l.textContent=heatF<0?'BOSLUK '+Math.abs(heatF)+'%':heatF>0?'VERI '+heatF+'%':'TUMU';if(sView==='heat'&&sCv&&sCtx)drawScan();}
function toggleDepthView(){
  depthView=!depthView;
  const b=document.getElementById('btn-dep');
  b.textContent=depthView?'↩ GERİ':'▼ DERİNLİK';
  b.style.background=depthView?'#2a6ac0':'#7a4a00';
  if(sView!=='grid')setV('grid');
  if(sCv&&sCtx)drawScan();
}

function drawScan(){
  if(!sCv||!sCtx)return;
  const W=sCv.width,H=sCv.height;if(!W||!H)return;
  const mn=sMin===Infinity?70:sMin,mx=sMax===-Infinity?130:sMax;
  sCtx.fillStyle='#000';sCtx.fillRect(0,0,W,H);
  if(sView==='heat'){
    const tn=(typeof heatF!=='undefined'?heatF:0)/100; // IZOLASYON: -1 en dusuk(bosluk) .. +1 en yuksek(veri)
    const img=sCtx.createImageData(W,H);const d=img.data;
    for(let py=0;py<H;py++){for(let px=0;px<W;px++){
      const gx=px/W*COLS,gy=py/H*ROWS,c=Math.floor(gx),r=Math.floor(gy),fx=gx-c,fy=gy-r;
      const get=(rr,cc)=>(rr<0||rr>=ROWS||cc<0||cc>=COLS||isNaN(sData[rr][cc]))?NaN:sData[rr][cc];
      const vs=[get(r,c),get(r,c+1),get(r+1,c),get(r+1,c+1)].filter(x=>!isNaN(x));
      if(!vs.length){const i=(py*W+px)*4;d[i]=0;d[i+1]=0;d[i+2]=0;d[i+3]=255;continue;}
      const avg=vs.reduce((a,b)=>a+b)/vs.length;const g=x=>isNaN(x)?avg:x;
      const v=g(get(r,c))*(1-fx)*(1-fy)+g(get(r,c+1))*fx*(1-fy)+g(get(r+1,c))*(1-fx)*fy+g(get(r+1,c+1))*fx*fy;
      const t=Math.max(0,Math.min(1,(v-mn)/(mx-mn||1)));
      let[rr,gg,bb]=hRGB(t);
      if(tn!==0){const m=tn>0?t:1-t;const f=Math.max(0,Math.min(1,(m-Math.abs(tn))/0.18+1));rr*=f;gg*=f;bb*=f;}
      const i=(py*W+px)*4;d[i]=rr;d[i+1]=gg;d[i+2]=bb;d[i+3]=255;
    }}
    sCtx.putImageData(img,0,0);
    sCtx.strokeStyle='rgba(255,255,255,.2)';sCtx.lineWidth=.8;
    for(let c=0;c<=COLS;c++){sCtx.beginPath();sCtx.moveTo(c*sCW,0);sCtx.lineTo(c*sCW,H);sCtx.stroke();}
    for(let r=0;r<=ROWS;r++){sCtx.beginPath();sCtx.moveTo(0,r*sCH);sCtx.lineTo(W,r*sCH);sCtx.stroke();}
    const fs=Math.max(10,Math.min(18,sCW*.34));
    sCtx.textAlign='center';sCtx.textBaseline='middle';
    for(let r=0;r<ROWS;r++){for(let c=0;c<COLS;c++){
      const v=sData[r][c];if(isNaN(v))continue;
      const t=Math.max(0,Math.min(1,(v-mn)/(mx-mn||1)));
      if(tn!==0){const m=tn>0?t:1-t;const cf=Math.max(0,Math.min(1,(m-Math.abs(tn))/0.18+1));if(cf<0.3)continue;}
      sCtx.fillStyle=t>.55?'rgba(0,0,0,.88)':'rgba(255,255,255,.9)';
      sCtx.font=`bold ${fs}px monospace`;sCtx.fillText(Math.round(v),(c+.5)*sCW,(r+.5)*sCH);
    }}
  } else {
    for(let r=0;r<ROWS;r++){for(let c=0;c<COLS;c++){
      const v=sData[r][c];
      if(isNaN(v)){sCtx.strokeStyle='#111';sCtx.lineWidth=1;sCtx.strokeRect(c*sCW+.5,r*sCH+.5,sCW-1,sCH-1);continue;}
      const t=Math.max(0,Math.min(1,(v-mn)/(mx-mn||1)));
      const[rr,gg,bb]=hRGB(t);sCtx.fillStyle=`rgb(${rr},${gg},${bb})`;sCtx.fillRect(c*sCW,r*sCH,sCW,sCH);
      sCtx.strokeStyle='rgba(255,255,255,.15)';sCtx.lineWidth=.8;sCtx.strokeRect(c*sCW,r*sCH,sCW,sCH);
      const fs2=Math.max(9,Math.min(16,sCW*.32));
      const allV=sData.flat().filter(x=>!isNaN(x));
      const gAvg=allV.length?allV.reduce((a,b)=>a+b)/allV.length:80;
      const dep=vDep(v,r,c,gAvg);
      sCtx.textAlign='center';sCtx.textBaseline='middle';
      if(depthView){
        // DERINLIK: buyuk=sinyal siddeti (ham deger), kucuk=isaretli sapma (+/-)
        const sv=Math.round(v-80);const sgn=(sv>0?'+':'')+sv;
        const big=Math.round(v);const F=Math.max(fs2,12);
        sCtx.textAlign='center';sCtx.textBaseline='middle';
        sCtx.font=`bold ${F}px monospace`;sCtx.lineWidth=3;sCtx.strokeStyle='rgba(0,0,0,.6)';
        sCtx.strokeText(big,(c+.5)*sCW,(r+.5)*sCH-F*.28);
        sCtx.fillStyle='#fff';sCtx.fillText(big,(c+.5)*sCW,(r+.5)*sCH-F*.28);
        sCtx.font=`bold ${F*.62}px monospace`;sCtx.lineWidth=2.5;sCtx.strokeStyle='rgba(0,0,0,.55)';
        sCtx.strokeText(sgn,(c+.5)*sCW,(r+.5)*sCH+F*.52);
        sCtx.fillStyle=sv>0?'#ffd24a':(sv<0?'#9fe0ff':'rgba(255,255,255,.7)');
        sCtx.fillText(sgn,(c+.5)*sCW,(r+.5)*sCH+F*.52);
      } else {
        sCtx.fillStyle='rgba(0,0,0,.88)';sCtx.font=`bold ${fs2}px monospace`;
        sCtx.fillText(Math.round(v),(c+.5)*sCW,(r+.5)*sCH-fs2*.12);
        if(dep&&fs2>=10){sCtx.font=`${fs2*.6}px monospace`;sCtx.fillStyle='rgba(0,0,0,.7)';sCtx.fillText(dep.toFixed(2)+'m',(c+.5)*sCW,(r+.5)*sCH+fs2*.5);}
      }
    }}
    drawSGrid();
  }
  if(sRun&&sCol<COLS){sCtx.strokeStyle='#ff6a00';sCtx.lineWidth=2.5;sCtx.setLineDash([]);sCtx.strokeRect(sCol*sCW+1.5,sRow*sCH+1.5,sCW-3,sCH-3);}
}
function drawSGrid(){if(!sCtx)return;sCtx.strokeStyle='rgba(255,255,255,.1)';sCtx.lineWidth=.7;for(let c=0;c<=COLS;c++){sCtx.beginPath();sCtx.moveTo(c*sCW,0);sCtx.lineTo(c*sCW,sCv.height);sCtx.stroke();}for(let r=0;r<=ROWS;r++){sCtx.beginPath();sCtx.moveTo(0,r*sCH);sCtx.lineTo(sCv.width,r*sCH);sCtx.stroke();}}

async function doStep(){
  if(!sRun||sCol>=COLS)return;
  let dev=0;
  try{
    const res=await fetch('/ionic',{signal:AbortSignal.timeout(3000)});
    const d=await res.json();
    dev=(d.fluxdev!==undefined)?parseFloat(d.fluxdev):(parseFloat(d.groundvolt)||0); // FLUXGATE: isaretli sapma
  }catch(e){
    // DEMO: cihaz/sensor yokken sahte veri (bir metal noktasi + bir bosluk + gurultu)
    const hx=COLS*0.45,hy=ROWS*0.40, vx=COLS*0.78,vy=ROWS*0.72;
    const d1=Math.hypot(sCol-hx,sRow-hy), d2=Math.hypot(sCol-vx,sRow-vy);
    dev = 1.7*Math.exp(-(d1*d1)/2.2) - 0.8*Math.exp(-(d2*d2)/1.8) + (Math.random()-0.5)*0.12;
  }
  const v=80+dev*FLUXGAIN;
  sData[sRow][sCol]=v;sDone++;
  if(v>sMax)sMax=v;if(v<sMin)sMin=v;
  const tp=aT(v);
  if(tp==='metal'){sMet++;bpM();document.getElementById('si-m').textContent=sMet;}
  else if(tp==='void'){sVoi++;bpV();document.getElementById('si-v').textContent=sVoi;}
  else bpS();
  const pct=sDone/(COLS*ROWS);
  document.getElementById('spb').style.width=(pct*100)+'%';
  document.getElementById('si-p').textContent=Math.round(pct*100)+'%';
  document.getElementById('si-s').textContent=`${sDone}/${COLS*ROWS}`;
  sRow--;if(sRow<0){sRow=ROWS-1;sCol++;} sDir=1; // her sutun alttan baslar, yukari biter
  drawScan();
  if(sCol>=COLS){
    sRun=false;stopAuto();document.getElementById('btn-step').disabled=true;
    document.getElementById('btn-auto').disabled=true;document.getElementById('btn-auto').style.opacity='.3';
    bpD();
    setTimeout(()=>{setV('3d');setTimeout(()=>{const p=document.getElementById('panel-ai');if(p){p.classList.add('on');runAI();}},700);},900);
  }
}
function startAuto(){sAuto=true;document.getElementById('btn-auto').textContent='■ DUR';document.getElementById('btn-auto').style.background='#c0392b';aLoop();}
function stopAuto(){sAuto=false;clearTimeout(sTimer);if(document.getElementById('btn-auto')){document.getElementById('btn-auto').textContent='▶ OTO';document.getElementById('btn-auto').style.background='#1a6a1a';document.getElementById('btn-auto').disabled=false;document.getElementById('btn-auto').style.opacity='1';}}
async function aLoop(){if(!sAuto)return;await doStep();if(sCol<COLS)sTimer=setTimeout(aLoop,300);}
function toggleAuto(){if(sAuto)stopAuto();else{if(!sRun||sCol>=COLS)return;startAuto();}}
function doStop(){stopAuto();sRun=false;setTimeout(()=>setV('3d'),300);}

// AI
let aiR=[];
function classM(d){if(d>45)return{type:'ALTIN',color:'#FFD700',icon:'🥇',conf:Math.min(99,70+d*.4)};if(d>30)return{type:'GÜMÜŞ',color:'#C8C8D0',icon:'🥈',conf:Math.min(95,60+d*.5)};if(d>20)return{type:'BAKIR',color:'#FF8C00',icon:'🟠',conf:Math.min(90,50+d*.6)};return null;}
function runAI(){
  const fd=sData.flat().filter(x=>!isNaN(x));if(!fd.length)return;
  const avg=fd.reduce((a,b)=>a+b)/fd.length,std=Math.sqrt(fd.map(v=>(v-avg)**2).reduce((a,b)=>a+b)/fd.length);
  const vis=Array.from({length:ROWS},()=>new Array(COLS).fill(false));aiR=[];
  for(let r=0;r<ROWS;r++){for(let c=0;c<COLS;c++){
    if(vis[r][c]||isNaN(sData[r][c]))continue;
    const diff=sData[r][c]-avg;if(Math.abs(diff)<std*1.5)continue;
    const cl=[];const q=[[r,c]];vis[r][c]=true;
    while(q.length){const[cr,cc]=q.shift();cl.push({r:cr,c:cc,v:sData[cr][cc]});[[0,1],[0,-1],[1,0],[-1,0]].forEach(([dr,dc])=>{const nr=cr+dr,nc=cc+dc;if(nr>=0&&nr<ROWS&&nc>=0&&nc<COLS&&!vis[nr][nc]&&!isNaN(sData[nr][nc])&&Math.sign(sData[nr][nc]-avg)===Math.sign(diff)&&Math.abs(sData[nr][nc]-avg)>std*.8){vis[nr][nc]=true;q.push([nr,nc]);}});}
    if(!cl.length)continue;
    const aV=cl.reduce((s,p)=>s+p.v,0)/cl.length,pD=Math.abs(aV-avg),type=diff>0?'metal':'void';
    const dep=clusterDepth(cl,avg,ADIM),metal=type==='metal'?classM(pD):null;
    const cr=cl.reduce((s,p)=>s+p.r,0)/cl.length,cc2=cl.reduce((s,p)=>s+p.c,0)/cl.length;
    const co=cl.map(p=>p.c),ro=cl.map(p=>p.r);
    const wCm=(Math.max(...co)-Math.min(...co)+1)*ADIM,hCm=(Math.max(...ro)-Math.min(...ro)+1)*ADIM;
    aiR.push({type,cl,cr,cc:cc2,aV,pD,dep,metal,wCm,hCm});
  }}
  renderAI();draw3D();
}
function renderAI(){
  const el=document.getElementById('panel-ai');if(!el)return;
  const show=aiR.filter(o=>o.type!=='metal'||o.metal);
  if(!show.length){el.innerHTML='<div style="color:#444;font-size:9px;padding:4px;font-family:monospace">AI: Anomali bulunamadı</div>';return;}
  el.innerHTML=show.map(o=>{const m=o.metal;const isM=o.type==='metal';
    return`<div style="display:flex;align-items:center;gap:5px;padding:2px 2px;border-bottom:1px solid #222;">
      <span style="font-size:11px">${isM?m.icon:'🔵'}</span>
      <div style="flex:1"><div style="font-size:7px;font-weight:700;color:${isM?m.color:'#4488ff'};font-family:monospace">${isM?m.type:'BOŞLUK'}${m?' %'+Math.round(m.conf):''}</div>
      <div style="font-size:6px;color:#444;font-family:monospace">${o.dep?'▼'+o.dep.toFixed(2)+'m':''} · ${o.wCm}×${o.hCm}cm</div></div>
    </div>`;
  }).join('');
}

// 3D
let tdCv,tdCtx,tdRY=25,tdTX=55,tdZm=1,tdPanX=0,tdPanY=0;
let tdDrag=false,tdSX=0,tdSY=0;
let shGrid=true,shObj=true,sh4D=true,shAI=true,shDep=false,depL=0,td3F=0;
const LYRS=[{name:'YÜZEY',m:0,f:1.0,a:1.0},{name:'0.5m',m:.5,f:.65,a:.72},{name:'1.0m',m:1,f:.35,a:.50},{name:'2.0m',m:2,f:.15,a:.30}];

function tdGrid(){shGrid=!shGrid;document.getElementById('tdb-g')?.classList.toggle('on',shGrid);draw3D();}
function tdColor(){cMode=(cMode+1)%3;var _c=document.getElementById('tdb-c');if(_c)_c.textContent=['🎨','🌡','⬛'][cMode];draw3D();}
function td4D(){sh4D=!sh4D;document.getElementById('tdb-4')?.classList.toggle('on',sh4D);document.getElementById('panel-4d').classList.toggle('on',sh4D);draw3D();}
function tdAI(){shAI=!shAI;const el=document.getElementById('panel-ai');el.classList.toggle('on',shAI);document.getElementById('tdb-ai')?.classList.toggle('onai',shAI);if(shAI&&!aiR.length)runAI();else draw3D();}
function tdObj(){shObj=!shObj;document.getElementById('tdb-o')?.classList.toggle('on',shObj);draw3D();}
function td3dDepth(){shDep=!shDep;document.getElementById('tdb-dep')?.classList.toggle('on',shDep);draw3D();}
function go3DBasit(){ shGrid=true;shObj=true;sh4D=false;shAI=false;shDep=false;var p4=document.getElementById('panel-4d');if(p4)p4.classList.remove('on');var pa=document.getElementById('panel-ai');if(pa)pa.classList.remove('on');tdReset(); }
function goDerinlik(){ shDep=true;sh4D=true;var p4=document.getElementById('panel-4d');if(p4)p4.classList.add('on');draw3D(); }

// ══ TARAMA KAYIT (LittleFS) — yalnızca ekleme ══
let savedScanCount=0;
function openSaveScan(){
  const d=new Date();
  const def='Tarama '+(d.getMonth()+1)+'/'+d.getDate()+' '+String(d.getHours()).padStart(2,'0')+':'+String(d.getMinutes()).padStart(2,'0');
  document.getElementById('save-name').value=def;
  document.getElementById('save-info').innerHTML=`${COLS}×${ROWS} ızgara · ${aiR.length} anomali`;
  document.getElementById('save-modal').classList.add('show');
}
function closeSaveScan(){document.getElementById('save-modal').classList.remove('show');}
async function doSaveScan(){
  const btn=document.getElementById('save-ok-btn');
  const name=document.getElementById('save-name').value.trim()||'Tarama';
  const payload={
    name:name,
    date:new Date().toISOString(),
    cols:COLS,rows:ROWS,adim:ADIM,
    data:sData,
    anomalies:aiR.map(o=>({type:o.type,metal:o.metal,dep:o.dep,wCm:o.wCm,hCm:o.hCm,r:o.cr,c:o.cc}))
  };
  btn.textContent='⏳...';btn.disabled=true;
  try{
    const res=await fetch('/savescan',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},
      body:'data='+encodeURIComponent(JSON.stringify(payload))+'&name='+encodeURIComponent(name),
      signal:AbortSignal.timeout(4000)});
    const d=await res.json();
    if(d.ok){btn.textContent='✅ KAYDEDİLDİ';bpD();setTimeout(()=>{closeSaveScan();btn.textContent='KAYDET';btn.disabled=false;},900);}
    else{btn.textContent='❌ HATA';setTimeout(()=>{btn.textContent='KAYDET';btn.disabled=false;},1200);}
  }catch(e){btn.textContent='❌ BAĞLANTI YOK';setTimeout(()=>{btn.textContent='KAYDET';btn.disabled=false;},1200);}
}
// Geçmiş taramalar listesi
async function quickSave(btn){
  const lbl=btn&&btn.querySelector(".t3l");const orig=lbl?lbl.textContent:"";
  const now=new Date();const name="Tarama "+now.toLocaleTimeString("tr-TR",{hour:"2-digit",minute:"2-digit"});
  const payload={name:name,date:now.toISOString(),cols:COLS,rows:ROWS,adim:ADIM,data:sData,anomalies:aiR.map(o=>({type:o.type,metal:o.metal,dep:o.dep,wCm:o.wCm,hCm:o.hCm,r:o.cr,c:o.cc}))};
  if(lbl)lbl.textContent="...";
  try{
    const res=await fetch("/savescan",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:"data="+encodeURIComponent(JSON.stringify(payload))+"&name="+encodeURIComponent(name),signal:AbortSignal.timeout(4000)});
    const d=await res.json();
    if(d.ok){if(lbl)lbl.textContent="✓ KAYIT";try{bpD();}catch(e){}try{toast("Kaydedildi: "+name);}catch(e){}}
    else{if(lbl)lbl.textContent="HATA";}
  }catch(e){if(lbl)lbl.textContent="BAGLANTI YOK";}
  setTimeout(()=>{if(lbl)lbl.textContent=orig;},1400);
}
async function openSavedScans(){
  document.querySelectorAll('.screen').forEach(s=>s.classList.remove('active'));
  document.getElementById('s-saved').classList.add('active');
  const list=document.getElementById('saved-list');
  list.innerHTML='<div style="color:#444;font-size:11px;padding:10px;text-align:center;">⏳ Yükleniyor...</div>';
  try{
    const res=await fetch('/listscans',{signal:AbortSignal.timeout(3000)});
    const files=await res.json();
    if(!files.length){list.innerHTML='<div style="color:#444;font-size:11px;padding:10px;text-align:center;">Henüz kayıtlı tarama yok</div>';return;}
    list.innerHTML='';
    for(const f of files){
      try{
        const r2=await fetch('/loadscan?file='+encodeURIComponent(f.file),{signal:AbortSignal.timeout(3000)});
        const sc=await r2.json();
        const row=document.createElement('div');
        row.style="display:flex;align-items:center;gap:8px;padding:10px;border-bottom:1px solid #222;";
        const dt=sc.date?new Date(sc.date):null;
        const dtStr=dt?dt.toLocaleDateString('tr-TR')+' '+dt.toLocaleTimeString('tr-TR',{hour:'2-digit',minute:'2-digit'}):'';
        row.innerHTML=`<div style="flex:1;min-width:0;" onclick="loadSavedScan('${f.file}')">
            <div style="font-size:12px;font-weight:700;color:#eee;">${sc.name||'Tarama'}</div>
            <div style="font-size:9px;color:#666;font-family:monospace;">${sc.cols}×${sc.rows} · ${(sc.anomalies||[]).length} anomali · ${dtStr}</div>
          </div>
          <button onclick="event.stopPropagation();deleteSavedScan('${f.file}')" style="background:#3a1a1a;border:1px solid #c0392b;color:#e74c3c;border-radius:6px;padding:6px 10px;font-size:11px;cursor:pointer;">🗑</button>`;
        list.appendChild(row);
      }catch(e){}
    }
  }catch(e){
    list.innerHTML='<div style="color:#e74c3c;font-size:11px;padding:10px;text-align:center;">Bağlantı hatası</div>';
  }
}
async function loadSavedScan(file){
  try{
    const res=await fetch('/loadscan?file='+encodeURIComponent(file),{signal:AbortSignal.timeout(3000)});
    const sc=await res.json();
    COLS=sc.cols;ROWS=sc.rows;ADIM=sc.adim;
    sData=sc.data;
    sMin=Infinity;sMax=-Infinity;
    sData.flat().forEach(v=>{if(!isNaN(v)){if(v<sMin)sMin=v;if(v>sMax)sMax=v;}});
    sRow=ROWS;sRun=false;
    document.getElementById('s-sonar').classList.remove('active');
    document.querySelectorAll('.screen').forEach(s=>s.classList.remove('active'));
    document.getElementById('s-3d').classList.add('active');
    sh4D=true;shAI=true;shObj=true;shGrid=true;depL=0;
    setTimeout(()=>{open3D();setTimeout(()=>{document.getElementById('panel-ai').classList.add('on');runAI();},400);},80);
    bpD();
  }catch(e){toast('Yükleme hatası');}
}
async function deleteSavedScan(file){
  try{
    await fetch('/deletescan?file='+encodeURIComponent(file),{signal:AbortSignal.timeout(3000)});
    openSavedScans();
  }catch(e){}
}

function tdReset(){tdRY=25;tdTX=55;tdZm=1;tdPanX=0;tdPanY=0;draw3D();}
function tdR(d){tdRY+=d*15;draw3D();}
function tdT(d){tdTX+=d*10;draw3D();}
function tdZ(f){tdZm=Math.max(.3,Math.min(3,tdZm*f));draw3D();}
function setLayer(v){
  depL=parseInt(v);
  document.getElementById('layer-lbl').textContent=['YÜZEY','0.5m','1.0m','2.0m'][depL];
  document.getElementById('layer-sl').value=depL;
  draw3D();
}

function open3D(){
  startPing();
  setTimeout(()=>{
    tdCv=document.getElementById('td-cv');
    const wrap=document.getElementById('td-area');
    const tw=wrap.offsetWidth||window.innerWidth;
    const th=wrap.offsetHeight||Math.round(window.innerHeight*.4);
    const dpr=Math.min(window.devicePixelRatio||2,3);
    tdCv.width=Math.round(tw*dpr);tdCv.height=Math.round(th*dpr);
    tdCv.style.width=tw+'px';tdCv.style.height=th+'px';
    tdCtx=tdCv.getContext('2d',{alpha:false});tdCtx.scale(dpr,dpr);
    draw3D();
    tdCv.onmousedown=e=>{tdDrag=true;tdSX=e.clientX;tdSY=e.clientY;};
    let tdPinchDist=null,tdPinchMX=null,tdPinchMY=null;
    tdCv.ontouchstart=e=>{
      e.preventDefault();
      if(e.touches.length===2){
        tdDrag=false;
        const dx=e.touches[0].clientX-e.touches[1].clientX;
        const dy=e.touches[0].clientY-e.touches[1].clientY;
        tdPinchDist=Math.sqrt(dx*dx+dy*dy);
        const rect=tdCv.getBoundingClientRect();
        tdPinchMX=((e.touches[0].clientX+e.touches[1].clientX)/2)-rect.left;
        tdPinchMY=((e.touches[0].clientY+e.touches[1].clientY)/2)-rect.top;
      } else {
        tdPinchDist=null;
        tdDrag=true;tdSX=e.touches[0].clientX;tdSY=e.touches[0].clientY;
      }
    };
    tdCv.onmousemove=e=>{if(!tdDrag)return;tdRY+=(e.clientX-tdSX)*.4;tdTX+=(e.clientY-tdSY)*.3;tdSX=e.clientX;tdSY=e.clientY;draw3D();};
    tdCv.ontouchmove=e=>{
      e.preventDefault();
      if(e.touches.length===2 && tdPinchDist!==null){
        const dx=e.touches[0].clientX-e.touches[1].clientX;
        const dy=e.touches[0].clientY-e.touches[1].clientY;
        const dist=Math.sqrt(dx*dx+dy*dy);
        const factor=dist/tdPinchDist;
        const rect=tdCv.getBoundingClientRect();
        const mx=((e.touches[0].clientX+e.touches[1].clientX)/2)-rect.left;
        const my=((e.touches[0].clientY+e.touches[1].clientY)/2)-rect.top;
        const W=tdCv.offsetWidth||320,H=tdCv.offsetHeight||300;
        // 1) Iki parmagin BIRLIKTE hareketi = duz kaydirma (pan)
        tdPanX+=mx-tdPinchMX;
        tdPanY+=my-tdPinchMY;
        // 2) Parmaklarin arasindaki mesafe degisimi = zoom, parmaklarin ALTINDAKI
        //    nokta sabit kalacak sekilde (istedigin yere tam zumla hissi)
        const oldCx=W/2+tdPanX,oldCy=H*.60+tdPanY;
        const dAx=mx-oldCx,dAy=my-oldCy;
        tdZm=Math.max(.3,Math.min(6,tdZm*factor));
        tdPanX=mx-dAx*factor-W/2;
        tdPanY=my-dAy*factor-H*.60;
        tdPinchDist=dist;tdPinchMX=mx;tdPinchMY=my;
        draw3D();
        return;
      }
      if(!tdDrag)return;
      tdRY+=(e.touches[0].clientX-tdSX)*.4;tdTX+=(e.touches[0].clientY-tdSY)*.3;tdSX=e.touches[0].clientX;tdSY=e.touches[0].clientY;draw3D();
    };
    tdCv.onmouseup=tdCv.onmouseleave=()=>tdDrag=false;
    tdCv.ontouchend=e=>{tdDrag=false;tdPinchDist=null;if(e.touches.length===1){tdDrag=true;tdSX=e.touches[0].clientX;tdSY=e.touches[0].clientY;}};
    // Fare tekerleği ile de yakinlastirma (bilgisayarda test icin), imlecin oldugu noktaya dogru
    tdCv.onwheel=e=>{
      e.preventDefault();
      const rect=tdCv.getBoundingClientRect();
      const mx=e.clientX-rect.left,my=e.clientY-rect.top;
      const W=tdCv.offsetWidth||320,H=tdCv.offsetHeight||300;
      const oldCx=W/2+tdPanX,oldCy=H*.60+tdPanY;
      const dAx=mx-oldCx,dAy=my-oldCy;
      const factor=e.deltaY<0?1.1:.91;
      tdZm=Math.max(.3,Math.min(6,tdZm*factor));
      tdPanX=mx-dAx*factor-W/2;
      tdPanY=my-dAy*factor-H*.60;
      draw3D();
    };
  },80);
}

function gv(r,c){r=Math.max(0,Math.min(ROWS-1,r));c=Math.max(0,Math.min(COLS-1,c));const v=sData[r][c];return isNaN(v)?80:v;}
function cubic(t,p0,p1,p2,p3){return .5*((2*p1)+(-p0+p2)*t+(2*p0-5*p1+4*p2-p3)*t*t+(-p0+3*p1-3*p2+p3)*t*t*t);}
function bcubic(fc,fr){
  const c=Math.max(0,Math.min(COLS-.001,fc)),r=Math.max(0,Math.min(ROWS-.001,fr));
  const c0=Math.floor(c),r0=Math.floor(r),fx=c-c0,fy=r-r0;
  const row=rr=>cubic(fx,gv(rr,c0-1),gv(rr,c0),gv(rr,c0+1),gv(rr,c0+2));
  const fd2=sData.flat().filter(x=>!isNaN(x));
  const mn=fd2.length?Math.min(...fd2):70,mx=fd2.length?Math.max(...fd2):130;
  return Math.max(mn,Math.min(mx,cubic(fy,row(r0-1),row(r0),row(r0+1),row(r0+2))));
}

function setTd3F(v){td3F=(parseInt(v)||0)/100;var l=document.getElementById('td3-lbl');if(l)l.textContent=td3F<0?'BOSLUK '+Math.round(-td3F*100)+'%':td3F>0?'VERI '+Math.round(td3F*100)+'%':'TUMU';if(tdCv&&tdCtx)draw3D();}
function draw3D(){
  if(!tdCv||!sData)return;
  const W=tdCv.offsetWidth||320,H=tdCv.offsetHeight||300;
  if(!W||!H)return;
  const dpr=Math.min(window.devicePixelRatio||2,3);
  if(tdCv.width!==Math.round(W*dpr)){tdCv.width=Math.round(W*dpr);tdCv.height=Math.round(H*dpr);tdCv.style.width=W+'px';tdCv.style.height=H+'px';tdCtx=tdCv.getContext('2d',{alpha:false});tdCtx.scale(dpr,dpr);}
  const fd=sData.flat().filter(x=>!isNaN(x));if(!fd.length)return;
  const vMn=Math.min(...fd),vMx=Math.max(...fd),vR=vMx-vMn||1;
  tdCtx.fillStyle='#080808';tdCtx.fillRect(0,0,W,H);
  const ry=tdRY*Math.PI/180,rx=tdTX*Math.PI/180;
  const cx=W/2+tdPanX,cy=H*.60+tdPanY,scX=W*.70*tdZm/COLS,scZ=H*.38*tdZm/ROWS,scY=H*.38*tdZm;
  function proj(wx,wy,wz){const xr=wx*Math.cos(ry)-wz*Math.sin(ry),zr=wx*Math.sin(ry)+wz*Math.cos(ry),yr=wy*Math.cos(rx)-zr*Math.sin(rx),p=1200/(1200+zr*.10);return{px:cx+xr*p,py:cy-yr*p};}
  const RES=20,SC=COLS*RES,SR=ROWS*RES;
  const verts=[];
  for(let r=0;r<=SR;r++){verts[r]=[];for(let c=0;c<=SC;c++){const v=bcubic(c/RES,r/RES);const h=(v-vMn)/vR;const p=proj((c/RES-COLS/2)*scX,h*scY,(r/RES-ROWS/2)*scZ);verts[r][c]={px:p.px,py:p.py,h,v};}}
  function nrm(c,r){const dc=verts[r][Math.min(c+1,SC)].h-verts[r][Math.max(c-1,0)].h,dr=verts[Math.min(r+1,SR)][c].h-verts[Math.max(r-1,0)][c].h;const nx=-dc*8,ny=1,nz=-dr*8,len=Math.sqrt(nx*nx+ny*ny+nz*nz)||1;return{x:nx/len,y:ny/len,z:nz/len};}
  const lx=.3,ly=.9,lz=-.3;
  const polys=[];
  for(let r=0;r<SR;r++){for(let c=0;c<SC;c++){const p0=verts[r][c],p1=verts[r][c+1],p2=verts[r+1][c+1],p3=verts[r+1][c];polys.push({p0,p1,p2,p3,aY:(p0.py+p1.py+p2.py+p3.py)*.25,aV:(p0.v+p1.v+p2.v+p3.v)*.25,r,c});}}
  polys.sort((a,b)=>b.aY-a.aY);
  if(shGrid){tdCtx.save();tdCtx.strokeStyle='rgba(255,106,0,.4)';tdCtx.lineWidth=.8;for(let r=0;r<=ROWS;r++){tdCtx.beginPath();for(let c=0;c<=COLS;c++){const p=proj((c-COLS/2)*scX,0,(r-ROWS/2)*scZ);c===0?tdCtx.moveTo(p.px,p.py):tdCtx.lineTo(p.px,p.py);}tdCtx.stroke();}for(let c=0;c<=COLS;c++){tdCtx.beginPath();for(let r=0;r<=ROWS;r++){const p=proj((c-COLS/2)*scX,0,(r-ROWS/2)*scZ);r===0?tdCtx.moveTo(p.px,p.py):tdCtx.lineTo(p.px,p.py);}tdCtx.stroke();}tdCtx.restore();}
  if(sh4D&&depL>0){for(let li=depL;li>=1;li--){const L=LYRS[li];const oY=-L.m*(H*.055*tdZm);const lp=polys.map(p=>({p0:{px:p.p0.px,py:p.p0.py+oY},p1:{px:p.p1.px,py:p.p1.py+oY},p2:{px:p.p2.px,py:p.p2.py+oY},p3:{px:p.p3.px,py:p.p3.py+oY},aV:80+(p.aV-80)*L.f,aY:p.aY+oY}));lp.sort((a,b)=>b.aY-a.aY);tdCtx.save();tdCtx.globalAlpha=L.a;for(const{p0,p1,p2,p3,aV}of lp){const t=Math.max(0,Math.min(1,(aV-vMn)/vR));const[rr,gg,bb]=getC(t);tdCtx.beginPath();tdCtx.moveTo(p0.px,p0.py);tdCtx.lineTo(p1.px,p1.py);tdCtx.lineTo(p2.px,p2.py);tdCtx.lineTo(p3.px,p3.py);tdCtx.closePath();tdCtx.fillStyle=`rgb(${rr},${gg},${bb})`;tdCtx.fill();}tdCtx.restore();const lpp=proj(0,oY*.5,ROWS*.5*scZ/ROWS);tdCtx.fillStyle=`rgba(255,106,0,${L.a})`;tdCtx.font=`bold ${Math.max(8,W*.022)}px monospace`;tdCtx.textAlign='center';tdCtx.fillText('▼'+L.name,lpp.px,lpp.py);}}
  for(const{p0,p1,p2,p3,aV,r,c}of polys){const t=Math.max(0,Math.min(1,(aV-vMn)/vR));const[rr,gg,bb]=getC(t);const n=nrm(c,r);const diff=Math.max(0,n.x*lx+n.y*ly+n.z*lz);const spec=Math.pow(Math.max(0,diff),3)*.22;let ff=1;if(td3F!==0){const m=td3F>0?t:1-t;ff=Math.max(0,Math.min(1,(m-Math.abs(td3F))/0.18+1));}const light=Math.min(1,.28+diff*.76+spec)*ff;tdCtx.beginPath();tdCtx.moveTo(p0.px,p0.py);tdCtx.lineTo(p1.px,p1.py);tdCtx.lineTo(p2.px,p2.py);tdCtx.lineTo(p3.px,p3.py);tdCtx.closePath();tdCtx.fillStyle=`rgb(${Math.round(rr*light)},${Math.round(gg*light)},${Math.round(bb*light)})`;tdCtx.fill();}
  if(shDep){
    const gAvg=fd.reduce((a,b)=>a+b)/fd.length;
    const fsD=Math.max(7,W*.018);
    tdCtx.textAlign='center';tdCtx.textBaseline='middle';
    for(let r=0;r<ROWS;r++){for(let c=0;c<COLS;c++){
      const v=sData[r][c];if(isNaN(v))continue;
      const dep=vDep(v,r,c,gAvg);if(!dep)continue;
      const h=(v-vMn)/vR;const p=proj((c-COLS/2+.5)*scX,h*scY,(r-ROWS/2+.5)*scZ);
      tdCtx.fillStyle='rgba(0,0,0,.55)';tdCtx.font=`bold ${fsD}px monospace`;
      const txt='▼'+dep.toFixed(2)+'m';
      const tw=tdCtx.measureText(txt).width;
      tdCtx.fillRect(p.px-tw/2-2,p.py-fsD/2-1,tw+4,fsD+2);
      tdCtx.fillStyle='#ffb347';
      tdCtx.fillText(txt,p.px,p.py);
    }}
  }
  if(shObj&&aiR.length){aiR.forEach(obj=>{if(obj.type!=='metal')return;const ox=(obj.cc-COLS/2+.5)*scX,oz=(obj.cr-ROWS/2+.5)*scZ;const h=(obj.aV-vMn)/vR;const tY=h*scY;const bY=0;const R=Math.max(scX,scZ)*.35,SEG=14;const mc=obj.metal;const col=[mc&&mc.type==='ALTIN'?[200,160,0]:mc&&mc.type==='GÜMÜŞ'?[160,160,180]:mc&&mc.type==='BAKIR'?[180,90,0]:[50,100,200]][0];for(let s=0;s<SEG;s++){const a0=s/SEG*Math.PI*2,a1=(s+1)/SEG*Math.PI*2;const pt0=proj(ox+Math.cos(a0)*R,tY,oz+Math.sin(a0)*R),pt1=proj(ox+Math.cos(a1)*R,tY,oz+Math.sin(a1)*R),pb0=proj(ox+Math.cos(a0)*R,bY,oz+Math.sin(a0)*R),pb1=proj(ox+Math.cos(a1)*R,bY,oz+Math.sin(a1)*R);const br=.4+Math.cos(a0)*.3;tdCtx.beginPath();tdCtx.moveTo(pt0.px,pt0.py);tdCtx.lineTo(pt1.px,pt1.py);tdCtx.lineTo(pb1.px,pb1.py);tdCtx.lineTo(pb0.px,pb0.py);tdCtx.closePath();tdCtx.fillStyle=`rgba(${Math.round(col[0]*br)},${Math.round(col[1]*br)},${Math.round(col[2]*br)},.88)`;tdCtx.fill();}tdCtx.beginPath();for(let s=0;s<=SEG;s++){const a=s/SEG*Math.PI*2;const p=proj(ox+Math.cos(a)*R,tY,oz+Math.sin(a)*R);s===0?tdCtx.moveTo(p.px,p.py):tdCtx.lineTo(p.px,p.py);}tdCtx.closePath();tdCtx.fillStyle='rgba(120,200,255,.9)';tdCtx.fill();const top=proj(ox,tY,oz);const fs4=Math.max(8,W*.024);tdCtx.textAlign='center';if(mc){tdCtx.fillStyle=mc.color;tdCtx.font=`bold ${fs4}px monospace`;tdCtx.fillText(mc.icon+mc.type,top.px,top.py-10);}if(obj.dep){tdCtx.fillStyle='#ff6a00';tdCtx.font=`${fs4*.85}px monospace`;tdCtx.fillText('▼'+obj.dep.toFixed(2)+'m',top.px,top.py-22);}tdCtx.fillStyle='rgba(255,255,255,.6)';tdCtx.font=`${fs4*.75}px monospace`;tdCtx.fillText(obj.wCm+'×'+obj.hCm+'cm',top.px,top.py-34);});}
}
function gp3dBack(){goPage('data');setV('grid');}
function close3D(){const m=document.getElementById('modal3d');if(m)m.style.display='none';}
function stopData(){stopAuto();}
window.addEventListener('resize',()=>{
  if(document.getElementById('s-data').classList.contains('active')&&sCv){
    const w=document.getElementById('scan-view');const sw=w.offsetWidth||window.innerWidth,sh=w.offsetHeight||300;
    sCv.width=sw;sCv.height=sh;sCv.style.width=sw+'px';sCv.style.height=sh+'px';sCW=sw/COLS;sCH=sh/ROWS;drawScan();
  }
  if(document.getElementById('s-3d')&&document.getElementById('s-3d').classList.contains('active'))open3D();
});
/* ══ SONAR: 3 BANT — Sol Sarı(sabit) | Orta Mavi(akan) | Sağ Sarı(sabit) ══ */
let sonarPoll=null,sonarCtx=null,sonarMid=null,sonarW=0,sonarH=0,sonarVolt=0,sonarAnimId=null;
const BLOCK_H=12;
let sonarACTX=null,sonarBipTimer=null,sonarLastBip=0;

function drawSariBant(ctx,x,w,h){
  const grad=ctx.createLinearGradient(x,0,x+w,0);
  grad.addColorStop(0,'rgba(180,140,0,0.7)');
  grad.addColorStop(0.15,'rgba(255,210,0,1)');
  grad.addColorStop(0.5,'rgba(255,230,80,1)');
  grad.addColorStop(0.85,'rgba(255,210,0,1)');
  grad.addColorStop(1,'rgba(180,140,0,0.7)');
  ctx.fillStyle=grad;ctx.fillRect(x,0,w,h);
}

/* ── Sonar ses: ionic ile aynı modern bip ── */
function sonarGetAC(){
  if(!sonarACTX)sonarACTX=new(window.AudioContext||window.webkitAudioContext)();
  return sonarACTX;
}
function sonarPlayBip(volt){
  playModernBip(volt,sonarGetAC,_sM_sonar);
}
let _sonIv=0;
function sonarUpdateSound(volt){
  if(volt<0.35){if(sonarBipTimer){clearInterval(sonarBipTimer);sonarBipTimer=null;}_sonIv=0;return;} // sinyal yok
  const interval = volt>=1.5 ? 70 : volt<0.5 ? 380 : volt<0.8 ? 170 : 90;
  if(sonarBipTimer && interval===_sonIv) return;      // ayni kademe: ritmi bozma
  if(sonarBipTimer){clearInterval(sonarBipTimer);sonarBipTimer=null;}
  _sonIv=interval;
  sonarPlayBip(volt);
  sonarBipTimer=setInterval(()=>sonarPlayBip(sonarVolt),interval);
}

function initSonar(){
  const cv=document.getElementById('sonarCanvas');if(!cv)return;
  sonarW=window.screen.width||window.innerWidth||390;
  sonarH=window.screen.height||window.innerHeight||844;
  cv.width=sonarW;cv.height=sonarH;cv.style.width='100%';cv.style.height='100%';
  sonarCtx=cv.getContext('2d');
  const mW=Math.floor(sonarW/2);
  sonarMid=document.createElement('canvas');
  sonarMid.width=mW;sonarMid.height=sonarH;
  sonarMid.getContext('2d').fillStyle='#000020';
  sonarMid.getContext('2d').fillRect(0,0,mW,sonarH);
  sonarCtx.fillStyle='#000018';sonarCtx.fillRect(0,0,sonarW,sonarH);
  if(sonarAnimId)cancelAnimationFrame(sonarAnimId);
  renderSonar();
}

function addSonarData(volt){
  if(!sonarMid)return;
  const mc=sonarMid.getContext('2d');
  const mW=sonarMid.width,H=sonarMid.height;
  // Aşağı kaydır
  const img=mc.getImageData(0,0,mW,H-BLOCK_H);
  mc.putImageData(img,0,BLOCK_H);
  // Yeni satır — her zaman açık mavi
  const gBase=mc.createLinearGradient(0,0,mW,0);
  gBase.addColorStop(0,'rgba(10,80,180,0.3)');
  gBase.addColorStop(0.5,'rgba(40,160,255,0.55)');
  gBase.addColorStop(1,'rgba(10,80,180,0.3)');
  mc.fillStyle=gBase;mc.fillRect(0,0,mW,BLOCK_H);
  // Sinyal varsa: kırmızı bulut mavi içinde
  if(volt>=0.35){
    const strength=Math.min(1,(volt-0.35)/4.65);
    const cloudW=Math.round(mW*0.15+mW*0.7*strength);
    const startX=Math.floor((mW-cloudW)/2);
    const gRed=mc.createLinearGradient(startX,0,startX+cloudW,0);
    gRed.addColorStop(0,'rgba(200,0,0,0)');
    gRed.addColorStop(0.15,`rgba(255,20,0,${0.7+strength*0.3})`);
    gRed.addColorStop(0.5,`rgba(255,50,0,${0.9+strength*0.1})`);
    gRed.addColorStop(0.85,`rgba(255,20,0,${0.7+strength*0.3})`);
    gRed.addColorStop(1,'rgba(200,0,0,0)');
    mc.fillStyle=gRed;mc.fillRect(startX,0,cloudW,BLOCK_H);
    // İkinci kat — daha da kalın görünsün
    const gRed2=mc.createLinearGradient(startX,0,startX+cloudW,0);
    gRed2.addColorStop(0,'rgba(255,0,0,0)');
    gRed2.addColorStop(0.5,`rgba(255,0,0,${0.4+strength*0.4})`);
    gRed2.addColorStop(1,'rgba(255,0,0,0)');
    mc.fillStyle=gRed2;mc.fillRect(startX+cloudW*0.2,0,cloudW*0.6,BLOCK_H);
  }
  // Ses güncelle
  sonarUpdateSound(volt);
}

function renderSonar(){
  if(!sonarCtx||!sonarMid)return;
  const W=sonarW,H=sonarH;
  const sideW=Math.floor(W/4);
  const midW=W-sideW*2;
  const midBandX=sideW,sagSariX=sideW+midW;
  sonarCtx.fillStyle='#000018';sonarCtx.fillRect(0,0,W,H);
  drawSariBant(sonarCtx,0,sideW,H);
  sonarCtx.drawImage(sonarMid,midBandX,0);
  drawSariBant(sonarCtx,sagSariX,sideW,H);
  // Bant sınır çizgileri
  sonarCtx.strokeStyle='rgba(255,220,50,0.4)';sonarCtx.lineWidth=1.5;
  sonarCtx.beginPath();sonarCtx.moveTo(midBandX,0);sonarCtx.lineTo(midBandX,H);sonarCtx.stroke();
  sonarCtx.beginPath();sonarCtx.moveTo(sagSariX,0);sonarCtx.lineTo(sagSariX,H);sonarCtx.stroke();
  sonarAnimId=requestAnimationFrame(renderSonar);
}

function startSonar(){
  startPing();stopSonar();
  setTimeout(()=>{initSonar();sonarPoll=setInterval(fetchSonar,200);fetchSonar();},200);
}
function stopSonar(){
  if(sonarPoll){clearInterval(sonarPoll);sonarPoll=null;}
  if(sonarAnimId){cancelAnimationFrame(sonarAnimId);sonarAnimId=null;}
  if(sonarBipTimer){clearInterval(sonarBipTimer);sonarBipTimer=null;}
  sonarVolt=0;
  try{if(sonarACTX){sonarACTX.suspend();sonarACTX.close();sonarACTX=null;}}catch(e){}
}
let sonarFetching=false;
function fetchSonar(){
  if(sonarFetching)return;
  sonarFetching=true;
  fetch('/ionic',{signal:AbortSignal.timeout(600)}).then(r=>r.json()).then(d=>{sonarVolt=parseFloat(d.volt)||0;addSonarData(sonarVolt);})
    .catch(()=>{const t=Date.now()/1000;let v=0.8+Math.sin(t*.3)*.7+Math.sin(t*1.1)*.4+(Math.random()-.5)*.1;
      if(Math.random()<.05)v+=2.8+Math.random()*2;sonarVolt=Math.min(5,Math.max(0,v));addSonarData(sonarVolt);})
    .finally(()=>{sonarFetching=false;});
}

/* ══ TOAST ══ */
function toast(msg){const t=document.getElementById('toast');t.textContent=msg;t.classList.add('show');clearTimeout(t._t);t._t=setTimeout(()=>t.classList.remove('show'),2500);}

if('serviceWorker' in navigator)window.addEventListener('load',()=>navigator.serviceWorker.register('/sw.js').catch(()=>{}));

/* ══ ARKA PLAN / EKRAN AÇILINCA YENİDEN BAŞLAT ══ */
let _currentPage='menu';
const _origGoPage=goPage;
goPage=function(id){
  if(_currentPage==='menu' && id!=='menu') stopMenu();
  _currentPage=id;
  _origGoPage(id);
};

document.addEventListener('visibilitychange',()=>{
  if(document.visibilityState==='visible'){
    // Ekran tekrar açıldı — aktif modu yeniden başlat
    setTimeout(()=>{
      if(_currentPage==='ionic'){stopIonic();startIonic();}
      else if(_currentPage==='sonar'){stopSonar();startSonar();}
      else if(_currentPage==='freq'){stopFreqTx();startFreq();}
      else if(_currentPage==='menu'){startPing();}
    },300);
  } else {
    // Arka plana geçti — sesleri durdur (pil tasarrufu)
    if(sonarBipTimer){clearInterval(sonarBipTimer);sonarBipTimer=null;}
    if(bipTimer){clearInterval(bipTimer);bipTimer=null;}
  }
});

// ══ 4 TON SES SİSTEMİ ══
let _sM_ion=0,_sM_sonar=0;
function setSndM(m,which){
  const suf=which==='sonar'?'s':'';
  if(which==='sonar')_sM_sonar=m;else _sM_ion=m;
  [0,1,2,3].forEach(i=>{
    const b=document.getElementById('smb'+i+suf);
    if(!b)return;
    b.style.borderColor=i===m?'#ff6a00':'#1a1a1a';
    b.style.color=i===m?'#ff6a00':'#666';
    b.style.background=i===m?'rgba(255,106,0,.1)':'#0f0f0f';
  });
}

function playModernBip(volt,acGetter,sm){
  if(!sndOn)return;
  try{
    const ac=(acGetter||getAC)();
    const _sM=(sm!==undefined)?sm:_sM_ion;
    if(_sM===0){
      // KLASİK — cihazla AYNI: sabit 2440 Hz kare dalga, 40 ms bip (>=2.6V'ta ust uste = surekli)
      const f=2440, t=ac.currentTime, d=volt>=2.6?0.046:0.040;
      const o=ac.createOscillator(),g=ac.createGain();
      o.type='square'; o.frequency.value=f; o.frequency.setValueAtTime(f,t);
      g.gain.setValueAtTime(0,t); g.gain.linearRampToValueAtTime(0.18,t+0.003);
      g.gain.setValueAtTime(0.18,t+d-0.003); g.gain.linearRampToValueAtTime(0,t+d);
      o.connect(g);g.connect(ac.destination);
      o.start(t);o.stop(t+d+0.01);
    } else if(_sM===1){
      // RADAR: yükselen sweep
      const f=400+(volt/5)*600, d=0.12;
      const o=ac.createOscillator(),g=ac.createGain();
      o.type='sine';
      o.frequency.setValueAtTime(f*0.7,ac.currentTime);
      o.frequency.linearRampToValueAtTime(f*1.4,ac.currentTime+d);
      g.gain.setValueAtTime(0.18,ac.currentTime);
      g.gain.exponentialRampToValueAtTime(0.001,ac.currentTime+d);
      o.connect(g);g.connect(ac.destination);
      o.start();o.stop(ac.currentTime+d+0.01);
    } else if(_sM===2){
      // BOMBA: düşük gümbürtü
      const f=60+(volt/5)*80, d=0.18;
      const o=ac.createOscillator(),g=ac.createGain();
      o.type='sawtooth';
      o.frequency.setValueAtTime(f,ac.currentTime);
      o.frequency.linearRampToValueAtTime(f*0.5,ac.currentTime+d);
      g.gain.setValueAtTime(0.35,ac.currentTime);
      g.gain.exponentialRampToValueAtTime(0.001,ac.currentTime+d);
      o.connect(g);g.connect(ac.destination);
      o.start();o.stop(ac.currentTime+d+0.01);
    } else {
      // MELODİ: nota dizisi
      const ns=[261,330,392,523,659,784];
      const ni=Math.min(ns.length-1,Math.floor((volt/5)*ns.length));
      const f=ns[ni], d=0.15;
      const o=ac.createOscillator(),g=ac.createGain();
      o.type='triangle'; o.frequency.value=f;
      g.gain.setValueAtTime(0,ac.currentTime);
      g.gain.linearRampToValueAtTime(0.2,ac.currentTime+0.01);
      g.gain.exponentialRampToValueAtTime(0.001,ac.currentTime+d);
      o.connect(g);g.connect(ac.destination);
      o.start();o.stop(ac.currentTime+d+0.01);
    }
  }catch(e){}
}

// ══ GENEL BUTON TIK SESİ (tüm ekranlar) ══
document.addEventListener('click',function(e){
  const b=e.target.closest('button');
  if(!b||!sndOn)return;
  try{
    if(!aCTX)aCTX=new(window.AudioContext||window.webkitAudioContext)();
    const o=aCTX.createOscillator(),g=aCTX.createGain();
    o.type='square';o.frequency.value=1200;
    g.gain.setValueAtTime(.05,aCTX.currentTime);
    g.gain.exponentialRampToValueAtTime(.001,aCTX.currentTime+.04);
    o.connect(g);g.connect(aCTX.destination);
    o.start();o.stop(aCTX.currentTime+.04);
  }catch(err){}
},true);

</script>
</body>
</html>)rawliteral";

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
  Serial.println("Gradyometre v3.2 hazir. 192.168.4.1");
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
