// Quadcopter: 433 MHz radio + MPU6500/6250 stabilization + smoothing + slow-descent failsafe
//             + phone PID tuning page over WiFi (http://192.168.4.1)
// Board: ESP32 Dev Module.  PROPS OFF for every bench test.
//
// MPU mounting (camera space): sensor X = FRONT, Y = LEFT, Z = UP. No axis flips needed.
// Angle convention: roll > 0 = right side down, pitch > 0 = nose up.

#include <RH_ASK.h>
#include <SPI.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>

// ================== SETTINGS ==================
// Motors (us)
const int MOTOR_ARM   = 1000;   // signal while arming / motors off
const int MOTOR_IDLE  = 1250;   // lowest running value (throttle stick at the bottom)
const int MOTOR_MAX   = 1500;   // base throttle at full stick - TUNE FOR YOUR WEIGHT
const int MOTOR_LIMIT = 1700;   // no motor ever goes above this

// Attitude control
const float MAX_ANGLE    = 15.0f;   // degrees of tilt at full pitch/roll stick
const float YAW_STICK_US = 40.0f;   // yaw stick strength (us at full stick)
const float MAX_CORR     = 100.0f;  // max PID correction (us)
const float I_LIMIT      = 30.0f;   // integral limit (us)
const float MAX_TILT     = 60.0f;   // motors cut above this tilt (degrees)
const float PID_MIN_THR  = 1080.0f; // PID works only above this stick value

// Smoothing (throttle units: full stick range = 1000 units)
const float THR_RISE  = 300.0f;  // max throttle rise per second
const float THR_FALL  = 600.0f;  // max throttle fall per second
const float STICK_TAU = 0.15f;   // pitch/roll/yaw smoothing time constant (s)

// Link loss behaviour
const unsigned long SIGNAL_TIMEOUT_MS = 500;   // no packet for this long = link lost
const float FAILSAFE_FALL  = 60.0f;            // slow descent while the link is lost (units/s)
const float RECONNECT_RISE = 100.0f;           // gentle rise after the link comes back (units/s)
const unsigned long LANDED_STOP_MS = 2000;     // motors stop this long after reaching idle

// PID defaults, absolute limits and how fast live changes are applied (per second)
const float KP_DEF = 3.0f, KI_DEF = 0.3f, KD_DEF = 0.5f;
const float KP_MAX = 8.0f, KI_MAX = 1.5f, KD_MAX = 3.0f;
const float KP_RATE = 2.0f, KI_RATE = 0.5f, KD_RATE = 1.0f;

// Flip a sign to -1.0f if that axis reacts the wrong way
const float ROLL_SIGN = 1.0f, PITCH_SIGN = 1.0f, YAW_SIGN = 1.0f;
const float ROLL_STICK_SIGN = 1.0f, PITCH_STICK_SIGN = 1.0f;

const unsigned long ARMING_MS = 4000;   // ESC arming + gyro calibration: keep the drone STILL and LEVEL
const unsigned long LOOP_US   = 4000;   // control loop 250 Hz (use 5000 or 10000 if the ESCs misbehave)

const char* AP_NAME = "Drone-PID";
const char* AP_PASS = "12345678";       // at least 8 characters
// ==============================================

// Motor pins: M1 front-left, M2 rear-right, M3 front-right, M4 rear-left
const int MOTOR_PINS[4] = {14, 27, 26, 25};

// Radio: speed, RX pin (GPIO 5), unused TX pin, unused PTT pin
RH_ASK rf_driver(2000, 5, 32, 33);

struct DroneData {
  int16_t throttle;
  int16_t yaw;
  int16_t pitch;
  int16_t roll;
};
DroneData rx;

Preferences prefs;
WebServer server(80);

// Shared with the web task (other core)
volatile float gKp = KP_DEF, gKi = KI_DEF, gKd = KD_DEF;   // gains in use
volatile float tKp = KP_DEF, tKi = KI_DEF, tKd = KD_DEF;   // gains requested from the phone
volatile bool killed = false, motorsSpinning = false, linkOk = false, enabled = false, fault = false;
volatile bool needRaise = false;   // after a reset: throttle must go up, then down, to enable
volatile float gRoll = 0, gPitch = 0, gThrPct = 0;
volatile int gOut[4] = {1000, 1000, 1000, 1000};

// MPU6500 / MPU6250
const uint8_t MPU_ADDR = 0x68;
const float GYRO_SCALE = 65.5f;     // LSB per deg/s at +-500 dps
const float ACC_SCALE  = 8192.0f;   // LSB per g at +-4 g
const float RAD2DEG    = 57.29578f;

float gxOff = 0, gyOff = 0;
float roll = 0, pitch = 0, rollRate = 0, pitchRate = 0;
float rollI = 0, pitchI = 0;
float thrS = 1000, rollS = 0, pitchS = 0, yawS = 0;   // smoothed stick values
int imuFails = 0;
bool wasLost = false, recovering = false;

unsigned long lastPacketMs = 0, packetCount = 0, lastPrintMs = 0, lastLoopUs = 0, maxWorkUs = 0, idleSinceMs = 0;
const int LED_PIN = 2;

// ---------- small helpers ----------
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

float approach(float cur, float target, float maxStep) {
  if (target > cur) return fminf(cur + maxStep, target);
  return fmaxf(cur - maxStep, target);
}

float stickNorm(int v) {   // 1000..2000 -> -1..+1 with a small dead zone
  float s = (constrain(v, 1000, 2000) - 1500) / 500.0f;
  return (fabsf(s) < 0.04f) ? 0.0f : s;
}

// ---------- ESC pulses made in software ----------
void sendPulses(const int us[4]) {
  int w[4];
  bool high[4] = {true, true, true, true};
  int remaining = 4;
  for (int i = 0; i < 4; i++) w[i] = constrain(us[i], 1000, 2000);
  for (int i = 0; i < 4; i++) digitalWrite(MOTOR_PINS[i], HIGH);
  unsigned long t = micros();
  while (remaining > 0) {
    unsigned long e = micros() - t;
    for (int i = 0; i < 4; i++) {
      if (high[i] && e >= (unsigned long)w[i]) {
        digitalWrite(MOTOR_PINS[i], LOW);
        high[i] = false;
        remaining--;
      }
    }
  }
}

// ---------- MPU ----------
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t read16() {
  int16_t hi = Wire.read();
  int16_t lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

// MPU is mounted with X to the FRONT, Y to the LEFT, Z UP (no flips needed).
// Outputs follow the same convention as MPU_Test.ino:
//   gx = roll rate  (right side down = positive)
//   gy = pitch rate (nose up = positive)
bool readMPU(float &ax, float &ay, float &az, float &gx, float &gy) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  int16_t rax = read16(), ray = read16(), raz = read16();
  read16();                       // temperature
  int16_t rgx = read16(), rgy = read16();
  read16();                       // gz (not used)
  ax =  rax / ACC_SCALE;
  ay =  ray / ACC_SCALE;
  az =  raz / ACC_SCALE;
  gx =  rgx / GYRO_SCALE;
  gy = -rgy / GYRO_SCALE;         // minus: gyro Y turns the nose DOWN when positive
  return true;
}

// ---------- Radio ----------
void pollRadio() {
  uint8_t buf[RH_ASK_MAX_MESSAGE_LEN];
  uint8_t len = sizeof(buf);
  if (rf_driver.recv(buf, &len)) {
    if (len == sizeof(DroneData)) {
      memcpy(&rx, buf, sizeof(DroneData));
      lastPacketMs = millis();
      packetCount++;
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      if (needRaise) {
        // After a reset: the throttle stick must first go UP a little...
        if (rx.throttle > 1150) needRaise = false;
      } else if (!enabled && !killed && !fault && rx.throttle < 1050) {
        // ...and then DOWN again before the motors are enabled
        enabled = true;
        idleSinceMs = 0;
        Serial.println(">>> MOTORS ENABLED <<<");
      }
    }
  }
}

// ---------- Web page (your index.html is inserted here) ----------
const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>PID Tuner</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
:root{--bg:#0f141b;--p:#19212b;--t:#f2f6fa;--d:#97a4b3;--r:#ff3b30;--y:#ffd400;--g:#3ddc84}
html,body{margin:0;background:var(--bg);color:var(--t);font:18px/1.3 system-ui,sans-serif}
body{padding:8px 10px 150px}
main{display:grid;gap:10px}
@media(min-width:640px){main{grid-template-columns:1fr 1fr;align-items:start}}
section{display:grid;gap:10px}
button{font:inherit;font-weight:700;color:var(--t);background:#2a3645;border:0;border-radius:12px;min-height:52px;padding:0 14px}
button:active{filter:brightness(1.4)}
button:disabled,input:disabled{opacity:.35}
.w{width:100%}
#ul{background:#245b9e;font-size:20px;min-height:58px}
#ul.on{background:var(--y);color:#000}
#nc{display:none;position:sticky;top:0;z-index:5;margin:-8px -10px 8px;padding:14px;background:var(--r);color:#fff;font-size:24px;font-weight:800;text-align:center}
.g{background:var(--p);border-radius:14px;padding:10px 12px;border-left:7px solid var(--c)}
.h{display:flex;align-items:baseline;gap:10px}
.h b{font-size:26px;color:var(--c);min-width:2.1em}
.v{font-size:36px;font-weight:800;font-variant-numeric:tabular-nums}
.u{margin-left:auto;color:var(--d);font-size:15px;text-align:right}
.u i{display:block;font-style:normal;color:var(--t);font-size:24px;font-variant-numeric:tabular-nums}
.s{display:flex;gap:8px;align-items:center;margin-top:4px}
.pm{width:60px;font-size:32px;padding:0}
input[type=range]{-webkit-appearance:none;appearance:none;background:none;height:56px;margin:0;flex:1;min-width:0}
input[type=range]::-webkit-slider-runnable-track{height:14px;border-radius:7px;background:#2f3c4c}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:44px;height:44px;margin-top:-15px;border-radius:50%;background:var(--c);border:3px solid #fff}
input[type=range]::-moz-range-track{height:14px;border-radius:7px;background:#2f3c4c}
input[type=range]::-moz-range-thumb{width:38px;height:38px;border-radius:50%;background:var(--c);border:3px solid #fff}
.row{display:flex;gap:10px}.row button{flex:1}
.t3{display:flex;gap:8px}
.t{flex:1;background:var(--p);border-radius:12px;padding:8px 4px;text-align:center}
.t small{display:block;color:var(--d);font-size:14px}
.t b{font-size:28px;font-variant-numeric:tabular-nums}
.ok b{color:var(--g)}.er b{color:var(--r)}.y b{color:var(--y)}
.r{display:flex;align-items:center;gap:8px;font-size:16px}
.r span{width:2.4em;color:var(--d)}.r em{width:3.4em;text-align:right;font-style:normal;font-variant-numeric:tabular-nums}
.bar{flex:1;height:14px;background:#2f3c4c;border-radius:7px;overflow:hidden}
.bar i{display:block;height:100%;width:0;background:var(--g)}
#th{background:#4fc3f7}
.bds{display:flex;gap:6px;flex-wrap:wrap}
.bd{flex:1;text-align:center;padding:10px 6px;border-radius:10px;background:#222c38;color:#667384;font-weight:800;font-size:15px}
.bd.on{background:var(--r);color:#fff}
.lg{font-size:15px;color:var(--d)}
canvas{width:100%;height:130px;background:#0b1016;border-radius:10px;display:block}
#m{position:fixed;left:0;right:0;bottom:calc(92px + env(safe-area-inset-bottom));margin:0 10px;padding:10px;border-radius:10px;background:#fff;color:#000;font-weight:700;text-align:center;z-index:6}
#m:empty{display:none}
#k{position:fixed;left:0;right:0;bottom:0;z-index:7;min-height:0;height:calc(84px + env(safe-area-inset-bottom));padding-bottom:env(safe-area-inset-bottom);border-radius:0;background:var(--r);color:#fff;font-size:34px;font-weight:900;letter-spacing:1px}
@media(max-height:480px){body{padding-bottom:84px}#k{height:calc(60px + env(safe-area-inset-bottom));font-size:26px}#m{bottom:calc(68px + env(safe-area-inset-bottom))}}
</style></head><body>
<div id="nc">NO CONNECTION</div>
<main>
<section>
<button id="rs" class="w" style="display:none;background:var(--y);color:#000;font-size:20px;min-height:58px">Reset after KILL (re-arm)</button>
<button id="ul" class="w">Unlock tuning</button>
<div id="gs" style="display:grid;gap:10px"></div>
<div class="row"><button class="lk" data-p="Safe">Safe</button><button class="lk" data-p="Default">Default</button></div>
<button id="sv" class="w">Save values</button>
</section>
<section>
<div class="t3"><div class="t" id="tl"><small>Link</small><b id="li">--</b></div><div class="t" id="tg"><small>Good</small><b id="gd">0</b></div><div class="t" id="tb"><small>Bad</small><b id="bd">0</b></div></div>
<div class="t3"><div class="t"><small>Roll</small><b id="ro">0</b></div><div class="t"><small>Pitch</small><b id="pi">0</b></div></div>
<div class="r"><span>Thr</span><div class="bar"><i id="th"></i></div><em id="tv">0%</em></div>
<div id="mo" style="display:grid;gap:6px"></div>
<div class="bds"><span class="bd" id="b_en">ENABLED</span><span class="bd" id="b_kill">KILLED</span><span class="bd" id="b_fault">SENSOR FAULT</span></div>
<div class="lg"><b style="color:#4fc3f7">Roll</b> / <b style="color:#ffa726">Pitch</b> last 15 s</div>
<canvas id="cv"></canvas>
</section>
</main>
<div id="m"></div>
<button id="k">KILL MOTORS</button>
<script>
var $=function(i){return document.getElementById(i)},
G=[["kp","KP",8,.1,1,"#4fc3f7"],["ki","KI",1.5,.05,2,"#b4e04a"],["kd","KD",3,.05,2,"#f0a24a"]],
P={Safe:[2,0,.3],Default:[3,.3,.5]},
req={},inited=0,locked=1,touching=0,fails=0,dt,mt,H=[];
function get(u,ms){var a=new AbortController(),t=setTimeout(function(){a.abort()},ms);
 return fetch(u,{signal:a.signal,cache:"no-store"}).then(function(r){return r.text()}).finally(function(){clearTimeout(t)})}
function say(s){$("m").textContent=s;clearTimeout(mt);mt=setTimeout(function(){$("m").textContent=""},5000)}
$("gs").innerHTML=G.map(function(g){var k=g[0];return '<div class="g" style="--c:'+g[5]+'"><div class="h"><b>'+g[1]+'</b><span class="v" id="r_'+k+'">-</span><span class="u">in use<i id="u_'+k+'">-</i></span></div><div class="s"><button class="lk pm" data-k="'+k+'" data-d="-1">\u2212</button><input class="lk" type="range" id="s_'+k+'" min="0" max="'+g[2]+'" step="'+g[3]+'"><button class="lk pm" data-k="'+k+'" data-d="1">+</button></div></div>'}).join("");
$("mo").innerHTML=[1,2,3,4].map(function(n){return '<div class="r"><span>M'+n+'</span><div class="bar"><i id="m'+n+'"></i></div><em id="mv'+n+'">-</em></div>'}).join("");
function lock(){document.querySelectorAll(".lk").forEach(function(e){e.disabled=locked});$("ul").textContent=locked?"Unlock tuning":"Tuning unlocked - tap to lock";$("ul").className="w"+(locked?"":" on")}
$("ul").onclick=function(){locked=!locked;lock()};lock();
function setG(k,v){var g=G.filter(function(x){return x[0]==k})[0];v=Math.min(g[2],Math.max(0,Math.round(v/g[3])*g[3]));req[k]=v;$("s_"+k).value=v;$("r_"+k).textContent=v.toFixed(g[4])}
function queue(n){clearTimeout(dt);dt=setTimeout(send,n||250)}
function send(){get("/set?kp="+req.kp.toFixed(2)+"&ki="+req.ki.toFixed(2)+"&kd="+req.kd.toFixed(2),2000).then(say,function(){say("Set FAILED - no reply")})}
G.forEach(function(g){var k=g[0],s=$("s_"+k);
 s.onpointerdown=s.ontouchstart=function(){touching=1};
 s.onpointerup=s.onpointercancel=s.ontouchend=function(){touching=0};
 s.oninput=function(){setG(k,+s.value)};
 s.onchange=function(){touching=0;setG(k,+s.value);queue()}});
document.querySelectorAll(".pm").forEach(function(b){b.onclick=function(){var k=b.dataset.k,g=G.filter(function(x){return x[0]==k})[0];setG(k,req[k]+b.dataset.d*g[3]);queue()}});
document.querySelectorAll("[data-p]").forEach(function(b){b.onclick=function(){P[b.dataset.p].forEach(function(v,i){setG(G[i][0],v)});queue(50)}});
$("sv").onclick=function(){get("/save",3000).then(say,function(){say("Save FAILED - no reply")})};
$("rs").onclick=function(){get("/reset",3000).then(say,function(){say("Reset FAILED - no reply")})};
$("k").onclick=function(){navigator.vibrate&&navigator.vibrate([300,100,300]);say("KILL sent...");
 (function t(n){get("/kill",1500).then(say,function(){n?t(n-1):say("KILL FAILED - check connection!")})})(2)};
function bar(i,p){$(i).style.width=Math.max(0,Math.min(100,p))+"%"}
function draw(){var c=$("cv"),d=devicePixelRatio||1,w=c.width=c.clientWidth*d,h=c.height=c.clientHeight*d,x=c.getContext("2d"),n=Date.now(),m=10;
 H.forEach(function(p){m=Math.max(m,Math.abs(p[1]),Math.abs(p[2]))});
 x.strokeStyle="#334";x.beginPath();x.moveTo(0,h/2);x.lineTo(w,h/2);x.stroke();
 x.fillStyle="#97a4b3";x.font=11*d+"px sans-serif";x.fillText("\u00b1"+Math.ceil(m)+"\u00b0",4,12*d);
 [[1,"#4fc3f7"],[2,"#ffa726"]].forEach(function(a){x.strokeStyle=a[1];x.lineWidth=2*d;x.beginPath();
  H.forEach(function(p,j){var X=w-(n-p[0])/15000*w,Y=h/2-p[a[0]]/m*h*.45;j?x.lineTo(X,Y):x.moveTo(X,Y)});x.stroke()})}
function render(s){
 if(!inited&&!touching){G.forEach(function(g){setG(g[0],s[g[0]])});inited=1}
 G.forEach(function(g){$("u_"+g[0]).textContent=s[g[0]].toFixed(g[4])});
 $("li").textContent=s.link?"OK":"LOST";$("tl").className="t "+(s.link?"ok":"er");
 $("gd").textContent=s.good;$("bd").textContent=s.bad;
 $("tg").className="t"+(s.bad>.1*(s.good+s.bad)?" y":"");$("tb").className=$("tg").className;
 $("ro").textContent=s.roll.toFixed(1)+"\u00b0";$("pi").textContent=s.pitch.toFixed(1)+"\u00b0";
 bar("th",s.thr);$("tv").textContent=s.thr+"%";
 for(var n=1;n<5;n++){bar("m"+n,(s["m"+n]-1000)/10);$("mv"+n).textContent=s["m"+n]}
 $("b_en").className="bd"+(s.en?" on":"");$("b_kill").className="bd"+(s.kill?" on":"");$("b_fault").className="bd"+(s.fault?" on":"");
 $("rs").style.display=s.kill?"block":"none";
 var t=Date.now();H.push([t,s.roll,s.pitch]);while(H[0][0]<t-15000)H.shift();draw()}
function poll(){var t0=Date.now();
 get("/status",1000).then(function(r){render(JSON.parse(r));fails=0}).catch(function(){fails++}).then(function(){
  $("nc").style.display=fails>1?"block":"none";setTimeout(poll,Math.max(0,500-(Date.now()-t0)))})}
poll();
function wl(){try{navigator.wakeLock.request("screen").catch(function(){})}catch(e){}}
wl();document.onvisibilitychange=function(){document.visibilityState=="visible"&&wl()};
</script></body></html>
)rawliteral";

void handleRoot() { server.send(200, "text/html", PAGE); }

void handleSet() {
  if (server.hasArg("kp")) tKp = clampf(server.arg("kp").toFloat(), 0.0f, KP_MAX);
  if (server.hasArg("ki")) tKi = clampf(server.arg("ki").toFloat(), 0.0f, KI_MAX);
  if (server.hasArg("kd")) tKd = clampf(server.arg("kd").toFloat(), 0.0f, KD_MAX);
  String m = "Requested  KP " + String((float)tKp, 2) + "  KI " + String((float)tKi, 2) + "  KD " + String((float)tKd, 2);
  server.send(200, "text/plain", m);
}

void handleStatus() {
  char json[360];
  snprintf(json, sizeof(json),
    "{\"link\":%d,\"good\":%u,\"bad\":%u,\"roll\":%.1f,\"pitch\":%.1f,\"thr\":%d,"
    "\"m1\":%d,\"m2\":%d,\"m3\":%d,\"m4\":%d,\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.2f,"
    "\"en\":%d,\"kill\":%d,\"fault\":%d}",
    (int)linkOk, (unsigned)rf_driver.rxGood(), (unsigned)rf_driver.rxBad(),
    (float)gRoll, (float)gPitch, (int)gThrPct,
    (int)gOut[0], (int)gOut[1], (int)gOut[2], (int)gOut[3],
    (float)gKp, (float)gKi, (float)gKd,
    (int)(enabled && !killed), (int)killed, (int)fault);
  server.send(200, "application/json", json);
}

void handleSave() {
  if (motorsSpinning) {   // flash writes can disturb the radio, so only when motors are off
    server.send(200, "text/plain", "NOT saved: motors are running. Land first.");
    return;
  }
  prefs.begin("pid", false);
  prefs.putFloat("kp", tKp);
  prefs.putFloat("ki", tKi);
  prefs.putFloat("kd", tKd);
  prefs.end();
  server.send(200, "text/plain", "Saved. These values load at the next power-up.");
}

void handleKill() {
  killed = true;
  server.send(200, "text/plain", "KILLED. Motors are off. Use Reset (or power-cycle) to fly again.");
}

// Reset after a KILL, only when it is safe to do so
void handleReset() {
  if (!killed) {
    server.send(200, "text/plain", "Not killed - nothing to reset.");
  } else if (fault) {
    server.send(200, "text/plain", "NOT reset: sensor fault. Power-cycle the drone.");
  } else if (!linkOk) {
    server.send(200, "text/plain", "NOT reset: no radio link. Switch the remote on.");
  } else if (rx.throttle > 1050) {
    server.send(200, "text/plain", "NOT reset: put the throttle stick all the way DOWN first.");
  } else if (fabsf((float)gRoll) > 30.0f || fabsf((float)gPitch) > 30.0f) {
    server.send(200, "text/plain", "NOT reset: the drone is tilted. Place it level first.");
  } else {
    enabled = false;
    needRaise = true;
    killed = false;
    server.send(200, "text/plain", "RESET. Motors stay off. Raise the throttle stick a little, then lower it to enable.");
  }
}

void webTask(void *p) {
  for (;;) {
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ---------- Setup ----------
void setup() {
  Serial.begin(115200);
  delay(1500);
  pinMode(LED_PIN, OUTPUT);
  for (int i = 0; i < 4; i++) {
    pinMode(MOTOR_PINS[i], OUTPUT);
    digitalWrite(MOTOR_PINS[i], LOW);
  }

  if (!rf_driver.init()) Serial.println("RF receiver init FAILED");
  else Serial.println("RF receiver ready.");

  Wire.begin(21, 22);
  Wire.setClock(400000);
  mpuWrite(0x6B, 0x01);   // wake up, gyro clock
  delay(100);
  mpuWrite(0x1A, 0x03);   // gyro low-pass about 42 Hz
  mpuWrite(0x1B, 0x08);   // gyro +-500 dps
  mpuWrite(0x1C, 0x08);   // accel +-4 g
  mpuWrite(0x1D, 0x03);   // accel low-pass about 44 Hz

  // Load saved gains
  prefs.begin("pid", true);
  tKp = clampf(prefs.getFloat("kp", KP_DEF), 0.0f, KP_MAX);
  tKi = clampf(prefs.getFloat("ki", KI_DEF), 0.0f, KI_MAX);
  tKd = clampf(prefs.getFloat("kd", KD_DEF), 0.0f, KD_MAX);
  prefs.end();
  gKp = tKp; gKi = tKi; gKd = tKd;

  // WiFi access point + web server (runs on the other core)
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_NAME, AP_PASS);
  WiFi.setTxPower(WIFI_POWER_11dBm);
  server.on("/", handleRoot);
  server.on("/set", handleSet);
  server.on("/status", handleStatus);
  server.on("/save", handleSave);
  server.on("/kill", handleKill);
  server.on("/reset", handleReset);
  server.begin();
  xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);
  Serial.print("WiFi network: "); Serial.print(AP_NAME);
  Serial.print("  open http://"); Serial.println(WiFi.softAPIP());

  // Arming period: send 1000us to the ESCs and calibrate the gyro (keep the drone STILL and LEVEL)
  Serial.println("Arming ESCs and calibrating gyro... keep the drone still.");
  int armSig[4] = {MOTOR_ARM, MOTOR_ARM, MOTOR_ARM, MOTOR_ARM};
  double sgx = 0, sgy = 0, sax = 0, say = 0, saz = 0;
  int n = 0;
  unsigned long t0 = millis(), lastPulse = 0;
  while (millis() - t0 < ARMING_MS) {
    if (millis() - lastPulse >= 20) {
      lastPulse = millis();
      sendPulses(armSig);
    }
    float ax, ay, az, gx, gy;
    if (readMPU(ax, ay, az, gx, gy)) {
      sgx += gx; sgy += gy;
      sax += ax; say += ay; saz += az;
      n++;
    }
    delay(2);
  }

  if (n < 100) {
    fault = true;
    Serial.println("MPU not found! Motors disabled.");
  } else {
    gxOff = sgx / n;
    gyOff = sgy / n;
    float mx = sax / n, my = say / n, mz = saz / n;
    roll  = atan2f(my, mz) * RAD2DEG * ROLL_SIGN;
    pitch = atan2f(-mx, sqrtf(my * my + mz * mz)) * RAD2DEG * PITCH_SIGN;
    Serial.println("Ready. Put the throttle stick DOWN to enable the motors.");
  }
  lastLoopUs = micros();
}

// ---------- Main loop ----------
void loop() {
  pollRadio();

  unsigned long nowUs = micros();
  if (nowUs - lastLoopUs < LOOP_US) return;
  float dt = (nowUs - lastLoopUs) / 1e6f;
  lastLoopUs = nowUs;
  if (dt > 0.02f) dt = 0.02f;
  unsigned long nowMs = millis();

  bool signalOk = (packetCount > 0) && (nowMs - lastPacketMs < SIGNAL_TIMEOUT_MS);
  linkOk = signalOk;

  // 1. Attitude from gyro + accelerometer
  float ax, ay, az, gx, gy;
  if (readMPU(ax, ay, az, gx, gy)) {
    imuFails = 0;
    rollRate  = (gx - gxOff) * ROLL_SIGN;
    pitchRate = (gy - gyOff) * PITCH_SIGN;
    float accRoll  = atan2f(ay, az) * RAD2DEG * ROLL_SIGN;
    float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG * PITCH_SIGN;
    roll  = 0.98f * (roll  + rollRate  * dt) + 0.02f * accRoll;
    pitch = 0.98f * (pitch + pitchRate * dt) + 0.02f * accPitch;
  } else if (++imuFails > 25) {
    killed = true;
  }

  // 2. Stick targets, or the failsafe when the link is lost
  float thrT = 1000, pT = 0, rT = 0, yT = 0;
  float riseRate = THR_RISE, fallRate = THR_FALL;
  if (signalOk) {
    if (wasLost) {
      wasLost = false;
      recovering = true;
      Serial.println(">>> LINK BACK: ramping gently to the stick position <<<");
    }
    thrT = constrain(rx.throttle, 1000, 2000);
    pT = stickNorm(rx.pitch);
    rT = stickNorm(rx.roll);
    yT = stickNorm(rx.yaw);
    if (recovering) {
      riseRate = RECONNECT_RISE;
      if (fabsf(thrS - thrT) < 20.0f) recovering = false;
    }
  } else if (packetCount > 0) {
    if (!wasLost) {
      wasLost = true;
      recovering = false;
      Serial.println("!!! LINK LOST: slow descent !!!");
    }
    fallRate = FAILSAFE_FALL;   // throttle target stays 1000, sticks centered (level)
  }

  // 3. Smoothing: throttle slew limit, low-pass on the other sticks
  thrS = approach(thrS, thrT, ((thrT > thrS) ? riseRate : fallRate) * dt);
  float a = dt / (STICK_TAU + dt);
  pitchS += a * (pT - pitchS);
  rollS  += a * (rT - rollS);
  yawS   += a * (yT - yawS);

  // 4. Live gain changes from the phone, applied gradually
  gKp = approach(gKp, tKp, KP_RATE * dt);
  gKi = approach(gKi, tKi, KI_RATE * dt);
  gKd = approach(gKd, tKd, KD_RATE * dt);
  float kp = gKp, ki = gKi, kd = gKd;

  // 5. Failsafe landing: once at idle for LANDED_STOP_MS with no link, stop the motors
  if (enabled && !killed && !signalOk && thrS <= 1010.0f) {
    if (idleSinceMs == 0) idleSinceMs = nowMs;
    if (nowMs - idleSinceMs >= LANDED_STOP_MS) {
      enabled = false;
      thrS = 1000;
      idleSinceMs = 0;
      Serial.println("Failsafe landing complete: motors STOPPED. Throttle stick down to re-enable.");
    }
  } else {
    idleSinceMs = 0;
  }

  // 6. Safety checks
  bool run = enabled && !killed && !fault;
  if (run && (fabsf(roll) > MAX_TILT || fabsf(pitch) > MAX_TILT)) {
    killed = true;
    run = false;
    Serial.println("!!! TILT LIMIT: motors cut !!!");
  }

  // 7. PID + motor mixing
  int out[4] = {MOTOR_ARM, MOTOR_ARM, MOTOR_ARM, MOTOR_ARM};
  if (run) {
    float base = MOTOR_IDLE + (thrS - 1000.0f) * (MOTOR_MAX - MOTOR_IDLE) / 1000.0f;
    float rollOut = 0, pitchOut = 0, yawOut = 0;

    if (thrS > PID_MIN_THR) {
      float rollTarget  = rollS  * MAX_ANGLE * ROLL_STICK_SIGN;
      float pitchTarget = pitchS * MAX_ANGLE * PITCH_STICK_SIGN;
      float rollErr  = rollTarget  - roll;
      float pitchErr = pitchTarget - pitch;

      rollI  = clampf(rollI  + rollErr  * dt * ki, -I_LIMIT, I_LIMIT);
      pitchI = clampf(pitchI + pitchErr * dt * ki, -I_LIMIT, I_LIMIT);

      rollOut  = clampf(kp * rollErr  + rollI  - kd * rollRate,  -MAX_CORR, MAX_CORR);
      pitchOut = clampf(kp * pitchErr + pitchI - kd * pitchRate, -MAX_CORR, MAX_CORR);
      yawOut   = YAW_SIGN * yawS * YAW_STICK_US;
    } else {
      rollI = 0;
      pitchI = 0;
    }

    float o[4];
    o[0] = base + rollOut - pitchOut + yawOut;   // M1 front-left
    o[1] = base - rollOut + pitchOut + yawOut;   // M2 rear-right
    o[2] = base - rollOut - pitchOut - yawOut;   // M3 front-right
    o[3] = base + rollOut + pitchOut - yawOut;   // M4 rear-left
    for (int i = 0; i < 4; i++) out[i] = constrain((int)o[i], MOTOR_IDLE, MOTOR_LIMIT);
  } else {
    thrS = 1000; rollI = 0; pitchI = 0;
  }

  // 8. Telemetry for the web page
  motorsSpinning = (out[0] > MOTOR_ARM + 10) || (out[1] > MOTOR_ARM + 10) ||
                   (out[2] > MOTOR_ARM + 10) || (out[3] > MOTOR_ARM + 10);
  gRoll = roll; gPitch = pitch; gThrPct = (thrS - 1000.0f) / 10.0f;
  for (int i = 0; i < 4; i++) gOut[i] = out[i];

  // 9. Send the pulses to the ESCs
  sendPulses(out);

  unsigned long work = micros() - nowUs;
  if (work > maxWorkUs) maxWorkUs = work;

  // 10. Status line once a second
  if (nowMs - lastPrintMs > 1000) {
    lastPrintMs = nowMs;
    const char* state = killed ? "KILLED" : (!enabled ? "DISABLED" : (!signalOk ? "FAILSAFE" : (recovering ? "RECOVERING" : "NORMAL")));
    Serial.printf("%-10s thr %3.0f%% roll %5.1f pitch %5.1f | KP %.2f KI %.2f KD %.2f | M %d %d %d %d | good %u bad %u | loop max %lu us\n",
                  state, (thrS - 1000.0f) / 10.0f, roll, pitch,
                  kp, ki, kd, out[0], out[1], out[2], out[3],
                  (unsigned)rf_driver.rxGood(), (unsigned)rf_driver.rxBad(), maxWorkUs);
    maxWorkUs = 0;
  }
}
