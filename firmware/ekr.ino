#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <Wire.h>

// ---------- TUNABLES ----------
const char* ssid        = "UDI-Motor-Test";
const char* password    = "password123";   // min 8 chars
const int   MOTOR_COUNT = 2;
const int   motorPins[MOTOR_COUNT] = {25, 26};  // DevKit V1 D25, D26
const int   MOTOR_L     = 0;
const int   MOTOR_R     = 1;
const int   pwmFreq       = 10000;
const int   pwmResolution = 8;

// Mixing / safety
const unsigned long FAILSAFE_MS = 800;
const float STEER_GAIN      = 0.50f;
const int   THROTTLE_DEADBAND = 5;
const int   STEER_DB          = 12;        // stick units below which heading hold engages

// Servo = ELEVATOR (25° to 160°, neutral at 65°)
const int   SERVO_PIN       = 27;
const int   SERVO_FREQ      = 50;
const int   SERVO_RES       = 16;
const int   SERVO_MIN_US    = 500;
const int   SERVO_MAX_US    = 2500;
const int   SERVO_MIN_DEG   = 25;
const int   SERVO_MAX_DEG   = 160;
const int   SERVO_START_DEG = 65;

// Pitch auto-level tuning (these are DEFAULTS; the UI sliders change them live, reset on reboot)
// (flip PITCH_SERVO_SIGN to -1.0f if elevator moves the wrong way)
const float PITCH_SERVO_SIGN = 1.0f;
float PITCH_KP         = 0.6f;    // servo deg per deg of pitch error
float PITCH_KD         = 0.08f;   // servo deg per deg/s of pitch rate (damping)
float PITCH_DEADBAND   = 1.0f;    // deg (continuous deadband, no step at the edge)
float PITCH_MAX_CORR   = 20.0f;   // max servo deflection (deg)
float PITCH_TARGET     = 0.0f;    // deg; try +2..+4 only if it keeps sinking
float PITCH_RATE_LP    = 0.2f;    // gyro-rate smoothing (0..1, lower = smoother)
float PITCH_OUT_LP     = 0.3f;    // servo-output smoothing (0..1)
const unsigned long SERVO_UPDATE_MS = 20;   // servo only reads PWM at 50 Hz anyway
float CORR_MAX_STEP    = 8.0f;    // deg per update (~400 deg/s), only clips noise spikes

// MPU6050
const int   IMU_SDA   = 21;
const int   IMU_SCL   = 22;
const uint8_t IMU_ADDR = 0x68;
const float PITCH_SIGN = 1.0f;
const float ROLL_SIGN  = 1.0f;
const float YAW_SIGN   = 1.0f;
float CF_ALPHA   = 0.995f;       // was 0.98: trust gyro more, ignore thrust accel
// Motor differential signs (+1 or -1). Flip one if that correction pushes the craft the wrong way.
//   outL = t + diff,  outR = t - diff,  diff = steer + roll-level + heading-hold
const float STEER_MOTOR_SIGN = 1.0f;   // pilot steer stick  -> L/R differential
const float ROLL_MOTOR_SIGN  = 1.0f;   // roll auto-level    -> L/R differential
const float YAW_MOTOR_SIGN   = -1.0f;  // yaw / heading hold -> L/R differential  (INVERTED)
// Keep re-learning the gyro zero-rate offset while the board sits still (stops slow heading creep)
#define GYRO_AUTOBIAS 1
const float YAW_DEADBAND = 0.25f;      // deg/s: yaw rate below this is treated as 0 when still

// Telemetry for the web dashboard (HTTP, polled by the page)
const unsigned long TELEM_MS = 25;     // sample rate: 40 Hz
const int           RING     = 64;     // samples kept (~1.6 s)
const int           TELEM_MAX_PER_REPLY = 8;
// ------------------------------

const int SERVO_CH = MOTOR_COUNT;

WebServer server(80);
unsigned long lastCmdMs = 0;
bool armed = false;
int outL = 0, outR = 0;
int pilotServoDeg = SERVO_START_DEG;
int servoDeg      = SERVO_START_DEG;

bool  imuOk = false;
float gBiasX = 0, gBiasY = 0, gBiasZ = 0;
float imuPitch = 0, imuRoll = 0, imuYaw = 0;
float pitchOff = 0, rollOff = 0;

// Stabilisation state
float hdgSetpoint = 0;
bool  hdgHoldActive = false;
float lastPitchRate = 0, pitchCorrF = 0;   // pitch D-term rate (filtered) and smoothed servo correction

// Telemetry state
// (type must be defined up here: the Arduino IDE auto-generates function prototypes
//  at the top of the file, and fmtSample() below takes a Sample)
struct Sample {
  uint32_t n, ms;
  uint32_t ca;
  int16_t  t, s, l, r, sv, pv;
  uint8_t  a, i, hh;
  float    p, ro, y, yr, ax, ay, az, gx, gy, gz;
};
int   lastT = 0, lastS = 0;
float lastAx = 0, lastAy = 0, lastAz = 0;
float lastGx = 0, lastGy = 0, lastGz = 0, lastYawRate = 0;

const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no, viewport-fit=cover">
  <meta name="theme-color" content="#1c1c1e">
  <title>WIG Remote</title>
  <style>
    :root {
      --bg: #1c1c1e;
      --panel: #2c2c2e;
      --panel-border: #3a3a3c;
      --txt: #f5f5f7;
      --mut: #8e8e93;
      --acc: #30d158;
      --amb: #ff9f0a;
      --red: #ff453a;
      --blue: #0a84ff;
      --shadow: rgba(0,0,0,0.55);
    }
    * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; }
    html, body {
      margin: 0; min-height: 100%; background: var(--bg);
      font-family: -apple-system, BlinkMacSystemFont, "Helvetica Neue", "Segoe UI", Roboto, sans-serif;
      color: var(--txt);
      user-select: none; -webkit-user-select: none; -webkit-touch-callout: none;
      overscroll-behavior: none;
    }
    body { padding: 10px 10px 24px; }
    .app { max-width: 480px; margin: 0 auto; }

    .status {
      display: flex; align-items: center; gap: 8px;
      margin-bottom: 10px;
    }
    .pill {
      padding: 5px 11px; border-radius: 999px;
      font-size: 11px; font-weight: 700; letter-spacing: 0.04em;
      background: linear-gradient(180deg, #3a3a3c, #2c2c2e);
      color: var(--mut);
      box-shadow: inset 0 1px 0 rgba(255,255,255,0.08), 0 1px 3px var(--shadow);
    }
    .pill.ok  { background: linear-gradient(180deg, #34c759, #248a3d); color: #fff; }
    .pill.bad { background: linear-gradient(180deg, #ff453a, #c9342b); color: #fff; }

    .actions { display: flex; gap: 10px; margin-bottom: 12px; }
    .btn {
      border: 0; border-radius: 14px; padding: 14px 12px;
      font-size: 15px; font-weight: 800; letter-spacing: 0.03em;
      cursor: pointer; color: #fff;
      box-shadow: 0 3px 8px var(--shadow), inset 0 1px 0 rgba(255,255,255,0.25);
    }
    .btn:active { filter: brightness(0.88); transform: translateY(1px); }
    .arm {
      flex: 2;
      background: linear-gradient(180deg, #ffd60a, #ff9f0a);
      color: #1c1c1e; border: 1px solid #cc7a00;
    }
    .arm.on {
      background: linear-gradient(180deg, #30d158, #248a3d);
      border-color: #1a6b2e; color: #fff;
    }
    .stop {
      flex: 1;
      background: linear-gradient(180deg, #ff6961, #ff453a);
      border: 1px solid #c9342b;
    }

    .panel {
      background: linear-gradient(180deg, #323234, #2c2c2e);
      border: 1px solid var(--panel-border);
      border-radius: 16px;
      padding: 10px 8px;
      box-shadow: 0 4px 12px var(--shadow), inset 0 1px 0 rgba(255,255,255,0.06);
    }
    .lab {
      font-size: 10px; letter-spacing: 0.08em; text-transform: uppercase;
      color: var(--mut); text-align: center; margin-bottom: 6px; font-weight: 600;
      white-space: nowrap; overflow: hidden; text-overflow: ellipsis;
    }
    .val {
      font-size: 13px; font-weight: 700; text-align: center; margin-top: 6px;
      font-variant-numeric: tabular-nums; color: var(--txt);
      white-space: nowrap;
    }

    .grid {
      display: grid;
      grid-template-columns: 92px 1fr 92px;
      gap: 8px;
      margin-bottom: 10px;
      align-items: stretch;
    }
    .col { display: flex; flex-direction: column; min-width: 0; }

    .track {
      position: relative; flex: 1; min-height: 230px;
      background: linear-gradient(90deg, #0a0a0c, #141416 20%, #0a0a0c);
      border: 1px solid #000;
      border-radius: 16px;
      touch-action: none; overflow: hidden;
      box-shadow: inset 0 3px 10px rgba(0,0,0,0.7), inset 0 -1px 0 rgba(255,255,255,0.04);
    }
    .track.off { opacity: 0.42; pointer-events: none; }

    #thrFill {
      position: absolute; left: 0; right: 0; bottom: 0; height: 0%;
      background: linear-gradient(to top, #0a7a3e, #30d158 70%, #5ce07a);
      opacity: 0.9;
      border-radius: 0 0 14px 14px;
    }
    #thrLimit {
      position: absolute; left: 3px; right: 3px; height: 2px;
      background: var(--red); border-radius: 1px;
      box-shadow: 0 0 4px rgba(255,69,58,0.6);
    }
    #thrHandle {
      position: absolute; left: 5px; right: 5px; height: 20px;
      margin-bottom: -10px; bottom: 0%;
      border-radius: 10px;
      background: linear-gradient(180deg, #f5f5f7 0%, #d1d1d6 45%, #a1a1a6 100%);
      box-shadow: 0 3px 8px rgba(0,0,0,0.55), inset 0 1px 0 #fff, inset 0 -1px 0 rgba(0,0,0,0.2);
      border: 1px solid #8e8e93;
    }

    .knob {
      position: absolute;
      width: 44px; height: 44px;
      border-radius: 50%;
      background: radial-gradient(circle at 32% 28%, #ffffff 0%, #f0f0f5 18%, #c7c7cc 55%, #8e8e93 100%);
      box-shadow:
        0 4px 12px rgba(0,0,0,0.55),
        inset 0 2px 3px rgba(255,255,255,0.9),
        inset 0 -2px 4px rgba(0,0,0,0.25);
      border: 1px solid #6e6e73;
    }
    .knob::after {
      content: "";
      position: absolute; inset: 9px;
      border-radius: 50%;
      background: radial-gradient(circle at 35% 30%, rgba(255,255,255,0.55), transparent 60%);
      pointer-events: none;
    }
    #eleKnob { left: 50%; margin-left: -22px; top: 50%; margin-top: -22px; }
    #strKnob { top: 50%; margin-top: -22px; left: 50%; margin-left: -22px; }

    .gate::before {
      content: ""; position: absolute; background: #3a3a3c; border-radius: 2px;
    }
    .vgate::before {
      left: 50%; top: 10%; bottom: 10%; width: 5px; margin-left: -2.5px;
      box-shadow: inset 0 0 3px rgba(0,0,0,0.6);
    }
    .hgate::before {
      top: 50%; left: 8%; right: 8%; height: 5px; margin-top: -2.5px;
      box-shadow: inset 0 0 3px rgba(0,0,0,0.6);
    }
    .tick { position: absolute; background: #5a5a5e; }
    .vgate .tick { left: 26%; right: 26%; height: 2px; top: 50%; }
    .hgate .tick { top: 28%; bottom: 28%; width: 2px; left: 50%; }
    .elbl {
      position: absolute; left: 0; right: 0; text-align: center;
      font-size: 9px; color: var(--mut); letter-spacing: 0.06em;
      pointer-events: none; font-weight: 600;
    }

    #ball {
      width: 100%; height: auto; aspect-ratio: 1;
      display: block; margin: 0 auto 6px;
      border-radius: 50%;
      box-shadow: 0 4px 14px rgba(0,0,0,0.5), inset 0 0 0 1px rgba(255,255,255,0.08);
    }
    .read {
      display: flex; justify-content: space-between; text-align: center;
      margin-bottom: 6px; gap: 2px;
    }
    .read div { flex: 1; min-width: 0; }
    .read small {
      display: block; font-size: 9px; letter-spacing: 0.06em;
      color: var(--mut); text-transform: uppercase; font-weight: 600;
    }
    .read b {
      font-size: 14px; font-variant-numeric: tabular-nums;
      white-space: nowrap;
    }
    .mini {
      background: linear-gradient(180deg, #3a3a3c, #2c2c2e);
      color: var(--txt); border: 1px solid #4a4a4c;
      border-radius: 10px; padding: 8px 4px;
      font-size: 11px; font-weight: 700; width: 100%;
      cursor: pointer; margin-bottom: 8px;
      box-shadow: 0 2px 5px var(--shadow), inset 0 1px 0 rgba(255,255,255,0.1);
    }
    .mini:active { filter: brightness(1.15); }
    .mot {
      font-size: 11px; color: var(--mut);
      display: grid; grid-template-columns: 14px 1fr 34px;
      align-items: center; gap: 4px; margin-top: 4px;
    }
    .mot i {
      display: block; height: 7px; border-radius: 4px;
      background: #0d0d0f; overflow: hidden;
      box-shadow: inset 0 1px 3px rgba(0,0,0,0.7);
    }
    .mot i s {
      display: block; height: 100%; width: 0%;
      background: linear-gradient(90deg, #0a84ff, #64d2ff);
      text-decoration: none; border-radius: 3px;
    }
    .mot em {
      font-style: normal; text-align: right;
      font-variant-numeric: tabular-nums; color: var(--txt); font-size: 11px;
    }

    .steer { margin-bottom: 10px; }
    .steer .htrack {
      position: relative; height: 60px;
      background: linear-gradient(180deg, #0a0a0c, #141416 30%, #0a0a0c);
      border: 1px solid #000; border-radius: 16px;
      touch-action: none; overflow: hidden;
      box-shadow: inset 0 3px 10px rgba(0,0,0,0.7), inset 0 -1px 0 rgba(255,255,255,0.04);
    }
    .htrack.off { opacity: 0.42; pointer-events: none; }
    .steer .row {
      display: flex; justify-content: space-between; align-items: center;
      font-size: 11px; color: var(--mut); margin-top: 6px; font-weight: 600;
    }
    .steer .row b { color: var(--txt); font-variant-numeric: tabular-nums; font-size: 13px; }

    details {
      margin-top: 10px; color: var(--mut); font-size: 13px;
      background: var(--panel); border: 1px solid var(--panel-border);
      border-radius: 14px; padding: 4px 12px 10px;
    }
    summary {
      cursor: pointer; padding: 8px 2px; font-weight: 600; color: var(--txt);
      list-style: none;
    }
    summary::-webkit-details-marker { display: none; }
    details label { display: block; margin-top: 12px; font-size: 12px; }
    details label span { color: var(--txt); font-weight: 700; }
    details .chk { display: flex; align-items: center; gap: 8px; margin-top: 10px; }
    input[type=range] {
      width: 100%; height: 28px; margin: 4px 0 0;
      accent-color: var(--acc);
    }
    input[type=checkbox] {
      width: 20px; height: 20px; accent-color: var(--acc);
    }
    .help {
      margin-top: 12px; font-size: 11px; line-height: 1.45; color: var(--mut);
    }
  </style>
</head>
<body oncontextmenu="return false">
<div class="app">

  <div class="status">
    <span id="link" class="pill bad">LINK</span>
    <span id="imuP" class="pill">IMU</span>
  </div>

  <div class="actions">
    <button id="arm" class="btn arm" onclick="toggleArm()">ARM</button>
    <button class="btn stop" onclick="eStop()">STOP</button>
  </div>

  <div class="grid">
    <div class="panel col">
      <div class="lab">Throttle</div>
      <div id="thr" class="track off">
        <div id="thrFill"></div>
        <div id="thrLimit"></div>
        <div id="thrHandle"></div>
      </div>
      <div class="val" id="thrVal">0%</div>
    </div>

    <div class="panel">
      <div class="lab">Attitude</div>
      <canvas id="ball" width="180" height="180"></canvas>
      <div class="read">
        <div><small>Pitch</small><b id="nP">0°</b></div>
        <div><small>Roll</small><b id="nR">0°</b></div>
        <div><small>Hdg</small><b id="nY">0°</b></div>
      </div>
      <button class="mini" onclick="zeroImu()">ZERO LEVEL & HDG</button>
      <div class="mot"><span>L</span><i><s id="bL"></s></i><em id="oL">0%</em></div>
      <div class="mot"><span>R</span><i><s id="bR"></s></i><em id="oR">0%</em></div>
    </div>

    <div class="panel col">
      <div class="lab">Elevator</div>
      <div id="ele" class="track gate vgate">
        <div class="tick"></div>
        <div class="elbl" style="top:7px">UP</div>
        <div class="elbl" style="bottom:7px">DN</div>
        <div id="eleKnob" class="knob"></div>
      </div>
      <div class="val" id="eleVal">65°</div>
    </div>
  </div>

  <div class="panel steer">
    <div class="lab">Steer</div>
    <div id="str" class="htrack gate hgate off">
      <div class="tick"></div>
      <div id="strKnob" class="knob"></div>
    </div>
    <div class="row">
      <span>← LEFT</span>
      <b id="strVal">0</b>
      <span>RIGHT →</span>
    </div>
  </div>

  <details>
    <summary>Tuning</summary>
    <div id="tuneBox"></div>
    <div class="help" id="tuneOut" style="font-family:ui-monospace,Menlo,monospace;white-space:pre;user-select:text;-webkit-user-select:text"></div>
    <label>Throttle limit: <span id="tlv">100</span>%
      <input type="range" id="tl" min="10" max="100" value="100" oninput="setLimit(this.value)"></label>
    <label>Steer authority: <span id="sav">60</span>%
      <input type="range" id="sa" min="10" max="100" value="60" oninput="steerAuth=+this.value; sav.innerText=this.value"></label>
    <label>Steer trim: <span id="trv">0</span>
      <input type="range" id="tr" min="-30" max="30" value="0" oninput="trim=+this.value; trv.innerText=this.value"></label>
    <label>Elevator neutral: <span id="nev">65</span>°
      <input type="range" id="ne" min="25" max="160" value="65" oninput="setNeutral(this.value)"></label>
    <label class="chk"><input type="checkbox" id="inv" onchange="elevInvert=this.checked; sendElev()"> Invert elevator</label>
    <label class="chk"><input type="checkbox" id="hold" onchange="elevHold=this.checked"> Hold elevator (no spring return)</label>
    <div class="help">
      Self-calibrating pitch-level + roll-level + heading-hold are active when armed.<br>
      Move steer stick → free steering. Release stick → holds new heading.<br>
      Keys: W/S throttle · A/D steer · ↑/↓ elevator · X cut · Space stop
    </div>
  </details>
</div>

<script>
  const HB_MS        = 100;
  const NET_TIMEOUT  = 350;
  const LINK_MISSES  = 3;
  const KEY_STEP     = 5;
  const SERVO_TX_MS  = 50;
  const SV_MIN = 25, SV_MAX = 160;
  const KNOB_TRAVEL  = 0.42;

  let thr = 0, steer = 0, trim = 0, steerAuth = 60, thrLimit = 100;
  let elev = 0, neutral = 65, elevInvert = false, elevHold = false, svSynced = false;
  let armed = false, busy = false, misses = 0;
  const $ = id => document.getElementById(id);
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

  function elevToDeg(e) {
    if (elevInvert) e = -e;
    const d = e >= 0 ? neutral + e / 100 * (SV_MAX - neutral) : neutral + e / 100 * (neutral - SV_MIN);
    return Math.round(clamp(d, SV_MIN, SV_MAX));
  }
  function degToElev(d) {
    let e = d >= neutral
      ? (SV_MAX > neutral ? (d - neutral) / (SV_MAX - neutral) * 100 : 0)
      : (neutral > SV_MIN ? (d - neutral) / (neutral - SV_MIN) * 100 : 0);
    return clamp(elevInvert ? -e : e, -100, 100);
  }

  function ui() {
    $('thrFill').style.height = thr + '%';
    $('thrHandle').style.bottom = thr + '%';
    $('thrLimit').style.bottom = thrLimit + '%';
    $('thrVal').innerText = Math.round(thr) + '%';
    $('strKnob').style.left = (50 + steer * KNOB_TRAVEL) + '%';
    $('strVal').innerText = Math.round(steer);
    $('eleKnob').style.top = (50 - elev * KNOB_TRAVEL) + '%';
    $('eleVal').innerHTML = elevToDeg(elev) + '°';
    $('thr').classList.toggle('off', !armed);
    $('str').classList.toggle('off', !armed);
    $('arm').classList.toggle('on', armed);
    $('arm').innerText = armed ? 'ARMED' : 'ARM';
  }

  function setThr(v) { thr = armed ? clamp(v, 0, 100) : 0; ui(); }
  function setSteer(v) { steer = armed ? clamp(v, -100, 100) : 0; ui(); }
  function setLimit(v) { thrLimit = +v; $('tlv').innerText = v; ui(); }

  function setElev(v) { elev = clamp(v, -100, 100); ui(); sendElev(); }
  function sendElev() { ui(); sendServo(elevToDeg(elev)); }
  function setNeutral(v) { neutral = +v; $('nev').innerText = v; sendElev(); }

  function toggleArm() {
    if (armed) { disarm(); return; }
    thr = 0; steer = 0; armed = true; ui(); hb();
  }
  function disarm() { armed = false; thr = 0; steer = 0; ui(); hb(); }
  function eStop() { disarm(); }

  function drag(el, onMove, onEnd) {
    el.addEventListener('pointerdown', e => {
      el.setPointerCapture(e.pointerId);
      el.classList.add('active');
      onMove(e, el.getBoundingClientRect());
    });
    el.addEventListener('pointermove', e => {
      if (el.hasPointerCapture(e.pointerId)) onMove(e, el.getBoundingClientRect());
    });
    const end = () => { el.classList.remove('active'); if (onEnd) onEnd(); };
    el.addEventListener('pointerup', end);
    el.addEventListener('pointercancel', end);
  }
  drag($('thr'), (e, r) => setThr((1 - (e.clientY - r.top) / r.height) * 100));
  drag($('str'), (e, r) => setSteer(((e.clientX - r.left) / r.width - 0.5) / KNOB_TRAVEL * 100), () => setSteer(0));
  drag($('ele'), (e, r) => setElev((0.5 - (e.clientY - r.top) / r.height) / KNOB_TRAVEL * 100),
       () => { if (!elevHold) setElev(0); });

  addEventListener('keydown', e => {
    if (e.repeat) return;
    const k = e.key.toLowerCase();
    if (k === ' ') { eStop(); e.preventDefault(); }
    else if (k === 'x') setThr(0);
    else if (k === 'w') setThr(thr + KEY_STEP);
    else if (k === 's') setThr(thr - KEY_STEP);
    else if (k === 'a' || k === 'arrowleft') setSteer(-100);
    else if (k === 'd' || k === 'arrowright') setSteer(100);
    else if (k === 'arrowup') { setElev(100); e.preventDefault(); }
    else if (k === 'arrowdown') { setElev(-100); e.preventDefault(); }
  });
  addEventListener('keyup', e => {
    const k = e.key.toLowerCase();
    if (['a', 'd', 'arrowleft', 'arrowright'].includes(k)) setSteer(0);
    if (['arrowup', 'arrowdown'].includes(k) && !elevHold) setElev(0);
  });

  const bc = $('ball'), bx = bc.getContext('2d');
  const BN = 180, BR = BN / 2;
  const bImg = bx.createImageData(BN, BN);
  const D2R = Math.PI / 180, R2D = 180 / Math.PI;
  let lastBall = '';

  function mul(a, b) {
    const o = [];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++)
      o[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
    return o;
  }

  function drawBall(pitch, roll, yaw) {
    const key = pitch.toFixed(1) + roll.toFixed(1) + yaw.toFixed(0);
    if (key === lastBall) return;
    lastBall = key;
    const a = -yaw * D2R, t = pitch * D2R, b = -roll * D2R;
    const Ry = [Math.cos(a), 0, Math.sin(a), 0, 1, 0, -Math.sin(a), 0, Math.cos(a)];
    const Rx = [1, 0, 0, 0, Math.cos(t), -Math.sin(t), 0, Math.sin(t), Math.cos(t)];
    const Rz = [Math.cos(b), -Math.sin(b), 0, Math.sin(b), Math.cos(b), 0, 0, 0, 1];
    const M = mul(Ry, mul(Rx, Rz));
    const d = bImg.data;
    for (let py = 0; py < BN; py++) {
      for (let px = 0; px < BN; px++) {
        const i = (py * BN + px) * 4;
        const x = (px + 0.5 - BR) / BR, y = (BR - py - 0.5) / BR;
        const r2 = x * x + y * y;
        if (r2 > 1) { d[i + 3] = 0; continue; }
        const z = -Math.sqrt(1 - r2);
        const wy = M[3] * x + M[4] * y + M[5] * z;
        const wx = M[0] * x + M[1] * y + M[2] * z;
        const wz = M[6] * x + M[7] * y + M[8] * z;
        const lat = Math.asin(clamp(wy, -1, 1)) * R2D;
        const lon = Math.atan2(wx, -wz) * R2D;
        const cl = Math.max(0.05, Math.cos(lat * D2R));
        let r, g, bl;
        if (lat >= 0) { r = 40; g = 140; bl = 230; } else { r = 150; g = 92; bl = 40; }
        const dlat = Math.abs(((lat + 15 + 360) % 30) - 15);
        if (Math.abs(lat) < 2.2) { r = g = bl = 255; }
        else if (dlat < 1.1) { r = g = bl = 225; }
        if (Math.abs(lat) < 82) {
          const dlon = Math.abs(((lon + 15 + 360) % 30) - 15) * cl;
          if (dlon < 1.1) {
            if (Math.abs(lon) < 3 / cl && Math.abs(lon) < 12) { r = 255; g = 71; bl = 87; }
            else { r = g = bl = 225; }
          }
        }
        const sh = 0.55 + 0.45 * (-z);
        d[i] = r * sh; d[i + 1] = g * sh; d[i + 2] = bl * sh; d[i + 3] = 255;
      }
    }
    bx.putImageData(bImg, 0, 0);
    bx.lineWidth = 3; bx.strokeStyle = '#3a3a3c';
    bx.beginPath(); bx.arc(BR, BR, BR - 1.5, 0, 6.2832); bx.stroke();
    bx.strokeStyle = '#ff9f0a'; bx.fillStyle = '#ff9f0a'; bx.lineWidth = 3; bx.lineCap = 'round';
    bx.beginPath(); bx.arc(BR, BR, 4, 0, 6.2832); bx.fill();
    bx.beginPath();
    bx.moveTo(BR - 44, BR); bx.lineTo(BR - 14, BR);
    bx.moveTo(BR + 14, BR); bx.lineTo(BR + 44, BR);
    bx.moveTo(BR, BR - 14); bx.lineTo(BR, BR - 26);
    bx.stroke();
  }
  drawBall(0, 0, 0);

  function zeroImu() { fetch('/zero').catch(() => {}); }

  function linkState(ok) {
    const l = $('link');
    l.className = 'pill ' + (ok ? 'ok' : 'bad');
    l.innerText = ok ? 'LINK OK' : 'LINK LOST';
    if (!ok) $('imuP').className = 'pill';
  }

  async function hb() {
    if (busy) return;
    busy = true;
    const t = Math.round(thr / 100 * 255 * thrLimit / 100);
    const s = clamp(Math.round(steer * steerAuth / 100 + trim), -100, 100);
    const ctl = new AbortController();
    const to = setTimeout(() => ctl.abort(), NET_TIMEOUT);
    try {
      const r = await fetch('/ctl?t=' + t + '&s=' + s + '&arm=' + (armed ? 1 : 0), { signal: ctl.signal, cache: 'no-store' });
      const d = await r.json();
      misses = 0; linkState(true);
      if (!tuneLoaded) { tuneLoaded = true; tuneLoad(); }
      if (armed && !d.a) { armed = false; thr = 0; steer = 0; ui(); }
      $('oL').innerText = Math.round(d.l / 255 * 100) + '%';
      $('oR').innerText = Math.round(d.r / 255 * 100) + '%';
      $('bL').style.width = (d.l / 255 * 100) + '%';
      $('bR').style.width = (d.r / 255 * 100) + '%';
      if (!svSynced && typeof d.sv === 'number') {
        svSynced = true; elev = degToElev(d.sv); ui();
      }
      if (typeof d.sv === 'number') {
        $('eleVal').innerHTML = d.sv + '°';
      }
      const imu = $('imuP');
      imu.className = 'pill ' + (d.i ? 'ok' : 'bad');
      imu.innerText = d.i ? 'IMU OK' : 'NO IMU';
      if (d.i) {
        drawBall(d.p, d.ro, d.y);
        $('nP').innerHTML = d.p.toFixed(1) + '°';
        $('nR').innerHTML = d.ro.toFixed(1) + '°';
        $('nY').innerHTML = Math.round(d.y) + '°';
      }
    } catch (e) {
      if (++misses >= LINK_MISSES) {
        linkState(false);
        if (armed) { armed = false; thr = 0; steer = 0; ui(); }
      }
    }
    clearTimeout(to);
    busy = false;
  }
  setInterval(hb, HB_MS);

  let svLast = 0, svTimer = null, svVal = 65;
  function sendServo(a) {
    svVal = a;
    const now = Date.now();
    clearTimeout(svTimer);
    if (now - svLast >= SERVO_TX_MS) {
      svLast = now;
      fetch('/servo?a=' + a).catch(() => {});
    } else {
      svTimer = setTimeout(() => {
        svLast = Date.now();
        fetch('/servo?a=' + svVal).catch(() => {});
      }, SERVO_TX_MS);
    }
  }


  // ---- live pitch-loop tuning ----
  // [key, label, min, max, step, C name, decimals]
  const TUNE = [
    ['kp',   'Pitch Kp (P gain)',       0,    2,     0.05,  'PITCH_KP',       2],
    ['kd',   'Pitch Kd (damping)',      0,    0.3,   0.005, 'PITCH_KD',       3],
    ['rlp',  'Rate LP (D smoothing)',   0.05, 1,     0.05,  'PITCH_RATE_LP',  2],
    ['olp',  'Output LP (servo smooth)',0.05, 1,     0.05,  'PITCH_OUT_LP',   2],
    ['db',   'Deadband (deg)',          0,    4,     0.1,   'PITCH_DEADBAND', 1],
    ['mx',   'Max correction (deg)',    5,    45,    1,     'PITCH_MAX_CORR', 0],
    ['tg',   'Pitch target (deg)',     -8,    8,     0.5,   'PITCH_TARGET',   1],
    ['slew', 'Slew (deg / 20 ms)',      1,    30,    1,     'CORR_MAX_STEP',  0],
    ['cf',   'CF alpha (gyro trust)',   0.95, 0.999, 0.001, 'CF_ALPHA',       3]
  ];
  const tv = {};
  let tuneLoaded = false, tunePend = {}, tuneTimer = null;

  (function buildTune() {
    $('tuneBox').innerHTML = '<div style="color:var(--txt);font-weight:700;margin-top:6px">Pitch loop (live)</div>' +
      TUNE.map(t => '<label>' + t[1] + ': <span id="tv_' + t[0] + '">-</span>' +
        '<input type="range" id="ts_' + t[0] + '" min="' + t[2] + '" max="' + t[3] + '" step="' + t[4] +
        '" oninput="tuneSet(\'' + t[0] + '\',this.value)"></label>').join('');
  })();

  function tuneShow() {
    $('tuneOut').textContent = TUNE.filter(t => tv[t[0]] !== undefined)
      .map(t => 'float ' + t[5] + ' = ' + (+tv[t[0]]).toFixed(t[6] + 1) + 'f;').join('\n');
  }
  function tuneSet(k, v) {
    const t = TUNE.find(x => x[0] === k);
    tv[k] = +v;
    $('tv_' + k).innerText = (+v).toFixed(t[6]);
    tunePend[k] = v;
    tuneShow();
    clearTimeout(tuneTimer);
    tuneTimer = setTimeout(tuneFlush, 80);
  }
  function tuneFlush() {
    const q = Object.keys(tunePend).map(k => k + '=' + tunePend[k]).join('&');
    tunePend = {};
    if (q) fetch('/tune?' + q, { cache: 'no-store' }).catch(() => {});
  }
  async function tuneLoad() {
    try {
      const d = await (await fetch('/tune', { cache: 'no-store' })).json();
      TUNE.forEach(t => {
        if (typeof d[t[0]] !== 'number') return;
        tv[t[0]] = d[t[0]];
        $('ts_' + t[0]).value = d[t[0]];
        $('tv_' + t[0]).innerText = d[t[0]].toFixed(t[6]);
      });
      tuneShow();
    } catch (e) { tuneLoaded = false; }
  }

  ui();
</script>
</body>
</html>
)rawliteral";

void writePWM(int idx, int val) {
  #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcWrite(motorPins[idx], val);
  #else
    ledcWrite(idx, val);
  #endif
}

void writeServo(int deg) {
  deg = constrain(deg, SERVO_MIN_DEG, SERVO_MAX_DEG);
  servoDeg = deg;
  uint32_t us   = map(deg, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  uint32_t duty = (uint32_t)((uint64_t)us * ((1UL << SERVO_RES) - 1) / (1000000UL / SERVO_FREQ));
  #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcWrite(SERVO_PIN, duty);
  #else
    ledcWrite(SERVO_CH, duty);
  #endif
}

// PD pitch stabiliser: P on angle error, D on gyro pitch rate, output low-pass smoothed
void updateStabilizedServo() {
  float target = 0.0f;
  if (armed && imuOk) {
    float err = PITCH_TARGET - (imuPitch - pitchOff);        // want PITCH_TARGET
    // continuous deadband (no step at the edge)
    if (err > PITCH_DEADBAND)       err -= PITCH_DEADBAND;
    else if (err < -PITCH_DEADBAND) err += PITCH_DEADBAND;
    else                            err = 0;
    target = PITCH_SERVO_SIGN * (PITCH_KP * err - PITCH_KD * lastPitchRate);
    target = constrain(target, -PITCH_MAX_CORR, PITCH_MAX_CORR);
  }
  pitchCorrF += PITCH_OUT_LP * (target - pitchCorrF);        // smooth output (runs at full rate)
  static unsigned long lastWrMs = 0;
  static float corrApplied = 0;
  unsigned long nowMs = millis();
  if (nowMs - lastWrMs < SERVO_UPDATE_MS) return;            // write servo at 50 Hz max
  lastWrMs = nowMs;
  corrApplied += constrain(pitchCorrF - corrApplied, -CORR_MAX_STEP, CORR_MAX_STEP);  // slew-limit stabiliser only
  int targetDeg = constrain((int)roundf(pilotServoDeg + corrApplied), SERVO_MIN_DEG, SERVO_MAX_DEG);
  if (targetDeg != servoDeg) writeServo(targetDeg);
}

void killMotors() {
  for (int i = 0; i < MOTOR_COUNT; i++) {
    writePWM(i, 0);
  }
  outL = outR = 0;
  armed = false;
  hdgHoldActive = false;
  updateStabilizedServo();
}

bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool imuRead(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)IMU_ADDR, 14) != 14) return false;
  int16_t r[7];
  for (int i = 0; i < 7; i++) {
    r[i] = (int16_t)((Wire.read() << 8) | Wire.read());
  }
  ax = r[0] / 16384.0f;  ay = r[1] / 16384.0f;  az = r[2] / 16384.0f;
  gx = r[4] / 65.5f;     gy = r[5] / 65.5f;     gz = r[6] / 65.5f;
  return true;
}

void imuBegin() {
  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(100000);          // 100 kHz I2C
  Wire.setTimeOut(20);
  imuOk = imuWrite(0x6B, 0x00);
  if (!imuOk) return;
  imuWrite(0x1A, 0x03);
  imuWrite(0x1B, 0x08);
  imuWrite(0x1C, 0x00);
  delay(100);

  float sx = 0, sy = 0, sz = 0, sax = 0, say = 0, saz = 0;
  const int N = 400;
  int good = 0;
  for (int i = 0; i < N; i++) {
    float ax, ay, az, gx, gy, gz;
    if (imuRead(ax, ay, az, gx, gy, gz)) {
      sx += gx; sy += gy; sz += gz; sax += ax; say += ay; saz += az; good++;
    }
    delay(3);
  }
  if (good < N / 2) { imuOk = false; return; }
  gBiasX = sx / good; gBiasY = sy / good; gBiasZ = sz / good;
  float ax = sax / good, ay = say / good, az = saz / good;
  imuPitch = PITCH_SIGN * atan2f(ax, sqrtf(ay * ay + az * az)) * 57.29578f;
  imuRoll  = ROLL_SIGN  * atan2f(ay, az) * 57.29578f;
  imuYaw   = 0;
}

void imuUpdate() {
  if (!imuOk) return;
  static unsigned long lastUs = 0;
  unsigned long now = micros();
  if (lastUs != 0 && now - lastUs < 5000) return;
  float dt = lastUs == 0 ? 0.005f : (now - lastUs) / 1e6f;
  if (dt > 0.1f) dt = 0.005f;
  lastUs = now;

  float ax, ay, az, gx, gy, gz;
  if (!imuRead(ax, ay, az, gx, gy, gz)) return;
  gx -= gBiasX; gy -= gBiasY; gz -= gBiasZ;

#if GYRO_AUTOBIAS
  {
    // Board is "still" when all rates are tiny, gravity is ~1 g and the motors are not driving.
    float amag0 = sqrtf(ax * ax + ay * ay + az * az);
    bool driving = armed && (outL > 0 || outR > 0);
    if (!driving && fabsf(gx) < 1.5f && fabsf(gy) < 1.5f && fabsf(gz) < 1.5f &&
        amag0 > 0.93f && amag0 < 1.07f) {
      gBiasX += gx * 0.0005f;            // ~10 s time constant at 200 Hz
      gBiasY += gy * 0.0005f;
      gBiasZ += gz * 0.0005f;
      if (fabsf(gz) < YAW_DEADBAND) gz = 0;
    }
  }
#endif

  // keep latest raw values for telemetry
  lastAx = ax; lastAy = ay; lastAz = az;
  lastGx = gx; lastGy = gy; lastGz = gz;

  float pRate = PITCH_SIGN * -gy;
  float rRate = ROLL_SIGN  *  gx;
  float yRate = YAW_SIGN   * -gz;
  lastYawRate = yRate;
  lastPitchRate += PITCH_RATE_LP * (pRate - lastPitchRate);   // filtered pitch rate for D term

  imuPitch += pRate * dt;
  imuRoll  += rRate * dt;
  imuYaw   += yRate * dt;
  if (imuYaw >= 360.0f) imuYaw -= 360.0f;
  if (imuYaw < 0.0f)    imuYaw += 360.0f;

  float mag = sqrtf(ax * ax + ay * ay + az * az);
  if (mag > 0.8f && mag < 1.2f) {
    float aP = PITCH_SIGN * atan2f(ax, sqrtf(ay * ay + az * az)) * 57.29578f;
    float aR = ROLL_SIGN  * atan2f(ay, az) * 57.29578f;
    imuPitch = CF_ALPHA * imuPitch + (1.0f - CF_ALPHA) * aP;
    imuRoll  = CF_ALPHA * imuRoll  + (1.0f - CF_ALPHA) * aR;
  }

  // Update elevator servo continuously at IMU rate (200 Hz)
  updateStabilizedServo();
}

float wrap180(float a) {
  while (a >  180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

void handleRoot() {
  server.send_P(200, "text/html", index_html);
}

void handleCtl() {
  int  t       = constrain(server.arg("t").toInt(), 0, 255);
  int  s       = constrain(server.arg("s").toInt(), -100, 100);
  bool wantArm = server.arg("arm") == "1";

  lastCmdMs = millis();
  lastT = wantArm ? t : 0;
  lastS = wantArm ? s : 0;

  if (!wantArm) {
    killMotors();
  } else {
    if (!armed && t == 0) armed = true;

    if (armed) {
      if (t < THROTTLE_DEADBAND) {
        outL = outR = 0;
        hdgHoldActive = false;
      } else {
        // ===== Self-calibrating stabilisation (no manual gains) =====
        float rollCorr = 0;
        float hdgCorr  = 0;

        if (imuOk) {
          // Roll auto-level – progressive response
          float rollErr = -(imuRoll - rollOff);          // want 0°
          if (fabsf(rollErr) > 1.8f) {
            float mag  = constrain(fabsf(rollErr) / 25.0f, 0.0f, 1.0f);  // 25° → full
            float sign = (rollErr > 0) ? 1.0f : -1.0f;
            float auth = 18.0f + (t / 255.0f) * 12.0f;                   // 18-30 %
            rollCorr = ROLL_MOTOR_SIGN * sign * mag * auth * 2.55f;
          }

          // Heading hold – only when stick is near centre
          if (abs(s) < STEER_DB) {
            if (!hdgHoldActive) {
              hdgSetpoint = imuYaw;                      // capture current heading
              hdgHoldActive = true;
            }
            float hdgErr = wrap180(hdgSetpoint - imuYaw);
            if (fabsf(hdgErr) > 3.0f) {
              float mag  = constrain(fabsf(hdgErr) / 40.0f, 0.0f, 1.0f); // 40° → full
              float sign = (hdgErr > 0) ? 1.0f : -1.0f;
              float auth = 14.0f + (t / 255.0f) * 10.0f;                 // 14-24 %
              hdgCorr = YAW_MOTOR_SIGN * sign * mag * auth * 2.55f;
            }
          } else {
            hdgHoldActive = false;                       // pilot is steering → free mode
          }
        }

        // Pilot stick always has priority
        float pilotDiff = STEER_MOTOR_SIGN * (s / 100.0f) * STEER_GAIN * 255.0f;
        float diff = pilotDiff + rollCorr + hdgCorr;

        outL = constrain((int)(t + diff), 0, 255);
        outR = constrain((int)(t - diff), 0, 255);
      }
      writePWM(MOTOR_L, outL);
      writePWM(MOTOR_R, outR);
      updateStabilizedServo();
    } else {
      killMotors();
    }
  }

  char buf[128];
  snprintf(buf, sizeof(buf),
           "{\"a\":%d,\"l\":%d,\"r\":%d,\"sv\":%d,\"i\":%d,\"p\":%.1f,\"ro\":%.1f,\"y\":%.1f}",
           armed ? 1 : 0, outL, outR, servoDeg, imuOk ? 1 : 0,
           imuPitch - pitchOff, imuRoll - rollOff, imuYaw);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
}

void handleZero() {
  pitchOff = imuPitch;
  rollOff  = imuRoll;
  imuYaw   = 0;
  hdgSetpoint = 0;
  hdgHoldActive = false;
  updateStabilizedServo();
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "text/plain", "OK");
}

void handleServo() {
  if (server.hasArg("a")) {
    pilotServoDeg = constrain(server.arg("a").toInt(), SERVO_MIN_DEG, SERVO_MAX_DEG);
    updateStabilizedServo();
  }
  server.send(200, "text/plain", "OK");
}

void handleTune() {
  // GET /tune            -> current values
  // GET /tune?kp=0.5&kd=0.07... -> set (clamped), returns current values. Does not touch failsafe.
  if (server.hasArg("kp"))   PITCH_KP        = constrain(server.arg("kp").toFloat(),   0.0f, 3.0f);
  if (server.hasArg("kd"))   PITCH_KD        = constrain(server.arg("kd").toFloat(),   0.0f, 1.0f);
  if (server.hasArg("db"))   PITCH_DEADBAND  = constrain(server.arg("db").toFloat(),   0.0f, 5.0f);
  if (server.hasArg("mx"))   PITCH_MAX_CORR  = constrain(server.arg("mx").toFloat(),   0.0f, 45.0f);
  if (server.hasArg("tg"))   PITCH_TARGET    = constrain(server.arg("tg").toFloat(),  -10.0f, 10.0f);
  if (server.hasArg("rlp"))  PITCH_RATE_LP   = constrain(server.arg("rlp").toFloat(),  0.02f, 1.0f);
  if (server.hasArg("olp"))  PITCH_OUT_LP    = constrain(server.arg("olp").toFloat(),  0.02f, 1.0f);
  if (server.hasArg("slew")) CORR_MAX_STEP   = constrain(server.arg("slew").toFloat(), 1.0f, 30.0f);
  if (server.hasArg("cf"))   CF_ALPHA        = constrain(server.arg("cf").toFloat(),   0.90f, 0.9995f);

  char buf[200];
  snprintf(buf, sizeof(buf),
           "{\"kp\":%.3f,\"kd\":%.3f,\"db\":%.2f,\"mx\":%.1f,\"tg\":%.1f,"
           "\"rlp\":%.3f,\"olp\":%.3f,\"slew\":%.1f,\"cf\":%.4f}",
           PITCH_KP, PITCH_KD, PITCH_DEADBAND, PITCH_MAX_CORR, PITCH_TARGET,
           PITCH_RATE_LP, PITCH_OUT_LP, CORR_MAX_STEP, CF_ALPHA);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
}

// >>> TELEMETRY BEGIN
Sample        ring[RING];
uint32_t      telemN = 0;              // sequence number of the next sample
unsigned long lastTelemMs = 0;
uint32_t      telemHits = 0;

// snapshot into the ring every TELEM_MS (called from loop)
void sampleTelemetry() {
  unsigned long now = millis();
  if (now - lastTelemMs < TELEM_MS) return;
  lastTelemMs = now;
  Sample &q = ring[telemN % RING];
  q.n = telemN++;  q.ms = now;  q.ca = (uint32_t)(now - lastCmdMs);
  q.t = lastT; q.s = lastS; q.l = outL; q.r = outR; q.sv = servoDeg; q.pv = pilotServoDeg;
  q.a = armed ? 1 : 0; q.i = imuOk ? 1 : 0; q.hh = hdgHoldActive ? 1 : 0;
  q.p = imuPitch - pitchOff; q.ro = imuRoll - rollOff; q.y = imuYaw; q.yr = lastYawRate;
  q.ax = lastAx; q.ay = lastAy; q.az = lastAz; q.gx = lastGx; q.gy = lastGy; q.gz = lastGz;
}

static int fmtSample(char* buf, size_t cap, const Sample& q) {
  return snprintf(buf, cap,
    "{\"n\":%lu,\"ms\":%lu,\"a\":%d,\"i\":%d,\"ca\":%lu,\"t\":%d,\"s\":%d,"
    "\"l\":%d,\"r\":%d,\"sv\":%d,\"pv\":%d,\"hh\":%d,"
    "\"p\":%.1f,\"ro\":%.1f,\"y\":%.1f,\"yr\":%.1f,"
    "\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,\"gx\":%.1f,\"gy\":%.1f,\"gz\":%.1f}",
    (unsigned long)q.n, (unsigned long)q.ms, (int)q.a, (int)q.i, (unsigned long)q.ca,
    (int)q.t, (int)q.s, (int)q.l, (int)q.r, (int)q.sv, (int)q.pv, (int)q.hh,
    (double)q.p, (double)q.ro, (double)q.y, (double)q.yr,
    (double)q.ax, (double)q.ay, (double)q.az, (double)q.gx, (double)q.gy, (double)q.gz);
}

static void sendCors() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "*");
  server.sendHeader("Access-Control-Allow-Private-Network", "true");
  server.sendHeader("Cache-Control", "no-store");
}

// GET /telem?since=N -> {"last":L,"now":ms,"d":[sample,...]}   (read-only; does not touch the failsafe)
void handleTelem() {
  static char out[3072];
  long since = server.hasArg("since") ? server.arg("since").toInt() : -1;

  uint32_t oldest = telemN > (uint32_t)RING ? telemN - RING : 0;
  uint32_t from;
  if (since < 0) from = telemN ? telemN - 1 : 0;                 // newest only
  else           from = ((uint32_t)since + 1 > oldest) ? (uint32_t)since + 1 : oldest;
  if (telemN > from && telemN - from > (uint32_t)TELEM_MAX_PER_REPLY)
    from = telemN - TELEM_MAX_PER_REPLY;                         // keep reply small

  int len = snprintf(out, sizeof(out), "{\"last\":%ld,\"now\":%lu,\"d\":[",
                     (long)telemN - 1, (unsigned long)millis());
  for (uint32_t k = from; k < telemN; k++) {
    if (len < 0 || (size_t)len + 340 >= sizeof(out)) break;
    if (k != from) out[len++] = ',';
    int n = fmtSample(out + len, sizeof(out) - len - 4, ring[k % RING]);
    if (n <= 0 || (size_t)n >= sizeof(out) - len - 4) break;
    len += n;
  }
  if (len < 0) len = 0;
  out[len++] = ']'; out[len++] = '}'; out[len] = 0;

  sendCors();
  server.send(200, "application/json", out);

  if ((++telemHits % 100) == 1)
    Serial.printf("[telem] hit %lu, n=%lu, reply %d bytes\n", (unsigned long)telemHits, (unsigned long)telemN, len);
}

void handleTelemOptions() {            // CORS preflight
  sendCors();
  server.send(204, "text/plain", "");
}

void handlePing() {
  sendCors();
  server.send(200, "text/plain", "pong");
}

void handleNotFound() {
  Serial.printf("[http] 404 %s\n", server.uri().c_str());
  server.send(404, "text/plain", "not found: " + server.uri());
}
// <<< TELEMETRY END

void setup() {
  Serial.begin(115200);

  for (int i = 0; i < MOTOR_COUNT; i++) {
    #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
      ledcAttach(motorPins[i], pwmFreq, pwmResolution);
    #else
      ledcSetup(i, pwmFreq, pwmResolution);
      ledcAttachPin(motorPins[i], i);
    #endif
    writePWM(i, 0);
  }

  #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcAttach(SERVO_PIN, SERVO_FREQ, SERVO_RES);
  #else
    ledcSetup(SERVO_CH, SERVO_FREQ, SERVO_RES);
    ledcAttachPin(SERVO_PIN, SERVO_CH);
  #endif
  pilotServoDeg = SERVO_START_DEG;
  writeServo(SERVO_START_DEG);

  imuBegin();
  Serial.println(imuOk ? "MPU OK" : "MPU NOT FOUND");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);

  ArduinoOTA.setHostname("UDI-ESP32");
  ArduinoOTA.onStart([]() {
    killMotors();
  });
  ArduinoOTA.begin();

  server.on("/", handleRoot);
  server.on("/ctl", handleCtl);
  server.on("/zero", handleZero);
  server.on("/servo", handleServo);
  server.on("/tune", handleTune);
  server.on("/telem", HTTP_GET, handleTelem);
  server.on("/telem", HTTP_OPTIONS, handleTelemOptions);
  server.on("/ping", handlePing);
  server.onNotFound(handleNotFound);

  server.begin();
  Serial.print("AP IP: "); Serial.println(WiFi.softAPIP());
}

void loop() {
  ArduinoOTA.handle();
  server.handleClient();
  imuUpdate();
  sampleTelemetry();

  if (FAILSAFE_MS > 0 && armed && (millis() - lastCmdMs > FAILSAFE_MS)) {
    killMotors();
  }
}