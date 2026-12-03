#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// PLATAF - Experimental smoke response monitor
#define MQ2_PIN 35
#define MQ7_PIN 34

#define LED_ORANGE 25
#define LED_RED 26
#define LED_GREEN 27
#define SPEAKER_PIN 23

const char* WIFI_NAME = "PLATAF-Monitor";
const char* WIFI_PASS = "PLATAF2026";

WebServer server(80);

const float DIVIDER = 25.0f / 15.0f;
const unsigned long WARMUP_MS = 15000UL;
const int BASELINE_SAMPLES = 5;
const float EMA_ALPHA = 0.25f;

// Experimental response thresholds
const float MQ2_ON = 8.0f;
const float MQ2_OFF = 4.0f;

const float MQ7_ON = 25.0f;
const float MQ7_OFF = 12.0f;

const unsigned long CLEAR_HOLD_MS = 4000UL;
const float RESPONSE_FULL_SCALE = 30.0f;

// Illustrative ppm-equivalent scales, NOT calibrated
const float MQ2_EST_MAX_PPM = 2000.0f;
const float MQ7_EST_MAX_PPM = 250.0f;

float mv2 = 0, mv7 = 0;
float base2 = 0, base7 = 0;
float sum2 = 0, sum7 = 0;

int baseCount = 0;

bool haveReading = false;
bool baselineReady = false;
bool warning = false;

unsigned long bootAt = 0;
unsigned long lastRead = 0;
unsigned long clearSince = 0;

enum Mode {
  WARMING,
  NORMAL,
  WARNING,
  FAULT
};

Mode mode = WARMING;

float readMV(int pin) {
  float sum = 0;

  for (int i = 0; i < 25; ++i) {
    sum += analogReadMilliVolts(pin);
    delay(1);
  }

  return (sum / 25.0f) * DIVIDER;
}

bool bad(float v) {
  return !isfinite(v) || v < 10.0f || v > 4800.0f;
}

float change(float v, float ref) {
  return ref > 1.0f
    ? (v - ref) * 100.0f / ref
    : 0;
}

// Detect both positive and negative changes
float rise(float v, float ref) {
  return fabsf(change(v, ref));
}

// Normalized response from 0 to 100%
float level(float v, float ref) {
  return constrain(
    rise(v, ref) * 100.0f / RESPONSE_FULL_SCALE,
    0.0f,
    100.0f
  );
}

void updateSensors() {
  unsigned long now = millis();

  if (now - lastRead < 1000UL) return;
  lastRead = now;

  float a = readMV(MQ2_PIN);
  float b = readMV(MQ7_PIN);

  if (bad(a) || bad(b)) {
    mode = FAULT;
    clearSince = 0;
    return;
  }

  if (!haveReading) {
    mv2 = a;
    mv7 = b;
    haveReading = true;
  } else {
    mv2 += EMA_ALPHA * (a - mv2);
    mv7 += EMA_ALPHA * (b - mv7);
  }

  // 15-second demo warm-up (not physical sensor stabilisation)
  if (now - bootAt < WARMUP_MS) {
    mode = WARMING;
    return;
  }

  // Capture initial reference
  if (!baselineReady) {
    sum2 += mv2;
    sum7 += mv7;
    baseCount++;

    if (baseCount >= BASELINE_SAMPLES) {
      base2 = sum2 / baseCount;
      base7 = sum7 / baseCount;
      baselineReady = true;

      Serial.printf(
        "Reference: MQ2 %.1f mV, MQ7 %.1f mV\n",
        base2, base7
      );
    }

    mode = baselineReady ? NORMAL : WARMING;
    return;
  }

  float r2 = rise(mv2, base2);
  float r7 = rise(mv7, base7);

  bool trigger =
    r2 >= MQ2_ON || r7 >= MQ7_ON;

  bool recovered =
    r2 <= MQ2_OFF && r7 <= MQ7_OFF;

  if (!warning && trigger) {
    warning = true;
    clearSince = 0;
  }
  else if (warning) {
    if (recovered) {
      if (clearSince == 0) {
        clearSince = now;
      }

      if (now - clearSince >= CLEAR_HOLD_MS) {
        warning = false;
        clearSince = 0;
      }
    } else {
      clearSince = 0;
    }
  }

  mode = warning ? WARNING : NORMAL;

  Serial.printf(
    "MQ2 %.1f%% (%.0f mV) | MQ7 %.1f%% (%.0f mV) | %s\n",
    r2, mv2, r7, mv7,
    warning ? "WARNING" : "NORMAL"
  );
}

// Audio non bloccante: frequenze originali, sincronizzate con i LED.
void updateLEDs() {
  static Mode previous = WARMING;
  static unsigned long changedAt = 0;
  static unsigned int lastFrequency = 0;
  static bool first = true;
  static bool recovery = false;
  unsigned long now = millis();
  if (first || mode != previous) {
    recovery = !first && previous == WARNING && mode == NORMAL;
    changedAt = now;
    previous = mode;
    first = false;
  }
  unsigned long t = now - changedAt;
  unsigned int frequency = 0;
  bool orange = false, red = false, green = false;

  if (mode == WARMING) {
    orange = (t % 1000UL) < 500UL;
    if (orange) {
      const unsigned int notes[] = {523, 659, 784, 1047};
      frequency = notes[(t % 1000UL) / 125UL];
    }
  } else if (mode == WARNING) {
    red = (t % 300UL) < 150UL;
    if (red) frequency = (t % 300UL < 75UL) ? 1400 : 2100;
  } else if (mode == NORMAL) {
    green = (t % 1000UL) < 500UL;
    unsigned long phase = t % 3000UL;
    if (green && t < 480UL) {
      const unsigned int ready[] = {523, 659, 784, 1047};
      const unsigned int clear[] = {1047, 784, 659, 523};
      frequency = recovery ? clear[t / 120UL] : ready[t / 120UL];
    } else if (green && t >= 3000UL && phase < 200UL) {
      frequency = phase < 100UL ? 659 : 784;
    }
  } else {
    orange = (t % 600UL) < 300UL;
    red = !orange;
    if (t % 600UL < 150UL) frequency = 330;
    else if (t % 600UL >= 300UL && t % 600UL < 450UL) frequency = 220;
  }
  digitalWrite(LED_ORANGE, orange);
  digitalWrite(LED_RED, red);
  digitalWrite(LED_GREEN, green);
  if (frequency != lastFrequency) {
    if (frequency) tone(SPEAKER_PIN, frequency);
    else noTone(SPEAKER_PIN);
    lastFrequency = frequency;
  }
}

const char PAGE[] PROGMEM = R"HTML(
<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport"
content="width=device-width,initial-scale=1">

<title>PLATAF | Live</title>

<style>
:root {
  color-scheme:dark;
  --bg:#080f1d;
  --panel:#14243a;
  --line:#2b4058;
  --text:#eef5ff;
  --muted:#9db0c7;
  --green:#3be19c;
  --orange:#ffc05e;
  --red:#ff6077;
  --blue:#6bbaff;
}

* { box-sizing:border-box; }

body {
  margin:0;
  background:radial-gradient(
    circle at top right,#173555,var(--bg) 55%
  );
  color:var(--text);
  font:14px system-ui,Arial;
}

main {
  max-width:1050px;
  margin:auto;
  padding:24px 15px 50px;
}

header,.spread {
  display:flex;
  justify-content:space-between;
  align-items:center;
  gap:12px;
  flex-wrap:wrap;
}

header {
  border-bottom:1px solid var(--line);
  padding-bottom:20px;
}

.eyebrow {
  color:var(--blue);
  font-size:11px;
  letter-spacing:2px;
  font-weight:800;
}

h1 {
  font-size:35px;
  letter-spacing:3px;
  margin:5px 0;
}

h2 { font-size:17px; }
h3 { font-size:14px;margin:0; }

.muted { color:var(--muted); }
.small { font-size:12px; }

.card {
  background:linear-gradient(
    150deg,#172a42,#101b2c
  );
  border:1px solid var(--line);
  border-radius:16px;
  padding:19px;
}

.grid {
  display:grid;
  grid-template-columns:repeat(2,minmax(0,1fr));
  gap:14px;
  margin:16px 0;
}

.hero {
  font-size:33px;
  font-weight:850;
  margin:9px 0;
}

.number {
  font-size:52px;
  font-weight:850;
  letter-spacing:-2px;
  margin:14px 0;
}

.unit {
  font-size:20px;
  color:var(--muted);
}

.pill {
  font-size:12px;
  font-weight:850;
  letter-spacing:1px;
}

.meter {
  height:12px;
  border-radius:20px;
  background:#283b52;
  overflow:hidden;
  margin:15px 0;
}

.fill {
  height:100%;
  width:0%;
  background:var(--green);
  transition:width .4s;
}

.note {
  padding:14px 17px;
  border-left:3px solid var(--orange);
  background:#20293a;
  border-radius:8px;
  line-height:1.6;
  margin-top:18px;
}

canvas {
  width:100%;
  height:250px;
  display:block;
}

.tabs {
  display:flex;
  gap:10px;
  margin:20px 0;
}

.tabs button {
  border:1px solid var(--line);
  background:#17283d;
  color:var(--text);
  padding:12px 18px;
  border-radius:9px;
  font-weight:800;
  cursor:pointer;
}

.tabs button.active {
  border-color:var(--blue);
  background:#245171;
}

.hidden { display:none; }

.gasgrid {
  display:grid;
  grid-template-columns:repeat(3,minmax(0,1fr));
  gap:12px;
}

.gasnum {
  font-size:28px;
  font-weight:850;
  margin:10px 0;
}

.led {
  display:inline-block;
  width:13px;
  height:13px;
  border-radius:50%;
  margin-right:8px;
  vertical-align:middle;
}

.blink {
  animation:blink .8s step-end infinite;
}

@keyframes blink {
  50% { opacity:.18; }
}

@media(max-width:680px) {
  .grid,.gasgrid {
    grid-template-columns:1fr;
  }

  .number { font-size:44px; }
}
</style>
</head>

<body>
<main>

<header>
  <div>
    <div class="eyebrow">
      PORTABLE ATMOSPHERIC MONITORING
    </div>

    <h1>
      PLATAF
      <span style="font-size:14px;color:var(--blue)">
        GAS RESPONSE
      </span>
    </h1>

    <div class="muted small">
      University prototype · ESP32
    </div>
  </div>

  <div id="connection" class="muted small">
    Connecting...
  </div>
</header>

<div class="tabs">
  <button id="liveBtn" class="active"
    onclick="setMode('live')">
    ● LIVE SENSORS
  </button>

  <button id="demoBtn"
    onclick="setMode('demo')">
    ◈ CONCENTRATION DEMO
  </button>
</div>

<div class="grid">
  <div class="card">
    <div class="eyebrow">SYSTEM STATUS</div>
    <div id="overall" class="hero">WARMING</div>
    <div id="detail" class="muted">
      Starting sensors
    </div>
  </div>

  <div class="card">
    <div class="eyebrow">HARDWARE LED</div>

    <div style="margin:15px 0;font-size:19px;font-weight:800">
      <span id="ledDot" class="led blink"
        style="background:var(--orange)"></span>
      <span id="ledText">ORANGE · WARMING</span>
    </div>

    <div class="muted small">
      Orange: warming · Red: response warning ·
      Green: back to reference
    </div>
  </div>
</div>

<section id="live">
  <h2>Live sensor response</h2>

  <div class="grid">
    <div class="card">
      <div class="spread">
        <h3>MQ-2 · SMOKE / COMBUSTIBLES</h3>
        <span id="s2" class="pill">WARMING</span>
      </div>

      <div class="number">
        <span id="v2">--</span>
        <span class="unit">%</span>
      </div>

      <div class="meter">
        <div id="bar2" class="fill"></div>
      </div>

      <div class="muted small">
        Response index
      </div>

      <div class="muted small">
        Estimated equivalent:
        <b><span id="ppm2">--</span> ppm</b>
        · uncalibrated
      </div>
    </div>

    <div class="card">
      <div class="spread">
        <h3>MQ-7 · CO-SENSITIVE</h3>
        <span id="s7" class="pill">WARMING</span>
      </div>

      <div class="number">
        <span id="v7">--</span>
        <span class="unit">%</span>
      </div>

      <div class="meter">
        <div id="bar7" class="fill"></div>
      </div>

      <div class="muted small">
        Response index
      </div>

      <div class="muted small">
        Estimated equivalent:
        <b><span id="ppm7">--</span> ppm</b>
        · uncalibrated
      </div>
    </div>
  </div>
</section>

<section id="demo" class="hidden">
  <h2>Simulated concentrations</h2>
  <div id="gases" class="gasgrid"></div>

  <div class="note">
    <b>SIMULATION ONLY.</b>
    ppm values are synthetic, not measured.
    DEMO does not control physical LEDs.
  </div>
</section>

<h2 id="chartTitle">
  Live response history · last 60 seconds
</h2>

<div class="card">
  <canvas id="chart"></canvas>

  <div class="muted small">
    Blue = MQ-2 · Orange = MQ-7 ·
    0–100% response index
  </div>
</div>

<div class="note">
  <b>EXPERIMENTAL PROTOTYPE.</b>
  Percentages show normalized electrical response,
  not gas concentration. Ppm-equivalent values
  are illustrative estimates, not calibrated
  measurements. Green does not establish safe air.
</div>

</main>

<script>
const $ = id => document.getElementById(id);

let mode = 'live';
let latest = null;
let historyA = [];
let historyB = [];
let demoStart = Date.now();

const gas = [
  ['CH4','Methane',1200],
  ['H2','Hydrogen',850],
  ['C3H8','Propane',600],
  ['C4H10','Butane',520],
  ['CO','Carbon monoxide',160]
];

$('gases').innerHTML = gas.map((g,i) =>
  `<div class="card">
    <h3>${g[0]} · ${g[1]}</h3>
    <div class="gasnum">
      <span id="g${i}">0</span>
      <span class="unit">ppm</span>
    </div>
    <div class="muted small">
      SIMULATED
    </div>
  </div>`
).join('');

function setMode(m) {
  mode = m;

  $('live').classList.toggle('hidden',m!=='live');
  $('demo').classList.toggle('hidden',m!=='demo');

  $('liveBtn').classList.toggle('active',m==='live');
  $('demoBtn').classList.toggle('active',m==='demo');

  $('chartTitle').textContent =
    m==='live'
    ? 'Live response history · last 60 seconds'
    : 'Simulated concentration history';

  historyA = [];
  historyB = [];
}

function tone(s) {
  return s==='WARNING'
    ? 'var(--red)'
    : s==='NORMAL'
    ? 'var(--green)'
    : 'var(--orange)';
}

function updateCard(id,d) {
  const v = id==='2' ? 'v2' : 'v7';

  $(v).textContent =
    d.ready ? d.level.toFixed(1) : '--';

  $('s'+id).textContent =
    d.ready
    ? (d.trigger?'WARNING':'NORMAL')
    : d.state;

  $('s'+id).style.color =
    tone(d.trigger?'WARNING':'NORMAL');

  $('bar'+id).style.width =
    (d.ready?d.level:0)+'%';

  $('bar'+id).style.background =
    d.trigger
    ? 'var(--red)'
    : d.level>=18
    ? 'var(--orange)'
    : 'var(--green)';

  $('ppm'+id).textContent =
    d.ready
    ? Math.round(d.ppmEstimate).toLocaleString()
    : '--';
}

function demoValues() {
  let t = (Date.now()-demoStart)/1000;
  let p = Math.pow(
    Math.max(0,Math.sin(t/12)),4
  );

  return gas.map((g,i) =>
    Math.round(
      g[2]*(.07+p*(.65+.2*Math.sin(i+1)))
    )
  );
}

function push(a,b) {
  historyA.push(a);
  historyB.push(b);

  if(historyA.length>60) {
    historyA.shift();
    historyB.shift();
  }
}

function draw() {
  let c = $('chart');
  let ctx = c.getContext('2d');
  let r = c.getBoundingClientRect();
  let d = Math.min(devicePixelRatio||1,2);

  c.width = Math.max(1,Math.round(r.width*d));
  c.height = Math.max(1,Math.round(r.height*d));
  ctx.scale(d,d);

  let w=r.width,h=r.height;
  let l=37,t=12,pw=w-l-12,ph=h-40;

  ctx.font='11px system-ui';
  ctx.textAlign='right';

  for(let i=0;i<=4;i++) {
    let v=i*25;
    let y=t+ph*(1-v/100);

    ctx.strokeStyle='#2b4058';
    ctx.beginPath();
    ctx.moveTo(l,y);
    ctx.lineTo(w-12,y);
    ctx.stroke();

    ctx.fillStyle='#9db0c7';
    ctx.fillText(v+'%',l-7,y+4);
  }

  [
    [historyA,'#6bbaff'],
    [historyB,'#ffc05e']
  ].forEach(([arr,color])=>{
    ctx.beginPath();

    arr.forEach((v,i)=>{
      let x=l+pw*i/59;
      let y=t+ph*(1-
        Math.max(0,Math.min(100,v))/100
      );

      if(!i) ctx.moveTo(x,y);
      else ctx.lineTo(x,y);
    });

    ctx.strokeStyle=color;
    ctx.lineWidth=2.5;
    ctx.stroke();
  });
}

async function refresh() {
  try {
    let r = await fetch('/data',{
      cache:'no-store'
    });

    if(!r.ok) throw Error();

    latest = await r.json();

    $('connection').textContent =
      '● CONNECTED · 1s refresh';

    $('connection').style.color =
      'var(--green)';

    updateCard('2',latest.mq2);
    updateCard('7',latest.mq7);

    $('ledText').textContent = latest.led;
    $('ledDot').style.background =
      tone(latest.state);

    $('ledDot').className = 'led blink';
  }
  catch(e) {
    $('connection').textContent =
      '● CONNECTION LOST';

    $('connection').style.color =
      'var(--red)';
  }

  if(mode==='demo') {
    let vals=demoValues();

    vals.forEach((v,i)=>{
      $('g'+i).textContent=v;
    });

    push(
      vals[0]/gas[0][2]*100,
      vals[4]/gas[4][2]*100
    );

    $('overall').textContent='DEMO MODE';
    $('overall').style.color='var(--orange)';

    $('detail').textContent =
      'Simulated concentrations';
  }
  else if(latest) {
    push(
      latest.mq2.ready?latest.mq2.level:0,
      latest.mq7.ready?latest.mq7.level:0
    );

    $('overall').textContent=latest.state;
    $('overall').style.color=tone(latest.state);
    $('detail').textContent=latest.detail;
  }

  draw();
}

window.addEventListener('resize',draw);
setInterval(refresh,1000);
refresh();
</script>
</body>
</html>
)HTML";

void handleData() {
  
  float r2 = baselineReady
    ? rise(mv2,base2) : 0;

  float r7 = baselineReady
    ? rise(mv7,base7) : 0;

  bool t2 = baselineReady && r2 >= MQ2_ON;
  bool t7 = baselineReady && r7 >= MQ7_ON;

  String s;
  s.reserve(430);

  s = "{\"state\":\"";

  s += mode == WARMING ? "WARMING"
     : mode == NORMAL ? "NORMAL"
     : mode == WARNING ? "WARNING"
     : "CHECK SENSOR";

  s += "\",\"detail\":\"";

  s += mode == WARMING
    ? "Demo preparation: " + String((millis()-bootAt < 20000UL) ? (20000UL-(millis()-bootAt)+999UL)/1000UL : 0UL) + " s (MQ sensors require prior stabilisation)"
    : mode == NORMAL
    ? "Signals near initial reference"
    : mode == WARNING
    ? "Experimental response detected"
    : "Check sensor connections";

  s += "\",\"led\":\"";

  s += mode == WARMING
    ? "ORANGE · BLINKING"
    : mode == NORMAL
    ? "GREEN · BLINKING"
    : mode == WARNING
    ? "RED · BLINKING"
    : "ORANGE / RED · FAULT";

  s += "\",\"mq2\":{\"ready\":";
  s += (baselineReady && mode != FAULT) ? "true" : "false";

  s += ",\"level\":";
  s += String(level(mv2,base2),1);

  s += ",\"ppmEstimate\":";
  s += String(
    level(mv2,base2)*MQ2_EST_MAX_PPM/100.0f,
    0
  );

  s += ",\"trigger\":";
  s += t2 ? "true" : "false";

  s += ",\"state\":\"";
  s += mode == FAULT ? "FAULT" : baselineReady ? "NORMAL" : "WARMING";

  s += "\"},\"mq7\":{\"ready\":";
  s += (baselineReady && mode != FAULT) ? "true" : "false";

  s += ",\"level\":";
  s += String(level(mv7,base7),1);

  s += ",\"ppmEstimate\":";
  s += String(
    level(mv7,base7)*MQ7_EST_MAX_PPM/100.0f,
    0
  );

  s += ",\"trigger\":";
  s += t7 ? "true" : "false";

  s += ",\"state\":\"";
  s += mode == FAULT ? "FAULT" : baselineReady ? "NORMAL" : "WARMING";

  s += "\"}}";

  server.sendHeader(
    "Cache-Control","no-store"
  );

  server.send(
    200,"application/json",s
  );
}

void setup() {
  Serial.begin(115200);

  pinMode(LED_ORANGE,OUTPUT);
  pinMode(LED_RED,OUTPUT);
  pinMode(LED_GREEN,OUTPUT);
  pinMode(SPEAKER_PIN,OUTPUT);

  digitalWrite(LED_ORANGE,LOW);
  digitalWrite(LED_RED,LOW);
  digitalWrite(LED_GREEN,LOW);
  digitalWrite(SPEAKER_PIN,LOW);

  analogReadResolution(12);

  analogSetPinAttenuation(
    MQ2_PIN,ADC_11db
  );

  analogSetPinAttenuation(
    MQ7_PIN,ADC_11db
  );

  WiFi.mode(WIFI_AP);
  WiFi.softAP(
    WIFI_NAME,WIFI_PASS
  );

  server.on("/",HTTP_GET,[](){
    server.send_P(
      200,"text/html",PAGE
    );
  });

  server.on(
    "/data",HTTP_GET,handleData
  );

  server.begin();
  bootAt=millis();

  Serial.print("PLATAF dashboard: http://");
  Serial.println(WiFi.softAPIP());
}

void loop() {
  server.handleClient();
  updateSensors();
  updateLEDs();
}