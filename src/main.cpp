#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <Adafruit_PWMServoDriver.h>
#include <driver/ledc.h>

// LittleRobot: ESP32-WROOM-32 + Microzone MC8RE-V2 SBUS + TXS0108E + PCA9685.
// SBUS is connected directly to GPIO16; ESP32 UART2 performs hardware RX inversion.
// TXS0108E: A/LV=3.3V (ESP32), B/HV=5V (PCA9685 and STEP/DIR inputs).
// PCA outputs: 0 left track, 1 right track, 2 actuator, 3 brush.

static constexpr int SBUS_RX_PIN = 16;
static constexpr int I2C_SDA_PIN = 21; // TXS0108E A1/LV1 -> B1/HV1 -> PCA9685 SDA
static constexpr int I2C_SCL_PIN = 22; // TXS0108E A2/LV2 -> B2/HV2 -> PCA9685 SCL;
static constexpr int PCA_OE_PIN = 23;       // HIGH disables PCA9685 outputs
static constexpr int MIX_SWITCH_PIN = 13;   // optional: LOW = ESP mix, HIGH = TX mix
// GPIO14 is now unused; motor power command is on PCA9685 PWM15.
static constexpr int STEPPER_STEP_PIN = 25; // TXS0108E A3/LV3 -> B3/HV3 -> driver STEP
static constexpr int STEPPER_DIR_PIN = 26;  // TXS0108E A4/LV4 -> B4/HV4 -> driver DIR
static constexpr bool STEPPER_DIR_INVERT = false;

// MC8RE-V2 SBUS is inverted. Use the ESP32 UART peripheral's hardware RX
// inversion (Arduino HardwareSerial begin() invert argument); no external NPN
// transistor is fitted. Keep this enabled only for direct SBUS -> GPIO16 wiring.
static constexpr bool SBUS_INVERTED = true;
static constexpr bool MIX_SWITCH_ENABLED = false;
static constexpr uint8_t PWM_POWER = 15;
static constexpr uint8_t PCA_ADDRESS = 0x40;
static constexpr uint16_t PWM_FREQUENCY_HZ = 50;

// PCA9685 has 16 independent PWM channels.
// Channels 0-3 retain mechanism commands; 4-14 mirror remaining SBUS channels.
// PWM15 is the motor power command (2000 us ON, full LOW OFF).
enum PcaOutput : uint8_t {
  PWM_LEFT_TRACK = 0,
  PWM_RIGHT_TRACK = 1,
  PWM_ACTUATOR = 2,
  PWM_BRUSH = 3,
  PWM_OUTPUT_COUNT = 4
};
static constexpr uint8_t PCA_CHANNEL_COUNT = 16;
static constexpr uint16_t PCA_SPARE_NEUTRAL_US = 1500;
static constexpr uint32_t SBUS_TIMEOUT_MS = 100;
static constexpr uint32_t WIFI_COMMAND_TIMEOUT_MS = 600;
static constexpr uint32_t CONTROL_TICK_MS = 20;
static constexpr uint32_t RECORD_INTERVAL_MS = 250; // 4 recorded frames per second
static constexpr uint32_t ACTUATOR_MAX_MS = 10000;
static constexpr uint32_t ACTUATOR_NEUTRAL_MS = 500;
static constexpr uint16_t RECORD_SWITCH_LOW_US = 1475;
static constexpr uint16_t RECORD_SWITCH_HIGH_US = 1525;
static constexpr uint32_t STEPPER_MIN_HZ = 80;
static constexpr uint32_t STEPPER_MAX_HZ = 1500;
static constexpr size_t MAX_ROUTE_BYTES = 512 * 1024;

static const char *AP_SSID = "LittleRobot";
static const char *AP_PASSWORD = "Robot-Change-Me";

WebServer server(80);
HardwareSerial SBusSerial(2);
Adafruit_PWMServoDriver pca(PCA_ADDRESS);
Preferences prefs;

bool pcaReady = false;
bool fsReady = false;
bool powerEnabled = false;
bool recording = false;
bool playing = false;
bool sbusValid = false;
bool sbusFailsafe = false;
bool sbusFrameLost = false;
bool wifiCommandSeen = false;

uint16_t sbusChannels[16] = {};
uint8_t sbusFrame[25] = {};
uint8_t sbusIndex = 0;
uint32_t lastSbusFrameMs = 0;
uint32_t sbusFrameCount = 0;

String controlSource = "rc"; // rc | wifi
bool mixEsp32 = false;
uint16_t deadzoneUs = 50;
uint16_t steeringSensitivity = 100;
bool invertChannel[4] = {false, false, false, false};
uint16_t pulseMin[4] = {1000, 1000, 1000, 1000};
uint16_t pulseCenter[4] = {1500, 1500, 1500, 1500};
uint16_t pulseMax[4] = {2000, 2000, 2000, 2000};

float wifiThrottle = 0.0f;
float wifiSteering = 0.0f;
float wifiBrush = 0.0f;
float wifiActuator = 0.0f;
float wifiStepper = 0.0f;
uint32_t lastWifiCommandMs = 0;

bool stepperReady = false;
bool stepperRunning = false;
bool stepperDirForward = true;
bool stepperDirInitialized = false;
int16_t stepperCommand = 0;
bool rcRecordSwitchArmed = false;
int8_t rcRecordSwitchPosition = 0; // -1 record, 0 stop/arm, +1 playback

uint16_t outputPulse[PWM_OUTPUT_COUNT] = {1500, 1500, 1500, 1500};
uint32_t lastControlTickMs = 0;
uint32_t lastStatusLogMs = 0;

bool actuatorActive = false;
bool actuatorLocked = false;
uint32_t actuatorStartMs = 0;
bool actuatorNeutralTiming = false;
uint32_t actuatorNeutralSinceMs = 0;

#pragma pack(push, 1)
struct RouteHeader {
  char magic[4];       // "LRB1"
  uint16_t version;    // 1 = legacy PWM-only, 2 = PWM + STEP/DIR
  uint16_t reserved;
  char title[32];
};
struct RouteFrameV1 {
  uint32_t tMs;
  uint16_t pulse[4];
};
struct RouteFrame {
  uint32_t tMs;
  uint16_t pulse[4];
  int16_t stepper;
};
#pragma pack(pop)

File recordFile;
File playbackFile;
RouteHeader routeHeader{};
RouteFrame playbackFrame{};
uint16_t playbackRouteVersion = 0;
bool playbackHasFrame = false;
uint32_t recordStartMs = 0;
uint32_t lastRecordFrameMs = 0;
uint32_t lastRecordFlushMs = 0;
uint32_t playbackStartMs = 0;
uint32_t recordFrameCount = 0;
String currentRecordName;

static const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html><html lang="ru"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>LittleRobot</title><style>
:root{color-scheme:dark;--bg:#101722;--card:#1b2736;--line:#334155;--txt:#e5edf7;--muted:#9aa9bc;--blue:#2563eb;--green:#15803d;--red:#b91c1c}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--txt);font:15px system-ui,Arial;padding:14px;max-width:760px;margin:auto}
h1{font-size:22px;margin:0}h2{font-size:17px;margin:0 0 12px}.top,.row{display:flex;align-items:center;justify-content:space-between;gap:10px}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:14px;margin:12px 0}
.small{font-size:12px;color:var(--muted)}.lamp{display:inline-block;width:10px;height:10px;border-radius:50%;background:#64748b;margin-right:6px}
.lamp.on{background:#22c55e;box-shadow:0 0 9px #22c55e}.lamp.warn{background:#f59e0b}.pill{padding:5px 9px;border-radius:20px;background:#26364a;font-size:12px}
button,select,input{font:inherit;border-radius:9px;border:1px solid var(--line);padding:10px;background:#111c2a;color:var(--txt)}
button{cursor:pointer;touch-action:manipulation}button:active{filter:brightness(1.3)}button.primary{background:var(--blue);border-color:var(--blue)}button.good{background:var(--green)}button.danger{background:var(--red)}
button:disabled{opacity:.45}.grid{display:grid;grid-template-columns:1fr 1fr;gap:9px}.full{width:100%}
input[type=range]{width:100%;padding:0;accent-color:#60a5fa}.axis{margin:13px 0}.axis label{display:flex;justify-content:space-between;margin-bottom:5px}
.hold{width:100%;min-height:55px;font-weight:700;user-select:none;-webkit-user-select:none}.holdrow{display:grid;grid-template-columns:1fr 1fr;gap:9px}
.sticks{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin-top:14px}
.stickbox{min-width:0;text-align:center}.sticktitle{font-weight:700;font-size:14px;margin-bottom:7px}
.stick{position:relative;width:min(38vw,168px);height:min(38vw,168px);max-width:168px;max-height:168px;min-width:124px;min-height:124px;margin:0 auto;border-radius:50%;border:2px solid #52657d;background:radial-gradient(circle,#25364a 0,#172536 65%,#111c2a 100%);box-shadow:inset 0 0 0 1px #0b1420,0 5px 16px #0005;touch-action:none;user-select:none;-webkit-user-select:none}
.stick:before,.stick:after{content:"";position:absolute;background:#40536a;opacity:.7;pointer-events:none}
.stick:before{width:1px;height:78%;left:50%;top:11%}.stick:after{height:1px;width:78%;top:50%;left:11%}
.stick.disabled{opacity:.35;filter:grayscale(1)}
.knob{position:absolute;left:50%;top:50%;width:42%;height:42%;border-radius:50%;transform:translate(-50%,-50%);background:linear-gradient(145deg,#60a5fa,#2563eb);border:3px solid #bfdbfe;box-shadow:0 4px 12px #0008;pointer-events:none;z-index:1}
.stickvalue{font-size:12px;color:var(--muted);margin-top:6px;font-variant-numeric:tabular-nums}
.controlhint{font-size:12px;color:var(--muted);margin-top:10px;text-align:center}
.statusgrid{display:grid;grid-template-columns:1fr 1fr;gap:8px}.statusgrid div{background:#111c2a;border-radius:9px;padding:9px}
@media(max-width:380px){body{padding:8px}.card{padding:11px}.sticks{gap:5px}.stick{min-width:116px;min-height:116px}.sticktitle{font-size:13px}}
.recordrow{display:flex;align-items:center;justify-content:space-between;gap:8px;border-top:1px solid var(--line);padding:10px 0}
.recordrow:first-child{border-top:0}.recordrow button{padding:7px 9px}.tabs{display:flex;gap:8px;flex-wrap:wrap}.tabs button{flex:1}
details summary{cursor:pointer;font-weight:650} .dangerText{color:#fca5a5}
</style></head><body>
<div class="top"><div><h1>LittleRobot</h1><div class="small">SBUS · PCA9685 · Wi-Fi</div></div><span class="pill"><i id="wifiLamp" class="lamp on"></i>Wi-Fi</span></div>
<div class="card"><div class="row"><b>Состояние</b><span id="mixBadge" class="pill">MIX TX</span></div>
<div class="statusgrid" style="margin-top:10px"><div><span class="small">SBUS</span><br><b id="sbus">Нет сигнала</b></div><div><span class="small">Питание модулей</span><br><b id="power">ВЫКЛ</b></div><div><span class="small">Источник</span><br><b id="sourceLabel">Радиопульт</b></div><div><span class="small">Режим</span><br><b id="runMode">Ручное управление</b></div><div><span class="small">Актуатор</span><br><b id="actuatorState">ГОТОВ</b></div></div></div>
<div class="card"><h2>Управление</h2>
<div class="row"><label for="source">Источник команд</label><select id="source" onchange="setSource(this.value)"><option value="rc">Радиопульт SBUS</option><option value="wifi">Телефон Wi-Fi</option></select></div>
<div class="sticks">
 <div class="stickbox"><div class="sticktitle" id="leftStickTitle">ЛЕВЫЙ ДЖОЙСТИК · ГАЗ</div><div id="throttleStick" class="stick disabled" data-axis="throttle" role="slider" aria-label="Газ" aria-valuemin="-100" aria-valuemax="100" aria-valuenow="0"><div id="throttleKnob" class="knob"></div></div><div class="stickvalue" id="throttleVal">0%</div></div>
 <div class="stickbox"><div class="sticktitle" id="rightStickTitle">ПРАВЫЙ ДЖОЙСТИК · ПОВОРОТ</div><div id="steerStick" class="stick disabled" data-axis="steer" role="slider" aria-label="Поворот" aria-valuemin="-100" aria-valuemax="100" aria-valuenow="0"><div id="steerKnob" class="knob"></div></div><div class="stickvalue" id="steerVal">0%</div></div>
</div>
<div id="stickHint" class="controlhint">Выбери «Телефон Wi-Fi» в источнике команд, чтобы включить джойстики.</div>
<div class="axis"><label><span>Шаговый двигатель</span><b id="stepperVal">0%</b></label><input id="stepper" type="range" min="-100" max="100" value="0" oninput="setAxis('stepper',this.value)"></div>
<div class="holdrow"><button class="hold" data-hold="brush" data-value="-1">Щётка ◀</button><button class="hold" data-hold="brush" data-value="1">Щётка ▶</button></div>
<div class="holdrow" style="margin-top:9px"><button class="hold" data-hold="actuator" data-value="-1">Актуатор ▼</button><button class="hold" data-hold="actuator" data-value="1">Актуатор ▲</button></div>
<div class="small" style="margin-top:8px">Удерживай кнопку для движения. Актуатор ограничен 10 секундами.</div>
<div class="grid" style="margin-top:12px"><button id="powerBtn" class="good" onclick="togglePower()">Включить питание</button><button class="danger" onclick="stopAll()">АВАРИЙНЫЙ STOP</button></div>
</div>
<div class="card"><h2>Запись и воспроизведение</h2><div class="row"><input id="routeName" placeholder="Название маршрута" style="flex:1;min-width:0"><button class="danger" onclick="startRecord()">● REC</button></div>
<div class="row" style="margin-top:9px"><span class="small" id="recState">Запись не ведётся</span><button onclick="stopRecord()">■ Завершить запись</button><button onclick="stopPlay()">Стоп PLAY</button></div>
<div id="records" style="margin-top:8px"><div class="small">Загрузка записей…</div></div>
<div class="small" style="margin-top:8px">PWM 0 — левая гусеница · PWM 1 — правая · PWM 2 — актуатор через 2CH PWM-реле · PWM 3 — щётка. Записываются все четыре итоговых сигнала с шагом 20 мс. Воспроизведение требует включённого питания и активной связи с оператором.</div></div>
<div class="card"><details><summary>Настройки</summary><div style="margin-top:12px">
<div class="row"><label>Микширование</label><select id="mix" onchange="saveSettings()"><option value="tx">MIX пульта</option><option value="esp">MIX ESP32</option></select></div>
<div class="axis"><label><span>Нейтральная зона ходовых</span><b id="deadVal">50 мкс</b></label><input id="deadzone" type="range" min="0" max="150" step="5" value="50" oninput="deadVal.textContent=this.value+' мкс'" onchange="saveSettings()"></div>
<div class="axis"><label><span>Чувствительность руля</span><b id="sensVal">100%</b></label><input id="sensitivity" type="range" min="25" max="200" step="5" value="100" oninput="sensVal.textContent=this.value+'%'" onchange="saveSettings()"></div>
<div class="small">SBUS: CH1 — левая гусеница; CH2 — правая; CH3/CH4 игнорируются; CH5 — актуатор; CH6 ниже 1475 мкс — запись, выше 1525 мкс — воспроизведение, центр — остановка/разрешение переключателя; CH7 — щётка; CH8 — шаговый двигатель. Для CH6 сначала верни переключатель в центр. MIX ESP/TX влияет только на управление с Wi-Fi.</div>
<div id="invertList" style="margin-top:10px"><label><input class="invert" type="checkbox"> Инверсия левой гусеницы</label><br><label><input class="invert" type="checkbox"> Инверсия правой гусеницы</label><br><label><input class="invert" type="checkbox"> Инверсия актуатора</label><br><label><input class="invert" type="checkbox"> Инверсия щётки</label></div><button class="full primary" style="margin-top:10px" onclick="saveSettings()">Сохранить настройки</button>
</div></details></div>
<div class="card"><h2>Диагностика</h2><div class="small" id="diag">Ожидание данных…</div><div id="channels" class="small" style="margin-top:8px"></div><div id="outputs" class="small" style="margin-top:8px"></div></div>
<script>
let cmd={throttle:0,steer:0,brush:0,actuator:0,stepper:0},source='rc',power=false,settingsLoaded=false;
function post(url,data={}){return fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)}).then(r=>r.json())}
function setAxis(k,v){cmd[k]=Number(v)/100;document.getElementById(k+'Val').textContent=v+'%'}
function resetStick(k){cmd[k]=0;const knob=document.getElementById(k+'Knob');if(knob)knob.style.transform='translate(-50%,-50%)';const value=document.getElementById(k+'Val');if(value)value.textContent='0%';const pad=document.getElementById(k+'Stick');if(pad)pad.setAttribute('aria-valuenow','0')}
function setStick(k,event){if(source!=='wifi')return;const pad=document.getElementById(k+'Stick'),rect=pad.getBoundingClientRect();const radius=(Math.min(rect.width,rect.height)*0.39);let v=0,dx=0,dy=0;if(k==='throttle'){v=constrain01((rect.top+rect.height/2-event.clientY)/radius);dy=-v*radius}else{v=constrain01((event.clientX-(rect.left+rect.width/2))/radius);dx=v*radius}cmd[k]=v;const pct=Math.round(v*100);document.getElementById(k+'Val').textContent=(pct>0?'+':'')+pct+'%';document.getElementById(k+'Knob').style.transform='translate(calc(-50% + '+dx+'px),calc(-50% + '+dy+'px))';pad.setAttribute('aria-valuenow',String(pct))}
function constrain01(v){return Math.max(-1,Math.min(1,v))}
function bindStick(k){const pad=document.getElementById(k+'Stick');let activePointer=null;pad.addEventListener('pointerdown',e=>{if(source!=='wifi')return;e.preventDefault();activePointer=e.pointerId;pad.setPointerCapture(e.pointerId);setStick(k,e)});pad.addEventListener('pointermove',e=>{if(activePointer===e.pointerId){e.preventDefault();setStick(k,e)}});const finish=e=>{if(activePointer===e.pointerId){activePointer=null;resetStick(k)}};pad.addEventListener('pointerup',finish);pad.addEventListener('pointercancel',finish);pad.addEventListener('lostpointercapture',finish)}
function hold(k,v){if(source!=='wifi')return;cmd[k]=v}
function release(k){cmd[k]=0}
function bindHoldButtons(){document.querySelectorAll('[data-hold]').forEach(btn=>{let pointer=null;btn.addEventListener('pointerdown',e=>{if(source!=='wifi')return;e.preventDefault();pointer=e.pointerId;btn.setPointerCapture(pointer);hold(btn.dataset.hold,Number(btn.dataset.value))});const end=e=>{if(pointer===e.pointerId){pointer=null;release(btn.dataset.hold)}};btn.addEventListener('pointerup',end);btn.addEventListener('pointercancel',end);btn.addEventListener('lostpointercapture',end)})}
function resetManualControls(){cmd={throttle:0,steer:0,brush:0,actuator:0,stepper:0};resetStick('throttle');resetStick('steer');document.getElementById('stepper').value=0;setAxis('stepper',0)}
function syncControlEnabled(){const enabled=source==='wifi';document.querySelectorAll('.stick').forEach(x=>x.classList.toggle('disabled',!enabled));document.querySelectorAll('[data-hold]').forEach(x=>x.disabled=!enabled);document.getElementById('stepper').disabled=!enabled;document.getElementById('stickHint').textContent=enabled?'Удерживай джойстик: отпусти — команда сразу вернётся в ноль.':'Выбери «Телефон Wi-Fi» в источнике команд, чтобы включить джойстики.'}
function setSource(v){resetManualControls();source=v;syncControlEnabled();post('/api/source',{source:v}).catch(()=>{})}
function togglePower(){post('/api/power',{enabled:!power}).then(update).catch(()=>alert('Нет ответа ESP32'))}
function stopAll(){resetManualControls();post('/api/stop',{}).then(update)}
function startRecord(){post('/api/record/start',{title:document.getElementById('routeName').value}).then(r=>{if(!r.ok)alert(r.error||'Не удалось начать запись');update();loadRecords()})}
function stopRecord(){post('/api/record/stop',{}).then(()=>{update();loadRecords()})}
function playFile(file){if(!confirm('Воспроизвести маршрут '+file+'? Убедись, что зона движения свободна.'))return;post('/api/play',{file}).then(r=>{if(!r.ok)alert(r.error||'Не удалось запустить');update()})}
function stopPlay(){post('/api/play/stop',{}).then(()=>{update();loadRecords()})}
function deleteFile(file){if(!confirm('Удалить '+file+'?'))return;post('/api/delete',{file}).then(loadRecords)}
function saveSettings(){let invert=[...document.querySelectorAll('.invert')].map(x=>x.checked);post('/api/settings',{mix:document.getElementById('mix').value,deadzone:Number(document.getElementById('deadzone').value),sensitivity:Number(document.getElementById('sensitivity').value),invert}).then(r=>{if(!r.ok)alert(r.error||'Ошибка сохранения')})}
function renderRecords(items){let el=document.getElementById('records');el.innerHTML='';if(!items.length){el.innerHTML='<div class="small">Записей пока нет</div>';return}items.forEach(x=>{let row=document.createElement('div');row.className='recordrow';let info=document.createElement('div');let title=document.createElement('b');title.textContent=x.title;let meta=document.createElement('div');meta.className='small';meta.textContent=x.duration+' · '+x.frames+' кадров';info.append(title,meta);let actions=document.createElement('div');let play=document.createElement('button');play.className='good';play.textContent='▶';play.onclick=()=>playFile(x.file);let del=document.createElement('button');del.textContent='✕';del.onclick=()=>deleteFile(x.file);actions.append(play,del);row.append(info,actions);el.append(row)})}
function esc(s){return String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]))}
function loadRecords(){fetch('/api/records').then(r=>r.json()).then(j=>renderRecords(j.records||[])).catch(()=>{})}
function update(){fetch('/api/status').then(r=>r.json()).then(s=>{
power=s.power;if(source!==s.source){source=s.source;resetManualControls();syncControlEnabled()}document.getElementById('source').value=source;document.getElementById('power').textContent=power?'ВКЛ':'ВЫКЛ';
document.getElementById('powerBtn').textContent=power?'Выключить питание':'Включить питание';
document.getElementById('sbus').textContent=s.sbus?'OK':'Нет сигнала';
document.getElementById('sbus').style.color=s.sbus?'#4ade80':'#fca5a5';
document.getElementById('sourceLabel').textContent=source==='rc'?'Радиопульт':'Телефон';
document.getElementById('mixBadge').textContent=s.mix==='esp'?'● MIX ESP32':'● MIX TX';
document.getElementById('mixBadge').style.color=s.mix==='esp'?'#4ade80':'#93c5fd';
const espMix=s.mix==='esp';
document.getElementById('leftStickTitle').textContent=espMix?'ЛЕВЫЙ ДЖОЙСТИК · ГАЗ':'ЛЕВЫЙ ДЖОЙСТИК · ЛЕВАЯ ГУСЕНИЦА';
document.getElementById('rightStickTitle').textContent=espMix?'ПРАВЫЙ ДЖОЙСТИК · ПОВОРОТ':'ПРАВЫЙ ДЖОЙСТИК · ПРАВАЯ ГУСЕНИЦА';
document.getElementById('stickHint').textContent=source==='wifi'?(espMix?'MIX ESP: левый джойстик задаёт газ, правый — поворот. ESP32 смешивает команды для гусениц.':'MIX TX: джойстики независимо управляют левой и правой гусеницами.'):'Выбери «Телефон Wi-Fi» в источнике команд, чтобы включить джойстики.';
document.getElementById('runMode').textContent=s.playing?'ВОСПРОИЗВЕДЕНИЕ':s.recording?'ЗАПИСЬ':'Ручное управление';
const actuatorEl=document.getElementById('actuatorState');actuatorEl.textContent=s.actuatorLocked?'БЛОКИРОВКА':s.actuatorActive?'ДВИЖЕТСЯ':'ГОТОВ';actuatorEl.style.color=s.actuatorLocked?'#fca5a5':s.actuatorActive?'#fbbf24':'#4ade80';
document.getElementById('recState').textContent=s.recording?'● Идёт запись':'Запись не ведётся';if(!settingsLoaded){document.getElementById('mix').value=s.mix;document.getElementById('deadzone').value=s.deadzone;document.getElementById('deadVal').textContent=s.deadzone+' мкс';document.getElementById('sensitivity').value=s.sensitivity;document.getElementById('sensVal').textContent=s.sensitivity+'%';document.querySelectorAll('.invert').forEach((x,i)=>x.checked=!!s.invert[i]);settingsLoaded=true;}
document.getElementById('diag').textContent='Кадров SBUS: '+s.sbusFrames+' · PCA9685: '+(s.pca?'OK':'ОШИБКА')+' · STEP/DIR: '+(s.stepperReady?'OK':'ОШИБКА')+' · STEP: '+s.stepperCommand+' · CH6: '+(s.rcRecordMode<0?'REC':s.rcRecordMode>0?'PLAY':'STOP/ARM')+' · Свободно LittleFS: '+s.fsFree+' байт';
document.getElementById('channels').textContent='SBUS CH1–CH8: '+s.channels.slice(0,8).join(' / ');
document.getElementById('outputs').textContent='PWM 0–3: '+s.outputs.join(' / ')+' мкс · PWM 4–14: '+s.mirrorOutputs.join(' / ')+' · PWM15 питание: '+s.powerPwmUs+' мкс';
}).catch(()=>{document.getElementById('wifiLamp').className='lamp warn'})}
bindStick('throttle');bindStick('steer');bindHoldButtons();syncControlEnabled();
setInterval(()=>{if(source==='wifi')post('/api/manual',cmd).catch(()=>{});},100);
document.addEventListener('visibilitychange',()=>{if(document.hidden&&source==='wifi'){resetManualControls();post('/api/manual',cmd).catch(()=>{})}});
setInterval(update,500);loadRecords();update();
</script></body></html>
)HTML";

// PCA9685 OE is active-low and must remain asserted permanently.
// Motor power command is sent on PWM_POWER; external fail-safe is required.
void setPcaOutputEnable(bool /*enabled*/) {
  digitalWrite(PCA_OE_PIN, LOW);
}

uint16_t clampPulse(uint16_t pulse) {
  return constrain(pulse, 800, 2200);
}

uint16_t pulseToTicks(uint16_t pulseUs) {
  return (uint16_t)constrain(lroundf((float)pulseUs * PWM_FREQUENCY_HZ * 4096.0f / 1000000.0f), 0L, 4095L);
}

void writePwmChannel(uint8_t channel, uint16_t pulseUs) {
  if (!pcaReady || channel > 15) return;
  if (pulseUs == 0) pca.setPWM(channel, 0, 4096); // true full OFF
  else pca.setPWM(channel, 0, pulseToTicks(clampPulse(pulseUs)));
}

// One-based SBUS CH3,4,6,8,9..15; CH16 has no spare PCA output.
static constexpr uint8_t mirrorChannels[] = {2,3,5,7,8,9,10,11,12,13,14};
static uint16_t mirrorPulse[11] = {};
static uint32_t lastMirrorMs = 0;
float sbusNormalized(uint8_t channel);
void updateMirrorOutputs() {
  uint32_t now = millis();
  if (now - lastMirrorMs < 20) return;
  lastMirrorMs = now;
  bool valid = powerEnabled && sbusValid && !sbusFailsafe && !sbusFrameLost && now - lastSbusFrameMs <= SBUS_TIMEOUT_MS;
  for (uint8_t i=0; i<11; ++i) {
    uint16_t us = valid ? (uint16_t)lroundf(1500.0f + 500.0f*sbusNormalized(mirrorChannels[i])) : 1500;
    if (mirrorPulse[i] != us) { writePwmChannel(i+4, us); mirrorPulse[i]=us; }
  }
}
void clearMirrorOutputs() {
  for (uint8_t i=0; i<11; ++i) { writePwmChannel(i+4,1500); mirrorPulse[i]=1500; }
}
void writeAllOutputs() {
  for (uint8_t i = 0; i < PWM_OUTPUT_COUNT; ++i) writePwmChannel(i, outputPulse[i]);
}

float applyDeadzone(float value);

void stopStepper() {
  if (stepperReady) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
  }
  stepperRunning = false;
  stepperCommand = 0;
}

bool setupStepper() {
  pinMode(STEPPER_DIR_PIN, OUTPUT);
  digitalWrite(STEPPER_DIR_PIN, STEPPER_DIR_INVERT ? HIGH : LOW);
  ledc_timer_config_t timerConfig{};
  timerConfig.speed_mode = LEDC_LOW_SPEED_MODE;
  timerConfig.duty_resolution = LEDC_TIMER_10_BIT;
  timerConfig.timer_num = LEDC_TIMER_0;
  timerConfig.freq_hz = STEPPER_MIN_HZ;
  timerConfig.clk_cfg = LEDC_AUTO_CLK;
  if (ledc_timer_config(&timerConfig) != ESP_OK) return false;
  ledc_channel_config_t channelConfig{};
  channelConfig.gpio_num = STEPPER_STEP_PIN;
  channelConfig.speed_mode = LEDC_LOW_SPEED_MODE;
  channelConfig.channel = LEDC_CHANNEL_0;
  channelConfig.intr_type = LEDC_INTR_DISABLE;
  channelConfig.timer_sel = LEDC_TIMER_0;
  channelConfig.duty = 0;
  channelConfig.hpoint = 0;
  if (ledc_channel_config(&channelConfig) != ESP_OK) return false;
  stepperReady = true;
  stepperRunning = false;
  return true;
}

void updateStepper(float command) {
  if (!stepperReady) { stepperCommand = 0; return; }
  float shaped = applyDeadzone(command);
  if (fabsf(shaped) < 0.001f) { stopStepper(); return; }
  bool forward = shaped > 0.0f;
  if (STEPPER_DIR_INVERT) forward = !forward;
  if (!stepperDirInitialized || forward != stepperDirForward) {
    stopStepper();
    digitalWrite(STEPPER_DIR_PIN, forward ? HIGH : LOW);
    delayMicroseconds(5);
    stepperDirForward = forward;
    stepperDirInitialized = true;
  }
  uint32_t rate = STEPPER_MIN_HZ + (uint32_t)lroundf(fabsf(shaped) * (STEPPER_MAX_HZ - STEPPER_MIN_HZ));
  if (ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, rate) == 0) { stopStepper(); return; }
  ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 512);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
  stepperRunning = true;
  stepperCommand = (int16_t)constrain(lroundf(command * 1000.0f), -1000L, 1000L);
}

void setNeutralOutputs() {
  for (uint8_t i = 0; i < PWM_OUTPUT_COUNT; ++i) outputPulse[i] = pulseCenter[i];
  writeAllOutputs();
  stopStepper();
}

void setPowerEnabled(bool enabled) {
  if (enabled == powerEnabled) return;
  if (!enabled) {
    powerEnabled = false;
    writePwmChannel(PWM_POWER, 0);
    clearMirrorOutputs();
    setNeutralOutputs();
    actuatorActive = false;
    stopStepper();
    return;
  }
  setNeutralOutputs();
  delay(100);
  if (!pcaReady) return;
  writePwmChannel(PWM_POWER, 2000);
  powerEnabled = true;
}

String jsonResponse(JsonDocument &doc) {
  String out;
  serializeJson(doc, out);
  return out;
}

void sendResult(bool ok, const String &message = "") {
  JsonDocument doc;
  doc["ok"] = ok;
  if (message.length()) doc["error"] = message;
  server.send(ok ? 200 : 400, "application/json", jsonResponse(doc));
}

bool parseBody(JsonDocument &doc) {
  DeserializationError err = deserializeJson(doc, server.arg("plain"));
  return !err;
}

String cleanRouteName(String name) {
  name.trim();
  String out;
  for (size_t i = 0; i < name.length() && out.length() < 28; ++i) {
    char c = name[i];
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
        (c >= '0' && c <= '9') || c == '-' || c == '_') out += c;
    else if (c == ' ') out += '_';
  }
  if (!out.length()) out = "Route";
  return out;
}

String cleanRouteFile(String name) {
  name.replace("\\", "");
  name.replace("/", "");
  name.replace("..", "");
  if (!name.endsWith(".lrb")) return "";
  if (!name.startsWith("route_")) return "";
  return "/" + name;
}

void loadSettings() {
  prefs.begin("littlerobot", false);
  mixEsp32 = prefs.getBool("mixEsp", false);
  deadzoneUs = constrain(prefs.getUShort("deadzone", 50), 0, 150);
  steeringSensitivity = constrain(prefs.getUShort("steer", 100), 25, 200);
  for (uint8_t i = 0; i < 4; ++i) {
    String k = "inv" + String(i);
    invertChannel[i] = prefs.getBool(k.c_str(), false);
    k = "pmin" + String(i); pulseMin[i] = constrain(prefs.getUShort(k.c_str(), 1000), 900, 1400);
    k = "pcen" + String(i); pulseCenter[i] = constrain(prefs.getUShort(k.c_str(), 1500), 1400, 1600);
    k = "pmax" + String(i); pulseMax[i] = constrain(prefs.getUShort(k.c_str(), 2000), 1600, 2100);
    if (pulseMin[i] >= pulseCenter[i]) pulseMin[i] = pulseCenter[i] - 100;
    if (pulseMax[i] <= pulseCenter[i]) pulseMax[i] = pulseCenter[i] + 100;
  }
}

void saveSettingsFromJson(JsonDocument &doc) {
  if (doc["mix"].is<const char *>()) mixEsp32 = (String((const char *)doc["mix"]) == "esp");
  if (doc["deadzone"].is<int>()) deadzoneUs = constrain((int)doc["deadzone"], 0, 150);
  if (doc["sensitivity"].is<int>()) steeringSensitivity = constrain((int)doc["sensitivity"], 25, 200);
  if (doc["invert"].is<JsonArray>()) {
    JsonArray inv = doc["invert"].as<JsonArray>();
    for (uint8_t i = 0; i < 4 && i < inv.size(); ++i) invertChannel[i] = inv[i].as<bool>();
  }
  prefs.putBool("mixEsp", mixEsp32);
  prefs.putUShort("deadzone", deadzoneUs);
  prefs.putUShort("steer", steeringSensitivity);
  for (uint8_t i = 0; i < 4; ++i) {
    String k = "inv" + String(i);
    prefs.putBool(k.c_str(), invertChannel[i]);
    k = "pmin" + String(i); prefs.putUShort(k.c_str(), pulseMin[i]);
    k = "pcen" + String(i); prefs.putUShort(k.c_str(), pulseCenter[i]);
    k = "pmax" + String(i); prefs.putUShort(k.c_str(), pulseMax[i]);
  }
}

bool mixModeIsEsp() {
  if (MIX_SWITCH_ENABLED) return digitalRead(MIX_SWITCH_PIN) == LOW;
  return mixEsp32;
}

bool parseSbusFrame() {
  if (sbusFrame[0] != 0x0F) return false;
  uint8_t footer = sbusFrame[24];
  if (!(footer == 0x00 || (footer & 0x0F) == 0x04)) return false;

  sbusChannels[0]  = ((sbusFrame[1]       | sbusFrame[2] << 8) & 0x07FF);
  sbusChannels[1]  = ((sbusFrame[2] >> 3  | sbusFrame[3] << 5) & 0x07FF);
  sbusChannels[2]  = ((sbusFrame[3] >> 6  | sbusFrame[4] << 2 | sbusFrame[5] << 10) & 0x07FF);
  sbusChannels[3]  = ((sbusFrame[5] >> 1  | sbusFrame[6] << 7) & 0x07FF);
  sbusChannels[4]  = ((sbusFrame[6] >> 4  | sbusFrame[7] << 4) & 0x07FF);
  sbusChannels[5]  = ((sbusFrame[7] >> 7  | sbusFrame[8] << 1 | sbusFrame[9] << 9) & 0x07FF);
  sbusChannels[6]  = ((sbusFrame[9] >> 2  | sbusFrame[10] << 6) & 0x07FF);
  sbusChannels[7]  = ((sbusFrame[10] >> 5 | sbusFrame[11] << 3) & 0x07FF);
  sbusChannels[8]  = ((sbusFrame[12]      | sbusFrame[13] << 8) & 0x07FF);
  sbusChannels[9]  = ((sbusFrame[13] >> 3 | sbusFrame[14] << 5) & 0x07FF);
  sbusChannels[10] = ((sbusFrame[14] >> 6 | sbusFrame[15] << 2 | sbusFrame[16] << 10) & 0x07FF);
  sbusChannels[11] = ((sbusFrame[16] >> 1 | sbusFrame[17] << 7) & 0x07FF);
  sbusChannels[12] = ((sbusFrame[17] >> 4 | sbusFrame[18] << 4) & 0x07FF);
  sbusChannels[13] = ((sbusFrame[18] >> 7 | sbusFrame[19] << 1 | sbusFrame[20] << 9) & 0x07FF);
  sbusChannels[14] = ((sbusFrame[20] >> 2 | sbusFrame[21] << 6) & 0x07FF);
  sbusChannels[15] = ((sbusFrame[21] >> 5 | sbusFrame[22] << 3) & 0x07FF);

  uint8_t flags = sbusFrame[23];
  sbusFrameLost = flags & 0x04;
  sbusFailsafe = flags & 0x08;
  lastSbusFrameMs = millis();
  ++sbusFrameCount;
  sbusValid = !sbusFailsafe;
  return true;
}

void readSbus() {
  while (SBusSerial.available()) {
    uint8_t b = (uint8_t)SBusSerial.read();
    if (sbusIndex == 0) {
      if (b == 0x0F) {
        sbusFrame[0] = b;
        sbusIndex = 1;
      }
    } else {
      sbusFrame[sbusIndex++] = b;
      if (sbusIndex >= sizeof(sbusFrame)) {
        parseSbusFrame();
        sbusIndex = 0;
      }
    }
  }
  if (millis() - lastSbusFrameMs > SBUS_TIMEOUT_MS) sbusValid = false;
}

float sbusNormalized(uint8_t channel) {
  if (channel >= 16) return 0.0f;
  int v = sbusChannels[channel];
  float n = (v >= 992) ? (float)(v - 992) / 819.0f : (float)(v - 992) / 820.0f;
  return constrain(n, -1.0f, 1.0f);
}

float applyDeadzone(float value) {
  float dz = (float)deadzoneUs / 500.0f;
  float a = fabsf(value);
  if (a <= dz) return 0.0f;
  float scaled = (a - dz) / (1.0f - dz);
  return copysignf(constrain(scaled, 0.0f, 1.0f), value);
}

uint16_t normalizedToPulse(uint8_t output, float value, bool useDeadzone) {
  value = constrain(value, -1.0f, 1.0f);
  if (useDeadzone) value = applyDeadzone(value);
  if (invertChannel[output]) value = -value;
  if (value < 0) {
    return (uint16_t)lroundf(pulseCenter[output] + value * (pulseCenter[output] - pulseMin[output]));
  }
  return (uint16_t)lroundf(pulseCenter[output] + value * (pulseMax[output] - pulseCenter[output]));
}

bool controlFresh() {
  if (controlSource == "rc") return sbusValid && (millis() - lastSbusFrameMs <= SBUS_TIMEOUT_MS);
  return wifiCommandSeen && (millis() - lastWifiCommandMs <= WIFI_COMMAND_TIMEOUT_MS);
}

bool playbackOperatorOverride() {
  if (controlSource == "rc") {
    const uint8_t motionChannels[] = {0, 1, 4, 6, 7}; // CH1, CH2, CH5, CH7, CH8
    for (uint8_t ch : motionChannels) if (fabsf(sbusNormalized(ch)) > 0.15f) return true;
    return false; // CH6 is the record/play selector
  }
  return fabsf(wifiThrottle) > 0.15f || fabsf(wifiSteering) > 0.15f ||
         fabsf(wifiBrush) > 0.15f || fabsf(wifiActuator) > 0.15f || fabsf(wifiStepper) > 0.15f;
}

bool inputsNeutral() {
  if (controlSource == "rc") {
    const uint8_t motionChannels[] = {0, 1, 4, 6, 7};
    for (uint8_t ch : motionChannels) if (fabsf(sbusNormalized(ch)) > 0.08f) return false;
    return true;
  }
  return fabsf(wifiThrottle) < 0.08f && fabsf(wifiSteering) < 0.08f &&
         fabsf(wifiBrush) < 0.08f && fabsf(wifiActuator) < 0.08f && fabsf(wifiStepper) < 0.08f;
}

void enforceActuatorLimit(uint16_t &pulse, bool duringPlayback) {
  uint16_t center = pulseCenter[PWM_ACTUATOR];
  bool moving = abs((int)pulse - (int)center) > 45;
  uint32_t now = millis();

  if (!moving) {
    actuatorActive = false;
    if (actuatorLocked) {
      if (!actuatorNeutralTiming) {
        actuatorNeutralTiming = true;
        actuatorNeutralSinceMs = now;
      } else if (now - actuatorNeutralSinceMs >= ACTUATOR_NEUTRAL_MS) {
        actuatorLocked = false;
        actuatorNeutralTiming = false;
      }
    }
    return;
  }

  actuatorNeutralTiming = false;
  if (actuatorLocked) {
    pulse = center;
    return;
  }
  if (!actuatorActive) {
    actuatorActive = true;
    actuatorStartMs = now;
  } else if (now - actuatorStartMs >= ACTUATOR_MAX_MS) {
    actuatorLocked = true;
    actuatorActive = false;
    pulse = center;
    if (duringPlayback) {
      playing = false;
      if (playbackFile) playbackFile.close();
      playbackHasFrame = false;
      setNeutralOutputs();
      setPowerEnabled(false);
    }
  }
}

void calculateManualOutputs() {
  float left = 0, right = 0, brush = 0, actuator = 0, stepper = 0;
  if (controlSource == "rc") {
    left = sbusNormalized(0);       // CH1 -> left track
    right = sbusNormalized(1);      // CH2 -> right track
    // CH3 and CH4 are intentionally ignored.
    actuator = sbusNormalized(4);   // CH5 -> actuator
    brush = sbusNormalized(6);      // CH7 -> brush
    stepper = sbusNormalized(7);    // CH8 -> STEP/DIR
  } else {
    float throttle = wifiThrottle;
    float steering = wifiSteering;
    brush = wifiBrush;
    actuator = wifiActuator;
    stepper = wifiStepper;
    left = throttle;
    right = steering;
    if (mixModeIsEsp()) {
      float turn = steering * ((float)steeringSensitivity / 100.0f);
      left = constrain(throttle + turn, -1.0f, 1.0f);
      right = constrain(throttle - turn, -1.0f, 1.0f);
    }
  }
  outputPulse[PWM_LEFT_TRACK] = normalizedToPulse(PWM_LEFT_TRACK, left, true);
  outputPulse[PWM_RIGHT_TRACK] = normalizedToPulse(PWM_RIGHT_TRACK, right, true);
  outputPulse[PWM_ACTUATOR] = normalizedToPulse(PWM_ACTUATOR, actuator, false);
  outputPulse[PWM_BRUSH] = normalizedToPulse(PWM_BRUSH, brush, false);
  enforceActuatorLimit(outputPulse[PWM_ACTUATOR], false);
  updateStepper(stepper);
  writeAllOutputs();
}

String nextRouteFilename() {
  for (uint16_t i = 1; i < 10000; ++i) {
    char name[24];
    snprintf(name, sizeof(name), "/route_%04u.lrb", i);
    if (!LittleFS.exists(name)) return String(name);
  }
  return "";
}

void stopRecording() {
  if (recordFile) {
    recordFile.flush();
    recordFile.close();
  }
  recording = false;
}

bool startRecording(const String &title) {
  if (!fsReady || !powerEnabled || playing || recording || !controlFresh()) return false;
  String path = nextRouteFilename();
  if (!path.length()) return false;
  recordFile = LittleFS.open(path, FILE_WRITE);
  if (!recordFile) return false;

  memset(&routeHeader, 0, sizeof(routeHeader));
  memcpy(routeHeader.magic, "LRB1", 4);
  routeHeader.version = 2;
  String safeTitle = title;
  safeTitle.trim();
  if (!safeTitle.length()) safeTitle = "Route";
  safeTitle.toCharArray(routeHeader.title, sizeof(routeHeader.title));
  if (recordFile.write((const uint8_t *)&routeHeader, sizeof(routeHeader)) != sizeof(routeHeader)) {
    recordFile.close();
    LittleFS.remove(path);
    return false;
  }

  currentRecordName = path.substring(1);
  recordStartMs = millis();
  lastRecordFrameMs = recordStartMs - RECORD_INTERVAL_MS;
  lastRecordFlushMs = recordStartMs;
  recordFrameCount = 0;
  recording = true;
  return true;
}

void recordTick() {
  if (!recording || !recordFile) return;
  uint32_t now = millis();
  if (now - lastRecordFrameMs < RECORD_INTERVAL_MS) return;
  lastRecordFrameMs = now;

  if (recordFile.size() + sizeof(RouteFrame) > MAX_ROUTE_BYTES ||
      LittleFS.totalBytes() - LittleFS.usedBytes() < sizeof(RouteFrame) + 4096) {
    stopRecording();
    return;
  }

  RouteFrame frame{};
  frame.tMs = now - recordStartMs;
  for (uint8_t i = 0; i < PWM_OUTPUT_COUNT; ++i) frame.pulse[i] = outputPulse[i];
  frame.stepper = stepperCommand;
  if (recordFile.write((const uint8_t *)&frame, sizeof(frame)) != sizeof(frame)) {
    stopRecording();
    return;
  }
  ++recordFrameCount;
  if (now - lastRecordFlushMs >= 1000) {
    recordFile.flush();
    lastRecordFlushMs = now;
  }
}

bool readNextPlaybackFrame() {
  if (!playbackFile) { playbackHasFrame = false; return false; }
  if (playbackRouteVersion == 1) {
    if (playbackFile.available() < (int)sizeof(RouteFrameV1)) { playbackHasFrame = false; return false; }
    RouteFrameV1 oldFrame{};
    if (playbackFile.read((uint8_t *)&oldFrame, sizeof(oldFrame)) != sizeof(oldFrame)) { playbackHasFrame = false; return false; }
    playbackFrame = {};
    playbackFrame.tMs = oldFrame.tMs;
    for (uint8_t i = 0; i < PWM_OUTPUT_COUNT; ++i) playbackFrame.pulse[i] = oldFrame.pulse[i];
    playbackFrame.stepper = 0;
  } else if (playbackRouteVersion == 2) {
    if (playbackFile.available() < (int)sizeof(RouteFrame)) { playbackHasFrame = false; return false; }
    if (playbackFile.read((uint8_t *)&playbackFrame, sizeof(RouteFrame)) != sizeof(RouteFrame)) { playbackHasFrame = false; return false; }
  } else { playbackHasFrame = false; return false; }
  playbackHasFrame = true;
  return true;
}

bool startPlayback(const String &fileName) {
  if (!fsReady || !powerEnabled || playing || recording || !controlFresh()) return false;
  if (!inputsNeutral() || actuatorLocked) return false;
  String path = cleanRouteFile(fileName);
  if (!path.length() || !LittleFS.exists(path)) return false;

  playbackFile = LittleFS.open(path, FILE_READ);
  if (!playbackFile) return false;
  RouteHeader header{};
  if (playbackFile.read((uint8_t *)&header, sizeof(header)) != sizeof(header) ||
      memcmp(header.magic, "LRB1", 4) != 0 || (header.version != 1 && header.version != 2)) {
    playbackFile.close();
    return false;
  }
  playbackRouteVersion = header.version;
  if (!readNextPlaybackFrame()) {
    playbackFile.close();
    return false;
  }
  currentRecordName = path.substring(1);
  playbackStartMs = millis();
  playing = true;
  actuatorActive = false;
  actuatorNeutralTiming = false;
  return true;
}

void stopPlayback(bool neutralize = true) {
  if (playbackFile) playbackFile.close();
  playing = false;
  playbackHasFrame = false;
  if (neutralize) setNeutralOutputs();
}

String latestRouteFile() {
  if (!fsReady) return "";
  if (currentRecordName.length() && LittleFS.exists("/" + currentRecordName)) return currentRecordName;
  File root = LittleFS.open("/");
  if (!root) return "";
  String best = "";
  int bestNumber = -1;
  File file = root.openNextFile();
  while (file) {
    String name = String(file.name());
    if (name.startsWith("/")) name.remove(0, 1);
    if (name.startsWith("route_") && name.endsWith(".lrb")) {
      int number = name.substring(6, 10).toInt();
      if (number > bestNumber) { bestNumber = number; best = name; }
    }
    file = root.openNextFile();
  }
  return best;
}

int8_t recordPlaySwitchPosition() {
  // CH6: center band is 1475-1525 us to avoid switch jitter.
  int raw = sbusChannels[5];
  uint16_t pulseUs = (uint16_t)constrain(1000 + (raw - 172) * 1000 / 1639, 800, 2200);
  if (pulseUs < RECORD_SWITCH_LOW_US) return -1;
  if (pulseUs > RECORD_SWITCH_HIGH_US) return 1;
  return 0;
}

void updateRcRecordPlaySwitch() {
  if (controlSource != "rc") return;
  if (!controlFresh()) {
    rcRecordSwitchArmed = false;
    rcRecordSwitchPosition = 0;
    return;
  }
  int8_t position = recordPlaySwitchPosition();
  if (position == 0) {
    if (recording) stopRecording();
    if (playing) { stopPlayback(true); setPowerEnabled(false); }
    rcRecordSwitchArmed = true;
    rcRecordSwitchPosition = 0;
    return;
  }
  if (!rcRecordSwitchArmed || position == rcRecordSwitchPosition) return;
  rcRecordSwitchPosition = position;
  if (!powerEnabled) return;
  if (position < 0) {
    if (playing) stopPlayback(true);
    if (!recording) startRecording("RC_route");
  } else {
    if (recording) stopRecording();
    if (!playing) {
      String latest = latestRouteFile();
      if (latest.length()) startPlayback(latest);
    }
  }
}

void playbackTick() {
  if (!playing || !playbackHasFrame) return;
  uint32_t elapsed = millis() - playbackStartMs;
  if (elapsed < playbackFrame.tMs) return;

  for (uint8_t i = 0; i < PWM_OUTPUT_COUNT; ++i) outputPulse[i] = clampPulse(playbackFrame.pulse[i]);
  enforceActuatorLimit(outputPulse[PWM_ACTUATOR], true);
  updateStepper((float)playbackFrame.stepper / 1000.0f);
  writeAllOutputs();
  if (!playing) return;

  if (!readNextPlaybackFrame()) {
    stopPlayback(true);
    setPowerEnabled(false);
    return;
  }
}

void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

void handleStatus() {
  JsonDocument doc;
  doc["sbus"] = sbusValid && (millis() - lastSbusFrameMs <= SBUS_TIMEOUT_MS);
  doc["sbusFailsafe"] = sbusFailsafe;
  doc["sbusFrameLost"] = sbusFrameLost;
  doc["sbusFrames"] = sbusFrameCount;
  doc["pca"] = pcaReady;
  doc["fs"] = fsReady;
  doc["fsFree"] = fsReady ? LittleFS.totalBytes() - LittleFS.usedBytes() : 0;
  doc["power"] = powerEnabled;
  doc["powerPwmUs"] = powerEnabled ? 2000 : 0;
  JsonArray mirrors = doc["mirrorOutputs"].to<JsonArray>();
  for (uint8_t i=0; i<11; ++i) mirrors.add(mirrorPulse[i]);
  doc["actuatorActive"] = actuatorActive;
  doc["actuatorLocked"] = actuatorLocked;
  doc["stepperReady"] = stepperReady;
  doc["stepperRunning"] = stepperRunning;
  doc["stepperCommand"] = stepperCommand;
  doc["rcRecordMode"] = rcRecordSwitchPosition;
  doc["recording"] = recording;
  doc["playing"] = playing;
  doc["source"] = controlSource;
  doc["mix"] = mixModeIsEsp() ? "esp" : "tx";
  doc["deadzone"] = deadzoneUs;
  doc["sensitivity"] = steeringSensitivity;
  JsonArray inv = doc["invert"].to<JsonArray>();
  for (uint8_t i = 0; i < 4; ++i) inv.add(invertChannel[i]);
  JsonArray channels = doc["channels"].to<JsonArray>();
  for (uint8_t i = 0; i < 16; ++i) channels.add(sbusChannels[i]);
  JsonArray outputs = doc["outputs"].to<JsonArray>();
  for (uint8_t i = 0; i < 4; ++i) outputs.add(outputPulse[i]);
  server.send(200, "application/json", jsonResponse(doc));
}

void handleRecords() {
  JsonDocument doc;
  JsonArray list = doc["records"].to<JsonArray>();
  if (fsReady) {
    File root = LittleFS.open("/");
    File file = root.openNextFile();
    while (file) {
      String name = String(file.name());
      if (name.endsWith(".lrb") && file.size() >= sizeof(RouteHeader)) {
        RouteHeader h{};
        file.seek(0);
        if (file.read((uint8_t *)&h, sizeof(h)) == sizeof(h) && memcmp(h.magic, "LRB1", 4) == 0) {
          uint32_t frameSize = h.version == 1 ? sizeof(RouteFrameV1) : sizeof(RouteFrame);
          uint32_t frames = (h.version == 1 || h.version == 2) ? (file.size() - sizeof(RouteHeader)) / frameSize : 0;
          JsonObject item = list.add<JsonObject>();
          item["file"] = name.startsWith("/") ? name.substring(1) : name;
          item["title"] = String(h.title);
          item["frames"] = frames;
          uint32_t durationMs = 0;
          if (frames > 0) {
            const uint32_t lastFrameOffset = sizeof(RouteHeader) + (frames - 1) * frameSize;
            if (file.seek(lastFrameOffset)) {
              if (h.version == 1) {
                RouteFrameV1 lastFrame{};
                if (file.read((uint8_t *)&lastFrame, sizeof(lastFrame)) == sizeof(lastFrame)) durationMs = lastFrame.tMs;
              } else if (h.version == 2) {
                RouteFrame lastFrame{};
                if (file.read((uint8_t *)&lastFrame, sizeof(lastFrame)) == sizeof(lastFrame)) durationMs = lastFrame.tMs;
              }
            }
          }
          item["duration"] = String(durationMs / 1000) + " сек";
        }
      }
      file = root.openNextFile();
    }
  }
  server.send(200, "application/json", jsonResponse(doc));
}

void handleManual() {
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  wifiThrottle = constrain(doc["throttle"] | 0.0f, -1.0f, 1.0f);
  wifiSteering = constrain(doc["steer"] | 0.0f, -1.0f, 1.0f);
  wifiBrush = constrain(doc["brush"] | 0.0f, -1.0f, 1.0f);
  wifiActuator = constrain(doc["actuator"] | 0.0f, -1.0f, 1.0f);
  wifiStepper = constrain(doc["stepper"] | 0.0f, -1.0f, 1.0f);
  wifiCommandSeen = true;
  lastWifiCommandMs = millis();
  sendResult(true);
}

void handleSource() {
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  String requested = doc["source"] | "rc";
  if (requested != "rc" && requested != "wifi") return sendResult(false, "Неизвестный источник");
  if (requested != controlSource) {
    if (recording) stopRecording();
    if (playing) stopPlayback();
    setPowerEnabled(false);
    controlSource = requested;
    setNeutralOutputs();
  }
  sendResult(true);
}

void handlePower() {
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  bool enabled = doc["enabled"] | false;
  if (enabled) {
    if (!pcaReady) return sendResult(false, "PCA9685 не обнаружен");
    if (!controlFresh()) return sendResult(false, "Нет актуального сигнала управления");
    if (!inputsNeutral()) return sendResult(false, "Перед включением переведи все органы управления в нейтраль");
  }
  if (!enabled) {
    if (recording) stopRecording();
    if (playing) stopPlayback();
  }
  setPowerEnabled(enabled);
  sendResult(true);
}

void handleStop() {
  if (recording) stopRecording();
  if (playing) stopPlayback();
  setPowerEnabled(false);
  sendResult(true);
}

void handleSettings() {
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  if (powerEnabled || recording || playing) return sendResult(false, "Выключи питание перед изменением настроек");
  saveSettingsFromJson(doc);
  sendResult(true);
}

void handleRecordStart() {
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  String title = doc["title"] | "Route";
  if (!startRecording(title)) return sendResult(false, "Для записи нужны включённое питание и актуальное управление");
  sendResult(true);
}

void handleRecordStop() {
  stopRecording();
  sendResult(true);
}

void handlePlay() {
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  String file = doc["file"] | "";
  if (!startPlayback(file)) return sendResult(false, "Не удалось запустить: проверь питание, нейтраль, связь и файл");
  sendResult(true);
}

void handlePlayStop() {
  stopPlayback();
  setPowerEnabled(false);
  sendResult(true);
}

void handleDelete() {
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  String path = cleanRouteFile(doc["file"] | "");
  if (!path.length() || !fsReady || !LittleFS.exists(path)) return sendResult(false, "Файл не найден");
  if (playing && ("/" + currentRecordName) == path) { stopPlayback(); setPowerEnabled(false); }
  bool ok = LittleFS.remove(path);
  sendResult(ok, ok ? "" : "Не удалось удалить файл");
}

void setupWeb() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/records", HTTP_GET, handleRecords);
  server.on("/api/manual", HTTP_POST, handleManual);
  server.on("/api/source", HTTP_POST, handleSource);
  server.on("/api/power", HTTP_POST, handlePower);
  server.on("/api/stop", HTTP_POST, handleStop);
  server.on("/api/settings", HTTP_POST, handleSettings);
  server.on("/api/record/start", HTTP_POST, handleRecordStart);
  server.on("/api/record/stop", HTTP_POST, handleRecordStop);
  server.on("/api/play", HTTP_POST, handlePlay);
  server.on("/api/play/stop", HTTP_POST, handlePlayStop);
  server.on("/api/delete", HTTP_POST, handleDelete);
  server.begin();
}

void setup() {
  Serial.begin(115200);
  delay(100);

  pinMode(PCA_OE_PIN, OUTPUT);
  digitalWrite(PCA_OE_PIN, LOW); // PCA9685 outputs stay enabled permanently

  pinMode(MIX_SWITCH_PIN, INPUT_PULLUP);
  stepperReady = setupStepper();

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 100000);
  pcaReady = pca.begin();
  if (pcaReady) {
    // PCA9685 VCC is wired to regulated 5V. Use push-pull outputs so PWM HIGH
    // is a 5V logic level for the RC throttle/reverse and actuator relay modules.
    pca.setOutputMode(true);
    pca.setPWMFreq(PWM_FREQUENCY_HZ);
    delay(10);

    // Power output must be LOW before initializing motion outputs.
    writePwmChannel(PWM_POWER, 0);
    for (uint8_t i = 0; i < PWM_POWER; ++i) writePwmChannel(i, PCA_SPARE_NEUTRAL_US);
  }

  fsReady = LittleFS.begin(true); // first boot formats an empty LittleFS partition if needed
  loadSettings();
  setNeutralOutputs();

  SBusSerial.begin(100000, SERIAL_8E2, SBUS_RX_PIN, -1, SBUS_INVERTED);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  setupWeb();

  lastControlTickMs = millis();
  Serial.println();
  Serial.println("LittleRobot started");
  Serial.printf("AP: %s | IP: %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  Serial.printf("PCA9685: %s (5V push-pull) | LittleFS: %s | SBUS UART hardware RX invert: %s (direct GPIO16) | STEP/DIR: %s\n",
                pcaReady ? "OK" : "NOT FOUND",
                fsReady ? "OK" : "NOT MOUNTED",
                SBUS_INVERTED ? "yes" : "no",
                stepperReady ? "OK" : "NOT READY");
  Serial.println("PCA PWM outputs always enabled; PWM15 power command is LOW until operator enables it.");
}

void loop() {
  readSbus();
  server.handleClient();
  updateRcRecordPlaySwitch();
  updateMirrorOutputs();

  uint32_t now = millis();

  if (playing) {
    if (!controlFresh() || playbackOperatorOverride()) {
      stopPlayback();
      setPowerEnabled(false);
    } else {
      playbackTick();
    }
  } else if (powerEnabled) {
    if (!controlFresh()) {
      if (recording) stopRecording();
      setPowerEnabled(false);
      setNeutralOutputs();
    } else {
      if (now - lastControlTickMs >= CONTROL_TICK_MS) {
        lastControlTickMs = now;
        calculateManualOutputs();
        recordTick();
      }
    }
  } else {
    setNeutralOutputs();
  }

  if (now - lastStatusLogMs >= 1000) {
    lastStatusLogMs = now;
    Serial.printf("SBUS=%d failsafe=%d lost=%d frames=%lu source=%s power=%d rec=%d play=%d CH6=%d PCA=%d STEP=%d DIR=%d out=%u,%u,%u,%u\n",
      sbusValid, sbusFailsafe, sbusFrameLost, (unsigned long)sbusFrameCount,
      controlSource.c_str(), powerEnabled, recording, playing, rcRecordSwitchPosition,
      pcaReady, stepperCommand, stepperDirForward,
      outputPulse[0], outputPulse[1], outputPulse[2], outputPulse[3]);
  }
}
