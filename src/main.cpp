#include <Arduino.h>
#include <esp_arduino_version.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <Adafruit_PWMServoDriver.h>

// LittleRobot: ESP32-WROOM-32 + Microzone MC8RE-V2 SBUS + TXS0108E + PCA9685.
// SBUS is connected directly to GPIO16; ESP32 UART2 performs hardware RX inversion.
// TXS0108E: A/LV=3.3V (ESP32), B/HV=5V (PCA9685 I2C).
// SBUS CH1-CH8 map one-to-one to PCA9685 PWM1-PWM8 (zero-based channels 0-7).

static constexpr int STEP_PIN = 25;
static constexpr int DIR_PIN = 26;
static constexpr int STEP_LEDC_CHANNEL = 0;
static constexpr int STEP_DEADZONE_US = 20;
static constexpr int STEP_MAX_HZ = 1500;
static constexpr int STEP_MIN_HZ = 80;
static constexpr int SBUS_RX_PIN = 16;
static constexpr int REF_PWM_PIN = 27;
static constexpr int FEEDBACK_PWM_PIN = 33;
struct PwmCapture { volatile uint32_t rise=0, period=0, width=0, stamp=0; };
PwmCapture refCapture, feedbackCapture;
portMUX_TYPE captureMux = portMUX_INITIALIZER_UNLOCKED;
void IRAM_ATTR captureEdge(PwmCapture &c, int pin) {
  uint32_t now=micros();
  portENTER_CRITICAL_ISR(&captureMux);
  if (digitalRead(pin)) { if(c.rise) c.period=now-c.rise; c.rise=now; }
  else if(c.rise) { c.width=now-c.rise; c.stamp=now; }
  portEXIT_CRITICAL_ISR(&captureMux);
}
void IRAM_ATTR refEdge(){captureEdge(refCapture,REF_PWM_PIN);}
void IRAM_ATTR feedbackEdge(){captureEdge(feedbackCapture,FEEDBACK_PWM_PIN);}
struct PwmSample { uint32_t period,width; bool valid; };
PwmSample samplePwm(PwmCapture &c){
  portENTER_CRITICAL(&captureMux);
  uint32_t p=c.period,w=c.width,t=c.stamp;
  portEXIT_CRITICAL(&captureMux);
  return {p,w,t!=0 && (uint32_t)(micros()-t)<100000 && p>=10000 && p<=25000 && w>=800 && w<=2200};
}
uint16_t sbusCenter[2]={992,992};
uint16_t sbusLow=172,sbusHigh=1811;
uint16_t refLow=1000,refHigh=2000;

static constexpr int I2C_SDA_PIN = 21; // TXS0108E A1/LV1 -> B1/HV1 -> PCA9685 SDA
static constexpr int I2C_SCL_PIN = 22; // TXS0108E A2/LV2 -> B2/HV2 -> PCA9685 SCL;
static constexpr int PCA_OE_PIN = 23;       // HIGH disables PCA9685 outputs
static constexpr int MIX_SWITCH_PIN = 13;   // optional: LOW = ESP mix, HIGH = TX mix
// GPIO14 is free; motor power command is on PCA9685 PWM16.

// MC8RE-V2 SBUS is inverted. Use the ESP32 UART peripheral's hardware RX
// inversion (Arduino HardwareSerial begin() invert argument); no external NPN
// transistor is fitted. Keep this enabled only for direct SBUS -> GPIO16 wiring.
static constexpr bool SBUS_INVERTED = true;
static constexpr bool MIX_SWITCH_ENABLED = false;
static constexpr uint8_t PWM_POWER = 15; // PCA PWM16: 2000 us ON, full LOW OFF
static constexpr uint8_t PWM_OUTPUT_COUNT = 8; // Receiver has only 8 SBUS channels
static constexpr uint8_t PCA_ADDRESS = 0x40;
static constexpr float PWM_DEFAULT_HZ = 71.43f;

// PCA9685 has 16 independent PWM channels.
// SBUS CH1-CH8 map to PCA PWM1-PWM8; PCA PWM16 is reserved for motor power.
static constexpr uint8_t PCA_CHANNEL_COUNT = 16;
static constexpr uint16_t PCA_SPARE_NEUTRAL_US = 1500;
static constexpr uint32_t SBUS_TIMEOUT_MS = 100;
static constexpr uint32_t WIFI_COMMAND_TIMEOUT_MS = 300; // WebSocket heartbeat at 50 Hz; stop promptly on link loss
static constexpr uint32_t CONTROL_TICK_MS = 20;
static constexpr uint32_t RECORD_INTERVAL_MS = 250; // 4 recorded frames per second
static constexpr size_t MAX_ROUTE_BYTES = 512 * 1024;

static const char *AP_SSID = "LittleRobot";
static const char *AP_PASSWORD = "Robot-Change-Me";

WebServer server(80);
WebSocketsServer controlWs(81);
HardwareSerial SBusSerial(2);
Adafruit_PWMServoDriver pca(PCA_ADDRESS);
Preferences prefs;

bool pcaReady = false;
uint32_t pcaOscHz = 25000000;
uint8_t pcaPrescale = 84;
float pcaPwmHz = PWM_DEFAULT_HZ;
bool pcaTestActive = false;
uint32_t pcaTestStarted = 0;
uint8_t pcaTestChannel = 0;
uint16_t pcaTestPulse = 1500;
bool fsReady = false;
bool powerEnabled = false;
bool recording = false;
bool playing = false;
bool sbusValid = false;
bool sbusFailsafe = false;
bool sbusFrameLost = false;
bool wifiCommandSeen = false;
portMUX_TYPE apEventMux = portMUX_INITIALIZER_UNLOCKED;
bool apSessionChanged = false;
bool apClientConnected = false;
uint32_t apConnectCount = 0, apDisconnectCount = 0;
int activeWsClient = -1;
bool wifiNeedsNeutral = true;
void onApEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  if(event != ARDUINO_EVENT_WIFI_AP_STACONNECTED && event != ARDUINO_EVENT_WIFI_AP_STADISCONNECTED && event != ARDUINO_EVENT_WIFI_AP_STOP) return;
  portENTER_CRITICAL(&apEventMux);
  apSessionChanged = true;
  apClientConnected = event == ARDUINO_EVENT_WIFI_AP_STACONNECTED;
  if(apClientConnected) ++apConnectCount; else ++apDisconnectCount;
  portEXIT_CRITICAL(&apEventMux);
}

uint16_t sbusChannels[8] = {};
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
bool wifiCruiseActive = false;
float wifiCruiseThrottle = 0.0f;
uint16_t wifiChannelPulse[6] = {1500, 1500, 1500, 1500, 1500, 1500}; // CH3-CH8 in Wi-Fi mode
uint8_t channelMode[6] = {0, 0, 0, 0, 0, 0}; // 0 = 3-position switch, 1 = rotary dial
uint32_t lastWifiCommandMs = 0;
uint32_t wifiCommandCount = 0;

uint16_t outputPulse[PWM_OUTPUT_COUNT] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
uint32_t lastControlTickMs = 0;
uint32_t lastStatusLogMs = 0;
uint32_t lastWsStatusMs = 0;
static constexpr uint32_t WS_STATUS_INTERVAL_MS = 100; // 10 Hz live telemetry


#pragma pack(push, 1)
struct RouteHeader {
  char magic[4];       // "LRB1"
  uint16_t version;    // v1-v3 are legacy; v4 = 8 PWM only
  uint16_t reserved;
  char title[32];
};
struct RouteFrameV1 {
  uint32_t tMs;
  uint16_t pulse[4];
};
struct RouteFrameV2 {
  uint32_t tMs;
  uint16_t pulse[4];
  int16_t stepper;
};
struct RouteFrameV3 {
  uint32_t tMs;
  uint16_t pulse[8];
  int16_t stepper;
};
struct RouteFrame {
  uint32_t tMs;
  uint16_t pulse[8];
};
#pragma pack(pop)

File recordFile;
File playbackFile;
RouteHeader routeHeader{};
RouteFrame playbackFrame{};
RouteFrame playbackCurrentFrame{};
uint16_t playbackRouteVersion = 0;
bool playbackHasFrame = false;
bool playbackCurrentValid = false;
uint32_t recordStartMs = 0;
uint32_t lastRecordFrameMs = 0;
uint32_t lastRecordFlushMs = 0;
uint32_t playbackStartMs = 0;
uint32_t lastPlaybackOutputMs = 0;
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
.recordrow:first-child{border-top:0}.recordrow button{padding:7px 9px}.tabs{display:flex;gap:8px;flex-wrap:wrap}
.channelGrid{display:grid;grid-template-columns:1fr 1fr;gap:9px;margin-top:10px}
.channelCard{background:#111c2a;border:1px solid var(--line);border-radius:10px;padding:10px;min-width:0}
.channelHead{display:flex;align-items:center;justify-content:space-between;margin-bottom:8px;font-weight:700}
.switch3{display:grid;grid-template-columns:repeat(3,1fr);gap:5px}
.switch3 button{padding:8px 4px;font-size:13px}
.switch3 button.active{background:var(--blue);border-color:#60a5fa}
.dialrow{display:flex;align-items:center;gap:10px}
.dial{width:76px;height:76px;flex:0 0 76px;position:relative;border-radius:50%;border:2px solid #52657d;background:radial-gradient(circle,#31445b 0,#172536 70%,#111c2a 100%);touch-action:none;user-select:none}
.dial:before{content:"";position:absolute;inset:7px;border:1px dashed #64748b;border-radius:50%}
.dialNeedle{position:absolute;left:50%;top:50%;width:3px;height:28px;background:#60a5fa;border-radius:3px;transform-origin:50% 100%;transform:translate(-50%,-100%) rotate(0deg);pointer-events:none}
.dialCap{position:absolute;left:50%;top:50%;width:13px;height:13px;border-radius:50%;background:#bfdbfe;transform:translate(-50%,-50%);pointer-events:none}
.dialValue{font-variant-numeric:tabular-nums;font-size:14px;font-weight:700}
.channelCard.disabled{opacity:.4}
.channelModeSettings{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin:10px 0}
.channelModeRow{display:flex;align-items:center;justify-content:space-between;gap:6px;background:#111c2a;padding:8px;border-radius:8px}
.channelModeRow select{padding:6px;font-size:12px;max-width:130px}
.settingsSection{border:1px solid #334155;border-radius:10px;padding:12px;margin:10px 0}.settingsSection h3{font-size:15px;margin:0 0 8px}
@media(max-width:380px){.channelGrid{grid-template-columns:1fr}.channelModeSettings{grid-template-columns:1fr}}.tabs button{flex:1}
details summary{cursor:pointer;font-weight:650} .dangerText{color:#fca5a5}
</style></head><body>
<div class="top"><div><h1>LittleRobot</h1><div class="small">SBUS · PCA9685 · Wi-Fi</div></div><span class="pill"><i id="wifiLamp" class="lamp on"></i>Wi-Fi</span></div>

<div class="card"><div class="row"><b>Состояние</b><span id="mixBadge" class="pill">MIX TX</span></div>
<div class="statusgrid" style="margin-top:10px"><div><span class="small">SBUS</span><br><b id="sbus">Нет сигнала</b></div><div><span class="small">Питание модулей</span><br><b id="power">ВЫКЛ</b></div><div><span class="small">Источник</span><br><b id="sourceLabel">Радиопульт</b></div><div><span class="small">Режим</span><br><b id="runMode">Ручное управление</b></div></div></div>
<div class="card"><h2>Управление</h2>
<div class="row"><label for="source">Источник команд</label><select id="source" onchange="setSource(this.value)"><option value="rc">Радиопульт SBUS</option><option value="wifi">Телефон Wi-Fi</option></select></div>
<div class="sticks">
 <div class="stickbox"><div class="sticktitle" id="leftStickTitle">ЛЕВЫЙ ДЖОЙСТИК · ГАЗ</div><div id="throttleStick" class="stick disabled" data-axis="throttle" role="slider" aria-label="Газ" aria-valuemin="-100" aria-valuemax="100" aria-valuenow="0"><div id="throttleKnob" class="knob"></div></div><div class="stickvalue" id="throttleVal">0%</div></div>
 <div class="stickbox"><div class="sticktitle" id="rightStickTitle">ПРАВЫЙ ДЖОЙСТИК · ПОВОРОТ</div><div id="steerStick" class="stick disabled" data-axis="steer" role="slider" aria-label="Поворот" aria-valuemin="-100" aria-valuemax="100" aria-valuenow="0"><div id="steerKnob" class="knob"></div></div><div class="stickvalue" id="steerVal">0%</div></div>
</div>
<button id="cruiseBtn" class="full" style="margin-top:10px" onclick="toggleCruise()" disabled>Включить круиз</button>
<div id="cruiseHint" class="controlhint">Круиз удерживает текущий газ; поворот остаётся ручным.</div>
<div id="stickHint" class="controlhint">Выбери «Телефон Wi-Fi» в источнике команд, чтобы включить джойстики.</div>
<div class="channelGrid" id="channelControls"></div>
<div class="grid" style="margin-top:12px"><button id="powerBtn" class="good" onclick="togglePower()">Включить питание</button><button class="danger" onclick="stopAll()">АВАРИЙНЫЙ STOP</button></div>
</div>
<div class="card"><h2>Запись и воспроизведение</h2><div class="row"><input id="routeName" placeholder="Название маршрута" style="flex:1;min-width:0"><button class="danger" onclick="startRecord()">● REC</button></div>
<div class="row" style="margin-top:9px"><span class="small" id="recState">Запись не ведётся</span><button onclick="stopRecord()">■ Завершить запись</button><button onclick="stopPlay()">Стоп PLAY</button></div>
<div id="records" style="margin-top:8px"><div class="small">Загрузка записей…</div></div>
<div class="small" style="margin-top:8px">SBUS CH1–CH8 записываются на соответствующие выходы PCA9685 с частотой 4 кадра/с (каждые 250 мс), включая CH8 для PT01F. Запись доступна с радиопульта и телефона независимо от PWM16. Воспроизведение доступно при любом выбранном источнике управления; для безопасности требуется актуальная связь, включённое питание и нейтраль перед запуском.</div><div class="controlhint">Во время воспроизведения можно подруливать: правым джойстиком телефона или CH2 радиопульта. Записанный маршрут при этом не останавливается.</div></div>
<div class="card"><details><summary>Настройки</summary><div style="margin-top:12px">
<div class="settingsSection"><h3>Подключение к устройству</h3><div class="small">ESP32 работает только как точка доступа Wi-Fi: <b>LittleRobot</b> · адрес <b>http://192.168.4.1</b>. Подключение к домашнему роутеру отключено.</div></div>
<div class="settingsSection"><h3>Частота и калибровка PCA9685</h3>
<div class="small">Частота PWM и частота внутреннего генератора настраиваются независимо. Для теста физически отключите питание двигателей. Тест действует 30 секунд, STEP/DIR отключён.</div>
<div class="row"><label>Частота PWM, Гц</label><input id="pcaFreq" type="number" min="40" max="100" step="0.01" value="71.43"></div>
<div class="row"><button onclick="document.getElementById('pcaFreq').value='71.43'">71,43 Гц</button><button onclick="document.getElementById('pcaFreq').value='50'">50 Гц</button></div>
<div class="row"><label>Генератор, МГц</label><input id="pcaOsc" type="number" min="20" max="30" step="0.01" value="25"></div>
<div class="row"><label>Выход для теста</label><select id="pcaCh"></select></div>
<div class="row"><button onclick="pcaCal(1000)">1000</button><button onclick="pcaCal(1500)">1500</button><button onclick="pcaCal(2000)">2000</button></div>
<div class="row"><button onclick="pcaCal(1500,true)">Сохранить обе частоты</button><button onclick="pcaCal(1500,false,true)">Завершить тест</button></div>
<div id="pcaCalInfo" class="small"></div></div>
<div class="settingsSection"><h3>Эталон PWM приёмника</h3>
<div class="small">CH1 → GPIO27, PWM15 → GPIO33 (только 3,3 В). Физически отключите двигатели.</div>
<label><input type="checkbox" id="isolated"> Двигатели физически отключены</label>
<div id="refInfo" class="small"></div>
<div class="row"><button onclick="refCal('clock')">Калибровать частоту</button><button onclick="refCal('center')">Записать нейтраль</button></div>
<div class="row"><button onclick="refCal('low')">Записать минимум CH1</button><button onclick="refCal('high')">Записать максимум CH1</button></div>
<div class="small">Гусеницы: минимум / нейтраль / максимум (мкс)</div>
<div class="row"><label>Левая</label><input id="leftMin" type="number" value="1000"><input id="leftCenter" type="number" value="1500"><input id="leftMax" type="number" value="2000"></div>
<div class="row"><label>Правая</label><input id="rightMin" type="number" value="1000"><input id="rightCenter" type="number" value="1500"><input id="rightMax" type="number" value="2000"></div>
<button onclick="refCal('trim')">Сохранить гусеницы</button></div>
<div class="row"><label>Микширование радиопульта</label><select id="mix" onchange="saveSettings()"><option value="tx">MIX пульта</option><option value="esp">MIX ESP32</option></select></div>
<div class="axis"><label><span>Нейтральная зона ходовых</span><b id="deadVal">50 мкс</b></label><input id="deadzone" type="range" min="0" max="150" step="5" value="50" oninput="deadVal.textContent=this.value+' мкс'" onchange="saveSettings()"></div>
<div class="axis"><label><span>Чувствительность руля</span><b id="sensVal">100%</b></label><input id="sensitivity" type="range" min="25" max="200" step="5" value="100" oninput="sensVal.textContent=this.value+'%'" onchange="saveSettings()"></div>
<div class="small">SBUS CH1–CH8 передаются на соответствующие выходы PCA9685. Все восемь каналов являются обычными PWM-каналами без специальных функций. Типы элементов управления CH3–CH8 задаются отдельно для Wi-Fi пульта. Запись и воспроизведение маршрутов доступны только через веб-интерфейс.</div>
<div id="invertList" style="margin-top:10px"><label><input class="invert" type="checkbox"> Инверсия левой гусеницы</label><br><label><input class="invert" type="checkbox"> Инверсия правой гусеницы</label></div>
<div id="channelModeSettings" class="channelModeSettings"></div>
<button class="full primary" style="margin-top:10px" onclick="saveSettings()">Сохранить настройки</button>
</div></details></div>
<div class="card"><h2>Диагностика</h2><div class="small" id="diag">Ожидание данных…</div><div id="channels" class="small" style="margin-top:8px"></div><div id="outputs" class="small" style="margin-top:8px"></div></div>
<script>
let cmd={throttle:0,steer:0,channels:[1500,1500,1500,1500,1500,1500]},source='rc',power=false,cruiseActive=false,cruiseThrottleCandidate=0,settingsLoaded=false,channelModes=[0,0,0,0,0,0];
let controlSocket=null,wsConnected=false;
function sendManualSocket(){
 if(source!=='wifi'||!controlSocket||controlSocket.readyState!==WebSocket.OPEN)return;
 try{
  controlSocket.send(JSON.stringify({type:'manual',throttle:cmd.throttle,steer:cmd.steer,channels:cmd.channels,cancelCruise:!!cmd.cancelCruise}));
 }catch(e){}
}
let trimLoaded=false;
function showReference(s){
 document.getElementById('refInfo').textContent=(s.refValid?'CH1: '+Number(s.refHz).toFixed(2)+' Гц / '+s.refUs+' мкс':'CH1: нет сигнала')+' · '+(s.fbValid?'PWM15: '+Number(s.fbHz).toFixed(2)+' Гц / '+s.fbUs+' мкс':'PWM15: нет сигнала');
 if(!trimLoaded){for(const k of ['leftMin','leftCenter','leftMax','rightMin','rightCenter','rightMax'])document.getElementById(k).value=s[k];trimLoaded=true;}
}
function refCal(action){
 const data={action,isolated:document.getElementById('isolated').checked};
 if(!data.isolated){alert('Физически отключите двигатели');return;}
 if(action==='trim'){for(const k of ['leftMin','leftMax','rightMin','rightMax'])data[k]=Number(document.getElementById(k).value);data.left=Number(document.getElementById('leftCenter').value);data.right=Number(document.getElementById('rightCenter').value);}
 post('/api/pca/reference',data).then(r=>{if(!r.ok)alert(r.error);else{trimLoaded=false;settingsLoaded=false;update();}}).catch(()=>alert('Нет связи'));
}
function applyLiveStatus(s){
 showReference(s);
 document.getElementById("pcaCalInfo").textContent="PWM: "+Number(s.pcaPwmHz).toFixed(2)+" Гц · расчётная: "+Number(s.pcaActualHz).toFixed(2)+" Гц · генератор: "+(s.pcaOscHz/1000000).toFixed(2)+" МГц · "+(s.pcaTestActive?"ТЕСТ":"Обычный режим");
 document.getElementById('diag').textContent='Кадров SBUS: '+s.sbusFrames+' · failsafe: '+(s.sbusFailsafe?'ДА':'нет')+' · потеря кадра: '+(s.sbusFrameLost?'ДА':'нет')+' · PCA9685: '+(s.pca?'OK':'ОШИБКА')+' · LittleFS свободно: '+s.fsFree+' байт · WS: '+(wsConnected?'подключён':'нет')+' · газ: '+Math.round((s.wifiThrottle||0)*100)+'% · поворот: '+Math.round((s.wifiSteering||0)*100)+'% · cmd: '+(s.wifiCommandCount||0)+' · age: '+(s.wifiCommandAgeMs||0)+' мс';
 document.getElementById('channels').textContent='SBUS raw CH1–CH8: '+s.channels.join(' / ');
 document.getElementById('outputs').textContent='PCA PWM1–PWM8: '+s.outputs.join(' / ')+' мкс · PWM16 питание: '+s.powerPwmUs+' мкс';
}
let wsRetryDelay=500;
function connectControlSocket(){
 if(controlSocket&&(controlSocket.readyState===WebSocket.OPEN||controlSocket.readyState===WebSocket.CONNECTING))return;
 const scheme=location.protocol==='https:'?'wss:':'ws:';
 const socket=new WebSocket(scheme+'//'+location.hostname+':81/');
 controlSocket=socket;
 socket.onopen=()=>{wsConnected=true;wsRetryDelay=500;sendManualSocket();};
 socket.onmessage=e=>{try{const s=JSON.parse(e.data);if(s.type==='status')applyLiveStatus(s);}catch(err){}};
 socket.onclose=()=>{wsConnected=false;if(controlSocket===socket)controlSocket=null;const wait=wsRetryDelay;wsRetryDelay=Math.min(10000,Math.round(wsRetryDelay*1.7));setTimeout(connectControlSocket,wait);};
 socket.onerror=()=>{try{socket.close();}catch(e){}};
}
let pcaCalConfirmed=false;
for(let i=0;i<8;i++){const o=document.createElement('option');o.value=i;o.textContent='PWM'+(i+1)+' (PCA '+i+')';document.getElementById('pcaCh').append(o)}
function pcaCal(pulse,save=false,stop=false){
 if(!stop&&!pcaCalConfirmed){if(!confirm('Силовое питание всех двигателей физически отключено?'))return;pcaCalConfirmed=true}
 post('/api/pca/calibration',{hz:Math.round(Number(document.getElementById('pcaOsc').value)*1000000),pwmHz:Number(document.getElementById('pcaFreq').value),channel:Number(document.getElementById('pcaCh').value),pulse,save,stop}).then(r=>{if(!r.ok)alert(r.error);else if(stop)pcaCalConfirmed=false}).catch(()=>alert('Нет связи'));
}
function post(url,data={}){return fetch(url,{method:'POST',cache:'no-store',headers:{'Content-Type':'application/json'},body:JSON.stringify(data),signal:AbortSignal.timeout(5000)}).then(r=>r.json())}
function setStick(k,event){if(source!=='wifi')return;const pad=document.getElementById(k+'Stick'),rect=pad.getBoundingClientRect(),radius=Math.min(rect.width,rect.height)*0.39;let v=0,dx=0,dy=0;if(k==='throttle'){v=Math.max(-1,Math.min(1,(rect.top+rect.height/2-event.clientY)/radius));dy=-v*radius}else{v=Math.max(-1,Math.min(1,(event.clientX-(rect.left+rect.width/2))/radius));dx=v*radius}cmd[k]=v;if(k==='throttle')cruiseThrottleCandidate=Math.abs(v)>=0.08?v:0;const pct=Math.round(v*100);document.getElementById(k+'Val').textContent=(pct>0?'+':'')+pct+'%';document.getElementById(k+'Knob').style.transform='translate(calc(-50% + '+dx+'px),calc(-50% + '+dy+'px))';pad.setAttribute('aria-valuenow',String(pct))}
function resetStick(k){cmd[k]=0;const knob=document.getElementById(k+'Knob');if(knob)knob.style.transform='translate(-50%,-50%)';const value=document.getElementById(k+'Val');if(value)value.textContent='0%';const pad=document.getElementById(k+'Stick');if(pad)pad.setAttribute('aria-valuenow','0')}
function bindStick(k){const pad=document.getElementById(k+'Stick');let active=null;pad.addEventListener('pointerdown',e=>{if(source!=='wifi')return;e.preventDefault();if(k==='throttle'&&cruiseActive){setCruiseUi(false);cmd.cancelCruise=true;sendManualSocket();cmd.cancelCruise=false;}active=e.pointerId;pad.setPointerCapture(active);setStick(k,e)});pad.addEventListener('pointermove',e=>{if(active===e.pointerId){e.preventDefault();setStick(k,e)}});const end=e=>{if(active===e.pointerId){active=null;resetStick(k)}};pad.addEventListener('pointerup',end);pad.addEventListener('pointercancel',end);pad.addEventListener('lostpointercapture',end)}
function setChannelPulse(i,pulse){cmd.channels[i]=Math.max(1000,Math.min(2000,Math.round(pulse)));const card=document.querySelector('[data-channel-index="'+i+'"]');if(!card)return;const value=card.querySelector('.dialValue');if(value)value.textContent=cmd.channels[i]+' мкс';card.querySelectorAll('[data-pulse]').forEach(b=>b.classList.toggle('active',Number(b.dataset.pulse)===cmd.channels[i]));const needle=card.querySelector('.dialNeedle');if(needle){const angle=-135+(cmd.channels[i]-1000)*270/1000;needle.style.transform='translate(-50%,-100%) rotate('+angle+'deg)'}}
function setDialFromPointer(i,dial,e){const r=dial.getBoundingClientRect(),dx=e.clientX-(r.left+r.width/2),dy=e.clientY-(r.top+r.height/2);let angle=Math.atan2(dy,dx)*180/Math.PI+90;if(angle>180)angle-=360;if(angle< -180)angle+=360;angle=Math.max(-135,Math.min(135,angle));setChannelPulse(i,1000+(angle+135)*1000/270)}
function renderChannelControls(){const root=document.getElementById('channelControls');root.innerHTML='';for(let i=0;i<6;i++){const ch=i+3,card=document.createElement('div');card.className='channelCard'+(source==='wifi'?'':' disabled');card.dataset.channelIndex=i;const head=document.createElement('div');head.className='channelHead';head.innerHTML='<span>CH'+ch+'</span><span class="small">'+(channelModes[i]===0?'3 позиции':'Вращение')+'</span>';card.append(head);if(channelModes[i]===0){const row=document.createElement('div');row.className='switch3';[['−',1000],['0',1500],['+',2000]].forEach(([label,pulse])=>{const b=document.createElement('button');b.textContent=label;b.dataset.pulse=pulse;b.onclick=()=>setChannelPulse(i,pulse);row.append(b)});card.append(row)}else{const row=document.createElement('div');row.className='dialrow';const dial=document.createElement('div');dial.className='dial';dial.innerHTML='<div class="dialNeedle"></div><div class="dialCap"></div>';let active=null;dial.addEventListener('pointerdown',e=>{if(source!=='wifi')return;e.preventDefault();active=e.pointerId;dial.setPointerCapture(active);setDialFromPointer(i,dial,e)});dial.addEventListener('pointermove',e=>{if(active===e.pointerId)setDialFromPointer(i,dial,e)});const end=e=>{if(active===e.pointerId)active=null};dial.addEventListener('pointerup',end);dial.addEventListener('pointercancel',end);const val=document.createElement('div');val.className='dialValue';val.textContent=cmd.channels[i]+' мкс';row.append(dial,val);card.append(row)}root.append(card);setChannelPulse(i,cmd.channels[i])}syncChannelEnabled()}
function renderChannelSettings(){const root=document.getElementById('channelModeSettings');root.innerHTML='';for(let i=0;i<6;i++){const row=document.createElement('div');row.className='channelModeRow';const label=document.createElement('b');label.textContent='CH'+(i+3);const select=document.createElement('select');select.innerHTML='<option value="0">3 позиции</option><option value="1">Вращающийся</option>';select.value=String(channelModes[i]);select.onchange=()=>{channelModes[i]=Number(select.value);renderChannelControls();saveSettings()};row.append(label,select);root.append(row)}}
function syncChannelEnabled(){document.querySelectorAll('.channelCard').forEach(x=>{x.classList.toggle('disabled',source!=='wifi');x.querySelectorAll('button').forEach(b=>b.disabled=source!=='wifi')})}
function resetManualControls(){cmd.throttle=0;cmd.steer=0;cruiseThrottleCandidate=0;cmd.channels=[1500,1500,1500,1500,1500,1500];resetStick('throttle');resetStick('steer');renderChannelControls()}
function syncControlEnabled(){const enabled=source==='wifi';document.querySelectorAll('.stick').forEach(x=>x.classList.toggle('disabled',!enabled));syncChannelEnabled();document.getElementById('stickHint').textContent=enabled?'Каналы CH3–CH8 доступны ниже; отпускай органы управления для возврата в нейтраль.':'Выбери «Телефон Wi-Fi», чтобы управлять каналами с телефона.'}
function setCruiseUi(active,throttle=0){cruiseActive=!!active;const b=document.getElementById('cruiseBtn');if(!b)return;if(cruiseActive){b.textContent='Круиз включён · '+Math.round(throttle)+'% · выключить'}else if(Math.abs(cruiseThrottleCandidate)>=0.08){b.textContent='Включить круиз · '+Math.round(cruiseThrottleCandidate*100)+'%'}else{b.textContent='Включить круиз'}b.classList.toggle('good',cruiseActive);b.disabled=source!=='wifi'||(!cruiseActive&&Math.abs(cruiseThrottleCandidate)<0.08);document.getElementById('cruiseHint').textContent=cruiseActive?'Скорость зафиксирована на '+Math.round(throttle)+'%. Поворот работает вручную; касание газа отключит круиз.':'Отклони и отпусти левый джойстик на нужную скорость. Питание PWM16 на круиз не влияет.'}
function toggleCruise(){if(cruiseActive){post('/api/cruise',{enabled:false}).then(r=>{if(!r.ok)alert(r.error||'Не удалось выключить круиз');update()}).catch(()=>alert('Нет связи с ESP32'));return;}if(Math.abs(cruiseThrottleCandidate)<0.08){alert('Сначала отклони левый джойстик на нужную скорость, отпусти его и нажми кнопку круиза.');return;}post('/api/cruise',{enabled:true,throttle:cruiseThrottleCandidate}).then(r=>{if(!r.ok)alert(r.error||'Не удалось включить круиз');else cruiseThrottleCandidate=0;update()}).catch(()=>alert('Нет связи с ESP32'))}
function disengageCruise(){if(!cruiseActive)return;setCruiseUi(false);post('/api/cruise',{enabled:false}).catch(()=>{})}
function setSource(v){if(cruiseActive)disengageCruise();resetManualControls();source=v;setCruiseUi(false);syncControlEnabled();post('/api/source',{source:v}).catch(()=>{})}
function togglePower(){const requested=!power;if(power)cruiseThrottleCandidate=0;const b=document.getElementById('powerBtn');b.disabled=true;b.textContent=requested?'Включаем…':'Выключаем…';post('/api/power',{enabled:requested}).then(r=>{if(!r.ok)alert('ESP32 отказала во включении питания: '+(r.error||'причина не указана'));return update()}).catch(()=>alert('Нет ответа ESP32 при переключении питания')).finally(()=>{b.disabled=false;update()})}
function stopAll(){setCruiseUi(false);resetManualControls();post('/api/stop',{}).then(update)}
function startRecord(){post('/api/record/start',{title:document.getElementById('routeName').value}).then(r=>{if(!r.ok)alert(r.error||'Не удалось начать запись');update();loadRecords()})}
function stopRecord(){post('/api/record/stop',{}).then(()=>{update();loadRecords()})}
function playFile(file){if(!confirm('Воспроизвести маршрут '+file+'? Убедись, что зона движения свободна.'))return;post('/api/play',{file}).then(r=>{if(!r.ok)alert(r.error||'Не удалось запустить');update()})}
function stopPlay(){post('/api/play/stop',{}).then(()=>{update();loadRecords()})}
function deleteFile(file){if(!confirm('Удалить '+file+'?'))return;post('/api/delete',{file}).then(loadRecords)}
function saveSettings(){const invert=[...document.querySelectorAll('.invert')].map(x=>x.checked);post('/api/settings',{mix:document.getElementById('mix').value,deadzone:Number(document.getElementById('deadzone').value),sensitivity:Number(document.getElementById('sensitivity').value),invert,channelModes}).then(r=>{if(!r.ok)alert(r.error||'Ошибка сохранения')})}
function renderRecords(items){const el=document.getElementById('records');el.innerHTML='';if(!items.length){el.innerHTML='<div class="small">Записей пока нет</div>';return}items.forEach(x=>{const row=document.createElement('div');row.className='recordrow';const info=document.createElement('div'),title=document.createElement('b'),meta=document.createElement('div');title.textContent=x.title;meta.className='small';meta.textContent=x.duration+' · '+x.frames+' кадров';info.append(title,meta);const actions=document.createElement('div'),play=document.createElement('button'),del=document.createElement('button');play.className='good';play.textContent='▶';play.onclick=()=>playFile(x.file);del.textContent='✕';del.onclick=()=>deleteFile(x.file);actions.append(play,del);row.append(info,actions);el.append(row)})}
function loadRecords(){fetch('/api/records').then(r=>r.json()).then(j=>renderRecords(j.records||[])).catch(()=>{})}
function update(){fetch('/api/status').then(r=>r.json()).then(s=>{showReference(s);power=s.power;if(source!==s.source){source=s.source;resetManualControls();syncControlEnabled()}setCruiseUi(!!s.cruise,s.cruiseThrottle||0);document.getElementById('source').value=source;document.getElementById('power').textContent=power?'ВКЛ':'ВЫКЛ';document.getElementById('powerBtn').textContent=power?'Выключить питание':'Включить питание';document.getElementById('sbus').textContent=s.sbus?'OK':'Нет сигнала';document.getElementById('sbus').style.color=s.sbus?'#4ade80':'#fca5a5';document.getElementById('sourceLabel').textContent=source==='rc'?'Радиопульт':'Телефон';document.getElementById('mixBadge').textContent=s.mix==='esp'?'● MIX ESP32':'● MIX TX';document.getElementById('mixBadge').style.color=s.mix==='esp'?'#4ade80':'#93c5fd';const espMix=s.mix==='esp';document.getElementById('leftStickTitle').textContent=espMix?'ЛЕВЫЙ ДЖОЙСТИК · ГАЗ':'ЛЕВЫЙ ДЖОЙСТИК · ЛЕВАЯ ГУСЕНИЦА';document.getElementById('rightStickTitle').textContent=espMix?'ПРАВЫЙ ДЖОЙСТИК · ПОВОРОТ':'ПРАВЫЙ ДЖОЙСТИК · ПРАВАЯ ГУСЕНИЦА';document.getElementById('stickHint').textContent=source==='wifi'?(espMix?'MIX ESP: левый джойстик задаёт газ, правый — поворот.':'MIX TX: джойстики независимо управляют гусеницами.'):'Выбери «Телефон Wi-Fi», чтобы управлять каналами с телефона.';document.getElementById('runMode').textContent=s.playing?'ВОСПРОИЗВЕДЕНИЕ':s.recording?'ЗАПИСЬ':'Ручное управление';document.getElementById('recState').textContent=s.recording?'● Идёт запись':'Запись не ведётся';if(!settingsLoaded){document.getElementById("pcaOsc").value=s.pcaOscHz/1000000;document.getElementById("pcaFreq").value=s.pcaPwmHz;channelModes=(s.channelModes||[0,0,0,0,0,0]).slice(0,6);while(channelModes.length<6)channelModes.push(0);document.getElementById('mix').value=s.mixSetting||s.mix;document.getElementById('deadzone').value=s.deadzone;document.getElementById('deadVal').textContent=s.deadzone+' мкс';document.getElementById('sensitivity').value=s.sensitivity;document.getElementById('sensVal').textContent=s.sensitivity+'%';document.querySelectorAll('.invert').forEach((x,i)=>x.checked=!!s.invert[i]);renderChannelSettings();renderChannelControls();settingsLoaded=true}document.getElementById('diag').textContent='Кадров SBUS: '+s.sbusFrames+' · failsafe: '+(s.sbusFailsafe?'ДА':'нет')+' · потеря кадра: '+(s.sbusFrameLost?'ДА':'нет')+' · PCA9685: '+(s.pca?'OK':'ОШИБКА')+' · LittleFS свободно: '+s.fsFree+' байт';document.getElementById('channels').textContent='SBUS raw CH1–CH8: '+s.channels.join(' / ');document.getElementById('outputs').textContent='PCA PWM1–PWM8: '+s.outputs.join(' / ')+' мкс · PWM16 питание: '+s.powerPwmUs+' мкс'}).catch(()=>{document.getElementById('wifiLamp').className='lamp warn'})}
bindStick('throttle');bindStick('steer');syncControlEnabled();connectControlSocket();setInterval(sendManualSocket,20);document.addEventListener('visibilitychange',()=>{if(document.hidden&&source==='wifi'){disengageCruise();resetManualControls();sendManualSocket();}});setInterval(update,1000);loadRecords();update();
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
  return (uint16_t)constrain(lroundf((float)pulseUs * pcaOscHz / ((pcaPrescale + 1.0f) * 1000000.0f)), 0L, 4095L);
}

void writePwmChannel(uint8_t channel, uint16_t pulseUs) {
  if (!pcaReady || channel > 15) return;
  if (pulseUs == 0) pca.setPWM(channel, 0, 4096); // true full OFF
  else pca.setPWM(channel, 0, pulseToTicks(clampPulse(pulseUs)));
}

// CH8 mirrors the final PWM output, including recorded routes.
bool stepReady = false;
uint32_t stepHz = 0;
bool stepDirection = false;
bool stepNeedsNeutral = true;
void stopStep() {
  if (stepReady && stepHz) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(STEP_PIN, 0);
#else
    ledcWrite(STEP_LEDC_CHANNEL, 0);
#endif
  }
  stepHz = 0;
}
void setupStep() {
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(DIR_PIN, LOW);
  pinMode(STEP_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  stepReady = ledcAttach(STEP_PIN, STEP_MIN_HZ, 8);
#else
  stepReady = ledcSetup(STEP_LEDC_CHANNEL, STEP_MIN_HZ, 8) > 0;
  if (stepReady) ledcAttachPin(STEP_PIN, STEP_LEDC_CHANNEL);
#endif
  Serial.printf("CH8 STEP/DIR: %s (GPIO25/26)\n", stepReady ? "OK" : "ERROR");
}
void updateStep(uint16_t pulse) {
  if (!stepReady) return;
  int delta = constrain((int)pulse, 1000, 2000) - 1500;
  int magnitude = abs(delta);
  if (magnitude <= STEP_DEADZONE_US) {
    stopStep();
    stepNeedsNeutral = false;
    return;
  }
  if (stepNeedsNeutral) { stopStep(); return; }
  bool direction = delta > 0;
  if (direction != stepDirection) {
    stopStep();
    delayMicroseconds(10);
    digitalWrite(DIR_PIN, direction ? HIGH : LOW);
    stepDirection = direction;
    delayMicroseconds(10);
  }
  uint32_t hz = map(magnitude, STEP_DEADZONE_US + 1, 500, STEP_MIN_HZ, STEP_MAX_HZ);
  if (hz != stepHz) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    stepHz = ledcWriteTone(STEP_PIN, hz);
#else
    stepHz = ledcWriteTone(STEP_LEDC_CHANNEL, hz);
#endif
  }
}
float sbusNormalized(uint8_t channel);
bool controlFresh();
void writeAllOutputs() {
  for (uint8_t i = 0; i < PWM_OUTPUT_COUNT; ++i) writePwmChannel(i, outputPulse[i]);
  if (controlFresh()) updateStep(outputPulse[7]);
  else { stopStep(); stepNeedsNeutral = true; }
}

float applyDeadzone(float value);

void setNeutralOutputs() {
  for (uint8_t i = 0; i < PWM_OUTPUT_COUNT; ++i) {
    outputPulse[i] = (i < 2) ? pulseCenter[i] : PCA_SPARE_NEUTRAL_US;
  }
  writeAllOutputs();
}

void setPowerEnabled(bool enabled) {
  // PWM16 is only a separate power-control output. Cruise is independent:
  // physical motor power may be enabled through an external/bypass switch.
  if (enabled == powerEnabled) return;
  // While a route is playing, PWM16 is an independent power relay output.
  // Toggling it must never overwrite the eight route PWM channels.
  if (playing) {
    if (!enabled) {
      writePwmChannel(PWM_POWER, 0);
      powerEnabled = false;
    } else if (pcaReady) {
      writePwmChannel(PWM_POWER, 2000);
      powerEnabled = true;
    }
    return;
  }
  if (!enabled) {
    powerEnabled = false;
    writePwmChannel(PWM_POWER, 0);
    setNeutralOutputs();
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
  pcaOscHz = constrain(prefs.getUInt("pcaOsc", 25000000), 20000000UL, 30000000UL);
  pcaPwmHz = prefs.getFloat("pcaPwmHz", PWM_DEFAULT_HZ);
  if (!isfinite(pcaPwmHz) || pcaPwmHz < 40.0f || pcaPwmHz > 100.0f) pcaPwmHz = PWM_DEFAULT_HZ;
  sbusCenter[0]=constrain(prefs.getUShort("rcCenter0",992),800,1200);
  sbusCenter[1]=constrain(prefs.getUShort("rcCenter1",992),800,1200);
  sbusLow=constrain(prefs.getUShort("rcLow",172),0,600);
  sbusHigh=constrain(prefs.getUShort("rcHigh",1811),1400,2047);
  refLow=constrain(prefs.getUShort("refLow",1000),800,1399);
  refHigh=constrain(prefs.getUShort("refHigh",2000),1601,2200);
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
  for (uint8_t i = 0; i < 6; ++i) {
    String k = "chMode" + String(i + 3);
    channelMode[i] = constrain(prefs.getUChar(k.c_str(), 0), 0, 1);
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
  if (doc["channelModes"].is<JsonArray>()) {
    JsonArray modes = doc["channelModes"].as<JsonArray>();
    for (uint8_t i = 0; i < 6 && i < modes.size(); ++i) {
      channelMode[i] = constrain(modes[i].as<int>(), 0, 1);
      String k = "chMode" + String(i + 3);
      prefs.putUChar(k.c_str(), channelMode[i]);
    }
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
  uint8_t flags = sbusFrame[23];
  sbusFrameLost = flags & 0x04;
  sbusFailsafe = flags & 0x08;
  lastSbusFrameMs = millis();
  ++sbusFrameCount;
  sbusValid = !sbusFailsafe && !sbusFrameLost;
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
  if (channel >= 8) return 0.0f;
  int v = sbusChannels[channel];
  int center = channel<2 ? sbusCenter[channel] : 992;
  float n = (v >= center) ? (float)(v-center)/max(1,(int)sbusHigh-center) : (float)(v-center)/max(1,center-(int)sbusLow);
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
  if (controlSource == "rc") return sbusValid && !sbusFrameLost && (millis() - lastSbusFrameMs <= SBUS_TIMEOUT_MS);
  return wifiCommandSeen && (millis() - lastWifiCommandMs <= WIFI_COMMAND_TIMEOUT_MS);
}

float pulseToNormalized(uint8_t output, uint16_t pulse) {
  pulse = clampPulse(pulse);
  float value = 0.0f;
  if (pulse < pulseCenter[output]) {
    const uint16_t span = pulseCenter[output] - pulseMin[output];
    value = span ? (float)((int)pulse - (int)pulseCenter[output]) / span : 0.0f;
  } else {
    const uint16_t span = pulseMax[output] - pulseCenter[output];
    value = span ? (float)(pulse - pulseCenter[output]) / span : 0.0f;
  }
  if (invertChannel[output]) value = -value;
  return constrain(value, -1.0f, 1.0f);
}

float livePlaybackSteering() {
  // Phone: right stick is steering. RC: use CH2 directly when mixing is
  // performed on ESP32; with transmitter-side tank mixing, extract steering
  // from the differential between the two track channels.
  float raw = wifiSteering;
  if (controlSource == "rc") {
    raw = mixModeIsEsp()
      ? sbusNormalized(1)
      : (sbusNormalized(0) - sbusNormalized(1)) * 0.5f;
  }
  return applyDeadzone(raw) * ((float)steeringSensitivity / 100.0f);
}

bool driveInputsNeutral() {
  // Power may be toggled from the phone in either source mode. Only require
  // the two traction controls to be centered; auxiliary CH3-CH8 controls
  // must not prevent enabling motor power.
  if (controlSource == "rc") {
    return fabsf(sbusNormalized(0)) < 0.08f && fabsf(sbusNormalized(1)) < 0.08f;
  }
  const float effectiveThrottle = wifiCruiseActive ? wifiCruiseThrottle : wifiThrottle;
  return fabsf(effectiveThrottle) < 0.08f && fabsf(wifiSteering) < 0.08f;
}

bool inputsNeutral() {
  // Playback start safety checks only the two traction channels (CH1/CH2).
  // Auxiliary channels CH3-CH8 must not block route playback.
  return driveInputsNeutral();
}

uint16_t sbusToPulse(uint8_t channel) {
  if (channel >= 8) return 1500;
  const int raw = sbusChannels[channel];
  return (uint16_t)constrain((int)refLow + (raw-(int)sbusLow)*((int)refHigh-refLow)/((int)sbusHigh-sbusLow), (int)refLow, (int)refHigh);
}

void calculateManualOutputs() {
  if (controlSource == "rc") {
    float left = sbusNormalized(0);
    float right = sbusNormalized(1);
    if (mixModeIsEsp()) {
      float throttle = sbusNormalized(0);
      float steering = sbusNormalized(1);
      float turn = steering * ((float)steeringSensitivity / 100.0f);
      left = constrain(throttle + turn, -1.0f, 1.0f);
      right = constrain(throttle - turn, -1.0f, 1.0f);
    }
    outputPulse[0] = normalizedToPulse(0, left, true);
    outputPulse[1] = normalizedToPulse(1, right, true);
    for (uint8_t i = 2; i < PWM_OUTPUT_COUNT; ++i) outputPulse[i] = sbusToPulse(i);
  } else {
    // Phone control is always mixed on the ESP32, regardless of the
    // transmitter MIX setting. The phone sends raw throttle + steering.
    float turn = wifiSteering * ((float)steeringSensitivity / 100.0f);
    const float throttle = wifiCruiseActive ? wifiCruiseThrottle : wifiThrottle;
    float left = constrain(throttle + turn, -1.0f, 1.0f);
    float right = constrain(throttle - turn, -1.0f, 1.0f);
    outputPulse[0] = normalizedToPulse(0, left, true);
    outputPulse[1] = normalizedToPulse(1, right, true);
    for (uint8_t i = 0; i < 6; ++i) outputPulse[i + 2] = constrain(wifiChannelPulse[i], 1000, 2000);
  }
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
  if (!fsReady || playing || recording || !controlFresh()) return false;
  String path = nextRouteFilename();
  if (!path.length()) return false;
  recordFile = LittleFS.open(path, FILE_WRITE);
  if (!recordFile) return false;

  memset(&routeHeader, 0, sizeof(routeHeader));
  memcpy(routeHeader.magic, "LRB1", 4);
  routeHeader.version = 4;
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
  playbackFrame = {};
  if (playbackRouteVersion == 1) {
    if (playbackFile.available() < (int)sizeof(RouteFrameV1)) { playbackHasFrame = false; return false; }
    RouteFrameV1 oldFrame{};
    if (playbackFile.read((uint8_t *)&oldFrame, sizeof(oldFrame)) != sizeof(oldFrame)) { playbackHasFrame = false; return false; }
    playbackFrame.tMs = oldFrame.tMs;
    for (uint8_t i = 0; i < 4; ++i) playbackFrame.pulse[i] = oldFrame.pulse[i];
    for (uint8_t i = 4; i < 8; ++i) playbackFrame.pulse[i] = 1500;
  } else if (playbackRouteVersion == 2) {
    if (playbackFile.available() < (int)sizeof(RouteFrameV2)) { playbackHasFrame = false; return false; }
    RouteFrameV2 oldFrame{};
    if (playbackFile.read((uint8_t *)&oldFrame, sizeof(oldFrame)) != sizeof(oldFrame)) { playbackHasFrame = false; return false; }
    playbackFrame.tMs = oldFrame.tMs;
    for (uint8_t i = 0; i < 4; ++i) playbackFrame.pulse[i] = oldFrame.pulse[i];
    for (uint8_t i = 4; i < 8; ++i) playbackFrame.pulse[i] = 1500;
  } else if (playbackRouteVersion == 3) {
    if (playbackFile.available() < (int)sizeof(RouteFrameV3)) { playbackHasFrame = false; return false; }
    RouteFrameV3 oldFrame{};
    if (playbackFile.read((uint8_t *)&oldFrame, sizeof(oldFrame)) != sizeof(oldFrame)) { playbackHasFrame = false; return false; }
    playbackFrame.tMs = oldFrame.tMs;
    for (uint8_t i = 0; i < 8; ++i) playbackFrame.pulse[i] = oldFrame.pulse[i];
  } else if (playbackRouteVersion == 4) {
    if (playbackFile.available() < (int)sizeof(RouteFrame)) { playbackHasFrame = false; return false; }
    if (playbackFile.read((uint8_t *)&playbackFrame, sizeof(RouteFrame)) != sizeof(RouteFrame)) { playbackHasFrame = false; return false; }
  } else { playbackHasFrame = false; return false; }
  playbackHasFrame = true;
  return true;
}

bool startPlayback(const String &fileName, String &error) {
  error = "";
  if (!fsReady) { error = "LittleFS не смонтирована: память с маршрутами недоступна"; return false; }
  if (playing) { error = "Воспроизведение уже запущено"; return false; }
  if (recording) { error = "Сначала останови запись маршрута"; return false; }
  if (!controlFresh()) {
    error = controlSource == "rc"
      ? "Нет актуального сигнала SBUS: проверь приёмник и радиосвязь"
      : "Нет актуальной связи с телефоном: проверь Wi-Fi и страницу управления";
    return false;
  }
  if (!inputsNeutral()) {
    error = "Гусеницы не в нейтрали: отпусти CH1 и CH2 (газ и поворот). CH3–CH8 не проверяются";
    return false;
  }
  String path = cleanRouteFile(fileName);
  if (!path.length()) { error = "Некорректное имя файла маршрута"; return false; }
  if (!LittleFS.exists(path)) { error = "Файл маршрута не найден в LittleFS: " + path; return false; }

  playbackFile = LittleFS.open(path, FILE_READ);
  if (!playbackFile) { error = "Не удалось открыть файл маршрута: " + path; return false; }
  RouteHeader header{};
  if (playbackFile.read((uint8_t *)&header, sizeof(header)) != sizeof(header)) {
    playbackFile.close();
    error = "Файл маршрута повреждён: не удалось прочитать заголовок";
    return false;
  }
  if (memcmp(header.magic, "LRB1", 4) != 0 || (header.version != 1 && header.version != 2 && header.version != 3 && header.version != 4)) {
    playbackFile.close();
    error = "Неподдерживаемый формат или версия файла маршрута";
    return false;
  }
  playbackRouteVersion = header.version;
  if (!readNextPlaybackFrame()) {
    playbackFile.close();
    error = "В файле маршрута нет кадров или данные повреждены";
    return false;
  }
  currentRecordName = path.substring(1);
  playbackStartMs = millis();
  lastPlaybackOutputMs = playbackStartMs - CONTROL_TICK_MS;
  playbackCurrentValid = false;
  playing = true;
  return true;
}

void stopPlayback(bool neutralize = true) {
  if (playbackFile) playbackFile.close();
  playing = false;
  playbackHasFrame = false;
  playbackCurrentValid = false;
  if (neutralize) setNeutralOutputs();
}

void playbackTick() {
  if (!playing) return;
  const uint32_t now = millis();
  const uint32_t elapsed = now - playbackStartMs;

  // Advance the recorded route on its own timeline (normally 4 frames/sec).
  // Keep the current frame between route samples so steering can be refreshed
  // independently at the 50 Hz control rate.
  while (playbackHasFrame && elapsed >= playbackFrame.tMs) {
    playbackCurrentFrame = playbackFrame;
    playbackCurrentValid = true;
    readNextPlaybackFrame();
  }
  if (!playbackCurrentValid || now - lastPlaybackOutputMs < CONTROL_TICK_MS) return;
  lastPlaybackOutputMs = now;

  // Keep the recorded route as the base movement. Decode its left/right
  // track commands, then add the operator's live steering correction.
  const float routeLeft = pulseToNormalized(0, playbackCurrentFrame.pulse[0]);
  const float routeRight = pulseToNormalized(1, playbackCurrentFrame.pulse[1]);
  const float routeThrottle = (routeLeft + routeRight) * 0.5f;
  const float routeTurn = (routeLeft - routeRight) * 0.5f;
  const float turn = routeTurn + livePlaybackSteering();

  outputPulse[0] = normalizedToPulse(0, constrain(routeThrottle + turn, -1.0f, 1.0f), false);
  outputPulse[1] = normalizedToPulse(1, constrain(routeThrottle - turn, -1.0f, 1.0f), false);
  for (uint8_t i = 2; i < PWM_OUTPUT_COUNT; ++i) {
    outputPulse[i] = clampPulse(playbackCurrentFrame.pulse[i]);
  }
  writeAllOutputs();

  if (!playbackHasFrame) {
    // Route completion stops only the recorded PWM motion; PWM16 keeps its
    // independently selected state.
    stopPlayback(true);
    return;
  }
}

void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

void fillStatus(JsonDocument &doc) {
  doc["sbus"] = sbusValid && (millis() - lastSbusFrameMs <= SBUS_TIMEOUT_MS);
  doc["sbusFailsafe"] = sbusFailsafe;
  doc["sbusFrameLost"] = sbusFrameLost;
  doc["sbusFrames"] = sbusFrameCount;
  doc["pca"] = pcaReady;
  doc["pcaOscHz"] = pcaOscHz;
  doc["pcaPwmHz"] = pcaPwmHz;
  doc["pcaActualHz"] = pcaOscHz / (4096.0f * (pcaPrescale + 1.0f));
  doc["pcaPrescale"] = pcaPrescale;
  doc["pcaTestActive"] = pcaTestActive;
  doc["stepHz"] = stepHz;
  doc["stepDir"] = stepDirection;
  doc["stepReady"] = stepReady;
  doc["fs"] = fsReady;
  doc["fsFree"] = fsReady ? LittleFS.totalBytes() - LittleFS.usedBytes() : 0;
  doc["power"] = powerEnabled;
  doc["powerPwmUs"] = powerEnabled ? 2000 : 0;
  JsonArray modes = doc["channelModes"].to<JsonArray>();
  for (uint8_t i = 0; i < 6; ++i) modes.add(channelMode[i]);
  doc["recording"] = recording;
  doc["playing"] = playing;
  doc["source"] = controlSource;
  doc["cruise"] = wifiCruiseActive;
  doc["cruiseThrottle"] = (int)lroundf(wifiCruiseThrottle * 100.0f);
  doc["mixSetting"] = mixModeIsEsp() ? "esp" : "tx";
  doc["mix"] = (controlSource == "wifi" || mixModeIsEsp()) ? "esp" : "tx";
  doc["deadzone"] = deadzoneUs;
  doc["sensitivity"] = steeringSensitivity;
  doc["wifiThrottle"] = wifiThrottle;
  doc["wifiSteering"] = wifiSteering;
  doc["wifiCommandCount"] = wifiCommandCount;
  doc["wifiCommandAgeMs"] = wifiCommandSeen ? millis() - lastWifiCommandMs : 0;
  doc["wsConnected"] = controlWs.connectedClients() > 0;
  doc["wifiMode"] = "AP+STA";
  PwmSample ref=samplePwm(refCapture), fb=samplePwm(feedbackCapture);
  doc["refValid"]=ref.valid; doc["refUs"]=ref.width; doc["refHz"]=ref.valid?1000000.0f/ref.period:0;
  doc["fbValid"]=fb.valid; doc["fbUs"]=fb.width; doc["fbHz"]=fb.valid?1000000.0f/fb.period:0;
  doc["leftCenter"]=pulseCenter[0]; doc["rightCenter"]=pulseCenter[1];
  doc["leftMin"]=pulseMin[0]; doc["rightMin"]=pulseMin[1]; doc["leftMax"]=pulseMax[0]; doc["rightMax"]=pulseMax[1];
  doc["apClients"] = WiFi.softAPgetStationNum();
  doc["apIp"] = WiFi.softAPIP().toString();
  JsonArray inv = doc["invert"].to<JsonArray>();
  for (uint8_t i = 0; i < 4; ++i) inv.add(invertChannel[i]);
  JsonArray channels = doc["channels"].to<JsonArray>();
  for (uint8_t i = 0; i < 8; ++i) channels.add(sbusChannels[i]);
  JsonArray outputs = doc["outputs"].to<JsonArray>();
  for (uint8_t i = 0; i < PWM_OUTPUT_COUNT; ++i) outputs.add(outputPulse[i]);
}

void handleStatus() {
  JsonDocument doc;
  fillStatus(doc);
  server.send(200, "application/json", jsonResponse(doc));
}

void broadcastStatus() {
  if (!controlWs.connectedClients()) return;
  JsonDocument doc;
  doc["type"] = "status";
  fillStatus(doc);
  String payload;
  serializeJson(doc, payload);
  controlWs.broadcastTXT(payload);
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
          uint32_t frameSize = h.version == 1 ? sizeof(RouteFrameV1) : (h.version == 2 ? sizeof(RouteFrameV2) : (h.version == 3 ? sizeof(RouteFrameV3) : sizeof(RouteFrame)));
          uint32_t frames = (h.version >= 1 && h.version <= 4) ? (file.size() - sizeof(RouteHeader)) / frameSize : 0;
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
                RouteFrameV2 lastFrame{};
                if (file.read((uint8_t *)&lastFrame, sizeof(lastFrame)) == sizeof(lastFrame)) durationMs = lastFrame.tMs;
              } else if (h.version == 3) {
                RouteFrameV3 lastFrame{};
                if (file.read((uint8_t *)&lastFrame, sizeof(lastFrame)) == sizeof(lastFrame)) durationMs = lastFrame.tMs;
              } else if (h.version == 4) {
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

void applyManualCommand(JsonDocument &doc) {
  if(wifiNeedsNeutral){
    float t=doc["throttle"] | 0.0f, s=doc["steer"] | 0.0f;
    if(!isfinite(t)||!isfinite(s)||fabsf(t)>0.05f||fabsf(s)>0.05f) return;
    wifiNeedsNeutral=false;
  }
  if (doc["cancelCruise"] | false) {
    wifiCruiseActive = false;
    wifiCruiseThrottle = 0.0f;
  }
  wifiThrottle = constrain(doc["throttle"] | 0.0f, -1.0f, 1.0f);
  wifiSteering = constrain(doc["steer"] | 0.0f, -1.0f, 1.0f);
  if (doc["channels"].is<JsonArray>()) {
    JsonArray channels = doc["channels"].as<JsonArray>();
    for (uint8_t i = 0; i < 6 && i < channels.size(); ++i) {
      wifiChannelPulse[i] = constrain(channels[i].as<int>(), 1000, 2000);
    }
  }
  wifiCommandSeen = true;
  lastWifiCommandMs = millis();
  ++wifiCommandCount;
}

void handleManual() {
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  applyManualCommand(doc);
  sendResult(true);
}

void resetWifiSession() {
  wifiCommandSeen=false; wifiNeedsNeutral=true;
  wifiThrottle=0; wifiSteering=0; wifiCruiseActive=false; wifiCruiseThrottle=0;
  for(uint8_t i=0;i<6;++i) wifiChannelPulse[i]=1500;
  if(controlSource=="wifi"){
    if(recording) stopRecording();
    if(playing) stopPlayback();
    stopStep(); stepNeedsNeutral=true;
    if(!pcaTestActive) setNeutralOutputs();
  }
}
void serviceApEvents(){
  portENTER_CRITICAL(&apEventMux);
  bool changed=apSessionChanged, connected=apClientConnected;
  uint32_t joins=apConnectCount, leaves=apDisconnectCount;
  apSessionChanged=false;
  portEXIT_CRITICAL(&apEventMux);
  if(!changed) return;
  resetWifiSession();
  activeWsClient=-1;
  controlWs.disconnect();
  Serial.printf("WiFi AP: %s | clients=%u | joins=%lu leaves=%lu\n",connected?"CONNECTED":"DISCONNECTED",WiFi.softAPgetStationNum(),(unsigned long)joins,(unsigned long)leaves);
}
void webSocketEvent(uint8_t client, WStype_t type, uint8_t *payload, size_t length) {
  if(type==WStype_CONNECTED){
    int old=activeWsClient; activeWsClient=client;
    if(old>=0 && old!=client) controlWs.disconnect((uint8_t)old);
    resetWifiSession(); return;
  }
  if(type==WStype_DISCONNECTED){
    if(activeWsClient==client){activeWsClient=-1;resetWifiSession();}
    return;
  }
  if(type != WStype_TEXT || activeWsClient!=client) return;

  JsonDocument doc;
  if (deserializeJson(doc, payload, length)) return;
  String packetType = doc["type"] | "manual";
  if (packetType != "manual") return;
  applyManualCommand(doc);
}

void handleCruise() {
  if (pcaTestActive) return sendResult(false, "Заверши калибровку PCA");
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  const bool enabled = doc["enabled"] | false;
  if (!enabled) {
    wifiCruiseActive = false;
    wifiCruiseThrottle = 0.0f;
    sendResult(true);
    return;
  }
  if (controlSource != "wifi") return sendResult(false, "Круиз доступен только при управлении с телефона");
  if (!controlFresh()) return sendResult(false, "Нет актуальной связи с телефоном");
  const float throttle = constrain(doc["throttle"] | 0.0f, -1.0f, 1.0f);
  if (fabsf(throttle) < 0.08f) return sendResult(false, "Задай газ левым джойстиком и включи круиз, не отпуская его");
  wifiCruiseThrottle = throttle;
  wifiCruiseActive = true;
  lastWifiCommandMs = millis();
  wifiCommandSeen = true;
  sendResult(true);
}

void handleSource() {
  if (pcaTestActive) return sendResult(false, "Заверши калибровку PCA");
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  String requested = doc["source"] | "rc";
  if (requested != "rc" && requested != "wifi") return sendResult(false, "Неизвестный источник");
  if (requested != controlSource) {
    // Keep recording through source changes; the next selected source supplies the next frames.
    if (requested == "wifi") {
      wifiCruiseActive = false;
      wifiCruiseThrottle = 0.0f;
      wifiThrottle = 0.0f;
      wifiSteering = 0.0f;
      for (uint8_t i = 0; i < 6; ++i) wifiChannelPulse[i] = 1500;
      wifiCommandSeen = true;
      lastWifiCommandMs = millis();
    }
    if (playing) {
      // Playback keeps running when the operator changes between RC and Wi-Fi.
      // Start the new Wi-Fi control heartbeat in neutral; the next phone
      // joystick packet will take over steering immediately.
      wifiCruiseActive = false;
      wifiCruiseThrottle = 0.0f;
      controlSource = requested;
    } else {
      setPowerEnabled(false);
      controlSource = requested;
      setNeutralOutputs();
    }
  }
  sendResult(true);
}

void handlePower() {
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  bool enabled = doc["enabled"] | false;
  if (enabled) {
    if (pcaTestActive) return sendResult(false, "Заверши калибровку PCA");
    if (!pcaReady) return sendResult(false, "PCA9685 не обнаружен");
    // The phone power button is independent of the selected source. Validate
    // the active drive source (RC or Wi-Fi), but ignore auxiliary channels.
    if (!playing) {
      if (!controlFresh()) return sendResult(false, controlSource == "rc" ? "Нет актуального сигнала SBUS" : "Нет связи с телефоном");
      if (!driveInputsNeutral()) return sendResult(false, "Перед включением поставь левую и правую гусеницы в нейтраль");
    }
  }
  setPowerEnabled(enabled);
  sendResult(true);
}

void endPcaTest() {
  pcaTestActive = false;
  stopStep(); stepNeedsNeutral = true;
  for (uint8_t i = 0; i < PWM_OUTPUT_COUNT; ++i) { outputPulse[i] = 1500; writePwmChannel(i, 1500); }
  writePwmChannel(PWM_POWER, 0);
}

void handlePcaCalibration() {
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  if (!pcaReady || powerEnabled || recording || playing) return sendResult(false, "Отключи питание двигателей и останови запись/воспроизведение");
  if (doc["stop"] | false) { endPcaTest(); return sendResult(true); }
  int hz = doc["hz"] | (int)pcaOscHz;
  float pwmHz = doc["pwmHz"] | pcaPwmHz;
  if (!isfinite(pwmHz) || pwmHz < 40.0f || pwmHz > 100.0f) return sendResult(false, "Частота PWM должна быть 40–100 Гц");
  int ch = doc["channel"] | 0;
  int us = doc["pulse"] | 1500;
  if (hz < 20000000 || hz > 30000000 || ch < 0 || ch >= 8 || (us != 1000 && us != 1500 && us != 2000)) return sendResult(false, "Недопустимые параметры");
  pcaTestActive = true; pcaTestStarted = millis();
  wifiCruiseActive = false; wifiCruiseThrottle = 0.0f;
  stopStep(); stepNeedsNeutral = true;
  writePwmChannel(PWM_POWER, 0);
  if ((uint32_t)hz != pcaOscHz || fabsf(pwmHz - pcaPwmHz) > 0.001f) {
    pcaOscHz = hz;
    pcaPwmHz = pwmHz;
    pca.setOscillatorFrequency(pcaOscHz);
    pca.setPWMFreq(pcaPwmHz);
    pcaPrescale = pca.readPrescale();
  }
  pcaTestChannel = ch; pcaTestPulse = us;
  for (uint8_t i = 0; i < PWM_POWER; ++i) {
    const uint16_t pulse = i == ch ? us : 1500;
    if (i < PWM_OUTPUT_COUNT) outputPulse[i] = pulse;
    writePwmChannel(i, pulse);
  }
  if (doc["save"] | false) {
    if (!prefs.putUInt("pcaOsc", pcaOscHz) || !prefs.putFloat("pcaPwmHz", pcaPwmHz)) return sendResult(false, "Не удалось сохранить частоты");
  }
  sendResult(true);
}

// Explicit bench calibration only; never changes calibration automatically in motion.
void handleReferenceCalibration(){
  JsonDocument doc;
  if(!parseBody(doc)) return sendResult(false,"Некорректный JSON");
  if(powerEnabled || recording || playing || pcaTestActive || wifiCruiseActive || !pcaReady)
    return sendResult(false,"Остановите движение и физически отключите двигатели");
  if(!(doc["isolated"] | false)) return sendResult(false,"Подтвердите физическое отключение двигателей");
  String action=doc["action"] | "";
  PwmSample ref=samplePwm(refCapture), fb=samplePwm(feedbackCapture);
  if(action=="trim"){
    int l=doc["left"] | (int)pulseCenter[0], r=doc["right"] | (int)pulseCenter[1];
    int lm=doc["leftMin"] | (int)pulseMin[0], rm=doc["rightMin"] | (int)pulseMin[1];
    int lx=doc["leftMax"] | (int)pulseMax[0], rx=doc["rightMax"] | (int)pulseMax[1];
    if(l<1400||l>1600||r<1400||r>1600||lm<900||rm<900||lm>l-100||rm>r-100||lx>2100||rx>2100||lx<l+100||rx<r+100)
      return sendResult(false,"Недопустимые границы гусениц");
    pulseCenter[0]=l; pulseCenter[1]=r; pulseMin[0]=lm; pulseMin[1]=rm; pulseMax[0]=lx; pulseMax[1]=rx;
    saveSettingsFromJson(doc); setNeutralOutputs(); return sendResult(true);
  }
  if(!ref.valid || !sbusValid || sbusFrameLost || millis()-lastSbusFrameMs>SBUS_TIMEOUT_MS)
    return sendResult(false,"Нет свежего PWM CH1 или SBUS");
  if(action=="center"){
    if(ref.width<1400||ref.width>1600||sbusChannels[0]<800||sbusChannels[0]>1200||sbusChannels[1]<800||sbusChannels[1]>1200)
      return sendResult(false,"Поставьте обе ручки в нейтраль");
    sbusCenter[0]=sbusChannels[0]; sbusCenter[1]=sbusChannels[1];
    pulseCenter[0]=pulseCenter[1]=ref.width;
    prefs.putUShort("rcCenter0",sbusCenter[0]); prefs.putUShort("rcCenter1",sbusCenter[1]);
  } else if(action=="low"){
    if(ref.width>1399||sbusChannels[0]>600) return sendResult(false,"Установите CH1 в минимум");
    sbusLow=sbusChannels[0]; refLow=ref.width; pulseMin[0]=pulseMin[1]=constrain((int)refLow,900,1300);
    prefs.putUShort("rcLow",sbusLow); prefs.putUShort("refLow",refLow);
  } else if(action=="high"){
    if(ref.width<1601||sbusChannels[0]<1400) return sendResult(false,"Установите CH1 в максимум");
    sbusHigh=sbusChannels[0]; refHigh=ref.width; pulseMax[0]=pulseMax[1]=constrain((int)refHigh,1700,2100);
    prefs.putUShort("rcHigh",sbusHigh); prefs.putUShort("refHigh",refHigh);
  } else if(action=="clock"){
    if(!fb.valid) return sendResult(false,"Нет обратной связи PWM15");
    if(!driveInputsNeutral()) return sendResult(false,"Поставьте ручки в нейтраль");
    uint32_t hz=(uint32_t)lround(4096.0*(pcaPrescale+1)*1000000.0/fb.period);
    float target=1000000.0f/ref.period;
    if(hz<20000000||hz>30000000||target<40||target>100) return sendResult(false,"Измеренная частота вне диапазона");
    pcaOscHz=hz; pcaPwmHz=target;
    pca.setOscillatorFrequency(hz); pca.setPWMFreq(target); pcaPrescale=pca.readPrescale();
    prefs.putUInt("pcaOsc",hz); prefs.putFloat("pcaPwmHz",target);
    writePwmChannel(14,1500);
  } else return sendResult(false,"Неизвестная команда");
  saveSettingsFromJson(doc); setNeutralOutputs(); return sendResult(true);
}
void handleStop() {
  if (pcaTestActive) endPcaTest();
  if (recording) stopRecording();
  if (playing) stopPlayback();
  wifiCruiseActive = false;
  wifiCruiseThrottle = 0.0f;
  setPowerEnabled(false);
  sendResult(true);
}

void handleSettings() {
  if (pcaTestActive) return sendResult(false, "Заверши калибровку PCA");
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  if (powerEnabled || recording || playing) return sendResult(false, "Выключи питание перед изменением настроек");
  saveSettingsFromJson(doc);
  sendResult(true);
}

void handleRecordStart() {
  if (pcaTestActive) return sendResult(false, "Заверши калибровку PCA");
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  String title = doc["title"] | "Route";
  if (!startRecording(title)) return sendResult(false, "Для записи нужны LittleFS и актуальный сигнал выбранного источника (SBUS или телефон); PWM16 не требуется");
  sendResult(true);
}

void handleRecordStop() {
  stopRecording();
  sendResult(true);
}

void handlePlay() {
  if (pcaTestActive) return sendResult(false, "Заверши калибровку PCA");
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  String file = doc["file"] | "";
  String error;
  if (!startPlayback(file, error)) return sendResult(false, error.length() ? error : "Не удалось запустить воспроизведение");
  sendResult(true);
}

void handlePlayStop() {
  stopPlayback();
  sendResult(true);
}

void handleDelete() {
  JsonDocument doc;
  if (!parseBody(doc)) return sendResult(false, "Некорректный JSON");
  String path = cleanRouteFile(doc["file"] | "");
  if (!path.length() || !fsReady || !LittleFS.exists(path)) return sendResult(false, "Файл не найден");
  if (playing && ("/" + currentRecordName) == path) stopPlayback();
  bool ok = LittleFS.remove(path);
  sendResult(ok, ok ? "" : "Не удалось удалить файл");
}

void setupWeb() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/records", HTTP_GET, handleRecords);
  server.on("/api/manual", HTTP_POST, handleManual);
  server.on("/api/cruise", HTTP_POST, handleCruise);
  server.on("/api/source", HTTP_POST, handleSource);
  server.on("/api/power", HTTP_POST, handlePower);
  server.on("/api/stop", HTTP_POST, handleStop);
  server.on("/api/settings", HTTP_POST, handleSettings);
  server.on("/api/pca/calibration", HTTP_POST, handlePcaCalibration);
  server.on("/api/pca/reference", HTTP_POST, handleReferenceCalibration);
  server.on("/api/record/start", HTTP_POST, handleRecordStart);
  server.on("/api/record/stop", HTTP_POST, handleRecordStop);
  server.on("/api/play", HTTP_POST, handlePlay);
  server.on("/api/play/stop", HTTP_POST, handlePlayStop);
  server.on("/api/delete", HTTP_POST, handleDelete);
  server.begin();

  controlWs.begin();
  controlWs.onEvent(webSocketEvent);
  controlWs.enableHeartbeat(5000, 2000, 2);
}

void setup() {
  Serial.begin(115200);
  delay(100);
  setupStep();

  pinMode(PCA_OE_PIN, OUTPUT);
  digitalWrite(PCA_OE_PIN, LOW); // PCA9685 outputs stay enabled permanently

  pinMode(MIX_SWITCH_PIN, INPUT_PULLUP);
  pinMode(REF_PWM_PIN, INPUT_PULLDOWN); pinMode(FEEDBACK_PWM_PIN, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(REF_PWM_PIN),refEdge,CHANGE);
  attachInterrupt(digitalPinToInterrupt(FEEDBACK_PWM_PIN),feedbackEdge,CHANGE);

  loadSettings();
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 100000);
  pcaReady = pca.begin();
  if (pcaReady) {
    // PCA9685 VCC is wired to regulated 5V. Use push-pull outputs so PWM HIGH
    // is a 5V logic level for the external PWM input modules.
    pca.setOutputMode(true);
    pca.setOscillatorFrequency(pcaOscHz);
    pca.setPWMFreq(pcaPwmHz);
    pcaPrescale = pca.readPrescale();
    delay(10);

    // Power output must be LOW before initializing motion outputs.
    writePwmChannel(PWM_POWER, 0);
    for (uint8_t i = 0; i < PWM_POWER; ++i) writePwmChannel(i, PCA_SPARE_NEUTRAL_US);
  }

  fsReady = LittleFS.begin(true); // first boot formats an empty LittleFS partition if needed
  setNeutralOutputs();

  SBusSerial.begin(100000, SERIAL_8E2, SBUS_RX_PIN, -1, SBUS_INVERTED);

  WiFi.onEvent(onApEvent);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  // AP and STA share one radio. Disable implicit reconnects; reconnect STA
  // manually only when no phone is using the LittleRobot access point.
  WiFi.setAutoReconnect(false);
  IPAddress apIp(192, 168, 4, 1);
  IPAddress apGateway(192, 168, 4, 1);
  IPAddress apMask(255, 255, 255, 0);
  WiFi.softAPConfig(apIp, apGateway, apMask);
  if (!WiFi.softAP(AP_SSID, AP_PASSWORD, 6, false, 1)) {
    Serial.println("ERROR: LittleRobot access point failed to start");
  }
  setupWeb();

  lastControlTickMs = millis();
  Serial.println();
  Serial.println("LittleRobot started");
  Serial.printf("AP: %s | IP: %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  Serial.printf("PCA9685: %s (5V push-pull) | LittleFS: %s | SBUS UART hardware RX invert: %s (direct GPIO16)\n",
                pcaReady ? "OK" : "NOT FOUND",
                fsReady ? "OK" : "NOT MOUNTED",
                SBUS_INVERTED ? "yes" : "no");
  Serial.println("SBUS CH1-CH8 -> PCA PWM1-PWM8; PCA PWM16 power starts LOW.");
  Serial.println("Wi-Fi AP only: LittleRobot | http://192.168.4.1 | WebSocket port 81.");
  Serial.println("Phone control: 50 Hz commands | 10 Hz telemetry | 300 ms failsafe.");
}

void loop() {
  serviceApEvents();
  controlWs.loop(); // low-latency phone control is serviced before HTTP
  readSbus();
  server.handleClient();
  controlWs.loop();

  uint32_t now = millis();

  if (!controlFresh()) { stopStep(); stepNeedsNeutral = true; }
  if (pcaTestActive) {
    stopStep(); stepNeedsNeutral = true;
    if (now - pcaTestStarted >= 30000) endPcaTest();
  } else if (playing) {
    // On Wi-Fi loss, stop playback and neutralize drive PWM, but leave PWM16
    // enabled. On RC signal loss, retain the full power-off failsafe.
    if (!controlFresh()) {
      stopPlayback();
      wifiCruiseActive = false;
      wifiCruiseThrottle = 0.0f;
      if (controlSource == "rc") setPowerEnabled(false);
    } else {
      playbackTick();
    }
  } else {
    // PWM1-PWM8 go neutral on loss of the selected control link.
    // A Wi-Fi loss must NOT switch off PWM16: motor power remains enabled.
    // RC/SBUS loss retains the existing full power-off failsafe.
    if (!controlFresh()) {
      if (recording) stopRecording();
      wifiCruiseActive = false;
      wifiCruiseThrottle = 0.0f;
      if (controlSource == "rc" && powerEnabled) setPowerEnabled(false);
      if (now - lastControlTickMs >= CONTROL_TICK_MS) {
        lastControlTickMs = now;
        setNeutralOutputs();
      }
    } else if (now - lastControlTickMs >= CONTROL_TICK_MS) {
      lastControlTickMs = now;
      calculateManualOutputs();
      // Record all eight live PWM channels at 4 Hz, independently of PWM16.
      recordTick();
    }
  }

  if (now - lastWsStatusMs >= WS_STATUS_INTERVAL_MS) {
    lastWsStatusMs = now;
    broadcastStatus();
  }

  if (now - lastStatusLogMs >= 1000) {
    lastStatusLogMs = now;
    Serial.printf("SBUS=%d failsafe=%d lost=%d frames=%lu CH1-CH8 raw=%u,%u,%u,%u,%u,%u,%u,%u | source=%s power=%d PWM16=%u rec=%d play=%d PCA=%d | WIFI throttle=%+.2f steer=%+.2f cmd=%lu age=%lu ms | PWM1-8=%u,%u,%u,%u,%u,%u,%u,%u\n",
      sbusValid, sbusFailsafe, sbusFrameLost, (unsigned long)sbusFrameCount,
      sbusChannels[0], sbusChannels[1], sbusChannels[2], sbusChannels[3],
      sbusChannels[4], sbusChannels[5], sbusChannels[6], sbusChannels[7],
      controlSource.c_str(), powerEnabled, powerEnabled ? 2000 : 0, recording, playing, pcaReady,
      wifiThrottle, wifiSteering, (unsigned long)wifiCommandCount,
      (unsigned long)(wifiCommandSeen ? millis() - lastWifiCommandMs : 0),
      outputPulse[0], outputPulse[1], outputPulse[2], outputPulse[3],
      outputPulse[4], outputPulse[5], outputPulse[6], outputPulse[7]);
    Serial.printf("STEP=%lu Hz DIR=%d\n", (unsigned long)stepHz, stepDirection);
  }
}
