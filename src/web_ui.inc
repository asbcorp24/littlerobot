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
