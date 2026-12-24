#!/usr/bin/env python3
"""Веб-окно приборки Convers+ (Ford Mondeo IV, прошивка motral 1122 preFL): дисплей, индикаторы и стрелки рисует прошивка.

    venv/bin/python -I tools/cluster_web.py [порт] [--no-browser]

Прошивка исполняется под Unicorn в отдельном процессе (tools/scenario.py — входы, расписание шин и принятые допущения);
страница только читает её память: кадр дисплея — передний буфер контроллера 0x20200000 (тот, что показывает панель: прошивка
рисует в задний 0x20217700 и раз в кадр копирует его целиком) и залитая ею же палитра 256×RGB из ОЗУ 0x400013F4, индикаторы —
байты 0x40007AA8…AAD по таблице 0x71AB0, стрелки — значения четырёх датчиков (u16) из 0x40007940, 0x40007950, 0x4000792C,
0x40007924. Язык и вариант палитры выбираются на странице и ставятся в ОЗУ прошивки так же, как это делает её меню; язык
прошивка сама хранит в EEPROM. Сервер слушает только 127.0.0.1; остановка — Ctrl-C или SIGTERM (процесс эмуляции
завершается, EEPROM сохраняется в state/eeprom.bin).
"""
import base64
import collections
import json
import multiprocessing
import os
import queue
import signal
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scenario  # noqa: E402

STATE_DIR = scenario.STATE_DIR
LAMP_COLOURS = {0x28: "#ffb000", 0x78: "#ff3b30", 0xF8: "#ff3b30", 0xA8: "#34c759", 0x41: "#ffb000"}

# Как показывать четыре значения стрелок. points — таблица «шаги стрелки → величина» из калибровочной области ОЗУ
# прошивки (EEPROM, регион 1: 0x4000004A — скорость 0…24900 = 0…249,00 км/ч; 0x40000070 — обороты 0…8000);
# guess = true, когда привязка к шкале предположительна.
NEEDLE_META = [
    {"addr": scenario.NEEDLES[0], "label": "A", "dial": "temp", "guess": True, "colour": "#4ad0ff",
     "points": [[0, 50], [3024, 130]]},
    {"addr": scenario.NEEDLES[1], "label": "B", "dial": "fuel", "guess": True, "colour": "#ff453a",
     "points": [[0, 0], [3024, 1]]},
    {"addr": scenario.NEEDLES[2], "label": "C", "dial": "tacho", "guess": False, "colour": "#ff453a",
     "points": [[0, 0], [24, 0], [1149, 4000], [2274, 8000]],
     "note": "таблица 0x40000070: вход 0…8000 (об/мин; b6 | (b5 & 0x1F) << 8 кадра 078) → 24…2274 шагов"},
    {"addr": scenario.NEEDLES[3], "label": "D", "dial": "speedo", "guess": False, "colour": "#ff453a",
     "points": [[0, 0], [24, 0], [167, 10], [529, 40], [1229, 100], [3024, 249]],
     "note": "таблица 0x4000004A: вход 0…24900 (0,01 км/ч; b1<<8|b2 кадра 084) → 24…3024 шагов"},
]
LAMP_NAMES = {}                                            # номер лампы → имя (заполняется по мере расшифровки)
# Что стоит на странице при запуске: язык — русский, палитра — дневная яркая (каким сигналом прошивка выбирает вариант
# палитры на машине, не расшифровано — на странице его можно поменять и сравнить с настоящей приборкой).
DEFAULT_SETTINGS = {"language": scenario.LANGUAGES.index("Русский"), "palette": [0, 1]}

PAGE = r"""<!doctype html>
<html lang="ru"><head><meta charset="utf-8"><title>Convers+ — эмулятор приборки Ford Mondeo IV</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
:root{--bg:#0b0e12;--panel:#12171d;--line:#2a3139;--ink:#e9eef3;--dim:#8b98a5;--amber:#ffb000;--red:#ff3b30;--green:#34c759}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:14px/1.45 -apple-system,"Segoe UI",Roboto,Helvetica,Arial,sans-serif}
header{display:flex;align-items:center;gap:16px;flex-wrap:wrap;padding:12px 18px;border-bottom:1px solid var(--line)}
header h1{font-size:18px;margin:0;font-weight:600}
header .sub{color:var(--dim);font-size:12px}
.chips{display:flex;gap:8px;flex-wrap:wrap;margin-left:auto}
.chip{background:var(--panel);border:1px solid var(--line);border-radius:999px;padding:4px 10px;font-size:12px;color:var(--dim)}
.chip b{color:var(--ink);font-weight:600}
.chip.err{border-color:var(--red);color:var(--red)}
.btns{display:flex;gap:8px;align-items:center;padding:10px 18px;border-bottom:1px solid var(--line);flex-wrap:wrap}
button,.seg label,select{background:#1c2229;color:var(--ink);border:1px solid var(--line);border-radius:8px;padding:6px 12px;font-size:13px;cursor:pointer}
button:hover,.seg label:hover,select:hover{border-color:#4a5561}
button:disabled{opacity:.45;cursor:default}
.seg{display:inline-flex}
.seg label{border-radius:0;margin-left:-1px}
.seg label:first-child{border-radius:8px 0 0 8px;margin-left:0}
.seg label:last-child{border-radius:0 8px 8px 0}
.seg input{display:none}
.btns label{display:flex;align-items:center;gap:8px;color:var(--dim);font-size:13px}
.btns input[type=range]{width:200px;accent-color:var(--amber)}
.btns label b{color:var(--ink);min-width:44px;text-align:right;font-variant-numeric:tabular-nums}
.sep{width:1px;height:26px;background:var(--line);margin:0 6px}
.seg input:checked+span{color:var(--amber)}
main{display:grid;grid-template-columns:minmax(0,1fr) 380px;gap:16px;padding:16px 18px}
canvas#cluster{width:100%;max-width:1400px;height:auto;display:block;background:var(--bg);border:1px solid var(--line);border-radius:10px}
aside{display:flex;flex-direction:column;gap:12px;min-width:0}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:10px 12px}
.panel h2{margin:0 0 6px;font-size:13px;color:var(--dim);font-weight:600;text-transform:uppercase;letter-spacing:.04em}
#log{font:11.5px/1.4 ui-monospace,Menlo,monospace;white-space:pre-wrap;word-break:break-word;max-height:300px;overflow:auto;color:#b9c4cf}
#vals{font:12.5px/1.6 ui-monospace,Menlo,monospace;color:#b9c4cf}
#vals .on{color:var(--amber)}
#vals .guess{color:var(--dim)}
footer{color:var(--dim);font-size:12px;padding:0 18px 18px}
@media (max-width:1100px){main{grid-template-columns:1fr}}
</style></head>
<body>
<header>
  <h1>Convers+ — эмулятор приборки Ford Mondeo IV</h1>
  <span class="sub">прошивка motral 1122 preFL под Unicorn · дисплей, индикаторы и стрелки считает настоящая прошивка</span>
  <div class="chips">
    <span class="chip">t <b id="c-t">—</b></span>
    <span class="chip">скорость эмуляции <b id="c-rate">—</b></span>
    <span class="chip">состояние <b id="c-state">—</b></span>
    <span class="chip">дисплей <b id="c-disp">—</b></span>
    <span class="chip" id="c-err"><b>ошибок нет</b></span>
  </div>
</header>
<div class="btns">
  <label>Обороты <input type="range" id="s-rpm" min="0" max="8000" step="10" value="850"> <b id="v-rpm">850</b></label>
  <label>Скорость <input type="range" id="s-speed" min="0" max="249" step="1" value="0"> <b id="v-speed">0</b> км/ч</label>
  <span class="sep"></span>
  <label>Язык <select id="s-lang" title="Языки, которые есть в прошивке приборки"></select></label>
  <label>Палитра <select id="s-pal" title="Вариант палитры дисплея из прошивки">
    <option value="0,1">день · яркая</option>
    <option value="1,1">ночь · яркая</option>
    <option value="0,0">день · тусклая</option>
    <option value="1,0">ночь · тусклая</option>
    <option value="2,1">серая шкала</option>
  </select></label>
  <span class="sep"></span>
  <button id="b-pause">Пауза</button>
  <button id="b-restart">Перезапуск прошивки</button>
  <span class="seg" id="seg-rate">
    <label><input type="radio" name="rate" value="0.5"><span>×0,5</span></label>
    <label><input type="radio" name="rate" value="1" checked><span>×1</span></label>
    <label><input type="radio" name="rate" value="2"><span>×2</span></label>
    <label><input type="radio" name="rate" value="0"><span>макс</span></label>
  </span>
</div>
<main>
  <canvas id="cluster" width="1400" height="800"></canvas>
  <aside>
    <div class="panel"><h2>Стрелки и индикаторы (значения прошивки)</h2><div id="vals">ожидание снимка…</div></div>
    <div class="panel"><h2>Журнал</h2><div id="log"></div></div>
  </aside>
</main>
<footer>Дисплей — кадр 400×240 (8 бит на пиксель, цвет — индекс в палитре из 256 записей) из переднего буфера контроллера
0x20200000, отзеркален по обеим осям, как его пишет прошивка (FUN_0003cc5c: x = 399 − x, y = 239 − y); палитру и кадр рисует
сама прошивка. Индикаторы — байты 0x40007AA8…AAD по таблице 0x71AB0. Стрелки — значения четырёх датчиков из ОЗУ прошивки,
переведённые в единицы по таблицам характеристик из её калибровочной области.</footer>
<script>
const W = 1400, H = 800;
const cvs = document.getElementById('cluster'), ctx = cvs.getContext('2d');
const INK = '#e9eef3', DIM = '#5b6570', FACE = '#12171d', LINE = '#2a3139';
const LCD_W = 400, LCD_H = 240, LCD_X = 300, LCD_Y = 16, LCD_Z = 2;
const DIALS = {
  tacho:  {name: 'Тахометр',   cx: 165,  cy: 262, r: 148, lo: 0, hi: 8,   step: 1,  minor: 0.5, fmt: v => v.toFixed(0), unit: 'об/мин ×1000'},
  speedo: {name: 'Спидометр',  cx: 1235, cy: 262, r: 148, lo: 0, hi: 260, step: 20, minor: 10,  fmt: v => v.toFixed(0), unit: 'км/ч'},
  fuel:   {name: 'Топливо',    cx: 490,  cy: 662, r: 104, lo: 0, hi: 1,   step: 1,  minor: 0.25, fmt: v => v < 0.2 ? 'E' : v > 0.8 ? 'F' : '', unit: ''},
  temp:   {name: 'Температура', cx: 910, cy: 662, r: 104, lo: 50, hi: 130, step: 40, minor: 10, fmt: v => v === 50 ? 'C' : v === 130 ? 'H' : '', unit: '°C'},
};
let META = null, STATE = null, needMeta = true;
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
function interp(points, x) {                       // кусочно-линейная таблица «шаги стрелки → величина»
  if (x <= points[0][0]) return points[0][1];
  for (let i = 1; i < points.length; i++) if (x <= points[i][0]) {
    const [x0, y0] = points[i - 1], [x1, y1] = points[i];
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
  }
  return points[points.length - 1][1];
}
function dialBase(d) {
  const {cx, cy, r, lo, hi} = d;
  ctx.beginPath(); ctx.arc(cx, cy, r, 0, Math.PI * 2); ctx.fillStyle = FACE; ctx.fill(); ctx.lineWidth = 3; ctx.strokeStyle = LINE; ctx.stroke();
  ctx.beginPath(); ctx.arc(cx, cy, r - 20, 0, Math.PI * 2); ctx.strokeStyle = '#3a434d'; ctx.lineWidth = 2; ctx.stroke();
  const a0 = 225, a1 = -45, n = Math.round((hi - lo) / d.minor);
  for (let i = 0; i <= n; i++) {
    const frac = i / n, ang = (a0 + (a1 - a0) * frac) * Math.PI / 180;
    const major = Math.abs((lo + i * d.minor) / d.step - Math.round((lo + i * d.minor) / d.step)) < 1e-9;
    const r0 = r - 22, r1 = r - (major ? 40 : 32);
    ctx.beginPath(); ctx.moveTo(cx + r0 * Math.cos(ang), cy - r0 * Math.sin(ang)); ctx.lineTo(cx + r1 * Math.cos(ang), cy - r1 * Math.sin(ang));
    ctx.strokeStyle = major ? INK : DIM; ctx.lineWidth = major ? 3 : 1; ctx.stroke();
    if (major) {
      const rt = r - (r > 120 ? 58 : 46), val = lo + i * d.minor;
      ctx.fillStyle = INK; ctx.font = (r > 120 ? 17 : 13) + 'px Helvetica'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
      ctx.fillText(d.fmt(val), cx + rt * Math.cos(ang), cy - rt * Math.sin(ang));
    }
  }
  ctx.fillStyle = DIM; ctx.textAlign = 'center'; ctx.textBaseline = 'alphabetic';
  ctx.font = (r > 120 ? 14 : 12) + 'px Helvetica'; ctx.fillText(d.name, cx, cy - (r > 120 ? 62 : 50));
  if (r > 120) { ctx.font = '11px Helvetica'; ctx.fillText(d.unit, cx, cy - 44); }
}
function needle(d, frac, colour) {
  const ang = (225 - 270 * clamp(frac, 0, 1)) * Math.PI / 180, L = d.r - 36;
  ctx.beginPath(); ctx.moveTo(d.cx, d.cy); ctx.lineTo(d.cx + L * Math.cos(ang), d.cy - L * Math.sin(ang));
  ctx.strokeStyle = colour || '#ff453a'; ctx.lineWidth = d.r > 120 ? 6 : 4; ctx.lineCap = 'round'; ctx.stroke();
  ctx.beginPath(); ctx.arc(d.cx, d.cy, d.r > 120 ? 14 : 9, 0, Math.PI * 2); ctx.fillStyle = '#1c2229'; ctx.strokeStyle = LINE; ctx.lineWidth = 2; ctx.stroke(); ctx.fill();
}
const off = document.createElement('canvas'); off.width = LCD_W; off.height = LCD_H;
const octx = off.getContext('2d'), img = octx.createImageData(LCD_W, LCD_H);
const grey = new Uint8ClampedArray(768), palRGB = new Uint8ClampedArray(768);
for (let i = 0; i < 256; i++) { const v = Math.round(255 * Math.pow(i / 255, 0.45)); grey[3 * i] = v; grey[3 * i + 1] = v; grey[3 * i + 2] = v * 0.94; }
let pal = grey, lastFB = '', lastPal = '';                // палитра придёт от прошивки; до неё — оттенки серого
function setPal(b64) { const bin = atob(b64); for (let i = 0; i < 768; i++) palRGB[i] = bin.charCodeAt(i); pal = palRGB; lastFB = ''; }
function drawFB(b64) {
  if (b64 !== lastFB) {                                 // декодируем только изменившийся кадр — картинка не дёргается
    lastFB = b64;
    const bin = atob(b64), px = img.data, n = LCD_W * LCD_H;
    for (let i = 0; i < n; i++) {                       // память зеркальна по обеим осям; пиксель — индекс в палитре
      const s = 3 * bin.charCodeAt(n - 1 - i), k = i * 4;
      px[k] = pal[s]; px[k + 1] = pal[s + 1]; px[k + 2] = pal[s + 2]; px[k + 3] = 255;
    }
    octx.putImageData(img, 0, 0);
  }
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(off, LCD_X, LCD_Y, LCD_W * LCD_Z, LCD_H * LCD_Z);
}
function render() {
  ctx.fillStyle = '#0b0e12'; ctx.fillRect(0, 0, W, H);
  if (!META || !STATE) { ctx.fillStyle = DIM; ctx.font = '16px Helvetica'; ctx.textAlign = 'center'; ctx.fillText('запуск прошивки…', W / 2, H / 2); return; }
  ctx.fillStyle = '#04060a'; ctx.fillRect(LCD_X - 10, LCD_Y - 8, LCD_W * LCD_Z + 20, LCD_H * LCD_Z + 16);
  ctx.strokeStyle = LINE; ctx.lineWidth = 2; ctx.strokeRect(LCD_X - 10, LCD_Y - 8, LCD_W * LCD_Z + 20, LCD_H * LCD_Z + 16);
  drawFB(STATE.fb);
  ctx.fillStyle = DIM; ctx.font = '11px Helvetica'; ctx.textAlign = 'left'; ctx.fillText('дисплей приборки · 400×240', LCD_X - 10, LCD_Y + LCD_H * LCD_Z + 28);
  const n = META.lamps.length, step = 1320 / n, y = 770;
  META.lamps.forEach((lamp, i) => {
    const x = 40 + step * (i + 0.5), on = STATE.lamps[i];
    if (on) { ctx.beginPath(); ctx.arc(x, y, 20, 0, Math.PI * 2); ctx.strokeStyle = lamp.colour; ctx.globalAlpha = 0.35; ctx.lineWidth = 3; ctx.stroke(); ctx.globalAlpha = 1; }
    ctx.beginPath(); ctx.arc(x, y, 13, 0, Math.PI * 2); ctx.fillStyle = on ? lamp.colour : '#151a20'; ctx.strokeStyle = on ? lamp.colour : LINE; ctx.lineWidth = 2; ctx.stroke(); ctx.fill();
    ctx.fillStyle = on ? INK : DIM; ctx.font = '9px Helvetica'; ctx.textAlign = 'center'; ctx.textBaseline = 'top'; ctx.fillText(lamp.name, x, y + 23);
  });
  ctx.textBaseline = 'alphabetic';
  const done = {};
  META.needles.forEach((nd, i) => {
    if (!nd.dial || !DIALS[nd.dial]) return;
    const d = DIALS[nd.dial], v = STATE.needles[i], val = interp(nd.points, v), frac = (val - d.lo) / (d.hi - d.lo);
    if (!done[nd.dial]) { dialBase(d); done[nd.dial] = true; }
    needle(d, frac, nd.colour);
    ctx.fillStyle = INK; ctx.font = (d.r > 120 ? 26 : 15) + 'px Helvetica'; ctx.textAlign = 'center';
    ctx.fillText(nd.dial === 'fuel' ? Math.round(val * 100) + '%' : nd.dial === 'tacho' ? Math.round(val / 100) * 100 + '' : Math.round(val) + (nd.dial === 'temp' ? '°' : ''), d.cx, d.cy + (d.r > 120 ? 66 : 60));
    ctx.fillStyle = nd.guess ? '#c98a1a' : DIM; ctx.font = '10.5px Helvetica';
    ctx.fillText((nd.guess ? 'предположительно · ' : '') + nd.label + ' = ' + v, d.cx, d.cy + (d.r > 120 ? 88 : 80));
  });
  ['tacho', 'speedo', 'fuel', 'temp'].forEach(k => { if (!done[k]) { const d = DIALS[k]; dialBase(d); ctx.fillStyle = DIM; ctx.font = '12px Helvetica'; ctx.textAlign = 'center'; ctx.fillText('привязка не найдена', d.cx, d.cy + 60); } });
}
async function cmd(body) { await fetch('/api/cmd', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)}); }
document.getElementById('b-pause').onclick = () => cmd({pause: 'toggle'});
document.getElementById('b-restart').onclick = () => cmd({restart: true});
document.getElementById('seg-rate').addEventListener('change', e => cmd({rate: parseFloat(e.target.value)}));
let vehicle = {rpm: 850, speed: 0}, vehicleTimer = null;
document.getElementById('s-lang').addEventListener('change', e => cmd({language: +e.target.value}));
document.getElementById('s-pal').addEventListener('change', e => cmd({palette: e.target.value.split(',').map(Number)}));
function vehicleChanged() {
  document.getElementById('v-rpm').textContent = vehicle.rpm;
  document.getElementById('v-speed').textContent = vehicle.speed;
  clearTimeout(vehicleTimer);
  vehicleTimer = setTimeout(() => cmd({vehicle}), 150);
}
document.getElementById('s-rpm').addEventListener('input', e => { vehicle.rpm = +e.target.value; vehicleChanged(); });
document.getElementById('s-speed').addEventListener('input', e => { vehicle.speed = +e.target.value; vehicleChanged(); });
let logSeen = 0, logText = [];
async function pollLog() {
  try {
    const j = await (await fetch('/api/log?since=' + logSeen)).json();
    if (j.reset) { logText = []; logSeen = 0; }
    for (const l of j.lines) logText.push(l);
    logSeen += j.lines.length;
    logText = logText.slice(-120);
    const el = document.getElementById('log'); el.textContent = logText.join('\n'); el.scrollTop = el.scrollHeight;
  } catch (e) {}
}
async function poll() {
  try {
    if (needMeta) { META = await (await fetch('/api/meta')).json(); needMeta = false;
      document.getElementById('s-lang').innerHTML = META.languages.map((name, i) => '<option value="' + i + '">' + name + '</option>').join('');
    }
    STATE = await (await fetch('/api/state')).json();
    if (!STATE.ready) { STATE = null; render(); return; }            // процесс эмуляции ещё стартует
    document.getElementById('c-t').textContent = (STATE.t / 1000).toFixed(1) + ' с';
    document.getElementById('c-rate').textContent = STATE.emu_speed ? '×' + STATE.emu_speed.toFixed(2) : '—';
    document.getElementById('c-state').textContent = STATE.state.toString(16).padStart(2, '0').toUpperCase();
    document.getElementById('c-disp').textContent = STATE.display.toString(16).padStart(2, '0').toUpperCase() + (STATE.display === 6 ? ' (готов)' : '');
    const err = document.getElementById('c-err');
    err.className = STATE.error ? 'chip err' : 'chip'; err.innerHTML = STATE.error ? ('<b>' + STATE.error + '</b>') : '<b>ошибок нет</b>';
    document.getElementById('b-pause').textContent = STATE.paused ? 'Продолжить' : 'Пауза';
    if (STATE.pal && STATE.pal !== lastPal) { lastPal = STATE.pal; setPal(STATE.pal); }
    if (STATE.vehicle && (STATE.vehicle.rpm !== vehicle.rpm || STATE.vehicle.speed !== vehicle.speed)) {
      vehicle = STATE.vehicle;
      document.getElementById('s-rpm').value = vehicle.rpm; document.getElementById('s-speed').value = vehicle.speed; vehicleChanged();
    }
    const lang = document.getElementById('s-lang');
    if (STATE.language !== undefined && lang.value !== String(STATE.language)) lang.value = String(STATE.language);
    const sel = document.getElementById('s-pal');
    if (STATE.palette && sel.value !== STATE.palette.join(',')) sel.value = STATE.palette.join(',');
    if (META) {
      const vals = [];
      META.needles.forEach((nd, i) => vals.push(nd.dial ? (DIALS[nd.dial].name + (nd.guess ? ' <span class="guess">(предп.)</span>' : '') + ': <b>' + STATE.needles[i] + '</b> шагов') : ('стрелка ' + nd.label + ': <b>' + STATE.needles[i] + '</b>')));
      const lit = STATE.lamps.map((v, i) => v ? i : -1).filter(i => i >= 0);
      vals.push('горят: ' + (lit.length ? lit.map(i => '<span class="on">' + META.lamps[i].name + '</span>').join(', ') : '—'));
      document.getElementById('vals').innerHTML = vals.join('<br>');
    }
    render();
  } catch (e) {}
}
render(); setInterval(poll, 90); setInterval(pollLog, 700);
</script>
</body></html>
"""


class Shared:
    def __init__(self):
        self.lock = threading.Lock()
        self.latest = None
        self.log = collections.deque(maxlen=400)
        self.rate = 1.0
        self.paused = False
        self.proc = None
        self.commands = self.snaps = self.logq = None
        self.error = None
        self.vehicle = {"rpm": 850, "speed": 0}
        self.settings = dict(DEFAULT_SETTINGS)               # язык и палитра: переживают перезапуск процесса эмуляции
        self.restart_lock = threading.Lock()                # «Перезапуск» из двух вкладок одновременно не должен мешать сам себе

    def start(self):
        self.commands = multiprocessing.Queue()
        self.snaps = multiprocessing.Queue()
        self.logq = multiprocessing.Queue()
        settings = dict(self.settings)
        self.proc = multiprocessing.get_context("spawn").Process(
            target=worker_entry, args=(STATE_DIR, self.commands, self.snaps, self.logq, settings), daemon=True)
        self.proc.start()
        self.error = None
        self.vehicle = {"rpm": 850, "speed": 0}
        with self.lock:
            self.log.clear()
            self.latest = None

    def stop(self):
        if self.proc and self.proc.is_alive():
            self.commands.put(("quit",))
            self.proc.join(timeout=5)
            if self.proc.is_alive():
                self.proc.terminate()
                self.proc.join(timeout=3)

    def restart(self):
        with self.restart_lock:
            self.stop()
            with self.lock:
                self.paused = False
            self.start()
            self.commands.put(("rate", self.rate))

    def drain(self):
        while True:
            try:
                text = self.logq.get(timeout=0.2)           # с таймаутом: после перезапуска self.logq — другая очередь
            except queue.Empty:
                text = None
            if text is None:
                time.sleep(0.05)
                continue
            with self.lock:
                self.log.append(text)
            if text.startswith("!!"):
                self.error = text.splitlines()[0][:300]

    def snap_thread(self):
        while True:
            try:
                s = self.snaps.get(timeout=0.5)             # тоже с таймаутом: иначе поток навсегда остаётся на старой очереди
            except queue.Empty:
                continue
            with self.lock:
                self.latest = s


def worker_entry(state_dir, commands, snaps, logq, settings):
    import importlib
    import emu_worker
    importlib.reload(emu_worker)
    emu_worker.worker(state_dir, commands, snaps, logq, settings)


def meta():
    lamps = []
    for n, (fn, reg, bit) in enumerate(scenario.TELLTALES):
        param = scenario.TELLTALE_PARAM[n]
        lamps.append({
            "name": LAMP_NAMES.get(n, "Инд. %d" % n),
            "colour": LAMP_COLOURS.get(param, "#ffb000"),
            "fn": "%06x" % fn,
            "reg": "%08X" % reg, "bit": bit, "param": param,
            "tip": ("прямой выход 0xFC0E8174" if reg == scenario.LAMP_PIN else "бит %d байта %08X" % (bit, reg)) + ", обработчик FUN_%06x" % fn,
        })
    return {"needles": NEEDLE_META, "lamps": lamps, "display": {"w": scenario.FB_WIDTH, "h": scenario.FB_HEIGHT},
            "languages": scenario.LANGUAGES}


def make_handler(shared):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _send(self, body, ctype, status=200):
            data = body if isinstance(body, bytes) else body.encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _json(self, obj, status=200):
            self._send(json.dumps(obj, ensure_ascii=False), "application/json; charset=utf-8", status)

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                self._send(PAGE, "text/html; charset=utf-8")
            elif path == "/api/meta":
                self._json(meta())
            elif path == "/api/state":
                with shared.lock:
                    s = shared.latest
                    rate, paused, error = shared.rate, shared.paused, shared.error
                if s is None:
                    self._json({"ready": False, "rate": rate, "paused": paused, "error": error})
                    return
                self._json({
                    "ready": True, "t": s["time"], "rate": rate, "paused": paused, "error": error, "emu_speed": s.get("emu_speed"),
                    "fb": base64.b64encode(s["fb"]).decode("ascii"),
                    "pal": base64.b64encode(s["pal"]).decode("ascii"),     # килобайт: страница всегда с актуальной палитрой
                    "lamps": [n in set(scenario.lamps_on(s)) for n in range(len(scenario.TELLTALES))],
                    "needles": s["needles"], "state": s["state"], "display": s["display"], "vehicle": shared.vehicle,
                    "language": s.get("language"), "palette": s.get("palette"),
                })
            elif path == "/api/log":
                since = 0
                if "?" in self.path:
                    try:
                        since = int(self.path.split("since=", 1)[1].split("&", 1)[0])
                    except (ValueError, IndexError):
                        since = 0
                with shared.lock:
                    lines = list(shared.log)
                if since > len(lines):
                    self._json({"reset": True, "lines": lines[-40:]})
                else:
                    self._json({"lines": lines[since:][-60:]})
            else:
                self._send("not found", "text/plain", 404)

        def do_POST(self):
            if self.path.split("?", 1)[0] != "/api/cmd":
                self._send("not found", "text/plain", 404)
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                body = json.loads(self.rfile.read(length) or b"{}")
            except ValueError:
                self._send("bad json", "text/plain", 400)
                return
            if body.get("restart"):
                shared.restart()
            elif "rate" in body:
                rate = float(body["rate"])
                shared.rate = rate
                shared.commands.put(("rate", rate))
            elif body.get("pause") == "toggle":
                shared.paused = not shared.paused
                shared.commands.put(("pause", shared.paused))
            elif body.get("pause") is not None:
                shared.paused = bool(body["pause"])
                shared.commands.put(("pause", shared.paused))
            elif body.get("vehicle") is not None:             # обороты/скорость: кадры 078 и 084 с нужными полями
                for ident, data in scenario.engine_frames(body["vehicle"].get("rpm", 850), body["vehicle"].get("speed", 0)).items():
                    shared.commands.put(("frame", 1, ident, data, 100))
                shared.vehicle = dict(body["vehicle"])
            elif body.get("frame"):
                bus, ident, data = body["frame"]["bus"], int(body["frame"]["id"], 16), body["frame"]["data"]
                shared.commands.put(("frame", bus, ident, data, float(body["frame"].get("period", 100))))
            elif body.get("adc") is not None:
                shared.commands.put(("adc", int(body["adc"][0]), int(body["adc"][1])))
            elif body.get("language") is not None:              # язык приборки: код 0…10 по таблице имён прошивки
                language = int(body["language"])
                if not 0 <= language < len(scenario.LANGUAGES):
                    self._send("unknown language", "text/plain", 400)
                    return
                shared.settings["language"] = language
                shared.commands.put(("language", language))
            elif body.get("palette") is not None:               # [режим 0…2, яркость 0/1]
                mode, bright = int(body["palette"][0]), 1 if int(body["palette"][1]) else 0
                if not 0 <= mode <= 2:
                    self._send("unknown palette mode", "text/plain", 400)
                    return
                shared.settings["palette"] = [mode, bright]
                shared.commands.put(("palette", mode, bright))
            self._json({"ok": True})

    return Handler


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    port = int(args[0]) if args else 8765
    shared = Shared()
    shared.start()
    threading.Thread(target=shared.drain, daemon=True).start()
    threading.Thread(target=shared.snap_thread, daemon=True).start()
    server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(shared))
    url = "http://127.0.0.1:%d/" % port

    def bye(*_):
        shared.stop()
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, bye)
    signal.signal(signal.SIGINT, bye)
    print("Convers+ emulator: " + url, flush=True)
    if "--no-browser" not in sys.argv:
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    finally:
        shared.stop()


if __name__ == "__main__":
    main()
