#!/usr/bin/env python3
"""Веб-окно приборки Convers+ (Ford Mondeo IV, прошивка motral 1122 preFL): прибор как на фото, дисплей и значения считает прошивка.

    venv/bin/python -I tools/cluster_web.py [порт] [--no-browser]

Прошивка исполняется под Unicorn в отдельном процессе (tools/scenario.py — входы, расписание шин и принятые допущения);
страница только читает её память: кадр дисплея — передний буфер контроллера 0x20200000 (тот, что показывает панель: прошивка
рисует в задний 0x20217700 и раз в кадр копирует его целиком) и залитая ею же палитра 256×RGB из ОЗУ 0x400013F4, индикаторы —
байты 0x40007AA8…AAD по таблице 0x71AB0, стрелки — значения четырёх датчиков (u16) из 0x4000792C, 0x40007924, 0x40007950,
0x4000793E. Вид прибора — шаблон web/cluster-template.png с фотографией приборки без стрелок и огней (tools/make_template.py);
страница рисует на нём кадр прошивки в окне дисплея, свои стрелки (геометрия — web/layout.json) и значки индикаторов
(web/icons.png — спрайты с той же фотографии) там, где им гореть на настоящей приборке. Ползунки оборотов, скорости,
температуры и топлива задают кадры 078, 084, 260 и 08B; крестовина нажимает кнопки приборки (четыре направления — делитель
на АЦП, OK — бит порта). Язык и вариант палитры выбираются на странице и ставятся в ОЗУ прошивки так же, как это делает её
меню; язык прошивка сама хранит в EEPROM. Эмуляция идёт в реальном времени и занимает целое ядро процессора, поэтому
она стоит на паузе, пока страницу не опрашивают (вкладка свёрнута или закрыта — страница не опрашивает скрытой), и
продолжается с первого опроса. Сервер слушает только 127.0.0.1; остановка — Ctrl-C или SIGTERM (процесс эмуляции
завершается, EEPROM сохраняется в state/eeprom.bin).
"""
import base64
import collections
import hashlib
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
WEB = os.path.join(os.path.dirname(HERE), "web")

# Как показывать значения стрелок. points — таблица «шаги стрелки → величина»: для тахометра и спидометра — из калибровочной
# области ОЗУ прошивки (EEPROM), для топлива и температуры — по характеристикам её таблиц ROM/NVM (docs/cluster-fw/18);
# points — только для подписи, угол мини-шкал (топливо, температура) считается прямо в шагах — так размечена шкала.
NEEDLE_META = {
    "tacho": {"label": "Тахометр", "unit": "об/мин", "points": [[0, 0], [24, 0], [1149, 4000], [2274, 8000]],
              "note": "таблица 0x40000070: вход 0…8000 об/мин (b6 | (b5 & 0x1F) << 8 кадра 078) → 24…2274 шагов"},
    "speedo": {"label": "Спидометр", "unit": "км/ч", "points": [[0, 0], [24, 0], [167, 10], [529, 40], [1229, 100], [3024, 249]],
               "note": "таблица 0x4000004A: вход 0…24900 (0,01 км/ч; b1<<8|b2 кадра 084) → 24…3024 шагов"},
    "fuel": {"label": "Топливо", "unit": "% бака", "points": [[0, 0], [940, 100]],
             "note": "940 шагов — полный бак, 0 — пустой (таблица 0x400000BC)"},
    "temp": {"label": "Температура ОЖ", "unit": "°C", "points": [[0, 40], [36, 44], [432, 48], [480, 114], [804, 116], [924, 125]],
             "note": "таблицы 0x71258 и 0x40000096: 44…114 °C → 432…480 шагов (стрелка в середине), 116 °C → 804, 125 °C → 924"},
}
# Лампы прошивки по таблице 0x71AB0: номер → (имя, чем управляется) (docs/cluster-fw/18). Какая из ламп 0/1 — дальний свет,
# какая ближний: по логике прошивки (лампа 1 от 050 b7.7 приглушает дисплей), на стенде не проверено. Поворотники — лампы 12 и 13
# (BCM шлёт их биты в кадре 06B уже в такте мигания); лампы 10 и 11 — пара с собственным генератором мигания от кадра 048
# (видимо, круиз: работают только при заведённом двигателе, лампа 10 отключена заводской конфигурацией) — куда они приходят
# на приборке, не установлено, поэтому никуда не рисуются.
LAMP_INFO = [
    ("Дальний свет", "06B b5.2"), ("Ближний свет", "050 b7.7"), ("Передние ПТФ", "06B b6.7"),
    ("Задний ПТФ", "06B b2.6"), ("Тормоз «(!)»", "06B b5.4, 048 b0.3"), ("Двигатель (MIL)", "220 b0[2..5], режим 048 b4"),
    ("Заряд / масло (ключ-он)", "08B b5.7"), ("ESP", "220 b4[2..3]"), ("Подушка", "120 b3[2..3]"),
    ("Инд. 9 (откл. конфигурацией)", "—"), ("Инд. 10 (откл. конфигурацией)", "048 b1[0..1]: 0 горит, 1 мигает часто, 2 мигает, 3 выключен"),
    ("Инд. 11", "048 b0[1..2]: 0 горит, 1 мигает, 2 мигает часто, 3 выключен"),
    ("Поворот влево", "06B b7.0"), ("Поворот вправо", "06B b7.1"), ("Инд. 14 (вывод порта)", "0xFC0E8174"),
    ("Инд. 15 (откл. конфигурацией)", "—"), ("Инд. 16", "флаг 0x40007AA0"), ("Инд. 17 (откл. конфигурацией)", "078"),
    ("Свечи / сажевый фильтр (дизель)", "08B b5.6"), ("Мало топлива", "количество ≤ 40 (08B), 11 с"),
    ("Инд. 20", "0x400078F4 ≤ 0x200, статус 0x40007602"), ("Инд. 21", "0x400078F4 ≤ 0x210, статус 0x40007602"),
    ("Красное общее предупреждение", "сообщения табл. 0x72D8C"), ("Янтарное общее предупреждение", "сообщения табл. 0x72D8C"),
    ("Инд. 24", "050 b7[0..1]"), ("Инд. 25", "050 b7[0..1]"),
]
# Места индикаторов на настоящей приборке (по фото «LED test»): (группа и ключ в layout.slots, подпись, цвет, спрайт из
# icons.png или имя рисуемого значка, лампы прошивки, которые здесь горят). Смысл части ламп ещё уточняется — списки ламп
# неполные.
SLOTS = [
    ("strip", 0, "ABS", "#ffc21a", None, []),
    ("strip", 1, "ESP", "#ffc21a", "esp", [7]),
    ("strip", 2, "Тормоза", "#ffc21a", "brake", []),
    ("strip", 3, "Красная лампа", "#ff3b30", "dot", []),
    ("strip", 4, "Подушка", "#ffc21a", "airbag", [8]),
    ("strip", 5, "Двигатель", "#ffc21a", "mil", [5]),
    ("strip", 6, "Давление масла", "#ff5a1f", "oil", []),
    ("tach", "highBeam", "Дальний свет", "#3fb8ff", "beamHigh", [0]),
    ("tach", "lowBeam", "Ближний свет", "#3ddc5a", "beamLow", [1]),
    ("tach", "frontFog", "Передние ПТФ", "#3ddc5a", "frontFog", [2]),
    ("tach", "rearFog", "Задний ПТФ", "#ffc21a", "beamRear", [3]),
    ("tach", "parkingBrake", "Стояночный тормоз", "#ff4b2a", "parkingBrake", [4]),
    ("tach", "battery", "Аккумулятор", "#ff5a1f", "battery", [6]),
    ("speedo", "indicatorLeft", "Поворотник левый", "#3ddc5a", "arrowLeft", [12]),
    ("speedo", "indicatorRight", "Поворотник правый", "#3ddc5a", "arrowRight", [13]),
    ("speedo", "lowFuel", "Мало топлива", "#ffc21a", "lowFuel", [19]),
]
# Что стоит на странице при запуске: двигатель заведён и прогрет (850 об/мин, 96 °C), бак полный; язык — русский, палитра —
# дневная яркая (вариант — день/ночь/серо — на странице; яркую или тусклую таблицу прошивка выбирает сама: тусклая — когда
# включён свет, кадры 040 и 050).
# язык здесь — только для первого запуска (заводская EEPROM); дальше его задаёт меню самой приборки и хранит в EEPROM
DEFAULT_SETTINGS = {"language": scenario.LANGUAGES.index("Русский"), "palette": [0, 1],
                    "vehicle": {"rpm": 850, "speed": 0, "temp": 96, "fuel": 100}, "signals": {}}
IDLE_AFTER = 4.0                                               # секунд без опроса страницы → процесс эмуляции на паузе (см. Shared.watch)
STUCK_AFTER = 20.0                                             # секунд без снимка от работающего (не на паузе) процесса эмуляции → он завис: перезапуск
# Кнопки мультимедиа левой спицы руля. Прошивка приборки читает только одну крестовину (канал 7 АЦП + бит 8 порта) и не передаёт
# нажатия в шину: в машине эта крестовина подключена прямо к магнитоле. События копятся на сервере (/api/media) для будущего адаптера.
MEDIA = {"VOL_UP": "громкость +", "VOL_DOWN": "громкость −", "TRACK_PREV": "предыдущий трек", "TRACK_NEXT": "следующий трек", "MODE": "M"}

PAGE = r"""<!doctype html>
<html lang="ru"><head><meta charset="utf-8"><title>Convers+ — эмулятор приборки Ford Mondeo IV</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="build" content="__BUILD__">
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
.btns{display:flex;gap:10px 18px;align-items:center;padding:8px 18px;border-bottom:1px solid var(--line);flex-wrap:wrap}
button,select{background:#1c2229;color:var(--ink);border:1px solid var(--line);border-radius:8px;padding:6px 12px;font-size:13px;cursor:pointer}
button:hover,select:hover{border-color:#4a5561}
button:disabled{opacity:.45;cursor:default}
.btns label{display:flex;align-items:center;gap:8px;color:var(--dim);font-size:13px}
.btns input[type=range]{width:132px;accent-color:var(--amber)}
.btns label b{color:var(--ink);min-width:58px;text-align:right;font-variant-numeric:tabular-nums}
.sep{width:1px;height:26px;background:var(--line)}
.seg{display:inline-flex}
.seg label{border-radius:0;margin-left:-1px;padding:6px 10px}
.seg label:first-child{border-radius:8px 0 0 8px;margin-left:0}
.seg label:last-child{border-radius:0 8px 8px 0}
.seg input{display:none}
.seg input:checked+span{color:var(--amber)}
main{display:grid;grid-template-columns:minmax(0,1fr) 380px;gap:16px;padding:16px 18px;align-items:start}
canvas#cluster{width:100%;max-width:1400px;height:auto;display:block}
aside{display:flex;flex-direction:column;gap:12px;min-width:0}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:10px 12px}
.panel h2{margin:0 0 6px;font-size:13px;color:var(--dim);font-weight:600;text-transform:uppercase;letter-spacing:.04em}
#vals{font:12.5px/1.6 ui-monospace,Menlo,monospace;color:#b9c4cf}
#vals .on{color:var(--amber)}
.lamps{display:flex;flex-wrap:wrap;gap:4px;margin-top:6px}
.lamps span{font:11px/1.3 ui-monospace,Menlo,monospace;border:1px solid var(--line);border-radius:5px;padding:1px 5px;color:#6d7883}
.lamps span.on{border-color:var(--amber);color:var(--amber);background:rgba(255,176,0,.08)}
.pads{display:flex;gap:14px;justify-content:center;align-items:flex-start}
.padtitle{text-align:center;font-size:11px;color:var(--dim);margin-bottom:2px}
.pad{display:grid;grid-template-columns:repeat(3,46px);grid-template-rows:repeat(3,46px);gap:5px;justify-content:center;margin:4px 0 2px;touch-action:none;user-select:none}
.pad button{display:flex;align-items:center;justify-content:center;font-size:11px;border-radius:12px;background:#1c2229;touch-action:none}
.pad button.held{background:#3a2a08;border-color:var(--amber);color:var(--amber)}
.pad button svg{width:22px;height:22px;fill:none;stroke:currentColor;stroke-width:2.2;stroke-linecap:round;stroke-linejoin:round}
.pad .blank{visibility:hidden}
.sw h3{margin:8px 0 4px;font-size:12px;color:var(--ink);font-weight:600}
.sw h3:first-child{margin-top:2px}
.tabs{display:flex;flex-wrap:wrap;gap:4px;margin-bottom:8px}
.tabs button{padding:4px 10px;font-size:12px;border-radius:999px;color:var(--dim)}
.tabs button.on{border-color:var(--amber);color:var(--amber);background:rgba(255,176,0,.10)}
.sw .pane[hidden]{display:none}
.sw .row{display:flex;flex-wrap:wrap;gap:6px}
.sw button{padding:6px 8px;font-size:12.5px;white-space:nowrap}
.sw button.on{border-color:var(--amber);color:var(--amber);background:rgba(255,176,0,.10)}
.sw button.green.on{border-color:var(--green);color:var(--green);background:rgba(52,199,89,.12);animation:blink 1s steps(1) infinite}
.sw button.red.on{border-color:var(--red);color:var(--red);background:rgba(255,59,48,.12)}
.sw label{display:flex;align-items:center;gap:8px;color:var(--dim);font-size:13px;margin-top:6px}
.sw input[type=range]{width:130px;accent-color:var(--amber)}
.sw label b{color:var(--ink);min-width:52px;text-align:right;font-variant-numeric:tabular-nums}
@keyframes blink{50%{opacity:.5}}
.hint{color:var(--dim);font-size:12px;margin-top:6px}
#log{font:11.5px/1.4 ui-monospace,Menlo,monospace;white-space:pre-wrap;word-break:break-word;max-height:260px;overflow:auto;color:#b9c4cf}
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
  <label>Скорость <input type="range" id="s-speed" min="0" max="249" step="1" value="0"> <b id="v-speed">0</b></label>
  <label title="По характеристике прошивки от 44 до 114 °C стрелка стоит на 90 °C: ниже — падает к началу шкалы, выше 114 °C — уходит в красную зону">ОЖ <input type="range" id="s-temp" min="-20" max="130" step="1" value="96"> <b id="v-temp">96</b></label>
  <label>Топливо <input type="range" id="s-fuel" min="0" max="100" step="1" value="100"> <b id="v-fuel">100</b></label>
</div>
<div class="btns">
  <label>Палитра <select id="s-pal" title="Вариант палитры дисплея из прошивки. Яркую или тусклую таблицу прошивка выбирает сама: тусклая — при включённом ближнем свете">
    <option value="0,1">день</option>
    <option value="1,1">ночь</option>
    <option value="2,1">серая шкала</option>
  </select></label>
  <span class="sep"></span>
  <button id="b-pause">Пауза</button>
  <button id="b-restart">Перезапуск прошивки</button>
  <span class="seg" id="seg-rate" title="Скорость эмуляции">
    <label><input type="radio" name="rate" value="0.5"><span>×0,5</span></label>
    <label><input type="radio" name="rate" value="1" checked><span>×1</span></label>
    <label><input type="radio" name="rate" value="2"><span>×2</span></label>
    <label><input type="radio" name="rate" value="0"><span>макс</span></label>
  </span>
</div>
<main>
  <canvas id="cluster" width="1415" height="592"></canvas>
  <aside>
    <div class="panel"><h2>Кнопки приборки</h2>
      <div class="pads">
        <div><div class="padtitle">Мультимедиа</div>
          <div class="pad" id="mpad">
            <span class="blank"></span>
            <button data-media="VOL_UP" title="Громкость +"><svg viewBox="0 0 24 24"><path d="M6 14l6-6 6 6"/></svg></button>
            <span class="blank"></span>
            <button data-media="TRACK_PREV" title="Предыдущий трек"><svg viewBox="0 0 24 24"><path d="M17 6l-6 6 6 6"/><path d="M8 6v12"/></svg></button>
            <button data-media="MODE" title="M: назначение уточняется — предположительно смена источника или пауза">M</button>
            <button data-media="TRACK_NEXT" title="Следующий трек"><svg viewBox="0 0 24 24"><path d="M7 6l6 6-6 6"/><path d="M16 6v12"/></svg></button>
            <span class="blank"></span>
            <button data-media="VOL_DOWN" title="Громкость −"><svg viewBox="0 0 24 24"><path d="M6 10l6 6 6-6"/></svg></button>
            <span class="blank"></span>
          </div>
        </div>
        <div><div class="padtitle">Компьютер</div>
          <div class="pad" id="pad">
        <span class="blank"></span>
        <button data-key="UP" title="Вверх"><svg viewBox="0 0 24 24"><path d="M6 14l6-6 6 6"/></svg></button>
        <span class="blank"></span>
        <button data-key="LEFT" title="Назад"><svg viewBox="0 0 24 24"><path d="M14 6l-6 6 6 6"/></svg></button>
        <button data-key="OK" title="OK (SET/RESET)">OK</button>
        <button data-key="RIGHT" title="Открыть"><svg viewBox="0 0 24 24"><path d="M10 6l6 6-6 6"/></svg></button>
        <span class="blank"></span>
            <button data-key="DOWN" title="Вниз"><svg viewBox="0 0 24 24"><path d="M6 10l6 6 6-6"/></svg></button>
            <span class="blank"></span>
          </div>
        </div>
      </div>
      <div class="hint">Меню реагирует примерно с 6-й секунды после включения. Удерживайте — повторы и длинное нажатие считает прошивка. С клавиатуры: стрелки и Enter.
        <div style="margin:8px 0"><button id="b-test" title="Прошивка входит в инженерный режим, если удерживать OK при включении зажигания: стрелки делают прогон, LED-тест зажигает все индикаторы (в том числе отключённые конфигурацией), есть экраны одометра, топлива, температуры и напряжения">Тестовый режим</button></div>
        Внутри: ↓ и ↑ листают тесты, длинное OK — выход.<br>
        «Мультимедиа» — кнопки левой спицы руля (▲▼ громкость, |◁ ▷| треки, M). Приборка их не читает и на шину ничего не передаёт:
        в машине эта крестовина идёт прямо на магнитолу. Здесь нажатие попадает в журнал как событие для магнитолы — его будет
        обрабатывать адаптер.</div>
    </div>
    <div class="panel"><h2>Сигналы автомобиля</h2><div id="sigtabs" class="tabs"></div><div id="signals" class="sw"></div>
      <div class="hint">Переключатели меняют поля кадров MS-CAN, с которыми блоки машины сообщают приборке о поворотниках, свете
      и неисправностях; что показать — решает прошивка. Аварийка мигает обоими поворотниками и блокирует их кнопки. Дальний свет
      включается только вместе с ближним — как в машине.</div>
    </div>
    <div class="panel"><h2>Стрелки и индикаторы (значения прошивки)</h2><div id="vals">ожидание снимка…</div></div>
    <div class="panel"><h2>Журнал</h2><div id="log"></div></div>
  </aside>
</main>
<footer>Дисплей — кадр 400×240 (8 бит на пиксель, цвет — индекс в палитре из 256 записей) из переднего буфера контроллера
0x20200000, отзеркален по обеим осям, как его пишет прошивка (FUN_0003cc5c: x = 399 − x, y = 239 − y); палитру и кадр рисует
сама прошивка. Индикаторы — байты 0x40007AA8…AAD по таблице 0x71AB0. Стрелки — значения четырёх датчиков из ОЗУ прошивки,
переведённые в единицы по таблицам характеристик из её калибровочной области. Вид прибора — шаблон с фотографии;
значки — спрайты с той же фотографии, недостающие нарисованы.</footer>
<script>
const cvs = document.getElementById('cluster'), ctx = cvs.getContext('2d');
const dpr = Math.min(2, window.devicePixelRatio || 1);
let META = null, STATE = null, LAYOUT = null, TEMPLATE = new Image(), SHEET = new Image(), loaded = {t: false, s: false};
const BUILD = document.querySelector('meta[name=build]').content;     // сборка страницы: сервер перезапустили с другой — перезагрузиться
let wasReady = false, resend = true;          // свежая страница — источник состояния: пошлёт свои ползунки и выключатели первой
TEMPLATE.onload = () => { loaded.t = true; render(); };
SHEET.onload = () => { loaded.s = true; render(); };
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
function interp(points, x) {
  if (x <= points[0][0]) return points[0][1];
  for (let i = 1; i < points.length; i++) if (x <= points[i][0]) {
    const [x0, y0] = points[i - 1], [x1, y1] = points[i];
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
  }
  return points[points.length - 1][1];
}
function fit() {
  cvs.width = Math.round(LAYOUT.width * dpr); cvs.height = Math.round(LAYOUT.height * dpr);
  cvs.style.aspectRatio = LAYOUT.width + ' / ' + LAYOUT.height;
}
function capPath(c0, c1, w) {                                   // шапка стрелки: полукруг сзади, прямые бока, спереди скруглены
  const r = w / 2, k = Math.min(3, r / 3);
  ctx.beginPath();
  ctx.moveTo(c1 - k, -r);
  ctx.lineTo(c0 + r, -r);
  ctx.arc(c0 + r, 0, r, -Math.PI / 2, -Math.PI * 1.5, true);     // против часовой: через заднюю точку
  ctx.lineTo(c1 - k, r);
  ctx.quadraticCurveTo(c1, r, c1, r - k);
  ctx.lineTo(c1, -r + k);
  ctx.quadraticCurveTo(c1, -r, c1 - k, -r);
  ctx.closePath();
}
function drawNeedle(nd, steps, spec) {
  const value = interp(nd.points, steps);                   // величина — только для подписи
  const angle = interp(spec.dial.table, spec.dial.unit === 'steps' ? steps : value) * Math.PI / 180;   // мини-шкалы размечены в шагах двигателя
  const [cx, cy] = spec.hub, L = spec.length, w = spec.capWidth, [c0, c1] = spec.cap, [w0, w1] = spec.shaft, r = spec.hubRadius;
  ctx.save(); ctx.translate(cx, cy); ctx.rotate(-angle);
  // ось: тёмный диск с лёгким бликом (как на фото)
  const g = ctx.createRadialGradient(-r * .35, -r * .35, r * .1, 0, 0, r);
  g.addColorStop(0, '#3c3c3c'); g.addColorStop(.7, '#232323'); g.addColorStop(1, '#131313');
  ctx.beginPath(); ctx.arc(0, 0, r, 0, Math.PI * 2); ctx.fillStyle = g; ctx.fill();
  ctx.beginPath(); ctx.arc(0, 0, r * .9, 0, Math.PI * 2); ctx.strokeStyle = 'rgba(255,255,255,.08)'; ctx.lineWidth = 1; ctx.stroke();
  // перо: красное, сужается к кончику
  ctx.shadowColor = 'rgba(0,0,0,.65)'; ctx.shadowBlur = 6; ctx.shadowOffsetY = 2;
  ctx.beginPath();
  ctx.moveTo(0, -w0 / 2); ctx.lineTo(L - 7, -w1 / 2); ctx.lineTo(L, 0); ctx.lineTo(L - 7, w1 / 2); ctx.lineTo(0, w0 / 2); ctx.closePath();
  const sg = ctx.createLinearGradient(0, -w0 / 2, 0, w0 / 2);
  sg.addColorStop(0, '#ff6a5a'); sg.addColorStop(.45, '#e5231f'); sg.addColorStop(1, '#9c1010');
  ctx.fillStyle = sg; ctx.fill();
  ctx.shadowColor = 'transparent';
  // шапка: светло-серая, с тёмной окантовкой
  capPath(c0, c1, w);
  const cg = ctx.createLinearGradient(c0, 0, c1, 0);
  cg.addColorStop(0, '#8f9498'); cg.addColorStop(.5, '#d9dcdf'); cg.addColorStop(1, '#c3c7cb');
  ctx.fillStyle = cg; ctx.fill();
  ctx.strokeStyle = '#1d1f22'; ctx.lineWidth = Math.max(1, w * .06); ctx.stroke();
  ctx.restore();
}
const off = document.createElement('canvas'); off.width = 400; off.height = 240;
const octx = off.getContext('2d'), fbImage = octx.createImageData(400, 240);
const palRGB = new Uint8ClampedArray(768); let lastFB = '', lastPal = '';
function drawFB(b64, pal64) {
  if (b64 !== lastFB || pal64 !== lastPal) {
    lastFB = b64; lastPal = pal64; const bin = atob(b64), pb = atob(pal64), px = fbImage.data, n = 400 * 240;
    for (let i = 0; i < 768; i++) palRGB[i] = pb.charCodeAt(i);
    for (let i = 0; i < n; i++) { const s = 3 * bin.charCodeAt(n - 1 - i), k = i * 4; px[k] = palRGB[s]; px[k + 1] = palRGB[s + 1]; px[k + 2] = palRGB[s + 2]; px[k + 3] = 255; }
    octx.putImageData(fbImage, 0, 0);
  }
  const [x, y, w, h] = LAYOUT.fb;
  ctx.imageSmoothingEnabled = true; ctx.imageSmoothingQuality = 'high';
  ctx.drawImage(off, x, y, w, h);
}
function glyph(kind, x, y, colour) {                            // значки, которых нет на фото-шаблоне
  ctx.save(); ctx.translate(x, y);
  ctx.shadowColor = colour; ctx.shadowBlur = 10;
  ctx.fillStyle = colour; ctx.strokeStyle = colour; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
  const beam = (dir, slant, wave) => {                           // фара: «D» и три линии; dir = 1 — линии слева
    ctx.save(); ctx.scale(dir, 1);
    ctx.beginPath(); ctx.moveTo(4, -9); ctx.arc(4, 0, 9, -Math.PI / 2, Math.PI / 2); ctx.closePath(); ctx.fill();
    ctx.lineWidth = 2.4;
    for (const yy of [-6, 0, 6]) { ctx.beginPath(); ctx.moveTo(-2, yy); ctx.lineTo(-15, yy + slant); ctx.stroke(); }
    if (wave) { ctx.beginPath(); ctx.moveTo(-8.5, -10); ctx.quadraticCurveTo(-5.5, -5, -8.5, 0); ctx.quadraticCurveTo(-11.5, 5, -8.5, 10); ctx.stroke(); }
    ctx.restore();
  };
  if (kind === 'beamHigh') beam(1, 0, false);
  else if (kind === 'beamLow') beam(1, 5, false);
  else if (kind === 'beamRear') beam(-1, 0, true);
  else if (kind === 'dot') { ctx.beginPath(); ctx.arc(0, 0, 7, 0, Math.PI * 2); ctx.fill(); }
  else if (kind === 'arrowLeft' || kind === 'arrowRight') {
    ctx.scale(kind === 'arrowLeft' ? -1 : 1, 1);
    ctx.beginPath(); ctx.moveTo(11, 0); ctx.lineTo(0, -9); ctx.lineTo(0, -4.5); ctx.lineTo(-11, -4.5); ctx.lineTo(-11, 4.5); ctx.lineTo(0, 4.5); ctx.lineTo(0, 9); ctx.closePath(); ctx.fill();
  } else if (kind === 'battery') {
    ctx.lineWidth = 2.2; ctx.strokeRect(-11, -6, 22, 13);
    ctx.fillRect(-7, -9, 5, 3); ctx.fillRect(3, -9, 5, 3);
    ctx.fillRect(-8, -1, 6, 2); ctx.fillRect(4, -3.5, 2, 7); ctx.fillRect(1.5, -1, 7, 2);
  } else if (kind === 'brake') {
    ctx.lineWidth = 2.4; ctx.beginPath(); ctx.arc(0, 0, 8, 0, Math.PI * 2); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(-12, -9); ctx.quadraticCurveTo(-16, 0, -12, 9); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(12, -9); ctx.quadraticCurveTo(16, 0, 12, 9); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(2, -6); ctx.lineTo(-3, 1); ctx.lineTo(1, 1); ctx.lineTo(-2, 6); ctx.lineTo(4, -1); ctx.lineTo(0, -1); ctx.closePath(); ctx.fill();
  }
  ctx.restore();
}
function render() {
  if (!LAYOUT) return;
  if (cvs.width !== Math.round(LAYOUT.width * dpr)) fit();
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, LAYOUT.width, LAYOUT.height);
  if (loaded.t) ctx.drawImage(TEMPLATE, 0, 0, LAYOUT.width, LAYOUT.height);
  if (!STATE || !META) return;
  drawFB(STATE.fb, STATE.pal);
  const sprites = LAYOUT.sprites;
  for (const slot of META.slots) {
    if (!slot.lamps.some(n => STATE.lamps[n])) continue;
    const [x, y] = slot.at;
    if (loaded.s && sprites[slot.sprite]) {
      const [sx, sy, w, h, cx, cy] = sprites[slot.sprite];
      ctx.drawImage(SHEET, sx, sy, w, h, x - cx, y - cy, w, h);
    } else if (slot.sprite && slot.sprite !== 'none') glyph(slot.sprite, x, y, slot.colour);
  }
  for (const name of ["fuel", "temp", "speedo", "tacho"]) {       // стрелки поверх осей и значков
    const spec = LAYOUT.needles[name];
    if (spec && META.needles[name]) drawNeedle(META.needles[name], STATE.needles[name], spec);
  }
}
async function cmd(body) { await fetch('/api/cmd', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)}); }
document.getElementById('b-pause').onclick = () => cmd({pause: 'toggle'});
document.getElementById('b-restart').onclick = () => cmd({restart: true});
document.getElementById('b-test').onclick = () => cmd({testmode: true});
document.getElementById('seg-rate').addEventListener('change', e => cmd({rate: parseFloat(e.target.value)}));
// языка на панели нет: его меняют кнопками в меню самой приборки («Настройки → Язык»), прошивка хранит выбор в EEPROM
document.getElementById('s-pal').addEventListener('change', e => cmd({palette: e.target.value.split(',').map(Number)}));
// Значения ползунков страница не берёт обратно с сервера: пока команда доедет, опрос вернул бы старое значение и
// вернул бы ползунок на место. Единственное исключение — перезапуск процесса эмуляции: тогда значения шлются заново.
const vehicle = {rpm: 850, speed: 0, temp: 96, fuel: 100};
const SLIDERS = [['rpm', 'v-rpm'], ['speed', 'v-speed'], ['temp', 'v-temp'], ['fuel', 'v-fuel']];
function vehicleChanged() {
  for (const [k, id] of SLIDERS) document.getElementById(id).textContent = vehicle[k];
  saveState();
  cmd({vehicle});
}
for (const [k] of SLIDERS) document.getElementById('s-' + k).addEventListener('input', e => { vehicle[k] = +e.target.value; vehicleChanged(); });
// Сигналы автомобиля: страница — источник состояния (как и у ползунков), сервер накладывает поля поверх базовых кадров
const signals = {};
// Состояние страницы хранится в браузере и переживает перезагрузку — в том числе автоматическую, когда сервер перезапускают
// с другой сборкой: иначе после каждого обновления приборка возвращалась бы к оборотам и выключателям по умолчанию.
const SAVED = 'convers-plus';
function saveState() { try { localStorage.setItem(SAVED, JSON.stringify({vehicle, signals})); } catch (e) {} }
function sendSignals(names) { saveState(); cmd({signals: Object.fromEntries(names.map(n => [n, signals[n]]))}); }
function restoreState() {                      // после buildSignals(): ползунки и выключатели — какими их оставили
  let s;
  try { s = JSON.parse(localStorage.getItem(SAVED) || 'null'); } catch (e) {}
  if (!s) return;
  for (const [k, id] of SLIDERS) {
    const el = document.getElementById('s-' + k);
    if (el && s.vehicle && k in s.vehicle) { vehicle[k] = clamp(+s.vehicle[k], +el.min, +el.max); el.value = vehicle[k]; document.getElementById(id).textContent = vehicle[k]; }
  }
  for (const n in signals) if (s.signals && n in s.signals) signals[n] = SIGNAL_SPECS[n].kind === 'toggle' ? !!s.signals[n] : +s.signals[n];
  paintSignals();
}
function paintSignals() {
  for (const b of document.querySelectorAll('#signals [data-sig]')) {
    const n = b.dataset.sig, turn = n === 'turnLeft' || n === 'turnRight';
    const on = n === 'hazard' ? !!signals.hazard : (turn && signals.hazard) || !!signals[n];
    b.classList.toggle('on', on);
    if (turn) b.disabled = !!signals.hazard;                  // при аварийке кнопки поворотников не реагируют
    else if (SIGNAL_SPECS[n] && SIGNAL_SPECS[n].wip) b.disabled = true;
  }
  for (const out of document.querySelectorAll('#signals [data-out]')) {
    const n = out.dataset.out, spec = SIGNAL_SPECS[n];
    out.textContent = signals[n] + (spec.unit ? ' ' + spec.unit : '');
  }
}
const SIGNAL_SPECS = {};
function setSignal(name, state) {
  if (name === 'hazard') {
    signals.hazard = state; signals.turnLeft = signals.turnRight = state; sendSignals(['turnLeft', 'turnRight']);   // слева направо: влево · аварийка · вправо
  } else if (name === 'lowBeam' && !state && signals.highBeam) {        // в машине дальний горит только вместе с ближним:
    setSignal('highBeam', false);                                      // свет выключили — погасли оба
    signals.lowBeam = false; sendSignals(['lowBeam']);
  } else if (name === 'highBeam' && state && !signals.lowBeam) {
    setSignal('lowBeam', true);                                        // дальний включается вместе с ближним
    signals.highBeam = true; sendSignals(['highBeam']);
  } else if (name in signals) {
    signals[name] = state; sendSignals([name]);
  }
  paintSignals();
}
const SAVED_TAB = 'convers-plus-tab';
function showTab(i) {                                                  // вкладка панели «Сигналы автомобиля»
  try { localStorage.setItem(SAVED_TAB, String(i)); } catch (e) {}
  for (const b of document.querySelectorAll('#sigtabs button')) b.classList.toggle('on', +b.dataset.tab === i);
  for (const p of document.querySelectorAll('#signals .pane')) p.hidden = +p.dataset.pane !== i;
}
function buildSignals() {                                              // группы сигналов — вкладками: панель не растягивается вниз
  const root = document.getElementById('signals'), tabs = document.getElementById('sigtabs');
  const button = (sig, cls) => {
    const b = document.createElement('button');
    b.textContent = sig.label; b.title = sig.tip || ''; b.dataset.sig = sig.name; if (cls) b.className = cls;
    b.disabled = !!sig.wip;                                   // поле ещё расшифровывается — показываем, но не даём нажать
    b.onclick = () => setSignal(sig.name, !signals[sig.name]);
    return b;
  };
  META.signals.forEach((g, gi) => {
    const t = document.createElement('button'); t.textContent = g.name; t.dataset.tab = gi; t.onclick = () => showTab(gi); tabs.appendChild(t);
    const pane = document.createElement('div'); pane.className = 'pane'; pane.dataset.pane = gi; root.appendChild(pane);
    const row = document.createElement('div'); row.className = 'row'; pane.appendChild(row);
    for (const sig of g.signals) {
      SIGNAL_SPECS[sig.name] = sig; signals[sig.name] = sig.default;
      if (sig.kind === 'toggle') {
        row.appendChild(button(sig, sig.group === 'Поворотники' ? 'green' : ''));
        if (sig.name === 'turnLeft') row.appendChild(button({name: 'hazard', label: 'Аварийка', tip: 'Оба поворотника мигают; кнопки поворотников заблокированы'}, 'red'));
      } else {
        const l = document.createElement('label'); l.title = sig.tip || '';
        l.innerHTML = sig.label + ' <input type="range" min="' + sig.min + '" max="' + sig.max + '" step="' + (sig.step || 1) + '">';
        const out = document.createElement('b'); out.dataset.out = sig.name; l.appendChild(out); pane.appendChild(l);
        l.querySelector('input').addEventListener('input', e => setSignal(sig.name, +e.target.value));
        if (sig.default !== undefined) l.querySelector('input').value = sig.default;
      }
    }
    if (g.note) { const p = document.createElement('div'); p.className = 'hint'; p.style.marginTop = '4px'; p.textContent = g.note; pane.appendChild(p); }
  });
  signals.hazard = false;
  let saved = 0; try { saved = +localStorage.getItem(SAVED_TAB) || 0; } catch (e) {}
  showTab(Math.min(saved, META.signals.length - 1));
  paintSignals();
}
// Кнопки: нажатие держится, пока держится указатель или клавиша; прошивка сама считает повторы и длинные нажатия
const KEYS = ['UP', 'DOWN', 'LEFT', 'RIGHT', 'OK'], KEYCODES = {ArrowUp: 'UP', ArrowDown: 'DOWN', ArrowLeft: 'LEFT', ArrowRight: 'RIGHT', Enter: 'OK'};
const held = new Set();
function key(name, down) {
  if (down === held.has(name)) return;
  if (down) held.add(name); else held.delete(name);
  cmd({key: name, down});
  for (const b of document.querySelectorAll('#pad button')) b.classList.toggle('held', held.has(b.dataset.key));
}
for (const b of document.querySelectorAll('#pad button')) {
  const name = b.dataset.key;
  b.addEventListener('pointerdown', e => { e.preventDefault(); try { b.setPointerCapture(e.pointerId); } catch (err) {} key(name, true); });
  b.addEventListener('pointerup', () => key(name, false));
  b.addEventListener('pointercancel', () => key(name, false));
  b.addEventListener('lostpointercapture', () => key(name, false));
  b.addEventListener('contextmenu', e => e.preventDefault());
}
window.addEventListener('keydown', e => {
  const t = e.target.tagName;
  if (t === 'INPUT' || t === 'SELECT' || t === 'TEXTAREA' || !KEYCODES[e.code]) return;
  e.preventDefault();
  if (!e.repeat) key(KEYCODES[e.code], true);
});
window.addEventListener('keyup', e => { if (KEYCODES[e.code]) { e.preventDefault(); key(KEYCODES[e.code], false); } });
window.addEventListener('blur', () => { for (const k of [...held]) key(k, false); for (const k of [...mheld]) media(k, false); });
// Кнопки мультимедиа (левая спица руля): у прошивки приборки для них нет ни входа, ни кадров в шину — в машине эта крестовина
// идёт прямо на магнитолу. Нажатие уходит на сервер событием «для магнитолы» (журнал, /api/media): его будет брать адаптер.
const mheld = new Set();
function media(name, down) {
  if (down === mheld.has(name)) return;
  if (down) mheld.add(name); else mheld.delete(name);
  if (down) cmd({media: name});
  for (const b of document.querySelectorAll('#mpad button')) b.classList.toggle('held', mheld.has(b.dataset.media));
}
for (const b of document.querySelectorAll('#mpad button')) {
  const name = b.dataset.media;
  b.addEventListener('pointerdown', e => { e.preventDefault(); try { b.setPointerCapture(e.pointerId); } catch (err) {} media(name, true); });
  b.addEventListener('pointerup', () => media(name, false));
  b.addEventListener('pointercancel', () => media(name, false));
  b.addEventListener('lostpointercapture', () => media(name, false));
  b.addEventListener('contextmenu', e => e.preventDefault());
}
let logSeen = 0, logText = [];
async function pollLog() {
  if (document.hidden) return;            // свёрнутая вкладка не опрашивает сервер — он приостановит эмуляцию и освободит процессор
  try {
    const j = await (await fetch('/api/log?since=' + logSeen)).json();
    if (j.reset) { logText = []; logSeen = 0; }
    for (const l of j.lines) logText.push(l);
    logSeen += j.lines.length;
    logText = logText.slice(-120);
    const el = document.getElementById('log'); el.textContent = logText.join('\n'); el.scrollTop = el.scrollHeight;
  } catch (e) {}
}
function fmtNeedle(name) {
  const nd = META.needles[name], steps = STATE.needles[name];
  if (name === 'temp') {                                        // характеристика прошивки: от 44 до 114 °C стрелка в середине шкалы
    const zone = steps < 132 ? 'холодный (< 44 °C)' : steps < 432 ? 'прогрев (→ 44 °C)' : steps <= 480 ? 'норма (44…114 °C)'
      : steps < 804 ? 'выше 114 °C' : 'перегрев (≥ 116 °C)';
    return nd.label + ': <b>' + steps + '</b> шагов — ' + zone;
  }
  const v = interp(nd.points, steps);
  const shown = name === 'speedo' ? v.toFixed(1) : Math.round(v);
  return nd.label + ': <b>' + steps + '</b> шагов ≈ <b>' + shown + '</b> ' + nd.unit;
}
async function poll() {
  if (document.hidden) return;            // то же: скрытую вкладку никто не смотрит, эмулятор может постоять
  try {
    if (!META) {
      META = await (await fetch('/api/meta')).json(); LAYOUT = META.layout;
      TEMPLATE.src = '/' + LAYOUT.image; SHEET.src = '/' + LAYOUT.icons;
      buildSignals();
      restoreState();
    }
    STATE = await (await fetch('/api/state')).json();
    if (STATE.build && STATE.build !== BUILD) { location.reload(); return; }   // у сервера уже другая страница — взять её
    if (!STATE.ready) {                                                 // процесс эмуляции ещё стартует
      STATE = null;
      if (wasReady) { wasReady = false; resend = true; }                // его перезапустили — значения ползунков надо послать заново
      render(); return;
    }
    if (resend) { resend = false; vehicleChanged(); sendSignals(Object.keys(signals)); }
    wasReady = true;
    document.getElementById('c-t').textContent = (STATE.t / 1000).toFixed(1) + ' с';
    document.getElementById('c-rate').textContent = STATE.emu_speed ? '×' + STATE.emu_speed.toFixed(2) : '—';
    document.getElementById('c-state').textContent = STATE.state.toString(16).padStart(2, '0').toUpperCase();
    document.getElementById('c-disp').textContent = STATE.display.toString(16).padStart(2, '0').toUpperCase() + (STATE.display === 6 ? ' (готов)' : '');
    const err = document.getElementById('c-err');
    err.className = STATE.error ? 'chip err' : 'chip'; err.innerHTML = STATE.error ? ('<b>' + STATE.error + '</b>') : '<b>ошибок нет</b>';
    document.getElementById('b-pause').textContent = STATE.paused ? 'Продолжить' : 'Пауза';
    const sel = document.getElementById('s-pal');
    if (STATE.palette && sel.value !== STATE.palette[0] + ',1') sel.value = STATE.palette[0] + ',1';   // тусклая/яркая — за прошивкой
    const vals = ['tacho', 'speedo', 'fuel', 'temp'].map(fmtNeedle);
    if (STATE.odo !== undefined) vals.push('одометр: <b>' + (STATE.odo / 100).toFixed(2) + '</b> км — счётчик импульсов пути кадра 040, идёт со скоростью машины');
    const lit = STATE.lamps.map((v, i) => v ? i : -1).filter(i => i >= 0);
    vals.push('горят: ' + (lit.length ? lit.map(i => '<span class="on">' + META.lamps[i].name + '</span>').join(', ') : '—'));
    vals.push('нажато: ' + (STATE.keys.length ? STATE.keys.join(', ') : '—'));
    if (STATE.language !== undefined) vals.push('язык: <b>' + STATE.language + (META.languages[STATE.language] ? ' (' + META.languages[STATE.language] + ')' : '') + '</b> — меняется в меню приборки');
    if (STATE.palette) vals.push('палитра: ' + ['день', 'ночь', 'серая шкала'][STATE.palette[0]] + ' · ' +
      (STATE.palette[1] ? 'яркая' : 'тусклая — по кадрам 040/050 включён ближний свет'));
    if (STATE.clock !== undefined) {                          // часы прошивки: YY MO DD HH MM SS из кадра 080 (время хоста)
      const h = STATE.clock;
      vals.push('часы: ' + (STATE.clock_state === 0xFE || STATE.clock_state === 0xFF ? '--:-- (кадр 080 не принят)' :
        [h.slice(6, 8), h.slice(8, 10), h.slice(10, 12)].map(x => String(parseInt(x, 16)).padStart(2, '0')).join(':') + ' ' +
        parseInt(h.slice(4, 6), 16) + '.' + parseInt(h.slice(2, 4), 16) + '.20' + parseInt(h.slice(0, 2), 16)));
    }
    document.getElementById('vals').innerHTML = vals.join('<br>') +
      '<div class="lamps">' + META.lamps.map((l, i) => '<span class="' + (STATE.lamps[i] ? 'on' : '') + '" title="' + l.tip + '">' + i + ' ' + l.name + '</span>').join('') + '</div>';
    render();
  } catch (e) {}
}
render(); setInterval(poll, 90); setInterval(pollLog, 700);
document.addEventListener('visibilitychange', () => { if (!document.hidden) poll(); });   // вернулись — сразу продолжить
</script>
</body></html>
"""


BUILD = hashlib.md5(PAGE.encode("utf-8")).hexdigest()[:10]     # отпечаток страницы: /api/state отдаёт его, и вкладка со старой страницей перезагружается


class Shared:
    def __init__(self):
        self.lock = threading.Lock()
        self.latest = None
        self.log = collections.deque(maxlen=400)
        self.media = collections.deque(maxlen=200)       # [(время, имя)] — события кнопок мультимедиа «для магнитолы» (см. MEDIA)
        self.rate = 1.0
        self.paused = False
        self.proc = None
        self.commands = self.snaps = self.logq = None
        self.error = None
        self.settings = json.loads(json.dumps(DEFAULT_SETTINGS))   # язык, палитра и значения ползунков: переживают перезапуск процесса эмуляции
        self.restart_lock = threading.Lock()                # «Перезапуск» из двух вкладок одновременно не должен мешать сам себе
        self.seen, self.idle = time.time(), False            # когда страница последний раз спрашивала состояние; эмулятор стоит, пока её нет
        self.polls, self.viewers = 0, 0.0                    # опросов состояния за полсекунды и в секунду: сколько вкладок смотрит (≈11 на вкладку)
        self.beat = time.time()                             # последний снимок процесса эмуляции: без снимков STUCK_AFTER секунд он считается зависшим

    def watch(self):
        """Эмуляция в реальном времени занимает целое ядро — держать её имеет смысл, только пока страницу кто-то смотрит:
        IDLE_AFTER секунд без опроса состояния процесс эмуляции ставится на паузу и почти не ест процессор; первый же опрос
        (или команда) продолжает его. Пауза кнопкой («Пауза») — отдельная и не снимается сама. Вторая обязанность — сторож: процесс,
        который перестал присылать снимки (завис, грел бы процессор молча), перезапускается, и это попадает в журнал."""
        while True:
            time.sleep(0.5)
            with self.lock:
                self.viewers, self.polls = self.polls / 0.5, 0
                gone = not self.idle and not self.paused and time.time() - self.seen > IDLE_AFTER
                if gone:
                    self.idle = True
                stuck = (self.proc is not None and self.proc.is_alive() and not self.paused and not self.idle
                         and time.time() - self.beat > STUCK_AFTER)
                if stuck:
                    self.log.append("!! эмулятор не присылал снимки %d с — перезапущен" % STUCK_AFTER)
            if gone:
                self.commands.put(("pause", True))
            if stuck:
                self.restart()

    def touch(self):
        """Страница на связи: если эмулятор был приостановлен за ненадобностью — продолжить."""
        with self.lock:
            self.seen = time.time()
            self.polls += 1
            wake = self.idle
            self.idle = False
            if wake:                               # снимки снова пойдут через мгновение — сторожу нечего считать
                self.beat = time.time()
        if wake:
            self.commands.put(("pause", False))

    def start(self):
        self.commands = multiprocessing.Queue()
        self.snaps = multiprocessing.Queue()
        self.logq = multiprocessing.Queue()
        self.proc = multiprocessing.get_context("spawn").Process(
            target=worker_entry, args=(STATE_DIR, self.commands, self.snaps, self.logq, self.settings), daemon=True)
        self.proc.start()
        self.error = None
        with self.lock:
            self.log.clear()
            self.latest = None
            self.beat = time.time()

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
                self.beat = time.time()


def worker_entry(state_dir, commands, snaps, logq, settings):
    import importlib
    import emu_worker
    importlib.reload(emu_worker)
    emu_worker.worker(state_dir, commands, snaps, logq, settings)


def meta():
    with open(os.path.join(WEB, "layout.json"), encoding="utf-8") as f:
        layout = json.load(f)
    slots = []
    for group, key, label, colour, sprite, lamps in SLOTS:
        where = layout["slots"][group]
        at = [where["xs"][key], where["y"]] if group == "strip" else where[key]
        slots.append({"label": label, "colour": colour, "sprite": sprite or "none", "lamps": lamps, "at": at})
    lamps = [{"name": name, "tip": "управляется: " + src} for name, src in LAMP_INFO]
    return {"needles": NEEDLE_META, "lamps": lamps, "slots": slots, "signals": scenario.signal_meta(),
            "display": {"w": scenario.FB_WIDTH, "h": scenario.FB_HEIGHT},
            "languages": scenario.LANGUAGES, "layout": layout}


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
                self._send(PAGE.replace("__BUILD__", BUILD), "text/html; charset=utf-8")
            elif path in ("/cluster-template.png", "/icons.png"):
                with open(os.path.join(WEB, path[1:]), "rb") as f:
                    self._send(f.read(), "image/png")
            elif path == "/api/meta":
                self._json(meta())
            elif path == "/api/state":
                shared.touch()
                with shared.lock:
                    s = shared.latest
                    rate, paused, error, idle, viewers = shared.rate, shared.paused, shared.error, shared.idle, shared.viewers
                if s is None:
                    self._json({"ready": False, "rate": rate, "paused": paused, "error": error, "build": BUILD, "idle": idle, "viewers": viewers})
                    return
                lit = set(scenario.lamps_on(s))
                self._json({
                    "ready": True, "t": s["time"], "rate": rate, "paused": paused, "error": error, "emu_speed": s.get("emu_speed"),
                    "build": BUILD, "idle": idle, "viewers": viewers,
                    "fb": base64.b64encode(s["fb"]).decode("ascii"),
                    "pal": base64.b64encode(s["pal"]).decode("ascii"),     # килобайт: страница всегда с актуальной палитрой
                    "lamps": [n in lit for n in range(len(scenario.TELLTALES))],
                    "needles": s["needles"], "odo": s.get("odo"), "state": s["state"], "display": s["display"], "keys": s.get("keys", []),
                    "language": s.get("language"), "palette": s.get("palette"),
                    "clock": s.get("clock"), "clock_state": s.get("clock_state"),     # YY MO DD HH MM SS из кадра 080 и состояние показа часов
                })
            elif path == "/api/media":                   # события кнопок мультимедиа «для магнитолы»: /api/media?since=N
                since = 0
                if "?" in self.path:
                    try:
                        since = int(self.path.split("since=", 1)[1].split("&", 1)[0])
                    except (ValueError, IndexError):
                        since = 0
                with shared.lock:
                    events = list(shared.media)
                self._json({"total": len(events), "events": [{"t": t, "media": n, "label": MEDIA.get(n)} for t, n in events[since:]]})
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
            shared.touch()
            if body.get("restart"):
                shared.restart()
            elif body.get("testmode"):                     # перезапустить прошивку в инженерный режим (OK удержана при включении зажигания)
                shared.settings["testmode"] = True
                shared.restart()
                shared.settings["testmode"] = False        # следующие перезапуски — обычные
            elif "rate" in body:
                rate = float(body["rate"])
                shared.rate = rate
                shared.commands.put(("rate", rate))
            elif body.get("pause") == "toggle":
                shared.paused = not shared.paused
                shared.commands.put(("pause", shared.paused))
            elif "pause" in body:
                shared.paused = bool(body["pause"])
                shared.commands.put(("pause", shared.paused))
            elif body.get("vehicle") is not None:             # обороты, скорость, ОЖ, топливо: кадры 078, 084, 260, 08B
                shared.settings["vehicle"] = {k: v for k, v in body["vehicle"].items() if k in DEFAULT_SETTINGS["vehicle"]}
                shared.commands.put(("vehicle", shared.settings["vehicle"]))
            elif body.get("signals") is not None:              # переключатели «что происходит в машине»: {"signals": {имя: состояние}}
                known = {k: v for k, v in body["signals"].items() if k in scenario.SIGNALS}
                cur = shared.settings["signals"]
                if known.get("lowBeam") is False and cur.get("highBeam"):          # дальний горит только вместе с ближним —
                    known["highBeam"] = False                                    # как в машине: свет выключили — погасли оба
                if known.get("highBeam") and not (known.get("lowBeam") if "lowBeam" in known else cur.get("lowBeam")):
                    known["lowBeam"] = True
                shared.settings["signals"].update(known)
                shared.commands.put(("signals", known))
            elif body.get("media"):                       # кнопка мультимедиа: {"media": "VOL_UP"|"VOL_DOWN"|"TRACK_PREV"|"TRACK_NEXT"|"MODE"}
                name = str(body["media"])
                if name not in MEDIA:
                    self._send("unknown media key", "text/plain", 400)
                    return
                with shared.lock:
                    shared.media.append((time.time(), name))
                    shared.log.append("мультимедиа → магнитола: " + MEDIA[name])
            elif body.get("key") is not None:                 # кнопка: {"key": "UP"|"DOWN"|"LEFT"|"RIGHT"|"OK", "down": true|false}
                name = str(body["key"]).upper()
                if name in scenario.KEY_LADDER or name == "OK":
                    shared.commands.put(("key", name, bool(body.get("down"))))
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
            if not shared.paused:                   # emulation is running: snapshots will keep coming, the watchdog starts anew
                shared.beat = time.time()
            self._json({"ok": True})

    return Handler


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    port = int(args[0]) if args else 8765
    shared = Shared()
    shared.start()
    threading.Thread(target=shared.drain, daemon=True).start()
    threading.Thread(target=shared.snap_thread, daemon=True).start()
    threading.Thread(target=shared.watch, daemon=True).start()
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
