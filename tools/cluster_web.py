#!/usr/bin/env python3
"""Веб-окно приборки Convers+ (Ford Mondeo IV, прошивка motral 1122 preFL): прибор как на фото, дисплей и значения считает прошивка.

    venv/bin/python -I tools/cluster_web.py [порт] [--no-browser] [--adapter-port=8785] [--no-adapter] [--host=127.0.0.1]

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
продолжается с первого опроса. Сервер слушает 127.0.0.1; --host=0.0.0.0 открывает страницу и порты адаптера для телефонов
в той же сети (брандмауэр — задача того, кто запускает сервер); остановка — Ctrl-C или SIGTERM (процесс эмуляции
завершается, EEPROM сохраняется в state/eeprom.bin).

Рядом работает виртуальный адаптер (tools/adapter.py): настоящая прошивка convers-plus-adapter, собранная для этой
машины, в реальном времени. Её CAN1 — шина MM-CAN эмулятора: каждый кадр, который прошивка передала, уходит в шину
(команда "inject"), каждый кадр шины — ей в приёмный буфер; USB и оба UART прошивки — TCP-порты (по умолчанию
8785…8787), к ним приложение подключается как к настоящему адаптеру («Демо стенд»). Когда исходники прошивки меняются,
она пересобирается и процесс перезапускается сам. Шина MS-CAN остаётся за переключателями страницы: адаптер её не трогает.
"""
import base64
import collections
import hashlib
import json
import multiprocessing
import os
import queue
import signal
import socket
import sys
import threading
import time
import traceback
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scenario  # noqa: E402
import adapter  # noqa: E402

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
# Лампы прошивки по таблице 0x71AB0: номер → (имя, чем управляется) (docs/cluster-fw/18). Лампа 0 — дальний свет (голубая),
# лампа 1 — ближний (от 050 b7.7, она же приглушает дисплей) — подтверждено владельцем по эмулятору. Поворотники — лампы 12 и 13
# (BCM шлёт их биты в кадре 06B уже в такте мигания); лампы 10 и 11 — пара с собственным генератором мигания от кадра 048
# (видимо, круиз: работают только при заведённом двигателе, лампа 10 отключена заводской конфигурацией) — куда они приходят
# на приборке, не установлено, поэтому никуда не рисуются.
LAMP_INFO = [
    ("Дальний свет", "06B b5.2"), ("Ближний свет", "050 b7.7"), ("Передние ПТФ", "06B b6.7"),
    ("Задний ПТФ", "06B b2.6"), ("Тормоз «(!)»", "06B b5.4, 048 b0.3"), ("Двигатель (MIL)", "220 b0[2..5], режим 048 b4"),
    ("Заряд / масло (ключ-он)", "08B b5.7"), ("ESP", "220 b4[2..3]"), ("Подушка", "120 b3[2..3]"),
    ("Инд. 9 (откл. конфигурацией)", "—"), ("Инд. 10 (откл. конфигурацией)", "048 b1[0..1]: 0 горит, 1 мигает часто, 2 мигает, 3 выключен"),
    ("Инд. 11", "048 b0[1..2]: 0 горит, 1 мигает, 2 мигает часто, 3 выключен"),
    ("Поворот влево", "06B b7.0"), ("Поворот вправо", "06B b7.1"), ("Сигнализация (светодиод)", "вывод порта 0xFC0E8174: вспышка раз в ≈1 с при выключенном зажигании, кадры 260 и 048 на месте, as-built 0x174 = 2"),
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
    ("strip", 3, "Сигнализация (светодиод)", "#ff3b30", "dot", [14]),
    ("strip", 4, "Подушка", "#ffc21a", "airbag", [8]),
    ("strip", 5, "Двигатель", "#ffc21a", "mil", [5]),
    ("strip", 6, "Давление масла", "#ff5a1f", "oil", []),
    ("tach", "highBeam", "Дальний свет", "#3fb8ff", "beamHigh", [0]),
    ("tach", "lowBeam", "Ближний свет", "#3ddc5a", "lowBeam", [1]),      # вторая сверху, рядом с голубой — подтвердил владелец 2026-12-25
    ("tach", "frontFog", "Передние ПТФ", "#3ddc5a", "fogLines", [2]),   # зелёная фара с тремя полосками вниз — передние ПТФ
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
DEFAULT_ADAPTER_PORT = 8785                                 # USB виртуального адаптера; +1 — «Bluetooth», +2 — Arduino
IDLE_AFTER = 4.0                                               # секунд без опроса страницы → процесс эмуляции на паузе (см. Shared.watch)
STUCK_AFTER = 20.0                                             # секунд без снимка от работающего (не на паузе) процесса эмуляции → он завис: перезапуск
ADAPTER_STALLED_AFTER = 5.0                                    # секунд без признака жизни главного цикла прошивки адаптера → процесс перезапущен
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
.sound{display:flex;align-items:center;justify-content:center;gap:5px;margin-top:5px;font-size:11px;color:var(--dim);cursor:pointer;user-select:none}
.sound:has(input:checked){color:var(--amber)}
.pad{display:grid;grid-template-columns:repeat(3,46px);grid-template-rows:repeat(3,46px);gap:5px;justify-content:center;margin:4px 0 2px;touch-action:none;user-select:none}
.pad button{display:flex;align-items:center;justify-content:center;font-size:11px;border-radius:12px;background:#1c2229;touch-action:none}
.pad button.held{background:#3a2a08;border-color:var(--amber);color:var(--amber)}
.pad button svg{width:22px;height:22px;fill:none;stroke:currentColor;stroke-width:2.2;stroke-linecap:round;stroke-linejoin:round}
.pad .blank{visibility:hidden}
.sw h3{margin:8px 0 4px;font-size:12px;color:var(--ink);font-weight:600}
.sw h3:first-child{margin-top:2px}
.tabs{display:flex;flex-wrap:wrap;gap:4px;padding-bottom:8px;border-bottom:1px solid var(--line)}
#signals{padding-top:10px}
.tabs button{padding:4px 10px;font-size:12px;border-radius:999px;color:var(--dim)}
.tabs button.on{border-color:var(--amber);color:var(--amber);background:rgba(255,176,0,.10)}
.sw .pane[hidden]{display:none}
.sw .row{display:flex;flex-wrap:wrap;gap:6px}
.sw button{padding:6px 8px;font-size:12.5px;white-space:nowrap}
.sw button.on{border-color:var(--amber);color:var(--amber);background:rgba(255,176,0,.10)}
.sw button.green.on{border-color:var(--green);color:var(--green);background:rgba(52,199,89,.12);animation:blink 1s steps(1) infinite}
.sw button.red.on{border-color:var(--red);color:var(--red);background:rgba(255,59,48,.12)}
.sw label{display:flex;align-items:center;gap:8px;color:var(--dim);font-size:13px;margin-top:6px}
.sw .choice{display:flex;flex-wrap:wrap;align-items:center;gap:4px;margin-top:6px}
.sw .choice>span{color:var(--dim);font-size:12.5px;min-width:138px}
.sw input[type=range]{width:130px;accent-color:var(--amber)}
#pdc{display:block;width:100%;height:auto;margin-top:8px;border:1px solid var(--line);border-radius:8px;background:#0b0e12;touch-action:none;cursor:crosshair}
.sw .seg{display:inline-flex;margin:0 8px 6px 0}
.sw .seg label{display:inline-flex;align-items:center;border:1px solid var(--line);border-radius:8px;padding:4px 8px;font-size:12px;color:var(--dim);cursor:pointer;margin-left:-1px}
.sw .seg label:first-child{border-radius:8px 0 0 8px;margin-left:0}
.sw .seg label:last-child{border-radius:0 8px 8px 0}
.sw .seg input{display:none}
.sw .seg input:checked+span{color:var(--amber)}
#pdc-out{font:12px/1.5 ui-monospace,Menlo,monospace;color:#b9c4cf}
#pdc-out b{font-weight:600}
#pdc-sliders{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:8px}
#pdc-sliders[hidden]{display:none}
#pdc-sliders label{display:flex;flex-direction:column;align-items:stretch;margin:0;font-size:11px;color:var(--dim)}
#pdc-sliders input{width:100%;accent-color:var(--amber)}
#pdc-sliders b{color:var(--ink);text-align:right}
.sw label b{color:var(--ink);min-width:52px;text-align:right;font-variant-numeric:tabular-nums}
@keyframes blink{50%{opacity:.5}}
.hint{color:var(--dim);font-size:12px;margin-top:6px}
.info{display:inline-flex;width:16px;height:16px;border-radius:50%;border:1px solid var(--dim);color:var(--dim);font:italic 600 11px/14px Georgia,serif;align-items:center;justify-content:center;cursor:help;vertical-align:2px;margin-left:5px;flex:none;user-select:none}
.info:hover{border-color:var(--amber);color:var(--amber)}
.testrow{display:flex;align-items:center;gap:2px;margin:8px 0 0}
.sw input.vehicle{width:220px}
details.panel>summary{list-style:none;cursor:pointer;display:flex;align-items:center;gap:8px;margin:0 0 4px}
details.panel>summary::-webkit-details-marker{display:none}
details.panel>summary h2{margin:0}
details.panel>summary::before{content:'▸';display:inline-block;width:12px;color:var(--dim)}
details.panel[open]>summary::before{content:'▾'}
#log{font:11.5px/1.4 ui-monospace,Menlo,monospace;white-space:pre-wrap;word-break:break-word;max-height:260px;overflow:auto;color:#b9c4cf}
#abus{font:11.5px/1.4 ui-monospace,Menlo,monospace;white-space:pre-wrap;word-break:break-word;max-height:210px;overflow:auto;color:#b9c4cf;margin-top:6px}
b.err{color:var(--red);font-weight:600}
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
  <button id="b-pause">Пауза</button>
  <button id="b-restart">Перезапуск прошивки</button>
  <span class="sep"></span>
  <span class="seg" id="seg-rate" title="Скорость эмуляции">
    <label><input type="radio" name="rate" value="0.5"><span>×0,5</span></label>
    <label><input type="radio" name="rate" value="1" checked><span>×1</span></label>
    <label><input type="radio" name="rate" value="2"><span>×2</span></label>
    <label><input type="radio" name="rate" value="0"><span>макс</span></label>
  </span>
  <span class="hint" style="margin:0">Обороты, скорость, ОЖ и топливо — во вкладке «Стрелки», палитра — в «Оформлении» панели «Сигналы автомобиля»</span>
</div>
<main>
  <canvas id="cluster" width="1415" height="592"></canvas>
  <aside>
    <div class="panel"><h2>Кнопки приборки<span class="info" title="Меню реагирует примерно с 6-й секунды после включения. Удерживайте — повторы и длинное нажатие считает прошивка. С клавиатуры: стрелки и Enter.">i</span></h2>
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
          <label class="sound" title="У приборки есть пьезоизлучатель: прошивка подаёт на него звук через ШИМ (открыта дверь при включённом свете, мало топлива, общие предупреждения — что разрешено в её меню «Звук. сигналы»). Эмулятор воспроизводит его как меандр той же частоты. Выключен, чтобы стенд не пищал сам по себе."><input type="checkbox" id="sound">Бипер приборки</label>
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
      <div class="testrow"><button id="b-test" title="Прошивка входит в инженерный режим, если удерживать OK при включении зажигания: стрелки делают прогон, LED-тест зажигает все индикаторы (в том числе отключённые конфигурацией), есть экраны одометра, топлива, температуры и напряжения">Тестовый режим</button><span class="info" title="Внутри: ↓ и ↑ листают тесты, длинное OK — выход.&#10;«Мультимедиа» — кнопки левой спицы руля (▲▼ громкость, |◁ ▷| треки, M). Приборка их не читает и на шину ничего не передаёт: в машине эта крестовина идёт прямо на магнитолу. Здесь нажатие попадает в журнал как событие для магнитолы — его будет обрабатывать адаптер.">i</span></div>
    </div>
    <div class="panel"><h2>Сигналы автомобиля</h2><div id="sigtabs" class="tabs"></div><div id="signals" class="sw"></div>
      <div class="hint">Переключатели меняют поля кадров MS-CAN, с которыми блоки машины сообщают приборке о поворотниках, свете
      и неисправностях; что показать — решает прошивка. Аварийка мигает обоими поворотниками и блокирует их кнопки. Дальний свет
      включается только вместе с ближним — как в машине.</div>
    </div>
    <details class="panel" id="p-vals"><summary><h2>Стрелки и индикаторы (значения прошивки)</h2></summary><div id="vals">ожидание снимка…</div></details>
    <div class="panel"><h2>Адаптер</h2><div id="adapter" class="hint">ожидание адаптера…</div><div id="abus"></div>
      <div class="hint" style="margin-top:6px"><button id="b-rebuild" title="Собрать прошивку адаптера заново из её исходников и перезапустить процесс — то же самое происходит само, когда файлы меняются">Пересобрать прошивку</button></div></div>
    <details class="panel" id="p-log"><summary><h2>Журнал</h2></summary><div id="log"></div></details>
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
  else if (kind === 'fogLines') beam(1, 5, false);            // передние ПТФ: фара с тремя полосками, идущими вниз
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
  const alarm = STATE.pin_at >= 0 && STATE.t >= STATE.pin_at && STATE.t - STATE.pin_at < 350;   // светодиод сигнализации: импульс ≈48 мс раз в секунду, держим 350 мс
  for (const slot of META.slots) {
    if (!slot.lamps.some(n => STATE.lamps[n] || (n === 14 && alarm))) continue;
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
// палитра и ползунки машины — во вкладках «Оформление» и «Стрелки» панели «Сигналы автомобиля»; слушатели ставит wireVehicle()
// Значения ползунков страница не берёт обратно с сервера: пока команда доедет, опрос вернул бы старое значение и
// вернул бы ползунок на место. Единственное исключение — перезапуск процесса эмуляции: тогда значения шлются заново.
const vehicle = {rpm: 850, speed: 0, temp: 96, fuel: 100};
const SLIDERS = [['rpm', 'v-rpm'], ['speed', 'v-speed'], ['temp', 'v-temp'], ['fuel', 'v-fuel']];
function vehicleChanged() {
  for (const [k, id] of SLIDERS) document.getElementById(id).textContent = vehicle[k];
  saveState();
  cmd({vehicle});
}
function wireVehicle() {                                              // после buildSignals(): элементы вкладок уже на месте
  document.getElementById('s-pal').addEventListener('change', e => cmd({palette: e.target.value.split(',').map(Number)}));
  for (const [k] of SLIDERS) document.getElementById('s-' + k).addEventListener('input', e => { vehicle[k] = +e.target.value; vehicleChanged(); });
}
// Сигналы автомобиля: страница — источник состояния (как и у ползунков), сервер накладывает поля поверх базовых кадров
const signals = {};
// Состояние страницы хранится в браузере и переживает перезагрузку — в том числе автоматическую, когда сервер перезапускают
// с другой сборкой: иначе после каждого обновления приборка возвращалась бы к оборотам и выключателям по умолчанию.
const SAVED = 'convers-plus';
function saveState() { try { localStorage.setItem(SAVED, JSON.stringify({vehicle, signals, pdc: PDC})); } catch (e) {} }
function sendSignals(names) { saveState(); cmd({signals: Object.fromEntries(names.map(n => [n, signals[n]]))}); }
function restoreState() {                      // после buildSignals(): ползунки и выключатели — какими их оставили
  let s;
  try { s = JSON.parse(localStorage.getItem(SAVED) || 'null'); } catch (e) {}
  if (!s) return;
  for (const [k, id] of SLIDERS) {
    const el = document.getElementById('s-' + k);
    if (el && s.vehicle && k in s.vehicle) { vehicle[k] = clamp(+s.vehicle[k], +el.min, +el.max); el.value = vehicle[k]; document.getElementById(id).textContent = vehicle[k]; }
  }
  for (const n in signals) if (s.signals && n in s.signals) signals[n] = SIGNAL_SPECS[n].kind === 'custom' ? s.signals[n] :
    (SIGNAL_SPECS[n].kind === 'toggle' || SIGNAL_SPECS[n].kind === 'asbuilt') ? !!s.signals[n] : +s.signals[n];
  if (s.pdc) {
    PDC.mode = s.pdc.mode || 'posts'; PDC.variant = s.pdc.variant || 'both'; PDC.reverse = !!s.pdc.reverse; PDC.button = !!s.pdc.button;
    PDC.posts = Array.isArray(s.pdc.posts) ? s.pdc.posts.map(p => [+p[0], +p[1]]) : [];
    if (Array.isArray(s.pdc.sliders)) PDC.sliders = s.pdc.sliders.map(z => z.map(v => +v));
    pdcSync();
  }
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
  for (const b of document.querySelectorAll('#signals [data-ch]')) {   // вариант (choice): подсвечен тот, что выбран
    b.classList.toggle('on', +b.dataset.v === +signals[b.dataset.ch]);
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
  try { localStorage.setItem(SAVED_TAB, TABS[i] ? TABS[i].name : String(i)); } catch (e) {}   // по имени: вкладки добавляются
  for (const b of document.querySelectorAll('#sigtabs button')) b.classList.toggle('on', +b.dataset.tab === i);
  for (const p of document.querySelectorAll('#signals .pane')) p.hidden = +p.dataset.pane !== i;
}
// Две вкладки — не сигналы CAN, а параметры самой страницы: ползунки машины («Стрелки») и палитра («Оформление»)
const VEHICLE_PANE = [
  ['rpm', 'Обороты, об/мин', 0, 8000, 10, 850, 'Кадр 078: обороты двигателя, которые приборка показывает на тахометре. С заглушенным двигателем (вкладка «Двигатель») не передаются'],
  ['speed', 'Скорость, км/ч', 0, 249, 1, 0, 'Кадр 084, байты 1…2: скорость в 0,01 км/ч. Путь приборка считает не по ней, а по счётчику импульсов кадра 040 — он идёт вместе с ней'],
  ['temp', 'ОЖ, °C', -20, 130, 1, 96, 'По характеристике прошивки от 44 до 114 °C стрелка стоит на 90 °C: ниже — падает к началу шкалы, выше 114 °C — уходит в красную зону'],
  ['fuel', 'Топливо, % бака', 0, 100, 1, 100, 'Кадр 08B: сырой уровень, 195 — полный бак, 832 — пустой. По нему же эмулятор считает запас хода в строке у машинки (→ ⛏ N km): бак 70 л и расход 8,0 л/100 км — сама прошивка не вычисляет его с заводской калибровкой EEPROM и пишет «----»'],
].map(([k, label, min, max, step, value, tip]) =>
  '<label title="' + tip + '"><span style="white-space:nowrap">' + label + '</span> <input class="vehicle" type="range" id="s-' + k + '" min="' + min + '" max="' + max + '" step="' + step +
  '" value="' + value + '"> <b id="v-' + k + '">' + value + '</b></label>').join('') +
  '<div class="hint">Стрелки ведёт настоящняя прошивка по своим характеристикам; страница помнит значения в браузере и шлёт их эмулятору заново после его перезапуска</div>';
const PALETTE_PANE = '<label>Палитра <select id="s-pal" title="Вариант палитры дисплея из прошивки. Яркую или тусклую таблицу прошивка выбирает сама: тусклая — при включённом ближнем свете">' +
  '<option value="0,1">день</option><option value="1,1">ночь</option><option value="2,1">серая шкала</option></select></label>' +
  '<div class="hint">Ту же тему меняет меню приборки: Настройки → Дисплей → Цветовые темы. Яркую или тусклую таблицу прошивка выбирает сама: тусклая — при включённом ближнем свете</div>';
let TABS = [];
function buildSignals() {                                              // группы сигналов — вкладками: панель не растягивается вниз
  const root = document.getElementById('signals'), tabs = document.getElementById('sigtabs');
  const button = (sig, cls) => {
    const b = document.createElement('button');
    b.textContent = sig.label; b.title = sig.tip || ''; b.dataset.sig = sig.name; if (cls) b.className = cls;
    b.disabled = !!sig.wip;                                   // поле ещё расшифровывается — показываем, но не даём нажать
    b.onclick = () => setSignal(sig.name, !signals[sig.name]);
    return b;
  };
  const cfg = META.signals.findIndex(g => g.name === 'Конфигурация');   // «Оформление» — перед конфигурацией машины
  TABS = [{name: 'Стрелки', html: VEHICLE_PANE}].concat(META.signals.slice(0, cfg < 0 ? META.signals.length : cfg),
                                                        [{name: 'Оформление', html: PALETTE_PANE}], META.signals.slice(cfg < 0 ? META.signals.length : cfg));
  TABS.forEach((g, gi) => {
    const t = document.createElement('button'); t.textContent = g.name; t.dataset.tab = gi; t.onclick = () => showTab(gi); tabs.appendChild(t);
    const pane = document.createElement('div'); pane.className = 'pane'; pane.dataset.pane = gi; root.appendChild(pane);
    if (g.html) { pane.innerHTML = g.html; return; }
    const row = document.createElement('div'); row.className = 'row'; pane.appendChild(row);
    for (const sig of g.signals) {
      SIGNAL_SPECS[sig.name] = sig; signals[sig.name] = sig.default;
      if (sig.kind === 'custom') {
        row.appendChild(buildPdc(pane, sig));
      } else if (sig.kind === 'choice') {                    // варианты — кнопками: одна подсвечена
        const l = document.createElement('div'); l.className = 'choice'; l.title = sig.tip || '';
        const t = document.createElement('span'); t.textContent = sig.label; l.appendChild(t);
        for (const [v, text] of sig.options) {
          const b = document.createElement('button'); b.textContent = text; b.dataset.ch = sig.name; b.dataset.v = v;
          b.onclick = () => setSignal(sig.name, v); l.appendChild(b);
        }
        pane.appendChild(l);
      } else if (sig.kind === 'toggle' || sig.kind === 'asbuilt') {   // опция машины — такой же выключатель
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
  pdcSync();
  let saved = 0; try { saved = localStorage.getItem(SAVED_TAB) || 0; } catch (e) {}
  let si = TABS.findIndex(g => g.name === saved);
  if (si < 0) si = Math.min(+saved || 0, TABS.length - 1);              // старые вкладки хранили номер
  showTab(si);
  paintSignals();
  wireVehicle();
}
// Парктроник: машинка сверху, вокруг — датчики, препятствия — «столбики», которые таскают указателем (свойство signals.pdc —
// расстояния датчиков в см; кадр 131 из них собирает эмулятор). Сетка: 0,6 px на см; дальность 150 см сзади, 75 спереди
const PDC = {mode: 'posts', variant: 'both', reverse: false, button: false, posts: [], sliders: [[150, 150, 150, 150], [75, 75, 75, 75]]};
const PDC_W = 344, PDC_H = 290, PDC_SCALE = 0.6, PDC_RANGE = [150, 75], PDC_POST = 9, PDC_POST_CM = 9 / 0.6, PDC_BEAM = 30 * Math.PI / 180, PDC_MAX_POSTS = 4;
const PDC_CAR = {x: PDC_W / 2 - 30, y: 62, w: 60, h: 126};           // нос вверх; y = 14 + поле передних датчиков 45 + 3
const PDC_SENSORS = [-25, -13, 13, 25];                              // по бамперу, px от оси: слева направо
const PDC_NAMES = ['ЗЛ', 'ЗЛв', 'ЗПв', 'ЗП', 'ПЛ', 'ПЛв', 'ППв', 'ПП'];
const PDC_COLOUR = ['', '#34c759', '#ffd60a', '#ffd60a', '#ffd60a', '#ff3b30'];
const PDC_ZMAX = [31, 7, 7, 14];                                   // пределы полей зон кадра: как у прошивки
function pdcRaw(d, row, zone) {                                    // см → сырое значение зоны, как в scenario.pdc_raw
  if (d === null || d === undefined || d >= PDC_RANGE[row]) return 0;
  if (d <= 0) return PDC_ZMAX[zone];
  return Math.min(Math.max(0, Math.min(30, Math.round((PDC_RANGE[row] - d) * 30 / PDC_RANGE[row]))), PDC_ZMAX[zone]);
}
function pdcLevel(raw) { return raw >= 25 ? 5 : raw >= 19 ? 4 : raw >= 13 ? 3 : raw >= 7 ? 2 : raw >= 1 ? 1 : 0; }
function pdcSensors() {                                            // датчики: zone 0 — внешний слева … 3 — внешний справа; dir: −1 нос, +1 корма
  const out = [], cx = PDC_CAR.x + PDC_CAR.w / 2;
  if (PDC.variant === 'both') PDC_SENSORS.forEach((dx, zone) => out.push({x: cx + dx, y: PDC_CAR.y, dir: -1, row: 1, zone}));
  PDC_SENSORS.forEach((dx, zone) => out.push({x: cx + dx, y: PDC_CAR.y + PDC_CAR.h, dir: 1, row: 0, zone}));
  return out;
}
function pdcMeasure() {                                            // расстояние каждого датчика до ближайшего столбика, см (null — молчит)
  const out = [[null, null, null, null], [null, null, null, null]];
  if (PDC.mode === 'sliders') return PDC.sliders.map((z, row) => z.map(v => v >= PDC_RANGE[row] ? null : v));
  for (const s of pdcSensors()) {
    let best = null;
    for (const [px, py] of PDC.posts) {
      const along = (py - s.y) * s.dir / PDC_SCALE, lateral = (px - s.x) / PDC_SCALE;      // см: вдоль оси датчика и поперёк
      const centre = Math.hypot(along, lateral), edge = centre - PDC_POST_CM;
      if (centre <= PDC_POST_CM || Math.atan2(Math.abs(lateral), along) > PDC_BEAM || edge > PDC_RANGE[s.row]) continue;
      const d = Math.max(0, edge);
      if (best === null || d < best) best = d;
    }
    out[s.row][s.zone] = best;
  }
  return out;
}
function pdcSync() {                                               // состояние вкладки → signals.pdc, кнопки и picture
  signals.pdc = {active: PDC.reverse || PDC.button, front: PDC.variant === 'both', zones: pdcMeasure()};
  for (const b of document.querySelectorAll('#signals [data-pdc]')) {
    const k = b.dataset.pdc;
    if (k === 'reverse' || k === 'button') b.classList.toggle('on', !!PDC[k]);
  }
  for (const r of document.querySelectorAll('#signals input[name=pdcv]')) r.checked = r.value === PDC.variant;
  for (const r of document.querySelectorAll('#signals input[name=pdcm]')) r.checked = r.value === PDC.mode;
  const sl = document.getElementById('pdc-sliders'); if (sl) sl.hidden = PDC.mode !== 'sliders';
  drawPdc();
}
let pdcTimer = null;
function pdcCommit() {                                            // что-то изменили: пересчитать, перерисовать и послать (при перетаскивании — не чаще, чем раз в 80 мс)
  pdcSync(); saveState();
  if (pdcTimer) return;
  pdcTimer = setTimeout(() => { pdcTimer = null; sendSignals(['pdc']); }, 80);
}
function pdcAt(e) { const r = e.currentTarget.getBoundingClientRect(); return [(e.clientX - r.left) * PDC_W / r.width, (e.clientY - r.top) * PDC_H / r.height]; }
function buildPdc(pane, sig) {
  const row = document.createElement('div'); row.className = 'row';
  const button = (k, text, cls, tip) => { const b = document.createElement('button'); b.textContent = text; b.dataset.pdc = k; b.title = tip; if (cls) b.className = cls; row.appendChild(b); return b; };
  button('reverse', 'Задний ход', 'green', 'В машине парктроник включается задним ходом (и кнопкой, если она есть)');
  button('button', 'Кнопка PDC', '', 'Кнопка парктроника на панели');
  button('add', '+ Столбик', '', 'Поставить препятствие — потом его можно тащить');
  button('clear', 'Убрать все', '', 'Убрать все препятствия');
  const seg = (name, items) => { const s = document.createElement('span'); s.className = 'seg'; for (const [v, t] of items) { const l = document.createElement('label'); l.innerHTML = '<input type="radio" name="' + name + '" value="' + v + '"' + (v === 'both' || v === 'posts' ? ' checked' : '') + '><span>' + t + '</span>'; s.appendChild(l); } row.appendChild(s); };
  seg('pdcv', [['rear', 'Только зад'], ['both', 'Зад + перед']]);
  seg('pdcm', [['posts', 'Мышью'], ['sliders', 'Ползунки']]);
  const cvs = document.createElement('canvas'); cvs.id = 'pdc'; cvs.width = PDC_W; cvs.height = PDC_H; cvs.title = 'Тяни столбик к машине; вынес за край поля — убрал. Щёлкни на свободном месте — новый столбик';
  const out = document.createElement('div'); out.id = 'pdc-out'; out.className = 'hint';
  const sl = document.createElement('div'); sl.id = 'pdc-sliders'; sl.hidden = true;
  for (let row_ = 0; row_ < 2; row_++) for (let zone = 0; zone < 4; zone++) {   // слева направо: внешний левый, внутренний левый, внутренний правый, внешний правый
    const l = document.createElement('label'); l.innerHTML = PDC_NAMES[zone + row_ * 4] + ' <input type="range" min="0" max="' + PDC_RANGE[row_] + '" step="1"><b>—</b>';
    const input = l.querySelector('input'); input.value = PDC.sliders[row_][zone]; input.dataset.row = row_; input.dataset.zone = zone;
    input.addEventListener('input', () => { PDC.sliders[row_][zone] = +input.value; pdcCommit(); });
    sl.appendChild(l);
  }
  pane.appendChild(row); pane.appendChild(cvs); pane.appendChild(out); pane.appendChild(sl);
  let drag = -1;
  cvs.addEventListener('pointerdown', e => {
    const [x, y] = pdcAt(e);
    drag = PDC.posts.findIndex(([px, py]) => Math.hypot(px - x, py - y) <= 18);
    if (drag < 0) { if (PDC.posts.length >= PDC_MAX_POSTS) return; PDC.posts.push([x, y]); drag = PDC.posts.length - 1; }
    cvs.setPointerCapture(e.pointerId); e.preventDefault(); pdcCommit();
  });
  cvs.addEventListener('pointermove', e => { if (drag < 0) return; PDC.posts[drag] = pdcAt(e); pdcCommit(); });
  const drop = e => { if (drag < 0) return; const [x, y] = pdcAt(e); if (x < 0 || y < 0 || x > PDC_W || y > PDC_H) PDC.posts.splice(drag, 1); drag = -1; pdcCommit(); };
  cvs.addEventListener('pointerup', drop); cvs.addEventListener('pointercancel', () => { drag = -1; drawPdc(); });
  cvs.addEventListener('contextmenu', e => e.preventDefault());
  for (const b of row.querySelectorAll('[data-pdc]')) b.onclick = () => {
    const k = b.dataset.pdc;
    if (k === 'reverse' || k === 'button') PDC[k] = !PDC[k];
    else if (k === 'clear') PDC.posts = [];
    else if (k === 'add') { if (PDC.posts.length < PDC_MAX_POSTS) PDC.posts.push([PDC_W / 2 - 70, PDC_CAR.y + PDC_CAR.h + 55]); }
    pdcCommit();
  };
  for (const r of row.querySelectorAll('input')) r.onchange = () => {
    if (r.name === 'pdcv') PDC.variant = r.value; else PDC.mode = r.value;
    pdcCommit();
  };
  return row;
}
function drawPdc() {
  const cvs = document.getElementById('pdc'); if (!cvs) return;
  const g = cvs.getContext('2d'), dpr = Math.min(2, window.devicePixelRatio || 1);
  if (cvs.width !== PDC_W * dpr) { cvs.width = PDC_W * dpr; cvs.height = PDC_H * dpr; }
  g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, PDC_W, PDC_H);
  const zones = pdcMeasure();
  for (const s of pdcSensors()) {                                 // полоса датчика: пять сегментов от бампера, зажжённых — сколько, насколько близко
    const raw = pdcRaw(zones[s.row][s.zone], s.row, s.zone), lit = pdcLevel(raw), len = PDC_RANGE[s.row] * PDC_SCALE, seg = len / 5, w = 11;
    for (let i = 0; i < 5; i++) {
      const y = s.dir < 0 ? s.y - (i + 1) * seg : s.y + i * seg;
      g.fillStyle = i < lit ? PDC_COLOUR[lit] : 'rgba(255,255,255,.07)';
      g.fillRect(s.x - w / 2, y + (s.dir < 0 ? 1 : -1) * 0.5, w, seg - 1.5);
    }
    g.strokeStyle = 'rgba(255,255,255,.25)'; g.lineWidth = 1;
    g.strokeRect(s.x - w / 2, s.dir < 0 ? s.y - len : s.y, w, len);
  }
  // машина: кузов, стёкла, зеркала
  const c = PDC_CAR, r = 12;
  g.beginPath(); g.moveTo(c.x + r, c.y); g.arcTo(c.x + c.w, c.y, c.x + c.w, c.y + c.h, r); g.arcTo(c.x + c.w, c.y + c.h, c.x, c.y + c.h, r); g.arcTo(c.x, c.y + c.h, c.x, c.y, r); g.arcTo(c.x, c.y, c.x + c.w, c.y, r); g.closePath();
  g.fillStyle = '#2b3440'; g.fill(); g.strokeStyle = '#8b98a5'; g.lineWidth = 1.5; g.stroke();
  g.fillStyle = '#4a5a6b';
  g.fillRect(c.x + 8, c.y + 18, c.w - 16, 12); g.fillRect(c.x + 8, c.y + c.h - 32, c.w - 16, 12);
  g.fillStyle = '#2b3440'; g.strokeStyle = '#8b98a5';
  g.fillRect(c.x - 7, c.y + 30, 7, 8); g.strokeRect(c.x - 7, c.y + 30, 7, 8); g.fillRect(c.x + c.w, c.y + 30, 7, 8); g.strokeRect(c.x + c.w, c.y + 30, 7, 8);
  for (const s of pdcSensors()) { g.fillStyle = '#c9d3dd'; g.beginPath(); g.arc(s.x, s.y + s.dir * 1.5, 2, 0, Math.PI * 2); g.fill(); }
  for (const [px, py] of PDC.posts) {                              // препятствия
    const grad = g.createRadialGradient(px - 3, py - 3, 1, px, py, PDC_POST);
    grad.addColorStop(0, '#ffd9a8'); grad.addColorStop(1, '#c8641a');
    g.beginPath(); g.arc(px, py, PDC_POST, 0, Math.PI * 2); g.fillStyle = grad; g.fill(); g.strokeStyle = '#1a1a1a'; g.lineWidth = 1.5; g.stroke();
  }
  g.fillStyle = '#6d7883'; g.font = '11px -apple-system,Segoe UI,Roboto,sans-serif';
  g.fillText(PDC.reverse || PDC.button ? 'парктроник включён' : 'парктроник выключен — включи задний ход или кнопку', 10, PDC_H - 8);
  const cells = [0, 1].map(row_ => zones[row_].map((d, zone) => {                 // отсчёты датчиков слева направо: «Зад: …», «Перед: …»
    const level = pdcLevel(pdcRaw(d, row_, zone));
    return '<span style="color:' + (d === null ? 'inherit' : PDC_COLOUR[level]) + '">' + PDC_NAMES[zone + row_ * 4] + ' <b>' + (d === null ? '—' : Math.round(d) + ' см') + '</b></span>';
  }));
  const out = document.getElementById('pdc-out');
  if (out) out.innerHTML = 'Зад: ' + cells[0].join(' · ') + (PDC.variant === 'both' ? '<br>Перед: ' + cells[1].join(' · ') : '');
  for (const input of document.querySelectorAll('#pdc-sliders input')) {
    const b = input.parentElement.querySelector('b'), row_ = +input.dataset.row, zone = +input.dataset.zone;
    b.textContent = PDC.sliders[row_][zone] >= PDC_RANGE[row_] ? '—' : PDC.sliders[row_][zone] + ' см';
  }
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
// Звонок приборки: пьезоизлучатель на ножке PA7, на неё прошивка выводит ШИМ канала 0xFC0DC100 (звук «открыта дверь при
// включённом свете», «мало топлива» и т. п.). Сервер отдаёт состояние выхода с каждым снимком (/api/state, «buzzer»);
// страница играет его синтезатором (меандр той же частоты, громкость — по заполнению). По умолчанию звук выключен —
// браузер всё равно не даёт звучать до щелчка по странице, и не всем нужен пищащий стенд.
let AC = null, osc = null, oscGain = null, soundOn = false;
function sound(b) {
  if (!AC) return;
  if (!soundOn || !b || !b.on) { oscGain.gain.setTargetAtTime(0, AC.currentTime, 0.01); return; }
  osc.frequency.setTargetAtTime(Math.max(20, Math.min(20000, b.hz)), AC.currentTime, 0.004);
  oscGain.gain.setTargetAtTime(0.06 * Math.min(1, b.duty), AC.currentTime, 0.01);
}
const soundBox = document.getElementById('sound');
soundBox.addEventListener('change', () => {
  soundOn = soundBox.checked;
  if (soundOn && !AC) {
    AC = new (window.AudioContext || window.webkitAudioContext)();
    osc = AC.createOscillator(); osc.type = 'square';
    oscGain = AC.createGain(); oscGain.gain.value = 0;
    osc.connect(oscGain).connect(AC.destination); osc.start();
  }
  if (soundOn) AC.resume();
  sound(STATE && STATE.buzzer);
});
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
    sound(STATE.buzzer);
    document.getElementById('c-t').textContent = (STATE.t / 1000).toFixed(1) + ' с';
    document.getElementById('c-rate').textContent = STATE.emu_speed ? '×' + STATE.emu_speed.toFixed(2) : '—';
    document.getElementById('c-state').textContent = STATE.state.toString(16).padStart(2, '0').toUpperCase();
    document.getElementById('c-disp').textContent = STATE.display.toString(16).padStart(2, '0').toUpperCase() + (STATE.display === 6 ? ' (готов)' : '');
    const err = document.getElementById('c-err');
    err.className = STATE.error ? 'chip err' : 'chip'; err.innerHTML = STATE.error ? ('<b>' + STATE.error + '</b>') : '<b>ошибок нет</b>';
    if (STATE.error) document.getElementById('p-log').open = true;    // журнал свёрнут — ошибка раскрывает его сама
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
// Виртуальный адаптер: настоящая прошивка convers-plus-adapter, собранная для этой машины; её USB и UART — TCP-порты,
// CAN1 — шина MM-CAN эмулятора. Обмен виден как в журнале приложения: строки «к хосту» и «от хоста», кадры обеих шин
let AD = {total: 0};
async function pollAdapter() {
  if (document.hidden) return;
  try {
    const j = await (await fetch('/api/adapter?since=' + AD.total)).json();
    AD = j;
    const a = j.state || {}, p = a.ports || {}, c = a.counts || {};
    const who = n => a.peers && a.peers[n] ? 'подключено <b>' + a.peers[n] + '</b>' : 'никого';
    const el = document.getElementById('adapter');
    el.innerHTML = !a.source ? 'Репозиторий прошивки не найден — стенд работает без адаптера (путь к нему задаёт переменная CPSIM_ADAPTER)' :
      (a.running ? 'прошивка работает' : '<b class="err">прошивка не запущена</b>') + ' · сборка <b>' + (a.fingerprint || '—') + '</b>, ' +
      (a.built ? new Date(a.built * 1000).toLocaleTimeString() : '—') + (a.error ? '<br><b class="err">не пересобралась: ' + a.error.replace(/\n/g, ' ') + '</b>' : '') +
      '<br>исходники <b>' + a.source + '</b>: изменение любого файла пересобирает адаптер само' +
      '<br>USB (приложение): порт <b>' + p.usb + '</b> — ' + who('usb') +
      '<br>Bluetooth (USART1): порт <b>' + p.bt + '</b> — ' + who('bt') +
      '<br>Arduino (USART2): порт <b>' + p.u2 + '</b> — ' + who('u2') +
      '<br>в шину ' + c.tx + ' · из шины ' + c.rx + ' · без почтового ящика ' + c.drop +
      '<br>' + (a.open ? 'стенд открыт для сети: в приложении «Демо стенд» → <b>адрес этого компьютера:' + p.usb + '</b>' :
        'с телефона: запустить сервер с <b>--host=0.0.0.0</b> и указать в приложении «Демо стенд» адрес компьютера:' + p.usb) +
      '; в эмуляторе Android хост — <b>10.0.2.2</b>:' + p.usb;
    document.getElementById('abus').textContent = (j.lines || []).join('\n');
    const box = document.getElementById('abus'); box.scrollTop = box.scrollHeight;
  } catch (e) {}
}
document.getElementById('b-rebuild').onclick = () => cmd({adapter: 'rebuild'});
setInterval(pollAdapter, 700); pollAdapter();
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
        self.log_seq = 0                                 # сколько строк прошло через журнал с его очистки: since страницы считает по нему
        self.peek_waiters = []                           # ждущие ответа GET /api/peek и /api/bus: [{"prefix": …, "text": None, "event": Event}]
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
        self.adapter_port, self.adapter, self.busq = None, None, None   # виртуальный адаптер и очередь «шина → адаптер»
        self.host = "127.0.0.1"                           # адрес, на котором слушают страница и порты адаптера
        self.stand_on = False                             # к адаптеру подключено приложение: оно играет роль ГУ на шине 0
        self.auto_fc = True                               # стенд сам подтверждает поток приборки на канале телефона (0x4CE → 0x4C6), см. on_frame
        self.commands_lost, self.revived = 0, 0.0         # команды, потерянные из-за переполненной очереди; когда адаптер перезапускали в последний раз

    @property
    def listen_all(self):
        """--host не петлевой: порты адаптера слушают все интерфейсы — к стенду подключаются телефоны из сети."""
        return self.host not in ("127.0.0.1", "localhost", "::1")

    def command(self, item):
        """Команда процессу эмуляции — никогда не блокирует того, кто её послал. multiprocessing.Queue() на macOS
        «бесконечная» только до 32767 невыбранных элементов: когда процесс эмуляции перестал забирать команды, put()
        ждёт вечно — 25.12.2026 так навсегда встали поток, читающий адаптер, и ответы странице (приборка больше не
        слышала приложение). Очередь переполнена — команда теряется, счётчик в /api/state."""
        try:
            self.commands.put(item, block=False)
            return True
        except (queue.Full, ValueError, AssertionError, OSError):
            self.commands_lost += 1
            return False

    def with_audio(self, signals):
        """Пока к адаптеру подключено приложение, аудиосторона приборки включена: приложение — это магнитола, а без
        аудиоблока (as-built 0x187 = 1, заводская конфигурация) приборка не обрабатывает кадры ГУ — переключение табов
        приложения ничего не зажигает. Переключатель страницы в это время не действует; когда приложение уходит,
        возвращается его состояние."""
        if self.stand_on and not signals.get("optAudio", 1):
            return dict(signals, optAudio=True)
        return signals

    def watch(self):
        """Эмуляция в реальном времени занимает целое ядро — держать её имеет смысл, только пока страницу кто-то смотрит:
        IDLE_AFTER секунд без опроса состояния процесс эмуляции ставится на паузу и почти не ест процессор; первый же опрос
        (или команда) продолжает его. Пауза кнопкой («Пауза») — отдельная и не снимается сама. Вторая обязанность — сторож: процесс,
        который перестал присылать снимки (завис, грел бы процессор молча), перезапускается, и это попадает в журнал."""
        while True:
            time.sleep(0.5)
            with self.lock:
                self.viewers, self.polls = self.polls / 0.5, 0
                stand = self.stand_busy()                # к адаптеру подключено приложение — стенд работает и без страницы
                hu = stand != self.stand_on                 # роль ГУ на шине 0 сменилась: приложение стенда или эмуляция «Sony»
                if hu:
                    self.stand_on = stand
                gone = not self.idle and not self.paused and not stand and time.time() - self.seen > IDLE_AFTER
                wake = self.idle and not self.paused and stand
                if gone:
                    self.idle = True
                if wake:                                # снимки снова пойдут через мгновение — сторожу нечего считать
                    self.idle = False
                    self.beat = time.time()
                stuck = (self.proc is not None and self.proc.is_alive() and not self.paused and not self.idle
                         and time.time() - self.beat > STUCK_AFTER)
                if stuck:
                    self.log.append("!! эмулятор не присылал снимки %d с — перезапущен" % STUCK_AFTER)
                    self.log_seq += 1
            if gone:
                self.command(("pause", True))
            if wake:
                self.command(("pause", False))
            if hu:
                self.command(("sony", not stand))
                self.note("стенд: роль ГУ — %s" % ("приложение на адаптере, эмуляция «Sony» снята" if stand else "эмуляция «Sony»"))
                audio = self.settings["signals"].get("optAudio", 1) or 1   # вариант «Аудиоблока» страницы (False/0 — как «радио»)
                self.command(("signals", {"optAudio": audio if stand or audio else False}))   # с приложением аудиосторона включена
                if not stand and self.adapter:             # последнее приложение ушло: прошивка адаптера — в исходное состояние
                    threading.Thread(target=self.adapter.reset, daemon=True, name="adapter-reset").start()
            if stuck:
                self.restart()
            silent = self.adapter.silent() if (self.adapter and self.stand_on) else 0
            if silent and silent > ADAPTER_STALLED_AFTER and time.time() - self.revived > 2 * ADAPTER_STALLED_AFTER:
                # главный цикл прошивки адаптера не крутится или его журнал никем не читается — приложение глухо к приборке;
                # процесс запускается заново, приложение переподключается и присылает своё состояние само
                self.revived = time.time()
                self.note("!! прошивка адаптера молчит %d с — процесс перезапущен" % silent)
                self.adapter.start()

    def stand_busy(self):
        """К какому-нибудь порту виртуального адаптера подключено приложение: эмулятор не засыпает за ненадобностью."""
        return bool(self.adapter and any(self.adapter.peers.values()))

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
            self.command(("pause", False))

    def start(self):
        for old in (self.commands, self.snaps, self.logq, self.busq):
            if old is not None:
                old.cancel_join_thread()          # поток-кормилец прежней очереди может навсегда застрять в записи: на выходе его ждать нельзя
        self.commands = multiprocessing.Queue()
        self.snaps = multiprocessing.Queue()
        self.logq = multiprocessing.Queue()
        self.busq = multiprocessing.Queue()              # каждый кадр шины — виртуальному адаптеру (см. bus_thread)
        self.proc = multiprocessing.get_context("spawn").Process(
            target=worker_entry, args=(STATE_DIR, self.commands, self.snaps, self.logq, self.settings, self.busq), daemon=True)
        self.proc.start()
        self.error = None
        with self.lock:
            self.log.clear()
            self.log_seq = 0
            self.latest = None
            self.beat = time.time()

    def note(self, text):
        self.add_log(text)

    def add_log(self, text):
        """Строка в журнал — и ответ ждущему GET /api/peek. Страница считает строки от очистки журнала, а deque держит лишь
        последние 400: когда он полон, номер строки и индекс в deque расходятся, и страница оставалась без новых строк."""
        with self.lock:
            self.log.append(text)
            self.log_seq += 1
            self.deliver(text)

    def deliver(self, text):
        """Строку — ждущим ответов (/api/peek, /api/bus), чей префикс совпал. Под self.lock."""
        woken = [w for w in self.peek_waiters if text.startswith(w["prefix"])]
        self.peek_waiters = [w for w in self.peek_waiters if w not in woken]
        for waiter in woken:
            waiter["text"] = text
            waiter["event"].set()

    def live(self):
        """Шина идёт: эмулятор не стоит на паузе (кнопкой или из-за отсутствия страницы)."""
        with self.lock:
            return not self.paused and not self.idle

    def start_adapter(self):
        """Виртуальный адаптер — настоящая прошивка convers-plus-adapter, собранная для этой машины (tools/adapter.py).
        Её CAN1 — шина MM-CAN эмулятора: кадры прошивки уходят в шину командой "inject", каждый кадр шины — ей в приёмный
        буфер. Нет репозитория или сборка не удалась — стенд работает без адаптера, о чём сказано в журнале."""
        if self.adapter_port is None:
            return
        try:
            if not adapter.ensure(self.note):
                self.note("адаптер: репозиторий прошивки не найден (%s) — стенд без адаптера; путь к нему задаёт CPSIM_ADAPTER" % adapter.SOURCE)
                self.adapter_port = None
                return
        except Exception as e:                          # текст ошибки компилятора показывают целиком
            self.note("!! адаптер не собрался: %s" % str(e).replace("\n", " | "))
            self.adapter_port = None
            return

        def on_frame(bus, ident, data):
            if self.live() and self.stand_on:           # на паузе шина молчит; без приложения адаптера на шине нет (см. bus_thread)
                self.command(("inject", bus, ident, data))
        self.adapter = adapter.Adapter(self.adapter_port, self.note, on_frame=on_frame, listen_all=self.listen_all,
                                       on_config=self.app_asbuilt)
        self.adapter.start()

    def app_asbuilt(self, nvm, value):
        """Приложение сообщило конфигурацию магнитолы, которую изображает (строки «A<as-built>=<значение>», например
        A187=6 — магнитола с навигацией). В машине as-built кодируется диагностикой, а на стенде эти строки ставят
        выключатели вкладки «Конфигурация» — как если бы их переключили на странице; as-built без своего выключателя
        прошивка получает напрямую."""
        names = []
        for name, spec in scenario.SIGNALS.items():
            if not scenario.is_asbuilt(spec) or spec.get("nvm", spec.get("asbuilt")) != nvm:
                continue
            if "bit" in spec:
                state = bool(value & spec["bit"])
            else:
                state = next((key for key, mapped in spec["values"].items() if mapped == value), None)
                if state is None and value == spec["factory"]:
                    state = False                             # заводское значение — выключатель выключен
                if state is None:
                    continue
            names.append((name, state, spec["label"]))
        if not names:
            self.command(("asbuilt", nvm, value))
            self.note("стенд: конфигурация от приложения — as-built %03X = %d" % (nvm, value))
            return
        for name, state, label in names:
            self.settings["signals"][name] = state
            self.command(("signals", {name: state}))
            self.note("стенд: конфигурация от приложения — %s: %s" % (label, "есть" if state else "нет"))

    def bus_thread(self):
        """Кадры шины от процесса эмуляции — адаптеру (он слышит только шину MM-CAN, шину 0). Пока к адаптеру не подключено
        приложение, он не слышит шину и его кадры в шину не попадают: роль ГУ на шине 0 — у эмуляции «Sony», и две «магнитолы»
        не спорят (иначе приборка после включения аудиостороны мечется между их источниками и громкостями)."""
        while True:
            try:
                busq = self.busq                       # после перезапуска процесса это другая очередь
                frame = busq.get(timeout=0.5) if busq is not None else None
            except queue.Empty:
                continue
            if frame is None or not self.live():
                continue
            if self.adapter and self.stand_on:
                self.adapter.bus(*frame)
                # Канал телефона (0x4CE → модуль, ответ 0x4C6): приборка ждёт подтверждение потока на свой первый кадр
                # меньше двадцати миллисекунд, а приложение по Wi-Fi отвечает за двенадцать — девяносто семь, и приборка,
                # не дождавшись, бросает сообщение (27.12.2026). Пока выключатель включён, стенд подтверждает поток сам,
                # сразу за первым кадром; приложение получает и первый кадр, и части как обычно и шлёт своё подтверждение
                # уже поверх. В машине подтверждение шлёт само приложение — по USB оно укладывается (9 мс с эмулятором)
                if self.auto_fc and frame[0] == 0 and frame[1] == 0x4CE and frame[2][:2] in ("10", "11", "12", "13"):
                    self.command(("inject", 0, 0x4C6, "30 08 00 00 00 00 00 00"))
                    self.note("стенд: подтверждение потока на канал телефона (%s)" % frame[2])

    def adapter_watch(self):
        """Исходники прошивки изменились — пересобрать и перезапустить адаптер (проверка раз в две секунды)."""
        seen = None
        while True:
            time.sleep(2)
            if self.adapter_port is None or not adapter.available():
                continue
            try:
                now = adapter.fingerprint()
            except OSError:
                continue
            if now == seen:
                continue
            seen = now
            if self.adapter and self.adapter.fingerprint != now:
                self.adapter.rebuild()

    def stop_emulation(self):
        if self.proc and self.proc.is_alive():
            if self.command(("quit",)):
                self.proc.join(timeout=5)
            else:                                   # очередь переполнена: процесс не забирает команды, ждать нечего
                self.note("!! эмулятор не забирал команды — завершён принудительно")
                time.sleep(0.2)
            if self.proc.is_alive():
                self.proc.terminate()
                self.proc.join(timeout=3)

    def stop(self):
        if self.adapter:
            self.adapter.stop()
        self.stop_emulation()
        for q in (self.commands, self.snaps, self.logq, self.busq):
            if q is not None:
                q.cancel_join_thread()            # иначе на выходе Python ждёт потоков-кормильцев, а застрявший в записи не заканчивается

    def restart(self):
        with self.restart_lock:
            self.stop_emulation()                        # адаптер не трогаем: у настоящего прибора перезапуск приборки его не сбрасывает,
            with self.lock:                              # иначе приложение на стенде теряло связь и уже не переподключалось
                self.paused = False
            self.start()
            self.command(("rate", self.rate))
            if self.stand_on:                             # процесс эмуляции начал с эмуляцией «Sony» — вернуть роль ГУ приложению
                self.command(("sony", False))
                self.command(("signals", {"optAudio": self.settings["signals"].get("optAudio", 1) or 1}))   # аудиосторона — вариант страницы

    def drain(self):
        while True:
            try:
                text = self.logq.get(timeout=0.2)           # с таймаутом: после перезапуска self.logq — другая очередь
            except queue.Empty:
                text = None
            if text is None:
                time.sleep(0.05)
                continue
            if text.startswith("КАДРЫ "):                  # ответ GET /api/bus: тысяч кадров строкой — только ждущему скрипту, странице в журнале она не нужна
                with self.lock:
                    self.deliver(text)
                continue
            self.add_log(text)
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


def worker_entry(state_dir, commands, snaps, logq, settings, busq):
    import importlib
    import emu_worker
    importlib.reload(emu_worker)
    emu_worker.worker(state_dir, commands, snaps, logq, settings, busq=busq)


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
                    "build": BUILD, "idle": idle, "viewers": viewers, "lost": shared.commands_lost,
                    "fb": base64.b64encode(s["fb"]).decode("ascii"),
                    "pal": base64.b64encode(s["pal"]).decode("ascii"),     # килобайт: страница всегда с актуальной палитрой
                    "lamps": [n in lit for n in range(len(scenario.TELLTALES))],
                    "needles": s["needles"], "odo": s.get("odo"), "state": s["state"], "display": s["display"], "keys": s.get("keys", []),
                    "language": s.get("language"), "palette": s.get("palette"),
                    "clock": s.get("clock"), "clock_state": s.get("clock_state"),     # YY MO DD HH MM SS из кадра 080 и состояние показа часов
                    "pin_at": s.get("pin_at", -1),                     # виртуальное время последнего импульса светодиода сигнализации, −1 — не было
                    "buzzer": s.get("buzzer"),                         # звонок: {"on", "hz", "duty", "slot"} — выход ШИМ на ножке PA7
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
                    total = shared.log_seq               # номер, который получит следующая строка
                first = total - len(lines)                # номер самой старой строки, ещё лежащей в журнале
                if since > total:
                    self._json({"reset": True, "lines": lines[-40:]})
                else:
                    self._json({"lines": lines[max(0, since - first):][-60:]})
            elif path == "/api/peek":                   # байты ОЗУ прошивки сразу: /api/peek?addr=4000A328&len=8 — для скриптов; страница читает их из журнала
                addr, count = 0, 1
                if "?" in self.path:
                    try:
                        query = dict(part.split("=", 1) for part in self.path.split("?", 1)[1].split("&") if "=" in part)
                        addr, count = int(query.get("addr", "0"), 16), int(query.get("len", "1"))
                    except ValueError:
                        self._send("bad addr or len", "text/plain", 400)
                        return
                waiter = {"prefix": "ОЗУ %08X:" % addr, "text": None, "event": threading.Event()}
                with shared.lock:
                    shared.peek_waiters.append(waiter)
                queued = shared.command(("peek", addr, count))
                waiter["event"].wait(3.0)
                with shared.lock:
                    shared.peek_waiters = [w for w in shared.peek_waiters if w is not waiter]
                if not waiter["text"]:
                    self._send("the emulation did not answer", "text/plain", 504 if queued else 503)
                    return
                try:
                    data = [int(x, 16) for x in waiter["text"].split(":", 1)[1].split()]
                except ValueError:                       # «не читается (…)»
                    self._send(waiter["text"], "text/plain", 500)
                    return
                self._json({"addr": "%08X" % addr, "bytes": data})
            elif path == "/api/bus":                    # последние кадры шины сразу: /api/bus?limit=400 или /api/bus?id=1F3&limit=50 — для скриптов, журнал не трогает
                ident, limit = None, 100
                if "?" in self.path:
                    try:
                        query = dict(part.split("=", 1) for part in self.path.split("?", 1)[1].split("&") if "=" in part)
                        ident = None if "id" not in query else int(query["id"], 16)
                        limit = int(query.get("limit", "100"))
                    except ValueError:
                        self._send("bad id or limit", "text/plain", 400)
                        return
                waiter = {"prefix": "КАДРЫ ", "text": None, "event": threading.Event()}
                with shared.lock:
                    shared.peek_waiters.append(waiter)
                queued = shared.command(("bus", ident, limit))
                waiter["event"].wait(3.0)
                with shared.lock:
                    shared.peek_waiters = [w for w in shared.peek_waiters if w is not waiter]
                if not waiter["text"]:
                    self._send("the emulation did not answer", "text/plain", 504 if queued else 503)
                    return
                self._send(waiter["text"].split(" ", 1)[1], "application/json; charset=utf-8")   # строку работника — как есть
            elif path == "/api/adapter":                  # виртуальный адаптер: сборка, порты, кто подключён, обмен
                since = 0
                if "?" in self.path:
                    try:
                        since = int(self.path.split("since=", 1)[1].split("&", 1)[0])
                    except (ValueError, IndexError):
                        since = 0
                ad = shared.adapter
                if ad is None:
                    state = {"source": os.path.relpath(adapter.SOURCE, adapter.ROOT) if adapter.available() else None, "running": False,
                             "ports": {}, "peers": {}, "counts": {}, "open": shared.listen_all}
                    self._json({"total": 0, "lines": [], "state": state})
                else:
                    total, reset, lines = ad.lines_since(since)
                    state = dict(ad.state(), open=shared.listen_all)   # стенд открыт для сети (--host=0.0.0.0)
                    self._json({"total": total, "reset": reset, "lines": lines, "state": state})
            elif path == "/api/threads":                # что делает каждый поток сервера: когда стенд «встал», видно, кто на чём
                frames = sys._current_frames()
                threads = []
                for thread in threading.enumerate():
                    frame = frames.get(thread.ident)
                    stack = traceback.extract_stack(frame)[-10:] if frame is not None else []
                    threads.append({"name": thread.name, "stack": ["%s:%d %s" % (f.filename.rsplit("/", 1)[-1], f.lineno, f.name)
                                                                   for f in stack]})
                self._json({"threads": threads})
            elif path == "/api/settings":               # что страница прислала: язык, палитра, переключатели и ползунки
                self._json(shared.settings)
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
            elif body.get("adapter") == "rebuild" and shared.adapter:
                shared.adapter.rebuild()                # пересобрать прошивку адаптера из её исходников и перезапустить
            elif body.get("mute") is not None and shared.adapter:   # {"mute": ["1E6", "2E3"]} — кадры прошивки с этими id в шину не идут
                shared.adapter.mute(body["mute"])
            elif body.get("auto_fc") is not None:         # {"auto_fc": false} — стенд не подтверждает поток за приложение на канале телефона
                shared.auto_fc = bool(body["auto_fc"])
                shared.note("стенд: подтверждение потока на канале телефона — %s" % ("стенд шлёт сам" if shared.auto_fc else "только приложение"))
            elif body.get("poke"):                       # {"poke": ["40000187", "06 1F"]} — записать байты в ОЗУ прошивки (опыты)
                where = body["poke"]
                try:
                    data = bytes(int(x, 16) for x in str(where[1]).split())
                except ValueError:                     # например, «0101» одним словом — значение 257 в байт не лезет
                    self.note("!! poke: значение пишется байтами через пробел («%s»)" % where[1])
                    data = b""
                if data:
                    shared.command(("poke", int(where[0], 16) if isinstance(where[0], str) else int(where[0]), data))
            elif body.get("testmode"):                     # перезапустить прошивку в инженерный режим (OK удержана при включении зажигания)
                shared.settings["testmode"] = True
                shared.restart()
                shared.settings["testmode"] = False        # следующие перезапуски — обычные
            elif "rate" in body:
                rate = float(body["rate"])
                shared.rate = rate
                shared.command(("rate", rate))
            elif body.get("pause") == "toggle":
                shared.paused = not shared.paused
                shared.command(("pause", shared.paused))
            elif "pause" in body:
                shared.paused = bool(body["pause"])
                shared.command(("pause", shared.paused))
            elif body.get("vehicle") is not None:             # обороты, скорость, ОЖ, топливо: кадры 078, 084, 260, 08B
                shared.settings["vehicle"] = {k: v for k, v in body["vehicle"].items() if k in DEFAULT_SETTINGS["vehicle"]}
                shared.command(("vehicle", shared.settings["vehicle"]))
            elif body.get("signals") is not None:              # переключатели «что происходит в машине»: {"signals": {имя: состояние}}
                known = {k: v for k, v in body["signals"].items() if k in scenario.SIGNALS}
                cur = shared.settings["signals"]
                if known.get("lowBeam") is False and cur.get("highBeam"):          # дальний горит только вместе с ближним —
                    known["highBeam"] = False                                    # как в машине: свет выключили — погасли оба
                if known.get("highBeam") and not (known.get("lowBeam") if "lowBeam" in known else cur.get("lowBeam")):
                    known["lowBeam"] = True
                shared.settings["signals"].update(known)
                if shared.with_audio(known) is not known:
                    shared.note("стенд: «Аудиоблок» не выключается, пока подключено приложение — оно и есть магнитола")
                shared.command(("signals", shared.with_audio(known)))
            elif body.get("media"):                       # кнопка мультимедиа: {"media": "VOL_UP"|"VOL_DOWN"|"TRACK_PREV"|"TRACK_NEXT"|"MODE"}
                name = str(body["media"])
                if name not in MEDIA:
                    self._send("unknown media key", "text/plain", 400)
                    return
                with shared.lock:
                    shared.media.append((time.time(), name))
                    if shared.adapter:
                        shared.adapter.key(name)                  # и в прошивку адаптера: событие KEY протокола v2 — приложению
                    shared.log.append("мультимедиа → магнитола: " + MEDIA[name])
                    shared.log_seq += 1
            elif body.get("key") is not None:                 # кнопка: {"key": "UP"|"DOWN"|"LEFT"|"RIGHT"|"OK", "down": true|false}
                name = str(body["key"]).upper()
                if name in scenario.KEY_LADDER or name == "OK":
                    shared.command(("key", name, bool(body.get("down"))))
            elif body.get("inject"):                      # {"inject": {"bus": 0, "id": "4C6", "data": "21 01 …"}} — один кадр на шину сейчас (для скриптов: части сообщения ISO-TP по одному)
                spec = body["inject"]
                shared.command(("inject", int(spec.get("bus", 0)), int(spec["id"], 16), spec["data"]))
            elif body.get("inject_seq"):                  # {"inject_seq": {"bus": 0, "id": "4C6", "frames": ["10 …", "21 …"], "gap": 0.02}} — кадры подряд с паузей: многокадровое сообщение ISO-TP
                spec = body["inject_seq"]                 # от имени модуля (приёмник приборки ждёт каждый следующий кадр не дольше 8 тиков — по одному кадру через HTTP не успеть)
                bus, ident, gap = int(spec.get("bus", 0)), int(spec["id"], 16), float(spec.get("gap", 0.02))
                for i, data in enumerate(spec["frames"]):
                    if i:
                        time.sleep(gap)
                    shared.command(("inject", bus, ident, data))
            elif body.get("frame"):
                bus, ident, data = body["frame"]["bus"], int(body["frame"]["id"], 16), body["frame"]["data"]
                shared.command(("frame", bus, ident, data, float(body["frame"].get("period", 100))))
            elif body.get("adc") is not None:
                shared.command(("adc", int(body["adc"][0]), int(body["adc"][1])))
            elif body.get("trace") is not None:                 # последние кадры шины: {"trace": 40} или {"trace": ["4C1", 40]} — в журнал (/api/log)
                want = body["trace"]
                ident, count = (None, want) if not isinstance(want, list) else (int(want[0], 16) if isinstance(want[0], str) else want[0], want[1])
                shared.command(("trace", ident, count))
            elif body.get("peek"):                           # байты ОЗУ прошивки: {"peek": ["4000A328", 8]} — ответ в журнале (/api/log)
                where = body["peek"]
                shared.command(("peek", int(where[0], 16) if isinstance(where[0], str) else int(where[0]), int(where[1])))
            elif body.get("language") is not None:              # язык приборки: код 0…10 по таблице имён прошивки
                language = int(body["language"])
                if not 0 <= language < len(scenario.LANGUAGES):
                    self._send("unknown language", "text/plain", 400)
                    return
                shared.settings["language"] = language
                shared.command(("language", language))
            elif body.get("palette") is not None:               # [режим 0…2, яркость 0/1]
                mode, bright = int(body["palette"][0]), 1 if int(body["palette"][1]) else 0
                if not 0 <= mode <= 2:
                    self._send("unknown palette mode", "text/plain", 400)
                    return
                shared.settings["palette"] = [mode, bright]
                shared.command(("palette", mode, bright))
            if not shared.paused:                   # emulation is running: snapshots will keep coming, the watchdog starts anew
                shared.beat = time.time()
            self._json({"ok": True})

    return Handler


def lan_addresses():
    """Адреса этого компьютера в локальной сети — подсказка для --host=0.0.0.0: какой адрес вводить в приложении на телефоне."""
    out = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 9))                  # UDP: пакет не уходит, ядро лишь выбирает маршрут
        out.append(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if not ip.startswith("127.") and ip not in out:
                out.append(ip)
    except OSError:
        pass
    return out


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    port = int(args[0]) if args else 8765

    def option(name, default):
        for a in sys.argv[1:]:
            if a.startswith(name + "="):
                return a.split("=", 1)[1]
        return default
    shared = Shared()
    missing = [name for name in ("1122-preFL-main.bin", "1122-preFL-flash.bin") if not os.path.exists(os.path.join(scenario.FIRMWARE, name))]
    if missing:
        # Без образов прошивки эмулятору нечего исполнять: сказать об этом по-человечески — в консоль и в журнал
        print("ОБРАЗЫ ПРОШИВКИ НЕ НАЙДЕНЫ: %s — положите их в %s (откуда взять: firmware/README.md)" % (
            ", ".join(missing), scenario.FIRMWARE), flush=True)
    shared.adapter_port = None if "--no-adapter" in sys.argv else int(option("--adapter-port", DEFAULT_ADAPTER_PORT))
    shared.host = option("--host", "127.0.0.1")            # 0.0.0.0 — страница и порты адаптера доступны телефонам из сети
    shared.start()
    if missing:
        shared.note("!! образы прошивки не найдены (%s): положите их в %s — откуда взять, написано в firmware/README.md" % (
            ", ".join(missing), scenario.FIRMWARE))
    shared.start_adapter()
    threading.Thread(target=shared.drain, daemon=True, name="журнал эмулятора").start()
    threading.Thread(target=shared.snap_thread, daemon=True, name="снимки").start()
    threading.Thread(target=shared.watch, daemon=True, name="сторож").start()
    threading.Thread(target=shared.bus_thread, daemon=True, name="шина → адаптер").start()
    threading.Thread(target=shared.adapter_watch, daemon=True, name="исходники адаптера").start()
    server = ThreadingHTTPServer((shared.host, port), make_handler(shared))
    url = "http://%s:%d/" % (shared.host if not shared.listen_all else "127.0.0.1", port)

    def bye(*_):
        shared.stop()                             # EEPROM приборка уже сохранён — дальше можно уходить не дожидаясь никого
        escape = threading.Timer(5.0, lambda: os._exit(0))
        escape.daemon = True                      # если завершение Python застрянет на потоке очереди, через пять секунд выйти жёстко
        escape.start()
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, bye)
    signal.signal(signal.SIGINT, bye)
    print("Convers+ emulator: " + url, flush=True)
    if shared.adapter:
        print("Adapter (firmware of convers-plus-adapter): usb tcp://%d, bluetooth tcp://%d, arduino tcp://%d" % (
            shared.adapter_port, shared.adapter_port + 1, shared.adapter_port + 2), flush=True)
    if shared.listen_all:                                 # какой адрес вводить в приложении на телефоне — подсказка
        print("Listening on all interfaces; from a phone on the same network try: %s" % ", ".join(
            "%s:%d" % (ip, shared.adapter_port) for ip in lan_addresses()), flush=True)
    if "--no-browser" not in sys.argv:
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    finally:
        shared.stop()


if __name__ == "__main__":
    main()
