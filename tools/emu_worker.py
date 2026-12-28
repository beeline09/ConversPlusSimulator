"""Процесс эмуляции для окна/веб-страницы: прошивка под Unicorn в отдельном интерпретаторе.

    cmds = multiprocessing.Queue(); snaps = multiprocessing.Queue(); log = multiprocessing.Queue()
    p = multiprocessing.get_context("spawn").Process(target=worker, args=(state_dir, cmds, snaps, log), daemon=True)

Команды (кортежи): ("quit",), ("rate", x), ("pause", bool), ("frame", шина, id, данные-hex, период_мс) — кадр расписания
(повтор команды с тем же id меняет данные существующего кадра), ("drop", шина, id), ("adc", канал, значение),
("language", код 0…10), ("palette", режим 0…2, яркость 0/1), ("vehicle", {rpm, speed, temp, fuel}) — обороты, скорость,
температура ОЖ и уровень топлива в % (кадры 078, 084, 260, 08B), ("signals", {имя: состояние}) — переключатели «что происходит
в машине» (scenario.SIGNALS: поля тех же кадров), ("key", имя, нажата) — кнопка UP/DOWN/LEFT/RIGHT/OK,
("inject", шина, id, данные-hex) — одиночный кадр виртуального адаптера: в шину сразу, без расписания.
("sony", bool) — эмуляция штатной ГУ на шине 0 (снимается, пока к адаптеру подключено приложение — роль ГУ играет оно).
Снимки — сценарий.snapshot(): кадр дисплея, палитра, лампы, стрелки, состояние; между прогонами по 40 мс виртуального времени.

busq — очередь в обратную сторону: каждый кадр шины (прошивки и узлов расписания) уходит туда строкой
(шина, id, данные-hex) — так шину слышит виртуальный адаптер (tools/adapter.py), кадры которого приходят командой "inject".

settings — начальное состояние пользователя ({"language": код, "palette": [режим, яркость], "vehicle": {...}, "signals": {...}}
или None): применяются, когда приложение прошивки уже работает, и повторяются после каждого перезапуска процесса.
"testmode": True — стартовать в инженерный режим (кнопка «Тестовый режим»: OK удержана при включении зажигания).

Кадры MS-CAN с сигналами держит scenario.SignalLayer в два слоя: базовые байты (запись стенда, engine_frames, кадр из
команды frame) и поверх них — состояния переключателей. Так ползунок топлива и выключатель «нет заряда» не затирают друг
друга в одном кадре 08B, а поворотники мигают: их кадр пересчитывается при каждой отправке по такту слоя.
"""
import collections
import json
import os
import queue
import time
import traceback

import scenario

VEHICLE_DEFAULT = {"rpm": 850, "speed": 0, "temp": 96, "fuel": 100}          # топливо — % бака
NICE = int(os.environ.get("CPSIM_NICE", "10"))     # эмуляция в реальном времени занимает ядро: процесс уступает работе пользователя
CHUNK_MS, STEPS = 40, 5                             # квант между снимками 40 мс; команды забираются каждые 8 мс — кадр адаптера
                                                    # не ждёт весь квант: по пути «приборка → адаптер → приложение → адаптер → приборка»
                                                    # задержка складывается на каждой пересылке


class _Quit(BaseException):
    """Команда quit: не исключение — обычный выход с сохранением EEPROM."""


TRACE_MAX = 8000                                            # кадров шины в кольце трассировки (≈ 20 с обеих шин)
TRACE_JOURNAL = 200                                         # максимум кадров в одной строке журнала: страница журнала от строк в тысячи кадров вставала


def bus_tail(trace, want, count):
    """Хвост кольца трассировки (кадры [мс, шина, id, данные]) одной JSON-строкой: столько последних кадров, с id — только с ним.
    С id сначала отбор и лишь потом хвост: иначе редкий id не попадал в окно."""
    count = max(1, min(int(count), TRACE_MAX))
    picked = list(trace) if want is None else [f for f in trace if f[2] == want]
    return json.dumps([[ms, bus, ident, " ".join("%02X" % b for b in data)] for ms, bus, ident, data in picked[-count:]])


def worker(state_dir, commands, snapshots, log, settings=None, busq=None):
    try:
        try:
            try:
                os.nice(NICE)
            except OSError:
                pass
            settings = settings or {}
            vehicle = dict(VEHICLE_DEFAULT, **{k: v for k, v in (settings.get("vehicle") or {}).items() if k in VEHICLE_DEFAULT})
            signals = dict(scenario.SIGNAL_DEFAULTS, **{k: v for k, v in (settings.get("signals") or {}).items() if k in scenario.SIGNALS})
            if state_dir and os.path.exists(os.path.join(state_dir, "eeprom.bin")):
                settings = dict(settings, language=None)             # язык хранит EEPROM — его задаёт меню приборки; наш только для заводской
            c = scenario.build(state_dir=state_dir)
            scenario.start(c, settings=settings, vehicle=vehicle, signals=signals)
            scenario.apply_asbuilt_signals(c, signals)         # опции машины, выбранные на странице (as-built)
            trace = collections.deque(maxlen=TRACE_MAX)  # последние кадры шины с временем — для разбора протоколов (команда "trace")
            if busq is not None:
                def on_bus(bus, ident, data, _q=busq, _t=trace, _c=c):
                    _q.put((bus, ident, " ".join("%02X" % b for b in data)))
                    _t.append((_c.now_ms, bus, ident, data))
                c.on_bus = on_bus
                c.on_bus_tx = lambda bus, ident, data, _t=trace, _c=c: _t.append((_c.now_ms, bus, ident, data))
            layer = c.scenario["layer"]                # кадры с сигналами: базовые байты + поля выключателей (+ такт мигания)
            boot = []                                  # [(виртуальное время мс, действие)] — вход в инженерный режим
            if settings.get("testmode"):
                def power(mode):                       # режим питания на время входа — кадр 048 целиком, без полей сигналов
                    layer.fixed[scenario.POWER_FRAME] = scenario.power_frame(mode)
                boot = [(2300, lambda: scenario.key(c, "OK", True)), (2500, lambda: power(0x27)),
                        (6000, lambda: scenario.key(c, "OK", False)), (6100, lambda: layer.fixed.pop(scenario.POWER_FRAME, None))]
                power(0x04)                            # зажигание: класс питания 1, двигатель не запущен
                c.log("инженерный режим: OK нажата при включении зажигания — через 3,2 с после включения приборка войдёт в TEST")

            rate, paused, seen = 1.0, False, 0

            def drain():
                """Забрать всё, что накопилось в очереди команд. True — кнопку нажали: она должна продержаться квант эмуляции."""
                nonlocal rate, paused, vehicle
                while True:
                    try:
                        cmd = commands.get_nowait()
                    except queue.Empty:
                        return False
                    if cmd[0] == "quit":
                        raise _Quit()
                    if cmd[0] == "rate":
                        rate = cmd[1]
                    elif cmd[0] == "pause":
                        paused = cmd[1]
                    elif cmd[0] == "frame":
                        bus, ident, data, period = cmd[1], cmd[2], cmd[3], cmd[4]
                        if not data or period <= 0:               # пустые данные или период 0 — убрать кадр из расписания
                            c.schedules = [s for s in c.schedules if not (s[0] == bus and s[1] == ident)]
                            layer.bases.pop(ident, None)
                            continue
                        if bus == 1 and ident in scenario.SIGNAL_FRAMES:
                            layer.push(c, ident, data, period)         # базовый кадр; поля сигналов останутся поверх
                            continue
                        for s in c.schedules:                     # уже есть такой кадр — меняем данные и период
                            if s[0] == bus and s[1] == ident:
                                s[2], s[3] = data, period
                                break
                        else:
                            c.every(bus, ident, data, period, phase_ms=0)
                    elif cmd[0] == "inject":                      # кадр виртуального адаптера: в шину сейчас
                        c.can_send(cmd[1], cmd[2], cmd[3], source="adapter")
                    elif cmd[0] == "sony":                        # роль ГУ на шине 0: эмуляция «Sony» или приложение стенда
                        scenario.set_sony(c, cmd[1])
                    elif cmd[0] == "drop":
                        c.schedules = [s for s in c.schedules if not (s[0] == cmd[1] and s[1] == cmd[2])]
                        layer.bases.pop(cmd[2], None)
                    elif cmd[0] == "adc":
                        c.adc_inputs[cmd[1]] = cmd[2]
                    elif cmd[0] == "trace":                      # последние кадры шины: ("trace", id или None, сколько) — строкой в журнал, недлинной
                        log.put("ШИНА " + bus_tail(trace, cmd[1], min(int(cmd[2]), TRACE_JOURNAL)))
                    elif cmd[0] == "bus":                        # то же для скриптов: ("bus", id или None, сколько) — строка уходит только ждущему GET /api/bus
                        log.put("КАДРЫ " + bus_tail(trace, cmd[1], min(int(cmd[2]), TRACE_MAX)))
                    elif cmd[0] == "peek":                      # байты ОЗУ прошивки для разбора протокола: ответ — строкой в журнал
                        addr, count = cmd[1], max(1, min(int(cmd[2]), 256))
                        try:                                      # неверный адрес не должен останавливать эмуляцию
                            log.put("ОЗУ %08X: %s" % (addr, " ".join("%02X" % c.u8(addr + i) for i in range(count))))
                        except Exception as error:
                            log.put("ОЗУ %08X: не читается (%s)" % (addr, error))
                    elif cmd[0] == "asbuilt":                   # as-built без выключателя на странице: от приложения — в прошивку и EEPROM
                        scenario.set_asbuilt(c, {cmd[1]: cmd[2]})
                        c.i2c.eeprom[cmd[1] - 0x24] = cmd[2]
                    elif cmd[0] == "poke":                      # записать байты в ОЗУ прошивки — только для опытов
                        c.uc.mem_write(cmd[1], bytes(cmd[2]))
                    elif cmd[0] == "language":
                        scenario.set_language(c, cmd[1])
                    elif cmd[0] == "palette":
                        scenario.set_palette(c, cmd[1], cmd[2])
                    elif cmd[0] == "vehicle":
                        v = dict(vehicle, **{k: v for k, v in cmd[1].items() if k in VEHICLE_DEFAULT})
                        if v["fuel"] != vehicle["fuel"]:           # фильтр топлива в прошивке ползёт ≈0,25 %/с — ставим сразу
                            scenario.set_fuel_level(c, v["fuel"])
                        vehicle = v
                        layer.set_vehicle(c, v)             # обороты — ноль, если двигатель заглушен выключателем
                    elif cmd[0] == "signals":
                        layer.update(c, cmd[1])
                    elif cmd[0] == "key":
                        scenario.key(c, cmd[1], cmd[2])
                    if cmd[0] == "key" and cmd[2]:                 # нажатие должно продержаться хотя бы квант эмуляции
                        return True

            saved, saveAt = bytes(c.i2c.eeprom), time.time()

            def save():
                """EEPROM — на диск раз в минуту, когда изменился (одометр, поездки, язык, настройки меню): прежде его
                теряло любое завершение процесса, кроме штатного quit."""
                nonlocal saved, saveAt
                saveAt = time.time()
                now = bytes(c.i2c.eeprom)
                if now != saved:
                    scenario.save_eeprom(c)
                    saved = now

            wall = time.time()
            while True:
                while boot and c.now_ms >= boot[0][0]:     # действия входа в инженерный режим — по виртуальному времени
                    boot.pop(0)[1]()
                layer.tick(c)
                held = drain()
                if paused:
                    time.sleep(0.05)
                    wall = time.time()
                else:
                    t0 = time.time()
                    for step in range(STEPS):
                        c.wall_deadline = time.time() + 30
                        c.run_ms(CHUNK_MS // STEPS)
                        if c.error:
                            break
                        if held:
                            continue                           # кнопка держится весь квант, как и раньше: команды до его конца не забираем
                        held = drain()
                    if c.error:
                        raise RuntimeError("прошивка остановлена: %s" % c.error)
                    for _, text in c.events[seen:]:
                        log.put(text)
                    seen = len(c.events)
                    if time.time() - saveAt >= 60.0:
                        save()
                    snap = scenario.snapshot(c)
                    snap["emu_speed"] = round(CHUNK_MS / 1000.0 / max(1e-6, time.time() - t0), 2)
                    snap["keys"] = scenario.keys_down(c)
                    snapshots.put(snap)
                    wall += CHUNK_MS / 1000.0 / rate
                    delay = wall - time.time()
                    if delay > 0:
                        time.sleep(min(delay, 0.1))
                    elif delay < -0.5:
                        wall = time.time()                     # отстаём — не навёрстываем рывком
        except _Quit:
            scenario.save_eeprom(c)
    except Exception as e:                                  # процесс не имеет права падать молча
        log.put("!! эмуляция остановлена: %s: %s\n%s" % (type(e).__name__, e, traceback.format_exc()))
