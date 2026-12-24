"""Процесс эмуляции для окна/веб-страницы: прошивка под Unicorn в отдельном интерпретаторе.

    cmds = multiprocessing.Queue(); snaps = multiprocessing.Queue(); log = multiprocessing.Queue()
    p = multiprocessing.get_context("spawn").Process(target=worker, args=(state_dir, cmds, snaps, log), daemon=True)

Команды (кортежи): ("quit",), ("rate", x), ("pause", bool), ("frame", шина, id, данные-hex, период_мс) — кадр расписания
(повтор команды с тем же id меняет данные существующего кадра), ("drop", шина, id), ("adc", канал, значение),
("language", код 0…10), ("palette", режим 0…2, яркость 0/1), ("vehicle", {rpm, speed, temp, fuel}) — обороты, скорость,
температура ОЖ и уровень топлива в % (кадры 078, 084, 260, 08B), ("signals", {имя: состояние}) — переключатели «что происходит
в машине» (scenario.SIGNALS: поля тех же кадров), ("key", имя, нажата) — кнопка UP/DOWN/LEFT/RIGHT/OK.
Снимки — сценарий.snapshot(): кадр дисплея, палитра, лампы, стрелки, состояние; между прогонами по 40 мс виртуального времени.

settings — начальное состояние пользователя ({"language": код, "palette": [режим, яркость], "vehicle": {...}, "signals": {...}}
или None): применяются, когда приложение прошивки уже работает, и повторяются после каждого перезапуска процесса.

Кадры MS-CAN с сигналами хранятся в два слоя: base — байты без полей сигналов (запись стенда, engine_frames, кадр из команды
frame), поверх них apply_signals накладывает состояния переключателей. Так ползунок топлива и выключатель «нет заряда»
не затирают друг друга в одном кадре 08B.
"""
import queue
import time
import traceback

import scenario

VEHICLE_DEFAULT = {"rpm": 850, "speed": 0, "temp": 96, "fuel": 100}          # топливо — % бака


def worker(state_dir, commands, snapshots, log, settings=None):
    try:
        settings = settings or {}
        vehicle = dict(VEHICLE_DEFAULT, **{k: v for k, v in (settings.get("vehicle") or {}).items() if k in VEHICLE_DEFAULT})
        signals = dict(scenario.SIGNAL_DEFAULTS, **{k: v for k, v in (settings.get("signals") or {}).items() if k in scenario.SIGNALS})
        c = scenario.build(state_dir=state_dir)
        scenario.start(c, settings=settings, vehicle=vehicle, signals=signals)
        base = dict(scenario.IGNITION)
        base.update(scenario.engine_frames(vehicle["rpm"], vehicle["speed"], vehicle["temp"], vehicle["fuel"]))

        def push(ident, period=100):                     # базовый кадр + поля сигналов → в расписание
            data = scenario.apply_signals(base[ident], ident, signals)
            for s in c.schedules:
                if s[0] == 1 and s[1] == ident:
                    s[2], s[3] = data, period
                    break
            else:
                c.every(1, ident, data, period, phase_ms=0)

        rate, paused, chunk_ms, seen = 1.0, False, 40, 0
        wall = time.time()
        while True:
            while True:
                try:
                    cmd = commands.get_nowait()
                except queue.Empty:
                    break
                if cmd[0] == "quit":
                    scenario.save_eeprom(c)
                    return
                if cmd[0] == "rate":
                    rate = cmd[1]
                elif cmd[0] == "pause":
                    paused = cmd[1]
                elif cmd[0] == "frame":
                    bus, ident, data, period = cmd[1], cmd[2], cmd[3], cmd[4]
                    if bus == 1 and ident in scenario.SIGNAL_FRAMES:
                        base[ident] = data                          # базовый кадр; поля сигналов останутся поверх
                        push(ident, period)
                        continue
                    for s in c.schedules:                     # уже есть такой кадр — меняем данные и период
                        if s[0] == bus and s[1] == ident:
                            s[2], s[3] = data, period
                            break
                    else:
                        c.every(bus, ident, data, period, phase_ms=0)
                elif cmd[0] == "drop":
                    c.schedules = [s for s in c.schedules if not (s[0] == cmd[1] and s[1] == cmd[2])]
                elif cmd[0] == "adc":
                    c.adc_inputs[cmd[1]] = cmd[2]
                elif cmd[0] == "language":
                    scenario.set_language(c, cmd[1])
                elif cmd[0] == "palette":
                    scenario.set_palette(c, cmd[1], cmd[2])
                elif cmd[0] == "vehicle":
                    v = dict(vehicle, **{k: v for k, v in cmd[1].items() if k in VEHICLE_DEFAULT})
                    base.update(scenario.engine_frames(v["rpm"], v["speed"], v["temp"], v["fuel"]))
                    if v["fuel"] != vehicle["fuel"]:           # фильтр топлива в прошивке ползёт ≈0,25 %/с — ставим сразу
                        scenario.set_fuel_level(c, v["fuel"])
                    vehicle = v
                    for ident in (scenario.RPM_FRAME, scenario.SPEED_FRAME, scenario.TEMP_FRAME, scenario.FUEL_FRAME):
                        push(ident)
                elif cmd[0] == "signals":
                    changed = {k: v for k, v in cmd[1].items() if k in scenario.SIGNALS}
                    signals.update(changed)
                    for ident, names in scenario.SIGNAL_FRAMES.items():
                        if any(n in changed for n in names):
                            push(ident)
                elif cmd[0] == "key":
                    scenario.key(c, cmd[1], cmd[2])
                if cmd[0] == "key" and cmd[2]:                 # нажатие должно продержаться хотя бы квант эмуляции
                    break
            if paused:
                time.sleep(0.05)
                wall = time.time()
            else:
                c.wall_deadline = time.time() + 30
                t0 = time.time()
                c.run_ms(chunk_ms)
                if c.error:
                    raise RuntimeError("прошивка остановлена: %s" % c.error)
                for _, text in c.events[seen:]:
                    log.put(text)
                seen = len(c.events)
                snap = scenario.snapshot(c)
                snap["emu_speed"] = round(chunk_ms / 1000.0 / max(1e-6, time.time() - t0), 2)
                snap["keys"] = scenario.keys_down(c)
                snapshots.put(snap)
                wall += chunk_ms / 1000.0 / rate
                delay = wall - time.time()
                if delay > 0:
                    time.sleep(min(delay, 0.1))
                elif delay < -0.5:
                    wall = time.time()                     # отстаём — не навёрстываем рывком
    except Exception as e:                                  # процесс не имеет права падать молча
        log.put("!! эмуляция остановлена: %s: %s\n%s" % (type(e).__name__, e, traceback.format_exc()))
