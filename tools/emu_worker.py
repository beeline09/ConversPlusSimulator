"""Процесс эмуляции для окна/веб-страницы: прошивка под Unicorn в отдельном интерпретаторе.

    cmds = multiprocessing.Queue(); snaps = multiprocessing.Queue(); log = multiprocessing.Queue()
    p = multiprocessing.get_context("spawn").Process(target=worker, args=(state_dir, cmds, snaps, log), daemon=True)

Команды (кортежи): ("quit",), ("rate", x), ("pause", bool), ("frame", шина, id, данные-hex, период_мс) — кадр расписания
(повтор команды с тем же id меняет данные существующего кадра), ("drop", шина, id), ("adc", канал, значение),
("language", код 0…10), ("palette", режим 0…2, яркость 0/1). Снимки — сценарий.snapshot(): кадр дисплея, палитра, лампы,
стрелки, состояние; между прогонами по 40 мс виртуального времени.

settings — начальные настройки пользователя ({"language": код, "palette": [режим, яркость]} или None): применяются, когда
приложение прошивки уже работает, и повторяются после каждого перезапуска процесса.
"""
import queue
import time
import traceback

import scenario


def worker(state_dir, commands, snapshots, log, settings=None):
    try:
        c = scenario.build(state_dir=state_dir)
        scenario.start(c, settings=settings)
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
                snapshots.put(snap)
                wall += chunk_ms / 1000.0 / rate
                delay = wall - time.time()
                if delay > 0:
                    time.sleep(min(delay, 0.1))
                elif delay < -0.5:
                    wall = time.time()                     # отстаём — не навёрстываем рывком
    except Exception as e:                                  # процесс не имеет права падать молча
        log.put("!! эмуляция остановлена: %s: %s\n%s" % (type(e).__name__, e, traceback.format_exc()))
