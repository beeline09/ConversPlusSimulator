"""Виртуальный адаптер: настоящая прошивка convers-plus-adapter, собранная для этой машины, работает в реальном
времени рядом с эмулятором приборки — «боевой стенд» без платы.

    python3 -I tools/adapter.py            собрать и напечатать отпечаток исходников

Прошивка лежит рядом (../convers-plus-adapter; другой путь — CPSIM_ADAPTER). Её исходники компилируются cc
как есть: main.c целиком включается в tools/adapter/main_glue.c, из него вырезаются три авторских куска (USER CODE
Init, 2 и 3 — инициализация и тело бесконечного цикла), остальные .c — воркеры. Вместо HAL ST — подмена из
tools/adapter/ (та же, что в fw-sim, но с настоящим временем, сокетами вместо USB/UART и мостом с эмулятором по трубам):

    build/adapter/adapter_sim <usb> <bt> <u2> [all]      usb — приложение, bt — «Bluetooth» (USART1), u2 — Arduino (USART2)

Двоичный файл — build/adapter/adapter_sim, отпечаток исходников — build/adapter/fingerprint: Class Adapter следит
за отпечатком и, когда он меняется, пересобирает прошивку и перезапускает процесс.
"""
import collections
import hashlib
import re
import os
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DEFAULT_SOURCE = os.path.join(os.path.dirname(ROOT), "convers-plus-adapter")   # репозиторий прошивки рядом
SOURCE = os.environ.get("CPSIM_ADAPTER") or DEFAULT_SOURCE
BUILD = os.path.join(ROOT, "build", "adapter")
EXE = os.path.join(BUILD, "adapter_sim")
STAND = os.path.join(HERE, "adapter")                  # подмена HAL и main_glue.c
# Что компилируется из Core/Src прошивки (main.c — через main_glue.c; stm32f4xx_*.c, syscalls, sysmem и system_ —
# библиотека ST, на компьютере их заменяет hal_live.c)
WORKERS = ["message_parser", "codetable", "defs", "radio_worker", "mp3_worker", "navi_worker", "aux_worker", "volumes_worker",
           "reverse_channel", "link_v2"]
CC = os.environ.get("CC", "cc")
CFLAGS = ["-std=gnu11", "-O1", "-w", "-Wno-error=incompatible-pointer-types", "-Wno-error=implicit-function-declaration",
          "-Wno-error=int-conversion", "-fno-common"]


def available():
    """Репозиторий прошивки на месте — стенд можно собрать."""
    return os.path.exists(os.path.join(SOURCE, "Core", "Src", "main.c"))


def sources():
    paths = []
    for sub in ("Core/Src", "Core/Inc"):
        d = os.path.join(SOURCE, sub)
        if os.path.isdir(d):
            paths += [os.path.join(d, n) for n in sorted(os.listdir(d)) if n.endswith((".c", ".h"))]
    paths += [os.path.join(STAND, n) for n in sorted(os.listdir(STAND)) if n.endswith((".c", ".h"))]
    paths.append(os.path.abspath(__file__))
    return paths


def fingerprint():
    """Отпечаток всего, от чего зависит двоичный файл: меняется — пересобираем."""
    h = hashlib.md5()
    for p in sources():
        with open(p, "rb") as f:
            h.update(p.encode("utf-8"))
            h.update(hashlib.md5(f.read()).digest())
    return h.hexdigest()


def cut_main(text):
    """Три куска main.c дословно — то, что автор firmware написал сам (как extract_main.py в fw-sim)."""
    def between(begin, end):
        b = text.index(begin) + len(begin)
        return text[b:text.index(end, b)]
    init_user = between("/* USER CODE BEGIN Init */", "/* USER CODE END Init */")
    init = between("/* USER CODE BEGIN 2 */", "/* USER CODE END 2 */")
    w = "while (1) {"
    b = text.index(w) + len(w)
    body = text[b:text.index("/* USER CODE END 3 */")].rstrip()
    if not body.endswith("}"):
        raise RuntimeError("тело главного цикла main.c не заканчивается закрывающей скобкой")
    return {"main_init_user.inc": init_user, "main_init.inc": init, "main_loop.inc": body[:-1]}


def build(log=print, nice=True):
    """Собрать адаптер; возвращает отпечаток, под который собрано."""
    os.makedirs(BUILD, exist_ok=True)
    with open(os.path.join(SOURCE, "Core", "Src", "main.c"), encoding="utf-8") as f:
        pieces = cut_main(f.read())
    for name, text in pieces.items():
        with open(os.path.join(BUILD, name), "w", encoding="utf-8") as f:
            f.write(text)
    inc = os.path.join(SOURCE, "Core", "Inc")
    objects = []
    units = [("main", STAND + "/main_glue.c", ['-Dmain=firmwareMain', '-DFIRMWARE_MAIN="%s/Core/Src/main.c"' % SOURCE])] + \
            [(w, "%s/Core/Src/%s.c" % (SOURCE, w), []) for w in WORKERS] + [("hal_live", STAND + "/hal_live.c", [])]
    nice_cmd = ["nice", "-n", "10"] if nice else []
    started = time.time()
    for name, path, extra in units:
        obj = os.path.join(BUILD, name + ".o")
        cmd = nice_cmd + [CC] + CFLAGS + ["-I" + STAND, "-I" + BUILD, "-I" + inc] + extra + ["-c", path, "-o", obj]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError("сборка %s: %s" % (name, (r.stderr or r.stdout).strip()[-600:]))
        objects.append(obj)
    r = subprocess.run(nice_cmd + [CC] + objects + ["-lm", "-o", EXE], capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError("сборка: %s" % (r.stderr or r.stdout).strip()[-600:])
    fp = fingerprint()
    with open(os.path.join(BUILD, "fingerprint"), "w") as f:
        f.write(fp + "\n")
    log("прошивка адаптера собрана за %.1f с: %s" % (time.time() - started, os.path.relpath(SOURCE, ROOT)))
    return fp


def ensure(log=print):
    """Двоичный файл соответствует исходникам (иначе собирает). False — репозитория прошивки нет."""
    if not available():
        return False
    mark = os.path.join(BUILD, "fingerprint")
    if not os.path.exists(EXE) or not os.path.exists(mark) or open(mark).read().strip() != fingerprint():
        build(log)
    return True


class Adapter:
    """Процесс прошивки адаптера и его связи с эмулятором. on_frame(шина, id, данные-hex) получает каждый кадр, который
    прошивка передала на CAN1 — шину автомобиля (для эмулятора это шина MM-CAN, шина 0); bus(шина, id, данные) — обратный
    путь: кадры шины уходят в приёмный буфер контроллера прошивки. Кадры CAN2 (сторона магнитолы) только попадают
    в журнал: в стенде на этой шине никого нет."""

    def __init__(self, port, log, on_frame=None, listen_all=False, on_config=None):
        self.port, self.log, self.on_frame = port, log, on_frame          # port — USB; port+1 — «Bluetooth»; port+2 — Arduino
        self.on_config = on_config                                         # (адрес as-built, значение) из строк приложения «A…»
        self.listen_all = listen_all
        self.proc, self.lock, self.mutex = None, threading.Lock(), threading.Lock()   # lock — труба на вход процесса и её остаток, mutex — журнал и счётчики
        self.built, self.fingerprint, self.error = None, None, ""
        self.lines, self.total = collections.deque(maxlen=400), 0         # обмен для страницы: последние строки и их счёт
        self.peers = {"usb": "", "bt": "", "u2": ""}                     # кто подключён к портам
        self.used = False                                               # с последнего запуска к адаптеру подключалось приложение
        self.counts = {"tx": 0, "rx": 0, "drop": 0, "lost": 0}
        self.pending = b""                                              # кадры шины, не поместившиеся в трубу (прошивка перестала читать)
        self.tick = None                                                # когда прошивка последний раз сообщила, что её главный цикл крутится
        self.muted = set()                                             # id кадров прошивки, которые в шину не попадают (см. mute)

    def note(self, text):
        with self.mutex:
            self.total += 1
            self.lines.append((self.total, text))

    def start(self):
        """Запустить процесс того, что собрано в build/adapter (предыдущий — остановить)."""
        self.stop()
        self.built, self.error, self.used = time.time(), "", False
        self.tick = None
        with open(os.path.join(BUILD, "fingerprint")) as f:
            self.fingerprint = f.read().strip()
        self.pending = b""
        self.proc = subprocess.Popen([EXE, str(self.port), str(self.port + 1), str(self.port + 2), "1" if self.listen_all else "0"],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, bufsize=0)
        os.set_blocking(self.proc.stdin.fileno(), False)                # запись в трубу не должна ждать прошивку (см. bus)
        threading.Thread(target=self.reader, daemon=True, name="адаптер → шина").start()
        self.log("адаптер: прошивка запущена (сборка %s), USB — порт %d, Bluetooth — %d, Arduino — %d" % (
            self.fingerprint[:10], self.port, self.port + 1, self.port + 2))

    def rebuild(self):
        """Исходники изменились: собрать и перезапустить. Ошибка сборки — в журнал и на страницу, работает прежняя сборка."""
        try:
            build(self.log)
        except Exception as e:                                   # noqa: BLE001 — текст ошибки компилятора показывают целиком
            self.error = str(e)
            self.log("!! адаптер не пересобрался: %s" % str(e).replace("\n", " | "))
            return False
        self.start()
        return True

    def reset(self):
        """Последнее приложение стенда отключилось: прошивка осталась бы в последнем режиме (радио, навигация) и играла бы
        вторую «магнитолу» рядом с вернувшейся эмуляцией «Sony» — приборка мечется между ними. Запустить прошивку заново, в
        исходном состоянии; переподключившееся приложение само пришлёт своё состояние заново (EmulatorEngine в приложении)."""
        if not self.used:                    # после запуска никто не подключался (адаптер и так только что перезапускался)
            return
        self.log("стенд: приложение отключилось — прошивка адаптера запущена заново")
        self.start()

    def reader(self):
        """stdout процесса: кадры прошивки → шина эмулятора, остальное — в журнал обмена. Здесь ничего не должно
        блокироваться надолго: пока этот поток не читает, труба заполняется, и прошивка (на старом клее) вставала."""
        proc = self.proc
        for raw in proc.stdout:
            line = raw.decode("utf-8", "replace").rstrip("\n")
            try:
                if line == "TICK":                                   # признак жизни главного цикла прошивки, раз в секунду
                    self.tick = time.monotonic()
                    continue
                if line.startswith("TX "):
                    parts = line.split()
                    bus, ident, dlc = int(parts[1]) - 1, int(parts[2], 16), int(parts[3])
                    if bus == 0:                                  # CAN1 — шина автомобиля; CAN2 (сторона ГУ) в стенде пуста
                        self.note("CAN1 → %03X  %s" % (ident, " ".join(parts[4:4 + dlc])))
                        if ident in self.muted:
                            continue
                        with self.mutex:
                            self.counts["tx"] += 1
                        if self.on_frame:
                            self.on_frame(0, ident, " ".join(parts[4:4 + dlc]))
                    continue
                if line.startswith("DROP "):
                    with self.mutex:
                        self.counts["drop"] += 1
                    self.note("без почтового ящика: " + line[5:])
                    continue
                if line.startswith("PEER "):
                    _, name, up, where = line.split(" ", 3)
                    self.peers[name] = where if up == "1" else ""
                    self.used = self.used or up == "1"
                    self.note("порт %s: %s" % (name, "подключился " + where if up == "1" else "отключился"))
                    continue
            except (ValueError, IndexError):
                pass
            #Строка приложения с конфигурацией магнитолы: "A187=6" — как-built адрес и значение (см. appAsbuiltCommand прошивки)
            if self.on_config and line[:2] in ("U<", "B<", "2<"):
                for addr, value in re.findall(r"(?:^|\s)A([0-9A-F]{3})=(\d{1,3})(?![0-9])", line[2:]):
                    self.on_config(int(addr, 16), int(value))
            self.note(line)
        if proc is self.proc:                                     # ушёл сам, а не по команде
            self.note("!! процесс адаптера завершился")

    def key(self, name, down=True):
        """Клавиша «Мультимедиа» страницы (VOL_UP, VOL_DOWN, TRACK_NEXT, TRACK_PREV, MODE) — прошивка передаёт её
        приложению событием KEY протокола v2: в машине эти кнопки идут прямо к магнитолы, не по CAN."""
        codes = {"VOL_UP": 1, "VOL_DOWN": 2, "TRACK_NEXT": 3, "TRACK_PREV": 4, "MODE": 5}
        code = codes.get(name)
        if code is None or not self.proc:
            return
        try:
            with self.lock:
                stdin = self.proc.stdin if self.proc else None
                if stdin is not None:
                    stdin.write(("KEY %d %d\n" % (code, 1 if down else 0)).encode("ascii"))
        except (BlockingIOError, BrokenPipeError, OSError, ValueError):
            pass

    def mute(self, idents):
        """Кадры прошивки с этими id (строки hex) не попадают в шину — для опытов «приложение — магнитола»: пока прошивка
        шлёт свой 1E6 или 2E3, приборка читает то его кадр, то кадр приложения, и состояние мечется. Пустой список — всё
        как было. Живёт до перезапуска сервера (перезапуск самой прошивки не снимает)."""
        self.muted = {int(x, 16) for x in idents}
        self.note("стенд: кадры прошивки в шину не идут: %s" % (", ".join("%03X" % i for i in sorted(self.muted)) or "нет"))

    def bus(self, bus, ident, data_hex):
        """Кадр с шины эмулятора — в приёмный буфер контроллера прошивки (CAN1 = шина MM-CAN, шина 0). Труба на вход
        процесса неблокирующая: пока прошивка не читает stdin (заморожена, зависла), кадры копятся в остатке, не более
        8 КБ — дальше теряются. Блокирующая запись останавливала бы поток шины навсегда, а за ним и эмулятор: его
        очередь «шина → адаптер» некому разбирать."""
        if bus != 0 or not self.proc:
            return
        data = data_hex.split()
        line = ("RX 1 %03X %d %s\n" % (ident, len(data), " ".join(data))).encode("ascii")
        try:
            with self.lock:
                stdin = self.proc.stdin if self.proc else None      # stop() закрывает трубу под тем же замком
                if stdin is None:
                    return
                self.pending += line
                try:
                    self.pending = self.pending[stdin.write(self.pending):]   # FileIO пишет сколько поместится и возвращает число
                except BlockingIOError:
                    pass
                if len(self.pending) > 8192:
                    self.pending = b""
                    with self.mutex:
                        self.counts["lost"] += 1
                    self.note("!! прошивка адаптера не читает шину — кадры потеряны")
            with self.mutex:
                self.counts["rx"] += 1
        except (BrokenPipeError, OSError, ValueError):
            pass

    def stop(self):
        proc, self.proc = self.proc, None
        if proc:
            try:
                with self.lock:
                    try:
                        proc.stdin.write(self.pending + b"QUIT\n")  # труба неблокирующая: не поместилось — процесс не читает, его закроет EOF
                    finally:
                        proc.stdin.close()
            except (OSError, ValueError):
                pass
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        self.peers = {k: "" for k in self.peers}
        self.pending = b""

    def lines_since(self, since):
        """Строки обмена после номера since: (счёт, сброс?, строки). Сброс — сервер перезапустили, счёт пошёл заново."""
        with self.mutex:
            items, total = list(self.lines), self.total
        if since > total:
            return total, True, [text for _, text in items[-40:]]
        return total, False, [text for n, text in items if n > since]

    def silent(self):
        """Сколько секунд главный цикл прошивки не сообщал о себе (None — ещё ни разу или процесса нет)."""
        if self.proc is None or self.tick is None:
            return None
        return round(time.monotonic() - self.tick, 1)

    def state(self):
        """Для страницы: сборка, кто подключён, счётчики."""
        return {"built": self.built, "fingerprint": (self.fingerprint or "")[:10], "running": bool(self.proc and self.proc.poll() is None),
                "error": self.error, "ports": {"usb": self.port, "bt": self.port + 1, "u2": self.port + 2}, "peers": dict(self.peers),
                "counts": dict(self.counts), "silent": self.silent(),
                "source": os.path.relpath(SOURCE, ROOT) if available() else None}


if __name__ == "__main__":
    print("fingerprint", ensure())
