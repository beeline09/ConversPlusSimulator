"""Сценарий «приборка в машине с включённым зажиганием»: готовый Cluster с входами, расписанием кадров и ярлыками прошивки.

    from scenario import build, start
    c = build(MAIN, FLASH, STATE_DIR)
    start(c)                    # расписание шин + одноразовое принятие самодиагностики + «питание дисплея в норме»
    c.run_ms(1000)

Что здесь принято (и почему — в docs/cluster-fw/14-firmware-emulation-probe.md):
  * вход «зажигание» — бит 5 регистра 0xFC0E8126 всегда единица;
  * АЦП: канал 9 = 640 (напряжение питания в норме: иначе машина держит фазу 0x80), канал 14 = 512 после инициализации
    приложения («питание дисплея в норме»: без этого модуль дисплея не включается), остальные каналы — нейтральные;
  * EEPROM (I²C) хранится в файле state_dir/eeprom.bin: первый запуск прошивает заводские умолчания самой прошивкой
    (регистр +0 == 1), дальше образ читается из файла;
  * самодиагностика FUN_0001cf72 принимается один раз (правка в памяти образа, потом код исходный): без этого главный
    цикл не делает виток инициализации приложения. Настоящие условия (CAN-ok по ComM) в эмуляторе не выполняются;
  * вызов по нулевому указателю не останавливает эмуляцию — страховка: с правильно вырезанным data-flash (cluster.flash_payload)
    таких вызовов нет; раньше их давали дескрипторы картинок, считанные со сдвигом в 9 байт, и экраны теряли фоны и значки;
  * кадры: MS-CAN — «зажигание включено» с журнала стенда (9 кадров каждые 100 мс), MM-CAN — периодика штатной Sony;
  * настройки пользователя (язык, палитра) применяются, когда приложение прошивки уже работает (settings_at после включения
    дисплея) и повторно после каждого перезапуска: язык прошивка сама пишет в EEPROM, палитра — только ОЗУ;
  * топливо и температура: кадры 08B (уровень) и 260 (ОЖ) — их нет в записи стенда, ставятся из engine_frames();
  * кнопки на руле/приборке: четыре направления — делитель на АЦП (канал 7 относительно канала 6), OK — бит 8 порта
    0xFC0E8126 (нажата = 0); на старте ничего не нажато (KEY_PORT хранит 0x0120: зажигание + «OK отпущена»).
"""
import bisect
import collections
import os
import struct
import time

import unicorn
from unicorn import arm_const as A

from cluster import Cluster, Reg, DEFAULT_REGS, function_name

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)                                # корень проекта
FIRMWARE = os.environ.get("CPSIM_FIRMWARE", os.path.join(ROOT, "firmware"))   # образы прошивки: в git их нет
MAIN = os.path.join(FIRMWARE, "1122-preFL-main.bin")
FLASH = os.path.join(FIRMWARE, "1122-preFL-flash.bin")
STATE_DIR = os.path.join(ROOT, "state")                     # EEPROM и другое состояние переживают перезапуск

IGNITION = [                                              # MS-CAN (шина 1), ≈ каждые 100 мс — с записей 2018 года
    (0x040, "FF FF FF FF FF FF FF FF"), (0x048, "1F FF 78 09 27 00 E0 A0"), (0x050, "01 06 1B 46 01 01 11 00"),
    (0x06B, "43 D2 FF FF FF FF FF 00"), (0x078, "00 40 09 78 23 FF 52 3E"), (0x084, "03 00 00 80 00 00 00 00"),
    (0x08B, "00 00 00 30 00 1D 1E FF"), (0x120, "00 00 00 02 01 00 00 00"), (0x220, "FF 00 FF FF 00 00 00 00"),
    (0x260, "00 00 00 00 00 00 07 9C"),                                                     # в записи стенда нет: 96 °C
]
RPM_FRAME, SPEED_FRAME = 0x078, 0x084                  # обороты: b6 | (b5 & 0x1F) << 8; скорость: (b1 << 8) | b2, в 0,01 км/ч
FUEL_FRAME, TEMP_FRAME = 0x08B, 0x260                  # топливо: b6 | (b5 & 3) << 8, 195 = полный … 832 = пустой;
TEMP_BIAS = 60                                           # температура: b7 = °C + 60; действительна при b6.0 = 1 и (b6 >> 1) & 3 ∈ {1, 3}
FUEL_FULL, FUEL_EMPTY = 195, 832                          # сырой уровень топлива: 195 = полный бак, 832 = пустой
FUEL_LEVEL_TABLE = 0x78A5C                                # ROM: сырой уровень → уровень ×256 (формат FUN_305d4, таблица типа 0x4000016E = 0)
FUEL_FILTER = (0x400079F8, 0x400079FC)                    # фильтр топлива: уровень ×2²⁴; ползёт к сырому значению ≈0,25 единицы в секунду


def fuel_raw(fuel):
    """Уровень топлива 0…100 % → сырой уровень кадра 08B."""
    return FUEL_FULL + max(0, min(FUEL_EMPTY - FUEL_FULL, int(round((100 - max(0, min(100, fuel))) * (FUEL_EMPTY - FUEL_FULL) / 100.0))))


def engine_frames(rpm, speed_kmh, temp_c=96, fuel=100):
    """Кадры 078 и 084 (обороты: b6 | (b5 & 0x1F) << 8; скорость: (b1 << 8) | b2 в 0,01 км/ч), 260 (байт 7 = °C + 60,
    признак действительности в байте 6) и 08B (уровень топлива: сырой уровень, младшие 8 бит в b6, два старших — в битах 0…1 b5,
    биты 2…3 b5 = признак действительности). Остальные байты — как в записи стенда."""
    rpm = max(0, min(8191, int(rpm)))
    speed = max(0, min(24900, int(round(speed_kmh * 100))))
    raw = fuel_raw(fuel)
    temp = max(-40, min(195, int(round(temp_c))))
    return {RPM_FRAME: "00 40 09 78 20 %02X %02X 3E" % (0x20 | (rpm >> 8), rpm & 0xFF),
            SPEED_FRAME: "03 %02X %02X 80 00 00 00 00" % ((speed >> 8) & 0xFF, speed & 0xFF),
            TEMP_FRAME: "00 00 00 00 00 00 07 %02X" % (temp + TEMP_BIAS),
            FUEL_FRAME: "00 00 00 30 00 %02X %02X FF" % (0x0C | (raw >> 8), raw & 0xFF)}


def table_value(tab, x):
    """Линейная интерполяция по таблице в формате FUN_305d4: {x_min, x_max, x0, y0, x1, y1, …} из u16."""
    x = max(tab[0], min(tab[1], x))
    pts = list(zip(tab[2::2], tab[3::2]))
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        if x <= x1:
            return y0 if x <= x0 else y0 + (y1 - y0) * (x - x0) // (x1 - x0)
    return pts[-1][1]


def set_fuel_level(c, fuel):
    """Поставить фильтр топлива сразу на уровень fuel (0…100 %). Прошивка сама принимает первое действительное значение
    ≈2 с после старта, а дальше её фильтр ползёт к сырому значению ≈0,25 единицы в секунду — движение ползунка страницы
    было бы незаметно. Уровень считается той же таблицей ROM, что и в прошивке (FUN_32280), и вписывается в обе копии."""
    tab = [int.from_bytes(bytes(c.mem(FUEL_LEVEL_TABLE + 2 * i, 2)), "big") for i in range(104)]
    end = 2
    while end + 2 < len(tab) and tab[end + 2] > tab[end]:       # точки кончаются, когда x перестаёт расти (дальше — следующая таблица)
        end += 2
    level = table_value(tab[:end + 2], fuel_raw(fuel))            # ×256
    for addr in FUEL_FILTER:
        c.uc.mem_write(addr, ((level & 0xFFFF) << 16).to_bytes(4, "big"))
    c.log("фильтр топлива поставлен на %.2f" % (level / 256.0))
SONY = [                                                  # MM-CAN (шина 0): что шлёт штатная ГУ, когда включена
    (0x2E3, "02", 1200), (0x1E6, "80 0C E8 18 00", 1000), (0x2DA, "80 4A 00 26 20", 1100), (0x2DC, "7F 00 00 00 00 00 00 00", 1100),
    (0x2D5, "03 0E 97 94 C0 E6 48", 1000), (0x2D8, "88 12 10", 1000), (0x2D9, "04 8E 77 02 00 00 00 00", 1000),
    (0x2DE, "03 97 94 00 80 00 00 00", 1100), (0x4D0, "22 93 4C 20", 3600), (0x2D0, "14 02 58 81", 1000),
    (0x1E9, "5A 56 45 5A 44 41 20 20", 1000),
]
SONY_SLOW = [(0x201, "00 00 00 00 00 00 00 00", 100), (0x420, "00 00 00 00 00 00 00 00", 100), (0x433, "00 00 00 00 00 00 00 00", 100),
             (0x285, "00 00 00", 100), (0x287, "00 00 00 00 00 00 00 00", 200), (0x289, "00 00 00 00 00 00 00 00", 200),
             (0x295, "00 00 00 00 00 00 00 00", 200), (0x024, "00 00 00 00 00 00 00 00", 200), (0x080, "00 00 00 00 00 00 00 00", 250),
             (0x400, "00 00 00 00 00 00 00 00", 250), (0x405, "00 00 00 00 00 00 00 00", 250), (0x50C, "00 00 00", 200)]

ADC_NEUTRAL = {6: 1000, 7: 470, 9: 640, 10: 600, 11: 512, 12: 100, 13: 512, 15: 600}

# «Что происходит в машине» — переключатели страницы: прошивка видит их как поля кадров MS-CAN. Кадры расписания хранят
# базовые байты (запись стенда, engine_frames), поля сигналов накладываются поверх (apply_signals) — один кадр может нести
# несколько сигналов. toggle — два значения поля (off/on), slider — число: в поле уходит value + bias, обрезанное по разрядности.
SIGNALS = collections.OrderedDict([
    ("turnLeft", {"group": "Поворотники", "label": "Поворотник влево", "kind": "toggle", "frame": 0x048, "byte": 0, "shift": 1, "bits": 2,
                  "off": 3, "on": 1, "tip": "кадр 048, биты 1…2 байта 0: 1 — мигает, 2 — мигает часто (перегоревшая лампа), 3 — выключен"}),
    ("turnRight", {"group": "Поворотники", "label": "Поворотник вправо", "kind": "toggle", "frame": 0x048, "byte": 1, "shift": 0, "bits": 2,
                   "off": 3, "on": 1, "tip": "кадр 048, биты 0…1 байта 1: 1 — мигает, 2 — мигает часто, 3 — выключен"}),
    ("parkingBrake", {"group": "Тормоза", "label": "Стояночный тормоз", "kind": "toggle", "frame": 0x06B, "byte": 5, "shift": 4, "bits": 1,
                      "off": 0, "on": 1, "tip": "расшифровывается: кадр 06B, бит 4 байта 5 участвует, но лампу 4 выключает ещё что-то",
                      "wip": True}),       # wip — на странице выключатель показан, но заблокирован, пока поле не проверено
    ("battery", {"group": "Электро", "label": "Нет заряда (лампа АКБ)", "kind": "toggle", "frame": 0x08B, "byte": 5, "shift": 7, "bits": 1,
                 "off": 0, "on": 1, "tip": "кадр 08B, бит 7 байта 5: на заведённом двигателе лампа 6 горит, пока бит в единице"}),
])
SIGNAL_DEFAULTS = {name: False for name, spec in SIGNALS.items() if spec["kind"] == "toggle"}
SIGNAL_FRAMES = {}                                           # id кадра → имена сигналов, которые в нём лежат
for _name, _spec in SIGNALS.items():
    SIGNAL_FRAMES.setdefault(_spec["frame"], []).append(_name)


def signal_value(spec, state):
    """Состояние переключателя/ползунка страницы → значение поля кадра."""
    if spec["kind"] == "toggle":
        return spec["on"] if state else spec["off"]
    v = int(round(float(state))) + spec.get("bias", 0)
    return max(0, min((1 << spec["bits"]) - 1, v))


def apply_signals(data_hex, ident, signals):
    """Базовый кадр (строка hex) + состояния сигналов → кадр, который уйдёт в шину."""
    data = bytearray.fromhex(data_hex)
    for name in SIGNAL_FRAMES.get(ident, ()):
        spec = SIGNALS[name]
        mask = ((1 << spec["bits"]) - 1) << spec["shift"]
        data[spec["byte"]] = (data[spec["byte"]] & ~mask) | (signal_value(spec, signals.get(name, False)) << spec["shift"])
    return " ".join("%02X" % b for b in data)


def signal_meta():
    """Сигналы для страницы: группы в порядке определения."""
    groups = collections.OrderedDict()
    for name, spec in SIGNALS.items():
        groups.setdefault(spec["group"], []).append(dict(spec, name=name, default=spec.get("default", False) if spec["kind"] == "toggle" else spec["default"]))
    return [{"name": g, "signals": s} for g, s in groups.items()]
KEY_PORT = 0xFC0E8126                                      # порт кнопок: бит 5 — зажигание, бит 8 — «OK» (нажата = 0)
KEY_OK = 0x100
KEY_LADDER = {"UP": 176, "DOWN": 350, "LEFT": 530, "RIGHT": 735}   # канал 7 АЦП при канале 6 = 1000: отношение 176…350…530…735
ADC_DISPLAY_OK = 512                                      # канал 14: «питание дисплея в норме» (окно 0x1F0…0x20F)

FRAMEBUFFERS = (0x20200000, 0x20217700)                  # два кадровых буфера контроллера дисплея на внешней шине
BACK_BUFFER = FRAMEBUFFERS[1]                            # в этот рисует прошивка (строка = 400 байт = 400 пикселей, 8 бит на пиксель)
FRAMEBUFFER = FRAMEBUFFERS[0]                            # а этот показывает панель: FUN_00036428 копирует в него задний целиком раз в кадр
FB_WIDTH, FB_HEIGHT = 400, 240                            # FUN_0003cc5c: x = 399 − x, y = 239 − y — оба зеркально
PALETTE = 0x400013F4                                      # палитра контроллера: 256 записей {00, B, G, R} — что прошивка залила последним
PALETTE_MODE = 0x40008518                                 # 0 — дневная, 1 — ночная, 2 — серая шкала (ставит FUN_0003aaee)
PALETTE_FLAG = 0x400013F1                                 # копия флага яркости; FUN_0003ab5a перезаливает палитру, когда он меняется
LIGHT_STATUS = 0x40008C1A                                 # байт состояния освещения; бит 4 (FUN_00043944) выбирает яркую/тусклую таблицу
LANGUAGES = ["English", "Deutsch", "Italiano", "Français", "Español", "Türkçe", "Русский",
             "Nederlands", "Polski", "Svenska", "Português"]   # таблица имён 0x7E4BD, коды 0…10
LANG_SETTING = 0x40001A07                                 # язык, выбранный в меню (обработчик FUN_00014b48); копия в NVM — 0x40000568 (EEPROM 0x544)
LANG_CHOSEN = 0x40001A06                                  # бит 0: «язык выбрал пользователь» — иначе FUN_00014566 каждый цикл ставит язык рынка
LANG_CODE = 0x40007DC3                                    # действующий код языка (FUN_00036e80)
LANG_TABLES = (0x12F14, 0x7BF8, 0x7748)                   # FUN_00036e80 кладёт их в 0x40007C00…C08 по индексу языка
UI_REDRAW = 0x40007ADA                                     # «перерисовать весь экран»: FUN_0003642e сбрасывает и зовёт FUN_000164ea → FUN_0003c524(0,0)
LAMP_WORDS = (0x40007AA8, 0x40007AAC)                     # байты ламп: AA8, AA9, AAC, AAD; ещё одна — прямой пин 0xFC0E8174
LAMP_PIN = 0xFC0E8174
# значения четырёх стрелок (шаги двигателя, u16). Температура: 0x4000793E — из него FUN_30992 берёт угол; 0x40007940 —
# его копия, которую обновляет FUN_30754 (в сценарии не выполняется)
NEEDLES = {"tacho": 0x4000792C, "speedo": 0x40007924, "fuel": 0x40007950, "temp": 0x4000793E}

# таблица 0x71AB0: 26 ламп — (обработчик, регистр, бит в байте, параметр); параметр: биты 3…6 — режимы питания, в которых лампа
# может гореть, бит 7 — принудительно горит 750 мс при включении зажигания («проверка ламп»), бит 0 — прямой выход на вывод порта
TELLTALES = [
    (0x346AB, 0x40007AA8, 0), (0x34BD3, 0x40007AA8, 1), (0x34463, 0x40007AA8, 2), (0x34F13, 0x40007AA8, 3),
    (0x34043, 0x40007AA8, 4), (0x340F7, 0x40007AA8, 5), (0x34AFD, 0x40007AA9, 1), (0x34D73, 0x40007AA9, 2),
    (0x33803, 0x40007AA9, 3), (0x343B3, 0x40007AA9, 4), (0x348AF, 0x40007AA9, 5), (0x3353F, 0x40007AA9, 6),
    (0x34C57, 0x40007AA9, 0), (0x34F8F, 0x40007AA8, 6), (0x3390B, LAMP_PIN, 0), (0x335F9, 0x40007AAC, 3),
    (0x33B59, 0x40007AAC, 4), (0x34205, 0x40007AAC, 2), (0x342ED, 0x40007AAC, 6), (0x34A03, 0x40007AAC, 5),
    (0x34603, 0x40007AAD, 1), (0x3460B, 0x40007AAD, 2), (0x34E51, 0x40007AAC, 0), (0x34E59, 0x40007AAC, 1),
    (0x3506B, 0x40007AAC, 7), (0x35073, 0x40007AAD, 0),
]
TELLTALE_PARAM = [0x28, 0x78, 0x28, 0x28, 0xF8, 0x28, 0x28, 0xA8, 0xA8, 0xA8, 0xA8, 0xA8, 0x78, 0x78, 0x41, 0x28,
                  0x28, 0x28, 0x28, 0xA8, 0x28, 0x28, 0x78, 0x78, 0x28, 0x28]


def build(main=MAIN, flash=FLASH, state_dir=None, wall_limit=15.0):
    """Готовый Cluster: образы, регистры, АЦП, EEPROM из state_dir/eeprom.bin (или заводская прошивка при первом запуске)."""
    regs = list(DEFAULT_REGS) + [(KEY_PORT, Reg(ones=0x20, size=2))]
    c = Cluster(main, flash, regs=regs, wall_limit=wall_limit)
    c.map_page(KEY_PORT)                                   # бит 8 («OK») читается из памяти: 1 = отпущена
    c.uc.mem_write(KEY_PORT, (KEY_OK | 0x20).to_bytes(2, "big"))
    c.tolerate_null = True
    c.uc.mem_map(0x20000000, 0x40000)                    # контроллер дисплея на внешней шине: регистры
    c.uc.mem_map(FRAMEBUFFERS[0], 0x30000)                # …и оба кадровых буфера (400×240×2)
    c.enable_fast_copy()                                # «показать кадр» (48 000 полуслов) — одной операцией, время то же
    c.state_dir = state_dir
    c.eeprom_path = os.path.join(state_dir, "eeprom.bin") if state_dir else None
    if c.eeprom_path and os.path.exists(c.eeprom_path):
        c.i2c.eeprom = bytearray(open(c.eeprom_path, "rb").read())
        c.i2c.adr = 0
    else:
        c.i2c.adr = 1                                    # пусть прошивка сама прошьёт заводские умолчания
    c.adc_inputs.update(ADC_NEUTRAL)
    c.scenario = {"body_at": 1500, "display_at": 1800, "display_ok": False, "body_done": False,
                  "language": None, "palette": None, "settings_done": False}
    return c


def key(c, name, down):
    """Нажать (down=True) или отпустить кнопку: UP/DOWN/LEFT/RIGHT — делитель на канале 7 АЦП, OK — бит 8 порта."""
    if name == "OK":
        c.uc.mem_write(KEY_PORT, ((0 if down else KEY_OK) | 0x20).to_bytes(2, "big"))
    else:
        c.adc_inputs[7] = KEY_LADDER[name] if down else ADC_NEUTRAL[7]


def keys_down(c):
    """Что нажато в этот момент: список имён."""
    out = []
    if not c.u16(KEY_PORT) & KEY_OK:
        out.append("OK")
    for name, value in KEY_LADDER.items():
        if c.adc_inputs.get(7) == value:
            out.append(name)
    return out


def set_language(c, language):
    """Выбрать язык, как это делает пункт меню (FUN_00014b48 → FUN_00036e80), не вызывая код прошивки.
    Дальше прошивка сама применяет его каждый цикл и пишет в NVM/EEPROM (адрес 0x544)."""
    language = max(0, min(len(LANGUAGES) - 1, int(language)))
    c.scenario["language"] = language
    c.uc.mem_write(LANG_SETTING, bytes([language]))
    c.uc.mem_write(LANG_CHOSEN, bytes([c.u8(LANG_CHOSEN) | 1]))
    c.uc.mem_write(LANG_CODE, bytes([language]))
    for i, table in enumerate(LANG_TABLES):
        c.uc.mem_write(0x40007C00 + 4 * i, c.mem(table + 4 * language, 4))
    c.uc.mem_write(UI_REDRAW, b"\x01")                    # иначе прошивка перерисует только изменившиеся области — старый язык останется
    c.log("язык %d (%s)" % (language, LANGUAGES[language]))


def set_palette(c, mode, bright):
    """Вариант палитры: mode 0 — дневная, 1 — ночная, 2 — серая шкала; bright — яркая или тусклая таблица. Ставятся те же байты,
    из которых FUN_0003aaee выбирает таблицу; перезаливает палитру сама прошивка (FUN_0003ab5a — каждый виток главного цикла)."""
    mode, bright = max(0, min(2, int(mode))), 1 if bright else 0
    c.scenario["palette"] = [mode, bright]
    c.uc.mem_write(PALETTE_MODE, bytes([mode]))
    c.uc.mem_write(LIGHT_STATUS, bytes([(c.u8(LIGHT_STATUS) & ~0x10) | (bright << 4)]))
    c.uc.mem_write(PALETTE_FLAG, bytes([c.u8(PALETTE_FLAG) ^ 1]))     # «флаг изменился» → перезалить
    c.log("палитра: %s, %s" % (("дневная", "ночная", "серая")[mode], "яркая" if bright else "тусклая"))


def apply_settings(c):
    """Настройки пользователя из c.scenario (язык, палитра) — после того, как приложение прошивки инициализировалось."""
    sc = c.scenario
    if sc.get("language") is not None:
        set_language(c, sc["language"])
    if sc.get("palette") is not None:
        set_palette(c, *sc["palette"])
    sc["settings_done"] = True


def start(c, body_at=1500, display_at=1800, frames=True, boot_ms=0, settings=None, settings_at=None, vehicle=None, signals=None):
    """Расписание шин и ярлыки прошивки. body_at — когда самодиагностика «проходит» (одноразово), display_at — когда
    питание дисплея «приходит в норму» (канал 14 АЦП), settings_at — когда применить настройки пользователя settings
    ({"language": код, "palette": [режим, яркость]}; по умолчанию через 2,7 с после включения дисплея — приложение уже
    работает), vehicle — {"rpm", "speed", "temp", "fuel"}: обороты, км/ч, °C и уровень топлива в % в кадрах с самого старта,
    signals — состояния переключателей страницы (SIGNALS) с самого старта."""
    sc = c.scenario
    sc["body_at"], sc["display_at"] = body_at, display_at
    if settings:
        sc["language"] = settings.get("language")
        sc["palette"] = settings.get("palette")
    for name in ("rpm", "speed", "temp", "fuel"):
        if vehicle and name in vehicle:
            sc[name] = vehicle[name]
    sc["settings_at"] = display_at + 2700 if settings_at is None else settings_at
    if frames:
        frames_ = dict(IGNITION)                                   # кадры двигателя перекрывают запись стенда
        frames_.update(engine_frames(sc.get("rpm", 850), sc.get("speed", 0), sc.get("temp", 96), sc.get("fuel", 100)))
        states = dict(SIGNAL_DEFAULTS, **{k: v for k, v in (signals or {}).items() if k in SIGNALS})
        for ident in SIGNAL_FRAMES:                                # поля сигналов поверх базовых байтов
            frames_[ident] = apply_signals(frames_.get(ident, "00 00 00 00 00 00 00 00"), ident, states)
        for ident, data in sorted(frames_.items()):
            c.every(1, ident, data, 100)
        for ident, data, period in SONY:
            c.every(0, ident, data, period)
        for ident, data, period in SONY_SLOW:
            c.every(0, ident, data, period)
    state = ["wait"]

    def selftest(uc, address, size, user):
        if state[0] == "wait" and c.time_ms() >= body_at:
            state[0] = "forced"
            c.patch(0x1CF74, b"\x24\x01")               # «movs r4,#1» — все условия сошлись

    def passed(uc, address, size, user):
        if state[0] == "forced":
            state[0] = "done"
            c.patch(0x1CF74, b"\x24\x00")               # код исходный: дальше прошивка живёт сама
            sc["body_done"] = True
            c.log("самодиагностика принята одноразово — главный цикл делает виток инициализации приложения")

    c.uc.hook_add(unicorn.UC_HOOK_CODE, selftest, begin=0x1CF72, end=0x1CF73)
    c.uc.hook_add(unicorn.UC_HOOK_CODE, passed, begin=0x1CFB6, end=0x1CFB7)

    def tick(uc, address, size, user):                              # раз в миллисекунду виртуального времени
        if not sc["display_ok"] and c.time_ms() >= display_at:
            sc["display_ok"] = True
            c.adc_inputs[14] = ADC_DISPLAY_OK
            c.log("питание дисплея в норме (АЦП канал 14)")
        elif sc["display_ok"] and not sc["settings_done"] and c.time_ms() >= sc["settings_at"]:
            apply_settings(c)
    c.uc.hook_add(unicorn.UC_HOOK_CODE, tick, begin=0x1C33C, end=0x1C33D)
    if boot_ms:
        c.run_ms(boot_ms)
    return c


def snapshot(c):
    """Всё, что нужно рисовать: кадр дисплея (передний буфер — тот, что показывает панель), палитра, лампы, стрелки, состояние.
    Вызывать между прогонами (не из потока эмуляции)."""
    size = FB_WIDTH * FB_HEIGHT
    fb = bytes(c.mem(FRAMEBUFFER, size))
    pal = bytes(c.mem(PALETTE, 1024))
    return {
        "time": c.now_ms,
        "fb": fb,
        "pal": bytes(v for i in range(256) for v in (pal[4 * i + 3], pal[4 * i + 2], pal[4 * i + 1])),   # 256 × RGB
        "language": c.u8(LANG_CODE),
        "palette": [c.u8(PALETTE_MODE), 1 if c.u8(LIGHT_STATUS) & 0x10 else 0],
        "lamps": bytes(c.mem(LAMP_WORDS[0], LAMP_WORDS[1] - LAMP_WORDS[0] + 2)),   # AA8, AA9, AAA, AAB, AAC, AAD
        "pin": c.u8(LAMP_PIN) & 1,
        "needles": {name: c.u16(a) for name, a in NEEDLES.items()},
        "state": c.u8(0x40006A93),
        "display": c.u8(0x4000A336),
        "error": c.error,
        "events": len(c.events),
    }


def lamps_on(snap):
    """Номера горящих ламп по таблице 0x71AB0 (14 — прямой пин): байт регистра — это байт в памяти 0x40007AA8…AAD."""
    return [n for n, (fn, reg, bit) in enumerate(TELLTALES)
            if (snap["pin"] if reg == LAMP_PIN else snap["lamps"][reg - LAMP_WORDS[0]] >> bit & 1)]


def save_eeprom(c):
    if c.eeprom_path and c.i2c.eeprom != bytearray(b"\xff" * len(c.i2c.eeprom)):
        os.makedirs(os.path.dirname(c.eeprom_path), exist_ok=True)
        with open(c.eeprom_path, "wb") as f:
            f.write(bytes(c.i2c.eeprom))


def event_tail(c, n=8):
    return [e[1] for e in list(c.events)[-n:]]
