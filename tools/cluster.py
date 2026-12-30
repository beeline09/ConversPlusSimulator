"""Ядро эмулятора приборки Convers+: прошивка под Unicorn + модели периферии, нужные для жизни.

    from cluster import Cluster
    c = Cluster("1122-preFL-main.bin", "1122-preFL-flash.bin")
    c.boot()                                            # инициализация до холостого цикла
    c.can_send(1, 0x048, "1F FF 78 09 27 00 E0 A0")     # кадр на шину 1 (MS-CAN)
    c.run_ms(100)                                       # жить 100 мс виртуального времени

Всё, что не описано моделями, — просто память (страница отображается при первом обращении).
c.after_data.append((адрес, байты)) — запись в ОЗУ после инициализации .data прошивкой (иначе она её затрёт).


Модели:
  * регистры: Reg(ones=…) — при чтении эти биты всегда единицы; Reg(selfclear=…) — эти биты сбрасываются сами
    после записи в регистр (программный сброс MSCAN);
  * контроллер прерываний 0xFC048000: маска +0x1E (0 — ничего не замаскировано, 0xF — всё; диспетчер пишет 0xF на входе,
    FUN_0001b9a8/FUN_0001b9c8 = разрешить/запретить), источник +0xF0 = 0x40 + номер, флаги +0x14 (запись бита N ставит/снимает
    источник N — так прошивка сама вызывает FIQ 17 из FUN_0001bf20). FIQ подаётся входом через заглушку в 0xFFFFF800
    (писать CPSR из хоста нельзя — Unicorn меняет порядок байтов); прерывания вкладываются, когда прошивка их разрешает
    внутри обработчика (машине задач FUN_0001c224 это нужно: она ждёт тики и приём CAN, работая внутри FIQ);
  * АЦП 0xFC0E0000: запись команды в +0x10 (0x2C000000 | канал << 16) сразу «преобразует»: результат канала из
    adc_inputs (по умолчанию adc_default) кладётся в +0x14, ставится бит «готово» в +0x0F и, если разрешено в +0x0E,
    возникает FIQ 59 — обработчик прошивки перебирает 9 каналов цепочкой;
  * свободный счётчик eMIOS 0xFC08C0A8 (счёт вниз, привязан к виртуальному времени с точностью до инструкций) — по нему
    машина задач отпускает прерывание тика, отработав 45 % периода (FUN_0001c7d8), иначе она крутится в нём вечно;
  * сравнение B тикового канала eMIOS 0xFC08C00C: запись заряжает одно совпадение через (значение + 1)/48000 мс — FIQ 21,
    по нему интерпретатор звонков (FUN_00053472, 31 слот) делает шаг: нота, её затухание по 5 мс, пауза 0,5 с. Сам звонок —
    ШИМ 0xFC0DC100 на ножке PA7 (cluster.buzzer()); без этой модели первая же нота звучала бы вечно;
  * CAN 0xFC094000 (шина 0, MM-CAN) и 0xFC0A0000 (шина 1, MS-CAN): буферы по 16 байт с +0x80 — слово 0 = код << 8 |
    длина (4 — приём пуст, 2 — приём полон; передача: 8 — буфер пуст/заполняется, 0xC — «передать», после передачи
    контроллер сам возвращает 8 и взводит флаг), слово +4 = id << 2, данные с +8; флаги +0x30 — write-1-to-clear;
    выход контроллера из инициализации — запись бита 14 в CTLR0 (+0).

Правила выживания: у каждого emu_start есть предел инструкций; hook блоков не падает (любая ошибка останавливает
эмуляцию и попадает в журнал); сторожевые часы по реальному времени; «нет прогресса» — тоже остановка.
"""
import bisect
import collections
import os
import struct
import time

from unicorn import *
from unicorn import arm_const as A
from unicorn.arm_const import *

FLASH = (0x00000000, 0x00100000)
DATAFLASH = (0x30000000, 0x00200000)
RAM = (0x40000000, 0x0000C000 if os.environ.get("CPSIM_RAM48") else 0x00020000)   # у микросхемы 48 КБ (0x40000000…0x4000BFFF); CPSIM_RAM48 — ловушка: обращение выше — ошибка
TOPRAM = (0xFFFFF000, 0x00001000)
IMAGE_BASE = 0x5000
VECTORS = 0x5304
RESET = 0x5348
MAIN_ENTRY = 0x14164                           # сюда сброс приходит после копирования .data/.bss — ОЗУ уже инициализировано
FIQ_ENTRY = 0x5474
FIQ_RETURN = 0x54C4
INT_MASK = 0xFC04801E
INT_STATUS = 0xFC0480F0
INT_FLAG = 0xFC048014                           # слово флагов источников: бит N = источник N ожидает (запись 1/0 ставит/снимает)
SW_FIQ = 17                                     # «программное» прерывание: FUN_0001bf20 ставит бит 17, FUN_0001c48c снимает
STUB = 0xFFFFF800
# msr CPSR_c,#0xD1 ; ldr r8,=старый CPSR ; msr SPSR_fsxc,r8 ; ldr lr,=возврат+4 ; ldr pc,=FIQ_ENTRY
# (маска полей в msr — F: со маской 1 писался бы только управляющее поле, и после «subs pc,lr,#4» поток получал бы
#  чужие флаги — условная ветвь сразу после прервавшей её инструкции шла не туда)
STUB_CODE = struct.pack(">6I", 0xE321F0D1, 0xE59F8014, 0xE16FF008, 0xE59FE008, 0xE59FF000, 0) + struct.pack(">I", FIQ_ENTRY)

CAN = {0: 0xFC094000, 1: 0xFC0A0000}
CAN_FIQ = {0: 24, 1: 33}                        # флаги буферов 15…17 (кроме 14): приём и передача
NM_FIQ = {0: 25, 1: 34}                         # флаг буфера 14 — кадры сетевого менеджмента 0x500…0x53F (обработчик FUN_00020ef2)
NM_FLAG = 1 << 14
ADC_FIQ = 59                                     # конец преобразования АЦП (обработчик FUN_0001ff6a: читает результат и запускает следующий канал)
ADC = 0xFC0E0000                                 # АЦП: +0x0E разрешение прерывания, +0x0F бит 0 «готово», +0x10 команда (0x2C000000 | канал << 16), +0x14 результат
TICK_FIQ = 20
CHIME_FIQ = 21                                   # сравнение B того же канала eMIOS (обработчик FUN_00053472 — шаг интерпретатора звонков)
EMIOS_TICK, EMIOS_CMP_B = 0xFC08C100, 0xFC08C00C  # канал eMIOS системного тика: сравнение A +0x8 (0xBB80 = 48 000 тактов = 1 мс), сравнение B +0xC;
                                                 # управление каналом — с 0xFC08C100, бит 3 в +4 разрешает прерывание сравнения B
PWM_CHIME = 0xFC0DC100                           # канал ШИМ звонка: +0 заполнение, +4 период, +0xC управление (биты 26…27 — прескалер 2^n), ножка PA7
PIN_A7_FUNC, PIN_A7_DATA = 0xFC0E814E, 0xFC0E816F # функция ножки PA7: бит 7 — выход ШИМ, иначе GPIO; данные — 0 на время паузы
TIMER = 0xFC0B4000                               # таймер шаговиков (FUN_00031fe0): +0x2C флаги, +0x34 сравнение, +0x38 счёт/захват
I2C = 0xFC0AC000                                 # I²C-мастер: +2 IBCR, +3 IBSR, +4 IBDR (данные) — за ним EEPROM
I2C_FIQ = 36                                     # его прерывание: байт передан/принят (обработчик FUN_0001dcc8 ведёт обмен)
I2C_EEPROM_SIZE = 2048
MB_BASE, MB_SIZE, MB_COUNT, IFLAG = 0x80, 16, 18, 0x30
RX_EMPTY, RX_FULL, RX_BUSY = 0x4, 0x2, 0x1
TX_IDLE, TX_ACTIVE = 0x8, 0xC                   # буфер передачи: 8 — пуст/заполнение (так его оставляет инициализация), 0xC — «передать»
RX_GRACE_MS = float(os.environ.get("RX_GRACE", "5"))   # столько мс виртуального времени занят приёмный буфер, если прошивка прочла не все байты кадра
IDLE_BLOCK = 0x1C6CE                      # цикл ожидания в FUN_0001c682 — прошивка в холостом ходу
COPY16 = 0x36410                          # FUN_00036410(dst, src, n): копирование n полуслов — имитируется одной операцией (enable_fast_copy)

REGS = {n: getattr(A, "UC_ARM_REG_" + n.upper()) for n in
        ["r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "sp", "lr", "pc"]}


class Reg:
    """Поведение регистра периферии: ones — биты, которые при чтении всегда единицы; selfclear — сбрасываются сами."""
    def __init__(self, ones=0, selfclear=0, size=1):
        self.ones, self.selfclear, self.size = ones, selfclear, size


class I2CEeprom:
    """I²C-мастер прошивки и микросхема EEPROM за ним: 8 блоков по 256 байт, адрес устройства 0xA0 + 2·блок, затем байт
    адреса в блоке. Регистры (смещения от I2C): +2 IBCR — IBEN(7) IBIE(6) MST(5) TX(4) TXAK(3) RSTA(2); +3 IBSR —
    бит 7 «ошибка» (1 — обмен срывается), IBB(5) шина занята от старта до стопа, IIF(1) флаг прерывания (сбрасывается
    записью 1), RXAK(0); +4 IBDR — запись = передать байт, чтение = принять байт (в режиме приёма чтение запускает приём
    следующего). Каждый байт взводит IIF → FIQ 36;
    обработчик FUN_0001dcc8 ведёт обмен по биту TX, счётчику 0x400068B8 и фазе 0x400068BA (2 — адрес, 1 — адрес в блоке,
    0 — данные; чтение: повторный старт + адрес чтения, приём count байт, стоп)."""

    def __init__(self, size=I2C_EEPROM_SIZE):
        self.eeprom = bytearray(b"\xff" * size)     # стёртая EEPROM
        self.ibcr = 0
        self.ibif = self.ibal = self.rxak = self.ibb = 0
        self.tcf = 1
        self.adr = 0                               # регистр +0: прошивка сверяет его с 1 (FUN_0001e26e) и тогда пишет в EEPROM заводские умолчания
        self.last = 0                              # последний байт IBDR (переданный или принятый)
        self.state = "idle"                        # idle / addr / word / write / read
        self.ptr = 0                               # линейный адрес внутри микросхемы (старший разряд — блок в адресе устройства)
        self.trace = None                          # список/очередь событий «на проводе» — для разбора

    def wire(self, text):
        if self.trace is not None:                   # очередь или функция (журнал «на проводе»)
            self.trace.append(text) if hasattr(self.trace, "append") else self.trace(text)

    def _start(self):
        self.state, self.ibb = "addr", 1

    def write_ibcr(self, new):
        old = self.ibcr
        if new & 0x20 and not old & 0x20 or new & 4 and not old & 4:   # MSIE 0→1 — старт, RSTA — повторный старт
            self._start()
            self.wire("START")
        elif old & 0x20 and not new & 0x20:                            # MSIE 1→0 — стоп
            self.state, self.ibb = "idle", 0
            self.wire("STOP")
        self.ibcr = new                                                 # бит 7 прошивка сбрасывает перед стартом — это не сброс


    def write_ibsr(self, value):
        self.ibif &= ~(value >> 1) & 1                 # запись 1 в IIF (бит 1) и в бит 7 сбрасывает их
        self.ibal &= ~(value >> 7) & 1

    def write_ibdr(self, value):
        """Передача байта (в режиме передачи): адрес устройства → адрес в блоке → данные."""
        self.last, self.tcf = value, 1
        if self.state == "addr":
            self.block = (value >> 1) & 7          # биты адреса 10…8 — в адресе устройства (0xA0 + 2·блок)
            self.state = "read" if value & 1 else "word"
            self.wire("%s%02X" % ("A" if value & 1 else "a", value))
        elif self.state == "word":
            self.ptr = self.block * 256 + value
            self.state = "write"
            self.wire("w%02X" % value)
        elif self.state == "write":
            self.eeprom[self.ptr] = value
            self.ptr = (self.ptr + 1) % len(self.eeprom)
            self.wire("D%02X" % value)
        self.rxak = 0                              # устройство отвечает (у EEPROM адреса 0x50…0x57 все есть)
        self.ibif = 1

    def read_ibdr(self):
        """Чтение IBDR: возвращает байт, принятый к этому моменту, а мастер в режиме приёма за чтением стартует приём
        следующего (он «приходит» сразу: значение и флаг IIF — для следующего чтения и прерывания)."""
        value = self.last
        if self.state == "read" and self.ibcr & 0x20 and not self.ibcr & 0x10:
            self.last = self.eeprom[self.ptr]       # последовательное чтение переходит границы блоков (счётчик 11 бит)
            self.ptr = (self.ptr + 1) % len(self.eeprom)
            self.tcf, self.ibif = 1, 1
            self.wire("d%02X" % self.last)
        return value

    def ibsr(self):
        return self.ibal << 7 | self.ibb << 5 | self.ibif << 1 | self.rxak     # раскладка как у ColdFire: ICF?,IBB,IIF,RXAK


def page(address):
    return address & ~0xFFF


VBF_BLOCK = b"\x7c\xc7\x55\xaa\xaa\x55\xc7"          # подпись блока VBF 2.x: с неё начинается содержимое обоих флешей


def flash_payload(path):
    """Содержимое data-flash, каким его адресует прошивка: с 0x30000000 лежит подпись блока VBF и байт 0xF0 (основной
    образ начинается так же), дальше данные. Образ, вырезанный из VBF вместе с «}», адресом и длиной блока, сдвинут
    на 9 байт — тогда все 224 дескриптора картинок из таблицы 0x732CC попадают мимо: без фонов, иконок и выделения
    пунктов меню. Конец образа — подпись конца VBF с контрольными суммами — не содержимое флеша, заменяется на 0xFF."""
    data = open(path, "rb").read()
    k = data.find(VBF_BLOCK)
    if 0 < k <= 16:
        data = data[k:]
    last = data.rfind(VBF_BLOCK)
    if last > len(data) - 64:
        data = data[:last]
    return data + b"\xff" * (DATAFLASH[1] - len(data))

_FUNCTIONS = None


def function_name(address, index=None):
    """FUN_xxxxxx по адресу (ближайший старт функции из firmware/decomp.c.idx); нет индекса — просто адрес функции."""
    global _FUNCTIONS
    address &= ~1
    if index is not None:
        _FUNCTIONS = index
    if _FUNCTIONS is None:
        here = os.path.dirname(os.path.abspath(__file__))
        path = os.path.join(os.environ.get("CPSIM_FIRMWARE", os.path.join(os.path.dirname(here), "firmware")), "decomp.c.idx")
        _FUNCTIONS = sorted(int(l.split()[0], 16) for l in open(path) if l.strip()) if os.path.exists(path) else []
    i = bisect.bisect_right(_FUNCTIONS, address) - 1
    return "FUN_%06x" % (_FUNCTIONS[i] if i >= 0 else address)


class Cluster:
    def __init__(self, image, dataflash=None, cpu="926", regs=None, trace=None, wall_limit=20.0):
        self.image, self.dataflash, self.trace = image, dataflash, trace
        self.wall_limit = wall_limit
        self.wall_deadline = time.time() + wall_limit
        self.uc = Uc(UC_ARCH_ARM, UC_MODE_ARM | UC_MODE_BIG_ENDIAN)
        self.uc.ctl_set_cpu_model(getattr(A, "UC_CPU_ARM_" + cpu.upper()))
        self.uc.mem_map(*FLASH)
        img = open(image, "rb").read()
        self.uc.mem_write(IMAGE_BASE, img)
        self.uc.mem_write(0, img[VECTORS - IMAGE_BASE:VECTORS - IMAGE_BASE + 0x20])
        self.uc.mem_map(*RAM)
        self.uc.mem_map(*TOPRAM)
        self.uc.mem_write(STUB, STUB_CODE)
        if dataflash:
            self.uc.mem_map(*DATAFLASH)
            self.uc.mem_write(DATAFLASH[0], flash_payload(dataflash))
        self.counters = {}                            # адрес 32-битного счётчика -> (период, единиц за тик): свободно бегущий таймер
        self.instr_at_tick = 0
        self.adc_inputs = {}                            # канал -> 10 бит; чего нет — берётся adc_default
        self.adc_default = int(os.environ.get("ADC_DEFAULT", "0"))
        for item in os.environ.get("ADC", "").split(","):            # «канал=значение,…» — входы АЦП (10 бит)
            ch, _, v = item.partition("=")
            if v:
                self.adc_inputs[int(ch)] = int(v, 0)
        keep = int(os.environ.get("TRACE_KEEP", "4000"))  # сколько последних записей держать в журналах (АЦП, приём, передача): без предела процесс эмуляции в реальном времени съедал гигабайты за час
        self.adc_log = collections.deque(maxlen=keep)   # (время, канал, значение)
        self.regs = {}
        for addr, reg in (regs if regs is not None else DEFAULT_REGS):
            if addr == ADC + 0x0F:
                continue                              # «готово» теперь ставит модель, а не постоянная единица
            self.add_reg(addr, reg)
        if os.environ.get("EMIOS", "1") == "1":
            addr, period, per_tick = EMIOS_COUNTER    # по нему FUN_0001c7d8 отмеряет квант времени машины задач внутри тика
            self.counters[addr] = (period, per_tick)
        self.pages = set()
        self.stats = collections.Counter()
        self.pending = collections.OrderedDict()     # источник FIQ -> метка
        self.sw_flags = set()                       # биты-флаги источников, выставленные прошивкой через 0xFC048014
        self.in_fiq = False
        self.at_return = 0                              # сколько «subs pc,lr,#4» выполнено с конца прошлого кусочка
        self.stop_reason = None
        self.stop_pc = 0xFFFFFFFF
        self.int_mask = 0xF                           # 0xFC04801E: 0 — ни один источник не замаскирован, 0xF — все
        self.frames = []                             # стек вложенных FIQ: [источник, прерванный pc, cpsr, instr начала, маска]
        self.intc_restore = os.environ.get("INTC_RESTORE", "0") == "1"   # возвращать ли маску 0xFC04801E после прерывания
        self.instr = 0
        self.instr_acc = 0
        self.boundary = None                           # 0 — следующий прогон начать с заглушки FIQ (после deliver())
        # Предел инструкций на одно прерывание — только страховка от вечного цикка с запрещёнными прерываниями:
        # машина задач FUN_0001c224 легально работает внутри FIQ секунды виртуального времени (вложенные тики её питают),
        # поэтому реальный ограничитель — сторожевые часы wall_limit.
        self.fiq_limit = int(os.environ.get("FIQ_LIMIT", "2000000000"))
        self._fiq_start = 0
        self.fiq_count = collections.Counter()
        self.blocks = collections.Counter()
        self.fiq_blocks = collections.Counter()
        self.trail = collections.deque(maxlen=64)          # последние блоки — след для разбора аварий
        self.coverage = None                          # set() — включить сбор покрытия блоками
        self.trace_writes = None                      # (начало, конец) — журнал записей в диапазон
        self.mmio_writes = collections.Counter()
        self.events = []                              # (виртуальное время, текст)
        self.tx_frames = collections.deque(maxlen=keep)   # (время, шина, id, данные) — что передала прошивка
        self.rx_frames = collections.deque(maxlen=keep)
        self.on_tx = None                             # callback(шина, id, данные) в момент передачи кадра прошивкой — сценарии следят за отдельными кадрами
        self.on_bus = None                            # callback(шина, id, данные): любой кадр на шине — прошивки или узла расписания; так «слышит»
                                                     # шину виртуальный адаптер (emu_worker). Кадры самого адаптера сюда не попадают: своё он слышит сам
        self.on_bus_tx = None                        # callback(шина, id, данные): только кадры виртуального адаптера — для трассировки шины
        self.rx_queue = {0: collections.deque(), 1: collections.deque()}
        self.now_ms = 0
        self.instr_per_ms = int(os.environ.get("IPM", "20000"))       # «быстродействие» процессора: инструкций за мс
        self.tick_ms = float(os.environ.get("TICK", "1"))             # период системного тика (FIQ 20): в прошивке базы 2/4/5/8/10/12 мс → 1 мс
        self.tick_instr = max(1, int(round(self.instr_per_ms * self.tick_ms)))   # инструкций на тик
        self.schedules = []                           # [шина, id, данные, период_мс, следующее_мс, имя]
        self.can_started = {0: False, 1: False}
        self.tx_active = []                             # [шина, буфер, время готовности] — кадры «в эфире»
        self.loopback = True                           # собственные кадры NM возвращаются в приёмник (как на настоящей шине)
        self.bus_free = {0: 0.0, 1: 0.0}              # шина занята, пока кадр «в эфире»: кадры приходят по одному, не пачкой
        self.tx_ms = float(os.environ.get("TX_MS", "1"))   # время передачи кадра: 8 байт на 125 кбит/с ≈ 1 мс
        self.mb_code = {}
        self.i2c = I2CEeprom()
        self.timer_flags = 0                          # бит 0…3 = «совпало» канала, биты 12…15 = «заряжено»
        self.tolerate_null = os.environ.get("NULLCALL", "0") == "1"   # вызов по нулевому указателю не останавливает эмуляцию
        self.null_calls = collections.Counter()
        self.timer_capture = 0                        # что вернёт чтение +0x38 после совпадения
        self.cmp_b_at = None                          # виртуальное время (мс) совпадения B канала тика — его ждёт интерпретатор звонков
        self.iflag = {0: 0, 1: 0}                         # флаги буферов контроллеров CAN (модель)
        self.started = False
        self.error = None
        self._clock_n = 0
        self._hooks_ready = True
        self.mb_unread, self.mb_put_at = {}, {}      # приёмные буферы 14/15: какие байты данных кадра ещё не прочитаны и когда он пришёл
        self._mmio_hooks()
        self.uc.hook_add(UC_HOOK_MEM_UNMAPPED, self._unmapped)
        self.block_hook = None                            # блочный хук (точный подсчёт инструкций) — только для диагностики
        self.uc.hook_add(UC_HOOK_CODE, self._at_return, begin=FIQ_RETURN, end=FIQ_RETURN + 3)   # «subs pc,lr,#4»
        self.slice_thread = int(os.environ.get("SLICE", "4000"))   # инструкций на нативный прогон вне прерывания
        self.slice_fiq = int(os.environ.get("SLICE_FIQ", "200"))   # … внутри прерывания
        self.after_data = []                          # [(адрес, байты)] — записать в ОЗУ, когда прошивка скопирует .data
        self.uc.hook_add(UC_HOOK_CODE, self._main_entry, begin=MAIN_ENTRY, end=MAIN_ENTRY + 1)

    def add_reg(self, addr, reg):
        self.regs[addr] = reg
        if getattr(self, "_hooks_ready", False) and (reg.ones or reg.selfclear):
            self.uc.hook_add(UC_HOOK_MEM_READ, self._read, begin=addr, end=addr + reg.size - 1)

    def _mmio_hooks(self):
        """Хуки периферии — только узкими диапазонами: прошивка опрашивает регистры миллионами раз,
        и лишний вызов Python на каждое обращение съедает всю скорость."""
        uc = self.uc
        uc.hook_add(UC_HOOK_MEM_WRITE, self._write, begin=INT_MASK, end=INT_MASK)
        uc.hook_add(UC_HOOK_MEM_WRITE, self._write, begin=INT_FLAG, end=INT_FLAG + 3)
        uc.hook_add(UC_HOOK_MEM_WRITE, self._write, begin=ADC + 0x10, end=ADC + 0x13)
        uc.hook_add(UC_HOOK_MEM_WRITE, self._write, begin=EMIOS_CMP_B, end=EMIOS_CMP_B + 3)   # сравнение B: паузы и ноты звонков
        for ctrl in CAN.values():                        # буферы занимают +0x80…+0x19F (18 по 16) — не обрезать!
            uc.hook_add(UC_HOOK_MEM_WRITE, self._write, begin=ctrl, end=ctrl + 0x1FF)
        uc.hook_add(UC_HOOK_MEM_READ, self._read, begin=INT_STATUS, end=INT_STATUS)
        for ctrl in CAN.values():                        # данные приёмных буферов 14 и 15: пока прошивка читает кадр, буфер занят (см. _mb_free)
            for n in (14, 15):
                uc.hook_add(UC_HOOK_MEM_READ, self._mb_read, begin=ctrl + MB_BASE + n * MB_SIZE + 8, end=ctrl + MB_BASE + n * MB_SIZE + 15)
        uc.hook_add(UC_HOOK_MEM_READ, self._read, begin=INT_FLAG, end=INT_FLAG + 3)
        uc.hook_add(UC_HOOK_MEM_WRITE, self._write, begin=I2C, end=I2C + 7)
        uc.hook_add(UC_HOOK_MEM_READ, self._read, begin=I2C, end=I2C + 7)
        uc.hook_add(UC_HOOK_MEM_WRITE, self._write, begin=TIMER + 0x2C, end=TIMER + 0x3B)
        uc.hook_add(UC_HOOK_MEM_READ, self._read, begin=TIMER + 0x2C, end=TIMER + 0x3B)
        self._reregs()
        self._counters_changed()

    def _reregs(self):
        for addr, reg in self.regs.items():
            if reg.ones or reg.selfclear:
                self.uc.hook_add(UC_HOOK_MEM_READ, self._read, begin=addr, end=addr + reg.size - 1)
        for ctrl in CAN.values():
            self.uc.hook_add(UC_HOOK_MEM_READ, self._read, begin=ctrl + IFLAG, end=ctrl + IFLAG + 3)

    def _counters_changed(self):
        for addr, (period, per_tick) in self.counters.items():
            self.uc.hook_add(UC_HOOK_MEM_READ, self._read, begin=addr, end=addr + 3)

    def watch_dataflash(self):
        """Считать читаемые адреса data-flash (stats «df:адрес») — отдельный хук, включается для поиска ресурсов."""
        def on_read(uc, access, address, size, value, user):
            self.stats["df:%06X" % (address - DATAFLASH[0])] += 1
        self.uc.hook_add(UC_HOOK_MEM_READ, on_read, begin=DATAFLASH[0], end=DATAFLASH[1] - 1)

    def watch(self, lo, hi, label=""):
        """Аппаратный watchpoint: журнал записей в [lo, hi] с PC и значением."""
        def on_write(uc, access, address, size, value, user):
            value &= (1 << (8 * size)) - 1
            self.log("%s: W %08X <- %0*X sz%d pc=%08X lr=%08X%s" % (
                label or "watch", address, size * 2, value, size, uc.reg_read(UC_ARM_REG_PC), uc.reg_read(UC_ARM_REG_LR),
                " fiq" if self.in_fiq else ""))
        self.uc.hook_add(UC_HOOK_MEM_WRITE, on_write, begin=lo, end=hi)

    # ------------------------------------------------------------ журналирование
    def log(self, text):
        self.events.append((self.now_ms, text))
        if self.trace:
            self.trace(text)

    def map_page(self, address):
        if page(address) not in self.pages:
            self.pages.add(page(address))
            self.uc.mem_map(page(address), 0x1000)

    def _unmapped(self, uc, access, address, size, value, user):
        self.map_page(address)
        return True

    def _read(self, uc, access, address, size, value, user):
        """Чтение периферии: память — лишь кэш, значение берётся из модели (так же для read-modify-write)."""
        if address == INT_STATUS:
            # диспетчер читает источник на входе: это источник текущего (самого вложенного) прерывания
            source = self.frames[-1][0] if self.frames else next(iter(self.pending), 0)
            uc.mem_write(INT_STATUS, bytes([0x40 + source]))
            return
        if address == INT_FLAG:
            word = 0
            for bit in self.sw_flags:
                word |= 1 << bit
            uc.mem_write(INT_FLAG, struct.pack(">I", word))
            return
        if I2C <= address < I2C + 8:
            self._i2c_refresh(address, size)
            return
        if TIMER + 0x2C <= address < TIMER + 0x3C:
            data = bytearray(size)
            for i in range(size):
                off = address + i - TIMER
                if off == 0x2C:
                    data[i] = (self.timer_flags & 0xFF)
                elif off == 0x2D:
                    data[i] = self.timer_flags >> 8
                elif 0x38 <= off < 0x3C:
                    data[i] = (self.timer_capture >> (8 * (3 - (off - 0x38)))) & 0xFF
            self.uc.mem_write(address, bytes(data))
            return
        for bus, ctrl in CAN.items():
            if ctrl + IFLAG <= address < ctrl + IFLAG + 4:
                uc.mem_write(ctrl + IFLAG, struct.pack(">I", self.iflag[bus]))
                return
        reg = self.regs.get(address)
        if reg is not None and (reg.ones or reg.selfclear):
            raw = int.from_bytes(uc.mem_read(address, reg.size), "big")
            val = (raw | reg.ones) & ~reg.selfclear & ((1 << (8 * reg.size)) - 1)
            uc.mem_write(address, val.to_bytes(reg.size, "big"))
            return
        if address in self.counters:
            uc.mem_write(address, struct.pack(">I", self.counter(address)))

    def _write(self, uc, access, address, size, value, user):
        """Запись в периферию — эффект сразу, в момент инструкции (без отложенных списков)."""
        value &= (1 << (8 * size)) - 1
        self.mmio_writes[address] += 1
        if address <= INT_MASK < address + size:
            self.int_mask = value & 0xFF
        if address <= INT_FLAG < address + size:
            old = int.from_bytes(uc.mem_read(INT_FLAG, 4), "big")
            for bit in range(32):
                if (value ^ old) >> bit & 1:
                    if value >> bit & 1:
                        self.sw_flags.add(bit)
                        self.pending.setdefault(bit, "sw")
                    else:
                        self.sw_flags.discard(bit)
        if address <= TIMER + 0x34 < address + size:
            # заряд сравнения: совпадение считается наступившим сразу же (такт таймера неизвестен; занятого ожидания
            # на 1000 витков, которое съедало 3/4 процессорного времени, больше нет), захват = записанное значение
            self.timer_flags = (self.timer_flags & ~0xF) | 1
            self.timer_capture = value & 0xFFFF
        if address <= EMIOS_CMP_B < address + size and size == 4:
            # заряд сравнения B тикового канала: одно совпадение через (значение + 1) тактов по 48 МГц — так интерпретатор
            # звонков (FUN_0005329c/FUN_00053218) отмеряет паузы по 0,5 с и ноты по 5 мс; старший бит — «никогда»
            self.cmp_b_at = None if value & 0x80000000 else self.time_ms() + (value + 1) / 48000.0
        if I2C <= address < I2C + 8:
            for i in range(size):
                off = address + i - I2C
                byte = value >> (8 * (size - 1 - i)) & 0xFF
                if off == 2:
                    self.i2c.write_ibcr(byte)
                elif off == 3:
                    self.i2c.write_ibsr(byte)
                elif off == 4:
                    self.i2c.write_ibdr(byte)
            if self.i2c.ibif and self.i2c.ibcr & 0x40:      # IBIE: байт передан/принят — прерывание
                self.pending[I2C_FIQ] = "i2c"
        if address <= ADC + 0x10 < address + size and (value >> 28) == 2:
            self._adc_done((value >> 16) & 0xF)              # команда: 0x2C000000 | канал << 16
        for bus, ctrl in CAN.items():
            if ctrl <= address < ctrl + 2 and size == 2 and (value >> 14) & 1:
                self.can_started[bus] = True
            if ctrl + IFLAG <= address < ctrl + IFLAG + size:
                self.set_iflag(bus, self.iflag[bus] & ~value)  # write-1-to-clear
            if ctrl + MB_BASE <= address < ctrl + MB_BASE + MB_COUNT * MB_SIZE:
                buf = (address - ctrl - MB_BASE) // MB_SIZE
                off = (address - ctrl - MB_BASE) % MB_SIZE
                if off == 0 and size == 2:
                    code = (value >> 8) & 0xF
                    if code == TX_ACTIVE and buf >= 16 and code != self.mb_code.get((bus, buf)):
                        # кадр «в эфире» ~1 мс: шина занята с этого момента — принять другой кадр сейчас нельзя
                        self.tx_active.append((bus, buf, max(self.now_ms, self.bus_free[bus]) + self.tx_ms))
                        self.bus_free[bus] = max(self.bus_free[bus], self.time_ms()) + self.tx_ms
                    self.mb_code[(bus, buf)] = code
        if self.trace_writes and self.trace_writes[0] <= address < self.trace_writes[1]:
            self.log("W %08X <- %0*X sz%d pc=%08X%s" % (address, size * 2, value, size, uc.reg_read(UC_ARM_REG_PC),
                                                      " fiq" if self.in_fiq else ""))

    def _i2c_refresh(self, address, size):
        """Значения регистров I²C — из модели в память перед чтением прошивкой (чтение IBDR — с побочным эффектом)."""
        data = bytearray(size)
        for i in range(size):
            off = address + i - I2C
            if off == 0:
                data[i] = self.i2c.adr
            elif off == 2:
                data[i] = self.i2c.ibcr
            elif off == 3:
                data[i] = self.i2c.ibsr()
            elif off == 4:
                data[i] = self.i2c.read_ibdr()
                if self.i2c.ibif and self.i2c.ibcr & 0x40:
                    self.pending.setdefault(I2C_FIQ, "i2c")
        self.uc.mem_write(address, bytes(data))

    def set_iflag(self, bus, value):
        """Флаги буферов контроллера CAN: модель + кэш в памяти."""
        self.iflag[bus] = value & 0xFFFFFFFF
        self.uc.mem_write(CAN[bus] + IFLAG, struct.pack(">I", self.iflag[bus]))

    def _tx_done(self, bus, buf):
        """Контроллер передал кадр из буфера: код буфера снова 8 («пуст»), взведён флаг готовности — прерывание."""
        ctrl = CAN[bus]
        base = ctrl + MB_BASE + buf * MB_SIZE
        raw = bytes(self.uc.mem_read(base, MB_SIZE))
        word = struct.unpack_from(">H", raw, 0)[0]
        idw = struct.unpack_from(">H", raw, 4)[0]       # слово id лежит в +4 (32-битное поле, старшие байты нули)
        self.uc.mem_write(base, struct.pack(">H", (TX_IDLE << 8) | (word & 0xF)))
        self.mb_code[(bus, buf)] = TX_IDLE
        ident, data = (idw >> 2) & 0x7FF, raw[8:8 + (word & 0xF)]
        self.tx_frames.append((self.now_ms, bus, ident, data))
        if self.on_tx:
            self.on_tx(bus, ident, data)
        if self.on_bus:
            self.on_bus(bus, ident, data)
        if self.loopback and self.NM_RANGE[0] <= ident <= self.NM_RANGE[1]:
            # узел слышит собственный кадр с шины: для 0x5xx (сетевой менеджмент) прошивка именно так убеждается, что сеть жива
            self.rx_queue[bus].append((ident, data))
        self.set_iflag(bus, self.iflag[bus] | (1 << buf))
        self.pending.setdefault(CAN_FIQ[bus], "tx")
        self.stats["tx"] += 1

    # ------------------------------------------------------------ прерывания
    def fiq_allowed(self):
        """Прошивка разрешает прерывания парой FUN_0001b9a8/FUN_0001b9c8: маска 0xFC04801E = 0 и в процессоре FIQ не запрещены."""
        return self.int_mask == 0 and not self.uc.reg_read(UC_ARM_REG_CPSR) & 0x40

    def masked(self):
        return not self.pending or not self.fiq_allowed()

    def raise_fiq(self, source, name=""):
        self.pending[source] = name
        self.stats["raise:%d" % source] += 1

    def deliver(self):
        """Войти в одно ожидающее прерывание (заглушка FIQ). Сам обработчик выполняется циклом run() кусочками,
        поэтому вложенные прерывания получаются сами собой, когда прошивка их разрешит (FUN_0001b9a8)."""
        if not self.pending or self.error or self.masked():
            return False
        uc = self.uc
        source = self.pending.popitem(last=False)[0]    # источник занят, пока обрабатывается; выставить его заново можно
        cpsr = uc.reg_read(UC_ARM_REG_CPSR)
        pc = uc.reg_read(UC_ARM_REG_PC) | (1 if cpsr & 0x20 else 0)
        self.frames.append([source, pc, cpsr, self.instr, self._fiq_start, self.int_mask, uc.reg_read(UC_ARM_REG_SP)])
        uc.mem_write(STUB + 0x1C, struct.pack(">II", pc + 4, cpsr))
        self.in_fiq = True
        self.stop_reason = None
        self._fiq_start = self.instr
        self.boundary = 0                                # следующий прогон начнётся с заглушки
        return True

    def fiq_returned(self):
        """Обработчик дошёл до «subs pc,lr,#4» и она выполнена: снять кадр, учесть, вернуть флаг источника, если взведён."""
        if not self.frames:
            return True
        frame = self.frames.pop()
        source = frame[0]
        self.fiq_count[source] += 1
        for bus in CAN:
            if source not in (CAN_FIQ[bus], NM_FIQ[bus]):
                continue
            still = self.iflag[bus] & (NM_FLAG if source == NM_FIQ[bus] else ~NM_FLAG)
            if still:
                self.pending.setdefault(source, "rx")
        if self.intc_restore:
            self.int_mask = frame[5]
        if self.frames:
            self._fiq_start = self.frames[-1][4]
        else:
            self.in_fiq = False
        return True

    def _main_entry(self, uc, address, size, user):
        for addr, data in self.after_data:
            uc.mem_write(addr, data)

    def _at_return(self, uc, address, size, user):
        self.at_return += 1                           # счётчик: за один кусочек прерывания могут вернуться дважды (вложенное и внешнее)

    def time_ms(self):
        """Виртуальное время с точностью до инструкций внутри текущего тика."""
        return max(0.0, self.now_ms - self.tick_ms + (self.instr - self.instr_at_tick) / float(self.instr_per_ms))

    def counter(self, addr):
        """Свободный счётчик таймера (eMIOS): считает вниз от периода, единицы — такты канала."""
        period, per_tick = self.counters[addr]
        return (period - int(self.time_ms() / self.tick_ms * per_tick)) % (period + 1)

    # ------------------------------------------------------------ CAN
    NM_RANGE = (0x500, 0x53F)                         # кадры сетевого менеджмента принимает буфер 14 (свои прерывания 25/34)

    @classmethod
    def rx_order(cls, ident):
        """Какие приёмные буферы годятся кадру: 14 — только для 0x500…0x53F, 15 — для остальных."""
        return (14,) if cls.NM_RANGE[0] <= ident <= cls.NM_RANGE[1] else (15,)

    def _rx_slot(self, ctrl, order):
        def code(n):
            return (int.from_bytes(self.uc.mem_read(ctrl + MB_BASE + n * MB_SIZE, 2), "big") >> 8) & 0xF
        bus = 0 if ctrl == CAN[0] else 1
        flags = self.iflag[bus]                       # только модель: в памяти после записи прошивки лежит «сырое» значение
        for n in order:
            if code(n) == RX_EMPTY:
                return n
        for n in order:                              # уже обработан прошивкой, но не перевооружён
            if code(n) == RX_FULL and not (flags >> n) & 1 and self._mb_free(bus, n):
                return n
        return None

    def _mb_free(self, bus, n):
        """Приёмный буфер можно занимать под следующий кадр. Прошивка снимает флаг буфера сразу после чтения id — до того,
        как побайтно скопирует данные (FUN_00020cdc); у настоящего контроллера следующий кадр ложится в другой буфер
        FIFO, а здесь буфер один, и кадр, пришедший в это время, писался поверх читаемого: в ОЗУ оказывалась смесь
        двух кадров (в копии 050 — шесть байтов кадра 220, в копии 048 — нулевой режим питания), из-за чего лампы,
        палитра и режим питания мигали. Буфер занят, пока не прочитаны все байты данных кадра; страховка на случай,
        когда прошивка читает меньше байтов, чем DLC, — RX_GRACE_MS виртуального времени с момента приёма."""
        if not self.mb_unread.get((bus, n)):
            return True
        return self.time_ms() - self.mb_put_at.get((bus, n), -1e9) > RX_GRACE_MS

    def _mb_read(self, uc, access, address, size, value, user):
        """Прошивка читает данные приёмного буфера 14/15: отметить прочитанные байты."""
        for bus, ctrl in CAN.items():
            base = ctrl + MB_BASE
            if base <= address < base + MB_COUNT * MB_SIZE:
                off, n = address - base, (address - base) // MB_SIZE
                unread = self.mb_unread.get((bus, n), 0)
                if unread:
                    self.mb_unread[(bus, n)] = unread & ~((((1 << size) - 1) << (off % MB_SIZE - 8)) & 0xFF)
                return

    def _rx_ready(self):
        """В очереди есть кадр и для него есть свободный буфер его шины (дешёвая проверка — вызывается часто)."""
        for bus in CAN:
            q = self.rx_queue[bus]
            if not q or self.time_ms() < self.bus_free[bus]:
                continue
            tried = set()
            for ident, _ in q:
                order = self.rx_order(ident)
                if order in tried:
                    continue
                tried.add(order)
                if self._rx_slot(CAN[bus], order) is not None:
                    return True
        return False

    def can_send(self, bus, ident, data, source="node"):
        """Кадр на шину: попадает в свободный приёмный буфер контроллера и порождает прерывание. source — кто его
        послал: "node" — узел расписания (его слышит и on_bus), "adapter" — виртуальный адаптер (он слышит
        собственные кадры сам, как контроллер CAN на настоящей шине)."""
        data = bytes.fromhex(data.replace(" ", "")) if isinstance(data, str) else bytes(data)
        if bus not in CAN:
            return False
        if source != "adapter":
            if self.on_bus:
                self.on_bus(bus, ident, data)
        elif self.on_bus_tx:
            self.on_bus_tx(bus, ident, data)
        self.map_page(CAN[bus])
        self.rx_queue[bus].append((ident, data))
        self.flush_rx()
        self.rx_frames.append((self.now_ms, bus, ident, data))
        return True

    def _adc_done(self, channel):
        """Преобразование закончилось: результат в +0x14, бит «готово», прерывание, если оно разрешено."""
        value = self.adc_inputs.get(channel, self.adc_default) & 0x3FF
        self.uc.mem_write(ADC + 0x14, struct.pack(">I", value))
        done = self.uc.mem_read(ADC + 0x0F, 1)[0] | 1
        self.uc.mem_write(ADC + 0x0F, bytes([done]))
        self.adc_log.append((self.now_ms, channel, value))
        if self.uc.mem_read(ADC + 0x0E, 1)[0] & 1:
            self.pending[ADC_FIQ] = "adc"

    def flush_tx(self):
        """Кадры «в эфире» переданы: контроллер взводит флаг готовности буфера."""
        due = [w for w in self.tx_active if w[2] <= self.now_ms]
        if due:
            self.tx_active = [w for w in self.tx_active if w[2] > self.now_ms]
            for bus, buf, _ in due:
                self._tx_done(bus, buf)

    def flush_rx(self):
        """Кадры из очереди — в освободившиеся приёмные буферы; застрявший кадр не держит остальные."""
        for bus in CAN:
            q = self.rx_queue[bus]
            rest = collections.deque()
            while q:
                if self.time_ms() < self.bus_free[bus]:   # шина занята — кадр придёт, когда освободится
                    rest.extend(q)
                    break
                ident, data = q.popleft()
                if self._rx_slot(CAN[bus], self.rx_order(ident)) is not None:
                    self._put(bus, ident, data)
                    self.bus_free[bus] = self.time_ms() + self.tx_ms
                    self.stats["rx"] += 1
                else:
                    rest.append((ident, data))
                    self.stats["rx_blocked"] += 1
            self.rx_queue[bus] = rest

    def _put(self, bus, ident, data):
        ctrl = CAN[bus]
        buf = self._rx_slot(ctrl, self.rx_order(ident))
        self.uc.mem_write(ctrl + MB_BASE + buf * MB_SIZE,
                          struct.pack(">HHHH", (RX_FULL << 8) | (len(data) & 0xF), 0, (ident << 2) & 0x1FFC, 0)
                          + (data + b"\x00" * 8)[:8])
        self.set_iflag(bus, self.iflag[bus] | (1 << buf))
        self.mb_unread[(bus, buf)], self.mb_put_at[(bus, buf)] = (1 << len(data)) - 1, self.time_ms()
        self.pending.setdefault(NM_FIQ[bus] if buf == 14 else CAN_FIQ[bus], "rx")

    def every(self, bus, ident, data, period_ms, name="", phase_ms=None):
        """Кадр расписания: период в мс виртуального времени; данные — строка hex или функция t_мс → строка (периодические
        кадры с мигающими полями). Фаза (старт) по умолчанию раскидана по id — узлы шины
        не шлют одновременно, а пачка кадров в один момент ломает чтение буфера (см. flush_rx)."""
        phase = (ident * 2654435761) % int(period_ms) if phase_ms is None else phase_ms
        self.schedules.append([bus, ident, data, period_ms, self.now_ms + phase, name])

    # ------------------------------------------------------------ цикл
    def call_stack(self, limit=80, sp=None):
        """Адреса возврата в стеке (имена FUN_xxxxxx+N), от вершины вниз; для остановок и разборов аварий."""
        sp = self.uc.reg_read(UC_ARM_REG_SP) if sp is None else sp
        out = []
        for i in range(limit):
            x = int.from_bytes(self.mem(sp + 4 * i, 4), "big")
            if 0x14000 <= x < 0xC0000 and x & 1:
                name = function_name(x)
                if name:
                    out.append("%s+%d" % (name, (x & ~1) - int(name[4:], 16)))
        return out

    def pc_now(self):
        cpsr = self.uc.reg_read(UC_ARM_REG_CPSR)
        return self.uc.reg_read(UC_ARM_REG_PC) | (1 if cpsr & 0x20 else 0)

    def _exec(self, begin, until, count):
        """Нативный прогон: до count инструкций или до адреса until (возврат из FIQ)."""
        try:
            self.uc.emu_start(begin, until, 0, count)
            return True
        except UcError as e:
            self.error = str(e) + ("; ОЗУ 48 КБ: выход за 0x4000BFFF" if os.environ.get("CPSIM_RAM48") and "memory" in str(e) else "")
            self.log("!! стоп: %s pc=%08X%s, след: %s" % (e, self.uc.reg_read(UC_ARM_REG_PC), " (FIQ %s)" % [f[0] for f in self.frames] if self.frames else "",
                                                               self.trail_text() if self.trail else "-"))
            return False

    def _slice(self, count):
        """Один нативный кусочек: время идёт по инструкциям. Возврат из FIQ узнаём по хуку кода на
        «subs pc,lr,#4» (останавливать по адресу нельзя: until срабатывает только на границах блоков, а эта
        инструкция — середина блока); до конца кусочка поток успевает выполнить ещё несколько инструкций —
        процессор уже в восстановленном контексте, отличается только наша бухгалтерия."""
        if not self.started:
            self.started = True
            begin = RESET
        elif self.boundary == 0:
            begin = STUB
            self.boundary = None
        else:
            begin = self.pc_now()
            if begin == 0 and self.tolerate_null and (self.uc.reg_read(UC_ARM_REG_LR) & 1) and 0x14000 <= self.uc.reg_read(UC_ARM_REG_LR) < 0xC0000:
                # вызов по нулевому указателю (обычно через венеер «bx r4» после bl): вернуть управление вызывающему, как будто
                # процедура ничего не сделала; место — в журнал. Так UI не останавливается на объекте без метода отрисовки.
                lr = self.uc.reg_read(UC_ARM_REG_LR)
                self.null_calls[lr] += 1
                if self.null_calls[lr] <= 2:
                    self.log("вызов по нулевому указателю из %s+%d — пропущен%s" % (function_name(lr), (lr & ~1) - int(function_name(lr)[4:], 16), "" if self.null_calls[lr] == 1 else " (дальше — молча)"))
                self.boundary = None
                self.uc.reg_write(UC_ARM_REG_PC, lr)
                begin = lr
            if begin == 0:
                self.error = "pc0"
                self.pc0_info = self.call_stack()
                self.log("!! переход на адрес 0 (сбой прошивки или модели): lr=%08X, стек: %s" % (
                    self.uc.reg_read(UC_ARM_REG_LR), " < ".join(self.pc0_info[-9:])))
                return "error"
        in_fiq = self.in_fiq
        if not self._exec(begin, 0, count):
            return "error"
        self.instr += count
        self._advance_time()
        if in_fiq and self.at_return:
            if self.uc.reg_read(UC_ARM_REG_PC) == FIQ_RETURN:   # счёт закончился ровно перед инструкцией
                if not self._exec(FIQ_RETURN, 0, 1):
                    return "error"
                self.instr += 1
            self.stop_reason = "fiq_return"
            return "fiq_return"
        return "slice"

    def run(self, instructions):
        """До instructions инструкций; по дороге — всё доставимое (в том числе вложенно). False — авария (см. error, events)."""
        deadline = self.instr + instructions
        while self.instr < deadline and not self.error:
            if self.stop_reason == "fiq_return":      # сначала закрыть вернувшиеся прерывания, потом принимать новое
                while self.at_return and self.frames:
                    self.at_return -= 1
                    self.fiq_returned()
                self.at_return = 0
                self.stop_reason = None
                continue
            if self.pending and not self.masked():
                self.deliver()
                if self.error:
                    return False
                if self._slice(self.slice_fiq) == "error":   # сразу первый кусочек: заглушка и вход в обработчик запретят прерывания
                    return False
                continue
            if self._rx_ready():
                self.flush_rx()
                continue
            if time.time() > self.wall_deadline:
                self.error = "wall"
                self.log("!! сторожевые часы в цикле: pc=%08X%s" % (self.uc.reg_read(UC_ARM_REG_PC), " (FIQ)" if self.in_fiq else ""))
                return False
            if self.stop_reason == "stop_pc":
                break
            limit = min(deadline - self.instr, self.slice_fiq if self.in_fiq else self.slice_thread)
            if limit <= 0:
                break
            reason = self._slice(limit)
            if reason == "error":
                return False
            if self.in_fiq and self.instr - self._fiq_start >= self.fiq_limit:
                self.error = "fiq_limit"
                self.log("!! FIQ %d не завершился за %d инструкций (глубина %d), pc=%08X" % (
                    self.frames[-1][0], self.fiq_limit, len(self.frames), self.uc.reg_read(UC_ARM_REG_PC)))
                return False
        return not self.error

    def _tick(self):
        """Один системный тик: время сдвинулось, передачи дошли, тик и кадры расписания — в ожидание."""
        self.now_ms += self.tick_ms
        self.flush_tx()
        self.raise_fiq(TICK_FIQ, "tick")
        if self.cmp_b_at is not None and self.now_ms >= self.cmp_b_at:     # совпадение B: звонок сделал шаг (точность — тик)
            self.cmp_b_at = None
            self.map_page(EMIOS_TICK + 4)
            if self.u32(EMIOS_TICK + 4) & 8:            # прерывание B разрешено (бит 3 в +4: старт программы/ноты ставит, стоп снимает)
                self.raise_fiq(CHIME_FIQ, "chime")
        for s in self.schedules:
            if self.now_ms >= s[4]:
                self.can_send(s[0], s[1], s[2](self.now_ms) if callable(s[2]) else s[2])   # данные-функция считаются при отправке
                s[4] = self.now_ms + s[3]

    def _advance_time(self):
        """Время идёт вместе с инструкциями — и внутри прерываний: иначе машина задач, живущая в FIQ, не увидит тиков."""
        while self.instr - self.instr_at_tick >= self.tick_instr:
            self.instr_at_tick += self.tick_instr
            self._tick()

    def run_ms(self, ms):
        """Продвинуть виртуальное время на ms (порциями примерно по тику, чтобы хост регулярно получал управление)."""
        target = self.now_ms + ms - 1e-9
        while self.now_ms < target and not self.error:
            if not self.run(max(4000, self.tick_instr)):
                return False
        return not self.error

    def boot(self, max_ms=4000):
        """Старт: сброс и инициализация по виртуальному времени, пока прошивка не выйдет в холостой цикл."""
        idle = [0]
        uc = self.uc

        def on_idle(uc_, address, size, user):
            idle[0] += 1
        hook = uc.hook_add(UC_HOOK_CODE, on_idle, begin=IDLE_BLOCK, end=IDLE_BLOCK + 1)
        for _ in range(int(max_ms / self.tick_ms)):
            if not self.run_ms(self.tick_ms):
                break
            if idle[0] >= 20:
                break
        uc.hook_del(hook)
        self.blocks[IDLE_BLOCK] = idle[0]
        self.log("boot: t=%.0f мс, instr=%d, fiq=%s, mask=%X, can=%s, err=%s" % (
            self.now_ms, self.instr, dict(self.fiq_count), self.int_mask, self.can_started, self.error))
        return not self.error

    def enable_fast_copy(self, address=COPY16, instr_per_word=5):
        """«Показать кадр» одной операцией. FUN_00036410(src=r0, dst=r1) — «пока r2++ < N: *dst++ = *src++», N = 48 000
        полусловов из литерала (5 инструкций на полуслово). FUN_00036428 зовёт её с задним и передним буферами контроллера
        дисплея, и это ≈ треть времени цикла UI. Хук на входе делает копию, ставит регистры, как после цикла, и
        останавливает прогон: следующий кусочек начнётся с адреса возврата. Пропущенные инструкции прибавляются к счётчику —
        виртуальное время идёт как раньше."""
        n = int.from_bytes(self.uc.mem_read(address + 0x2B0, 4), "big")     # литерал FUN_00036410: число полусловов

        def on_copy(uc, address_, size, user):
            src, dst = uc.reg_read(A.UC_ARM_REG_R0), uc.reg_read(A.UC_ARM_REG_R1)
            try:
                data = bytes(uc.mem_read(src, 2 * n))
                uc.mem_write(dst, data)
            except UcError:
                return                                      # не похоже на копию — пусть исполняется по-настоящему
            uc.reg_write(A.UC_ARM_REG_R3, int.from_bytes(data[-2:], "big"))
            uc.reg_write(A.UC_ARM_REG_R0, (src + 2 * n) & 0xFFFFFFFF)
            uc.reg_write(A.UC_ARM_REG_R1, (dst + 2 * n) & 0xFFFFFFFF)
            uc.reg_write(A.UC_ARM_REG_R2, n)
            self.instr += instr_per_word * n + 4
            self.stats["fast_copy"] += 1
            uc.reg_write(A.UC_ARM_REG_PC, uc.reg_read(A.UC_ARM_REG_LR))   # с битом Thumb: по чётному адресу продолжило бы в ARM
            uc.emu_stop()

        self.uc.hook_add(UC_HOOK_CODE, on_copy, begin=address, end=address + 1)

    def enable_block_hook(self, coverage=False):
        """Точный (и медленный) режим: хук на каждый базовый блок — след, покрытие, счётчик блоков, остановка по stop_pc."""
        if self.block_hook is not None:
            return
        self.coverage = set() if coverage else self.coverage

        def on_block(uc, address, size, user):
            try:
                if self.at_return:
                    self.at_return = 0
                self.instr_acc += size
                self.trail.append((address, self.in_fiq))
                if self.coverage is not None:
                    self.coverage.add(address)
                if self.in_fiq:
                    self.fiq_blocks[address] += 1
                    return
                self.blocks[address] += 1
                if address == self.stop_pc:
                    self.stop_reason = "stop_pc"
                    uc.emu_stop()
            except Exception as e:                        # hook не имеет права падать молча
                self.error = "hook: %s" % e
                uc.emu_stop()
        self.block_hook = self.uc.hook_add(UC_HOOK_BLOCK, on_block)
        self.slice_thread, self.slice_fiq = 64, 64       # чтобы блочный хук видел каждый блок вовремя

    def trail_text(self):
        """Последние блоки перед аварией; штрих — блок выполнялся внутри прерывания."""
        return " ".join("%08X%s" % (a, "'" if f else "") for a, f in list(self.trail)[-28:])

    def eeprom_dump(self, lo=0, size=None):
        """Содержимое EEPROM строкой hex (по умолчанию целиком)."""
        data = bytes(self.i2c.eeprom[lo:None if size is None else lo + size])
        return " ".join("%02X" % b for b in data)

    def patch(self, address, data):
        """Правка кода в памяти образа (файл не трогается) со сбросом кэша трансляции: без этого Unicorn
        продолжает исполнять уже переведённый блок со старыми байтами."""
        self.uc.mem_write(address, data)
        self.uc.ctl_remove_cache(address & ~0xFFF, (address & ~0xFFF) + 0x1000)
        self.uc.ctl_flush_tb()

    def mem(self, address, size):
        return bytes(self.uc.mem_read(address, size))

    def u8(self, address):
        return self.mem(address, 1)[0]

    def u16(self, address):
        return int.from_bytes(self.mem(address, 2), "big")

    def u32(self, address):
        return int.from_bytes(self.mem(address, 4), "big")

    def buzzer(self):
        """Выход звонка: {"on", "hz", "duty", "slot"} — играет ли пьезоизлучатель на ножке PA7, частота и заполнение ШИМ
        (тактовая 48 МГц, как у eMIOS; прескалер — 2^(биты 26…27 управления)) и номер звонка (0…30) в диспетчере."""
        def rd(address, size):                        # страница периферии отображается при первом обращении прошивки — до него её нет
            self.map_page(address)
            return int.from_bytes(self.mem(address, size), "big")
        ctrl = rd(PWM_CHIME + 0xC, 4)
        on = bool(rd(PIN_A7_FUNC, 2) & 0x80) and bool(ctrl & 8)
        period = rd(PWM_CHIME + 4, 4) + 1
        duty = rd(PWM_CHIME, 4) + 1
        hz = 48000000.0 / (period * (1 << ((ctrl >> 26) & 3))) if period > 1 else 0.0
        return {"on": on and duty > 0, "hz": round(hz), "duty": round(min(1.0, duty / float(period)), 3),
                "slot": self.u8(0x400097ED)}


DEFAULT_REGS = [
    (0xFC088005, Reg(ones=0x80)),                               # синтезатор: защёлка
    (0xFC088003, Reg(ones=0x08)),
    (0xFC094000, Reg(ones=0x0100, selfclear=0x0200, size=2)),   # MSCAN MM-CAN: синхронизация есть, сброс сам
    (0xFC0A0000, Reg(ones=0x0100, selfclear=0x0200, size=2)),   # MSCAN MS-CAN
]
EMIOS_COUNTER = (0xFC08C0A8, 0x1FFFE0, 48000)       # канал 2 eMIOS: свободный счётчик вниз, 48000 тактов на тик (как у тикового канала)
