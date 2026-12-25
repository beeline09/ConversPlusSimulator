#!/usr/bin/env python3
"""Шаблон прибора из фотографии: чистый прибор без стрелок, осей и горящих индикаторов, чтобы поверх рисовать свои.

    venv/bin/python -I tools/make_template.py

Исходник — web/cluster-photo.jpg: приборка Convers+, из которой стрелки уже удалены (это сделал автор проекта). В нём
остались оси стрелок и горящие значки. Из него собирается cluster-template.png:
  * затираются четыре оси и значки в цифлатах: затёртое заполняется гладким полем цвета лица цифлата (нормированная свёртка
    соседних пикселей; риски, подписи, кромки и цветные ореолы за образец не берутся, чтобы не тянулись полосами);
  * пять горящих значков в плашке над дисплеем (с отражениями на окантовке) заполняются по строкам — линейно между
    профилями чистых колонок по краям пролёта, со сдвигом краёв выемки (линза к краям сужится);
  * поле дисплея заливается чёрным — туда страница рисует кадр прошивки;
  * фон вокруг прибора (чистый чёрный, соединённый с краем кадра) становится прозрачным;
  * горящие значки сохраняются в web/icons.png как спрайты (яркость → прозрачность, цвет — как на фото): страница
    рисует их, когда прошивка зажигает соответствующую лампу; печатный значок бензоколонки — перекрашенным в янтарный.
Центры вращения — центры оставшихся осей: вокруг них риски и кольца цифлатов концентричны; шкалы — углы подписей,
измеренные от этих центров (углы математические: против часовой, y вверх; по часовой — меньше). Всё задано в пикселях
исходника, web/layout.json получает геометрию в пикселях шаблона — его читает страница.
Нужен Pillow (venv/bin/pip install pillow) — только для этого скрипта, самой эмуляции он не нужен.
"""
import json
import math
import os
import statistics

from PIL import Image, ImageChops, ImageDraw, ImageFilter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WEB = os.path.join(ROOT, "web")
PHOTO = os.path.join(WEB, "cluster-photo.jpg")
TEMPLATE = os.path.join(WEB, "cluster-template.png")
ICONS = os.path.join(WEB, "icons.png")
LAYOUT = os.path.join(WEB, "layout.json")
SCALE = 1.2                                                  # 1280×720 → прибор шириной ~1415
CROP = (50, 116, 1229, 609)                                  # прибор в исходнике: x 50…1229, y 116…609
LCD = (413, 309, 784, 501)                                   # видимая часть дисплея
FB_ASPECT = 400 / 240.0                                      # кадр прошивки 400×240: вписывается по высоте, по бокам остаётся поле
STRIP = (425, 190, 862, 272)                                 # плашка индикаторов над дисплеем
STRIP_FILL = (194, 274)                                      # строки, где затираются огни плашки (с отражениями на окантовке)
FACE_MAX = 75                                                # ярче этого — риски, подписи, кромки: не образец фона цифлата
# оставшиеся на фото оси (центр) и что затереть вокруг (радиус)
OLD_HUBS = [(350.7, 412.7, 31), (938.3, 410.4, 31), (898.4, 469.3, 23), (976.5, 468.4, 23)]
# горящие значки: пять в плашке (x центра) и два в левом цифлате (рамки)
LIT_STRIP_X = [523.8, 566.9, 694.3, 735.3, 777.9]
LIT_DIAL_BOXES = [(274, 336, 326, 376), (274, 433, 328, 483)]
# те же значки как спрайты: имя → (рамка в пикселях исходника, центр значка, принудительный цвет или None). Для плашки взяты
# пролёты целиком — с отражениями на окантовке; бензоколонка напечатана белой и перекрашивается
SPRITES = {
    "abs": ((503, 196, 546, 272), (523.8, 232), None),
    "esp": ((546, 196, 588, 272), (566.9, 232), None),
    "airbag": ((672, 196, 716, 272), (694.3, 232), None),
    "mil": ((715, 196, 758, 272), (735.3, 232), None),
    "oil": ((757, 196, 801, 272), (777.9, 232), None),
    "lowBeam": ((281, 341, 317, 370), (299, 355), None),
    "parkingBrake": ((282, 439, 320, 477), (300, 457.5), None),
    "lowFuel": ((897, 474, 928, 502), (912, 488), (255, 176, 0)),
}
# центры вращения стрелок в исходнике (пиксели), длина пера до кончика, шапка вдоль стрелки [от, до] (минус — позади оси)
# и её ширина, ширина пера у шапки и у кончика, радиус оси — тоже в пикселях исходника. Шапка и перо — по фото со стрелками
NEEDLES = {
    "tacho":  {"hub": (350.7, 412.7), "length": 108.0, "cap": (-15.1, 15.1), "capWidth": 20.2, "shaft": (11.3, 5.2), "hubRadius": 18.0},
    "speedo": {"hub": (936.0, 408.0), "length": 100.0, "cap": (-15.1, 15.1), "capWidth": 20.2, "shaft": (11.3, 5.2), "hubRadius": 18.0},
    "fuel":   {"hub": (898.4, 469.3), "length": 42.0, "cap": (-10.7, 10.7), "capWidth": 14.2, "shaft": (8.1, 5.6), "hubRadius": 12.0},
    "temp":   {"hub": (976.5, 468.4), "length": 42.0, "cap": (-10.7, 10.7), "capWidth": 14.2, "shaft": (8.1, 5.6), "hubRadius": 12.0},
}
# шкалы по печати: «величина → угол». Обороты линейны (6300 об/мин = 193,7°); спидометр нелинейный — по центрам подписей;
# у мини-цифлатов величина — шаги двигателя прошивки (полный бак 940, пустой 0; температура: 432…480 шагов — норма)
DIALS = {
    "tacho":  {"unit": "rpm", "table": [[0, 270.9], [6000, 86.2]]},
    "speedo": {"unit": "kmh", "table": [[0, 213.9], [20, 194.0], [40, 176.7], [60, 160.4], [80, 143.2], [100, 122.8], [120, 98.1],
                                        [140, 75.4], [160, 55.3], [180, 36.7], [200, 20.2], [220, 4.8], [240, -12.3], [260, -28.1]]},
    "fuel":   {"unit": "steps", "table": [[0, 220.5], [107, 226.0], [181, 235.0], [452, 256.8], [880, 290.0], [940, 296.2]]},
    "temp":   {"unit": "steps", "table": [[0, 225.0], [432, 267.0], [480, 272.0], [804, 299.0], [924, 313.7], [1000, 317.0]]},
}
# места индикаторов (центры в пикселях исходника); плашка — по горящим значкам самого исходника
SLOTS = {
    "strip":   {"y": 232, "xs": [524, 567, 609, 651, 694, 736, 778]},
    "tach":    None,                       # ровная дуга вокруг оси тахометра — см. tach_arc()
    # поворотники: пара симметрична оси спидометра, между стрелками промежуток шириной ≈ 1,5 стрелки — как на приборке
    # автора (там они ниже оси, здесь внизу мини-цифлаты топлива и температуры, поэтому пара стоит выше оси)
    "speedo":  {"indicatorLeft": (1036.2 / SCALE + CROP[0], 308.4 / SCALE + CROP[1]),
                "indicatorRight": (1090.2 / SCALE + CROP[0], 308.4 / SCALE + CROP[1]), "lowFuel": (912, 488)},
}
# шесть значков левого цифлата на настоящей приборке стоят ровной дугой вокруг оси тахометра: через 32,5°, симметрично
# горизонтали, на радиусе 0,70 длины пера (фото приборки автора в режиме «LED test», 2026-12-25)
TACH_ARC = (75.0, 8.75, 32.5)             # радиус в пикселях исходника, угол первого значка, шаг (градусы от «12 часов» против часовой)
TACH_ARC_ORDER = ("highBeam", "lowBeam", "frontFog", "rearFog", "parkingBrake", "battery")   # сверху вниз; подтвердил владелец 2026-12-25


def tach_arc():
    """Центры шести значков левого цифлата: дуга вокруг оси тахометра (x вправо, y вниз — угол против часовой)."""
    r, first, step = TACH_ARC
    cx, cy = NEEDLES["tacho"]["hub"]
    out = {}
    for i, name in enumerate(TACH_ARC_ORDER):
        a = math.radians(first + step * i)
        out[name] = (round(cx - r * math.sin(a), 1), round(cy - r * math.cos(a), 1))
    return out


SLOTS["tach"] = tach_arc()


def rect_mask(size, rect, inset=0):
    m = Image.new("L", size, 0)
    ImageDraw.Draw(m).rectangle((rect[0] + inset, rect[1] + inset, rect[2] - inset, rect[3] - inset), fill=255)
    return m


def channel_extremes(img):
    """Карты максимума и минимума каналов (для цветности пикселя)."""
    r, g, b = img.split()
    return ImageChops.lighter(ImageChops.lighter(r, g), b), ImageChops.darker(ImageChops.darker(r, g), b)


def smooth_field(img, valid, box, passes=(4, 12, 40), min_weight=100):
    """Гладкое поле по годным пикселям valid внутри box: нормированная свёртка (сумма годных / их вес), радиус растёт,
    пока пиксель не наберёт вес min_weight. Возвращает копию img, где каждый пиксель box заменён средним окружения."""
    x0, y0, x1, y1 = box
    valid = ImageChops.multiply(valid, rect_mask(img.size, box))
    field = img.copy()
    fp = field.load()
    done = Image.new("L", img.size, 0)
    dp = done.load()
    for radius in passes:
        weight = valid.filter(ImageFilter.GaussianBlur(radius))
        sums = [ImageChops.multiply(ch, valid).filter(ImageFilter.GaussianBlur(radius)) for ch in img.split()]
        wp, sp = weight.load(), [ch.load() for ch in sums]
        for y in range(y0, y1):
            for x in range(x0, x1):
                if not dp[x, y] and wp[x, y] > min_weight:
                    f = 255.0 / wp[x, y]
                    fp[x, y] = tuple(min(255, int(s[x, y] * f)) for s in sp)
                    dp[x, y] = 255
    return field


def erase_strip(img):
    """Плашка: пролёты с огнями (значки + отражения на окантовке) заполняются по строкам — линейно между профилями
    чистых колонок по краям пролёта (медиана четырёх колонок, сглаженная по пяти строкам). Выемка к краям линзы сужается,
    поэтому профили краёв сдвигаются по вертикали пропорционально положению колонки (верх и низ — порознь), иначе края
    выемки смазываются. У краёв пролёта заполнение плавно сменяется оригиналом — без вертикального шва."""
    out = img.copy()
    px, op = img.load(), out.load()
    spans = []
    for x in LIT_STRIP_X:
        lo, hi = int(x - 32), int(x + 32)
        if spans and lo <= spans[-1][1] + 6:
            spans[-1][1] = hi
        else:
            spans.append([lo, hi])
    y0, y1 = STRIP_FILL
    mask = Image.new("L", img.size, 0)
    fade = 12

    def sample(col, y):
        """Цвет профиля в дробной строке y — линейно между соседними строками (сдвиг краёв дробный, без ступенек)."""
        i = int(y)
        f = y - i
        if f < 1e-6 or i + 1 > y1:
            return col[min(i, y1)]
        return [a + (b - a) * f for a, b in zip(col[i], col[i + 1])]

    def profile(xs):
        """Профиль колонки: сглаженный по вертикали цвет (по y) и границы выемки (первая и последняя тёмная строка)."""
        col = {y: [statistics.median(px[x, y][c] for x in xs) for c in range(3)] for y in range(y0 - 3, y1 + 4)}
        col = {y: [sum(col[yy][c] for yy in range(y - 2, y + 3)) / 5.0 for c in range(3)] for y in range(y0, y1 + 1)}
        dark = [y for y in range(y0, y1 + 1) if sum(col[y]) / 3 < 60]
        return col, dark[0], dark[-1]

    for lo, hi in spans:
        left, top_l, bot_l = profile(range(lo - 7, lo - 3))
        right, top_r, bot_r = profile(range(hi + 4, hi + 8))
        n = hi - lo + 1
        for i, x in enumerate(range(lo, hi + 1)):
            t = (i + 1.0) / (n + 1)
            mid = ((top_l + bot_l) / 2.0) * (1 - t) + ((top_r + bot_r) / 2.0) * t
            for y in range(y0, y1 + 1):
                d_top, d_bot = t * (top_r - top_l), t * (bot_r - bot_l)
                if y <= mid:                                    # верхняя половина: границы сдвигаются как верх выемки
                    yl, yr = y - d_top, y + (1 - t) * (top_r - top_l)
                else:
                    yl, yr = y - d_bot, y + (1 - t) * (bot_r - bot_l)
                lv, rv = sample(left, min(max(yl, y0), y1)), sample(right, min(max(yr, y0), y1))
                op[x, y] = tuple(int(round(a + (b - a) * t)) for a, b in zip(lv, rv))
        ImageDraw.Draw(mask).rectangle((lo + fade, y0, hi - fade, y1), fill=255)
        for i in range(fade):                                     # у краёв пролёта плотность растёт от 0 до 1
            ImageDraw.Draw(mask).rectangle((lo + i, y0, lo + i, y1), fill=int(255 * (i + 1) / (fade + 1)))
            ImageDraw.Draw(mask).rectangle((hi - i, y0, hi - i, y1), fill=int(255 * (i + 1) / (fade + 1)))
    return Image.composite(out, img, mask.filter(ImageFilter.GaussianBlur(1.0)))


def erase_shapes(img, mask, box):
    """Затереть замаскированное (оси, значки) гладким полем цвета лица цифлата. Годные пиксели — серые, не яркие и не
    рядом с маской (риски, подписи, кромки и цветные ореолы за образец не берутся, чтобы не тянулись полосами)."""
    mx, mn = channel_extremes(img)
    grey = ImageChops.subtract(mx, mn).point(lambda v: 255 if v < 10 else 0)
    dark = img.convert("L").point(lambda v: 255 if v < FACE_MAX else 0)
    valid = ImageChops.multiply(ImageChops.multiply(grey, dark), ImageChops.invert(mask.filter(ImageFilter.MaxFilter(15))))
    field = smooth_field(img, valid, box, passes=(10, 30, 80), min_weight=40)
    soft = mask.filter(ImageFilter.MaxFilter(5)).filter(ImageFilter.GaussianBlur(1.5))
    return Image.composite(field, img, soft)


def make_sprites(photo):
    """Лист спрайтов: каждый значок — RGBA, прозрачность по яркости над фоном (≤ 34 — фон), цвет нормирован на полную
    яркость (отсветы и ореолы на фото темнее ядра, а гореть должны одинаково); серые пиксели окантовки — прозрачные.
    Возвращает (лист, {имя: [x, y, w, h, cx, cy]}): рамка спрайта в листе и центр значка внутри спрайта)."""
    px = photo.load()
    tiles = {}
    for name, (box, centre, colour) in SPRITES.items():
        tile = photo.crop(box).convert("RGBA")
        tp = tile.load()
        avg, weight = [0.0, 0.0, 0.0], 0.0
        for y in range(tile.height):
            for x in range(tile.width):
                r, g, b = px[box[0] + x, box[1] + y][:3]
                m, mn = max(r, g, b), min(r, g, b)
                a = max(0.0, min(1.0, (m - 34) / 201.0))
                if m - mn < 14 and m < 170:                       # серая окантовка плашки/цифлата — не значок
                    a = 0.0
                if colour:
                    rgb = colour
                elif m > 0:
                    rgb = (r * 255 // m, g * 255 // m, b * 255 // m)
                else:
                    rgb = (0, 0, 0)
                tp[x, y] = rgb + (int(a * 255),)
                if a > 0.2:
                    for c in range(3):
                        avg[c] += rgb[c] * a
                    weight += a
        dominant = tuple(int(v / weight) for v in avg) if weight else (255, 255, 255)
        for y in range(tile.height):                              # прозрачным пикселям — цвет значка (иначе интерполяция шумит)
            for x in range(tile.width):
                if tp[x, y][3] == 0:
                    tp[x, y] = dominant + (0,)
        tiles[name] = (tile.resize((round(tile.width * SCALE), round(tile.height * SCALE)), Image.LANCZOS),
                       [round((centre[0] - box[0]) * SCALE, 1), round((centre[1] - box[1]) * SCALE, 1)])
    sheet = Image.new("RGBA", (sum(t.width for t, _ in tiles.values()) + 4 * (len(tiles) + 1), max(t.height for t, _ in tiles.values()) + 8), (0, 0, 0, 0))
    out, x = {}, 4
    for name, (tile, centre) in tiles.items():
        sheet.paste(tile, (x, 4))
        out[name] = [x, 4, tile.width, tile.height, centre[0], centre[1]]
        x += tile.width + 4
    return sheet, out


def main():
    photo = Image.open(PHOTO).convert("RGB")
    base = photo.copy()
    size = base.size
    sheet, icons = make_sprites(photo)
    sheet.save(ICONS, optimize=True)
    # 1. плашка
    base = erase_strip(base)
    # 2. оси и значки в цифлатах
    mask = Image.new("L", size, 0)
    draw = ImageDraw.Draw(mask)
    for x, y, r in OLD_HUBS:
        draw.ellipse((x - r, y - r, x + r, y + r), fill=255)
    for box in LIT_DIAL_BOXES:
        draw.rectangle(box, fill=255)
    base = erase_shapes(base, mask, (230, 250, 1100, 600))
    # 3. прозрачный фон: всё чёрное, соединённое с углом кадра
    lum = base.convert("L")
    ImageDraw.floodfill(lum, (0, 0), 255, thresh=6)
    alpha = ImageChops.invert(lum).filter(ImageFilter.GaussianBlur(0.7))
    # 4. дисплей
    ImageDraw.Draw(base).rectangle(LCD, fill=(0, 0, 0))
    out_img = base.convert("RGBA")
    out_img.putalpha(alpha)
    out_img = out_img.crop(CROP)
    out_img = out_img.resize((round(out_img.width * SCALE), round(out_img.height * SCALE)), Image.LANCZOS)
    out_img.save(TEMPLATE, optimize=True)
    ox, oy = CROP[0], CROP[1]

    def pt(p):
        return [round((p[0] - ox) * SCALE, 1), round((p[1] - oy) * SCALE, 1)]

    def box(b):
        return [round((b[0] - ox) * SCALE, 1), round((b[1] - oy) * SCALE, 1), round((b[2] - ox) * SCALE, 1), round((b[3] - oy) * SCALE, 1)]

    def num(v):
        return round(v * SCALE, 1)

    lcd = box(LCD)
    fh = lcd[3] - lcd[1]
    fw = fh * FB_ASPECT
    slots = {group: ({"y": pt((0, g["y"]))[1], "xs": [pt((x, 0))[0] for x in g["xs"]]} if "xs" in g else
                     {k: pt(v) for k, v in g.items()}) for group, g in SLOTS.items()}
    layout = {
        "image": os.path.basename(TEMPLATE), "icons": os.path.basename(ICONS), "width": out_img.width, "height": out_img.height,
        "sprites": icons,
        "lcd": lcd, "fb": [round((lcd[0] + lcd[2] - fw) / 2, 1), lcd[1], round(fw, 1), fh], "strip": box(STRIP),
        "needles": {name: {"hub": pt(n["hub"]), "length": num(n["length"]), "cap": [num(n["cap"][0]), num(n["cap"][1])],
                           "capWidth": num(n["capWidth"]), "shaft": [num(n["shaft"][0]), num(n["shaft"][1])],
                           "hubRadius": num(n["hubRadius"]), "dial": DIALS[name]} for name, n in NEEDLES.items()},
        "slots": slots,
    }
    with open(LAYOUT, "w", encoding="utf-8") as f:
        json.dump(layout, f, ensure_ascii=False, indent=1)
    print("шаблон: %s %dx%d; геометрия: %s" % (TEMPLATE, out_img.width, out_img.height, LAYOUT))


if __name__ == "__main__":
    main()
