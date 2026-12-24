"""Кадр дисплея из снимка сценария в PNG (чистый Python): usage: fbpng.py <out.png> [t-сек] [zoom]"""
import faulthandler, os, sys, struct, zlib, time
faulthandler.dump_traceback_later(float(os.environ.get("WALL", "200")) + 5, exit=True)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scenario

def png(path, fb, w=400, h=240, zoom=3):
    """8 бит на пиксель (индекс палитры) → оттенки серого; память зеркальна по обеим осям (FUN_0003cc5c)."""
    rows = []
    for y in range(h):
        row = bytearray()
        src = fb[(h - 1 - y) * w:(h - 1 - y) * w + w]
        for idx in reversed(src):
            v = int(255 * ((idx / 255.0) ** 0.55))        # фон 0x0B тёмный, текст 0x7C светлый
            row += bytes((v, v, v)) * zoom
        for _ in range(zoom):
            rows.append(b"\x00" + bytes(row))
    raw = b"".join(rows)
    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    data = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w * zoom, h * zoom, 8, 2, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b"")
    open(path, "wb").write(data)
    import collections
    hist = collections.Counter(fb)
    return hist.most_common(12)


if __name__ == "__main__":
    out = sys.argv[1]
    t = float(sys.argv[2]) if len(sys.argv) > 2 else 8
    zoom = int(sys.argv[3]) if len(sys.argv) > 3 else 3
    c = scenario.build(state_dir=scenario.STATE_DIR)
    scenario.start(c)
    shots = [x for x in os.environ.get("AT", "").split(",") if x]
    times = [float(x) for x in shots] or [t]
    last = 0
    for tt in times:
        c.wall_deadline = time.time() + 60
        c.run_ms(tt * 1000 - last)
        last = tt * 1000
        s = scenario.snapshot(c)
        root, ext = os.path.splitext(out)
        png("%s%s%s" % (root, ("-%g" % tt) if len(times) > 1 else "", ext), s["fb"], zoom=zoom)
        print("t=%.1f лампы %s стрелки %s дисплей %02X" % (tt, scenario.lamps_on(s), s["needles"], s["display"]))
