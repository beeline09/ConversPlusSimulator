"""Прогон сценария без окна: usage: scenrun.py [сек] [state-dir]"""
import faulthandler, os, sys, time
faulthandler.dump_traceback_later(float(os.environ.get("WALL", "120")) + 5, exit=True)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scenario
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 8
state = sys.argv[2] if len(sys.argv) > 2 else scenario.STATE_DIR
c = scenario.build(state_dir=state)
scenario.start(c)
t0 = time.time()
last = 0
while c.now_ms < secs * 1000 and not c.error:
    c.wall_deadline = time.time() + 30
    c.run_ms(500)
    s = scenario.snapshot(c)
    if int(c.now_ms) // 1000 != last:
        last = int(c.now_ms) // 1000
        print("t=%5.0f (%.1f с) сост %02X дисплей %02X лампы %s стрелки %s err=%s" % (c.now_ms, time.time() - t0, s["state"], s["display"],
              "".join(str(x) for x in s["lamps"]) + "/pin%d" % s["pin"], s["needles"], c.error), flush=True)
print("итог: t=%.0f за %.1f с (×%.2f к реальному времени), err=%s" % (c.now_ms, time.time() - t0, c.now_ms / 1000.0 / max(0.001, time.time() - t0), c.error))
for e in scenario.event_tail(c, 10):
    print("  ", e[:200])
scenario.save_eeprom(c)
