#!/usr/bin/env python3
"""Генерирует docs/ai-agents/03-signals.md — таблицу выключателей «Сигналы автомобиля» из scenario.SIGNALS
(биты кадров MS-CAN, диапазоны, as-built, подсказки). Запускать после изменения SIGNALS:

    venv/bin/python -I tools/gen_signal_doc.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scenario  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "docs", "ai-agents", "03-signals.md")


def fields(spec):
    out = []
    for f in spec.get("fields", []):
        bits = str(f["bits"])
        text = "`%03X` байт %d" % (f["frame"], f["byte"])
        if f["bits"] == 1:
            text += ", бит %d" % f["shift"]
        else:
            text += ", биты %d…%d" % (f["shift"], f["shift"] + f["bits"] - 1)
        if f.get("const") is not None:
            text += " (постоянно %d)" % f["const"]
        if f.get("value_shift"):
            text += ", значение << %d" % f["value_shift"]
        out.append(text)
    return "; ".join(out)


def kind(spec):
    k = spec["kind"]
    if k == "toggle":
        return "включён → %s, выключен → %s" % (spec["on"], spec["off"]) + (" (мигает в такте 400/400 мс)" if spec.get("blink") else "")
    if k == "slider":
        return "ползунок %s…%s %s, шаг %s" % (spec["min"], spec["max"], spec.get("unit", ""), spec.get("step"))
    if k == "choice":
        text = "выбор: " + ", ".join("%s — %s" % (v, name) for v, name in spec["options"])
        if spec.get("asbuilt") is not None and spec.get("values"):
            text += "; вариант сам ставит as-built `0x%03X`: %s (заводское %s)" % (
                spec["asbuilt"], ", ".join("%s→%s" % (k, v) for k, v in spec["values"].items()), spec.get("factory"))
        return text
    if k == "asbuilt":
        on = spec.get("values") or {}
        return "конфигурация: включён → as-built `0x%03X` = %s (заводское %s)" % (spec["nvm"], ", ".join("%s" % v for v in on.values()) or "?", spec.get("factory"))
    return k


def main():
    lines = ["# 03. Выключатели «Сигналы автомобиля» (генератор: `tools/gen_signal_doc.py`)", "",
             "Каждый выключатель страницы меняет поля кадров MS-CAN (`SIGNALS` в `tools/scenario.py`); что показать, решает",
             "прошивка. Биты — в кадре, байт и бит которого названы; кадр шлётся с периодом расписания (`scenario.py`),",
             "поворотники — в такте мигания 400/400 мс.", ""]
    for group in scenario.signal_meta():
        lines += ["## %s" % group["name"], ""]
        if group.get("note"):
            lines += [group["note"], ""]
        lines += ["| выключатель | что задаёт | поле кадра | что делает прошивка |", "|---|---|---|---|"]
        for s in group["signals"]:
            full = scenario.SIGNALS[s["name"]]            # meta() отдаёт странице без полей — биты берём из SIGNALS
            tip = (s.get("tip") or "").replace("|", "\\|")
            extra = ""
            if s["kind"] == "custom":
                extra = "кадр `%03X` каждые %d мс" % (full["frame"], full["period"])
            lines.append("| `%s`<br>%s | %s | %s%s | %s |" % (s["name"], s["label"], kind(full), fields(full), ("<br>" + extra) if extra else "", tip))
        lines.append("")
    with open(OUT, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("written", OUT)


if __name__ == "__main__":
    main()
