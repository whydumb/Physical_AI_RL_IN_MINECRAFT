#!/usr/bin/env python3
"""pushBench의 CSV로 '미는 시점 × 세기' 결과 그림(SVG)을 만든다. 표준 라이브러리만 쓴다.

    ./gradlew :core:pushBench --args="--csv ../docs/data/push_sweep.csv"
    python3 tools/plot_push_sweep.py docs/data/push_sweep.csv docs/images/push_sweep.svg

    ./gradlew :core:pushBench --args="--collide --csv ../docs/data/collide_sweep.csv"
    python3 tools/plot_push_sweep.py docs/data/collide_sweep.csv docs/images/collide_sweep.svg --unit "m/s"

가로는 보행 위상(한 주기 40칸), 세로는 세기, 칸 색은 결과다. 맨 위 두 줄은 그 위상에서 어느 발이
땅에 닿아 있었는지 보여 준다.
"""
import argparse
import csv
from collections import defaultdict
from xml.sax.saxutils import escape

# 한 색상의 밝기 단계로 순서(버팀 < 미복원 < 넘어짐)를 나타낸다.
OUTCOME_COLOR = {"STOOD": "#84b9f3", "DRIFTING": "#257de0", "FELL": "#0e3d7e", "FELL_BEFORE_PUSH": "#0e3d7e"}
LEGEND = [("STOOD", "버팀"), ("DRIFTING", "미복원 (안 넘어졌지만 계속 밀려감)"), ("FELL", "넘어짐")]
INK, INK2, AXIS, CONTACT = "#191919", "#666666", "#c2c2c2", "#666666"
CELL_W, CELL_H, GAP = 15, 18, 2
LEFT, TOP, PANEL_GAP = 78, 84, 52
FONT = "font-family=\"'Noto Sans KR','Malgun Gothic','Apple SD Gothic Neo',sans-serif\""


def text(x, y, s, size=12, fill=INK, anchor="start", weight="normal"):
    return (f'<text x="{x}" y="{y}" font-size="{size}" fill="{fill}" text-anchor="{anchor}" '
            f'font-weight="{weight}" {FONT}>{escape(str(s))}</text>')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("svg")
    ap.add_argument("--controller", default="policy")
    ap.add_argument("--friction", default=None, help="이 마찰계수의 줄만 그린다 (기본: 파일의 첫 값)")
    ap.add_argument("--unit", default="N")
    ap.add_argument("--title", default=None)
    a = ap.parse_args()

    rows = [r for r in csv.DictReader(open(a.csv, encoding="utf-8")) if r["controller"] == a.controller]
    if not rows:
        raise SystemExit(f"{a.controller} 줄이 없습니다")
    friction = a.friction or rows[0]["friction"]
    rows = [r for r in rows if float(r["friction"]) == float(friction)]

    directions = list(dict.fromkeys(r["direction"] for r in rows))
    forces = sorted({float(r["force_n"]) for r in rows})
    phases = sorted({float(r["phase"]) for r in rows})
    cell = {(r["direction"], float(r["force_n"]), float(r["phase"])): r["outcome"] for r in rows}
    contact = {float(r["phase"]): (r["left_contact"] == "1", r["right_contact"] == "1") for r in rows}
    stood = defaultdict(int)
    for r in rows:
        stood[(r["direction"], float(r["force_n"]))] += r["outcome"] == "STOOD"

    grid_w = len(phases) * CELL_W
    grid_h = len(forces) * CELL_H
    contact_h = 2 * 14 + 8
    panel_h = contact_h + grid_h + 30
    width = LEFT + grid_w + 70
    height = TOP + len(directions) * (panel_h + PANEL_GAP) + 10
    fmt = (lambda f: f"{f:g}")

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="{width}" height="{height}">',
           f'<rect width="{width}" height="{height}" fill="#ffffff"/>',
           text(16, 24, a.title or f"{a.controller}: 미는 시점(보행 위상)과 세기에 따른 결과", 15, weight="bold")]
    lx = 16
    present = {r["outcome"] for r in rows}
    for key, label in LEGEND:
        if key not in present and key != "FELL":
            continue
        out.append(f'<rect x="{lx}" y="36" width="12" height="12" rx="2" fill="{OUTCOME_COLOR[key]}"/>')
        out.append(text(lx + 17, 46, label, 11, INK2))
        lx += 17 + 11 * len(label) + 18
    out.append(f'<rect x="{lx}" y="39" width="12" height="6" fill="{CONTACT}"/>')
    out.append(text(lx + 17, 46, "발이 땅에 닿음", 11, INK2))

    y0 = TOP
    for d in directions:
        out.append(text(16, y0 - 6, d, 13, weight="bold"))
        # 발 접촉 띠
        for row, name in enumerate(("왼발", "오른발")):
            cy = y0 + row * 14
            out.append(text(LEFT - 8, cy + 9, name, 10, INK2, "end"))
            for i, ph in enumerate(phases):
                if contact[ph][row]:
                    out.append(f'<rect x="{LEFT + i * CELL_W}" y="{cy + 2}" width="{CELL_W}" height="6" fill="{CONTACT}"/>')
        gy = y0 + contact_h
        for j, f in enumerate(reversed(forces)):
            cy = gy + j * CELL_H
            out.append(text(LEFT - 8, cy + CELL_H / 2 + 4, f"{fmt(f)} {a.unit}", 11, INK2, "end"))
            for i, ph in enumerate(phases):
                o = cell.get((d, f, ph))
                if o:
                    out.append(f'<rect x="{LEFT + i * CELL_W}" y="{cy}" width="{CELL_W - GAP}" height="{CELL_H - GAP}" '
                               f'rx="2" fill="{OUTCOME_COLOR[o]}"><title>{escape(d)} {fmt(f)} {a.unit}, 위상 {ph:.3f}: {o}</title></rect>')
            out.append(text(LEFT + grid_w + 6, cy + CELL_H / 2 + 4, f"{stood[(d, f)]}/{len(phases)}", 11, INK))
        ay = gy + grid_h + 4
        out.append(f'<line x1="{LEFT}" y1="{ay}" x2="{LEFT + grid_w - GAP}" y2="{ay}" stroke="{AXIS}"/>')
        for frac in (0, 0.25, 0.5, 0.75, 1):
            x = LEFT + frac * (grid_w - GAP)
            out.append(f'<line x1="{x}" y1="{ay}" x2="{x}" y2="{ay + 4}" stroke="{AXIS}"/>')
            out.append(text(x, ay + 16, f"{frac:g}", 10, INK2, "middle"))
        y0 += panel_h + PANEL_GAP
    out.append(text(LEFT + grid_w / 2, y0 - PANEL_GAP + 8, "미는 순간의 보행 위상 (한 주기 0.8초)", 11, INK2, "middle"))
    out.append(text(LEFT + grid_w + 6, TOP + contact_h - 6, "버팀", 10, INK2))
    out.append("</svg>")
    open(a.svg, "w", encoding="utf-8").write("\n".join(out) + "\n")
    print(f"{a.svg}: {len(directions)}방향 × 세기 {len(forces)} × 시점 {len(phases)}")


if __name__ == "__main__":
    main()
