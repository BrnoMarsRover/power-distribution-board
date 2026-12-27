#!/usr/bin/env python3
"""Does every part land on its pads the way JLCPCB will place it? Run after gen/jlc_export.py, before uploading:

    python3 kicad/gen/jlc_placement_test.py

gen/jlc_pads.json holds, per LCSC code, the pad centres of the footprint JLCPCB itself uses (source: JLCEDA/EasyEDA Official
Library, https://lceda.cn/, https://easyeda.com). This puts them at the position and angle of cpl_jlc.csv and compares them
with the board's pads: distance, pin names, and for the plugs which pad is plus. On 2026-12-27 the same sum gave the positions of JLCPCB's own order preview on all 489 parts compared,
bottom side included: a bottom part's angle counts counter-clockwise as seen from below.
A new LCSC code needs its line in jlc_pads.json first. Exit code 1 = at least one part is wrong.
"""
import csv, json, math, sys
from collections import defaultdict
from pathlib import Path
import pcbnew

KICAD = Path(__file__).resolve().parent.parent
LIB = json.loads((Path(__file__).resolve().parent / "jlc_pads.json").read_text())
FAR = 0.9                   # mm per pad; pad lengths differ between libraries, a wrong angle gives 1.3 mm or a wrong pin name
SHIFT = 0.25                # mm, the whole part off its pads
# Pin names JLCPCB's footprint numbers differently: ours -> theirs. Checked by hand on 2026-12-27 against the drawings.
SAME = {
    "C69300": {"2": "4"},                                                       # D2PAK tab
    "C19268045": {"1": "2", "2": "1"}, "C3040688": {"1": "2", "2": "1"},        # XT90: their 1 is at the cut corners (minus)
    "C19268037": {"1": "2", "2": "1"},                                          # XT60 male: their 2 is at the cut corners
    "C19268038": {"1": "-", "2": "+"},                                          # XT60 female
    "C108769": {"1": "2", "2": "1"},                                            # XT30 female: their 1 is plus
    "C5875730": {"1": "2", "2": "1"},                                           # red LED: their 1 is the anode
}
NO_POLARITY = ("R", "L", "F", "SW", "C_0", "C_1")


def main():
    mm = pcbnew.ToMM
    board = {f.GetReference(): f for f in pcbnew.LoadBoard(str(KICAD / "PowerBoard_rev3.kicad_pcb")).GetFootprints()}
    code = {r: x["LCSC Part #"] for x in csv.DictReader((KICAD / "fab/jlc/bom_jlc.csv").open()) for r in x["Designator"].split(",")}
    cpl = {x["Designator"]: x for x in csv.DictReader((KICAD / "fab/jlc/cpl_jlc.csv").open())}
    bad, missing, worst = [], defaultdict(list), 0
    for ref, row in cpl.items():
        c, f = code[ref], board[ref]
        if not LIB.get(c):
            missing[c].append(ref)
            continue
        x, y = float(row["Mid X"][:-2]), -float(row["Mid Y"][:-2])
        a, side = math.radians(float(row["Rotation"])), -1 if row["Layer"] == "Bottom" else 1
        theirs = [(n, x + side * (u * math.cos(a) + v * math.sin(a)), y - u * math.sin(a) + v * math.cos(a)) for n, u, v in LIB[c]]
        kelvin = "Kelvin" in f.GetFPIDAsString()                # pads 2/3 are copper tracks to the sense inputs
        ours = [(p.GetNumber(), mm(p.GetPosition().x), mm(p.GetPosition().y)) for p in f.Pads()
                if p.GetNumber() not in ("", "SH") and not (kelvin and p.GetNumber() in "23")]
        free = f.GetFPIDAsString().split(":")[-1].startswith(NO_POLARITY)
        off = []
        for n, px, py in ours:
            near = min(theirs, key=lambda t: math.dist(t[1:], (px, py)))
            gap = math.dist(near[1:], (px, py))
            if c == "C534334" and n == "5" and near[0] in "5678":   # TDSON-8 drain: one big pad here, 5-8 plus a pad there
                continue
            if gap > FAR:
                bad.append(f"{ref} ({c}): pad {n} is {gap:.2f} mm from the nearest contact")
                break
            if not free and near[0] != SAME.get(c, {}).get(n, n):
                bad.append(f"{ref} ({c}): contact {near[0]} would sit on pad {n}")
                break
            off.append((near[1] - px, near[2] - py))
        else:
            shift = math.hypot(*(sum(v) / len(off) for v in zip(*off)))
            if shift > SHIFT:
                bad.append(f"{ref} ({c}): the whole part sits {shift:.2f} mm off its pads")
            else:
                worst = max(worst, shift)
    for c, r in missing.items():
        print(f"no drawing for {c}: {', '.join(r)} (non-polar parts are fine; look at any other by eye)")
    print("\n".join(bad))
    print(f"{len(cpl)} parts, {len(set(code.values()))} codes: {len(bad)} wrong; largest shift of a good part {worst:.2f} mm")
    sys.exit(bool(bad))


if __name__ == "__main__":
    main()
