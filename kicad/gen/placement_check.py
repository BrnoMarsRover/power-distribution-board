#!/usr/bin/env python3
"""Picture of every polarized part as it must stand on the board, to hold beside JLCPCB's placement preview.
Writes kicad/fab/jlc/placement_check.html (one file, no network). Run after gen/jlc_export.py.

Left: the parts whose zero angle in JLC's library is not proven (gen/jlc_rotation.json, "proven": false) first, then the
proven ones. Right: KiCad's render of that side, zoomed to the part, with pin 1 / + / the cathode marked.

    python3 kicad/gen/placement_check.py
"""
import base64, csv, io, json, subprocess, tempfile
from pathlib import Path
import pcbnew
from PIL import Image
import jlc_export as je

ROT, OUT, mm = je.ROT, je.OUT, pcbnew.ToMM
SHUNT = ("C2073667", "C4175647", "C2093761")
PX = 2000


def look(ref, code, fp):
    """(marker text, pad the marker stands on, what must be seen)"""
    if code in SHUNT:
        return "S", "2", "4-terminal shunt: the two small sense contacts must lie on the two small pads"
    if ref[0] == "J":
        if "XT" in fp:
            return "+", "1" if "XT90" in fp else "2", "cut corners = minus. On this board they always point RIGHT, away from the +"
        if "USB" in fp:
            return "A1", "A1", "upright socket: A1 on the marked pad (the other way round fits too and works the same)"
        return "1", "1", "pin 1 on the marked pad; the open side / key as in the picture"
    if ref[0] == "C":
        return "+", "1", "plus leg on the marked pad, the stripe (minus) on the other side"
    if ref[0] == "D":
        return "K", "1", "stripe (cathode) on the marked pad" if "LED" not in fp else "cathode mark on the marked pad"
    if "TDSON" in fp:
        return "1", "1", "pin 1 dot on the marked pad; the big metal pad on the large copper area"
    if "TO-263" in fp or "TO-252" in fp:
        return "1", "1", "metal tab on the big pad, the legs on the two small ones"
    return "1", "1", "pin 1 dot on the marked pad"


def render(side):
    with tempfile.TemporaryDirectory() as t:
        subprocess.run(["kicad-cli", "pcb", "render", "--side", side, "--quality", "basic", "--background", "transparent",
                        "-w", "2600", "--height", "2600", "-o", f"{t}/a.png", str(je.BOARD)], check=True, capture_output=True)
        im = Image.open(f"{t}/a.png").convert("RGBA")
    # the board fills the solid middle of the picture; a connector may stick out, so take the board's edge from its rows
    a = im.split()[3].point(lambda v: 255 if v > 250 else 0)
    im = im.crop(a.getbbox())
    bg = Image.new("RGB", im.size, "white")
    bg.paste(im, mask=im.split()[3])
    b = io.BytesIO()
    bg.resize((PX, PX)).save(b, "WEBP", quality=82)
    return im.size, "data:image/webp;base64," + base64.b64encode(b.getvalue()).decode()


def main():
    b = pcbnew.LoadBoard(str(je.BOARD))
    bb = b.GetBoardEdgesBoundingBox()
    x0, y0, w = mm(bb.GetX()), mm(bb.GetY()), mm(bb.GetWidth())
    F = {f.GetReference(): f for f in b.GetFootprints()}
    cpl = {r["Designator"]: r for r in csv.DictReader((OUT / "cpl_jlc.csv").open())}
    groups = []
    for r in csv.DictReader((OUT / "bom_jlc.csv").open()):
        code = r["LCSC Part #"]
        if code not in ROT and code not in SHUNT:
            continue
        info = ROT.get(code, {"proven": False, "why": "no public copy found (4-terminal: the sense contacts must meet the small pads)"})
        for side in ("Top", "Bottom"):
            parts = []
            for ref in r["Designator"].split(","):
                if cpl[ref]["Layer"] != side:
                    continue
                f = F[ref]
                mark, num, text = look(ref, code, r["Footprint"])
                pads = [p for p in f.Pads() if p.GetNumber() == num]
                X = lambda v: (x0 + w - mm(v)) if side == "Bottom" else mm(v) - x0
                q = f.GetBoundingBox(False)
                parts.append({"ref": ref, "x": X(q.GetCenter().x), "y": mm(q.GetCenter().y) - y0,
                              "w": mm(q.GetWidth()), "h": mm(q.GetHeight()), "rot": cpl[ref]["Rotation"],
                              "px": X(pads[0].GetPosition().x), "py": mm(pads[0].GetPosition().y) - y0,
                              "ps": mm(min(pads[0].GetSize().x, pads[0].GetSize().y))})
            if parts:
                groups.append({"part": r["Comment"].split(" (")[0].split(",")[0], "code": code, "side": side, "mark": mark, "text": text,
                               "ok": bool(info["proven"]), "why": info["why"], "parts": parts})
    prio = {"J": 0, "C": 1, "Q": 2, "U": 3, "D": 4, "R": 5}
    groups.sort(key=lambda g: (g["ok"], prio.get(g["parts"][0]["ref"][0], 9), g["part"]))
    data = {"w": w, "groups": groups, "img": {}}
    for side in ("Top", "Bottom"):
        size, data["img"][side] = render(side.lower())
        assert abs(size[0] - size[1]) < 12, f"{side}: the board outline was not found in the render {size}"
    html = (Path(__file__).resolve().parent / "placement_check_template.html").read_text().replace("/*DATA*/", json.dumps(data))
    (OUT / "placement_check.html").write_text(html)
    n = [sum(len(g["parts"]) for g in groups if g["ok"] is k) for k in (False, True)]
    print(f"{len(groups)} groups; parts to check {n[0]}, proven {n[1]}; {OUT / 'placement_check.html'}")


if __name__ == "__main__":
    main()
