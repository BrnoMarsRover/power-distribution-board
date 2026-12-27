#!/usr/bin/env python3
"""Sponsor logos (EasyEDA, JLCPCB) on the top silkscreen, beside the BMR logo. Run from the repo root with KiCad's Python:

    python3 kicad/gen/sponsor_logos.py

Reads the companies' own SVGs in gen/logos/ (easyeda.svg from prodocs.easyeda.com, jlcpcb.svg from jlcpcb.com, 2026-12-27),
writes one footprint each into PowerBoard_rev3.pretty and puts it on the board. Running it again replaces them.
Only the shape is used, in one colour; the proportions are never changed.
"""
import math
import re
import tempfile
import pcbnew

BOARD, LIB = "kicad/PowerBoard_rev3.kicad_pcb", "kicad/PowerBoard_rev3.pretty"
X0, Y0 = 50.0, 50.0
MM = pcbnew.FromMM
# name, svg, width mm, centre x, centre y (from the board's top left corner)
LOGOS = [("EasyEDA_Logo", "easyeda", 20.0, 62.3, 56.6), ("JLCPCB_Logo", "jlcpcb", 20.0, 62.3, 65.4)]


def contours(path):
    """Closed contours of an SVG file, curves flattened; absolute M L H V C Z only (all these files use)."""
    out, cur, p = [], [], (0.0, 0.0)
    for d in re.findall(r'\sd="([^"]+)"', open(path).read()):
        for cmd, arg in re.findall(r"([A-Za-z])([^A-Za-z]*(?:e-?\d+[^A-Za-z]*)*)", d):
            v = [float(x) for x in re.findall(r"-?\d*\.?\d+(?:e-?\d+)?", arg)]
            assert cmd in "MLHVCZ", cmd
            if cmd == "Z":
                out.append(cur)
                cur = []
            elif cmd in "ML":
                for i in range(0, len(v), 2):
                    p = (v[i], v[i + 1])
                    cur.append(p)
            elif cmd == "H":
                p = (v[-1], p[1])
                cur.append(p)
            elif cmd == "V":
                p = (p[0], v[-1])
                cur.append(p)
            else:
                for i in range(0, len(v), 6):
                    a, b, c, e = p, v[i:i + 2], v[i + 2:i + 4], v[i + 4:i + 6]
                    for k in range(1, 13):
                        t = k / 12
                        w = ((1 - t) ** 3, 3 * t * (1 - t) ** 2, 3 * t * t * (1 - t), t ** 3)
                        cur.append(tuple(w[0] * a[j] + w[1] * b[j] + w[2] * c[j] + w[3] * e[j] for j in (0, 1)))
                    p = (e[0], e[1])
        if cur:
            out.append(cur)
            cur = []
    return [c for c in out if len(c) > 2]


def poly(name, width):
    """The logo as polygons, `width` mm wide, centred on 0, 0 (even-odd fill)."""
    cs = contours(f"kicad/gen/logos/{name}.svg")
    xs, ys = [q[0] for c in cs for q in c], [q[1] for c in cs for q in c]
    k, mx, my = width / (max(xs) - min(xs)), (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
    res = pcbnew.SHAPE_POLY_SET()
    for c in cs:
        one = pcbnew.SHAPE_POLY_SET()
        one.NewOutline()
        for x, y in c:
            one.Append(MM((x - mx) * k), MM((y - my) * k))
        one.Simplify()
        res.BooleanXor(one)
    res.Simplify()
    return res


def main():
    io = pcbnew.PCB_IO_KICAD_SEXPR()
    fps = []
    for lib, svg, width, x, y in LOGOS:
        ps = poly(svg, width)
        fp = pcbnew.FOOTPRINT(None)
        fp.SetFPID(pcbnew.LIB_ID("PowerBoard_rev3", lib))
        fp.SetReference(lib)
        fp.SetValue(lib)
        for f in (pcbnew.FIELD_T_REFERENCE, pcbnew.FIELD_T_VALUE):
            fp.GetField(f).SetVisible(False)
        fp.SetAttributes(pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
        fp.SetAllowMissingCourtyard(True)
        ps.Fracture()
        for i in range(ps.OutlineCount()):
            s = pcbnew.PCB_SHAPE(fp, pcbnew.SHAPE_T_POLY)
            s.SetPolyShape(pcbnew.SHAPE_POLY_SET(ps.Outline(i)))
            s.SetFilled(True)
            s.SetWidth(0)
            s.SetLayer(pcbnew.F_SilkS)
            fp.Add(s)
        io.FootprintSave(LIB, fp)
        fps.append((lib, x, y))
    b = pcbnew.LoadBoard(BOARD)
    for f in [f for f in b.GetFootprints() if f.GetReference() in {n for n, _, _ in fps}]:
        b.Remove(f)
    for lib, x, y in fps:
        fp = io.FootprintLoad(LIB, lib)
        fp.SetFPID(pcbnew.LIB_ID("PowerBoard_rev3", lib))
        fp.SetPosition(pcbnew.VECTOR2I(MM(X0 + x), MM(Y0 + y)))
        b.Add(fp)
        bb = fp.GetBoundingBox(False)
        print(lib, [round(pcbnew.ToMM(v) - 50, 2) for v in (bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom())])
    # KiCad reorders the zones when it saves, so only the logo blocks are taken from its output: nothing else changes
    with tempfile.TemporaryDirectory() as d:
        b.Save(d + "/b.kicad_pcb")
        new = open(d + "/b.kicad_pcb").read()
    block = re.compile(r'\t\(footprint "PowerBoard_rev3:(?:%s)"\n.*?\n\t\)\n' % "|".join(n for n, _, _ in fps), re.S)
    old = block.sub("", open(BOARD).read())
    blocks = block.findall(new)
    assert len(blocks) == len(fps)
    i = old.index("\t(footprint ")
    open(BOARD, "w").write(old[:i] + "".join(blocks) + old[i:])


if __name__ == "__main__":
    main()
