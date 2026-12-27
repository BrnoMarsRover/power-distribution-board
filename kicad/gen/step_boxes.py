#!/usr/bin/env python3
"""Simple 3D bodies (coloured boxes, STEP AP214) for parts whose model KiCad's library does not ship.

    python3 kicad/gen/step_boxes.py        # writes kicad/ext/BMR.3dshapes/*.step

Outlines follow the footprints' fab layer; heights are approximate. Good for looking at the board, not for fitting an enclosure.
"""
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "ext" / "BMR.3dshapes"
METAL, BLACK, DARK, WHITE, GREEN, GOLD = (.78, .78, .8), (.1, .1, .1), (.2, .2, .22), (.93, .93, .9), (.1, .35, .2), (.83, .69, .3)


def step(name, boxes):
    """boxes: (x0, y0, z0, x1, y1, z1, colour) in mm, y up as KiCad's 3D models have it"""
    L = []

    def e(s):
        L.append(s)
        return f"#{len(L)}"
    ctx_app = e("APPLICATION_CONTEXT('automotive design')")
    e(f"APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,{ctx_app})")
    prod = e(f"PRODUCT('{name}','{name}','',({e(f'PRODUCT_CONTEXT({chr(39)*2},{ctx_app},{chr(39)}mechanical{chr(39)})')}))")
    form = e(f"PRODUCT_DEFINITION_FORMATION('','',{prod})")
    pdef = e(f"PRODUCT_DEFINITION('design','',{form},{e(f'PRODUCT_DEFINITION_CONTEXT({chr(39)}part definition{chr(39)},{ctx_app},{chr(39)}design{chr(39)})')})")
    shape = e(f"PRODUCT_DEFINITION_SHAPE('','',{pdef})")
    mm = e("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))")
    rad = e("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))")
    sr = e("(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())")
    unc = e(f"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),{mm},'distance_accuracy_value','')")
    ctx = e(f"(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT(({unc})) "
            f"GLOBAL_UNIT_ASSIGNED_CONTEXT(({mm},{rad},{sr})) REPRESENTATION_CONTEXT('',''))")
    pt = lambda p: e("CARTESIAN_POINT('',(%.4f,%.4f,%.4f))" % tuple(p))
    dr = lambda d: e("DIRECTION('',(%.1f,%.1f,%.1f))" % tuple(d))
    solids, styled = [], []
    for x0, y0, z0, x1, y1, z1, col in boxes:
        P = [(x, y, z) for z in (z0, z1) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
        cp = [pt(p) for p in P]
        vx = [e(f"VERTEX_POINT('',{c})") for c in cp]
        edges = {}

        def edge(a, b):
            k = (min(a, b), max(a, b))
            if k not in edges:
                i, j = k
                d = [P[j][n] - P[i][n] for n in range(3)]
                s = max(abs(v) for v in d)
                ln = e(f"LINE('',{cp[i]},{e(f'VECTOR({chr(39)*2},{dr([v / s for v in d])},1.)')})")
                edges[k] = e(f"EDGE_CURVE('',{vx[i]},{vx[j]},{ln},.T.)")
            return e(f"ORIENTED_EDGE('',*,*,{edges[k]},{'.T.' if a < b else '.F.'})")
        faces = []
        for q, n in (((0, 3, 2, 1), (0, 0, -1)), ((4, 5, 6, 7), (0, 0, 1)), ((0, 1, 5, 4), (0, -1, 0)),
                     ((1, 2, 6, 5), (1, 0, 0)), ((2, 3, 7, 6), (0, 1, 0)), ((3, 0, 4, 7), (-1, 0, 0))):
            loop = e(f"EDGE_LOOP('',({','.join(edge(q[i], q[(i + 1) % 4]) for i in range(4))}))")
            ref = (1, 0, 0) if n[0] == 0 else (0, 1, 0)
            pl = e(f"PLANE('',{e(f'AXIS2_PLACEMENT_3D({chr(39)*2},{cp[q[0]]},{dr(n)},{dr(ref)})')})")
            faces.append(e(f"ADVANCED_FACE('',({e(f'FACE_OUTER_BOUND({chr(39)*2},{loop},.T.)')}),{pl},.T.)"))
        so = e(f"MANIFOLD_SOLID_BREP('',{e(f'CLOSED_SHELL({chr(39)*2},({chr(44).join(faces)}))')})")
        solids.append(so)
        c = e("COLOUR_RGB('',%.3f,%.3f,%.3f)" % col)
        fa = e(f"FILL_AREA_STYLE('',({e(f'FILL_AREA_STYLE_COLOUR({chr(39)*2},{c})')}))")
        ss = e(f"SURFACE_SIDE_STYLE('',({e(f'SURFACE_STYLE_FILL_AREA({fa})')}))")
        st = e(f"PRESENTATION_STYLE_ASSIGNMENT(({e(f'SURFACE_STYLE_USAGE(.BOTH.,{ss})')}))")
        styled.append(e(f"STYLED_ITEM('',({st}),{so})"))
    ax = e(f"AXIS2_PLACEMENT_3D('',{pt((0, 0, 0))},{dr((0, 0, 1))},{dr((1, 0, 0))})")
    rep = e(f"ADVANCED_BREP_SHAPE_REPRESENTATION('',({','.join([ax] + solids)}),{ctx})")
    e(f"SHAPE_DEFINITION_REPRESENTATION({shape},{rep})")
    e(f"MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',({','.join(styled)}),{ctx})")
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / f"{name}.step").write_text(
        "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('simple body'),'2;1');\n"
        f"FILE_NAME('{name}.step','2026-12-27',('Brno Mars Rover'),(''),'step_boxes.py','','');\n"
        "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\nENDSEC;\nDATA;\n"
        + "\n".join(f"#{i}={s};" for i, s in enumerate(L, 1)) + "\nENDSEC;\nEND-ISO-10303-21;\n")
    print(name, len(boxes), "boxes")


def chip(L_, W, H, end, body):
    """two-terminal chip: metal ends, coloured body"""
    a, w = L_ / 2, W / 2
    return [(-a, -w, 0, -a + end, w, H, METAL), (a - end, -w, 0, a, w, H, METAL), (-a + end, -w + .05, .05, a - end, w - .05, H - .03, body)]


def main():
    step("PTC_2920", chip(7.4, 5.3, 1.1, .7, GREEN))
    step("PTC_1812", chip(4.5, 3.2, 1.0, .5, GREEN))
    # Littelfuse OMNI-BLOK 154: black block 9.7 x 5.0 mm, clips at both ends, the NANO2 fuse on top
    step("Fuseholder_Littelfuse_154", [(-4.87, -2.52, 0, 4.87, 2.52, 1.4, BLACK), (-4.87, -2.52, 1.4, -3.6, 2.52, 3.8, BLACK), (3.6, -2.52, 1.4, 4.87, 2.52, 3.8, BLACK),
                                       (-3.6, -1.35, 1.4, -2.0, 1.35, 4.0, METAL), (2.0, -1.35, 1.4, 3.6, 1.35, 4.0, METAL), (-2.0, -1.3, 1.45, 2.0, 1.3, 3.95, WHITE)])
    # Keystone 5015: a bent strip
    step("TestPoint_Keystone_5015", [(-1.7, -.89, 0, -.9, .89, .2, METAL), (.9, -.89, 0, 1.7, .89, .2, METAL), (-1.1, -.89, .2, -.9, .89, 1.5, METAL),
                                     (.9, -.89, .2, 1.1, .89, 1.5, METAL), (-1.1, -.89, 1.5, 1.1, .89, 1.7, METAL)])
    # upright USB-C socket: shell 8.3 x 4.3 mm, open at the top, tongue inside
    h, a, b, t = 10.5, 4.15, 2.15, .25          # LCSC lists 10.5 mm
    step("USB_C_GT-USB-7051A", [(-a, -b, .1, a, -b + t, h, METAL), (-a, b - t, .1, a, b, h, METAL), (-a, -b + t, .1, -a + t, b - t, h, METAL),
                                (a - t, -b + t, .1, a, b - t, h, METAL), (-a + t, -b + t, .1, a - t, b - t, 4.0, BLACK), (-3.3, -.35, 4.0, 3.3, .35, h - .7, BLACK),
                                (-2.9, -.37, 5.5, 2.9, .37, h - 1.2, GOLD)])


if __name__ == "__main__":
    main()
