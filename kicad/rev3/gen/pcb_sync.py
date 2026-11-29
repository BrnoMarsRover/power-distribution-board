#!/usr/bin/env python3
"""Carry schematic changes onto the hand-made board (2026-11-29): what KiCad's Update PCB from Schematic does, scripted.

    python3 kicad/rev3/gen/pcb_sync.py [--place place.json]

Reads the schematic's netlist (kicad-cli), then on PowerBoard_rev3.kicad_pcb:
  - existing footprints: value, MPN, Description/Datasheet, DNP and every pad's net follow the schematic; pads whose
    net changed are listed (their copper has to be fixed by hand);
  - new footprints are loaded and linked to their symbols (as pcb_import.py does), then placed from --place
    ({ref: [x, y, rot, "F"|"B"]}, page mm) or parked right of the outline.
Footprints that left the schematic are reported, not deleted. Tracks and zones are not touched.
"""
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from kisym import find, parse, unq  # noqa: E402

PROJ = HERE.parent
BOARD = PROJ / "PowerBoard_rev3.kicad_pcb"
SCH = PROJ / "PowerBoard_rev3.kicad_sch"
MM = pcbnew.FromMM
STOCK_FP = Path("/usr/share/kicad/footprints")


def lib_dir(lib):
    return PROJ / "PowerBoard_rev3.pretty" if lib == "PowerBoard_rev3" else STOCK_FP / f"{lib}.pretty"


def field(node, key):
    f = find(node, key)
    return unq(f[0][1]) if f and len(f[0]) > 1 else ""


def netlist():
    with tempfile.TemporaryDirectory() as d:
        out = Path(d) / "n.net"
        subprocess.run(["kicad-cli", "sch", "export", "netlist", "-o", str(out), str(SCH)], check=True,
                       capture_output=True)
        return parse(out.read_text())


def main():
    place = {}
    if "--place" in sys.argv:
        place = json.loads(Path(sys.argv[sys.argv.index("--place") + 1]).read_text())
    board = pcbnew.LoadBoard(str(BOARD))
    tree = netlist()
    comps = find(find(tree, "components")[0], "comp")
    nets = find(find(tree, "nets")[0], "net")
    netinfo = {n.GetNetname(): n for n in board.GetNetInfo().NetsByName().values()}
    pad_net = {}
    for n in nets:
        name = field(n, "name")
        if name not in netinfo:
            ni = pcbnew.NETINFO_ITEM(board, name)
            board.Add(ni)
            netinfo[name] = ni
        for node in find(n, "node"):
            pad_net[(field(node, "ref"), field(node, "pin"))] = netinfo[name]
    have = {f.GetReference(): f for f in board.GetFootprints()}
    seen, changed, added = set(), [], []
    park_x = 230.0
    for c in comps:
        ref, value, fpid = field(c, "ref"), field(c, "value"), field(c, "footprint")
        seen.add(ref)
        props = {field(p, "name"): field(p, "value") for p in find(c, "property")}
        flds = {field(f, "name"): (unq(f[2]) if len(f) > 2 else "") for f in find(find(c, "fields")[0], "field")}
        fp = have.get(ref)
        if fp is None:
            lib, name = fpid.split(":", 1)
            fp = pcbnew.FootprintLoad(str(lib_dir(lib)), name)
            if fp is None:
                raise SystemExit(f"{ref}: footprint {fpid} not found")
            fp.SetFPID(pcbnew.LIB_ID(lib, name))
            fp.SetReference(ref)
            sp = find(c, "sheetpath")[0]
            fp.SetPath(pcbnew.KIID_PATH(f"{field(sp, 'tstamps')}{field(c, 'tstamps')}"))
            fp.SetSheetname(props.get("Sheetname", ""))
            fp.SetSheetfile(props.get("Sheetfile", ""))
            board.Add(fp)
            if ref in place:
                x, y, rot, side = place[ref]
                if side == "B":
                    fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
                fp.SetOrientationDegrees(rot)
                fp.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
            else:
                fp.SetPosition(pcbnew.VECTOR2I(MM(park_x), MM(60 + 6 * len(added))))
            added.append(ref)
        elif fp.GetFPID().GetUniStringLibItemName() != fpid.split(":", 1)[1]:
            print(f"!! {ref}: footprint changed to {fpid}: swap it by hand")
        fp.SetValue(value)
        for key in ("Datasheet", "Description"):
            fp.SetField(key, flds.get(key, ""))
        mpn = props.get("MPN", "") or flds.get("MPN", "")
        if mpn:
            fp.SetField("MPN", mpn)
            fp.GetField("MPN").SetVisible(False)
            fp.GetField("MPN").SetLayer(pcbnew.F_Fab if fp.GetLayer() == pcbnew.F_Cu else pcbnew.B_Fab)
        fp.SetDNP("dnp" in props)
        fp.SetExcludedFromBOM("exclude_from_bom" in props)
        for pad in fp.Pads():
            ni = pad_net.get((ref, pad.GetNumber()))
            if ni is None or not pad.GetNumber():
                continue
            if pad.GetNetname() != ni.GetNetname():
                if ref not in added:
                    changed.append((ref, pad.GetNumber(), pad.GetNetname(), ni.GetNetname()))
                pad.SetNet(ni)
    # a net whose every pad moved to one new net was renamed (KiCad names nets after a pad): its tracks, vias and
    # zones follow; other changes (a pad leaving a net) are left for the hand fix
    moves = {}
    for ref, num, old, new in changed:
        moves.setdefault(old, set()).add(new)
    renamed = {}
    for old, news in moves.items():
        left = [p for f in board.GetFootprints() for p in f.Pads() if p.GetNetname() == old]
        if not left and len(news) == 1:
            renamed[old] = netinfo[next(iter(news))]
    for t in list(board.GetTracks()) + list(board.Zones()):
        if t.GetNetname() in renamed:
            t.SetNet(renamed[t.GetNetname()])
    for old, ni in renamed.items():
        print(f"renamed {old} -> {ni.GetNetname()} (copper follows)")
    gone = sorted(r for r, f in have.items() if r not in seen and not f.IsBoardOnly())
    board.Save(str(BOARD))
    print(f"added {len(added)}: {' '.join(added)}")
    print(f"pads with a new net ({len(changed)}):")
    for ref, num, old, new in changed:
        print(f"   {ref}.{num}: {old} -> {new}")
    if gone:
        print("not in the schematic any more:", " ".join(gone))


if __name__ == "__main__":
    main()
    sys.stdout.flush()
    os._exit(0)          # pcbnew can crash tearing down at exit, after the save
