"""Refuse to export order files from a board whose SAVED zone fill is stale (added 2026-12-09).

The Gerber export plots the zone fill stored in the .kicad_pcb; it does not refill. A board saved after an edit
without a refill (2026-12-08: a new GND via inside the L3 +3V3 fill) exports shorted copper, and
`kicad-cli pcb drc --refill-zones` hides it. So the exporters run DRC on the board as saved, without refilling,
and stop on any error-severity violation or unconnected item.
"""
import json, subprocess, sys, tempfile
from pathlib import Path


def check_saved_fill(board):
    with tempfile.TemporaryDirectory() as d:
        rpt = Path(d) / "drc.json"
        subprocess.run(["kicad-cli", "pcb", "drc", "--format", "json", "--severity-error", "-o", str(rpt), str(board)],
                       check=True, capture_output=True, text=True)
        r = json.loads(rpt.read_text())
    bad = r.get("violations", []) + r.get("unconnected_items", [])
    if bad:
        for v in bad[:10]:
            where = "; ".join(f"{i.get('description', '')} @ ({i['pos']['x']:.2f}, {i['pos']['y']:.2f})"
                              for i in v.get("items", []))
            print(f"  {v.get('type')}: {v.get('description')}: {where}", file=sys.stderr)
        sys.exit(f"{board.name}: {len(bad)} DRC errors on the saved zone fill. Refill the zones (B in pcbnew), "
                 "save, and run DRC without --refill-zones before exporting.")
