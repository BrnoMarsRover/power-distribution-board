#!/usr/bin/env python3
"""JLCPCB order files for the assembled board (decided 2026-11-26: JLC assembles both sides, through-hole included;
2 oz outer, 0.5 oz inner copper). Writes kicad/fab/jlc/:

  gerbers.zip               Gerbers (4 copper, mask, paste, silkscreen, outline) + Excellon drill (PTH / NPTH)
  bom_jlc.csv               Comment, Designator, Footprint, LCSC Part #   (one board's quantities)
  cpl_jlc.csv               Designator, Mid X, Mid Y, Layer, Rotation      (every BOM part, both sides)
  sourcing.md               what is substituted, global-sourced, or left out

LCSC numbers: gen/jlc_parts.json (looked up on jlcpcb.com by MPN, 2026-11-26), overridden by SUBSTITUTE where the
looked-up code had too little stock (same part under another code, or an equivalent: same value, package and
rating). JLC places at least its minimum quantity of a part (often 20) whatever the board count, so a line needs
max(minimum, boards x per-board quantity) in stock.
Left out of the assembly: parts with MPN "none: ..." (PCB pads, solder jumpers, wire bridges) and with them the Deans T
connectors (not sold by LCSC). All other connectors are soldered by JLC since 2026-12-27 (HAND_FIT is empty).
CPL positions are the middle of the parts' pads, which is where JLC's own footprints have their origin; see centres().
Rotations (2026-12-27): JLC turns ITS OWN library footprint, whose zero differs from KiCad's and even between parts in the
same package, and it counts a bottom-side part as seen from below. jlc_rotation.json holds, per LCSC code, the turn from
KiCad's footprint to JLC's (degrees, counter-clockwise, 0 = the same); see jlc_angle(). "at": "origin" = place it by
KiCad's footprint origin (the body's middle) instead of the pads' middle. gen/jlc_placement_test.py checks the result
against the pads of JLC's own footprints: run it after every export.

    python3 kicad/gen/jlc_export.py
"""
import csv, json, re, subprocess, sys, zipfile
from fab_guard import check_saved_fill
from pathlib import Path

REV = Path(__file__).resolve().parent.parent
BOARD, SCH = REV / "PowerBoard_rev3.kicad_pcb", REV / "PowerBoard_rev3.kicad_sch"
OUT = REV / "fab" / "jlc"
PARTS = json.loads((Path(__file__).resolve().parent / "jlc_parts.json").read_text())

# Not-fitted parts that are not PTCs: MPN -> why they are left off (default: sized once the loads are known)
DNP_WHY = {"1N5819HW-7-F": "fitted by hand only for a 12 V (D29) or 24 V (D30) power-button LED",
           "RC1206FR-074R7L": "boost snubber, by hand only if check B10 shows over 90 V",
           "C0805C471K1RACTU": "boost snubber, by hand only if check B10 shows over 90 V"}

# MPN -> (LCSC code, ordered part, why)
SUBSTITUTE = {
    "IPB042N10N3GATMA1": ("C69300", "IPB042N10N3G", "same part, the stocked code"),
    "XT90PB-M": ("C3040688", "XT90PB-M.G.Y", "same connector, gold-plated (Amass)"),
    "XT90PB-F": ("C19268045", "XT90PB-F.G.Y", "same connector, gold-plated (Amass)"),
    "XT30UPB-F": ("C108769", "XT30UPB-F30.G.Y", "same connector, gold-plated female (Amass)"),
    "AQY212S": ("C719754", "AQY212SX", "same part, tape and reel (picked from the 1/2-pin side)"),
    # JLC BOM match 2026-12-09 (12 / 68 needed, 11 / 5 in stock under the KEMET codes)
    "C0603C105K3RACTU": ("C29936", "Samsung CL10B105KA8NNNC", "1 uF 25 V X7R 0603"),
    "C0603C104K5RACTU": ("C14663", "Yageo CC0603KRX7R9BB104", "100 nF 50 V X7R 0603 (JLC basic part)"),
    "EEU-FC2A101": ("C5110675", "Rubycon 100ZLJ100M12.5X16", "100 uF 100 V low-impedance (FC class), 12.5 mm, 5 mm pitch"),
    "SMD2920B300TF/30": ("C22446884", "2920L300/30GR (LUTE)", "2920, 3 A hold / 5 A trip, 30 V, 12-48 mOhm (24 V outputs)"),
    "MF-LSMF300/16X-2": ("C719172", "Bourns MF-LSMF300/24X-2", "same Bourns family, 3 A hold, 24 V rated (12 V outputs)"),
    "MF-LSMF300X-2": ("C207090", "Littelfuse 2920L300DR", "2920, 3 A hold / 5 A trip, 6 V, 15-48 mOhm (5 V outputs)"),
    "C1206C154K5RACTU": ("C282843", "TCC1206X7R154K500DT", "150 nF 50 V X7R 1206"),
    "C1206C274K5RACTU": ("C577243", "Yageo CC1206KRX7R9BB274", "270 nF 50 V X7R 1206"),
    "C3216X7R2A684K160AA": ("C2976457", "Walsin 1206B684K101CT", "680 nF 100 V X7R 1206"),
    "GRM31CR72A105KA01L": ("C13832", "Samsung CL31B105KCHNNNE", "1 uF 100 V X7R 1206"),
    "ERJ-3RQF3R0V": ("C137724", "Yageo RC0603FR-073RL", "3.0 Ohm 1 % 0603"),
    "RC0603FR-1371K5L": ("C185312", "Yageo RC0603FR-0771K5L", "71.5 k 1 % 0603 (other reel size)"),
    "RC0603FR-1339K2L": ("C23037", "UniOhm 0603WAF3922T5E", "39.2 k 1 % 0603"),
    # stocked, but under JLC's minimum placement quantity (20 for these passives, whatever the board count)
    "C0603C820J5GACTU": ("C1683", "FH 0603CG820J500NT", "82 pF 50 V C0G 5 % 0603"),
    "RC0603FR-0762KL": ("C23221", "UniOhm 0603WAF6202T5E", "62 k 1 % 0603"),
    "ERJ-6ENF60R4V": ("C72998", "UniOhm 0805W8F604JT5E", "60.4 Ohm 1 % 0805"),
    # added 2026-11-29 (schematic review): the stocked code of the same series, or an equivalent
    # 2026-12-27: LCSC's SN74LVC1G17DBVR code is a clone; the Diodes part is the same function and pinout in SOT-23-5
    "SN74LVC1G17DBVR": ("C151394", "Diodes 74LVC1G17W5-7", "Schmitt buffer, SOT-23-5 (SOT-25), same pinout; the TI code there is a clone"),
    "C0603C224K3RACTU": ("C106857", "Yageo CC0603KRX7R8BB224", "220 nF 25 V X7R 0603"),
    "RC0603FR-07845KL": ("C4352251", "Stackpole RMCF0603FT845K", "845 k 1 % 0603 (17 of the Yageo left)"),
    # added 2026-12-08 (fan header): LCSC lists the earlier revision of the same Bourns part
    "MF-MSMF075/24X-2": ("C208467", "Bourns MF-MSMF075/24-2", "same part, earlier revision: 0.75 A hold / 1.5 A trip, 24 V, 1812 (fan supply)"),
}
# refs to leave for hand soldering although JLC could fit them. Until 2026-12-27 that was every through-hole connector.
HAND_FIT = set()
hand_fit = lambda ref: ref in HAND_FIT
ROT = json.loads((Path(__file__).resolve().parent / "jlc_rotation.json").read_text())


def jlc_angle(code, kicad_deg, bottom):
    """KiCad's footprint angle -> the CPL angle. Seen from its own side, a bottom part at KiCad's R stands at 180 - R."""
    seen = 180 - kicad_deg if bottom else kicad_deg
    return (seen - ROT.get(code, {}).get("turn", 0)) % 360


GLOBAL = {}          # MPN -> why; empty since 2026-12-27 (R5 and L1 replaced by stocked parts)


def refs(s):
    out = []
    for part in s.split(","):
        part = part.strip()
        m = re.fullmatch(r"([A-Z]+)(\d+)-\1?(\d+)", part)
        if m:
            out += [f"{m.group(1)}{i}" for i in range(int(m.group(2)), int(m.group(3)) + 1)]
        elif part:
            out.append(part)
    return out


def centres(body):
    """ref -> (dx, dy): the point the assembler places a part by, minus the part's KiCad origin; board mm, y down.
    body=False (JLC): the middle of the numbered pads' centres. That is the origin of JLC's own footprints: checked on 22
        parts of this board against public copies (2026-12-27), 21 within 0.02 mm, the SOT-223 regulator U12 0.18 mm off.
        By body centre the USB-C was 1.3 mm off, the JST XH headers 0.5 mm and the ESP32 module 0.5 mm.
    body=True (PCBWay): the package's middle, from the footprint's fab-layer outline (KiCad draws the real package there);
        without an outline, the pads."""
    import pcbnew
    b = pcbnew.LoadBoard(str(BOARD))
    out = {}
    for f in b.GetFootprints():
        ps = [p for p in f.Pads() if p.GetNumber()]           # unnumbered = locating holes
        if not ps:
            continue
        fab = pcbnew.B_Fab if f.IsFlipped() else pcbnew.F_Fab
        outline = [g for g in f.GraphicalItems() if g.GetLayer() == fab and g.Type() not in (pcbnew.PCB_TEXT_T, pcbnew.PCB_FIELD_T)] if body else []
        if outline:
            bb = outline[0].GetBoundingBox()
            for g in outline[1:]:
                bb.Merge(g.GetBoundingBox())
            cx, cy = bb.GetCenter().x, bb.GetCenter().y
        else:
            xs = [p.GetPosition().x for p in ps]
            ys = [p.GetPosition().y for p in ps]
            cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        out[f.GetReference()] = (pcbnew.ToMM(cx - f.GetPosition().x), pcbnew.ToMM(cy - f.GetPosition().y))
    return out


def main():
    check_saved_fill(BOARD)
    OUT.mkdir(parents=True, exist_ok=True)
    tmp = OUT / "tmp"
    tmp.mkdir(exist_ok=True)
    run = lambda *a: subprocess.run(a, check=True, capture_output=True, text=True)
    # Gerbers + drill
    for f in tmp.glob("*"):
        f.unlink()
    run("kicad-cli", "pcb", "export", "gerbers", "--layers",
        "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts",
        "-o", str(tmp) + "/", str(BOARD))      # Protel extensions (GTL/G1/G2/GBL): JLC's KiCad guide; the inner
                                               # layers are named GND / PWR, so JLC finds their order by .G1 / .G2
    run("kicad-cli", "pcb", "export", "drill", "--format", "excellon", "--excellon-units", "mm",
        "--excellon-separate-th", "--generate-map", "--map-format", "gerberx2", "-o", str(tmp) + "/", str(BOARD))
    with zipfile.ZipFile(OUT / "gerbers.zip", "w", zipfile.ZIP_DEFLATED) as z:
        for f in sorted(tmp.glob("*")):
            z.write(f, f.name)
    # BOM
    run("kicad-cli", "sch", "export", "bom", "--fields", "MPN,Value,Footprint,${QUANTITY},Reference,${DNP}",
        "--labels", "MPN,Value,Footprint,Qty,References,DNP", "--group-by", "MPN,Footprint,${DNP}", "--sort-field", "MPN",
        "-o", str(tmp / "bom.csv"), str(SCH))
    by_mpn = {p["MPN"]: p for p in PARTS}
    bom, left, subs, glob_, fitted = [], [], [], [], []
    for r in csv.DictReader((tmp / "bom.csv").open()):
        mpn = r["MPN"].strip()
        if r.get("DNP", "").strip():
            left.append((r["Value"], r["References"],
                         f"not fitted (DNP), {mpn}: {DNP_WHY.get(mpn, 'sized once the loads are known')}"))
            continue
        if not mpn or mpn.startswith("none"):
            left.append((r["Value"], r["References"], mpn))
            continue
        if mpn in SUBSTITUTE:
            code, part, why = SUBSTITUTE[mpn]
            subs.append((mpn, part, code, why, r["References"]))
        else:
            code = by_mpn.get(mpn, {}).get("LCSC", "")
        if mpn in GLOBAL:
            glob_.append((mpn, code, GLOBAL[mpn], r["References"]))
        if not code:
            sys.exit(f"no LCSC code for {mpn}")
        rr = refs(r["References"])
        hand = [x for x in rr if hand_fit(x)]
        if hand:
            fitted.append((r["Value"], ",".join(hand), mpn))
            rr = [x for x in rr if not hand_fit(x)]
            if not rr:
                continue
        bom.append({"Comment": f'{r["Value"]} ({mpn})', "Designator": ",".join(rr),
                    "Footprint": r["Footprint"].split(":")[-1], "LCSC Part #": code})
    with (OUT / "bom_jlc.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["Comment", "Designator", "Footprint", "LCSC Part #"])
        w.writeheader()
        w.writerows(bom)
    # CPL: every BOM designator, from KiCad's position export (board origin as in the Gerbers)
    run("kicad-cli", "pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both",
        "-o", str(tmp / "pos.csv"), str(BOARD))
    want = {d for b in bom for d in b["Designator"].split(",")}
    centre = centres(body=False)
    code_of = {d: b["LCSC Part #"] for b in bom for d in b["Designator"].split(",")}
    cpl, found = [], set()
    for r in csv.DictReader((tmp / "pos.csv").open()):
        if r["Ref"] in want:
            found.add(r["Ref"])
            dx, dy = centre[r["Ref"]]                     # pad centre minus origin, board mm (y down)
            if ROT.get(code_of[r["Ref"]], {}).get("at") == "origin":
                dx = dy = 0.0                              # TDSON-8: JLC's footprints have their zero at the body's middle
            cpl.append({"Designator": r["Ref"], "Mid X": f'{float(r["PosX"]) + dx:.4f}mm', "Mid Y": f'{float(r["PosY"]) - dy:.4f}mm',
                        "Layer": "Top" if r["Side"].lower() == "top" else "Bottom",
                        "Rotation": f'{jlc_angle(code_of[r["Ref"]], float(r["Rot"]), r["Side"].lower() != "top"):.1f}'})
    with (OUT / "cpl_jlc.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        w.writeheader()
        w.writerows(cpl)
    missing = sorted(want - found)
    # notes
    lines = ["# JLC order: sourcing notes (generated by gen/jlc_export.py)", "",
             f"{len(bom)} BOM lines, {len(want)} placed parts per board ({sum(1 for c in cpl if c['Layer'] == 'Top')} top, "
             f"{sum(1 for c in cpl if c['Layer'] == 'Bottom')} bottom).", "",
             "## Order form", "",
             "Upload `gerbers.zip` for the board; then, under PCB Assembly, `bom_jlc.csv` and `cpl_jlc.csv`.", "",
             "| Field | Value |", "|---|---|",
             "| Layers | 4 (L1 GTL, L2 G1 = GND plane, L3 G2 = PWR, L4 GBL) |",
             "| Size | 150 x 150 mm |",
             "| PCB qty | 5 |",
             "| Thickness | 1.6 mm |",
             "| Outer copper | 2 oz |",
             "| Inner copper | 0.5 oz (1 oz if offered: halves the GND plane's loss) |",
             "| Impedance control / stackup | none needed; take the stackup the form offers for 2 oz outer |",
             "| Via covering | Tented |",
             "| Min via hole / diameter | 0.4 mm / 0.9 mm (the smallest holes on the board) |",
             "| Surface finish | HASL lead-free (ENIG if cheap: 0.5 mm-pitch parts and the ESP32 module) |",
             "| Remove order number | as you like (there is no free spot marked for it) |",
             "| PCB Assembly | Both sides; Standard PCBA; assemble 2 of the 5 |",
             "| Tooling holes | Added by JLC |",
             "", "Spacing: JLC's 2 oz multilayer minimum is 0.15 / 0.15 mm (6 mil; checked 2026-12-27, the older 8/8 mil is gone). The "
             "smallest copper gap here is 0.200 mm, at the 0.5 mm-pitch parts (TPS48111 U2-U6, INA228 U1 / U32, USB-C J32).", "",
             "Assembly remark for the order: the boost inductor L1 (13.5 mm, by far the heaviest SMD part) is on the BOTTOM side. "
             "Reflow the top side first and the bottom side last, so L1 never hangs upside down in the oven.", "",
             "Order option: tick \"Confirm Parts Placement\", so JLC shows its own placement for approval before soldering.", "",
             "Rotations are converted to JLC's own footprints since 2026-12-27 (gen/jlc_rotation.json). Before confirming, compare "
             "JLC's preview with `placement_check.html` in this folder. `gen/jlc_placement_test.py` has compared every part with "
             "the pads of JLC's own footprint.", "",
             "## Substituted (no stock under the original code)", "", "| Original MPN | Ordered | LCSC | Why | Parts |", "|---|---|---|---|---|"]
    lines += [f"| {a} | {b} | {c} | {d} | {e} |" for a, b, c, d, e in subs]
    if glob_:
        lines += ["", "## Global sourcing at JLC (short of stock; choose \"Global Sourcing\" for these in the BOM step)", "",
                  "| MPN | LCSC | Why | Parts |", "|---|---|---|---|"]
        lines += [f"| {a} | {b} | {c} | {d} |" for a, b, c, d in glob_]
    if fitted:
        lines += ["", "## Fitted by hand", "", "| Part | MPN | Refs |", "|---|---|---|"]
        lines += [f"| {v} | {m} | {rf} |" for v, rf, m in fitted]
    lines += ["", "## Not assembled by JLC", ""] + [f"- {v} ({rf}): {m}" for v, rf, m in left]
    if missing:
        lines += ["", "## In the BOM but not on the board (check!)", ""] + [f"- {m}" for m in missing]
    (OUT / "sourcing.md").write_text("\n".join(lines) + "\n")
    for f in tmp.glob("*"):
        f.unlink()
    tmp.rmdir()
    print(f"bom {len(bom)} lines, cpl {len(cpl)} parts, missing on board {missing}; {OUT}")


if __name__ == "__main__":
    main()
