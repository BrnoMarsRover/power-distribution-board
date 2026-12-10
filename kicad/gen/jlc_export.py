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
Left out of the assembly: parts with MPN "none: ..." (PCB pads, solder jumpers, wire bridges) and the Deans T
connectors (no LCSC stock) and the other through-hole connectors (HAND_FIT_KEEP: the SMD ones stay), all fitted by
hand. CPL positions are the parts' body centres (fab outline; KiCad's origin is pin 1 on many connectors). Rotations follow
KiCad's footprint orientation: check polarized parts in JLC's placement preview before paying.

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
DNP_WHY = {"1N5819HW-7-F": "fitted by hand only for a 12 V (D29) or 24 V (D30) power-button LED"}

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
    # AP7361C-33ER-13 out of stock: TLV1117LV33DCYR has the same SOT-223 pinout (SLVSBR8 Table 5-1: 1 GND, 2 + tab
    # OUT, 3 IN), 1 A, 230 mV dropout at 500 mA, ceramic-stable; VIN max 5.5 V (6 V abs) vs +5V_LOGIC <= ~5.3 V
    "AP7361C-33ER-13": ("C15578", "TI TLV1117LV33DCYR", "3.3 V 1 A LDO, same SOT-223 pinout (1 GND, 2/tab OUT, 3 IN)"),
    "EEU-FC1V470": ("C88836", "Rubycon 35YXF47MEFC6.3X11", "47 uF 35 V low-impedance, same 6.3 x 11 mm, 2.5 mm pitch"),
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
    # the pulse-proof CRCW-HP (2026-12-09) is not stocked at LCSC: the plain 2512 is at its pulse-load limit (datasheet
    # pass), so on a JLC order fit the HP parts by hand or accept the derating
    "CRCW251215R0FKEGHP": ("C3009010", "Vishay CRCW251215R0JNEG", "plain 2512, 5 %: NOT pulse-rated like the HP part"),
    "CRCW251222R0FKEGHP": ("C137007", "Yageo RC2512JK-0722RL", "plain 2512, 5 %: NOT pulse-rated like the HP part"),
    "B340A-13-F": ("C8678", "MDD SS34 (SMA)", "40 V 3 A Schottky in SMA (DO-214AC), the B340A's package"),
    "C0603C224K3RACTU": ("C106857", "Yageo CC0603KRX7R8BB224", "220 nF 25 V X7R 0603"),
    # added 2026-12-08 (fan header): LCSC lists the earlier revision of the same Bourns part
    "MF-MSMF075/24X-2": ("C208467", "Bourns MF-MSMF075/24-2", "same part, earlier revision: 0.75 A hold / 1.5 A trip, 24 V, 1812 (fan supply)"),
}
# fitted by hand, not by JLC (2026-11-26): the through-hole connectors (power and JST headers). The fine-pitch SMD
# ones stay with JLC: USB-C J32 (0.5 mm pins), the CAN CLIK-Mates J34 / J35
HAND_FIT_KEEP = {"J32", "J34", "J35"}
hand_fit = lambda ref: ref.startswith("J") and ref not in HAND_FIT_KEEP
GLOBAL = {"MSS1583-223MED": "boost inductor L1 (Coilcraft): no stock (2026-12-09)",
          "CSS2H-2512R-L500F": "input shunt R5 (Bourns 0.5 mOhm Kelvin): 1 in stock, 2 needed (2026-12-09)",
          "TL3342F160QG": "BOOT / RESET buttons SW1, SW2 (E-Switch): no stock (2026-12-09), 4 needed",
          "74LVC1G74DP,125": "motor-kill latch U18 (Nexperia, TSSOP-8 SOT505-2): 2 in stock, 5 needed (JLC minimum)"}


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


def pad_centres():
    """ref -> (dx, dy): the part's body centre minus its KiCad origin, board mm, y down. JLC and PCBWay place a part
    by its body centre. The body is the footprint's fab-layer outline (KiCad draws the real package there); without
    one, the centre of the pads' bounding box. (Until 2026-12-10 always the pads: right for the connectors and radial
    caps whose origin is pin 1, but 0.5 mm off on the Kelvin shunts, whose sense pads sit to one side, 0.47 mm on the
    ESP32 module, 1.3 mm on the USB-C and 2 mm on the CLIK-Mate headers.)"""
    import pcbnew
    b = pcbnew.LoadBoard(str(BOARD))
    out = {}
    for f in b.GetFootprints():
        ps = list(f.Pads())
        if not ps:
            continue
        fab = pcbnew.B_Fab if f.IsFlipped() else pcbnew.F_Fab
        body = [g for g in f.GraphicalItems() if g.GetLayer() == fab and g.Type() not in (pcbnew.PCB_TEXT_T, pcbnew.PCB_FIELD_T)]
        if body:
            bb = body[0].GetBoundingBox()
            for g in body[1:]:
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
    centre = pad_centres()
    cpl, found = [], set()
    for r in csv.DictReader((tmp / "pos.csv").open()):
        if r["Ref"] in want:
            found.add(r["Ref"])
            dx, dy = centre[r["Ref"]]                     # pad centre minus origin, board mm (y down)
            cpl.append({"Designator": r["Ref"], "Mid X": f'{float(r["PosX"]) + dx:.4f}mm', "Mid Y": f'{float(r["PosY"]) - dy:.4f}mm',
                        "Layer": "Top" if r["Side"].lower() == "top" else "Bottom", "Rotation": f'{float(r["Rot"]):.1f}'})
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
             "", "Spacing: 2 oz outer copper is 8/8 mil at JLC. The smallest copper gaps are 0.200 mm (7.9 mil), at the "
             "0.5 mm-pitch parts (TPS48111 U2-U6, INA228 U1, USB-C J32) and a few routed spots; nothing is closer. If the "
             "DFM check flags them, ask JLC to accept 0.20 mm.", "",
             "After the CPL upload, check every polarized part (diodes, electrolytics, ICs) in JLC's placement preview: "
             "the rotations come from KiCad's footprints.", "",
             "## Substituted (no stock under the original code)", "", "| Original MPN | Ordered | LCSC | Why | Parts |", "|---|---|---|---|---|"]
    lines += [f"| {a} | {b} | {c} | {d} | {e} |" for a, b, c, d, e in subs]
    lines += ["", "## Global sourcing at JLC (short of stock; choose \"Global Sourcing\" for these in the BOM step)", "",
              "| MPN | LCSC | Why | Parts |", "|---|---|---|---|"]
    lines += [f"| {a} | {b} | {c} | {d} |" for a, b, c, d in glob_]
    lines += ["", "## Fitted by hand (through-hole connectors)", "", "| Part | MPN | Refs |", "|---|---|---|"]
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
