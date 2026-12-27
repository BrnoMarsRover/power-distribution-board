#!/usr/bin/env python3
"""PCBWay order files for a quote (2026-11-29): the same board and assembly scope as the JLC order (gen/jlc_export.py),
in PCBWay's formats. Writes kicad/fab/pcbway/:

  gerbers.zip              Gerbers with Protel extensions (GTL/G1/G2/GBL, ...) + Excellon drill (PTH / NPTH)
  bom_pcbway.xlsx          turnkey BOM: one line per part, manufacturer + MPN (PCBWay buys them), the JLC order's
                           equivalent as an approved alternative; sheet 2 lists what is NOT assembled
  centroid_pcbway.csv      Designator, Value, Package, Mid X, Mid Y, Rotation, Layer (the parts' body centres, mm)
  assembly_top.pdf         fab layer + outline, reference designators (polarity / pin 1 marks for the assembler)
  assembly_bottom.pdf      the same for the bottom side, mirrored (seen from below)
  README.md                the settings to enter in PCBWay's quote form

Manufacturers: gen/pcbway_parts.json (from jlcpcb.com's parts list by LCSC code, 2026-11-29), with BRAND for the
codes that resolved to a clone or a placeholder. Assembly scope as at JLC: everything but the Deans T connectors (nothing is
left for hand soldering since 2026-12-27, jlc_export.HAND_FIT) and the "none: ..." items (PCB pads, solder jumpers, wire bridges).

    python3 kicad/gen/pcbway_export.py
"""
import csv, json, re, shutil, subprocess, tempfile, zipfile
from pathlib import Path

import jlc_export as je
from fab_guard import check_saved_fill

REV = je.REV
OUT = REV / "fab" / "pcbway"
INFO = json.loads((Path(__file__).resolve().parent / "pcbway_parts.json").read_text())
# MPN -> manufacturer, where the LCSC code is another brand's clone or a JLC placeholder
BRAND = {"SN74LVC1G17DBVR": "Texas Instruments", "USBLC6-2SC6": "STMicroelectronics",
         "XT90PB-M": "Changzhou Amass Electronics", "XT90PB-F": "Changzhou Amass Electronics",
         "SMD2920B300TF/30": "YAGEO", "RC0603FR-1339K2L": "YAGEO",
         "SMBJ45A": "Littelfuse (generic, any brand)", "SMCJ45A": "Littelfuse (generic, any brand)"}


hand_fit = lambda ref: bool(re.fullmatch(r"J\d+", ref)) and je.hand_fit(ref)     # not the JP solder jumpers


def crop(pdf, margin_mm=10):
    """Crop a 1:1 plot to its drawing (the board) plus a margin, so the viewer opens on the board."""
    try:
        import fitz
    except ImportError:
        return
    doc = fitz.open(str(pdf))
    for page in doc:
        r = fitz.Rect()
        for d in page.get_drawings():
            r |= d["rect"]
        m = margin_mm / 25.4 * 72
        page.set_cropbox((r + (-m, -m, m, m)) & page.mediabox)
    doc.saveIncr()


def footprint_types():
    """ref -> SMD / THT by the pads: THT with two or more plated holes (the ESP32 module's single hole is a
    hand-solder access hole under its GND pad)."""
    import pcbnew
    b = pcbnew.LoadBoard(str(je.BOARD))
    out = {}
    for f in b.GetFootprints():
        pth = sum(p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH for p in f.Pads())
        smd = sum(p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD for p in f.Pads())
        out[f.GetReference()] = "SMD" if pth < 2 else "THT" if not smd else "SMD+THT hybrid"
    return out


def main():
    check_saved_fill(je.BOARD)
    OUT.mkdir(parents=True, exist_ok=True)
    tmp = OUT / "tmp"
    tmp.mkdir(exist_ok=True)
    for f in tmp.glob("*"):
        f.unlink()
    run = lambda *a: subprocess.run(a, check=True, capture_output=True, text=True)
    # Gerbers (Protel extensions: PCBWay's viewer assigns the layers by them) + drill; without the EasyEDA and JLCPCB
    # logos (sponsor_logos.py): they are PCBWay's competitors
    # The project file goes along: ${REV} in the title comes from it.
    bare = Path(tempfile.mkdtemp())
    shutil.copy(je.BOARD.with_suffix(".kicad_pro"), bare)
    plain = bare / je.BOARD.name
    plain.write_text(re.sub(r'\t\(footprint "PowerBoard_rev3:(?:EasyEDA|JLCPCB)_Logo"\n.*?\n\t\)\n', "", je.BOARD.read_text(), flags=re.S))
    run("kicad-cli", "pcb", "export", "gerbers", "--layers",
        "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts",
        "-o", str(tmp) + "/", str(plain))
    shutil.rmtree(bare)
    run("kicad-cli", "pcb", "export", "drill", "--format", "excellon", "--excellon-units", "mm",
        "--excellon-separate-th", "--generate-map", "--map-format", "gerberx2", "-o", str(tmp) + "/", str(je.BOARD))
    with zipfile.ZipFile(OUT / "gerbers.zip", "w", zipfile.ZIP_DEFLATED) as z:
        for f in sorted(tmp.glob("*")):
            z.write(f, f.name)
    for f in tmp.glob("*"):
        f.unlink()
    # assembly drawings
    for side, layers, extra in (("top", "F.Fab,Edge.Cuts", []), ("bottom", "B.Fab,Edge.Cuts", ["--mirror"])):
        run("kicad-cli", "pcb", "export", "pdf", "--layers", layers, "--mode-single", "--black-and-white",
            "--sketch-pads-on-fab-layers", *extra,
            "-o", str(OUT / f"assembly_{side}.pdf"), str(je.BOARD))
        crop(OUT / f"assembly_{side}.pdf")
    # BOM
    run("kicad-cli", "sch", "export", "bom", "--fields", "MPN,Value,Footprint,${QUANTITY},Reference,${DNP}",
        "--labels", "MPN,Value,Footprint,Qty,References,DNP", "--group-by", "MPN,Footprint,${DNP}", "--sort-field", "MPN",
        "-o", str(tmp / "bom.csv"), str(je.SCH))
    kind = footprint_types()
    bom, left = [], []
    for r in csv.DictReader((tmp / "bom.csv").open()):
        mpn = r["MPN"].strip()
        rr = je.refs(r["References"])
        if r.get("DNP", "").strip():
            left.append((r["Value"], ",".join(rr), "not fitted (DNP): " + je.DNP_WHY.get(mpn, "sized once the loads are known")))
            continue
        if not mpn or mpn.startswith("none"):
            why = "fitted by the customer" if all(hand_fit(x) for x in rr) else "not a part: " + (mpn[5:].strip(" :") or "PCB feature")
            left.append((r["Value"], ",".join(rr), why))
            continue
        hand = [x for x in rr if hand_fit(x)]
        if hand:
            left.append((r["Value"], ",".join(hand), f"fitted by the customer ({mpn})"))
            rr = [x for x in rr if not hand_fit(x)]
            if not rr:
                continue
        info = INFO.get(mpn, {})
        alt = ""
        if mpn in je.SUBSTITUTE:
            s = INFO.get(mpn + "#sub", {})
            if not mpn.startswith(s.get("mpn", "").replace(" ", "")):
                alt = f'{s.get("manufacturer", "")} {s.get("mpn", je.SUBSTITUTE[mpn][1])}'.strip()
        types = sorted({kind.get(x, "?") for x in rr})
        bom.append({"Qty": len(rr), "Designator": ",".join(rr),
                    "Manufacturer": BRAND.get(mpn, info.get("manufacturer", "")),
                    "Manufacturer Part Number": mpn,
                    "Description": r["Value"] if r["Value"] != mpn else "",
                    "Specification": info.get("description", ""),
                    "Package": r["Footprint"].split(":")[-1],
                    "Type": "/".join(types),
                    "Approved alternative": alt,
                    "LCSC code (reference only)": info.get("lcsc", "")})
    for i, b in enumerate(bom, 1):
        b["Item"] = i
    cols = ["Item", "Qty", "Designator", "Manufacturer", "Manufacturer Part Number", "Description", "Specification",
            "Package", "Type", "Approved alternative", "LCSC code (reference only)"]
    import openpyxl
    from openpyxl.styles import Font
    wb = openpyxl.Workbook()
    ws = wb.active
    ws.title = "BOM (assemble)"
    ws.append(cols)
    for b in bom:
        ws.append([b[c] for c in cols])
    ws2 = wb.create_sheet("Not assembled")
    ws2.append(["Description", "Designator", "Why"])
    for row in left:
        ws2.append(list(row))
    for w in (ws, ws2):
        for c in w[1]:
            c.font = Font(bold=True)
        for col in w.columns:
            w.column_dimensions[col[0].column_letter].width = min(60, max(10, *(len(str(c.value or "")) for c in col)) + 2)
    wb.save(OUT / "bom_pcbway.xlsx")
    # centroid: every placed designator, at its pads' centre
    run("kicad-cli", "pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both",
        "-o", str(tmp / "pos.csv"), str(je.BOARD))
    want = {d for b in bom for d in b["Designator"].split(",")}
    centre = je.centres(body=True)
    cpl, found = [], set()
    for r in csv.DictReader((tmp / "pos.csv").open()):
        if r["Ref"] in want:
            found.add(r["Ref"])
            dx, dy = centre[r["Ref"]]
            cpl.append({"Designator": r["Ref"], "Value": r["Val"], "Package": r["Package"],
                        "Mid X": f'{float(r["PosX"]) + dx:.4f}mm', "Mid Y": f'{float(r["PosY"]) - dy:.4f}mm',
                        "Rotation": f'{float(r["Rot"]):.1f}', "Layer": "Top" if r["Side"].lower() == "top" else "Bottom"})
    with (OUT / "centroid_pcbway.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["Designator", "Value", "Package", "Mid X", "Mid Y", "Rotation", "Layer"])
        w.writeheader()
        w.writerows(cpl)
    missing = sorted(want - found)
    for f in tmp.glob("*"):
        f.unlink()
    tmp.rmdir()
    # quote-form numbers
    smd = sum(b["Qty"] for b in bom if b["Type"] == "SMD")
    tht = sum(b["Qty"] for b in bom if b["Type"] == "THT")
    hyb = sum(b["Qty"] for b in bom if "hybrid" in b["Type"])
    top = sum(1 for c in cpl if c["Layer"] == "Top")
    bot = len(cpl) - top
    readme = f"""# PCBWay quote: BrnoMarsRover power board rev3

Generated by `kicad/gen/pcbway_export.py`. Upload `gerbers.zip` for the board, then `bom_pcbway.xlsx`,
`centroid_pcbway.csv` and both assembly PDFs for the assembly.

## PCB (quote form)

| Field | Value |
|---|---|
| Board type | Single pieces |
| Size | 150 x 150 mm |
| Quantity | 5 (2 of them assembled) |
| Layers | 4 |
| Material | FR-4, TG150 or higher |
| Thickness | 1.6 mm |
| Min track / spacing | 8/8 mil (tracks are 0.25 mm and up; the smallest gap is 0.20 mm = 7.9 mil: see the remarks) |
| Min hole size | 0.3 mm option (the smallest hole is 0.4 mm: vias 0.4 mm drill / 0.9 mm pad) |
| Solder mask | Green, both sides; vias tented |
| Silkscreen | White |
| Surface finish | HASL lead-free (ENIG if the price difference is small: flatter pads for the 0.5 mm-pitch parts and the ESP32 module) |
| Outer copper | **2 oz** |
| Inner copper | **1 oz** (the copper simulation assumes 0.5 oz or more; 1 oz halves the GND plane's loss) |
| Via process | Tenting vias |
| Stack-up order | L1 F.Cu (GTL), L2 In1.Cu GND (G1), L3 In2.Cu PWR (G2), L4 B.Cu (GBL) |

## Assembly (quote form)

| Field | Value |
|---|---|
| Service | Turnkey (PCBWay sources all parts) |
| Boards to assemble | 2 |
| Sides | Both sides: {top} parts on top, {bot} on the bottom |
| Unique parts (BOM lines) | {len(bom)} |
| SMD parts per board | {smd} |
| Through-hole parts per board | {tht} (radial electrolytic capacitors and the connectors) + {hyb} hybrid (USB-C J32: SMD pins, through-hole shell legs) |
| BGA | none (finest pitch 0.5 mm: VSSOP-19, TSSOP-10, USB-C; plus the ESP32-S3 module) |
| Parts not assembled | see the second sheet of the BOM: only the 7 Deans T connectors are fitted by the customer |

Remarks for the order:
- Spacing: the board is ordered as 8/8 mil. Routed copper is designed to 0.20 mm (7.9 mil) minimum spacing, and pad
  gaps inside the 0.5 mm-pitch parts (TPS48111 U2-U6, INA228 U1 / U32, USB-C J32) are 0.20 mm; nothing is closer.
  Outer copper is 2 oz. Please confirm in the engineering review that 8/8 mil is acceptable.
- "Approved alternative" in the BOM: an equivalent part (same value, package and rating) that may replace the
  listed MPN if it is not in stock. Anything else needs our confirmation.
- U13 (ESP32-S3 module): its footprint has a 1.2 mm plated hole in the middle of the GND pad (for hand soldering);
  solder paste may wick into it. Reflow the module normally; no extra solder is needed there.
- Centroid X/Y are the centres of each part's body (its fab-layer outline), in mm, in the Gerber coordinates. Rotations follow KiCad's
  footprint orientation: please check polarized parts against the assembly drawings and confirm with us.
"""
    if missing:
        readme += "\n## In the BOM but not on the board (check!)\n\n" + "\n".join(f"- {m}" for m in missing) + "\n"
    (OUT / "README.md").write_text(readme)
    print(f"bom {len(bom)} lines ({smd} SMD + {tht} THT + {hyb} hybrid parts), centroid {len(cpl)} ({top} top, {bot} bottom), "
          f"not assembled {len(left)} lines, missing {missing}; {OUT}")


if __name__ == "__main__":
    main()
