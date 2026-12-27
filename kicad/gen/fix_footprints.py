#!/usr/bin/env python3
"""Footprint fixes for layout (run with KiCad's Python; idempotent):
- XT90PB-F/M and DEANS-T (copied from rev2): add an F.CrtYd rectangle 0.5 mm around the part,
  reference text and silk outlines 0.15 mm thick (JLC silkscreen minimum; the outlines were 0.10 mm until 2026-12-09).
- ESP32-S3-WROOM-1U_HandSolder: the stock footprint's twelve 0.2 mm thermal vias (below JLC's 0.3 mm
  standard drill) become one 1.2 mm plated hole, so the ground pad can be soldered from the back.
- USB_C_Receptacle_G-Switch_GT-USB-7051A_2oz (2026-12-27, the upright port that replaced the USB4105 at the board edge):
  the stock footprint with its four shell-leg pads widened from 1.1 to 1.25 mm on the 0.7 mm holes, so they keep a
  0.275 mm annular ring, above JLC's 0.254 mm minimum for 2 oz outer copper; data pads A6/A7/B6/B7 0.07 mm shorter on
  the inside, so that one track between the rows joins A7 and B7.
- ESP32-S3-WROOM-1U_HandSolder (2026-12-09, datasheet pass): the centre paste window, which lay entirely inside the
  1.2 mm hole, is dropped (paste would run into the hole); the other eight stay.
- TSSOP-8_3x3mm_P0.65mm_SOT505-2 (2026-12-09): KiCad's TSSOP-8 is drawn for SOT505-1 (long leads); U18's Nexperia
  74LVC1G74DP is SOT505-2 (HE 3.9-4.1 mm). Lands per NXP's SOT505-2 reflow footprint (Fig 2): 0.85 x 0.4 mm,
  2.7 mm inner / 4.4 mm outer, so centres at +-1.775 mm; courtyard 4.65 x 3.6 mm (the "occupied area").
- HTSSOP-20-1EP_..._Mask3.15x4.35mm (2026-12-09): U10 (LM5122, TI PWP0020A); the stock Mask2.96x2.96 variant is TI's
  PWP0020T. TI's PWP0020A example land: solder-mask-defined opening 3.15 x 4.35 mm on the 3.4 x 6.5 mm metal, stencil
  100 % over the opening.
"""
from pathlib import Path
import sys
import os
import pcbnew

LIB = Path(__file__).resolve().parent.parent / "PowerBoard_rev3.pretty"
STOCK = "/usr/share/kicad/footprints/RF_Module.pretty"
MM = pcbnew.FromMM
IO = pcbnew.PCB_IO_KICAD_SEXPR()

# first load in the file: later pcbnew.FootprintLoad calls on another library come back untyped (SWIG)
fp = pcbnew.FootprintLoad(STOCK.replace("RF_Module", "Connector_USB"), "USB_C_Receptacle_G-Switch_GT-USB-7051x")
for pad in fp.Pads():
    if pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH:
        drill = pad.GetDrillSize()
        pad.SetSize(pcbnew.VECTOR2I(drill.x + MM(0.55), drill.y + MM(0.55)))   # 0.275 mm ring all round
fp.SetFPID(pcbnew.LIB_ID("PowerBoard_rev3", "USB_C_Receptacle_G-Switch_GT-USB-7051A_2oz"))
fp.SetLibDescription("G-Switch GT-USB-7051A USB 2.0 Type-C receptacle, upright, SMD; shell-leg pads widened for a "
                     "0.275 mm annular ring (JLC 2 oz outer copper)")
for p in fp.Pads():                      # data pads 0.07 mm shorter on the inside: one track between the rows
    if p.GetNumber() in ("A6", "A7", "B6", "B7"):
        v = p.GetPosition(); sgn = 1 if v.y > 0 else -1
        p.SetPosition(pcbnew.VECTOR2I(v.x, sgn * MM(0.795))); p.SetSize(pcbnew.VECTOR2I(MM(0.3), MM(0.93)))
IO.FootprintSave(str(LIB), fp)
print("USB_C_Receptacle_G-Switch_GT-USB-7051A_2oz saved, shell pads",
      sorted({tuple(round(pcbnew.ToMM(v), 2) for v in (p.GetSizeX(), p.GetSizeY()))
              for p in fp.Pads() if p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH}))

for name in ("XT90PB-F", "XT90PB-M", "DEANS-T"):
    fp = pcbnew.FootprintLoad(str(LIB), name)
    for item in list(fp.GraphicalItems()):
        if item.GetLayer() == pcbnew.F_CrtYd:
            fp.Remove(item)
    bb = fp.GetBoundingBox(False)          # pads, silk and fab, without texts
    r = pcbnew.PCB_SHAPE(fp, pcbnew.SHAPE_T_RECTANGLE)
    r.SetLayer(pcbnew.F_CrtYd)
    r.SetWidth(MM(0.05))
    grid = lambda v, up: MM(round((pcbnew.ToMM(v) + (0.5 if up else -0.5)) / 0.01) * 0.01)
    r.SetStart(pcbnew.VECTOR2I(grid(bb.GetLeft(), False), grid(bb.GetTop(), False)))
    r.SetEnd(pcbnew.VECTOR2I(grid(bb.GetRight(), True), grid(bb.GetBottom(), True)))
    fp.Add(r)
    for f in (fp.Reference(), fp.Value()):
        f.SetTextThickness(max(f.GetTextThickness(), MM(0.15)))
    for item in fp.GraphicalItems():
        if item.GetLayer() == pcbnew.F_SilkS and item.GetClass() == "PCB_SHAPE" and item.GetWidth() < MM(0.15):
            item.SetWidth(MM(0.15))
    IO.FootprintSave(str(LIB), fp)
    print(name, "courtyard", round(pcbnew.ToMM(bb.GetWidth()) + 1, 2), "x", round(pcbnew.ToMM(bb.GetHeight()) + 1, 2))

fp = pcbnew.FootprintLoad(STOCK, "ESP32-S3-WROOM-1U")
centre = None
pads = list(fp.Pads())           # one pass: a second Pads() call after Remove() comes back untyped (SWIG)
for pad in pads:
    if pad.GetNumber() == "41" and pad.GetAttribute() != pcbnew.PAD_ATTRIB_PTH:
        centre = pad.GetPosition()
for pad in pads:
    if pad.GetNumber() == "41" and pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH:
        fp.Remove(pad)
    elif pad.GetNumber() == "" and pad.GetPosition() == centre:   # the paste window over the hole
        fp.Remove(pad)
hole = pcbnew.PAD(fp)
hole.SetNumber("41")
hole.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
hole.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
hole.SetSize(pcbnew.VECTOR2I(MM(2.0), MM(2.0)))
hole.SetDrillSize(pcbnew.VECTOR2I(MM(1.2), MM(1.2)))
hole.SetLayerSet(pcbnew.PAD.PTHMask())
hole.SetPosition(centre)
fp.Add(hole)
fp.SetFPID(pcbnew.LIB_ID("PowerBoard_rev3", "ESP32-S3-WROOM-1U_HandSolder"))
fp.SetAttributes((fp.GetAttributes() & ~pcbnew.FP_SMD) | pcbnew.FP_THROUGH_HOLE)   # it now has a PTH pad
fp.SetLibDescription("ESP32-S3-WROOM-1U; ground pad with one 1.2 mm plated hole for soldering from the back (rev3 hand assembly)")
IO.FootprintSave(str(LIB), fp)
print("ESP32-S3-WROOM-1U_HandSolder saved, ground-pad hole at", [round(pcbnew.ToMM(v), 2) for v in (centre.x, centre.y)])

fp = pcbnew.FootprintLoad(STOCK.replace("RF_Module", "Package_SO"), "TSSOP-8_3x3mm_P0.65mm")
for pad in fp.Pads():
    if pad.GetNumber():
        x = pad.GetPosition().x
        pad.SetPosition(pcbnew.VECTOR2I(MM(1.775) * (1 if x > 0 else -1), pad.GetPosition().y))
        pad.SetSize(pcbnew.VECTOR2I(MM(0.85), MM(0.4)))
for item in list(fp.GraphicalItems()):
    if item.GetLayer() == pcbnew.F_CrtYd:
        fp.Remove(item)
r = pcbnew.PCB_SHAPE(fp, pcbnew.SHAPE_T_RECTANGLE)
r.SetLayer(pcbnew.F_CrtYd)
r.SetWidth(MM(0.05))
r.SetStart(pcbnew.VECTOR2I(MM(-2.325), MM(-1.8)))
r.SetEnd(pcbnew.VECTOR2I(MM(2.325), MM(1.8)))
fp.Add(r)
fp.SetFPID(pcbnew.LIB_ID("PowerBoard_rev3", "TSSOP-8_3x3mm_P0.65mm_SOT505-2"))
fp.SetLibDescription("TSSOP8 3 x 3 mm, 0.65 mm pitch, NXP/Nexperia SOT505-2 (short leads, HE 3.9-4.1 mm); "
                     "lands per NXP SOT505-2 reflow footprint")
IO.FootprintSave(str(LIB), fp)
print("TSSOP-8_3x3mm_P0.65mm_SOT505-2 saved")

name = "HTSSOP-20-1EP_4.4x6.5mm_P0.65mm_EP3.4x6.5mm_Mask2.96x2.96mm"
fp = pcbnew.FootprintLoad(STOCK.replace("RF_Module", "Package_SO"), name)
for pad in fp.Pads():
    if pad.GetNumber() == "" and pad.GetPosition() == pcbnew.VECTOR2I(0, 0):   # the EP's mask and paste windows
        pad.SetSize(pcbnew.VECTOR2I(MM(3.15), MM(4.35)))
new_name = name.replace("Mask2.96x2.96mm", "Mask3.15x4.35mm")
fp.SetFPID(pcbnew.LIB_ID("PowerBoard_rev3", new_name))
fp.SetLibDescription("HTSSOP-20 4.4 x 6.5 mm, 0.65 mm pitch, exposed pad 3.4 x 6.5 mm with TI PWP0020A's "
                     "3.15 x 4.35 mm solder-mask opening and 100 % paste (LM5122)")
IO.FootprintSave(str(LIB), fp)
print(new_name, "saved", sorted({(p.GetLayerSet().Seq()[0], round(pcbnew.ToMM(p.GetSizeX()), 2), round(pcbnew.ToMM(p.GetSizeY()), 2)) for p in fp.Pads() if p.GetNumber() == ""}))

# the native pcbnew (KiCad 10.0.8) can crash tearing itself down at interpreter exit, after the work is saved,
# which would stop the rebuild: leave at once
sys.stdout.flush()
sys.stderr.flush()
os._exit(0)
