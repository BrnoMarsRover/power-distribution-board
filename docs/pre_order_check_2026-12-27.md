# Check before ordering, 2026-12-27

Four independent passes over the schematic, parts, power-up behaviour and copper of the hand-routed board. No wiring error was
found. Simulated values are estimates, not measurements. Firmware rules and B1-B16 are in `design.md`; the points below add to them.

## Changed

| Part | Change | Why |
|---|---|---|
| C155, C157 | 100 nF 0603 → 2.2 µF 100 V 1210 (GCJ32DR72A225KA01L) | When an LM5050-1 opens, the reversed current in the battery lead pulls its input down. Calculated for 16 A in 1.5 µH: about -25 V with 100 nF, about +21 V with 2.2 µF. The chip then saw over 100 V between its output and ORGND (absolute maximum 100 V). |
| C156 | 100 nF 0603 → 1 µF 100 V 1206 (GCJ31CR72A105KA01L) | Same reason; a 1210 does not fit between the J3 pins. |
| F7 | 3 A → 7 A resettable fuse (2920L700/16GR), output J20 marked "F7 7A: ORIN" | The Orin can draw 5 A. A 3 A part holds only about 2.2 A at 60 °C. |
| R216, C160 | New pads across Q24, **not fitted** | A place for a snubber if check B10 shows more than 90 V. |
| U10 | Two ground vias next to its pad (not in it) | Shorter ground for the boost controller. |
| L3 at the charger input | ORGND track and a +3V3 via moved out of the charger copper | Drop at 10 A: 77 → 55 mV. |
| J8, J11 | "+" and "-" printed | |
| C76, C129–C131 | Soft-termination types, same size (GCJ31CR72A105KA01L, GCJ31CC72A225KE01L) | Plugging the drive XT90s bends the board 2–3.5 mm (calculated), enough to crack ordinary ceramics there. |

## Still to confirm before the order

- The derating curve of the 7 A fuse (maker LUTE): it must hold 5 A at the box temperature.
- In JLCPCB's preview, pin 1 or plus of: the IPB042N10N3G and FDD86102 MOSFETs, TLV3011B, AQY212S, MUN5311DW1, the three LED colours,
  C37/C38, C48/C49, C59/C60, and every XT30/XT60/XT90.
- The USB-C connector's footprint against a real part.

## Limits

- **One pack alone: 20 A continuous.** Board at 45 °C air without a fan: the pack's MOSFETs 75 °C at 20 A, 115 °C at 30 A (corrected: a model error had shown 90 and 150 °C), and over 130 °C at 30 A in 60 °C air. 30 A shared by two packs: 82 °C at the hottest part.
- 10 A charging: 66 °C at the hottest part.

## Firmware (now F34-F37 and F21 in `design.md`)

- FLT low: drop INP **and** INP_G at once. Every pre-charge has a hard time limit; a pre-charge into a short overheats its resistor.
- Pre-charge is finished at VIN - VOUT <= 5 V.
- Boost start check 60 ms (F21 says 20 ms).
- Motor latch: wait 300 ms after MOTOR_OK, then pulse P14 low-high-low.
- Both ADC128D818 in mode 1; the internal pull-up on GPIO39 off.

## Harness

- 1 kΩ in each pack's BMS switch wire. Test the BMS switch on one pack before connecting all.
- J13 (54 V), J36 (motor switch) and J38 (BMS switch) take the same plug. 54 V on J38 would reach the BMSs: mark the plugs and keep the
  J38 lead too short to reach J13.
- Never run the drives without the brake resistor.
- **Arm (2026-12-27):** its three AK60-39 go on the 24 V converter's XT90 ("42V DC-DC/ARM") through a Y splitter, with their own fuse
  (58 V DC or more). Connect them only with the power off. The motor switch does not stop the arm.

## First power-on

Bench supply only, current limited. No batteries, Jetson or motors. A blank ESP32 keeps every output off.

1. Meter, unpowered: no short from PACK_A, PACK_B, BUS42, each rail, 5 V and 3.3 V to GND. R140 33 kΩ, R141 10 kΩ (with R140 open the 5.3 V supply runs too high). Capacitor and diode polarity.
2. J1 at 12 V, then 36 V, limit 0.1 A: 5.3 V and 3.3 V present, everything else at 0 V.
3. Flash the ESP32; check I2C, both ADCs and the fault lines.
4. One output at a time into a small load, limit 1 A: B7 first (over-voltage cut-off), then pre-charge.
5. Boost at 30 V, light load, then 100 W: B10.
6. Hot swap and reversed input with two supplies: B14, B15. Scope PACK_A and PACK_B at the moment a FET opens: above 0 V.
7. Only then a battery, then the converters, then the Jetson, last the motors with the wheels off the ground.

Bring up the first board completely before powering the second.
