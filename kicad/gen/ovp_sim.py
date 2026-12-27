#!/usr/bin/env python3
"""Rail over-voltage cut-off (design.md 4.10): a converter fails short and puts 42 V on its rail through its inductor.
How high does the output get before the eFuse opens?   python3 kicad/gen/ovp_sim.py

ASSUMED: the converter's inductor and output capacitance (AMPUL publishes neither), so four sets are run. Typical = nominal
trip and 8 us from the trip to an open FET; worst = highest trip (tolerances) and 14 us.
"""
VBAT, R_IN, R_OUT, I_LOAD, DT = 42.0, 0.04, 0.012, 1.0, 5e-8
RAILS = {  # nominal V, trip V, highest trip V, divider + 220 pF time constant
    "24 V": (24.0, 28.6, 30.3, 1.43e-6), "12 V": (12.0, 14.9, 15.7, 1.83e-6), "5 V": (5.0, 5.87, 6.2, 3.8e-6)}
SETS = [(6.8e-6, 200e-6, 100e-6), (10e-6, 300e-6, 200e-6), (22e-6, 500e-6, 300e-6), (33e-6, 1000e-6, 500e-6)]   # L, C in, C load


def peak(v0, trip, react, tau, L, cin, cl, t_end=5e-4):
    v = vl = vf = top = v0
    i, t_trip = 2.0, None
    for k in range(int(t_end / DT)):
        t = k * DT
        cut = t_trip is not None and t > t_trip + react
        il = 0.0 if cut else (v - vl) / R_OUT
        i += DT * (VBAT - v - i * R_IN) / L
        v += DT * (i - il) / cin
        vl += DT * (il - I_LOAD) / cl
        vf += DT * (v - vf) / tau
        if t_trip is None and vf > trip:
            t_trip = t
        top = max(top, vl)
        if cut:
            break
    return top


for name, (v0, trip, hi, tau) in RAILS.items():
    typ = [peak(v0, trip, 8e-6, tau, *s) for s in SETS]
    worst = [peak(v0, hi, 14e-6, tau, *s) for s in SETS]
    print(f"{name:>4}: output peak {min(typ):.1f}-{max(typ):.1f} V typical, {min(worst):.1f}-{max(worst):.1f} V worst case (without the cut-off: 42 V for good)")
