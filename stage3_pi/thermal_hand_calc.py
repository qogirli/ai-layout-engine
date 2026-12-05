"""Rule C11: heatsink hand calculation (steady state, thermal resistance chain), written as a script so every number and its source is visible.

  Ths = Tambient + P_total x Rth_heatsink                       (heatsink temperature at the foot of the part)
  Tj  = Ths + P_part x (Rth_case_to_sink + Rth_junction_to_case)
  C11 passes when Tj <= Tj_max - 25 C  (layout_rules.md)

Inputs marked 'assumption' are not in a datasheet of this board's parts; the table printed at the end says which line rests on which
source, so a reader can see how much of the result is measured data and how much is an estimate.
usage: python thermal_hand_calc.py [out.md]"""
import sys, math

AMBIENT_C = 50.0            # air inside the enclosure (rule C11)
MARGIN_C = 25.0             # rule C11: junction at least 25 C below the device limit

# ---- U6 heater triac JST24A-800CW (JieJie datasheet Rev A.1.0: TO-220A insulated, Tj 125 C, Rth(j-c) AC 1.3 C/W, VT0 0.75 V and RD 18 mohm at 125 C max)
HEATER_W, MAINS_V = 1200.0, 230.0
I_rms = HEATER_W / MAINS_V
I_avg = 2 * math.sqrt(2) / math.pi * I_rms        # mean of |i| for a sine
U6 = dict(name='U6 triac JST24A-800CW', tj_max=125.0, rth_jc=1.3, rth_cs=(0.5, 1.0),   # insulated TO-220 with grease: assumption
          power=0.75 * I_avg + 0.018 * I_rms ** 2, source='datasheet VT0 / RD (max values at 125 C) + assumption for the grease joint')

# ---- U2 IPM (SDM15L60FA: no datasheet found; the Silan SD15M60AC 15 A / 600 V IPM stands in: Tj 150 C, Rth(j-c) 2.27 C/W per IGBT, 3.0 C/W per diode)
U2_POWER_W = (14.0, 20.0)       # assumption: share of qogir's 20-25 W for HS1 left after the triac; 800 W motor, 16 kHz
U2 = dict(name='U2 IPM 15A/600V (proxy SD15M60AC)', tj_max=150.0, rth_jc=3.0, rth_cs=(0.3, 0.6), elements=6,
          source='proxy datasheet + assumptions (loss, grease joint)')

# ---- heatsinks (qogir 12-05 08:03-08:07, rules/heatsink_blocks.json)
HS1 = dict(name='HS1 60x40x25 + 40 mm fan', rth=(1.4, 1.8))                  # qogir: about 1.4 C/W with a strong fan; 1.8 = worst case
HS1_FAN_STOPPED = (3.5, 5.0)                                                # assumption: natural convection of the same block
HS3 = dict(name='HS3 50x22x20 natural convection', rth=(6.0, 8.0))           # qogir: 6-8 C/W
BD1 = dict(name='BD1 GBU1510', tj_max=150.0, rth_jc=2.2, rth_cs=(0.3, 0.8), power=(5.0, 6.5),
           source='JUXING datasheet: Tj 150 C, VF 1.0-1.1 V, 25 / 2.2 C/W RthJA / RthJL (mapping unverified); power from 2 x VF x 2.6 A mean, qogir 6 W')

rows = []
def row(part, scenario, ths, power, rth_cs, rth_jc, tj_max, note=''):
    tj = ths + power * (rth_cs + rth_jc)
    limit = tj_max - MARGIN_C
    rows.append((part, scenario, round(ths, 1), round(power, 1), round(tj, 1), limit, round(limit - tj, 1), 'ok' if tj <= limit else 'OVER', note))

for label, hs_rth, u2_p in (('best', HS1['rth'][0], U2_POWER_W[0]), ('worst', HS1['rth'][1], U2_POWER_W[1])):
    total = u2_p + U6['power']
    ths = AMBIENT_C + total * hs_rth
    cs6 = U6['rth_cs'][0 if label == 'best' else 1]; cs2 = U2['rth_cs'][0 if label == 'best' else 1]
    row(U6['name'], label, ths, U6['power'], cs6, U6['rth_jc'], U6['tj_max'], f'HS1 {total:.1f} W x {hs_rth} C/W')
    # the hottest IPM element carries 1/6 of the module loss (the six elements share it about equally); the case-to-sink joint sees all of it
    ths_ipm = ths + u2_p * cs2 - u2_p / U2['elements'] * cs2
    row(U2['name'], label, ths_ipm, u2_p / U2['elements'], 0.0, U2['rth_jc'], U2['tj_max'], f'module {u2_p:.0f} W, case-to-sink {cs2} C/W')
for label, hs_rth, p, cs in (('best', HS3['rth'][0], BD1['power'][0], BD1['rth_cs'][0]), ('worst', HS3['rth'][1], BD1['power'][1], BD1['rth_cs'][1])):
    ths = AMBIENT_C + p * hs_rth
    row(BD1['name'], label, ths, p, cs, BD1['rth_jc'], BD1['tj_max'], f'HS3 {p} W x {hs_rth} C/W')
ths_stopped = AMBIENT_C + (U2_POWER_W[0] + U6['power']) * HS1_FAN_STOPPED[0]
row(U6['name'], 'fan stopped', ths_stopped, U6['power'], U6['rth_cs'][0], U6['rth_jc'], U6['tj_max'], f'HS1 natural convection {HS1_FAN_STOPPED[0]} C/W (assumption)')

lines = ['| part | case | heatsink C | power W | Tj C | limit C | margin C | result | basis |', '|---|---|---|---|---|---|---|---|---|']
for r in rows: lines.append('| ' + ' | '.join(str(v) for v in r) + ' |')
lines += ['', f'ambient {AMBIENT_C:.0f} C, margin to the device limit {MARGIN_C:.0f} C (rule C11); heater {HEATER_W:.0f} W at {MAINS_V:.0f} V: I_rms {I_rms:.2f} A, mean |i| {I_avg:.2f} A, triac loss {U6["power"]:.1f} W',
          'sources: ' + '; '.join(f"{p['name']}: {p['source']}" for p in (U6, U2, BD1))]
text = '\n'.join(lines)
print(text)
if len(sys.argv) > 1: open(sys.argv[1], 'w', encoding='utf-8').write(text + '\n')
