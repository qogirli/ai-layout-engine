"""Stage 2C routing rules: net classes + class-to-class clearance matrix (KiCad 10 python).

Clearances follow the stage-1 Altium rule set (reports/rules_dump.txt) as a matrix between
classes, instead of KiCad's "largest of the two classes" rule, so that a divider resistor's
middle node (no class in Altium) is not pushed 3 mm away from its own mains pad.
Track widths are a routing-trial deviation: Mains / PE / bus used 2.0 mm (stage 1 asks
3.0 / 2.5 / 2.5 mm minimum) because Freerouting cannot neck down into 5.08 mm-pitch pins; the
high-current paths are copper pours (apply_trunks) since stage 3, so Freerouting only lays the
BRANCHES of these nets (low-current pads of bleeders, snubbers, dividers, test points): 0.6 mm
since 12-06 (10:3 route run 47609306686: 37 of 88 unrouted connections were such branches, a
2.0 mm track with 3 mm clearance needs an 8 mm wide corridor).

Writes, next to the board:
  <board>.kicad_pro   net classes (all base clearances 0.2 mm) + exact-name patterns
  <board>.kicad_dru   the same clearance matrix as KiCad custom rules (for KiCad DRC)
  <board>.clearance_matrix.json   for stage2c_dsn_class_clearance.py (Freerouting DSN)
usage: <KiCad python> stage2c_rules.py board.kicad_pcb"""
import sys, os, json, copy, itertools
from pathlib import Path
import pcbnew

board_path = Path(sys.argv[1])
here = Path(__file__).resolve().parent
board = pcbnew.LoadBoard(str(board_path))
voltage_map = json.loads((here / 'voltage_map_full.json').read_text(encoding='utf-8'))
zones = json.loads((here / 'zones.json').read_text(encoding='utf-8'))
zone_of = {ref: zone for zone, value in zones.items() for ref in value['refs']}
for ref, zone in json.loads((here / 'zone_assignments.json').read_text(encoding='utf-8')).items():
    zone_of.setdefault(ref, zone)

# name: (track width, via diameter, via drill) in mm
CLASSES = {
    'Default': (0.25, 0.6, 0.3), 'Mains': (0.6, 1.0, 0.5), 'ProtectiveEarth': (0.6, 1.0, 0.5),
    'DirectCurrentBus': (0.6, 1.0, 0.5), 'PGND': (1.0, 1.0, 0.5), 'PowerRail': (0.8, 1.0, 0.5),
    'LogicRail': (0.5, 1.0, 0.5), 'ShuntKelvin': (0.3, 0.6, 0.3), 'LowVoltageSignal': (0.25, 0.6, 0.3),
    'IsolatedSecondary': (0.25, 0.6, 0.3), 'IsolationBridge': (0.25, 0.6, 0.3),
}
# CLASS_WIDTHS (env, JSON {class: mm}): routing experiments with other track widths per class, e.g. the R4 minimum (0.2 mm default class, 0.4 mm +5V, 0.6 mm
# +24V / +15V / MCU_+15V) where QFP pins at 0.5 mm pitch leave no room for 0.25 - 0.8 mm tracks (12-06). A split class (BusMidpoint) takes its width from the same table.
CLASS_WIDTH_OVERRIDES = json.loads(os.environ.get('CLASS_WIDTHS') or '{}')
for _name, _width in CLASS_WIDTH_OVERRIDES.items():
    if _name in CLASSES: CLASSES[_name] = (float(_width),) + CLASSES[_name][1:]
# CLASS_VIAS (env, JSON {class: [pad diameter, drill] mm}) and BASE_CLEARANCE_MM (env): the rules are not fixed (qogir 12-06: the track width, via size and clearance may
# be relaxed where the board is too crowded to route, "not too extreme"): a via of 0.5 / 0.25 mm and 0.15 mm clearance are ordinary 4-layer fab rules
for _name, _via in json.loads(os.environ.get('CLASS_VIAS') or '{}').items():
    if _name in CLASSES: CLASSES[_name] = CLASSES[_name][:1] + (float(_via[0]), float(_via[1]))
BASE_CLEARANCE = float(os.environ.get('BASE_CLEARANCE_MM') or 0.2)
FIXED_MEMBERS = {
    'Mains': ['AC_L', '$2N4377', 'AC_N', 'PL', 'PN', 'PL1', 'HEAT_L', 'HEAT_N'],
    'ProtectiveEarth': ['PE'], 'DirectCurrentBus': ['VBUS1', 'U', 'V', 'W', '$2N4276', '$2N4299'], 'PGND': ['PGND'],
    'PowerRail': ['+24V', '+15V', 'MCU_+15V'], 'LogicRail': ['+5V'],
    'ShuntKelvin': ['I_SHUNT', 'I_A', 'I_B'], 'IsolationBridge': ['$2N4243', '$2N4612'],
}
LOW_VOLTAGE_ZONES = {'Z7_LowVoltagePower', 'Z8_MCU_Analog'}

net_parts = {}
for footprint in board.Footprints():
    for pad in footprint.Pads():
        name = pad.GetNetname()
        if name:
            net_parts.setdefault(name, set()).add(footprint.GetReference())
members = {name: list(nets) for name, nets in FIXED_MEMBERS.items()}
assigned = {net for nets in FIXED_MEMBERS.values() for net in nets}
SECONDARY_ZONES = {'Z6_IsolatedSecondary'}
# isolated side: marked 640 V in the voltage map, VISOUT, or a net that only touches secondary-zone parts
members['IsolatedSecondary'] = sorted(n for n, refs in net_parts.items() if n not in assigned and (
    voltage_map.get(n) == 640 or n == 'VISOUT' or all(zone_of.get(r) in SECONDARY_ZONES for r in refs)))
assigned |= set(members['IsolatedSecondary'])
members['LowVoltageSignal'] = sorted(n for n, refs in net_parts.items()
                                     if n not in assigned and all(zone_of.get(r) in LOW_VOLTAGE_ZONES for r in refs))

LOW_VOLTAGE = ['PGND', 'PowerRail', 'LogicRail', 'ShuntKelvin', 'LowVoltageSignal']
matrix = {}
def pair(a, b, value):
    matrix[tuple(sorted((a, b)))] = value
for other in ['Mains', 'DirectCurrentBus', 'ProtectiveEarth'] + LOW_VOLTAGE:
    pair('Mains', other, 3.0)                       # Clearance_Mains_*
pair('DirectCurrentBus', 'ProtectiveEarth', 3.0)    # Clearance_Bus_To_ProtectiveEarth
pair('DirectCurrentBus', 'DirectCurrentBus', 2.5)   # Clearance_Bus_Between_Potentials
pair('DirectCurrentBus', 'PGND', 2.0)               # Clearance_Bus_To_PrimaryGround
for other in ['PowerRail', 'LogicRail', 'ShuntKelvin', 'LowVoltageSignal']:
    pair('DirectCurrentBus', other, 2.5)            # Clearance_Bus_To_LowVoltage
for other in CLASSES:
    if other not in ('IsolatedSecondary', 'ProtectiveEarth', 'IsolationBridge'):
        pair('IsolatedSecondary', other, 6.0)       # Clearance_Reinforced_Isolation

# CLEARANCES (env, JSON {"A|B": mm}): another value for a pair of classes in the matrix; "A|*" = class A against every other class that already has a row with it
# (12-06: the safety distances of the stage-1 rule set may be relaxed a little to get the board routed; every relaxed value is listed in the report)
for _key, _value in json.loads(os.environ.get('CLEARANCES') or '{}').items():
    _a, _b = _key.split('|')
    for _pair in list(matrix):
        if (_b == '*' and _a in _pair and 'IsolatedSecondary' not in _pair) or _pair == tuple(sorted((_a, _b))): matrix[_pair] = float(_value)   # the 6 mm reinforced isolation stays
    if _b != '*' and tuple(sorted((_a, _b))) not in matrix and _a in CLASSES and _b in CLASSES: pair(_a, _b, float(_value))   # a pair the stage-1 rule set has no row for

# Bus divider midpoint (12-06, route runs B / A2 / B2 on 10:3 / 8:3 / 10:2). R97 / R98 are 1206 parts whose two pads are VBUS1 and $2N4299, both in the
# DirectCurrentBus class (rule 2.5 mm between potentials), but their pads are only 1.75 mm apart: the router saw each pad inside the clearance zone of the other
# and left a door of 0.16 mm (pad 2.96 mm - 2.5 mm - 0.3 mm half track) to get out. 0 of 16 pads of R97 / R98 on four boards had a track, a via or a pour, while
# R103 / R104 (same footprint, $2N4299 / PGND, rule 2.0 mm, door 0.66 mm) had one on 15 of 16. $2N4299 is the midpoint of the bus divider: about half the bus
# voltage (155 - 170 V DC) against VBUS1, for which 2.0 mm is enough (IEC 60664-1, 200 V, pollution degree 2: 2.0 mm). So $2N4299 gets 2.0 mm against the
# other DirectCurrentBus nets, in the KiCad rules as a net rule and in the DSN as its own class (stage2c_dsn.py reads "split_classes" from the matrix file);
# against every other class it keeps the DirectCurrentBus values.
SPLIT_CLASSES = [{'name': 'BusMidpoint', 'parent': 'DirectCurrentBus', 'nets': ['$2N4299'], 'to_parent_mm': 2.0}]
for _split in SPLIT_CLASSES:
    if _split['name'] in CLASS_WIDTH_OVERRIDES: _split['track_width_mm'] = float(CLASS_WIDTH_OVERRIDES[_split['name']])

# ---- .kicad_pro
project_path = board_path.with_suffix('.kicad_pro')
template = json.loads((here / 'stage2b_project_template.kicad_pro').read_text(encoding='utf-8-sig'))
base = template['net_settings']['classes'][0]
classes = []
for index, (name, (width, via, drill)) in enumerate(CLASSES.items()):
    item = copy.deepcopy(base)
    item.update(name=name, track_width=width, clearance=BASE_CLEARANCE, via_diameter=via, via_drill=drill,
                priority=(2147483647 if name == 'Default' else index))
    classes.append(item)
template['net_settings']['classes'] = classes
_rules = template['board']['design_settings']['rules']   # the checker minimums follow the smallest class values (relaxed widths / vias are not errors by themselves)
_rules['min_track_width'] = min(_rules['min_track_width'], min(c[0] for c in CLASSES.values()))
if os.environ.get('MIN_TRACK_WIDTH_MM'): _rules['min_track_width'] = min(_rules['min_track_width'], float(os.environ['MIN_TRACK_WIDTH_MM']))   # completion step: a stretch may be narrower than its class
_rules['min_via_diameter'] = min(_rules['min_via_diameter'], min(c[1] for c in CLASSES.values()))
_rules['min_through_hole_diameter'] = min(_rules['min_through_hole_diameter'], min(c[2] for c in CLASSES.values()))
template['net_settings']['netclass_assignments'] = {}
template['net_settings']['netclass_patterns'] = [{'netclass': name, 'pattern': net} for name, nets in members.items() for net in nets]
project_path.write_text(json.dumps(template, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')

# ---- .kicad_dru
lines = ['(version 1)']
for (a, b), value in sorted(matrix.items()):
    condition = f"A.NetClass == '{a}' && B.NetClass == '{b}'" if a == b else \
        f"(A.NetClass == '{a}' && B.NetClass == '{b}') || (A.NetClass == '{b}' && B.NetClass == '{a}')"
    if a == b:
        condition += " && A.Net != B.Net"
    condition = f"A.NetName != '' && B.NetName != '' && ({condition})"  # pads with no net (e.g. T3 pins 9, 10) are exempt
    lines.append(f'(rule "clearance {a} - {b}"\n  (constraint clearance (min {value}mm))\n  (condition "{condition}"))')
for split in SPLIT_CLASSES:
    for net in split['nets']:
        lines.append(f'(rule "{split["name"]} {net} - {split["parent"]}"\n  (constraint clearance (min {split["to_parent_mm"]}mm))\n'
                     f'  (condition "A.NetName != \'\' && B.NetName != \'\' && ((A.NetName == \'{net}\' && B.NetClass == \'{split["parent"]}\') || '
                     f'(B.NetName == \'{net}\' && A.NetClass == \'{split["parent"]}\'))"))')
# a part's own pad pitch is fixed by its maker (BD1 bridge 2.08 mm, U6 triac 2.74 mm between mains pads): exempt pad-to-pad
# inside the same footprint (later rules win in KiCad); copper between those pads still follows the matrix
# 12-05: the bus-capacitor balancing resistors R97 / R98 / R103 / R104 (1206, across about half the bus) and the doubler
# jumper CN7 (2.54 mm pitch, PN / bus midpoint) joined once $2N4299 became a bus-class net
OWN_PAD_PITCH_MM = {'BD1': 2.0, 'U6': 2.0, 'R97': 1.7, 'R98': 1.7, 'R103': 1.7, 'R104': 1.7, 'CN7': 1.3}
for ref, pitch in OWN_PAD_PITCH_MM.items():
    lines.append(f'(rule "own pad pitch {ref}"\n  (constraint clearance (min {pitch}mm))\n'
                 f'  (condition "A.Type == \'Pad\' && B.Type == \'Pad\' && A.memberOfFootprint(\'{ref}\') && B.memberOfFootprint(\'{ref}\')"))')
# heatsink HS1 is a raised plate on the U2 / U6 cases: its outline may cover those parts and low-profile SMD parts
# (rules P22, heatsink_blocks.json low_profile_under); the placer already keeps tall parts out from under it
lines.append('(rule "raised heatsink HS1"\n  (constraint courtyard_clearance)\n  (severity ignore)\n'
             '  (condition "A.Reference == \'HS1\' || B.Reference == \'HS1\'"))')
# EDGE_CLEARANCES (env, JSON {class: mm}): copper of a class may come closer to the board edge than the board value (12-06, completion step: the protective-earth
# branch has to pass a connector that sits at the edge; earth copper near the edge is no hazard, the planes and the live copper keep the board value)
EDGE_CLEARANCES = {name: float(value) for name, value in json.loads(os.environ.get('EDGE_CLEARANCES') or '{}').items() if name in CLASSES}
for name, value in EDGE_CLEARANCES.items():
    lines.append(f'(rule "edge clearance {name}"\n  (constraint edge_clearance (min {value}mm))\n  (condition "A.NetClass == \'{name}\'"))')
board_path.with_suffix('.kicad_dru').write_text('\n'.join(lines) + '\n', encoding='utf-8')

# ---- matrix for the DSN patch
board_path.with_suffix('.clearance_matrix.json').write_text(json.dumps(
    {'base_clearance_mm': BASE_CLEARANCE, 'pairs': [[a, b, v] for (a, b), v in sorted(matrix.items())], 'split_classes': SPLIT_CLASSES,
     'edge_clearance_mm': EDGE_CLEARANCES}, indent=1), encoding='utf-8')
print('classes', {name: len(nets) for name, nets in members.items()}, 'matrix pairs', len(matrix))
