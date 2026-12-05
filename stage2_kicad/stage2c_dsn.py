"""Export the Specctra DSN and add the class-to-class clearance matrix (KiCad 10 python).
KiCad's exporter writes one clearance per class; Freerouting also reads
(class_class (classes A B) (rule (clearance X))) in the network section, which is how the
stage-1 clearance matrix (written by stage2c_rules.py) reaches the router.
usage: <KiCad python> stage2c_dsn.py board.kicad_pcb out.dsn"""
import sys, json, re
from pathlib import Path
import pcbnew

board_path, dsn_path = Path(sys.argv[1]), Path(sys.argv[2])
board = pcbnew.LoadBoard(str(board_path))
for net_name, expected in {'AC_L': 'Mains', 'PE': 'ProtectiveEarth', 'VBUS1': 'DirectCurrentBus', 'PGND': 'PGND',
                           '+5V': 'LogicRail', 'SGND': 'IsolatedSecondary', 'VISOUT': 'IsolatedSecondary'}.items():
    net = board.FindNet(net_name)
    if not net or net.GetNetClassName() != expected:
        raise ValueError(f'net class mismatch: {net_name} is {net.GetNetClassName() if net else None}, expected {expected}')
if not pcbnew.ExportSpecctraDSN(board, str(dsn_path)):
    raise RuntimeError('ExportSpecctraDSN failed')

text = dsn_path.read_text(encoding='utf-8')
units_per_mm = 1000 if re.search(r'\(unit um\)', text) else None
if units_per_mm is None:
    raise ValueError('expected (unit um) in the DSN')
dsn_classes = set(re.findall(r'^\s*\(class\s+("[^"]+"|\S+)', text, re.M))
def dsn_name(kicad_name):
    return 'kicad_default' if kicad_name == 'Default' else kicad_name
matrix = json.loads(board_path.with_suffix('.clearance_matrix.json').read_text(encoding='utf-8'))
rules, skipped = [], []
# In the DSN, pins with no net (T3 pins 9, 10 on the secondary side) fall into kicad_default, so a
# Default - IsolatedSecondary rule would fence T3's own secondary pins off; KiCad DRC still checks it.
DSN_SKIP = {('Default', 'IsolatedSecondary')}
for a, b, value in matrix['pairs']:
    if (a, b) in DSN_SKIP or (b, a) in DSN_SKIP:
        continue
    name_a, name_b = dsn_name(a), dsn_name(b)
    if name_a not in dsn_classes or name_b not in dsn_classes:
        skipped.append((a, b)); continue
    rules.append(f'    (class_class (classes {name_a} {name_b}) (rule (clearance {round(value * units_per_mm)})))')
wiring = text.index('\n  (wiring')
network_end = text.rindex(')', 0, wiring)
text = text[:network_end] + '\n'.join(rules) + '\n  ' + text[network_end:]
dsn_path.write_text(text, encoding='utf-8')
print('DSN exported', dsn_path, 'class_class rules', len(rules), 'skipped (class has no nets)', skipped)
