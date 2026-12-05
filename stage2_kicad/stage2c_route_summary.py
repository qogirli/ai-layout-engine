"""Summarise a routed board (KiCad 10 python): vias, track length per layer, nets on each layer.
usage: <KiCad python> stage2c_route_summary.py routed.kicad_pcb [drc.json]"""
import sys, json, collections
import pcbnew

board = pcbnew.LoadBoard(sys.argv[1])
vias, length_per_layer, mains_layers = 0, collections.Counter(), collections.defaultdict(set)
for item in board.GetTracks():
    if item.GetClass() == 'PCB_VIA':
        vias += 1
        continue
    layer = board.GetLayerName(item.GetLayer())
    length_per_layer[layer] += pcbnew.ToMM(item.GetLength())
    net_class = item.GetNetClassName()
    if net_class in ('Mains', 'DirectCurrentBus', 'ProtectiveEarth'):
        mains_layers[net_class].add(layer)
summary = {'vias': vias, 'track_length_mm': {k: round(v) for k, v in length_per_layer.items()},
           'total_track_length_mm': round(sum(length_per_layer.values())),
           'high_voltage_classes_on_layers': {k: sorted(v) for k, v in mains_layers.items()}}
if len(sys.argv) > 2:
    report = json.load(open(sys.argv[2], encoding='utf-8'))
    summary['drc_violations'] = dict(collections.Counter(v['type'] for v in report['violations']))
    summary['unconnected_items'] = len(report.get('unconnected_items', []))
print(json.dumps(summary, ensure_ascii=False, indent=1))
