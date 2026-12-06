"""pour_crossings.py ROUTED.kicad_pcb OUT.txt [--erode=MM]

Foreign copper inside the trunk pours of a routed board. The pours (zones named trunk_*) carry the high currents (rule C2 / C10); a track or via of another
net that crosses one makes the zone filler cut a slot of (width + 2 x clearance) into it, which is what turned the 12-06 pours into islands and 20-30 A/mm
peaks. Rim intrusions up to --erode mm (default 0.5) are not counted: the router keeps its keepout 0.8 mm inside the pour (stage2c_dsn.py), and a track beside
the pour edge only trims the edge.
First line of OUT.txt = counts only (that line may go to a public Action log); the lines below name pours and nets (private data repository).
The In1 ground planes (plane_*) are not pours of this kind: vias through them are normal and are not listed."""
import re, sys, collections
from shapely.geometry import Polygon, LineString, Point

args = [a for a in sys.argv[1:] if not a.startswith('--')]
erode = float(next((a.split('=')[1] for a in sys.argv[1:] if a.startswith('--erode=')), 0.5))
text = open(args[0], encoding='utf-8').read()


def matching_paren(s, start):
    depth = 0
    for index in range(start, len(s)):
        if s[index] == '(': depth += 1
        elif s[index] == ')':
            depth -= 1
            if depth == 0: return index
    raise ValueError('unbalanced parentheses')


zones = []
for match in re.finditer(r'\n\t\(zone\n(.*?)\n\t\)(?=\n)', text, re.S):
    body = match.group(1)
    name, layer, net = (re.search(pattern, body) for pattern in (r'\(name "([^"]*)"\)', r'\(layer "([^"]+)"\)', r'\(net "([^"]*)"\)'))
    starts = [m.start() for m in re.finditer(r'\(polygon\b', body)]
    if not (name and layer and net and starts) or not name.group(1).startswith('trunk_'): continue
    points = [(float(a), float(b)) for a, b in re.findall(r'\(xy ([\d.\-]+) ([\d.\-]+)\)', body[starts[0]:matching_paren(body, starts[0]) + 1])]
    pour = Polygon(points)
    if not pour.is_valid: pour = pour.buffer(0)
    zones.append(dict(name=name.group(1), layer=layer.group(1), net=net.group(1), core=pour.buffer(-erode) if erode > 0 else pour))
segments = [(float(c), float(d), float(e), float(f), float(w), layer, net) for c, d, e, f, w, layer, net in re.findall(
    r'\(segment\s+\(start ([\d.\-]+) ([\d.\-]+)\)\s+\(end ([\d.\-]+) ([\d.\-]+)\)\s+\(width ([\d.]+)\)\s+\(layer "([^"]+)"\)\s+(?:\(locked[^)]*\)\s+)?\(net "([^"]*)"\)', text)]
vias = [(float(x), float(y), float(size), net) for x, y, size, net in re.findall(
    r'\(via\s+\(at ([\d.\-]+) ([\d.\-]+)\)\s+\(size ([\d.]+)\)\s+\(drill [\d.]+\)\s+\(layers[^)]*\)\s+(?:\(free[^)]*\)\s+)?\(net "([^"]*)"\)', text)]

lines, track_total, via_total, pours_hit = [], 0, 0, 0
for zone in sorted(zones, key=lambda z: (z['net'], z['layer'], z['name'])):
    if zone['core'].is_empty: continue
    tracks = collections.Counter(net for x0, y0, x1, y1, width, layer, net in segments
                                 if layer == zone['layer'] and net != zone['net'] and zone['core'].distance(LineString([(x0, y0), (x1, y1)])) - width / 2 < 0)
    through = collections.Counter(net for x, y, size, net in vias if net != zone['net'] and zone['core'].distance(Point(x, y)) - size / 2 < 0)
    if tracks or through:
        pours_hit += 1; track_total += sum(tracks.values()); via_total += sum(through.values())
        lines.append(f"  {zone['name']}: {sum(tracks.values())} track pieces {dict(tracks)}, {sum(through.values())} vias {dict(through)}")
header = f'foreign copper cutting trunk pours: {track_total} track pieces + {via_total} vias in {pours_hit} of {len(zones)} pours (edge strip {erode} mm not counted)'
open(args[1], 'w', encoding='utf-8').write(header + '\n' + '\n'.join(lines) + '\n')
print(header)
