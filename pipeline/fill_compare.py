"""fill_compare.py PYTHON_FILLED.kicad_pcb RULE_FILLED.kicad_pcb OUT.txt

The trunk pours (zones named trunk_*) after two different fills of the same routed board:
  PYTHON_FILLED  pcbnew ZONE_FILLER from python (stage3_pi/fill_zones.py): has no custom rule engine, so it keeps only the net class clearance (0.2 mm)
  RULE_FILLED    kicad-cli pcb drc --refill-zones --save-board: the filler of the KiCad GUI and of the DRC, which follows the project's .kicad_dru matrix
                 (3 mm around mains copper) and so cuts a bay around every foreign track, via and pad inside that distance
Per pour: polygon area, area of each fill, number of separate pieces (> 1 mm2) and the share of the largest piece.
First line of OUT.txt = counts only (that line may go to a public Action log); the lines below name pours (private data repository)."""
import re, sys
from shapely.geometry import Polygon
from shapely.ops import unary_union


def matching_paren(s, start):
    depth = 0
    for index in range(start, len(s)):
        if s[index] == '(': depth += 1
        elif s[index] == ')':
            depth -= 1
            if depth == 0: return index
    raise ValueError('unbalanced parentheses')


def read_pours(path):
    text = open(path, encoding='utf-8').read()
    pours = {}
    for match in re.finditer(r'\n\t\(zone\n(.*?)\n\t\)(?=\n)', text, re.S):
        body = match.group(1)
        name, layer, net = (re.search(pattern, body) for pattern in (r'\(name "([^"]*)"\)', r'\(layer "([^"]+)"\)', r'\(net "([^"]*)"\)'))
        starts = [m.start() for m in re.finditer(r'\(polygon\b', body)]
        if not (name and layer and net and starts) or not name.group(1).startswith('trunk_'): continue
        points = [(float(a), float(b)) for a, b in re.findall(r'\(xy ([\d.\-]+) ([\d.\-]+)\)', body[starts[0]:matching_paren(body, starts[0]) + 1])]
        outline = Polygon(points)
        if not outline.is_valid: outline = outline.buffer(0)
        pieces = []
        for fill in re.finditer(r'\(filled_polygon\b', body):
            block = body[fill.start():matching_paren(body, fill.start()) + 1]
            fill_points = [(float(a), float(b)) for a, b in re.findall(r'\(xy ([\d.\-]+) ([\d.\-]+)\)', block)]
            if len(fill_points) >= 3: pieces.append(Polygon(fill_points).buffer(0))
        merged = unary_union(pieces) if pieces else Polygon()
        parts = [g for g in (merged.geoms if hasattr(merged, 'geoms') else [merged]) if g.area > 1.0]
        pours[name.group(1)] = dict(layer=layer.group(1), net=net.group(1), outline=outline.area, fill=merged.area,
                                    pieces=len(parts), largest=max((g.area for g in parts), default=0.0))
    return pours


python_fill, rule_fill = read_pours(sys.argv[1]), read_pours(sys.argv[2])
names = sorted(set(python_fill) & set(rule_fill))
total_outline = sum(python_fill[n]['outline'] for n in names) or 1.0
total_python = sum(python_fill[n]['fill'] for n in names); total_rule = sum(rule_fill[n]['fill'] for n in names)
lost = [n for n in names if rule_fill[n]['fill'] < 0.9 * python_fill[n]['fill']]
split = [n for n in names if rule_fill[n]['pieces'] > python_fill[n]['pieces']]
rule_empty = sum(1 for n in names if rule_fill[n]['fill'] == 0)
lines = [f'fill compare: {len(names)} pours; python fill {100 * total_python / total_outline:.0f} % of the polygons, rule-aware fill {100 * total_rule / total_outline:.0f} %; '
         f'{len(lost)} pours lose more than 10 % of their fill area, {len(split)} split into more pieces, {rule_empty} come out empty']
for n in sorted(names, key=lambda n: python_fill[n]['fill'] - rule_fill[n]['fill'], reverse=True):
    p, r = python_fill[n], rule_fill[n]
    lines.append(f'{n:22s} {p["net"]:10s} {p["layer"]:5s} polygon {p["outline"]:7.1f} mm2  python fill {p["fill"]:7.1f} ({p["pieces"]} pcs)  rule fill {r["fill"]:7.1f} ({r["pieces"]} pcs, '
                 f'largest {100 * r["largest"] / max(r["fill"], 1e-9):.0f} %)')
open(sys.argv[3], 'w', encoding='utf-8').write('\n'.join(lines) + '\n')
print(lines[0])
