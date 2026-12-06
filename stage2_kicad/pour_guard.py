"""Guard wires for the trunk pours: the edge of every pour as a thin fixed wire of the pour's own net (plain python + shapely, works on the board text).

Why (12-06, review of the first fully routed board; qogir marked three thin necks on the top-layer picture): the router only knew "do not enter the pour"
(a keepout 0.8 mm inside the outline, stage2c_dsn.py). Tracks and vias of other nets ended 0 - 0.85 mm from the outline, and the zone filler then cut the
pour back by the full class distance (2.5 mm around a mains via): the pour was laid first and eaten afterwards, although there was free room beside it.
A keepout has no net, so it cannot ask for the class distance. A wire has one: with a fixed wire of the pour's net along the edge of its copper, the router
keeps exactly the clearance of its class matrix from the pour (2.5 mm for a mains track beside a ground pour, 0.15 mm for a signal beside it), and a branch of
the pour's own net may end on the wire, which lies on the pour's copper.

The wire follows the FILLED copper of the board before routing (the filler has already pulled it back from the pads of other nets), a little inside it, so
it starts without a clearance violation. The wires exist only in the DSN; stage2b_import_ses.py removes them again by their width (GUARD_WIDTH_MM, a
width no real track has)."""
import re
from shapely.geometry import Polygon

GUARD_WIDTH_MM = 0.086
SIMPLIFY_MM = 0.04      # the wire may leave the true edge by this much (inwards only: the copper is shrunk by it first)
MIN_AREA_MM2 = 0.5      # islands of copper smaller than this get no wire
MAX_POINTS = 40         # corners per DSN path (a ring is written as several open paths that share their end points)

def matching_paren(text, start):
    depth = 0
    for index in range(start, len(text)):
        if text[index] == '(': depth += 1
        elif text[index] == ')':
            depth -= 1
            if depth == 0: return index
    raise ValueError('unbalanced parentheses')

def polygons_of(shape):
    if shape.is_empty: return []
    if shape.geom_type == 'Polygon': return [shape]
    return [part for part in getattr(shape, 'geoms', []) if part.geom_type == 'Polygon' and not part.is_empty]

def trunk_fills(board_text, layers=('F.Cu', 'B.Cu'), prefix='trunk_'):
    """[(zone name, net, layer, [filled polygons])] of the pours whose zone name starts with prefix; a zone that is not filled gives an empty list"""
    result = []
    for zone_match in re.finditer(r'\n\t\(zone\n(.*?)\n\t\)(?=\n)', board_text, re.S):
        body = zone_match.group(1)
        name_match, net_match = re.search(r'\(name "([^"]*)"\)', body), re.search(r'\(net "([^"]*)"\)', body)
        if not (name_match and net_match) or not name_match.group(1).startswith(prefix): continue
        by_layer = {}
        for fill_match in re.finditer(r'\(filled_polygon\b', body):
            block = body[fill_match.start():matching_paren(body, fill_match.start()) + 1]
            layer_match = re.search(r'\(layer "([^"]+)"\)', block)
            if not layer_match or layer_match.group(1) not in layers: continue
            points = [(float(x), float(y)) for x, y in re.findall(r'\(xy ([\d.eE+\-]+) ([\d.eE+\-]+)\)', block)]
            if len(points) < 3: continue
            shape = Polygon(points)
            if not shape.is_valid: shape = shape.buffer(0)   # KiCad writes a fill with holes as one outline with zero-width bridges
            by_layer.setdefault(layer_match.group(1), []).extend(polygons_of(shape))
        zone_layer = re.search(r'\(layer "([^"]+)"\)', body[:body.find('(polygon')] if '(polygon' in body else body)
        for layer in ([zone_layer.group(1)] if zone_layer and zone_layer.group(1) in layers and zone_layer.group(1) not in by_layer else []): by_layer[layer] = []
        for layer, parts in by_layer.items(): result.append((name_match.group(1), net_match.group(1), layer, parts))
    return result

def guard_rings(fill, width_mm=GUARD_WIDTH_MM, simplify_mm=SIMPLIFY_MM):
    """corner lists (closed: first corner == last corner) of the guard wire of one piece of filled copper: its outer edge, moved inside by half the wire width"""
    rings = []
    for part in polygons_of(fill.buffer(-(width_mm / 2 + simplify_mm + 0.005), join_style=2)):
        if part.area < MIN_AREA_MM2: continue
        ring = part.exterior.simplify(simplify_mm)
        corners = [ring.coords[0]]
        for point in ring.coords[1:]:
            if abs(point[0] - corners[-1][0]) + abs(point[1] - corners[-1][1]) > 0.01: corners.append(point)
        if len(corners) >= 4: rings.append(corners)
    return rings

def dsn_wires(board_text, layer_token, net_token, units_per_mm=1000, width_mm=GUARD_WIDTH_MM):
    """(wire lines for the DSN (wiring ...) section, {zone name on layer: [filled polygons]}, report): layer_token = {board layer: DSN layer name},
    net_token = {net: its name as the DSN writes it}; DSN y runs upwards"""
    lines, fills, report = [], {}, {'pours': 0, 'unfilled': 0, 'rings': 0, 'corners': 0, 'length_mm': 0.0, 'nets_missing': 0}
    for name, net, layer, parts in trunk_fills(board_text, tuple(layer_token)):
        report['pours'] += 1
        if not parts: report['unfilled'] += 1; continue
        fills[(name, layer)] = parts
        if net not in net_token: report['nets_missing'] += 1; continue
        for part in parts:
            for corners in guard_rings(part, width_mm):
                report['rings'] += 1; report['corners'] += len(corners) - 1
                report['length_mm'] += sum(((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5 for a, b in zip(corners, corners[1:]))
                for start in range(0, len(corners) - 1, MAX_POINTS - 1):
                    chunk = corners[start:start + MAX_POINTS]
                    if len(chunk) < 2: continue
                    path = ' '.join(f'{round(x * units_per_mm)} {round(-y * units_per_mm)}' for x, y in chunk)
                    lines.append(f'    (wire (path {layer_token[layer]} {round(width_mm * units_per_mm)}  {path})(net {net_token[net]})(type fix))')
    report['length_mm'] = round(report['length_mm'], 1); report['wires'] = len(lines)
    return lines, fills, report
