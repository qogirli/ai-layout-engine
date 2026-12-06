"""DC power-integrity simulation of the high-current nets (rules C10).

Method (finite differences / resistor network, the standard DC IR-drop approach):
  - every copper layer of one net is rasterised on a square grid (cell = CELL mm): tracks, arcs, pads, vias and the
    filled zone polygons stored in the board file (fill zones first: KiCad "Fill all zones" or pcbnew ZONE_FILLER);
  - neighbouring copper cells of one layer are joined by the sheet conductance 1 / Rs (Rs = rho / t, 1 oz);
  - every via and plated hole is a barrel: one node per layer, consecutive layers joined by the barrel conductance
    pi * d * t_plating / (rho * layer spacing); each barrel node is tied to the copper cells under its pad on that layer;
  - the scenario (rules/pi_scenarios.json) injects or draws a current at named pads (component leads enter the barrel
    of a plated hole, so THT currents are shared over all its layers); the network is solved with a sparse direct solver.
Reported per net and scenario: voltage drop over the terminals, peak sheet current density (A/mm of copper width),
area that exceeds the current density a single track of the required width would carry (I / w_required at 20 C rise,
IPC-2221 external, 1 oz), every via / plated hole and its current, vias above VIA_LIMIT, and a current density map (PNG).
usage: python dc_pi_sim.py board.kicad_pcb out_dir [scenario.json]"""
import sys, os, json, math, collections
import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla
import shapely
from shapely.geometry import Point, LineString, Polygon, box
from shapely.ops import unary_union
from shapely import affinity
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, '../stage2_cpsat'))
from kicad_sexpr_render import parse, find

CELL = 0.25                     # mm
RHO = 1.72e-5                   # ohm * mm, copper
T_COPPER = 0.035                # mm, 1 oz (all four layers, from the imported stackup)
T_PLATING = 0.025               # mm, hole wall plating
BOARD_THICKNESS = 1.6           # mm
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
RS = RHO / T_COPPER             # ohm per square
VIA_LIMIT = 1.0                 # A per via (rules C3 / C10)
TEMP_RISE = 20.0                # C (rules R13)
board_path, out_dir = sys.argv[1], sys.argv[2]
scenario_path = sys.argv[3] if len(sys.argv) > 3 else os.path.join(here, '../rules/pi_scenarios.json')
os.makedirs(out_dir, exist_ok=True)

def required_width(current, rise=TEMP_RISE):
    """IPC-2221 external layer: I = 0.048 * dT^0.44 * A^0.725 (A in mil^2) -> width in mm for 1 oz"""
    area = (current / (0.048 * rise ** 0.44)) ** (1 / 0.725)
    return area / (T_COPPER / 0.0254) * 0.0254

def rot(x, y, deg):
    a = math.radians(deg); return x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a)
def num(v): return float(v)
def net_of(item):
    n = find(item, 'net'); return n[0][-1] if n else ''
def layers_of(item):
    l = find(item, 'layers')
    if l:
        names = l[0][1:]
        if '*.Cu' in names: return list(LAYERS)
        return [n for n in names if n in LAYERS] + (LAYERS if any(n == 'F&B.Cu' for n in names) else [])
    l = find(item, 'layer'); return [l[0][1]] if l else []

root = parse(open(board_path, encoding='utf-8').read())
geom = collections.defaultdict(list)       # (net, layer) -> [shapely geometry]
barrels = []                               # dict(net, x, y, drill, layers, ref, pad, kind)
pads_by_name = {}                          # 'REF.PAD' -> list of (net, layers, geometry, barrel index or None)

def pad_shape(pd, fx, fy, frot):
    at = find(pd, 'at')[0]; px, py = num(at[1]), num(at[2]); prot = num(at[3]) if len(at) > 3 else 0.0
    size = find(pd, 'size')[0]; sx, sy = num(size[1]), num(size[2]); shape = pd[3]
    if shape == 'circle': g = Point(0, 0).buffer(sx / 2, 16)
    elif shape == 'oval':
        if abs(sx - sy) < 1e-6: g = Point(0, 0).buffer(sx / 2, 16)
        elif sx > sy: g = LineString([(-(sx - sy) / 2, 0), ((sx - sy) / 2, 0)]).buffer(sy / 2, 16)
        else: g = LineString([(0, -(sy - sx) / 2), (0, (sy - sx) / 2)]).buffer(sx / 2, 16)
    else: g = box(-sx / 2, -sy / 2, sx / 2, sy / 2)
    # pad angle in the file is absolute (footprint rotation included); KiCad angles are counter-clockwise with y down
    g = affinity.rotate(g, -prot, origin=(0, 0))
    wx, wy = rot(px, py, frot)
    return affinity.translate(g, fx + wx, fy + wy), (fx + wx, fy + wy)

for fp in find(root, 'footprint'):
    at = find(fp, 'at')[0]; fx, fy = num(at[1]), num(at[2]); frot = num(at[3]) if len(at) > 3 else 0.0
    ref = next((p[2] for p in find(fp, 'property') if p[1] == 'Reference'), '?')
    for pd in find(fp, 'pad'):
        net = net_of(pd); lays = layers_of(pd)
        if not lays: continue
        g, (cx, cy) = pad_shape(pd, fx, fy, frot)
        bi = None
        drill = find(pd, 'drill')
        if pd[2] == 'thru_hole' and drill:
            d = [num(v) for v in drill[0][1:] if v not in ('oval',) and not isinstance(v, list)]
            bi = len(barrels); barrels.append(dict(net=net, x=cx, y=cy, drill=min(d) if d else 0.8, layers=list(LAYERS), ref=ref, pad=pd[1], kind='pad', geom=g))
        if net:
            for l in lays: geom[(net, l)].append(g)
        pads_by_name.setdefault(f'{ref}.{pd[1]}', []).append((net, lays, g, bi))
for seg in find(root, 'segment'):
    s, e = find(seg, 'start')[0], find(seg, 'end')[0]; w = num(find(seg, 'width')[0][1])
    geom[(net_of(seg), find(seg, 'layer')[0][1])].append(LineString([(num(s[1]), num(s[2])), (num(e[1]), num(e[2]))]).buffer(w / 2, 8))
for arc in find(root, 'arc'):
    s, m_, e = [find(arc, k)[0] for k in ('start', 'mid', 'end')]; w = num(find(arc, 'width')[0][1])
    pts = [(num(p[1]), num(p[2])) for p in (s, m_, e)]
    geom[(net_of(arc), find(arc, 'layer')[0][1])].append(LineString(pts).buffer(w / 2, 8))
for via in find(root, 'via'):
    at = find(via, 'at')[0]; x, y = num(at[1]), num(at[2]); size = num(find(via, 'size')[0][1]); drill = num(find(via, 'drill')[0][1])
    lays = find(via, 'layers')[0][1:]
    i0, i1 = LAYERS.index(lays[0]), LAYERS.index(lays[-1]); span = LAYERS[min(i0, i1):max(i0, i1) + 1]
    g = Point(x, y).buffer(size / 2, 16); net = net_of(via)
    for l in span: geom[(net, l)].append(g)
    barrels.append(dict(net=net, x=x, y=y, drill=drill, layers=span, ref='via', pad='', kind='via', geom=g))
for zone in find(root, 'zone'):
    net = net_of(zone)
    for fpoly in find(zone, 'filled_polygon'):
        layer = find(fpoly, 'layer')[0][1]
        pts = [(num(p[1]), num(p[2])) for p in find(find(fpoly, 'pts')[0], 'xy')]
        if len(pts) >= 3: geom[(net, layer)].append(Polygon(pts).buffer(0))

def simulate(net, terminals, title):
    """terminals: {'REF.PAD': amps}, + = into the net, - = out of it"""
    polys = {l: unary_union(geom[(net, l)]) for l in LAYERS if geom.get((net, l))}
    if not polys: return dict(net=net, error='no copper')
    bounds = np.array([p.bounds for p in polys.values()])
    x0, y0 = bounds[:, 0].min() - CELL, bounds[:, 1].min() - CELL; x1, y1 = bounds[:, 2].max() + CELL, bounds[:, 3].max() + CELL
    nx, ny = int(math.ceil((x1 - x0) / CELL)), int(math.ceil((y1 - y0) / CELL))
    xs = x0 + (np.arange(nx) + 0.5) * CELL; ys = y0 + (np.arange(ny) + 0.5) * CELL
    X, Y = np.meshgrid(xs, ys)
    masks, index, count = {}, {}, 0
    for l, p in polys.items():
        mk = shapely.contains_xy(p, X, Y); masks[l] = mk
        idx = -np.ones(mk.shape, dtype=np.int64); idx[mk] = np.arange(count, count + mk.sum()); index[l] = idx; count += int(mk.sum())
    rows, cols, vals = [], [], []
    def link(a, b, g):
        rows.extend([a, b, a, b]); cols.extend([a, b, b, a]); vals.extend([g, g, -g, -g])
    g_sheet = 1.0 / RS
    for l, idx in index.items():
        for a, b in ((idx[:, :-1], idx[:, 1:]), (idx[:-1, :], idx[1:, :])):
            ok = (a >= 0) & (b >= 0); aa, bb = a[ok], b[ok]
            rows.extend(np.concatenate([aa, bb, aa, bb]).tolist()); cols.extend(np.concatenate([aa, bb, bb, aa]).tolist())
            vals.extend([g_sheet] * (2 * len(aa)) + [-g_sheet] * (2 * len(aa)))
    # barrels: node per layer, tied to the copper cells under the pad / via ring on that layer
    barrel_nodes = {}
    spacing = BOARD_THICKNESS / (len(LAYERS) - 1)
    for bi, b in enumerate(barrels):
        if b['net'] != net: continue
        nodes = []
        for l in b['layers']:
            n = count; count += 1; nodes.append((l, n))
            if l in index:
                bx0, by0, bx1, by1 = b['geom'].bounds
                i0, i1 = max(0, int((bx0 - x0) / CELL)), min(nx, int((bx1 - x0) / CELL) + 1)
                j0, j1 = max(0, int((by0 - y0) / CELL)), min(ny, int((by1 - y0) / CELL) + 1)
                sub = index[l][j0:j1, i0:i1]
                inside = shapely.contains_xy(b['geom'], X[j0:j1, i0:i1], Y[j0:j1, i0:i1]) & (sub >= 0)
                for c in sub[inside]: link(n, int(c), 4 * g_sheet)
        g_barrel = math.pi * b['drill'] * T_PLATING / (RHO * spacing)
        for (la, na), (lb, nb_) in zip(nodes, nodes[1:]):
            link(na, nb_, g_barrel * (LAYERS.index(lb) - LAYERS.index(la)) ** -1)
        barrel_nodes[bi] = (nodes, g_barrel)
    G = sp.csr_matrix((vals, (rows, cols)), shape=(count, count))
    I = np.zeros(count)
    missing = []
    for name, amps in terminals.items():
        entries = [e for e in pads_by_name.get(name, []) if e[0] == net]
        if not entries: missing.append(name); continue
        targets = []
        for _, lays, g, bi in entries:
            if bi is not None and bi in barrel_nodes: targets += [n for _, n in barrel_nodes[bi][0]]
            else:
                for l in lays:
                    if l in index:
                        bx0, by0, bx1, by1 = g.bounds
                        i0, i1 = max(0, int((bx0 - x0) / CELL)), min(nx, int((bx1 - x0) / CELL) + 1)
                        j0, j1 = max(0, int((by0 - y0) / CELL)), min(ny, int((by1 - y0) / CELL) + 1)
                        sub = index[l][j0:j1, i0:i1]; inside = shapely.contains_xy(g, X[j0:j1, i0:i1], Y[j0:j1, i0:i1]) & (sub >= 0)
                        targets += [int(c) for c in sub[inside]]
        for t in targets: I[t] += amps / len(targets)
    if missing: return dict(net=net, scenario=title, error=f'terminals not found on {net}: {missing}')
    # connected components: report islands that carry terminals separately (an open connection = infinite drop)
    ncomp, labels = sp.csgraph.connected_components(G != 0, directed=False)
    loaded = {labels[i] for i in np.nonzero(I)[0]}
    comp_sum = {c: I[labels == c].sum() for c in loaded}
    if len(loaded) > 1 or any(abs(v) > 1e-6 for v in comp_sum.values()):
        return dict(net=net, scenario=title, error=f'terminals sit on {len(loaded)} separate copper islands (net not connected for this current path)')
    keep = np.nonzero(labels == next(iter(loaded)))[0]
    Gk = G[keep][:, keep].tocsc(); Ik = I[keep]
    ref_node = int(np.argmin(Ik))                     # strongest sink = 0 V
    mask_keep = np.ones(len(keep), bool); mask_keep[ref_node] = False
    V = np.zeros(len(keep))
    V[mask_keep] = spla.spsolve(Gk[mask_keep][:, mask_keep], Ik[mask_keep])
    Vfull = np.full(count, np.nan); Vfull[keep] = V
    result = dict(net=net, scenario=title, terminals=terminals, total_current=round(sum(a for a in terminals.values() if a > 0), 2))
    result['drop_mV'] = round(1000 * (np.nanmax(V) - np.nanmin(V)), 1)
    w_req = required_width(result['total_current']); j_allow = result['total_current'] / w_req
    result['required_width_mm'] = round(w_req, 2); result['allowed_A_per_mm'] = round(j_allow, 2)
    maps = {}
    hot_area = 0.0; peak = (0.0, None, None, None)
    # keep-out around terminal pads (current crowding at the lead is not a copper-width problem)
    term_geoms = unary_union([g.buffer(0.5) for name in terminals for _, _, g, _ in pads_by_name.get(name, [])])
    for l, idx in index.items():
        Vl = np.where(idx >= 0, Vfull[np.maximum(idx, 0)], np.nan)
        gy, gx = np.gradient(Vl, CELL)
        j = np.sqrt(gx ** 2 + gy ** 2) / RS                      # A per mm of width
        j = np.where(np.isnan(j), 0.0, j)
        near_term = shapely.contains_xy(term_geoms, X, Y) if not term_geoms.is_empty else np.zeros_like(j, bool)
        jj = np.where(near_term, 0.0, j)
        hot = jj > j_allow; hot_area += hot.sum() * CELL * CELL
        k = np.unravel_index(np.argmax(jj), jj.shape)
        if jj[k] > peak[0]: peak = (float(jj[k]), l, float(X[k]), float(Y[k]))
        maps[l] = (j, masks[l], hot)
    result['peak_A_per_mm'] = round(peak[0], 2); result['peak_at'] = [peak[1], round(peak[2] or 0, 2), round(peak[3] or 0, 2)]
    result['hot_area_mm2'] = round(hot_area, 1)
    via_rows = []
    for bi, (nodes, g_barrel) in barrel_nodes.items():
        b = barrels[bi]; currents = []
        for (la, na), (lb, nb_) in zip(nodes, nodes[1:]):
            va, vb = Vfull[na], Vfull[nb_]
            if not (np.isnan(va) or np.isnan(vb)): currents.append(abs(va - vb) * g_barrel / (LAYERS.index(lb) - LAYERS.index(la)))
        cur = max(currents) if currents else 0.0
        via_rows.append(dict(kind=b['kind'], ref=b['ref'], pad=b['pad'], x=round(b['x'], 2), y=round(b['y'], 2), drill=b['drill'], current=round(cur, 2)))
    vias = [v for v in via_rows if v['kind'] == 'via']
    result['vias'] = len(vias); result['vias_over_limit'] = [v for v in vias if v['current'] > VIA_LIMIT]
    result['max_via_current'] = max([v['current'] for v in vias], default=0.0)
    result['via_currents'] = [[v['x'], v['y'], v['current']] for v in vias]   # every via with its current: the step that adds vias to the arrays reads this
    # picture
    try:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        shown = [l for l in LAYERS if l in maps]
        fig, axes = plt.subplots(1, len(shown), figsize=(5.5 * len(shown), 5.5 * ny / max(nx, 1) + 1.2), squeeze=False)
        vmax = max(2 * j_allow, 1e-3)
        for ax, l in zip(axes[0], shown):
            j, mk, hot = maps[l]
            img = np.where(mk, j, np.nan)
            im = ax.imshow(img, origin='upper', extent=(x0, x0 + nx * CELL, y0 + ny * CELL, y0), cmap='turbo', vmin=0, vmax=vmax)
            if hot.any(): ax.contour(xs, ys, hot.astype(float), levels=[0.5], colors='white', linewidths=0.8)
            for v in vias:
                if True:
                    ax.plot(v['x'], v['y'], 'o', ms=3, mfc='none', mec='red' if v['current'] > VIA_LIMIT else 'black', mew=0.8)
            ax.set_title(l); ax.set_aspect('equal'); ax.tick_params(labelsize=7)
        fig.colorbar(im, ax=axes[0].tolist(), shrink=0.8, label='A per mm of copper width')
        fig.suptitle(f'{net} - {title}: {result["total_current"]} A, drop {result["drop_mV"]} mV, allowed {j_allow:.2f} A/mm (white = above), '
                     f'max via {result["max_via_current"]} A', fontsize=9)
        png = os.path.join(out_dir, f'{net.replace("$", "")}_{title}.png'.replace(' ', '_'))
        fig.savefig(png, dpi=110); plt.close(fig); result['png'] = os.path.basename(png)
    except Exception as exc:
        result['png_error'] = str(exc)
    return result

scenarios = json.load(open(scenario_path, encoding='utf-8'))
results = []
for sc in scenarios['scenarios']:
    for net, terminals in sc['nets'].items():
        r = simulate(net, terminals, sc['name']); results.append(r)
        if 'error' in r: print(f'{net:10s} {sc["name"]:14s} ERROR {r["error"]}')
        else:
            print(f'{net:10s} {sc["name"]:14s} {r["total_current"]:5.1f} A drop {r["drop_mV"]:7.1f} mV peak {r["peak_A_per_mm"]:5.2f} A/mm '
                  f'(allowed {r["allowed_A_per_mm"]:.2f}) hot {r["hot_area_mm2"]:6.1f} mm2 vias {r["vias"]:3d} max via {r["max_via_current"]:5.2f} A '
                  f'over {len(r["vias_over_limit"])}', flush=True)
json.dump(results, open(os.path.join(out_dir, 'dc_pi_results.json'), 'w'), indent=1)
lines = ['# 直流电源完整性仿真结果', '', f'板子：{os.path.basename(board_path)}；1 oz；温升 {TEMP_RISE:g} °C；网格 {CELL} mm；每孔上限 {VIA_LIMIT} A', '',
         '| 网络 | 工况 | 电流 A | 压降 mV | 峰值 A/mm | 允许 A/mm | 超标面积 mm² | 过孔数 | 最大单孔电流 A | 超限过孔 | 图 |', '|---|---|---|---|---|---|---|---|---|---|---|']
for r in results:
    if 'error' in r: lines.append(f'| {r["net"]} | {r.get("scenario", "")} | — | — | — | — | — | — | — | — | {r["error"]} |'); continue
    lines.append(f'| {r["net"]} | {r["scenario"]} | {r["total_current"]} | {r["drop_mV"]} | {r["peak_A_per_mm"]} | {r["allowed_A_per_mm"]} | {r["hot_area_mm2"]} | '
                 f'{r["vias"]} | {r["max_via_current"]} | {len(r["vias_over_limit"])} | {r.get("png", "")} |')
open(os.path.join(out_dir, 'dc_pi_results.md'), 'w', encoding='utf-8').write('\n'.join(lines) + '\n')
print('wrote', os.path.join(out_dir, 'dc_pi_results.md'))
