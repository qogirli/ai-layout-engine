"""view_board.py BOARD OUT.png X0 Y0 X1 Y1 [SCALE px/mm] [--ref REF_BOARD] [--layers F.Cu,B.Cu,In2.Cu] [--labels]
One panel per layer: pours (pale), tracks, pads (with reference.pad when --labels), vias. Tracks / vias that are not in REF_BOARD are drawn in magenta."""
import sys, re, math, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'stage2_cpsat'))
from kicad_sexpr_render import parse, find
from PIL import Image, ImageDraw, ImageFont

args = [a for a in sys.argv[1:] if not a.startswith('--')]
board, out = args[0], args[1]; X0, Y0, X1, Y1 = map(float, args[2:6]); S = float(args[6]) if len(args) > 6 else 20.0
def opt(name, default=None): return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default
ref_path = opt('--ref'); layers = (opt('--layers') or 'F.Cu,B.Cu,In2.Cu').split(','); labels = '--labels' in sys.argv
text = open(board, encoding='utf-8').read(); root = parse(text)
COLORS = {'F.Cu': (200, 40, 40), 'B.Cu': (40, 70, 200), 'In2.Cu': (30, 140, 60), 'In1.Cu': (200, 130, 0)}
SEG = re.compile(r'\(segment\s+\(start ([-\d.]+) ([-\d.]+)\)\s+\(end ([-\d.]+) ([-\d.]+)\)\s+\(width ([\d.]+)\)\s+\(layer "([^"]+)"\)\s+\(net "([^"]*)"\)')
VIA = re.compile(r'\(via\s+(?:\(locked yes\)\s+)?\(at ([-\d.]+) ([-\d.]+)\)\s+\(size ([\d.]+)\)\s+\(drill ([\d.]+)\)')
ref_segs = set(); ref_vias = set()
if ref_path:
    rt = open(ref_path, encoding='utf-8').read()
    ref_segs = {m.groups()[:6] for m in SEG.finditer(rt)}; ref_vias = {m.groups()[:2] for m in VIA.finditer(rt)}
W, H = int((X1 - X0) * S), int((Y1 - Y0) * S)
try: font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', max(9, int(S * 0.45)))
except Exception: font = ImageFont.load_default()
panels = []
P = lambda x, y: ((x - X0) * S, (y - Y0) * S)
inside = lambda x, y, m=3.0: X0 - m <= x <= X1 + m and Y0 - m <= y <= Y1 + m
pads = []
for fp in find(root, 'footprint'):
    at = find(fp, 'at')[0]; fx, fy = float(at[1]), float(at[2]); fa = float(at[3]) if len(at) > 3 else 0.0
    if not inside(fx, fy, 40): continue
    ref = next((p[2] for p in find(fp, 'property') if p[1] == 'Reference'), '?'); a = math.radians(fa)
    for pad in find(fp, 'pad'):
        pat = find(pad, 'at')[0]; px, py = float(pat[1]), float(pat[2]); pang = float(pat[3]) if len(pat) > 3 else 0.0
        size = find(pad, 'size')[0]; w, h = float(size[1]), float(size[2])
        x = fx + px * math.cos(a) + py * math.sin(a); y = fy - px * math.sin(a) + py * math.cos(a)
        if not inside(x, y): continue
        lay = find(pad, 'layers')[0][1:]; net = (find(pad, 'net') or [[None, '']])[0][-1]
        on = set(layers) if any(l == '*.Cu' for l in lay) else {l for l in lay if l.endswith('.Cu')}
        t = -math.radians(pang); c, s = math.cos(t), math.sin(t)
        corners = [(x + dx * c - dy * s, y + dx * s + dy * c) for dx, dy in ((-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2))]
        if len(pad) > 3 and pad[3] == 'custom':   # the copper is the polygon in the primitives (pad coordinates, turned with the pad)
            for prim in (find(pad, 'primitives') or [[]])[0][1:]:
                if isinstance(prim, list) and prim[0] == 'gr_poly':
                    poly = [(x + float(q[1]) * c - float(q[2]) * s, y + float(q[1]) * s + float(q[2]) * c) for q in find(find(prim, 'pts')[0], 'xy')]
                    pads.append((on, poly, '', net, pad[2], (x, y), 'rect', 1.0))
        pads.append((on, corners, f'{ref}.{pad[1]}', net, pad[2], (x, y), pad[3] if len(pad) > 3 else 'rect', min(w, h)))
zones = []
for zone in find(root, 'zone'):
    if find(zone, 'keepout'): continue
    for fpoly in find(zone, 'filled_polygon'):
        layer = find(fpoly, 'layer')[0][1]
        pts = [(float(p[1]), float(p[2])) for p in find(find(fpoly, 'pts')[0], 'xy')]
        if any(inside(x, y, 0) for x, y in pts[::5]) or True: zones.append((layer, pts))
for layer in layers:
    im = Image.new('RGB', (W, H), 'white'); d = ImageDraw.Draw(im, 'RGBA'); col = COLORS.get(layer, (90, 90, 90))
    for zl, pts in zones:
        if zl == layer: d.polygon([P(x, y) for x, y in pts], fill=col + (60,))
    for m in SEG.finditer(text):
        x1, y1, x2, y2, w, l, net = m.groups()
        if l != layer: continue
        x1, y1, x2, y2, w = float(x1), float(y1), float(x2), float(y2), float(w)
        if not (inside(x1, y1) or inside(x2, y2)): continue
        new = bool(ref_path) and m.groups()[:6] not in ref_segs
        c = (230, 0, 230) if new else col; r = max(1, w * S / 2)
        d.line([P(x1, y1), P(x2, y2)], fill=c + (255,), width=max(1, int(round(w * S))))
        for x, y in ((x1, y1), (x2, y2)): d.ellipse([P(x, y)[0] - r, P(x, y)[1] - r, P(x, y)[0] + r, P(x, y)[1] + r], fill=c + (255,))
    for on, corners, name, net, kind, centre, shape, small in pads:
        if layer not in on: continue
        fill = (150, 110, 0, 255) if kind == 'thru_hole' else (90, 90, 90, 255) if kind == 'np_thru_hole' else tuple(int(v * 0.55) for v in col) + (255,)
        if shape in ('circle', 'oval') and kind != 'smd':
            cx, cy = P(*centre); xs = [P(*c)[0] for c in corners]; ys = [P(*c)[1] for c in corners]; d.rounded_rectangle([min(xs), min(ys), max(xs), max(ys)], radius=small * S / 2, fill=fill)
        else: d.polygon([P(*c) for c in corners], fill=fill)
    for m in VIA.finditer(text):
        x, y, size, drill = map(float, m.groups())
        if not inside(x, y): continue
        new = bool(ref_path) and m.groups()[:2] not in ref_vias
        cx, cy = P(x, y); r = size * S / 2; r2 = drill * S / 2
        d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(230, 0, 230, 255) if new else (120, 120, 120, 255)); d.ellipse([cx - r2, cy - r2, cx + r2, cy + r2], fill=(255, 255, 255, 255))
    if labels:
        for on, corners, name, net, kind, centre, shape, small in pads:
            if layer in on:
                cx, cy = P(*centre); d.text((cx - 2, cy - 4), name + (' ' + net if net and S >= 30 else ''), fill=(0, 0, 0, 255), font=font)
    d.text((4, 4), f'{layer}  x {X0:.0f}..{X1:.0f}  y {Y0:.0f}..{Y1:.0f}', fill=(0, 0, 0, 255), font=font)
    panels.append(im)
canvas = Image.new('RGB', (W * len(panels) + 8 * (len(panels) - 1), H), (40, 40, 40))
for i, im in enumerate(panels): canvas.paste(im, (i * (W + 8), 0))
canvas.save(out); print(out, canvas.size)
