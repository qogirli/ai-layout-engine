import sys, json
sys.argv_saved = list(sys.argv)
board, zones_p, vm, pj, out = sys.argv[1:6]
sys.argv = ['x', board, zones_p, vm, '/tmp/_unused.json']
src = open(__import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)), 'cpsat_two_stage_place.py')).read().split('# ---------------- Stage A')[0]
exec(src)
from PIL import Image, ImageDraw, ImageFont
P = json.load(open(pj))
S_ = 9; pad = 20
W, H = int((BX1 - BX0) * S_) + 2 * pad, int((BY1 - BY0) * S_) + 2 * pad
font = ImageFont.truetype('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc', 11)
def T(x, y): return ((x - BX0) * S_ + pad, (y - BY0) * S_ + pad)
cols = {'Z1': (255, 220, 220), 'Z2': (255, 235, 200), 'Z3': (255, 250, 200), 'Z4': (230, 220, 255), 'Z5': (255, 210, 240), 'PE': (210, 255, 210), 'Z6': (200, 240, 255), 'Ba': (215, 215, 215), 'Z7': (225, 255, 225), 'Z8': (220, 235, 255)}
for side in ('F', 'B'):
    im = Image.new('RGB', (W, H), 'white'); d = ImageDraw.Draw(im)
    d.rectangle([T(BX0, BY0), T(BX1, BY1)], outline='black', width=2)
    for z, r in P['zones_mm'].items():
        d.rectangle([T(r[0], r[1]), T(r[2], r[3])], outline=(140, 140, 140)); d.text(T(r[0] + 0.5, r[1] + 0.3), z, fill=(110, 110, 110), font=font)
    for h, p in holes.items():
        d.ellipse([T(p['x'] - 1.5, p['y'] - 1.5), T(p['x'] + 1.5, p['y'] + 1.5)], outline='black'); d.ellipse([T(p['x'] - 5.5, p['y'] - 5.5), T(p['x'] + 5.5, p['y'] + 5.5)], outline=(200, 200, 200))
    for ref, v in P['parts'].items():
        if ref not in comps: continue   # heatsink block members / heatsink outlines: drawn as their block
        wr = world_rect(comps[ref], v['rot']); w, h = wr[2] - wr[0], wr[3] - wr[1]
        on = v.get('side', 'F') == side
        nets = {pd[3] for pd in comps[ref]['pads']}
        vs = {vmap.get(n, 0) for n in nets if n}
        c = (0, 110, 255) if 640 in vs else (210, 0, 0) if 340 in vs else (0, 150, 0) if 'PE' in nets else (50, 50, 50)
        box = [T(v['cx'] - w / 2, v['cy'] - h / 2), T(v['cx'] + w / 2, v['cy'] + h / 2)]
        if on:
            d.rectangle(box, fill=cols.get(v['zone'][:2], (240, 240, 240)), outline=c)
            d.text((box[0][0] + 2, box[0][1] + 1), ref, fill=c, font=font)
        elif side == 'B':
            d.rectangle(box, outline=(225, 225, 225))
    im.save(out.replace('.png', f'_{side}.png'))
print('ok', len(P['parts']), 'bottom', sum(1 for v in P['parts'].values() if v.get('side') == 'B'), 'failed', P.get('failed_zones'))
