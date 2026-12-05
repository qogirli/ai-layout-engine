"""Render a floorplan (polygon zones + isolation line) and, optionally, a placement on top of it, for review.
Top view: zones filled, top-side parts with their pads (power pads red / bus orange / PE green), heatsink plates dashed.
Bottom view: bottom-side parts (mirrored footprints), THT pad clusters greyed.
usage: python render_plan.py floorplan.json [placement.json|-] out_prefix"""
import sys, os, json
here = os.path.dirname(os.path.abspath(__file__))
FLOORPLAN_PATH, PLACEMENT_PATH, OUT = sys.argv[1:4]
sys.argv = ['x', os.path.join(here, '../stage2_kicad/cand_O_original.kicad_pcb'), os.path.join(here, '../stage2_kicad/zones.json'),
            os.path.join(here, '../stage2_kicad/voltage_map_full.json'), '/tmp/_unused.json']
exec(open(os.path.join(here, 'cpsat_two_stage_place.py'), encoding='utf-8').read().split('# ---------------- Stage A')[0])
from PIL import Image, ImageDraw, ImageFont
FP = json.load(open(FLOORPLAN_PATH))
P = json.load(open(PLACEMENT_PATH))['parts'] if PLACEMENT_PATH != '-' else {}
SCALE, PAD = 7, 30
W, H = int((BX1 - BX0) * SCALE) + 2 * PAD, int((BY1 - BY0) * SCALE) + 2 * PAD + 30
FONT_PATH = '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc'
big, small, tiny = (ImageFont.truetype(FONT_PATH, s) for s in (15, 11, 9))
def T(x, y): return ((x - BX0) * SCALE + PAD, (y - BY0) * SCALE + PAD)
NAMES = {'Z1_ACInput_EMI': 'Z1 交流输入/EMI/PE', 'Z2_Heater': 'Z2 加热', 'Z3_Rectifier_Bus': 'Z3 防浪涌/整流/母线电容', 'Z4_IPM_Motor': 'Z4 IPM+可控硅散热片/电机',
         'Z5_FlybackPrimary': 'Z5 反激初级', 'Z6_IsolatedSecondary': 'Z6 隔离次级', 'Z7_LowVoltagePower': 'Z7 低压电源', 'Z8_MCU_Analog': 'Z8 MCU/模拟',
         'PE_Terminals': 'PE', 'Barrier_Straddle': '隔离带'}
FILL = {'Z1': (255, 228, 220), 'Z2': (255, 238, 205), 'Z3': (255, 247, 210), 'Z4': (236, 226, 255), 'Z5': (255, 220, 240),
        'Z6': (210, 236, 255), 'Z7': (222, 250, 222), 'Z8': (220, 232, 255), 'PE': (215, 255, 215), 'Ba': (230, 230, 230)}
MAINS = {'AC_L', 'AC_N', '$2N4377', 'PL', 'PN', 'PL1', 'HEAT_L', 'HEAT_N'}
BUS = {'VBUS1', 'U', 'V', 'W', 'I_SHUNT', '$2N4299', '$2N4276'}
def pad_colour(net):
    if net in MAINS: return (220, 0, 0)
    if net in BUS: return (240, 130, 0)
    if net == 'PE': return (0, 150, 0)
    return (90, 90, 90)
def rects(r): return r if isinstance(r[0], (list, tuple)) else [r]
def place_geometry(ref, v):
    """world rect + world pads of a placed part (bottom parts mirrored in local y, as module_place does)"""
    p = comps[ref]; side = v.get('side', 'F'); th = v['rot']
    x0, y0, x1, y1 = p['rect']
    if side == 'B': y0, y1 = -y1, -y0
    c = [rot_pt(a, b, th) for a in (x0, x1) for b in (y0, y1)]
    rx0, ry0, rx1, ry1 = min(a for a, _ in c), min(b for _, b in c), max(a for a, _ in c), max(b for _, b in c)
    mx, my = (rx0 + rx1) / 2, (ry0 + ry1) / 2
    def world(px, py):
        if side == 'B': py = -py
        X, Y = rot_pt(px, py, th); return X - mx + v['cx'], Y - my + v['cy']
    pads = [(world(px, py), sx, sy, t, net) for num, px, py, net, sx, sy, t in p['pads']]
    core = []
    for b in p.get('core', []):
        cc = [world(a, bb) for a in (b[0], b[2]) for bb in (b[1], b[3])]
        core.append((min(a for a, _ in cc), min(b_ for _, b_ in cc), max(a for a, _ in cc), max(b_ for _, b_ in cc)))
    return (v['cx'] - (rx1 - rx0) / 2, v['cy'] - (ry1 - ry0) / 2, v['cx'] + (rx1 - rx0) / 2, v['cy'] + (ry1 - ry0) / 2), pads, core
def dashed_rect(d, box, colour, width=2, dash=6):
    (x0, y0), (x1, y1) = T(box[0], box[1]), T(box[2], box[3])
    for a, b, horizontal in (((x0, y0), (x1, y0), 1), ((x0, y1), (x1, y1), 1), ((x0, y0), (x0, y1), 0), ((x1, y0), (x1, y1), 0)):
        length = (b[0] - a[0]) if horizontal else (b[1] - a[1]); k = 0
        while k < length:
            e = min(k + dash, length)
            d.line([(a[0] + k, a[1]), (a[0] + e, a[1])] if horizontal else [(a[0], a[1] + k), (a[0], a[1] + e)], fill=colour, width=width); k += 2 * dash
for side in ('F', 'B'):
    im = Image.new('RGB', (W, H), 'white'); d = ImageDraw.Draw(im)
    d.rectangle([T(BX0, BY0), T(BX1, BY1)], outline='black', width=3)
    for z, r in FP['zones_mm'].items():
        for k, rr in enumerate(rects(r)):
            d.rectangle([T(rr[0], rr[1]), T(rr[2], rr[3])], fill=FILL.get(z[:2], (240, 240, 240)))
    for z, r in FP['zones_mm'].items():
        for k, rr in enumerate(rects(r)):
            d.rectangle([T(rr[0], rr[1]), T(rr[2], rr[3])], outline=(120, 120, 120), width=1)
        r0 = rects(r)[0]; x, y = T(r0[0] + 0.6, r0[1] + 0.4)
        d.text((x, y), NAMES.get(z, z), fill=(80, 80, 80), font=big)
    iso = FP.get('isolation')
    if iso:
        for seg in iso['segments']:
            a, b = ((seg['from'], seg['line']), (seg['to'], seg['line'])) if seg['axis'] == 'h' else ((seg['line'], seg['from']), (seg['line'], seg['to']))
            d.line([T(*a), T(*b)], fill=(230, 0, 0), width=3)
        d.text(T(iso['secondary_rect'][0] + 0.5, iso['secondary_rect'][3] - 4), '隔离线（红）', fill=(200, 0, 0), font=small)
    for h, hp in holes.items():
        d.ellipse([T(hp['x'] - 1.6, hp['y'] - 1.6), T(hp['x'] + 1.6, hp['y'] + 1.6)], outline='black', width=2)
        d.ellipse([T(hp['x'] - 5.5, hp['y'] - 5.5), T(hp['x'] + 5.5, hp['y'] + 5.5)], outline=(150, 150, 150))
    for ref, v in sorted(P.items(), key=lambda kv: -1 if kv[0].startswith('BLOCK_') else 0):
        if ref not in comps: continue
        box, pads, core = place_geometry(ref, v)
        on = v.get('side', 'F') == side
        if ref.startswith('BLOCK_'):
            if side == 'F':
                for c in core: d.rectangle([T(c[0], c[1]), T(c[2], c[3])], fill=(205, 195, 235), outline=(90, 60, 160), width=2)
                dashed_rect(d, (box[0], box[1], box[2], box[3]), (90, 60, 160))
                d.text(T(box[0] + 0.5, box[3] - 3.0), {'BLOCK_HS1': 'HS1 散热片 60×40（U2 IPM + U6 可控硅）', 'BLOCK_HS3': 'HS3 散热片（BD1）'}.get(ref, ref), fill=(90, 60, 160), font=small)
                for (px, py), sx, sy, t, net in pads:
                    d.rectangle([T(px - sx / 2, py - sy / 2), T(px + sx / 2, py + sy / 2)], fill=pad_colour(net))
                for member in BLOCKS[ref]['members']:
                    mv = P.get(member)
                    if mv: d.text(T(mv['cx'] - 2, mv['cy'] - 1), member, fill=(60, 30, 130), font=big)
            else:
                for (px, py), sx, sy, t, net in pads:
                    if t != 'smd': d.rectangle([T(px - sx / 2, py - sy / 2), T(px + sx / 2, py + sy / 2)], fill=(200, 200, 200))
            continue
        if on:
            d.rectangle([T(box[0], box[1]), T(box[2], box[3])], fill=(255, 255, 255) if side == 'F' else (245, 245, 245), outline=(40, 40, 40))
            for (px, py), sx, sy, t, net in pads:
                d.rectangle([T(px - sx / 2, py - sy / 2), T(px + sx / 2, py + sy / 2)], fill=pad_colour(net))
            if (box[2] - box[0]) * (box[3] - box[1]) > 12 or ref.startswith(('U', 'J', 'CN', 'T', 'Q')):
                d.text((T(box[0], box[1])[0] + 1, T(box[0], box[1])[1]), ref, fill=(0, 0, 0), font=tiny if (box[2] - box[0]) < 6 else small)
        elif side == 'B':
            for (px, py), sx, sy, t, net in pads:
                if t != 'smd': d.rectangle([T(px - sx / 2, py - sy / 2), T(px + sx / 2, py + sy / 2)], fill=(205, 205, 205))
    n_top = sum(1 for r, v in P.items() if r in comps and v.get('side', 'F') == 'F'); n_bot = sum(1 for r, v in P.items() if r in comps and v.get('side') == 'B')
    d.text((PAD, H - 26), ('顶层' if side == 'F' else '底层（从顶面透视，THT 焊盘灰色）') + f'   顶层件 {n_top}  底层件 {n_bot}   焊盘颜色：红=交流/加热 橙=母线/电机 绿=PE',
           fill='black', font=small)
    im.save(f'{OUT}_{side}.png')
print('wrote', f'{OUT}_F.png', f'{OUT}_B.png')
