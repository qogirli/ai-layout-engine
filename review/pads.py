"""pads.py BOARD REF[,REF...] : pad -> position, layer, net, class (classes from the .kicad_pro beside the board); pairs.py-like lookup: --pair A B prints the clearance"""
import sys, re, json, math, fnmatch
board = sys.argv[1]; refs = sys.argv[2].split(',')
t = open(board, encoding='utf-8').read()
pro = json.load(open(board.replace('.kicad_pcb', '.kicad_pro'))); pats = pro['net_settings'].get('netclass_patterns', [])
def cls(net):
    for p in pats:
        if p['pattern'] == net or fnmatch.fnmatchcase(net, p['pattern']): return p['netclass']
    return 'Default'
mat = json.load(open(board.replace('.kicad_pcb', '.clearance_matrix.json')))
def clr(a, b):
    for k in (a + '|' + b, b + '|' + a):
        if k in mat['pairs']: return mat['pairs'][k], mat.get('preferred', {}).get(k)
    return mat['base_clearance_mm'], None
if refs[0] == '--pair': print(clr(sys.argv[3], sys.argv[4])); sys.exit()
for m in re.finditer(r'\n\t\(footprint\b', t):
    s = m.start(); d = 0; j = s + 1
    while True:
        c = t[j]
        if c == '(': d += 1
        elif c == ')':
            d -= 1
            if d == 0: break
        j += 1
    b = t[s:j + 1]; ref = re.search(r'\(property "Reference" "([^"]+)"', b).group(1)
    if ref not in refs: continue
    at = re.search(r'\(at ([-\d.]+) ([-\d.]+)(?: ([-\d.]+))?\)', b); fx, fy, rot = float(at.group(1)), float(at.group(2)), float(at.group(3) or 0)
    lay = re.search(r'\(layer "([^"]+)"\)', b).group(1)
    for p in re.finditer(r'\(pad "([^"]*)" (\w+) (\w+)\s+\(at ([-\d.]+) ([-\d.]+)(?: ([-\d.]+))?\)\s+\(size ([\d.]+) ([\d.]+)\)(.*?)(?=\n\t\t\(pad |\Z)', b, re.S):
        num, kind, shape, px, py, prot, w, h, rest = p.groups(); px, py = float(px), float(py); a = math.radians(rot)
        x = fx + px * math.cos(a) + py * math.sin(a); y = fy - px * math.sin(a) + py * math.cos(a)
        net = re.search(r'\(net "([^"]*)"\)', rest); net = net.group(1) if net else ''
        if abs((float(prot or 0) - 0) % 180) > 1: w, h = h, w   # the pad angle in the file is absolute
        print('%s.%s %s %s at (%.2f, %.2f) size %sx%s %s net %s [%s]' % (ref, num, kind, lay if kind == 'smd' else 'through', x, y, w, h, shape, net, cls(net)))
