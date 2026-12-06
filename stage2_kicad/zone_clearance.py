"""Set the own clearance of the zones whose name starts with a prefix (plain python, works on the board text).
usage: zone_clearance.py BOARD NAME_PREFIX MM      e.g. zone_clearance.py board.kicad_pcb plane_ 0.3

Why (12-06, qogir: "why do the vias cut such large holes into the copper"): the zone filler keeps the larger of the zone's own clearance and the rule between the
two nets. The inner planes carried KiCad's default zone clearance 0.5 mm, so every low-voltage via cut a 1.5 mm hole into the ground plane where the rule asks for
0.15 mm; 0.3 mm is an ordinary inner-layer value for a 0.25 mm drill. The zones have to be filled again afterwards."""
import re, sys

def set_clearance(text, prefix, value):
    changed = 0
    def patch(match):
        nonlocal changed
        body = match.group(0)
        name = re.search(r'\(name "([^"]*)"\)', body)
        if not name or not name.group(1).startswith(prefix): return body
        head_end = body.find('(polygon') if '(polygon' in body else len(body)
        head, count = re.subn(r'(\(connect_pads[^()]*\(clearance )[\d.]+(\))', lambda m: f'{m.group(1)}{value:g}{m.group(2)}', body[:head_end], count=1)
        changed += count
        return head + body[head_end:]
    return re.sub(r'\n\t\(zone\n.*?\n\t\)(?=\n)', patch, text, flags=re.S), changed

if __name__ == '__main__':
    path, prefix, value = sys.argv[1], sys.argv[2], float(sys.argv[3])
    text, changed = set_clearance(open(path, encoding='utf-8').read(), prefix, value)
    open(path, 'w', encoding='utf-8', newline='').write(text)
    print(f'zone clearance {value:g} mm on {changed} zones named {prefix}*')
