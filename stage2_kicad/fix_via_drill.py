"""Give vias a drill that leaves the minimum annular ring (text edit of a saved .kicad_pcb, no pcbnew needed).

KiCad's session import takes the via diameter from the Freerouting padstack ("Via[0-3]_600:300_um") but a drill from the net
class of the via's net: 0.6 mm vias on a power-rail net came back with the rail class drill 0.5 mm, an annular ring of 0.05 mm
(cp14 re-test: 9 vias, DRC annular_width).  All three padstacks of the DSN have drill = diameter / 2, so a via whose ring is
below the minimum gets that drill back.
Same pass, tracks: Freerouting narrows a wire at a tight pin exit (cp14 re-test: two AMP0M stubs of 0.1874 mm against the board minimum
0.2 mm); a track narrower than the minimum gets the minimum (a few micrometres: the clearance it had stays far above the minimum).
usage: python fix_via_drill.py board.kicad_pcb [minimum ring in mm, default 0.1] [minimum track width in mm, default 0.2]"""
import re, sys

def fix_text(text, minimum_ring=0.1):
    """returns (new text, number of vias changed)"""
    changed = 0
    out, position = [], 0
    for match in re.finditer(r'\n\t\(via\n', text):
        end = text.find('\n\t)\n', match.start())
        if end < 0 or match.start() < position: continue
        block = text[match.start():end]
        size = re.search(r'\(size ([\d.]+)\)', block)
        drill = re.search(r'\(drill ([\d.]+)\)', block)
        if size and drill and (float(size.group(1)) - float(drill.group(1))) / 2 < minimum_ring - 1e-9:
            new_drill = f'{float(size.group(1)) / 2:g}'
            block = block[:drill.start()] + f'(drill {new_drill})' + block[drill.end():]
            changed += 1
        out.append(text[position:match.start()]); out.append(block); position = end
    out.append(text[position:])
    return ''.join(out), changed

def fix_track_width(text, minimum_width=0.2):
    """returns (new text, number of tracks widened)"""
    count = [0]
    def widen(match):
        if float(match.group(2)) < minimum_width - 1e-9:
            count[0] += 1
            return match.group(1) + f'{minimum_width:g}' + ')'
        return match.group(0)
    return re.sub(r'(\n\t\(segment\n\t\t\(start [^\n]*\n\t\t\(end [^\n]*\n\t\t\(width )([\d.]+)\)', widen, text), count[0]

if __name__ == '__main__':
    path = sys.argv[1]
    minimum = float(sys.argv[2]) if len(sys.argv) > 2 else 0.1
    minimum_width = float(sys.argv[3]) if len(sys.argv) > 3 else 0.2
    original = open(path, encoding='utf-8').read()
    fixed, count = fix_text(original, minimum)
    fixed, widened = fix_track_width(fixed, minimum_width)
    if count or widened: open(path, 'w', encoding='utf-8', newline='').write(fixed)
    print('via drills fixed', count, 'tracks widened', widened)
