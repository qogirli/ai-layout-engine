"""Add the heatsink outlines of rules/heatsink_blocks.json (HS1, HS3) to a board as mechanical footprints.
They are not in the netlist (the schematic lists HS1 96*45*25 and HS3 without footprints): board-only, no pads,
courtyard = heatsink outline so DRC and the placer keep other top-side parts out; the parts that sit under the plate
(U2, U6 under HS1) are exempted from courtyard overlap with it in the DRU (stage2c_rules.py).
Idempotent: an existing HS1 / HS3 footprint is replaced.
usage: python add_heatsinks.py in.kicad_pcb out.kicad_pcb"""
import sys, os, re, json, uuid
here = os.path.dirname(os.path.abspath(__file__))
src, dst = sys.argv[1:3]
blocks = {k: v for k, v in json.load(open(os.path.join(here, '../rules/heatsink_blocks.json'), encoding='utf-8')).items() if not k.startswith('_')}
text = open(src, encoding='utf-8').read()
def u(): return str(uuid.uuid4())
def rect(layer, w, h, width):
    return (f'\t\t(fp_rect\n\t\t\t(start {-w / 2:.3f} {-h / 2:.3f})\n\t\t\t(end {w / 2:.3f} {h / 2:.3f})\n'
            f'\t\t\t(stroke\n\t\t\t\t(width {width})\n\t\t\t\t(type solid)\n\t\t\t)\n\t\t\t(fill no)\n\t\t\t(layer "{layer}")\n\t\t\t(uuid "{u()}")\n\t\t)\n')
def prop(name, value, layer, hide):
    return (f'\t\t(property "{name}" "{value}"\n\t\t\t(at 0 0 0)\n\t\t\t(layer "{layer}")\n' + ('\t\t\t(hide yes)\n' if hide else '') +
            f'\t\t\t(uuid "{u()}")\n\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t\t(thickness 0.15)\n\t\t\t\t)\n\t\t\t)\n\t\t)\n')
def holes(b):
    """M3 screw holes (3.5 mm NPTH) through the board into the heatsink, relative to the plate centre"""
    pcx, pcy = b['plate'][0], b['plate'][1]; out = ''
    for k, (hx, hy) in enumerate(b.get('screw_holes', [])):
        out += (f'\t\t(pad "" np_thru_hole circle\n\t\t\t(at {hx - pcx:.3f} {hy - pcy:.3f})\n\t\t\t(size 3.5 3.5)\n\t\t\t(drill 3.5)\n'
                f'\t\t\t(layers "*.Cu" "*.Mask")\n\t\t\t(uuid "{u()}")\n\t\t)\n')
    return out
added = []
for name, b in blocks.items():
    ref = b['heatsink_ref']; _, _, w, h = b['plate']
    # drop an existing footprint with this reference
    parts = re.split(r'(?=\n\t\(footprint )', text)
    text = ''.join(p for p in parts if f'(property "Reference" "{ref}"' not in p)
    fp = (f'\n\t(footprint "HEATSINK_{w:g}x{h:g}x{b["height_mm"]:g}"\n\t\t(layer "F.Cu")\n\t\t(uuid "{u()}")\n\t\t(at -60 -60 0)\n'
          + prop('Reference', ref, 'F.SilkS', False) + prop('Value', f'{w:g}*{h:g}*{b["height_mm"]:g}', 'F.Fab', True)
          + prop('Datasheet', '', 'F.Fab', True) + prop('Description', 'heatsink outline, ' + ', '.join(b['members']), 'F.Fab', True)
          + '\t\t(attr board_only exclude_from_pos_files exclude_from_bom)\n'
          + rect('F.CrtYd', w, h, 0.05) + rect('F.Fab', w, h, 0.1) + rect('F.SilkS', w, h, 0.15) + holes(b) + '\t)')
    i = text.index('\n\t(footprint ')
    text = text[:i] + fp + text[i:]
    added.append(f'{ref} {w:g} x {h:g} mm ({"+".join(b["members"])})')
open(dst, 'w', encoding='utf-8').write(text)
print('added', '; '.join(added))
