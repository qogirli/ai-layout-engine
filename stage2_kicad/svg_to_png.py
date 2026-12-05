"""Convert KiCad SVG plots to PNG (white background) for review images.
usage: python svg_to_png.py out_width in1.svg [in2.svg ...]   (writes in*.png next to each svg)"""
import sys
import cairosvg
width = int(sys.argv[1])
for path in sys.argv[2:]:
    cairosvg.svg2png(url=path, write_to=path[:-4] + '.png', output_width=width, background_color='white')
    print('wrote', path[:-4] + '.png')
