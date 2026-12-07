"""Cut one region out of the three layer pictures of a result folder (filled_top.png, filled_inner.png, filled_bottom.png: 2600 x 2346, bottom not mirrored).

usage: crop_layers.py RESULT_DIR OUT_PREFIX X0 Y0 X1 Y1 [MAX_PIXELS]   (board millimetres, y down) -> OUT_PREFIX_top.png, _inner.png, _bottom.png
"""
import sys
from PIL import Image
folder, prefix = sys.argv[1], sys.argv[2]; x0, y0, x1, y1 = map(float, sys.argv[3:7]); limit = int(sys.argv[7]) if len(sys.argv) > 7 else 1500
BX0, BY0, BX1, BY1 = 138.8529, -11.9786, 294.1104, 128.1278   # the board window of the pictures
for name in ('top', 'inner', 'bottom'):
    im = Image.open('%s/filled_%s.png' % (folder, name)); sx, sy = im.width / (BX1 - BX0), im.height / (BY1 - BY0)
    part = im.crop((int((x0 - BX0) * sx), int((y0 - BY0) * sy), int((x1 - BX0) * sx), int((y1 - BY0) * sy)))
    if max(part.size) > limit: part = part.resize((part.width * limit // max(part.size), part.height * limit // max(part.size)), Image.LANCZOS)
    part.save('%s_%s.png' % (prefix, name)); print(name, part.size)
