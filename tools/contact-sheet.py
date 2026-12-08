# Lay the frames from tools/video-frames.swift out as contact sheets, each frame stamped with its time.
#   python3 tools/contact-sheet.py framedir outprefix cols rows cell_width [crop l,t,r,b as fractions]
#   python3 tools/contact-sheet.py q1 q1sheet 6 3 300 0.1,0.0,0.9,0.6
# Needs Pillow (pip3 install pillow).
import sys, glob, os
from PIL import Image, ImageDraw, ImageFont
# usage: sheet2.py framedir outprefix cols rows cellw crop(l,t,r,b fractions)
d, outp, cols, rows, cw = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5])
crop = [float(v) for v in sys.argv[6].split(',')] if len(sys.argv) > 6 else [0,0,1,1]
fs = sorted(glob.glob(os.path.join(d, 'f*.jpg')))
font = ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc', 24)
per = cols * rows
for s in range(0, len(fs), per):
    chunk = fs[s:s+per]; ims = []
    for f in chunk:
        im = Image.open(f); w, h = im.size
        im = im.crop((int(crop[0]*w), int(crop[1]*h), int(crop[2]*w), int(crop[3]*h)))
        ch = int(im.size[1] * cw / im.size[0]); im = im.resize((cw, ch), Image.LANCZOS)
        ims.append((os.path.basename(f)[1:-4], im))
    ch = ims[0][1].size[1]
    S = Image.new('RGB', (cols * cw, ((len(ims)+cols-1)//cols) * ch), 'black'); dr = ImageDraw.Draw(S)
    for i, (t, im) in enumerate(ims):
        x, y = (i % cols) * cw, (i // cols) * ch
        S.paste(im, (x, y)); dr.rectangle((x, y, x + 86, y + 28), fill='black'); dr.text((x + 3, y + 1), t.lstrip('0') or '0', fill='yellow', font=font)
    o = f"{outp}_{s//per}.jpg"; S.save(o, quality=85); print(o, S.size, len(ims))
