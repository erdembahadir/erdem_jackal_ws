#!/usr/bin/env python3
"""Compress an image into a report figure: PNG, at most `--max-width` px wide, palette-quantised, below `--max-kb`.

  python3 compress_png.py <in> <out.png> [--max-width 1800] [--max-kb 480]

Plots and diagrams (few colours) survive a 256-colour adaptive palette without visible loss; if the result is still too big
the image is scaled down in 10 % steps. Prints the final size. Exit code 1 if the limit cannot be met.
"""
import argparse
import os
import sys

from PIL import Image


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('src')
    ap.add_argument('dst')
    ap.add_argument('--max-width', type=int, default=1800)
    ap.add_argument('--max-kb', type=int, default=480)
    a = ap.parse_args()
    im = Image.open(a.src)
    if im.mode in ('RGBA', 'LA', 'P'):
        bg = Image.new('RGB', im.size, 'white')
        bg.paste(im.convert('RGBA'), mask=im.convert('RGBA').split()[-1])
        im = bg
    else:
        im = im.convert('RGB')
    w = min(im.width, a.max_width)
    for _ in range(12):
        cur = im if w == im.width else im.resize((w, round(im.height * w / im.width)), Image.LANCZOS)
        q = cur.quantize(colors=256, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE)
        q.save(a.dst, optimize=True)
        kb = os.path.getsize(a.dst) / 1024
        if kb <= a.max_kb:
            print(f'{a.dst}: {cur.width}x{cur.height}, {kb:.0f} KB')
            return 0
        w = int(w * 0.9)
    print(f'{a.dst}: still {kb:.0f} KB > {a.max_kb} KB', file=sys.stderr)
    return 1


if __name__ == '__main__':
    sys.exit(main())
