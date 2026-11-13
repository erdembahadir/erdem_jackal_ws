#!/usr/bin/env python3
"""Printable AprilTag sheet for the belt ground truth: tag36h11 IDs 0-3, 100 mm black square (outer edge of the black
border), a 100 mm scale bar and printing instructions, A4, one tag per page, as docs/ground_truth/apriltag_tag36h11_0-3_100mm.pdf.

The tags are drawn as vector squares (one per black cell), so the printed size is exact at 100 % scale. The bit pattern
comes from OpenCV's tag36h11 dictionary (cv2.aruco.DICT_APRILTAG_36h11), the same dictionary the offline video tool
(erdem_treadmill_tools belt_video) detects.

    python3 docs/ground_truth/make_apriltag_sheet.py              # IDs 0-3
    python3 docs/ground_truth/make_apriltag_sheet.py --ids 1      # one tag: apriltag_tag36h11_1_100mm.pdf (treadmill-frame reference tag)
"""
import argparse
import os

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

A4 = (210.0, 297.0)          # [mm]
TAG = 100.0                  # [mm] black square (8 cells: 6 x 6 data + 1-cell black border)
CELL = TAG / 8.0             # 12.5 mm
QUIET = CELL                 # white margin around each tag (at least one cell; keep it white when cutting)
IDS = (0, 1, 2, 3)
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'apriltag_tag36h11_0-3_100mm.pdf')
MM = 1 / 25.4

INSTRUCTIONS = [
    'Printing: A4, "actual size" / scale 100 % (no "fit to page"), matte paper, black ink / laser.',
    'Check: the scale bar must measure 100 mm and each black square 100 mm (ruler, +-1 mm). Reprint otherwise.',
    'Cutting: keep at least the 12.5 mm white margin around every black square.',
    'Mounting: flat on the belt surface (thin tape at all four edges), black square across the belt, IDs 0-3 spread',
    'evenly around the belt loop; note the loop length and the tag positions. The camera is fixed, looking at the belt.',
    'Offline ground truth only (belt_video): never an input to the estimator, controller or supervisor.',
]


def tag_bits(tag_id):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    img = cv2.aruco.drawMarker(d, tag_id, 8)        # 8 x 8 px incl. the black border: 0 = black
    return img < 128


def draw_tag(ax, x0, y0, tag_id):
    """Tag with its lower-left black corner at (x0, y0) [mm]."""
    b = tag_bits(tag_id)
    for r in range(8):
        for c in range(8):
            if b[r, c]:
                ax.add_patch(Rectangle((x0 + c * CELL, y0 + (7 - r) * CELL), CELL, CELL, facecolor='black', edgecolor='none'))
    ax.add_patch(Rectangle((x0 - QUIET, y0 - QUIET), TAG + 2 * QUIET, TAG + 2 * QUIET, fill=False, edgecolor='0.75',
                           linewidth=0.3, linestyle=(0, (2, 2))))
    ax.text(x0 + TAG / 2, y0 - QUIET - 3, f'tag36h11  ID {tag_id}   (black square 100 mm)', ha='center', va='top', fontsize=8)


def page(pdf, tid, ids=IDS, extra=()):
    """One tag per A4 page (a 125 mm tag block with its quiet zone, the scale bar and the instructions do not fit twice)."""
    fig = plt.figure(figsize=(A4[0] * MM, A4[1] * MM))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, A4[0]); ax.set_ylim(0, A4[1]); ax.set_aspect('equal'); ax.axis('off')
    x0 = (A4[0] - TAG) / 2
    ax.text(A4[0] / 2, A4[1] - 15, 'Treadmill belt ground truth: AprilTag tag36h11, 100 mm', ha='center', va='top', fontsize=11,
            weight='bold')
    draw_tag(ax, x0, A4[1] - 45 - TAG, tid)
    # scale bar 100 mm with 10 mm ticks
    yb = 95
    ax.add_patch(Rectangle((x0, yb), 100, 2.5, facecolor='black'))
    for i in range(11):
        ax.plot([x0 + 10 * i, x0 + 10 * i], [yb - 2, yb + 4.5], color='black', linewidth=0.5)
        ax.text(x0 + 10 * i, yb - 3, f'{10 * i}', ha='center', va='top', fontsize=5)
    ax.text(x0 + 50, yb + 6, 'scale bar: must measure exactly 100 mm', ha='center', va='bottom', fontsize=8)
    for i, s in enumerate(list(extra) + INSTRUCTIONS if not extra else list(extra)):
        ax.text(15, 70 - 5 * i, s, ha='left', va='top', fontsize=7)
    ax.text(A4[0] / 2, 12, f'page {ids.index(tid) + 1} of {len(ids)}: ID {tid}', ha='center', va='bottom', fontsize=7, color='0.4')
    pdf.savefig(fig)
    plt.close(fig)


REF_NOTE = [
    'REFERENCE TAG for the camera-to-treadmill calibration (calibrate_treadmill.py): tape it FLAT on the treadmill frame rail',
    'with thin tape at all four edges, not on the belt, so it never moves. The TOP EDGE of the tag (the edge away from the caption',
    'under the square, i.e. the page-top edge) points towards the HOOD (x of the treadmill frame); the tag normal is then up (z). Tag bit pattern from',
    'OpenCV tag36h11, same as ID 0. Printing: A4 at 100 % ("actual size"), matte paper; the scale bar must measure 100 mm and',
    'the black square 100 mm (+-1 mm). Keep the 12.5 mm white margin. The robot tag (ID 0) must be visible to the camera at',
    'the same time. Offline ground truth only: never an input to the estimator, controller or supervisor.',
]


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--ids', type=int, nargs='+', default=list(IDS))
    a = ap.parse_args(argv)
    ids = tuple(a.ids)
    out = OUT if ids == IDS else os.path.join(os.path.dirname(OUT), f'apriltag_tag36h11_{"-".join(map(str, ids))}_100mm.pdf')
    with PdfPages(out) as pdf:
        for tid in ids:
            page(pdf, tid, ids, REF_NOTE if ids == (1,) else ())
    print(out)


if __name__ == '__main__':
    main()
