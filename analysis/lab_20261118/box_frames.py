import sys, csv, numpy as np, io, os
sys.path.insert(0, os.path.expanduser('~/erdem_jackal_data/ground_truth')); sys.path.insert(0, '../lateral')
from oakd_jpeg_tools import offsets, open_video
import lat_common as L
from PIL import Image
G = os.path.expanduser('~/erdem_jackal_data/ground_truth')
OUT = sys.argv[1]
def montage(lab, t_imp, off, dts=(-1.5, -0.6, 0.0, 0.5)):
    R = L.load(lab); t0 = R['t0']
    fr = list(csv.DictReader(open(f'{G}/{lab}_oakd/frames.csv'))); tw = np.array([float(x['t_wall_s']) for x in fr])
    f, m = open_video(f'{G}/{lab}_oakd/video.mjpeg'); of = offsets(m) + [len(m)]
    ims = []
    for dt in dts:
        k = int(np.argmin(abs(tw - (t0 + t_imp + dt - off)))); im = Image.open(io.BytesIO(bytes(m[of[k]:of[k + 1]]))).convert('RGB'); im.load(); ims.append(im.resize((640, 400)))
    W = Image.new('RGB', (640 * len(ims), 400))
    for i, im in enumerate(ims): W.paste(im, (640 * i, 0))
    return W
rows = [('box25_pidslow08_r1', 35.1, -0.015), ('box25_pidslow10_r1', 28.8, -0.015), ('box25_adrc_r5', 28.4, -0.015), ('box25_adrc_r3', 30.9, -0.0107), ('box25_pid_r3', 28.3, -0.0107)]
Wd = Image.new('RGB', (2560, 400 * len(rows)))
for i, (lab, t, off) in enumerate(rows): Wd.paste(montage(lab, t, off), (0, 400 * i))
Wd.resize((1600, 250 * len(rows))).save(OUT)
