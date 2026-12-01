"""Fig. 2 of the article: photographs of the platform on the landing pad (a) and of the flight area (b).

The two portrait photographs are placed side by side at the journal's text width and written at 600 dpi
(combination art: photographs with panel letters and labels). Bystanders in the flight-area photograph are
blurred, and no camera metadata is carried over. The original photographs are not released because they show
bystanders; the composited figure is in out/figures/Fig2.pdf.

Usage: make_fig2_photos.py --platform IMG_4157.jpeg --arena IMG_4158.jpeg --out DIR
Writes Fig2.jpg, Fig2.tif (LZW), Fig2.pdf (JPEG wrapped losslessly with img2pdf) and Fig2.png (preview).
"""
import argparse, os, sys
import numpy as np
from PIL import Image, ImageFilter, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import make_figures_ais as FG  # noqa: E402  (journal figure style)

W, H = 1512, 2016          # common panel size in pixels (3:4 portrait)
DPI = 600
# bystanders (and one floor reflection) in the arena photograph, boxes in the original 1832 x 2442 pixel frame
BYSTANDERS = [(122, 1555, 200, 1675), (0, 1840, 100, 1995), (225, 1810, 295, 1970),
              (280, 1800, 405, 2045), (112, 1940, 232, 2090),
              (105, 2210, 220, 2390)]                                   # last: reflection in the floor


def blur_regions(im, boxes, pad=14, radius=14):
    blurred = im.filter(ImageFilter.GaussianBlur(radius))
    mask = Image.new('L', im.size, 0)
    d = ImageDraw.Draw(mask)
    for x0, y0, x1, y1 in boxes:
        d.rounded_rectangle((x0 - pad, y0 - pad, x1 + pad, y1 + pad), radius=pad, fill=255)
    mask = mask.filter(ImageFilter.GaussianBlur(pad / 2))
    return Image.composite(blurred, im, mask)


def load(path, boxes=None):
    im = Image.open(path).convert('RGB')          # drops EXIF and other metadata
    if boxes:
        im = blur_regions(im, boxes)
    return np.asarray(im.resize((W, H), Image.LANCZOS))


def label(ax, text, xy, xytext, ha='left'):
    ax.annotate(text, xy=xy, xytext=xytext, fontsize=7.5, color=FG.INK, ha=ha, va='center',
                bbox=dict(boxstyle='round,pad=0.25', fc='white', ec='none', alpha=0.9),
                arrowprops=dict(arrowstyle='-|>', color='white', lw=1.0, mutation_scale=7,
                                shrinkA=2, shrinkB=1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--platform', required=True)
    ap.add_argument('--arena', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
    FG.style()
    pa = load(a.platform)
    pb = load(a.arena, BYSTANDERS)
    gap, top = 0.07, 0.13
    pw = (FG.TW - gap) / 2
    ph = pw * H / W
    fig = FG.plt.figure(figsize=(FG.TW, ph + top))
    s = 1.008  # display (1500 x 2000) to panel pixel scale
    for i, (img, k) in enumerate(((pa, 'a'), (pb, 'b'))):
        ax = fig.add_axes([i * (pw + gap) / FG.TW, 0, pw / FG.TW, ph / (ph + top)])
        ax.imshow(img, interpolation='none')
        ax.set_axis_off()
        ax.text(0.0, 1.012, f'({k})', transform=ax.transAxes, fontsize=8.5,
                fontweight='bold', va='bottom', ha='left')
        if k == 'a':
            label(ax, 'Cube Orange+ flight\ncontroller (ArduPilot)', (782, 893), (110, 560))
            label(ax, 'RealSense D455', (1000 * s, 1075 * s), (1060 * s, 1290 * s))
            label(ax, 'ArUco marker', (860 * s, 1660 * s), (120 * s, 1880 * s))
        else:
            label(ax, 'UAV on landing pad', (800 * s, 1835 * s), (930 * s, 1640 * s))
    png = os.path.join(a.out, 'Fig2.png')
    fig.savefig(png, dpi=DPI)
    im = Image.open(png).convert('RGB')
    im.save(os.path.join(a.out, 'Fig2.tif'), compression='tiff_lzw', dpi=(DPI, DPI))
    im.save(os.path.join(a.out, 'Fig2.jpg'), quality=92, subsampling=0, dpi=(DPI, DPI))
    import img2pdf
    with open(os.path.join(a.out, 'Fig2.pdf'), 'wb') as f:
        f.write(img2pdf.convert(os.path.join(a.out, 'Fig2.jpg')))
    print('Fig. 2:', im.size, 'pixels at', DPI, 'dpi')


if __name__ == '__main__':
    main()
