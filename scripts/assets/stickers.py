"""Pictures for stickers on vehicles: the Turkish flag, a registration, and the sign of the team ANATEK."""
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

FOLDER = Path(__file__).resolve().parent / "stickers"
VINYL = (232, 233, 235)
RED = (227, 10, 23)


def flag(height=512):
    """Law 2893 on the Turkish flag: all measures as shares of its height; the hoist is on the left."""
    k = 4
    g = height * k
    im = Image.new("RGB", (int(1.5 * g), g), RED)
    d = ImageDraw.Draw(im)
    disc = lambda x, y, size, colour: d.ellipse([(x - size / 2) * g, (y - size / 2) * g, (x + size / 2) * g, (y + size / 2) * g], fill=colour)
    disc(.5, .5, .5, "white")
    disc(.5 + .0625, .5, .4, RED)
    middle, r = .5 + .0625 - .2 + 1 / 3 + .125, .125
    a = np.pi + np.arange(10) * np.pi / 5  # one point looks at the crescent
    q = np.where(np.arange(10) % 2, r * np.sin(np.pi / 10) / np.sin(3 * np.pi / 10), r)
    d.polygon([((middle + s * np.cos(b)) * g, (.5 + s * np.sin(b)) * g) for s, b in zip(q, a)], fill="white")
    return im.resize((int(1.5 * height), height), Image.LANCZOS)


def words(text, height=192, ink=(24, 25, 28)):
    font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansCondensed-Bold.ttf", int(height * .95))
    x0, y0, x1, y1 = font.getbbox(text)
    im = Image.new("RGB", (x1 - x0 + height // 3, height), VINYL)
    ImageDraw.Draw(im).text((height // 6 - x0, (height - (y1 - y0)) / 2 - y0), text, font=font, fill=ink)
    return im


def sharp(path, times=6):
    """A small picture in one ink, large and with smooth edges: 0 where there is ink."""
    im = Image.open(path)
    if im.mode == "RGBA":
        im = Image.alpha_composite(Image.new("RGBA", im.size, (255, 255, 255, 255)), im)
    im = im.convert("L").resize((im.width * times, im.height * times), Image.LANCZOS).filter(ImageFilter.GaussianBlur(times * .45))
    a = np.asarray(im, float)
    return np.clip((a - 160) / 24 + .5, 0, 1)


def inked(share, ink=(52, 54, 58)):
    return Image.fromarray((share[..., None] * np.array(VINYL) + (1 - share[..., None]) * np.array(ink)).round().astype(np.uint8))


def read(name):
    return Image.open(FOLDER / name)


if __name__ == "__main__":  # stickers.py FOLDER: makes the pictures of the team's sign from its own files
    source = Path(sys.argv[1])
    FOLDER.mkdir(exist_ok=True)
    sign = sharp(source / "takim-ikonu.png")
    ys, xs = np.where(sign < .5)
    cx, cy, r = (xs.min() + xs.max()) / 2, (ys.min() + ys.max()) / 2, (xs.max() - xs.min()) / 2 * 1.045
    inked(sign).crop([int(cx - r), int(cy - r), int(cx + r), int(cy + r)]).resize((768, 768), Image.LANCZOS).save(FOLDER / "anatek_sign.png")
    name = sharp(source / "giris-ekrani-marka.png")
    right = name[:, int(name.shape[1] * .28):]
    ys, xs = np.where(right < .5)
    pad = int((ys.max() - ys.min()) * .22)
    inked(np.pad(right[ys.min():ys.max() + 1, xs.min():xs.max() + 1], pad, constant_values=1)).resize((1260, 259), Image.LANCZOS).save(FOLDER / "anatek_name.png")
    print([(p.name, Image.open(p).size) for p in FOLDER.glob("*.png")])
