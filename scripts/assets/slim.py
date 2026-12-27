"""Makes the images of the library smaller, without a difference that one sees: the images of Poly Haven are JPEGs of the highest quality.

usage: slim.py [MODEL...]   (default: all of assets/models; what is small already stays as it is)"""
import io
import multiprocessing
import pathlib
import re
import sys

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt

MODELS = pathlib.Path(__file__).resolve().parents[2] / "assets/models"
Image.MAX_IMAGE_PIXELS = None


def smaller(file):
    """(old name, new name, bytes saved)"""
    before, im = file.stat().st_size, Image.open(file)
    target, out = file, io.BytesIO()
    if file.suffix == ".jpg":
        im.save(out, "JPEG", quality=90 if "nor" in file.stem else 87)
    elif re.search(r"_(rough|metal|arm|ao)$", file.stem) and im.mode in ("L", "RGB"):
        target = file.with_suffix(".jpg")
        im.save(out, "JPEG", quality=85)
    elif im.mode == "RGBA":  # nobody sees the colour of the holes, except close to their rim
        a = np.array(im)
        far = distance_transform_edt(a[..., 3] == 0) > 20
        if far.any():
            a[far, :3] = a[a[..., 3] > 128][:, :3].mean(0)
        Image.fromarray(a, "RGBA").save(out, "PNG", optimize=True)
    elif im.mode == "RGB" and before > 1_500_000 and not re.search(r"nor", file.stem):
        target = file.with_suffix(".jpg")
        im.save(out, "JPEG", quality=90)
    else:
        return None
    if len(out.getvalue()) > .82 * before or (target != file and target.exists()):
        return None
    part = target.with_suffix(target.suffix + ".part")
    part.write_bytes(out.getvalue())
    part.replace(target)
    if target != file:
        file.unlink()
    return file.parent.parent.name + "/textures/" + file.name, target.parent.parent.name + "/textures/" + target.name, before - len(out.getvalue())


def slim(names=None):
    files = [f for n in (names or [p.name for p in MODELS.iterdir()]) for f in (MODELS / n / "textures").glob("*") if f.suffix in (".jpg", ".png") and f.stat().st_size > 150_000]
    with multiprocessing.Pool(8) as pool:
        done = [d for d in pool.imap_unordered(smaller, files, 1) if d]
    renamed = {a: b for a, b, _ in done if a != b}
    if renamed:
        for sdf in [*MODELS.glob("*/*.sdf"), *(MODELS.parents[1] / "worlds").rglob("*.sdf"), *MODELS.glob("*/*.mtl")]:
            text = sdf.read_text()
            new = re.sub(r"(?<=model://)[^<\"]+/textures/[^<\"]+", lambda m: renamed.get(m[0], m[0]), text)
            if new != text:
                sdf.write_text(new)
    return len(done), sum(d[2] for d in done)


if __name__ == "__main__":
    count, saved = slim(sys.argv[1:])
    print(count, "images,", round(saved / 1e6), "MB less")
