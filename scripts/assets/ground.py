"""Writes a landscape as a model with a heightmap, a colour picture and ground images."""
import cv2
import numpy as np

from build import OUT
from gltf import fetch


def maps(name, size="1k"):
    """The images of a surface of polyhaven.com: colour, normals and roughness."""
    textures = fetch(name, size) / "textures"
    out = {"color": next(textures.glob("*diff_*"), None) or next(textures.glob("*col_*")), "normal": next(textures.glob("*nor_gl_*"))}
    for key in ("arm", "rough"):
        found = next(textures.glob(f"*{key}_*"), None)
        if found and found.suffix != ".exr":
            out[key] = found
            break
    return out


def landscape(name, ground, step, origin, photo, layers, credit, fields=None):
    """ground: heights in metres, first row in the north; origin: row and column of the origin of the world;
    photo: its colours (BGR); layers: (image, size in metres, slope in degrees or 0);
    fields: west, north and size of the map in materials/fields, see fields.py. Returns the height taken as 0."""
    points = len(ground)
    low, high = float(ground.min()), float(ground.max())
    row, column = origin
    zero = float(ground[row, column])
    folder = OUT / name / "materials"
    folder.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(folder / "height.png"), np.round((ground - low) / (high - low) * 65535).astype(np.uint16))
    picture = "photo.jpg" if len(photo) >= 4096 else "photo.png"        # a large one would be half of the download
    for old in folder.glob("photo.*"):
        old.unlink()
    cv2.imwrite(str(folder / picture), photo.astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 94] if picture.endswith("jpg") else [])
    images = ""
    for image, metres, slope in layers:
        textures = fetch(image, "2k") / "textures"
        for kind in ("diff", "nor_gl"):
            (folder / f"{image}_{kind}.jpg").write_bytes((textures / f"{image}_{kind}_2k.jpg").read_bytes())
        images += (f"<texture><diffuse>model://{name}/materials/{image}_diff.jpg</diffuse><normal>model://{name}/materials/{image}_nor_gl.jpg</normal>"
                   f"<size>{metres}</size>{f'<robosim:slope>{slope}</robosim:slope>' if slope else ''}</texture>")
    # The physics draws points * step metres with this many points, so each cell is one step.
    size, half = points * step, step * (points - 1) / 2
    shape = f"<uri>model://{name}/materials/height.png</uri><size>{size:g} {size:g} {high - low:.4f}</size>"
    grown = f"<robosim:fields>model://{name}/materials/fields/map.png</robosim:fields><robosim:fields_place>{fields[0]:g} {fields[1]:g} {fields[2]:g}</robosim:fields_place>" if fields else ""
    # The pose is that of the link: an include replaces the pose of a model.
    (OUT / name / "model.sdf").write_text(f"""<?xml version="1.0"?>
<!-- {credit} -->
<sdf version="1.9">
  <model name="{name}"><static>true</static><link name="link">
    <pose>{half - column * step:g} {row * step - half:g} {low - zero:.4f} 0 0 0</pose>
    <collision name="ground"><geometry><heightmap>{shape}</heightmap></geometry></collision>
    <visual name="ground"><geometry><heightmap>{shape}{images}
      {'<blend><min_height>100000</min_height><fade_dist>1</fade_dist></blend>' * (len(layers) - 1)}
      <robosim:photo>model://{name}/materials/{picture}</robosim:photo>{grown}</heightmap></geometry></visual>
  </link></model>
</sdf>
""")
    (OUT / name / "model.config").write_text(f'<?xml version="1.0"?>\n<model><name>{name}</name><version>1.0</version>'
                                             f'<sdf version="1.9">model.sdf</sdf><description>{credit}</description></model>\n')
    return zero
