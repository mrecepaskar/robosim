"""A real place of the United States as the ground of a world: its heights as lasers measured them from the air (USGS 3DEP, mostly 1 m fine) and its colours as a camera saw them
(USDA NAIP, 0.6 m). Both are in the public domain. The shadows of the day of the picture are taken out, for the simulator casts its own."""
import math
import urllib.parse

import cv2
import numpy as np
from scipy import ndimage
from scipy.ndimage import gaussian_filter

from gltf import CACHE, get

CREDIT = "Heights measured from the air by the USGS (3DEP), pictures from above by the USDA (NAIP), both in the public domain, and plants and surfaces made here; images of rock from polyhaven.com, which are CC0"
SERVERS = {"heights": "https://elevation.nationalmap.gov/arcgis/rest/services/3DEPElevation/ImageServer/exportImage",
           "picture": "https://imagery.nationalmap.gov/arcgis/rest/services/USGSNAIPImagery/ImageServer/exportImage"}
EARTH, PART = 6378137.0, 1536


def square(what, name, lat, lon, metres, pixels):
    """A square around a place, north up; its pixels cover it without a rim. In parts, for the servers give no large pictures."""
    k = math.cos(math.radians(lat))
    x0, y0 = math.radians(lon) * EARTH, math.log(math.tan(math.pi / 4 + math.radians(lat) / 2)) * EARTH
    half, each = metres / 2 / k, math.ceil(pixels / PART)
    cuts = np.linspace(0, pixels, each + 1).round().astype(int)
    rows = []
    for r0, r1 in zip(cuts, cuts[1:]):
        row = []
        for c0, c1 in zip(cuts, cuts[1:]):
            at = lambda c: -half + 2 * half * c / pixels
            ask = dict(bbox=f"{x0 + at(c0)},{y0 - at(r1)},{x0 + at(c1)},{y0 - at(r0)}", bboxSR=3857, imageSR=3857, size=f"{c1 - c0},{r1 - r0}", f="image", interpolation="RSP_BilinearInterpolation")
            ask |= dict(format="tiff", pixelType="F32") if what == "heights" else dict(format="jpg", compressionQuality=95)
            file = get(f"{SERVERS[what]}?{urllib.parse.urlencode(ask)}", CACHE / "real" / f"{name}_{what}_{metres:.0f}_{pixels}_{lat:.5f}_{lon:.5f}_{r0}_{c0}.{'tif' if what == 'heights' else 'jpg'}")
            row.append(cv2.imread(str(file), cv2.IMREAD_UNCHANGED if what == "heights" else cv2.IMREAD_COLOR))
        rows.append(np.hstack(row))
    a = np.vstack(rows)
    return a.astype(np.float32) if what == "heights" else (a[..., ::-1] / np.float32(255)) ** np.float32(2.2)      # light, red first


def heights(name, lat, lon, metres, points):
    return square("heights", name, lat, lon, metres * points / (points - 1), points)


def swiss_grid(lat, lon):
    """East and north in the grid of Switzerland (LV95), metres; the formula of swisstopo, 1 m."""
    a, b = (np.asarray(lat) * 3600 - 169028.66) / 1e4, (np.asarray(lon) * 3600 - 26782.5) / 1e4
    return (2600072.37 + 211455.93 * b - 10938.51 * b * a - .36 * b * a ** 2 - 44.54 * b ** 3,
            1200147.07 + 308807.95 * a + 3745.25 * b ** 2 + 76.63 * a ** 2 - 194.56 * b ** 2 * a + 119.79 * a ** 3)


def swiss_degrees(e, n):
    """The way back: latitude, longitude."""
    y, x = (np.asarray(e) - 2600000) / 1e6, (np.asarray(n) - 1200000) / 1e6
    lon = 2.6779094 + 4.728982 * y + .791484 * y * x + .1306 * y * x ** 2 - .0436 * y ** 3
    lat = 16.9023892 + 3.238272 * x - .270978 * y ** 2 - .002528 * x ** 2 - .0447 * y ** 2 * x - .0140 * x ** 3
    return lat * 100 / 36, lon * 100 / 36


def swiss_heights(e, n, metres, points):
    """A square of Switzerland around a place of its grid, from tiles of 1 km with a height every 2 m (swissALTI3D, (c) swisstopo). NaN beyond the border."""
    import json
    import urllib.request
    from concurrent.futures import ThreadPoolExecutor

    from gltf import AGENT
    half = metres / 2
    e0, n1 = int((e - half) // 1000), int((n + half) // 1000)
    tiles = [(i, j) for i in range(e0, int((e + half) // 1000) + 1) for j in range(n1, int((n - half) // 1000) - 1, -1)]
    folder = CACHE / "swisstopo"
    folder.mkdir(parents=True, exist_ok=True)

    def one(tile):
        file, none = folder / f"lti3d_{tile[0]}-{tile[1]}.tif", folder / f"lti3d_{tile[0]}-{tile[1]}.none"
        if not file.exists() and not none.exists():
            lat, lon = swiss_degrees(tile[0] * 1000 + 500, tile[1] * 1000 + 500)
            url = f"https://data.geo.admin.ch/api/stac/v0.9/collections/ch.swisstopo.swissalti3d/items?bbox={lon - 1e-4:.5f},{lat - 1e-4:.5f},{lon + 1e-4:.5f},{lat + 1e-4:.5f}"
            with urllib.request.urlopen(urllib.request.Request(url, headers=AGENT), timeout=60) as r:
                found = [(f["id"], a["href"]) for f in json.load(r)["features"] if f["id"].endswith(f"{tile[0]}-{tile[1]}") for k, a in f["assets"].items() if k.endswith("_2_2056_5728.tif")]
            if not found:
                none.touch()
            else:
                get(max(found)[1], file)
        a = cv2.imread(str(file), cv2.IMREAD_UNCHANGED) if file.exists() else None
        return np.full((500, 500), np.nan, np.float32) if a is None else np.where(a < -100, np.nan, a).astype(np.float32)

    with ThreadPoolExecutor(10) as pool:
        got = dict(zip(tiles, pool.map(one, tiles)))
    rows = sorted({j for _, j in tiles}, reverse=True)
    whole = np.vstack([np.hstack([got[i, j] for i in sorted({i for i, _ in tiles})]) for j in rows])
    at = np.linspace(-half, half, points)
    u = np.float32((e + at - e0 * 1000) / 2 - .5)
    v = np.float32(((n1 + 1) * 1000 - (n - at)) / 2 - .5)
    if metres / (points - 1) > 3:
        whole = cv2.blur(whole, (int(metres / (points - 1) / 2),) * 2)
    return cv2.remap(whole, *np.meshgrid(u, v), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def rough_heights(lat, lon):
    """Heights of the whole earth, 30 m apart (Copernicus GLO-30), at these places; for where the finer maps end."""
    out = np.full(lat.shape, np.nan, np.float32)
    for a in np.unique(np.floor(lat)).astype(int):
        for b in np.unique(np.floor(lon)).astype(int):
            name = f"Copernicus_DSM_COG_10_{'N' if a >= 0 else 'S'}{abs(a):02d}_00_{'E' if b >= 0 else 'W'}{abs(b):03d}_00_DEM"
            tile = cv2.imread(str(get(f"https://copernicus-dem-30m.s3.amazonaws.com/{name}/{name}.tif", CACHE / "real" / f"{name}.tif")), cv2.IMREAD_UNCHANGED)
            rows, columns = tile.shape
            here = (np.floor(lat) == a) & (np.floor(lon) == b)
            u, v = (lon[here] - b) * columns, (a + 1 - lat[here]) * rows
            out[here] = ndimage.map_coordinates(tile, [v, u], order=1, mode="nearest")
    return out


def swiss_picture(name, e, n, metres, pixels):
    """The same square as a camera saw it (SWISSIMAGE, (c) swisstopo); light, red first. Black beyond the border."""
    cuts = np.linspace(0, pixels, math.ceil(pixels / PART) + 1).round().astype(int)
    at = lambda c: -metres / 2 + metres * c / pixels
    rows = []
    for r0, r1 in zip(cuts, cuts[1:]):
        row = []
        for c0, c1 in zip(cuts, cuts[1:]):
            ask = dict(SERVICE="WMS", VERSION="1.3.0", REQUEST="GetMap", LAYERS="ch.swisstopo.swissimage", STYLES="", CRS="EPSG:2056", FORMAT="image/jpeg", WIDTH=c1 - c0, HEIGHT=r1 - r0,
                       BBOX=f"{e + at(c0)},{n - at(r1)},{e + at(c1)},{n - at(r0)}")
            row.append(cv2.imread(str(get("https://wms.geo.admin.ch/?" + urllib.parse.urlencode(ask), CACHE / "real" / f"{name}_swiss_{metres:.0f}_{pixels}_{e:.0f}_{n:.0f}_{r0}_{c0}.jpg"))))
        rows.append(np.hstack(row))
    return (np.vstack(rows)[..., ::-1] / np.float32(255)) ** np.float32(2.2)


def shading(h, step, turn, high):
    """How much sun each place gets, 0 to 1, with the shadows that mountains throw. turn: where the sun is, clockwise from the north; high: above the horizon."""
    e, n, u = math.sin(turn) * math.cos(high), math.cos(turn) * math.cos(high), math.sin(high)
    gy, gx = np.gradient(h, step)
    sun = np.clip((-gx * e + gy * n + u) / np.sqrt(gx ** 2 + gy ** 2 + 1), 0, 1)
    lit, far, rise = np.ones(h.shape, bool), 1.0, math.tan(high) * step
    top = float(h.max() - h.min())
    while far * rise < top and far < len(h):        # along the way to the sun: is there something higher?
        move = np.float32([[1, 0, -e / math.cos(high) * far], [0, 1, n / math.cos(high) * far]])
        lit &= cv2.warpAffine(h, move, h.shape[::-1], flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE) < h + far * rise + .3
        far *= 1.06
        far += .6
    return sun * lit


def sunless(seen, h, metres, snow=True):
    """The picture without the sun of its day: where it stood is found from the picture itself. Returns colours, and where shadows were.
    snow: whether what is bright in the shade is that; without it walls in the shade get the colour of walls in the sun."""
    n = 400
    small, land = cv2.resize(seen, (n, n), interpolation=cv2.INTER_AREA).mean(2), cv2.resize(h, (n, n), interpolation=cv2.INTER_AREA)
    want = np.log(small + .01)
    best = max((np.corrcoef(np.sqrt(shading(land, metres / n, math.radians(t), math.radians(a))).ravel(), want.ravel())[0, 1], t, a) for t in range(90, 271, 10) for a in range(25, 71, 5))
    sun = shading(h, metres / (len(h) - 1), math.radians(best[1]), math.radians(best[2]))
    size = seen.shape[1::-1]
    sun = cv2.resize(sun.astype(np.float32), size)
    dark = seen.mean(2) < .55 * np.median(seen.mean(2))
    # Shade is where the land says so and the picture is dark; its rim follows the picture.
    shade = gaussian_filter(np.float32((gaussian_filter(np.float32(sun < .12), 6) > .25) & (cv2.GaussianBlur(np.float32(dark), (0, 0), 2) > .5)), 1.5)
    shade *= np.clip(2.4 - 2.4 * seen.mean(2) / np.median(seen.mean(2)), 0, 1)        # bright places lie in the sun, whatever the land says
    clear = shade < .05
    deep = shade > .9
    out = seen
    if deep.mean() > .002:
        gain = np.median(seen[clear & (sun > .4)], 0) / np.maximum(np.median(seen[deep], 0), .004)
        # The blue light of the sky goes, half of the colour of each place stays, and what is bright even in the shade is snow: white, not pink.
        usual = np.median(seen[clear], 0)
        raised = seen * np.minimum(gain, 14)
        if not snow:
            gy, gx = np.gradient(h, metres / (len(h) - 1))
            wall = cv2.resize(np.float32(np.hypot(gx, gy) > .8), size) > .5
            usual = np.median(seen[clear & wall & (sun > .3)], 0)
            raised = raised / max(float(np.median(raised[deep].mean(1))), 1e-4) * float(usual.mean())
        bright = raised.mean(2, keepdims=True)
        own = .5 if snow else .12
        raised = own * raised + (1 - own) * bright * usual / usual.mean()
        most = .7 if snow else 1.5 * float(usual.mean())
        bright, white = bright / np.sqrt(1 + (bright / most) ** 2), np.clip((bright - .3) / .25, 0, 1) * snow
        raised *= bright / np.maximum(raised.mean(2, keepdims=True), 1e-4)
        raised += (bright - raised) * white
        out = seen * (1 - shade[..., None]) + raised * shade[..., None]
    even = np.clip(.45 + .75 * sun / max(float(np.median(sun)), .1), .6, 1.5)
    even = np.where(shade > .05, 1, even)
    print(f"sun of the picture: {best[1]} deg from north, {best[2]} high, likeness {best[0]:.2f}, shade {deep.mean():.3f}")
    return np.clip(out / gaussian_filter(even, 2)[..., None] ** .6, 0, 1).astype(np.float32), shade


def level_water(h, step, least):
    """Lakes and rivers: where lasers found water the heights are even. Returns the height of the water everywhere (that of the nearest), and where it is."""
    gy, gx = np.gradient(h, step)
    # Between two levels of a river the makers of the map laid an even ramp: a little steep, but without a wrinkle.
    even = (np.hypot(gx, gy) < .03) & (ndimage.uniform_filter(np.abs(ndimage.laplace(h)), 5) < .008)
    flat = ndimage.binary_opening((np.hypot(gx, gy) < .004) | even, iterations=2)
    label, count = ndimage.label(flat)
    area = ndimage.sum_labels(flat, label, np.arange(1, count + 1)) * step ** 2
    wet = np.concatenate([[False], area > least])[label]
    wet = ndimage.binary_closing(np.pad(wet, 8, mode="edge"), iterations=3)[8:-8, 8:-8]
    i, j = ndimage.distance_transform_edt(~wet, return_distances=False, return_indices=True)
    top = gaussian_filter(h[i, j], 3)
    return top.astype(np.float32), wet & (abs(h - top) < .6)


def dark_spots(seen, metres, wide, least):
    """Where single trees stand: round dark spots, `wide` metres across, in the picture. Returns x, y, and how dark each is."""
    k = seen.shape[0] / metres
    grey = np.log(seen.mean(2) + .01)
    spot = gaussian_filter(grey, 1.7 * wide * k / 2) - gaussian_filter(grey, .5 * wide * k / 2)
    r, c = np.nonzero((spot == ndimage.maximum_filter(spot, max(3, int(wide * k) | 1))) & (spot > least))
    return (c + .5) / k - metres / 2, metres / 2 - (r + .5) / k, spot[r, c]
