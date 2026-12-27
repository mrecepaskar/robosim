#!/usr/bin/env python3
"""Makes the things of the library: houses, streets, works, plants, rocks. All at once, a process for each processor.

usage: library.py [NAME...]"""
import multiprocessing
import sys
import time

import nature  # noqa: F401
import houses
import kit
import street
import works

MAKERS = {**houses.THINGS, **street.THINGS, **works.THINGS, **nature.THINGS}


def make(name):
    began = time.time()
    try:
        made = MAKERS[name]()
        triangles = made.save()
    except Exception as error:  # noqa: BLE001: the others go on
        import traceback
        return f"{name}: {''.join(traceback.format_exception(error)[-3:])}"
    size = sum(f.stat().st_size for f in (kit.OUT / name).rglob("*") if f.is_file())
    return f"{name:22s} {triangles:8d} triangles {len(made.solids):4d} solids {size / 1e6:6.2f} MB {time.time() - began:5.1f} s"


if __name__ == "__main__":
    names = sys.argv[1:] or list(MAKERS)
    if not (kit.SHARED / "textures/pane_a.jpg").is_file():
        kit.panes()
        kit.SHARED.mkdir(parents=True, exist_ok=True)
        kit.config(kit.SHARED, "robosim_materials", "Images that the models of robosim share")
        (kit.SHARED / "model.sdf").write_text('<?xml version="1.0"?>\n<sdf version="1.9"><model name="robosim_materials"><static>true</static><link name="link"/></model></sdf>\n')
    with multiprocessing.Pool(10) as pool:
        pool.map(kit.images, sorted({row[0] for row in kit.SURFACES.values() if not (kit.SHARED / f"textures/{row[0].strip('~')}{'_plain' if row[0][0] == '~' else ''}.jpg").is_file()}), 1)
        kit.tile("asphalt")
        for line in pool.imap_unordered(make, names, 1):
            print(line, flush=True)
