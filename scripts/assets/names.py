#!/usr/bin/env python3
"""Titles and groups for the models that are made by older scripts than kit.py, for the library of the window."""
import json
import pathlib
import re

MODELS = pathlib.Path(__file__).resolve().parents[2] / "assets" / "models"
NAMES = {
    "aircon": ("Air conditioner", "Street"), "barrel_01": ("Red oil drum", "Works"), "barrel_02": ("Blue plastic drum", "Works"), "barrel_03": ("Blue steel drum", "Works"),
    "car_ambulance": ("Ambulance", "Cars"), "car_box_truck": ("Box truck", "Cars"), "car_compact": ("Compact car", "Cars"), "car_coupe": ("Coupe", "Cars"),
    "car_estate_80s": ("Estate car of the 80s", "Cars"), "car_hatchback": ("Hatchback", "Cars"), "car_luxury": ("Luxury saloon", "Cars"), "car_pickup": ("Pickup", "Cars"),
    "car_saloon": ("Saloon", "Cars"), "car_saloon_80s": ("Saloon of the 80s", "Cars"), "car_suv": ("SUV", "Cars"), "covered_car": ("Covered car", "Cars"),
    "robosim_car": ("SUV that drives by itself", "Cars"), "robosim_van": ("Van that drives by itself", "Cars"), "chimney": ("Brick chimney", "Works"),
    "container_blue": ("Container, blue", "Works"), "container_green": ("Container, green", "Works"), "container_grey": ("Container, grey", "Works"), "container_red": ("Container, red", "Works"),
    "control_tower": ("Control tower of an airfield", "Public"), "electricity_pole": ("Electricity pole", "Power"), "factory_large": ("Brick factory, large", "Work"),
    "factory_small": ("Brick factory, small", "Work"), "hand_truck": ("Hand truck", "Works"), "hangar_large": ("Hangar, large", "Work"), "hangar_small": ("Hangar, small", "Work"),
    "industrial_storage_cart": ("Workshop cart", "Works"), "old_tyre": ("Old tyre", "Street"), "propane_tank": ("Propane bottle", "Works"), "storage_tank": ("Storage tank", "Works"),
    "utility_box_01": ("Utility box, blue", "Power"), "utility_box_02": ("Utility box, green", "Power"), "wind_sock": ("Wind sock", "Robotics"), "wooden_crate": ("Wooden chest", "Garden"),
}

if __name__ == "__main__":
    for folder in sorted(MODELS.iterdir()):
        file = folder / "library.json"
        if file.exists() or not (folder / "model.config").exists():
            continue
        # What is made for one world only is found last.
        title, group = NAMES.get(folder.name, (re.sub("_", " ", folder.name).capitalize(), "Parts of worlds"))
        file.write_text(json.dumps({"title": title, "group": group}) + "\n")
        print(folder.name, "->", title, "|", group)
