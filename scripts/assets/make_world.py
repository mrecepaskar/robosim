#!/usr/bin/env python3
"""Writes worlds/industrial_yard.sdf. Later the editor will do this job."""
from pathlib import Path

ITEMS = []


def put(model, x, y, yaw=0.0, z=0.0, roll=0.0):
    n = sum(1 for i in ITEMS if f"model://{model}<" in i)
    ITEMS.append(f"    <include><uri>model://{model}</uri><name>{model}_{n}</name>"
                 f"<pose>{x:g} {y:g} {z:g} {roll:g} 0 {yaw:g}</pose></include>")


put("yard_ground", 0, 0)
put("factory_large", 0, 30)
put("factory_small", 36, -2, -1.5708)
put("factory_small", -36, 6, 1.5708)

for model, x, y, yaw, z in (
        ("container_red", 16.5, 14.5, 0.0, 0), ("container_blue", 16.4, 11.7, 0.02, 0), ("container_grey", 16.55, 13.1, -0.01, 2.59),
        ("container_green", 22.9, 14.2, 0.03, 0), ("container_red", 22.8, 11.5, 3.13, 0), ("container_blue", 22.8, 14.2, 0.0, 2.59),
        ("container_grey", 9.2, 15.2, 0.35, 0),
        ("container_green", -20.5, 13.6, 1.62, 0), ("container_blue", -17.7, 13.4, 1.55, 0), ("container_red", -20.4, 13.5, 1.57, 2.59),
        ("container_grey", -21.5, -13, 0.2, 0), ("container_red", 20, -19, 1.2, 0)):
    put(model, x, y, yaw, z)

for i in range(6):
    put("concrete_road_barrier", -9.6 + 1.75 * i, 9.5 + 0.06 * (i % 3), 0.03 * (i % 2))
for i in range(4):
    put("concrete_road_barrier_02", 11.5, -3 - 2.2 * i, 1.57 + 0.04 * (i % 2))
put("car_estate_80s", -8.5, 14.5, 1.35)
put("car_pickup", 27, 4.5, 0.1)
for x, y, kind in ((5.2, 13.2, 1), (5.85, 13.5, 1), (5.4, 13.95, 2), (6.1, 12.8, 3), (12.6, 9.2, 2), (13.25, 9.0, 1),
                   (-14.6, 11.2, 3), (-14.9, 11.9, 1), (-14.2, 11.8, 2), (28.6, -9.5, 1), (28.8, -10.2, 3)):
    put(f"barrel_0{kind}", x, y, x * 3)
for x, y, z, yaw in ((-3.4, 13.2, 0, 0.1), (-2.3, 13.5, 0, -0.2), (7.6, 11.9, 0, 0.5), (-13, 9.4, 0, 0.3)):
    put("wooden_crate", x, y, yaw, z)
put("industrial_storage_cart", -4.8, 15.6, 0.4)
put("hand_truck", 3.6, 14.6, 2.2)
put("propane_tank", 4.3, 21.4, 0)
put("propane_tank", 4.75, 21.5, 0.6)
put("utility_box_01", -13.6, 22.1, 0)
put("utility_box_02", 14.3, 22.1, 0)
for x, y, yaw in ((-11.8, 10.3, 0), (8.2, 9.9, 0.6), (29, 7.6, 1)):
    put("old_tyre", x, y, yaw)
for x in (-27, -9, 9, 27):
    put("electricity_pole", x, -24)

# What stands behind the yard, so that it does not end at an empty horizon.
put("chimney", -10, 43)
put("chimney", 47, 6)
for i in range(3):
    put("storage_tank", 27 + 8 * i, 27, 0.5 * i)
for x, y, yaw in ((-46, 40, 0.0), (12, 66, 0.0), (62, 52, 0.0), (-66, -2, 1.5708), (72, -20, -1.5708), (-20, -56, 3.1416), (32, -58, 3.1416)):
    put("factory_large", x, y, yaw)

HEAD = """<?xml version="1.0"?>
<!-- Written by scripts/assets/make_world.py. The models are made by scripts/assets/build.py
     from assets of polyhaven.com (CC0). Steps, field and place are those of PX4's default
     world, so that PX4 flies here without any change. -->
<sdf version="1.9" xmlns:robosim="https://robosim.dev">
  <world name="industrial_yard">
    <robosim:weather sky="few_clouds"/>
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene><grid>false</grid><ambient>0.4 0.4 0.4 1</ambient><background>0.7 0.7 0.7 1</background><shadows>true</shadows></scene>
    <light name="sun" type="directional">
      <pose>0 0 100 0 0 0</pose>
      <cast_shadows>true</cast_shadows>
      <direction>0.8 0.38 -0.42</direction>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
    </light>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg>
      <longitude_deg>8.546163739800146</longitude_deg>
      <elevation>488</elevation>
    </spherical_coordinates>
"""
out = Path(__file__).resolve().parents[2] / "worlds/industrial_yard.sdf"
out.write_text(HEAD + "\n".join(ITEMS) + "\n  </world>\n</sdf>\n")
print(out.name, len(ITEMS), "models")
