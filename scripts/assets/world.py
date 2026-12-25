"""Writes the SDF file of a world: what all worlds share, and the models put into it."""
from pathlib import Path

WORLDS = Path(__file__).resolve().parents[2] / "worlds"

HEAD = """<?xml version="1.0"?>
<!-- Written by scripts/assets/{script}. {credit} -->
<sdf version="1.9" xmlns:robosim="https://robosim.dev">
  <world name="{name}">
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
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{latitude}</latitude_deg>
      <longitude_deg>{longitude}</longitude_deg>
      <elevation>{elevation}</elevation>
    </spherical_coordinates>
"""

SUN = """    <light name="sun" type="directional">
      <pose>0 0 100 0 0 0</pose>
      <cast_shadows>true</cast_shadows>
      <direction>{} {} {}</direction>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
    </light>
"""


class World:
    def __init__(self, name, script, credit, place=(47.397971057728974, 8.546163739800146, 488), sun=(0.8, 0.38, -0.42)):
        self.name, self.count = name, {}
        self.text = HEAD.format(name=name, script=script, credit=credit, latitude=place[0], longitude=place[1], elevation=place[2])
        if sun:
            self.text += SUN.format(*sun)

    def put(self, model, x=0.0, y=0.0, yaw=0.0, z=0.0, roll=0.0, pitch=0.0):
        n = self.count[model] = self.count.get(model, -1) + 1
        self.text += (f"    <include><uri>model://{model}</uri><name>{model}_{n}</name>"
                      f"<pose>{x:g} {y:g} {z:g} {roll:g} {pitch:g} {yaw:g}</pose></include>\n")

    def lamp(self, x, y, z, color=(1, 1, 1), reach=20, intensity=1.0, cone=None, shadows=False):
        """A lamp: a point light, or a spot light downwards with the given cone (radians)."""
        n = self.count["lamp"] = self.count.get("lamp", -1) + 1
        kind = "spot" if cone else "point"
        spot = (f"<direction>0 0 -1</direction><spot><inner_angle>{cone * 0.6:g}</inner_angle><outer_angle>{cone:g}</outer_angle>"
                "<falloff>1</falloff></spot>") if cone else ""
        c = " ".join(f"{v:g}" for v in color)
        self.text += (f'    <light name="lamp_{n}" type="{kind}"><pose>{x:g} {y:g} {z:g} 0 0 0</pose><cast_shadows>{str(shadows).lower()}</cast_shadows>'
                      f"<intensity>{intensity:g}</intensity><diffuse>{c} 1</diffuse><specular>{c} 1</specular>"
                      f"<attenuation><range>{reach:g}</range><constant>1</constant><linear>0</linear><quadratic>1</quadratic></attenuation>{spot}</light>\n")

    def save(self):
        file = WORLDS / f"{self.name}.sdf"
        file.write_text(self.text + "  </world>\n</sdf>\n")
        print(file, f"{sum(n + 1 for n in self.count.values())} things")
