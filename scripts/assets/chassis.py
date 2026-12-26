"""The driving part of a vehicle with four wheels: two of them steer (AckermannSteering)."""


def link(name, at, mass, inertia, inside):
    return (f'    <link name="{name}"><pose>{at[0]:g} {at[1]:g} {at[2]:g} 0 0 0</pose>\n      <inertial><mass>{mass}</mass><inertia><ixx>{inertia[0]}</ixx><iyy>{inertia[1]}</iyy><izz>{inertia[2]}</izz></inertia></inertial>\n      '
            + inside + "\n    </link>\n")


def joint(name, parent, child, axis, limits, more=""):
    return (f'    <joint name="{name}" type="revolute"><parent>{parent}</parent><child>{child}</child><axis><xyz>{axis}</xyz><limit><lower>{-limits}</lower><upper>{limits}</upper>{more}</limit>'
            "<dynamics><damping>1.0</damping></dynamics></axis></joint>\n")


def box(name, lo, hi):
    return (f'<collision name="{name}"><pose>{(lo[0] + hi[0]) / 2:g} 0 {(lo[2] + hi[2]) / 2:g} 0 0 0</pose>'
            f"<geometry><box><size>{hi[0] - lo[0]:g} {hi[1] - lo[1]:g} {hi[2] - lo[2]:g}</size></box></geometry></collision>")


def write(folder, name, script, note, description, body, wheels, front, rear, track, wheel, mass, inertia, middle, width=0.21):
    """body: visuals and collisions; wheels: visuals of each, by "front_left" and so on; front, rear, track, wheel: where the axles are, half of what
    lies between the wheels, and their radius; mass, inertia and middle are those of the body."""
    text = (f'    <link name="body">\n      <inertial><pose>{middle} 0 0 0</pose><mass>{mass}</mass><inertia><ixx>{inertia[0]}</ixx><iyy>{inertia[1]}</iyy><izz>{inertia[2]}</izz></inertia></inertial>\n      '
            + "\n      ".join(body) + "\n    </link>\n")
    rolling = (f'<collision name="tyre"><pose>0 0 0 1.5707963 0 0</pose><geometry><cylinder><radius>{wheel}</radius><length>{width}</length></cylinder></geometry>'
               "<surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface></collision>")
    for end, axle in (("front", front), ("rear", rear)):
        for hand, s in (("left", 1), ("right", -1)):
            parent, at = "body", (axle, s * track, wheel)
            if end == "front":
                parent = f"{hand}_knuckle"
                text += link(parent, at, 15, (0.6, 0.6, 0.6), "") + joint(f"{hand}_steering", "body", parent, "0 0 1", 0.6, "<effort>4000</effort><velocity>1.2</velocity>")
            text += link(f"{end}_{hand}_wheel", at, 25, (0.85, 1.5, 0.85), "\n      ".join(wheels[f"{end}_{hand}"]) + "\n      " + rolling)
            text += joint(f"{end}_{hand}_axle", parent, f"{end}_{hand}_wheel", "0 1 0", 1e16)
    steer = (f"<wheel_separation>{2 * track:g}</wheel_separation><kingpin_width>{2 * track:g}</kingpin_width><wheel_base>{front - rear:g}</wheel_base>"
             f"<steering_limit>0.55</steering_limit><steer_p_gain>8</steer_p_gain><wheel_radius>{wheel}</wheel_radius>")
    (folder / "model.sdf").write_text(f"""<?xml version="1.0"?>
<!-- {f"{note}. " if note else ""}Written by scripts/assets/{script}. -->
<sdf version="1.9" xmlns:robosim="https://robosim.dev">
  <model name="{name}">
{text}    <plugin filename="gz-sim-ackermann-steering-system" name="gz::sim::systems::AckermannSteering">
      <left_joint>rear_left_axle</left_joint><right_joint>rear_right_axle</right_joint>
      <left_steering_joint>left_steering</left_steering_joint><right_steering_joint>right_steering</right_steering_joint>
      {steer}
      <min_velocity>-6</min_velocity><max_velocity>25</max_velocity><min_acceleration>-5</min_acceleration><max_acceleration>2.5</max_acceleration>
    </plugin>
  </model>
</sdf>
""")
    (folder / "model.config").write_text(f'<?xml version="1.0"?>\n<model><name>{name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf>'
                                         f"<description>{description}</description></model>\n")
