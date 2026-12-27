"""Reads a flight of an aeroplane from a log of PX4, of any version since 1.8, onto one clock. Used by compare_planes.py."""
import numpy as np
from pyulog import ULog

G, RATE = 9.80665, 50.0
TOPICS = ["actuator_controls_0", "actuator_controls_0_0", "actuator_motors", "actuator_outputs", "airspeed", "airspeed_validated", "battery_status", "esc_status", "sensor_combined",
          "vehicle_air_data", "vehicle_angular_velocity", "vehicle_attitude", "vehicle_attitude_setpoint", "vehicle_gps_position", "vehicle_local_position", "vehicle_rates_setpoint", "vehicle_status",
          "vehicle_thrust_setpoint", "vehicle_torque_setpoint", "wind", "wind_estimate"]


def smooth(x, seconds):
    n = max(1, int(seconds * RATE)) | 1
    if n == 1:
        return x
    padded = np.concatenate([np.full(n // 2, x[0]), x, np.full(n // 2, x[-1])])
    return np.convolve(padded, np.ones(n) / n, "valid")


def slope(x, seconds):
    """Its change per second, by a straight line through that many seconds."""
    n = max(3, int(seconds * RATE)) | 1
    k = np.arange(n) - n // 2
    padded = np.concatenate([np.full(n // 2, x[0]), x, np.full(n // 2, x[-1])])
    return np.convolve(padded, -k / (k @ k), "valid") * RATE


class Flight:
    def __init__(self, path):
        self.log = ULog(str(path), TOPICS)
        self.parameters = self.log.initial_parameters
        local = self.topic("vehicle_local_position")
        t = local["timestamp"] * 1e-6
        self.t = np.arange(t[0], t[-1], 1 / RATE)
        self.height = self.on("vehicle_local_position", "z") * -1
        self.climb = self.on("vehicle_local_position", "vz") * -1
        self.north, self.east = self.on("vehicle_local_position", "vx"), self.on("vehicle_local_position", "vy")
        q = np.stack([self.on("vehicle_attitude", f"q[{i}]") for i in range(4)], 1)
        w, x, y, z = (q / np.linalg.norm(q, axis=1)[:, None]).T
        self.roll, self.pitch = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
        self.yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        if self.topic("vehicle_angular_velocity") is not None:
            self.p, self.q, self.r = (self.on("vehicle_angular_velocity", f"xyz[{i}]") for i in range(3))
        elif "rollspeed" in self.topic("vehicle_attitude"):
            self.p, self.q, self.r = (self.on("vehicle_attitude", n) for n in ("rollspeed", "pitchspeed", "yawspeed"))
        else:
            self.p, self.q, self.r = (self.on("sensor_combined", f"gyro_rad[{i}]") for i in range(3))
        air = self.topic("vehicle_air_data")
        self.density = np.full(len(self.t), 1.2)
        if air is not None and "rho" in air:
            self.density = self.on("vehicle_air_data", "rho")
        # Airspeed: calibrated, and only when a tube measured it.
        self.airspeed, self.measured = None, False
        checked = self.topic("airspeed_validated")
        name = next((n for n in ("calibrated_airspeed_m_s", "CAS") if checked is not None and n in checked), None)
        if name:
            self.airspeed = self.on("airspeed_validated", name)
            source = checked.get("airspeed_source", checked.get("selected_airspeed_index"))
            self.measured = source is not None and np.median(source) >= 1
        elif self.topic("airspeed") is not None:
            self.airspeed, self.measured = self.on("airspeed", "indicated_airspeed_m_s"), True
        # Servos and motor, as told: -1 to 1, 0 to 1.
        controls = "actuator_controls_0" if self.topic("actuator_controls_0") is not None else "actuator_controls_0_0"
        if self.topic("vehicle_torque_setpoint") is not None:
            self.aileron, self.elevator = self.on("vehicle_torque_setpoint", "xyz[0]"), self.on("vehicle_torque_setpoint", "xyz[1]")
            self.throttle = self.on("actuator_motors", "control[0]") if self.topic("actuator_motors") is not None else self.on("vehicle_thrust_setpoint", "xyz[0]")
        else:
            self.aileron, self.elevator, self.throttle = (self.on(controls, f"control[{i}]") for i in (0, 1, 3))
        self.throttle = np.nan_to_num(self.throttle)
        off = 0.0  # vehicle_test.py --speeds switches the motor off behind PX4's back
        for when, name, value in sorted(self.log.changed_parameters) + [(None, "SIM_GZ_EC_MAX1", 1)]:
            if name == "SIM_GZ_EC_MAX1":
                if off:
                    self.throttle[(self.t > off + .5) & (self.t < (self.t[-1] + 1 if when is None else when * 1e-6))] = 0
                off = when * 1e-6 if when and value == 0 else 0.0
        # What the pilot or the navigation wants of the roll, where it was written down often enough; `wished`: while it holds.
        self.wish, self.wished = None, np.ones(len(self.t), bool)
        wanted, mode = self.topic("vehicle_attitude_setpoint"), self.topic("vehicle_status")
        manual = np.interp(self.t, mode["timestamp"] * 1e-6, (mode["nav_state"] == 0).astype(float)) > .99 if mode is not None else np.zeros(len(self.t), bool)
        if manual.sum() > .5 * len(self.t):
            self.wish, self.wished = self.aileron, manual
        elif wanted is not None and np.median(np.diff(wanted["timestamp"])) < 1.5e5:
            if "roll_body" in wanted:
                self.wish = self.on("vehicle_attitude_setpoint", "roll_body")
            else:
                w, x, y, z = (self.on("vehicle_attitude_setpoint", f"q_d[{i}]") for i in range(4))
                self.wish = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
            self.wished = ~manual
        self.volts, self.amperes = self.on("battery_status", "voltage_v"), self.on("battery_status", "current_a")
        esc = self.topic("esc_status")
        self.rpm = self.on("esc_status", "esc[0].esc_rpm") if esc is not None and np.max(esc["esc[0].esc_rpm"]) > 2000 else None
        self.flying = (smooth(np.hypot(self.north, self.east), 2) > 7) & (self.height - np.percentile(self.height, 1) > 8)

    def topic(self, name):
        found = [d.data for d in self.log.data_list if d.name == name]
        return max(found, key=lambda d: len(d["timestamp"])) if found else None

    def on(self, name, field):
        """A field on this clock."""
        d = self.topic(name)
        if d is None or field not in d:
            return np.full(len(self.t), np.nan)
        x = d[field].astype(float)
        ok = np.isfinite(x)
        return np.interp(self.t, d["timestamp"][ok] * 1e-6, x[ok]) if ok.sum() > 1 else np.full(len(self.t), np.nan)
