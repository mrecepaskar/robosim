"""robosim for Python: worlds that a program steps itself, without a window.

    import robosim

    with robosim.World("cart.sdf") as world:
        cart = world.model("cart")
        while world.time < 10:
            angle = cart.joints["hinge"].position
            cart.joints["slide"].push(40 * angle)
            world.step()

Needs Python 3.12 (that of Ubuntu 24.04) and nothing else. One process can have several worlds; for speed
start several processes, see pool(). Sensors, ROS 2 and other programs reach a world through its topics, as
they reach Gazebo; each process has a GZ_PARTITION of its own unless that variable is set.
Systems written in Python cannot be loaded into a world that Python itself steps: do their work in the loop.
"""
import ctypes as C
import math
import os
import re
import sys

ABI = 37
_HERE = os.path.dirname(os.path.realpath(__file__))
_ROOT = os.path.dirname(_HERE)


class Error(RuntimeError):
    """What the simulator says when something does not work."""


class _Config(C.Structure):
    _fields_ = [("abi_version", C.c_uint32), ("world_file", C.c_char_p), ("server_config", C.c_char_p), ("record_folder", C.c_char_p)]


class _Entity(C.Structure):
    _fields_ = [("id", C.c_uint64), ("parent", C.c_uint64), ("kind", C.c_int32), ("name", C.c_char * 128)]


class _Pose(C.Structure):
    _fields_ = [("p", C.c_double * 3), ("q", C.c_double * 4)]


class _EntityPose(C.Structure):
    _fields_ = [("id", C.c_uint64), ("pose", _Pose), ("frame", C.c_uint32)]


class _Axis(C.Structure):
    _fields_ = [("id", C.c_uint64), ("name", C.c_char * 128), ("slides", C.c_int32), ("lower", C.c_double), ("upper", C.c_double),
                ("strongest", C.c_double), ("position", C.c_double), ("velocity", C.c_double)]


class _Hit(C.Structure):
    _fields_ = [("visual", C.c_uint64), ("model", C.c_uint64), ("distance", C.c_double), ("point", C.c_double * 3)]


class _Contact(C.Structure):
    _fields_ = [("models", C.c_uint64 * 2), ("point", C.c_double * 3), ("normal", C.c_double * 3), ("force", C.c_double * 3), ("depth", C.c_double)]


class _Weather(C.Structure):
    _fields_ = [(n, C.c_double) for n in ("visibility", "rain", "clouds", "wet", "snow", "snow_cover", "season")]


class _Wind(C.Structure):
    _fields_ = [(n, C.c_double) for n in ("speed", "direction", "turbulence", "gust", "gust_every", "gust_duration", "height", "roughness")]
    _fields_ += [("record", C.c_char * 512)]


class _Air(C.Structure):
    _fields_ = [(n, C.c_double) for n in ("temperature", "pressure", "density", "humidity", "rain", "snow")] + [("wind", C.c_double * 3), ("extinction", C.c_double), ("wet", C.c_double), ("snow_cover", C.c_double)]


_core = None


def _addons():
    """The folders of `robosim packs`."""
    home = os.environ.get("ROBOSIM_PACKS") or os.path.join(os.environ.get("XDG_DATA_HOME") or os.path.expanduser("~/.local/share"), "robosim-packs")
    return [f"{home}/{n}" for n in sorted(os.listdir(home)) if os.path.isfile(f"{home}/{n}/.pack")] if os.path.isdir(home) else []


def _load():
    global _core
    if _core:
        return _core
    package = os.path.exists(_ROOT + "/lib/librobosim_core.so")
    path = _ROOT + ("/lib/" if package else "/build/") + "librobosim_core.so"
    if not os.path.exists(path):
        raise Error(f"{path} is missing: build robosim first")
    if package and sys.version_info[:2] != (3, 12):
        raise Error(f"this robosim brings the libraries of Python 3.12, and this is {sys.version_info[0]}.{sys.version_info[1]}")

    def front(name, *folders):
        old = os.environ.get(name)
        os.environ[name] = ":".join(([old] if old else []) + [f for f in folders if os.path.isdir(f)])

    os.environ.setdefault("GZ_IP", "127.0.0.1")
    os.environ.setdefault("GZ_PARTITION", f"robosim_{os.getpid()}")
    front("ROBOSIM_WIND_PATH", _ROOT + "/wind")
    front("GZ_SIM_RESOURCE_PATH", _ROOT + "/assets/models", _ROOT + "/vehicles", _ROOT + "/worlds", _ROOT + "/px4/models", _ROOT + "/px4/worlds",
          *(f"{folder}/{kind}" for folder in _addons() for kind in ("models", "worlds")))
    if package:
        front("GZ_SIM_SYSTEM_PLUGIN_PATH", _ROOT + "/px4/plugins", _ROOT + "/lib/gz-sim-8/plugins")
        os.environ["GZ_SIM_PHYSICS_ENGINE_PATH"] = _ROOT + "/lib/gz-physics-7/engine-plugins"
        os.environ["GZ_SIM_INSTALL_PREFIX"] = os.environ["GZ_PHYSICS_INSTALL_PREFIX"] = _ROOT
        os.environ["PROJ_DATA"] = _ROOT + "/lib/proj"
    core = C.CDLL(path)
    if core.rs_abi_version() != ABI:
        raise Error(f"robosim.py and {path} are from different versions")
    text, size, world, ident = C.c_char_p, C.c_size_t, C.c_void_p, C.c_uint64
    err = [C.c_char_p, size]
    for name, result, arguments in [
        ("rs_open", world, [C.POINTER(_Config), *err]), ("rs_close", None, [world]), ("rs_step", C.c_int, [world, C.c_uint32]),
        ("rs_reset", C.c_int, [world, *err]), ("rs_sim_time_ns", C.c_int64, [world]), ("rs_step_size_ns", C.c_int64, [world]),
        ("rs_world_name", text, [world]), ("rs_scene_version", C.c_uint64, [world]),
        ("rs_entities", size, [world, C.POINTER(_Entity), size]), ("rs_poses", size, [world, C.POINTER(_EntityPose), size, C.POINTER(C.c_int64)]),
        ("rs_spawn", ident, [world, text, text, C.POINTER(_Pose), *err]), ("rs_remove", C.c_int, [world, ident, *err]),
        ("rs_set_pose", C.c_int, [world, ident, C.POINTER(_Pose), *err]), ("rs_save", C.c_int, [world, text, *err]),
        ("rs_axes", size, [world, ident, C.POINTER(_Axis), size]), ("rs_push_axis", C.c_int, [world, ident, C.c_double, *err]),
        ("rs_place_axis", C.c_int, [world, ident, C.c_double, C.c_double, *err]),
        ("rs_velocity", C.c_int, [world, ident, C.c_double * 3, C.c_double * 3]),
        ("rs_set_velocity", C.c_int, [world, ident, C.c_double * 3, C.c_double * 3, *err]),
        ("rs_drive", C.c_int, [world, ident, C.c_double * 3, C.c_double * 3, *err]),
        ("rs_raycast", C.c_int, [world, C.c_double * 3, C.c_double * 3, C.c_double, C.POINTER(_Hit)]),
        ("rs_watch_contacts", None, [world, C.c_int]), ("rs_contacts", size, [world, C.POINTER(_Contact), size]),
        ("rs_set_weather", C.c_int, [world, C.POINTER(_Weather), *err]),
        ("rs_set_wind", C.c_int, [world, C.POINTER(_Wind), *err]), ("rs_get_wind", None, [world, C.POINTER(_Wind)]),
        ("rs_gust", C.c_int, [world, C.c_double, C.c_double, *err]), ("rs_wind_at", None, [world, C.c_double * 3, C.c_double * 3]),
        ("rs_air_at", None, [world, C.c_double * 3, C.POINTER(_Air)]), ("rs_tell", C.c_int, [world, C.c_char_p, C.c_char_p, *err]),
        ("rs_set_sun", C.c_int, [world, C.c_double * 3, *err]), ("rs_walls_sdf", size, [text, C.c_char_p, size, *err]),
        ("rs_walls_words", size, [text, C.c_char_p, size]), ("rs_model_sdf", size, [world, ident, C.c_char_p, size, *err]),
    ]:
        function = getattr(core, name)
        function.restype, function.argtypes = result, arguments
    _core = core
    return core


def _pose(position, rotation):
    return _Pose((C.c_double * 3)(*position), (C.c_double * 4)(*rotation))


def turn(roll=0.0, pitch=0.0, yaw=0.0):
    """The quaternion w, x, y, z of angles in radians."""
    a, b, c, d, e, f = (g(x / 2) for x in (roll, pitch, yaw) for g in (math.cos, math.sin))
    return (a * c * e + b * d * f, b * c * e - a * d * f, a * d * e + b * c * f, a * c * f - b * d * e)


class Joint:
    """A joint that turns (radians, newton metres) or slides (metres, newtons)."""

    def __init__(self, model, axis):
        self._model, self.id, self.name = model, axis.id, axis.name.decode()
        self.slides, self.lower, self.upper, self.strongest = bool(axis.slides), axis.lower, axis.upper, axis.strongest

    @property
    def position(self):
        return self._model._axis(self.id).position

    @property
    def velocity(self):
        return self._model._axis(self.id).velocity

    def push(self, effort):
        """This effort in every step from now on, at most `strongest`."""
        w = self._model.world
        w._check(w._core.rs_push_axis(w._handle, self.id, effort, w._err, len(w._err)))

    def place(self, position, velocity=0.0):
        """Puts it somewhere at once, with the next step."""
        w = self._model.world
        w._check(w._core.rs_place_axis(w._handle, self.id, position, velocity, w._err, len(w._err)))


class Model:
    """Something that stands directly in the world."""

    def __init__(self, world, ident, name):
        self.world, self.id, self.name = world, ident, name
        self._joints = self._axes = None
        self._read = -1

    def _refresh(self):
        w = self.world
        if self._axes is None:
            self._axes = (_Axis * w._core.rs_axes(w._handle, self.id, None, 0))()
        if self._read != w._count:
            w._core.rs_axes(w._handle, self.id, self._axes, len(self._axes))
            self._read = w._count

    def _axis(self, ident):
        self._refresh()
        return next(a for a in self._axes if a.id == ident)

    @property
    def joints(self):
        """Joint by name."""
        if self._joints is None:
            self._refresh()
            self._joints = {a.name.decode(): Joint(self, a) for a in self._axes}
        return self._joints

    @property
    def position(self):
        """x, y, z in metres."""
        return self.world.pose_of(self.id)[0]

    @property
    def rotation(self):
        """Quaternion w, x, y, z."""
        return self.world.pose_of(self.id)[1]

    @property
    def velocity(self):
        """Of its first link: ((x, y, z) in m/s, (x, y, z) in rad/s), in the frame of the world."""
        linear, angular = (C.c_double * 3)(), (C.c_double * 3)()
        if self.world._core.rs_velocity(self.world._handle, self.id, linear, angular):
            raise Error(f"{self.name} has no velocity")
        return tuple(linear), tuple(angular)

    def place(self, position, rotation=(1, 0, 0, 0), velocity=(0, 0, 0), spin=(0, 0, 0)):
        """Puts it somewhere at once, with a velocity in m/s and rad/s in the frame of the world. Joints stay as they are."""
        w, three = self.world, C.c_double * 3
        w._check(w._core.rs_set_pose(w._handle, self.id, C.byref(_pose(position, rotation)), w._err, len(w._err)))
        w._check(w._core.rs_set_velocity(w._handle, self.id, three(*velocity), three(*spin), w._err, len(w._err)))
        w._count += 1

    def drive(self, forward=0.0, turn=0.0, left=0.0, up=0.0):
        """Tells a model that listens to a velocity (DiffDrive and the like) to go, in m/s and rad/s, until told otherwise."""
        w = self.world
        w._check(w._core.rs_drive(w._handle, self.id, (C.c_double * 3)(forward, left, up), (C.c_double * 3)(0, 0, turn), w._err, len(w._err)))

    def sdf(self):
        """The text it is made of."""
        core, w = self.world._core, self.world
        length = core.rs_model_sdf(w._handle, self.id, None, 0, w._err, len(w._err))
        if not length:
            raise Error(w._err.value.decode())
        out = C.create_string_buffer(length + 1)
        core.rs_model_sdf(w._handle, self.id, out, length + 1, w._err, len(w._err))
        return out.value.decode()

    def remove(self):
        w = self.world
        w._check(w._core.rs_remove(w._handle, self.id, w._err, len(w._err)))
        w._count += 1


class World:
    def __init__(self, file, record=None, sensors=True, physics=None):
        """`file`: an SDF world, or a folder with a recording. `record`: a new folder to record in.
        `sensors=False` leaves out what serves sensors and other programs, which makes small worlds much faster.
        `physics`: dart, bullet, bullet-featherstone, mujoco or jolt, see docs/physics.md; otherwise ROBOSIM_PHYSICS or the world's own."""
        self._core, self._err, self._handle, self._count = _load(), C.create_string_buffer(1024), None, 0
        config = _Config(ABI, os.fspath(file).encode(), (_ROOT + ("/config/server.config" if sensors else "/config/lean.config")).encode(), os.fspath(record).encode() if record else None)
        before = os.environ.get("ROBOSIM_PHYSICS")
        if physics:
            os.environ["ROBOSIM_PHYSICS"] = physics
        self._handle = self._core.rs_open(C.byref(config), self._err, len(self._err))
        if physics:
            os.environ.pop("ROBOSIM_PHYSICS") if before is None else os.environ.update(ROBOSIM_PHYSICS=before)
        if not self._handle:
            raise Error(self._err.value.decode())
        self._version, self._poses, self._poses_at, self._place = None, None, -1, {}

    def _check(self, result, why=None):
        if result:
            raise Error((why or self._err).value.decode())

    def close(self):
        if self._handle:
            self._core.rs_close(self._handle)
            self._handle = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def __del__(self):
        if getattr(self, "_handle", None):
            self.close()

    @property
    def name(self):
        return self._core.rs_world_name(self._handle).decode()

    @property
    def time(self):
        """Seconds of simulation."""
        return self._core.rs_sim_time_ns(self._handle) * 1e-9

    @property
    def dt(self):
        """Seconds that one step takes."""
        return self._core.rs_step_size_ns(self._handle) * 1e-9

    def step(self, count=1):
        """As fast as it goes."""
        if self._core.rs_step(self._handle, count):
            raise Error("the step failed, see the messages in the terminal")
        self._count += 1

    def reset(self):
        """Everything back to the start."""
        self._check(self._core.rs_reset(self._handle, self._err, len(self._err)))
        self._count += 1

    @property
    def models(self):
        """Model by name, all that stand directly in the world."""
        count = self._core.rs_entities(self._handle, None, 0)
        entities = (_Entity * count)()
        self._core.rs_entities(self._handle, entities, count)
        return {e.name.decode(): Model(self, e.id, e.name.decode()) for e in entities if e.kind == 1 and not e.parent}

    def model(self, name):
        found = self.models
        if name not in found:
            raise Error(f"there is no model {name}; there are: {', '.join(found)}")
        return found[name]

    def pose_of(self, ident):
        version = self._core.rs_scene_version(self._handle)
        if version != self._version:
            count = self._core.rs_poses(self._handle, None, 0, None)
            self._poses, self._version, self._poses_at = (_EntityPose * count)(), version, -1
        if self._poses_at != self._count:
            self._core.rs_poses(self._handle, self._poses, len(self._poses), None)
            self._poses_at = self._count
        at = self._place.get(ident)
        if at is None or at >= len(self._poses) or self._poses[at].id != ident:
            self._place = {p.id: i for i, p in enumerate(self._poses)}
            if ident not in self._place:
                raise Error("this model is not there any more")
            at = self._place[ident]
        pose = self._poses[at].pose
        return tuple(pose.p), tuple(pose.q)

    def spawn(self, source, name=None, position=(0, 0, 0), rotation=(1, 0, 0, 0)):
        """Adds a model: SDF or URDF text, a file, or model://NAME."""
        ident = self._core.rs_spawn(self._handle, os.fspath(source).encode(), name.encode() if name else None,
                                    C.byref(_pose(position, rotation)), self._err, len(self._err))
        if not ident:
            raise Error(self._err.value.decode())
        self._count += 1
        return next(m for m in self.models.values() if m.id == ident)

    def build_walls(self, points, openings=(), name="room", closed=True, height=2.6, thickness=0.15, color=(0.86, 0.84, 0.8), z=0.0):
        """A model of walls, see walls()."""
        return self.spawn(walls(points, openings, name, closed, height, thickness, color, z), name, (*points[0], z))

    def look(self, origin, direction, reach=1000.0):
        """The first thing along a ray: (distance, point, name of the model), or None."""
        hit = _Hit()
        if not self._core.rs_raycast(self._handle, (C.c_double * 3)(*origin), (C.c_double * 3)(*direction), reach, C.byref(hit)):
            return None
        return hit.distance, tuple(hit.point), next((m.name for m in self.models.values() if m.id == hit.model), None)

    def watch_contacts(self, on=True):
        """contacts() has them from the next step on. It costs time in every step."""
        self._core.rs_watch_contacts(self._handle, on)

    def contacts(self):
        """(model, other model, point, force on the first one in newtons) for each place where bodies touch."""
        count = self._core.rs_contacts(self._handle, None, 0)
        found = (_Contact * count)()
        count = min(count, self._core.rs_contacts(self._handle, found, count))
        names = {m.id: m.name for m in self.models.values()}
        return [(names.get(c.models[0]), names.get(c.models[1]), tuple(c.point), tuple(c.force)) for c in found[:count]]

    def set_weather(self, visibility=0.0, rain=0.0, clouds=0.0, wet=0.0, snow=0.0, snow_cover=0.0, season=0.0):
        """Metres (0: clear), mm/h, and 0 to 1. LiDARs feel it, and pictures that are made of a recording."""
        weather = _Weather(visibility, rain, clouds, wet, snow, snow_cover, season)
        self._check(self._core.rs_set_weather(self._handle, C.byref(weather), self._err, len(self._err)))

    def set_wind(self, **wanted):
        """What is not given stays: speed (m/s, the mean at `height`), direction (degrees it blows from: 90 from +x, 0 from +y),
        turbulence (1: usual), gust (m/s on top, now and then), gust_every, gust_duration (s), height, roughness (m), and
        record: a measured wind, the name of a CSV file (docs/wind.md); "" ends it."""
        wind = _Wind()
        self._core.rs_get_wind(self._handle, C.byref(wind))
        for name, value in wanted.items():
            if name not in {f[0] for f in _Wind._fields_}:
                raise Error(f"the wind has no {name}")
            setattr(wind, name, os.fspath(value).encode() if name == "record" else value)
        self._check(self._core.rs_set_wind(self._handle, C.byref(wind), self._err, len(self._err)))

    def gust(self, speed, duration=4.0):
        """One gust now, m/s on top of the wind."""
        self._check(self._core.rs_gust(self._handle, speed, duration, self._err, len(self._err)))

    def wind_at(self, place):
        """The velocity of the air there now, m/s, the way it goes."""
        out = (C.c_double * 3)()
        self._core.rs_wind_at(self._handle, (C.c_double * 3)(*place), out)
        return tuple(out)

    def air_at(self, place):
        """The air there now: temperature (degrees Celsius), pressure (Pa), density (kg/m3), humidity (0 to 1), rain and snow
        (mm of water an hour), wind (m/s) and what fog, rain and snow take from light for each metre
        (extinction); and the ground below: wet and snow_cover (0 to 1)."""
        air = _Air()
        self._core.rs_air_at(self._handle, (C.c_double * 3)(*place), C.byref(air))
        return air

    def tell(self, what, words="", **wanted):
        """Settings as words, the same as the services /world/NAME/WHAT/set take (docs/services.md): tell("weather", sky="fog"),
        tell("temperature", ground=-5). Without any it only asks. Returns what counts then as a dict of texts."""
        for key, value in wanted.items():
            value = {True: "yes", False: "no"}.get(value, value) if isinstance(value, bool) else value
            words += f' {key}="{value}"' if isinstance(value, (str, os.PathLike)) else f" {key}={value}"
        answer = C.create_string_buffer(16384)
        self._check(self._core.rs_tell(self._handle, what.encode(), words.encode(), answer, len(answer)), answer)
        return {key: quoted or plain for key, quoted, plain in re.findall(r'([\w.]+)=(?:"([^"]*)"|(\S*))', answer.value.decode())}

    def set_sky(self, name):
        """A state of the sky by its name: clear, partly_cloudy, overcast, fog, rain, storm, snow ... (docs/weather.md)"""
        return self.tell("weather", sky=name)

    def set_season(self, season):
        """spring, summer, autumn, winter, or a month with its share. Trees, temperature, humidity, sun and clouds follow; a
        temperature that was set stays."""
        return self.tell("weather", season=season)

    def set_sky_of(self, place, date=None, hour=12, draw=None, month=None):
        """The sky of a real place, "Ankara" or (39.9, 32.9): with a date that of this day by the record, which is fetched from
        archive-api.open-meteo.com; without one what is usual there in this month at this hour, or with `draw` (any number) one of its
        real skies by chance. Sets weather, clouds, temperature, wind and sun; returns them and where they come from (docs/clouds.md)."""
        import robosim_sky

        wanted, about = robosim_sky.sky(place, date, hour, draw, month=month)
        for what, values in wanted.items():
            self.tell(what, robosim_sky.words(values))
        return wanted, about

    def set_temperature(self, ground=None, **wanted):
        """Degrees Celsius at z = 0. lapse: colder for each kilometre up (6.5). swing: warmer by day and colder by night by so
        much, warmest: the hour of that; hour: now; day: seconds that a day lasts; sun=True: the sun follows. to, within: goes
        there in so many seconds. humidity (0 to 1). given=False: back to the standard atmosphere."""
        if ground is not None:
            wanted["ground"] = ground
        if "within" in wanted:
            wanted["in"] = wanted.pop("within")
        return self.tell("temperature", **wanted)

    def save(self, file):
        self._check(self._core.rs_save(self._handle, os.fspath(file).encode(), self._err, len(self._err)))


def walls(points, openings=(), name="room", closed=True, height=2.6, thickness=0.15, color=(0.86, 0.84, 0.8), z=0.0):
    """The SDF of walls along the corners `points` [(x, y), ...], in metres. Each opening is (wall, at, width, sill, top): in which wall, counted from 0,
    and how far its middle is from the start of it; sill 0 is a door, above it is a window with glass."""
    words = (f'name="{name}" closed={"yes" if closed else "no"} height={height} thickness={thickness} z={z} color={",".join(map(str, color))} '
             f'points="{" ".join(f"{x},{y}" for x, y in points)}" openings="{" ".join(":".join(map(str, o)) for o in openings)}"').encode()
    core, err = _load(), C.create_string_buffer(1024)
    length = core.rs_walls_sdf(words, None, 0, err, len(err))
    if not length:
        raise Error(err.value.decode())
    out = C.create_string_buffer(length + 1)
    core.rs_walls_sdf(words, out, length + 1, err, len(err))
    return out.value.decode()


def walls_of(sdf):
    """The words that the walls in this text were built of; "" when there are none."""
    out = C.create_string_buffer(len(sdf.encode()) + 1)
    _load().rs_walls_words(sdf.encode(), out, len(out))
    return out.value.decode()


def pool(processes=None):
    """A multiprocessing pool in which every process can open worlds of its own."""
    import multiprocessing

    return multiprocessing.get_context("spawn").Pool(processes)
