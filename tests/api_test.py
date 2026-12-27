"""robosim.py against the laws of mechanics. usage: api_test.py FOLDER_OF_ROBOSIM_PY"""
import math
import os
import signal
import subprocess
import sys
import time

sys.path.insert(0, sys.argv[1])
import robosim

failures = 0


def near(what, got, want, tolerance):
    global failures
    ok = abs(got - want) <= tolerance
    failures += not ok
    print(f"{'ok  ' if ok else 'FAIL'} {what}: {got:.5f}, expected {want:.5f}")


def fall(height):
    """In a process of its own."""
    with robosim.World(CART) as world:
        ball = world.model("ball")
        ball.place((0, 5, height))
        world.step(100)
        return os.getpid(), ball.position[2]


CART = os.path.dirname(os.path.dirname(os.path.realpath(__file__))) + "/api/examples/cart_pole.sdf"
if __name__ == "__main__":
    world = robosim.World(CART)
    near("SIGTERM still ends this program", signal.getsignal(signal.SIGTERM) == signal.SIG_DFL and not int(
        [l for l in open("/proc/self/status") if l.startswith("SigCgt")][0].split()[1], 16) >> (signal.SIGTERM - 1) & 1, 1, 0)
    near("step", world.dt, 0.004, 1e-12)
    cart, ball = world.model("cart"), world.model("ball")
    slide, pole = cart.joints["slide"], cart.joints["hinge"]
    near("joints", len(cart.joints), 2, 0)
    near("limits", slide.upper + slide.strongest, 52.4, 1e-9)
    world.step(125)
    near("the ball falls", ball.position[2], 5 - 9.8 * 0.5**2 / 2, 0.02)
    near("its speed", ball.velocity[0][2], -9.8 * 0.5, 1e-5)  # jolt keeps speeds in single precision
    near("an upright pole stays", pole.position, 0, 1e-9)

    ball.place((0, 5, 10), robosim.turn(yaw=1), velocity=(3, 0, 4))
    world.step(100)
    near("a throw, along", ball.position[0], 3 * 0.4, 0.02)
    near("a throw, up", ball.position[2], 10 + 4 * 0.4 - 9.8 * 0.4**2 / 2, 0.03)

    # The sensors of a model that is added later speak, too.
    world.spawn("<sdf version='1.9'><model name='box'><link name='l'><sensor name='b' type='air_pressure'><topic>baro</topic><update_rate>50</update_rate></sensor></link></model></sdf>", "box", (0, 50, 1))
    ear = subprocess.Popen(["gz", "topic", "-e", "-t", "/baro", "-n", "1"], stdout=subprocess.PIPE, text=True)
    until = time.monotonic() + 15
    while ear.poll() is None and time.monotonic() < until:
        world.step()
        time.sleep(0.002)
    ear.kill()
    near("a barometer that came later", "pressure" in ear.stdout.read(), 1, 0)

    # Small swings of a hanging pole on a cart that is free: w^2 = g / (l * (4/3 - m / (M + m))).
    world.reset()
    near("time after a reset", world.time, 0, 1e-9)
    near("the ball is back", ball.position[2], 5, 1e-3)
    pole.place(math.pi - 0.05)
    world.step()
    near("a joint put somewhere", pole.position, math.pi - 0.05, 1e-3)
    crossings, last = [], pole.position - math.pi
    while len(crossings) < 5:
        world.step()
        now = pole.position - math.pi
        if last < 0 <= now or now < 0 <= last:
            crossings.append(world.time - world.dt * now / (now - last))
        last = now
    period = (crossings[4] - crossings[0]) / 2
    near("period of the pole", period, 2 * math.pi / math.sqrt(9.8 / (0.5 * ((0.00834 + 0.1 * 0.25) / (0.1 * 0.25) - 0.1 / 1.1))), 0.01)

    # A push of 2.2 N at 1.1 kg, with the pole along: it swings, but the momentum is exact.
    world.reset()
    slide.push(2.2)
    world.step(50)
    v, w, angle = slide.velocity, pole.velocity, pole.position
    near("momentum after 0.2 s of 2.2 N", 1.0 * v + 0.1 * (v + 0.5 * w * math.cos(angle)), 0.44, 0.002)
    slide.push(1000)
    world.reset()
    world.step(10)
    near("no push after a reset", slide.velocity, 0, 1e-6)

    # Balance.
    pole.place(0.2)
    world.step()
    for _ in range(1500):
        slide.push(60 * pole.position + 12 * pole.velocity + 3 * slide.position + 6 * slide.velocity)
        world.step()
    near("the pole is held", pole.position, 0, 0.01)

    world.watch_contacts()
    box = world.spawn("<sdf version='1.9'><model name='floor'><static>true</static><link name='l'><collision name='c'><geometry><box><size>4 4 1</size>"
                      "</box></geometry></collision><visual name='v'><geometry><box><size>4 4 1</size></box></geometry></visual></link></model></sdf>", position=(3, 3, -30))
    ball.place((3, 3, -29.29))
    world.step(500)
    touching = world.contacts()
    near("contacts", len(touching), 1, 0)
    near("weight on the floor", abs(touching[0][3][2]) if touching else 0, 9.8, 0.01)
    hit = world.look((3, 3, -20), (0, 0, -1))
    near("a look down", hit[0], 9.1, 0.01)
    near("  sees the ball", hit[2] == "ball", 1, 0)
    box.remove()
    near("removed", "floor" in world.models, 0, 0)
    world.spawn("<sdf version='1.12'><model name='guest'><link name='l'/></model></sdf>")
    near("added", "guest" in world.models, 1, 0)
    world.set_wind(speed=8, direction=90, turbulence=0)
    near("wind from +x at 10 m", world.wind_at((0, 0, 10))[0], -8, 1e-6)
    world.set_wind(record="mountain_gusts", turbulence=0)
    world.step(1)
    near("a measured wind", 0.5 < sum(v * v for v in world.wind_at((0, 0, 10)))**0.5 < 17, 1, 0)
    world.set_wind(speed=0, record="")
    near("calm again", world.wind_at((0, 0, 10))[0], 0, 0)
    near("standard air 1 km up", world.air_at((0, 0, 1000)).temperature - world.air_at((0, 0, 0)).temperature, -6.5, 0.01)
    world.set_temperature(-5, lapse=10)
    world.step(1)
    near("frost", world.air_at((0, 0, 100)).temperature, -6, 0.01)
    now = world.tell("weather", rain=4, clouds=1)
    world.step(1)
    near("rain falls as snow", world.air_at((0, 0, 0)).snow, 4, 1e-6)
    near("  and is told", now["falls"] == "snow", 1, 0)
    near("a sky by its name", world.set_sky("partly_cloudy")["sky"] == "partly_cloudy", 1, 0)
    try:
        world.set_sky("green")
        near("an unknown sky is an error", 0, 1, 0)
    except robosim.Error as e:
        near("an unknown sky is an error", "partly_cloudy" in str(e), 1, 0)
    world.set_temperature(given=False)
    world.reset()
    near("gone after a reset", "guest" in world.models, 0, 0)
    # A room of 4 m x 3 m with a door in the south and a window in the north
    room = world.build_walls([(20, 0), (24, 0), (24, 3), (20, 3)], [(0, 1, 0.9, 0, 2.05), (2, 2, 1.2, 0.9, 2.1)])
    world.step(1)
    see = lambda x, y, z, dx, dy: (lambda hit: hit[0] if hit else 99)(world.look((x, y, z), (dx, dy, 0), 50))
    near("a wall 15 cm thick", see(23, 1.5, 1, 0, -1), 1.5 - 0.075, 1e-6)
    near("  its other side", see(23, -2, 1, 0, 1), 2 - 0.075, 1e-6)
    near("through the door", see(21, 1.5, 1, 0, -1), 99, 0)
    near("  not above it", see(21, 1.5, 2.3, 0, -1), 1.425, 1e-6)
    near("the glass of the window", see(22, 1.5, 1.5, 0, 1), 1.5 - 0.006, 1e-6)
    near("  below it the wall", see(22, 1.5, 0.5, 0, 1), 1.425, 1e-6)
    near("the corner is closed", see(19.93, -2, 1, 0, 1), 2 - 0.075, 1e-6)
    text = room.sdf()
    near("the walls remember their words", "0:1:0.9:0:2.05" in robosim.walls_of(text), 1, 0)
    near("  and others have none", robosim.walls_of("<sdf version='1.9'><model name='m'/></sdf>") == "", 1, 0)
    for wrong, why in (([(0, 0)], "corners"), ([(0, 0), (1, 0), (1, 1)], "fit")):
        try:
            world.build_walls(wrong, [(0, 0.2, 0.9, 0, 2)] if why == "fit" else [])
            near("wrong walls are an error", 0, 1, 0)
        except robosim.Error as e:
            near(f"wrong walls are an error ({e})", why in str(e), 1, 0)
    room.remove()
    import types
    import robosim_test
    ground = world.spawn("""<sdf version="1.9"><model name="slab"><static>true</static><link name="l"><collision name="c"><geometry><box><size>9 9 4</size></box></geometry></collision></link></model></sdf>""",
                         "slab", (40, 40, -2))
    box = world.spawn("""<sdf version="1.9"><model name="sunk"><link name="l"><inertial><mass>1</mass><inertia><ixx>.01</ixx><iyy>.01</iyy><izz>.01</izz></inertia></inertial>
        <collision name="c"><geometry><box><size>.4 .4 .4</size></box></geometry></collision></link></model></sdf>""", "sunk", (40, 40, -0.1))
    pilot = types.SimpleNamespace(name="sunk", body=box, asked={"at": [40, 40, -0.1]})
    world.watch_contacts()
    lifted = robosim_test.lift(world, [pilot])
    near("a vehicle that starts inside the ground is put onto it", lifted.get("sunk", 0), 0.27, 0.06)  # an engine may have pushed it out by a part
    world.step(200)
    near("and stands there", box.position[2], 0.2, 0.005)
    near("and is not lifted again", len(robosim_test.lift(world, [pilot])), 0, 0)
    box.remove()
    ground.remove()
    try:
        world.model("nobody")
        near("an unknown model is an error", 0, 1, 0)
    except robosim.Error as e:
        near(f"an unknown model is an error ({e})", 1, 1, 0)
    world.close()
    with robosim.pool(3) as pool:
        done = pool.map(fall, [10, 20, 30], chunksize=1)
    for (process, z), height in zip(done, (10, 20, 30)):
        near("in a process of its own", z, height - 9.8 * 0.4**2 / 2, 0.02)
    sys.exit(failures > 0)
