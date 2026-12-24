"""Learns to balance a pole on a cart: every process has a world of its own.

usage: cart_pole.py [PROCESSES]

It searches for the four numbers of a controller (the cross-entropy method): tries many around the best ones so
far, each from three random starts, and goes on from the best tenth. No library for learning is needed."""
import os
import random
import statistics
import sys
import time

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import robosim

STEPS, SKIP = 1250, 5  # an attempt lasts 5 s, and the controller decides every 20 ms
world = None


def attempt(job):
    """How long, of 1, the pole stays up; a little less when the cart runs about."""
    global world
    gains, seed = job
    if world is None:
        world = robosim.World(HERE + "/cart_pole.sdf", sensors=False)
    cart = world.model("cart")
    slide, hinge = cart.joints["slide"], cart.joints["hinge"]
    chance, score = random.Random(seed), 0.0
    for _ in range(3):
        slide.place(chance.uniform(-0.5, 0.5))
        hinge.place(chance.uniform(-0.2, 0.2), chance.uniform(-0.5, 0.5))
        slide.push(0)
        world.step()
        for _ in range(STEPS // SKIP):
            state = slide.position, slide.velocity, hinge.position, hinge.velocity
            if abs(state[2]) > 0.6 or abs(state[0]) > 2.3:
                break
            slide.push(sum(g * s for g, s in zip(gains, state)))
            world.step(SKIP)
            score += 1 - 0.3 * min(1, abs(state[0]))
    return score * SKIP / STEPS / 3, world.time


if __name__ == "__main__":
    processes = int(sys.argv[1]) if len(sys.argv) > 1 else os.cpu_count()
    chance = random.Random(1)
    middle, wide = [0.0] * 4, [30.0] * 4
    with robosim.pool(processes) as pool:
        pool.map(attempt, [(middle, 0)] * processes, chunksize=1)  # opens the worlds
        for generation in range(12):
            start = time.time()
            tries = [[chance.gauss(m, w) for m, w in zip(middle, wide)] for _ in range(96)]
            scores = [s for s, _ in pool.map(attempt, [(t, generation) for t in tries], chunksize=2)]
            best = [t for _, t in sorted(zip(scores, tries), reverse=True)[:10]]
            middle = [statistics.mean(c) for c in zip(*best)]
            wide = [statistics.stdev(c) + 0.5 for c in zip(*best)]
            print(f"round {generation + 1:2}: best {max(scores):.2f}, mean {statistics.mean(scores):.2f}, {time.time() - start:.1f} s", flush=True)
        final = [s for s, _ in pool.map(attempt, [(middle, 1000 + i) for i in range(20)])]
    print("controller:", " ".join(f"{g:.1f}" for g in middle), f" in 60 new starts: mean {statistics.mean(final):.2f}, worst {min(final):.2f}")
