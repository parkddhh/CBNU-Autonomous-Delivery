"""Offline regression for the opt-in prefilter."""
import math

import numpy as np

from collision_prefilter import PrefilteredLattice
from left_lattice import Config, LeftLattice, Obstacle


def main():
    rng = np.random.default_rng(121)
    reference = [(0., 0., 0.), (100., 0., 0.)]
    cases = 180
    for i in range(cases):
        cfg = Config(tracking_forward_m=2.178, tracking_left_m=-.125, speed_trial=bool(i % 2))
        original = LeftLattice(reference, cfg)
        faster = PrefilteredLattice(reference, cfg)
        x = np.linspace(0., 70., 1 if i == 0 else 100)
        y = np.sin(x / 12 + rng.uniform(-8, 8)) * rng.uniform(0, 9)
        samples = [(float(u), 0., [float(u), float(v), 0.]) for u, v in zip(x, y)]
        obstacles = [
            Obstacle(float(a), float(b), float(l), float(w), float(yaw), float(vx), float(vy))
            for a, b, l, w, yaw, vx, vy in rng.uniform(
                [-12,-25,.1,.1,-math.pi,-5,-5], [95,25,14,4,math.pi,5,5], (100, 7))
        ]
        speed = float(rng.uniform(0., 5/3.6))
        assert faster.collisions(samples, obstacles, speed) == original.collisions(samples, obstacles, speed)
    original = LeftLattice(reference, Config())
    faster = PrefilteredLattice(reference, Config())
    edge = (original.cfg.ego_width + 1.)/2 + original.cfg.margin
    samples = [(0., 0., [0., 0., 0.])]
    for offset in (-1e-10, 0., 1e-10):
        obstacles = [Obstacle(0., edge+offset, 1., 1.)]
        assert faster.collisions(samples, obstacles, 0.) == original.collisions(samples, obstacles, 0.)
    print(f"Identical collision stations in {cases + 3} test cases")


if __name__ == "__main__":
    main()
