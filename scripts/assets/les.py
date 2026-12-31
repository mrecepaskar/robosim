#!/usr/bin/env python3
"""Clouds out of moving air: a large eddy simulation of moist convection on the graphics card.

usage: les.py KIND [--out FOLDER] [--hours H] [--cells N]

Nobody draws these clouds. The sun heats the ground (or a cloud top cools by its radiation), moist air rises, cools, and water condenses where it is
saturated; that warms it, so it rises on, mixes with the dry air around it and evaporates at its edges. What is computed: the anelastic equations for the
wind on a staggered grid, periodic to the sides, the liquid water potential temperature and the whole water; condensation at once where the air is
saturated; the pressure exactly, by Fourier transforms to the sides and the eigenvectors of the vertical operator. The advection is upwind of fifth
order, whose own small diffusion stands for the eddies that the grid does not hold. Metres, seconds, kelvin, kg/kg.

Written for robosim after the published test cases BOMEX (Siebesma et al. 2003) and DYCOMS-II (Stevens et al. 2005). Needs PyTorch and a graphics card."""
import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F

G, CP, RD, LV, P00 = 9.81, 1005.0, 287.0, 2.5e6, 1e5

# z: heights of the sounding, th: potential temperature there, q: g/kg of water vapour there. heat, wet: fluxes from the ground, K m/s and kg/kg m/s.
# shear: m/s of wind at z. cool: W/m2 that the top of the cloud radiates away. rain: whether much water falls out.
# start: kelvin of disorder at the beginning.
# layer: a mixed layer far above the ground, from, to, and the height of the base of its cloud; its water follows from that.
CASES = {
    # A summer day over land: a mixed layer up to the base, a conditionally unstable layer, a lid.
    "cumulus_humilis": dict(dx=25, nx=512, nz=88, z=(0, 1000, 1250, 1500, 2200), th=(299, 299, 299.7, 304, 307), q=(12.2, 11.8, 10, 5, 3.5), heat=.07, wet=6e-5,
                            shear=((0, 0), (2600, 5)), start=.6, hours=.7),
    "cumulus_mediocris": dict(dx=30, nx=512, nz=128, z=(0, 1100, 1500, 2600, 3000, 3840), th=(299, 299, 300.2, 304.8, 312, 316), q=(12, 11.4, 9.3, 5.6, 3.0, 2.5), heat=.08, wet=6e-5,
                              shear=((0, 0), (3800, 8)), hours=0.55),
    "cumulus_radiatus": dict(dx=30, nx=512, nz=80, z=(0, 1000, 1300, 1700, 2400), th=(296, 296, 296.8, 301, 305), q=(10.3, 10.0, 8.3, 4.2, 2.5), heat=.08, wet=6e-5,
                             shear=((0, 0), (150, 9), (1000, 14), (2400, 18)), hours=0.75),
    "cumulus_congestus": dict(dx=50, nx=512, nz=128, z=(0, 900, 2000, 4500, 6400), th=(300, 300, 304, 315.5, 325), q=(14.5, 14, 10, 4.5, 2), heat=.1, wet=1e-4, rain=1e-3,
                              shear=((0, 0), (6400, 8)), patchy=.015, hours=.78),
    "cumulonimbus": dict(dx=100, nx=512, nz=128, dz=110, z=(0, 1000, 3000, 6000, 9000, 11200, 14100), th=(301, 301, 309.5, 322, 333.5, 342, 385), q=(15.5, 15, 8.5, 2.6, .35, .035, .004),
                         heat=.15, wet=1.5e-4, rain=1e-3, shear=((0, 0), (3000, 6), (11000, 24), (14100, 20)), hours=1.3),
    "stratocumulus": dict(dx=35, dz=14, nx=512, nz=88, z=(0, 830, 870, 1240), th=(289, 289, 292.5, 296), q=(9, 9, 5.5, 4), heat=.02, wet=5e-5, cool=75, warmed=22, hours=1.2),
    "stratocumulus_undulatus": dict(dx=35, dz=14, nx=512, nz=88, z=(0, 830, 850, 1240), th=(289, 289, 296, 298), q=(8.8, 8.8, 4, 3), heat=.02, wet=4e-5, cool=70, warmed=22,
                                    shear=((0, 0), (100, 8), (830, 14), (1240, 20)), hours=1.8),
    # Cold air over a warm sea, with showers: rings some 10 km wide.
    "stratocumulus_open": dict(dx=100, dz=30, nx=512, nz=80, z=(0, 1300, 1400, 2400), th=(281, 281, 287, 292), q=(5.2, 5.0, 1.5, 1), heat=.12, wet=7e-5, cool=50, warmed=10, rain=3e-4, hours=3.5),
    # Layers that no longer touch the ground: they cool at the top, are warmed from below, and fall into cells of their own size.
    "altocumulus": dict(dx=14, dz=9, nx=512, nz=96, bottom=3000, layer=(430, 690, 560), z=(0, 430, 690, 705, 864), th=(304.8, 307, 307, 310.5, 312), dry=.7, patchy=.008, cool=60, warmed=12, hours=.42),
    "altocumulus_floccus": dict(dx=18, dz=14, nx=512, nz=96, bottom=3000, layer=(300, 650, 540), z=(0, 300, 650, 950, 1350), th=(304.5, 306.8, 306.8, 308.6, 313), dry=.65, patchy=.012,
                                cool=60, warmed=30, hours=.42),
    "altocumulus_undulatus": dict(dx=14, dz=9, nx=512, nz=96, bottom=3000, layer=(430, 690, 560), z=(0, 430, 690, 705, 864), th=(304.8, 307, 307, 310.5, 312), dry=.7, patchy=.008, cool=60, warmed=12,
                                  shear=((0, 0), (400, 0), (720, 9), (864, 10)), hours=.6),
    "altocumulus_castellanus": dict(dx=25, dz=20, nx=512, nz=96, bottom=2800, layer=(300, 700, 560), z=(0, 300, 700, 1300, 1900), th=(304, 306.5, 306.5, 309.2, 315), dry=.75, patchy=.012,
                                    cool=50, warmed=60, shear=((0, 0), (1900, 5)), hours=.42),
}


def sat(t, p):
    """Water that air holds at most, kg/kg: over water, and below freezing more and more over ice."""
    c = t - 273.15
    w = 611.2 * torch.exp(17.62 * c / (243.12 + c))
    i = 611.2 * torch.exp(22.46 * c / (272.62 + c))
    share = ((c + 38) / 38).clamp(0, 1)
    e = w * share + i * (1 - share)
    return .622 * e / (p - .378 * e).clamp(min=1)


class Air:
    def __init__(self, case, n=None, seed=1):
        self.c, self.d = case, "cuda"
        self.dx = case["dx"]
        self.nx, self.nz = n or case["nx"], case["nz"]
        self.dz = case.get("dz", self.dx)
        nz, d = self.nz, self.d
        z = (np.arange(nz) + .5) * self.dz
        self.z = z
        th, q = np.interp(z, case["z"], case["th"]), np.interp(z, case["z"], case.get("q", [3] * len(case["z"]))) * 1e-3
        if "layer" in case:
            q[:] = .003
        # The pressure and density of air at rest.
        bottom = case.get("bottom", 0)
        p = np.zeros(nz)
        pi = (101500 / P00) ** (RD / CP) - G / CP * bottom / (th[0] * .99)
        for k in range(nz):
            pi -= G / CP * self.dz * (.5 if k == 0 else 1) / (th[k] * (1 + .61 * q[k]))
            p[k] = P00 * pi ** (CP / RD)
        if "layer" in case:
            def full(t, p):
                e = 611.2 * np.exp(17.62 * (t - 273.15) / (t - 30.03))
                return .622 * e / (p - .378 * e)
            t = th * (p / P00) ** (RD / CP)
            low, high, base = case["layer"]
            q = np.where((z >= low) & (z <= high), np.interp(base, z, full(t, p)), case["dry"] * full(t, p))
        self.pi = torch.tensor((p / P00) ** (RD / CP), dtype=torch.float32, device=d)[:, None, None]
        self.p = torch.tensor(p, dtype=torch.float32, device=d)[:, None, None]
        rho = p / (RD * th * (p / P00) ** (RD / CP) * (1 + .61 * q))
        face = np.concatenate([[1.5 * rho[0] - .5 * rho[1]], (rho[1:] + rho[:-1]) / 2, [1.5 * rho[-1] - .5 * rho[-2]]])
        self.rho, self.rhof = (torch.tensor(a, dtype=torch.float32, device=d)[:, None, None] for a in (rho, face))
        self.th0 = float(th.mean())
        g = torch.Generator(d).manual_seed(seed)
        shape = (nz, self.nx, self.nx)
        low = torch.tensor(np.exp(-z / case.get("stir", 400)), dtype=torch.float32, device=d)[:, None, None]
        if "stir_at" in case:
            low = torch.tensor(np.exp(-((z - case["stir_at"]) / case["stir"]) ** 2), dtype=torch.float32, device=d)[:, None, None]
        lift = lambda a: torch.tensor(a, dtype=torch.float32, device=d)[:, None, None].expand(shape).clone()
        self.th = lift(th) + case.get("start", .15) * low * torch.randn(shape, generator=g, device=d)
        self.q = lift(q) * (1 + .01 * low * torch.randn(shape, generator=g, device=d))
        # Moister and drier regions some kilometres wide, as the weather leaves them: clouds stand in groups.
        if case.get("patchy", .03):
            k = torch.fft.fftfreq(self.nx, 1 / self.nx, device=d)
            r = torch.hypot(k[None], k[:, None])
            w = torch.where((r >= 1) & (r <= 7), r.clamp(min=1) ** -1.2, 0 * r)
            f = torch.fft.ifft2(torch.fft.fft2(torch.randn((self.nx, self.nx), generator=g, device=d)) * w).real
            self.q *= 1 + case.get("patchy", .03) * (f / f.std())[None]
        u = np.interp(z, *zip(*case.get("shear", ((0, 0),))))
        self.goes = float(u.mean())  # the frame goes along
        self.u = lift(u - self.goes)
        self.v = torch.zeros(shape, device=d)
        self.w = torch.zeros((nz + 1, self.nx, self.nx), device=d)
        self.ub = self.u.mean((1, 2), keepdim=True).clone()
        # Pressure: div(rho grad p') = right side. The vertical part is made symmetric with sqrt(rho).
        s = np.sqrt(rho)
        m = np.zeros((nz, nz))
        for k in range(nz):
            for j in (k - 1, k + 1):
                if 0 <= j < nz:
                    f_ = face[max(j, k)] / self.dz ** 2
                    m[k, k] -= f_ / rho[k]
                    m[k, j] += f_ / (s[k] * s[j])
        lam, vec = np.linalg.eigh(m)
        t = lambda a: torch.tensor(a, dtype=torch.float32, device=d)
        self.to, self.back = t(vec.T / s[None]), t(vec / s[:, None])
        k = 2 * np.pi * np.fft.fftfreq(self.nx, self.dx)
        kk = (2 - 2 * np.cos(k * self.dx)) / self.dx ** 2
        kr = kk[: self.nx // 2 + 1]
        den = lam[:, None, None] - (kk[:, None] + kr[None])[None]
        den[np.abs(den) < 1e-12] = np.inf
        self.den = t(1 / den)
        damp = np.clip((z - .85 * z[-1]) / (.15 * z[-1]), 0, 1) ** 2 / 60
        self.damp = t(damp)[:, None, None]
        self.dampf = t(np.concatenate([[0], damp]))[:, None, None]
        self.time = 0.

    @staticmethod
    def side(f, dim):
        """Values of f three cells beyond each side: periodic along x and y, those of the edge along z."""
        if dim == 0:
            return torch.cat([f[:1]] * 3 + [f] + [f[-1:]] * 3, 0)
        n = f.shape[dim]
        return torch.cat([f.narrow(dim, n - 3, 3), f, f.narrow(dim, 0, 3)], dim)

    def flux(self, f, vel, dim, weno):
        """f carried through the lower faces of its cells; along z also through the uppermost."""
        e = self.side(f, dim)
        n = f.shape[dim] + (dim == 0)
        a, b, c, d, g, h = (e.narrow(dim, i, n) for i in range(6))  # c | d is the face
        def one(a, b, c, d, g):
            if not weno:
                return (2 * a - 13 * b + 47 * c + 27 * d - 3 * g) / 60
            p0, p1, p2 = (2 * a - 7 * b + 11 * c) / 6, (-b + 5 * c + 2 * d) / 6, (2 * c + 5 * d - g) / 6
            s0 = 13 / 12 * (a - 2 * b + c) ** 2 + .25 * (a - 4 * b + 3 * c) ** 2
            s1 = 13 / 12 * (b - 2 * c + d) ** 2 + .25 * (b - d) ** 2
            s2 = 13 / 12 * (c - 2 * d + g) ** 2 + .25 * (3 * c - 4 * d + g) ** 2
            w0, w1, w2 = .1 / (s0 + weno) ** 2, .6 / (s1 + weno) ** 2, .3 / (s2 + weno) ** 2
            return (w0 * p0 + w1 * p1 + w2 * p2) / (w0 + w1 + w2)
        return torch.where(vel > 0, one(a, b, c, d, g), one(h, g, d, c, b)) * vel

    def carried(self, f, u, v, w, rho, weno=0):
        """-div(rho u f) / rho."""
        out = torch.zeros_like(f)
        for vel, dim, step in ((u, 2, self.dx), (v, 1, self.dx)):
            q = self.flux(f, vel, dim, weno)
            out -= (torch.roll(q, -1, dim) - q) / step
        q = self.flux(f, w, 0, weno)  # w times the density at the face already
        return out - (q[1:] - q[:-1]) / (self.dz * rho)

    def water(self, th=None, q=None):
        """Condensed water, and the temperature."""
        th, q = self.th if th is None else th, self.q if q is None else q
        tl = th * self.pi
        l = torch.zeros_like(q)
        for _ in range(4):
            t = tl + LV / CP * l
            qs = sat(t, self.p)
            l = (l + (q - l - qs) / (1 + LV * LV * qs / (CP * 461.5 * t * t))).clamp(min=0)
        return l, tl + LV / CP * l

    def slopes(self, u, v, w, th, q):
        c = self.c
        l, t = self.water(th, q)
        thv = t / self.pi * (1 + .61 * (q - l) - l)
        b = G * (thv - thv.mean((1, 2), keepdim=True)) / self.th0
        rw = w * self.rhof
        ro = lambda a, dim: torch.roll(a, 1, dim)
        du = self.carried(u, (u + ro(u, 2)) / 2, (v + ro(v, 2)) / 2, (rw + ro(rw, 2)) / 2, self.rho)
        dv = self.carried(v, (u + ro(u, 1)) / 2, (v + ro(v, 1)) / 2, (rw + ro(rw, 1)) / 2, self.rho)
        dw = torch.zeros_like(w)
        i = w[1:-1]
        ii = self.carried(i, (u[1:] + u[:-1]) / 2, (v[1:] + v[:-1]) / 2, (rw[1:] + rw[:-1]) / 2, self.rhof[1:-1])
        dw[1:-1] = ii + (b[1:] + b[:-1]) / 2 - i * self.dampf[1:-1]
        dth = self.carried(th, u, v, rw, self.rho, 1e-3)
        dq = self.carried(q, u, v, rw, self.rho, 1e-10)
        # The ground: heat, water, drag. A slow pull back to the wind of the weather.
        first = c.get("warm", 150)
        share = torch.tensor(np.exp(-self.z / first), dtype=torch.float32, device=self.d)[:, None, None]
        share = share / (share * self.rho).sum() * self.rho[0] / self.dz
        dth += c.get("heat", 0) * share
        dq += c.get("wet", 0) * share
        if c.get("heat"):
            speed = torch.sqrt((u[0] + self.goes) ** 2 + v[0] ** 2 + .5)
            du[0] -= 4e-3 * speed * (u[0] + self.goes) / self.dz
            dv[0] -= 4e-3 * speed * v[0] / self.dz
        mean = u.mean((1, 2), keepdim=True)
        du -= (mean - self.ub) / 1800
        dth -= (th - th.mean((1, 2), keepdim=True)) * self.damp
        if c.get("cool"):
            path = torch.flip(torch.cumsum(torch.flip(l * self.rho * self.dz, [0]), 0), [0])
            up = torch.cat([path, 0 * path[:1]])
            f = c["cool"] * torch.exp(-85 * up) + c.get("warmed", 0) * torch.exp(-85 * (path[:1] - up))
            dth -= (f[1:] - f[:-1]) / (self.dz * self.rho * CP)
        if c.get("rain"):
            falls = 1.5e-3 * (l - c["rain"]).clamp(min=0)
            dq -= falls
            dth += LV / (CP * self.pi) * falls
        if c.get("rise"):  # the air is lifted as a whole
            zf = torch.tensor(np.exp(-((self.z - c["rise"][1]) / c["rise"][2]) ** 2), dtype=torch.float32, device=self.d)[:, None, None] * c["rise"][0]
            for f, df in ((th, dth), (q, dq)):
                m = f.mean((1, 2), keepdim=True)
                g = torch.zeros_like(m)
                g[1:] = (m[1:] - m[:-1]) / self.dz
                df -= zf * g
        return du, dv, dw, dth, dq

    def press(self, u, v, w):
        """Takes away what would pile up air."""
        rw = w * self.rhof
        div = self.rho * ((torch.roll(u, -1, 2) - u + torch.roll(v, -1, 1) - v) / self.dx) + (rw[1:] - rw[:-1]) / self.dz
        h = torch.fft.rfft2(div)
        h = torch.view_as_complex(torch.einsum("ab,bcde->acde", self.to, torch.view_as_real(h)).contiguous()) * self.den
        p = torch.fft.irfft2(torch.view_as_complex(torch.einsum("ab,bcde->acde", self.back, torch.view_as_real(h)).contiguous()), s=u.shape[1:])
        u = u - (p - torch.roll(p, 1, 2)) / self.dx
        v = v - (p - torch.roll(p, 1, 1)) / self.dx
        w = w.clone()
        w[1:-1] -= (p[1:] - p[:-1]) / self.dz
        return u, v, w

    def step(self):
        fast = max(float(self.u.abs().max() + self.v.abs().max()) / self.dx + float(self.w.abs().max()) / self.dz, 1e-3)
        dt = min(1.2 / fast, self.c.get("dt", 8))
        old = now = (self.u, self.v, self.w, self.th, self.q)
        for a in (1 / 3, 1 / 2, 1):  # Runge and Kutta, three stages (Wicker and Skamarock)
            s = self.slopes(*now)
            now = tuple(o + a * dt * d for o, d in zip(old, s))
            now = (*self.press(*now[:3]), *now[3:])
        self.u, self.v, self.w, self.th, self.q = now
        self.time += dt
        return dt


def excess(air):
    """Condensed water where there is a cloud; elsewhere, below 0, how much water is missing for one. g/kg."""
    l, t = air.water()
    qs = sat(t, air.p)
    return (torch.where(l > 1e-7, l, (air.q - qs) / (1 + LV * LV * qs / (CP * 461.5 * t * t))) * 1e3)


if __name__ == "__main__":
    ask = argparse.ArgumentParser()
    ask.add_argument("kind", choices=CASES)
    ask.add_argument("--out", default="build/les")
    ask.add_argument("--hours", type=float)
    ask.add_argument("--cells", type=int)
    want = ask.parse_args()
    case = CASES[want.kind]
    out = Path(want.out)
    out.mkdir(parents=True, exist_ok=True)
    began, steps = time.time(), 0
    Air.carried, Air.water = torch.compile(Air.carried, dynamic=False), torch.compile(Air.water)  # eight times as fast
    with torch.no_grad():
        air = Air(case, want.cells)
        end, told = (want.hours or case["hours"]) * 3600, 0
        while air.time < end:
            air.step()
            steps += 1
            if air.time - told >= 300 or air.time >= end:
                told = air.time
                l, _ = air.water()
                lwp = (l * air.rho).sum(0) * air.dz * 1e3
                levels = (l > 1e-5).any(2).any(1).nonzero()
                span = (int(levels.min()) * air.dz, int(levels.max() + 1) * air.dz) if len(levels) else (0, 0)
                print(f"{want.kind} {air.time / 60:5.0f} min  {steps} steps {time.time() - began:4.0f} s  w {float(air.w.max()):.1f} m/s  cover {float((lwp > 5).float().mean()):.2f}"
                      f"  from {span[0]:.0f} to {span[1]:.0f} m  most {float(l.max()) * 1e3:.2f} g/kg", flush=True)
                if not math.isfinite(float(air.w.max())):
                    sys.exit("les: it broke")
                if air.time > (850 if "bottom" not in case else 500):  # clouds.py takes the moment with the best clouds
                    np.savez(out / f"{want.kind}_{air.time / 60:.0f}.npz", s=excess(air).half().cpu().numpy(), dx=air.dx, dz=air.dz, bottom=case.get("bottom", 0), rho=air.rho.cpu().numpy().ravel())
