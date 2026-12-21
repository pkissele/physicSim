import sys

import numpy as np

from process import GAS_MASS, read_folder

# initial disk, as in randDisk and setOrbitalVel
R_IN, R_OUT = 0.3, 12.0
SOFT = 0.05


def disk_sigma(r, gas_mass=GAS_MASS, taper=0.0, scale=0.0):
    # randDisk draws r = R_IN + (R_OUT - R_IN) sqrt(u), so sigma rises as (r - R_IN) / r, times a gaussian past R_OUT with DISK_TAPER
    shape = lambda x: (x - R_IN) / x * np.exp(-np.clip((x - R_OUT) / max(taper, 1e-9), 0, None) ** 2) * (x <= R_OUT + 3 * taper) * (np.exp(-(x - R_IN) / scale) if scale > 0 else 1.0)
    x = np.linspace(R_IN, R_OUT + 3 * taper, 4000)
    # np.trapz on older numpy
    trap = getattr(np, "trapezoid", None) or np.trapz
    return gas_mass * shape(r) / trap(2 * np.pi * x * shape(x), x)


def disk_gravity(rr, gas_mass=GAS_MASS, taper=0.0, scale=0.0, n=1500):
    # inward in-plane force of the initial disk, 3D force law, by quadrature
    ra = np.linspace(R_IN, R_OUT + 3 * taper, n)
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    RA, TH = np.meshgrid(ra, th)
    dm = disk_sigma(RA, gas_mass, taper, scale) * RA * (ra[1] - ra[0]) * (th[1] - th[0])
    X, Y = RA * np.cos(TH), RA * np.sin(TH)
    return -np.array([np.sum(dm * (X - r) / ((X - r) ** 2 + Y ** 2 + SOFT ** 2) ** 1.5) for r in rr])


def unstable_fraction(mus, cs2, gas_mass=GAS_MASS, taper=0.0, scale=0.0):
    # gas inside the first radius where Q drops below 1 is held stable by the shear of the black hole
    rr = np.linspace(R_IN + 0.05, R_OUT + 3 * taper - 0.5, 400)
    sigma = disk_sigma(rr, gas_mass, taper, scale)
    gd = disk_gravity(rr, gas_mass, taper, scale)
    r_s, frac, q_min = [], [], []
    for mu in mus:
        om2 = (mu * gas_mass / rr ** 2 + gd) / rr
        kappa = np.sqrt(np.clip(np.gradient(rr ** 4 * om2, rr) / rr ** 3, 0, None))
        q = np.sqrt(cs2) * kappa / (np.pi * sigma)
        q_min.append(q.min())
        if q[0] <= 1:
            r = R_IN
        elif np.any(q < 1):
            r = rr[np.argmax(q < 1)]
        else:
            r = R_OUT
        r_s.append(r)
        frac.append(1 - ((r - R_IN) / (R_OUT - R_IN)) ** 2)
    return np.array(r_s), np.array(frac), np.array(q_min)


def read_snapshot(path):
    # N, time, then px py vx vy mass h as float arrays and diffuse as bytes
    raw = open(path, "rb").read()
    n = np.frombuffer(raw[:4], np.int32)[0]
    t = np.frombuffer(raw[4:12], np.float64)[0]
    px, py, vx, vy, m, h = np.frombuffer(raw[12:12 + 24 * n], np.float32).reshape(6, n)
    diffuse = np.frombuffer(raw[12 + 24 * n:12 + 25 * n], np.uint8)
    return t, px, py, vx, vy, m, h, diffuse


def snapshot_q(path, cs2, edges=np.linspace(R_IN, R_OUT, 25)):
    # Q(r) of the gas, sound speed plus radial velocity dispersion, kappa from the mean rotation
    t, px, py, vx, vy, m, h, diffuse = read_snapshot(path)
    bh = (diffuse == 0) & (h == 0) & (m > 0)
    x, y = px - px[bh][0], py - py[bh][0]
    u, v = vx - vx[bh][0], vy - vy[bh][0]
    r = np.maximum(np.hypot(x, y), 1e-12)
    vr, vphi = (x * u + y * v) / r, (x * v - y * u) / r
    gas = (diffuse == 1) & (m > 0)
    mid = 0.5 * (edges[1:] + edges[:-1])
    area = np.pi * (edges[1:] ** 2 - edges[:-1] ** 2)
    k = np.digitize(r[gas], edges) - 1
    ok = (k >= 0) & (k < len(mid))
    w = m[gas][ok]
    sigma = np.bincount(k[ok], w, len(mid)) / area
    mass = np.maximum(np.bincount(k[ok], w, len(mid)), 1e-30)
    vphi_m = np.bincount(k[ok], w * vphi[gas][ok], len(mid)) / mass
    vr_m = np.bincount(k[ok], w * vr[gas][ok], len(mid)) / mass
    disp2 = np.bincount(k[ok], w * vr[gas][ok] ** 2, len(mid)) / mass - vr_m ** 2
    om2 = (vphi_m / mid) ** 2
    kappa = np.sqrt(np.clip(np.gradient(mid ** 4 * om2, mid) / mid ** 3, 0, None))
    q = np.sqrt(cs2 + np.clip(disp2, 0, None)) * kappa / (np.pi * np.maximum(sigma, 1e-30))
    return t, mid, sigma, q


def growth(paths, cs2, r_lo, r_hi, n_phi=64):
    # rms of the gas surface density contrast in an annulus against time
    t_all, amp = [], []
    for path in paths:
        t, px, py, vx, vy, m, h, diffuse = read_snapshot(path)
        bh = (diffuse == 0) & (h == 0) & (m > 0)
        x, y = px - px[bh][0], py - py[bh][0]
        gas = (diffuse == 1) & (m > 0)
        r, phi = np.hypot(x, y)[gas], np.arctan2(y, x)[gas]
        edges = np.linspace(r_lo, r_hi, 9)
        sig, _, _ = np.histogram2d(r, phi, [edges, np.linspace(-np.pi, np.pi, n_phi + 1)], weights=m[gas])
        sig = sig / sig.mean(axis=1, keepdims=True) - 1
        t_all.append(t)
        amp.append(np.sqrt(np.mean(sig ** 2)))
    return np.array(t_all), np.array(amp)


def growth_rate(mus, cs2, r, gas_mass=GAS_MASS):
    # fastest axisymmetric growth rate of the initial disk at radius r, (pi G Sigma / c_s)^2 - kappa^2
    rr = np.linspace(R_IN + 0.05, R_OUT - 0.5, 400)
    sigma = disk_sigma(r, gas_mass)
    gd = disk_gravity(rr, gas_mass)
    rates = []
    for mu in mus:
        om2 = (mu * gas_mass / rr ** 2 + gd) / rr
        kappa2 = np.interp(r, rr, np.gradient(rr ** 4 * om2, rr) / rr ** 3)
        rates.append(np.sqrt(max((np.pi * sigma) ** 2 / cs2 - kappa2, 0.0)))
    return np.array(rates)


def q_min_history(paths, cs2):
    # minimum Q(r) of the gas and gas mass against time, bins with too little gas left out
    t_all, q_all, m_all = [], [], []
    for path in paths:
        t, mid, sigma, q = snapshot_q(path, cs2)
        ok = sigma > 0.05 * sigma.max()
        _, px, py, vx, vy, m, h, diffuse = read_snapshot(path)
        t_all.append(t)
        q_all.append(q[ok].min())
        m_all.append(m[(diffuse == 1) & (m > 0)].sum())
    return np.array(t_all), np.array(q_all), np.array(m_all)


def star_radii(path):
    # formation time, radius from the black hole and mass of every star
    rows = np.loadtxt(path, ndmin=2)
    return rows[:, 0], rows[:, 1], rows[:, 2]


def main():
    cs2 = float(sys.argv[1]) if len(sys.argv) > 1 else 0.006
    folder = sys.argv[2] if len(sys.argv) > 2 else None
    mus = np.array([0.01, 0.0178, 0.0316, 0.0562, 0.1, 0.178, 0.316, 0.562, 1, 1.78, 3.16, 5.62, 10])
    measured = {}
    if folder:
        for mass, seeds in read_folder(folder).items():
            n = min(len(s) for s in seeds.values())
            measured[mass / GAS_MASS] = np.mean([s[n - 1, 2] / GAS_MASS for s in seeds.values()])
        mus = np.array(sorted(measured))
    r_s, frac, q_min = unstable_fraction(mus, cs2)
    ref = measured[mus[0]] if measured else 1.0
    print(f"cs^2 = {cs2}, predicted unstable fraction normalized to mu = {mus[0]}, no star ever forms above Q_min ~ 1.12")
    for mu, r, f, qm in zip(mus, r_s, frac, q_min):
        line = f"mu={mu:7.4f}  r_s={r:5.2f}  Q_min={qm:.2f}  predicted={f / frac[0]:.3f}"
        if measured:
            line += f"  measured={measured[mu] / ref:.3f}"
        print(line)


if __name__ == "__main__":
    main()
