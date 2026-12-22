import glob, os, re, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from toomre import read_snapshot, snapshot_q

CS2, C, QC, MYR = 0.006, 3.91, 1.248, 53 / 240
EDGES = np.linspace(0.3, 12.0, 48)

def measure(path):
    # Q_min of bins holding gas, its radius and kappa there, and the gas mass
    t, mid, sigma, q = snapshot_q(path, CS2, EDGES)
    ok = sigma > 0.05 * sigma.max()
    i = np.flatnonzero(ok)[np.argmin(q[ok])]
    _, px, py, vx, vy, m, h, diffuse = read_snapshot(path)
    bh = (diffuse == 0) & (h == 0) & (m > 0)
    gas = (diffuse == 1) & (m > 0)
    x, y = px - px[bh][0], py - py[bh][0]
    u, v = vx - vx[bh][0], vy - vy[bh][0]
    r = np.maximum(np.hypot(x, y), 1e-12)
    vphi = (x * v - y * u) / r
    k = np.digitize(r[gas], EDGES) - 1
    good = (k >= 0) & (k < len(mid))
    w = m[gas][good]
    mass = np.maximum(np.bincount(k[good], w, len(mid)), 1e-30)
    om2 = (np.bincount(k[good], w * vphi[gas][good], len(mid)) / mass / mid) ** 2
    kappa = np.sqrt(np.clip(np.gradient(mid ** 4 * om2, mid) / mid ** 3, 0, None))
    return t, q[i], mid[i], kappa[i], m[gas].sum(), np.count_nonzero((diffuse == 0) & (m > 0)) - 1


for run in sorted(glob.glob(f"{sys.argv[1]}/inflow*_N80000/**/counter*.txt", recursive=True)):
    out = os.path.dirname(run)
    c = np.loadtxt(run)
    on = c[c[:, 1] > 0, 0]
    t_on = on[0] if len(on) else np.nan
    snaps = sorted(glob.glob(f"{out}/snap/*.bin"), key=lambda p: int(p.rsplit("_", 1)[1][:-4]))
    rows = np.array([measure(p) for p in snaps])
    t, q, rq, kap, mg, nstar = rows.T
    pre = (t <= t_on) & (t > 0) & (nstar == 0)
    # predicted onset: integrate s = kappa sqrt((Qc/Q)^2 - 1) over Q(t) interpolated in log between snapshots
    tt = np.linspace(0, t[-1], 20001)
    qt = np.exp(np.interp(tt, t[t > 0], np.log(q[t > 0])))
    kt = np.interp(tt, t[t > 0], kap[t > 0])
    s = kt * np.sqrt(np.clip((QC / qt) ** 2 - 1, 0, None))
    grow = np.concatenate([[0], np.cumsum(0.5 * (s[1:] + s[:-1]) * np.diff(tt))])
    k = np.searchsorted(grow, C)
    t_pred = tt[k] if k < len(tt) else np.nan
    t_cross = tt[np.argmax(qt < QC)] if (qt < QC).any() else np.nan
    name = out.split("runs/")[1].replace("/output", "").replace("/work", "")
    print(f"RUN {name} t_on={t_on * MYR:.2f} t_pred={t_pred * MYR:.2f} t_c={t_cross * MYR:.2f} nsnap_pre={pre.sum()} kappa_on={np.interp(t_on, t, kap):.4f}")
    for row in rows:
        print("  t=%.2f Myr Q=%.3f r=%.2f kappa=%.4f Mgas=%.4f nstar=%d" % (row[0] * MYR, row[1], row[2], row[3], row[4], row[5]))
