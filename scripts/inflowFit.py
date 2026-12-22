import re, numpy as np
MYR, C, QC = 53/240, 3.91, 1.248
runs, cur = [], None
for line in open("inflowQ.clean"):
    if line.startswith("RUN"):
        cur = dict(name=line.split()[1], ton=float(re.search(r"t_on=([\d.]+)", line).group(1)), rows=[]); runs.append(cur)
    else:
        cur["rows"].append([float(v) for v in re.findall(r"=(-?[\d.]+)", line)])
res = []
for R in runs:
    n = R["name"]
    t, q, r, k, mg, ns = np.array(R["rows"]).T
    sel = (t > 0) & (ns == 0) & (q > QC)
    if sel.sum() < 2:
        print(f"{n[-48:]:48s} only {sel.sum()} snapshots with Q > Q_c"); continue
    b, a = np.polyfit(t[sel], 1 / q[sel], 1)
    kap = np.median(k[sel]) / MYR
    tt = np.linspace(0, 200, 400001)
    s = kap * np.sqrt(np.clip((QC * (a + b * tt)) ** 2 - 1, 0, None))
    g = np.concatenate([[0], np.cumsum(0.5 * (s[1:] + s[:-1]) * np.diff(tt))])
    tp, tc = tt[np.searchsorted(g, C)], (1 / QC - a) / b
    res.append((n, R["ton"], tp, tc, kap * tc))
    print(f"{n[-48:]:48s} n={sel.sum():2d} kappa={kap:.3f}/Myr t_c={tc:5.1f} kt_c={kap*tc:4.1f} meas={R['ton']:5.1f} pred={tp:5.1f} ratio={R['ton']/tp:.2f}")
lr = np.array([np.log10(m / p) for n, m, p, _, _ in res if "VR" not in n])
print("excluding VR: n=%d mean %.3f rms %.3f dex" % (len(lr), lr.mean(), np.sqrt((lr ** 2).mean())))
