import functools
import glob
import os
import re
import sys

import matplotlib.pyplot as plt
import numpy as np

GAS_MASS = 1.5
MYR_PER_UNIT = 0.2223
R_IN, R_OUT = 0.3, 12.0
PC_PER_UNIT = 3.33


@functools.cache
def disk_profile(taper=0.0, scale=0.0, n=600):
    # surface density and disk gravity of the initial disc, independent of mu and cs2 so computed once per shape
    # randDisk draws r = R_IN + (R_OUT - R_IN) sqrt(u), so sigma rises as (r - R_IN) / r, gaussian past R_OUT with a taper
    shape = lambda r: (r - R_IN) / r * np.exp(-np.clip((r - R_OUT) / max(taper, 1e-9), 0, None) ** 2) * (r <= R_OUT + 3 * taper) * (np.exp(-(r - R_IN) / scale) if scale > 0 else 1.0)
    x = np.linspace(R_IN, R_OUT + 3 * taper, 4000)
    norm = np.trapezoid(2 * np.pi * x * shape(x), x)
    sigma = lambda r: GAS_MASS * shape(r) / norm
    rr = np.linspace(R_IN + 0.05, R_OUT + 3 * taper - 0.5, 400)
    ra = np.linspace(R_IN, R_OUT + 3 * taper, n)
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    RA, TH = np.meshgrid(ra, th)
    dm = sigma(RA) * RA * (ra[1] - ra[0]) * (th[1] - th[0])
    X, Y = RA * np.cos(TH), RA * np.sin(TH)
    gd = -np.array([np.sum(dm * (X - r) / ((X - r) ** 2 + Y ** 2 + 0.05 ** 2) ** 1.5) for r in rr])
    return rr, sigma(rr), gd


def disk_q_min(mu, cs2, taper=0.0, halo_v=0.0, n=600, kappa_at_min=False, scale=0.0):
    # minimum Toomre Q of the initial disc, black hole, disk and halo gravity
    rr, sigma, gd = disk_profile(taper, scale, n)
    om2 = (mu * GAS_MASS / rr ** 2 + gd) / rr + halo_v ** 2 / (rr ** 2 + 1.0)
    kappa = np.sqrt(np.clip(np.gradient(rr ** 4 * om2, rr) / rr ** 3, 0, None))
    q = np.sqrt(cs2) * kappa / (np.pi * sigma)
    return (q.min(), kappa[q.argmin()]) if kappa_at_min else q.min()


def sf_logs(folder):
    # star formation logs keyed by mu and seed, including runs stopped by the time limit
    runs = {}
    for f in glob.glob(f"{folder}/output/sf/sf*.txt") + glob.glob(f"{folder}/work/*/output/sf/sf*.txt"):
        m = re.search(r"sfM([\d.]+)_s(\d+)_", f)
        rows = np.loadtxt(f, ndmin=2) if open(f).read().strip() else np.zeros((0, 3))
        runs[(round(float(m.group(1)) / GAS_MASS, 3), int(m.group(2)))] = rows
    return runs


def last_time(folder, mu, seed):
    f = glob.glob(f"{folder}/output/counterM*_s{seed}_*.txt") + glob.glob(f"{folder}/work/*/output/counterM*_s{seed}_*.txt")
    f = [x for x in f if abs(float(re.search(r"counterM([\d.]+)_s", x).group(1)) / GAS_MASS - mu) < 1e-3]
    return np.loadtxt(f[0], ndmin=2)[-1, 0]


runs = sys.argv[1]
plt.rcParams.update({"font.size": 8, "axes.labelsize": 9, "xtick.labelsize": 8, "ytick.labelsize": 8, "font.family": "serif", "font.serif": ["STIXGeneral"],
                     "mathtext.fontset": "stix", "pdf.fonttype": 42, "axes.formatter.use_mathtext": True, "axes.unicode_minus": False,
                     "axes.linewidth": 0.7, "xtick.direction": "in", "ytick.direction": "in", "xtick.top": True, "ytick.right": True,
                     "xtick.major.width": 0.7, "ytick.major.width": 0.7, "xtick.minor.width": 0.5, "ytick.minor.width": 0.5,
                     "legend.frameon": False, "savefig.bbox": "tight", "savefig.pad_inches": 0.02, "xtick.minor.visible": True, "ytick.minor.visible": True, "legend.fontsize": 7, "legend.handlelength": 1.5})

# SFE and time of the first star at 18 Myr against mu, means over seeds with standard errors
from scipy.optimize import curve_fit
sweep = {}
for path in glob.glob(f"{runs}/mu_N400000/output/counter*.txt"):
    mu = round(float(re.search(r"M([\d.]+)_s", path).group(1)) / GAS_MASS, 4)
    c = np.loadtxt(path)
    sweep.setdefault(mu, []).append((c[-1, 2] / GAS_MASS, c[np.argmax(c[:, 1] > 0), 0] * MYR_PER_UNIT))
mus = np.array(sorted(sweep))
vals = [np.array(sweep[m]) for m in mus]
sem = lambda v: v.std(ddof=1) / np.sqrt(len(v))
sfe, sfe_err = np.array([v[:, 0].mean() for v in vals]), np.array([sem(v[:, 0]) for v in vals])
fig, (ax_s, ax_t) = plt.subplots(2, 1, figsize=(3.4, 4.0), sharex=True)
ax_s.errorbar(mus, sfe, yerr=sfe_err, fmt="o", color="k", ms=3.5, capsize=0, lw=0.8, label="18 Myr")
final = [(mu, np.cumsum(rows[:, 2])[-1] / GAS_MASS if len(rows) else 0.0) for name in ["long_N400000", "long2_N400000"] for (mu, seed), rows in sf_logs(f"{runs}/{name}").items()]
ax_s.plot(*np.array(final).T, "o", ms=4, mfc="none", mec="k", mew=0.8, label="107 Myr")
ax_s.set_ylim(0, 1.0)
ax_s.set_ylabel("SFE")
ax_s.legend(loc="lower left")
ax_t.errorbar(mus, [v[:, 1].mean() for v in vals], yerr=[sem(v[:, 1]) for v in vals], fmt="o", color="k", ms=3.5, capsize=0, lw=0.8)
ax_t.set_ylabel(r"$t_{\rm star}$ (Myr)")
ax_t.set_xlabel(r"$\mu = M_{\rm BH}/M_{\rm gas}$")
for ax in (ax_s, ax_t):
    ax.set_xscale("log")
fig.tight_layout()
fig.savefig("sfeMu.pdf")

# SFE against time, fiducial gas, seed mean and range with delayed-growth fits, and the fitted start and conversion times
from scipy.optimize import curve_fit
logs, ends = {}, {}
for name in ["long_N400000", "long2_N400000", "highmu_long_N400000"]:
    for key, rows in sf_logs(f"{runs}/{name}").items():
        logs[key], ends[key] = rows, last_time(f"{runs}/{name}", *key)
growth_law = lambda t, a, t0, tau, n: a * (1 - np.exp(-(np.clip(t - t0, 0, None) / tau) ** n))
t_grid = np.linspace(0, 107, 500)
mus_shown = [0.01, 3.16, 10.0, 13.3, 17.8]
colors = dict(zip(mus_shown, plt.cm.viridis([0.0, 0.38, 0.6, 0.8, 0.9])))
fig, (ax, ax_f) = plt.subplots(2, 1, figsize=(3.4, 4.3), gridspec_kw={"height_ratios": [3, 2]})
fits = {}
for (mu, seed), rows in sorted(logs.items()):
    if len(rows):
        t, m = rows[:, 0] * MYR_PER_UNIT, np.cumsum(rows[:, 2]) / GAS_MASS
        fits[(mu, seed)] = curve_fit(growth_law, t, m, p0=[m[-1], t[0], 10, 1.5], bounds=([0, 0, 0.5, 0.5], [1.2, 80, 100, 5]), maxfev=20000)[0]
for mu in mus_shown:
    curves = []
    for (u, seed), rows in logs.items():
        if u == mu and len(rows):
            curves.append(np.interp(t_grid, rows[:, 0] * MYR_PER_UNIT, np.cumsum(rows[:, 2]) / GAS_MASS, left=0))
    if not curves:
        ax.plot(t_grid, 0 * t_grid, color=colors[mu], lw=1.2)
        continue
    curves = np.array(curves)
    ax.fill_between(t_grid, curves.min(0), curves.max(0), color=colors[mu], alpha=0.25, lw=0)
    ax.plot(t_grid, curves.mean(0), color=colors[mu], lw=1.2)
    y, side = {0.01: (0.55, -1), 3.16: (0.45, 1), 10.0: (0.25, 1), 13.3: (0.4, -1)}[mu]
    k = np.argmax(curves.mean(0) > y)
    ax.text(t_grid[k] + 1.8 * side, y, rf"${mu:g}$", ha="left" if side > 0 else "right", va="center", color=colors[mu], fontsize=8)
ax.axvline(80 * MYR_PER_UNIT, ls=":", color="0.5", lw=0.8)
ax.set_xlabel("Time (Myr)")
ax.set_ylabel("SFE")
ax.set_xlim(0, 107)
ax.set_ylim(0, 1)
fit_mus = sorted({mu for mu, _ in fits})
for (mu, seed), (a, t0, tau, n) in fits.items():
    x = fit_mus.index(mu) + 0.08 * (seed - 2)
    ax_f.scatter(x - 0.12, t0, s=14, color="k", zorder=3, label=r"$t_0$, start" if (mu, seed) == min(fits) else None)
    ax_f.scatter(x + 0.12, tau, s=14, facecolors="none", edgecolors="k", lw=0.8, zorder=3, label=r"$\tau$, conversion time" if (mu, seed) == min(fits) else None)
ax_f.set_xticks(range(len(fit_mus)), [f"{m:g}" for m in fit_mus])
ax_f.set_xticks([], minor=True)
ax_f.set_xlim(-0.6, len(fit_mus) - 0.4)
ax_f.set_xlabel(r"$\mu$")
ax_f.set_ylabel("Time (Myr)")
ax_f.set_ylim(0, 38)
ax_f.legend(loc="upper left", borderaxespad=0.3)
fig.tight_layout(h_pad=0.6)
fig.savefig("sfeTime.pdf")
print("fits", {k: np.round(v, 2).tolist() for k, v in sorted(fits.items())})

# outcome against the minimum Toomre Q of the initial disc
sets = [("long_N400000", 0.006), ("long2_N400000", 0.006), ("highmu_long_N400000", 0.006), ("cut_N800000", 0.006),
        ("cut2_N800000", 0.006), ("cs0.012_cut_N400000", 0.012), ("cs0.012_long_N400000", 0.012),
        ("cs0.012_N400000", 0.012), ("cs0.003_N800000", 0.003), ("cs0.003_highmu_N800000", 0.003),
        ("band_N400000", 0.006), ("bandwarm_N400000", 0.012), ("conv_N1600000", 0.006)]
style = {0.003: ("#3b6fb6", "cold"), 0.006: ("#3a9a5b", "fiducial"), 0.012: ("#d08a1e", "warm")}
def outcome(ax, groups):
    # one marker per group and Q_min: filled if every seed formed stars, open if none did, half-filled if mixed
    for y, (label, color, sweeps) in enumerate(groups):
        runs_by_q = {}
        for name, cs2, kw in sweeps:
            for (mu, seed), rows in sf_logs(f"{runs}/{name}").items():
                runs_by_q.setdefault(round(disk_q_min(mu, cs2, **kw), 3), []).append(len(rows) > 0)
        # markers closer than about one width alternate above and below the row
        qs = sorted(runs_by_q)
        dys, k = [], 0
        for i, q in enumerate(qs):
            close = (i and q - qs[i - 1] < 0.035) or (i + 1 < len(qs) and qs[i + 1] - q < 0.035)
            k = k + 1 if close and i and q - qs[i - 1] < 0.035 else 0
            dys.append((0.17 if k % 2 == 0 else -0.17) if close else 0.0)
        for q, dy in zip(qs, dys):
            formed = runs_by_q[q]
            fill = "full" if all(formed) else "none" if not any(formed) else "bottom"
            ax.plot(q, y + dy, "o", ms=4.5, mew=0.9, color=color, mec=color, fillstyle=fill, mfc=color if fill != "none" else "none", markerfacecoloralt="white")
        if y:
            ax.axhline(y - 0.5, color="0.88", lw=0.6, zorder=0)
    ax.axvline(1.248, color="k", lw=0.6, ls=":", zorder=1)
    ax.axvspan(1.07, 1.26, color="0.9", lw=0, zorder=0)
    ax.set_yticks(range(len(groups)), [g[0] for g in groups])
    ax.set_ylim(-0.6, len(groups) - 0.4)
    ax.tick_params(axis="y", which="both", left=False, right=False)


fid = [(n, 0.006, {}) for n, c in sets if c == 0.006]
fig, (ax_a, ax_b) = plt.subplots(2, 1, figsize=(3.4, 3.3), sharex=True, gridspec_kw={"height_ratios": [3, 4]})
outcome(ax_a, [("cold\n" + r"$\mu_{\rm c} \approx 40$", style[0.003][0], [(n, 0.003, {}) for n, c in sets if c == 0.003]),
               ("fiducial\n" + r"$\mu_{\rm c} \approx 15$", style[0.006][0], fid),
               ("warm\n" + r"$\mu_{\rm c} \approx 3$", style[0.012][0], [(n, 0.012, {}) for n, c in sets if c == 0.012])])
outcome(ax_b, [("exponential", "0.25", [("exp3_N400000", 0.006, {"scale": 3.0})]),
               ("tapered edge", "0.25", [("taper2_N400000", 0.006, {"taper": 2.0})]),
               ("halo", "0.25", [("halo0.7_N400000", 0.006, {"halo_v": 0.7})]),
               ("thick disc", "0.25", [("thick_N400000", 0.006, {})])])
ax_a.text(1.248, 1.02, r"$Q_{\rm c}$", transform=ax_a.get_xaxis_transform(), ha="center", va="bottom")
ax_a.plot([], [], "o", ms=4.5, color="0.3", label="stars")
ax_a.plot([], [], "o", ms=4.5, color="0.3", fillstyle="bottom", markerfacecoloralt="white", label="some seeds")
ax_a.plot([], [], "o", ms=4.5, mew=0.9, color="0.3", mfc="none", label="no stars")
ax_a.legend(loc="lower left", bbox_to_anchor=(-0.02, 1.0), ncol=3, handletextpad=0.1, borderaxespad=0.1, columnspacing=0.6)
ax_b.set_xlabel(r"$Q_{\rm min}$ of the initial disc")
ax_b.set_xlim(0.2, 1.68)
fig.tight_layout(h_pad=0.4)
fig.savefig("qThreshold.pdf")

# fraction of runs that form stars within 53 Myr against Q_min, by temperature
outcomes = {}
for name, cs2 in sets:
    for (mu, seed), rows in sf_logs(f"{runs}/{name}").items():
        formed = len(rows) > 0 and rows[0, 0] * MYR_PER_UNIT <= 53.4
        if not formed and last_time(f"{runs}/{name}", mu, seed) * MYR_PER_UNIT < 50:
            continue
        outcomes.setdefault((cs2, round(disk_q_min(mu, cs2), 3)), []).append(formed)
fig, ax = plt.subplots(figsize=(3.4, 2.4))
for cs2 in (0.006, 0.012):
    qf = sorted((q, np.mean(fs)) for (c, q), fs in outcomes.items() if c == cs2 and q >= 0.95)
    ax.plot(*np.array(qf).T, color=style[cs2][0], lw=0.8, alpha=0.6, zorder=2)
for (cs2, q), fs in sorted(outcomes.items()):
    if q < 0.95:
        continue
    n, k = len(fs), sum(fs)
    # wilson 68 percent interval
    p, z = k / n, 1.0
    mid = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    ax.errorbar(q + {0.003: -0.004, 0.006: 0.0, 0.012: 0.004}[cs2], p, yerr=[[p - (mid - half)], [(mid + half) - p]], fmt="o", ms=5, mfc=style[cs2][0], mec="white", mew=0.6, ecolor=style[cs2][0], elinewidth=0.9, capsize=0, zorder=3)
for cs2 in (0.003, 0.006, 0.012):
    ax.scatter([], [], s=14, color=style[cs2][0], label=style[cs2][1])
ax.axvline(1.248, color="k", lw=0.6, ls=":")
ax.text(1.255, 1.0, r"$Q_{\rm c}$", va="top", fontsize=8)
ax.set_xlim(0.95, 1.35)
ax.set_ylim(-0.05, 1.05)
ax.set_xlabel(r"$Q_{\rm min}$")
ax.set_ylabel("Fraction forming stars")
ax.legend(loc="upper right", bbox_to_anchor=(1.0, 0.85))
fig.tight_layout()
fig.savefig("transition.pdf")

# stellar mass formed inside and outside r_s against time, as a fraction of the gas, seed means and ranges
long = {}
for name in ["long_N400000", "long2_N400000", "highmu_long_N400000"]:
    long.update(sf_logs(f"{runs}/{name}"))
r_s = {0.01: 0.99, 1.0: 4.74, 3.16: 7.03, 10.0: 12.0, 13.3: 12.0, 17.8: 12.0}
t_grid = np.linspace(0, 107, 400)
fig, axes = plt.subplots(2, 3, figsize=(7.1, 3.7))
share = {}
for ax, mu in zip(axes.flat, [m for m in r_s if m != 17.8]):
    seeds = [rows for (m, _), rows in long.items() if m == mu]
    comp = {}
    for inside in (False, True):
        curves = []
        for rows in seeds:
            keep = (rows[:, 1] < r_s[mu]) == inside if len(rows) else np.zeros(0, bool)
            curves.append(np.interp(t_grid, rows[keep, 0] * MYR_PER_UNIT, np.cumsum(rows[keep, 2]) / GAS_MASS, left=0) if keep.any() else 0 * t_grid)
        comp[inside] = np.array(curves)
    # stack the seed mean of the runs that formed stars, inside below outside, with the range of the total
    formed = [k for k, rows in enumerate(seeds) if len(rows)]
    share[mu] = comp[True][formed, -1] / (comp[True][formed, -1] + comp[False][formed, -1])
    inner, outer = comp[True][formed].mean(0), comp[False][formed].mean(0)
    ax.fill_between(t_grid, 0, inner, color="#d6e7f5", lw=0)
    ax.fill_between(t_grid, inner, inner + outer, color="#fce3cf", lw=0)
    ax.plot(t_grid, inner, color="#2b6a9e", lw=0.8)
    total = comp[True][formed] + comp[False][formed]
    if len(formed) > 1:
        ax.fill_between(t_grid, total.min(0), total.max(0), color="0.5", alpha=0.18, lw=0)
    ax.plot(t_grid, inner + outer, color="0.15", lw=0.8)
    ax.set_title(rf"$\mu = {mu:g}$, $Q_{{\rm min}} = {disk_q_min(mu, 0.006):.2f}$", fontsize=8, pad=3)
    ax.set_ylim(0, 0.9)
    ax.set_xlim(0, 107)
    if ax not in axes[:, 0]:
        ax.set_yticklabels([])
    if ax in axes[0]:
        ax.set_xticklabels([])
for ax in axes[1]:
    ax.set_xlabel("Time (Myr)")
for ax in axes[:, 0]:
    ax.set_ylabel(r"$M_{\rm star} / M_{\rm gas}$")
# share of the final stellar mass formed inside r_s, against Q_min
ax = axes[1, 2]
qs = [disk_q_min(mu, 0.006) for mu in share]
means = np.array([f.mean() for f in share.values()])
slope, icpt = np.polyfit(qs, means, 1)
q_line = np.array([0.3, 1.25])
ax.plot(q_line, np.clip(slope * q_line + icpt, 0, 1), color="#2b6a9e", lw=0.9, zorder=2)
ax.scatter(qs, means, s=18, facecolors="#d6e7f5", edgecolors="#2b6a9e", lw=0.7, zorder=3)
print(f"share inside r_s = {slope:.2f} Q_min {icpt:+.2f}, rms {np.sqrt(np.mean((slope * np.array(qs) + icpt - means) ** 2)):.3f}")
ax.axvspan(1.07, 1.26, color="0.92", lw=0, zorder=0)
ax.set_xlim(0.3, 1.36)
ax.set_ylim(0, 1)
ax.yaxis.set_label_position("right")
ax.yaxis.tick_right()
ax.set_ylabel(r"Share inside $r_{\rm s}$")
ax.set_xlabel(r"$Q_{\rm min}$")
ax.set_title("final stellar mass", fontsize=8, pad=3)
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
handles = [Patch(facecolor="#fce3cf", edgecolor="#c0662a", lw=0.6), Patch(facecolor="#d6e7f5", edgecolor="#2b6a9e", lw=0.6)]
fig.legend(handles, [r"outside $r_{\rm s}$", r"inside $r_{\rm s}$ (stable at start)"], loc="upper center", ncol=2, bbox_to_anchor=(0.5, 1.0), columnspacing=1.5)
fig.tight_layout(rect=(0, 0, 1, 0.94), h_pad=0.6, w_pad=0.4)
fig.savefig("radialSF.pdf")

# time of the first star in units of 1 / kappa at the radius of Q_min, against (Q_c / Q_min)^2 - 1, where linear growth at kappa sqrt((Q_c / Q)^2 - 1) is a line of slope -1/2
from scipy.optimize import curve_fit
onsets, pts = {}, []
for name, cs2 in sets + [("mu_N400000", 0.006)]:
    for (mu, seed), rows in sf_logs(f"{runs}/{name}").items():
        onsets.setdefault((cs2, mu, seed), rows[0, 0] if len(rows) else np.inf)
kcache = {}
for (cs2, mu, seed), t in onsets.items():
    q, k = kcache.setdefault((mu, cs2), disk_q_min(mu, cs2, kappa_at_min=True))
    if np.isfinite(t):
        pts.append((cs2, q, t * k))
growth = lambda q, c, qc: c / np.sqrt(np.clip((qc / q) ** 2 - 1, 1e-9, None))
_, q_pts, tk_pts = np.array([p for p in pts if p[1] < 1.07]).T
(c_fit, qc_fit), _ = curve_fit(lambda q, c, qc: np.log(growth(q, c, qc)), q_pts, np.log(tk_pts), p0=[4, 1.3], bounds=([0, 1.13], [100, 2]))
print(f"onset fit C = {c_fit:.2f}, Q_c = {qc_fit:.3f}, rms log10 = {np.sqrt(np.mean(np.log10(tk_pts / growth(q_pts, c_fit, qc_fit)) ** 2)):.3f}")
fig, ax = plt.subplots(figsize=(3.4, 2.5))
for cs2 in (0.006, 0.012, 0.003):
    # runs within 0.02 in Q_min and 0.06 dex in t_star kappa merge into one marker, area set by their number
    left = sorted((q, np.log10(tk)) for c, q, tk in pts if c == cs2)
    groups = []
    while left:
        q0, y0 = left.pop(0)
        near = [(q, y) for q, y in left if abs(q - q0) < 0.02 and abs(y - y0) < 0.06]
        left = [p for p in left if p not in near]
        g = np.array([(q0, y0)] + near)
        groups.append((g[:, 0].mean(), 10 ** g[:, 1].mean(), len(g)))
    g = np.array(groups)
    ax.scatter(g[:, 0], g[:, 1], s=12 * g[:, 2], color=style[cs2][0], edgecolors="white", linewidths=0.4, alpha=0.9, label=style[cs2][1], zorder=3)
for c, q in {(c, kcache[(mu, c)][0]) for (c, mu, seed), t in onsets.items() if not np.isfinite(t)}:
    ax.scatter(q, 30, s=16, marker="^", facecolors="none", edgecolors=style[c][0], linewidths=0.8, zorder=3)
qq = np.linspace(0.25, qc_fit - 0.002, 400)
ax.plot(qq, growth(qq, c_fit, qc_fit), color="k", lw=0.9, zorder=2)
ax.axvline(qc_fit, color="k", lw=0.6, ls=":")
ax.axvspan(1.07, 1.26, color="0.88", lw=0, zorder=0)
ax.set_xlim(0.25, 1.65)
ax.set_yscale("log")
ax.set_ylim(0.4, 40)
ax.set_yticks([0.5, 1, 2, 5, 10, 20], ["0.5", "1", "2", "5", "10", "20"])
ax.set_xlabel(r"$Q_{\rm min}$")
ax.set_ylabel(r"$t_{\rm star}\,\kappa$")
leg = ax.legend(loc="upper left", markerscale=1.0)
for h in leg.legend_handles:
    h.set_sizes([14])
fig.tight_layout()
fig.savefig("onsetQ.pdf")


# largest gas mass a black-hole-dominated disk can hold without forming stars, M_gas / M_BH = (1 - 1.5) c_s / v_c
fig, ax = plt.subplots(figsize=(3.4, 2.5))
vc = np.logspace(np.log10(20), np.log10(300), 200)
for cs, color in [(1, "#c4b5dc"), (3, "#8a6fb8"), (10, "#4b2f86")]:
    ax.fill_between(vc, cs / vc, 1.5 * cs / vc, color=color, alpha=0.85, lw=0, label=rf"{cs} km s$^{{-1}}$")
# QSO1, Keplerian about 5e7 M_sun at 30 to 100 pc
G_PC = 4.30e-3
v_lo, v_hi = np.sqrt(G_PC * 5e7 / 100), np.sqrt(G_PC * 5e7 / 30)
ax.axvspan(v_lo, v_hi, color="0.8", zorder=0)
ax.text(np.sqrt(v_lo * v_hi), 0.55, "QSO1", ha="center", fontsize=8)
ax.set_xscale("log")
ax.set_yscale("log")
ax.set_xlim(20, 300)
ax.set_ylim(2e-3, 1)
ax.set_xticks([20, 50, 100, 200], ["20", "50", "100", "200"])
ax.set_xlabel(r"$v_c$ (km s$^{-1}$)")
ax.set_ylabel(r"$M_{\rm gas}/M_{\rm BH}$ at turn-on")
right = ax.secondary_yaxis("right", functions=(lambda r: r * 5e7, lambda m: m / 5e7))
right.set_ylabel(r"$M_{\rm gas}$ ($M_\odot$) for $M_{\rm BH} = 5\times10^{7}\,M_\odot$")
ax.legend(title=r"$c_{\rm s}$", loc="lower left")
fig.tight_layout()
fig.savefig("turnOn.pdf")

# inflow, measured first star against eq. lifetime with Q_min(t) and kappa from snapshots above Q_c (data/inflowQ.py, data/inflowFit.py)
fig, ax = plt.subplots(figsize=(3.4, 2.7))
rate, m_bh, r_ring, vr, kap, t_c, meas, pred = np.loadtxt("data/inflow.txt", unpack=True)
for sel, marker, label in [((m_bh == 15) & (r_ring == 11.5) & (vr == 0), "o", "38 pc"), ((m_bh == 15) & (r_ring == 9), "s", "30 pc"), ((m_bh == 15) & (r_ring == 6.5), "^", "22 pc"), (m_bh == 7.5, "D", r"38 pc, $M_{\rm BH}/2$"), (vr > 0, "x", "38 pc, infall")]:
    filled = dict(mfc="0.2", mec="white", mew=0.5) if marker != "x" else dict(color="0.2", mew=1.1)
    ax.plot(pred[sel], meas[sel], marker, ms=5, ls="none", label=label, **filled)
lim = np.array([3, 45])
ax.plot(lim, lim, color="k", lw=0.8)
ax.fill_between(lim, lim / 1.26, lim * 1.26, color="0.9", lw=0, zorder=0)
ax.set_xscale("log")
ax.set_yscale("log")
ax.set_xlim(*lim)
ax.set_ylim(*lim)
ticks = [5, 10, 20, 40]
ax.set_xticks(ticks, [str(t) for t in ticks])
ax.set_yticks(ticks, [str(t) for t in ticks])
ax.set_xticks([], minor=True)
ax.set_yticks([], minor=True)
ax.set_xlabel(r"Predicted $t_{\rm star}$ (Myr)")
ax.set_ylabel(r"Measured $t_{\rm star}$ (Myr)")
ax.legend(title="ring", loc="upper left", handletextpad=0.3)
fig.tight_layout()
fig.savefig("inflow.pdf")

# performance, wall time per step from scripts/benchmark.sh: N, threads, seed, seconds
bench = sys.argv[2] if len(sys.argv) > 2 else None
if bench:
    fig, axes = plt.subplots(1, 2, figsize=(7.1, 2.4))
    for ax, name, label in [(axes[0], "serial", "serial build"), (axes[1], "n16", "16 threads")]:
        b = np.loadtxt(f"{bench}/{name}/bench.txt")
        ns = np.unique(b[:, 0])
        t = np.array([b[b[:, 0] == n, 3].mean() for n in ns])
        lo = t - np.array([b[b[:, 0] == n, 3].min() for n in ns])
        hi = np.array([b[b[:, 0] == n, 3].max() for n in ns]) - t
        alpha, c = np.polyfit(np.log10(ns), np.log10(t), 1)
        ax.errorbar(ns, t, yerr=[lo, hi], fmt="o", color="k", ms=3.5, lw=0.8)
        ax.plot(ns, 10 ** c * ns ** alpha, color="0.5", lw=0.9, ls="--", label=rf"$\propto N^{{{alpha:.2f}}}$")
        ax.set_xscale("log")
        ax.set_yscale("log")
        ax.set_xlabel(r"$N$")
        ax.set_ylabel("Wall time per step (s)")
        ax.text(0.04, 0.88, label, transform=ax.transAxes)
        ax.legend(loc="lower right")
        print(name, "alpha", round(alpha, 3))
    fig.tight_layout()
    fig.savefig("perfN.pdf")

    b = np.loadtxt(f"{bench}/threads/bench.txt")
    fig, (ax_s, ax_e) = plt.subplots(1, 2, figsize=(7.1, 2.4))
    for n, color in zip([1e4, 1e5, 1e6], plt.cm.viridis([0.0, 0.45, 0.8])):
        rows = b[b[:, 0] == n]
        th = np.unique(rows[:, 1])
        t = np.array([rows[rows[:, 1] == k, 3].mean() for k in th])
        speed = t[0] / t
        ax_s.plot(th, speed, "o-", color=color, ms=3.5, lw=0.9, label=rf"$N = 10^{{{int(np.log10(n))}}}$")
        ax_e.plot(th, speed / th, "o-", color=color, ms=3.5, lw=0.9)
        print(f"N={n:g}", " ".join(f"{k:g}:{x:.2f}" for k, x in zip(th, speed)))
    ax_s.plot([1, 48], [1, 48], ":", color="0.5", lw=0.8)
    for ax in (ax_s, ax_e):
        ax.set_xscale("log", base=2)
        ax.set_xticks([1, 2, 4, 8, 16, 32, 48], ["1", "2", "4", "8", "16", "32", "48"])
        ax.set_xticks([], minor=True)
        ax.set_xlabel("Threads")
    ax_s.set_yscale("log", base=2)
    ax_s.set_yticks([1, 2, 4, 8, 16, 32], ["1", "2", "4", "8", "16", "32"])
    ax_s.set_yticks([], minor=True)
    ax_s.set_ylabel("Speedup")
    ax_e.set_ylabel("Parallel efficiency")
    ax_e.set_ylim(0, 1.05)
    ax_s.legend(loc="upper left")
    fig.tight_layout()
    fig.savefig("perfThreads.pdf")

# gas surface density and stars from snapshots of the visual-mode runs, one row per mu
viz = sys.argv[3] if len(sys.argv) > 3 else None
if viz:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    rc = plt.rcParams.copy()
    from toomre import read_snapshot
    plt.rcParams.update(rc)
    from matplotlib.colors import LogNorm
    rows_mu, frames = [0.01, 3.16, 10.0], [675, 2025, 4725]
    edges = np.linspace(-14, 14, 281)
    fig, axes = plt.subplots(3, 3, figsize=(5.9, 5.4), sharex=True, sharey=True, gridspec_kw={"hspace": 0.05, "wspace": 0.05})
    for i, mu in enumerate(rows_mu):
        for j, frame in enumerate(frames):
            ax = axes[i, j]
            path = glob.glob(f"{viz}/M{mu * GAS_MASS:g}/output/snap/snap*_{frame}.bin")
            if not path:
                ax.set_axis_off()
                continue
            t, px, py, vx, vy, m, h, diffuse = read_snapshot(path[0])
            bh = (diffuse == 0) & (h == 0) & (m > 0)
            x, y = px - px[bh][0], py - py[bh][0]
            gas, star = (diffuse == 1) & (m > 0), (diffuse == 0) & (m > 0) & ~bh
            cell = (edges[1] - edges[0]) * PC_PER_UNIT
            sig = np.histogram2d(x[gas], y[gas], [edges, edges], weights=m[gas])[0] * 1.67e5 / cell ** 2
            im = ax.pcolormesh(edges * PC_PER_UNIT, edges * PC_PER_UNIT, np.where(sig > 0, sig, np.nan).T, cmap="bone_r", norm=LogNorm(3, 3e3), rasterized=True)
            ax.scatter(x[star] * PC_PER_UNIT, y[star] * PC_PER_UNIT, s=0.4, color="#c0662a", lw=0, rasterized=True)
            ax.add_patch(plt.Circle((0, 0), {0.01: 3.3, 3.16: 23.4, 10.0: 40.0}[mu], fill=False, ls="--", lw=0.6, color="0.15"))
            ax.set_aspect("equal")
            ax.set_xlim(-45, 45)
            ax.set_ylim(-45, 45)
            if i == 0:
                ax.set_title(f"{t * MYR_PER_UNIT:.0f} Myr", fontsize=9, pad=3)
            if j == 0:
                ax.text(0.04, 0.96, rf"$\mu = {mu:g}$", transform=ax.transAxes, va="top", bbox=dict(fc="white", ec="none", alpha=0.8, pad=1.5))
            ax.set_xticks([-40, -20, 0, 20, 40])
            ax.set_yticks([-40, -20, 0, 20, 40])
    axes[1, 0].set_ylabel(r"$y$ (pc)")
    axes[2, 1].set_xlabel(r"$x$ (pc)")
    fig.subplots_adjust(left=0.085, right=0.875, bottom=0.085, top=0.955)
    cax = fig.add_axes((0.89, 0.085, 0.018, 0.87))
    fig.colorbar(im, cax=cax).set_label(r"Gas surface density ($M_\odot$ pc$^{-2}$)")
    fig.savefig("diskMaps.pdf", dpi=250)
