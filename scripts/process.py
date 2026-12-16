import os
import re
import sys
from collections import defaultdict

import matplotlib as mpl
import matplotlib.cm as cm
import matplotlib.colors as mcolors
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap
from scipy.optimize import curve_fit

BURN_IN_FRAMES = 0  # relaxTime = 0, nothing to skip

DT_PER_FRAME = 0.033
PLOT_TIME_OFFSET = DT_PER_FRAME * BURN_IN_FRAMES

GAS_MASS = 1.5  # N * mass, sets mu = M_BH / M_gas and SFE = M_star / M_gas

FNAME_PATTERN = re.compile(r"M([\d.e+-]+?)_s(\d+)")


def read_folder(folder_path: str) -> dict[float, dict[int, np.ndarray]]:
    # Read M<mass>_s<seed>.txt files into {mass: {seed: rows of (t, n, M_star)}}.
    data: dict[float, dict[int, np.ndarray]] = defaultdict(dict)

    for entry in os.scandir(folder_path):
        if not entry.is_file():
            continue
        m = FNAME_PATTERN.search(entry.name)
        if m is None:
            print(f"Skipping unrecognized file: {entry.name}", file=sys.stderr)
            continue
        mass, seed = float(m.group(1)), int(m.group(2))

        rows = np.loadtxt(entry.path, ndmin=2)
        if rows.shape[1] != 3:
            print(f"Skipping {entry.name}: expected t n M_star columns", file=sys.stderr)
            continue
        data[mass][seed] = rows

    return dict(sorted(data.items()))


def truncate_cmap(cmap, min_val=0.0, max_val=1.0, n=256):
    colors = cmap(np.linspace(min_val, max_val, n))
    return LinearSegmentedColormap.from_list(f"trunc({cmap.name},{min_val:.2f},{max_val:.2f})", colors)


# SFE(mu) models, compared by AIC and BIC
MODELS = {
    "exponential": (lambda mu, a, b: a * np.exp(-b * mu), [0.5, 1.0]),
    "exp + floor": (lambda mu, a, b, c: c + a * np.exp(-b * mu), [0.4, 1.0, 0.1]),
    "hyperbolic": (lambda mu, a, b: a / (1 + mu / b), [0.5, 1.0]),
    "power law": (lambda mu, a, b: a * mu ** -b, [0.3, 0.3]),
    "area fraction": (lambda mu, a, c: a * (1 - c * mu ** (2 / 3)), [0.5, 0.1]),
    # beta = 1 is the old ln A linear in M claim
    "stretched exp": (lambda mu, a, c, beta: a * np.exp(-(mu / c) ** beta), [0.44, 4.0, 1.5]),
}


# Plot style
plt.style.use("seaborn-v0_8-whitegrid")
mpl.rcParams.update({
    "axes.linewidth": 1.4,
    "axes.labelweight": "bold",
    "axes.labelsize": 13,
    "axes.titlesize": 14,
    "axes.titleweight": "bold",
    "grid.linewidth": 0.6,
    "grid.linestyle": "--",
    "xtick.labelsize": 11,
    "ytick.labelsize": 11,
    "legend.framealpha": 0.9,
})


# Main
def main():
    folder = sys.argv[1] if len(sys.argv) > 1 else "."
    gas_mass = float(sys.argv[2]) if len(sys.argv) > 2 else GAS_MASS
    result = read_folder(folder)

    if not result:
        sys.exit(f"No M<mass>_s<seed>.txt files found in {folder!r}")

    # Plot 1: SFE vs time
    cmap = truncate_cmap(cm.plasma, 0.10, 0.88)
    fig, ax = plt.subplots(figsize=(9, 5.5))
    mus_all = [m / gas_mass for m in result]
    norm = mcolors.LogNorm(vmin=min(mus_all), vmax=max(mus_all))

    mus, sfe_mean, sfe_err, t1_mean, t1_err = [], [], [], [], []
    for mass, seeds in result.items():
        mu = mass / gas_mass
        series = [s[BURN_IN_FRAMES:] for s in seeds.values()]
        n_min = min(len(s) for s in series)
        if len({len(s) for s in series}) != 1:
            print(f"Warning: mass {mass} has mismatched series lengths, truncating to shortest", file=sys.stderr)
        series = [s[:n_min] for s in series]

        x = series[0][:, 0] - PLOT_TIME_OFFSET
        ys = np.stack([s[:, 2] / gas_mass for s in series])
        color = cmap(norm(mu))
        ax.plot(x, ys.mean(axis=0), linewidth=2.5, color=color, alpha=0.9)
        if ys.shape[0] > 1:
            ax.fill_between(x, ys.min(axis=0), ys.max(axis=0), color=color, alpha=0.15, linewidth=0)

        # SFE at the final common time, onset at the first star
        final = ys[:, -1]
        onset = np.array([s[np.argmax(s[:, 1] > 0), 0] if np.any(s[:, 1] > 0) else np.nan for s in series])
        n = len(final)
        mus.append(mu)
        sfe_mean.append(final.mean())
        sfe_err.append(final.std(ddof=1) / np.sqrt(n) if n > 1 else np.nan)
        t1_mean.append(np.nanmean(onset) if np.any(np.isfinite(onset)) else np.nan)
        t1_err.append(np.nanstd(onset, ddof=1) if np.sum(np.isfinite(onset)) > 1 else np.nan)
        print(f"mu={mu:8.4f}  seeds={n}  SFE={final.mean():.4f} +/- {sfe_err[-1]:.4f}  "
              f"t1={t1_mean[-1]:.2f} +/- {t1_err[-1]:.2f}  t_end={x[-1]:.1f}")

    sm = cm.ScalarMappable(norm=norm, cmap=cmap)
    cb = fig.colorbar(sm, ax=ax, label="$\\mu = M_{BH} / M_{gas}$", pad=0.02)
    cb.outline.set_edgecolor("#3a2d6b")
    cb.outline.set_linewidth(1.0)
    cb.ax.yaxis.label.set_color("#1e1a3f")
    cb.ax.tick_params(colors="#3a2d6b")

    ax.set_title("Star Formation Efficiency vs Time for Varying PBH Mass")
    ax.set_xlabel("Time")
    ax.set_ylabel("SFE  ($M_* / M_{gas}$)")
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["left", "bottom"]].set_color("#3a2d6b")
    plt.tight_layout()
    fig.savefig("fig_sfe_time.png", dpi=200)
    plt.show()

    mus, sfe_mean, sfe_err = np.array(mus), np.array(sfe_mean), np.array(sfe_err)
    t1_mean, t1_err = np.array(t1_mean), np.array(t1_err)

    # seed scatter as errors, floored so single-seed or identical points don't dominate
    floor = np.nanmedian(sfe_err[sfe_err > 0]) if np.any(sfe_err > 0) else 0.01
    sig = np.where(np.isfinite(sfe_err) & (sfe_err > 0), sfe_err, floor)

    # Model comparison
    n_pts = len(mus)
    fits = {}
    print(f"\nSFE(mu) model comparison over {n_pts} masses:")
    for name, (f, p0) in MODELS.items():
        if len(p0) >= n_pts:
            continue
        try:
            popt, pcov = curve_fit(f, mus, sfe_mean, p0=p0, sigma=sig, absolute_sigma=True, maxfev=40000)
        except (RuntimeError, ValueError) as e:
            print(f"  {name:14s} fit failed: {e}", file=sys.stderr)
            continue
        chi2 = np.sum(((sfe_mean - f(mus, *popt)) / sig) ** 2)
        k = len(popt)
        dof = n_pts - k
        fits[name] = (f, popt, chi2 + 2 * k, chi2 + k * np.log(n_pts))
        perr = np.sqrt(np.diag(pcov))
        params = "  ".join(f"{v:.4g}+/-{e:.2g}" for v, e in zip(popt, perr))
        print(f"  {name:14s} chi2_nu={chi2 / dof if dof > 0 else np.nan:7.3f}  "
              f"AIC={fits[name][2]:8.2f}  BIC={fits[name][3]:8.2f}  params: {params}")
    if fits:
        best = min(fits, key=lambda k: fits[k][2])
        print(f"Best by AIC: {best}")

    # Plot 2: SFE vs mu with models
    fig, ax = plt.subplots(figsize=(8, 5))
    mu_range = np.logspace(np.log10(mus.min()), np.log10(mus.max()), 300)
    colors = ["#c44fa0", "#2f8f9d", "#e08a2e", "#4a6fd1", "#7a7a7a"]
    for (name, (f, popt, aic, bic)), c in zip(fits.items(), colors):
        ax.plot(mu_range, f(mu_range, *popt), "--", color=c, linewidth=1.6, label=f"{name} (AIC {aic:.1f})")
    ax.errorbar(mus, sfe_mean, yerr=sfe_err, fmt="o", color="#6a3fbf", markersize=7, capsize=4, zorder=4,
                markeredgecolor="#1e1a3f", markeredgewidth=0.6, label="Mean SFE across realizations")
    ax.set_xscale("log")
    ax.set_xlabel("$\\mu = M_{BH} / M_{gas}$")
    ax.set_ylabel("Final SFE")
    ax.set_title("Star Formation Efficiency vs PBH Mass", color="#1e1a3f")
    ax.legend(fontsize=9)
    ax.spines[["top", "right"]].set_visible(False)
    plt.tight_layout()
    fig.savefig("fig_sfe_mu.png", dpi=200)
    plt.show()

    # Plot 3: onset time vs mu
    fig, ax = plt.subplots(figsize=(8, 5))
    ax.errorbar(mus, t1_mean, yerr=t1_err, fmt="o", color="#6a3fbf", markersize=7, capsize=4,
                markeredgecolor="#1e1a3f", markeredgewidth=0.6)
    ax.set_xscale("log")
    ax.set_xlabel("$\\mu = M_{BH} / M_{gas}$")
    ax.set_ylabel("Onset time $t_1$")
    ax.set_title("First Star Formation Time vs PBH Mass", color="#1e1a3f")
    ax.spines[["top", "right"]].set_visible(False)
    plt.tight_layout()
    fig.savefig("fig_onset_mu.png", dpi=200)
    plt.show()


if __name__ == "__main__":
    main()
