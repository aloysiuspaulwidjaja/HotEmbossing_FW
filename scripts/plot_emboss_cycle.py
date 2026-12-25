#!/usr/bin/env python3
"""
Publication-grade cycle telemetry and adaptive viscoelastic plotter
for the ESP32 Hot Embossing Instrument V2.1.

Exports 600 DPI PNG + vector PDF/SVG matching logs/figures/ conventions:
  1. emboss_cycle_<stem>.*          : Full cycle (Stages I-VI: Temp, Force, Position)
  2. viscoelastic_adaptive_<stem>.* : 2x2 paired Stage III (Creep + |dx/dt|) &
                                      Stage IV (Relaxation + |dF/dt|) proof

Usage:
    python scripts/plot_emboss_cycle.py logs/130C_500N.csv --out-dir logs/figures
"""

import argparse
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from scipy.optimize import curve_fit


# --- Colorblind-safe Okabe-Ito palette ---
COLOR_TOP_TEMP = "#0072B2"   # Blue (Top platen)
COLOR_BOT_TEMP = "#D55E00"   # Vermilion/Orange (Bottom platen)
COLOR_FORCE    = "#6A3D9A"   # Purple (Clamping force)
COLOR_POS      = "#009E73"   # Teal (Platen position)
COLOR_THRESH   = "#D55E00"   # Dashed exit threshold
COLOR_FIT      = "#222222"   # Dark grey dashed model fit


def parse_metadata(csv_path: Path) -> dict:
    meta = {}
    with open(csv_path, "r", encoding="utf-8") as f:
        for line in f:
            if not line.startswith("#"):
                break
            text = line.lstrip("#").strip()
            if "=" in text:
                k, v = text.split("=", 1)
                meta[k.strip()] = v.strip()
    return meta


def parse_float_meta(meta: dict, key: str, default: float) -> float:
    raw = meta.get(key, "")
    if not raw:
        return default
    try:
        return float(raw.split()[0])
    except ValueError:
        return default


def sliding_slope(t: np.ndarray, y: np.ndarray, window_s: float = 10.0) -> np.ndarray:
    """Compute 10 s sliding linear regression slope from full-precision CSV columns."""
    slopes = np.full(len(t), np.nan)
    for i in range(len(t)):
        mask = (t <= t[i]) & (t >= t[i] - window_s)
        if mask.sum() >= 5 and (t[mask][-1] - t[mask][0]) >= 4.0:
            slopes[i] = np.polyfit(t[mask] - t[mask][0], y[mask], 1)[0]
    return slopes


def set_pub_style():
    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["DejaVu Sans", "Arial", "Helvetica"],
        "font.size": 9.5,
        "axes.titlesize": 10.0,
        "axes.labelsize": 9.5,
        "xtick.labelsize": 8.5,
        "ytick.labelsize": 8.5,
        "legend.fontsize": 7.8,
        "axes.linewidth": 0.8,
        "grid.linewidth": 0.45,
        "grid.alpha": 0.30,
        "lines.linewidth": 1.5,
        "savefig.dpi": 600,
        "savefig.bbox": "tight",
    })


def save_multi(fig: plt.Figure, base_path: Path, formats: list[str]):
    for ext in formats:
        out = base_path.with_suffix(f".{ext.lstrip('.')}")
        fig.savefig(out)
        print(f"Saved: {out}")


def plot_full_cycle(df_raw: pd.DataFrame, meta: dict, base_path: Path, formats: list[str]):
    # Trim pre-cycle HOMING and post-cycle DONE tail so t = 0 starts cleanly at Heating
    df = df_raw[~df_raw["state"].isin(["HOMING", "DONE"])].copy().reset_index(drop=True)
    t0_s = df["time_s"].iloc[0]
    df["t_min"] = (df["time_s"] - t0_s) / 60.0
    t_min = df["t_min"].values

    emboss_temp = parse_float_meta(meta, "embossTemp", 130.0)
    demold_temp = parse_float_meta(meta, "demoldTemp", 80.0)
    target_force = parse_float_meta(meta, "targetForce", 500.0)

    # Map firmware FSM states to standard microfabrication stages
    stage_map = {
        "PREHEAT": "I",
        "APPROACH": "I",
        "SOAK": "II",
        "EMBOSS": "III",
        "STRESS_RELAX": "IV",
        "COOLING": "V",
        "DEMOLD_PEEL": "VI",
    }
    df["stage"] = df["state"].map(stage_map)
    grp = (df["stage"] != df["stage"].shift(1)).cumsum().rename("grp")
    stages = df.groupby([grp, "stage"]).agg(
        t0=("t_min", "min"), t1=("t_min", "max")
    ).reset_index()

    fig, axes = plt.subplots(3, 1, figsize=(7.6, 6.4), sharex=True,
                             gridspec_kw={"hspace": 0.14})

    # Subtle alternating background shading for process stages
    for idx, row in stages.iterrows():
        if idx % 2 == 1:
            for a in axes:
                a.axvspan(row["t0"], row["t1"], color="#000000", alpha=0.045, lw=0, zorder=0)

    # --- Panel (a): Platen Temperature ---
    ax = axes[0]
    ax.plot(t_min, df["top_C"], color=COLOR_TOP_TEMP, label="Top platen")
    ax.plot(t_min, df["bot_C"], color=COLOR_BOT_TEMP, label="Bottom platen")
    ax.axhline(emboss_temp, color="#555555", ls="--", lw=0.8, alpha=0.75,
               label=f"Emboss setpoint ({emboss_temp:.0f} °C)")
    ax.axhline(demold_temp, color="#888888", ls=":", lw=0.9, alpha=0.85,
               label=f"Demolding ({demold_temp:.0f} °C)")
    ax.set_ylabel("Temperature (°C)")
    ax.set_ylim(20, max(150, emboss_temp + 22))
    ax.grid(True, linestyle="-")
    ax.legend(loc="lower right", ncol=2, frameon=True, framealpha=0.92, edgecolor="#CCCCCC")
    ax.text(0.012, 0.92, "(a)", transform=ax.transAxes, fontweight="bold", va="top")

    # --- Panel (b): Clamping Force ---
    ax = axes[1]
    ax.plot(t_min, df["force_N"], color=COLOR_FORCE, label="Measured force")
    ax.axhline(target_force, color="#555555", ls="--", lw=0.8, alpha=0.75,
               label=f"Target ({target_force:.0f} N / {target_force/700.0:.2f} MPa)")
    ax.set_ylabel("Force (N)")
    ax.set_ylim(-60, max(600, target_force * 1.22))
    ax.grid(True, linestyle="-")
    ax.legend(loc="center left", frameon=True, framealpha=0.92, edgecolor="#CCCCCC")
    ax.text(0.012, 0.92, "(b)", transform=ax.transAxes, fontweight="bold", va="top")

    # --- Panel (c): Platen Position ---
    ax = axes[2]
    ax.plot(t_min, df["pos_mm"], color=COLOR_POS, label="Platen position")
    ax.set_ylabel("Position (mm)")
    ax.set_xlabel("Elapsed Time (min)")
    ax.set_ylim(-3, max(56, df["pos_mm"].max() + 5))
    ax.grid(True, linestyle="-")
    ax.legend(loc="center left", frameon=True, framealpha=0.92, edgecolor="#CCCCCC")
    ax.text(0.012, 0.92, "(c)", transform=ax.transAxes, fontweight="bold", va="top")

    # Clean Roman numerals centered above each stage band + one-line key
    ax_top = axes[0]
    for _, row in stages.iterrows():
        mid_m = 0.5 * (row["t0"] + row["t1"])
        ax_top.text(
            mid_m, 1.02, row["stage"],
            transform=ax_top.get_xaxis_transform(),
            ha="center", va="bottom", fontsize=8.5, fontweight="bold", color="#333333"
        )

    fig.suptitle(
        "I: Heating   |   II: Equilibration   |   III: Embossing   |   IV: Stress Relaxation   |   V: Cooling   |   VI: Demolding",
        fontsize=8.3, color="#444444", y=0.955
    )

    axes[0].set_xlim(0, t_min[-1] * 1.005)
    for a in axes:
        a.spines["top"].set_visible(False)
        a.spines["right"].set_visible(False)

    save_multi(fig, base_path, formats)
    plt.close(fig)


def plot_viscoelastic_adaptive(df_raw: pd.DataFrame, meta: dict, dxdt_thresh: float,
                               dfdt_thresh: float, base_path: Path, formats: list[str],
                               show_fits: bool = True):
    """
    2x2 paired layout linking physical polymer response (top row) directly to
    its adaptive equilibrium termination rate (bottom row):
      - Left column : Stage III Embossing Hold (Creep dx & |dx/dt|)
      - Right column: Stage IV Stress Relaxation (Force F & |dF/dt|)
    """
    target_force = parse_float_meta(meta, "targetForce", 500.0)
    emb = df_raw[df_raw["state"] == "EMBOSS"].copy()
    sr = df_raw[df_raw["state"] == "STRESS_RELAX"].copy()

    # Stage III constant-force hold (force >= target - 5 N)
    hold_mask = emb["force_N"] >= (target_force - 5.0)
    hold = emb[hold_mask].copy() if hold_mask.any() else emb.copy()

    t_h = hold["time_s"].values - hold["time_s"].iloc[0]
    x_h = (hold["pos_mm"].values - hold["pos_mm"].iloc[0]) * 1000.0
    dxdt_um_s = np.abs(sliding_slope(hold["time_s"].values, hold["pos_mm"].values, 10.0)) * 1000.0

    # Stage IV stress relaxation
    t_s = sr["time_s"].values - sr["time_s"].iloc[0]
    f_s = sr["force_N"].values
    dfdt_n_s = np.abs(sliding_slope(sr["time_s"].values, sr["force_N"].values, 10.0))

    fig, axes = plt.subplots(2, 2, figsize=(8.4, 5.2), sharex="col",
                             gridspec_kw={"hspace": 0.14, "wspace": 0.26})

    # === LEFT COLUMN: STAGE III — EMBOSSING HOLD ===
    ax_tl, ax_bl = axes[0, 0], axes[1, 0]

    # (a) Relative creep displacement
    ax_tl.plot(t_h, x_h, color=COLOR_POS, label="Measured creep")
    if show_fits and len(hold) >= 10:
        try:
            def exp_creep(t, x_inf, tau):
                return x_inf * (1.0 - np.exp(-t / tau))
            popt_x, _ = curve_fit(exp_creep, t_h, x_h, p0=[max(x_h[-1] * 1.2, 10.0), 30.0], maxfev=5000)
            x_pred = exp_creep(t_h, *popt_x)
            r2_x = 1.0 - np.sum((x_h - x_pred) ** 2) / np.sum((x_h - np.mean(x_h)) ** 2)
            ax_tl.plot(t_h, x_pred, color=COLOR_FIT, ls="--", lw=1.1,
                       label=rf"Exp. fit ($\tau={popt_x[1]:.1f}$ s, $R^2={r2_x:.3f}$)")
        except Exception:
            pass
    ax_tl.axvline(t_h[-1], color="#555555", ls=":", lw=1.0)
    ax_tl.set_ylabel(r"Creep Displacement, $\Delta x$ ($\mu$m)")
    ax_tl.set_ylim(-2, max(x_h.max() * 1.25, 15))
    ax_tl.set_title("Stage III: Embossing Hold", fontsize=9.8, fontweight="bold", pad=8)
    ax_tl.grid(True, linestyle="-")
    ax_tl.legend(loc="lower right", frameon=True, framealpha=0.92, edgecolor="#CCCCCC")
    ax_tl.text(0.025, 0.92, "(a)", transform=ax_tl.transAxes, fontweight="bold", va="top")

    # (c) Creep rate |dx/dt|
    valid_e = ~np.isnan(dxdt_um_s)
    ax_bl.plot(t_h[valid_e], dxdt_um_s[valid_e], color=COLOR_TOP_TEMP, label=r"$|dx/dt|$")
    ax_bl.axhline(dxdt_thresh * 1000.0, color=COLOR_THRESH, ls="--", lw=1.0,
                  label=f"Exit threshold ({dxdt_thresh*1000:.1f} µm/s)")
    ax_bl.axvline(t_h[-1], color="#555555", ls=":", lw=1.0,
                  label=f"Auto-exit ({t_h[-1]:.1f} s)")
    ax_bl.set_ylabel(r"Creep Rate, $|dx/dt|$ ($\mu$m/s)")
    ax_bl.set_xlabel("Embossing Hold Time (s)")
    ax_bl.set_ylim(0, max(1.8, np.nanmax(dxdt_um_s) * 1.25))
    ax_bl.set_xlim(0, t_h[-1] * 1.04)
    ax_bl.grid(True, linestyle="-")
    ax_bl.legend(loc="upper right", frameon=True, framealpha=0.92, edgecolor="#CCCCCC")
    ax_bl.text(0.025, 0.92, "(c)", transform=ax_bl.transAxes, fontweight="bold", va="top")

    # === RIGHT COLUMN: STAGE IV — STRESS RELAXATION ===
    ax_tr, ax_br = axes[0, 1], axes[1, 1]

    # (b) Force relaxation
    ax_tr.plot(t_s, f_s, color=COLOR_FORCE, label="Measured force")
    if show_fits and len(sr) >= 10:
        try:
            def exp_relax(t, f_inf, df_amp, tau):
                return f_inf + df_amp * np.exp(-t / tau)
            f_drop = max(f_s[0] - f_s[-1], 5.0)
            popt_f, _ = curve_fit(
                exp_relax, t_s, f_s,
                p0=[f_s[-1] - f_drop * 0.5, f_drop * 1.5, 80.0],
                maxfev=5000,
            )
            f_pred = exp_relax(t_s, *popt_f)
            r2_f = 1.0 - np.sum((f_s - f_pred) ** 2) / np.sum((f_s - np.mean(f_s)) ** 2)
            ax_tr.plot(t_s, f_pred, color=COLOR_FIT, ls="--", lw=1.1,
                       label=rf"Exp. fit ($\tau={popt_f[2]:.1f}$ s, $R^2={r2_f:.4f}$)")
        except Exception:
            pass
    ax_tr.axvline(t_s[-1], color="#555555", ls=":", lw=1.0)
    f_span = max(f_s.max() - f_s.min(), 10.0)
    ax_tr.set_ylabel("Clamping Force (N)")
    ax_tr.set_ylim(f_s.min() - 0.16 * f_span, f_s.max() + 0.34 * f_span)
    ax_tr.set_title("Stage IV: Stress Relaxation", fontsize=9.8, fontweight="bold", pad=8)
    ax_tr.grid(True, linestyle="-")
    ax_tr.legend(loc="upper right", frameon=True, framealpha=0.92, edgecolor="#CCCCCC")
    ax_tr.text(0.025, 0.92, "(b)", transform=ax_tr.transAxes, fontweight="bold", va="top")

    # (d) Force decay rate |dF/dt|
    valid_s = ~np.isnan(dfdt_n_s)
    ax_br.plot(t_s[valid_s], dfdt_n_s[valid_s], color=COLOR_FORCE, label=r"$|dF/dt|$")
    ax_br.axhline(dfdt_thresh, color=COLOR_THRESH, ls="--", lw=1.0,
                  label=f"Exit threshold ({dfdt_thresh:.2f} N/s)")
    ax_br.axvline(t_s[-1], color="#555555", ls=":", lw=1.0,
                  label=f"Auto-exit ({t_s[-1]:.1f} s)")
    ax_br.set_ylabel(r"Force Decay Rate, $|dF/dt|$ (N/s)")
    ax_br.set_xlabel("Stress Relaxation Time (s)")
    ax_br.set_ylim(0, max(0.55, np.nanmax(dfdt_n_s) * 1.25))
    ax_br.set_xlim(0, t_s[-1] * 1.04)
    ax_br.grid(True, linestyle="-")
    ax_br.legend(loc="upper right", frameon=True, framealpha=0.92, edgecolor="#CCCCCC")
    ax_br.text(0.025, 0.92, "(d)", transform=ax_br.transAxes, fontweight="bold", va="top")

    for a in axes.flat:
        a.spines["top"].set_visible(False)
        a.spines["right"].set_visible(False)

    save_multi(fig, base_path, formats)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description="Plot hot embossing cycle telemetry.")
    parser.add_argument("csv_file", type=Path, help="Path to ESP32 run CSV")
    parser.add_argument("--out-dir", type=Path, default=Path("logs/figures"), help="Output directory")
    parser.add_argument("--dxdt-thresh", type=float, default=0.0003, help="|dx/dt| exit threshold (mm/s)")
    parser.add_argument("--dfdt-thresh", type=float, default=0.15, help="|dF/dt| exit threshold (N/s)")
    parser.add_argument("--formats", nargs="+", default=["png", "pdf", "svg"],
                        help="Output formats (default: png pdf svg)")
    parser.add_argument("--no-fit", action="store_true",
                        help="Disable exponential curve fits on the viscoelastic plot")
    args = parser.parse_args()

    set_pub_style()
    meta = parse_metadata(args.csv_file)
    df = pd.read_csv(args.csv_file, comment="#")
    args.out_dir.mkdir(parents=True, exist_ok=True)
    stem = args.csv_file.stem

    plot_full_cycle(df, meta, args.out_dir / f"emboss_cycle_{stem}", args.formats)
    plot_viscoelastic_adaptive(df, meta, args.dxdt_thresh, args.dfdt_thresh,
                               args.out_dir / f"viscoelastic_adaptive_{stem}",
                               args.formats, show_fits=not args.no_fit)


if __name__ == "__main__":
    main()
