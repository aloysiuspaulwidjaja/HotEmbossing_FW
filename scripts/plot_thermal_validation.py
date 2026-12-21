#!/usr/bin/env python3
"""
Publication-ready 4-panel (2x2 GridSpec) closed-loop thermal validation & active cooling plot.
Reads lossless 1 Hz ESP32 ring-buffer CSV (with `#` metadata header) and exports
600 DPI PNG, vector PDF, and vector SVG figures + summary metrics.

Layout:
    (a) Top-left     : Full closed-loop temperature trajectory (0–35 min)
    (b) Top-right    : Dedicated 5-min steady-state hold zoom (129.0–131.0 °C)
    (c) Bottom-left  : Dual-platen 200 Hz heater PWM duty cycle (0–35 min)
    (d) Bottom-right : Steady-state inter-platen symmetry ΔT = Top − Bot (°C)

Usage:
    python scripts/plot_thermal_validation.py
    python scripts/plot_thermal_validation.py --input logs/thermal_validation_130C.csv --outdir figures
"""

from __future__ import annotations

import argparse
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle


def configure_journal_style() -> None:
    """Apply clean IEEE / Springer LNME publication styling."""
    mpl.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["Arial", "Helvetica", "DejaVu Sans"],
        "font.size": 9.0,
        "axes.titlesize": 9.5,
        "axes.labelsize": 9.0,
        "xtick.labelsize": 8.0,
        "ytick.labelsize": 8.0,
        "legend.fontsize": 8.3,
        "axes.linewidth": 0.85,
        "xtick.direction": "in",
        "ytick.direction": "in",
        "xtick.top": True,
        "ytick.right": True,
        "xtick.major.width": 0.75,
        "ytick.major.width": 0.75,
        "xtick.minor.visible": True,
        "ytick.minor.visible": True,
        "axes.grid": True,
        "grid.alpha": 0.22,
        "grid.linestyle": "--",
        "grid.linewidth": 0.55,
        "savefig.bbox": "tight",
        "savefig.pad_inches": 0.08,
        "pdf.fonttype": 42,      # Editable TrueType fonts in PDF
        "ps.fonttype": 42,
        "svg.fonttype": "none",  # Editable text in SVG
    })


def parse_metadata(csv_path: Path) -> dict[str, str]:
    """Extract `# key=value` metadata lines from the top of the ESP32 CSV."""
    meta: dict[str, str] = {}
    with csv_path.open("r", encoding="utf-8", errors="replace") as f:
        for line in f:
            if not line.startswith("#"):
                break
            body = line[1:].strip()
            if "=" in body:
                k, v = body.split("=", 1)
                meta[k.strip()] = v.strip()
    return meta


def compute_metrics(
    df: pd.DataFrame,
    setpoint_c: float = 130.0,
    demold_c: float = 80.0,
    safe_c: float = 45.0,
    ss_window_s: float = 300.0,
    v_bus: float = 23.98,
    nom_power_per_platen_w: float = 80.0,
) -> dict:
    """Compute ramp, overshoot, settling, steady-state, and active cooling metrics."""
    pwm_active = df[(df["pwm_top"] > 0.0) | (df["pwm_bot"] > 0.0)]
    if pwm_active.empty:
        raise ValueError("No active heating samples (pwm > 0) found in CSV.")

    idx_start = int(pwm_active.index[0])
    idx_end = int(pwm_active.index[-1])
    t_start = float(df.loc[idx_start, "time_s"])
    t_end = float(df.loc[idx_end, "time_s"])

    base = df.loc[: max(idx_start - 1, 0)]
    heat = df.loc[idx_start:idx_end].copy()
    heat["t_rel"] = heat["time_s"] - t_start

    ss_start_t = max(t_end - ss_window_s, t_start)
    ss = heat[heat["time_s"] >= ss_start_t].copy()
    ss["delta"] = ss["top_C"] - ss["bot_C"]
    ss["abs_delta"] = np.abs(ss["delta"])

    cool = df.loc[idx_end + 1 :].copy()
    cool["t_cool"] = cool["time_s"] - t_end

    p_platen_max = nom_power_per_platen_w * (v_bus / 24.0) ** 2

    channels = {}
    for col, pcol, label in [("top_C", "pwm_top", "top"), ("bot_C", "pwm_bot", "bot")]:
        t0 = float(base[col].mean())
        c50 = float(heat[heat[col] >= 50.0]["t_rel"].iloc[0])
        c120 = float(heat[heat[col] >= 120.0]["t_rel"].iloc[0])
        ramp_rate_c_min = (120.0 - 50.0) / ((c120 - c50) / 60.0)

        cross_sp = heat[heat[col] >= setpoint_c]
        t_reach_sp = float(cross_sp["t_rel"].iloc[0]) if not cross_sp.empty else np.nan

        peak_idx = int(heat[col].idxmax())
        peak_c = float(heat.loc[peak_idx, col])
        peak_t_abs = float(heat.loc[peak_idx, "time_s"])
        overshoot_c = peak_c - setpoint_c
        overshoot_pct = (overshoot_c / (setpoint_c - t0)) * 100.0

        outside_1 = heat[np.abs(heat[col] - setpoint_c) > 1.0]
        if not outside_1.empty and int(outside_1.index[-1]) < idx_end:
            t_settle_1 = float(heat.loc[int(outside_1.index[-1]) + 1, "t_rel"])
        else:
            t_settle_1 = np.nan

        ss_mean = float(ss[col].mean())
        ss_std = float(ss[col].std())
        ss_rmse = float(np.sqrt(np.mean((ss[col] - setpoint_c) ** 2)))
        ss_pwm_mean = float(ss[pcol].mean())
        ss_power_w = p_platen_max * (ss_pwm_mean / 100.0)

        t_cool_start_c = float(df.loc[idx_end, col])
        c_demold = cool[cool[col] <= demold_c]
        t_demold_s = float(c_demold["t_cool"].iloc[0]) if not c_demold.empty else np.nan
        t_demold_abs = float(c_demold["time_s"].iloc[0]) if not c_demold.empty else np.nan
        cool_rate_demold = (
            (t_cool_start_c - demold_c) / (t_demold_s / 60.0)
            if not np.isnan(t_demold_s) and t_demold_s > 0
            else np.nan
        )

        c_safe = cool[cool[col] <= safe_c]
        t_safe_s = float(c_safe["t_cool"].iloc[0]) if not c_safe.empty else np.nan

        channels[label] = {
            "base_mean": t0,
            "ramp_rate_c_min": ramp_rate_c_min,
            "t_reach_sp_s": t_reach_sp,
            "peak_c": peak_c,
            "peak_t_abs": peak_t_abs,
            "overshoot_c": overshoot_c,
            "overshoot_pct": overshoot_pct,
            "t_settle_1_s": t_settle_1,
            "ss_mean": ss_mean,
            "ss_std": ss_std,
            "ss_rmse": ss_rmse,
            "ss_pwm_mean": ss_pwm_mean,
            "ss_power_w": ss_power_w,
            "t_demold_s": t_demold_s,
            "t_demold_abs": t_demold_abs,
            "cool_rate_demold_c_min": cool_rate_demold,
            "t_safe_s": t_safe_s,
        }

    return {
        "n_samples": len(df),
        "duration_s": float(df["time_s"].iloc[-1]),
        "t_start": t_start,
        "t_end": t_end,
        "ss_start_t": ss_start_t,
        "setpoint_c": setpoint_c,
        "demold_c": demold_c,
        "safe_c": safe_c,
        "v_bus": v_bus,
        "abs_delta_mean": float(ss["abs_delta"].mean()),
        "signed_delta_mean": float(ss["delta"].mean()),
        "delta_std": float(ss["delta"].std()),
        "abs_delta_max": float(ss["abs_delta"].max()),
        "total_ss_power_w": channels["top"]["ss_power_w"] + channels["bot"]["ss_power_w"],
        "channels": channels,
    }


def plot_validation(
    df: pd.DataFrame,
    metrics: dict,
    outdir: Path,
    prefix: str,
    dpi: int = 600,
) -> list[Path]:
    """Build and export clean 4-panel (2x2 GridSpec) journal figure."""
    configure_journal_style()

    # Colorblind-safe Okabe-Ito palette
    c_top = "#0072B2"   # Blue
    c_bot = "#D55E00"   # Vermilion
    c_sp = "#333333"    # Setpoint dark gray
    c_dem = "#B91C1C"   # Demold crimson
    c_div = "#64748B"   # Phase divider slate
    c_sym = "#475569"   # Symmetry trace dark slate

    t_min = df["time_s"].to_numpy() / 60.0
    t_start_m = metrics["t_start"] / 60.0
    t_end_m = metrics["t_end"] / 60.0
    ss_start_m = metrics["ss_start_t"] / 60.0
    t_max_m = float(t_min[-1])
    sp = metrics["setpoint_c"]
    dem = metrics["demold_c"]

    top_m = metrics["channels"]["top"]
    bot_m = metrics["channels"]["bot"]

    fig = plt.figure(figsize=(10.2, 5.4))
    gs = fig.add_gridspec(
        2, 2,
        width_ratios=[2.05, 1.0],
        height_ratios=[2.05, 1.0],
        wspace=0.22,
        hspace=0.14,
    )

    ax_a = fig.add_subplot(gs[0, 0])
    ax_b = fig.add_subplot(gs[0, 1])
    ax_c = fig.add_subplot(gs[1, 0], sharex=ax_a)
    ax_d = fig.add_subplot(gs[1, 1], sharex=ax_b)

    # =========================================================================
    # PANEL (a): Full-Run Platen Temperature
    # =========================================================================
    for ax in (ax_a, ax_c):
        ax.axvspan(0.0, t_start_m, color="#94A3B8", alpha=0.10, zorder=0)
        ax.axvspan(t_start_m, t_end_m, color="#F59E0B", alpha=0.05, zorder=0)
        ax.axvspan(t_end_m, t_max_m, color="#0EA5E9", alpha=0.055, zorder=0)
        ax.axvline(t_start_m, color=c_div, linestyle=":", linewidth=0.8, alpha=0.75, zorder=1)
        ax.axvline(t_end_m, color=c_div, linestyle=":", linewidth=0.8, alpha=0.75, zorder=1)

    l_sp = ax_a.axhline(sp, color=c_sp, linestyle="--", linewidth=0.95, alpha=0.85, label=f"Setpoint ({sp:.0f} °C)", zorder=2)
    l_dem = ax_a.axhline(dem, color=c_dem, linestyle="-.", linewidth=0.9, alpha=0.85, label=f"Demold ({dem:.0f} °C)", zorder=2)
    (l_top,) = ax_a.plot(t_min, df["top_C"], color=c_top, linewidth=1.45, label="Top Platen", zorder=3, alpha=0.75)
    (l_bot,) = ax_a.plot(t_min, df["bot_C"], color=c_bot, linewidth=1.45, label="Bottom Platen", zorder=3, alpha=0.75)

    # Subtle highlight box for steady-state region shown in (b)
    ss_rect = Rectangle(
        (ss_start_m, sp - 4.0),
        t_end_m - ss_start_m,
        8.0,
        linewidth=0.85,
        edgecolor="#475569",
        facecolor="none",
        linestyle="--",
        zorder=4,
    )
    ax_a.add_patch(ss_rect)
    ax_a.text(
        (ss_start_m + t_end_m) / 2.0, sp - 9.5,
        "Zoom in (b)",
        ha="center", va="top", fontsize=7.6, color="#334155", style="italic",
    )

    # Clean phase labels at top
    ax_a.text((t_start_m + t_end_m) / 2.0, 142.5, "Closed-Loop Heating & Hold", ha="center", va="center", fontsize=8.2, fontweight="bold", color="#92400E")
    ax_a.text((t_end_m + t_max_m) / 2.0, 142.5, "Active Blower Cooling", ha="center", va="center", fontsize=8.2, fontweight="bold", color="#075985")

    # Minimal demold markers + compact 1-line callout
    ax_a.scatter(
        [top_m["t_demold_abs"] / 60.0, bot_m["t_demold_abs"] / 60.0],
        [dem, dem],
        color=[c_top, c_bot],
        edgecolor="white",
        linewidth=0.65,
        s=30,
        zorder=5,
    )
    ax_a.annotate(
        f"Demold: {top_m['t_demold_s']/60:.1f} / {bot_m['t_demold_s']/60:.1f} min",
        xy=(bot_m["t_demold_abs"] / 60.0, dem),
        xytext=(23.8, 92.0),
        fontsize=7.6,
        color="#1E293B",
        arrowprops=dict(arrowstyle="->", color="#475569", lw=0.8, connectionstyle="arc3,rad=0.12"),
    )

    ax_a.set_ylabel("Platen Temperature (°C)", fontweight="bold")
    ax_a.set_ylim(10.0, 149.0)
    ax_a.set_xlim(-0.3, t_max_m + 0.5)
    ax_a.tick_params(labelbottom=False)
    ax_a.set_title("(a) Full Closed-Loop Thermal Profile", loc="left", fontweight="bold", pad=6)

    # =========================================================================
    # PANEL (b): Dedicated 5-Minute Steady-State Hold Zoom
    # =========================================================================
    ss_mask = (t_min >= ss_start_m) & (t_min <= t_end_m)
    t_ss = t_min[ss_mask]

    ax_b.axhspan(sp - 0.5, sp + 0.5, color="#10B981", alpha=0.13, label="±0.5 °C Band", zorder=0)
    ax_b.axhline(sp, color=c_sp, linestyle="--", linewidth=0.9, alpha=0.85, zorder=1)
    ax_b.plot(t_ss, df.loc[ss_mask, "top_C"], color=c_top, linewidth=1.2, zorder=3, alpha=0.75)
    ax_b.plot(t_ss, df.loc[ss_mask, "bot_C"], color=c_bot, linewidth=1.2, zorder=3, alpha=0.75)

    ax_b.text(
        0.03, 0.94,
        f"Top: {top_m['ss_mean']:.2f} ± {top_m['ss_std']:.2f} °C\n"
        f"Bot: {bot_m['ss_mean']:.2f} ± {bot_m['ss_std']:.2f} °C",
        transform=ax_b.transAxes,
        va="top", ha="left",
        fontsize=7.5,
        bbox=dict(boxstyle="round,pad=0.25", facecolor="white", edgecolor="#CBD5E1", alpha=0.92),
    )

    ax_b.set_ylabel("Platen Temperature (°C)", fontweight="bold")
    ax_b.set_xlim(ss_start_m, t_end_m)
    ax_b.set_ylim(sp - 1.0, sp + 1.0)
    ax_b.set_yticks([sp - 1.0, sp - 0.5, sp, sp + 0.5, sp + 1.0])
    ax_b.tick_params(labelbottom=False)
    ax_b.set_title("(b) 5-min Steady-State Hold", loc="left", fontweight="bold", pad=6)

    # =========================================================================
    # PANEL (c): Heater PWM Duty Cycle
    # =========================================================================
    ax_c.plot(t_min, df["pwm_top"], color=c_top, linewidth=1.05, alpha=0.5)
    ax_c.plot(t_min, df["pwm_bot"], color=c_bot, linewidth=1.05, alpha=0.5)

    ax_c.text(
        t_end_m + 1.2, 54.0,
        f"Steady-State Hold (@ {metrics['v_bus']:.2f} V)\n"
        f"Top: {top_m['ss_pwm_mean']:.1f}% ({top_m['ss_power_w']:.1f} W)\n"
        f"Bot: {bot_m['ss_pwm_mean']:.1f}% ({bot_m['ss_power_w']:.1f} W)\n"
        f"Total: {metrics['total_ss_power_w']:.1f} W",
        fontsize=7.5,
        va="center",
        bbox=dict(boxstyle="round,pad=0.28", facecolor="white", edgecolor="#CBD5E1", alpha=0.92),
    )

    ax_c.set_ylabel("Heater PWM (%)", fontweight="bold")
    ax_c.set_xlabel("Elapsed Time (min)", fontweight="bold")
    ax_c.set_ylim(-5.0, 110.0)
    ax_c.set_yticks([0, 25, 50, 75, 100])
    ax_c.set_title("(c) Heater PWM Duty Cycle", loc="left", fontweight="bold", pad=5)

    # =========================================================================
    # PANEL (d): Steady-State Inter-Platen Symmetry ΔT = Top − Bot
    # =========================================================================
    delta_ss = df.loc[ss_mask, "top_C"] - df.loc[ss_mask, "bot_C"]
    ax_d.axhline(0.0, color="#64748B", linestyle="--", linewidth=0.85, zorder=1)
    ax_d.fill_between(t_ss, delta_ss, 0.0, color=c_sym, alpha=0.16, zorder=2)
    ax_d.plot(t_ss, delta_ss, color=c_sym, linewidth=1.0, zorder=3)

    ax_d.text(
        0.03, 0.92,
        f"Mean |ΔT| = {metrics['abs_delta_mean']:.2f} °C",
        transform=ax_d.transAxes,
        va="top", ha="left",
        fontsize=7.5,
        bbox=dict(boxstyle="round,pad=0.22", facecolor="white", edgecolor="#CBD5E1", alpha=0.92),
    )

    ax_d.set_ylabel("ΔT (Top − Bot, °C)", fontweight="bold")
    ax_d.set_xlabel("Elapsed Time (min)", fontweight="bold")
    ax_d.set_ylim(-1.0, 1.0)
    ax_d.set_yticks([-1.0, -0.5, 0.0, 0.5, 1.0])
    ax_d.set_title("(d) Inter-Platen Symmetry", loc="left", fontweight="bold", pad=5)

    # =========================================================================
    # Single Unified Top Legend (Zero overlap with any data)
    # =========================================================================
    handles = [l_top, l_bot, l_sp, l_dem]
    labels = [h.get_label() for h in handles]
    fig.legend(
        handles, labels,
        loc="upper center",
        bbox_to_anchor=(0.5, 1.01),
        ncol=4,
        frameon=True,
        facecolor="white",
        edgecolor="#CBD5E1",
        framealpha=0.96,
    )

    outdir.mkdir(parents=True, exist_ok=True)
    saved: list[Path] = []
    for ext in ("png", "pdf", "svg"):
        out_path = outdir / f"{prefix}.{ext}"
        save_kwargs = {"dpi": dpi} if ext == "png" else {}
        fig.savefig(out_path, **save_kwargs)
        saved.append(out_path)

    plt.close(fig)
    return saved


def print_summary(metrics: dict, meta: dict[str, str]) -> None:
    """Print concise publication-ready summary metrics."""
    top_m = metrics["channels"]["top"]
    bot_m = metrics["channels"]["bot"]
    print("=== CLOSED-LOOP THERMAL VALIDATION SUMMARY ===")
    if meta:
        print("Metadata:", ", ".join(f"{k}={v}" for k, v in meta.items()))
    print(f"Samples: {metrics['n_samples']} | Duration: {metrics['duration_s']/60:.2f} min")
    print(f"Ramp (50-120 C): Top {top_m['ramp_rate_c_min']:.2f} C/min | Bot {bot_m['ramp_rate_c_min']:.2f} C/min")
    print(f"First Reach 130 C: Top {top_m['t_reach_sp_s']/60:.2f} min | Bot {bot_m['t_reach_sp_s']/60:.2f} min")
    print(f"Peak Overshoot: Top +{top_m['overshoot_c']:.2f} C ({top_m['overshoot_pct']:.2f}%) | Bot +{bot_m['overshoot_c']:.2f} C ({bot_m['overshoot_pct']:.2f}%)")
    print(f"Settling (+/-1 C): Top {top_m['t_settle_1_s']/60:.2f} min | Bot {bot_m['t_settle_1_s']/60:.2f} min")
    print(f"5-min SS Hold: Top {top_m['ss_mean']:.2f} +/- {top_m['ss_std']:.2f} C (RMSE {top_m['ss_rmse']:.2f} C) | Bot {bot_m['ss_mean']:.2f} +/- {bot_m['ss_std']:.2f} C (RMSE {bot_m['ss_rmse']:.2f} C)")
    print(f"Inter-Platen |Top-Bot|: Mean {metrics['abs_delta_mean']:.2f} C (signed {metrics['signed_delta_mean']:.2f} C, max {metrics['abs_delta_max']:.2f} C)")
    print(f"SS Power @ {metrics['v_bus']:.2f} V: Top {top_m['ss_power_w']:.1f} W ({top_m['ss_pwm_mean']:.1f}%) | Bot {bot_m['ss_power_w']:.1f} W ({bot_m['ss_pwm_mean']:.1f}%) | Total {metrics['total_ss_power_w']:.1f} W")
    print(f"Active Cooling 130->80 C: Top {top_m['t_demold_s']/60:.2f} min ({top_m['cool_rate_demold_c_min']:.2f} C/min) | Bot {bot_m['t_demold_s']/60:.2f} min ({bot_m['cool_rate_demold_c_min']:.2f} C/min)")
    print(f"Active Cooling 130->45 C: Top {top_m['t_safe_s']/60:.2f} min | Bot {bot_m['t_safe_s']/60:.2f} min")


def main() -> None:
    parser = argparse.ArgumentParser(description="Plot 130 C closed-loop thermal validation & active cooling log.")
    parser.add_argument("--input", type=Path, default=Path("logs/thermal_validation_130C.csv"), help="Input ESP32 CSV file")
    parser.add_argument("--outdir", type=Path, default=Path("figures"), help="Output directory for PNG/PDF/SVG")
    parser.add_argument("--prefix", type=str, default="thermal_validation_130C", help="Output filename prefix")
    parser.add_argument("--dpi", type=int, default=600, help="PNG export DPI (default: 600)")
    parser.add_argument("--vbus", type=float, default=23.98, help="Measured 24 V DC bus voltage (default: 23.98)")
    args = parser.parse_args()

    meta = parse_metadata(args.input)
    df = pd.read_csv(args.input, comment="#")
    metrics = compute_metrics(df, v_bus=args.vbus)
    print_summary(metrics, meta)
    saved = plot_validation(df, metrics, args.outdir, args.prefix, dpi=args.dpi)
    print("Exported figures:")
    for p in saved:
        print(f"  - {p}")


if __name__ == "__main__":
    main()
