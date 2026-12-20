import glob
import os
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.ticker import AutoMinorLocator

# =============================================================================
# Configuration
# =============================================================================
LOG_DIR = "logs"
OUT_DIR = os.path.join(LOG_DIR, "figures")
TRIM_TEMP_C = 40.0
SETPOINT_C = 130.0
RELAY_HYST_C = 0.5

# Publication-ready Matplotlib styling (Springer / IEEE compliant)
plt.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["Arial", "DejaVu Sans"],
    "mathtext.fontset": "dejavusans",  # Sans-serif math italics matching labels
    "font.size": 9.5,
    "axes.titlesize": 10.5,
    "axes.labelsize": 9.5,
    "xtick.labelsize": 8.5,
    "ytick.labelsize": 8.5,
    "legend.fontsize": 8.0,
    "axes.linewidth": 0.9,
    "pdf.fonttype": 42,                # Embedded TrueType fonts in PDF
    "ps.fonttype": 42,
    "svg.fonttype": "none",            # Keep SVG text editable in Illustrator/Inkscape
})

# Colorblind-safe Okabe-Ito palette
STYLES = {
    "TOP": {
        "color": "#0072B2",  # Blue
        "label_full": "Top Platen",
        "label_zoom": r"Top Platen ($a = 1.23\,^\circ\mathrm{C},\ T_u = 42.73\ \mathrm{s}$)",
    },
    "BOT": {
        "color": "#D55E00",  # Vermilion
        "label_full": "Bottom Platen",
        "label_zoom": r"Bottom Platen ($a = 1.10\,^\circ\mathrm{C},\ T_u = 46.50\ \mathrm{s}$)",
    },
}


def load_latest_platen_csvs(log_dir: str) -> dict:
    """Pick the most recent valid CSV per platen (TOP and BOT)."""
    csv_files = sorted(glob.glob(os.path.join(log_dir, "*.csv")))
    latest = {}

    for path in csv_files:
        try:
            df = pd.read_csv(path)
        except Exception:
            continue
        if df.empty or "platen" not in df.columns:
            continue

        for col in ("time_s", "cycle", "temp_C", "setpoint_C", "pwm_pct"):
            if col in df.columns:
                df[col] = pd.to_numeric(df[col], errors="coerce")

        df = df.dropna(subset=["time_s", "cycle", "temp_C"])
        if len(df) < 50:
            continue

        platen = str(df["platen"].iloc[0]).strip().upper()
        if platen in ("TOP", "BOT"):
            latest[platen] = (path, df.reset_index(drop=True))

    return latest


def style_axes(ax):
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.xaxis.set_minor_locator(AutoMinorLocator(2))
    ax.yaxis.set_minor_locator(AutoMinorLocator(2))
    ax.tick_params(which="major", length=4.5, width=0.9)
    ax.tick_params(which="minor", length=2.5, width=0.6)
    ax.grid(True, which="major", linestyle=":", linewidth=0.7, alpha=0.55)


def main():
    datasets = load_latest_platen_csvs(LOG_DIR)
    if not datasets:
        raise SystemExit(
            f"No valid TOP/BOT CSV files found in '{LOG_DIR}/'. "
            "Run 'python scripts/log_to_csv.py' first."
        )

    os.makedirs(OUT_DIR, exist_ok=True)

    fig, (ax_full, ax_zoom) = plt.subplots(
        1, 2, figsize=(9.5, 3.8), gridspec_kw={"width_ratios": [1.25, 1.0]}
    )

    # --- Panel (a): Full Thermal Ramp & Relay Autotune (Aligned at 40 C) ---
    for platen in ("TOP", "BOT"):
        if platen not in datasets:
            continue
        path, df = datasets[platen]

        start_idx = df.index[df["temp_C"] >= TRIM_TEMP_C]
        if len(start_idx) == 0:
            continue

        df_trim = df.loc[start_idx[0]:].copy()
        df_trim["t_aligned_s"] = df_trim["time_s"] - df_trim["time_s"].iloc[0]

        reach_idx = df_trim.index[df_trim["temp_C"] >= SETPOINT_C]
        ramp_s = (
            df_trim.loc[reach_idx[0], "t_aligned_s"] if len(reach_idx) > 0 else float("nan")
        )
        print(
            f"{platen}: {os.path.basename(path)} ({len(df)} rows) | "
            f"40->130 C ramp = {ramp_s:.1f} s"
        )

        st = STYLES[platen]
        ax_full.plot(
            df_trim["t_aligned_s"],
            df_trim["temp_C"],
            color=st["color"],
            linewidth=1.5,
            label=st["label_full"],
        )

    ax_full.axhline(
        SETPOINT_C, color="#333333", linestyle="--", linewidth=1.0,
        label=f"Setpoint ({SETPOINT_C:.1f} °C)"
    )
    ax_full.set_title("(a) Thermal Ramp & Relay Autotune (Aligned at 40 °C)", pad=8)
    ax_full.set_xlabel("Elapsed Time from 40 °C (s)")
    ax_full.set_ylabel("Platen Core Temperature (°C)")
    ax_full.set_ylim(35, 140)
    style_axes(ax_full)
    ax_full.legend(loc="lower right", frameon=True, framealpha=0.95, edgecolor="#CCCCCC")

    # --- Panel (b): Steady-State Relay Oscillations (Cycles 1-3) ---
    ax_zoom.axhline(
        SETPOINT_C, color="#333333", linestyle="--", linewidth=1.0,
        label=f"Setpoint ({SETPOINT_C:.1f} °C)"
    )
    ax_zoom.axhline(
        SETPOINT_C + RELAY_HYST_C, color="#777777", linestyle=":", linewidth=0.9,
        label=f"Relay Hysteresis (±{RELAY_HYST_C:.1f} °C)"
    )
    ax_zoom.axhline(
        SETPOINT_C - RELAY_HYST_C, color="#777777", linestyle=":", linewidth=0.9
    )

    for platen in ("TOP", "BOT"):
        if platen not in datasets:
            continue
        _, df = datasets[platen]
        df_cyc = df[df["cycle"] >= 1].copy()
        if df_cyc.empty:
            continue

        df_cyc["t_cyc_s"] = df_cyc["time_s"] - df_cyc["time_s"].iloc[0]
        st = STYLES[platen]
        ax_zoom.plot(
            df_cyc["t_cyc_s"],
            df_cyc["temp_C"],
            color=st["color"],
            linewidth=1.5,
            label=st["label_zoom"],
        )

    ax_zoom.set_title("(b) Steady-State Relay Oscillations (Cycles 1–3)", pad=8)
    ax_zoom.set_xlabel("Elapsed Oscillation Time (s)")
    ax_zoom.set_ylabel("Platen Core Temperature (°C)")
    ax_zoom.set_ylim(127.3, 132.1)
    style_axes(ax_zoom)
    ax_zoom.legend(loc="lower right", frameon=True, framealpha=0.95, edgecolor="#CCCCCC")

    fig.tight_layout(pad=1.4)

    base = os.path.join(OUT_DIR, "pid_autotune_130C")
    fig.savefig(f"{base}.png", dpi=600, bbox_inches="tight")
    fig.savefig(f"{base}.pdf", bbox_inches="tight")
    fig.savefig(f"{base}.svg", bbox_inches="tight")

    print("\nExported publication-ready figures:")
    print(f"  - {base}.png (600 DPI)")
    print(f"  - {base}.pdf (Vector)")
    print(f"  - {base}.svg (Vector)")

    plt.show()


if __name__ == "__main__":
    main()