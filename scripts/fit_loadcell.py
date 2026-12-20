import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

CSV_PATH = Path("logs/loadcell_calib.csv")
OUT_DIR = Path("logs/figures")
OUT_DIR.mkdir(parents=True, exist_ok=True)


def load_data(path: Path):
    phases, forces, raws = [], [], []
    with path.open("r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            if not row["ref_force_N"].strip():
                continue
            phases.append(row["phase"].strip().lower())
            forces.append(float(row["ref_force_N"]))
            raws.append(float(row["raw_hx_delta"]))
    return np.array(phases), np.array(forces), np.array(raws)


def main():
    phases, F, raw = load_data(CSV_PATH)
    load_mask = phases == "loading"
    unload_mask = phases == "unloading"

    # 1. Exact Zero-Origin OLS (matches firmware: Force = (raw - tare) / CAL_FACTOR)
    slope_zero = float(np.dot(F, raw) / np.dot(F, F))
    F_pred = raw / slope_zero
    err_N = F_pred - F

    ss_res = np.sum((raw - slope_zero * F) ** 2)
    ss_tot = np.sum((raw - np.mean(raw)) ** 2)
    r2 = 1.0 - (ss_res / ss_tot)
    rmse_N = float(np.sqrt(np.mean(err_N ** 2)))
    max_err_N = float(np.max(np.abs(err_N)))
    fs_N = float(np.max(F))

    # 2. Free-Intercept diagnostic (checks seating / zero-drift bias)
    slope_free, intercept_free = np.polyfit(F, raw, 1)
    zero_bias_N = float(intercept_free / slope_free)

    # 3. Hysteresis (interpolated over overlapping loading/unloading force range)
    hyst_N = None
    if np.sum(load_mask) >= 2 and np.sum(unload_mask) >= 2:
        F_l, raw_l = F[load_mask], raw[load_mask]
        F_u, raw_u = F[unload_mask], raw[unload_mask]
        idx_l, idx_u = np.argsort(F_l), np.argsort(F_u)
        f_min = max(F_l.min(), F_u.min())
        f_max = min(F_l.max(), F_u.max())
        grid = np.linspace(f_min, f_max, 200)
        interp_l = np.interp(grid, F_l[idx_l], raw_l[idx_l])
        interp_u = np.interp(grid, F_u[idx_u], raw_u[idx_u])
        hyst_N = float(np.max(np.abs(interp_u - interp_l)) / abs(slope_zero))

    print("=== 300 kg Load Cell Transfer Calibration Results ===")
    if slope_zero > 0:
        print("WARNING: Positive slope detected! Compression should yield negative hx_delta.")
    print(f"HX711_CAL_FACTOR_N (zero-origin) = {slope_zero:.4f}f   <-- Paste into include/hw_config.h")
    print(f"Free-intercept check             = {slope_free:.4f} counts/N (zero bias: {zero_bias_N:+.2f} N)")
    print(f"Linearity R^2                    = {r2:.6f}")
    print(f"RMSE                             = {rmse_N:.2f} N ({100.0 * rmse_N / fs_N:.2f}% FS)")
    print(f"Max Residual Error               = {max_err_N:.2f} N ({100.0 * max_err_N / fs_N:.2f}% FS)")
    if hyst_N is not None:
        print(f"Max Hysteresis (Load vs Unload)  = {hyst_N:.2f} N ({100.0 * hyst_N / fs_N:.2f}% FS)")

    # 4. Export Publication-Ready 2-Panel Figure (600 DPI PNG + PDF + SVG)
    fig, (ax1, ax2) = plt.subplots(
        2, 1, figsize=(7.0, 6.2), sharex=True, gridspec_kw={"height_ratios": [2.2, 1.0]}
    )

    f_line = np.linspace(0, fs_N * 1.03, 100)
    ax1.plot(f_line, slope_zero * f_line / 1e3, "k--", lw=1.2,
             label=f"Zero-Origin Fit: y = {slope_zero:.2f}x ($R^2$ = {r2:.5f})")
    if np.any(load_mask):
        ax1.scatter(F[load_mask], raw[load_mask] / 1e3, s=42, marker="o",
                    color="#1f77b4", label="Loading", zorder=3)
    if np.any(unload_mask):
        ax1.scatter(F[unload_mask], raw[unload_mask] / 1e3, s=42, marker="s",
                    facecolors="none", edgecolors="#d62728", lw=1.5, label="Unloading", zorder=4)
    ax1.set_ylabel("300 kg HX711 Raw Delta (×10³ counts)")
    ax1.set_title("Transfer Calibration: 200 kg Reference vs. 300 kg Embossing Load Cell")
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(loc="best", frameon=True)

    ax2.axhline(0, color="k", lw=0.9, ls="--")
    ax2.axhspan(-20, 20, color="#2ca02c", alpha=0.10, label="±20 N Control Deadband")
    if np.any(load_mask):
        ax2.scatter(F[load_mask], err_N[load_mask], s=36, marker="o", color="#1f77b4")
    if np.any(unload_mask):
        ax2.scatter(F[unload_mask], err_N[unload_mask], s=36, marker="s",
                    facecolors="none", edgecolors="#d62728", lw=1.5)
    ax2.set_xlabel("Reference Force from 200 kg Load Cell (N)")
    ax2.set_ylabel("Residual Error (N)")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2.legend(loc="best", frameon=True)

    fig.tight_layout()
    for ext in ("png", "pdf", "svg"):
        out_file = OUT_DIR / f"loadcell_transfer_calib.{ext}"
        fig.savefig(out_file, dpi=600 if ext == "png" else None, bbox_inches="tight")
    print(f"Saved figures to {OUT_DIR / 'loadcell_transfer_calib.[png|pdf|svg]'}")


if __name__ == "__main__":
    main()