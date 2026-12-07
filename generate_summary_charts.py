"""
Generates publication-grade multi-curve summary charts for all 9 terrains
(comparing all 4 combinations: Global Baseline, Global TopoCost, Local Baseline, Local TopoCost)
plus an overall cross-terrain master benchmark dashboard.

Outputs saved to results/summary_*.png
"""

import os
import csv
import numpy as np
import matplotlib.pyplot as plt
from scipy.ndimage import gaussian_filter

from src.config import ARENA_SIZE_M, GRID_SIZE, world_to_grid
from src.terrains import get_terrain, load_heightmap

RESULTS_DIR = "results"

TERRAINS = [
    ("default", "Default Central Hill & Mound", "preset", None),
    ("twin_peaks", "Twin Peaks & Valley", "preset", None),
    ("ridge_saddle", "Steep Ridge & Saddle Pass", "preset", None),
    ("craters", "Lunar Crater Field", "preset", None),
    ("ridges", "Sinusoidal Ridges", "preset", None),
    ("valley", "V-Shaped Valley Corridor", "preset", None),
    ("plateaus", "Stepped Plateaus", "preset", None),
    ("mars_1", "Mars HiRISE — Aeolian Ripples (mars_1)", "heightmap", ("mars_1.png", 1.2)),
    ("mars_2", "Mars HiRISE — Steep Massif (mars_2)", "heightmap", ("mars_2.png", 1.2)),
]

SCENARIOS = [
    ("hybrid_baseline", "Baseline — Hybrid D* Lite (DEM + Cam)", "#dc2626", "--", 2.0, 0.90),
    ("hybrid_topocost", "TopoCost — Hybrid D* Lite (DEM + Cam)", "#059669", "-", 2.4, 1.00),
    ("local_baseline", "Baseline — Onboard Camera Only", "#ea580c", ":", 2.0, 0.85),
    ("local_topocost", "TopoCost — Onboard Camera Only", "#2563eb", "-.", 2.2, 0.95),
]


def load_csv(path: str) -> dict[str, np.ndarray] | None:
    if not os.path.exists(path):
        return None
    cols: dict[str, list[float]] = {}
    with open(path, mode="r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            return None
        for name in reader.fieldnames:
            cols[name.strip()] = []
        for row in reader:
            for k in reader.fieldnames:
                val = row.get(k, "")
                if val is not None and val.strip() != "":
                    cols[k.strip()].append(float(val))
    return {k: np.array(v, dtype=float) for k, v in cols.items() if len(v) > 0}


def build_elevation_grid(key: str, kind: str, extra) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    if kind == "preset":
        _, Z = get_terrain(key)
    else:
        hm_path, max_h = extra
        _, Z = load_heightmap(hm_path, max_height=max_h)

    Z = gaussian_filter(Z, sigma=0.9, mode="nearest") * 0.80
    Z = Z - float(Z.min())
    r0, c0 = world_to_grid(-4.0, -4.0)
    z_start = float(Z[r0, c0])

    coords = np.linspace(-ARENA_SIZE_M / 2.0, ARENA_SIZE_M / 2.0, GRID_SIZE)
    X, Y = np.meshgrid(coords, coords)
    dist_start = np.hypot(X + 4.0, Y + 4.0)
    t = np.clip((dist_start - 0.55) / 0.85, 0.0, 1.0)
    blend = t * t * (3.0 - 2.0 * t)
    Z = z_start * (1.0 - blend) + Z * blend
    Z = Z - z_start
    return X, Y, Z


def reached_goal(data: dict[str, np.ndarray], goal=(3.5, 3.5), tol=0.40) -> bool:
    return float(np.hypot(data["x_m"][-1] - goal[0], data["y_m"][-1] - goal[1])) <= tol


def generate_per_terrain_charts() -> dict:
    plt.rcParams.update({
        "font.size": 9.5,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.edgecolor": "#cbd5e1",
        "axes.grid": True,
        "grid.alpha": 0.35,
        "grid.linestyle": "--",
    })

    summary_data: dict[str, dict] = {}

    for key, title, kind, extra in TERRAINS:
        X, Y, Z = build_elevation_grid(key, kind, extra)
        terrain_dir = os.path.join(RESULTS_DIR, key)
        loaded = {}
        for sc_key, label, color, ls, lw, alpha in SCENARIOS:
            path = os.path.join(terrain_dir, f"{key}_{sc_key}.csv")
            if not os.path.exists(path):
                path = os.path.join(RESULTS_DIR, f"{key}_{sc_key}.csv")
            d = load_csv(path)
            if d is not None:
                loaded[sc_key] = d

        if not loaded:
            continue

        summary_data[key] = {"title": title, "scenarios": {}}

        fig, axes = plt.subplots(1, 3, figsize=(18.5, 5.4), dpi=180)
        fig.patch.set_facecolor("#ffffff")

        # Compute headline energy savings for suptitle
        gb = loaded.get("hybrid_baseline")
        gt = loaded.get("hybrid_topocost")
        lb = loaded.get("local_baseline")
        lt = loaded.get("local_topocost")
        subtitle_parts = []
        if gb and gt:
            e_gb, e_gt = float(gb["energy_j"][-1]), float(gt["energy_j"][-1])
            pct_g = 100.0 * (e_gb - e_gt) / e_gb if e_gb > 0 else 0.0
            subtitle_parts.append(f"Hybrid D* Lite Saving: {pct_g:+.1f}% ({e_gb - e_gt:+.1f} J)")
        if lb and lt:
            e_lb, e_lt = float(lb["energy_j"][-1]), float(lt["energy_j"][-1])
            if reached_goal(lt):
                pct_l = 100.0 * (e_lb - e_lt) / e_lb if e_lb > 0 else 0.0
                subtitle_parts.append(f"Onboard Camera Saving: {pct_l:+.1f}% ({e_lb - e_lt:+.1f} J)")
            else:
                subtitle_parts.append("Onboard Camera TopoCost: Stalled on steep relief")

        fig.suptitle(
            f"Terrain Summary: {title}  (Robotnik Summit XL)\n" + "   |   ".join(subtitle_parts),
            fontsize=13,
            fontweight="bold",
            y=0.98,
        )

        # --- Panel 1: 2D Trajectories on Elevation Contour ---
        ax0 = axes[0]
        cf = ax0.contourf(X, Y, Z, levels=22, cmap="terrain", alpha=0.82)
        ax0.contour(X, Y, Z, levels=10, colors="#334155", linewidths=0.45, alpha=0.4)
        cbar = fig.colorbar(cf, ax=ax0, pad=0.02, shrink=0.92)
        cbar.set_label("Elevation Z (m)", fontsize=8.5)

        for sc_key, label, color, ls, lw, alpha in SCENARIOS:
            d = loaded.get(sc_key)
            if d is None:
                continue
            ok = reached_goal(d)
            tag = "" if ok else " (stalled)"
            ax0.plot(d["x_m"], d["y_m"], color=color, linestyle=ls, linewidth=lw, alpha=alpha, label=f"{label}{tag}")
            if not ok:
                ax0.scatter([d["x_m"][-1]], [d["y_m"][-1]], color=color, marker="x", s=75, linewidths=2.2, zorder=7)

        ax0.scatter([-4.0], [-4.0], color="#0f172a", s=65, zorder=6, label="Start (-4, -4)")
        ax0.scatter([3.5], [3.5], color="#facc15", edgecolor="#0f172a", marker="*", s=170, zorder=7, label="Goal (3.5, 3.5)")
        ax0.set_title("2D Trajectories on Terrain Elevation")
        ax0.set_xlabel("World X (m)")
        ax0.set_ylabel("World Y (m)")
        ax0.set_xlim(-5.0, 5.0)
        ax0.set_ylim(-5.0, 5.0)
        ax0.set_aspect("equal")
        ax0.legend(loc="upper left", fontsize=7.5, framealpha=0.9)

        # --- Panel 2: Multi-Line Cumulative Energy Expenditure ---
        ax1 = axes[1]
        for sc_key, label, color, ls, lw, alpha in SCENARIOS:
            d = loaded.get(sc_key)
            if d is None:
                continue
            ok = reached_goal(d)
            final_e = float(d["energy_j"][-1])
            dist_m = float(np.sum(np.hypot(np.diff(d["x_m"]), np.diff(d["y_m"]))))
            max_pitch = float(np.max(np.abs(d["pitch_deg"])))
            dur = float(d["time_s"][-1])
            summary_data[key]["scenarios"][sc_key] = {
                "energy_j": final_e,
                "dist_m": dist_m,
                "max_pitch": max_pitch,
                "duration_s": dur,
                "reached": ok,
            }
            suffix = f" ({final_e:.1f} J)" if ok else f" ({final_e:.1f} J, stalled)"
            ax1.plot(d["time_s"], d["energy_j"], color=color, linestyle=ls, linewidth=lw, alpha=alpha, label=f"{label}{suffix}")
            ax1.scatter([d["time_s"][-1]], [final_e], color=color, s=28, zorder=5)

        ax1.set_title("Cumulative Energy Expenditure (Multi-Scenario)")
        ax1.set_xlabel("Simulation Time (s)")
        ax1.set_ylabel("Cumulative Energy Consumed (Joules)")
        ax1.legend(loc="upper left", fontsize=8.0, framealpha=0.92)

        # --- Panel 3: Multi-Line Pitch Angle Stability ---
        ax2 = axes[2]
        for sc_key, label, color, ls, lw, alpha in SCENARIOS:
            d = loaded.get(sc_key)
            if d is None:
                continue
            max_p = float(np.max(np.abs(d["pitch_deg"])))
            ax2.plot(
                d["time_s"],
                d["pitch_deg"],
                color=color,
                linestyle=ls,
                linewidth=lw * 0.85,
                alpha=alpha,
                label=f"{label} (max {max_p:.1f}°)",
            )
        ax2.axhline(25.0, color="#64748b", linestyle=":", linewidth=1.3, label="Rollover Limit (±25°)")
        ax2.axhline(-25.0, color="#64748b", linestyle=":", linewidth=1.3)
        ax2.set_title("Chassis Pitch Stability Over Time")
        ax2.set_xlabel("Simulation Time (s)")
        ax2.set_ylabel("Chassis Pitch Angle (deg)")
        ax2.legend(loc="upper right", fontsize=7.6, framealpha=0.92)

        plt.tight_layout(rect=[0, 0, 1, 0.91])
        os.makedirs(terrain_dir, exist_ok=True)
        out_path = os.path.join(terrain_dir, f"summary_{key}.png")
        plt.savefig(out_path, dpi=180)
        plt.close(fig)
        print(f"[Saved] {out_path}")

    return summary_data


def generate_overall_dashboard(summary_data: dict):
    keys = [k for k, _, _, _ in TERRAINS if k in summary_data]
    x = np.arange(len(keys))
    labels = [k.replace("_", "\n") for k in keys]

    fig, axes = plt.subplots(3, 1, figsize=(15.5, 13.5), dpi=180)
    fig.patch.set_facecolor("#ffffff")
    fig.suptitle(
        "TopoCost vs. Baseline — Complete 9-Terrain Benchmark Summary (Robotnik Summit XL, 36 Runs)",
        fontsize=14,
        fontweight="bold",
        y=0.985,
    )

    # --- Panel 1: Total Energy Consumed (Grouped Bar Chart) ---
    ax0 = axes[0]
    width = 0.19
    offsets = [-1.5 * width, -0.5 * width, 0.5 * width, 1.5 * width]
    for (sc_key, label, color, _, _, _), off in zip(SCENARIOS, offsets):
        vals = []
        hatches = []
        for k in keys:
            sc = summary_data[k]["scenarios"].get(sc_key)
            vals.append(sc["energy_j"] if sc else 0.0)
            hatches.append("" if (sc and sc["reached"]) else "//")
        bars = ax0.bar(x + off, vals, width, label=label, color=color, alpha=0.9, edgecolor="#1e293b", linewidth=0.5)
        for bar, h in zip(bars, hatches):
            if h:
                bar.set_hatch(h)
                bar.set_alpha(0.55)
            val = bar.get_height()
            if val > 0:
                ax0.text(
                    bar.get_x() + bar.get_width() / 2.0,
                    val + 2.0,
                    f"{val:.0f}",
                    ha="center",
                    va="bottom",
                    fontsize=7.2,
                    fontweight="bold" if "hybrid_topocost" in sc_key else "normal",
                )
    ax0.set_title("Total Energy Expenditure Across All 9 Terrains (Lower Is Better; Hatched = Stalled)")
    ax0.set_ylabel("Total Energy (Joules)")
    ax0.set_xticks(x)
    ax0.set_xticklabels(labels, fontsize=9)
    max_e = max(
        (summary_data[k]["scenarios"][sc]["energy_j"] for k in keys for sc in summary_data[k]["scenarios"]),
        default=200.0,
    )
    ax0.set_ylim(0, max_e * 1.20)
    ax0.legend(loc="upper left", ncol=4, fontsize=8.8)

    # --- Panel 2: Percentage Energy Saved by TopoCost vs Baseline ---
    ax1 = axes[1]
    w2 = 0.34
    global_saved = []
    local_saved = []
    for k in keys:
        sc = summary_data[k]["scenarios"]
        gb, gt = sc.get("hybrid_baseline"), sc.get("hybrid_topocost")
        lb, lt = sc.get("local_baseline"), sc.get("local_topocost")
        gs = 100.0 * (gb["energy_j"] - gt["energy_j"]) / gb["energy_j"] if (gb and gt) else 0.0
        ls = (
            100.0 * (lb["energy_j"] - lt["energy_j"]) / lb["energy_j"]
            if (lb and lt and lt["reached"])
            else 0.0
        )
        global_saved.append(gs)
        local_saved.append(ls)

    b1 = ax1.bar(x - w2 / 2, global_saved, w2, label="Hybrid D* Lite (Global DEM + Live Cam)", color="#059669", edgecolor="#0f172a", linewidth=0.5)
    b2 = ax1.bar(x + w2 / 2, local_saved, w2, label="Onboard Camera Only (Blind Start)", color="#2563eb", edgecolor="#0f172a", linewidth=0.5)
    ax1.axhline(0.0, color="#0f172a", linewidth=1.0)
    for bars, is_local in ((b1, False), (b2, True)):
        for i, bar in enumerate(bars):
            val = bar.get_height()
            k = keys[i]
            stalled = is_local and not summary_data[k]["scenarios"]["local_topocost"]["reached"]
            if stalled:
                ax1.text(bar.get_x() + bar.get_width() / 2.0, 1.5, "stalled", ha="center", va="bottom", fontsize=7.5, color="#dc2626", fontweight="bold")
            else:
                va = "bottom" if val >= 0 else "top"
                dy = 0.9 if val >= 0 else -0.9
                ax1.text(bar.get_x() + bar.get_width() / 2.0, val + dy, f"{val:+.1f}%", ha="center", va=va, fontsize=8.0, fontweight="bold")

    ax1.set_title("Energy Saved by TopoCost D* Lite vs. Safe Shortest-Path Baseline (%)")
    ax1.set_ylabel("Energy Saved (%)")
    ax1.set_xticks(x)
    ax1.set_xticklabels(labels, fontsize=9)
    min_s = min(min(global_saved, default=0.0), min(local_saved, default=0.0), -5.0)
    max_s = max(max(global_saved, default=40.0), max(local_saved, default=40.0), 40.0)
    ax1.set_ylim(min_s - 6.0, max_s + 10.0)
    ax1.legend(loc="upper right", fontsize=9)

    # --- Panel 3: Max Absolute Chassis Pitch Comparison ---
    ax2 = axes[2]
    p_gb = [summary_data[k]["scenarios"]["hybrid_baseline"]["max_pitch"] for k in keys]
    p_gt = [summary_data[k]["scenarios"]["hybrid_topocost"]["max_pitch"] for k in keys]
    p_lb = [summary_data[k]["scenarios"]["local_baseline"]["max_pitch"] for k in keys]
    p_lt = [summary_data[k]["scenarios"]["local_topocost"]["max_pitch"] for k in keys]

    for vals, off, (_, label, color, _, _, _) in zip((p_gb, p_gt, p_lb, p_lt), offsets, SCENARIOS):
        bars = ax2.bar(x + off, vals, width, label=label, color=color, alpha=0.88, edgecolor="#1e293b", linewidth=0.5)
        for bar in bars:
            val = bar.get_height()
            ax2.text(bar.get_x() + bar.get_width() / 2.0, val + 0.6, f"{val:.1f}°", ha="center", va="bottom", fontsize=6.8)

    ax2.axhline(25.0, color="#dc2626", linestyle="--", linewidth=1.3, label="Rollover Threshold (25°)")
    ax2.set_title("Peak Chassis Pitch Angle |Pitch| Across All 9 Terrains (Lower = Safer / Flatter Ride)")
    ax2.set_ylabel("Max |Pitch| (deg)")
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels, fontsize=9)
    max_p = max(p_gb + p_gt + p_lb + p_lt, default=35.0)
    ax2.set_ylim(0, max_p * 1.22)
    ax2.legend(loc="upper left", ncol=5, fontsize=8.2)

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = os.path.join(RESULTS_DIR, "summary_overall_benchmark.png")
    plt.savefig(out_path, dpi=180)
    plt.close(fig)
    print(f"[Saved] {out_path}")


if __name__ == "__main__":
    data = generate_per_terrain_charts()
    generate_overall_dashboard(data)
