import os
import glob
import csv
import numpy as np
import matplotlib.pyplot as plt


def load_csv_columns(filepath: str) -> dict[str, np.ndarray]:
    """Read a telemetry CSV into a dict of NumPy float arrays using standard library csv."""
    with open(filepath, mode="r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            return {}
        clean_fields = [name.strip() for name in reader.fieldnames]
        columns = {name: [] for name in clean_fields}
        for row in reader:
            for raw_key, clean_key in zip(reader.fieldnames, clean_fields):
                val = row.get(raw_key, "")
                if val is not None and val.strip() != "":
                    columns[clean_key].append(float(val))
    return {k: np.array(v, dtype=float) for k, v in columns.items() if len(v) > 0}


def _col(cols: dict[str, np.ndarray], candidates: list[str]) -> np.ndarray:
    """Match column names flexibly across CSV versions."""
    lower_map = {k.lower(): k for k in cols}
    for cand in candidates:
        if cand.lower() in lower_map:
            return cols[lower_map[cand.lower()]]
    for k in cols:
        for cand in candidates:
            if cand.lower() in k.lower():
                return cols[k]
    raise KeyError(f"Could not find any of {candidates} in columns {list(cols.keys())}")


def compute_metrics(cols: dict[str, np.ndarray]) -> dict:
    t = _col(cols, ["time_s", "time"])
    x = _col(cols, ["x_m", "x"])
    y = _col(cols, ["y_m", "y"])
    pitch = _col(cols, ["pitch_deg", "pitch"])
    energy = _col(cols, ["energy_j", "energy"])
    soc = _col(cols, ["soc_pct", "soc"])

    dist = float(np.sum(np.hypot(np.diff(x), np.diff(y))))
    total_energy = float(energy[-1] - energy[0])
    final_soc = float(soc[-1])
    max_pitch = float(np.max(np.abs(pitch)))
    duration = float(t[-1] - t[0])

    return {
        "t": t,
        "x": x,
        "y": y,
        "pitch": pitch,
        "energy": energy,
        "soc": soc,
        "distance_m": dist,
        "energy_j": total_energy,
        "final_soc": final_soc,
        "max_pitch_deg": max_pitch,
        "duration_s": duration,
    }


def generate_comparisons(results_dir: str = "results") -> None:
    baseline_files = sorted(
        set(
            glob.glob(os.path.join(results_dir, "*_baseline.csv"))
            + glob.glob(os.path.join(results_dir, "*", "*_baseline.csv"))
        )
    )
    if not baseline_files:
        print(f"No '*_baseline.csv' files found in '{results_dir}/'.")
        return

    summary_rows = []

    for base_path in baseline_files:
        parent_dir = os.path.dirname(base_path)
        terrain = os.path.basename(base_path).replace("_baseline.csv", "")
        topo_path = os.path.join(parent_dir, f"{terrain}_topocost.csv")

        if not os.path.exists(topo_path):
            print(f"[Skip] Found '{terrain}_baseline.csv' but missing '{terrain}_topocost.csv'")
            continue

        base_cols = load_csv_columns(base_path)
        topo_cols = load_csv_columns(topo_path)
        if not base_cols or not topo_cols:
            print(f"[Skip] Empty CSV data for '{terrain}'")
            continue

        base = compute_metrics(base_cols)
        topo = compute_metrics(topo_cols)

        energy_saved_j = base["energy_j"] - topo["energy_j"]
        energy_saved_pct = (energy_saved_j / base["energy_j"] * 100.0) if base["energy_j"] > 0 else 0.0
        pitch_reduction_deg = base["max_pitch_deg"] - topo["max_pitch_deg"]

        summary_rows.append(
            [
                terrain,
                f"{base['distance_m']:.2f}",
                f"{topo['distance_m']:.2f}",
                f"{base['energy_j']:.1f}",
                f"{topo['energy_j']:.1f}",
                f"{energy_saved_pct:+.1f}% ({energy_saved_j:+.1f} J)",
                f"{base['max_pitch_deg']:.1f}°",
                f"{topo['max_pitch_deg']:.1f}°",
            ]
        )

        # Build 3-panel side-by-side comparison figure
        fig, axes = plt.subplots(1, 3, figsize=(16, 4.8))
        fig.suptitle(
            f"Baseline vs. TopoCost Comparison — Terrain: '{terrain}' "
            f"(Energy Saved: {energy_saved_pct:+.1f}%, Max Pitch Diff: {pitch_reduction_deg:+.1f}°)",
            fontsize=12,
            fontweight="bold",
        )

        # Panel 1: 2D Trajectory Overlay
        ax = axes[0]
        ax.plot(base["x"], base["y"], color="#d62728", linestyle="--", linewidth=2.0, label="Baseline (Shortest)")
        ax.plot(topo["x"], topo["y"], color="#2ca02c", linewidth=2.2, label="TopoCost (Energy-Optimal)")
        ax.scatter([-4.0], [-4.0], color="black", s=50, zorder=5, label="Start (-4, -4)")
        ax.scatter([3.5], [3.5], color="gold", edgecolor="black", marker="*", s=130, zorder=6, label="Goal (3.5, 3.5)")
        ax.set_title("2D Rover Trajectory")
        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.set_xlim(-5.0, 5.0)
        ax.set_ylim(-5.0, 5.0)
        ax.grid(True, linestyle=":", alpha=0.6)
        ax.legend(loc="upper left", fontsize=8)

        # Panel 2: Cumulative Energy Consumption (J)
        ax = axes[1]
        ax.plot(base["t"], base["energy"], color="#d62728", linestyle="--", linewidth=2.0, label=f"Baseline ({base['energy_j']:.1f} J)")
        ax.plot(topo["t"], topo["energy"], color="#2ca02c", linewidth=2.2, label=f"TopoCost ({topo['energy_j']:.1f} J)")
        ax.set_title("Cumulative Battery Expenditure (Joules)")
        ax.set_xlabel("Simulation Time (s)")
        ax.set_ylabel("Energy Consumed (J)")
        ax.grid(True, linestyle=":", alpha=0.6)
        ax.legend(loc="upper left", fontsize=9)

        # Panel 3: Pitch Angle Stability (deg)
        ax = axes[2]
        ax.plot(base["t"], base["pitch"], color="#d62728", linestyle="--", linewidth=1.6, alpha=0.85, label=f"Baseline (Max {base['max_pitch_deg']:.1f}°)")
        ax.plot(topo["t"], topo["pitch"], color="#2ca02c", linewidth=1.8, label=f"TopoCost (Max {topo['max_pitch_deg']:.1f}°)")
        ax.axhline(25.0, color="gray", linestyle=":", linewidth=1.2, label="Rollover Limit (25°)")
        ax.axhline(-25.0, color="gray", linestyle=":", linewidth=1.2)
        ax.set_title("Chassis Pitch Stability")
        ax.set_xlabel("Simulation Time (s)")
        ax.set_ylabel("Pitch Angle (deg)")
        ax.grid(True, linestyle=":", alpha=0.6)
        ax.legend(loc="upper right", fontsize=8)

        plt.tight_layout()
        out_png = os.path.join(parent_dir, f"compare_{terrain}.png")
        plt.savefig(out_png, dpi=200)
        plt.close(fig)
        print(f"[Saved] {out_png}")

    if summary_rows:
        headers = [
            "Terrain",
            "Base Dist (m)",
            "Topo Dist (m)",
            "Base Energy (J)",
            "Topo Energy (J)",
            "Energy Saved",
            "Base Max Pitch",
            "Topo Max Pitch",
        ]
        print("\n=== Benchmark Summary Table (Ready for Report / README) ===\n")
        print("| " + " | ".join(headers) + " |")
        print("| " + " | ".join([":---"] + ["---:"] * (len(headers) - 1)) + " |")
        for row in summary_rows:
            print("| " + " | ".join(row) + " |")


if __name__ == "__main__":
    generate_comparisons()