"""
TopoCost Rover Control Panel (Cross-Platform: Windows, Linux, macOS)
Run with: python gui.py
"""

import os
import sys
import time
import queue
import signal
import platform
import threading
import subprocess
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

from src.terrains import TERRAIN_REGISTRY

PROJECT_ROOT = Path(__file__).resolve().parent
SCENE_PATH = PROJECT_ROOT / "scenes" / "topocost_arena.ttt"
RESULTS_DIR = PROJECT_ROOT / "results"


def build_terrain_choices() -> list[tuple[str, str, str]]:
    """Returns list of (display_label, kind, value) where kind is 'preset' or 'heightmap'."""
    choices: list[tuple[str, str, str]] = []
    for key, (label, _) in TERRAIN_REGISTRY.items():
        choices.append((f"[Preset] {key} — {label}", "preset", key))

    for dem_name, desc in [
        ("mars_1.png", "Mars HiRISE Aeolian Ripple Field"),
        ("mars_2.png", "Mars HiRISE Steep Central Massif"),
    ]:
        dem_path = PROJECT_ROOT / dem_name
        if dem_path.exists():
            choices.append((f"[Mars DEM] {dem_name} — {desc}", "heightmap", str(dem_path)))

    choices.append(("[Custom] Browse PNG / JPG / CSV heightmap...", "custom", ""))
    return choices


class TopoCostGUI:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("TopoCost Rover Control Panel")
        self.root.minsize(640, 560)

        self.proc: subprocess.Popen | None = None
        self.worker_thread: threading.Thread | None = None
        self.stop_requested = False
        self.log_queue: queue.Queue[tuple[str, str]] = queue.Queue()

        self.terrain_choices = build_terrain_choices()
        self.custom_heightmap_path = tk.StringVar(value="")

        self._setup_style()
        self._build_ui()
        self._on_terrain_changed()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._poll_log_queue()

    def _setup_style(self):
        style = ttk.Style()
        available = style.theme_names()
        if platform.system() == "Windows" and "vista" in available:
            style.theme_use("vista")
        elif "clam" in available:
            style.theme_use("clam")

        style.configure("Header.TLabel", font=("TkDefaultFont", 12, "bold"))
        style.configure("Subheader.TLabel", font=("TkDefaultFont", 9))
        style.configure("Primary.TButton", font=("TkDefaultFont", 10, "bold"))

    def _build_ui(self):
        main = ttk.Frame(self.root, padding=12)
        main.pack(fill=tk.BOTH, expand=True)

        # Header
        header = ttk.Frame(main)
        header.pack(fill=tk.X, pady=(0, 8))
        ttk.Label(header, text="TopoCost Autonomous Rover — Control Panel", style="Header.TLabel").pack(anchor=tk.W)
        ttk.Label(
            header,
            text="Keep CoppeliaSim open (Stopped). Select terrain & route mode, then click Build & Run.",
            style="Subheader.TLabel",
        ).pack(anchor=tk.W)

        # --- Terrain & Rover Frame ---
        terrain_frame = ttk.LabelFrame(main, text="1. Terrain & Rover Setup", padding=10)
        terrain_frame.pack(fill=tk.X, pady=(0, 8))

        row0 = ttk.Frame(terrain_frame)
        row0.pack(fill=tk.X, pady=(0, 6))
        ttk.Label(row0, text="Terrain:", width=12).pack(side=tk.LEFT)
        self.terrain_var = tk.StringVar(value=self.terrain_choices[0][0])
        self.terrain_combo = ttk.Combobox(
            row0,
            textvariable=self.terrain_var,
            values=[c[0] for c in self.terrain_choices],
            state="readonly",
        )
        self.terrain_combo.pack(side=tk.LEFT, fill=tk.X, expand=True)
        self.terrain_combo.bind("<<ComboboxSelected>>", self._on_terrain_changed)

        # Custom heightmap picker row
        self.custom_row = ttk.Frame(terrain_frame)
        ttk.Label(self.custom_row, text="File:", width=12).pack(side=tk.LEFT)
        ttk.Entry(self.custom_row, textvariable=self.custom_heightmap_path).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6)
        )
        ttk.Button(self.custom_row, text="Browse...", command=self._browse_heightmap).pack(side=tk.LEFT)

        # Rover selector row
        rover_row = ttk.Frame(terrain_frame)
        rover_row.pack(fill=tk.X, pady=(0, 4))
        ttk.Label(rover_row, text="Rover Model:", width=12).pack(side=tk.LEFT)
        self.rover_var = tk.StringVar(value="summit")
        ttk.Radiobutton(
            rover_row,
            text="Robotnik Summit XL (4WD Suspension)",
            variable=self.rover_var,
            value="summit",
        ).pack(side=tk.LEFT, padx=(0, 14))
        ttk.Radiobutton(
            rover_row,
            text="Custom Rugged 4WD (TopoRover)",
            variable=self.rover_var,
            value="custom",
        ).pack(side=tk.LEFT)

        # Heightmap max-height & auto-reload options
        row1 = ttk.Frame(terrain_frame)
        row1.pack(fill=tk.X, pady=(4, 0))
        ttk.Label(row1, text="Max Height (m):", width=14).pack(side=tk.LEFT)
        self.max_height_var = tk.StringVar(value="1.0")
        self.max_height_spin = ttk.Spinbox(
            row1, from_=0.2, to=3.0, increment=0.1, textvariable=self.max_height_var, width=7
        )
        self.max_height_spin.pack(side=tk.LEFT, padx=(0, 16))

        self.auto_reload_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(
            row1,
            text="Auto-reload scenes/topocost_arena.ttt before building",
            variable=self.auto_reload_var,
        ).pack(side=tk.LEFT)

        # --- Route & Navigation Frame ---
        nav_frame = ttk.LabelFrame(main, text="2. Route Mode, Map Source & Goal", padding=10)
        nav_frame.pack(fill=tk.X, pady=(0, 8))

        mode_row = ttk.Frame(nav_frame)
        mode_row.pack(fill=tk.X, pady=(0, 6))
        ttk.Label(mode_row, text="Route Mode:", width=12).pack(side=tk.LEFT)
        self.mode_var = tk.StringVar(value="topocost")
        ttk.Radiobutton(
            mode_row, text="TopoCost (Energy-Optimal, Green)", variable=self.mode_var, value="topocost"
        ).pack(side=tk.LEFT, padx=(0, 12))
        ttk.Radiobutton(
            mode_row, text="Baseline (Shortest 2D, Red)", variable=self.mode_var, value="baseline"
        ).pack(side=tk.LEFT, padx=(0, 12))
        ttk.Radiobutton(
            mode_row, text="Mock S-Curve Test", variable=self.mode_var, value="mock"
        ).pack(side=tk.LEFT)

        map_row = ttk.Frame(nav_frame)
        map_row.pack(fill=tk.X, pady=(0, 6))
        ttk.Label(map_row, text="Map Source:", width=12).pack(side=tk.LEFT)
        self.map_mode_var = tk.StringVar(value="global")
        ttk.Radiobutton(
            map_row,
            text="Global Orbital DEM (Full Arena Map)",
            variable=self.map_mode_var,
            value="global",
        ).pack(side=tk.LEFT, padx=(0, 14))
        ttk.Radiobutton(
            map_row,
            text="Onboard Camera Only (See & Decide)",
            variable=self.map_mode_var,
            value="local",
        ).pack(side=tk.LEFT)

        goal_row = ttk.Frame(nav_frame)
        goal_row.pack(fill=tk.X)
        ttk.Label(goal_row, text="Goal X (m):", width=12).pack(side=tk.LEFT)
        self.goal_x_var = tk.StringVar(value="3.5")
        ttk.Entry(goal_row, textvariable=self.goal_x_var, width=8).pack(side=tk.LEFT, padx=(0, 14))

        ttk.Label(goal_row, text="Goal Y (m):").pack(side=tk.LEFT, padx=(0, 6))
        self.goal_y_var = tk.StringVar(value="3.5")
        ttk.Entry(goal_row, textvariable=self.goal_y_var, width=8).pack(side=tk.LEFT, padx=(0, 16))

        self.show_plot_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(goal_row, text="Show Matplotlib plot after run", variable=self.show_plot_var).pack(
            side=tk.LEFT
        )

        # --- Actions Frame ---
        btn_frame = ttk.Frame(main)
        btn_frame.pack(fill=tk.X, pady=(0, 8))

        self.btn_build_run = ttk.Button(
            btn_frame, text="Build & Run", style="Primary.TButton", command=self._start_build_and_run
        )
        self.btn_build_run.pack(side=tk.LEFT, padx=(0, 6))

        self.btn_build = ttk.Button(btn_frame, text="Build Terrain Only", command=self._start_build_only)
        self.btn_build.pack(side=tk.LEFT, padx=(0, 6))

        self.btn_run = ttk.Button(btn_frame, text="Run Only", command=self._start_run_only)
        self.btn_run.pack(side=tk.LEFT, padx=(0, 6))

        self.btn_stop = ttk.Button(btn_frame, text="Stop", command=self._stop_current, state=tk.DISABLED)
        self.btn_stop.pack(side=tk.LEFT, padx=(0, 16))

        self.btn_compare = ttk.Button(btn_frame, text="Compare Results", command=self._start_compare)
        self.btn_compare.pack(side=tk.LEFT, padx=(0, 6))

        self.btn_results = ttk.Button(btn_frame, text="Open Results", command=self._open_results_folder)
        self.btn_results.pack(side=tk.LEFT)

        # --- Output Log Frame ---
        log_frame = ttk.LabelFrame(main, text="Live Simulation Log", padding=6)
        log_frame.pack(fill=tk.BOTH, expand=True)

        log_inner = ttk.Frame(log_frame)
        log_inner.pack(fill=tk.BOTH, expand=True)

        mono_font = ("Consolas", 9) if platform.system() == "Windows" else ("TkFixedFont", 9)
        self.log_text = tk.Text(
            log_inner,
            height=12,
            wrap=tk.WORD,
            state=tk.DISABLED,
            font=mono_font,
            bg="#1e1e1e",
            fg="#e6e6e6",
            insertbackground="#ffffff",
        )
        scrollbar = ttk.Scrollbar(log_inner, orient=tk.VERTICAL, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scrollbar.set)
        self.log_text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        log_toolbar = ttk.Frame(log_frame)
        log_toolbar.pack(fill=tk.X, pady=(4, 0))
        self.status_var = tk.StringVar(value="Ready")
        ttk.Label(log_toolbar, textvariable=self.status_var).pack(side=tk.LEFT)
        ttk.Button(log_toolbar, text="Clear Log", command=self._clear_log).pack(side=tk.RIGHT)

    def _selected_terrain(self) -> tuple[str, str]:
        selected_label = self.terrain_var.get()
        for label, kind, value in self.terrain_choices:
            if label == selected_label:
                return kind, value
        return "preset", "default"

    def _on_terrain_changed(self, _event=None):
        kind, _ = self._selected_terrain()
        if kind == "custom":
            self.custom_row.pack(fill=tk.X, pady=(0, 4))
        else:
            self.custom_row.pack_forget()

        if kind in ("heightmap", "custom"):
            self.max_height_spin.configure(state="normal")
        else:
            self.max_height_spin.configure(state="disabled")

    def _browse_heightmap(self):
        filepath = filedialog.askopenfilename(
            title="Select Heightmap Image or CSV",
            initialdir=str(PROJECT_ROOT),
            filetypes=[
                ("Heightmaps", "*.png *.jpg *.jpeg *.csv"),
                ("All Files", "*.*"),
            ],
        )
        if filepath:
            self.custom_heightmap_path.set(filepath)

    def _set_running_state(self, running: bool, status_text: str):
        state_idle = tk.DISABLED if running else tk.NORMAL
        self.btn_build_run.configure(state=state_idle)
        self.btn_build.configure(state=state_idle)
        self.btn_run.configure(state=state_idle)
        self.btn_compare.configure(state=state_idle)
        self.btn_stop.configure(state=tk.NORMAL if running else tk.DISABLED)
        self.status_var.set(status_text)

    def _append_log(self, text: str):
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, text)
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def _clear_log(self):
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.delete("1.0", tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def _poll_log_queue(self):
        try:
            while True:
                kind, payload = self.log_queue.get_nowait()
                if kind == "log":
                    self._append_log(payload)
                elif kind == "status":
                    self.status_var.set(payload)
                elif kind == "done":
                    self._set_running_state(False, payload)
        except queue.Empty:
            pass
        self.root.after(80, self._poll_log_queue)

    def _get_build_command(self) -> list[str] | None:
        kind, value = self._selected_terrain()
        cmd = [sys.executable, "-u", str(PROJECT_ROOT / "build_arena.py"), "--rover", self.rover_var.get()]
        if kind == "preset":
            cmd += ["--terrain", value]
        else:
            hm_path = value if kind == "heightmap" else self.custom_heightmap_path.get().strip()
            if not hm_path or not os.path.isfile(hm_path):
                messagebox.showerror("Heightmap Missing", "Please choose a valid heightmap file first.")
                return None
            try:
                max_h = float(self.max_height_var.get())
            except ValueError:
                messagebox.showerror("Invalid Max Height", "Max Height must be a number (e.g., 1.0).")
                return None
            cmd += ["--heightmap", hm_path, "--max-height", str(max_h)]
        return cmd

    def _get_run_command(self) -> list[str] | None:
        try:
            gx = float(self.goal_x_var.get())
            gy = float(self.goal_y_var.get())
        except ValueError:
            messagebox.showerror("Invalid Goal", "Goal X and Goal Y must be valid numbers.")
            return None

        mode = self.mode_var.get()
        cmd = [sys.executable, "-u", str(PROJECT_ROOT / "main_loop.py")]
        if mode == "mock":
            cmd += ["--mock"]
        else:
            cmd += ["--mode", mode, "--map-mode", self.map_mode_var.get(), "--goal", str(gx), str(gy)]

        if not self.show_plot_var.get():
            cmd += ["--no-show"]
        return cmd

    def _reload_scene_in_coppeliasim(self) -> bool:
        if not SCENE_PATH.exists():
            self.log_queue.put(("log", f"[GUI] Scene file not found: {SCENE_PATH}\n"))
            return False

        self.log_queue.put(("status", "Reloading scenes/topocost_arena.ttt in CoppeliaSim..."))
        self.log_queue.put(("log", f"\n[GUI] Reloading scene: {SCENE_PATH}\n"))
        try:
            from coppeliasim_zmqremoteapi_client import RemoteAPIClient

            client = RemoteAPIClient()
            sim = client.require("sim")
            sim.stopSimulation()
            deadline = time.time() + 5.0
            while sim.getSimulationState() != sim.simulation_stopped and time.time() < deadline:
                time.sleep(0.05)
            sim.loadScene(SCENE_PATH.resolve().as_posix())
            self.log_queue.put(("log", "[GUI] Scene reloaded cleanly.\n"))
            return True
        except Exception as exc:
            self.log_queue.put(
                (
                    "log",
                    f"[GUI] Could not connect/reload CoppeliaSim scene: {exc}\n"
                    "[GUI] Make sure CoppeliaSim is open and running!\n",
                )
            )
            return False

    def _run_subprocess(self, cmd: list[str], label: str) -> int:
        self.log_queue.put(("status", label))
        self.log_queue.put(("log", f"\n$ {' '.join(cmd)}\n"))

        env = os.environ.copy()
        env["PYTHONUNBUFFERED"] = "1"

        popen_kwargs: dict = {
            "cwd": str(PROJECT_ROOT),
            "stdout": subprocess.PIPE,
            "stderr": subprocess.STDOUT,
            "text": True,
            "bufsize": 1,
            "env": env,
        }
        if platform.system() == "Windows":
            popen_kwargs["creationflags"] = subprocess.CREATE_NEW_PROCESS_GROUP

        self.proc = subprocess.Popen(cmd, **popen_kwargs)
        assert self.proc.stdout is not None
        for line in self.proc.stdout:
            self.log_queue.put(("log", line))
        rc = self.proc.wait()
        self.proc = None
        return rc

    def _launch_sequence(
        self,
        reload_scene: bool,
        build_cmd: list[str] | None,
        run_cmd: list[str] | None,
        run_label: str | None = None,
    ):
        if self.worker_thread and self.worker_thread.is_alive():
            return
        self.stop_requested = False
        self._set_running_state(True, "Starting...")

        def worker():
            try:
                if reload_scene:
                    ok = self._reload_scene_in_coppeliasim()
                    if not ok or self.stop_requested:
                        self.log_queue.put(("done", "Stopped / CoppeliaSim not connected"))
                        return

                if build_cmd is not None:
                    rc = self._run_subprocess(build_cmd, "Building terrain in CoppeliaSim...")
                    if rc != 0 or self.stop_requested:
                        msg = "Stopped by user" if self.stop_requested else f"Build failed (exit {rc})"
                        self.log_queue.put(("done", msg))
                        return

                if run_cmd is not None:
                    label = run_label or f"simulation ({self.mode_var.get().upper()})"
                    rc = self._run_subprocess(run_cmd, f"Running {label}...")
                    if self.stop_requested:
                        self.log_queue.put(("done", "Stopped by user"))
                    elif rc == 0:
                        self.log_queue.put(("done", f"Finished {label}"))
                    else:
                        self.log_queue.put(("done", f"Exited with code {rc}"))
                    return

                self.log_queue.put(("done", "Terrain built successfully"))
            except Exception as exc:
                self.log_queue.put(("log", f"[GUI Error] {exc}\n"))
                self.log_queue.put(("done", "Error"))

        self.worker_thread = threading.Thread(target=worker, daemon=True)
        self.worker_thread.start()

    def _start_build_and_run(self):
        build_cmd = self._get_build_command()
        if build_cmd is None:
            return
        run_cmd = self._get_run_command()
        if run_cmd is None:
            return
        self._launch_sequence(self.auto_reload_var.get(), build_cmd, run_cmd)

    def _start_build_only(self):
        build_cmd = self._get_build_command()
        if build_cmd is None:
            return
        self._launch_sequence(self.auto_reload_var.get(), build_cmd, None)

    def _start_run_only(self):
        run_cmd = self._get_run_command()
        if run_cmd is None:
            return
        self._launch_sequence(False, None, run_cmd)

    def _start_compare(self):
        cmd = [sys.executable, "-u", str(PROJECT_ROOT / "compare_results.py")]
        self._launch_sequence(False, None, cmd, run_label="results comparison")

    def _stop_current(self):
        self.stop_requested = True
        self.log_queue.put(("log", "\n[GUI] Stop requested...\n"))
        proc = self.proc
        if proc is not None and proc.poll() is None:
            try:
                if platform.system() == "Windows":
                    proc.send_signal(signal.CTRL_BREAK_EVENT)
                else:
                    proc.send_signal(signal.SIGINT)
            except Exception:
                try:
                    proc.terminate()
                except Exception:
                    pass

            # Fallback hard kill if process does not exit within 3 seconds
            def force_stop():
                time.sleep(3.0)
                if proc.poll() is None:
                    try:
                        proc.kill()
                    except Exception:
                        pass
                try:
                    from coppeliasim_zmqremoteapi_client import RemoteAPIClient

                    sim = RemoteAPIClient().require("sim")
                    sim.stopSimulation()
                except Exception:
                    pass

            threading.Thread(target=force_stop, daemon=True).start()

    def _open_results_folder(self):
        RESULTS_DIR.mkdir(exist_ok=True)
        path_str = str(RESULTS_DIR)
        try:
            system = platform.system()
            if system == "Windows":
                os.startfile(path_str)  # type: ignore[attr-defined]
            elif system == "Darwin":
                subprocess.Popen(["open", path_str])
            else:
                subprocess.Popen(["xdg-open", path_str])
        except Exception as exc:
            messagebox.showinfo("Results Folder", f"Results are saved in:\n{path_str}\n\n({exc})")

    def _on_close(self):
        if self.proc is not None and self.proc.poll() is None:
            self._stop_current()
        self.root.destroy()


def main():
    root = tk.Tk()
    TopoCostGUI(root)
    root.mainloop()


if __name__ == "__main__":
    main()
