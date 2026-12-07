"""
TopoCost Autonomous Rover — Control Panel (Cross-Platform: Windows, Linux, macOS)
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

# Clean modern palette (works consistently on Windows, Linux, and macOS)
BG_APP = "#f1f5f9"
BG_HEADER = "#0f172a"
BG_CARD = "#ffffff"
BORDER_CARD = "#cbd5e1"
TEXT_PRIMARY = "#0f172a"
TEXT_MUTED = "#475569"
TEXT_HEADER = "#f8fafc"
TEXT_HEADER_MUTED = "#94a3b8"

ACCENT_PRIMARY = "#059669"
ACCENT_PRIMARY_HOVER = "#047857"
ACCENT_SECONDARY = "#2563eb"
ACCENT_SECONDARY_HOVER = "#1d4ed8"
ACCENT_DANGER = "#dc2626"
ACCENT_DANGER_HOVER = "#b91c1c"
BTN_NEUTRAL = "#e2e8f0"
BTN_NEUTRAL_HOVER = "#cbd5e1"
BTN_DISABLED_BG = "#e2e8f0"
BTN_DISABLED_FG = "#94a3b8"

LOG_BG = "#0f172a"
LOG_FG = "#e2e8f0"


def build_terrain_choices() -> list[tuple[str, str, str]]:
    """Returns list of (display_label, kind, value) where kind is 'preset', 'heightmap', or 'custom'."""
    choices: list[tuple[str, str, str]] = []
    for key, (label, _) in TERRAIN_REGISTRY.items():
        choices.append((f"{label}  ({key})", "preset", key))

    for dem_name, desc in [
        ("mars_1.png", "Mars HiRISE — Aeolian Ripple Field"),
        ("mars_2.png", "Mars HiRISE — Steep Central Massif"),
    ]:
        dem_path = PROJECT_ROOT / dem_name
        if dem_path.exists():
            choices.append((f"{desc}  ({dem_name})", "heightmap", str(dem_path)))

    choices.append(("Custom Heightmap File (PNG / JPG / CSV)...", "custom", ""))
    return choices


class FlatButton(tk.Button):
    """Cross-platform styled flat button with hover and disabled appearance."""

    def __init__(
        self,
        parent,
        text: str,
        command,
        bg: str,
        hover_bg: str,
        fg: str = "#ffffff",
        bold: bool = False,
        padx: int = 14,
        pady: int = 7,
    ):
        font_family = "Segoe UI" if platform.system() == "Windows" else "TkDefaultFont"
        font = (font_family, 9, "bold" if bold else "normal")
        super().__init__(
            parent,
            text=text,
            command=command,
            bg=bg,
            fg=fg,
            activebackground=hover_bg,
            activeforeground=fg,
            disabledforeground=BTN_DISABLED_FG,
            relief=tk.FLAT,
            bd=0,
            highlightthickness=0,
            cursor="hand2",
            font=font,
            padx=padx,
            pady=pady,
        )
        self._normal_bg = bg
        self._hover_bg = hover_bg
        self._normal_fg = fg
        self.bind("<Enter>", self._on_enter)
        self.bind("<Leave>", self._on_leave)

    def _on_enter(self, _event):
        if str(self["state"]) != "disabled":
            self.configure(bg=self._hover_bg)

    def _on_leave(self, _event):
        if str(self["state"]) != "disabled":
            self.configure(bg=self._normal_bg)

    def set_enabled(self, enabled: bool):
        if enabled:
            self.configure(state=tk.NORMAL, bg=self._normal_bg, fg=self._normal_fg, cursor="hand2")
        else:
            self.configure(state=tk.DISABLED, bg=BTN_DISABLED_BG, fg=BTN_DISABLED_FG, cursor="arrow")


class TopoCostGUI:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("TopoCost — Autonomous Rover Control")
        self.root.configure(bg=BG_APP)
        self.root.minsize(760, 600)

        self.proc: subprocess.Popen | None = None
        self.worker_thread: threading.Thread | None = None
        self.stop_requested = False
        self.log_queue: queue.Queue[tuple[str, str]] = queue.Queue()

        self.terrain_choices = build_terrain_choices()
        self.custom_heightmap_path = tk.StringVar(value="")

        self.ui_font = "Segoe UI" if platform.system() == "Windows" else "TkDefaultFont"
        self.mono_font = "Consolas" if platform.system() == "Windows" else "TkFixedFont"

        self._setup_ttk_style()
        self._build_ui()
        self._on_terrain_changed()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._poll_log_queue()

    def _setup_ttk_style(self):
        style = ttk.Style()
        if "clam" in style.theme_names():
            style.theme_use("clam")

        style.configure("Card.TRadiobutton", background=BG_CARD, foreground=TEXT_PRIMARY, font=(self.ui_font, 9))
        style.map("Card.TRadiobutton", background=[("active", BG_CARD)])
        style.configure("Card.TCheckbutton", background=BG_CARD, foreground=TEXT_PRIMARY, font=(self.ui_font, 9))
        style.map("Card.TCheckbutton", background=[("active", BG_CARD)])
        style.configure("Clean.TCombobox", fieldbackground="#ffffff", background="#ffffff", padding=4)
        style.configure("Clean.TEntry", fieldbackground="#ffffff", padding=4)
        style.configure("Clean.TSpinbox", fieldbackground="#ffffff", padding=3)

    def _make_card(self, parent, title: str) -> tk.Frame:
        outer = tk.Frame(parent, bg=BG_CARD, highlightbackground=BORDER_CARD, highlightthickness=1)
        header = tk.Frame(outer, bg=BG_CARD)
        header.pack(fill=tk.X, padx=14, pady=(11, 6))
        tk.Label(
            header,
            text=title,
            bg=BG_CARD,
            fg=TEXT_PRIMARY,
            font=(self.ui_font, 10, "bold"),
        ).pack(side=tk.LEFT)
        tk.Frame(outer, bg="#e2e8f0", height=1).pack(fill=tk.X, padx=14)
        body = tk.Frame(outer, bg=BG_CARD)
        body.pack(fill=tk.BOTH, expand=True, padx=14, pady=(10, 12))
        return outer, body

    def _build_ui(self):
        # --- Top Header Banner ---
        header = tk.Frame(self.root, bg=BG_HEADER, padx=18, pady=14)
        header.pack(fill=tk.X)

        title_col = tk.Frame(header, bg=BG_HEADER)
        title_col.pack(side=tk.LEFT, fill=tk.X, expand=True)
        tk.Label(
            title_col,
            text="TopoCost Autonomous Rover",
            bg=BG_HEADER,
            fg=TEXT_HEADER,
            font=(self.ui_font, 14, "bold"),
        ).pack(anchor=tk.W)
        tk.Label(
            title_col,
            text="CoppeliaSim 4WD Elevation-Aware Path Planning Control Panel",
            bg=BG_HEADER,
            fg=TEXT_HEADER_MUTED,
            font=(self.ui_font, 9),
        ).pack(anchor=tk.W, pady=(2, 0))

        self.status_badge = tk.Label(
            header,
            text="●  Ready",
            bg="#1e293b",
            fg="#34d399",
            font=(self.ui_font, 9, "bold"),
            padx=12,
            pady=5,
        )
        self.status_badge.pack(side=tk.RIGHT, anchor=tk.CENTER)

        # --- Main Container ---
        content = tk.Frame(self.root, bg=BG_APP, padx=16, pady=14)
        content.pack(fill=tk.BOTH, expand=True)

        # --- 2-Column Config Grid ---
        cards_row = tk.Frame(content, bg=BG_APP)
        cards_row.pack(fill=tk.X, pady=(0, 12))
        cards_row.columnconfigure(0, weight=1, uniform="cards")
        cards_row.columnconfigure(1, weight=1, uniform="cards")

        # Left Card: Terrain & Rover
        left_card, left_body = self._make_card(cards_row, "Environment & Rover")
        left_card.grid(row=0, column=0, sticky="nsew", padx=(0, 6))

        tk.Label(left_body, text="Terrain", bg=BG_CARD, fg=TEXT_MUTED, font=(self.ui_font, 8, "bold")).pack(
            anchor=tk.W
        )
        self.terrain_var = tk.StringVar(value=self.terrain_choices[0][0])
        self.terrain_combo = ttk.Combobox(
            left_body,
            textvariable=self.terrain_var,
            values=[c[0] for c in self.terrain_choices],
            state="readonly",
            style="Clean.TCombobox",
        )
        self.terrain_combo.pack(fill=tk.X, pady=(3, 8))
        self.terrain_combo.bind("<<ComboboxSelected>>", self._on_terrain_changed)

        # Conditional custom heightmap picker
        self.custom_row = tk.Frame(left_body, bg=BG_CARD)
        ttk.Entry(self.custom_row, textvariable=self.custom_heightmap_path, style="Clean.TEntry").pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6)
        )
        FlatButton(
            self.custom_row,
            text="Browse",
            command=self._browse_heightmap,
            bg=BTN_NEUTRAL,
            hover_bg=BTN_NEUTRAL_HOVER,
            fg=TEXT_PRIMARY,
            padx=10,
            pady=4,
        ).pack(side=tk.LEFT)

        # Conditional max height row (shown for heightmaps / DEMs)
        self.max_height_row = tk.Frame(left_body, bg=BG_CARD)
        tk.Label(
            self.max_height_row,
            text="Heightmap Peak (m):",
            bg=BG_CARD,
            fg=TEXT_MUTED,
            font=(self.ui_font, 9),
        ).pack(side=tk.LEFT, padx=(0, 8))
        self.max_height_var = tk.StringVar(value="1.2")
        self.max_height_spin = ttk.Spinbox(
            self.max_height_row,
            from_=0.2,
            to=3.0,
            increment=0.1,
            textvariable=self.max_height_var,
            width=7,
            style="Clean.TSpinbox",
        )
        self.max_height_spin.pack(side=tk.LEFT)

        tk.Label(left_body, text="Rover Platform", bg=BG_CARD, fg=TEXT_MUTED, font=(self.ui_font, 8, "bold")).pack(
            anchor=tk.W, pady=(4, 2)
        )
        tk.Label(
            left_body,
            text="Robotnik Summit XL (4WD Independent Suspension)",
            bg=BG_CARD,
            fg=TEXT_PRIMARY,
            font=(self.ui_font, 9),
        ).pack(anchor=tk.W, pady=(0, 8))

        self.auto_reload_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(
            left_body,
            text="Full scene reload before building terrain",
            variable=self.auto_reload_var,
            style="Card.TCheckbutton",
        ).pack(anchor=tk.W)

        # Right Card: Planner & Navigation
        right_card, right_body = self._make_card(cards_row, "Planner & Navigation")
        right_card.grid(row=0, column=1, sticky="nsew", padx=(6, 0))

        tk.Label(right_body, text="Cost Function", bg=BG_CARD, fg=TEXT_MUTED, font=(self.ui_font, 8, "bold")).pack(
            anchor=tk.W, pady=(0, 3)
        )
        self.mode_var = tk.StringVar(value="topocost")
        cost_row = tk.Frame(right_body, bg=BG_CARD)
        cost_row.pack(fill=tk.X, pady=(0, 6))
        ttk.Radiobutton(
            cost_row,
            text="TopoCost (Green)",
            variable=self.mode_var,
            value="topocost",
            style="Card.TRadiobutton",
        ).pack(side=tk.LEFT, padx=(0, 10))
        ttk.Radiobutton(
            cost_row,
            text="Baseline (Red)",
            variable=self.mode_var,
            value="baseline",
            style="Card.TRadiobutton",
        ).pack(side=tk.LEFT, padx=(0, 10))
        ttk.Radiobutton(
            cost_row,
            text="Mock Test",
            variable=self.mode_var,
            value="mock",
            style="Card.TRadiobutton",
        ).pack(side=tk.LEFT)

        tk.Label(right_body, text="Search Planner", bg=BG_CARD, fg=TEXT_MUTED, font=(self.ui_font, 8, "bold")).pack(
            anchor=tk.W, pady=(0, 3)
        )
        self.planner_var = tk.StringVar(value="dstar_lite")
        planner_row = tk.Frame(right_body, bg=BG_CARD)
        planner_row.pack(fill=tk.X, pady=(0, 6))
        ttk.Radiobutton(
            planner_row,
            text="D* Lite (Incremental Replanning)",
            variable=self.planner_var,
            value="dstar_lite",
            style="Card.TRadiobutton",
        ).pack(side=tk.LEFT, padx=(0, 12))
        ttk.Radiobutton(
            planner_row,
            text="Repeated A*",
            variable=self.planner_var,
            value="astar",
            style="Card.TRadiobutton",
        ).pack(side=tk.LEFT)

        tk.Label(right_body, text="Elevation Map Source", bg=BG_CARD, fg=TEXT_MUTED, font=(self.ui_font, 8, "bold")).pack(
            anchor=tk.W, pady=(0, 3)
        )
        self.map_mode_var = tk.StringVar(value="hybrid")
        ttk.Radiobutton(
            right_body,
            text="Hybrid  (Global DEM + Live Camera Obstacles)",
            variable=self.map_mode_var,
            value="hybrid",
            style="Card.TRadiobutton",
        ).pack(anchor=tk.W, pady=1)
        ttk.Radiobutton(
            right_body,
            text="Onboard Camera Only  (Blind Start)",
            variable=self.map_mode_var,
            value="local",
            style="Card.TRadiobutton",
        ).pack(anchor=tk.W, pady=(1, 8))

        goal_row = tk.Frame(right_body, bg=BG_CARD)
        goal_row.pack(fill=tk.X)
        tk.Label(goal_row, text="Goal X:", bg=BG_CARD, fg=TEXT_MUTED, font=(self.ui_font, 9)).pack(side=tk.LEFT)
        self.goal_x_var = tk.StringVar(value="3.5")
        ttk.Entry(goal_row, textvariable=self.goal_x_var, width=6, style="Clean.TEntry").pack(
            side=tk.LEFT, padx=(4, 10)
        )
        tk.Label(goal_row, text="Goal Y:", bg=BG_CARD, fg=TEXT_MUTED, font=(self.ui_font, 9)).pack(side=tk.LEFT)
        self.goal_y_var = tk.StringVar(value="3.5")
        ttk.Entry(goal_row, textvariable=self.goal_y_var, width=6, style="Clean.TEntry").pack(
            side=tk.LEFT, padx=(4, 12)
        )
        self.show_plot_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(
            goal_row, text="Show plot", variable=self.show_plot_var, style="Card.TCheckbutton"
        ).pack(side=tk.LEFT)

        # --- Action Bar ---
        action_bar = tk.Frame(content, bg=BG_APP)
        action_bar.pack(fill=tk.X, pady=(0, 12))

        self.btn_build_run = FlatButton(
            action_bar,
            text="▶  Build & Run",
            command=self._start_build_and_run,
            bg=ACCENT_PRIMARY,
            hover_bg=ACCENT_PRIMARY_HOVER,
            bold=True,
            padx=18,
            pady=8,
        )
        self.btn_build_run.pack(side=tk.LEFT, padx=(0, 8))

        self.btn_build = FlatButton(
            action_bar,
            text="Build Terrain",
            command=self._start_build_only,
            bg=ACCENT_SECONDARY,
            hover_bg=ACCENT_SECONDARY_HOVER,
            padx=14,
            pady=8,
        )
        self.btn_build.pack(side=tk.LEFT, padx=(0, 8))

        self.btn_run = FlatButton(
            action_bar,
            text="Run Only",
            command=self._start_run_only,
            bg=BTN_NEUTRAL,
            hover_bg=BTN_NEUTRAL_HOVER,
            fg=TEXT_PRIMARY,
            padx=14,
            pady=8,
        )
        self.btn_run.pack(side=tk.LEFT, padx=(0, 8))

        self.btn_stop = FlatButton(
            action_bar,
            text="■  Stop",
            command=self._stop_current,
            bg=ACCENT_DANGER,
            hover_bg=ACCENT_DANGER_HOVER,
            bold=True,
            padx=14,
            pady=8,
        )
        self.btn_stop.set_enabled(False)
        self.btn_stop.pack(side=tk.LEFT, padx=(0, 8))

        self.btn_drop_obs = FlatButton(
            action_bar,
            text="+ Drop Obstacle",
            command=self._drop_obstacle_ahead,
            bg="#d97706",
            hover_bg="#b45309",
            bold=True,
            padx=12,
            pady=8,
        )
        self.btn_drop_obs.pack(side=tk.LEFT)

        self.btn_results = FlatButton(
            action_bar,
            text="Open Results",
            command=self._open_results_folder,
            bg=BTN_NEUTRAL,
            hover_bg=BTN_NEUTRAL_HOVER,
            fg=TEXT_PRIMARY,
            padx=12,
            pady=8,
        )
        self.btn_results.pack(side=tk.RIGHT)

        self.btn_compare = FlatButton(
            action_bar,
            text="Compare Results",
            command=self._start_compare,
            bg=BTN_NEUTRAL,
            hover_bg=BTN_NEUTRAL_HOVER,
            fg=TEXT_PRIMARY,
            padx=12,
            pady=8,
        )
        self.btn_compare.pack(side=tk.RIGHT, padx=(0, 8))

        self.btn_clear_paths = FlatButton(
            action_bar,
            text="Clear Paths",
            command=self._clear_paths_in_sim,
            bg=BTN_NEUTRAL,
            hover_bg=BTN_NEUTRAL_HOVER,
            fg=TEXT_PRIMARY,
            padx=12,
            pady=8,
        )
        self.btn_clear_paths.pack(side=tk.RIGHT, padx=(0, 8))

        # --- Live Console Card ---
        log_card, log_body = self._make_card(content, "Live Console Output")
        log_card.pack(fill=tk.BOTH, expand=True)

        log_wrap = tk.Frame(log_body, bg=LOG_BG)
        log_wrap.pack(fill=tk.BOTH, expand=True)

        self.log_text = tk.Text(
            log_wrap,
            height=11,
            wrap=tk.WORD,
            state=tk.DISABLED,
            font=(self.mono_font, 9),
            bg=LOG_BG,
            fg=LOG_FG,
            insertbackground="#ffffff",
            relief=tk.FLAT,
            padx=10,
            pady=8,
        )
        self.log_text.tag_configure("cmd", foreground="#38bdf8")
        self.log_text.tag_configure("ok", foreground="#34d399")
        self.log_text.tag_configure("err", foreground="#f87171")

        scrollbar = ttk.Scrollbar(log_wrap, orient=tk.VERTICAL, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scrollbar.set)
        self.log_text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        footer = tk.Frame(log_body, bg=BG_CARD)
        footer.pack(fill=tk.X, pady=(8, 0))
        tk.Label(
            footer,
            text="Tip: Keep CoppeliaSim open (Stopped) — Python controls start, stepping, and stop automatically.",
            bg=BG_CARD,
            fg=TEXT_MUTED,
            font=(self.ui_font, 8),
        ).pack(side=tk.LEFT)
        FlatButton(
            footer,
            text="Clear Log",
            command=self._clear_log,
            bg=BTN_NEUTRAL,
            hover_bg=BTN_NEUTRAL_HOVER,
            fg=TEXT_PRIMARY,
            padx=10,
            pady=3,
        ).pack(side=tk.RIGHT)

    def _selected_terrain(self) -> tuple[str, str]:
        selected_label = self.terrain_var.get()
        for label, kind, value in self.terrain_choices:
            if label == selected_label:
                return kind, value
        return "preset", "default"

    def _on_terrain_changed(self, _event=None):
        kind, _ = self._selected_terrain()
        if kind == "custom":
            self.custom_row.pack(fill=tk.X, pady=(0, 6), after=self.terrain_combo)
        else:
            self.custom_row.pack_forget()

        if kind in ("heightmap", "custom"):
            anchor = self.custom_row if kind == "custom" else self.terrain_combo
            self.max_height_row.pack(fill=tk.X, pady=(0, 6), after=anchor)
        else:
            self.max_height_row.pack_forget()

    def _set_status(self, text: str, level: str = "ready"):
        colors = {
            "ready": ("#34d399", f"●  {text}"),
            "running": ("#fbbf24", f"●  {text}"),
            "error": ("#f87171", f"●  {text}"),
        }
        fg, label = colors.get(level, ("#34d399", f"●  {text}"))
        self.status_badge.configure(text=label, fg=fg)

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

    def _set_running_state(self, running: bool, status_text: str, level: str = "ready"):
        self.btn_build_run.set_enabled(not running)
        self.btn_build.set_enabled(not running)
        self.btn_run.set_enabled(not running)
        self.btn_compare.set_enabled(not running)
        self.btn_clear_paths.set_enabled(not running)
        self.btn_stop.set_enabled(running)
        self._set_status(status_text, "running" if running else level)

    def _append_log(self, text: str):
        self.log_text.configure(state=tk.NORMAL)
        tag = None
        if text.lstrip().startswith("$ "):
            tag = "cmd"
        elif "Goal reached" in text or "Saved " in text or "Finished" in text:
            tag = "ok"
        elif "Error" in text or "Traceback" in text or "failed" in text.lower():
            tag = "err"
        if tag:
            self.log_text.insert(tk.END, text, tag)
        else:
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
                    self._set_status(payload, "running")
                elif kind == "done":
                    status_msg, level = payload
                    self._set_running_state(False, status_msg, level)
        except queue.Empty:
            pass
        self.root.after(80, self._poll_log_queue)

    def _get_build_command(self) -> list[str] | None:
        kind, value = self._selected_terrain()
        cmd = [sys.executable, "-u", str(PROJECT_ROOT / "build_arena.py"), "--rover", "summit"]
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
                messagebox.showerror("Invalid Height", "Heightmap Peak must be a number (e.g., 1.2).")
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
            cmd += [
                "--mode", mode,
                "--planner", self.planner_var.get(),
                "--map-mode", self.map_mode_var.get(),
                "--goal", str(gx), str(gy),
            ]

        if not self.show_plot_var.get():
            cmd += ["--no-show"]
        return cmd

    def _reload_scene_in_coppeliasim(self) -> bool:
        if not SCENE_PATH.exists():
            self.log_queue.put(("log", f"[GUI] Scene file not found: {SCENE_PATH}\n"))
            return False

        self.log_queue.put(("status", "Reloading scene..."))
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
                    f"[GUI Error] Could not connect/reload CoppeliaSim scene: {exc}\n"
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
                        self.log_queue.put(("done", ("CoppeliaSim not connected", "error")))
                        return

                if build_cmd is not None:
                    rc = self._run_subprocess(build_cmd, "Building terrain...")
                    if rc != 0 or self.stop_requested:
                        msg = ("Stopped", "ready") if self.stop_requested else (f"Build failed ({rc})", "error")
                        self.log_queue.put(("done", msg))
                        return

                if run_cmd is not None:
                    label = run_label or f"{self.mode_var.get().upper()} run"
                    rc = self._run_subprocess(run_cmd, f"Running {label}...")
                    if self.stop_requested:
                        self.log_queue.put(("done", ("Stopped", "ready")))
                    elif rc == 0:
                        self.log_queue.put(("done", (f"Completed {label}", "ready")))
                    else:
                        self.log_queue.put(("done", (f"Error (exit {rc})", "error")))
                    return

                self.log_queue.put(("done", ("Terrain ready", "ready")))
            except Exception as exc:
                self.log_queue.put(("log", f"[GUI Error] {exc}\n"))
                self.log_queue.put(("done", ("Error", "error")))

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
        self._launch_sequence(False, None, cmd, run_label="comparison")

    def _clear_paths_in_sim(self):
        if self.worker_thread and self.worker_thread.is_alive():
            return
        self._set_running_state(True, "Clearing paths...")

        def worker():
            try:
                from coppeliasim_zmqremoteapi_client import RemoteAPIClient
                from src.controller import clear_all_paths_3d

                sim = RemoteAPIClient().require("sim")
                removed = clear_all_paths_3d(sim)
                self.log_queue.put(
                    ("log", f"\n[GUI] Cleared {removed} 3D path line(s) in CoppeliaSim.\n")
                )
                self.log_queue.put(("done", ("Paths cleared", "ready")))
            except Exception as exc:
                self.log_queue.put(("log", f"\n[GUI Error] Could not clear paths: {exc}\n"))
                self.log_queue.put(("done", ("CoppeliaSim not connected", "error")))

        self.worker_thread = threading.Thread(target=worker, daemon=True)
        self.worker_thread.start()

    def _drop_obstacle_ahead(self):
        """Drops an unmapped 0.6x0.6x0.6m boulder/crate ~2.1m directly ahead of the rover in CoppeliaSim."""

        def worker():
            try:
                import math
                import numpy as np
                from coppeliasim_zmqremoteapi_client import RemoteAPIClient
                from src.config import world_to_grid

                sim = RemoteAPIClient().require("sim")
                rover_h = None
                for alias in ("/RobotnikSummitXL", "/TopoRover", "/PioneerP3DX"):
                    try:
                        rover_h = sim.getObject(alias)
                        break
                    except Exception:
                        continue
                if rover_h is None:
                    self.log_queue.put(("log", "\n[GUI Error] No rover found in CoppeliaSim.\n"))
                    return

                m = sim.getObjectMatrix(rover_h, sim.handle_world)
                rx, ry, rz = m[3], m[7], m[11]
                yaw = math.atan2(m[4], m[0])

                # Place obstacle 2.1m directly ahead of rover along its current heading
                ox = max(-4.2, min(4.2, rx + 2.1 * math.cos(yaw)))
                oy = max(-4.2, min(4.2, ry + 2.1 * math.sin(yaw)))

                ground_z = 0.0
                gt_path = PROJECT_ROOT / "ground_truth_elevation.npy"
                if gt_path.exists():
                    gt = np.load(str(gt_path))
                    rr, cc = world_to_grid(ox, oy)
                    ground_z = float(gt[rr, cc])

                obs = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [0.55, 0.55, 0.65], 0)
                sim.setObjectAlias(obs, f"DynamicObstacle_{int(time.time() * 10) % 10000}")
                sim.setObjectInt32Param(obs, sim.shapeintparam_static, 1)
                sim.setObjectInt32Param(obs, sim.shapeintparam_respondable, 1)
                sim.setObjectInt32Param(obs, sim.shapeintparam_respondable_mask, 0xFFFF)
                sim.setShapeColor(obs, None, sim.colorcomponent_ambient_diffuse, [0.95, 0.38, 0.08])
                sim.setObjectPosition(obs, [ox, oy, ground_z + 0.32], sim.handle_world)

                self.log_queue.put(
                    (
                        "log",
                        f"\n[GUI] Dropped unmapped obstacle at ({ox:.2f}, {oy:.2f}, z={ground_z + 0.32:.2f}) — "
                        "watch DepthCamera + D* Lite replan around it!\n",
                    )
                )
            except Exception as exc:
                self.log_queue.put(("log", f"\n[GUI Error] Could not drop obstacle: {exc}\n"))

        threading.Thread(target=worker, daemon=True).start()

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
