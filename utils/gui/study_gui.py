#!/usr/bin/env python3
"""Two-window experiment console: python -m utils.gui.study_gui [--demo]."""
from __future__ import annotations

import argparse
from copy import deepcopy
from dataclasses import asdict
from datetime import datetime
import json
import math
import os
from pathlib import Path
import queue
import sys
import time
import tkinter as tk
from tkinter import ttk
from zoneinfo import ZoneInfo

if __name__ == "__main__":
    # Limit mesh rendering before NumPy initializes OpenBLAS so ROS callbacks keep up.
    os.environ["OPENBLAS_NUM_THREADS"] = "1"

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from utils.paths import GUI_CONFIG_FILE, PROJECT_ROOT, STUDY_DATA_DIR
from utils.gui.mesh_view import MeshView, mesh_asset_path
from utils.gui.advisor_layout import AdvisorBody
from utils.gui.force_visualization import ForceWaveformView
from utils.gui.force_release import grip_observation
from utils.gui.responsive import ResponsiveFonts
from utils.gui.rest import (
    DEFAULT_AXIAL_ERROR_MAX_EXCEEDANCE_RATIO, DEFAULT_AXIAL_ERROR_THRESHOLD_DEG,
    DEFAULT_HOLD_NEUTRAL_SEC, DEFAULT_MICRO_GAIT_FORCE_THRESHOLD_N, DEFAULT_REGRASP_SEC,
    DEFAULT_RELEASE_FORCE_THRESHOLD_N,
    RestCountdown, load_study_settings,
)
from utils.gui.rest_view import REST_TITLES, RestCountdownView
from utils.gui.shutdown import ShutdownSignals
from utils.gui.study_progress import StudyProgress
from utils.gui.study_model import (
    DEFAULT_NEUTRAL_DEG, PROTOCOL_TASKS, RotationAxisTracker, RotationCounter, load_trials, trials_for_user,
    relative_rotation,
)
from utils.gui.study_io import (
    FINGERS, SENSORS, FORCE_TOPICS, RAW_TOPICS, STALE_SEC, ROSBridge, TrialWriter, PreviewWriter,
    create_session, create_trial_directory, validate_user, utc_now,
    archive_trial_directory, force_bias_record, unique_directory,
)

NAVY = "#0E1726"
INK = "#17273D"
MUTED = "#65758A"
TEAL = "#147D79"
LIGHT = "#F0F4F7"
PARTICIPANT_BG = "#FFFFFF"
TASK_NAMES = {"roll": "Roll", "pitch": "Pitch", "yaw": "Yaw", "finger_gating": "Finger gaiting"}


def report(message, error=False):
    """A closed terminal/pipe must not interrupt data or resource cleanup."""
    try:
        print(f"Study GUI: {message}", file=sys.stderr if error else sys.stdout, flush=True)
    except (OSError, ValueError):
        pass


def _neutral_text(degrees: float) -> str:
    """Show the same threshold in both windows without rounding the editable value."""
    return str(degrees).removesuffix(".0")


class ForceChart(tk.Canvas):
    """Three horizontal finger-force magnitude bars with sign colors."""

    POSITIVE_COLOR = "#DC2626"
    NEGATIVE_COLOR = "#2563EB"
    ZERO_COLOR = "#94A3B8"

    def __init__(self, master, *, force_limit_n=10.0):
        super().__init__(master, background="white", highlightthickness=0, height=110, width=280)
        self.force_limit_n = float(force_limit_n)
        self.font_scale = 1.0
        self.bind("<Configure>", lambda _: self.draw(self.last))
        self.last = None

    def set_font_scale(self, scale):
        self.font_scale = scale
        self.configure(height=round(110 * scale))
        self.draw(self.last)

    def draw(self, values):
        self.last = values
        self.delete("all")
        w, h = self.winfo_width(), self.winfo_height()
        if w < 80 or h < 65:
            return
        s = self.font_scale
        heading_height = 25 * s
        row_height = max(8, (h - heading_height - 5 * s) / 3)
        text_scale = min(s, max(.7, row_height / 14))
        def font(size, bold=False):
            return ("DejaVu Sans", max(7, round(size * text_scale)), "bold" if bold else "normal")
        bar_left, bar_right = 43 * s, max(43 * s + 8, w - 66 * s)
        self.create_text(12 * s, 10 * s, text="FORCE · N", anchor="w", fill=MUTED, font=font(9, True))
        self.create_text(w - 12 * s, 10 * s, text=f"0-{self.force_limit_n:g}", anchor="e",
                         fill=MUTED, font=font(8))
        half_bar_height = max(2, min(7 * s, row_height * .3))
        for axis in range(3):
            y = heading_height + (axis + .5) * row_height
            self.create_rectangle(bar_left, y - half_bar_height, bar_right, y + half_bar_height,
                                  fill="#EDF1F5", outline="", tags="bar-track")
            value = None if values is None else values[axis]
            if value is not None and not math.isfinite(value):
                value = None
            color = self.ZERO_COLOR
            if value is not None:
                color = (self.POSITIVE_COLOR if value > 0 else
                         self.NEGATIVE_COLOR if value < 0 else self.ZERO_COLOR)
                fraction = min(1.0, abs(value) / self.force_limit_n)
                self.create_rectangle(bar_left, y - half_bar_height,
                                      bar_left + fraction * (bar_right - bar_left), y + half_bar_height,
                                      fill=color, outline="", tags="magnitude-bar")
            self.create_text(12 * s, y, text="F" + "xyz"[axis],
                             anchor="w", fill=INK, font=font(9, True))
            self.create_text(w - 12 * s, y, text="—" if value is None else f"{value:+.2f}",
                             anchor="e", fill=MUTED if value is None else color, font=font(9))


class StudyApplication:
    def __init__(self, root, args, shutdown_signals=None):
        self.root, self.args = root, args
        self.shutdown_signals = shutdown_signals
        self.close_reason = "closed"
        self.shutdown_complete = False
        self.shutdown_ok = True
        self.lookup_trials = load_trials(args.protocol)
        self.user_assignments = json.loads(args.user_assignments.read_text(encoding="utf-8-sig"))
        self.task_sets = json.loads(args.task_sets.read_text(encoding="utf-8-sig"))
        if not isinstance(self.user_assignments, dict) or not self.user_assignments:
            raise ValueError("User assignments must be a nonempty JSON object.")
        for user in self.user_assignments:
            validate_user(user)
        self._load_user_protocol(next(iter(self.user_assignments)))
        settings = load_study_settings(args.rest_config)
        args.sensor4_only = args.demo and settings.demo_sensor4_only
        self.rest_times = settings.rest_times
        self.formal_target_cycles = settings.formal_target_cycles
        self.training_target_cycles = settings.training_target_cycles
        self.configured_neutral_deg_by_task = {
            task: settings.neutral_deg_for(task) for task in PROTOCOL_TASKS.values()
        }
        self.pickup_sec = settings.pickup_sec
        self.regrasp_sec = settings.regrasp_sec
        self.hold_neutral_sec = settings.hold_neutral_sec
        self.preparation_sec = self.pickup_sec + self.hold_neutral_sec
        self.force_limit_n = settings.force_limit_n
        self.torque_limit_nmm = settings.torque_limit_nmm
        self.release_force_threshold_n = settings.release_force_threshold_n
        self.micro_gait_force_threshold_n = settings.micro_gait_force_threshold_n
        self.axial_error_threshold_deg = settings.axial_error_threshold_deg
        self.axial_error_max_exceedance_ratio = settings.axial_error_max_exceedance_ratio
        self.display_initial_rotation = settings.display_initial_rotation.copy()
        simulated_poses = args.demo and not self.sensor4_only
        self.gui_config_metadata = {
            "gui_config_file": str(args.rest_config),
            "display_initial_rotation": self.display_initial_rotation.tolist(),
            "formal_target_cycles": self.formal_target_cycles,
            "training_target_cycles": self.training_target_cycles,
            "configured_neutral_deg": settings.neutral_deg,
            "configured_neutral_deg_by_task": self.configured_neutral_deg_by_task,
            "sensor4_only": self.sensor4_only,
            "orientation_source": "simulated" if simulated_poses else "live_sensor4_tf",
            "force_source": "disabled" if self.sensor4_only else "simulated" if args.demo else "live",
            "configured_tf_wait_tolerance_ms": settings.tf_wait_tolerance_ms,
            "pose_acquisition_mode": "simulated" if simulated_poses else "tf_subscription",
            "configured_pose_rate_hz": settings.pose_rate_hz if simulated_poses else None,
            "configured_nidaq_sample_rate_hz": settings.nidaq_sample_rate_hz,
            "configured_labjack_sample_rate_hz": settings.labjack_sample_rate_hz,
            "configured_object_from_sensor4_mm": (settings.object_from_sensor4.tolist()
                                                  if settings.object_from_sensor4 is not None else None),
            "release_force_threshold_n": settings.release_force_threshold_n,
            "regrasp_sec": self.regrasp_sec,
            "rotation_cycle_quality": self._cycle_quality_metadata(),
            "preparation_seconds": {"pickup": self.pickup_sec, "hold_neutral": self.hold_neutral_sec},
            "advisor_chart_limits": {
                "force_limit_n": self.force_limit_n,
                "torque_limit_nmm": self.torque_limit_nmm,
                "range_mode": "absolute_magnitude", "orientation": "horizontal",
                "positive_color": "red", "negative_color": "blue",
            },
        }
        self.rest_countdown = None
        self.rest_next_index = None
        self.rest_user = None
        self.rest_screen_visible = False
        self.rest_skipped = False
        self.rest_skipped_at = None
        self.zone = ZoneInfo(args.timezone)
        self.alignment = settings.sensor4_from_object.copy()
        self.index, self.state = 0, "ready"
        self.baseline = None
        self._display_baseline = None
        self._display_baseline_source_timestamp = None
        self._display_reference_frame = None
        self._display_last_arrival = None
        self._display_rotation = np.eye(3)
        self._display_tracking = True
        self._preparation_layout = False
        self._neutral_reset_arrival = None
        self._neutral_reset_events = []
        self.counter = self._new_rotation_counter(self.configured_neutral_deg_by_task[self.trial.task])
        self.axis_tracker = None
        self._measured_axis_pose = None
        self.manual_count = 0
        self.angle = 0.0
        self._reset_force_release()
        self.rotation = np.eye(3)
        self.started = None
        self.session_path = self.session_user = None
        self.session_metadata_path = None
        self.writer = None
        self._restart_pending = None
        self.trial_path = None
        self.closing = False
        self.participant_start_error = False
        self._participant_force_bias_error = False
        self._trial_force_bias_request = None
        self._trial_force_bias_approval = None
        self._trial_finger_frame_bias_requests = {}
        self._trial_finger_frame_bias_approvals = {}
        self._participant_finger_frame_bias_error = False
        self._space_held = False
        self._space_release = None
        self.previous_tracking = False
        self.tracking_interruptions = 0
        self.last_pose_drops = 0
        self.ft_interruptions = {finger: 0 for finger in FINGERS}
        self.ft_stale = {finger: False for finger in FINGERS}
        self.quality_issues = []
        self.events = queue.Queue()
        self.waveform_view = None
        self._waveform_last_refresh = None
        self.user = tk.StringVar(value=self.protocol_user)
        self.selection = tk.StringVar()
        self.neutral_by_task = {task: tk.StringVar(value=_neutral_text(angle))
                                for task, angle in self.configured_neutral_deg_by_task.items()}
        self.neutral = self.neutral_by_task[self.trial.task]
        self.require_ft = tk.BooleanVar(value=not self.sensor4_only)
        self.record_demo_data = tk.BooleanVar(value=True)
        self.record_demo_box = None
        self.force_bias_label = tk.StringVar(value="Sensor 4 test · ATI disabled" if self.sensor4_only else
                                            "Demo · simulated force data" if args.demo else
                                            "Waiting for the force processor…")
        self.finger_frame_label = tk.StringVar(value="Finger frames · waiting for the force processor")
        self.notice = tk.StringVar(value="Sensor 4 test: connecting to live TF; ATI is disabled." if self.sensor4_only else
                                  "Demo mode: simulated orientation and force data." if args.demo else "Connecting to ROS 2…")
        self.start_label = tk.StringVar(value="—")
        self.folder_label = tk.StringVar(value="Participant and trial folders are created when recording starts.")
        self.status_label = tk.StringVar(value="READY")
        self.count_label = tk.StringVar(value=f"0 / {self.target_cycles}")
        self.pose_label = tk.StringVar(value="Sensor 4 · waiting")
        self.axis_motion_label = tk.StringVar(value="Axis error: — · Start trial to measure")
        self._build_researcher()
        self._build_participant()
        self._resume_study()
        self.advisor_fonts = ResponsiveFonts(root, base_size=(1240, 1080), on_scale=self._scale_advisor)
        self.participant_fonts = ResponsiveFonts(self.participant, base_size=(1000, 850), on_scale=self._scale_participant)
        for window in (root, self.participant):
            window.bind("<F11>", lambda _, w=window: w.attributes("-fullscreen", not w.attributes("-fullscreen")))
            window.bind("<Escape>", lambda _, w=window: w.attributes("-fullscreen", False))
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(50, self.tick)
        # Start the worker last: widget construction failures cannot orphan it.
        self.bridge = ROSBridge(args.demo, self.events, pose_rate=settings.pose_rate_hz,
                                release_force_threshold_n=self.release_force_threshold_n,
                                sensor4_only=self.sensor4_only)
        self.user.trace_add("write", lambda *_: self.user_changed())

    @property
    def sensor4_only(self):
        args = getattr(self, "args", None)
        return getattr(args, "demo", False) and getattr(args, "sensor4_only", False)

    @property
    def trial(self):
        return self.trials[self.index]

    @property
    def target_cycles(self):
        return self.training_target_cycles if self.trial.practice else self.formal_target_cycles

    @property
    def count(self):
        return self.counter.count

    @property
    def _micro_gait_threshold(self):
        # Yaw and finger gaiting share the Z axis but have different contact rules.
        if self.sensor4_only or self.trial.task not in ("roll", "pitch", "yaw"):
            return None
        return getattr(self, "micro_gait_force_threshold_n", DEFAULT_MICRO_GAIT_FORCE_THRESHOLD_N)

    def _cycle_quality_metadata(self):
        return {
            "axial_error_threshold_deg": getattr(
                self, "axial_error_threshold_deg", DEFAULT_AXIAL_ERROR_THRESHOLD_DEG),
            "max_exceedance_ratio": getattr(
                self, "axial_error_max_exceedance_ratio", DEFAULT_AXIAL_ERROR_MAX_EXCEEDANCE_RATIO),
            "ratio_definition": "samples above angle threshold / valid axial-error samples",
            "failure_comparison": "error > angle threshold and exceedance ratio > maximum",
            "unavailable_error_policy": "exclude low-motion and unavailable errors from both counts",
            "no_valid_samples_policy": "ratio unavailable; does not fail the exceedance rule",
            "boundary_policy": (
                "Armed neutral to completing neutral or last pose before finger contact loss. "
                "The completion sample belongs to the ending cycle."),
            "micro_gait_force_threshold_n": getattr(
                self, "micro_gait_force_threshold_n", DEFAULT_MICRO_GAIT_FORCE_THRESHOLD_N),
            "micro_gait_policy": (
                "Roll, Pitch and Yaw force trials fail immediately if any finger force norm is at or below "
                "the threshold while gripping. Require full release, pickup and neutral calibration."),
            "applies_to": "practice and measured rotation trials",
        }

    def _new_rotation_counter(self, neutral_deg=DEFAULT_NEUTRAL_DEG):
        settings = self._cycle_quality_metadata()
        return RotationCounter(
            neutral_deg=neutral_deg,
            target_cycles=self.target_cycles,
            axial_error_threshold_deg=settings["axial_error_threshold_deg"],
            axial_error_max_exceedance_ratio=settings["max_exceedance_ratio"],
        )

    def label(self, parent, text=None, variable=None, size=11, color=INK, bg="white", bold=False, **kwargs):
        return tk.Label(parent, text=text, textvariable=variable, font=("DejaVu Sans", size, "bold" if bold else "normal"),
                        fg=color, bg=bg, **kwargs)

    def _create_force_chart(self, parent):
        """Give every finger chart the same configured physical display ranges."""
        return ForceChart(parent, force_limit_n=self.force_limit_n)

    def _create_force_waveform_view(self, parent):
        """Share the bar charts' physical limits with signed waveforms."""
        return ForceWaveformView(parent, force_limit_n=self.force_limit_n,
                                 torque_limit_nmm=self.torque_limit_nmm)

    def _build_researcher(self):
        r = self.root
        r.title("ERIE · Study advisor" + (" · SENSOR 4 TEST" if self.sensor4_only else
                                        " · DEMO" if self.args.demo else ""))
        advisor_height = min(1080, max(790, r.winfo_screenheight() - 90))
        r.geometry(f"1240x{advisor_height}+30+30")
        r.minsize(1060, 790)
        r.configure(bg=LIGHT)
        style = ttk.Style(r)
        style.theme_use("clam")
        style.configure("TButton", font=("DejaVu Sans", 10), padding=(12, 8))
        style.configure("Accent.TButton", background=TEAL, foreground="white")
        style.map("Accent.TButton", background=[("active", "#116B68"), ("disabled", "#A8B7BB")])
        style.configure("TEntry", padding=5)
        style.configure("TCombobox", padding=5)
        style.configure("Study.Horizontal.TProgressbar", troughcolor="#E3EAEF", background=TEAL, borderwidth=0)
        header = tk.Frame(r, bg=NAVY, padx=24, pady=12)
        header.pack(fill="x")
        self.label(header, "ERIE  /  MANIPULATION STUDY", size=15, bold=True, color="white", bg=NAVY).pack(side="left")
        self.label(header, "ADVISOR" + ("   •   SENSOR 4 TEST" if self.sensor4_only else
                                       "   •   DEMO" if self.args.demo else "   •   LIVE"), size=10,
                   color="#88D8CA", bg=NAVY).pack(side="right")
        self.advisor_body = AdvisorBody(r, bg=LIGHT)
        self.advisor_body.pack(fill="both", expand=True)
        body = self.advisor_body.body
        body.configure(bg=LIGHT, padx=24, pady=12)
        body.columnconfigure(0, weight=1)
        body.rowconfigure(3, weight=1, minsize=420)
        setup_panel = tk.Frame(body, bg=LIGHT)
        setup_panel.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        setup = tk.Frame(setup_panel, bg=LIGHT)
        setup.pack(fill="x")
        self.label(setup, "User ID", bg=LIGHT, size=10).pack(side="left", padx=(0, 8))
        self.user_entry = ttk.Combobox(setup, textvariable=self.user, width=9, state="readonly",
                                     values=list(self.user_assignments))
        self.user_entry.pack(side="left", padx=(0, 22))
        self.label(setup, "Trial", bg=LIGHT, size=10).pack(side="left", padx=(0, 8))
        self.trial_select = ttk.Combobox(setup, textvariable=self.selection, width=36, state="readonly",
                                       values=self._trial_choices())
        self.trial_select.pack(side="left")
        self.trial_select.bind("<<ComboboxSelected>>", lambda _: self._select_trial(self.trial_select.current()))
        ttk.Button(setup, text="Participant window ↗", command=self.show_participant).pack(side="right")
        if self.args.demo:
            demo_options = tk.Frame(setup_panel, bg="white", padx=12, pady=6,
                                    highlightbackground=TEAL, highlightthickness=1)
            demo_options.pack(fill="x", pady=(8, 0))
            self.label(demo_options, "SENSOR 4 TEST · DATA SAVING" if self.sensor4_only else
                       "DEMO · DATA SAVING", size=10, color=TEAL, bold=True).pack(side="left")
            self.record_demo_box = tk.Checkbutton(
                demo_options, text="Save data (CSV + metadata)", variable=self.record_demo_data,
                command=self.demo_recording_changed, bg="white", fg=INK, selectcolor="white",
                activebackground="white", font=("DejaVu Sans", 11, "bold"),
            )
            self.record_demo_box.pack(side="left", padx=(18, 0))
            self.label(demo_options, "Unchecked = preview without files", size=9, color=MUTED).pack(side="right")
        self._build_force_bias_controls(setup_panel)
        self._build_finger_frame_controls(setup_panel)
        information = tk.Frame(body, bg="white", padx=18, pady=10)
        information.grid(row=1, column=0, sticky="ew", pady=(0, 8))
        self.info_vars = {name: tk.StringVar() for name in ("trial", "user", "code", "start", "task", "action")}
        for col in range(3):
            information.columnconfigure(col, weight=1)
        for pos, (key, title) in enumerate((("trial", "TRIAL NUMBER"), ("user", "USER NUMBER"), ("start", "START TIME"),
                                           ("code", "TRIAL TASK"), ("task", "TASK"), ("action", "MOVEMENT"))):
            frame = tk.Frame(information, bg="white")
            frame.grid(row=pos // 3, column=pos % 3, sticky="ew", pady=(0, 6) if pos < 3 else 0)
            self.label(frame, title, size=8, color=MUTED).pack(anchor="w")
            self.label(frame, variable=self.info_vars[key], size=14, bold=True).pack(anchor="w", pady=(3, 0))
        self.label(body, "REALTIME FINGER FORCE", bg=LIGHT, size=10, bold=True).grid(row=2, column=0, sticky="w", pady=(1, 6))
        self.signal_panes = ttk.Panedwindow(body, orient=tk.VERTICAL)
        self.signal_panes.grid(row=3, column=0, sticky="nsew")
        charts = tk.Frame(self.signal_panes, bg=LIGHT)
        self.signal_panes.add(charts, weight=0)
        self.charts, self.chart_status = {}, {}
        for i, finger in enumerate(FINGERS):
            charts.columnconfigure(i, weight=1, uniform="charts")
            card = tk.Frame(charts, bg="white", padx=8, pady=8)
            card.grid(row=0, column=i, sticky="nsew", padx=(0 if i == 0 else 6, 0 if i == 2 else 6))
            card_header = tk.Frame(card, bg="white")
            card_header.pack(fill="x")
            self.label(card_header, finger.title(), size=12, bold=True).pack(side="left")
            self.label(card_header, f"Finger frame · Sensor {SENSORS[finger]}", size=8,
                       color=MUTED).pack(side="right")
            chart = self._create_force_chart(card)
            chart.pack(fill="both", expand=True)
            self.charts[finger] = chart
            self.chart_status[finger] = tk.StringVar(value="Waiting for force")
            self.label(card, variable=self.chart_status[finger], size=9, color=MUTED).pack(anchor="w")
        charts.rowconfigure(0, weight=1)
        self.waveform_view = self._create_force_waveform_view(self.signal_panes)
        self.signal_panes.add(self.waveform_view, weight=1)
        self.label(body, "Finger-force bars show magnitude; red = positive, blue = negative. Waveforms share one force axis with scaled torque.",
                   size=9, color=MUTED, bg=LIGHT).grid(row=4, column=0, sticky="w", pady=(4, 8))
        control = tk.Frame(body, bg="white", padx=18, pady=10)
        control.grid(row=5, column=0, sticky="ew")
        heading = tk.Frame(control, bg="white")
        heading.pack(fill="x")
        self.label(heading, variable=self.status_label, size=11, color=TEAL, bold=True).pack(side="left")
        self.label(heading, variable=self.count_label, size=17, bold=True).pack(side="right")
        self.label(heading, variable=self.pose_label, size=9, color=MUTED).pack(side="right", padx=20)
        self.progress = ttk.Progressbar(control, style="Study.Horizontal.TProgressbar", maximum=self.target_cycles)
        self.progress.pack(fill="x", pady=(6, 8))
        self.label(control, variable=self.axis_motion_label, size=10, color=MUTED).pack(anchor="w", pady=(0, 8))
        settings = tk.Frame(control, bg="white")
        settings.pack(fill="x")
        self.label(settings, "Neutral ±°", size=9, bold=True).pack(side="left", padx=(0, 10))
        self.setting_entries = []
        for name, task in PROTOCOL_TASKS.items():
            self.label(settings, name, size=9).pack(side="left", padx=(0, 4))
            entry = ttk.Entry(settings, textvariable=self.neutral_by_task[task], width=5)
            entry.pack(side="left", padx=(0, 10))
            self.setting_entries.append(entry)
        self.reset_neutral_button = ttk.Button(settings, text="Reset neutral",
                                               command=self.reset_practice_neutral, state="disabled")
        self.reset_neutral_button.pack(side="left", padx=(0, 16))
        self.require_box = tk.Checkbutton(settings, text="Require all 3 force streams", variable=self.require_ft, bg="white",
                                          fg=INK, activebackground="white", font=("DejaVu Sans", 9))
        self.require_box.pack(side="left")
        buttons = tk.Frame(control, bg="white")
        buttons.pack(fill="x", pady=(8, 0))
        self.start_button = ttk.Button(buttons, text=f"Start trial  ·  {self.preparation_sec}s", style="Accent.TButton", command=self.start_trial)
        self.start_button.pack(side="left", padx=(0, 8))
        self.stop_button = ttk.Button(buttons, text="Stop & save", command=self.stop_current, state="disabled")
        self.stop_button.pack(side="left", padx=(0, 8))
        self.restart_button = ttk.Button(buttons, text="Restart trial", command=self.restart_trial,
                                         state="disabled")
        self.restart_button.pack(side="left", padx=(0, 8))
        self.manual_button = ttk.Button(buttons, text="Cycle +1", command=self.manual_cycle, state="disabled")
        self.manual_button.pack(side="left")
        self.next_button = ttk.Button(buttons, text="Next trial →", command=lambda: self._select_trial(self.index + 1))
        self.next_button.pack(side="right")
        self.previous_button = ttk.Button(buttons, text="← Previous", command=lambda: self._select_trial(self.index - 1))
        self.previous_button.pack(side="right", padx=8)
        note_row = tk.Frame(body, bg=LIGHT)
        note_row.grid(row=6, column=0, sticky="ew", pady=(8, 5))
        self.label(note_row, "Trial note", bg=LIGHT, size=9).pack(side="left", padx=(0, 8))
        self.notes = tk.StringVar()
        ttk.Entry(note_row, textvariable=self.notes).pack(side="left", fill="x", expand=True)
        self.folder_widget = self.label(body, variable=self.folder_label, bg=LIGHT, color=MUTED, size=9, anchor="w", justify="left", wraplength=1160)
        self.folder_widget.grid(row=7, column=0, sticky="ew")
        self.notice_widget = self.label(body, variable=self.notice, bg=LIGHT, color=TEAL, size=10, anchor="w", justify="left", wraplength=1150)
        self.notice_widget.grid(row=8, column=0, sticky="ew", pady=(7, 0))

    def _build_force_bias_controls(self, parent):
        row = tk.Frame(parent, bg="white", padx=12, pady=6)
        row.pack(fill="x", pady=(8, 0))
        self.force_bias_button = ttk.Button(row, text="Force bias", command=self.request_force_bias,
                                           state="disabled")
        self.force_bias_button.pack(side="left", padx=(0, 12))
        status = tk.Frame(row, bg="white")
        status.pack(side="left", fill="x", expand=True)
        self.force_bias_status_widget = self.label(status, variable=self.force_bias_label, size=10,
                                                  color=TEAL, anchor="w", justify="left", wraplength=900)
        self.force_bias_status_widget.pack(fill="x")
        self.label(status, "Live Sensor 4 TF only; force charts are unavailable." if self.sensor4_only else
                   "Keep all 3 force sensors unloaded and stationary during bias.",
                   size=9, color=MUTED).pack(anchor="w")

    def _build_finger_frame_controls(self, parent):
        row = tk.Frame(parent, bg="white", padx=12, pady=8)
        row.pack(fill="x", pady=(6, 0))
        self.finger_frame_buttons = {}
        for finger in FINGERS:
            button = ttk.Button(row, text=f"{finger.title()} frame bias", state="disabled",
                                command=lambda finger=finger: self.request_finger_frame_bias(finger))
            button.pack(side="left", padx=(0, 8))
            self.finger_frame_buttons[finger] = button
        self.label(row, variable=self.finger_frame_label, size=9, color=TEAL,
                   anchor="w", justify="left", wraplength=550).pack(side="left", fill="x", expand=True)
        self.label(parent, "Place each finger flat on the platform in the reference orientation, then click its frame bias button.",
                   bg=LIGHT, size=9, color=MUTED).pack(anchor="w", pady=(3, 0))

    def _build_participant(self):
        p = self.participant = tk.Toplevel(self.root)
        p.title("ERIE · Participant" + (" · SENSOR 4 TEST" if self.sensor4_only else ""))
        p.geometry("1000x850+160+90")
        p.minsize(720, 650)
        p.configure(bg=PARTICIPANT_BG)
        p.protocol("WM_DELETE_WINDOW", self.close)
        p.bind("<KeyPress-space>", self.participant_space_pressed)
        p.bind("<KeyRelease-space>", self.participant_space_released)
        p.bind("<FocusOut>", self._release_participant_space, add="+")
        p.bind("<Button-1>", lambda _: p.focus_set(), add="+")
        top = tk.Frame(p, bg=PARTICIPANT_BG, padx=36, pady=24)
        top.pack(fill="x")
        self.part_trial = self.label(top, size=16, color=INK, bg=PARTICIPANT_BG, bold=True)
        self.part_trial.pack(anchor="w")
        self.part_task = self.label(top, size=11, color=MUTED, bg=PARTICIPANT_BG)
        self.part_task.pack(anchor="w", pady=(7, 0))
        self.participant_body = tk.Frame(p, bg=PARTICIPANT_BG)
        self.participant_body.pack(fill="both", expand=True)
        self.part_count = self.label(self.participant_body, f"0 / {self.target_cycles}", size=32, color=INK, bg=PARTICIPANT_BG, bold=True)
        self.part_count.pack(pady=(2, 2))
        self.label(self.participant_body, "COMPLETE ROTATIONS", size=9, color=MUTED, bg=PARTICIPANT_BG).pack()
        self.part_progress = tk.Canvas(self.participant_body, height=12, bg=PARTICIPANT_BG, highlightthickness=0)
        self.part_progress.pack(fill="x", padx=100, pady=(14, 12))
        self.part_progress.bind("<Configure>", lambda _: self.draw_progress())
        self.part_instruction = self.label(self.participant_body, "Press SPACE when you are ready to start.", size=18, color=TEAL, bg=PARTICIPANT_BG)
        self.part_instruction.pack(pady=(4, 0))
        self.part_angle = self.label(self.participant_body, size=11, color=MUTED, bg=PARTICIPANT_BG)
        self.part_angle.pack(pady=(8, 0))
        self.part_axis_motion = self.label(self.participant_body, size=11, color=TEAL, bg=PARTICIPANT_BG)
        self.part_axis_motion.pack(pady=(5, 0))
        self.mesh = MeshView(self.participant_body, self.args.mesh_dir, height=380,
                             display_initial_rotation=self.display_initial_rotation)
        self.mesh.pack(fill="both", expand=True, padx=30)
        self.rest_view = RestCountdownView(self.participant_body, bg=PARTICIPANT_BG)
        bottom = tk.Frame(p, bg=PARTICIPANT_BG, padx=36, pady=20)
        bottom.pack(side="bottom", fill="x", before=self.participant_body)
        self.part_axis = self.label(bottom, size=10, color="#9A6000", bg=PARTICIPANT_BG)
        self.part_axis.pack(side="left")
        self.part_user = self.label(bottom, size=12, color=INK, bg=PARTICIPANT_BG)
        self.part_user.pack(side="right")

    def _scale_advisor(self, scale):
        for chart in self.charts.values():
            chart.set_font_scale(scale)
        waveform_view = getattr(self, "waveform_view", None)
        if waveform_view is not None:
            waveform_view.set_font_scale(scale)
        width = max(300, self.root.winfo_width() - 48)
        self.folder_widget.configure(wraplength=width)
        self.notice_widget.configure(wraplength=width)
        self.force_bias_status_widget.configure(wraplength=max(250, width - 160))

    def _scale_participant(self, scale):
        self.mesh.set_font_scale(scale)
        self.rest_view.set_font_scale(scale)
        width = max(300, self.participant.winfo_width() - 72)
        self.part_instruction.configure(wraplength=width)
        self.part_angle.configure(wraplength=width)
        self.part_axis_motion.configure(wraplength=width)

    def show_participant(self):
        self.participant.deiconify()
        self.participant.lift()
        self.participant.focus_set()

    def participant_space_pressed(self, event=None):
        # X11 autorepeat can send a release/press pair. Cancel its deferred
        # release so holding Space still represents a single request.
        if self._space_release is not None:
            self.participant.after_cancel(self._space_release)
            self._space_release = None
        if not self._space_held:
            self._space_held = True
            self.participant_proceed()
        return "break"

    def participant_space_released(self, event=None):
        if self._space_release is not None:
            self.participant.after_cancel(self._space_release)
        # Use a short timer: continuous redraw events can starve idle callbacks
        # and otherwise leave Space latched after the participant releases it.
        self._space_release = self.participant.after(30, self._release_participant_space)
        return "break"

    def _release_participant_space(self, event=None):
        if self._space_release is not None:
            self.participant.after_cancel(self._space_release)
        self._space_release = None
        self._space_held = False

    def _completed_trial_saved(self):
        return (self.state == "finished" and self.writer is not None
                and self.writer.finished.is_set() and not self.writer.error
                and self.writer.metadata.get("user_number") == self.user.get().strip()
                and ((self.writer.result == "completed" and self.count >= self.target_cycles)
                     or (self.writer.result == "demo_skipped" and self.args.demo)))

    def _next_trial_index(self):
        """Skip previously saved trials when resuming a partially completed schedule."""
        progress = getattr(self, "study_progress", None)
        if progress is not None and self.trial.reference in progress.completed_at:
            return progress.next_index
        return self.index + 1 if self.index + 1 < len(self.trials) else None

    def participant_proceed(self, event=None):
        if self.closing:
            return "break"
        if getattr(self, "protocol_error", None):
            self.notice.set(self.protocol_error)
            return "break"
        if self.state in ("ready", "finished", "resting") and self._force_bias_busy():
            self.notice.set("Force bias is in progress. Keep all 3 sensors unloaded and wait before starting.")
            return "break"
        if self.args.demo and not self.sensor4_only:
            if self.state == "countdown":
                now = time.monotonic()
                if now < self.deadline - self.hold_neutral_sec:
                    self.deadline = now + self.hold_neutral_sec
                    self._update_preparation(now)
                    self.part_instruction.configure(text=self.participant_instruction(now, tracking=True))
                else:
                    self.begin_recording()
                return "break"
            if self.state == "recording":
                self.finish_trial("demo_skipped")
                self.update_progress()
                return "break"
        if self.state == "resting":
            self.rest_skipped = True
            self.rest_skipped_at = time.monotonic()
            self._update_rest(time.monotonic())
            # Rest is skippable in both modes. Formal trials still enter a
            # full preparation countdown and require all their cycles.
        if self.state not in ("ready", "finished"):
            return "break"
        if self.state == "finished":
            next_index = self._next_trial_index()
            if not self._completed_trial_saved() or next_index is None:
                return "break"
            self._participant_force_bias_error = False
            try:
                # Keep the completed trial selected if settings or sensors
                # currently prevent starting the next one.
                self._check_trial_force_bias(self.bridge.snapshot(), index=next_index)
                self._check_trial_finger_frame_bias(self.bridge.snapshot(), index=next_index)
                self._prepare_trial_start(trial=self.trials[next_index])
            except (ValueError, OverflowError) as exc:
                self.notice.set(str(exc))
                self.participant_start_error = True
                return "break"
            self._select_trial(next_index)
        self.start_trial()
        return "break"

    def participant_instruction(self, now, tracking):
        if getattr(self, "protocol_error", None):
            return "Please ask the researcher to select a user ID with a valid trial assignment."
        if self.state == "complete":
            return "Study complete. Thank you!"
        if self._force_bias_busy() and self.state not in ("recording", "saving"):
            return "Force bias is in progress. Keep all force sensors unloaded and wait for the researcher."
        if self._finger_frame_bias_snapshot().get("pending") and self.state not in ("recording", "saving"):
            return "Finger frame bias is in progress. Please wait for the researcher."
        if self.state == "resting":
            return "Please rest. Press SPACE to skip the remaining rest."
        if self.state == "countdown":
            suffix = " · SPACE to skip · DEMO" if self.args.demo and not self.sensor4_only else ""
            if now < self.deadline - self.hold_neutral_sec:
                return f"Pick up the object.{suffix}"
            return f"Hold the object at neutral.{suffix}"
        if self.state == "recording":
            if getattr(self, "_waiting_for_release", False):
                return ("Cycle not counted. A finger lost contact.\n"
                        "Set the object down, release it fully, then pick it up again.")
            if self.trial.axis and getattr(self, "_force_released", False):
                if self._micro_gait_threshold is not None:
                    return "Object released. Pick it up with all three fingers when you're ready."
                return "Object released. Pick it up when you're ready."
            if self._needs_neutral:
                if not tracking:
                    return "Tracking lost · pause movement until tracking returns."
                if now < self._regrasp_deadline:
                    return "Pick up the object and adjust your grip."
                if self._neutral_hold_start is None:
                    if self._micro_gait_threshold is not None:
                        return "Keep all three fingers on the object and hold still at neutral."
                    return "Hold the object still. Waiting for sensor data to recalibrate neutral."
                return "Hold still at your new neutral until the countdown ends."
            if tracking and self.trial.axis and self.counter.cycle_results:
                result = self.counter.cycle_results[-1]
                if result["failure_reason"] == "axial_error":
                    return (
                        f"Cycle not counted: Axial Error exceeded {self.counter.axial_error_threshold_deg:g}° "
                        f"in {result['exceedance_ratio']:.1%} / {self.counter.axial_error_max_exceedance_ratio:.1%} of valid samples")
            if self.args.demo and not self.sensor4_only:
                return "DEMO · Press SPACE to skip this trial's cycle counting."
            return ("Tracking lost · pause movement" if not tracking else
                    self.counter.instruction if self.trial.axis else
                    "Complete the gaiting movement.")
        if self.state == "saving":
            if getattr(self, "_restart_pending", None) is not None:
                return "Restarting this trial · saving the current attempt."
            if not getattr(self.writer, "recording_enabled", True):
                return "Finishing demo preview…"
            if self.writer.result == "demo_skipped":
                return "Demo trial skipped · saving"
            return "Trial complete · saving" if self.count >= self.target_cycles else "Trial stopped · saving"
        if self.participant_start_error:
            target = self._force_bias_target_index()
            if (self.state in ("ready", "finished") and self._requires_trial_force_bias(target)
                    and not self._trial_force_bias_ready(target)):
                return "Please wait for the researcher to complete Force bias before the next trial."
            if (self.state in ("ready", "finished") and self._requires_trial_force_bias(target)
                    and not self._trial_finger_frame_bias_ready(target)):
                return "Please wait for the researcher to complete all three finger frame biases before the next trial."
            return "Unable to start. Please ask the researcher."
        if self.state == "finished":
            if not self._completed_trial_saved():
                return "Please wait for the researcher."
            next_index = self._next_trial_index()
            if next_index is None:
                return "Study complete. Thank you!"
            if (self._requires_trial_force_bias(next_index)
                    and not self._trial_force_bias_ready(next_index)):
                return "Trial complete. Please wait for the researcher to complete Force bias before the next trial."
            if (self._requires_trial_force_bias(next_index)
                    and not self._trial_finger_frame_bias_ready(next_index)):
                return "Trial complete. Please wait for the researcher to complete all three finger frame biases before the next trial."
            return "Trial complete. Press SPACE when you are ready for the next trial."
        if self._requires_trial_force_bias() and not self._trial_force_bias_ready():
            return "Please wait for the researcher to complete Force bias before this trial."
        if self._requires_trial_force_bias() and not self._trial_finger_frame_bias_ready():
            return "Please wait for the researcher to complete all three finger frame biases before this trial."
        return "Press SPACE when you are ready to start."

    def _trial_choices(self):
        choices = []
        position = 0
        for trial in self.trials:
            position += not trial.practice
            label = "Practice" if trial.practice else f"Trial {position}"
            choices.append(f"{label}  ·  Ref {trial.reference}  ·  {trial.code}")
        return choices

    def _load_user_protocol(self, user):
        trials = trials_for_user(self.lookup_trials, user, self.user_assignments, self.task_sets)
        self.trials = trials
        self.total_trials = sum(not trial.practice for trial in trials)
        self.protocol_user = user
        self.protocol_error = None
        self.protocol_metadata = {
            "user_id": user, "assigned_sets": list(self.user_assignments[user]),
            "user_assignments_file": str(self.args.user_assignments),
            "task_sets_file": str(self.args.task_sets),
        }

    def user_changed(self):
        self.refresh_identity()
        if self.state in ("countdown", "recording", "saving", "resting"):
            return
        try:
            self._load_user_protocol(self.user.get().strip())
        except ValueError as exc:
            self.protocol_error = str(exc)
            self.notice.set(self.protocol_error)
            self.status_label.set("INVALID USER ASSIGNMENT")
            self.trial_select.configure(values=())
            self.selection.set("")
            for key in ("trial", "code", "task", "action"):
                self.info_vars[key].set("—")
            self.part_trial.configure(text="No assigned trials")
            self.part_task.configure(text="")
            self.set_controls()
            self.part_instruction.configure(text=self.participant_instruction(time.monotonic(), True))
            return
        self.session_path = self.session_user = self.session_metadata_path = None
        self.writer = self.trial_path = None
        self.trial_select.configure(values=self._trial_choices())
        self._resume_study()

    def _resume_study(self):
        self.study_progress = None
        self.folder_label.set("Participant and trial folders are created when recording starts.")
        if self.args.demo:
            self._select_trial(0)
            return
        try:
            progress = StudyProgress(self.args.data_root, self.protocol_user,
                                     self.protocol_metadata["assigned_sets"], self.trials)
        except OSError as exc:
            self._select_trial(0)
            self.notice.set(f"Could not read study progress. Verify the selected trial before starting. {exc}")
            return
        self.study_progress = progress
        index = progress.next_index
        self._select_trial(index if index is not None else len(self.trials) - 1)
        if index is None:
            self.state = "complete"
            self.status_label.set("STUDY COMPLETE")
            self.notice.set("All trials saved. Select a trial manually to record it again.")
            self.folder_label.set(f"{len(self.trials)} / {len(self.trials)} trials saved · {progress.path}")
            self.part_instruction.configure(text=self.participant_instruction(time.monotonic(), True))
            self.set_controls()
        elif progress.completed_at:
            self.folder_label.set(f"{len(progress.completed_at)} / {len(self.trials)} trials saved"
                                  f" · Resume at Ref {self.trial.reference} · {self.trial.code}")
        self._save_study_progress()

    def _save_study_progress(self):
        try:
            self.study_progress.save()
        except OSError as exc:
            message = f"Could not save study_progress.json. Trial recordings are separate. {exc}"
            report(message, error=True)
            if not self.closing:
                self.folder_label.set(message)

    def _update_study_progress(self, writer=None):
        progress = getattr(self, "study_progress", None)
        if progress is None:
            return
        metadata = writer.metadata if writer is not None and not writer.error else None
        progress.update(self.trial, metadata)
        self._save_study_progress()

    def refresh_identity(self):
        self._retain_trial_force_bias(self.index)
        self._force_bias_controls = None
        if hasattr(self, "info_vars"):
            self.info_vars["user"].set(self.user.get())
        if hasattr(self, "part_user"):
            self.part_user.configure(text=f"User ID: {self.user.get()}")
        if hasattr(self, "start_button"):
            self.start_button.configure(text=f"Start trial  ·  {self.preparation_sec}s")

    def _formal_trial_number(self, index):
        """Count formal trials through this position in the participant's assigned order."""
        return sum(not item.practice for item in self.trials[:index + 1])

    def _set_trial_labels(self, index, *, preview=False):
        """Preview the next trial for the participant without changing the advisor's selection."""
        trial = self.trials[index]
        if trial.practice:
            title = f"Practice · {trial.reference}"
            trial_label = f"{trial.reference} · Practice"
            task = "Practice"
        else:
            position = self._formal_trial_number(index)
            title = f"Trial {position} / {self.total_trials}"
            trial_label = f"{position} / {self.total_trials} · Ref {trial.reference}"
            task_trials = [item for item in self.trials if not item.practice
                           and item.diameter_mm == trial.diameter_mm and item.task == trial.task]
            task = f"{task_trials.index(trial) + 1} / {len(task_trials)}"
        if preview:
            title = f"Next: {title}"
        else:
            self.info_vars["trial"].set(trial_label)
            self.info_vars["code"].set(trial.code)
            self.info_vars["task"].set(task)
            self.info_vars["action"].set(f"{TASK_NAMES[trial.task]} · {trial.diameter_mm} mm")
        self.part_trial.configure(text=f"{title} · {TASK_NAMES[trial.task]}")
        self.part_task.configure(text=f"Trial Task: {trial.code}     ·     Task {task}")
        axis = f"{TASK_NAMES[trial.task]}  /  Object {trial.axis.upper()} axis"
        detail = f"{trial.diameter_mm} mm" if preview else "automatic + manual counting"
        self.part_axis.configure(text=f"{axis}  /  {detail}")

    def _select_trial(self, index):
        if (getattr(self, "protocol_error", None)
                or self.state in ("countdown", "recording", "saving", "resting")
                or not 0 <= index < len(self.trials)):
            return
        self._clear_rest(restore_header=False)
        self.index, self.state = index, "ready"
        self._retain_trial_force_bias(index)
        self.participant_start_error = False
        self._participant_force_bias_error = False
        self.selection.set(self._trial_choices()[index])
        self._participant_finger_frame_bias_error = False
        if hasattr(self, "neutral_by_task"):
            self.neutral = self.neutral_by_task[self.trial.task]
        neutral_deg = self._neutral_value(self.trial.task)
        if neutral_deg is None:
            # A partially edited field must not block trial navigation.
            neutral_deg = self.configured_neutral_deg_by_task[self.trial.task]
        self.counter = self._new_rotation_counter(neutral_deg)
        self.axis_tracker = RotationAxisTracker(self.trial.axis) if self.trial.axis else None
        self.manual_count, self.baseline, self.angle = 0, None, 0.0
        self._neutral_reset_arrival = None
        self._neutral_reset_events = []
        self._reset_force_release()
        self.axis_motion_label.set(self.axis_motion_text())
        self.rotation = np.eye(3)
        self.notes.set("")
        self._set_trial_labels(index)
        self.info_vars["start"].set("—")
        self.refresh_identity()
        self.part_axis_motion.configure(text=self.axis_motion_text(participant=True))
        self.mesh.set_diameter(self.trial.diameter_mm)
        self.mesh.set_rotation_cue_dashed(self.trial.task == "finger_gating")
        self.mesh.set_pose(getattr(self, "_display_rotation", np.eye(3)), self.trial.axis or "z",
                           tracking=getattr(self, "_display_tracking", True))
        self.status_label.set("READY")
        self.notice.set(self.mesh.error or "Ready. Start to pick up the object, then hold at neutral when prompted.")
        self.update_progress()
        self.set_controls()
        self.part_instruction.configure(text=self.participant_instruction(time.monotonic(), tracking=True))

    def set_controls(self):
        busy = self.state in ("countdown", "recording", "saving", "resting")
        protocol_error = bool(getattr(self, "protocol_error", None))
        force_bias = self._force_bias_snapshot()
        bias_busy = self._force_bias_busy(force_bias=force_bias)
        frame_bias = self._finger_frame_bias_snapshot()
        frame_pending = bool(frame_bias.get("pending"))
        bias_required = (self._requires_trial_force_bias()
                         and not self._trial_force_bias_ready(force_bias=force_bias))
        frames_required = (self._requires_trial_force_bias()
                           and not self._trial_finger_frame_bias_ready())
        self.user_entry.configure(state="disabled" if busy else "readonly")
        for widget in [*self.setting_entries, self.require_box]:
            widget.configure(state="disabled" if busy else "normal")
        if self.sensor4_only:
            self.require_box.configure(state="disabled")
        self.trial_select.configure(state="disabled" if busy or protocol_error else "readonly")
        start_disabled = (busy or self.state == "complete" or protocol_error or self.closing
                          or bias_busy or bias_required or frames_required or frame_pending)
        self.start_button.configure(state="disabled" if start_disabled else "normal",
                                    text=f"Start trial  ·  {self.preparation_sec}s")
        if getattr(self, "record_demo_box", None) is not None:
            self.record_demo_box.configure(state="disabled" if self.state in
                                           ("countdown", "recording", "saving") else "normal")
        self.stop_button.configure(state="normal" if self.state in ("countdown", "recording") else "disabled",
                                   text="Cancel countdown" if self.state == "countdown" else
                                   "Stop preview" if self.writer is not None and
                                   not getattr(self.writer, "recording_enabled", True) else "Stop & save")
        self.next_button.configure(state="normal" if not busy and not protocol_error and self.index < len(self.trials) - 1 else "disabled")
        self.previous_button.configure(state="normal" if not busy and not protocol_error and self.index > 0 else "disabled")
        if getattr(self, "restart_button", None) is not None:
            self.restart_button.configure(state="normal" if not protocol_error and self._can_restart_trial() else "disabled")
        self._update_cycle_controls()
        if getattr(self, "force_bias_button", None) is not None:
            allowed = (not self.args.demo and not self.closing and
                       self.state not in ("countdown", "recording", "saving") and
                       force_bias is not None and force_bias.get("available", False) and not bias_busy and not frame_pending)
            self.force_bias_button.configure(state="normal" if allowed else "disabled")
        for button in getattr(self, "finger_frame_buttons", {}).values():
            allowed = (not self.args.demo and not self.closing
                       and self.state not in ("countdown", "recording", "saving")
                       and frame_bias.get("available", False) and not frame_pending and not bias_busy)
            button.configure(state="normal" if allowed else "disabled")

    @property
    def _needs_neutral(self):
        return (getattr(self, "_waiting_for_release", False)
                or getattr(self, "_force_released", False)
                or getattr(self, "_force_reacquired_at", None) is not None)

    @property
    def _regrasp_deadline(self):
        """End of the pickup period, measured from the force transition."""
        if getattr(self, "_force_reacquired_at", None) is None:
            return None
        return self._force_reacquired_at + self.regrasp_sec

    def _update_cycle_controls(self, snapshot=None, now=None):
        if getattr(self, "manual_button", None) is not None:
            enabled = self.state == "recording" and not self._needs_neutral
            self.manual_button.configure(state="normal" if enabled else "disabled")
        self._update_neutral_reset_control(snapshot, now)

    def _can_reset_practice_neutral(self):
        return (not self.closing and self.state == "recording" and self.trial.practice and not self._needs_neutral
                and bool(self.trial.axis) and self.writer is not None
                and not self.writer.error and not self.writer.finished.is_set())

    def _valid_neutral_reset_pose(self, pose, now):
        if pose is None or not 0 <= now - pose.arrival <= STALE_SEC:
            return False
        try:
            relative_rotation(pose.quaternion, pose.quaternion, self.alignment)
        except (TypeError, ValueError, OverflowError):
            return False
        return math.isfinite(pose.source_timestamp)

    def _update_neutral_reset_control(self, snapshot=None, now=None):
        button = getattr(self, "reset_neutral_button", None)
        if button is None:
            return
        enabled = self._can_reset_practice_neutral()
        if enabled:
            snapshot = self.bridge.snapshot() if snapshot is None else snapshot
            now = time.monotonic() if now is None else now
            enabled = self._valid_neutral_reset_pose(snapshot.get("pose"), now)
        button.configure(state="normal" if enabled else "disabled")

    def reset_practice_neutral(self):
        """Re-zero an active practice while retaining completed cycle counts."""
        if not self._can_reset_practice_neutral():
            return False
        try:
            updates = self.bridge.drain_neutral_reset_updates()
        except ValueError as exc:
            self.notice.set(str(exc))
            self._update_neutral_reset_control()
            return False
        # Count already acquired motion in its original frame before re-zeroing.
        now = time.monotonic()
        self.process_poses(updates["poses"], now, allow_finish=False, force_events=updates)
        if self.count >= self.target_cycles:
            self.finish_trial("completed")
            return False
        if self._needs_neutral:
            self._update_cycle_controls()
            return False
        pose = updates["pose"]
        now = time.monotonic()
        if not self._can_reset_practice_neutral() or not self._valid_neutral_reset_pose(pose, now):
            self.notice.set("Fresh Sensor 4 tracking is required to reset neutral.")
            self._update_neutral_reset_control()
            return False
        self._capture_neutral(pose, updates["captured_at"], after_pickup=False)
        self._update_twin_pose(pose, now)
        self.axis_motion_label.set(self.axis_motion_text())
        self.part_axis_motion.configure(text=self.axis_motion_text(participant=True))
        self.update_progress()
        self.notice.set(f"Practice neutral reset. Completed cycles retained: {self.count}/{self.target_cycles}.")
        self._update_neutral_reset_control()
        return True

    def _capture_neutral(self, pose, captured_at, *, after_pickup):
        """Start a fresh cycle at the measured pose without restarting acquisition."""
        event = {
            "reason": "object_pickup" if after_pickup else "practice_reset",
            "captured_utc": utc_now(), "elapsed_sec": max(0.0, captured_at - self.started),
            "receipt_time_sec": captured_at, "source_timestamp_sec": pose.source_timestamp,
            "previous_baseline_xyzw": list(self.baseline), "baseline_xyzw": list(pose.quaternion),
            "previous_angle_deg": self.angle, "previous_cycle_phase": self.counter.phase,
            "completed_cycles": self.count,
        }
        self.baseline = pose.quaternion
        self._neutral_reset_arrival = captured_at
        if after_pickup:
            # This sample has already contributed its increment in the old frame.
            self.axis_tracker.rebase_at_current_pose()
            self._force_reacquired_at = self._neutral_hold_start = None
        else:
            self.axis_tracker = RotationAxisTracker(self.trial.axis)
            self.axis_tracker.update(np.eye(3), pose.source_timestamp)
        self.counter.reset_partial()
        self.counter.update(0.0, pose.source_timestamp, elapsed_sec=event["elapsed_sec"])
        self.angle, self.rotation = 0.0, np.eye(3)
        self.previous_tracking = True
        if not hasattr(self, "_neutral_reset_events"):
            self._neutral_reset_events = []
        self._neutral_reset_events.append(event)
        self.writer.add("progress", None, (pose.source_timestamp, event["elapsed_sec"],
                                           0.0, self.count, "neutral_reset"))

    def _force_bias_snapshot(self, snapshot=None):
        if snapshot is None:
            bridge = getattr(self, "bridge", None)
            if bridge is None:
                return None
            snapshot = bridge.snapshot()
        status = snapshot.get("force_bias")
        return status if isinstance(status, dict) else None

    def _force_bias_busy(self, snapshot=None, *, force_bias=None):
        if getattr(getattr(self, "args", None), "demo", False):
            return False
        if force_bias is None:
            force_bias = self._force_bias_snapshot(snapshot)
        return bool(force_bias and (force_bias.get("pending") or force_bias.get("busy")))

    def _requires_trial_force_bias(self, index=None):
        """Require new advisor calibrations before every live trial, including practice."""
        return not self.args.demo

    def _trial_force_bias_scope(self, index):
        return self.user.get().strip(), index

    def _force_bias_target_index(self):
        """Bias during the completed trial's rest prepares the upcoming trial."""
        if self.state == "resting":
            return self.rest_next_index
        if self._completed_trial_saved():
            next_index = self._next_trial_index()
            if next_index is not None:
                return next_index
        return self.index

    def _retain_trial_force_bias(self, index):
        """Discard bias approvals when selecting a different participant or trial."""
        scope = self._trial_force_bias_scope(index)
        request = getattr(self, "_trial_force_bias_request", None)
        approval = getattr(self, "_trial_force_bias_approval", None)
        if request is not None and request["scope"] != scope:
            self._trial_force_bias_request = None
        if approval is not None and approval[0] != scope:
            self._trial_force_bias_approval = None
        for attribute in ("_trial_finger_frame_bias_requests", "_trial_finger_frame_bias_approvals"):
            entries = getattr(self, attribute, {})
            for finger, entry in list(entries.items()):
                entry_scope = entry["scope"] if isinstance(entry, dict) else entry[0]
                if entry_scope != scope:
                    del entries[finger]

    def _trial_force_bias_ready(self, index=None, *, force_bias=None):
        """Confirm one successful advisor request against the active transaction."""
        if self.args.demo:
            return True
        status = self._force_bias_snapshot() if force_bias is None else force_bias
        if status is None:
            return False
        identity = tuple(status.get(field) for field in ("processor_id", "generation", "request_id"))
        confirmed = (status.get("available") and status.get("ready") and status.get("state") == "ready"
                     and not status.get("pending") and not status.get("busy") and not status.get("last_error"))
        approval = getattr(self, "_trial_force_bias_approval", None)
        if approval is not None and (approval[1] != identity or status.get("last_error")):
            self._trial_force_bias_approval = None
        request = getattr(self, "_trial_force_bias_request", None)
        if request is not None and not status.get("pending") and not status.get("busy"):
            if (status.get("processor_id") != request["processor_id"]
                    or status.get("state") == "failed" or status.get("last_error")):
                self._trial_force_bias_request = None
            elif (confirmed and type(status.get("generation")) is int
                  and type(status.get("request_id")) is int
                  and type(request["generation"]) is int and type(request["request_id"]) is int
                  and status["generation"] > request["generation"]
                  and status["request_id"] > request["request_id"]):
                self._trial_force_bias_approval = (request["scope"], identity)
                self._trial_force_bias_request = None
                if (getattr(self, "_participant_force_bias_error", False)
                        and request["scope"] == self._trial_force_bias_scope(self._force_bias_target_index())):
                    self.participant_start_error = False
                    self._participant_force_bias_error = False
        scope = self._trial_force_bias_scope(self.index if index is None else index)
        return bool(confirmed and getattr(self, "_trial_force_bias_approval", None) == (scope, identity))

    def _check_trial_force_bias(self, snapshot, *, index=None):
        if (self._requires_trial_force_bias(index)
                and not self._trial_force_bias_ready(index, force_bias=self._force_bias_snapshot(snapshot))):
            self._participant_force_bias_error = True
            if self._force_bias_busy(snapshot):
                raise ValueError("Force bias is in progress. Keep all 3 sensors unloaded and wait before starting.")
            raise ValueError("Complete a new Force bias in the advisor before each practice or measured trial.")

    def request_force_bias(self):
        """Queue one shared force bias request; completion arrives in later snapshots."""
        if (self.args.demo or self.closing or self.state in ("countdown", "recording", "saving")
                or self._finger_frame_bias_snapshot().get("pending")):
            return False
        snapshot = self.bridge.snapshot()
        status = self._force_bias_snapshot(snapshot)
        if status is None or not status.get("available") or self._force_bias_busy(snapshot):
            self._update_force_bias(snapshot)
            return False
        accepted = self.bridge.request_force_bias()
        if accepted:
            self._trial_force_bias_approval = None
            self._trial_force_bias_request = {
                "scope": self._trial_force_bias_scope(self._force_bias_target_index()),
                **{field: status.get(field) for field in ("processor_id", "generation", "request_id")},
            }
        self._update_force_bias(self.bridge.snapshot())
        if accepted:
            self.notice.set("Force bias requested. Keep all 3 sensors unloaded and stationary until it completes.")
        return accepted

    def _finger_frame_bias_snapshot(self, snapshot=None):
        if snapshot is None:
            bridge = getattr(self, "bridge", None)
            snapshot = bridge.snapshot() if bridge is not None else {}
        status = snapshot.get("finger_frame_bias")
        return status if isinstance(status, dict) else {}

    def _trial_finger_frame_bias_ready(self, index=None, *, snapshot=None):
        """Bind three fresh advisor frame calibrations to one participant/trial."""
        if self.args.demo:
            return True
        if snapshot is None:
            bridge = getattr(self, "bridge", None)
            snapshot = bridge.snapshot() if bridge is not None else {}
        status = self._finger_frame_bias_snapshot(snapshot)
        force_status = self._force_bias_snapshot(snapshot) or {}
        processor = force_status.get("processor_id")
        frames = status.get("frames") or {}
        requests = self._trial_finger_frame_bias_requests = getattr(self, "_trial_finger_frame_bias_requests", {})
        approvals = self._trial_finger_frame_bias_approvals = getattr(self, "_trial_finger_frame_bias_approvals", {})
        confirmed = bool(status.get("available") and not status.get("pending") and not status.get("last_error"))
        for finger in FINGERS:
            frame = frames.get(str(SENSORS[finger])) or {}
            generation = frame.get("generation")
            identity = (processor, generation)
            if finger in approvals and approvals[finger][1] != identity:
                del approvals[finger]
            request = requests.get(finger)
            if request is None or status.get("pending"):
                continue
            if processor != request["processor_id"] or status.get("last_error"):
                del requests[finger]
            elif (confirmed and type(generation) is int and generation > request["generation"]):
                approvals[finger] = (request["scope"], identity)
                del requests[finger]
        scope = self._trial_force_bias_scope(self.index if index is None else index)
        ready = bool(confirmed and processor and all(
            approvals.get(finger) == (scope, (processor, (frames.get(str(SENSORS[finger])) or {}).get("generation")))
            for finger in FINGERS))
        if (ready and getattr(self, "_participant_finger_frame_bias_error", False)
                and scope == self._trial_force_bias_scope(self._force_bias_target_index())):
            self.participant_start_error = False
            self._participant_finger_frame_bias_error = False
        return ready

    def _check_trial_finger_frame_bias(self, snapshot, *, index=None):
        if (self._requires_trial_force_bias(index)
                and not self._trial_finger_frame_bias_ready(index, snapshot=snapshot)):
            self._participant_finger_frame_bias_error = True
            raise ValueError("Complete new Thumb, Index, and Middle frame bias in the advisor before each practice or measured trial.")

    def request_finger_frame_bias(self, finger):
        if (finger not in FINGERS or self.args.demo or self.closing
                or self.state in ("countdown", "recording", "saving")):
            return False
        snapshot = self.bridge.snapshot()
        status = self._finger_frame_bias_snapshot(snapshot)
        if not status.get("available") or status.get("pending") or self._force_bias_busy(snapshot):
            return False
        self._trial_finger_frame_bias_ready(snapshot=snapshot)
        force_status = self._force_bias_snapshot(snapshot) or {}
        frame = (status.get("frames") or {}).get(str(SENSORS[finger])) or {}
        generation = frame.get("generation", 0)
        if not force_status.get("processor_id") or type(generation) is not int:
            return False
        accepted = self.bridge.request_finger_frame_bias(finger)
        if accepted:
            self._trial_finger_frame_bias_approvals.pop(finger, None)
            self._trial_finger_frame_bias_requests[finger] = {
                "scope": self._trial_force_bias_scope(self._force_bias_target_index()),
                "processor_id": force_status["processor_id"], "generation": generation,
            }
            self.notice.set(f"{finger.title()} frame bias requested. Keep that finger flat and aligned on the platform.")
        self._update_finger_frame_bias(self.bridge.snapshot())
        self.set_controls()
        return accepted

    def _update_finger_frame_bias(self, snapshot):
        status = self._finger_frame_bias_snapshot(snapshot)
        target = self._force_bias_target_index()
        ready = self._trial_finger_frame_bias_ready(target, snapshot=snapshot)
        if self.args.demo:
            text = "Finger frame bias disabled in demo mode"
        elif status.get("last_error"):
            text = status["last_error"]
        elif status.get("pending"):
            text = f"{status['pending'].title()} frame bias · waiting for confirmation"
        elif not status.get("available"):
            text = "Finger frames unavailable · start the force processor"
        else:
            frames = status.get("frames") or {}
            labels = []
            for finger in FINGERS:
                frame = frames.get(str(SENSORS[finger]))
                label = "ready" if frame and frame["generation"] > 0 else "identity default"
                if self.state in ("ready", "finished", "resting") and self._requires_trial_force_bias(target):
                    scope = self._trial_force_bias_scope(target)
                    processor = (self._force_bias_snapshot(snapshot) or {}).get("processor_id")
                    identity = (processor, frame.get("generation") if frame else None)
                    label = "ready" if self._trial_finger_frame_bias_approvals.get(finger) == (scope, identity) else "new bias required"
                labels.append(f"{finger.title()}: {label}")
            text = " · ".join(labels)
        if getattr(self, "finger_frame_label", None) is not None:
            self.finger_frame_label.set(text)
        controls = (bool(status.get("available")), status.get("pending"), ready)
        if controls != getattr(self, "_finger_frame_controls", None):
            self._finger_frame_controls = controls
            self.set_controls()

    def _update_force_bias(self, snapshot):
        status = self._force_bias_snapshot(snapshot)
        busy = self._force_bias_busy(snapshot)
        bias_ready = self._trial_force_bias_ready(force_bias=status)
        self._observe_force_bias_quality(snapshot)
        if self.sensor4_only:
            text = "Sensor 4 test · ATI, force bias and object-release detection disabled"
        elif self.args.demo:
            text = "Demo · simulated force data · force bias disabled"
        elif status is None:
            text = "Force bias unavailable · start the force processor."
        else:
            state = status.get("state")
            if state == "waiting":
                text = "Force bias · waiting for all 3 sensor streams…"
            elif state == "warming":
                text = "Force bias · warming up…"
            elif state == "collecting":
                counts = status.get("sample_counts", {})
                samples = " / ".join(str(counts.get(str(sensor), counts.get(sensor, 0))) for sensor in (1, 2, 3))
                text = f"Force bias · collecting samples · sensors 1 / 2 / 3: {samples}"
            elif state == "uncertain" and busy:
                text = ("Force bias confirmation lost · check the force processor; "
                        "restart the processor and GUI if it does not recover.")
            elif state == "stale" and busy:
                text = "Force bias status unavailable · wait for the force processor to reconnect."
            elif busy:
                text = "Force bias requested · waiting for the force processor…"
            elif state == "failed" or status.get("last_error"):
                detail = status.get("last_error")
                text = ("Force bias failed" + (": " + str(detail).rstrip(".") if detail else "") +
                        ". Check sensor streams and retry.")
            elif not status.get("available"):
                text = "Force bias unavailable · start the force processor."
            elif state == "ready" and status.get("ready"):
                text = "Force bias complete · all 3 sensors ready."
                target = self._force_bias_target_index()
                if (self.state in ("ready", "finished", "resting")
                        and self._requires_trial_force_bias(target)
                        and not self._trial_force_bias_ready(target, force_bias=status)):
                    text = "New Force bias required before this trial · unload sensors and click Force bias."
                ages = (status.get("bias_metadata") or {}).get("median_receipt_minus_source_sec")
                if isinstance(ages, dict) and all(type(ages.get(k)) in (int, float) for k in ("1", "2", "3")):
                    delays = [ages[k] * 1000 for k in ("1", "2", "3")]
                    if min(delays) < -10 or max(delays) - min(delays) > 10:
                        readings = " / ".join(f"{x:+.1f}" for x in delays)
                        text = f"Check clocks and latency · S1 / S2 / S3 receipt minus source {readings} ms · {text}"
            else:
                text = "Force bias needed · keep sensors unloaded and click Force bias."
        if getattr(self, "force_bias_label", None) is not None:
            self.force_bias_label.set(text)
        controls = (bool(status and status.get("available")), busy, bias_ready, self.state, self.closing)
        if controls != getattr(self, "_force_bias_controls", None):
            self._force_bias_controls = controls
            self.set_controls()

    def _observe_force_bias_quality(self, snapshot):
        if self.state != "recording" or getattr(getattr(self, "args", None), "demo", False):
            return
        status = self._force_bias_snapshot(snapshot)
        if status is None:
            return
        if (hasattr(self, "_finger_frames_recording")
                and status.get("finger_frames") != self._finger_frames_recording
                and not getattr(self, "_finger_frames_recording_changed", False)):
            self._finger_frames_recording_changed = True
            self.quality_issues.append("Finger frame calibration changed during recording")
            self.notice.set("Finger frame calibration changed during recording. This trial will be flagged for review.")
        if getattr(self, "_force_bias_recording_changed", False):
            return
        initial_generation = getattr(self, "_force_bias_recording_generation", None)
        initial_processor = getattr(self, "_force_bias_recording_processor_id", None)
        changed = (status is not None and initial_generation is not None and
                   status.get("generation") is not None and status["generation"] != initial_generation)
        restarted = (status is not None and initial_processor is not None and
                     status.get("processor_id") is not None and status["processor_id"] != initial_processor)
        if self._force_bias_busy(snapshot) or changed or restarted:
            self._force_bias_recording_changed = True
            self.quality_issues.append("Force bias changed during recording")
            self.notice.set("Force bias changed during recording. This trial will be flagged for review.")

    def preflight(self, snapshot):
        validate_user(self.user.get())
        if getattr(self, "protocol_error", None):
            raise ValueError(self.protocol_error)
        if hasattr(self, "protocol_user") and self.user.get().strip() != self.protocol_user:
            raise ValueError("Select a user ID with a valid trial assignment before recording.")
        if self._force_bias_busy(snapshot):
            raise ValueError("Force bias is in progress. Keep all 3 sensors unloaded and wait before starting.")
        if self._finger_frame_bias_snapshot(snapshot).get("pending"):
            raise ValueError("Wait for finger frame bias confirmation before starting a trial.")
        if not self.args.demo:
            # Every live recording must carry the actual active offsets, even
            # when the optional finger-frame force requirement is unchecked.
            force_bias_record(self._force_bias_snapshot(snapshot))
        now = time.monotonic()
        pose = snapshot["pose"]
        if pose is None or now - pose.arrival > STALE_SEC:
            raise ValueError("Sensor 4 is unavailable. Start the Polhemus TF stream before this trial.")
        if self.mesh.error:
            raise ValueError(self.mesh.error)
        if self.require_ft.get() and not self.sensor4_only:
            missing = [f.title() for f, v in snapshot["fingers"].items() if v["value"] is None or now - v["arrival"] > STALE_SEC]
            if missing:
                raise ValueError("Waiting for finger-frame force: " + ", ".join(missing) + ". Check the updated publishers.")
        return pose

    def _neutral_value(self, task):
        field = getattr(self, "neutral_by_task", {}).get(task, self.neutral)
        try:
            value = float(field.get())
        except ValueError:
            return None
        return value if math.isfinite(value) and value >= 0 else None

    def _prepare_trial_start(self, snapshot=None, *, trial=None):
        trial = self.trial if trial is None else trial
        neutral_deg = self._neutral_value(trial.task)
        if neutral_deg is None:
            raise ValueError(f"{trial.task_name} neutral must be a finite, nonnegative angle in degrees.")
        counter = self._new_rotation_counter(neutral_deg)
        self.preflight(self.bridge.snapshot() if snapshot is None else snapshot)
        return counter

    def demo_recording_changed(self):
        if not self.args.demo:
            return
        enabled = self.record_demo_data.get()
        self.notice.set("New demo trials will save data." if enabled else
                        "New demo trials will run without creating data files.")
        if self.state == "ready":
            self.folder_label.set("Participant and trial folders are created when recording starts." if enabled else
                                  "Demo preview · data recording disabled · no files will be written.")

    def start_trial(self):
        if self.closing or self.state in ("countdown", "recording", "saving", "resting", "complete"):
            return False
        if getattr(self, "protocol_error", None):
            self.notice.set(self.protocol_error)
            self.participant_start_error = True
            return False
        self._participant_force_bias_error = False
        try:
            snapshot = self.bridge.snapshot()
            self._check_trial_force_bias(snapshot)
            self._check_trial_finger_frame_bias(snapshot)
            counter = self._prepare_trial_start(snapshot)
        except (ValueError, OverflowError) as exc:
            self.notice.set(str(exc))
            self.participant_start_error = True
            return False
        self._clear_rest()
        self.counter = counter
        self.participant_start_error = False
        self.manual_count = 0
        self.state = "countdown"
        self._display_baseline = tuple(snapshot["pose"].quaternion)
        self._display_baseline_source_timestamp = snapshot["pose"].source_timestamp
        self._display_reference_frame = "pickup_object"
        self._display_last_arrival = snapshot["pose"].arrival
        self._display_rotation = np.eye(3)
        self.deadline = time.monotonic() + self.preparation_sec
        self._preparation_stage = None
        self.set_controls()
        self.update_progress()
        self._show_preparation()
        self._update_preparation(time.monotonic())
        self._update_twin_pose(snapshot["pose"], time.monotonic())
        self.part_instruction.configure(text=self.participant_instruction(time.monotonic(), tracking=True))
        return True

    def _show_preparation(self):
        """Keep the countdown and live twin visible together during preparation."""
        self._preparation_layout = True
        self.mesh.pack_forget()
        self.mesh.place(relx=0, rely=0, relwidth=.7, relheight=1)
        self.rest_view.place(relx=1, rely=0, anchor="ne", relwidth=.3, relheight=.42)
        self.rest_view.lift()

    def _hide_preparation(self):
        self.rest_view.place_forget()
        if getattr(self, "_preparation_layout", False):
            self.mesh.place_forget()
            self.mesh.pack(fill="both", expand=True, padx=30)
            self._preparation_layout = False

    def _update_twin_pose(self, pose, now):
        """Keep the pickup display frame independent of measurement neutral."""
        if getattr(self, "_display_baseline", None) is None:
            self.mesh.set_pose(getattr(self, "_display_rotation", np.eye(3)), self.trial.axis or "z",
                               tracking=getattr(self, "_display_tracking", True))
            return
        measured_axis = None
        measured_pose = getattr(self, "_measured_axis_pose", None)
        if (pose is not None and measured_pose is not None and self.state == "recording"
                and self.axis_tracker is not None and self.axis_tracker.sample.axis is not None):
            # The pose drain can include a newer sample than the tick snapshot.
            if measured_pose.arrival > pose.arrival:
                pose = measured_pose
            if (pose.source_timestamp == measured_pose.source_timestamp
                    and pose.quaternion == measured_pose.quaternion):
                # The increment fixes its own axis, so it has the same local
                # components in both endpoint poses.
                measured_axis = self.axis_tracker.sample.axis
        last_arrival = getattr(self, "_display_last_arrival", None)
        if pose is not None and last_arrival is not None and pose.arrival < last_arrival:
            # A restart may have rendered a newer snapshot during this tick.
            self._display_tracking = (getattr(self, "_display_tracking", True)
                                      and now <= last_arrival + STALE_SEC)
            self.mesh.set_pose(self._display_rotation, self.trial.axis or "z", tracking=self._display_tracking)
            return
        tracking = pose is not None and 0 <= now - pose.arrival <= STALE_SEC
        if tracking:
            try:
                rotation = relative_rotation(self._display_baseline, pose.quaternion, self.alignment)
            except ValueError:
                tracking = False
            else:
                self._display_rotation = rotation
                self._display_last_arrival = pose.arrival
        self._display_tracking = tracking
        self.mesh.set_pose(self._display_rotation, self.trial.axis or "z", tracking=tracking,
                           measured_axis=measured_axis if tracking else None)

    def _update_preparation(self, now):
        if self.state == "recording":
            pickup_deadline = self._regrasp_deadline
            preparing = pickup_deadline is not None and self.previous_tracking
            if preparing and now < pickup_deadline:
                total, deadline = self.regrasp_sec, pickup_deadline
                instruction = "Adjust your grip."
            elif preparing and self._neutral_hold_start is not None:
                total, deadline = self.hold_neutral_sec, self._neutral_hold_start + self.hold_neutral_sec
                instruction = "Hold at neutral."
            else:
                if getattr(self, "_preparation_layout", False):
                    self._hide_preparation()
                return
            if not self._preparation_layout:
                self._show_preparation()
            self.rest_view.set_preparation(
                remaining=max(1, min(total, math.ceil(deadline - now))),
                total=total, instruction=instruction,
            )
            return
        if self.state != "countdown":
            return
        pickup_deadline = self.deadline - self.hold_neutral_sec
        pickup = now < pickup_deadline
        stage = "pickup" if pickup else "neutral"
        total = self.pickup_sec if pickup else self.hold_neutral_sec
        deadline = pickup_deadline if pickup else self.deadline
        if stage != getattr(self, "_preparation_stage", None):
            self._preparation_stage = stage
            title = "PICK UP THE OBJECT" if pickup else "HOLD AT NEUTRAL"
            self.status_label.set(title)
            self.notice.set(f"Pick up the object. Hold at neutral starts after this {self.pickup_sec}-second countdown." if pickup else
                            "Hold the object at neutral. The orientation baseline is captured when the countdown ends.")
        self.rest_view.set_preparation(
            remaining=max(1, min(total, math.ceil(deadline - now))),
            total=total, instruction=self.participant_instruction(now, tracking=True),
        )

    def begin_recording(self):
        self._hide_preparation()
        self._participant_force_bias_error = False
        try:
            # Recheck after the countdown; capture R0 from the most recent fresh TF.
            snapshot = self.bridge.snapshot()
            self._check_trial_force_bias(snapshot)
            self._check_trial_finger_frame_bias(snapshot)
            pose = self.preflight(snapshot)
            # Capture the current bias once without requesting another tare.
            force_bias = self._force_bias_snapshot(snapshot)
            bias_record = ({"schema_version": 1, "captured_utc": utc_now(),
                            "demo": True, "biases": None,
                            "description": ("Force acquisition disabled for live Sensor 4 testing; no hardware bias is applied."
                                            if self.sensor4_only else
                                            "Simulated force data; no hardware bias is applied.")}
                           if self.args.demo else force_bias_record(force_bias))
            when = datetime.now(self.zone)
            user = validate_user(self.user.get())
            config_metadata = getattr(self, "gui_config_metadata", {"gui_config_file": str(self.args.rest_config)})
            protocol_metadata = getattr(self, "protocol_metadata", {})
            recording_enabled = not self.args.demo or self.record_demo_data.get()
            if recording_enabled and (self.session_path is None or self.session_user != user):
                data_root = self.args.data_root / "sensor4_only" if self.sensor4_only else self.args.data_root
                session_path = create_session(data_root, user, when)
                metadata_dir = unique_directory(session_path / "SessionMetadata", f"Session_{when:%Y%m%d_%H%M%S_%f}")
                session_metadata_path = metadata_dir / "session_metadata.json"
                session = {"user_number": user, "started_local": when.isoformat(), "timezone": self.args.timezone,
                           "demo": self.args.demo, "protocol_file": str(self.args.protocol),
                           "rest_config_file": str(self.args.rest_config),
                           "rest_seconds": {key: value for key, value in asdict(self.rest_times).items()
                                            if key.endswith("_sec") and value is not None},
                           "formal_block_size": self.rest_times.formal_block_size,
                           **config_metadata, **protocol_metadata,
                           "object_to_sensor4_matrix": self.alignment.tolist(),
                           "storage_layout_version": 5, "participant_directory": session_path.name,
                           "trial_lookup": [t.lookup_fields for t in self.trials],
                           "trials": [asdict(t) for t in self.trials]}
                session_metadata_path.write_text(json.dumps(session, indent=2), encoding="utf-8")
                self.session_path, self.session_user = session_path, user
                self.session_metadata_path = session_metadata_path
            self.trial_path = (create_trial_directory(self.session_path, user, self.trial, when)
                               if recording_enabled else None)
            self._update_study_progress()
            self.baseline = pose.quaternion
            if getattr(self, "_display_baseline", None) is None:
                # Direct recording callers without preparation have no pickup frame.
                self._display_baseline = pose.quaternion
                self._display_baseline_source_timestamp = pose.source_timestamp
                self._display_reference_frame = "baseline_object"
                self._display_last_arrival = pose.arrival
                self._display_rotation = np.eye(3)
            self.axis_tracker = RotationAxisTracker(self.trial.axis) if self.trial.axis else None
            if self.axis_tracker is not None:
                self.axis_tracker.update(np.eye(3), pose.source_timestamp)
                # The captured baseline allows the first excursion in either direction.
                self.counter.update(0.0, pose.source_timestamp, elapsed_sec=0.0)
            self.started = time.monotonic()
            self._neutral_reset_arrival = None
            self._neutral_reset_events = []
            self._reset_force_release()
            self.started_utc = utc_now()
            self.tracking_interruptions = 0
            self.ft_interruptions = {finger: 0 for finger in FINGERS}
            self.ft_stale = {finger: False for finger in FINGERS}
            self.quality_issues = []
            self._force_bias_recording_generation = force_bias.get("generation") if force_bias else None
            self._force_bias_recording_processor_id = force_bias.get("processor_id") if force_bias else None
            self._force_bias_recording_changed = False
            self._finger_frames_recording = deepcopy(force_bias.get("finger_frames")) if force_bias else None
            self._finger_frames_recording_changed = False
            self.start_counters = self.bridge.counters()
            self.last_pose_drops = self.start_counters["pose_drops"]
            metadata = {"user_number": user, "trial": asdict(self.trial), "started_local": when.isoformat(),
                        **config_metadata, **protocol_metadata, "trial_lookup": self.trial.lookup_fields,
                        "started_utc": self.started_utc, "timezone": self.args.timezone, "demo": self.args.demo,
                        "data_recorded": recording_enabled, "demo_cycle_count_skipped": False,
                        "recording_kind": "trial", "target_cycles": self.target_cycles,
                        "configured_neutral_deg": config_metadata.get("configured_neutral_deg_by_task", {}).get(
                            self.trial.task, self.counter.neutral_deg),
                        "neutral_deg": self.counter.neutral_deg,
                        "cycle_detection": "direction_sequence",
                        "cycle_sequence": ["neutral", "first_direction", "neutral", "opposite_direction", "neutral"],
                        "cycle_direction_definition": (
                            "The first exit from neutral sets the direction for each cycle. "
                            "Positive > neutral_deg and negative < -neutral_deg, no target required."),
                        "rotation_cycle_quality": {
                            **self._cycle_quality_metadata(),
                            "enabled": bool(self.trial.axis),
                            "micro_gait_enabled": self._micro_gait_threshold is not None,
                        },
                        "attempted_cycles": 0, "failed_cycle_count": 0,
                        "failed_cycles": [], "cycle_results": [],
                        "neutral_crossing": "linear_between_adjacent_valid_samples",
                        "count_mode": "automatic_rotation_with_manual",
                        "mesh": str(mesh_asset_path(self.args.mesh_dir, self.trial.diameter_mm)),
                        "mesh_origin_xyz": [0.0, 0.0, 0.0], "mesh_coordinate_unit": "mm",
                        "mesh_to_sensor4_matrix": self.alignment.tolist(),
                        "object_to_sensor4_matrix": self.alignment.tolist(),
                        "rotation_frame": "moving_object", "mesh_rotation_frame": self._display_reference_frame,
                        "mesh_baseline_xyzw": list(self._display_baseline),
                        "mesh_baseline_source_timestamp_sec": self._display_baseline_source_timestamp,
                        "mesh_relative_orientation_formula": ("A.T @ R_pickup.T @ Rt @ A" if
                                                              self._display_reference_frame == "pickup_object" else
                                                              "A.T @ R0.T @ Rt @ A"),
                        "baseline_xyzw": list(self.baseline),
                        "baseline_source_timestamp_sec": pose.source_timestamp,
                        "neutral_reset_events": [],
                        "orientation_tf": {"parent": "polhemus_base", "child": "sensor4"},
                        "relative_orientation_formula": "A.T @ R0.T @ Rt @ A",
                        "axis_error_frame": "previous_object",
                        "axis_error_formula": "degrees(acos(abs(dot(increment_axis, task_axis))))",
                        "axis_increment_formula": "A.T @ R_previous.T @ R_current @ A",
                        "axis_error_minimum_rotation_deg": (self.axis_tracker.minimum_rotation_deg
                                                             if self.axis_tracker else None),
                        "axis_error_max_gap_sec": self.axis_tracker.max_gap_sec if self.axis_tracker else None,
                        "incremental_angle_definition": "sum of signed task-axis twist from consecutive valid poses",
                        "cycle_angle_definition": "sum of signed task-axis increments since the latest tracking reference",
                        "cycle_angle_reset_policy": "re-zero on tracking recovery and on neutral calibration",
                        "rotation_release_detection": {
                            "enabled": not self.sensor4_only,
                            "threshold_n": getattr(self, "release_force_threshold_n", DEFAULT_RELEASE_FORCE_THRESHOLD_N),
                            "force_metric": "sum of three bias-corrected finger-force magnitudes",
                            "max_force_age_sec": STALE_SEC,
                            "neutral_policy": "cancel unfinished cycle and allow time to adjust grip before neutral calibration",
                            "regrasp_sec": getattr(self, "regrasp_sec", DEFAULT_REGRASP_SEC),
                            "hold_neutral_sec": getattr(self, "hold_neutral_sec", DEFAULT_HOLD_NEUTRAL_SEC),
                            "applies_to": "practice and measured rotation trials",
                        },
                        "force_unit": "N", "raw_torque_unit": "N*mm", "force_axes": "finger frame",
                        "transformed_components": ["Fx", "Fy", "Fz"],
                        "topics": FORCE_TOPICS, "sensor_mapping": SENSORS,
                        "require_all_force": self.require_ft.get() and not self.sensor4_only,
                        "raw_topics": RAW_TOPICS, "raw_axes": "ATI sensor frame", "raw_bias_applied": False,
                        "force_bias": bias_record,
                        "finger_frame_calibration": deepcopy(self._finger_frames_recording),
                        "storage_layout_version": 5, "task_trial_number": self.trial.repetition,
                        "participant_directory": self.session_path.name if recording_enabled else None,
                        "session_metadata_file": (self.session_metadata_path.relative_to(self.session_path).as_posix()
                                                  if recording_enabled else None),
                        "session_metadata_base": "participant_directory",
                        "acquisition_counters_start": self.start_counters}
            self.writer = (TrialWriter(self.trial_path, metadata) if recording_enabled else PreviewWriter(metadata))
            if not self.writer.ready.wait(timeout=2):
                raise OSError("Timed out opening trial files.")
            if self.writer.error:
                raise OSError(self.writer.error)
            self.writer.add("pose", None, (pose.source_timestamp, *pose.quaternion, *pose.position))
            self.bridge.begin(self.writer, self.trial.axis, neutral_deg=self.counter.neutral_deg,
                              alignment=self.alignment, baseline=self.baseline,
                              micro_gait_force_threshold_n=self._micro_gait_threshold,
                              expected_bias=None if self.args.demo else bias_record)
            if not self.args.demo:
                self._trial_force_bias_request = None
                self._trial_force_bias_approval = None
                self._trial_finger_frame_bias_requests = {}
                self._trial_finger_frame_bias_approvals = {}
            self.state = "recording"
            self.previous_tracking = True
            self.rotation = np.eye(3)
            self.angle = 0.0
            self.info_vars["start"].set(when.strftime("%H:%M:%S  %Z"))
            self.folder_label.set(str(self.trial_path) if recording_enabled else
                                  "Demo preview · data recording disabled · no files are being written.")
            self.status_label.set("RECORDING" if recording_enabled else "DEMO PREVIEW · NOT RECORDING")
            self.notice.set("Recording live Sensor 4 orientation and cycle results; ATI is disabled." if
                            recording_enabled and self.sensor4_only else
                            "Recording all incoming raw F/T and finger-force samples. Orientation baseline reset for this trial." if
                            recording_enabled else "Demo preview started. No CSV or metadata files are written.")
            self.set_controls()
        except (OSError, ValueError) as exc:
            if self.writer and not self.writer.finished.is_set():
                self.writer.finish("start_failed", {"start_error": str(exc)})
                self.state = "saving"
            else:
                self.state = "ready"
                self.writer = None
            self.notice.set("Could not start: " + str(exc))
            self.participant_start_error = True
            self.status_label.set("START FAILED")
            self.set_controls()

    def _reset_force_release(self):
        """Clear per-trial grip state without changing any rotation references."""
        self._waiting_for_release = False
        self._force_released = False
        self._force_reacquired_at = None
        self._neutral_hold_start = None
        self._force_release_events = []
        self._force_release_event_drops = 0

    def _apply_force_release_event(self, event):
        """Apply one grip transition in the same receipt order as orientations."""
        released = event["released"]
        low_force = event.get("low_force")
        if low_force is not None and self._micro_gait_threshold is not None:
            # During pickup, wait for three contacts before starting or finishing
            # calibration. A loss here cannot fail another cycle.
            if self.counter.complete:
                return
            if self._needs_neutral:
                self._neutral_hold_start = None
                return
            self.counter.fail_micro_gait(low_force, max(0.0, event["arrival"] - self.started))
            self._waiting_for_release = True
            self.notice.set(
                f"Cycle failed. Micro finger gaiting detected on the {low_force['finger']} "
                f"(F_total = {low_force['force_n']:.3f} N). Fully release the object, then pick it up again.")
            return
        # While waiting for a full release, recovered contact leaves the
        # summed release state unchanged and cannot unlock the next cycle.
        if released == getattr(self, "_force_released", False):
            return
        phase = self.counter.phase
        self.counter.reset_partial()
        self._force_released = released
        if released:
            self._waiting_for_release = False
            self._force_reacquired_at = self._neutral_hold_start = None
            if not hasattr(self, "_force_release_events"):
                self._force_release_events = []
            self._force_release_events.append({
                "elapsed_sec": max(0.0, event["arrival"] - self.started),
                "source_timestamp_sec": event["source_timestamp_sec"],
                "force_sum_magnitude_n": event["force_sum_magnitude_n"],
                "previous_cycle_phase": phase,
                "completed_cycles": self.count,
            })
            self.notice.set("Object released. Counting is paused until neutral is recalibrated after pickup.")
        else:
            self._force_reacquired_at = event["arrival"]
            self._neutral_hold_start = self._regrasp_deadline
            self.notice.set(f"Allow {self.regrasp_sec} s to adjust the grip, then hold at neutral for {self.hold_neutral_sec} s.")

    def _snapshot_grip(self, snapshot, now):
        return grip_observation(
            snapshot.get("fingers"), now, max_age_sec=STALE_SEC,
            release_force_threshold_n=getattr(self, "release_force_threshold_n", DEFAULT_RELEASE_FORCE_THRESHOLD_N),
            micro_gait_force_threshold_n=self._micro_gait_threshold)

    def _rotation_release_events(self, snapshot, now, force_events=None):
        """Collect callback transitions without copying the waveform histories."""
        if self.sensor4_only:
            return []
        active = self.state == "recording" and self.trial.axis
        if snapshot.get("force_release_events_supported") is True:
            batch = (force_events if force_events is not None
                     else self.bridge.drain_force_release_events())
            if not active:
                return []
            drops = batch["drops"]
            if drops > getattr(self, "_force_release_event_drops", 0):
                # Require a confirmed pickup and a new neutral after unknown grip intervals.
                self.counter.reset_partial()
                self._force_released = not self._waiting_for_release
                self._force_reacquired_at = self._neutral_hold_start = None
            self._force_release_event_drops = drops
            return sorted(batch["events"], key=lambda event: event["arrival"])
        if not active:
            return []
        event = self._snapshot_grip(snapshot, now)
        return [event] if event is not None else []

    def _break_rotation_tracking(self):
        self.counter.reset_partial()
        self._neutral_hold_start = None
        if self.axis_tracker is not None:
            self.axis_tracker.break_tracking()
        self.angle = None

    def _calibrate_after_pickup(self, pose, measurement, snapshot, now):
        """Use receipt times so a queued sample cannot end the hold early."""
        held = pose.grip_confirmed
        if held is None:
            grip = self._snapshot_grip(snapshot, now)
            held = grip is not None and not grip["released"] and "low_force" not in grip
        if not held or self.angle is None:
            self._neutral_hold_start = None
            return False
        if self._neutral_hold_start is None or measurement.status in ("waiting", "tracking_gap"):
            self._neutral_hold_start = pose.arrival
        if pose.arrival < self._neutral_hold_start + self.hold_neutral_sec:
            return False
        self._capture_neutral(pose, pose.arrival, after_pickup=True)
        self.notice.set(f"Neutral recalibrated. Start a new cycle. {self.count}/{self.target_cycles} cycles completed.")
        return True

    def process_poses(self, poses, now, allow_finish=True, *, force_events=None):
        if self.baseline is None:
            return
        snapshot = self.bridge.snapshot()
        now = max(now, time.monotonic())
        events = self._rotation_release_events(snapshot, now, force_events)
        event_index = 0
        pose_drops = snapshot["pose_drops"]
        if self.state == "recording" and pose_drops != self.last_pose_drops:
            self._break_rotation_tracking()
            self.last_pose_drops = pose_drops
        for pose in poses:
            if pose.arrival < (self.started or 0):
                continue
            reset_arrival = getattr(self, "_neutral_reset_arrival", None)
            if reset_arrival is not None and pose.arrival <= reset_arrival:
                continue
            while event_index < len(events) and events[event_index]["arrival"] <= pose.arrival:
                self._apply_force_release_event(events[event_index])
                event_index += 1
            try:
                # Measurement neutral and the pickup display reference are independent.
                # The tracker measures rotation about moving object axes.
                rotation = relative_rotation(self.baseline, pose.quaternion, self.alignment)
            except ValueError:
                if self.state == "recording":
                    self._break_rotation_tracking()
                continue
            self.rotation = rotation
            if self.state == "recording":
                phase = "manual_gaiting"
                if self.trial.axis:
                    measurement = self.axis_tracker.update(rotation, pose.source_timestamp)
                    if measurement is None:
                        continue  # A duplicate source timestamp cannot advance the cycle.
                    self._measured_axis_pose = pose
                    measured_axis = measurement.axis or (None, None, None)
                    self.writer.add("axis_error", None, (
                        pose.source_timestamp, pose.arrival - self.started,
                        measurement.step_rotation_deg, measurement.step_angle_deg,
                        measurement.accumulated_angle_deg, *measured_axis,
                        measurement.error_deg, measurement.continuous, measurement.status,
                    ))
                    if measurement.status in ("waiting", "tracking_gap"):
                        # Missing motion cannot be integrated: establish a new
                        # local zero and require the whole unfinished cycle again.
                        self.angle = 0.0
                        self.counter.reset_partial()
                    elif measurement.step_angle_deg is None:
                        self.angle = None
                        self.counter.reset_partial()
                    else:
                        self.angle = (0.0 if self.angle is None else self.angle) + measurement.step_angle_deg
                    reacquired_at = getattr(self, "_force_reacquired_at", None)
                    if getattr(self, "_waiting_for_release", False):
                        phase = "awaiting_release"
                    elif (getattr(self, "_force_released", False)
                            or (reacquired_at is not None and pose.arrival < reacquired_at)):
                        phase = "object_released"
                    elif reacquired_at is not None and pose.arrival < self._regrasp_deadline:
                        phase = "object_pickup"
                    elif reacquired_at is not None:
                        if self._calibrate_after_pickup(pose, measurement, snapshot, now):
                            continue  # The neutral_reset row represents this pose.
                        phase = "neutral_calibration"
                    elif self.angle is not None:
                        previous_attempts = self.counter.attempted_cycles
                        self.counter.update(
                            self.angle, pose.source_timestamp,
                            axial_error_deg=measurement.error_deg,
                            elapsed_sec=max(0.0, pose.arrival - self.started),
                        )
                        phase = self.counter.phase
                        if self.counter.attempted_cycles > previous_attempts and self.counter.cycle_results[-1]["failed"]:
                            phase = "cycle_failed"
                            result = self.counter.cycle_results[-1]
                            self.notice.set(
                                f"Cycle failed: {result['exceedance_ratio']:.1%} of valid axial-error samples "
                                f"exceed {self.counter.axial_error_threshold_deg:g}°. "
                                f"Successful cycles: {self.count}/{self.target_cycles}. Continue; data recording remains active.")
                    else:
                        phase = self.counter.phase
                else:
                    self.angle = 0.0
                self.writer.add("progress", None, (pose.source_timestamp, pose.arrival - self.started,
                                                   self.angle, self.count, phase))
                if self.count >= self.target_cycles and allow_finish:
                    for event in events[event_index:]:
                        self._apply_force_release_event(event)
                    self.finish_trial("completed")
                    return
        for event in events[event_index:]:
            self._apply_force_release_event(event)

    def axis_motion_text(self, tracking=True, *, participant=False):
        """Keep participant feedback concise while retaining advisor diagnostics."""
        if not self.trial.axis:
            return "" if participant else "Axis error: N/A · Finger gaiting"
        if self.baseline is None or self.axis_tracker is None:
            return "Axis error: — · Start trial to measure"
        measurement = self.axis_tracker.sample
        if not tracking:
            error = "— · Tracking unavailable"
        elif measurement.error_deg is not None:
            error = f"{measurement.error_deg:.1f}°"
        elif measurement.status == "low_motion":
            error = "— · Motion too small"
        else:
            error = "— · Waiting for motion"
        text = f"Axis error: {error}"
        if participant:
            return f"{text}   ·   Measured axis (black dashes)" if self.state == "recording" else text
        partial = " (partial)" if not measurement.continuous else ""
        text += f"   ·   Accumulated angle: {measurement.accumulated_angle_deg:+.1f}°{partial}"
        if self.sensor4_only:
            attempts = self.counter.attempted_cycles + self.manual_count
            rate = f"{self.count / attempts:.1%}" if attempts else "—"
            text += (f"\nSuccessful: {self.count} · Failed: {len(self.counter.failed_cycles)} · "
                     f"Attempts: {attempts} · Success rate: {rate}"
                     f"\nFailure rule: error > {self.counter.axial_error_threshold_deg:g}° in "
                     f"> {self.counter.axial_error_max_exceedance_ratio:.1%} of valid movement samples")
        return text

    def observe_ft_quality(self, snapshot, now):
        """Also retain interruptions that have not recovered by the end of a trial."""
        if self.sensor4_only:
            return
        for finger, item in snapshot["fingers"].items():
            stale = item["value"] is None or now - item["arrival"] > STALE_SEC
            if stale and not self.ft_stale[finger]:
                self.ft_interruptions[finger] += 1
            self.ft_stale[finger] = stale

    def _process_pending_updates(self, snapshot, now):
        if snapshot.get("force_release_events_supported") is True:
            updates = self.bridge.drain_recording_updates()
            poses = updates["poses"]
        else:
            updates = None
            poses = self.bridge.drain_poses()
        self.process_poses(poses, now, force_events=updates)
        return poses[-1] if poses else snapshot["pose"]

    def manual_cycle(self):
        if self.state != "recording" or self._needs_neutral:
            return
        # A release or an automatic completion may already be queued between ticks.
        previous_count, previous_reset = self.count, self._neutral_reset_arrival
        pose = self._process_pending_updates(self.bridge.snapshot(), time.monotonic())
        if (self.state != "recording" or self._needs_neutral or self.count != previous_count
                or self._neutral_reset_arrival != previous_reset):
            return
        if pose is None or time.monotonic() - pose.arrival > STALE_SEC:
            self.notice.set("Tracking unavailable. Restore sensor 4 before counting a cycle.")
            return
        self.manual_count += 1
        self.counter.count = min(self.target_cycles, self.counter.count + 1)
        # A manually credited cycle must not also finish the pending automatic sequence.
        self.counter.reset_partial()
        self.writer.add("progress", None, (pose.source_timestamp, time.monotonic() - self.started, self.angle, self.count, "manual_cycle"))
        if self.count >= self.target_cycles:
            self.finish_trial("completed")
        self.update_progress()

    def stop_current(self):
        self.finish_trial("stopped")

    def _can_restart_trial(self):
        return (not self.closing and not getattr(self, "protocol_error", None)
                and self.state in ("countdown", "recording", "finished", "resting")
                and (self.state != "recording" or self.writer is not None)
                and getattr(self, "_restart_pending", None) is None)

    def restart_trial(self):
        """Save and archive this attempt, then prepare the same trial again."""
        if not self._can_restart_trial():
            return False
        writer = self.writer
        if writer is not None:
            metadata = writer.metadata
            if (metadata.get("user_number") != self.user.get().strip()
                    or metadata.get("trial") != asdict(self.trial)):
                writer = None
        if self.state == "recording" and writer is None:
            self.notice.set("Restart stopped because the recording does not match the selected trial and participant.")
            return False
        self._restart_pending = {"index": self.index, "user": self.user.get().strip(), "writer": writer}
        if self.state == "recording":
            self.finish_trial("restarted")
            self.notice.set("Saving the current attempt before archiving and restarting this trial.")
            self.poll_writer()
        else:
            if self.state == "countdown":
                self.finish_trial("restarted")
            elif self.state == "resting":
                self._clear_rest()
            self.state = "finished"
            self._complete_trial_restart()
        return True

    def _complete_trial_restart(self):
        pending = getattr(self, "_restart_pending", None)
        if pending is None:
            return
        if self.closing:
            self._restart_pending = None
            return
        if pending["index"] != self.index or pending["user"] != self.user.get().strip():
            self._restart_pending = None
            self.notice.set("Restart cancelled because the selected trial or participant changed.")
            self.set_controls()
            return
        writer = pending["writer"]
        if writer is not None and not writer.finished.is_set():
            return
        archived = None
        if (writer is not None and getattr(writer, "recording_enabled", True)
                and writer.metadata.get("recording_kind") == "trial" and writer.path is not None):
            try:
                archived = archive_trial_directory(writer.path)
            except OSError as exc:
                self._restart_pending = None
                self.status_label.set("RESTART FAILED")
                self.notice.set(f"Could not archive the current attempt; restart stopped: {exc}")
                self.set_controls()
                return
            writer.path = archived
            self._update_study_progress()
        self._restart_pending = None
        self._clear_rest()
        self.state = "finished"
        self._select_trial(pending["index"])
        self.writer = None
        self.trial_path = None
        self.started = None
        if archived is not None:
            self.folder_label.set(f"Previous attempt archived at {archived}")
        self.start_trial()

    def finish_trial(self, result, update_ui=True):
        if self.state == "countdown":
            self.state = "ready"
            if update_ui:
                self._hide_preparation()
                self.status_label.set("READY")
                self.notice.set("Countdown cancelled. No trial was recorded.")
                self.set_controls()
            return
        if self.state != "recording":
            return
        _, poses = self.bridge.end_with_poses()
        stopped_at = time.monotonic()
        pose_at_stop = self.bridge.snapshot()["pose"]
        # Consume already acquired poses before committing the final count.
        self.process_poses(poses, time.monotonic(), allow_finish=False)
        snapshot = self.bridge.snapshot()
        self._observe_force_bias_quality(snapshot)
        self.observe_ft_quality(snapshot, time.monotonic())
        if self.axis_tracker is not None and (pose_at_stop is None or stopped_at - pose_at_stop.arrival > STALE_SEC):
            self.axis_tracker.break_tracking()
        end_counters = self.bridge.counters()
        self.quality_issues = (["Force bias changed during recording"]
                               if getattr(self, "_force_bias_recording_changed", False) else [])
        if getattr(self, "_finger_frames_recording_changed", False):
            self.quality_issues.append("Finger frame calibration changed during recording")
        for finger in FINGERS:
            key = "force_" + finger
            if (self.ft_interruptions[finger] or self.ft_stale[finger]
                    or end_counters["gaps"][key] > self.start_counters["gaps"][key]):
                self.quality_issues.append(f"{finger} force interrupted")
            if end_counters["invalid"][key] > self.start_counters["invalid"][key]:
                self.quality_issues.append(f"{finger} invalid force samples")
            raw_key = "raw_" + finger
            if end_counters["gaps"][raw_key] > self.start_counters["gaps"][raw_key]:
                self.quality_issues.append(f"{finger} raw F/T interrupted")
            if end_counters["invalid"][raw_key] > self.start_counters["invalid"][raw_key]:
                self.quality_issues.append(f"{finger} invalid raw F/T samples")
        if self.tracking_interruptions:
            self.quality_issues.append("orientation tracking interrupted")
        if end_counters["pose_drops"] > self.start_counters["pose_drops"]:
            self.quality_issues.append("orientation queue overflow")
        if getattr(self, "_force_release_event_drops", 0):
            self.quality_issues.append("force-release event queue overflow")
        timing = getattr(self.bridge, "stream_timing", None)
        if not isinstance(timing, dict):
            timing = {}
        if timing:
            reference = timing["pose_sensor4"]
            for name, stream in timing.items():
                stream["rate_hz"] = None
                if not stream["count"]:
                    self.quality_issues.append(f"{name} missing")
                    continue
                span = stream["last_source_timestamp_sec"] - stream["first_source_timestamp_sec"]
                if span > 0 and not stream["nonincreasing_count"]:
                    stream["rate_hz"] = (stream["count"] - 1) / span
                if stream["nonincreasing_count"]:
                    self.quality_issues.append(f"{name} nonincreasing timestamps")
                if stream["max_source_gap_sec"] > STALE_SEC:
                    self.quality_issues.append(f"{name} source gap over {STALE_SEC:g} s")
                if reference["count"]:
                    if stream["first_source_timestamp_sec"] - reference["first_source_timestamp_sec"] > STALE_SEC:
                        self.quality_issues.append(f"{name} started late relative to Sensor 4")
                    if reference["last_source_timestamp_sec"] - stream["last_source_timestamp_sec"] > STALE_SEC:
                        self.quality_issues.append(f"{name} ended early relative to Sensor 4")
                if stream.get("min_receipt_minus_source_sec", 0) < -0.010:
                    self.quality_issues.append(f"{name} timestamp over 10 ms ahead of GUI clock")
        if self.count >= self.target_cycles and result in ("stopped", "closed", "interrupted", "terminated"):
            result = "completed"
        try:
            notes = self.notes.get().strip()
        except tk.TclError:
            # A caller may already have destroyed Tk before mainloop returned.
            notes = ""
        demo_skipped = result == "demo_skipped"
        if demo_skipped and snapshot["pose"] is not None:
            self.writer.add("progress", None, (snapshot["pose"].source_timestamp,
                                               time.monotonic() - self.started, self.angle,
                                               self.count, "demo_skipped"))
        self.writer.finish(result, {"completed_cycles": self.count, "duration_sec": time.monotonic() - self.started,
                                   "attempted_cycles": self.counter.attempted_cycles + self.manual_count,
                                   "manual_cycles": self.manual_count,
                                   "failed_cycle_count": len(self.counter.failed_cycles),
                                   "failed_cycles": deepcopy(self.counter.failed_cycles),
                                   "cycle_results": deepcopy(self.counter.cycle_results),
                                   "neutral_reset_events": deepcopy(getattr(self, "_neutral_reset_events", [])),
                                   "object_release_count": len(getattr(self, "_force_release_events", [])),
                                   "object_release_events": deepcopy(getattr(self, "_force_release_events", [])),
                                   "force_release_event_drops": getattr(self, "_force_release_event_drops", 0),
                                   "demo_cycle_count_skipped": demo_skipped,
                                   "accumulated_angle_deg": (self.axis_tracker.sample.accumulated_angle_deg
                                                             if self.axis_tracker else None),
                                   "incremental_angle_continuous": (self.axis_tracker.sample.continuous
                                                                    if self.axis_tracker else None),
                                   "notes": notes, "tracking_interruptions": self.tracking_interruptions,
                                   "ft_interruptions": dict(self.ft_interruptions), "ft_stale_at_finish": dict(self.ft_stale),
                                   "quality_issues": self.quality_issues,
                                   "stream_timing": timing,
                                   "acquisition_counters_end": end_counters})
        self.state = "saving"
        if update_ui:
            if getattr(self, "_preparation_layout", False):
                self._hide_preparation()
            self.status_label.set("SAVING" if getattr(self.writer, "recording_enabled", True) else "FINISHING PREVIEW")
            self.notice.set("Finishing CSV writes…" if getattr(self.writer, "recording_enabled", True) else
                            "Finishing demo preview…")
            self.set_controls()

    def poll_writer(self):
        if self.state == "recording" and self.writer.error:
            self.finish_trial("write_error")
        if self.state != "saving" or not self.writer or not self.writer.finished.is_set():
            return
        writer = self.writer
        self.state = "finished"
        if getattr(self, "_restart_pending", None) is not None:
            self._complete_trial_restart()
            return
        self._update_study_progress(writer)
        incomplete = [f for f in FINGERS if writer.counts[f] == 0 and not self.sensor4_only]
        incomplete_raw = [f for f in FINGERS if writer.raw_counts[f] == 0 and not self.sensor4_only]
        self._review_data = False
        if writer.error:
            self.status_label.set("SAVE ERROR")
            self.notice.set("Recording error: " + writer.error)
        elif not getattr(writer, "recording_enabled", True):
            self.status_label.set("DEMO PREVIEW · SKIPPED" if writer.result == "demo_skipped" else
                                  "DEMO PREVIEW · COMPLETE" if writer.result == "completed" else
                                  "DEMO PREVIEW · STOPPED")
            self.notice.set("Demo preview finished. No data files were written.")
        elif writer.overflows or incomplete or incomplete_raw or self.quality_issues:
            self._review_data = True
            self.status_label.set("SAVED · REVIEW DATA")
            issues = list(self.quality_issues)
            if writer.overflows:
                issues.append(f"{writer.overflows} writer queue drops")
            if incomplete:
                issues.append("empty force: " + ", ".join(incomplete))
            if incomplete_raw:
                issues.append("empty raw F/T: " + ", ".join(incomplete_raw))
            self.notice.set(f"Saved {self.count}/{self.target_cycles} cycles. Review: " + "; ".join(issues) + ".")
        else:
            self.status_label.set("COMPLETE · SAVED" if writer.result == "completed" else
                                  "DEMO SKIPPED · SAVED" if writer.result == "demo_skipped" else "STOPPED · SAVED")
            self.notice.set(f"Saved {self.count}/{self.target_cycles} cycles with live Sensor 4 tracking; ATI was disabled."
                            if self.sensor4_only else
                            f"Saved {self.count}/{self.target_cycles} cycles and {sum(writer.counts.values()):,} finger-force samples.")
        self.set_controls()
        self.update_progress()
        self._begin_rest()

    def _begin_rest(self):
        """Rest after a saved complete trial, using the next protocol boundary."""
        next_index = self._next_trial_index()
        if not self._completed_trial_saved() or next_index is None:
            return False
        spec = self.rest_times.between(self.trial, self.trials[next_index],
                                       formal_number=self._formal_trial_number(self.index))
        if spec.total_sec == 0:
            return False
        now = time.monotonic()
        self.rest_countdown = RestCountdown(spec, now)
        self.rest_next_index = next_index
        self.rest_user = self.user.get().strip()
        self.rest_skipped = False
        self.rest_skipped_at = None
        self.rest_screen_visible = True
        self.state = "resting"
        self._set_trial_labels(next_index, preview=True)
        self.rest_view.place(relx=0, rely=0, relwidth=1, relheight=1)
        self.rest_view.lift()
        self.rest_view.show_demo(self.trials[next_index])
        prefix = "Data saved." if getattr(self.writer, "recording_enabled", True) else "Demo preview finished."
        if not getattr(self, "_review_data", False):
            self.notice.set(f"{prefix} {REST_TITLES[spec.kind]} for {spec.total_sec} seconds.")
        self.set_controls()
        self._update_rest(now)
        return True

    def _update_rest(self, now):
        if self.rest_countdown is None:
            return
        status = self.rest_countdown.snapshot(self.rest_skipped_at if self.rest_skipped else now)
        if self.rest_skipped:
            status = status._replace(remaining=0, complete=True)
        if self.state == "resting" and status.complete:
            self.state = "finished"
            if not getattr(self, "_review_data", False):
                self.notice.set("Rest skipped. Press SPACE when ready for the next trial." if self.rest_skipped else
                                "Rest complete. Press SPACE in the participant window when ready for the next trial.")
            self.set_controls()
        instruction = None
        if self._force_bias_busy():
            instruction = "Force bias is in progress. Keep all force sensors unloaded and wait."
        elif (status.complete and self._requires_trial_force_bias(self.rest_next_index)
              and not self._trial_force_bias_ready(self.rest_next_index)):
            instruction = "Please wait for the researcher to complete Force bias before the next trial."
        elif (status.complete and self._requires_trial_force_bias(self.rest_next_index)
              and not self._trial_finger_frame_bias_ready(self.rest_next_index)):
            instruction = "Please wait for the researcher to complete all three finger frame biases before the next trial."
        elif self.participant_start_error:
            instruction = "Unable to start. Please ask the researcher."
        elif self.user.get().strip() != self.rest_user:
            instruction = "Please wait for the researcher."
        else:
            prefix = "DEMO · " if self.args.demo else ""
            instruction = (f"{prefix}Rest skipped. Press SPACE for the next trial." if self.rest_skipped else
                           "Press SPACE when you are ready for the next trial." if status.complete else
                           f"{prefix}Press SPACE to skip the remaining rest.")
        self.rest_view.set_rest(
            kind=self.rest_countdown.spec.kind, elapsed=status.elapsed,
            total=self.rest_countdown.spec.total_sec, remaining=status.remaining,
            progress=status.progress, complete=status.complete,
            instruction=instruction,
            skipped=self.rest_skipped,
        )
        label = "REST SKIPPED" if self.rest_skipped else "REST COMPLETE" if status.complete else f"REST · {status.remaining} s remaining"
        self.status_label.set(f"REVIEW DATA · {label}" if getattr(self, "_review_data", False) else label)

    def _clear_rest(self, *, restore_header=True):
        if self.rest_screen_visible:
            self.rest_view.stop_demo()
            self.rest_view.place_forget()
            if restore_header:
                self._set_trial_labels(self.index)
        self.rest_screen_visible = False
        self.rest_countdown = None
        self.rest_next_index = None
        self.rest_user = None
        self.rest_skipped = False
        self.rest_skipped_at = None

    def draw_progress(self):
        if not hasattr(self, "part_progress"):
            return
        c = self.part_progress
        c.delete("all")
        w = max(1, c.winfo_width())
        c.create_rectangle(0, 0, w, 12, fill="#E5EEED", outline="")
        if self.count:
            c.create_rectangle(0, 0, w * self.count / self.target_cycles, 12, fill=TEAL, outline="")

    def update_progress(self):
        self.count_label.set(f"{self.count} / {self.target_cycles}")
        self.part_count.configure(text=f"{self.count} / {self.target_cycles}")
        self.progress["maximum"] = self.target_cycles
        self.progress["value"] = self.count
        self.draw_progress()

    def tick(self):
        if self.shutdown_signals is not None and self.shutdown_signals.requested:
            self.close(self.shutdown_signals.reason)
            return
        if self.closing:
            return
        now = time.monotonic()
        snapshot = self.bridge.snapshot()
        self._update_force_bias(snapshot)
        self._update_finger_frame_bias(snapshot)
        pose = self._process_pending_updates(snapshot, now)
        tracking = pose is not None and now - pose.arrival <= STALE_SEC
        self.pose_label.set("Sensor 4 · tracking" if tracking else "Sensor 4 · OFFLINE")
        self._update_cycle_controls(snapshot, now)
        if self.state == "recording":
            self.observe_ft_quality(snapshot, now)
            if not tracking:
                self._neutral_hold_start = None
                if self.previous_tracking:
                    self._break_rotation_tracking()
                    self.tracking_interruptions += 1
        self.previous_tracking = tracking
        if self.state == "countdown" and now >= self.deadline:
            self.begin_recording()
        self._update_preparation(now)
        self.poll_writer()
        self._update_rest(now)
        for finger, item in snapshot["fingers"].items():
            fresh = item["value"] is not None and now - item["arrival"] <= STALE_SEC
            values = item["value"][:3] if fresh else None
            self.charts[finger].draw(values)
            label = ("N/A · Sensor 4 test · ATI disabled" if self.sensor4_only else
                     f"Live  ·  {item['rate']:.0f} Hz" if fresh else "Offline · waiting for force")
            if not self.args.demo:
                missing = [name for key, name in (("raw_arrival", "raw F/T"), ("pose_arrival", "pose"))
                           if key in item and (item[key] is None or now - item[key] > STALE_SEC)]
                if missing:
                    label += " · Missing " + " and ".join(missing)
            self.chart_status[finger].set(label)
        self._refresh_waveforms(now, force_bias=snapshot.get("force_bias"))
        while not self.events.empty():
            level, message = self.events.get_nowait()
            if self.state == "ready" or level == "error":
                self.notice.set(message)
        self.part_instruction.configure(text=self.participant_instruction(now, tracking))
        angle_text = "—" if self.angle is None else f"{self.angle:+.1f}°"
        neutral_deg = self._neutral_value(self.trial.task) if self.state == "ready" else self.counter.neutral_deg
        angle_label = (f"Cycle angle  {angle_text}   ·   Neutral ±{_neutral_text(neutral_deg)}°"
                       if self.trial.axis and neutral_deg is not None else "")
        if self.state == "recording" and self._needs_neutral:
            angle_label = "Cycle counting paused"
        self.part_angle.configure(text=angle_label)
        self.axis_motion_label.set(self.axis_motion_text(tracking))
        self.part_axis_motion.configure(text=self.axis_motion_text(tracking, participant=True))
        if not self.rest_screen_visible:
            self._update_twin_pose(pose, time.monotonic())
        self.update_progress()
        self.root.after(50, self.tick)

    def open_visualization_options(self):
        """Open the waveform signal chooser while the advisor remains active."""
        view = getattr(self, "waveform_view", None)
        if not self.closing and view is not None:
            view.open_options()

    def _refresh_waveforms(self, now, *, force_bias=None):
        """Refresh visible history at 5 Hz without changing acquisition cadence."""
        view = getattr(self, "waveform_view", None)
        if self.closing or view is None or not view.winfo_ismapped():
            return
        last = getattr(self, "_waveform_last_refresh", None)
        if last is not None and now - last < .2:
            return
        history = self.bridge.force_history_snapshot(now=now)
        view.set_raw_bias_status(force_bias)
        view.refresh(history, now)
        self._waveform_last_refresh = now

    def close(self, reason="closed"):
        if self.closing:
            return
        self.closing = True
        self._restart_pending = None
        self.close_reason = reason
        # main() owns the synchronous save/join, including exceptional exits.
        self.root.quit()

    def shutdown(self, reason=None):
        """Finish the active trial and join both workers before destroying Tk."""
        if self.shutdown_complete:
            return self.shutdown_ok
        self.closing = True
        self._restart_pending = None
        reason = reason or self.close_reason
        errors = []
        report("stopping; finishing the active measurement…")
        try:
            self.finish_trial(reason, update_ui=False)
        except Exception as exc:
            # Even if summarizing the trial fails, preserve already queued data.
            errors.append(f"trial finalization: {exc}")
            try:
                self.bridge.end()
            except Exception as detach_exc:
                errors.append(f"stopping trial acquisition: {detach_exc}")
        try:
            if self.writer is not None:
                extra = {"shutdown_errors": list(errors)} if errors else None
                # Idempotent: keep an earlier 'completed' or 'start_failed' result.
                self.writer.finish("shutdown_error" if errors else reason, extra)
                self.writer.wait()
                if self.state == "saving":
                    self._update_study_progress(self.writer)
                if self.writer.error:
                    errors.append(f"saving {self.writer.path}: {self.writer.error}")
                elif getattr(self.writer, "recording_enabled", True):
                    report(f"saved {self.writer.path}")
                    if self.writer.overflows:
                        report(f"review data; {self.writer.overflows} samples were dropped by the writer queue.", error=True)
                else:
                    report("demo preview ended; no data files were written.")
        except Exception as exc:
            errors.append(f"CSV writer shutdown: {exc}")
        finally:
            try:
                self.bridge.stop()
            except Exception as exc:
                errors.append(f"acquisition shutdown: {exc}")
        # ROS cleanup errors are queued by its worker after all cleanup attempts.
        while not self.events.empty():
            level, message = self.events.get_nowait()
            if level == "error":
                errors.append(message)
        self.shutdown_complete = True
        self.shutdown_ok = not errors
        for message in errors:
            report(message, error=True)
        return self.shutdown_ok


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo", action="store_true",
                        help="Run simulated demo or configured live Sensor 4 test; output is under User_Study_Data/demo/.")
    parser.add_argument("--data-root", type=Path, default=None)
    parser.add_argument("--protocol", type=Path, default=PROJECT_ROOT / "docs/user_study_docs/Trials_lookup.csv")
    parser.add_argument("--user-assignments", type=Path,
                        default=PROJECT_ROOT / "docs/user_study_docs/user_set_assignments.json")
    parser.add_argument("--task-sets", type=Path,
                        default=PROJECT_ROOT / "docs/user_study_docs/latin_square_design/task_sets.json")
    parser.add_argument("--gui-config", "--rest-config", dest="rest_config", metavar="PATH", type=Path, default=GUI_CONFIG_FILE,
                        help="GUI configuration: rest durations, sensor4 rotation, TF tolerance, and chart limits.")
    parser.add_argument("--mesh-dir", type=Path, default=PROJECT_ROOT / "utils/object_meshes",
                        help="Prepared 50mm/80mm GLB models; legacy STL is also supported.")
    parser.add_argument("--timezone", default="America/New_York", help="Timezone for session and trial folder names.")
    args = parser.parse_args(argv)
    args.data_root = (args.data_root or (STUDY_DATA_DIR / "demo" if args.demo else STUDY_DATA_DIR)).expanduser().resolve()
    args.protocol = args.protocol.expanduser().resolve()
    args.user_assignments = args.user_assignments.expanduser().resolve()
    args.task_sets = args.task_sets.expanduser().resolve()
    args.rest_config = args.rest_config.expanduser().resolve()
    args.mesh_dir = args.mesh_dir.expanduser().resolve()
    return args


def main(argv=None):
    args = parse_args(argv)
    root = app = None
    status = 0
    with ShutdownSignals() as shutdown_signals:
        try:
            root = tk.Tk()

            def callback_error(_kind, exc, _traceback):
                nonlocal status
                status = 1
                report(str(exc), error=True)
                if app is not None:
                    app.close("error")
                else:
                    root.quit()

            root.report_callback_exception = callback_error
            app = StudyApplication(root, args, shutdown_signals=shutdown_signals)
            root.mainloop()
        except KeyboardInterrupt:
            # Fallback for a dependency explicitly raising KeyboardInterrupt.
            if app is not None:
                app.close_reason = "interrupted"
        except Exception as exc:
            status = 1
            if app is not None:
                app.close_reason = "error"
            report(str(exc), error=True)
        finally:
            try:
                if app is not None:
                    reason = shutdown_signals.reason if shutdown_signals.requested else app.close_reason
                    if not app.shutdown(reason):
                        status = 1
            finally:
                if root is not None:
                    try:
                        root.destroy()
                    except tk.TclError:
                        pass  # Tk may already have been destroyed by its owner.
    return status


if __name__ == "__main__":
    raise SystemExit(main())
