"""Participant preparation and rest countdowns, independent of acquisition."""
from __future__ import annotations

import math
import tkinter as tk

from utils.gui.trial_demo import TrialDemo


INK = "#17273D"
MUTED = "#65758A"
TEAL = "#147D79"
TRACK = "#E5EEED"
REST_TITLES = {
    "practice_trial_rest": "Rest after a practice trial",
    "formal_trial_rest": "Rest after a formal trial",
    "formal_block_rest": "Rest after a trial block",
    "objects": "Rest between objects",
}


class RestCountdownView(tk.Frame):
    """Rest shows the next movement beside the timer. Preparation uses only the timer.

    The owner places this frame over the participant's trial content. Updates
    step with whole seconds rather than the acquisition/redraw frequency.
    """

    def __init__(self, master, bg="#FFFFFF"):
        super().__init__(master, background=bg)
        self.canvas = tk.Canvas(self, background=bg, highlightthickness=0,
                                width=300, height=420)
        self.canvas.pack(fill="both", expand=True)
        self.demo = TrialDemo(self, bg)
        self.font_scale = 1.0
        self._state = None
        self._rendered = None
        self.canvas.bind("<Configure>", self._on_configure)

    def show_demo(self, trial):
        # Match the participant header's left inset and reserve the right 40% for rest.
        self.demo.place(x=36, rely=.04, relwidth=.60, width=-36, relheight=.74)
        self.demo.play(trial)

    def stop_demo(self):
        self.demo.stop()
        self.demo.place_forget()

    def set_font_scale(self, scale):
        scale = float(scale)
        if not math.isfinite(scale) or scale <= 0:
            raise ValueError("Rest font scale must be positive and finite.")
        if scale != self.font_scale:
            self.font_scale = scale
            self._draw()

    def set_rest(self, kind: str, elapsed: int, total: int, remaining: int,
                 progress: float, complete: bool, next_label: str = "",
                 instruction: str | None = None, skipped: bool = False):
        total = max(0, int(total))
        elapsed = min(total, max(0, int(elapsed)))
        remaining = min(total, max(0, int(remaining)))
        progress = float(progress)
        if not math.isfinite(progress):
            raise ValueError("Rest progress must be finite.")
        # Quantize the arc too: passing sub-second timer updates must not
        # rebuild the whole Canvas dozens of times between displayed seconds.
        steps = max(1, total)
        step = int(min(1.0, max(0.0, progress)) * steps + 1e-9)
        progress = 1.0 if complete and not skipped else min(1.0, step / steps)
        state = (kind, elapsed, total, remaining, progress, bool(complete), next_label, instruction, bool(skipped))
        if state != self._state:
            self._state = state
            self._draw()

    def set_preparation(self, remaining: int, total: int = 5,
                        instruction: str | None = None):
        """Use the same ring for the preparation before recording begins."""
        total = max(0, int(total))
        remaining = min(total, max(0, int(remaining)))
        elapsed = total - remaining
        self.set_rest(kind="preparation", elapsed=elapsed, total=total,
                      remaining=remaining, progress=elapsed / total if total else 1.0,
                      complete=remaining == 0, instruction=instruction)

    def _on_configure(self, event):
        self._draw(event.width, event.height)

    def _draw(self, width=None, height=None):
        if self._state is None:
            return
        width = self.canvas.winfo_width() if width is None else width
        height = self.canvas.winfo_height() if height is None else height
        if width < 40 or height < 40:
            return
        rendered = (width, height, self.font_scale, self._state)
        if rendered == self._rendered:
            return
        self._rendered = rendered
        kind, elapsed, total, remaining, progress, complete, next_label, instruction, skipped = self._state
        c = self.canvas
        c.delete("all")
        # Preparation uses a compact corner panel beside the live twin.
        preparing = kind == "preparation"
        reference_width, reference_height = (240, 240) if preparing else (960, 550)
        scale = max(.45, min(self.font_scale, width / reference_width, height / reference_height))
        padding = max(12, min(width * .04, height * .03))
        text_width = max(40, width - 2 * padding)

        def font(size, bold=False):
            return ("DejaVu Sans", max(7, round(size * scale)),
                    "bold" if bold else "normal")

        if preparing:
            title = "Ready" if complete else "Get ready"
            cx, cy = width / 2, height * .5
            radius = min(width * .28, height * .28, 200 * scale)
            title_y, title_width, title_size = height * .085, text_width, 24
        else:
            title = "Rest skipped" if skipped else "Rest complete" if complete else REST_TITLES[kind]
            cx, cy = width * .79, height * .445
            radius = min(width * .15, height * .245, 180 * scale)
            title_y, title_width, title_size = cy - radius - height * .10, width * .38, 18
        c.create_text(cx, title_y, text=title, fill=TEAL if complete else INK,
                      font=font(title_size, True), width=title_width, justify="center")
        if next_label:
            c.create_text(width * .31, height * .02, text=next_label, fill=MUTED,
                          font=font(13), width=width * .56, justify="center")

        line_width = max(6, 12 * scale)
        bounds = (cx - radius, cy - radius, cx + radius, cy + radius)
        c.create_oval(*bounds, outline=TRACK, width=line_width)
        if (complete and not skipped) or progress >= 1:
            c.create_oval(*bounds, outline=TEAL, width=line_width)
        elif progress > 0:
            c.create_arc(*bounds, start=90, extent=-360 * progress,
                         style="arc", outline=TEAL, width=line_width)
        c.create_text(cx, cy, text=str(remaining), fill=INK,
                      font=font(72, True))
        if not preparing and not complete and not skipped:
            c.create_text(width / 2, height * .84, text="Put the cylindrical object on the platform.",
                          fill=INK, font=font(15, True), width=text_width, justify="center")
        if instruction is None:
            instruction = ("Hold the object at neutral." if preparing else
                           "Press SPACE when you are ready for the next trial." if complete else
                           "Please rest. You can continue when the countdown ends.")
        c.create_text(width / 2, height * (.9 if preparing else .92), text=instruction,
                      fill=TEAL if complete else MUTED, font=font(13), width=text_width, justify="center")
