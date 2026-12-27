"""Stream the upcoming trial's demonstration while the participant rests."""
from __future__ import annotations

from pathlib import Path
import time
import tkinter as tk

from PIL import Image, ImageTk

from utils.gui.study_model import TrialSpec
from utils.paths import PROJECT_ROOT


def demonstration_path(trial: TrialSpec) -> Path:
    size = f"{trial.diameter_mm}mm"
    folder = PROJECT_ROOT / "docs" / "images" / ("80mm_demo" if trial.diameter_mm == 80 else size)
    if trial.task == "finger_gating":
        cropped = folder / f"{size}_gaiting_with_fingers_cropped.gif"
        return cropped if cropped.is_file() else folder / f"{size}_gaiting_with_fingers.gif"
    return folder / f"{size}_{trial.task}.gif"


class TrialDemo(tk.Label):
    """Keep a single GIF decoder and displayed frame, independent of the rest timer."""

    def __init__(self, master, bg):
        super().__init__(master, bg=bg, bd=0, padx=0, pady=0, fg="#65758A", font=("DejaVu Sans", 12))
        self._gif = None
        self._photo = None
        self._timer = None
        self.bind("<Configure>", self._render)

    def play(self, trial: TrialSpec):
        self.stop()
        try:
            self._gif = Image.open(demonstration_path(trial))
        except (OSError, ValueError):
            self.configure(text="Demonstration unavailable.")
            return
        self._deadline = time.monotonic()
        self._advance(0)

    def _advance(self, index):
        self._timer = None
        try:
            try:
                self._gif.seek(index)
            except EOFError:
                self._gif.seek(0)
            self._gif.load()
        except (OSError, ValueError, EOFError, SyntaxError):
            self.stop()
            self.configure(text="Demonstration unavailable.")
            return
        self._render()
        # Use each frame's own delay and account for decoding and scaling time.
        duration_ms = self._gif.info.get("duration") or 100
        now = time.monotonic()
        self._deadline = max(now, self._deadline + duration_ms / 1000)
        delay_ms = max(1, round((self._deadline - now) * 1000))
        self._timer = self.after(delay_ms, self._advance, self._gif.tell() + 1)

    def _render(self, event=None):
        width, height = self.winfo_width(), self.winfo_height()
        if self._gif is None or min(width, height) <= 1:
            return
        ratio = min(width / self._gif.width, height / self._gif.height)
        size = max(1, round(self._gif.width * ratio)), max(1, round(self._gif.height * ratio))
        # Configuring the label can itself trigger another resize callback.
        if event is not None and self._photo is not None and size == (self._photo.width(), self._photo.height()):
            return
        frame = self._gif.convert("RGB").resize(size, Image.BILINEAR)
        self._photo = ImageTk.PhotoImage(frame, master=self)
        self.configure(image=self._photo)

    def stop(self):
        if self._timer is not None:
            self.after_cancel(self._timer)
            self._timer = None
        if self._gif is not None:
            self._gif.close()
            self._gif = None
        self.configure(image="", text="")
        self._photo = None

    def destroy(self):
        self.stop()
        super().destroy()
