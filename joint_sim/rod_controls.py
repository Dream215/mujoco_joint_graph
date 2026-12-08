"""Length sliders for the CAD rods in the active scene."""

import time
import tkinter as tk
from tkinter import ttk


class RodControls:
    def __init__(self, bounds: dict[str, tuple[float, float]], lengths: dict[str, float]) -> None:
        self.window = tk.Tk()
        self.window.title("圆杆长度 · mm")
        self.window.protocol("WM_DELETE_WINDOW", self.close)
        self.visible = True
        self.pending: dict[str, float] = {}
        self.next_update = 0.0
        self.status = tk.StringVar(self.window)
        for row, (name, (minimum, original)) in enumerate(bounds.items()):
            initial = lengths.get(name, original)
            lower = min(initial, minimum + min(0.05, (original - minimum) / 2))
            ttk.Label(self.window, text=name).grid(row=row, column=0, padx=10, pady=5)
            value = tk.StringVar(self.window, value=f"{initial:.2f}")
            slider = ttk.Scale(
                self.window, from_=lower, to=2 * max(original, initial), length=230
            )
            slider.set(initial)
            slider.configure(command=lambda raw, key=name, label=value: self.change(key, label, raw))
            slider.grid(row=row, column=1, padx=5)
            ttk.Label(self.window, textvariable=value, width=8).grid(row=row, column=2, padx=10)
        ttk.Label(self.window, textvariable=self.status, wraplength=320).grid(
            row=len(bounds), columnspan=3, padx=10, pady=8, sticky="w"
        )

    def change(self, name: str, label: tk.StringVar, raw_value: str) -> None:
        value = float(raw_value)
        label.set(f"{value:.2f}")
        self.pending[name] = value

    def poll(self, simulation, viewer) -> None:
        if not self.visible:
            return
        self.window.update()
        now = time.perf_counter()
        if not self.visible or not self.pending or now < self.next_update:
            return
        self.next_update = now + 0.06
        lengths = simulation.rod_lengths_mm | self.pending
        self.pending.clear()
        try:
            candidate = simulation.build_rod_model(lengths)
            with viewer.lock():
                mesh_ids = simulation.apply_rod_model(candidate, lengths)
        except (OSError, ValueError) as error:
            self.status.set(str(error))
            return
        # The Viewer takes its own lock while uploading mesh data to OpenGL.
        for mesh_id in mesh_ids:
            viewer.update_mesh(mesh_id)
        self.status.set("")

    def close(self) -> None:
        if self.visible:
            self.visible = False
            self.window.destroy()
