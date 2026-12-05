"""Interactive tkinter test harness for classes.stimulus.Stimulus."""

from __future__ import annotations

from classes import stimulus


def main() -> None:
    import tkinter as tk

    s = stimulus.Stimulus(nReps=4, genTimeSeries=True)
    root = tk.Tk()
    root.title("MultiMoVR Stimulus Tester")

    def restart_stim(event):
        print(s.restartStim(), "pressed", repr(event.char))

    def replay_stim(event):
        print(s.repeatCurrentStim(), "pressed", repr(event.char))

    def prev_stim(event):
        print(s.previousStim(), "pressed", repr(event.char))

    def next_stim(event):
        print(s.nextStim(), "pressed", repr(event.char))

    def do_one_iteration():
        s.nextStimFrame()
        root.after(6, do_one_iteration)

    def next_frame(_event):
        root.after_idle(do_one_iteration)

    frame = tk.Frame(root, width=200, height=120)
    frame.bind("<w>", restart_stim)
    frame.bind("<s>", replay_stim)
    frame.bind("<a>", prev_stim)
    frame.bind("<d>", next_stim)
    frame.bind("<g>", next_frame)
    frame.bind("<Button-1>", lambda e: frame.focus_set())
    frame.pack()
    frame.focus_set()
    root.mainloop()


if __name__ == "__main__":
    main()
