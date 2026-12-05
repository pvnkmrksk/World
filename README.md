<p align="center">
  <a href="https://pvnkmrksk.github.io/World/">
    <img src="docs/assets/videos/hero_fpv.gif" width="100%" alt="First-person closed-loop flight in MultiMoVR">
  </a>
</p>

# World (MultiMoVR)

Open-source 3D virtual environment, directional windscape, and intermittent odor-plume arena for studying closed-loop flight in tethered insects — running natively on macOS, Linux, and Windows with Python 3, Panda3D, Qt 6, and [Rekkefly](https://github.com/pvnkmrksk/rekkefly).

**[Website & Autoplaying Films](https://pvnkmrksk.github.io/World/)** · **[PNAS Paper](https://doi.org/10.1073/pnas.1912124117)** · **[Open Access PDF](https://pmc.ncbi.nlm.nih.gov/articles/PMC7275712/)** · **[Rekkefly Tracker](https://github.com/pvnkmrksk/rekkefly)** · **[Dryad Dataset](https://doi.org/10.5061/dryad.jq2bvq85s)** · **[PhD Thesis](https://doi.org/10.5281/zenodo.8333399)**

| 3D Virtual Arena (`multimovr`) | Qt 6 Control & Trajectory View (`multimovr-gui`) |
| :---: | :---: |
| <a href="https://pvnkmrksk.github.io/World/#software"><img src="docs/assets/screenshots/vr_arena.png" alt="Panda3D 3D virtual arena"></a> | <a href="https://pvnkmrksk.github.io/World/#software"><img src="docs/assets/screenshots/gui_overview.png" alt="Qt 6 control and trajectory interface"></a> |

### Supplementary Films (PNAS 2020)

| [Movie S1](https://pvnkmrksk.github.io/World/#films) | [Movie S2](https://pvnkmrksk.github.io/World/#films) | [Movie S3](https://pvnkmrksk.github.io/World/#films) | [Movie S4](https://pvnkmrksk.github.io/World/#films) | [Movie S5](https://pvnkmrksk.github.io/World/#films) |
| :---: | :---: | :---: | :---: | :---: |
| <a href="https://pvnkmrksk.github.io/World/#films"><img src="docs/assets/posters/sm01.jpg" alt="Movie S1: Arena overview"></a> | <a href="https://pvnkmrksk.github.io/World/#films"><img src="docs/assets/posters/sm02.jpg" alt="Movie S2: Tree approach"></a> | <a href="https://pvnkmrksk.github.io/World/#films"><img src="docs/assets/posters/sm03.jpg" alt="Movie S3: Multi-species flight"></a> | <a href="https://pvnkmrksk.github.io/World/#films"><img src="docs/assets/posters/sm04.jpg" alt="Movie S4: Motion parallax"></a> | <a href="https://pvnkmrksk.github.io/World/#films"><img src="docs/assets/posters/sm05.jpg" alt="Movie S5: Odor plume tracking"></a> |
| Arena overview | Tree approach | Four fly species | Motion parallax | Odor plume |

### Quickstart

```bash
git clone https://github.com/pvnkmrksk/World.git && cd World
uv sync

# Qt 6 control interface
uv run multimovr-gui

# Standalone closed-loop arena without hardware
uv run multimovr --tracker virtual_fly --display panoramic --experiment lr

# Live or synthetic wing tracking with Rekkefly
rekkefly --demo --zmq-port 9871 --udp-target 127.0.0.1:5601
uv run multimovr --tracker rekkefly --config GUI/jsonFiles/phase2/appleF_apple.json
```

### Paradigms & Controls

- **Paradigms (`--experiment`):** `lr` (left/right choice, reactive distance, motion parallax) · `circ` (4-quadrant windscapes and 1–10 Hz odor strips) · `gain` (yaw gain calibration) · `maze` (multi-object canopy) · `pf` (pulse-frequency train)
- **Display (`--display`):** `single` (`1280×720`) · `panoramic` (3-camera preview) · `rig` (`4320×2560` @ `165 Hz`)
- **Heading & Thrust:** `p` / `o` closed- vs. open-loop heading (`WBAD`) · `l` / `k` closed- vs. open-loop speed (`WBAS`)
- **Calibration:** `u` / `y` yaw gain · `h` / `j` wing DC offset · `1–8` speed and WBAS bounds
- **Session & HUD:** `e` (`F12`) / `d` start or stop CSV recording · `F5` / `F6` flight state · `H` toggle HUD
- **Tests:** `QT_QPA_PLATFORM=offscreen uv run pytest -q`

### Citation

```bibtex
@article{kaushik2020characterizing,
  title     = {Characterizing long-range search behavior in {Diptera} using complex {3D} virtual environments},
  author    = {Kaushik, Pavan Kumar and Renz, Marian and Olsson, Shannon B.},
  journal   = {Proceedings of the National Academy of Sciences},
  volume    = {117},
  number    = {22},
  pages     = {12201--12207},
  year      = {2020},
  doi       = {10.1073/pnas.1912124117},
  pmid      = {32424090},
  pmcid     = {PMC7275712}
}
```

Source code is licensed under the [MIT License](LICENSE); PNAS figures and supplementary films are © 2020 Kaushik, Renz & Olsson ([CC BY-NC-ND 4.0](https://creativecommons.org/licenses/by-nc-nd/4.0/)).
