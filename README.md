# MultiMoVR (`World`) — Complex 3D Multimodal Virtual Environments for Insect Navigation

[![Project Website](https://img.shields.io/badge/Website-pvnkmrksk.github.io%2FWorld-10b981?style=flat-square)](https://pvnkmrksk.github.io/World/)
[![PNAS Paper](https://img.shields.io/badge/PNAS%202020-10.1073%2Fpnas.1912124117-0284c7?style=flat-square)](https://doi.org/10.1073/pnas.1912124117)
[![Open Access PMC](https://img.shields.io/badge/Open%20Access-PMC7275712-059669?style=flat-square)](https://pmc.ncbi.nlm.nih.gov/articles/PMC7275712/)
[![Rekkefly Wing Tracker](https://img.shields.io/badge/Wing%20Tracker-Rekkefly%20(Rust)-f59e0b?style=flat-square)](https://github.com/pvnkmrksk/rekkefly)
[![Dryad Dataset](https://img.shields.io/badge/Dryad%20Data-10.5061%2Fdryad.jq2bvq85s-8b5cf6?style=flat-square)](https://doi.org/10.5061/dryad.jq2bvq85s)
[![PhD Thesis](https://img.shields.io/badge/Zenodo%20Thesis-10.5281%2Fzenodo.8333399-ec4899?style=flat-square)](https://doi.org/10.5281/zenodo.8333399)
[![License: MIT](https://img.shields.io/badge/License-MIT-34d399?style=flat-square)](LICENSE)

> **"Characterizing long-range search behavior in Diptera using complex 3D virtual environments"**  
> **Pavan Kumar Kaushik**, **Marian Renz**, and **Shannon B. Olsson**  
> *Proceedings of the National Academy of Sciences (PNAS)*, **117** (22), 12201–12207 (2020) · PMID: `32424090` · PMCID: `PMC7275712`

**🌐 [Explore the Interactive Project Website & Video Theater →](https://pvnkmrksk.github.io/World/)**

**MultiMoVR (`World`)** is an open-source, multimodal 3D virtual reality arena for studying closed-loop flight, visual depth perception (perspective and motion parallax), anemotaxis, and turbulent odor-plume tracking in tethered flying insects over kilometer-scale periodic landscapes (`1025 × 1025 m`).

Originally developed on Python 2.7 / Qt 4 / ROS 1 Kinefly, this **v2.0 posterity release** runs natively on **macOS, Linux, and Windows** with **Python 3.10+ (`uv` / `pip`)**, **Panda3D 1.10+**, a modern **Qt 6 (`PySide6`) Control & Live Telemetry Studio**, zero-dependency integration with **[Rekkefly](https://github.com/pvnkmrksk/rekkefly)** (replacing legacy Kinefly), and a **Standalone Autonomous Virtual Fly** mode requiring **zero ROS or physical hardware**.

---

## 📸 Visual Overview

![MultiMoVR Arena & Closed-Loop Gain Calibration](pnas.1912124117fig01.jpeg)
*Figure 1 (Kaushik, Renz & Olsson, PNAS 2020): **(A)** The 32-cm-wide, 60-cm-tall prism arena composed of three 165 Hz IPS monitors surrounding a tethered insect inside a 16-capillary directional wind and odor delivery ring. **(B)** CAD views of the closed-loop 16-capillary wind/odor revolver and fast 3/2 solenoid valve. **(C)** Stability (mean error) vs. maneuverability (SD of error) across closed-loop yaw gains in the apple fly Rhagoletis pomonella (optimal regime ≈ 36 deg·deg⁻¹·s⁻¹).*

| Modernized Qt 6 Control & Telemetry Studio (`multimovr-gui`) | Panda3D 1.10 Closed-Loop 3D Arena (`multimovr`) |
| :---: | :---: |
| ![Qt 6 Control Studio](docs/assets/screenshots/gui_overview.png) | ![Panda3D 3D Arena](docs/assets/screenshots/vr_arena.png) |

---

## 🎬 PNAS Supplementary Movies (S1–S5) & PhD Defense

All five peer-reviewed supplementary videos (`CC BY-NC-ND 4.0`) can be streamed interactively on the **[Project Website](https://pvnkmrksk.github.io/World/#movies)** or accessed directly via the NIH/NLM Open-Access repository:

| Movie | Description & Behavioral Assay | Specs | Open-Access Links |
| :--- | :--- | :--- | :--- |
| **Movie S1** | **Live MultiMoVR Arena Overview** — Physical 3-monitor 165 Hz prism arena, 16-capillary revolver, real-time wing tracking, and live closed-loop control by *R. pomonella*. | `720p` · `0:59` | [Direct MP4](https://pmc-oa-opendata.s3.amazonaws.com/PMC7275712.1/pnas.1912124117.sm01.mp4) · [PMC](https://pmc.ncbi.nlm.nih.gov/articles/instance/7275712/bin/pnas.1912124117.sm01.mp4) · [PNAS](https://www.pnas.org/doi/suppl/10.1073/pnas.1912124117/suppl_file/pnas.1912124117.sm01.mp4) |
| **Movie S2** | **Apple Fly Host-Tree Approach** — *R. pomonella* navigating to a virtual 3D tree with wingbeat & 2D trajectory overlays, canopy saccades, and `<10 cm` landing leg extension. | `720p` · `0:52` | [Direct MP4](https://pmc-oa-opendata.s3.amazonaws.com/PMC7275712.1/pnas.1912124117.sm02.mp4) · [PMC](https://pmc.ncbi.nlm.nih.gov/articles/instance/7275712/bin/pnas.1912124117.sm02.mp4) · [PNAS](https://www.pnas.org/doi/suppl/10.1073/pnas.1912124117/suppl_file/pnas.1912124117.sm02.mp4) |
| **Movie S3** | **Cross-Species Dipteran VR & Hovering** — Mosquito (*Aedes aegypti*) and crane fly (*Pselliophora laeta*) approaching 3D trees, plus hoverfly (*Eristalis tenax*) hovering at a 3D flower via closed-loop WBAS speed control. | `720p` · `1:41` | [Direct MP4](https://pmc-oa-opendata.s3.amazonaws.com/PMC7275712.1/pnas.1912124117.sm03.mp4) · [PMC](https://pmc.ncbi.nlm.nih.gov/articles/instance/7275712/bin/pnas.1912124117.sm03.mp4) · [PNAS](https://www.pnas.org/doi/suppl/10.1073/pnas.1912124117/suppl_file/pnas.1912124117.sm03.mp4) |
| **Movie S4** | **3D Motion Parallax** — Differential optic expansion between a small nearby tree and a 2× larger, 2× more distant tree subtending equal initial visual angles. | `720p` · `0:24` | [Direct MP4](https://pmc-oa-opendata.s3.amazonaws.com/PMC7275712.1/pnas.1912124117.sm04.mp4) · [PMC](https://pmc.ncbi.nlm.nih.gov/articles/instance/7275712/bin/pnas.1912124117.sm04.mp4) · [PNAS](https://www.pnas.org/doi/suppl/10.1073/pnas.1912124117/suppl_file/pnas.1912124117.sm04.mp4) |
| **Movie S5** | **Multimodal Odor Plume Tracking** — Closed-loop upwind optomotor anemotaxis and casting inside an intermittent `1–10 Hz` host-fruit volatile strip coupled with directional wind. | `540p` · `1:20` | [Direct MP4](https://pmc-oa-opendata.s3.amazonaws.com/PMC7275712.1/pnas.1912124117.sm05.mp4) · [PMC](https://pmc.ncbi.nlm.nih.gov/articles/instance/7275712/bin/pnas.1912124117.sm05.mp4) · [PNAS](https://www.pnas.org/doi/suppl/10.1073/pnas.1912124117/suppl_file/pnas.1912124117.sm05.mp4) |

- **🎥 PhD Defense Presentation (YouTube):** [*Prakruti Maye: Using Virtual Reality to deconstruct insect ecology*](https://www.youtube.com/watch?v=nvKbHqxlY7s) by Pavan Kumar Kaushik
- **📖 PhD Dissertation (Zenodo Open Access):** [`10.5281/zenodo.8333399`](https://doi.org/10.5281/zenodo.8333399) (Full 70.5 MB HQ PDF + chapters)
- **💾 Raw Trajectory Datasets (Dryad):** [`10.5061/dryad.jq2bvq85s`](https://doi.org/10.5061/dryad.jq2bvq85s) (2.86 GB `.h5` behavioral datasets + `MultiMoVR_Setup.zip` CAD & setup files)

---

## ⚡ 30-Second Quickstart (macOS, Linux & Windows)

No ROS installation, catkin workspace, or Arduino hardware is required to run MultiMoVR out of the box.

### Option A: With `uv` (Recommended)

```bash
git clone https://github.com/pvnkmrksk/World.git
cd World
uv sync

# 1. Launch the Qt 6 Control & Live Telemetry Studio
uv run multimovr-gui

# 2. Or launch the 3D VR arena directly with an autonomous closed-loop Virtual Fly!
uv run multimovr --tracker virtual_fly --display panoramic --experiment lr
```

### Option B: Standard `pip` Virtual Environment

```bash
python3 -m venv .venv
source .venv/bin/activate   # Windows: .venv\Scripts\activate
pip install -e ".[dev]"

multimovr-gui
# or: python GUI.py
# or: python main.py --tracker virtual_fly --display single
```

---

## 🦀 Real-Time Wing Tracking with Rekkefly (Replaces Kinefly)

MultiMoVR natively integrates with **[Rekkefly](https://github.com/pvnkmrksk/rekkefly)**—a standalone, single-binary **Rust** real-time tethered-insect wingbeat analyzer (~340 µs/frame morphological `wing_blur` detector, zero ROS/OpenCV/Docker dependencies, available for macOS `.dmg`, Linux `.deb`, Windows `.exe`, or `cargo build --release`).

- **Identical Biophysical Coordinate Convention:** Left (`L`) and right (`R`) leading-edge stroke angles are streamed in **radians** (`0` at the outward perpendicular to the body axis, positive toward the head), feeding MultiMoVR's control laws directly with zero sign or unit conversion:
  - **Closed-Loop Heading (`WBAD`):** $\text{WBAD} = L - R + \text{DC}_{\text{offset}}$, $\quad \psi_{t+1} = \psi_t - \text{Gain} \times \text{WBAD}$
  - **Closed-Loop Thrust (`WBAS`):** $\text{WBAS} = L + R$, linearly scaled between `minFlightSpeed` and `maxFlightSpeed`
- **Dual Zero-Dependency Transports:** Listens concurrently on **UDP JSON (`127.0.0.1:5601`)** (holding last valid stroke angles cleanly when `angle_rad` is `null`) and **ZMTP 3.0 ZMQ PUB (`tcp://127.0.0.1:9871`)** (using `pyzmq` if installed, or a built-in pure-Python stdlib TCP ZMTP 3.0 fallback).

### Running with Rekkefly (Synthetic Flapping Demo or Live Camera)

```bash
# Terminal 1: Start Rekkefly with its built-in synthetic flapping fly (--demo) or a live camera
rekkefly --demo --zmq-port 9871 --udp-target 127.0.0.1:5601

# Live high-speed rig camera example:
# rekkefly --device 0 --zmq-port 9871 --udp-target 127.0.0.1:5601

# Terminal 2: Launch MultiMoVR connected to Rekkefly
uv run multimovr --tracker rekkefly --display panoramic --config GUI/jsonFiles/phase2/appleF_apple.json
```

> **Tip:** Inside `multimovr-gui`, click **Launch Rekkefly** in the top toolbar to spawn and supervise `rekkefly` automatically, **Rekkefly Settings** to inspect your platform rig `.toml`, and **Live Wing Plot** to open the built-in rolling `L`, `R`, `WBAD`, `WBAS`, and `Slip` strip chart!

---

## 🖥️ CLI Reference & Keyboard Controls

### Primary Entry Points

| Command | Description |
| :--- | :--- |
| `multimovr` / `world-vr` / `python main.py` | Launches the Panda3D 3D virtual reality arena |
| `multimovr-gui` / `world-gui` / `python GUI.py` | Launches the Qt 6 Control & Live Telemetry Studio |
| `multimovr-turn` | Hardware CLI to test/calibrate the 16-capillary stepper/servo revolver |
| `multimovr-valve` | Hardware CLI to toggle odor/blank solenoid valves (`casePort` 97–99) |
| `multimovr-flow` | Hardware CLI & utility for airflow velocity calibration |

### `multimovr` (`main.py`) Flags

| Flag | Choices / Default | Description |
| :--- | :--- | :--- |
| `--config PATH` | `GUI/jsonFiles/VR.json` | Path to experiment JSON preset (24 presets included in `GUI/jsonFiles/`) |
| `--tracker MODE` | `auto` (`auto`, `rekkefly`, `simulated`, `virtual_fly`, `ros_kinefly`) | Wing-tracking input backend (`virtual_fly` runs autonomous closed-loop behavior) |
| `--display MODE` | `single` (`single`, `panoramic`, `rig`) | `single` (`1280×720`), `panoramic` (3-camera split preview), or `rig` (`4320×2560` 3-monitor arena) |
| `--experiment EXP` | From config (`lr`, `circ`, `gain`, `maze`, `pf`) | Override active behavioral assay paradigm |
| `--telemetry-port PORT` | `5615` | Localhost UDP JSON port streaming live 165 Hz state to `multimovr-gui` |
| `--no-hardware` | Auto-detected | Force virtualized Arduino stepper/valve backend |
| `--headless` | `False` | Run Panda3D with `window-type offscreen` + null audio (for CI/batch runs) |
| `--frames N` | Unlimited | Step `N` simulation frames and exit cleanly |
| `--screenshot PATH` | None | Save rendered arena frame to `.png` |

### Live Arena Keyboard Shortcuts

| Key(s) | Action |
| :--- | :--- |
| `Arrow Up / Down` | Increase / decrease manual flight speed |
| `Arrow Left / Right` | Manual yaw turn (in `simulated` / keyboard mode) |
| `p` / `o` | Enable **Closed-Loop** (`p`) vs. **Open-Loop** (`o`) WBAD heading control |
| `l` / `k` | Enable **Closed-Loop WBAS** (`l`) vs. **Open-Loop** (`k`) speed/hovering control |
| `u` / `y` | Increment / decrement closed-loop `gain` (`gainIncrement`) |
| `h` / `j` | Increment / decrement wing `DCoffset` (radians) to center WBAD symmetry |
| `1/2`, `3/4` | Adjust `minWbas` (`1/2`) and `maxWbas` (`3/4`) thresholds live |
| `5/6`, `7/8` | Adjust `minFlightSpeed` (`5/6`) and `maxFlightSpeed` (`7/8`) live |
| `F5` / `F6` | Mark fly state as non-flying (`F5`) / actively flying (`F6`) |
| `e` (`F12`) / `d` | Start (`e`/`F12`) / stop (`d`) portable `CSV + JSON` trajectory session recording |
| `H` (`Shift+h`) | Toggle on-screen real-time telemetry HUD overlay |

---

## 🧪 Experimental Paradigms (`exprmts/`)

- **`lr` (`exprmts/lr.py` — Left/Right Choice, Reactive Distance & Motion Parallax):** Places 3D host trees, flowers, or target columns at configurable distances (`3–24 m`) and scales, supporting mirror-symmetric 3D perspective and equal-visual-angle motion parallax assays (`Fig. 2`, `Movies S2–S4`).
- **`circ` (`exprmts/circ.py` — 4-Quadrant Windscapes & Odor Plumes):** Divides the `1025 × 1025 m` periodic world into 4 independent quadrants with configurable cardinal windfields and `1–10 Hz` intermittent odor strips/masks (`Figs. 3–4`, `Movie S5`).
- **`gain` (`exprmts/gain.py` — Objective Gain Calibration):** Sweeps imposed geometric/arithmetic yaw turns across closed-loop gain steps (`[1, 2, 4, 8, 16, 32, ...]`) to compute species-specific stability vs. maneuverability curves (`Fig. 1C`).
- **`maze` (`exprmts/maze.py` — Multi-Object Canopy Array):** Populates dense 3D object arrays for foreground segmentation and obstacle-negotiation trajectories.
- **`pf` (`exprmts/pf.py` — Pulse-Frequency Train Assay):** Delivers ordered or shuffled pre-stimulus / stimulus / post-stimulus odor packet trains across `[0.032 .. 16 Hz]`.

---

## 🔧 Hardware Specifications & Bill of Materials

When connected to a physical rig, MultiMoVR auto-discovers Arduino controllers across macOS (`/dev/cu.usbmodem*`), Linux (`/dev/ttyACM*`, `/dev/ttyUSB*`), and Windows (`COM*`) using a shared serial connection pool and binary `[255, casePort, state]` framing (`arduino/` sketches included).

- **Visual Display:** 3 × ASUS ROG Swift PG279Q (`165 Hz` IPS, `360°` horizontal × `140°` vertical FOV, `66 ms` latency, `~1000 lux`)
- **Wing Tracking:** IR-modified Sony PS3 Eye (`187 fps`) + `5–50 mm` varifocal C-mount lens + 2 × Osram SFH 4550 `850 nm` IR emitters, analyzed by **Rekkefly**
- **Directional Wind (`36 ms` latency) & Odor (`60 ± 4 ms` latency):** 16-capillary 3D-printed revolver driven by a closed-loop `uStepper NEMA 17` + `Landefeld M3M5 ES 24V` high-speed 3/2 solenoid valve + CNC-milled PEEK odor bottles (**~$473 USD** total core rig hardware; **$6,968 USD** including 3 × 165 Hz monitors & GPU workstation — see full itemized BOM in [SI Appendix Table S2](https://pmc-oa-opendata.s3.amazonaws.com/PMC7275712.1/pnas.1912124117.sapp.pdf) and the [Project Website](https://pvnkmrksk.github.io/World/#quickstart)).

---

## 📂 Repository Structure

```text
World/
├── classes/                # Core Panda3D VR engine (MyApp, Sky, Terrain, FieldGen, Tunnels)
│   ├── assets.py           # Cross-platform path normalizer & procedural 3D mesh fallbacks
│   ├── cli.py              # Unified CLI entrypoint (`multimovr` / `world-vr`)
│   └── backends/           # Pluggable Rekkefly/VirtualFly trackers, UDP telemetry, hardware & CSV recorder
├── exprmts/                # Behavioral paradigms: lr, circ, gain, maze, pf
├── GUI/                    # Modernized Qt 6 (PySide6 + pyqtgraph) studio, compasses, strip chart & 24 JSON presets
├── helping/                # Shared config contract (`config.py`), parameters & calibration utilities
├── models/                 # 3D `.egg`/`.bam` skyboxes, trees, spheres, terrain & 2D spatial odor/plume maps
├── ame_desert/ ame_siege/ ely_hills/  # Panoramic 6-face skybox cubemaps
├── arduino/                # Microcontroller sketches for stepper revolver, 3/2 valves, PID & flow sensors
├── msg/                    # Legacy ROS 1 `.msg` definitions (optional backward compatibility)
├── docs/                   # Interactive scientific project website (https://pvnkmrksk.github.io/World/)
├── tests/                  # Headless Panda3D, Qt 6 offscreen, and Rekkefly UDP/ZMQ automated test suite
├── main.py                 # VR simulation entrypoint
├── GUI.py / GUI_caller.py  # Control & telemetry GUI entrypoints
└── pyproject.toml          # PEP 621 Python 3.10+ packaging (`uv` / `pip`)
```

---

## 🔗 Related Ecosystem Projects

- **[Rekkefly (`pvnkmrksk/rekkefly`)](https://github.com/pvnkmrksk/rekkefly):** Ultra-fast native Rust real-time wingbeat tracker for tethered insects (macOS, Linux, Windows), directly replacing ROS 1 Kinefly.
- **[MATREX VR (`pvnkmrksk/matrexVR`)](https://github.com/pvnkmrksk/matrexVR):** Next-generation Unity Engine multimodal VR platform featuring parametric 3D-printable modules and 6-axis force-torque behavioral sensing.

---

## 🧪 Running Automated Tests

```bash
QT_QPA_PLATFORM=offscreen uv run pytest -v
```

---

## 📖 Citation

If you use MultiMoVR (`World`), its stimulus generators, or its datasets in your work, please cite:

```bibtex
@article{kaushik2020characterizing,
  title     = {Characterizing long-range search behavior in {Diptera} using complex {3D} virtual environments},
  author    = {Kaushik, Pavan Kumar and Renz, Marian and Olsson, Shannon B.},
  journal   = {Proceedings of the National Academy of Sciences},
  volume    = {117},
  number    = {22},
  pages     = {12201--12207},
  year      = {2020},
  month     = jun,
  publisher = {National Academy of Sciences},
  issn      = {0027-8424},
  doi       = {10.1073/pnas.1912124117},
  url       = {https://doi.org/10.1073/pnas.1912124117},
  pmid      = {32424090},
  pmcid     = {PMC7275712}
}
```

**APA:**  
Kaushik, P. K., Renz, M., & Olsson, S. B. (2020). Characterizing long-range search behavior in Diptera using complex 3D virtual environments. *Proceedings of the National Academy of Sciences*, *117*(22), 12201–12207. https://doi.org/10.1073/pnas.1912124117

---

## 📄 License

Source code in this repository is licensed under the [MIT License](LICENSE). Peer-reviewed PNAS figures and supplementary movies (`Movie S1`–`Movie S5`) are © 2020 Kaushik, Renz & Olsson under [CC BY-NC-ND 4.0](https://creativecommons.org/licenses/by-nc-nd/4.0/).
