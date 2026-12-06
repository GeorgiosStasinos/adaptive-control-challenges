# Adaptive Control Challenges

Adaptive control of nonlinear mechanical and aircraft systems using JavaScript and browser-based simulations.

![JavaScript](https://img.shields.io/badge/JavaScript-Controllers-F7DF1E?logo=javascript&logoColor=black) ![Python](https://img.shields.io/badge/Python-Data%20Analysis-3776AB?logo=python&logoColor=white) ![Control Systems](https://img.shields.io/badge/Domain-Control%20Systems-2563EB)

**9 controllers · 3 adaptive control methods · 3 simulation scenarios**

[Open simulator](https://janismac.github.io/ControlChallenges/) · [Technical report](docs/technical-report.md) · [Results and recordings](results/)

<p align="center">
  <img src="results/previews/block-on-slope.jpg" width="30%" alt="Block on a slope simulation" />
  <img src="results/previews/airplane-takeoff.jpg" width="30%" alt="Airplane takeoff simulation" />
  <img src="results/previews/airplane-landing.jpg" width="30%" alt="Airplane landing simulation" />
</p>
<p align="center"><sub>Block on a slope &nbsp; • &nbsp; Airplane takeoff &nbsp; • &nbsp; Airplane landing</sub></p>

## Overview

This academic engineering project investigates online parameter adaptation for reference tracking and regulation in systems with uncertain physical parameters. It combines nonlinear controller design, browser-based simulation, and experimental data analysis.

The controllers are implemented as standalone JavaScript functions for the [Control Challenges](https://janismac.github.io/ControlChallenges/) simulation environment. Python is used to process and visualize recorded aircraft telemetry.

## Control methods

- **Adaptive feedback linearization:** compensates for nonlinear dynamics using online estimates of uncertain plant parameters.
- **Adaptive backstepping:** constructs virtual controls and recursive tracking errors to determine the control input and parameter updates.
- **MIT rule (MRAC):** adjusts controller gains through gradient-based adaptation against a reference model.

### Controller source code

| Scenario | Feedback linearization | Backstepping | MIT rule |
| :--- | :---: | :---: | :---: |
| Block on a slope | [Code](controllers/block-on-slope/feedback-linearization.js) | [Code](controllers/block-on-slope/backstepping.js) | [Code](controllers/block-on-slope/mit-rule.js) |
| Airplane takeoff | [Code](controllers/airplane-takeoff/feedback-linearization.js) | [Code](controllers/airplane-takeoff/backstepping.js) | [Code](controllers/airplane-takeoff/mit-rule.js) |
| Airplane landing | [Code](controllers/airplane-landing/feedback-linearization.js) | [Code](controllers/airplane-landing/backstepping.js) | [Code](controllers/airplane-landing/mit-rule.js) |

## Simulation results

<p align="center">
  <img src="results/plots/aircraft-telemetry.png" width="85%" alt="Recorded aircraft telemetry time series" />
</p>
<p align="center"><sub>Aircraft telemetry reconstructed from 6,419 recorded samples using the included Python analysis script. The source log does not identify the controller used.</sub></p>

The original report documents block position regulation in approximately 4 seconds with feedback linearization and slightly under 5 seconds with backstepping. The latter produced smoother control effort in the recorded example. Aircraft takeoff experiments also highlight challenges in tracking both altitude and speed simultaneously.

These observations come from individual recorded simulations, not a standardized benchmark or a proof of closed-loop stability.

**Explore the original plots and recordings:**

| Scenario | Plots | Feedback linearization | Backstepping |
| :--- | :---: | :---: | :---: |
| Block on a slope | [Plots](results/plots/block-on-slope/) | [Video](results/videos/block-on-slope/feedback-linearization.mp4) | [Video](results/videos/block-on-slope/backstepping.mp4) |
| Airplane takeoff | [Plots](results/plots/airplane-takeoff/) | [Video](results/videos/airplane-takeoff/feedback-linearization.mp4) | [Video](results/videos/airplane-takeoff/backstepping.mp4) |
| Airplane landing | [Plots](results/plots/airplane-landing/) | [Video](results/videos/airplane-landing/feedback-linearization.mp4) | [Video](results/videos/airplane-landing/backstepping.mp4) |

MIT-rule plots are available for the block and takeoff scenarios. No labeled MIT landing results or MIT videos were supplied.

## Getting started

### Run a simulation

1. Open [Control Challenges](https://janismac.github.io/ControlChallenges/) in a desktop browser.
2. Select a matching challenge: block on a slope, airplane takeoff, or airplane landing.
3. Copy the full contents of the corresponding JavaScript controller into the simulator's code editor, replacing the existing code.
4. Restart the simulation to reset the adaptive state and observe its response.

No local JavaScript installation is needed for the online simulator.

### Analyze telemetry locally

Requires Python 3.10+ and matplotlib. From the repository root:

```bash
python -m pip install -r requirements.txt
python scripts/plot_telemetry.py
```

The script exports a CSV and a PNG plot to `outputs/`. See the [data documentation](data/README.md) for the log format and usage details.

<details>
<summary><b>Repository structure and automated checks</b></summary>

```text
controllers/    JavaScript controllers by scenario
results/        Simulation plots, previews and videos
data/           Raw telemetry and processed CSV
scripts/        Python telemetry processing
tests/          JavaScript and Python tests
docs/           Technical report and source notes
.github/        Automated checks
```

Run the local checks from the repository root:

```bash
node tests/smoke-test.cjs
python -m unittest discover -s tests
```

The Node.js smoke tests verify controller callbacks on representative inputs using mocked browser hooks. Python tests check telemetry parsing. These tests do not establish closed-loop stability or successful challenge completion.

</details>

## Authors and attribution

**Georgios Stasinos · Vasileios Chouliaras**  
Academic project — Adaptive Control and Reinforcement Learning, February 2025.

This repository covers the adaptive control component of the project. The external simulation environment is [Control Challenges by Janis Mac](https://janismac.github.io/ControlChallenges/). See the [technical report](docs/technical-report.md) and [source notes](docs/source-notes.md) for implementation details, limitations and provenance.

*Educational simulation code; not validated for physical aircraft or machinery.*
