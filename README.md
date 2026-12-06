# Adaptive Control Challenges

JavaScript implementations of three adaptive control strategies for nonlinear mechanical and aircraft systems, evaluated using the browser-based [Control Challenges](https://janismac.github.io/ControlChallenges/) simulation environment.

This academic project explores how online parameter adaptation can improve reference tracking when plant parameters are uncertain. It includes nine controller implementations, recorded simulation demonstrations, original experimental plots and a Python telemetry-processing utility.

**Tech stack:** JavaScript · Python · Adaptive control · Nonlinear systems · Model reference adaptive control · Data visualization

## Simulation scenarios

| Block on a slope | Airplane takeoff | Airplane landing |
| :---: | :---: | :---: |
| ![Block simulation](results/previews/block-on-slope.jpg) | ![Takeoff simulation](results/previews/airplane-takeoff.jpg) | ![Landing simulation](results/previews/airplane-landing.jpg) |
| Regulate position to 0 | Track an altitude of 600 m and horizontal speed of 50 m/s | Descend and reduce speed for landing |

## Controller implementations

Each file is self-contained and exposes the `controlFunction` callback expected by the simulator.

| Challenge | Adaptive feedback linearization | Adaptive backstepping | MIT rule (MRAC) |
| --- | --- | --- | --- |
| Block on a slope | [JavaScript](controllers/block-on-slope/feedback-linearization.js) | [JavaScript](controllers/block-on-slope/backstepping.js) | [JavaScript](controllers/block-on-slope/mit-rule.js) |
| Airplane takeoff | [JavaScript](controllers/airplane-takeoff/feedback-linearization.js) | [JavaScript](controllers/airplane-takeoff/backstepping.js) | [JavaScript](controllers/airplane-takeoff/mit-rule.js) |
| Airplane landing | [JavaScript](controllers/airplane-landing/feedback-linearization.js) | [JavaScript](controllers/airplane-landing/backstepping.js) | [JavaScript](controllers/airplane-landing/mit-rule.js) |

- **Adaptive feedback linearization:** estimated plant parameters, nonlinear compensation and second-order response shaping.
- **Adaptive backstepping:** recursive tracking-error design, virtual controls and online parameter updates.
- **MIT rule:** model-reference adaptive control with gradient-based gain adjustment, sensitivity filters and Euler integration.

See the [technical report](docs/technical-report.md) for implementation details, assumptions and observed limitations.

## Run the controllers

1. Open [Control Challenges](https://janismac.github.io/ControlChallenges/) in a desktop browser.
2. Select the corresponding block-on-slope, airplane-takeoff or airplane-landing challenge from the challenge menu.
3. Open one of the `.js` files listed above. Copy the entire file into the simulator's code editor, replacing the existing controller.
4. Restart the simulation to reset the adaptive parameters and run the controller. Check the on-screen state variables and the Errors & Warnings panel.
5. Repeat with another controller under the same initial conditions for a qualitative comparison.

No local JavaScript installation or build is required to use the online simulator. The MIT controllers use the simulator's `monitor()` function; the slope MIT implementation also reads the `#variableInfo` DOM element. Do not combine several controller files in one editor session.

## Recorded results

These plots and recordings originate from the supplied academic project; they are not newly simulated benchmark results.

| Scenario | Feedback linearization | Backstepping | MIT rule |
| --- | --- | --- | --- |
| Block on a slope | [Plots](results/plots/block-on-slope/feedback-linearization/) · [Video](results/videos/block-on-slope/feedback-linearization.mp4) | [Plots](results/plots/block-on-slope/backstepping/) · [Video](results/videos/block-on-slope/backstepping.mp4) | [Plots](results/plots/block-on-slope/mit-rule/) |
| Airplane takeoff | [Plots](results/plots/airplane-takeoff/feedback-linearization/) · [Video](results/videos/airplane-takeoff/feedback-linearization.mp4) | [Plots](results/plots/airplane-takeoff/backstepping/) · [Video](results/videos/airplane-takeoff/backstepping.mp4) | [Plots](results/plots/airplane-takeoff/mit-rule/) |
| Airplane landing | [Plots](results/plots/airplane-landing/feedback-linearization/) · [Video](results/videos/airplane-landing/feedback-linearization.mp4) | [Plots](results/plots/airplane-landing/backstepping/) · [Video](results/videos/airplane-landing/backstepping.mp4) | Controller supplied; no matching labeled result assets were provided |

### Example: block position and velocity response

| Feedback linearization | Backstepping |
| :---: | :---: |
| ![Feedback linearization states](results/plots/block-on-slope/feedback-linearization/state_time.jpg) | ![Backstepping states](results/plots/block-on-slope/backstepping/state_time.jpg) |

The original report describes position regulation in approximately 4 s with feedback linearization and slightly under 5 s with backstepping; the latter exhibited smoother control effort in the recorded example. The takeoff feedback-linearization run reached the altitude reference but settled near 44 m/s rather than the desired 50 m/s. Backstepping approached both references, but the report notes that the simulator's termination criteria were not met closely enough. These are qualitative observations from individual runs, not controlled statistical comparisons.

### Recorded aircraft telemetry

![Aircraft telemetry](results/plots/aircraft-telemetry.png)

The supplied aircraft log contains 6,419 samples from 0.02 to 128.38 s. The exact controller and run configuration were not identified in the archive; the telemetry is therefore not attributed to a specific method. The plot is regenerated from the original values using the included Python script.

## Reproduce telemetry processing

Python 3.10+ and matplotlib are required. From the repository root:

```bash
python -m venv .venv
```

Activate the virtual environment (`source .venv/bin/activate` on macOS/Linux or `.venv\Scripts\Activate.ps1` in Windows PowerShell), then run:

```bash
python -m pip install -r requirements.txt
python scripts/plot_telemetry.py
```

This produces `outputs/aircraft-telemetry.csv` and `outputs/aircraft-telemetry.png`. Add `--show` for an interactive plot, or provide another five-line telemetry log as the positional argument. See [data format](data/README.md).

## Local checks

```bash
node tests/smoke-test.cjs
python -m unittest discover -s tests
```

The JavaScript checks require Node.js (tested with v22), but no npm dependencies. They load each controller independently and check finite outputs on representative inputs using mocked browser hooks. The Python checks validate the original telemetry and rejection of malformed records. These checks are also configured in GitHub Actions. They do **not** establish closed-loop stability or successful challenge completion.

## Repository structure

```text
controllers/       Nine simulator-ready JavaScript controllers, grouped by scenario
results/
  plots/           Original plots, extracted MIT plots and regenerated telemetry plot
  previews/        Frames from the original simulation recordings
  videos/          Six compact MP4 simulation recordings
data/              Original logs and parsed CSV
scripts/           Python telemetry-processing utility
tests/             JavaScript and Python smoke tests
docs/              Technical report and source notes
.github/workflows/  Automated repository checks
```

## Scope and attribution

Academic project for *Adaptive Control and Reinforcement Learning*, February 2025, by Georgios Stasinos and Vasileios Chouliaras (names transliterated from the original report). This repository covers the adaptive control component; no reinforcement-learning agent is included. The external simulation environment is [Control Challenges by Janis Mac](https://janismac.github.io/ControlChallenges/). The simulator is not redistributed here. See [source notes](docs/source-notes.md) for provenance and packaging changes.

This is educational simulation code, not a controller validated for physical aircraft or machinery. No license was supplied with the project; confirm co-author and third-party permissions before selecting a license or making the repository public.
#   a d a p t i v e - c o n t r o l - c h a l l e n g e s  
 