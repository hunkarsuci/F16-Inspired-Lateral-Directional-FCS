# Lateral-directional flight-control study

[![CI](https://github.com/hunkarsuci/F16-Inspired-Lateral-Directional-FCS/actions/workflows/ci.yml/badge.svg)](https://github.com/hunkarsuci/F16-Inspired-Lateral-Directional-FCS/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/github/license/hunkarsuci/F16-Inspired-Lateral-Directional-FCS)](LICENSE)

A closed-loop Python study of lateral-directional response, command shaping, state feedback, and limited second-order actuators. The four-state plant uses representative teaching coefficients in an F-16-inspired layout. It is **not** a nonlinear F-16 model or a reproduction of an aircraft control law.

The engineering question is how pilot-command filtering and actuator limits change a linear plant's roll and yaw response. The 3D aircraft renderings are driven by the simulated states for inspection; their geometry is illustrative.

## Model and signal path

```text
stick / pedal → rate limits and filters → state feedback → limited actuators
       ↑                                                ↓
       └──────────── [beta, p, r, phi] ← linear plant ──┘
```

The plant is `x_dot = A x + B u`, with `x = [beta, p, r, phi]`. `beta` is a sideslip-like state, `p` and `r` are roll and yaw rates, and `phi` is bank angle. The two control channels use a command shaper with rate limits, two low-pass stages, and transient pedal crossfeed. The controller applies `u = H u_pilot - K x + crossfeed` and clips the command. Each actuator then follows a second-order model with acceleration, rate, and deflection limits. Parameters and matrices are in [`src/params.py`](src/params.py); integration and logging are in [`src/simulate.py`](src/simulate.py).

![Closed-loop architecture](architecture/system_architecture.svg)

## Reproduce the demonstration

From the repository root, install dependencies and run the 30-second scripted stick/pedal profile:

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python scripts/run_demo.py
pytest -q
```

On Windows PowerShell, activate with `.venv\Scripts\Activate.ps1`. The demo writes the roll-rate/bank-angle plot, an attitude GIF, and a browser-viewable HTML animation to `outputs/`. Open `outputs/f16_lateral_flight_3d.html` locally. The outputs directory is generated; no flight-recording data is used. Use `--duration`, `--steps`, or `--out-dir` to vary the run; `--aircraft-model concept` changes the visual mesh only.

The plotted traces are the control result. The procedural aircraft and flight-path animations communicate the same history but do not add dynamics fidelity. The demo profile changes stick and pedal commands throughout the 30 seconds, so it is a response illustration rather than a standardized handling-qualities test.

## Verification and limits

The [tests](tests/) check command shaping, controller and actuator saturation, finite simulation histories, and generation of both animation formats. The finite-history test runs a short 1-second case and checks that actual actuator deflection stays within the configured limit. CI runs the suite; the badge above shows its current state. These checks do not establish stability or performance throughout a flight envelope.

There is no trim solver, gain schedule, sensor/estimator model, turbulence, nonlinear airframe, pilot-in-the-loop evaluation, or robustness analysis against parameter uncertainty. The matrices and feedback gains are illustrative; no flight data or independent F-16 reference model is used. A useful next validation step is to publish a defined input case with rise time, overshoot, steady error, actuator demand, and a gain/parameter sensitivity sweep.

This educational simulation is not affiliated with an F-16 program and is not suitable for aircraft control or certification. MIT licensed; see [LICENSE](LICENSE).
