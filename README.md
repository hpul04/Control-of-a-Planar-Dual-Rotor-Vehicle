# Control of a Planar Dual-Rotor Vehicle

**KON314E — Control System Design | Istanbul Technical University**  
**2026–2027 Fall Term Project | Team 04**

The project models a planar dual-rotor vehicle about hover and develops controllers for altitude, attitude and horizontal position. It compares classical PD/PID cascades, a frequency-domain lead–lag design and state feedback with integral action under actuator limits, disturbances, plant uncertainty and motor-input delay. The final mission applies the state-feedback design to two vehicles sharing a simplified payload.

## Requirements

- Target MATLAB release: **R2025b**.
- Required MathWorks products: MATLAB, Simulink and Control System Toolbox.
- No third-party toolboxes, external datasets or absolute paths are required.
- The MATLAB-only option skips the additional Simulink validation in Part E; use the default run with Simulink installed for the complete submission.

## Getting started

Extract the submission archive and set MATLAB's Current Folder to the project root (the folder containing `main.m`). In a fresh MATLAB session:

```matlab
main                           % All Parts A–I, animation disabled
main('ABCDEFGHI',false,false)   % All Parts A–I, MATLAB-only
```

`main` loads Team 04 parameters using the supplied `teamParameters.m`, checks the Team 99 hover voltage against 8.0972 V, adds the necessary subfolders to the MATLAB path, and creates `results/` if needed. No manual gain entry or pre-existing workspace variables are needed.

The optional arguments are `main(parts, animate, useSimulink)`. The first argument is any combination of the letters A–I; selected parts run in alphabetical order. Animation is disabled by default. Simulink validation is enabled by default when Simulink is installed and licensed. For an explicit validation run use `main('E',false,true)`.

## Experiments and report sections

All commands below are run from the project root. The time ranges are **rough planning estimates, not measured benchmarks**; actual wall-clock time depends on the computer, MATLAB startup, figure export and Simulink model compilation. Animation playback is excluded.

| Report part | MATLAB command | Experiments | Approximate runtime (estimate) |
|---|---|---|---|
| A | `main('A')` | A.2 hover equilibrium; A.3 common and differential voltage steps; A.4 initial-angle linear/nonlinear comparison | 5–30 s |
| B | `main('B')` | B.1–B.4 Routh–Hurwitz, root locus, unstable proportional response and vertical-speed comparison | 5–30 s |
| C | `main('C')` | C.1 controller design analysis; C.2 step tests; C.3 disturbance and integral action; C.4 nonlinear attitude test | 15–90 s |
| D | `main('D')` | D.1–D.4 horizontal cascade, bandwidth, three tunings and nonlinear comparison | 10–60 s |
| E | `main('E')` | E.3 saturation/anti-windup stress test; E.4 classical single-vehicle mission, finer-step repeat and Simulink validation | 30 s–3 min |
| F | `main('F')` | F.1–F.4 proportional baseline, lead–lag design, step/ramp and outer altitude loop; F.5 nonlinear speed and altitude tests | 15–90 s |
| G | `main('G')` | G.1 margins; G.2 five parameter cases; G.3 four delay cases; G.4 first-order Padé comparison | 1–5 min |
| H | `main('H')` | H.1–H.3 controllability, pole placement and implementation; H.4 comparisons; H.5 single-vehicle mission and anti-windup test | 30 s–3 min |
| I | `main('I')` | I.1–I.4 two-vehicle mission, coordination/constraints, finer-step verification, pickup with/without integral action and modeling limitations | 30 s–3 min |

The complete default run may take several minutes (roughly 4–20 minutes as a planning estimate). To obtain the actual time on the submission computer, for example:

```matlab
tic; main('ABCDEFGHI',false,true); toc   % seconds for complete run
tic; main('G',false,false); toc           % seconds for an individual part
```

Analytical derivations and design explanations are in the report; the commands regenerate their numerical experiments. D can be run independently because it regenerates the C.4 baseline when necessary. H and I generate their required controller gains internally.

## Controller selection and live demonstration

Choose a controller by selecting the appropriate experiment rather than modifying the default gains.

| Controller / scenario | Simulation and plots | Fresh simulation + animation |
|---|---|---|
| Classical PD/PID and horizontal cascade, one-vehicle mission (E.4) | `main('E',false,false)` | `main('E',true,false)` |
| Classical mission with editable Simulink model | `main('E',false,true)` | `main('E',true,true)` |
| Part F lead–lag vertical-speed and altitude cascade (F.5) | `main('F',false,false)` | Not implemented as a separate animated full mission; F.5 is the required short validation |
| State feedback with integral action, one-vehicle mission (H.5) | `main('H',false,false)` | `main('H',true,false)` |
| Two-vehicle load-sharing mission with state feedback (I) | `main('I',false,false)` | `main('I',true,false)` |
| Actuator stress test (E.3) | `main('E',false,false)` | Included in Part E plots |
| Robustness and delay study (G) | `main('G',false,false)` | Included in Part G plots |

Part F compares the gain-only and lead–lag speed controllers, then uses the lead–lag compensator in isolated speed mode and in the altitude cascade. The nonlinear simulator selects the mode using `o.verticalMode` (`'speed'`, `'cascade'` or `'PID'`); the required compensator, outer gain and reference limit are set in `experiments/runPartF.m`. Part I deliberately uses the Part H design, as permitted by the assignment; it is not necessary to implement every controller for the two-vehicle mission.

Prepared demonstration changes are located in the experiment files:

- E.3: `Pst.Vmax`, and anti-windup on/off in `runPartE.m`.
- G.2: mass/motor-time-constant ratios in `cases` in `runPartG.m`; G.3: delay cases in the same file.
- C.4/D.4: initial attitude angle in `runPartC.m` and `runPartD.m`.
- I.3: integral-action comparison in `runPartI.m`.

These tests already run their prescribed cases without edits. For an examiner-requested variation, adjust the corresponding scenario locally, rerun that part and restore the nominal scenario afterward.

## Folder structure

The final Ninova archive follows the layout below. The GitHub repository is the project root. The `report/` folder preserves the editable LaTeX source in addition to the required compiled PDF; add the final `report.pdf` and `presentation.pdf` to the root before packaging.

```text
Team04_Project/
├── README.md
├── main.m
├── teamParameters.m
├── animator.m
├── models/
│   ├── NonlinearModel.m
│   ├── dualRotorLinearModel.m
│   ├── plantRHS.m
│   ├── stateFeedbackModels.m
│   └── dual_rotor_project.slx
├── controllers/
│   ├── classicalGains.m
│   ├── loopC.m
│   ├── xloop.m
│   └── stateFeedbackGains.m
├── experiments/
│   ├── runPartA.m ... runPartI.m
│   ├── simulateClassical.m
│   ├── simulateStateFeedback.m
│   ├── simulateLoadSharing.m
│   ├── classicalLogs.m
│   ├── loadSharingLogs.m
│   ├── missionRef.m
│   ├── missionMetrics.m
│   ├── stepMetrics.m
│   ├── simOpts.m
│   ├── makeSP.m
│   ├── runSL.m
│   └── saveFig.m
├── results/
├── report/                  # Editable LaTeX sources (optional extra)
├── report.pdf               # Final report, to be added before submission
└── presentation.pdf         # Final slides, to be added before submission
```

- `models/`: nonlinear and hover-linearized plants, state-space models and editable Simulink model.
- `controllers/`: classical controller gains, transfer-function/closed-loop models and augmented state-feedback design.
- `experiments/`: reproducible experiments A–I, numerical simulators, plotting, metric and logging adapters.
- `results/`: generated PNG figures, CSV mission metrics and MAT simulation data.

## Simulation and results

Part A uses `ode45` (relative tolerance 1e-8, absolute tolerance 1e-10, maximum step 0.005 s). Linear controller experiments use Control System Toolbox analysis and simulation functions. Nonlinear MATLAB experiments use RK4 with a nominal 1 ms integration step; Parts E, H and I include finer-step 0.5 ms mission checks. The Simulink model is used for the additional Part E validation. All state angles are in radians internally; figures use labeled units.

The batch run saves figures and available numerical datasets under `results/` and prints gain, stability, tracking and performance tables to the MATLAB Command Window. Selected mission and robustness tables are also saved as CSV (E.4, G.2/G.3, H.5 and I). Rerunning an experiment updates its corresponding output files.

The supplied `animator.m` replays logged trajectories; it does not compute plant dynamics. E uses either Simulink logged signals or the MATLAB log adapter; H and I use MATLAB logs. The Part I visualization is kinematic: the payload is modeled by a time-varying translational mass, not by cable tension, payload swing or mechanical coupling.

## Submission checklist

- Run the default `main` in a fresh MATLAB R2025b session with the required products; check the generated figures and tables.
- Test the one- and two-vehicle demonstration commands and the Part E/G tests.
- Add the completed `report.pdf` (with team contributions, AI-use declaration and sources) and `presentation.pdf` to the project root.
- Archive the complete `Team04_Project/` folder and submit one team archive to Ninova.
- Each student submits their individual assessment PDF separately; these personal evaluations do not belong in the team repository.

Course-provided files: `teamParameters.m` and `animator.m`, supplied with the KON314E term project. The report documents the team contributions and use of AI and other sources.
