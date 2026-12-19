# KON314E — Team 04: Planar Dual-Rotor Vehicle

## Requirements

- MATLAB with Control System Toolbox; Simulink for the provided editable model.
- Target MATLAB R2025b (team environment); runtime verification on that release is pending.
- No third-party toolboxes or absolute paths required.

## Run from a fresh MATLAB session

Set MATLAB Current Folder to the project root, then:

```matlab
main                  % Run all project parts A-I
main('AB')            % Plant and proportional control experiments
main('CDE')           % Classical controller experiments
main('F')             % Lead-lag controller design
main('G')             % Robustness and time-delay analysis
main('H')             % State feedback with integral action
main('I')             % Two-vehicle load-sharing mission
main('E',true)        % Classical mission with animation
main('I',true,false)  % Two-vehicle mission with animation
main('ABCDEFGHI',false,false) % MATLAB-only batch execution
```

The optional second argument enables animation. The optional third
argument enables or disables Simulink-based experiments.

All generated figures, simulation data and performance metrics
are stored in the `results/` directory.

## Structure

- `main.m`: entry point and configuration; Team 99 parameter sanity check.
- `teamParameters.m`, `animator.m`: supplied course files, unchanged.
- `models/LinearModel.m`, `models/NonlinearModel.m`: Part A plant models (perturbation and absolute states).
- `models/plantRHS.m`: common adapter for the nonlinear MATLAB plant.
- `models/dual_rotor_project.slx`: original editable Simulink model from Parts C–E; copy unchanged.
- `controllers/classicalGains.m`: original nominal PD/PID and cascade tuning.
- `controllers/loopC.m`, `controllers/xloop.m`: closed-loop linear models.
- `experiments/runPartA.m` ... `runPartE.m`: corresponding report sections.
- `experiments/simulateClassical.m`: nonlinear RK4 classical simulator, shared by C–E.
- `experiments/missionRef.m`, `missionMetrics.m`, `simOpts.m`: reusable scenario and metric helpers.
- `experiments/makeSP.m`, `runSL.m`, `classicalLogs.m`: Simulink and animator interfaces.
- `models/stateFeedbackModels.m`: Original and augmented state-space models for Part H.
- `controllers/stateFeedbackGains.m`: Controllability analysis, state scaling and pole placement.
- `experiments/simulateStateFeedback.m`: Nonlinear RK4 state-feedback simulator with integral action, anti-windup, actuator limits and time-varying mass support.
- `experiments/runPartF.m`: Lead-lag controller design and validation.
- `experiments/runPartG.m`: Parameter robustness and time-delay analysis.
- `experiments/runPartH.m`: State-feedback controller experiments.
- `experiments/simulateLoadSharing.m`: Two-vehicle nonlinear load-sharing simulation.
- `experiments/loadSharingLogs.m`: Two-vehicle animation signal adapter.
- `experiments/runPartI.m`: Load-sharing mission, coordination metrics, numerical verification and integral-action comparison.
- `results/`: automatically populated output directory.


## Experiment settings

A: ode45 with RelTol 1e-8, AbsTol 1e-10, MaxStep 0.005 s; hover initial states unless otherwise specified by the test. B: transfer-function analysis. C/D: linear lsim with 0.002 s output grid; nonlinear RK4 at 0.001 s. E: nonlinear RK4 at 0.001 s, repeated mission at 0.0005 s, with a separate Simulink implementation when enabled. Initial conditions, references and disturbances are defined per experiment. Derivative filter time constant 0.01 s. See assignment for exact experiment requirements.

## Integration notes and outstanding verification

- Original A/B and C/D/E files were separated into functions and share the same parameters and MATLAB nonlinear plant. Simulink embeds its own equivalent equations; the model has not been modified.
- The original C–E controller gains, references and RK4 integration are retained.
- Added A/B figure saving, Team 99 check, finer linear step sample grid, state logging and optional MATLAB animator adapter. Corrected settling-time handling for responses outside the band at the final sample.
- Baseline numerical outputs still need to be compared with runs of the original scripts. MATLAB/Simulink was not available in the integration environment.
- Verify C.2/C.3/D.3 targets and E constraints. Complete theoretical derivations, labels and report explanations, and check the Simulink output and animator on MATLAB.
## Part I - Two-Vehicle Load Sharing

Part I uses two independent nonlinear dual-rotor vehicles controlled
by the nominal state-feedback controllers designed in Part H.

The payload is represented by a time-dependent increase in the
translational mass of each vehicle. The nominal controller gains,
unloaded hover voltage and rotor-speed bias remain unchanged.

The simulation includes:

- Payload pickup between 4 and 5 seconds.
- A 50-second cooperative load-sharing mission.
- External disturbances acting on vehicle 1.
- Coordination angle and separation error calculations.
- Attitude, clearance, voltage and voltage-rate constraint checks.
- Comparison of payload pickup with and without altitude integral action.
- Numerical verification using 1 ms and 0.5 ms integration steps.
- Optional two-vehicle animation.

Run the mission using:

```matlab
main('I')
```

Run the mission with animation using:

```matlab
main('I',true,false)
```

The payload visualization is kinematic. Cable tension, payload
swing dynamics and mechanical coupling between the vehicles are
not included in the model.
