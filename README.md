# KON314E — Team 04: Planar Dual-Rotor Vehicle

**Integration checkpoint — Parts A–E.** Not a final submission. Parts F–I and the final report and slide PDFs still need to be completed. The final deliverable must include `report.pdf` and `presentation.pdf` in this root folder.

## Requirements

- MATLAB with Control System Toolbox; Simulink for the provided editable model.
- Target MATLAB R2025b (team environment); runtime verification on that release is pending.
- No third-party toolboxes or absolute paths required.

## Run from a fresh MATLAB session

Set MATLAB Current Folder to this project root, then:

```matlab
main                 % A–E, no animation, Simulink if available
main('AB')           % open-loop and proportional experiments
main('CDE')          % classical controller experiments
main('D')            % horizontal cascade, recomputes C.4 as needed
main('E',true)       % fresh classical mission and animation
main('E',true,false) % MATLAB RK4 simulation and animation without Simulink
```

The optional second argument enables animation; third argument enables/disables Simulink. Figures, mission data and metrics go to `results/`. Team number is 4. Estimated runtime: seconds to a few minutes depending on MATLAB and hardware; measure actual runtime during verification. Animating may take additional time.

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
- `results/`: automatically populated output directory.

## Experiment settings

A: ode45 with RelTol 1e-8, AbsTol 1e-10, MaxStep 0.005 s; hover initial states unless otherwise specified by the test. B: transfer-function analysis. C/D: linear lsim with 0.002 s output grid; nonlinear RK4 at 0.001 s. E: nonlinear RK4 at 0.001 s, repeated mission at 0.0005 s, with a separate Simulink implementation when enabled. Initial conditions, references and disturbances are defined per experiment. Derivative filter time constant 0.01 s. See assignment for exact experiment requirements.

## Integration notes and outstanding verification

- Original A/B and C/D/E files were separated into functions and share the same parameters and MATLAB nonlinear plant. Simulink embeds its own equivalent equations; the model has not been modified.
- The original C–E controller gains, references and RK4 integration are retained.
- Added A/B figure saving, Team 99 check, finer linear step sample grid, state logging and optional MATLAB animator adapter. Corrected settling-time handling for responses outside the band at the final sample.
- Baseline numerical outputs still need to be compared with runs of the original scripts. MATLAB/Simulink was not available in the integration environment.
- Verify C.2/C.3/D.3 targets and E constraints. Complete theoretical derivations, labels and report explanations, and check the Simulink output and animator on MATLAB.
- Future sections: F (frequency-domain vertical loop), G (classical robustness and delay), H (state feedback), I (two-vehicle payload mission). They are not implemented in this checkpoint; controller selection and mission launch instructions will be extended with them.

## Contributions and AI use

Member 1: initial A/B models and experiments. Member 2: classical C/D/E scripts and Simulink model. ChatGPT assisted with code organization, wrapper implementations, basic metric handling and documentation. Team must complete the final contribution and AI-use declaration according to course requirements.
