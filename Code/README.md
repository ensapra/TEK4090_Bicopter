# Bicopter

## Original Simscape model

The source mechanical model is `Experiments/Bicopter_Virtual_Experiments/BiCopter_Model.slx`, with its generated parameter file `BiCopter_Model_DataFile.m` and associated CAD assets kept in that folder. Treat these as the original model files. `open_original_model()` opens that diagram directly for inspection; it does not regenerate or rewrite it.

This is a separate workflow from the generated project simulation and hardware diagrams below. To run the project PID or LQR controller against the original plant, from MATLAB:

```matlab
cd Code
addpath('shared')
open_original_model()
trials = simulate_original('PID'); % or 'LQR'
```

`open_original_model()` opens the source diagram unchanged. `simulate_original` runs a temporary working copy and adds the project test command/controller adapter while retaining the original mechanical and signal routing layout. It returns stage trial cells. The project controller is applied by this simulation workflow; the original diagram itself is not pre-wired to the project controller. You may pass a project configuration as the second argument, for example `simulate_original('PID', c)`.

The original motor/electrical input conversion uses an assumed nominal mapping of 0–5 V full scale around a 2.5 V midpoint. This mapping is a simulation assumption. The original model requires compatible Simulink, Simscape, Simscape Multibody, Simscape Electrical and Simscape Driveline products. The launcher names any that are missing. System Identification Toolbox is needed only for the tutorial's own startup callback and buttons, not for this sweep. The working copy uses a variable-step stiff solver because the tutorial's 0.1 s step is longer than the 0.01 s controller sample. Its relative tolerance is 1e-6; at 1e-4 a borderline switch was classified wrongly. The separate generated project diagrams below have their own requirements.

Simulations stop and mark the stage failed when the true arm angle reaches `c.safety.angle`, or when a run exceeds its wall-clock limit: `c.sim.timeout` per MATLAB sweep and `c.sim.originalTimeout` per original-model run, both in `bicopter_defaults.m`. The warning and `trials{end}.stopReason` say which limit stopped it.

Edit `shared/bicopter_config.m`, then run one of these files:

| Controller | Simulation | Arduino |
| --- | --- | --- |
| PID | `simulate_pid` | `hardware_pid` |
| LQR | `simulate_lqr` | `hardware_lqr` |

`simulate_gain_study` compares PID, PID with the LQR gains, and LQR over five noise seeds and the four plants in `shared/plant_variations.m`; the controllers stay at their nominal design. It saves `gain_study_*` files in `results/simulation/`, including `gain_study_linear.csv` with the poles, the noise-free step and the angles the motors can hold within the PWM limits. It takes about ten minutes.

The four files are short launchers. Settings are shared, so changing gains or the rig in the config applies to both simulation and hardware. No settings need copying between files.

## Settings

`shared/bicopter_config.m` contains only the reference, controller gains, IP, motor PWM and angle limit. These are the settings used for everyday runs.

`shared/bicopter_defaults.m` holds the fixed rig model, sensor calibration, voltage scaling, filters and communication details. Those values are needed by the implementation, but are not extra controller tuning knobs. Change them only when identifying the model or changing the physical setup. The watchdog is fixed at 0.75 seconds, TCP uses port 25000, and minimum PWM is zero.

- `c.reference.amplitude`: target angle in radians, e.g. `deg2rad(10)` for +/-10 degrees.
- `c.reference.sweepFrequencies`: ascending complete cycles per second for the adaptive sweep. Each cycle has two angle transitions. `c.reference.frequencies` is retained for legacy single-frequency Simulink runs.
- `c.reference.cycles` and `c.reference.repeats`: cycles at each tested frequency and complete sweep repeats.
- `c.pid`: PID gains. `c.lqr.Q/R`: state and input weights; Q uses angle error, negative gyro rate and integral error.

Defaults use the ascending grid `0.01:0.005:0.80` Hz, one repeat and the nominal simulated plant at a fixed 7.4 V. Simulation battery plots are omitted because the simulation does not model voltage changes; hardware battery plots use the voltage sampled during each run. This finer sweep brackets the first failed frequency in 0.005 Hz increments. A sweep runs continuously through its frequency grid. Each frequency gets five cycles and passes only when the tolerance and dwell rule passes. The sweep stops at the first failed frequency or at the end of the grid. Simulations also repeat each sweep without PWM clipping to show whether motor limits dominate. The angle stop remains active in both runs.

## Plant model

`shared/plant_model.m` is the only plant definition. The sweeps, LQR design, Simulink diagram, gain study and identification all use it. It has the arm angle and rate, gravity about the resting angle, and one lag per motor. LQR is designed without the motor lags.

The nominal plant is a linear version of the original Simscape model. `original_parameters()` in `shared/` recomputes it from the CAD data file and the motor and propeller blocks. It is not fitted, and it is not identified on our rig.

| Parameter | Nominal | Plausible range | Source | Confidence |
| --- | --- | --- | --- | --- |
| Inertia (kg m^2) | 1.03e-4 | 1.0e-4 to 2.0e-4 | CAD masses. High end: 45 g cells, 5.1 g motors and an assumed 5 g holder per cell | High for the original model, medium for the rig |
| Thrust arm (m) | 0.02 | 0.02 to 0.09 | `PS Gain` in the original model. The CAD distance is 0.09 | High for the original model; wrong for the rig |
| Thrust per count, each motor (N) | 4.73e-4, 4.98e-4 | 5e-4 to 1.1e-3 | Motor and propeller blocks at 2.5 V, with 5 V at PWM 255 | High for the original model, low for the rig |
| Motor lag (s) | 3.80, 1.45 | 0.05 to 3.8 | Same blocks. The propeller block inertia is 1e-6 kg m^2, about 30 times the CAD propeller | High for the original model; wrong for the rig |
| Damping (N m s/rad) | 5.73e-5 | 5.7e-5 to 4.5e-4 | Pivot joint, 1e-6 N m/(deg/s) | High for the original model, low for the rig |
| Gravity (N m/rad) | 3.64e-3 | 3.0e-3 to 6.5e-3 | CAD centre of mass, 3.1 mm below the pivot | High for the original model, medium for the rig |
| Resting angle (deg) | 4.47 | 0 to 5 | CAD balance angle and unequal motor thrust | High for the original model, low for the rig |

Acceleration per count is arm x mean thrust / inertia = 0.094 rad/s^2, and stiffness is gravity / inertia = 35 1/s^2.

The original model is inconsistent in two places. It uses 0.02 m for the thrust torque although its CAD puts the motors 0.09 m from the pivot, and its two motors have different resistances (0.7 and 1.9 ohm). Both are kept so that the simplified model behaves like the original.

The gain study adds three plants:

- **Real part weights**: nominal with published weights for the cells and motors. Gravity is then too strong for the motors to hold -10 degrees.
- **CAD arm length**: nominal with the 0.09 m arm.
- **Author's rig**: fitted to the 20 s open-loop rig record in `Bicopter_Live.mlx` (inside `Experiments/BiCopterLive.zip`), read from the figure. It gives 0.51 rad/s^2 per count, 20 1/s^2 stiffness, 2.4 1/s damping and a 0.16 s lag. The author's printed ARX model gives 0.26, 16, 1.8 and 0.05. Inertia and arm are not separately identified.

Published weights: [18650 cell, 45 g maximum](https://lygte-info.dk/review/batteries2012/Samsung%20INR18650-25R%202500mAh%20(Cyan)%20UK.html) and [8520 motor, about 5 g](https://Robotshop.com/products/85d-coreless-dc-motor-37v-53000-rpm).

## Hardware

1. Verify motor direction, sensor axes/signs and voltage scaling with motor power isolated. Model values come from the original project, not from our rig. The battery defaults assume a 2S pack through a 3:1 divider into A0; verify the wiring and keep the ADC input below 3.3 V.
2. Open `models/Bicopter_Project_Hardware.slx`, configure Wi-Fi and COM port in Simulink, then **Build, Deploy & Start**. Rebuild and deploy the model to replace firmware from an earlier build; existing firmware may not contain the current two-controller implementation. Every build reads the current `shared/bicopter_config.m` automatically, including the angle limit and controller gains.
3. Enter the current IP from Diagnostic Viewer in the config. Port stays `25000`. Keep the arm stationary and horizontal during gyro calibration.
4. Run `hardware_pid` or `hardware_lqr`. After editing controller, model, sensor, PWM or sample-time settings, use **Build, Deploy & Start** again, then rerun the test. Reference angle, frequency and repeats are sent by the host and do not need a rebuild.

The workflow is **edit settings -> Build, Deploy & Start -> run the hardware case**. There is no preparation switch or separate regeneration step. Both controllers use the same config file. Optional configuration arguments passed to hardware cases must agree with that file for firmware settings. To recreate a missing diagram, use `build_simulink_models(bicopter_config(),true)` with `shared/` on the MATLAB path.

The model contains both controllers. Original tutorial models use different packets and cannot run these host files. A refusal means no server accepted the connection; a read timeout means data did not arrive. Clear any old tutorial `tcp` object before retrying.

PWM limits, the angle stop and watchdog remain active. Hardware battery voltage is sampled and logged during each run, with approximate voltage-based SOC; there is no battery cutoff. An angle-stop error reports the estimated angle and trial time and saves partial data. Check sensor/motor signs and model behaviour before repeating an unstable run.

## Results and optional overrides

All simulations write to one folder, `results/simulation/`, and replace the files there only after a run completes. File names are fixed:

| Files | Written by |
| --- | --- |
| `PID_*`, `LQR_*` | `simulate_pid`, `simulate_lqr` |
| `comparison_*` | whichever of those two ran last |
| `gain_study_*` | `simulate_gain_study` |
| `original_PID_*`, `original_LQR_*` | `simulate_original` |

Each set holds `_summary.csv`, `_results.mat`, `_plots.fig` and PNG images. The comparison is made only when the saved PID and LQR runs used the same settings. Otherwise the old `comparison_*` files are removed and a warning names the launcher to run. The PNG images and the `_numbers.tex` files are tracked by git, the rest is ignored.

Each hardware run keeps its own timestamped folder under `results/`, and hardware folders are never overwritten. Hardware plots are also exported to `Report/figures/` with the `hardware_` prefix, including `hardware_battery.png` for sampled voltage and partial runs that stop early. Matching hardware runs also produce a comparison.

The first cycle at each frequency is discarded; settling requires staying within tolerance for the configured dwell before the next switch. Rotate physical controller order and compare runs at similar battery voltages. A failed tracking frequency ends that sweep; hardware faults save a checkpoint and report the fault.

### Updating the paper

`Report/bicopter_paper.tex` reads the simulation images directly from `results/simulation/`. Its simulation numbers are macros from `comparison_numbers.tex` (`\sim...`) and `gain_study_numbers.tex` (`\gain...`), which the launchers write. After changing a setting, run `simulate_pid`, `simulate_lqr` and `simulate_gain_study`, then recompile. LaTeX stops with a message if a file is missing or if the gain study used other settings than the comparison. The text around the numbers does not change, so read the results section again when they move. A value of `none` means that no frequency passed or that the loop does not settle.

To redraw images from a saved run, use `plot_results('path/to/results.mat')`.

A one-off configuration can still be passed into any launcher:

```matlab
addpath('shared');
c = bicopter_config();
c.reference.sweepFrequencies = [0.05 0.10 0.15 0.20];
c.sim.plants = plant_variations(c);
result = simulate_pid(c);
```

`c.sim.plants` lists the plants to simulate; empty means `c.model`. The controllers are always designed on `c.model`. `identify_model(c,false)` acquires identification data; `identify_model(c,true)` uses synthetic data. `build_simulink_models(result.config,false)` opens the optional simulation diagram. To request a stop when the TCP server is free, use `hardware_session(c,0)`.

MATLAB and Control System Toolbox are required. Diagrams also need Simulink and Arduino support.
