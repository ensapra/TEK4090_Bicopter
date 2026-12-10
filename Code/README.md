# Bicopter

Edit `shared/bicopter_config.m`, then run one of these files:

| Controller | Simulation | Arduino |
| --- | --- | --- |
| PID | `simulate_pid` | `hardware_pid` |
| LQR | `simulate_lqr` | `hardware_lqr` |
| H-infinity | `simulate_hinf` | `hardware_hinf` |

The six files are short launchers. Settings are shared, so changing gains or the rig in the config applies to both simulation and hardware. No settings need copying between files.

## Settings

`shared/bicopter_config.m` contains only the reference, controller gains, IP, motor PWM and angle limit. These are the settings used for everyday runs.

`shared/bicopter_defaults.m` holds the fixed rig model, sensor calibration, voltage scaling, filters and communication details. Those values are needed by the implementation, but are not extra controller tuning knobs. Change them only when identifying the model or changing the physical setup. The watchdog is fixed at 0.75 seconds, TCP uses port 25000, and minimum PWM is zero.

- `c.reference.amplitude`: target angle in radians, e.g. `deg2rad(10)` for +/-10 degrees.
- `c.reference.frequencies`: complete cycles per second. Use `0.1` for one frequency or `[0.05 0.1 0.2]` for a sweep. Each cycle has two angle transitions.
- `c.reference.cycles` and `c.reference.repeats`: run length and repeats per frequency.
- `c.pid`: PID gains. `c.lqr.Q/R` and `c.hinf.Q/R`: state and input weights; Q uses angle error, negative gyro rate and integral error.

Defaults use one frequency, one repeat and the nominal simulated plant. Simulations also repeat each trial without PWM clipping to show whether the motor limits dominate. The angle stop remains active in both runs.

## Hardware

1. Verify motor direction, sensor axes/signs and voltage scaling with motor power isolated. Model values are initial estimates. The battery defaults assume a 2S pack through a 3:1 divider into A0; verify the wiring and keep the ADC input below 3.3 V.
2. Open `models/Bicopter_Project_Hardware.slx`, configure Wi-Fi and COM port in Simulink, then **Build, Deploy & Start**. Every build reads the current `shared/bicopter_config.m` automatically, including the angle limit and controller gains.
3. Enter the current IP from Diagnostic Viewer in the config. Port stays `25000`. Keep the arm stationary and horizontal during gyro calibration.
4. Run `hardware_pid`, `hardware_lqr` or `hardware_hinf`. After editing controller, model, sensor, PWM or sample-time settings, use **Build, Deploy & Start** again, then rerun the test. Reference angle, frequency and repeats are sent by the host and do not need a rebuild.

The workflow is **edit settings -> Build, Deploy & Start -> run the hardware case**. There is no preparation switch or separate regeneration step. All three controllers use the same config file. Optional configuration arguments passed to hardware cases must agree with that file for firmware settings. To recreate a missing diagram, use `build_simulink_models(bicopter_config(),true)` with `shared/` on the MATLAB path.

The model contains all three controllers. Original tutorial models use different packets and cannot run these host files. A refusal means no server accepted the connection; a read timeout means data did not arrive. Clear any old tutorial `tcp` object before retrying.

PWM limits, the angle stop and watchdog remain active. Voltage and approximate voltage-based SOC are logged; there is no battery cutoff. An angle-stop error reports the estimated angle and trial time and saves partial data. Check sensor/motor signs and model behaviour before repeating an unstable run.

## Results and optional overrides

Each run saves `results.mat`, `summary.csv` and `plots.fig` under `results/`. Matching runs produce a controller comparison. The first cycle is discarded; settling requires staying within the tolerance for the configured dwell before the next switch. Rotate physical controller order and compare runs at similar battery voltages.

Plots are also exported to `Report/figures/` with fixed PNG filenames and replaced on every run. `simulation_responses.png`, `simulation_performance.png`, `simulation_battery.png` and `simulation_actuators.png` always show the newest simulation plots. Hardware uses the same names with the `hardware_` prefix, including partial runs that stop early. Controller-specific and comparison images are saved alongside them, such as `simulation_PID_responses.png` and `simulation_comparison_responses.png`.

`Report/bicopter_paper.tex` includes `simulation_responses.png` directly. Recompile the paper after running MATLAB to see the new image; its numerical table and written conclusions remain the archived example until you edit them. To refresh images from a saved run without repeating the experiment, use `plot_results('path/to/results.mat')`. The latest image shows either the last individual case or the automatic comparison when matching results exist for all three methods.

A one-off configuration can still be passed into any launcher:

```matlab
addpath('shared');
c = bicopter_config();
c.reference.frequencies = [0.05 0.1 0.2];
c.sim.scenarios = [1 1 1;1.2 0.8 1.3;0.8 1.2 0.7];
result = simulate_pid(c);
```

Scenario columns scale inertia, thrust gain and motor lag. `identify_model(c,false)` acquires identification data; `identify_model(c,true)` uses synthetic data. `build_simulink_models(result.config,false)` opens the optional simulation diagram. To request a stop when the TCP server is free, use `hardware_session(c,0)`.

MATLAB and Control System Toolbox are required. Diagrams also need Simulink and Arduino support. H-infinity uses a discrete full-state Riccati design; its linear guarantee does not cover saturation or every physical uncertainty.
