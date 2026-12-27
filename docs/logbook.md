# Logbook – Engine Speed Control Project

## Model description
Speed control of a diesel generator set: the engine must hold 1500 rpm (= 50 Hz with a 4-pole generator) whatever the electrical load.

**System boundary**
- Input (controlled): fuel command u, 0–1 (0–100 %)
- Input (disturbance): load torque T_load [Nm]
- Output (measured): engine speed ω [rad/s]

**Equations**
- Eq. 1, fuel → torque (with delay): τ·dTe/dt = Tmax·u − Te
  The torque moves towards Tmax·u with time constant τ (injection, combustion and turbocharger take time).
- Eq. 2, torque → speed (torque balance): J·dω/dt = Te − T_load − b·ω
  Drive torque minus everything that brakes it. Friction b·ω grows with speed.

**Parameters** (synthetic but physically plausible)

| Symbol | Meaning | Value | Unit |
|---|---|---|---|
| Tmax | Torque at full fuel | 1000 | Nm |
| τ | Torque delay | 0.1 | s |
| J | Inertia (engine + flywheel + generator) | 5 | kg·m² |
| b | Friction coefficient | 0.5 | Nm·s/rad |
| ω_ref | Target speed (1500 rpm) | 157.08 | rad/s |

**Assumptions and limits**
1. Average torque only, no single combustion strokes.
2. Torque depends only on fuel, not on speed or temperature.
3. Friction grows linearly with speed.
4. The speed sensor is perfect (noise is tested in Step 10).
5. Speed cannot be negative (limit in the model). Linear models (transfer function, state-space) do not know this limit and are only valid while the engine runs.

**Transfer functions**
- Fuel → speed: G(s) = Tmax / ((τs + 1)(Js + b)) = 1000 / (0.5s² + 5.05s + 0.5)
- Load → speed: Gd(s) = −1 / (Js + b)

**State-space** (x = [Te; ω], inputs [u; T_load], output ω)
- A = [−1/τ 0; 1/J −b/J] = [−10 0; 0.2 −0.1]
- B = [Tmax/τ 0; 0 −1/J] = [10000 0; 0 −0.2], C = [0 1], D = [0 0]

## Final configuration (as of 2026-12-27)
- Controller: discrete PI, parallel form, Kp = 0.12, Ki = 0.10,soft start 3 s, safety monitor (REQ-06), sample time 20 ms, Forward Euler, output limits 0–1, anti-windup clamping.
- Closed-loop model: target w_ref, load step 0 → 500 Nm at 20 s, stop time 40 s, auto variable-step solver (ode45).
- Parameters loaded by project startup and model InitFcn (`engine_params; controller_params;`). Logged signals: `rpm`, `u`.

---

## 2026-12-20
**Done**
- Set up the MATLAB project with Git and a GitHub repository.
- Created the folder structure: requirements, models, scripts, controller_c, tests, results, docs.

## 2026-12-21
**Done**
- Decided on the project goal: speed control of a diesel generator set.
- Drafted 5 requirements (no load, start-up, load added, load removed, fuel limits).
- Based the transient limits on ISO 8528-5 class G2 (max. −10 % speed dip, recovery within 5 s into a ±2 % band). Values I chose myself are marked as my own choice in the rationale.

**Learned**
- A good requirement is measurable, testable, covers one thing only, says *what* and not *how*, and has an ID.
- When the load is removed, the fuel is still set for the old load, so engine torque > friction and the speed rises (overspeed risk).

## 2026-12-22
**Done – Requirements**
- Entered REQ-01 to REQ-05 in the Requirements Editor (Description + Rationale for each).

**Done – Engine model on paper (Step 2)**
- System boundary, 2 equations, parameter table, assumptions (see Model description).
- Hand calculation of steady-state fuel: 0.0785 (no load), 0.5785 (500 Nm load).

**Done – MATLAB script (Step 3)**
- `engine_params.m` (all parameters in one file) and `sim_open_loop_euler.m` (Euler method, dt = 1 ms).
- Euler results match the hand calculation: ≈ 1496 rpm at 60 s, 63 % after ≈ 10 s (= J/b), stall at ≈ 65 s after a 200 Nm load (confirmed by ode45: 64.97 s; Euler vs exact transfer function: max. 0.05 rpm).
- Euler vs ode45 (`compare_euler_ode45.m`): max. difference 2.77 rpm at t = 60.02 s, right after the sudden load step.

**Done – Transfer function (Step 4)**
- DC gain fuel → speed: 2000 rad/s per unit fuel (2000 × 0.0785 = 157 rad/s = 1500 rpm).
- DC gain load → speed: −2 rad/s per Nm (≈ −19 rpm per Nm without control).
- Poles: −10 (torque delay, 0.1 s) and −0.1 (speed, 10 s). Both negative → stable.
- Transfer function vs Euler: max. 0.05 rpm before the stall.

**Done – State-space (Step 5)**
- Eigenvalues of A: −0.1 and −10 (= poles of G).
- State-space vs transfer function: 2.5 × 10⁻⁹ rpm (identical, only rounding).
- Converted back with tf(): same system, written as 2000 / (s² + 10.1s + 1).
- Figure: `results/open_loop_model_comparison.png`.

**Learned**
- Euler method: new value = old value + rate of change × dt. ode45 adapts its step size and controls its own error, but a sudden jump (load step) needs extra steps.
- First-order system: time constant T = J/b = 10 s. Each T closes 63 % of the remaining gap.
- Laplace transform: d/dt becomes s, so differential equations become algebra.
- Poles show stability and speed without simulating. The pole closest to zero dominates.
- The poles of a transfer function are the eigenvalues of the state-space matrix A.

## 2026-12-26
**Done – Simulink model (Step 6)**
- `models/engine_open_loop.slx`: `Engine` subsystem with one Integrator per state (Te and ω); the speed Integrator has a lower limit of 0.
- Simulink vs Euler (`compare_simulink.m`): max. 0.07 rpm. Smaller than ode45 because zero-crossing detection finds the load step exactly.
- Torque stays at 78.5 Nm after the load step: the load does not reduce engine torque, it only brakes the speed.
- Figure: `results/simulink_vs_euler.png`.

**Done – Open-loop analysis (Step 7)**
- Start-up with fixed fuel: rise time 22.0 s, settling time (2 %) 39.2 s, overshoot 0 %.
- Maximum load before stall with fixed fuel: 78.5 Nm.
- Load removal (fuel set for 500 Nm): speed rises to 9756 rpm by 80 s.
- Figures: `results/open_loop_speed_vs_load.png`, `results/open_loop_load_removal.png`.

| Requirement | Limit | Open-loop result | Pass? |
|---|---|---|---|
| REQ-01 steady speed | 1500 ± 15 rpm | Only up to 0.8 Nm of load | No |
| REQ-02 start-up | settled within 15 s | 39.2 s | No |
| REQ-03 load added | ≥ 1350 rpm with 500 Nm | stalls above 78.5 Nm | No |
| REQ-04 load removed | ≤ 1650 rpm | 9756 rpm | No |
| REQ-05 fuel limits | 0–100 % | fixed value | Yes (trivially) |

Conclusion: without control, the engine fails 4 of 5 requirements.

**Done – Parameter identification (Step 8)**
- Grey-box, output-error identification: least squares solved with fminsearch (Nelder-Mead).
- Synthetic test: fuel step to 10 %, 60 s, sampled at 0.1 s, sensor noise 10 rpm.
- Result: J = 4.999 (true 5, −0.01 %), b = 0.500 (true 0.5, 0.00 %).

| Sensor noise | J error | b error |
|---|---|---|
| 0 rpm | 0.00 % | 0.00 % |
| 10 rpm | −0.03 % | −0.06 % |
| 50 rpm | −0.59 % | 0.28 % |
| 200 rpm | 2.11 % | −0.42 % |

- Figure: `results/identification_fit.png`.
- b comes from the final speed (many points), J from the rising part (fewer points), so J is more sensitive to noise.
- Limitation: the data came from the same model structure, so the results are optimistic. A real engine needs validation on a second, different test.

## 2026-12-27
**Done – Closed-loop control (Step 9)**
- `models/engine_closed_loop.slx`: target speed → error → PID Controller block → fuel u → Engine.

**9a – P controller** (steady state: ω = (Tmax·Kp·ω_ref − T_load) / (Tmax·Kp + b))

| | Kp = 0.02 | Kp = 0.1 |
|---|---|---|
| Speed, no load | 1463 rpm | 1492 rpm |
| Speed, 500 Nm | 1230 rpm | 1445 rpm |
| Start-up overshoot | small | ~1930 rpm (~30 %) |
| Peak fuel | 314 % | 1570 % and −450 % |

- P alone always leaves an error, because fuel only flows when there is an error.

**9b – PI controller** (Kp = 0.02, Ki = 0.02)
- Speed returns to exactly 1500 rpm with and without load: the I part supplies the needed fuel.

**9c – Fuel limits and anti-windup**

| | No limits | Limits 0–1, no anti-windup | Limits + clamping |
|---|---|---|---|
| Start-up peak | ~1790 rpm | ~2100 rpm, then down to 1250 | ~1545 rpm (3 %) |
| Settled after | ~5 s | ~10 s | ~3 s |
| Fuel range | −0.1 to 3.15 | 0 to 1 | 0 to 1 |

- Without anti-windup, the integrator keeps accumulating error while the fuel is at its limit. Clamping stops it.

**9d – Digital controller** (Forward Euler)

| Sample time | Start-up peak | Load dip | Behaviour |
|---|---|---|---|
| Continuous | ~1545 rpm | ~1290 rpm | – |
| 20 ms | ~1545 rpm | ~1285 rpm | almost identical |
| 200 ms | ~1580 rpm | ~1210 rpm | staircase fuel, more swinging |

- 20 ms = twice per revolution at 1500 rpm, well below the 100 ms torque delay. 200 ms acts like an extra delay.

**9e – Tuning** (`tune_controller.m`, 25 combinations × 2 scenarios, table in `results/tuning_table.txt`)
- Larger Kp: smaller load dip and lower overspeed, but higher start-up overshoot. Larger Ki: faster recovery, but higher overshoot.
- The requirements conflict: strong control helps REQ-03/04 but hurts REQ-02. Only Kp 0.04–0.05 passes all.
- Chosen: Kp = 0.04, Ki = 0.06 – best balance of margins (smallest margin 7 rpm) and fast recovery.

| Requirement | Limit | Result (Kp 0.04, Ki 0.06) | Pass? |
|---|---|---|---|
| REQ-01 steady speed | 1500 ± 15 rpm | 1500 rpm | Yes |
| REQ-02 start-up | ≤ 1575 rpm, settled in 15 s | 1564 rpm, 1.5 s | Yes |
| REQ-03 load added | ≥ 1350 rpm, back in 5 s | 1361 rpm, 0.68 s | Yes |
| REQ-04 load removed | ≤ 1650 rpm, back in 5 s | 1643 rpm, 1.28 s | Yes |
| REQ-05 fuel limits | 0–100 % | 0–1 | Yes |

**Learned**
- All margins are under 1 % of 1500 rpm, so robustness must be checked (Step 11).
- A speed ramp at start-up would remove the start-up overshoot and allow a stronger controller (possible extension).

---

## Model verification summary

| Check | Result |
|---|---|
| Hand calculation vs Euler | Fuel, final speed, 63 % time and stall time match |
| Euler vs ode45 | Within 2.77 rpm (0.2 %), largest at the sudden load step |
| Euler vs transfer function | Within 0.05 rpm before the stall |
| Transfer function vs state-space | 2.5 × 10⁻⁹ rpm (identical) |
| Simulink vs Euler | Within 0.07 rpm |

**Done – Disturbance testing (Step 10)**
- Added a sensor model: measured speed w_meas = w × sensor_ok + noise (`sensor_params.m`: noise_std, t_fail). The logged rpm stays the true speed.
- Script `disturbance_tests.m`, figures `results/disturbance_*.png`.

| Load added | Dip | Load removed | Peak |
|---|---|---|---|
| 100 Nm | 1472 rpm | 100 Nm | 1528 rpm |
| 250 Nm | 1431 rpm | 250 Nm | 1570 rpm |
| 500 Nm | 1361 rpm | 500 Nm | 1643 rpm |
| 750 Nm | 1289 rpm | 750 Nm | 1718 rpm |
| 950 Nm | 987 rpm (does not recover) | – | – |

- Dip and overspeed grow almost proportionally with the load (~0.28 rpm/Nm). REQ-03/04 are met up to 500 Nm.
- 950 Nm exceeds the engine's capacity: at 1500 rpm it needs 1028.5 Nm but can only make 1000 Nm. Capacity at 1500 rpm ≈ 921 Nm. This is a physical limit, not a controller problem.

| Sensor noise | Speed ripple | Fuel ripple |
|---|---|---|
| 0 rad/s | 0 rpm | 0 |
| 1 rad/s | 3.0 rpm | 0.042 |
| 5 rad/s | 14.5 rpm | 0.120 (fuel hits 0 and 1) |

- The engine's inertia smooths the noise, but the P part passes it to the fuel (Kp × noise = 0.04 ✓). A low-pass filter would help, at the cost of some delay.
- Sensor failure at 30 s (reads 0): the controller gives full fuel, and the true speed reaches 6558 rpm by 40 s and is still rising. The design has no protection against sensor faults.


**Done – Safety function (Step 10b, REQ-06)**
- New requirement REQ-06: while running, if the measured speed is below 10 % of the target for more than 0.1 s, the fuel shall be 0 within 0.2 s, and the controller shall stay in the fault state.
- Stateflow chart `safety_monitor` (runs every 20 ms): Starting → Running (measured speed > 50 % of target) → Fault (measured speed < 10 % of target for > 0.1 s, using duration()). A Switch sets the fuel to 0 when fault = 1.
- Test `safety_test.m`, figure `results/safety_sensor_failure.png`:
  - Sensor fails at 30 s: fuel cut after 120 ms, engine coasts to a stop, no overspeed (before: 6558 rpm).
  - No false alarms with 500 Nm, 950 Nm overload (speed ~990 rpm) or 5 rad/s sensor noise.
- Limitation: a simple plausibility check, not a certified safety function. A real engine would also need independent overspeed protection.


**Done – Robustness (Step 11, REQ-07)**
- New requirement REQ-07: REQ-01 to REQ-05 shall hold with J, b, τ and Tmax each ±20 %, including all combinations.
- `robustness_tests.m`: 25 cases (nominal, 8 one-at-a-time, 16 corners) × 2 scenarios. Results in `results/robustness_results.csv`.
- First tuning (Kp 0.04, Ki 0.06): only 8 of 25 passed. Most sensitive: J −20 %, Tmax ±20 %, τ +20 %. Worst corner (J−, b−, τ+, Tmax−): dip 1316 rpm, overspeed 1696 rpm.
- Same conflict as in tuning: REQ-02 fails with "stronger" engines, REQ-03/04 with "weaker" ones.
- Fix: soft start (target ramps from 0 to 1500 rpm in 3 s, Ramp + Saturation blocks) removes the start-up overshoot, which allows a stronger controller.
- Robust retune: Kp = 0.12, Ki = 0.10, T_ramp = 3 s → 25 of 25 pass.

| | First tuning | Robust tuning |
|---|---|---|
| Cases passing | 8 / 25 | 25 / 25 |
| Nominal dip | 1361 rpm | 1422 rpm |
| Nominal overspeed | 1643 rpm | 1597 rpm |
| Worst dip | 1316 rpm | 1384 rpm |
| Worst overspeed | 1696 rpm | 1642 rpm |
| Worst start-up peak | 1689 rpm | 1558 rpm |

- Smallest margin: 8 rpm (overspeed, worst corner).
- Trade-off: Kp is 3× larger, so sensor noise reaches the fuel 3× more strongly.





