# Logbook – Engine Speed Control Project

## 2026-12-20
**Done**
- Set up the MATLAB project with Git and a GitHub repository.
- Created the folder structure: requirements, models, scripts, controller_c, tests, results, docs.

## 2026-12-21
**Done**
- Decided on the project goal: speed control of a diesel generator set (1500 rpm = 50 Hz with a 4-pole generator).
- Drafted 5 requirements (no load, start-up, load added, load removed, fuel limits).
- Based the transient limits on ISO 8528-5 class G2 (max. -10 % speed dip, recovery within 5 s into a ±2 % band). Values I chose myself are marked as my own choice in the rationale.

**Learned**
- A good requirement is measurable, testable, covers one thing only, says *what* and not *how*, and has an ID.
- When the load is removed, the fuel is still set for the old load, so engine torque > friction and the speed rises (overspeed risk).

## 2026-12-22
**Done – Requirements**
- Entered REQ-01 to REQ-05 in the Requirements Editor (Description + Rationale for each).

**Done – Engine model (Step 2)**
- Wrote the engine model on paper: system boundary, 2 equations, parameter table, assumptions.
  - Eq. 1 (fuel → torque): τ·dTe/dt = Tmax·u − Te
  - Eq. 2 (torque → speed): J·dω/dt = Te − T_load − b·ω
- Hand calculation of steady-state fuel: 0.0785 (no load), 0.5785 (500 Nm load).

**Done – MATLAB script (Step 3)**
- Created `engine_params.m` (all parameters in one file) and `sim_open_loop_euler.m` (Euler method, dt = 1 ms).
- Verified the Euler simulation against hand calculations:
  - Speed at 60 s: ____ rpm (expected ~1496)
  - Time to 63 %: ____ s (expected ~10 s = J/b)
  - Stall after 200 Nm load: ____ s (expected ~65 s)
- Compared Euler with ode45 (`compare_euler_ode45.m`): max. difference 2.77 rpm at t = 60.02 s, right after the sudden load step. ode45 stall time: 64.97 s.

**Done – Transfer function (Step 4)**
- Derived with the Laplace transform:
  - Fuel → speed: G(s) = Tmax / ((τs + 1)(Js + b)) = 1000 / (0.5s² + 5.05s + 0.5)
  - Load → speed: Gd(s) = −1 / (Js + b)
- DC gain fuel → speed: 2000 rad/s per unit fuel (matches hand calculation: 2000 × 0.0785 = 157 rad/s = 1500 rpm).
- DC gain load → speed: −2 rad/s per Nm (≈ −19 rpm per Nm without control).
- Poles: −10 (torque delay, 0.1 s) and −0.1 (speed, 10 s). Both negative → stable.
- Transfer function vs Euler: max. difference 0.05 rpm before the stall.

**Done – State-space (Step 5)**
- States x = [Te; ω], inputs [u; T_load], output ω.
  - A = [−1/τ 0; 1/J −b/J] = [−10 0; 0.2 −0.1]
  - B = [Tmax/τ 0; 0 −1/J] = [10000 0; 0 −0.2], C = [0 1], D = [0 0]
- Eigenvalues of A: −0.1 and −10 (= poles of G).
- State-space vs transfer function: 2.5 × 10⁻⁹ rpm (identical, only rounding).
- Converted back with tf(): same system, written with a leading 1 in the denominator (2000 / (s² + 10.1s + 1)).
- Saved figure: `results/open_loop_model_comparison.png`.

**Learned**
- Euler method: new value = old value + rate of change × dt. ode45 adapts its step size and controls its own error.
- ode45 assumes smooth equations, so a sudden jump (load step) needs extra steps → largest error there.
- First-order system: time constant T = J/b = 10 s. Each T closes 63 % of the remaining gap; after 5T the speed is at 99 %.
- The fuel at no load is only about 8 % of the fuel needed with 500 Nm load, so the controller must change the fuel a lot and fast.
- Laplace transform: d/dt becomes s, so differential equations become algebra.
- Poles show stability and speed without simulating. The pole closest to zero (−0.1) is the slowest and dominates the response.
- The poles of a transfer function are the eigenvalues of the state-space matrix A.
- Transfer function and state-space are linear: after the stall they continue to impossible negative speeds (Euler stops at 0). They are only valid while the engine is running.

## 2026-12-26
**Done – Simulink model (Step 6)**
- Built `models/engine_open_loop.slx`:
  - `Engine` subsystem with one Integrator per state (Te and ω). The speed Integrator has a lower limit of 0 (no negative speed).
  - Top level: Constant `fuel` (b·w_ref/Tmax), Step `load` (200 Nm at 60 s), gain rad/s → rpm, scopes for speed and torque.
  - Parameters are loaded automatically: `engine_params.m` as project startup file and in the model's InitFcn.
  - Signal `rpm` is logged, so scripts can read it with `sim()`.
- Simulink vs Euler (`compare_simulink.m`): max. difference 0.07 rpm. Smaller than ode45 (2.77 rpm) because Simulink's zero-crossing detection finds the load step exactly.
- Torque scope: Te stays at 78.5 Nm after the load step. The load does not reduce engine torque, it only brakes the speed – that is why the engine stalls without a controller.
- Saved figure: `results/simulink_vs_euler.png`.

**Done – Open-loop analysis (Step 7)**
- `open_loop_analysis.m` with `stepinfo` and `Simulink.SimulationInput`:
  - Start-up with fixed fuel: rise time 22.0 s, settling time (2 %) 39.2 s, overshoot 0 %.
  - Maximum load before stall with fixed fuel: 78.5 Nm.
  - Load removal (fuel set for 500 Nm, load removed at 60 s): speed rises to 9756 rpm by 80 s and is still rising.
- Saved figures: `results/open_loop_speed_vs_load.png`, `results/open_loop_load_removal.png`.

| Requirement | Limit | Open-loop result | Pass? |
|---|---|---|---|
| REQ-01 steady speed | 1500 ± 15 rpm | Only up to 0.8 Nm of load | No |
| REQ-02 start-up | settled within 15 s | 39.2 s | No |
| REQ-03 load added | ≥ 1350 rpm with 500 Nm | stalls above 78.5 Nm | No |
| REQ-04 load removed | ≤ 1650 rpm | 9756 rpm | No |
| REQ-05 fuel limits | 0–100 % | fixed value | Yes (trivially) |

**Conclusion:** Without control, the engine fails 4 of 5 requirements. A controller must adjust the fuel automatically, about 2.6× faster than the engine's natural response (15 s instead of 39 s), and keep the speed dip below 150 rpm.

**Learned**
- One Integrator per state: the Simulink diagram can be read like the equations.
- Rise time = T·ln 9 ≈ 2.2·T, settling time (2 %) ≈ 4·T. A first-order system never overshoots.
- `Simulink.SimulationInput` changes block settings for one run without editing the model.

## Model verification summary

| Check | Result |
|---|---|
| Hand calculation vs Euler | Fuel, final speed, 63 % time and stall time match |
| Euler vs ode45 | Within 2.77 rpm (0.2 %), largest at the sudden load step |
| Euler vs transfer function | Within 0.05 rpm before the stall |
| Transfer function vs state-space | 2.5 × 10⁻⁹ rpm (identical) |
| Simulink vs Euler | Within 0.07 rpm |



