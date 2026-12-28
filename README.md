# Engine Speed Control: Model-Based Design and Requirements-Based Testing

This project develops a speed controller for a diesel generator set using model-based design in MATLAB and Simulink. The engine must hold a constant speed of 1500 rpm, which corresponds to a grid frequency of 50 Hz for a 4-pole generator, while the electrical load changes. The work covers the physical model, its analysis in the time and frequency domain, parameter identification, the design of a digital PI controller, a safety function in Stateflow, robustness analysis, and automated, requirements-based verification with Simulink Test and Requirements Toolbox.

**Software:** MATLAB R2023b, Simulink, Stateflow, Control System Toolbox, Simulink Test, Requirements Toolbox

All engine parameters are synthetic but physically plausible. All results are obtained from simulation.

---

## Contents

1. [Requirements](#1-requirements)
2. [Mathematical model](#2-mathematical-model)
3. [Transfer function and state-space representation](#3-transfer-function-and-state-space-representation)
4. [Model verification](#4-model-verification)
5. [Open-loop analysis](#5-open-loop-analysis)
6. [Parameter identification](#6-parameter-identification)
7. [Controller design](#7-controller-design)
8. [Disturbance analysis](#8-disturbance-analysis)
9. [Safety function](#9-safety-function)
10. [Robustness analysis](#10-robustness-analysis)
11. [Automated testing and traceability](#11-automated-testing-and-traceability)
12. [Results](#12-results)
13. [Repository structure and usage](#13-repository-structure-and-usage)
14. [Limitations and further work](#14-limitations-and-further-work)

---

## 1. Requirements

The requirements are defined before the design and are managed in Requirements Toolbox. Each requirement has an ID, a description and a rationale. The transient limits for load changes follow ISO 8528-5, performance class G2 (maximum frequency deviation of 10 % for a sudden load change, recovery within 5 s into a ±2 % band). Limits without a direct counterpart in the standard are design choices and are marked as such in the rationale.

| ID | Requirement |
|---|---|
| REQ-01 | With no load, the speed shall settle within 1500 ± 15 rpm (±1 %). |
| REQ-02 | At start-up, the speed shall not exceed 1575 rpm (+5 %) and shall be within ±30 rpm of 1500 rpm after 15 s. |
| REQ-03 | After a sudden load of 500 Nm, the speed shall not fall below 1350 rpm (−10 %) and shall return to within ±2 % in 5 s. |
| REQ-04 | After the full load is suddenly removed, the speed shall not exceed 1650 rpm (+10 %) and shall return to within ±2 % in 5 s. |
| REQ-05 | The fuel command shall always stay between 0 and 1 (0–100 %). |
| REQ-06 | While the engine is running, if the measured speed is below 10 % of the target speed for more than 0.1 s, the fuel command shall be set to 0 within 0.2 s, and the controller shall remain in the fault state. |
| REQ-07 | REQ-01 to REQ-05 shall be met when the inertia J, the friction coefficient b, the torque delay τ and the maximum torque Tmax each vary by ±20 %, including all combinations. |

REQ-06 and REQ-07 were added during the project as a result of the disturbance and robustness analyses (sections 8 and 10).

---

## 2. Mathematical model

### System boundary

| Signal | Type | Description |
|---|---|---|
| u | Control input | Fuel command, 0–1 |
| T_load | Disturbance | Load torque of the generator [Nm] |
| ω | Output | Engine speed [rad/s] |

### Equations

The model is a mean-value model: it describes the average torque over many combustion cycles rather than individual combustion events.

**Fuel to torque.** The torque does not follow the fuel command instantly, because fuel injection, combustion and the turbocharger introduce a delay. This is modelled as a first-order lag:

```
τ · dTe/dt = Tmax · u − Te
```

Tmax · u is the torque the engine produces in steady state for a given fuel command. The actual torque Te approaches this value with the time constant τ.

**Torque to speed.** The speed follows from the torque balance on the rotating mass:

```
J · dω/dt = Te − T_load − b · ω
```

The engine torque accelerates the shaft; the load torque and the speed-proportional friction b · ω decelerate it. In steady state (dω/dt = 0), engine torque equals load torque plus friction.

### Parameters

| Symbol | Meaning | Value | Unit |
|---|---|---|---|
| Tmax | Torque at full fuel | 1000 | Nm |
| τ | Torque delay | 0.1 | s |
| J | Inertia of engine, flywheel and generator | 5 | kg·m² |
| b | Friction coefficient | 0.5 | Nm·s/rad |
| ω_ref | Target speed (1500 rpm) | 157.08 | rad/s |

### Assumptions

1. Mean torque only; individual combustion strokes are not modelled.
2. Torque depends only on the fuel command, not on speed or temperature.
3. Friction is linear in speed.
4. Speed cannot become negative (limit on the speed integrator).

### Steady-state fuel demand

Setting both derivatives to zero gives the fuel needed to hold 1500 rpm:

- No load: u = b · ω_ref / Tmax = 0.5 · 157.08 / 1000 = **0.0785**
- 500 Nm load: u = (500 + b · ω_ref) / Tmax = **0.5785**

The fuel demand changes by a factor of more than seven between no load and 500 Nm, which shows how strongly the controller must act during a load change.

---

## 3. Transfer function and state-space representation

### Transfer functions

With zero initial conditions, the Laplace transform replaces d/dt with s:

```
τ s Te(s) = Tmax U(s) − Te(s)          →   Te(s) = Tmax / (τ s + 1) · U(s)
J s Ω(s)  = Te(s) − T_load(s) − b Ω(s) →   Ω(s)  = (Te(s) − T_load(s)) / (J s + b)
```

Combining both gives one transfer function per input:

| Path | Transfer function | DC gain |
|---|---|---|
| Fuel → speed | G(s) = Tmax / ((τ s + 1)(J s + b)) = 1000 / (0.5 s² + 5.05 s + 0.5) | Tmax / b = 2000 rad/s per unit fuel |
| Load → speed | Gd(s) = −1 / (J s + b) | −1 / b = −2 rad/s per Nm |

**Poles:** s = −1/τ = −10 and s = −b/J = −0.1. Both are negative, so the open-loop system is stable. The pole at −0.1 (time constant J/b = 10 s) is closest to the imaginary axis and dominates the response.

**DC gain of the disturbance path:** without control, every additional Newton metre of load reduces the steady-state speed by 2 rad/s (about 19 rpm).

### State-space model

With the state vector x = [Te; ω] and the input vector [u; T_load]:

```
dx/dt = A x + B [u; T_load]
ω     = C x + D [u; T_load]

A = [ −1/τ    0   ]  = [ −10    0   ]
    [  1/J  −b/J  ]    [  0.2  −0.1 ]

B = [ Tmax/τ    0   ]  = [ 10000    0   ]
    [   0     −1/J  ]    [   0    −0.2  ]

C = [0  1],   D = [0  0]
```

The eigenvalues of A are −10 and −0.1, identical to the poles of G(s). Because A is lower triangular, they can be read directly from its diagonal.

---

## 4. Model verification

The model is implemented in five independent ways. Agreement between them verifies the implementation.

| Comparison | Maximum difference | Remark |
|---|---|---|
| Hand calculation vs Euler method (dt = 1 ms) | – | Final speed, time constant and stall time agree |
| Euler vs ode45 | 2.77 rpm | Occurs 20 ms after the sudden load step; ode45 assumes smooth equations |
| Euler vs transfer function (lsim) | 0.05 rpm | Before the engine stalls |
| Transfer function vs state-space | 2.5 × 10⁻⁹ rpm | Same equations, numerical rounding only |
| Simulink vs Euler | 0.07 rpm | Zero-crossing detection resolves the load step exactly |

The linear models (transfer function, state-space) do not contain the limit ω ≥ 0. After the engine stalls, they continue to negative speeds, while the Euler and Simulink models stop at zero. The linear models are therefore valid only while the engine is running.

![Model comparison](results/open_loop_model_comparison.png)

---

## 5. Open-loop analysis

With a constant fuel command of 0.0785, the engine behaves as follows:

| Quantity | Result | Theory |
|---|---|---|
| Rise time (10–90 %) | 22.0 s | T · ln 9 ≈ 2.2 · T with T = J/b = 10 s |
| Settling time (2 %) | 39.2 s | ≈ 4 · T |
| Overshoot | 0 % | A first-order dominant response does not overshoot |
| Maximum load before stall | 78.5 Nm | Steady-state speed becomes zero when T_load = Tmax · u |
| Speed after removing 500 Nm (fuel set for 500 Nm) | 9756 rpm at 80 s, still rising | Steady state would be Tmax · u / b ≈ 11,000 rpm |

Without control, the engine fails REQ-01 to REQ-04. A controller is required that adjusts the fuel automatically and reacts considerably faster than the natural time constant of 10 s.

![Open loop: load removal](results/open_loop_load_removal.png)

---

## 6. Parameter identification

In practice, inertia and friction are not known exactly and must be estimated from measurements. The identification is performed as grey-box, output-error estimation: the model structure is known from physics, and only J and b are estimated.

**Method.** A fuel step to 10 % is applied for 60 s, and the speed is sampled every 0.1 s. The parameters are found by minimising the sum of squared errors between measured and simulated speed:

```
V(J, b) = Σ ( ω_measured(t_k) − ω_model(t_k; J, b) )²
```

The minimisation uses the Nelder-Mead simplex method (`fminsearch`), which requires no gradients. Physically impossible values (J ≤ 0 or b ≤ 0) are rejected by assigning an infinite cost.

**Data.** The measurements are generated with the true parameters plus Gaussian sensor noise. This tests the method under known conditions.

| Sensor noise (std) | Error in J | Error in b |
|---|---|---|
| 0 rpm | 0.00 % | 0.00 % |
| 10 rpm | −0.03 % | −0.06 % |
| 50 rpm | −0.59 % | 0.28 % |
| 200 rpm | 2.11 % | −0.42 % |

The friction coefficient b determines the final speed, which is covered by many samples, so it is estimated very accurately. The inertia J determines how fast the speed rises; this information lies mainly in the first 10–20 s, so J is more sensitive to noise. Because the data come from the same model structure, the accuracy is optimistic; identification on a real engine must be validated on a second, independent test.

![Identification](results/identification_fit.png)

---

## 7. Controller design

The controller is developed in steps, each step addressing a weakness of the previous one.

### 7.1 Proportional control

A P controller sets the fuel proportional to the speed error: u = Kp · (ω_ref − ω). In steady state, the torque balance gives

```
ω = (Tmax · Kp · ω_ref − T_load) / (Tmax · Kp + b)
```

The speed always settles below the target, because fuel is only delivered when there is an error.

| | Kp = 0.02 | Kp = 0.1 |
|---|---|---|
| Speed, no load | 1463 rpm | 1492 rpm |
| Speed, 500 Nm | 1230 rpm | 1445 rpm |
| Start-up peak | small overshoot | ~1930 rpm |
| Peak fuel demand | 314 % | 1570 % and −450 % |

A larger Kp reduces the error but reduces damping. The closed-loop characteristic equation (τs + 1)(Js + b) + Tmax · Kp = 0 gives a damping ratio of about 0.79 for Kp = 0.02 and about 0.36 for Kp = 0.1. In addition, the fuel demands exceed the physical range.

### 7.2 Proportional-integral control

The integral part accumulates the error over time:

```
u(t) = Kp · e(t) + Ki · ∫ e dt
```

The integral changes as long as any error remains, so in steady state the error is exactly zero. The integral term supplies the fuel required by the load. With Kp = Ki = 0.02, the speed returns to exactly 1500 rpm with and without load.

### 7.3 Output limits and anti-windup

The fuel command is limited to 0–1 (REQ-05). When the output is saturated, the integrator continues to accumulate error that cannot act on the plant (integrator windup). When the speed reaches the target, the stored integral causes a large overshoot.

| | No limits | Limits, no anti-windup | Limits with clamping |
|---|---|---|---|
| Start-up peak | ~1790 rpm | ~2100 rpm, then undershoot to 1250 rpm | ~1545 rpm |
| Settling | ~5 s | ~10 s | ~3 s |
| Fuel range | −0.1 to 3.15 | 0 to 1 | 0 to 1 |

Clamping stops the integration while the output is saturated and the error would drive it further into saturation.

### 7.4 Discrete-time implementation

A control unit computes the control law at fixed intervals. The controller is discretised with the Forward Euler method and a sample time Ts = 20 ms:

```
e[k]   = ω_ref − ω_meas[k]
v[k]   = Kp · e[k] + I[k]
u[k]   = min(max(v[k], 0), 1)
I[k+1] = I[k] + Ki · Ts · e[k]     (only if not driving further into saturation)
```

At 1500 rpm one revolution takes 40 ms, so 20 ms corresponds to two updates per revolution. The sample time is well below the fastest plant time constant (τ = 100 ms), and the response is practically identical to the continuous controller. With Ts = 200 ms, the controller acts on outdated information, which behaves like an additional delay: the load dip deepens from 1285 to 1210 rpm and the response oscillates.

### 7.5 First tuning

A sweep over 25 combinations of Kp and Ki, each simulated for a load increase and a load removal, shows a conflict between the requirements: a stronger controller reduces the load dip and overspeed (REQ-03, REQ-04) but increases the start-up overshoot (REQ-02). Only Kp = 0.04–0.05 satisfies all requirements. The pair Kp = 0.04, Ki = 0.06 was selected for the best balance of margins.

| Requirement | Result (Kp 0.04, Ki 0.06) |
|---|---|
| REQ-02 start-up peak | 1564 rpm (limit 1575) |
| REQ-03 load dip | 1361 rpm (limit 1350), recovery 0.68 s |
| REQ-04 overspeed | 1643 rpm (limit 1650), recovery 1.28 s |

All margins are below 1 % of the target speed, which motivates the robustness analysis in section 10.

### 7.6 Final design: soft start and robust tuning

The robustness analysis (section 10) showed that the first tuning fails for parameter variations. The start-up overshoot is the main constraint on Kp. It is removed by ramping the target speed from 0 to 1500 rpm over T_ramp = 3 s:

```
ω_target(t) = min(ω_ref · t / T_ramp, ω_ref)
```

With the start-up no longer limiting the gains, the controller can be made stronger. The final parameters are:

| Parameter | Value |
|---|---|
| Kp | 0.12 |
| Ki | 0.10 |
| Sample time | 20 ms |
| Output limits | 0 to 1, clamping anti-windup |
| Soft start | 3 s ramp |

---

## 8. Disturbance analysis

A sensor model is placed between the engine and the controller: ω_meas = ω · sensor_ok + noise. The controller sees only ω_meas; the logged speed remains the true speed. The following results were obtained with the first tuning (Kp = 0.04, Ki = 0.06).

### Load steps of different size

| Load added | Minimum speed | Load removed | Maximum speed |
|---|---|---|---|
| 100 Nm | 1472 rpm | 100 Nm | 1528 rpm |
| 250 Nm | 1431 rpm | 250 Nm | 1570 rpm |
| 500 Nm | 1361 rpm | 500 Nm | 1643 rpm |
| 750 Nm | 1289 rpm | 750 Nm | 1718 rpm |
| 950 Nm | 987 rpm, no recovery | – | – |

The deviation grows approximately linearly with the load (about 0.28 rpm per Nm). A load of 950 Nm exceeds the engine's capacity: at 1500 rpm the engine must deliver 950 + b · ω_ref = 1028.5 Nm, but can produce at most 1000 Nm. The maximum load at 1500 rpm is Tmax − b · ω_ref ≈ 921 Nm. This is a physical limit that no controller can overcome.

### Sensor noise

| Noise (std) | Speed ripple | Fuel ripple |
|---|---|---|
| 1 rad/s (≈ 10 rpm) | 3.0 rpm | 0.042 |
| 5 rad/s (≈ 48 rpm) | 14.5 rpm | 0.120, fuel reaches its limits |

The inertia of the engine filters the noise, so the true speed varies much less than the measurement. The proportional term, however, passes the noise directly to the fuel command: Δu ≈ Kp · noise = 0.04 · 1 = 0.04. With the final gain Kp = 0.12, this effect is three times larger.

### Sensor failure

If the speed sensor fails and reads zero, the controller sees a large error and commands full fuel. Without protection, the true speed reaches 6558 rpm within 10 s and continues to rise. This result led to REQ-06.

---

## 9. Safety function

A Stateflow chart monitors the plausibility of the measured speed. It runs at the controller sample time of 20 ms.

```
          [ω_meas > 0.5 · ω_ref]                 [duration(ω_meas < 0.1 · ω_ref) > 0.1 s]
Starting ─────────────────────────► Running ─────────────────────────────────────────► Fault
fault = 0                           fault = 0                                          fault = 1
```

- **Starting:** at start-up the speed is legitimately low, so the check is inactive.
- **Running:** the check is armed once the measured speed exceeds 50 % of the target.
- **Fault:** a running engine cannot drop below 10 % of its target speed within 0.1 s, so such a measurement indicates a sensor fault. The state is latched.

A switch after the controller sets the fuel command to zero when fault = 1.

| Test | Result |
|---|---|
| Sensor fails at 30 s | Fuel cut after 120 ms, engine coasts to a stop, no overspeed |
| 950 Nm overload (speed falls to ~990 rpm) | No fault |
| Sensor noise 5 rad/s | No fault |

The lowest speed in normal operation (1289 rpm at 750 Nm) lies far above the threshold of 150 rpm, so the check does not interfere with normal operation. The function is a plausibility check; a production engine additionally uses independent overspeed protection.

![Safety function](results/safety_sensor_failure.png)

---

## 10. Robustness analysis

A real engine deviates from its model because of wear, temperature and manufacturing tolerances. The four parameters J, b, τ and Tmax are therefore varied by ±20 %:

- 8 cases with one parameter changed at a time
- 16 corner cases with all combinations of −20 % and +20 %
- the nominal case

Each case is simulated for a load increase and a load removal and checked against REQ-01 to REQ-05.

| | First tuning (Kp 0.04, Ki 0.06) | Final design (Kp 0.12, Ki 0.10, soft start) |
|---|---|---|
| Cases passing | 8 of 25 | 25 of 25 |
| Worst start-up peak | 1689 rpm | 1558 rpm |
| Worst load dip | 1316 rpm | 1384 rpm |
| Worst overspeed | 1696 rpm | 1642 rpm |

With the first tuning, the failures fall into two groups. A larger Tmax, smaller J or larger τ increases the effective loop gain or delay and violates the start-up limit (REQ-02). A smaller Tmax or smaller J weakens the controller's authority and violates the load limits (REQ-03, REQ-04). The soft start removes the first group, which allows higher gains that eliminate the second. The smallest remaining margin is 8 rpm (overspeed in the worst corner case).

---

## 11. Automated testing and traceability

### Test design

The tests are implemented in Simulink Test (`tests/engine_tests.mldatx`). Each test case simulates `engine_closed_loop` with a defined scenario and evaluates the logged signals with custom criteria. Every check carries the ID of the requirement it verifies, so a failure identifies the violated requirement directly.

| Test case | Scenario | Verifies |
|---|---|---|
| TC-01 | Start-up, 500 Nm load added at 20 s | REQ-01, REQ-02, REQ-03, REQ-05 |
| TC-02 | 500 Nm load removed at 20 s | REQ-04, REQ-05 |
| TC-03 | Speed sensor fails at 30 s | REQ-06 |
| TC-04 | 950 Nm overload; sensor noise 5 rad/s (2 iterations) | REQ-06 (no false alarm) |
| TC-05a | Load added, ±20 % parameter variation (24 iterations) | REQ-07 |
| TC-05b | Load removed, ±20 % parameter variation (24 iterations) | REQ-07 |

**Result: 53 of 53 runs pass.**

### Test quality measures

- **Setup checks.** Each test first verifies its own scenario, for example that the logged load torque really steps from 500 Nm to 0. A wrong scenario would otherwise produce a test that passes without testing anything. This check detected an error during development, where the load values of TC-02 had been swapped.
- **Fault injection.** A deliberately tightened limit (1450 rpm instead of 1350 rpm for REQ-03) makes TC-01 fail with the message for REQ-03, which demonstrates that the test can detect a violation.
- **Parameter handling.** Parameters are loaded when the model is opened (PreLoadFcn), not before every simulation (InitFcn). Reloading parameters before every run would silently overwrite the values set by the test cases.

### Traceability

Requirements Toolbox links each requirement to the model blocks that implement it and to the test cases that verify it. The Requirements Editor shows all seven requirements as implemented and verified.

| Requirement | Implemented in | Verified by |
|---|---|---|
| REQ-01, REQ-03, REQ-04 | PI controller | TC-01, TC-02 |
| REQ-02 | Soft-start ramp | TC-01 |
| REQ-05 | PI controller (output limits, anti-windup) | TC-01, TC-02 |
| REQ-06 | Stateflow safety monitor, fuel switch | TC-03, TC-04 |
| REQ-07 | PI controller gains, soft-start ramp | TC-05a, TC-05b |

![Traceability matrix](results/traceability_matrix.png)

---

## 12. Results

Final design (Kp = 0.12, Ki = 0.10, Ts = 20 ms, soft start 3 s), nominal engine:

| ID | Limit | Result | Verified by |
|---|---|---|---|
| REQ-01 | 1500 ± 15 rpm | 1500 rpm | TC-01 |
| REQ-02 | ≤ 1575 rpm, settled within 15 s | 1543 rpm | TC-01 |
| REQ-03 | ≥ 1350 rpm, recovery within 5 s | 1422 rpm | TC-01 |
| REQ-04 | ≤ 1650 rpm, recovery within 5 s | 1597 rpm | TC-02 |
| REQ-05 | Fuel 0–1 | 0–1 | TC-01, TC-02 |
| REQ-06 | Fuel cut within 0.2 s, latched | Passed, no false alarms | TC-03, TC-04 |
| REQ-07 | REQ-01 to 05 with ±20 % parameters | 25 of 25 cases | TC-05a, TC-05b |

---

## 13. Repository structure and usage

| Folder | Content |
|---|---|
| `models/` | `engine_open_loop.slx` (plant only), `engine_closed_loop.slx` (plant, sensor, controller, safety monitor) |
| `scripts/` | Parameter files, analysis, identification, tuning, disturbance and robustness scripts |
| `requirements/` | Requirement set `engine_requirements.slreqx` |
| `tests/` | Simulink Test file and requirement links |
| `results/` | Figures, tables and test report |

**Parameter files** (loaded automatically when the project opens):

| File | Content |
|---|---|
| `engine_params.m` | Tmax, τ, J, b, ω_ref |
| `controller_params.m` | Kp, Ki, sample time, ramp time |
| `sensor_params.m` | Sensor noise and failure time (off by default) |
| `scenario_params.m` | Default load step (0 → 500 Nm at 20 s) |

**Usage**

1. Open `Engine_sc.prj` in MATLAB R2023b.
2. Open `models/engine_closed_loop.slx` and run the simulation.
3. Open `tests/engine_tests.mldatx` in the Test Manager (`sltest.testmanager.view`) and run all tests.

---

## 14. Limitations and further work

**Limitations**

- The parameters are synthetic; the model has not been validated against a real engine.
- The parameter identification uses simulated data from the same model structure.
- The mean-value model omits individual combustion events, temperature effects and turbocharger dynamics.
- The maximum load at 1500 rpm is about 921 Nm; the load requirements are specified for 500 Nm.
- The final gains pass three times more sensor noise to the fuel command than the first tuning.

**Further work**

- Low-pass filter on the measured speed to reduce fuel ripple.
- Implementation of the controller in C and verification with the same test cases (software-in-the-loop).
- Hardware-in-the-loop test with the controller running on an STM32 microcontroller.

