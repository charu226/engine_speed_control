# Engine Speed Control with MATLAB and Simulink

This project designs and tests a speed controller for a diesel engine that drives an electrical generator. The engine must turn at a constant 1500 rpm, because a 4-pole generator then produces the 50 Hz used in the European power grid. When electrical devices are switched on or off, the load on the engine changes, and the controller must keep the speed steady by adjusting the fuel.

The project covers the full model-based design process: the engine model, its analysis, a digital controller, a safety function, and automated tests that check every requirement.

**Software:** MATLAB R2023b, Simulink, Stateflow, Control System Toolbox, Simulink Test, Requirements Toolbox

**Note:** the engine values are invented but realistic, and all results come from simulation. The generator is only included as part of the rotating mass and as the load on the engine; its electrical behaviour is not modelled.

---

## Contents

1. [Requirements](#1-requirements)
2. [Engine model](#2-engine-model)
3. [Transfer function and state-space](#3-transfer-function-and-state-space)
4. [Checking the model](#4-checking-the-model)
5. [The engine without a controller](#5-the-engine-without-a-controller)
6. [Estimating unknown engine values](#6-estimating-unknown-engine-values)
7. [Controller design](#7-controller-design)
8. [Disturbance tests](#8-disturbance-tests)
9. [Safety function](#9-safety-function)
10. [Robustness tests](#10-robustness-tests)
11. [Automated testing and traceability](#11-automated-testing-and-traceability)
12. [Results](#12-results)
13. [Files](#13-files)
14. [Limitations and next steps](#14-limitations-and-next-steps)

---

## 1. Requirements

The requirements were written first, so that every later result can be checked against them. They are stored in Requirements Toolbox, each with an ID, a description and a reason. The limits for sudden load changes come from the generator standard ISO 8528-5 (class G2). Other limits are my own choices.

| ID | The system shall... |
|---|---|
| REQ-01 | hold 1500 ± 15 rpm when running without load. |
| REQ-02 | not go above 1575 rpm at start-up, and be within ±30 rpm of 1500 rpm after 15 s. |
| REQ-03 | stay above 1350 rpm when a 500 Nm load is suddenly added, and recover within 5 s. |
| REQ-04 | stay below 1650 rpm when the 500 Nm load is suddenly removed, and recover within 5 s. |
| REQ-05 | keep the fuel command between 0 and 1 (0–100 %). |
| REQ-06 | cut the fuel within 0.2 s if the speed sensor reading drops below 10 % of the target for more than 0.1 s while the engine is running. |
| REQ-07 | meet REQ-01 to REQ-05 even if four engine values are up to 20 % different from the model. |

REQ-06 and REQ-07 were added later, after the tests in sections 8 and 10 showed they were needed.

---

## 2. Engine model

### Inputs and output

| Signal | Meaning |
|---|---|
| u | Fuel command, from 0 (no fuel) to 1 (full fuel) – set by the controller |
| T_load | Load torque from the generator [Nm] – a disturbance the controller cannot set |
| ω | Engine speed [rad/s] – what we measure and want to control |

### Equations

The model uses the average torque of the engine, not the individual combustion strokes.

**1. Fuel creates torque, with a small delay.** Injection, combustion and the turbocharger need time, so the torque does not jump at once:

```
τ · dTe/dt = Tmax · u − Te
```

Tmax · u is the torque the engine "wants" to make for this fuel. The real torque Te moves towards it; the delay τ decides how quickly.

**2. Torque changes the speed.** This is a torque balance on the rotating parts:

```
J · dω/dt = Te − T_load − b · ω
```

The engine torque speeds the shaft up. The load torque and friction (b · ω, which grows with speed) slow it down. If they are equal, the speed stays constant.

### Values

| Symbol | Meaning | Value |
|---|---|---|
| Tmax | Torque at full fuel | 1000 Nm |
| τ | Torque delay | 0.1 s |
| J | Inertia (how hard it is to change the speed) | 5 kg·m² |
| b | Friction coefficient | 0.5 Nm·s/rad |
| ω_ref | Target speed (1500 rpm) | 157.08 rad/s |

### Assumptions

1. Only the average torque is modelled.
2. The torque depends only on the fuel, not on speed or temperature.
3. Friction increases linearly with speed.
4. The speed cannot be negative.
5. The generator is included only in the inertia J and the load torque.

### How much fuel is needed?

When nothing changes (both derivatives are zero), the equations give the fuel needed for 1500 rpm:

- Without load: u = b · ω_ref / Tmax = **0.0785** (about 8 %)
- With 500 Nm: u = (500 + b · ω_ref) / Tmax = **0.5785** (about 58 %)

So when a 500 Nm load arrives, the controller has to raise the fuel more than seven times.

---

## 3. Transfer function and state-space

These are two other ways of writing the same equations. They are useful because they show important properties without running a simulation.

### Transfer function

The Laplace transform turns each derivative d/dt into a multiplication by s, so the differential equations become normal algebra. The result describes how the speed reacts to each input:

| From → to | Transfer function | Final value of the response |
|---|---|---|
| Fuel → speed | G(s) = Tmax / ((τs + 1)(Js + b)) | 2000 rad/s per unit of fuel |
| Load → speed | Gd(s) = −1 / (Js + b) | −2 rad/s per Nm |

The second line means: without a controller, every extra 1 Nm of load lowers the speed by about 19 rpm.

**Poles** are the values of s where the denominator becomes zero. Here they are −10 and −0.1. Both are negative, so the engine is stable on its own. The pole at −0.1 belongs to the slow part (J/b = 10 s), and this slow part decides how fast the speed reacts.

### State-space

The **states** are the quantities that have a derivative: the torque Te and the speed ω. The equations are written as matrices:

```
A = [ −10    0   ]      B = [ 10000    0   ]      C = [0  1]
    [ 0.2  −0.1 ]           [   0    −0.2  ]
```

The eigenvalues of A are −10 and −0.1 – the same as the poles of the transfer function.

---

## 4. Checking the model

The model was built in five different ways. If they all give the same result, the model is implemented correctly.

| Comparison | Largest difference |
|---|---|
| Hand calculation vs MATLAB script | Final speed, reaction time and stall time agree |
| Simple step-by-step method (Euler) vs MATLAB's ode45 solver | 2.77 rpm, right after the sudden load change |
| Euler vs transfer function | 0.05 rpm |
| Transfer function vs state-space | 0.0000000025 rpm (identical) |
| Simulink vs Euler | 0.07 rpm |

The transfer function and state-space models only work while the engine runs. If the engine stalls, they continue to "negative speeds", which is impossible. The script and Simulink models stop at zero.

![Model comparison](results/open_loop_model_comparison.png)

---

## 5. The engine without a controller

With the fuel fixed at 0.0785:

| What | Result |
|---|---|
| Time to reach 90 % of the speed | 22 s |
| Time to settle within 2 % | 39 s |
| Largest load before the engine stalls | 78.5 Nm |
| Speed when a 500 Nm load is removed (fuel set for 500 Nm) | 9756 rpm after 20 s, still rising |

Without a controller, the engine fails REQ-01 to REQ-04. It needs a controller that adjusts the fuel automatically and reacts much faster than 10 s.

![Without a controller: load removed](results/open_loop_load_removal.png)

---

## 6. Estimating unknown engine values

On a real engine, the inertia J and friction b are not known exactly. They have to be estimated from a measurement.

**Method:** a fuel step to 10 % is applied, and the speed is recorded for 60 s. MATLAB's `fminsearch` then tries different values of J and b until the simulated speed matches the measured speed as closely as possible (smallest sum of squared differences).

Because there is no real engine, the "measurement" was simulated with the true values plus random sensor noise. This shows whether the method finds the right values.

| Sensor noise | Error in J | Error in b |
|---|---|---|
| 0 rpm | 0.00 % | 0.00 % |
| 10 rpm | −0.03 % | −0.06 % |
| 50 rpm | −0.59 % | 0.28 % |
| 200 rpm | 2.11 % | −0.42 % |

b is estimated more accurately, because it decides the final speed, which is measured for a long time. J decides how fast the speed rises, which only happens in the first seconds. Because the data came from the same model, these results are better than they would be on a real engine.

![Estimation](results/identification_fit.png)

---

## 7. Controller design

The controller was built step by step. Each step fixes a problem of the step before.

### 7.1 P controller

The **P controller** (proportional) gives fuel in proportion to the speed error: u = Kp · (target − speed).

Problem: fuel only flows when there is an error, so the speed always stays a little below the target.

| | Kp = 0.02 | Kp = 0.1 |
|---|---|---|
| Speed without load | 1463 rpm | 1492 rpm |
| Speed with 500 Nm | 1230 rpm | 1445 rpm |
| Highest fuel requested | 314 % | 1570 % |

A larger Kp makes the error smaller, but the speed swings more and the controller asks for impossible amounts of fuel.

### 7.2 PI controller

The **PI controller** adds an integral part, which adds up the error over time:

```
u = Kp · error + Ki · (sum of the error over time)
```

As long as any error remains, the sum keeps growing and adds more fuel, so the speed returns exactly to 1500 rpm. This works as long as the engine has enough fuel available. If the load is too big (for example 950 Nm, section 8), the fuel is already at 100 % and an error remains.

### 7.3 Fuel limits and anti-windup

The fuel command is limited to 0–1 (REQ-05). This creates a new problem called **windup**: while the fuel is stuck at 100 %, the integral keeps growing. When the speed finally reaches the target, the large integral pushes it far past the target.

**Anti-windup (clamping)** stops the integral from growing while the fuel is at its limit.

| | No limits | Limits, no anti-windup | Limits with anti-windup |
|---|---|---|---|
| Highest speed at start-up | ~1790 rpm | ~2100 rpm | ~1545 rpm |
| Time to settle | ~5 s | ~10 s | ~3 s |
| Fuel range | −0.1 to 3.15 | 0 to 1 | 0 to 1 |

### 7.4 Digital controller

A real engine control unit is a small computer that calculates the fuel at fixed time steps. Here it runs every **20 ms**, which is twice per revolution at 1500 rpm. Each step it reads the speed, calculates the error, updates the integral and sends out a new fuel command.

With 20 ms the result is almost the same as a continuous controller. With 200 ms the controller reacts too late: the speed dip after the load step is deeper (1210 rpm instead of 1285 rpm) and the speed swings.

### 7.5 First tuning

Kp and Ki were chosen by testing 25 combinations. This showed a conflict: a strong controller keeps the speed dip small after a load change (REQ-03, REQ-04), but causes more overshoot at start-up (REQ-02). The chosen pair Kp = 0.04, Ki = 0.06 met all requirements, but only by 7–11 rpm.

### 7.6 Final design: soft start

The tests in section 10 showed that the first tuning was not robust. The fix was a **soft start**: instead of jumping to 1500 rpm, the target speed rises from 0 to 1500 rpm over 3 s. This removes the start-up overshoot, so a stronger controller can be used.

| Final setting | Value |
|---|---|
| Kp | 0.12 |
| Ki | 0.10 |
| Time step | 20 ms |
| Fuel limits | 0 to 1, with anti-windup |
| Soft start | 3 s |

---

## 8. Disturbance tests

These tests check situations the controller was not tuned for. A sensor model was added, so that noise or a sensor failure can be simulated: the controller only sees the measured speed, while the recorded speed is the true speed. These tests used the first tuning (Kp = 0.04, Ki = 0.06).

### Different load sizes

| Load added | Lowest speed | Load removed | Highest speed |
|---|---|---|---|
| 100 Nm | 1472 rpm | 100 Nm | 1528 rpm |
| 250 Nm | 1431 rpm | 250 Nm | 1570 rpm |
| 500 Nm | 1361 rpm | 500 Nm | 1643 rpm |
| 750 Nm | 1289 rpm | 750 Nm | 1718 rpm |
| 950 Nm | 987 rpm, does not recover | – | – |

At 950 Nm, the engine would need 1028.5 Nm to hold 1500 rpm (load plus friction), but it can only make 1000 Nm. This is a physical limit that no controller can fix. The largest load the engine can carry at 1500 rpm is about 920 Nm.

### Sensor noise

| Noise | Speed variation | Fuel variation |
|---|---|---|
| 1 rad/s (about 10 rpm) | 3 rpm | 4 % |
| 5 rad/s (about 48 rpm) | 14.5 rpm | 12 %, fuel jumps between 0 and 1 |

The heavy engine smooths out the noise, so the real speed stays fairly calm. But the controller passes the noise straight to the fuel (about Kp × noise). With the final, stronger Kp this effect is three times larger.

### Sensor failure

If the speed sensor suddenly reads 0, the controller thinks the engine has stopped and gives full fuel. The real speed then rises to over 6500 rpm, which would destroy a real engine. This led to the safety function and REQ-06.

---

## 9. Safety function

A Stateflow chart (a state machine) checks every 20 ms whether the measured speed makes sense:

```
Starting  ──(measured speed above 50 % of target)──►  Running  ──(measured speed below 10 % for over 0.1 s)──►  Fault
fault = 0                                              fault = 0                                                  fault = 1
```

- **Starting:** during start-up the speed is low anyway, so the check is switched off.
- **Running:** once the engine is above half speed, the check is switched on.
- **Fault:** a running engine cannot drop below 10 % of its speed within 0.1 s, so the sensor must be broken. The fuel is set to 0, and the chart stays in Fault.

| Test | Result |
|---|---|
| Sensor fails at 30 s | Fuel cut after 120 ms, engine slows down safely |
| Overload of 950 Nm (speed drops to ~990 rpm) | No false alarm |
| Sensor noise of 5 rad/s | No false alarm |

**Limitation:** because the check only starts at half speed, a sensor that is broken from the start is **not** detected. This case was not tested. A possible fix is described in section 14. Real engines also have a separate overspeed protection with its own sensor.

![Safety function](results/safety_sensor_failure.png)

---

## 10. Robustness tests

A real engine is never exactly like its model, for example because of wear or temperature. These tests change four engine values – J, b, τ and Tmax – by ±20 %:

- each value alone, 20 % lower and 20 % higher (8 cases)
- all 16 combinations of all four values at −20 % or +20 %
- the original values (1 case)

Each case is tested with a load added and a load removed.

| | First tuning | Final design (with soft start) |
|---|---|---|
| Cases that pass | 8 of 25 | **25 of 25** |
| Worst start-up speed | 1689 rpm | 1558 rpm |
| Worst speed dip | 1316 rpm | 1384 rpm |
| Worst overspeed | 1696 rpm | 1642 rpm |

With the first tuning, a "stronger" engine (more torque, less inertia) overshot at start-up, and a "weaker" engine dipped too far under load. The soft start fixed the start-up problem, which allowed a stronger controller that fixed the load problem.

These tests only cover the four values above. They do not cover, for example, other sensor faults, fuel system faults or engine behaviour that is not in the model.

---

## 11. Automated testing and traceability

### Test cases

The tests are built in **Simulink Test**. Each test case runs the model in one situation and then checks the results with a short piece of code. Every check names the requirement it tests, so a failed check shows directly which requirement is broken.

| Test | Situation | Checks |
|---|---|---|
| TC-01 | Start-up, then 500 Nm added | REQ-01, 02, 03, 05 |
| TC-02 | 500 Nm removed | REQ-04, 05 |
| TC-03 | Speed sensor fails at 30 s | REQ-06 |
| TC-04 | 950 Nm overload; sensor noise (2 runs) | REQ-06 (no false alarm) |
| TC-05a | Load added, 24 engine variations | REQ-07 |
| TC-05b | Load removed, 24 engine variations | REQ-07 |

**Result: 53 of 53 runs pass.**

### Making sure the tests are reliable

- **Each test first checks its own setup**, for example that the load really changes from 500 Nm to 0. During the project this found a real mistake: two load values had been swapped, so a test "passed" without testing anything.
- **A test must be able to fail.** When a limit was made stricter on purpose, the test failed with the right message.
- **Settings are loaded once when the model opens**, not before every run. Otherwise they would overwrite the values that the tests set.

### Traceability

**Traceability** means that every requirement is linked to the part of the model that fulfils it and to the test that checks it. These links are made with Requirements Toolbox. All seven requirements are shown as implemented and verified.

| Requirement | Fulfilled by | Checked by |
|---|---|---|
| REQ-01, 03, 04 | PI controller | TC-01, TC-02 |
| REQ-02 | Soft start | TC-01 |
| REQ-05 | Fuel limits and anti-windup | TC-01, TC-02 |
| REQ-06 | Stateflow safety check and fuel switch | TC-03, TC-04 |
| REQ-07 | Controller settings and soft start | TC-05a, TC-05b |

![Traceability matrix](results/traceability_matrix.png)

---

## 12. Results

Final design, original engine values:

| ID | Limit | Result | Checked by |
|---|---|---|---|
| REQ-01 | 1500 ± 15 rpm | 1500 rpm | TC-01 |
| REQ-02 | max. 1575 rpm at start-up | 1543 rpm | TC-01 |
| REQ-03 | min. 1350 rpm with 500 Nm | 1422 rpm | TC-01 |
| REQ-04 | max. 1650 rpm when 500 Nm is removed | 1597 rpm | TC-02 |
| REQ-05 | fuel 0–1 | always 0–1 | TC-01, TC-02 |
| REQ-06 | fuel cut within 0.2 s | passed for a failure while running | TC-03, TC-04 |
| REQ-07 | REQ-01 to 05 with ±20 % engine values | 25 of 25 pass | TC-05a, TC-05b |

---

## 13. Files 

| Folder | Content |
|---|---|
| `models/` | Engine model alone, and the full model with sensor, controller and safety check |
| `scripts/` | Settings files and the scripts for each analysis |
| `requirements/` | The requirements |
| `tests/` | The Simulink Test file and its links to the requirements |
| `results/` | Figures, tables and the test report |

**Settings files** (loaded automatically when the project opens):

| File | Contains |
|---|---|
| `engine_params.m` | Engine values |
| `controller_params.m` | Kp, Ki, time step, soft-start time |
| `sensor_params.m` | Sensor noise and failure (off by default) |
| `scenario_params.m` | Default load change (500 Nm at 20 s) |


## 14. Limitations and next steps

**Limitations**

- The engine values are invented; the model was not compared with a real engine.
- The generator's electrical behaviour is not modelled.
- The value estimation (section 6) used simulated data.
- A sensor that is broken from the start is not detected (section 9).
- The robustness tests only change four engine values.
- The final controller passes more sensor noise to the fuel than the first one.
