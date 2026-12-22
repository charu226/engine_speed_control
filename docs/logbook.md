## 2026-12-20
- Set up MATLAB project with Git and GitHub.
- Problem: MATLAB was not in GitHub's .gitignore list, so I wrote the file myself.
## 2026-12-21
**Done**
- Decided on the project goal: speed control of a diesel generator set (1500 rpm = 50 Hz with a 4-pole generator).
- Drafted 5 requirements (no load, start-up, load added, load removed, fuel limits).
- Based the transient limits on ISO 8528-5 class G2 (max. -10 % speed dip, recovery within 5 s into a ±2 % band). Values I chose myself are marked as my own choice in the rationale.

**Learned**
- A good requirement is measurable, testable, covers one thing only, says *what* and not *how*, and has an ID.
- When the load is removed, the fuel is still set for the old load, so engine torque > friction and the speed rises (overspeed risk).

## 2026-12-22
**Done**
- Entered REQ-01 to REQ-05 in the Requirements Editor (Description + Rationale for each).
- Wrote the engine model on paper: system boundary, 2 equations, parameter table, assumptions.
- Hand calculation of steady-state fuel: 0.0785 (no load), 0.5785 (500 Nm load).
- Created `engine_params.m` (all parameters in one file) and `sim_open_loop_euler.m` (Euler method, dt = 1 ms).
- Verified the simulation against hand calculations:
  - Speed at 60 s: ____ rpm (expected ~1496)
  - Time to 63 %: ____ s (expected ~10 s = J/b)
  - Stall after 200 Nm load: ____ s (expected ~65 s)

**Problems and fixes**
- The Project tab was missing after restarting MATLAB → the project was closed. Fix: open `Engine_sc.prj` first every time.
- The requirements file was saved in the main folder instead of `requirements/`. After moving it, MATLAB would not open it because the old copy was still loaded in memory. Fix: `slreq.clear`.
- New files were not part of the project, so Commit was greyed out. Fix: `addFile(proj, ...)`.
- "Modified (14)" after adding 2 files: MATLAB stores project settings in hidden files under `resources/`. They must be committed too.

**Learned**
- Decide where a file belongs before creating it, and unload requirement sets before moving them.
- The fuel at no load is only about 8 % of the fuel needed with 500 Nm load, so the controller must change the fuel a lot and fast.
- First-order system: time constant T = J/b = 10 s. Each T closes 63 % of the remaining gap; after 5T the speed is at 99 %.
- If the load torque is higher than the engine torque, the speed falls until the engine stalls.

Largest difference Euler vs ode45: 2.77 rpm at t = 60.02 s, right after the sudden load step. Cause: ode45 assumes smooth equations; a sudden jump needs extra steps.

Check	Result
Hand calculation vs Euler       	Fuel, final speed, 63% time and stall time all match
Euler vs ode45                   	Within 2.8 rpm (0.2%), largest at the sudden load step
Euler vs transfer function	        Within 0.05 rpm before the stall
Transfer function vs state-space	2.5 × 10⁻⁹ rpm (identical)



