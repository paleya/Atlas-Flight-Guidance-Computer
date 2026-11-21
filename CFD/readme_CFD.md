# CFD

> Branch `ground-test`. This folder holds the CFD fin-load fit and the script that turns it into C for the control algorithm.

| File | What it is |
|---|---|
| [`fin_load_equations.txt`](fin_load_equations.txt) | The fit as delivered by the CFD team (MATLAB syntax), with its sampled range and axes |
| [`gen_fin_model.py`](gen_fin_model.py) | Generates [`Control Algorithm/atlas_fin_model_terms.h`](../Control%20Algorithm/atlas_fin_model_terms.h), the C term table |

## The fit

Six polynomials give the loads on **one fin** from three inputs:

- tab deflection `d` (deg);
- true airspeed `V` (m/s);
- altitude `h` (m MSL).

The outputs are:

- forces Fx, Fy, Fz (N);
- moments Mx, My, Mz (N·m) about the CG at y = 0.66 m.

There are 189 terms in all, up to d⁴, V⁵ and h¹.

**Axes, one fin.** x runs along the fin span (radially out), y along the body toward the nose, and z = x × y (normal to the fin).

- **My is the fin's roll moment.**
- **Mx is its pitch/yaw moment.** It is about 6 times My, because the fin's normal force acts 0.66 m behind the CG.
- A positive `d` gives lift toward +z, which is a negative My: a clockwise roll seen from above.

| Input | Sampled levels |
|---|---|
| Deflection | 1, 2, 3, 4, 7, 10, 13, 16, 25, 28, 30° |
| Airspeed | 50, 100, 150, 200, 250, 300, 330 m/s |
| Altitude | 100, 700, 1400 m MSL |
| Angle of attack, sideslip | 0 |

**How control uses it.** See [`Control Algorithm/readme_control_algorithm.md`](../Control%20Algorithm/readme_control_algorithm.md#the-cfd-model-in-c).

- Outside the sampled range the polynomials are not valid. Airspeed and altitude are clamped, and the clamp is flagged.
- Only positive deflections were simulated. The code assumes a mirror-symmetric fin and tab:
  - Fz, Mx and My change sign with d;
  - Fx, Fy and Mz do not.

  **Please confirm** with the CFD/CAD team, and also confirm that positive `d` means the tab's trailing edge moves toward −z.

## Updating the fit

Replace `fin_load_equations.txt`, keeping the same format, then run from the repository root:

```sh
python CFD/gen_fin_model.py
```

This rewrites `Control Algorithm/atlas_fin_model_terms.h`. The table also stores reference values computed by evaluating the equation text directly. The host test (`Control Algorithm/tests`) compares the C model with them, so a parsing error fails the test.
