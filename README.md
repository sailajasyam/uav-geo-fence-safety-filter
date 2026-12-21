# UAV Control Barrier Function (CBF) Geofence Safety Filter

A modular **MATLAB** framework implementing a **Control Barrier Function (CBF) safety filter** that minimally modifies nominal UAV velocity commands to guarantee **forward invariance** inside a 3D cylindrical geofence and above a minimum altitude floor.

---

## 1. Technical Overview

Even when a pilot or high-level planner issues an unsafe command, a **CBF safety filter** enforces $h(x) \ge 0$ by projecting the nominal velocity $v_{\text{nom}}$ onto the safe half-space:

$$\nabla h(x) \cdot v_{\text{safe}} + \alpha \, h(x) \ge 0$$

using a closed-form analytical QP projection—ensuring the UAV never exits the permitted flight cylinder or drops below $z_{\min}$.

---

## 2. Module & I/O Specification

| Module | File | Method / Formulation | Inputs (`in`) | Outputs (`out`) |
| :--- | :--- | :--- | :--- | :--- |
| **CBF Safety Filter** | `src/cbf_safety_filter.m` | Closed-form QP projection for cylinder + floor | `pos`, `v_nom`, `R_geo`, `z_min`, $\alpha$ | Safe velocity `v_safe` |
| **Geofence Demo** | `scripts/run_geofence_cbf_demo.m` | Unsafe outward command clamped at boundary | — | 3D geofence & trajectory plot |

---

## 3. Run Command (MATLAB)

```matlab
run('scripts/run_geofence_cbf_demo.m')
```

## License
MIT License — **Sailaja Kolluru** ([@sailajasyam](https://github.com/sailajasyam)).
