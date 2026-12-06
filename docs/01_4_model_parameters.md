# 1.4 Implemented Model Parameters

This page lists the vehicle parameters implemented in the models of [Section 1](01_vehicle_modelling.md), the quantities derived from them, and how to measure them on your own car.

The default values are those of the vehicle model in the `f1tenth_gym` simulator [2], which describes a 1/10-scale F1TENTH car. Our real car uses the same values until they are identified on the hardware.

**Contents**

- [Parameter values](#parameter-values)
- [Where the parameters are set](#where-the-parameters-are-set)
- [Cornering stiffness conversion](#cornering-stiffness-conversion)
- [Derived quantities](#derived-quantities)
- [Steady-state cornering and understeer](#steady-state-cornering-and-understeer)
- [Minimum turning radius](#minimum-turning-radius)
- [Identifying the parameters of your car](#identifying-the-parameters-of-your-car)
- [References](#references)

## Parameter values

| Parameter | Symbol | Value | Unit | Source |
|---|---|---|---|---|
| Mass | $m$ | 3.74 | kg | f1tenth_gym |
| Yaw moment of inertia | $I_z$ | 0.04712 | kg·m² | f1tenth_gym |
| CG to front axle | $l_f$ | 0.15875 | m | f1tenth_gym |
| CG to rear axle | $l_r$ | 0.17145 | m | f1tenth_gym |
| Wheelbase | $L$ | 0.3302 | m | $l_f + l_r$ |
| Friction coefficient | $\mu$ | 1.0489 | – | f1tenth_gym |
| Normalized front cornering stiffness | $C_{Sf}$ | 4.718 | 1/rad | f1tenth_gym |
| Normalized rear cornering stiffness | $C_{Sr}$ | 5.4562 | 1/rad | f1tenth_gym |
| Front cornering stiffness (per tire) | $C_{\alpha f}$ | 47.14 | N/rad | converted (below) |
| Rear cornering stiffness (per tire) | $C_{\alpha r}$ | 50.47 | N/rad | converted (below) |
| Steering limit | $\delta_{\max}$ | 0.4189 (simulator), 0.36 (car) | rad | f1tenth_gym / `car.yaml` |
| Gravity | $g$ | 9.81 | m/s² | – |

On our car, the calibrated servo range allows ±0.39 rad, so `max_steer` = 0.36 rad is the active limit. With the default calibration it was only +0.313 rad (left) and −0.263 rad (right). The ROS 2 node applies the servo limits automatically ([Section 5.2](05_2_motor_testing_calibration.md#step-2-steering-servo)).

## Where the parameters are set

| Where | Used by |
|---|---|
| `DynamicBicycleParams.f1tenth_gym_defaults()` and `KinematicBicycleParams.f1tenth_gym_defaults()` in `tracking_core/models/` | Python scripts in `experiments/` and the unit tests |
| `ros2_ws/src/tracking_ros/config/sim.yaml` (`m`, `iz`, `lf`, `lr`, `c_af`, `c_ar`, `max_steer`) | ROS 2 nodes in simulation |
| `ros2_ws/src/tracking_ros/config/car.yaml` (same keys) | ROS 2 nodes on the real car |

If you change the parameters of your car, update `car.yaml`. All controllers read their model parameters from it.

## Cornering stiffness conversion

`f1tenth_gym` uses the single-track model of the CommonRoad vehicle models [3], where the cornering stiffness is normalized by the axle load: the front axle force is $F_{yf} = \mu C_{Sf} F_{zf} \alpha_f$, with the static axle load $F_{zf} = m g l_r / L$. Rajamani's model, used in this repository, writes the same force as $F_{yf} = 2C_{\alpha f} \alpha_f$ [1, Ch. 2]. Equating the two gives the per-tire stiffnesses

```math
C_{\alpha f} = \frac{\mu C_{Sf} m g l_r}{2L}, \qquad
C_{\alpha r} = \frac{\mu C_{Sr} m g l_f}{2L}.
```

This conversion is done in `DynamicBicycleParams.f1tenth_gym_defaults()`.

## Derived quantities

| Quantity | Expression | Value |
|---|---|---|
| Static front axle load | $F_{zf} = m g l_r / L$ | 19.05 N |
| Static rear axle load | $F_{zr} = m g l_f / L$ | 17.64 N |
| Front axle cornering stiffness | $2C_{\alpha f}$ | 94.27 N/rad |
| Rear axle cornering stiffness | $2C_{\alpha r}$ | 100.95 N/rad |
| Max. front / rear lateral force | $\mu F_{zf}$, $\mu F_{zr}$ | 19.98 N, 18.50 N |
| Understeer gradient | $K_v$ (below) | 0.0028 rad/(m/s²) |
| Characteristic speed | $\sqrt{L/K_v}$ | 10.9 m/s |
| Max. lateral acceleration | $\mu g$ | 10.3 m/s² |

## Steady-state cornering and understeer

For steady cornering on a circle of radius $R$ with lateral acceleration $a_y = v_x^2/R$, the dynamic bicycle model gives the required steering angle [1, Ch. 3]

```math
\delta_{ss} = \frac{L}{R} + K_v a_y, \qquad
K_v = \frac{m l_r}{2C_{\alpha f} L} - \frac{m l_f}{2C_{\alpha r} L}.
```

The first term is the kinematic steering angle; the second is the extra steering caused by tire slip. With the F1TENTH parameters, $K_v = 0.0028$ rad/(m/s²) > 0, so the car is slightly **understeering**: it needs a little more steering than the kinematic value as the lateral acceleration grows. At the characteristic speed $\sqrt{L/K_v} \approx 10.9$ m/s, the required steering is twice the kinematic value. This is far above the test speeds, so at 1–3 m/s the car behaves almost kinematically. For example, on a 1.5 m circle at 1 m/s, $\delta_{ss} = 0.220 + 0.002 = 0.222$ rad.

## Minimum turning radius

The steering limit sets the tightest circle the car can follow. At low speed, the CG moves on a circle of radius

```math
R_{\min} \approx \sqrt{\left(\frac{L}{\tan\delta_{\max}}\right)^2 + l_r^2}.
```

| Steering limit $\delta_{\max}$ | $R_{\min}$ |
|---|---|
| 0.4189 rad (simulator) | 0.76 m |
| 0.36 rad (`car.yaml`) | 0.89 m |
| +0.313 / −0.263 rad (default calibration, left / right) | 1.04 / 1.24 m |

Paths must not be tighter than $R_{\min}$, plus a margin for the feedback. The 1.0 m test paths need about 0.33–0.35 rad, close to the 0.36 rad limit. At 2 m/s the controllers therefore have little steering margin left ([Section 5.3](05_3_experiments_results.md#discussion)).

## Identifying the parameters of your car

The values above describe the simulated car. For your car, measure them and update `car.yaml`:

| Parameter | Suggested method |
|---|---|
| $m$ | Weigh the car with the battery installed. |
| $l_f, l_r$ | Weigh each axle (two scales): $l_r = L F_{zf} / (m g)$, $l_f = L - l_r$. |
| $L$ | Measure between the axle centres. |
| $\delta_{\max}$ | Drive a slow full-lock circle in each direction and measure its diameter $D$: $\delta_{\max} = \arctan\big(L / (D/2)\big)$. |
| $I_z$ | Bifilar (two-wire) pendulum test, or estimate from the mass distribution. |
| $C_{\alpha f}, C_{\alpha r}$ | Steady-state cornering tests (measured yaw rate vs steering at several speeds), or system identification from logged data. |

## References

Numbering as in the [Section 1 reference list](01_vehicle_modelling.md#references).

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012.
2. F1TENTH Gym simulator, https://github.com/f1tenth/f1tenth_gym
3. M. Althoff, M. Koschi, and S. Manzinger, "CommonRoad: Composable benchmarks for motion planning on roads," *IEEE Intelligent Vehicles Symposium*, 2017. Vehicle models documentation: https://gitlab.lrz.de/tum-cps/commonroad-vehicle-models

---

**Previous:** [1.3 Linearization and Discretization](01_3_linearization_discretization.md) · **Next:** [2. Path Tracking Problem Formulation](02_problem_formulation.md)
