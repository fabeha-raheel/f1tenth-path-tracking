# 2. Path Tracking Problem Formulation

This section defines the path-tracking problem and derives the **error model**: the vehicle model of [Section 1](01_vehicle_modelling.md) rewritten in terms of the car's errors relative to the reference path. The LQR and LQG controllers of [Section 3](03_control_approaches.md) are designed on this model.

The code for this section is in two places:

```text
tracking_core/
├── planning/
│   ├── reference_path.py    # ReferencePath: path resampling, closest point, tracking errors
│   └── path_generators.py   # straight(), circle(), figure_eight() test paths
└── models/
    └── dynamic_bicycle.py   # error_matrices(): linear error model; discretize()
paths/                       # test paths as CSV files, and generate_path.py to create them
```

## Contents

- **[2. Path Tracking Problem Formulation](02_problem_formulation.md)** (this page)
    - **[2.1 The Path Tracking Problem](02_1_path_tracking_problem.md)**: problem statement, reference path and tracking errors.
    - **[2.2 Error Dynamics](02_2_error_dynamics.md)**: step-by-step derivation of the error model from the dynamic bicycle model.
    - **[2.3 Linearization and Discretization](02_3_linearization_discretization.md)**: the linear, discrete-time error model used by the LQR and LQG.
    - **[2.4 Properties of the Error Model](02_4_error_model_properties.md)**: equilibrium, controllability, the effect of curvature and the steady-state errors on a curve.
    - **[2.5 Performance Metrics](02_5_performance_metrics.md)**: the metrics used to compare the controllers, and where they are computed.

## References

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012. Section 2.5 (dynamic model in terms of errors with respect to the road), Chapter 3 (lateral control).

---

**Previous:** [1.4 Implemented Model Parameters](01_4_model_parameters.md) · **Next:** [2.1 The Path Tracking Problem](02_1_path_tracking_problem.md)
