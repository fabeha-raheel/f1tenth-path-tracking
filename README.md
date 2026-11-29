# F1TENTH Path Tracking Control

Path tracking controllers (LQR, LQG, MPC, MPPI, and others) for the F1TENTH autonomous racing platform, tested both in simulation and on hardware.

> 🚧 Work in progress: developed as part of a Linear Systems Control course project.

## Repository Structure

```
f1tenth-path-tracking/
├── tracking_core/              # ROS-independent core library
│   ├── models/                 # Vehicle models (linear & nonlinear dynamic bicycle)
│   ├── controllers/            # Path tracking controllers (LQR, ...)
│   └── planning/               # Reference paths and tracking errors
├── experiments/                # Standalone simulation scripts
└── ros2_ws/src/
    └── tracking_ros/           # ROS 2 package wrapping the core library
```

## License

This project is licensed under the MIT License. See [LICENSE](LICENSE) for details.
