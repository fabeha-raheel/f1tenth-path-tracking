# 5. Hardware Testing and Experimentation

This section describes how the path-tracking controllers were tested on the real F1TENTH car: the platform, the preliminary tests and calibration, the experiments and their results, and the hardware issues met along the way.

The car runs **the same ROS 2 nodes** as the simulator ([Section 4.2](04_2_ros2_simulation.md)). Only the platform file changes: `config/car.yaml` instead of `config/sim.yaml`.

## Contents

- **[5. Hardware Testing and Experimentation](05_hardware.md)** (this page): overview.
    - **[5.1 Platform Setup](05_1_platform_setup.md)**: the car, its software stack and signal flow, odometry, and how to set up and run the controllers.
    - **[5.2 Motor Testing and Calibration](05_2_motor_testing_calibration.md)**: bench tests and calibration of the steering servo, the motor speed and the IMU gyro.
    - **[5.3 Hardware Experiments and Results](05_3_experiments_results.md)**: the planned experiments, the results of the LQR, LQG and pure pursuit on the circle and figure-8, discussion and summary.
    - **[5.4 Hardware Issues and Challenges](05_4_hardware_issues.md)**: the problems met on the car, their causes and solutions.

## Workflow

Hardware testing follows the pages in order:

1. **Set up the platform** ([5.1](05_1_platform_setup.md)): install the drivers and this repository on the car and configure `car.yaml`.
2. **Test and calibrate on the bench** ([5.2](05_2_motor_testing_calibration.md)): with the wheels off the ground, check the deadman switch, the steering, the motor and the gyro, and run each controller once.
3. **Run the experiments** ([5.3](05_3_experiments_results.md)): circle and figure-8 at 1.0 to 2.0 m/s, using the experiment scripts.
4. **Analyse the results** ([5.3](05_3_experiments_results.md)) and record any problem and its solution ([5.4](05_4_hardware_issues.md)).

> ⚠️ **Safety.** The car is fast and heavy enough to cause injury or damage. Test the deadman switch (RB) before every session, keep people out of the test area, and know how to cut the power quickly.

## References

1. F1TENTH system (drivers for the F1TENTH car), `jazzy-devel` branch, https://github.com/f1tenth/f1tenth_system
2. F1TENTH / RoboRacer build and course documentation, https://roboracer.ai
3. VESC open-source motor controller, https://vesc-project.com
4. F1TENTH particle filter (map-based localization), https://github.com/f1tenth/particle_filter

---

**Previous:** [4.3 MATLAB Simulation](04_3_matlab_simulation.md) · **Next:** [5.1 Platform Setup](05_1_platform_setup.md)
