function P = f1tenth_params()
%F1TENTH_PARAMS  Vehicle and controller parameters of the F1TENTH car.
%
%   P = f1tenth_params() returns a struct with the same values as the
%   Python package (tracking_core) and the ROS 2 config files:
%   f1tenth_gym vehicle parameters (docs Section 1.4) and the LQR / LQG /
%   pure pursuit settings (docs Sections 3.1 to 3.3).

% Vehicle (f1tenth_gym)
P.m  = 3.74;       % mass [kg]
P.Iz = 0.04712;    % yaw moment of inertia [kg m^2]
P.lf = 0.15875;    % CG to front axle [m]
P.lr = 0.17145;    % CG to rear axle [m]
P.L  = P.lf + P.lr;
P.mu = 1.0489;     % tire-road friction coefficient
P.g  = 9.81;
C_Sf = 4.718;      % normalized cornering stiffness, front [1/rad]
C_Sr = 5.4562;     % normalized cornering stiffness, rear [1/rad]
% Cornering stiffness of ONE tire [N/rad] (Rajamani's convention, factor 2 in the model)
P.Caf = P.mu * C_Sf * P.m * P.g * P.lr / P.L / 2;
P.Car = P.mu * C_Sr * P.m * P.g * P.lf / P.L / 2;

% Steering and sampling
P.max_steer = 0.36;   % steering limit of the car [rad] (simulator: 0.4189)
P.Ts = 0.02;          % controller sample time [s] (50 Hz)
P.min_speed = 0.5;    % lowest speed used for the gain [m/s]

% LQR (docs Section 3.2)
P.Q = diag([10 0 1 0]);   % weights on [e1, e1_dot, e2, e2_dot]
P.R = 1;                  % weight on the steering angle

% LQG Kalman filter (docs Section 3.3)
P.W = diag([1e-6 1e-3 1e-6 1e-2]);   % process noise, per step
P.V = diag([1e-4 1e-4 2.5e-3]);      % measurement noise of [e1, e2, e2_dot]

% Pure pursuit (docs Section 3.1)
P.Ld = 0.8;   % lookahead distance [m]

% Measurement noise used in simulation (standard deviations)
P.noise_pos  = 0.005;   % position [m]
P.noise_head = 0.005;   % heading [rad]
P.noise_gyro = 0.03;    % gyro yaw rate [rad/s]
end
