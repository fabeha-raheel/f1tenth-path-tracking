function [A, B1, B2] = error_model(P, vx)
%ERROR_MODEL  Linear path-tracking error model of the dynamic bicycle (Rajamani).
%
%   [A, B1, B2] = error_model(P, vx) returns the continuous-time model
%
%       x_dot = A x + B1 delta + B2 psi_dot_des,   x = [e1; e1_dot; e2; e2_dot]
%
%   at the forward speed vx [m/s] (docs Section 2.3). P comes from
%   f1tenth_params. psi_dot_des = vx * kappa is the yaw rate of the path.

if vx <= 0
    error('error_model: vx must be positive');
end
m = P.m; Iz = P.Iz; lf = P.lf; lr = P.lr; Caf = P.Caf; Car = P.Car;

A = [0, 1,                                0,                          0;
     0, -(2*Caf + 2*Car)/(m*vx),          (2*Caf + 2*Car)/m,          (-2*Caf*lf + 2*Car*lr)/(m*vx);
     0, 0,                                0,                          1;
     0, -(2*Caf*lf - 2*Car*lr)/(Iz*vx),   (2*Caf*lf - 2*Car*lr)/Iz,   -(2*Caf*lf^2 + 2*Car*lr^2)/(Iz*vx)];

B1 = [0; 2*Caf/m; 0; 2*Caf*lf/Iz];

B2 = [0; -(2*Caf*lf - 2*Car*lr)/(m*vx) - vx; 0; -(2*Caf*lf^2 + 2*Car*lr^2)/(Iz*vx)];
end
