%LINEAR_ANALYSIS  Linear analysis of the error model, the LQR and the LQG (docs Section 4.3).
%
%   Run from the matlab/ folder:   >> linear_analysis
%   Needs the Control System Toolbox (ss, c2d, ctrb, obsv, dlqr, margin, bode).
%
%   Parts (each prints its results; figures are saved in matlab/results/):
%     1. Open-loop poles, controllability and observability vs speed
%     2. LQR gains and closed-loop poles vs speed
%     3. Steady-state errors on a circle, with and without feedforward
%     4. Kalman filter: steady-state gain and estimator poles
%     5. Stability margins of the LQR and LQG loops
%     6. Linear closed-loop response to an initial lateral offset

clear; close all;
if exist('OCTAVE_VERSION', 'builtin'), pkg load control; end
P = f1tenth_params();
Ts = P.Ts;
outdir = fullfile(fileparts(mfilename('fullpath')), 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end
speeds = 0.5:0.1:3.0;                 % speed range for the sweeps [m/s]
test_speeds = [1.0 1.5 2.0];          % speeds of the experiments [m/s]
C3 = [1 0 0 0; 0 0 1 0; 0 0 0 1];     % LQG measurements [e1, e2, e2_dot]

%% 1. Open-loop poles, controllability and observability
fprintf('\n=== 1. Open-loop model ===\n');
ol = zeros(4, numel(speeds));
for i = 1:numel(speeds)
    A = error_model(P, speeds(i));
    ol(:, i) = sort(eig(A));
end
fprintf('%6s | %-44s | %4s | %4s | %4s\n', 'vx', 'open-loop eigenvalues of A', 'ctrb', 'obs3', 'obs2');
for v = test_speeds
    [A, B1] = error_model(P, v);
    ev = sort(eig(A))'; ev(abs(ev) < 1e-9) = 0;   % remove round-off
    fprintf('%6.1f | %-44s | %4d | %4d | %4d\n', v, mat2str(ev, 3), ...
        rank(ctrb(A, B1)), rank(obsv(A, C3)), rank(obsv(A, C3(1:2, :))));
end
fprintf('ctrb: rank of the controllability matrix; obs3 / obs2: observability rank with\n');
fprintf('[e1, e2, e2_dot] / [e1, e2] measured. Full rank = 4.\n');

figure('Name', 'Open-loop poles');
plot(speeds, real(ol), 'LineWidth', 1.4); grid on;
xlabel('speed v_x [m/s]'); ylabel('real part of the eigenvalues [1/s]');
title('Open-loop eigenvalues of A vs speed (two are always at 0)');
print(fullfile(outdir, 'open_loop_poles.png'), '-dpng', '-r150');

%% 2. LQR gains and closed-loop poles
fprintf('\n=== 2. LQR (Q = diag(%s), R = %g) ===\n', mat2str(diag(P.Q)'), P.R);
Ks = zeros(numel(speeds), 4); cl = zeros(4, numel(speeds));
for i = 1:numel(speeds)
    [A, B1] = error_model(P, speeds(i));
    sysd = c2d(ss(A, B1, eye(4), 0), Ts);
    K = dlqr(sysd.A, sysd.B, P.Q, P.R);
    Ks(i, :) = K;
    cl(:, i) = log(eig(sysd.A - sysd.B * K)) / Ts;   % equivalent continuous-time poles
end
fprintf('%6s | %8s %8s %8s %8s | %s\n', 'vx', 'k1', 'k2', 'k3', 'k4', 'closed-loop poles (continuous equivalent) [1/s]');
for v = test_speeds
    i = find(abs(speeds - v) < 1e-9);
    fprintf('%6.1f | %8.3f %8.3f %8.3f %8.3f | %s\n', v, Ks(i, :), mat2str(sort(cl(:, i)).', 3));
end

figure('Name', 'LQR gains');
for j = 1:4
    subplot(2, 2, j); plot(speeds, Ks(:, j), 'LineWidth', 1.4); grid on;
    xlabel('v_x [m/s]'); ylabel(sprintf('k_%d', j));
end
subplot(2, 2, 1); title('LQR gains vs speed (gain scheduling)');
print(fullfile(outdir, 'lqr_gains.png'), '-dpng', '-r150');

figure('Name', 'Closed-loop poles');
plot(real(cl), imag(cl), '.', 'MarkerSize', 10); grid on; hold on;
plot(real(cl(:, 1)), imag(cl(:, 1)), 'ko');            % lowest speed
plot(real(cl(:, end)), imag(cl(:, end)), 'ks');        % highest speed
xlabel('real [1/s]'); ylabel('imag [1/s]');
title(sprintf('LQR closed-loop poles, %.1f (o) to %.1f m/s (s)', speeds(1), speeds(end)));
print(fullfile(outdir, 'lqr_closed_loop_poles.png'), '-dpng', '-r150');

%% 3. Steady-state errors on a circle (linear model)
R_path = 1.0;   % circle radius [m]
fprintf('\n=== 3. Steady state on a circle of radius %.1f m (linear model) ===\n', R_path);
fprintf('%6s | %12s | %12s | %12s | %12s\n', 'vx', 'delta_ss[rad]', 'e1 no FF[cm]', 'e1 FF [cm]', 'e2 [deg]');
for v = test_speeds
    [A, B1, B2] = error_model(P, v);
    sysd = c2d(ss(A, [B1 B2], eye(4), 0), Ts);
    Ad = sysd.A; B1d = sysd.B(:, 1); B2d = sysd.B(:, 2);
    K = dlqr(Ad, B1d, P.Q, P.R);
    kappa = 1 / R_path; psidot = v * kappa;
    k3 = K(3);
    dff = P.m * v^2 * kappa / P.L * (P.lr / (2 * P.Caf) - P.lf / (2 * P.Car) + P.lf / (2 * P.Car) * k3) ...
          + P.L * kappa - P.lr * kappa * k3;
    Acl = eye(4) - (Ad - B1d * K);
    x_noff = Acl \ (B2d * psidot);              % feedback only
    x_ff = Acl \ (B1d * dff + B2d * psidot);    % feedback + feedforward
    dss = -K * x_ff + dff;
    fprintf('%6.1f | %12.3f | %12.2f | %12.2f | %12.2f\n', v, dss, 100 * x_noff(1), 100 * x_ff(1), x_ff(3) * 180 / pi);
end
fprintf('With feedforward, e1 is zero in steady state; e2 is not (a property of the vehicle).\n');

%% 4. Kalman filter (steady state)
fprintf('\n=== 4. Kalman filter, W = diag(%s), V = diag(%s) ===\n', mat2str(diag(P.W)'), mat2str(diag(P.V)'));
for v = test_speeds
    [A, B1] = error_model(P, v);
    sysd = c2d(ss(A, B1, eye(4), 0), Ts);
    Ad = sysd.A;
    [~, Pp] = dlqr(Ad', C3', P.W, P.V);          % a-priori covariance (dual Riccati equation)
    L = Pp * C3' / (C3 * Pp * C3' + P.V);        % steady-state Kalman gain
    est = log(eig((eye(4) - L * C3) * Ad)) / Ts;
    fprintf('vx = %.1f m/s: estimator poles %s [1/s]\n', v, mat2str(sort(est).', 3));
    if v == 1.5, disp('Steady-state Kalman gain L (rows: e1, e1_dot, e2, e2_dot):'); disp(L); end
end

%% 5. Stability margins (loop broken at the steering input)
fprintf('\n=== 5. Stability margins at the steering input ===\n');
fprintf('%6s | %10s %10s | %10s %10s\n', 'vx', 'LQR GM[dB]', 'LQR PM[deg]', 'LQG GM[dB]', 'LQG PM[deg]');
% The loop gains are evaluated directly on z = exp(j w Ts), up to the Nyquist frequency:
%   LQR:  L(z) = K (zI - Ad)^-1 Bd
%   LQG:  L(z) = Kc(z) C (zI - Ad)^-1 Bd, with the compensator (filter + LQR, u = -Kc(z) y)
%         Kc(z) = K F (zI - F)^-1 L + K L,   F = (I - L C)(Ad - Bd K)
w = logspace(-2, log10(pi / Ts), 4000);
for v = test_speeds
    [A, B1] = error_model(P, v);
    sysd = c2d(ss(A, B1, eye(4), 0), Ts);
    Ad = sysd.A; Bd = sysd.B;
    K = dlqr(Ad, Bd, P.Q, P.R);
    [~, Pp] = dlqr(Ad', C3', P.W, P.V);
    L = Pp * C3' / (C3 * Pp * C3' + P.V);
    F = (eye(4) - L * C3) * (Ad - Bd * K);
    l1 = zeros(size(w)); l2 = zeros(size(w));
    for i = 1:numel(w)
        z = exp(1j * w(i) * Ts);
        G = (z * eye(4) - Ad) \ Bd;
        l1(i) = K * G;
        l2(i) = (K * F * ((z * eye(4) - F) \ L) + K * L) * (C3 * G);
    end
    m = zeros(2, 2);   % [GM PM] for LQR and LQG
    for j = 1:2
        if j == 1, l = l1; else, l = l2; end
        ph = unwrap(angle(l)) * 180 / pi;
        ic = find(abs(l) < 1, 1);                     % gain crossover
        m(j, 2) = 180 + ph(ic);                       % phase margin [deg]
        ig = ic - 1 + find(ph(ic:end) <= -180, 1);    % phase crossover above the gain crossover
        if isempty(ig), m(j, 1) = Inf; else, m(j, 1) = -20 * log10(abs(l(ig))); end
    end
    fprintf('%6.1f | %10.1f %10.1f | %10.1f %10.1f\n', v, m(1, 1), m(1, 2), m(2, 1), m(2, 2));
    if v == 1.5
        figure('Name', 'Loop gain');
        subplot(2, 1, 1);
        semilogx(w, 20 * log10(abs(l1)), w, 20 * log10(abs(l2)), 'LineWidth', 1.4); grid on;
        ylabel('magnitude [dB]'); legend('LQR', 'LQG');
        title('Loop gain at the steering input, v_x = 1.5 m/s');
        subplot(2, 1, 2);
        semilogx(w, unwrap(angle(l1)) * 180 / pi, w, unwrap(angle(l2)) * 180 / pi, 'LineWidth', 1.4); grid on;
        ylabel('phase [deg]'); xlabel('frequency [rad/s]');
        print(fullfile(outdir, 'loop_gain_lqr_lqg.png'), '-dpng', '-r150');
    end
end
fprintf('GM: gain margin [dB] (how much the loop gain can increase); PM: phase margin [deg].\n');

%% 6. Linear closed-loop response to an initial offset
e10 = 0.1;   % initial lateral offset [m]
figure('Name', 'Initial offset');
N = round(3 / Ts); t = (0:N - 1) * Ts;
for v = test_speeds
    [A, B1] = error_model(P, v);
    sysd = c2d(ss(A, B1, eye(4), 0), Ts);
    K = dlqr(sysd.A, sysd.B, P.Q, P.R);
    x = [e10; 0; 0; 0]; e1 = zeros(1, N); d = zeros(1, N);
    for k = 1:N
        e1(k) = x(1); d(k) = -K * x;
        x = (sysd.A - sysd.B * K) * x;
    end
    subplot(2, 1, 1); plot(t, e1, 'LineWidth', 1.4); hold on;
    subplot(2, 1, 2); plot(t, d, 'LineWidth', 1.4); hold on;
    fprintf('vx = %.1f m/s: e1 within 2 cm after %.2f s, peak steering %.3f rad\n', ...
        v, t(find(abs(e1) > 0.02, 1, 'last') + 1), max(abs(d)));
end
subplot(2, 1, 1); grid on; ylabel('e_1 [m]'); title('LQR, linear model, initial offset 0.1 m');
legend(arrayfun(@(v) sprintf('%.1f m/s', v), test_speeds, 'UniformOutput', false));
subplot(2, 1, 2); grid on; ylabel('\delta [rad] (no saturation)'); xlabel('time [s]');
print(fullfile(outdir, 'lqr_initial_offset.png'), '-dpng', '-r150');

fprintf('\nFigures saved in %s\n', outdir);
