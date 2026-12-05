function res = simulate_tracking(controller, path_name, speed, opts)
%SIMULATE_TRACKING  Closed-loop path tracking on the nonlinear dynamic bicycle model.
%
%   res = simulate_tracking(controller, path_name, speed, opts)
%
%   controller  'lqr', 'lqg' or 'pure_pursuit'
%   path_name   'circle', 'figure8', 'straight', or a CSV file with x, y in the
%               first two columns (lines starting with # are skipped)
%   speed       target speed [m/s]
%   opts        optional struct (missing fields take the defaults below):
%       .P        parameters (default: f1tenth_params())
%       .radius   circle / figure-eight radius [m]            (default 1.0)
%       .laps     laps of a closed path                       (default 2)
%       .e1_init  initial lateral offset of the CG [m]        (default 0)
%       .noise    noisy measurements (pose and gyro)          (default true)
%       .seed     random seed of the noise                    (default 1)
%       .feedforward  LQR / LQG curvature feedforward on/off  (default true)
%
%   The plant is the nonlinear dynamic bicycle model (docs Section 1.2) with
%   friction-limited linear tires, integrated with RK4 at 1 ms. The controller
%   runs at P.Ts with a zero-order hold. LQR and LQG use the CG error state,
%   pure pursuit the rear-axle pose, as in the ROS 2 nodes. The metrics always
%   use the TRUE CG errors (docs Section 2.5), over the last lap.
%
%   res has the logged signals (t, X, Y, psi, vx, e1, e1_dot, e2, e2_dot,
%   delta, x_hat for LQG), the path, and res.metrics with the fields
%   rms_e1, max_e1 [m], rms_e2 [rad], sat [%] and lap_time [s].
%
%   Example:
%       r = simulate_tracking('lqg', 'figure8', 1.5);
%       disp(r.metrics)

if nargin < 4, opts = struct(); end
opts = set_default(opts, 'P', []);
if isempty(opts.P), opts.P = f1tenth_params(); end
opts = set_default(opts, 'radius', 1.0);
opts = set_default(opts, 'laps', 2);
opts = set_default(opts, 'e1_init', 0.0);
opts = set_default(opts, 'noise', true);
opts = set_default(opts, 'seed', 1);
opts = set_default(opts, 'feedforward', true);
P = opts.P;

path = make_path(path_name, opts.radius);
if ~path.closed, opts.laps = 1; end
rand('seed', opts.seed); randn('seed', opts.seed); %#ok<RAND> same noise in MATLAB and Octave

% Gain scheduling: LQR gains on a speed grid (nearest grid point is used)
vgrid = P.min_speed:0.01:max(2 * speed, P.min_speed + 0.5);
Kgrid = zeros(numel(vgrid), 4);
for i = 1:numel(vgrid)
    [A, B1] = error_model(P, vgrid(i));
    [Ad, B1d] = c2d_zoh(A, B1, P.Ts);
    Kgrid(i, :) = dlqr_sda(Ad, B1d, P.Q, P.R);
end

% Initial state [X Y psi vx vy r]: at the path start, e1_init to the left, at the target speed
yaw0 = path.yaw(1);
state = [path.x(1) - opts.e1_init * sin(yaw0); path.y(1) + opts.e1_init * cos(yaw0); yaw0; speed; 0; 0];

% Controller memory
idx_true = 1; idx_meas = 1; idx_pp = 1;
x_hat = []; Pk = diag([0.05 0.2 0.05 0.2].^2);
delta_prev = 0; psidot_des_prev = 0;
C = [1 0 0 0; 0 0 1 0; 0 0 0 1];

dt_sim = 1e-3; nsub = round(P.Ts / dt_sim);
goal = opts.laps * path.length;
if ~path.closed, goal = path.length - 0.2; end
t_max = 2 * goal / speed + 10;
N = ceil(t_max / P.Ts);
names = {'t', 'X', 'Y', 'psi', 'vx', 'e1', 'e1_dot', 'e2', 'e2_dot', 'delta', 's'};
for k = 1:numel(names), log.(names{k}) = nan(N, 1); end
log.x_hat = nan(N, 4);
progress = 0; k = 0; t = 0;

while k < N
    X = state(1); Y = state(2); psi = state(3); vx = state(4); vy = state(5); r = state(6);

    % True CG errors (metrics) and progress along the path
    [ert, idx_new] = path_errors(path, idx_true, X, Y, psi, vx, vy, r);
    di = idx_new - idx_true;
    if path.closed, di = di - path.n * round(di / path.n); end
    progress = progress + di * path.ds;
    idx_true = idx_new;
    if progress >= goal, break; end

    % Measurements (true values plus noise)
    Xm = X; Ym = Y; psim = psi; rm = r;
    if opts.noise
        Xm = X + P.noise_pos * randn; Ym = Y + P.noise_pos * randn;
        psim = psi + P.noise_head * randn; rm = r + P.noise_gyro * randn;
    end

    v = max(vx, P.min_speed);
    switch controller
        case {'lqr', 'lqg'}
            [em, idx_meas] = path_errors(path, idx_meas, Xm, Ym, psim, vx, vy, rm);
            K = Kgrid(min(max(round((v - P.min_speed) / 0.01) + 1, 1), numel(vgrid)), :);
            if strcmp(controller, 'lqr')
                x_fb = [em.e1; em.e1_dot; em.e2; em.e2_dot];   % full state (e1_dot from vy)
            else
                % Kalman filter: measure e1, e2 and e2_dot = r - kappa vx (gyro)
                [A, B1, B2] = error_model(P, v);
                [Ad, Bd] = c2d_zoh(A, [B1 B2], P.Ts);
                y = [em.e1; em.e2; em.e2_dot];
                if isempty(x_hat)
                    x_hat = [em.e1; 0; em.e2; em.e2_dot]; Ppred = Pk; xpred = x_hat;
                else
                    xpred = Ad * x_hat + Bd(:, 1) * delta_prev + Bd(:, 2) * psidot_des_prev;
                    Ppred = Ad * Pk * Ad' + P.W;
                end
                innov = y - C * xpred;
                innov(2) = wrap(innov(2));
                Lk = Ppred * C' / (C * Ppred * C' + P.V);
                x_hat = xpred + Lk * innov;
                IKC = eye(4) - Lk * C;
                Pk = IKC * Ppred * IKC' + Lk * P.V * Lk';   % Joseph form
                x_fb = x_hat;
            end
            delta = -K * x_fb;
            if opts.feedforward
                delta = delta + feedforward(P, K, v, em.kappa);
            end
            psidot_des_prev = em.kappa * v;
        case 'pure_pursuit'
            xr = Xm - P.lr * cos(psim); yr = Ym - P.lr * sin(psim);   % rear axle
            [~, idx_pp] = path_errors(path, idx_pp, xr, yr, psim, vx, 0, 0);
            [gx, gy] = find_goal(path, idx_pp, xr, yr, P.Ld);
            dx = gx - xr; dy = gy - yr;
            y_local = -sin(psim) * dx + cos(psim) * dy;
            delta = atan(2 * P.L * y_local / max(dx^2 + dy^2, 1e-12));
        otherwise
            error('simulate_tracking: unknown controller "%s"', controller);
    end
    delta = min(max(delta, -P.max_steer), P.max_steer);
    delta_prev = delta;

    k = k + 1;
    vals = {t, X, Y, psi, vx, ert.e1, ert.e1_dot, ert.e2, ert.e2_dot, delta, progress};
    for j = 1:numel(names), log.(names{j})(k) = vals{j}; end
    if ~isempty(x_hat), log.x_hat(k, :) = x_hat'; end

    % Plant: RK4 substeps, steering held constant (ZOH), simple speed controller
    ax = 2 * (speed - vx);
    for j = 1:nsub
        state = rk4(P, state, delta, ax, dt_sim);
    end
    t = t + P.Ts;
end

for j = 1:numel(names), log.(names{j}) = log.(names{j})(1:k); end
log.x_hat = log.x_hat(1:k, :);
res = log;
res.controller = controller; res.speed = speed; res.path = path; res.opts = opts;

% Metrics over the last lap (single lap or open path: after the first 2 s)
if opts.laps > 1
    mask = res.s >= (opts.laps - 1) * path.length;
else
    mask = res.t >= min(2, 0.5 * res.t(end));
end
res.metrics.rms_e1 = sqrt(mean(res.e1(mask).^2));
res.metrics.max_e1 = max(abs(res.e1(mask)));
res.metrics.rms_e2 = sqrt(mean(res.e2(mask).^2));
res.metrics.sat = 100 * mean(abs(res.delta(mask)) >= P.max_steer - 1e-6);
res.metrics.lap_time = res.t(find(mask, 1, 'last')) - res.t(find(mask, 1, 'first'));
end

% ---------------------------------------------------------------------------
function s = set_default(s, name, value)
if ~isfield(s, name), s.(name) = value; end
end

function a = wrap(a)
a = mod(a + pi, 2 * pi) - pi;
end

function [Ad, Bd] = c2d_zoh(A, B, Ts)
% Exact zero-order-hold discretization (docs Section 2.3)
n = size(A, 1); m = size(B, 2);
M = expm([A B; zeros(m, n + m)] * Ts);
Ad = M(1:n, 1:n); Bd = M(1:n, n+1:end);
end

function K = dlqr_sda(A, B, Q, R)
% Discrete LQR gain; the Riccati equation is solved with the doubling algorithm
% (same result as dlqr of the Control System Toolbox, without needing it)
Ak = A; G = B / R * B'; H = Q; I = eye(size(A));
for it = 1:100
    Wi = I + G * H;
    A1 = Ak * (Wi \ Ak);
    G = G + Ak * (Wi \ G) * Ak';
    H1 = H + Ak' * H * (Wi \ Ak);
    done = norm(H1 - H, 1) <= 1e-12 * max(1, norm(H1, 1));
    Ak = A1; H = H1;
    if done, break; end
end
K = (R + B' * H * B) \ (B' * H * A);
end

function d = feedforward(P, K, vx, kappa)
% Curvature feedforward (Rajamani), docs Section 3.2
k3 = K(3);
d = P.m * vx^2 * kappa / P.L * (P.lr / (2 * P.Caf) - P.lf / (2 * P.Car) + P.lf / (2 * P.Car) * k3) ...
    + P.L * kappa - P.lr * kappa * k3;
end

function state = rk4(P, state, delta, ax, h)
k1 = dbm(P, state, delta, ax);
k2 = dbm(P, state + 0.5 * h * k1, delta, ax);
k3 = dbm(P, state + 0.5 * h * k2, delta, ax);
k4 = dbm(P, state + h * k3, delta, ax);
state = state + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
end

function dx = dbm(P, s, delta, ax)
% Nonlinear dynamic bicycle model (docs Section 1.2), state [X Y psi vx vy r]
psi = s(3); vx = max(s(4), 0.1); vy = s(5); r = s(6);
delta = min(max(delta, -P.max_steer), P.max_steer);
alpha_f = delta - atan((vy + P.lf * r) / vx);
alpha_r = -atan((vy - P.lr * r) / vx);
Fyf_max = P.mu * P.m * P.g * P.lr / P.L;   % friction limit (static axle load)
Fyr_max = P.mu * P.m * P.g * P.lf / P.L;
Fyf = min(max(2 * P.Caf * alpha_f, -Fyf_max), Fyf_max);
Fyr = min(max(2 * P.Car * alpha_r, -Fyr_max), Fyr_max);
dx = [s(4) * cos(psi) - vy * sin(psi);
      s(4) * sin(psi) + vy * cos(psi);
      r;
      ax - Fyf * sin(delta) / P.m + vy * r;
      (Fyf * cos(delta) + Fyr) / P.m - s(4) * r;
      (P.lf * Fyf * cos(delta) - P.lr * Fyr) / P.Iz];
end

function [e, idx] = path_errors(path, idx, X, Y, psi, vx, vy, r)
% Closest path point (searched near the previous one) and the error state
cand = idx + (-30:80);
if path.closed
    cand = mod(cand - 1, path.n) + 1;
else
    cand = cand(cand >= 1 & cand <= path.n);
end
[~, j] = min((path.x(cand) - X).^2 + (path.y(cand) - Y).^2);
idx = cand(j);
yaw = path.yaw(idx);
e.e1 = -sin(yaw) * (X - path.x(idx)) + cos(yaw) * (Y - path.y(idx));
e.e2 = wrap(psi - yaw);
e.kappa = path.kappa(idx);
e.e1_dot = vy * cos(e.e2) + vx * sin(e.e2);
e.e2_dot = r - e.kappa * vx;
end

function [gx, gy] = find_goal(path, idx, x, y, Ld)
% First path point ahead of idx at distance >= Ld (pure pursuit goal point)
for j = 0:path.n - 1
    i = idx + j;
    if path.closed
        i = mod(i - 1, path.n) + 1;
    elseif i > path.n
        break
    end
    if hypot(path.x(i) - x, path.y(i) - y) >= Ld
        gx = path.x(i); gy = path.y(i); return
    end
end
gx = path.x(end) + Ld * cos(path.yaw(end)); gy = path.y(end) + Ld * sin(path.yaw(end));
end

function path = make_path(name, R)
% Reference path sampled every ds metres: x, y, yaw, kappa
ds = 0.01;
switch name
    case 'circle'      % left circle, starting at the origin heading +x
        n = round(2 * pi * R / ds); th = (0:n-1)' * 2 * pi / n;
        x = R * sin(th); y = R * (1 - cos(th)); yaw = th; kappa = ones(n, 1) / R; closed = true;
    case 'figure8'     % left loop, then right loop, touching at the origin
        n = round(2 * pi * R / ds); th = (0:n-1)' * 2 * pi / n;
        x = [R * sin(th); R * sin(th)]; y = [R * (1 - cos(th)); -R * (1 - cos(th))];
        yaw = [th; -th]; kappa = [ones(n, 1); -ones(n, 1)] / R; closed = true;
    case 'straight'
        x = (0:ds:10)'; y = zeros(size(x)); yaw = y; kappa = y; closed = false;
    otherwise          % CSV file
        [x, y, closed] = read_waypoints(name);
        if closed, x(end+1) = x(1); y(end+1) = y(1); end
        s = [0; cumsum(hypot(diff(x), diff(y)))];
        keep = [true; diff(s) > 1e-9]; x = x(keep); y = y(keep); s = s(keep);
        n = round(s(end) / ds);
        sq = (0:n - ~closed)' * s(end) / n;          % closed: last point = first, dropped
        x = interp1(s, x, sq); y = interp1(s, y, sq);
        if closed
            dxs = (circshift(x, -1) - circshift(x, 1)) / 2; dys = (circshift(y, -1) - circshift(y, 1)) / 2;
        else
            dxs = gradient(x); dys = gradient(y);
        end
        yaw = atan2(dys, dxs);
        yu = unwrap(yaw);
        if closed
            dyaw = (circshift(yu, -1) - circshift(yu, 1)) / 2;
            dyaw = wrap(dyaw);
        else
            dyaw = gradient(yu);
        end
        kappa = smooth_curv(dyaw / (s(end) / n), 25, closed);
end
path.x = x; path.y = y; path.yaw = yaw; path.kappa = kappa;
path.n = numel(x); path.closed = closed;
if closed
    path.ds = sum(hypot(diff([x; x(1)]), diff([y; y(1)]))) / path.n;
else
    path.ds = sum(hypot(diff(x), diff(y))) / (path.n - 1);
end
path.length = path.ds * (path.n - ~closed);
end

function k = smooth_curv(k, w, closed)
% Moving average of the curvature (w samples), circular for closed paths
h = ones(w, 1) / w; m = floor(w / 2);
if closed
    kk = conv([k(end-m+1:end); k; k(1:m)], h, 'same'); k = kk(m+1:end-m);
else
    k = conv(k, h, 'same');
end
end

function [x, y, closed] = read_waypoints(file)
fid = fopen(file, 'r');
if fid < 0, error('simulate_tracking: cannot open %s', file); end
x = []; y = [];
line = fgetl(fid);
while ischar(line)
    line = strtrim(line);
    if ~isempty(line) && line(1) ~= '#'
        v = sscanf(strrep(line, ',', ' '), '%f');
        if numel(v) >= 2, x(end+1, 1) = v(1); y(end+1, 1) = v(2); end %#ok<AGROW>
    end
    line = fgetl(fid);
end
fclose(fid);
sp = median(hypot(diff(x), diff(y)));
closed = hypot(x(end) - x(1), y(end) - y(1)) <= 2 * sp;   % last point back at the first
end
