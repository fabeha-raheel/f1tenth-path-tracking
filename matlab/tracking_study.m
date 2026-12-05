%TRACKING_STUDY  Path-tracking study on the nonlinear dynamic bicycle model (docs Section 4.3).
%
%   Run from the matlab/ folder:   >> tracking_study
%   No toolbox needed (uses simulate_tracking.m).
%
%   Parts (each prints its results; figures and tables are saved in matlab/results/):
%     1. Test matrix: pure pursuit, LQR and LQG on the 1 m circle and figure eight,
%        at 1.0, 1.5 and 2.0 m/s, 2 laps, with measurement noise (as on the car)
%     2. Speed sweep on the figure eight, 1.0 to 3.0 m/s
%     3. Effect of the curvature feedforward (LQR)
%     4. LQG state estimate vs the true error state
%     5. Optional: a race-track centerline (set track_file below)

clear; close all;
P = f1tenth_params();
outdir = fullfile(fileparts(mfilename('fullpath')), 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end
ctrls = {'pure_pursuit', 'lqr', 'lqg'};
labels = {'Pure pursuit', 'LQR', 'LQG'};
opts = struct('P', P, 'radius', 1.0, 'laps', 2, 'noise', true, 'seed', 1);

% Optional: a track centerline CSV (x, y in the first two columns), e.g. the Levine
% centerline of f1tenth_gym_ros: '~/sim_ws/src/f1tenth_gym_ros/maps/levine_centerline.csv'
track_file = '';   % e.g. track_file = '~/sim_ws/src/f1tenth_gym_ros/maps/levine_centerline.csv';

%% 1. Test matrix (metrics over lap 2)
paths = {'circle', 'figure8'};
speeds = [1.0 1.5 2.0];
fid = fopen(fullfile(outdir, 'test_matrix.csv'), 'w');
fprintf(fid, 'path,speed_mps,controller,rms_e1_cm,max_e1_cm,rms_e2_rad,saturated_pct\n');
fprintf('\n=== 1. Test matrix (1 m paths, lap 2, measurement noise) ===\n');
fprintf('%-8s %5s | %-12s | %8s %8s %8s %6s\n', 'path', 'v', 'controller', 'RMS e1', 'max e1', 'RMS e2', 'sat');
fprintf('%-8s %5s | %-12s | %8s %8s %8s %6s\n', '', '[m/s]', '', '[cm]', '[cm]', '[rad]', '[%]');
rms_table = zeros(numel(paths), numel(speeds), numel(ctrls));
runs = cell(numel(paths), numel(speeds), numel(ctrls));
for ip = 1:numel(paths)
    for iv = 1:numel(speeds)
        for ic = 1:numel(ctrls)
            r = simulate_tracking(ctrls{ic}, paths{ip}, speeds(iv), opts);
            m = r.metrics;
            runs{ip, iv, ic} = r;
            rms_table(ip, iv, ic) = 100 * m.rms_e1;
            fprintf('%-8s %5.1f | %-12s | %8.2f %8.2f %8.3f %6.1f\n', paths{ip}, speeds(iv), labels{ic}, ...
                100 * m.rms_e1, 100 * m.max_e1, m.rms_e2, m.sat);
            fprintf(fid, '%s,%.1f,%s,%.3f,%.3f,%.4f,%.1f\n', paths{ip}, speeds(iv), ctrls{ic}, ...
                100 * m.rms_e1, 100 * m.max_e1, m.rms_e2, m.sat);
        end
    end
end
fclose(fid);

figure('Name', 'RMS lateral error');
for ip = 1:numel(paths)
    subplot(1, 2, ip);
    bar(speeds, squeeze(rms_table(ip, :, :))); grid on;
    xlabel('speed [m/s]'); ylabel('RMS e_1 [cm]'); title(sprintf('%s, R = 1 m', paths{ip}));
    legend(labels, 'Location', 'northwest');
end
print(fullfile(outdir, 'test_matrix_rms_e1.png'), '-dpng', '-r150');

% Trajectories and errors on the figure eight at 2.0 m/s
figure('Name', 'Figure eight, 2 m/s');
ip = 2; iv = 3;
subplot(2, 2, [1 3]);
path = runs{ip, iv, 1}.path;
plot(path.x, path.y, 'k--'); hold on;
for ic = 1:numel(ctrls), plot(runs{ip, iv, ic}.X, runs{ip, iv, ic}.Y, 'LineWidth', 1.2); end
axis equal; grid on; xlabel('X [m]'); ylabel('Y [m]'); title('CG trajectory, figure eight, 2.0 m/s');
legend(['reference', labels], 'Location', 'northeast');
subplot(2, 2, 2);
for ic = 1:numel(ctrls), plot(runs{ip, iv, ic}.t, 100 * runs{ip, iv, ic}.e1, 'LineWidth', 1.0); hold on; end
grid on; ylabel('e_1 [cm]'); title('lateral error');
subplot(2, 2, 4);
for ic = 1:numel(ctrls), plot(runs{ip, iv, ic}.t, runs{ip, iv, ic}.delta, 'LineWidth', 1.0); hold on; end
plot([0 runs{ip, iv, 1}.t(end)], P.max_steer * [1 1], 'r:', [0 runs{ip, iv, 1}.t(end)], -P.max_steer * [1 1], 'r:');
grid on; ylabel('\delta [rad]'); xlabel('time [s]'); title('steering (limit dotted)');
print(fullfile(outdir, 'figure8_2mps.png'), '-dpng', '-r150');

%% 2. Speed sweep on the figure eight
sweep = 1.0:0.25:3.0;
rms_sweep = nan(numel(sweep), numel(ctrls));
sat_sweep = nan(numel(sweep), numel(ctrls));
fprintf('\n=== 2. Speed sweep, figure eight R = 1 m (RMS e1 [cm] / saturated [%%]) ===\n');
fprintf('%6s |', 'v'); fprintf(' %16s', labels{:}); fprintf('\n');
for iv = 1:numel(sweep)
    fprintf('%6.2f |', sweep(iv));
    for ic = 1:numel(ctrls)
        r = simulate_tracking(ctrls{ic}, 'figure8', sweep(iv), opts);
        rms_sweep(iv, ic) = 100 * r.metrics.rms_e1;
        sat_sweep(iv, ic) = r.metrics.sat;
        fprintf(' %8.2f / %5.1f', rms_sweep(iv, ic), sat_sweep(iv, ic));
    end
    fprintf('\n');
end
fprintf('Lateral acceleration on R = 1 m: v^2 / R = %.1f to %.1f m/s^2 (friction limit about %.1f m/s^2).\n', ...
    sweep(1)^2, sweep(end)^2, P.mu * P.g);

figure('Name', 'Speed sweep');
subplot(2, 1, 1); semilogy(sweep, rms_sweep, '-o', 'LineWidth', 1.4); grid on;
ylabel('RMS e_1 [cm]'); title('Speed sweep, figure eight R = 1 m'); legend(labels, 'Location', 'northwest');
subplot(2, 1, 2); plot(sweep, sat_sweep, '-o', 'LineWidth', 1.4); grid on;
ylabel('steering saturated [%]'); xlabel('speed [m/s]');
print(fullfile(outdir, 'speed_sweep.png'), '-dpng', '-r150');

%% 3. Effect of the curvature feedforward (LQR, circle, no noise; mean e1 over lap 2)
fprintf('\n=== 3. Curvature feedforward (LQR, circle R = 1 m, no noise, lap 2) ===\n');
o = opts; o.noise = false;
for v = speeds
    o.feedforward = true;  r1 = simulate_tracking('lqr', 'circle', v, o);
    o.feedforward = false; r0 = simulate_tracking('lqr', 'circle', v, o);
    fprintf('v = %.1f m/s: mean e1 with FF %6.2f cm, without FF %6.2f cm\n', v, ...
        100 * mean(r1.e1(r1.s >= r1.path.length)), 100 * mean(r0.e1(r0.s >= r0.path.length)));
end

%% 4. LQG estimate vs the true error state (figure eight, 1.5 m/s)
r = simulate_tracking('lqg', 'figure8', 1.5, opts);
figure('Name', 'LQG estimation', 'Position', [100 100 700 800]);
names = {'e_1 [m]', 'e_1 dot [m/s]', 'e_2 [rad]', 'e_2 dot [rad/s]'};
truth = [r.e1, r.e1_dot, r.e2, r.e2_dot];
for j = 1:4
    subplot(4, 1, j);
    plot(r.t, truth(:, j), 'k', r.t, r.x_hat(:, j), 'r', 'LineWidth', 1.0); grid on; ylabel(names{j});
end
subplot(4, 1, 1); title('LQG, figure eight, 1.5 m/s: true state (black), estimate (red)');
subplot(4, 1, 4); xlabel('time [s]');
print(fullfile(outdir, 'lqg_estimation.png'), '-dpng', '-r150');
err = r.x_hat - truth;
fprintf('\n=== 4. LQG estimation error (figure eight, 1.5 m/s), RMS ===\n');
e_rms = sqrt(mean(err.^2, 1));
fprintf('e1 %.2f cm, e1_dot %.3f m/s, e2 %.4f rad, e2_dot %.3f rad/s\n', 100 * e_rms(1), e_rms(2), e_rms(3), e_rms(4));

%% 5. Optional: race-track centerline
if ~isempty(track_file)
    track_file = strrep(track_file, '~', getenv('HOME'));
    fprintf('\n=== 5. Track %s (1 lap, metrics after 2 s) ===\n', track_file);
    o = opts; o.laps = 1;
    figure('Name', 'Track');
    for ic = 1:numel(ctrls)
        r = simulate_tracking(ctrls{ic}, track_file, 2.0, o);
        fprintf('%-12s RMS e1 %.2f cm, max e1 %.2f cm, saturated %.1f %%\n', labels{ic}, ...
            100 * r.metrics.rms_e1, 100 * r.metrics.max_e1, r.metrics.sat);
        if ic == 1, plot(r.path.x, r.path.y, 'k--'); hold on; end
        plot(r.X, r.Y, 'LineWidth', 1.0);
    end
    axis equal; grid on; legend(['centerline', labels]); title('Track, 2.0 m/s');
    print(fullfile(outdir, 'track.png'), '-dpng', '-r150');
end

fprintf('\nResults saved in %s\n', outdir);
