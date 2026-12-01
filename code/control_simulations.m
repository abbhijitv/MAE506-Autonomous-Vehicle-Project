function [results, controller] = control_simulations(cfg, model)
results.run_started = now;
A = model.A;
B = model.B;
C = model.C;
D = model.D;

% Desired performance specifications
Settling_Time = cfg.feedback_settling_time;
Overshoot = cfg.feedback_overshoot;
OS = Overshoot/100;
zeta = -log(OS)/sqrt(pi^2 + log(OS)^2);
wn = 4/(zeta*Settling_Time);

% Calculate desired poles
desiredPoles = [-zeta*wn + 1i*wn*sqrt(1-zeta^2), ...
                -zeta*wn - 1i*wn*sqrt(1-zeta^2)];

% Calculate state feedback gains
K = place(A,B,desiredPoles);

% Closed-loop A matrix
Acl = A-B*K;

% Linear systems
OL = ss(A,B,C,D);

OpenLoop_Gain = dcgain(OL);
% Unity reference tracking
Gain = -1/(C*(Acl\B));
CL = ss(Acl,B*Gain,C,D);

controller.K = K;
controller.Gain = Gain;
controller.Acl = Acl;
controller.desiredPoles = desiredPoles;
controller.poles = eig(Acl);
controller.OpenLoop_Gain = OpenLoop_Gain;
controller.OL = OL;
controller.CL = CL;
assert(abs(dcgain(CL) - 1) < 1e-10, 'Reference gain must give unity DC tracking.');

% common simulation conditions
results.pid = simulate_cruise(cfg, model, controller, 'pid');
results.state_feedback = simulate_cruise(cfg, model, controller, 'state_feedback');
results.open_loop = simulate_cruise(cfg, model, controller, 'open_loop');
results.pid.metrics = performance_metrics(cfg, results.pid);
results.state_feedback.metrics = performance_metrics(cfg, results.state_feedback);

figure_dir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'results');
if ~exist(figure_dir, 'dir')
    mkdir(figure_dir);
end
results.plot_files = {fullfile(figure_dir, '01_pid_speed_tracking.png'), ...
    fullfile(figure_dir, '02_state_feedback_speed_tracking.png'), ...
    fullfile(figure_dir, '03_pid_vs_state_feedback.png'), ...
    fullfile(figure_dir, '04_open_loop_vs_closed_loop.png'), ...
    fullfile(figure_dir, '05_control_effort.png')};
results.figures = gobjects(1, 5);

% close previous comparison figures
previous_figures = findall(groot, 'Type', 'figure', 'Tag', 'MAE506Comparison');
for i = 1:numel(previous_figures)
    close(previous_figures(i));
end

% PID speed tracking
fig = figure('WindowStyle', 'normal', 'Visible', 'off', 'HandleVisibility', 'off', 'Tag', 'MAE506Comparison');
ax = axes('Parent', fig, 'ColorOrder', [0 0.35 0.65; 0.8 0.25 0; 0.1 0.5 0.2]);
plot(ax, results.pid.t, results.pid.reference, '--', 'LineWidth', 1.5);
hold(ax, 'on');
plot(ax, results.pid.t, results.pid.x(:, 1), 'LineWidth', 1.5);
xlabel(ax, 'Time (s)'); ylabel(ax, 'Vehicle speed (m/s)');
title(ax, 'PID cruise speed tracking');
legend(ax, 'Desired speed', 'Actual speed', 'Location', 'best');
grid(ax, 'on');
results.figures(1) = fig;
save_plot(fig, ax, results.plot_files{1});

% state-feedback speed tracking
fig = figure('WindowStyle', 'normal', 'Visible', 'off', 'HandleVisibility', 'off', 'Tag', 'MAE506Comparison');
ax = axes('Parent', fig, 'ColorOrder', [0 0.35 0.65; 0.8 0.25 0; 0.1 0.5 0.2]);
plot(ax, results.state_feedback.t, results.state_feedback.reference, '--', 'LineWidth', 1.5);
hold(ax, 'on');
plot(ax, results.state_feedback.t, results.state_feedback.x(:, 1), 'LineWidth', 1.5);
xlabel(ax, 'Time (s)'); ylabel(ax, 'Vehicle speed (m/s)');
title(ax, 'Pole-placement state-feedback speed tracking');
legend(ax, 'Desired speed', 'Actual speed', 'Location', 'best');
grid(ax, 'on');
results.figures(2) = fig;
save_plot(fig, ax, results.plot_files{2});

% controller speed comparison
fig = figure('WindowStyle', 'normal', 'Visible', 'off', 'HandleVisibility', 'off', 'Tag', 'MAE506Comparison');
ax = axes('Parent', fig, 'ColorOrder', [0 0.35 0.65; 0.8 0.25 0; 0.1 0.5 0.2]);
plot(ax, results.pid.t, results.pid.reference, ':', 'LineWidth', 1.5);
hold(ax, 'on');
plot(ax, results.pid.t, results.pid.x(:, 1), 'LineWidth', 1.5);
plot(ax, results.state_feedback.t, results.state_feedback.x(:, 1), '--', 'LineWidth', 1.5);
xlabel(ax, 'Time (s)'); ylabel(ax, 'Vehicle speed (m/s)');
title(ax, 'PID vs. state-feedback speed tracking');
legend(ax, 'Desired speed', 'PID', 'State feedback', 'Location', 'best');
grid(ax, 'on');
results.figures(3) = fig;
save_plot(fig, ax, results.plot_files{3});

% open-loop comparison
fig = figure('WindowStyle', 'normal', 'Visible', 'off', 'HandleVisibility', 'off', 'Tag', 'MAE506Comparison');
ax = axes('Parent', fig, 'ColorOrder', [0 0.35 0.65; 0.8 0.25 0; 0.1 0.5 0.2]);
plot(ax, results.open_loop.t, results.open_loop.x(:, 1), 'LineWidth', 1.5);
hold(ax, 'on');
plot(ax, results.state_feedback.t, results.state_feedback.x(:, 1), '--', 'LineWidth', 1.5);
plot(ax, results.open_loop.t, results.open_loop.reference, ':', 'LineWidth', 1.5);
xlabel(ax, 'Time (s)'); ylabel(ax, 'Vehicle speed (m/s)');
title(ax, 'Open-loop vs. state-feedback closed-loop response');
legend(ax, 'Open loop', 'State feedback', 'Desired speed', 'Location', 'best');
grid(ax, 'on');
results.figures(4) = fig;
save_plot(fig, ax, results.plot_files{4});

% commanded force comparison
fig = figure('WindowStyle', 'normal', 'Visible', 'off', 'HandleVisibility', 'off', 'Tag', 'MAE506Comparison');
ax = axes('Parent', fig, 'ColorOrder', [0 0.35 0.65; 0.8 0.25 0; 0.1 0.5 0.2]);
plot(ax, results.pid.t, results.pid.u, 'LineWidth', 1.5);
hold(ax, 'on');
plot(ax, results.state_feedback.t, results.state_feedback.u, '--', 'LineWidth', 1.5);
yline(ax, cfg.F_max, ':'); yline(ax, cfg.F_min, ':');
xlabel(ax, 'Time (s)'); ylabel(ax, 'Commanded force (N)');
title(ax, 'PID vs. state-feedback control effort');
legend(ax, 'PID command', 'State-feedback command', 'Driving limit', 'Braking limit', 'Location', 'best');
grid(ax, 'on');
results.figures(5) = fig;
save_plot(fig, ax, results.plot_files{5});

% controller performance metrics
fprintf('\nController Comparison\n');
fprintf('PID: Kp = %g, Ki = %g, Kd = %g\n', cfg.pid_Kp, cfg.pid_Ki, cfg.pid_Kd);
fprintf('State feedback: K = [%.6g %.6g], Gain = %.6g\n', controller.K, controller.Gain);
fprintf('Closed-loop poles (1/s)\n'); disp(controller.poles);
fprintf('%-16s %12s %14s %14s %16s %14s\n', ...
    'Controller', 'Rise (s)', 'Settling (s)', 'Overshoot (%)', 'SS error (m/s)', 'Peak |u| (N)');
names = {'PID', 'State feedback'};
metrics = {results.pid.metrics, results.state_feedback.metrics};
for i = 1:2
    metric = metrics{i};
    fprintf('%-16s %12.3f %14.3f %14.3f %16.6e %14.3f\n', names{i}, ...
        metric.rise_time, metric.settling_time, metric.overshoot, ...
        metric.steady_state_error, metric.peak_control);
end

% ideal linear response
linear_t = cfg.t(:);
linear_reference = (cfg.v_ref - model.x_eq(1))*ones(size(linear_t));
linear_initial = [cfg.v0; cfg.Fa0] - model.x_eq;
linear_speed = model.x_eq(1) + lsim(controller.CL, linear_reference, linear_t, linear_initial);
results.linearized.t = linear_t;
results.linearized.speed = linear_speed;

% settling measurements
linear_change = cfg.v_ref - cfg.v0;
linear_band = cfg.settling_threshold*abs(linear_change);
linear_outside = find(abs(linear_speed - cfg.v_ref) > linear_band, 1, 'last');
results.linearized.settling_time = NaN;
if isempty(linear_outside)
    results.linearized.settling_time = linear_t(1);
elseif linear_outside < numel(linear_t)
    results.linearized.settling_time = linear_t(linear_outside + 1);
end
results.linearized.overshoot = max(0, 100*(max((linear_speed - cfg.v0)/linear_change) - 1));

% plot linear response
fig = figure('WindowStyle', 'normal', 'Visible', 'off', 'HandleVisibility', 'off', 'Tag', 'MAE506Comparison');
ax = axes('Parent', fig, 'ColorOrder', [0 0.35 0.65; 0.8 0.25 0; 0.1 0.5 0.2]);
plot(ax, linear_t, cfg.v_ref*ones(size(linear_t)), '--', 'LineWidth', 1.5);
hold(ax, 'on');
plot(ax, linear_t, linear_speed, 'LineWidth', 1.5);
yline(ax, cfg.v_ref + linear_band, ':', '+2%', 'HandleVisibility', 'off', 'LabelVerticalAlignment', 'top');
yline(ax, cfg.v_ref - linear_band, ':', '-2%', 'HandleVisibility', 'off', 'LabelVerticalAlignment', 'bottom');
xline(ax, cfg.feedback_settling_time, ':', 'Settling-time design target', 'HandleVisibility', 'off');
xlabel(ax, 'Time (s)'); ylabel(ax, 'Vehicle speed (m/s)');
title(ax, 'Ideal linearized state-feedback response');
subtitle(ax, {sprintf('Measured: settling = %.3f s; overshoot = %.4f%%', ...
    results.linearized.settling_time, results.linearized.overshoot), ...
    sprintf('Design targets: settling = %.2f s; overshoot = %.1f%%', ...
    cfg.feedback_settling_time, cfg.feedback_overshoot)});
legend(ax, 'Desired speed', 'Ideal linearized speed', 'Location', 'best');
if isfinite(results.linearized.settling_time)
    linear_plot_end = min(linear_t(end), max(5*cfg.feedback_settling_time, ...
        2*results.linearized.settling_time));
    xlim(ax, [linear_t(1), linear_plot_end]);
end
grid(ax, 'on');
results.linearized.figure = fig;
results.linearized.plot_file = fullfile(figure_dir, '06_linearized_state_feedback.png');
save_plot(fig, ax, results.linearized.plot_file);
end

function result = simulate_cruise(cfg, model, controller, method)
t = cfg.t(:);
n = numel(t);
result.t = t;
result.reference = cfg.v_ref*ones(n, 1);
result.x = zeros(n, 2);
result.x(1, :) = [cfg.v0, cfg.Fa0];
result.u = zeros(n, 1);
memory = struct('integral', 0, 'derivative', 0, 'last_speed', cfg.v0);
if strcmp(method, 'pid')
    result.integral = zeros(n, 1);
end
feedforward = cfg.b*cfg.v_ref + cfg.c*cfg.v_ref*abs(cfg.v_ref) + cfg.d_eq;
for i = 1:n
    x = result.x(i, :)';
    if strcmp(method, 'pid')
        result.integral(i) = memory.integral;
        [u, memory] = pid_controller(cfg, x(1), memory);
    elseif strcmp(method, 'state_feedback')
        raw = model.u_eq - controller.K*(x - model.x_eq) ...
            + controller.Gain*(cfg.v_ref - model.x_eq(1));
        u = min(max(raw, cfg.F_min), cfg.F_max);
    else
        u = min(max(feedforward, cfg.F_min), cfg.F_max);
    end
    result.u(i) = u;
    if i < n
        result.x(i + 1, :) = rk4_step(@(x) model.dynamics(x, u, cfg.d_eq), x, cfg.dt)';
    end
end
assert(all(isfinite([result.x(:); result.u])), 'Cruise simulation must be finite.');
end

function metric = performance_metrics(cfg, result)
% common tracking definitions
step_size = cfg.v_ref - cfg.v0;
assert(step_size ~= 0, 'Tracking metrics require a nonzero speed change.');
response = (result.x(:, 1) - cfg.v0)/step_size;
low = find(response >= cfg.rise_limits(1), 1);
high = find(response >= cfg.rise_limits(2), 1);
metric.rise_time = NaN;
if ~isempty(low) && ~isempty(high)
    metric.rise_time = result.t(high) - result.t(low);
end
outside = find(abs(result.x(:, 1) - cfg.v_ref) > ...
    cfg.settling_threshold*abs(step_size), 1, 'last');
metric.settling_time = NaN;
if isempty(outside)
    metric.settling_time = result.t(1);
elseif outside < numel(result.t)
    metric.settling_time = result.t(outside + 1);
end
metric.overshoot = max(0, 100*(max(response) - 1));
tail = result.t >= result.t(end) - cfg.steady_state_window;
metric.steady_state_error = cfg.v_ref - mean(result.x(tail, 1));
metric.peak_control = max(abs(result.u));
end

function next = rk4_step(dynamics, x, dt)
% commands held constant
k1 = dynamics(x);
k2 = dynamics(x + dt*k1/2);
k3 = dynamics(x + dt*k2/2);
k4 = dynamics(x + dt*k3);
next = x + dt*(k1 + 2*k2 + 2*k3 + k4)/6;
end

function save_plot(fig, target, filename)
% report plot styling
set(fig, 'Color', 'white');
set(target, 'Color', 'white', 'XColor', 'black', 'YColor', 'black', ...
    'FontSize', 14, 'GridColor', [0.8 0.8 0.8], 'GridAlpha', 1, ...
    'MinorGridColor', [0.9 0.9 0.9], 'MinorGridAlpha', 1);
set(findall(target, 'Type', 'text'), 'Color', 'black');
set(target.Title, 'FontSize', 18);
set(target.Subtitle, 'FontSize', 13);
set(target.XLabel, 'FontSize', 16);
set(target.YLabel, 'FontSize', 16);
set(findall(target, 'Type', 'line'), 'LineWidth', 2.2);
set(findall(target, 'Type', 'constantline'), 'Color', 'black', 'LineWidth', 1.5, 'FontSize', 13);
set(findall(fig, 'Type', 'legend'), 'Color', 'white', 'TextColor', 'black', ...
    'EdgeColor', [0.6 0.6 0.6], 'FontSize', 13);
drawnow nocallbacks;
assert(isgraphics(fig, 'figure'), 'Figure was closed before export.');
exportgraphics(target, filename, 'Resolution', 300, 'BackgroundColor', 'white');
if batchStartupOptionUsed
    close(fig);
else
    set(fig, 'HandleVisibility', 'on', 'Visible', 'on');
end
end
