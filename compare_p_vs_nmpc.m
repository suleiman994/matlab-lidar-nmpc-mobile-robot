clear; clc; close all;

addpath('src');
addpath('configs');

cfg = nmpc_config();

% ============================================================
% Harder scenario to show difference between P and NMPC
% ============================================================
cfg.v_max = 0.7;
cfg.w_max = 0.45;
cfg.w_min = -0.45;

cfg.N = 30;
cfg.sim_time = 25;
cfg.n_steps = round(cfg.sim_time / cfg.Ts);

fprintf('\nRunning P controller baseline...\n');
[X_p, U_p, t_p] = run_p_controller(cfg);

fprintf('\nRunning NMPC controller...\n');
[X_mpc, U_mpc, t_mpc] = run_nmpc_controller(cfg);

% ============================================================
% Metrics
% ============================================================
metrics_p = compute_metrics(X_p, U_p, t_p, cfg);
metrics_mpc = compute_metrics(X_mpc, U_mpc, t_mpc, cfg);

fprintf('\n================ P vs NMPC Comparison ================\n');

fprintf('\n--- P Controller ---\n');
print_metrics(metrics_p);

fprintf('\n--- NMPC Controller ---\n');
print_metrics(metrics_mpc);

% ============================================================
% Plot comparison
% ============================================================
plot_comparison(X_p, U_p, t_p, X_mpc, U_mpc, t_mpc, cfg);


% ============================================================
% Local function: run P reactive controller
% ============================================================
function [X_hist, U_hist, t] = run_p_controller(cfg)

nx = 3;
nu = 2;

X_hist = zeros(nx, cfg.n_steps + 1);
U_hist = zeros(nu, cfg.n_steps);

x = cfg.x0;
X_hist(:,1) = x;

t = 0:cfg.Ts:cfg.sim_time;
last_k = cfg.n_steps;

for k = 1:cfg.n_steps

    distance_to_goal = norm(x(1:2) - cfg.goal_pos);

    if distance_to_goal < cfg.goal_tolerance
        last_k = k;
        break;
    end

    % Simulated LiDAR
    scan = simulate_lidar(x, cfg);
    obs = detect_obstacle_from_lidar(scan, cfg);

    % Reactive P controller
    u = p_reactive_controller(x, obs, cfg);

    % Apply robot dynamics
    x = robot_dynamics(x, u, cfg.Ts);

    X_hist(:,k+1) = x;
    U_hist(:,k) = u;
end

X_hist = X_hist(:,1:last_k);
U_hist = U_hist(:,1:last_k-1);
t = t(1:last_k);

end


% ============================================================
% Local function: run NMPC controller
% ============================================================
function [X_hist, U_hist, t] = run_nmpc_controller(cfg)

nx = 3;
nu = 2;

X_hist = zeros(nx, cfg.n_steps + 1);
U_hist = zeros(nu, cfg.n_steps);

x = cfg.x0;
X_hist(:,1) = x;

t = 0:cfg.Ts:cfg.sim_time;

U_guess = zeros(cfg.N * nu, 1);

for i = 1:cfg.N
    U_guess(2*i-1) = cfg.v_ref;
    U_guess(2*i)   = 0.15;   % small turning bias
end

u_prev = [0; 0];

last_k = cfg.n_steps;

for k = 1:cfg.n_steps

    distance_to_goal = norm(x(1:2) - cfg.goal_pos);

    if distance_to_goal < cfg.goal_tolerance
        last_k = k;
        break;
    end

    % Simulated LiDAR
    scan = simulate_lidar(x, cfg);
    obs = detect_obstacle_from_lidar(scan, cfg);

    % NMPC
    [u, U_opt, exitflag] = solve_nmpc(x, U_guess, u_prev, cfg, obs);

    % Apply robot dynamics
    x = robot_dynamics(x, u, cfg.Ts);

    X_hist(:,k+1) = x;
    U_hist(:,k) = u;

    u_prev = u;

    % Shift control sequence
    U_guess = [U_opt(3:end); U_opt(end-1:end)];

    if exitflag <= 0
        fprintf('NMPC warning at step %d\n', k);
    end
end

X_hist = X_hist(:,1:last_k);
U_hist = U_hist(:,1:last_k-1);
t = t(1:last_k);

end


% ============================================================
% Local function: P reactive controller
% ============================================================
function u = p_reactive_controller(x, obs, cfg)

pos = x(1:2);
theta = x(3);

% Gains
K_goal = 0.9;
K_heading = 1.8;

K_avoid = 1.2;
avoid_activation = 1.2;

% Goal direction
goal_vec = cfg.goal_pos - pos;
dist_goal = norm(goal_vec);

if dist_goal < 1e-6
    goal_dir = [cos(theta); sin(theta)];
else
    goal_dir = goal_vec / dist_goal;
end

desired_vec = goal_dir;

% Reactive obstacle repulsion from LiDAR-detected obstacle
if obs.detected

    d = norm(pos - obs.pos);
    safe_distance = obs.radius + cfg.safe_margin;
    clearance = d - safe_distance;

    if clearance < avoid_activation

        away_vec = pos - obs.pos;

        if norm(away_vec) > 1e-6
            away_dir = away_vec / norm(away_vec);
        else
            away_dir = [-goal_dir(2); goal_dir(1)];
        end

        strength = K_avoid * (avoid_activation - clearance) / avoid_activation;
        strength = max(0, min(strength, 2.0));

        desired_vec = goal_dir + strength * away_dir;
    end
end

% Desired heading
theta_des = atan2(desired_vec(2), desired_vec(1));
heading_error = angle_wrap(theta_des - theta);

% P control law
v = K_goal * dist_goal;

% Slow down if not facing desired direction
v = v * max(0, cos(heading_error));

omega = K_heading * heading_error;

% Saturation
v = min(max(v, cfg.v_min), cfg.v_max);
omega = min(max(omega, cfg.w_min), cfg.w_max);

u = [v; omega];

end


% ============================================================
% Local function: compute metrics
% ============================================================
function metrics = compute_metrics(X, U, t, cfg)

final_distance = norm(X(1:2,end) - cfg.goal_pos);

dist_to_obstacle = zeros(1, size(X,2));

for k = 1:size(X,2)
    dist_to_obstacle(k) = norm(X(1:2,k) - cfg.world_obstacle_pos);
end

safe_distance = cfg.world_obstacle_radius + cfg.safe_margin;

path_length = 0;

for k = 2:size(X,2)
    path_length = path_length + norm(X(1:2,k) - X(1:2,k-1));
end

if size(U,2) > 1
    dU = diff(U, 1, 2);
    control_smoothness = sum(vecnorm(dU, 2, 1));
else
    control_smoothness = 0;
end

metrics.final_distance = final_distance;
metrics.reached_goal = final_distance < cfg.goal_tolerance;
metrics.min_distance_to_obstacle = min(dist_to_obstacle);
metrics.safe_distance = safe_distance;
metrics.min_safety_margin = min(dist_to_obstacle) - safe_distance;
metrics.entered_safety_zone = min(dist_to_obstacle) < safe_distance;
metrics.path_length = path_length;
metrics.total_time = t(end);
metrics.control_smoothness = control_smoothness;
metrics.max_abs_omega = max(abs(U(2,:)));

end


% ============================================================
% Local function: print metrics
% ============================================================
function print_metrics(m)

fprintf('Reached goal: %d\n', m.reached_goal);
fprintf('Final distance to goal: %.4f m\n', m.final_distance);
fprintf('Minimum distance to obstacle: %.4f m\n', m.min_distance_to_obstacle);
fprintf('Required safe distance: %.4f m\n', m.safe_distance);
fprintf('Minimum safety margin: %.4f m\n', m.min_safety_margin);
fprintf('Entered safety zone: %d\n', m.entered_safety_zone);
fprintf('Path length: %.4f m\n', m.path_length);
fprintf('Total time: %.4f s\n', m.total_time);
fprintf('Control smoothness cost: %.4f\n', m.control_smoothness);
fprintf('Max |omega|: %.4f rad/s\n', m.max_abs_omega);

end


% ============================================================
% Local function: plot comparison
% ============================================================
function plot_comparison(X_p, U_p, t_p, X_mpc, U_mpc, t_mpc, cfg)

if ~exist('results', 'dir')
    mkdir('results');
end

theta_obs = linspace(0, 2*pi, 150);

obs_x = cfg.world_obstacle_pos(1) + cfg.world_obstacle_radius*cos(theta_obs);
obs_y = cfg.world_obstacle_pos(2) + cfg.world_obstacle_radius*sin(theta_obs);

safe_radius = cfg.world_obstacle_radius + cfg.safe_margin;

safe_x = cfg.world_obstacle_pos(1) + safe_radius*cos(theta_obs);
safe_y = cfg.world_obstacle_pos(2) + safe_radius*sin(theta_obs);

% ============================================================
% Trajectory comparison
% ============================================================
figure;
hold on;
grid on;
axis equal;

plot([cfg.path_start(1), cfg.path_goal(1)], ...
     [cfg.path_start(2), cfg.path_goal(2)], ...
     'k--', 'LineWidth', 2);

fill(obs_x, obs_y, [0.75 0.75 0.75], ...
    'EdgeColor', 'k', ...
    'LineWidth', 1.5);

plot(safe_x, safe_y, 'r--', 'LineWidth', 1.8);

plot(X_p(1,:), X_p(2,:), 'm', 'LineWidth', 2.5);
plot(X_mpc(1,:), X_mpc(2,:), 'b', 'LineWidth', 2.5);

plot(cfg.path_start(1), cfg.path_start(2), 'go', ...
    'MarkerSize', 10, 'LineWidth', 2);

plot(cfg.path_goal(1), cfg.path_goal(2), 'rx', ...
    'MarkerSize', 12, 'LineWidth', 2);

xlabel('x [m]');
ylabel('y [m]');
title('P Controller vs NMPC: Trajectory Comparison');

legend('Reference line', ...
       'Obstacle', ...
       'Safety boundary', ...
       'P controller', ...
       'NMPC', ...
       'Start', ...
       'Goal', ...
       'Location', 'best');

xlim([-0.5 5.7]);
ylim([-0.5 5.7]);

saveas(gcf, 'results/comparison_trajectory.png');

% ============================================================
% Control comparison: v
% ============================================================
figure;
hold on;
grid on;

plot(t_p(1:end-1), U_p(1,:), 'm', 'LineWidth', 2);
plot(t_mpc(1:end-1), U_mpc(1,:), 'b', 'LineWidth', 2);

xlabel('Time [s]');
ylabel('v [m/s]');
title('Linear Velocity Comparison');
legend('P controller', 'NMPC', 'Location', 'best');

saveas(gcf, 'results/comparison_linear_velocity.png');

% ============================================================
% Control comparison: omega
% ============================================================
figure;
hold on;
grid on;

plot(t_p(1:end-1), U_p(2,:), 'm', 'LineWidth', 2);
plot(t_mpc(1:end-1), U_mpc(2,:), 'b', 'LineWidth', 2);

xlabel('Time [s]');
ylabel('\omega [rad/s]');
title('Angular Velocity Comparison');
legend('P controller', 'NMPC', 'Location', 'best');

saveas(gcf, 'results/comparison_angular_velocity.png');

% ============================================================
% Obstacle clearance comparison
% ============================================================
dist_p = zeros(1, size(X_p,2));
dist_mpc = zeros(1, size(X_mpc,2));

for k = 1:size(X_p,2)
    dist_p(k) = norm(X_p(1:2,k) - cfg.world_obstacle_pos);
end

for k = 1:size(X_mpc,2)
    dist_mpc(k) = norm(X_mpc(1:2,k) - cfg.world_obstacle_pos);
end

figure;
hold on;
grid on;

plot(t_p, dist_p, 'm', 'LineWidth', 2);
plot(t_mpc, dist_mpc, 'b', 'LineWidth', 2);
yline(safe_radius, 'r--', 'LineWidth', 2);

xlabel('Time [s]');
ylabel('Distance to obstacle [m]');
title('Obstacle Clearance Comparison');
legend('P controller', 'NMPC', 'Minimum safe distance', ...
    'Location', 'best');

saveas(gcf, 'results/comparison_obstacle_clearance.png');

end


% ============================================================
% Local function: angle wrap
% ============================================================
function a = angle_wrap(a)
a = atan2(sin(a), cos(a));
end
