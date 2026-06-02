function plot_results(t, X_hist, U_hist, cfg)
% Plot NMPC mobile robot results with world obstacle visualization
%
% Important:
%   world_obstacle_pos/radius are used only for visualization and evaluation.
%   The NMPC should use obs.pos and obs.radius from LiDAR detection inside solve_nmpc.m.

if ~exist('results', 'dir')
    mkdir('results');
end

% Make sure vectors have correct size
nX = size(X_hist, 2);
tX = t(1:nX);

nU = size(U_hist, 2);
tU = t(1:nU);

% Reference path
path_x = [cfg.path_start(1), cfg.path_goal(1)];
path_y = [cfg.path_start(2), cfg.path_goal(2)];

% World obstacle for plotting/evaluation
obstacle_pos = cfg.world_obstacle_pos;
obstacle_radius = cfg.world_obstacle_radius;
safe_radius = obstacle_radius + cfg.safe_margin;

% ============================================================
% 1) Trajectory with obstacle
% ============================================================
figure;
hold on;
grid on;
axis equal;

% Reference path
h_path = plot(path_x, path_y, 'k--', 'LineWidth', 2);

% Obstacle and safety boundary
theta_obs = linspace(0, 2*pi, 150);

obs_x = obstacle_pos(1) + obstacle_radius * cos(theta_obs);
obs_y = obstacle_pos(2) + obstacle_radius * sin(theta_obs);

safe_x = obstacle_pos(1) + safe_radius * cos(theta_obs);
safe_y = obstacle_pos(2) + safe_radius * sin(theta_obs);

h_obs = fill(obs_x, obs_y, [0.75 0.75 0.75], ...
    'EdgeColor', 'k', ...
    'LineWidth', 1.5);

h_safe = plot(safe_x, safe_y, 'r--', 'LineWidth', 1.8);

% Robot trajectory
h_traj = plot(X_hist(1,:), X_hist(2,:), 'b', 'LineWidth', 2.5);

% Start and goal
h_start = plot(cfg.path_start(1), cfg.path_start(2), 'go', ...
    'MarkerSize', 10, ...
    'LineWidth', 2);

h_goal = plot(cfg.path_goal(1), cfg.path_goal(2), 'rx', ...
    'MarkerSize', 12, ...
    'LineWidth', 2);

xlabel('x [m]');
ylabel('y [m]');
title('NMPC Mobile Robot with Simulated LiDAR Obstacle Avoidance');

legend([h_path, h_obs, h_safe, h_traj, h_start, h_goal], ...
    {'Reference path', 'World obstacle', 'Safety boundary', ...
     'Robot trajectory', 'Start', 'Goal'}, ...
    'Location', 'best');

xlim([min(path_x)-0.5, max(path_x)+0.5]);
ylim([min(path_y)-0.5, max(path_y)+0.5]);

saveas(gcf, 'results/trajectory_lidar_obstacle.png');

% ============================================================
% 2) Heading
% ============================================================
figure;
hold on;
grid on;

plot(tX, X_hist(3,:), 'b', 'LineWidth', 2);
yline(cfg.theta_ref, 'k--', 'LineWidth', 2);

xlabel('Time [s]');
ylabel('\theta [rad]');
legend('Robot heading', 'Reference heading', 'Location', 'best');
title('Robot Heading');

saveas(gcf, 'results/heading.png');

% ============================================================
% 3) Control inputs
% ============================================================
figure;
hold on;
grid on;

plot(tU, U_hist(1,:), 'b', 'LineWidth', 2);
plot(tU, U_hist(2,:), 'r', 'LineWidth', 2);

xlabel('Time [s]');
ylabel('Control input');
legend('v [m/s]', '\omega [rad/s]', 'Location', 'best');
title('NMPC Control Inputs');

saveas(gcf, 'results/controls.png');

% ============================================================
% 4) Distance to world obstacle
% ============================================================
figure;
hold on;
grid on;

dist_to_obstacle = zeros(1, size(X_hist, 2));

for k = 1:size(X_hist, 2)
    dist_to_obstacle(k) = norm(X_hist(1:2,k) - obstacle_pos);
end

plot(tX, dist_to_obstacle, 'b', 'LineWidth', 2);
yline(safe_radius, 'r--', 'LineWidth', 2);

xlabel('Time [s]');
ylabel('Distance [m]');
legend('Distance to obstacle', 'Minimum safe distance', ...
    'Location', 'best');
title('Obstacle Clearance');

saveas(gcf, 'results/obstacle_clearance.png');

% ============================================================
% Print clearance summary
% ============================================================
fprintf('\n========== Obstacle Clearance Summary ==========\n');
fprintf('Minimum distance to obstacle: %.4f m\n', min(dist_to_obstacle));
fprintf('Required safe distance: %.4f m\n', safe_radius);

if min(dist_to_obstacle) >= safe_radius
    fprintf('Safety result: SAFE\n');
else
    fprintf('Safety result: UNSAFE - robot entered safety boundary\n');
end

end
