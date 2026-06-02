function animate_robot(X_hist, cfg)
% Animate a 2D mobile robot with world obstacle and simulated LiDAR
%
% This animation is only for visualization.
% The actual NMPC control is computed in main.m and solve_nmpc.m.

figure;
hold on;
grid on;
axis equal;

% ============================================================
% Reference path
% ============================================================
h_path = plot([cfg.path_start(1), cfg.path_goal(1)], ...
              [cfg.path_start(2), cfg.path_goal(2)], ...
              'k--', 'LineWidth', 2);

h_start = plot(cfg.path_start(1), cfg.path_start(2), 'go', ...
    'MarkerSize', 10, 'LineWidth', 2);

h_goal = plot(cfg.path_goal(1), cfg.path_goal(2), 'rx', ...
    'MarkerSize', 12, 'LineWidth', 2);

% ============================================================
% World obstacle and safety boundary
% ============================================================
theta_obs = linspace(0, 2*pi, 150);

obstacle_pos = cfg.world_obstacle_pos;
obstacle_radius = cfg.world_obstacle_radius;
safe_radius = obstacle_radius + cfg.safe_margin;

obs_x = obstacle_pos(1) + obstacle_radius*cos(theta_obs);
obs_y = obstacle_pos(2) + obstacle_radius*sin(theta_obs);

safe_x = obstacle_pos(1) + safe_radius*cos(theta_obs);
safe_y = obstacle_pos(2) + safe_radius*sin(theta_obs);

h_obs = fill(obs_x, obs_y, [0.75 0.75 0.75], ...
    'EdgeColor', 'k', ...
    'LineWidth', 1.5);

h_safe = plot(safe_x, safe_y, 'r--', 'LineWidth', 1.8);

% ============================================================
% Figure settings
% ============================================================
xlabel('x [m]');
ylabel('y [m]');
title('NMPC Mobile Robot Animation with Simulated LiDAR');

xlim([-0.5, 5.7]);
ylim([-0.5, 5.7]);

% ============================================================
% Robot shape
% ============================================================
L = 0.35;   % robot length
W = 0.22;   % robot width

% Triangle robot in local frame
robot_shape = [ L,    0;
               -L/2,  W/2;
               -L/2, -W/2]';

% Graphics objects
h_robot = patch(0, 0, 'b');
h_traj = plot(NaN, NaN, 'b', 'LineWidth', 2.5);

% LiDAR graphics
h_lidar_rays = plot(NaN, NaN, 'c-', 'LineWidth', 0.6);
h_lidar_hits = plot(NaN, NaN, 'm.', 'MarkerSize', 10);

legend([h_path, h_obs, h_safe, h_traj, h_start, h_goal, h_robot, h_lidar_rays, h_lidar_hits], ...
    {'Reference path', 'World obstacle', 'Safety boundary', ...
     'Robot trajectory', 'Start', 'Goal', 'Robot', ...
     'LiDAR rays', 'LiDAR hits'}, ...
    'Location', 'best');

% ============================================================
% Animation loop
% ============================================================
for k = 1:size(X_hist, 2)

    x = X_hist(1,k);
    y = X_hist(2,k);
    theta = X_hist(3,k);

    % --------------------------------------------------------
    % Update robot triangle
    % --------------------------------------------------------
    R = [cos(theta), -sin(theta);
         sin(theta),  cos(theta)];

    robot_world = R * robot_shape + [x; y];

    set(h_robot, ...
        'XData', robot_world(1,:), ...
        'YData', robot_world(2,:));

    % --------------------------------------------------------
    % Update robot trajectory
    % --------------------------------------------------------
    set(h_traj, ...
        'XData', X_hist(1,1:k), ...
        'YData', X_hist(2,1:k));

    % --------------------------------------------------------
    % Simulate and draw LiDAR
    % --------------------------------------------------------
    scan = simulate_lidar(X_hist(:,k), cfg);

    ray_x = [];
    ray_y = [];

    valid_idx = find(scan.valid);

    % Reduce number of drawn rays to keep animation clean
    valid_idx = valid_idx(1:3:end);

    for j = valid_idx

        ray_angle_world = theta + scan.angles(j);

        p_hit = [x; y] + scan.ranges(j) * ...
            [cos(ray_angle_world); sin(ray_angle_world)];

        ray_x = [ray_x, x, p_hit(1), NaN];
        ray_y = [ray_y, y, p_hit(2), NaN];

    end

    set(h_lidar_rays, ...
        'XData', ray_x, ...
        'YData', ray_y);

    if ~isempty(scan.points_world)
        set(h_lidar_hits, ...
            'XData', scan.points_world(1,:), ...
            'YData', scan.points_world(2,:));
    else
        set(h_lidar_hits, ...
            'XData', NaN, ...
            'YData', NaN);
    end

    drawnow;
    pause(0.03);
end

end
