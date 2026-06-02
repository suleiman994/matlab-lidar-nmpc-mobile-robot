clear; clc; close all;

% ============================================================
% Toolbox-based mobile robot visualization demo with obstacle
% Robotics System Toolbox
%
% Controller: Pure Pursuit
% Robot model: Differential Drive Kinematics
% Sensor: Simulated 2D LiDAR
%
% NOTE:
% This demo is for visualization only.
% The controller here is Pure Pursuit, not NMPC.
% The LiDAR is visualized, but the path is still predefined by waypoints.
% ============================================================

if ~exist('results', 'dir')
    mkdir('results');
end

% ------------------------------------------------------------
% Obstacle definition in the world
% ------------------------------------------------------------
obstacle_pos = [2.5; 2.5];
obstacle_radius = 0.45;
safe_margin = 0.25;
safe_radius = obstacle_radius + safe_margin;

% ------------------------------------------------------------
% Simulated LiDAR configuration
% ------------------------------------------------------------
lidar_max_range = 4.0;
lidar_fov = 2*pi;
lidar_num_rays = 181;
lidar_angles = linspace(-lidar_fov/2, lidar_fov/2, lidar_num_rays);

% ------------------------------------------------------------
% Reference path avoiding the obstacle
% Important:
%   In this toolbox demo, obstacle avoidance comes from the waypoints.
%   The controller follows this path. It does not plan around the obstacle.
% ------------------------------------------------------------
path = [0.0 0.0;
        0.8 0.4;
        1.2 1.2;
        1.2 3.6;
        2.4 4.5;
        3.8 4.9;
        5.0 5.0];

robotInitialLocation = path(1,:);
robotGoal = path(end,:);

initialOrientation = atan2(path(2,2)-path(1,2), ...
                           path(2,1)-path(1,1));

robotCurrentPose = [robotInitialLocation initialOrientation]';

% ------------------------------------------------------------
% Differential-drive robot model
% ------------------------------------------------------------
robot = differentialDriveKinematics( ...
    'TrackWidth', 0.6, ...
    'VehicleInputs', 'VehicleSpeedHeadingRate');

% ------------------------------------------------------------
% Pure Pursuit controller
% ------------------------------------------------------------
controller = controllerPurePursuit;
controller.Waypoints = path;
controller.DesiredLinearVelocity = 0.45;
controller.MaxAngularVelocity = 1.2;
controller.LookaheadDistance = 0.35;

% ------------------------------------------------------------
% Simulation settings
% ------------------------------------------------------------
sampleTime = 0.1;
goalRadius = 0.12;
distanceToGoal = norm(robotCurrentPose(1:2)' - robotGoal);

poseHistory = robotCurrentPose';
controlHistory = [];
minLidarRangeHistory = [];

frameSize = robot.TrackWidth / 0.8;

% ------------------------------------------------------------
% Figure setup
% ------------------------------------------------------------
figure('Name', 'Toolbox Mobile Robot Demo with Simulated LiDAR');

while distanceToGoal > goalRadius

    % --------------------------------------------------------
    % 1) Controller computes linear and angular velocity
    % --------------------------------------------------------
    [v, omega] = controller(robotCurrentPose);

    % --------------------------------------------------------
    % 2) Differential-drive kinematics
    % --------------------------------------------------------
    vel = derivative(robot, robotCurrentPose, [v omega]);

    % --------------------------------------------------------
    % 3) Update robot pose
    % --------------------------------------------------------
    robotCurrentPose = robotCurrentPose + vel * sampleTime;

    % Wrap heading angle to [-pi, pi]
    robotCurrentPose(3) = atan2(sin(robotCurrentPose(3)), ...
                                cos(robotCurrentPose(3)));

    % --------------------------------------------------------
    % 4) Simulate LiDAR scan from current pose
    % --------------------------------------------------------
    [ranges, hitPoints] = simulate_lidar_circle( ...
        robotCurrentPose, ...
        obstacle_pos, ...
        obstacle_radius, ...
        lidar_angles, ...
        lidar_max_range);

    validHit = ranges < lidar_max_range;

    if any(validHit)
        minLidarRangeHistory = [minLidarRangeHistory; min(ranges(validHit))];
    else
        minLidarRangeHistory = [minLidarRangeHistory; lidar_max_range];
    end

    % --------------------------------------------------------
    % 5) Store history
    % --------------------------------------------------------
    poseHistory = [poseHistory; robotCurrentPose'];
    controlHistory = [controlHistory; v omega];

    distanceToGoal = norm(robotCurrentPose(1:2)' - robotGoal);

    % --------------------------------------------------------
    % 6) Visualization
    % --------------------------------------------------------
    clf;
    hold on;
    grid on;
    axis equal;

    % Reference path
    h_path = plot(path(:,1), path(:,2), 'k--o', ...
        'LineWidth', 1.8, ...
        'MarkerSize', 5);

    % Robot trajectory
    h_traj = plot(poseHistory(:,1), poseHistory(:,2), 'b', ...
        'LineWidth', 2.5);

    % Start and goal
    h_start = plot(robotInitialLocation(1), robotInitialLocation(2), ...
        'go', 'MarkerSize', 10, 'LineWidth', 2);

    h_goal = plot(robotGoal(1), robotGoal(2), ...
        'rx', 'MarkerSize', 12, 'LineWidth', 2);

    % Obstacle and safety boundary
    th = linspace(0, 2*pi, 150);

    obs_x = obstacle_pos(1) + obstacle_radius*cos(th);
    obs_y = obstacle_pos(2) + obstacle_radius*sin(th);

    safe_x = obstacle_pos(1) + safe_radius*cos(th);
    safe_y = obstacle_pos(2) + safe_radius*sin(th);

    h_obs = fill(obs_x, obs_y, [0.75 0.75 0.75], ...
        'EdgeColor', 'k', ...
        'LineWidth', 1.5);

    h_safe = plot(safe_x, safe_y, 'r--', 'LineWidth', 1.8);

    % --------------------------------------------------------
    % Draw LiDAR rays that hit the obstacle
    % --------------------------------------------------------
    ray_x = [];
    ray_y = [];

    hitIndices = find(validHit);

    % Reduce drawn rays for clean visualization
    hitIndices = hitIndices(1:3:end);

    for j = hitIndices
        ray_x = [ray_x, robotCurrentPose(1), hitPoints(1,j), NaN];
        ray_y = [ray_y, robotCurrentPose(2), hitPoints(2,j), NaN];
    end

    h_lidar_rays = plot(ray_x, ray_y, 'c-', 'LineWidth', 0.8);

    if any(validHit)
        h_lidar_hits = plot(hitPoints(1,validHit), hitPoints(2,validHit), ...
            'm.', 'MarkerSize', 10);
    else
        h_lidar_hits = plot(NaN, NaN, 'm.', 'MarkerSize', 10);
    end

    % --------------------------------------------------------
    % Robot mesh from Robotics System Toolbox
    % Fallback to triangle if mesh plotting fails
    % --------------------------------------------------------
    plotTrVec = [robotCurrentPose(1:2); 0];
    plotRot = axang2quat([0 0 1 robotCurrentPose(3)]);

    try
        plotTransforms(plotTrVec', plotRot, ...
            'MeshFilePath', 'groundvehicle.stl', ...
            'Parent', gca, ...
            'View', '2D', ...
            'FrameSize', frameSize);
    catch
        draw_robot_triangle(robotCurrentPose);
    end

    title('Toolbox Demo: Mobile Robot Path Following with Simulated LiDAR');
    xlabel('x [m]');
    ylabel('y [m]');

    legend([h_path, h_traj, h_start, h_goal, h_obs, h_safe, h_lidar_rays, h_lidar_hits], ...
        {'Reference path', ...
         'Robot trajectory', ...
         'Start', ...
         'Goal', ...
         'Obstacle', ...
         'Safety boundary', ...
         'LiDAR rays', ...
         'LiDAR hits'}, ...
        'Location', 'best');

    xlim([-0.5 5.7]);
    ylim([-0.5 5.7]);

    drawnow;
    pause(sampleTime);
end

saveas(gcf, 'results/toolbox_lidar_demo_final_frame.png');

% ------------------------------------------------------------
% Plot controls after animation
% ------------------------------------------------------------
t = 0:sampleTime:sampleTime*(size(controlHistory,1)-1);

figure;
plot(t, controlHistory(:,1), 'b', 'LineWidth', 2);
hold on;
plot(t, controlHistory(:,2), 'r', 'LineWidth', 2);
grid on;
xlabel('Time [s]');
ylabel('Control input');
legend('v [m/s]', '\omega [rad/s]', 'Location', 'best');
title('Pure Pursuit Control Inputs');

saveas(gcf, 'results/toolbox_controls.png');

% ------------------------------------------------------------
% Plot obstacle clearance
% ------------------------------------------------------------
dist_to_obstacle = zeros(size(poseHistory,1), 1);

for k = 1:size(poseHistory,1)
    dist_to_obstacle(k) = norm(poseHistory(k,1:2)' - obstacle_pos);
end

t_pose = 0:sampleTime:sampleTime*(size(poseHistory,1)-1);

figure;
plot(t_pose, dist_to_obstacle, 'b', 'LineWidth', 2);
hold on;
yline(safe_radius, 'r--', 'LineWidth', 2);
grid on;
xlabel('Time [s]');
ylabel('Distance [m]');
legend('Distance to obstacle', 'Minimum safe distance', ...
       'Location', 'best');
title('Obstacle Clearance');

saveas(gcf, 'results/toolbox_obstacle_clearance.png');

% ------------------------------------------------------------
% Plot LiDAR minimum range
% ------------------------------------------------------------
figure;
plot(t, minLidarRangeHistory, 'b', 'LineWidth', 2);
grid on;
xlabel('Time [s]');
ylabel('Minimum LiDAR range [m]');
title('Minimum Simulated LiDAR Range');

saveas(gcf, 'results/toolbox_lidar_min_range.png');

% ------------------------------------------------------------
% Final summary
% ------------------------------------------------------------
fprintf('\n========== Toolbox Demo Finished ==========\n');
fprintf('Final x: %.3f\n', robotCurrentPose(1));
fprintf('Final y: %.3f\n', robotCurrentPose(2));
fprintf('Final theta: %.3f\n', robotCurrentPose(3));
fprintf('Distance to goal: %.3f\n', distanceToGoal);
fprintf('Minimum obstacle distance: %.3f\n', min(dist_to_obstacle));
fprintf('Required safe distance: %.3f\n', safe_radius);
fprintf('Minimum LiDAR range: %.3f\n', min(minLidarRangeHistory));

if min(dist_to_obstacle) >= safe_radius
    fprintf('Safety result: SAFE\n');
else
    fprintf('Safety result: UNSAFE - robot entered safety boundary\n');
end

fprintf('Saved results in results/ folder.\n');


% ============================================================
% Local function: simulated 2D LiDAR for a circular obstacle
% ============================================================
function [ranges, hitPoints] = simulate_lidar_circle(pose, obstacle_pos, obstacle_radius, angles, max_range)

px = pose(1);
py = pose(2);
theta = pose(3);

origin = [px; py];

ranges = max_range * ones(size(angles));
hitPoints = NaN(2, length(angles));

for i = 1:length(angles)

    ray_angle = theta + angles(i);
    d = [cos(ray_angle); sin(ray_angle)];

    c = obstacle_pos;
    oc = origin - c;

    % Ray-circle intersection:
    % || origin + s*d - c ||^2 = r^2

    a = dot(d, d);
    b = 2 * dot(oc, d);
    cc = dot(oc, oc) - obstacle_radius^2;

    disc = b^2 - 4*a*cc;

    if disc >= 0
        s1 = (-b - sqrt(disc)) / (2*a);
        s2 = (-b + sqrt(disc)) / (2*a);

        candidates = [s1, s2];
        candidates = candidates(candidates > 0);

        if ~isempty(candidates)
            s = min(candidates);

            if s <= max_range
                ranges(i) = s;
                hitPoints(:,i) = origin + s*d;
            end
        end
    end
end

end


% ============================================================
% Local function: fallback triangle robot
% ============================================================
function draw_robot_triangle(pose)

x = pose(1);
y = pose(2);
theta = pose(3);

L = 0.35;
W = 0.22;

robot_shape = [ L,    0;
               -L/2,  W/2;
               -L/2, -W/2]';

R = [cos(theta), -sin(theta);
     sin(theta),  cos(theta)];

robot_world = R * robot_shape + [x; y];

patch(robot_world(1,:), robot_world(2,:), 'b');

end
