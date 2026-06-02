clear; clc; close all;

addpath('src');
addpath('configs');

cfg = nmpc_config();

nx = 3;
nu = 2;

X_hist = zeros(nx, cfg.n_steps + 1);
U_hist = zeros(nu, cfg.n_steps);

% Optional histories for debugging LiDAR/perception
obs_detected_hist = false(1, cfg.n_steps);
obs_pos_hist = NaN(2, cfg.n_steps);
obs_radius_hist = NaN(1, cfg.n_steps);

x = cfg.x0;
X_hist(:,1) = x;

t = 0:cfg.Ts:cfg.sim_time;

% Initial control guess
U_guess = zeros(cfg.N * nu, 1);

for i = 1:cfg.N
    U_guess(2*i-1) = cfg.v_ref;  % v
    U_guess(2*i)   = 0.15;       % omega bias عشان يختار جهة حول العائق
end

u_prev = [0; 0];

last_k = cfg.n_steps;

for k = 1:cfg.n_steps

    distance_to_goal = norm(x(1:2) - cfg.goal_pos);

    if distance_to_goal < cfg.goal_tolerance
        fprintf('Goal reached at step %d, time %.2f s\n', k, t(k));
        last_k = k;
        break;
    end

    % ========================================================
    % 1) Simulate LiDAR scan from current robot pose
    % ========================================================
    scan = simulate_lidar(x, cfg);

    % ========================================================
    % 2) Detect obstacle from LiDAR points
    % ========================================================
    obs = detect_obstacle_from_lidar(scan, cfg);

    obs_detected_hist(k) = obs.detected;

    if obs.detected
        obs_pos_hist(:,k) = obs.pos;
        obs_radius_hist(k) = obs.radius;
    end

    % ========================================================
    % 3) Solve NMPC using detected obstacle
    % ========================================================
    [u, U_opt, exitflag] = solve_nmpc(x, U_guess, u_prev, cfg, obs);

    % ========================================================
    % 4) Apply first optimal control to robot model
    % ========================================================
    x = robot_dynamics(x, u, cfg.Ts);

    X_hist(:,k+1) = x;
    U_hist(:,k) = u;

    u_prev = u;

    % Shift optimal control sequence for next iteration
    U_guess = [U_opt(3:end); U_opt(end-1:end)];

    if obs.detected
        fprintf(['Step %3d | x = %.2f | y = %.2f | theta = %.2f | ', ...
                 'v = %.2f | w = %.2f | LiDAR obstacle = YES | obs = [%.2f, %.2f]\n'], ...
            k, x(1), x(2), x(3), u(1), u(2), obs.pos(1), obs.pos(2));
    else
        fprintf(['Step %3d | x = %.2f | y = %.2f | theta = %.2f | ', ...
                 'v = %.2f | w = %.2f | LiDAR obstacle = NO\n'], ...
            k, x(1), x(2), x(3), u(1), u(2));
    end

    if exitflag <= 0
        fprintf('Warning: NMPC failed at step %d\n', k);
    end
end

% Trim histories
X_hist = X_hist(:,1:last_k);
U_hist = U_hist(:,1:last_k-1);
t = t(1:last_k);

obs_detected_hist = obs_detected_hist(1:last_k-1);
obs_pos_hist = obs_pos_hist(:,1:last_k-1);
obs_radius_hist = obs_radius_hist(1:last_k-1);

% Plot normal results
plot_results(t, X_hist, U_hist, cfg);

% Animate simple robot
animate_robot(X_hist, cfg);

% Final summary
final_distance = norm(X_hist(1:2,end) - cfg.goal_pos);

fprintf('\n========== NMPC + Simulated LiDAR Finished ==========\n');
fprintf('Final x: %.4f m\n', X_hist(1,end));
fprintf('Final y: %.4f m\n', X_hist(2,end));
fprintf('Final theta: %.4f rad\n', X_hist(3,end));
fprintf('Distance to goal: %.4f m\n', final_distance);
fprintf('LiDAR detections: %d / %d steps\n', sum(obs_detected_hist), length(obs_detected_hist));
fprintf('Results saved in results/ folder.\n');
