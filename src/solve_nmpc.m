function [u_opt, U_opt, exitflag] = solve_nmpc(x0, U_guess, u_prev, cfg, obs)
% Solve NMPC path tracking problem using fmincon
%
% This version uses obstacle information detected from simulated LiDAR:
%   obs.detected
%   obs.pos
%   obs.radius

N = cfg.N;

% ============================================================
% Bounds on control inputs
% ============================================================
lb = zeros(2*N, 1);
ub = zeros(2*N, 1);

for i = 1:N
    lb(2*i-1) = cfg.v_min;
    ub(2*i-1) = cfg.v_max;

    lb(2*i) = cfg.w_min;
    ub(2*i) = cfg.w_max;
end

% ============================================================
% Cost and nonlinear constraints
% ============================================================
cost_fun = @(U) nmpc_cost(U, x0, u_prev, cfg, obs);
nonlcon_fun = @(U) obstacle_constraint(U, x0, cfg, obs);

options = optimoptions('fmincon', ...
    'Display', 'off', ...
    'Algorithm', 'sqp', ...
    'MaxIterations', 200, ...
    'MaxFunctionEvaluations', 20000, ...
    'ConstraintTolerance', 1e-4, ...
    'OptimalityTolerance', 1e-4, ...
    'StepTolerance', 1e-6);

[U_opt, ~, exitflag] = fmincon(cost_fun, U_guess, ...
    [], [], [], [], lb, ub, nonlcon_fun, options);

if exitflag <= 0
    warning('NMPC solver failed. Using previous guess.');
    U_opt = U_guess;
end

u_opt = U_opt(1:2);

end


% ============================================================
% Cost function
% ============================================================
function J = nmpc_cost(U, x0, u_prev_real, cfg, obs)

x = x0;
J = 0;
u_prev = u_prev_real;

% Current progress on reference path
p0 = x0(1:2);
s0 = dot(p0 - cfg.path_start, cfg.path_dir);
s0 = max(0, min(cfg.path_len, s0));

for i = 1:cfg.N

    v = U(2*i-1);
    w = U(2*i);
    u = [v; w];

    % Predict robot state
    x = robot_dynamics(x, u, cfg.Ts);

    % Reference point ahead on the path
    s_ref = s0 + i * cfg.v_ref * cfg.Ts;
    s_ref = max(0, min(cfg.path_len, s_ref));

    p_ref = cfg.path_start + s_ref * cfg.path_dir;

    % Slow down near goal
    distance_remaining = cfg.path_len - s_ref;

    if distance_remaining < 0.8
        v_des = cfg.v_ref * distance_remaining / 0.8;
    else
        v_des = cfg.v_ref;
    end

    v_des = max(0, v_des);

    % Tracking errors
    pos_error = x(1:2) - p_ref;
    theta_error = angle_wrap(x(3) - cfg.theta_ref);

    % Smoothness
    du = u - u_prev;

    % ========================================================
    % Obstacle soft penalty from LiDAR-detected obstacle
    % ========================================================
    obstacle_penalty = 0;

    if obs.detected
        dist_to_obstacle = norm(x(1:2) - obs.pos);
        safe_distance = obs.radius + cfg.safe_margin;

        if dist_to_obstacle < safe_distance + 0.4
            obstacle_penalty = cfg.Q_obstacle * ...
                (safe_distance + 0.4 - dist_to_obstacle)^2;
        end
    end

    % Total stage cost
    J = J ...
        + cfg.Q_pos * (pos_error' * pos_error) ...
        + cfg.Q_theta * theta_error^2 ...
        + cfg.R_speed * (v - v_des)^2 ...
        + cfg.R_v * v^2 ...
        + cfg.R_w * w^2 ...
        + cfg.R_dv * du(1)^2 ...
        + cfg.R_dw * du(2)^2 ...
        + obstacle_penalty;

    u_prev = u;
end

% Terminal cost
terminal_error = x(1:2) - cfg.goal_pos;
J = J + cfg.Q_terminal * (terminal_error' * terminal_error);

end


% ============================================================
% Hard nonlinear obstacle constraint
% ============================================================
function [c, ceq] = obstacle_constraint(U, x0, cfg, obs)

ceq = [];

% If LiDAR did not detect an obstacle, do not impose obstacle constraint
if ~obs.detected
    c = [];
    return;
end

x = x0;
N = cfg.N;

safe_distance = obs.radius + cfg.safe_margin;

c = zeros(N, 1);

for i = 1:N

    v = U(2*i-1);
    w = U(2*i);
    u = [v; w];

    x = robot_dynamics(x, u, cfg.Ts);

    dist_sq = sum((x(1:2) - obs.pos).^2);

    % fmincon requires c(U) <= 0
    % We want distance >= safe_distance
    % Therefore:
    % safe_distance^2 - distance^2 <= 0

    c(i) = safe_distance^2 - dist_sq;
end

end


% ============================================================
% Angle wrapping
% ============================================================
function a = angle_wrap(a)
a = atan2(sin(a), cos(a));
end
