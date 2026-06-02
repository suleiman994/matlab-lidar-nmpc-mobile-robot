function cfg = nmpc_config()
% NMPC configuration for 2D mobile robot with simulated LiDAR

% ============================================================
% Time and horizon
% ============================================================
cfg.Ts = 0.1;
cfg.N  = 25;

cfg.sim_time = 25;
cfg.n_steps = round(cfg.sim_time / cfg.Ts);

% ============================================================
% Robot initial state [x; y; theta]
% ============================================================
cfg.x0 = [0; 0; pi/4];

% ============================================================
% Goal and reference path
% ============================================================
cfg.goal_pos = [5; 5];

cfg.path_start = cfg.x0(1:2);
cfg.path_goal  = cfg.goal_pos;

cfg.path_vec = cfg.path_goal - cfg.path_start;
cfg.path_len = norm(cfg.path_vec);
cfg.path_dir = cfg.path_vec / cfg.path_len;

cfg.theta_ref = atan2(cfg.path_vec(2), cfg.path_vec(1));

% Desired forward speed
cfg.v_ref = 0.45;

% ============================================================
% Control constraints
% ============================================================
cfg.v_min = 0.0;
cfg.v_max = 0.7;

cfg.w_min = -0.9;
cfg.w_max =  0.9;

% ============================================================
% Cost weights
% ============================================================
cfg.Q_pos = 80;
cfg.Q_theta = 25;
cfg.Q_terminal = 400;

cfg.R_v = 0.05;
cfg.R_w = 0.2;

cfg.R_dv = 10;
cfg.R_dw = 6;

cfg.R_speed = 2;

% ============================================================
% World obstacle
% This is the real obstacle in the simulation world.
% LiDAR uses this to generate scan readings.
% NMPC should NOT directly use this; NMPC uses detected obs.
% ============================================================
cfg.world_obstacle_pos = [2.5; 2.5];
cfg.world_obstacle_radius = 0.45;

% ============================================================
% Simulated LiDAR sensor
% ============================================================
cfg.lidar_max_range = 4.0;
cfg.lidar_fov = 2*pi;
cfg.lidar_num_rays = 181;
cfg.min_lidar_hits = 5;

% ============================================================
% Safety and obstacle avoidance
% ============================================================
cfg.safe_margin = 0.25;
cfg.Q_obstacle = 1200;

% ============================================================
% Stop condition
% ============================================================
cfg.goal_tolerance = 0.08;

end
