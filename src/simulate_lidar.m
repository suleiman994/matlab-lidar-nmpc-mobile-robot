function scan = simulate_lidar(x, cfg)
% Simulate a 2D LiDAR mounted on a mobile robot.
%
% The world contains one circular obstacle.
% The LiDAR returns range measurements around the robot.
%
% State:
%   x = [px; py; theta]
%
% Output:
%   scan.angles       angles in robot frame
%   scan.ranges       measured ranges
%   scan.valid        true if ray hits obstacle
%   scan.points_world detected points in world frame

px = x(1);
py = x(2);
theta_robot = x(3);

origin = [px; py];

angles = linspace(-cfg.lidar_fov/2, cfg.lidar_fov/2, cfg.lidar_num_rays);
ranges = cfg.lidar_max_range * ones(size(angles));
valid = false(size(angles));

points_world = [];

c = cfg.world_obstacle_pos;
r_obs = cfg.world_obstacle_radius;

for i = 1:length(angles)

    ray_angle_world = theta_robot + angles(i);

    d = [cos(ray_angle_world); sin(ray_angle_world)];

    % Ray-circle intersection:
    % || origin + s*d - c ||^2 = r_obs^2

    oc = origin - c;

    a = dot(d, d);
    b = 2 * dot(oc, d);
    cc = dot(oc, oc) - r_obs^2;

    disc = b^2 - 4*a*cc;

    if disc >= 0
        s1 = (-b - sqrt(disc)) / (2*a);
        s2 = (-b + sqrt(disc)) / (2*a);

        candidates = [s1, s2];
        candidates = candidates(candidates > 0);

        if ~isempty(candidates)
            s = min(candidates);

            if s <= cfg.lidar_max_range
                ranges(i) = s;
                valid(i) = true;

                p_hit = origin + s*d;
                points_world = [points_world, p_hit];
            end
        end
    end
end

scan.angles = angles;
scan.ranges = ranges;
scan.valid = valid;
scan.points_world = points_world;

end
