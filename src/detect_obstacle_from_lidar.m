function obs = detect_obstacle_from_lidar(scan, cfg)
% Detect circular obstacle from LiDAR hit points.
%
% This is a simple perception block.
% It estimates obstacle center and radius from LiDAR points.
%
% Output:
%   obs.detected = true/false
%   obs.pos      = estimated obstacle center
%   obs.radius   = estimated obstacle radius

obs.detected = false;
obs.pos = [NaN; NaN];
obs.radius = NaN;

points = scan.points_world;

if size(points, 2) < cfg.min_lidar_hits
    return;
end

x = points(1,:)';
y = points(2,:)';

% Circle fitting:
% x^2 + y^2 + D*x + E*y + F = 0

A = [x, y, ones(size(x))];
b = -(x.^2 + y.^2);

params = A \ b;

D = params(1);
E = params(2);
F = params(3);

cx = -D/2;
cy = -E/2;

radius_sq = (D^2 + E^2)/4 - F;

if radius_sq <= 0
    return;
end

r = sqrt(radius_sq);

% Basic sanity check
if r < 0.1 || r > 2.0
    return;
end

obs.detected = true;
obs.pos = [cx; cy];
obs.radius = r;

end
