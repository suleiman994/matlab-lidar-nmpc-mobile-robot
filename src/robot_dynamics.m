function x_next = robot_dynamics(x, u, Ts)
% Discrete-time unicycle robot model
%
% State:
%   x = [px; py; theta]
%
% Control:
%   u = [v; omega]

px = x(1);
py = x(2);
theta = x(3);

v = u(1);
omega = u(2);

px_next = px + Ts * v * cos(theta);
py_next = py + Ts * v * sin(theta);
theta_next = theta + Ts * omega;

theta_next = atan2(sin(theta_next), cos(theta_next));

x_next = [px_next; py_next; theta_next];

end
