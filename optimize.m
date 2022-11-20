
%sampling time
h = 1;
%episode length
T = 50;

%cyan
xi1 = [0.92;3.8];
% xi1 = [5.0;3.6];
xf1 = [-1.158;1.31];

%green
xi2 = [5.5;1];
xf2 = [-1;2];

%magenta
xi3 = [2.5;1];
xf3 = [-0.8;2.4];


robot_obs_clearance = 1;
robot_robot_clearance = 0.3;
speed_limit = 0.15;
[x1,v1,a1,x2,v2,a2,x3,v3,a3] = optimize_robots_path(As,bs,xi1,xf1,xi2,xf2,xi3,xf3,h,T,robot_obs_clearance,robot_robot_clearance,speed_limit);

interactive = 1;
%show_obstacles_and_ellipsoids(As,bs,obstacles);
plot_robots_paths(interactive,x1,x2,x3);
