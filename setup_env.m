clear
clc
% 
number_of_obstacles_per_cluster = 40;
obstacles = generate_obstacles(number_of_obstacles_per_cluster);

useDBSCAN = 1;
[obs_lst1,obs_lst2,obs_lst3] = cluster_obstacles(obstacles,useDBSCAN);

%off obstacles ellipsoid radius ( the smaller the radius, the wider the
%ellipsoid. 
radius_factor = 0.7;
[As,bs] = fit_ellipsoids(obs_lst1,obs_lst2,obs_lst3,radius_factor);

show_obstacles_and_ellipsoids(As,bs,obstacles);
