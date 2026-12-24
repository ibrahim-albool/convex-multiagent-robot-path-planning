# Path Planning for Three Robots with Convex Optimization

Three robots cross a field of 120 obstacles without hitting them or each other. This problem is hard to solve directly. The project breaks it into simpler convex problems that a solver handles reliably.

<p align="center">
  <img src="media/three_robots.gif" alt="Three robots drive from start to goal between three groups of obstacles" width="640">
</p>

[Project page](https://ibrahim-albool.github.io/multi-robot-planning/) &nbsp;|&nbsp; [Paper](https://ibrahim-albool.github.io/multi-robot-planning/paper.pdf) &nbsp;|&nbsp; [More projects](https://ibrahim-albool.github.io)

## Results

The planned paths avoid every obstacle. No two robots get closer than 0.3, which is the limit set in `optimize.m`. All three pairs come close to the limit near the end, where the goals are close together.

<p align="center">
  <img src="media/distances.png" alt="Distance between each pair of robots over 50 time steps" width="700">
</p>

The animation and the plots on this page are drawn from the figures in the paper.

## How it works

<p align="center">
  <img src="media/steps.png" alt="Loose points, K-means result, DBSCAN result, and the fitted ellipses" width="700">
</p>

1. **Group the obstacles.** DBSCAN groups points that sit close together. It does not need to be told how many groups to find.
2. **Wrap each group.** A convex problem finds the smallest ellipse that holds each group with a margin around it. The robots then avoid three ellipses instead of 120 points.
3. **Plan all paths together.** The plan starts from straight lines. Each round solves a convex problem that pushes the paths out of the ellipses and keeps the robots apart. It repeats until the paths stop changing.
4. **Follow the paths.** An LQR controller turns the paths into commands for two-wheeled robots.

## Code

| File | What it does |
|---|---|
| `setup_env.m` | Creates the obstacles, groups them and fits the ellipses |
| `cluster_obstacles.m` | Obstacle grouping |
| `dbscan.m` | DBSCAN clustering, borrowed from [yogamardia/DBSCAN](https://github.com/yogamardia/DBSCAN) |
| `fit_ellipsoids.m` | Smallest ellipse around each group |
| `optimize.m` | Start points, goals and limits. Runs the planner |
| `optimize_robots_path.m` | The convex path planning problem |
| `control/` | Two-wheeled robot model and LQR controller |

## Running it

You need MATLAB with the Statistics and Machine Learning Toolbox, the Control System Toolbox and [CVX](https://cvxr.com/cvx/). Run these from the root folder, in order.

```matlab
addpath control
setup_env              % obstacles and ellipses
optimize               % plan the paths, press any key to step through them
build_control_actions  % follow the paths with LQR
```

The obstacles are random, so every run gives a different field.

The last figure of the paper adds noise to the robots. That noise is not in this version of the code.

## Credits

This was my course project in convex optimization at UNC Charlotte in 2022.

The DBSCAN function in `dbscan.m` is not my work. It is borrowed from [yogamardia/DBSCAN](https://github.com/yogamardia/DBSCAN), and the source is linked at the top of the file.
