# Navigating the dungeon in MuJoCo

- **Author and date** - Daniel Goldbach · 2 December 2026

## 1. Problem and simulator

The objective of this assignment is to simulate a robot navigating a simple environment including moving obstacles. This is done using the MuJoCo physics engine.

The environment the working in consists of rooms connected by corridors, arranged on a grid of 2m tiles. 

Moving cylinders travel at 0.5 m/s and bounce off the walls, creating dynamic obstacles for the robot. 

The robot is placed on a blue tile, with a random heiding. It receives left and right wheel velocities and exposes several simulated laser- range sensors.

The following image illustrates the dungeon environment, including its start and end tiles.

![image](data/dungeon.png)

### Provided starter by the assignment
The generation of this dungeon is handled in [dungeon.py](project/dungeon.py).

The entry point of the program is provided in [simulate.py](project/simulate.py). The class sets up the basic MuJoCo simulation, and places the generated dungeon into the scene. 
It also adds the dynamicly moving obstacles and loads the selected controller.

At every physics step it applies the wheel commands received by the controller, checks whether the robot reaches the goal and update the motion and wall bounces of the obstacles.

### Scope

The remaining tasks boils down to implementing a suitable controller that returns wheel speeds using the following information:

- `tiles` map
- finish position
- current position and orientation of the robot
- 19 forward laser-range measurements
- 3 sonar range measurements
- IMU acceleration, angular velocity and orientation
- simulation time
- wheel actuators

This is the information availible to the controller, not necessarily all is used.

### Requirements

During implementation, my aim was to broadly check the following requirements in ranked order:

1. Reach the goal
2. Avoid walls
3. Minimize the travel time
4. Avoid obstacles

Note that not all requirements are met in every map. Notably the obstacle avoidance is very limited.

The goal (finish tile) is considered reached, if the robot is within 0.35m of its center.

<!--
- Introduce the MuJoCo TIAGo base. It starts on a blue tile with a random heading and receives left and right wheel velocities in rad/s. The simulator recognizes arrival when the base center comes within 0.5 m of the red finish center.
- Describe the default dungeon as rooms joined by corridors on a grid of 2 m tiles. Cylinders move at 0.5 m/s and bounce off walls. Explain which information is available at startup (tile map and endpoints) and which the controller reads as it drives (simulated base pose and laser ranges).
- State the requirements in priority order: complete each generated layout without touching walls or moving obstacles, then minimize simulated travel time. Explain how a collision-free arrival will be scored.
- **Figure 1 to capture** - Annotate a simulator screenshot with the seed, start, finish, TIAGo, a corridor and a moving cylinder. Use a second close-up if the robot is hard to see at dungeon scale.

-->

## 2. System overview

The following UML sequence diagram illustrates the execution flow of the implemented controller at [my_robot.py](project/my_robot.py):

![image](data/sequence.svg)


<!-- - Read the top row once at startup. Follow the feedback loop below it for one simulation step.

```mermaid
flowchart TD
    M[Tile map + start and finish] -\-> A[Four-connected A*]
    A -\-> W[Keep endpoints and turns as waypoints]
    W -\-> P[Select pursuit target]
    B[Base position and yaw] -\-> P
    P -\-> H[Compute heading error and curvature]
    P -\-> S[Limit forward speed]
    L[Seven forward laser ranges] -\-> S
    H -\-> C[Choose alignment or tracking command]
    S -\-> C
    C -\-> K[Convert linear and angular velocity to wheel speeds]
    K -\-> F[MuJoCo advances robot and moving obstacles]
    F -\-> B
    F -\-> L
```

- Walk through a doorway encounter. The map supplies the route through the door, the pose determines the steering target, and the nearest forward return can slow or stop both wheels. When clearance returns, the controller continues along its existing route.

-->

## 3. Decisions and evidence

### Route planning algorithm

**Context and options** 

As the requirements allow the controller to access the map, global planning was an option. 
Options included:
    - PRM (Probabilistic Roadmap Method) 
    - Voronoi roadmap planner 
    - RRT (Rapidly-exploring Random Tree) 
    - RRT*
    - Informed RRT*
    - A*
    - Dijkstra’s algorithm 

**Choice and rationale** 

I chose A* as I had access to an implementation that works nicely with the tile layout from a previous assignment. 

**Consequences** .

The choice worked out really well, without needing much adaption for the task, although relying on global planning only severely limits object avoidance.

### How to make pure pursuit work with corners

**Context** 
During the creation of the metric map, adjacent segments with equal orientation are combined. Segments with differing orientation are however stored separately. This creates challanges for the pure pursuit algorithm, as the lookahead point cannot smoothly travel over corners.

**Choice and rationale**
If the robots projected position onto the segment is within 0.5m of the corner, the lookahead point is moved onto the next segment. 
**Consequences** 

This implementation smoothed the corners, however realignings do still need to happen, slowing down the run.

### How to avoid the robot getting stuck because it's turn radius is too big?

**Context** 
On test runs the robot repeatetly got stuck, as it tried to follow a curve in an arc that collided with the map.
**Choice and rationale** 
If the the absolute angle between the robot’s current heading and the intended heading exceeds the active threshold, the robot realigns itself on reduced forward speed.
**Consequence**  
I did not record runs where the robot got stuck due to a too wide turn radius. However realignings do slow down the runs significantly.

### Object avoidance

**Context and options** 
One of the requirements of this assignment is object avoidance. There are numerous way to implement object avoidance. 

    Options:
    - local replanning (hybrid approach)
    - stop if object is nearer than a certain threshhold




**Choice and rationale** 

I spend a considerable amount of time trying to implement a local replanning. However i encountered the following problem:

When a robot encounters an obstacle, a local map is drawn using the information from the dungion. On this map, regions where the sensors detected obstacles that were too close will be blocked.

Using this enriched map, replan from the current position to the border of the map where the global path continues.

While this hybrid approach could work for other scenarios, it performs terribly on the dungeon maps as especially in narrow corridors, the moving obstancles tend to bounce between the borders. 
In this scenario no replan is valid for long enough for the robot to be able to pursue it, causing the robot to get stuck on a majority of runs.

Thus I settled on the somewhat naive object avoidance, that simply stops the robot if any of the forward facing sensors report an obstacle nearer than a certain threshhold.

**Evidence and consequence** 

While this approach allows the Robot to finish most of the runs, it does also allow collisions.

The moving obstacles can, and do bounce of walls in such a way, that they move in the direction of the robot. As its programmed response is to simply stop, collisions are not preventable.



## 4. Evaluation

I ran each controller on the same 28 seeds (0–25, 42, 123), using the standard 4 × 3-cell dungeon, cylinders moving at 0.5 m/s, and a 300 s simulated cutoff. A clean finish means reaching within 0.5 m of the goal without hitting a wall or moving obstacle.

| Controller | Reached goal | Clean finishes | Clean time median / p90 (s) | Wall / cylinder episodes |
| --- | ---: | ---: | ---: | ---: |
| Final | 25/28 | 19/28 (67.9%) | 85.73 / 187.83 | 0 / 10 |
| Supplied reactive baseline | 1/28 | 0/28 (0.0%) | — | 453 / 15 |
| Final with segment-limited lookahead | 25/28 | 15/28 (53.6%) | 85.07 / 145.97 | 0 / 17 |
| Final with stationary realignment | 21/28 | 13/28 (46.4%) | 89.75 / 270.58 | 0 / 27 |

![*Seed 8 reached the goal in 26.89 s.*](data/evaluation-seed-8.png)

*Seed 8 reached the goal in 26.89 s.*

![*Seed 6 reached the goal in 182.75 s.](data/evaluation-seed-6.png)

*Seed 6 reached the goal in 182.75 s.

![*Seed 10 timed out 46.52 m from the goal.](data/evaluation-seed-10.png)

*Seed 10 timed out 46.52 m from the goal.


Note that these plots were generated with the help of an AI Agent. 

## 5. Retrospective

In retroperspective I should have abandoned the idea of local replanning earlier, as it is pretty obvious that such an approach would not work on the maps without possibly very complicated algorithms.

## 6. References

[PythonRobotics A* source at the adapted revision](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/PathPlanning/AStar/a_star.py)

[Robot Proving Grounds pure pursuit tutorial](https://existentialrobotics.org/RobotProvingGrounds/algorithms/control/content/pure_pursuit)

[MuJoCo documentation](https://mujoco.readthedocs.io/)

[TIAGo model notes](robots/pal_tiago_base/README.md)

[Simulator](project/simulate.py)

[Controller](project/my_robot.py)

