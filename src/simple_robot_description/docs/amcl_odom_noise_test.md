# AMCL odometry noise test

## What this launch runs

`amcl_noise_test.launch.py` starts these processes together:

1. Gazebo and the robot
2. Ideal odometry on `/ground_truth/odom` (no TF)
3. `odom_noise_injector`
4. Noisy odometry on `/odom` and noisy `odom -> base_link` TF
5. map server with `map_1784967856.yaml`
6. AMCL
7. RViz

Only `odom_noise_injector` publishes `odom -> base_link`, so AMCL really uses
the noisy odometry. AMCL publishes `map -> odom` as its correction.

## Build

Run from `/home/yoz/learning_ros2`:

```bash
jb
source install/setup.bash
```

## Run

Level 0 is the baseline with no added error:

```bash
ros2 launch simple_robot_description amcl_noise_test.launch.py noise_level:=0
```

Level 1 enables the full configured error:

```bash
ros2 launch simple_robot_description amcl_noise_test.launch.py noise_level:=1
```

Intermediate levels are valid:

```bash
ros2 launch simple_robot_description amcl_noise_test.launch.py noise_level:=0.5
```

After RViz opens, use **2D Pose Estimate** once to give AMCL the robot's
initial pose on the map. Then drive with the existing `/cmd_vel` input.

To run without Gazebo's GUI or RViz:

```bash
ros2 launch simple_robot_description amcl_noise_test.launch.py \
  noise_level:=1 gui:=false rviz:=false
```

## Check that the split is active

```bash
ros2 topic hz /ground_truth/odom
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_link
```

`/ground_truth/odom` is the untouched Gazebo value. `/odom` and
`odom -> base_link` contain the injected error.

The launch file opens RViz with two **Odometry** displays already enabled:

- `/ground_truth/odom` in green
- `/odom` in red

Both displays use **Keep: 1000** to leave a history. Both topics use the same
initial `odom` coordinate system, so their drift is directly visible.
AMCL's corrected pose is shown by `ParticleCloud2` (`/particle_cloud`) and
the `map -> base_link` TF.

## Noise model

Noise is added to every relative SE(2) motion increment, then integrated.
At level 1 the default configuration applies:

- forward scale: 1.01
- lateral scale: 0.99
- yaw scale: 1.005
- translation random walk: 0.01 m/sqrt(m)
- yaw random walk: 0.005 rad/sqrt(m) and 0.01 rad/sqrt(rad)
- random seed: 42

The fixed seed makes repeated tests comparable. Change the values in
`config/odom_noise.yaml` when stronger drift or multiple random trials are
needed.

## Compare AMCL correction

Use the same route and speed at levels 0 and 1. Compare:

- alignment of laser scan points with map walls
- spread and convergence of `/particle_cloud`
- difference between the green truth odometry and red noisy odometry
- whether `map -> base_link` remains aligned with the robot's actual location

Do not compare only `/odom`: AMCL does not rewrite odometry. Its correction is
the `map -> odom` transform, so the corrected result is `map -> base_link`.
