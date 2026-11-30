# roverrobotics_gazebo

Gazebo Harmonic (gz-sim 8, ROS 2 Jazzy) worlds and launch files for Rover robots.

## Rover Pro, tracked (flipper) configuration

```bash
ros2 launch roverrobotics_gazebo pro_tracked_sim.launch.py            # Gazebo GUI, world pro_tracks.sdf
ros2 launch roverrobotics_gazebo pro_tracked_sim.launch.py headless:=true
ros2 launch roverrobotics_gazebo pro_tracked_sim.launch.py rviz:=true world:=maze.sdf
ros2 launch roverrobotics_gazebo pro_tracked_sim.launch.py world:=pro_climb.sdf y_pose:=-12   # 15 cm step lane
```

`worlds/pro_climb.sdf`: climb test lanes, spawn at x 0 on the lane, obstacle 3 m ahead: flat (y 6),
stairs 17/28 cm x 7 (y 0), steep stairs 20/22 cm x 5 (y -3), steps 5/10/15/20 cm (y -6/-9/-12/-15),
curbs 10 + 15 cm (y -18), ramps 10/20/25/30 deg from the flat (y -21/-24/-27/-30).

| Argument | Default | |
|---|---|---|
| `world` | `pro_tracks.sdf` | file in `worlds/`, or an absolute path |
| `headless` | `false` | server only (`-s --headless-rendering`) |
| `rviz` | `false` | RViz with `roverrobotics_description/rviz/urdf.rviz` |
| `sensors` | `true` | RPLidar S2 (`/scan`) and IMU (`/imu/data`); the lidar needs GPU rendering |
| `track_model` | `rollers` | `rollers`: driven roller rows (climbs steps); `tracked`: gz TrackedVehicle (stops at edges) |
| `publish_odom_tf` | `true` | odom -> base_link on `/tf`; set `false` when an EKF publishes it |
| `x_pose`, `y_pose`, `z_pose`, `yaw` | `0, 0, 0.02, 0` | spawn pose |

`flipper_gazebo.launch.py` starts the same simulation (default world `maze.sdf`).

Drive it with `/cmd_vel` as on the real robot. The pad teleop with
`roverrobotics_driver/config/topics_pro.yaml` works unchanged: left stick drives, right stick turns,
R2 / L2 move the flipper (angular.y, raw effort 28 to 55).

```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{angular: {y: 40.0}}"   # flipper
```

How the model works:

- Tracks (`track_model:=rollers`, xacro `sim_wheels:=true`): every belt is a row of overlapping
  driven rollers that follows the belt outline: 7 rollers r 0.078 m per main track, 5 tapering
  rollers (r 0.078 to 0.03) per arm, front and rear. One gz `DiffDrive` per roller radius, all on
  the same Twist, so every roller of a side has the same belt speed. Roller joint limits model the
  motor: 70 N belt force per side at any roller, 3 m/s belt speed. Odometry (`/odometry/wheels`)
  and odom -> base_link come from the main-track roller joints, like wheel encoders.
  `track_model:=tracked` keeps the TrackedVehicle / TrackController model.
- Flipper: the front arm pair are continuous joints `fr_flipper_to_chassis` / `fl_flipper_to_chassis`,
  driven by a gz `JointController` in velocity mode. Their angle (rad) is on `/joint_states`.
- `pro_sim_cmd_vel.py` sits between `/cmd_vel` and Gazebo, as the driver does on the robot:
  it stops the tracks and the flipper 0.3 s after the last `/cmd_vel`, and turns the flipper
  effort into a joint speed with the curve measured on the robot (no motion below 26,
  15.7 deg/s at 26, about 17 deg/s at 28, 37.8 / 36.1 deg/s at 55, +0.7 deg/s per unit above).
  Positive effort makes the joint angle decrease, as the reported flipper angle does on the robot
  (parameter `flipper_effort_sign`).

Topics bridged (`ros_gz_bridge`): `/clock`, `/odometry/wheels`, `/joint_states`, `/tf` (from gz
`/tf_gazebo`), `/scan`, `/imu/data`, and the internal `/rover_pro/tracks/cmd_vel`,
`/rover_pro/flipper/cmd_vel`.

Limits: the flipper holds its commanded speed under any load up to 40 N·m (no stall or gravity
slow-down); the rear arms are fixed. With the roller model the Pro climbs 5/10/15 cm steps and
curbs with a flipper sequence and 10 to 30 degree ramps from the flat; it does not climb a 20 cm
step or 17/28 cm stairs from the floor. The TrackedVehicle model
stops at every edge.

## Rover Pro, wheeled

```bash
ros2 launch roverrobotics_gazebo 4wd_rover_gazebo.launch.py
ros2 launch roverrobotics_gazebo 2wd_rover_gazebo.launch.py
```

These start paused in the Gazebo GUI (press play). odom -> base_link is bridged to `/tf`.
The 4WD skids: the body turns at about 0.62 of the rate `/odometry/wheels` reports, close to
the driver's traction factor of 0.61 on the robot.

## Test worlds: Rover Land proving ground and sidewalk

Two generated worlds for all Rover robots (and robots added later), with named spawn zones.
Developed by Rover Robotics (roverrobotics.com); Apache-2.0 like this package, except the Rover Robotics
logo (see "Credits and logo" below).

```bash
ros2 launch roverrobotics_gazebo world.launch.py                                   # Rover Land proving ground, tracked Pro at "start"
ros2 launch roverrobotics_gazebo world.launch.py world:=rover_land robot:=mini spawn_zone:=orchard   # same world (alias), farm
ros2 launch roverrobotics_gazebo world.launch.py robot:=pro spawn_zone:=stairs_indoor
ros2 launch roverrobotics_gazebo world.launch.py world:=sidewalk robot:=max_4wd spawn_zone:=crosswalk_a_north
ros2 launch roverrobotics_gazebo world.launch.py robot:=pro spawn_zone:=dock_1 camera:=true
ros2 launch roverrobotics_gazebo world.launch.py robot:=none drone:=true
ros2 launch roverrobotics_gazebo world.launch.py world:=sidewalk list_zones:=true     # print the zones
```

| Argument | Default | |
|---|---|---|
| `world` | `proving_ground` | `proving_ground` (the Rover Land proving ground; `rover_land` is an alias), `sidewalk`, or a path to an .sdf (then `spawn_zone:=custom x:= y:= z:= yaw:=`) |
| `robot` | `pro` | `pro` (tracked, flippers; uses `pro_tracked_sim.launch.py`), `pro_4wd`, `pro_2wd`, `zero`, `mini`, `mini_2wd`, `miti`, `miti_65`, `miti_neo`, `max` (= `max_4wd` = `max_150`, 15 in wheels), `max_4wd`, `max_150`, `max_150_neo`, `max_130`, `max_130_neo`, `max_2wd`, `mega`, `none` |
| `spawn_zone` | first zone of the world | a name from `worlds/zones.yaml` |
| `drone` | `false` | spawn the quadcopter at `drone_zone` (default `drone_pad`; in the sidewalk world 1.5 m left of the robot) |
| `camera` | `false` | mount a 1280x720 forward camera on the robot: `/front_camera/image`, `/front_camera/camera_info` |
| `headless` | `false` | server only |
| `rviz` | `false` | RViz |
| `traffic` | `true` | sidewalk world only: run `scripts/city_traffic.py` (crossing signals and scripted vehicles); `false` leaves the signals at their start state and the vehicles parked in their lanes |
| `x`, `y`, `z`, `yaw` | `0, 0, 0.05, 0` | spawn pose for `spawn_zone:=custom`; given without `spawn_zone`, they select `custom` (with another zone they are ignored, with a warning) |

Only one simulation can run per `GZ_PARTITION`: `world.launch.py` and `pro_tracked_sim.launch.py` refuse to
start when a Gazebo server is already running in it (two servers would share `/clock`, `/tf`,
`/odometry/wheels` and `/cmd_vel`). To run two at once, give each its own `GZ_PARTITION` and `ROS_DOMAIN_ID`.
On Ctrl-C the launch stops Gazebo with SIGINT, then SIGTERM and SIGKILL after 3 s each, so a server that
hangs on shutdown cannot keep the launch alive.

Laptops with hybrid graphics (Intel + NVIDIA): Gazebo renders the GUI and the camera/lidar sensors on the
integrated GPU unless told otherwise, which roughly halves the real-time factor with cameras on. Start the
launch with PRIME offload:

```bash
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia \
  ros2 launch roverrobotics_gazebo world.launch.py robot:=pro camera:=true
```

Speed: the tracked Pro is the heaviest robot to simulate (34 driven rollers). On the proving ground it
runs at about 0.7x real time on a 20-thread laptop CPU (0.75-0.79 before the farm was added; the farm's 113
held fruit and crates cost about 0.06, its static parts nothing measurable); the cost is the physics (the
Pro's roller contacts together with the loose objects and the many static shapes), not the cameras:
turning its sensors off gives the same speed, and the wheeled robots with the drone and three cameras run
at 1.0x. The Pro runs at 1.0x in `pro_tracks.sdf` and `pro_climb.sdf`, and at about 0.85-0.95x in the
sidewalk world with the city features (the Mini at 1.0x); `traffic:=false` removes the cost of the scripted
vehicles.

Expected warnings at start: `XML Element[gz_frame_id] ... not defined in SDF` for the lidar and IMU
(gz-sensors reads this element to stamp `lidar_link` / `imu_link` on the messages, but the SDFormat 1.11
schema does not list it) and `Ogre2Camera::SetVisibilityMask` for each camera (gz-rendering).

There is no Zero or Max 2WD description in `roverrobotics_description`; `zero` and `max_2wd` use
`rover_2wd.urdf` (2WD with castors) as a stand-in. The robot table is at the top of `launch/world.launch.py`
(URDF and camera mount per robot), so a new robot is one line.

Wheeled robots: `/cmd_vel`, `/odometry/wheels`, `/tf` (odom -> base_link from `DiffDrive`, plus the URDF
frames from `robot_state_publisher`), `/joint_states`, `/scan`, `/imu/data`, as in the per-robot launches
(`mini_2wd`, `max_130_neo` and `max_150_neo` URDFs have no lidar or IMU). Note that gz `DiffDrive` keeps the last command (no timeout).
The `DiffDrive` `wheel_radius` of each URDF equals the rolling radius of its wheel mesh, so wheel odometry
matches the distance driven (the Max 15 in and Mega URDFs used 0.155 m before, so they drove 1.21x / 1.69x
the commanded distance). Turns: the 4WD bases skid-steer; on concrete the body turns 45-68 % of the
commanded angle (2WD + castor bases ~98 %), while `/odometry/wheels` reports the commanded geometric turn
(like real wheel odometry without an effective track width). Robots without a lidar in their URDF
(`mini_2wd`, `max_130_neo`, `max_150_neo`) get a helper model that loads the gz Sensors system (for
`robot:=none` only with `camera:=true` or `drone:=true`), so cameras render.

### Rover Land proving ground (`worlds/rover_proving_ground.sdf`)

The proving ground of Rover Land. A ROVER LAND / PROVING GROUND arch with the Rover Robotics logo stands over
the path from the start hub to the drone pad (posts and board collide; 2.9 m clear below the board, which
spans 2.9-5.1 m: a drone flying north from the hub below 5.2 m meets it). The file name and
`world:=proving_ground` are unchanged.

- Mobility course, one lane per test, signposted: ramps 5/10/15/20/25/30 deg (0.5 m rise, platform, same slope down);
  indoor stairs 17/28 cm (7 up, landing, 7 down); steep stairs 20/22 cm; single steps 5/10/15/20 cm; curbs 10 and 15 cm;
  gaps 10/20/30 cm on a 0.3 m deck; rubble; gravel bumps; 10 and 20 deg side slopes (solid wedges, 0.35 m end
  walls); corridor 1.0/0.75/0.6 m; low-friction patch (mu 0.05); wet patch and a 15 deg wet ramp (mu 0.35);
  door thresholds 1/2/3 cm (square) and 2 cm bevelled 1:2. Every ramp and slope is a solid wedge (no hollow
  underside), and the stair handrails collide.
- Apartment: kitchen (0.9 m counters, 0.75 m table, cups, cans, cereal box, bottle), living room (sofa, rug edge,
  coffee table, floor cables r 6 and 12 mm, cable cover), office (desks, chairs, bookshelf with objects), bedroom;
  1.2 m hallway, 0.9 m doors, 1.8 m living-room opening at the west end of the hall, 1.0 m front door with a 2 cm
  threshold; open roof (no ceiling) so it can be viewed from above.
- Warehouse: three double pallet-rack rows (3 levels), aisles, floor pallets, a 0.9 m workbench with blocks,
  cylinders and an ArUco-tagged tray; open roof, with a 4 m roller door, a 1 m door and a 2.5 m east door to the dock
  yard; loading dock (1.2 m edge, 10 deg ramp, trailer).
- Docking: three docks with ArUco (4x4_50) on the front and an AprilTag (36h11) above, charging contacts, floor plates and approach lanes.
- Humanoid area: paved loop, stairs with handrails, a 1:12 ramp with handrails, standard door openings, tables at 0.45-1.05 m.
- Drone pad: 1.2 m ArUco 16 with ArUco 3 (0.15 m) nested in its white centre, plus an AprilTag 5 target.
- Farm (north of the apartment, x -54..-12, y 24..53): see below.

Markers (IDs, sizes, places): `worlds/markers.yaml`.

#### Farm

For row following, crop-row navigation, fruit detection, picking with an arm and delivery. A gravel track
runs from the apartment walk (x -14, y 17.7) north through the ROVER LAND FARM gate (2.0 m clear) to a
headland track along y 26-28; the fields are north of it, rows running north (+y) from y 31, with grass
headlands at both ends.

| Area | Layout | Zone |
|---|---|---|
| Crop rows | 6 lettuce rows on raised soil ridges 0.35 m wide, 0.12 m high, 1.0 m apart (0.65 m clear furrow), 18 m long; plants every 0.33 m with jitter, ~6 % missing and one 1 m gap per row | `crop_rows` (furrow between rows 1 and 2) |
| Corn | 3 rows 0.9 m apart, 1.5-2.0 m plants every 0.22 m; leaves reach into the aisle (the lidar sees mostly leaves); each stalk line collides as one 6 cm wall | `corn_rows` |
| Orchard | 3 rows of 6 apple trees, rows 4.5 m apart, trees every 3.5 m, canopy 0.5-2.8 m high and about 1.7 m wide; row 3 green apples, rows 1-2 red | `orchard` (aisle between rows 1 and 2) |
| Strawberries | 3 raised beds 0.8 m wide, 0.35 m high, 12 m long, black mulch film, 2 plant lines per bed, 1.2 m aisles | `strawberry_beds` |
| Vineyard | 2 trellis rows 2.5 m apart, posts every 3 m, wires at 0.8 / 1.2 / 1.6 m, purple grape clusters | `vineyard` |
| Harvest crates | 3 blue crates (0.5 x 0.35 x 0.28 m, 0.8 kg) on the headland | `harvest_crates` |
| Fruit drop | 0.6 m table with a tray by the apartment front door (ArUco 48) and a crate in the kitchen (ArUco 49) | `fruit_drop`, `farm_entrance` |

Pickable fruit are small dynamic models with high friction (mu 1.2): 36 apples hanging at 0.65-1.75 m (one
on each aisle side of every tree, `apple_01`..`apple_36`, 0.18 kg, sphere visual r 0.04 m with a 7 cm box
collision so a dropped apple does not roll away) plus 3 on the grass
(`apple_ground_1..3`), 60 strawberries on the bed edges (`strawberry_01`..`60`, 0.02 kg, 0.03 m box
collision, berry-shaped visual) and 8 grape clusters at 0.95 m (`grape_01`..`08`, 0.12 kg). All other fruit,
leaves and plants are visual only (cameras and the `gpu_lidar` see them; robots and arms do not touch them).
All of them (also the apples on the grass) and the crates are held by gz-sim's `DetachableJoint`
until released, so they stay put however long the simulation runs; until then each one is also an immovable
obstacle (the 3 apples on the grass lie in the soil strips under the trees, not in the aisles):

```bash
gz topic -t /farm/apple_07/detach -m gz.msgs.Empty -p ' '          # release: it falls / can be carried
gz topic -t /farm/apple_07/attach -m gz.msgs.Empty -p ' '          # fix it again to its tree, where it is
gz topic -e -t /farm/apple_07/state                                  # state, published when it changes
```

The same topics exist for `strawberry_NN`, `grape_NN` and `harvest_crate_N`. A picking controller publishes
`detach` when its gripper has closed on the fruit (there is no break force: the joint holds until told).
The strawberries are held 2 mm above the film and the crates 2 mm above the ground (a resting contact for
each of them would cost the tracked Pro about 0.25x real time; the joints cost almost nothing).

Fiducials (ArUco 4x4_50 with the Rover Robotics logo below each, `markers.yaml`): a post at the south end of
every row, 0.5 m (beds 0.6 m) high, facing the headland: crop rows 22-27, corn 28, 29, 33, orchard 34-36,
strawberry beds 37-39, vineyard 7, 8; crates 4, 5, 6 (south side); fruit drop 48, kitchen crate 49.
Signs name each area.

Widths measured from top views: Pro and Mini about 0.41 m (0.12 m clear on each side in a lettuce furrow),
Max about 0.7 m, Mega about 0.9 m. The Max and the Mega do not fit the 0.65 m lettuce furrows; the Max fits
the corn aisles (0.84 m between stalk lines), the Mega does not. The orchard (about 2.7 m between canopies),
strawberry (1.2 m) and vineyard (2.5 m) aisles and the headlands take every robot.

### Sidewalk (`worlds/rover_sidewalk.sdf`)

A street block with US right-hand traffic: 10 m two-way road with parking lanes, 15 cm curbs, grass verges, 2.7 m
footpaths, two zebra crossings with 1:12 curb ramps and detectable-warning strips (one with a 1.2 m traffic island
and cut-through), a driveway apron, a plaza with a 1:12 ramp (paved from the footpath) and steps with handrails,
an 11 deg grass berm, parked cars, light poles, benches, bins, a bike rack, a bus shelter, signs, trees and
building facades. Five pedestrians walk loops along the footpaths and across both crossings (gz actors); three
people stand (one animated). Actors have no physics collision in gz-sim 8: the robot drives through them, but
cameras and `gpu_lidar` (rendering based) see them.

City features (all own geometry and procedural textures):

- **Shops** (north side, x -28..-12): Corner Cafe, Bakery, Rover Robotics store, Pharmacy, each with a fascia
  sign, an awning and a pickup point: ArUco 0 / 1 / 2 / 9 (0.12 m, with the logo) on the stall riser at 0.36 m,
  a yellow delivery bay with a floor logo in front of it on a paved forecourt. Zones `shop_1` .. `shop_4`
  (1.9 m from the marker, facing it). One collision box for the shopfront row; awnings and signs are visual.
- **Houses with porches** (south side, x 24..44): house 1 has a 1:12 ramp to a 0.15 m porch (every robot),
  house 2 a single 10 cm step, house 3 three 17 cm steps with handrails. Each has a mailbox at the footpath, a
  doormat with the logo and ArUco 13 / 14 / 15 on the door (0.36 m above the porch floor): the doorstep drop
  point. House 3 also has a parcel box with ArUco 17 at the foot of its steps. Zones `porch_1` .. `porch_3`
  (on the footpath, facing the house), `doorstep_1`, `doorstep_2` (on the porch, facing the door),
  `porch_3_parcel`.
- **Signals** at both crosswalks: a pedestrian head (red over green, facing across the road) and a vehicle
  head (red / amber / green, facing the approaching lane) on a pole at each end. One fixed-time 40 s cycle on
  sim time: walk 0-14 s, vehicle green 16-35 s, amber 35-38 s, red otherwise; crossing B runs 20 s after A.
  `world.launch.py` starts `scripts/city_traffic.py` for this world (`traffic:=false` turns it off); it
  publishes the pedestrian signal on `/city/crossing_a/state` and `/city/crossing_b/state` (`std_msgs/String`,
  `green` / `red`) and the vehicle signal on `/city/crossing_<a|b>/vehicle_state` (`green` / `amber` /
  `red`), latched, on every change and at 2 Hz, and changes the lens colours through gz
  `/world/rover_sidewalk/material_color`. The two crossing pedestrians walk on the walk phase.
- **Traffic**: two cars and two Rover Robotics vans drive the two travel lanes (lane centres y = +-1.8 m,
  5 m/s), stop at the stop line on red (and on amber when they can), keep 2.5 m behind the vehicle in front
  and stop 1.2 m short of any robot, drone or other non-static model in their lane; at the end of the road
  (x +-58, the asphalt runs to the edge of the ground) they re-enter at the other end. They are free bodies
  with gravity off and a box collision from 0.1 m up (no ground contact), driven by gz `VelocityControl`
  (`/model/<name>/cmd_vel`): a robot that drives into one is stopped by it, a vehicle never pushes a robot
  aside because it stops first. Numbers in `worlds/city_traffic.yaml` (generated from `generator/spec.py`).
  If the node is stopped, the vehicles stop where they are.

### Drone

`launch/drone.launch.py` spawns `models/rover_quad` (also run by `drone:=true`) and bridges:
`/quad/cmd_vel` (Twist, body frame; linear.z climbs), `/quad/enable` (Bool; false stops the motors after landing),
`/quad/odom`, `/quad/camera/down/image`, `/quad/camera/front/image` (+ `camera_info`), 640x480 at 15 Hz.
The controller holds the commanded body velocity, not a position: with a zero command the drone hovers
but drifts slowly in x/y (about 0.5 m over a one-minute flight). For station keeping, close a position
loop on `/quad/odom`.

```bash
ros2 topic pub -r 10 /quad/cmd_vel geometry_msgs/msg/Twist "{linear: {z: 0.5}}"     # climb
ros2 topic pub -r 10 /quad/cmd_vel geometry_msgs/msg/Twist "{}"                      # hover
ros2 topic pub -r 10 /quad/cmd_vel geometry_msgs/msg/Twist "{linear: {z: -0.3}}"    # descend
ros2 topic pub -1 /quad/enable std_msgs/msg/Bool "{data: false}"                      # motors off on the ground
```

### Credits and logo

The worlds and the generator are developed by Rover Robotics (roverrobotics.com). Each world file starts
with a header comment saying so, with a short description and the license line.

The Rover Robotics logo appears in both worlds. The decals are visual only; the billboard posts and board
and the bus-stop advertising panel collide like any other object:
the ROVER LAND arch and a welcome billboard at the proving-ground hub, the ROVER LAND FARM gate panel, the
logo under every farm ArUco marker, (`models/rover_robotics_logo`, also usable on its own with
`<include><uri>model://rover_robotics_logo</uri></include>`), a floor decal at the `start` zone, a panel
on the warehouse south wall, a logo on the wall beside each docking station (clear of the ArUco and
AprilTag markers; detection re-checked), a white logo on the drone pad rim, and in the sidewalk world an
advertising panel and a fascia sign at the bus shelter, signs on the brick (north) and grey (south) building
facades, the Rover Robotics store fascia and window, the floor of every shop delivery bay, the house doormats,
two-sided banners on six street-light poles, the sides and rear doors of the two vans and the doors of one car
(plus the logo under every ArUco marker). Decals are single-sided
quads with a PBR albedo map whose alpha is used as an alpha test; panels seen from behind carry their own
back decal. The logo is (c) Rover Robotics, a trademark, included with the company's permission and not
covered by the package license (`worlds/ATTRIBUTION.md`).

### Regenerating

The worlds, meshes, textures and zone/marker tables are generated; edit the generator, not the .sdf:

```bash
cd worlds/generator && python3 gen_assets.py && python3 gen_worlds.py
python3 check.py      # CI check: the committed files equal a fresh build (exit 1 lists the differences)
# only when the official logo files change:
python3 logo.py --import <horizontal mark and word>.png <vertical mark and word>.png
```

`gen_worlds.py` also writes `warehouse.sdf` (the older warehouse world, now built from primitives) and
`pro_climb.sdf`. Both scripts take `--out DIR` to write into another directory. Requirements:
`worlds/generator/requirements.txt` (numpy, OpenCV with aruco, Pillow and the DejaVu Sans Bold font; with
other versions the PNG bytes may differ, which `check.py` reports).

To open a world with plain `gz sim` (no ROS bridges), put both the models and the worlds on the resource path:

```bash
SHARE=$(ros2 pkg prefix roverrobotics_gazebo)/share/roverrobotics_gazebo
GZ_SIM_RESOURCE_PATH=$SHARE/models:$SHARE/worlds gz sim rover_sidewalk.sdf
```

Third-party assets and licenses: `worlds/ATTRIBUTION.md` and `NOTICE`.
