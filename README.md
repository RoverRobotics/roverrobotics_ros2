
# ROS 2 Driver for Rover Robots


## About:

- This package is being created to add necessary features and improvements for our robots, specifically for ros2. Our ros2 package has been lacking in regards to out-of-the-box support for items such as URDF, Simulation, Slam, and Navigation. This package aims to bring our ros2 up to speed with all of these features.

  

- This package is exclusively built for ROS2. The ``jazzy`` branch is tested on Ubuntu 24.04 with ROS 2 Jazzy (JetPack 7 on NVIDIA Jetson); the ``humble`` branch is tested on Ubuntu 22.04 with ROS 2 Humble (JetPack 6 on NVIDIA Jetson). Use the branch that matches your Jetson's JetPack version.

  

- This is built on top of the old roverrobotics_ros2 driver. It is designed specifically to fix many reoccuring bugs that we faced with the old driver and implement new features.

  

- Stable releases are published on a branch per ROS 2 distribution. Use the branch matching your distribution (``humble`` or ``jazzy``) rather than the development branch.

> [!IMPORTANT]
> **Rover Pro owners: update the motor-board firmware and this driver together.** The driver identifies the firmware build at every start and enables only what that build supports; the firmware's closed loop, settings table and safety features need a matching driver. Update the driver first, then flash the firmware, then check the build the driver reports. The recommended firmware is 2.0.9 (BuildNO 20009). See [Rover Pro](#rover-pro) for what is new, how to read the firmware version, the compatibility table and the flashing guide.


## Contents

Each section below is collapsed: click ▶ (the "Show …" line under a heading) to expand it.

- [About](#about)
- [New here? Start with this](#new-here-start-with-this)
  - [What you need](#what-you-need)
  - [ROS words in plain English](#ros-words-in-plain-english)
  - [Step 1: Install everything](#step-1-install-everything)
  - [Step 2: Drive](#step-2-drive)
  - [Step 3: Everyday commands](#step-3-everyday-commands)
  - [Step 4: Change a setting](#step-4-change-a-setting)
  - [Step 5: Turn on your sensors](#step-5-turn-on-your-sensors)
  - [Where things are](#where-things-are)
- [Installation](#installation)
- [Usage](#usage)
  - [What is launched with this?](#what-is-launched-with-this)
- [Driver Configuration](#driver-configuration)
  - [Connection](#connection)
  - [Identification](#identification)
  - [Kinematics](#kinematics)
  - [Wheel trim](#wheel-trim)
  - [Velocity handling](#velocity-handling)
  - [Stopping and braking](#stopping-and-braking)
  - [Speed feedback at low speed](#speed-feedback-at-low-speed)
  - [Feedforward and launch control](#feedforward-and-launch-control)
  - [Diagnostics](#diagnostics)
  - [Battery](#battery)
  - [Motor control gains](#motor-control-gains)
  - [Control mode](#control-mode)
  - [Speed limits and steering response](#speed-limits-and-steering-response)
  - [Topics and frames](#topics-and-frames)
  - [Emergency stop](#emergency-stop)
- [Published Topics and Units](#published-topics-and-units)
  - [`/joint_states` (`sensor_msgs/JointState`)](#joint_states-sensor_msgsjointstate)
  - [`/odometry/wheels` (`nav_msgs/Odometry`)](#odometrywheels-nav_msgsodometry)
  - [`/cmd_vel` (`geometry_msgs/Twist`, subscribed)](#cmd_vel-geometry_msgstwist-subscribed)
  - [`rover_<robot_type>/battery_status` (`sensor_msgs/BatteryState`)](#rover_robot_typebattery_status-sensor_msgsbatterystate)
  - [`rover_<robot_type>/serial_number` (`std_msgs/String`)](#rover_robot_typeserial_number-std_msgsstring)
  - [`/soft_estop/status` (`std_msgs/Bool`)](#soft_estopstatus-std_msgsbool)
  - [`/robot_info` (`std_msgs/Float32MultiArray`)](#robot_info-std_msgsfloat32multiarray)
  - [`/robot_status` (`std_msgs/Float32MultiArray`)](#robot_status-std_msgsfloat32multiarray)
  - [`/diagnostics` (`diagnostic_msgs/DiagnosticArray`, 5 Hz)](#diagnostics-diagnostic_msgsdiagnosticarray-5-hz)
  - [Timestamps](#timestamps)
- [Rover Pro](#rover-pro)
  - [What's new for the Rover Pro](#whats-new-for-the-rover-pro)
  - [Which firmware does my robot run?](#which-firmware-does-my-robot-run)
  - [Firmware compatibility](#firmware-compatibility)
  - [Updating the firmware](#updating-the-firmware)
  - [Control modes](#control-modes)
  - [Why the robot holds still](#why-the-robot-holds-still)
  - [Configuring ``pro_config.yaml``](#configuring-pro_configyaml)
  - [Closed-loop options (``fw.cl_flags``)](#closed-loop-options-fwcl_flags)
  - [Teleop on the Rover Pro (PS5)](#teleop-on-the-rover-pro-ps5)
  - [Tuning](#tuning)
  - [Rover Pro diagnostics](#rover-pro-diagnostics)
  - [Rover Pro troubleshooting](#rover-pro-troubleshooting)
- [Adding Sensors (IMU, LiDAR, GPS, Camera)](#adding-sensors-imu-lidar-gps-camera)
  - [BNO055 IMU](#bno055-imu)
  - [RPLIDAR S2 (2D LiDAR)](#rplidar-s2-2d-lidar)
  - [SICK multiScan136 (3D LiDAR)](#sick-multiscan136-3d-lidar)
  - [GPS (jazzy branch)](#gps-jazzy-branch)
  - [Intel RealSense camera](#intel-realsense-camera)
  - [Sensor not found](#sensor-not-found)
  - [Installing the sensor software by hand](#installing-the-sensor-software-by-hand)
- [Robot Description Setup](#robot-description-setup)
  - [Transformations and Sensor Links](#transformations-and-sensor-links)
- [Navigation2 and Slam Toolbox](#navigation2-and-slam-toolbox)
- [Simulation with Gazebo](#simulation-with-gazebo)
- [Troubleshooting](#troubleshooting)
- [Release Notes — December 2026](#release-notes--december-2026)
  - [Highlights](#highlights)
  - [Bug fixes](#bug-fixes)
  - [Improvements](#improvements)
  - [Upgrading a Rover Pro](#upgrading-a-rover-pro)
- [Release Notes — November 2026](#release-notes--november-2026)
  - [Highlights](#highlights-1)
  - [Bug fixes](#bug-fixes-1)
  - [Improvements](#improvements-1)
- [Release Notes — October 2026](#release-notes--october-2026)
  - [Highlights](#highlights-2)
  - [Bug fixes](#bug-fixes-2)
  - [Improvements](#improvements-2)
  - [Steadier IMU timing](#steadier-imu-timing)
  - [Changes to be aware of](#changes-to-be-aware-of)
  - [Known issues](#known-issues)
  - [Development timeline](#development-timeline)
- [Release Notes — September 2026](#release-notes--september-2026)
  - [Highlights](#highlights-3)
  - [MITI drive update](#miti-drive-update)
  - [MAX 130 drive update](#max-130-drive-update)
  - [What's new](#whats-new)
  - [Bug fixes](#bug-fixes-3)
  - [Improvements](#improvements-3)
  - [Changes to be aware of](#changes-to-be-aware-of-1)
  - [Known issues](#known-issues-1)
  - [Development timeline](#development-timeline-1)

## New here? Start with this

<details>
<summary>Show the quick start for first-time users</summary>

This section is for anyone who has never used ROS. It takes you from a fresh computer to a driving robot, and shows where everything lives. You do not need to read the rest of this page to get started.

### What you need

- A Rover robot (Mini, MITI, MAX, MEGA, Pro or Zero).
- One computer that runs ROS and drives the robot, connected to it (for example an NVIDIA Jetson mounted on the robot). It must run **Ubuntu 24.04** for the ``jazzy`` branch or **Ubuntu 22.04** for the ``humble`` branch (on a Jetson: JetPack 7 or JetPack 6). The install script picks the right branch for you. The robot does not include a computer.
- An internet connection on that computer, and a keyboard and screen or an SSH connection to it.
- A PS5 or PS4 controller to drive with.

### ROS words in plain English

You will see these words below and in the rest of this page:

| Word | What it means here |
| --- | --- |
| **ROS 2** | The software framework the robot runs on. It is installed for you. |
| **Workspace** | The folder that holds the robot's software: ``~/rover_workspace``. |
| **Package** | One folder of related software inside the workspace, for example the driver. |
| **Config file** | A text file (``.yaml``) with settings you can edit, such as top speed or which sensors are on. |
| **Build** | Turning the source files into the version the robot runs. Needed after you edit a config file. |
| **Launch file** | A file that starts several programs together, for example the driver plus the controller. |
| **Topic** | A named stream of data, such as ``/imu/data`` for the IMU or ``/scan`` for the LiDAR. |
| **Service** | ``roverrobotics.service``: starts the robot software automatically every time the computer boots. |

### Step 1: Install everything

The install script does all the work. On the computer connected to the robot, open a terminal and run:

```bash
git clone https://github.com/RoverRobotics/rover_install_scripts_ros2
cd rover_install_scripts_ros2
./setup_rover.sh
```

It asks a few questions. Good answers for a first install:

- **Robot:** pick your robot. A MAX also asks for its wheel size (13 or 15 inch).
- **Controller:** PS5 or PS4, whichever you have.
- **Start at boot (service):** yes. The robot is then ready to drive every time it powers on.
- **IMU (BNO055)** and **LiDAR (RPLIDAR S2):** say yes if your robot has them. This installs their software; you switch them on in Step 5.
- **RealSense camera:** yes if your robot has one.

The install takes from about 15 minutes to an hour, depending on the computer and the options. Progress is shown on screen and saved to ``~/rover_setup.log``. Reboot when it finishes.

### Step 2: Drive

1. **Put the robot on a stand with the wheels off the ground for your first test.**
2. Pair the controller once: on the computer run ``bluetoothctl``, then ``pairable on`` and ``scan on``, hold the controller's pairing buttons (PS5: Create + PS; PS4: Share + PS) until it flashes, then ``pair <address>``, ``trust <address>``, ``connect <address>`` and ``exit``.
3. Drive with the left stick (forward and back) and the right stick (turning).
4. **Cross (✕) is the emergency stop. Circle (○) releases it.** Try both before driving on the ground.

All buttons are listed under *Controller buttons* below.

### Step 3: Everyday commands

Open a terminal on the computer and use these:

| To do this | Run |
| --- | --- |
| See whether the robot software is running | ``systemctl status roverrobotics`` |
| Restart it (after a settings change, or if it misbehaves) | ``sudo systemctl restart roverrobotics`` |
| Stop it | ``sudo systemctl stop roverrobotics`` |
| Start it again | ``sudo systemctl start roverrobotics`` |
| Watch its messages live (Ctrl+C to quit) | ``journalctl -u roverrobotics -f`` |
| List all data streams (topics) | ``ros2 topic list`` |
| Check that a stream is updating, and how fast | ``ros2 topic hz /odometry/wheels`` |
| Print the data of a stream | ``ros2 topic echo /odometry/wheels`` (Tab completes names) |

If you did not install the service, start the robot by hand instead, and keep that terminal open while you drive:

```bash
ros2 launch roverrobotics_driver <robot>_teleop.launch.py
```

Replace ``<robot>`` with ``mini``, ``miti``, ``max``, ``mega``, ``pro``, ``zero``, ``mini_2wd`` or ``miti_65``.

### Step 4: Change a setting

Every setting lives in a config file in the driver package. The general recipe is always the same:

1. **Edit** the file, for example with ``nano``:
   ```bash
   nano ~/rover_workspace/src/roverrobotics_ros2/roverrobotics_driver/config/accessories.yaml
   ```
   Save with Ctrl+O and Enter, quit with Ctrl+X. Keep the indentation (spaces at the start of lines) exactly as it is.
2. **Build**, so the robot uses the edited file:
   ```bash
   cd ~/rover_workspace
   colcon build
   ```
3. **Restart** the robot software:
   ```bash
   sudo systemctl restart roverrobotics
   ```

Edits in ``~/rover_workspace/src`` do nothing until you build. If a change seems to have no effect, you probably skipped the build.

### Step 5: Turn on your sensors

The IMU, LiDARs and camera are all switched on in one file, ``accessories.yaml``. Each one has its own short guide under *Adding Sensors* below, written for beginners.

### Where things are

Everything is inside ``~/rover_workspace/src/roverrobotics_ros2``:

| Folder or file | What it holds | Do you edit it? |
| --- | --- | --- |
| ``roverrobotics_driver/config/<robot>_config.yaml`` | Your robot's settings: speed limits, wheel size, motor control | Sometimes |
| ``roverrobotics_driver/config/accessories.yaml`` | Which sensors are on, and their settings | Yes, to add sensors |
| ``roverrobotics_driver/config/topics.yaml`` | What each controller button does | Rarely |
| ``roverrobotics_driver/launch/`` | Launch files that start the robot (``max.launch.py``, ``max_teleop.launch.py`` and so on) | Rarely |
| ``roverrobotics_description/urdf/`` | The 3D model of each robot and where each sensor is mounted | Only if you move a sensor |
| ``roverrobotics_driver/src`` and ``library/`` | The driver's source code | No |

The MAX has one config per wheel size: ``max_130_config.yaml`` for 13 inch wheels and ``max_150_config.yaml`` for 15 inch. The install script points the MAX launch files at the right one.

</details>


## Installation:

<details>
<summary>Show installation options</summary>

Installation is made simple through two options:

  

#### ``(Recommended)``Option 1: Using the provided install script in the ``rover_install_scripts_ros2`` repo

  

Clone this repo: [rover_install_scripts_ros2](https://github.com/RoverRobotics/rover_install_scripts_ros2)

Then, follow the instructions in the setup script.

```

git clone https://github.com/RoverRobotics/rover_install_scripts_ros2

cd rover_install_scripts_ros2

bash setup_rover.sh

```

  

This install script will ask you which robot you wish to install and additionally asks if you want to create a roverrobotics.service, setup udev rules, etc. The service automatically starts on computer boot up and runs our robot driver. If you do not wish for it to automatically start, please decline the service creation. For the mini or miti, most have a can-to-usb converter that the script will set up the drivers for. If you wish, you can also plug a micro usb into the vesc port that controls the rear right hub motor. You must also change the config file for the mini or miti to use ``comm_type: serial`` and set the corresponding ``/dev/tty*`` port.

  

Once the install is finished you are good to go!

  

#### Option 2: Manually build (No service creation, you can run setup_rover.sh and only create the service if you wish)

  

Clone our repository into your workspace and ``colcon build`` like any other package. Source the installation and you are ready to go. This does not create udev rules, our roverrobotics.service, or set up the can device if you are using a mitiy or mini with a can-to-usb converter. You can run the install script to do that if you wish. We **highly recommend** using the install script to perform a proper installation.

  

```

cd <ros2_ws>/src

git clone https://github.com/RoverRobotics/roverrobotics_ros2.git -b ${ROS_DISTRO}

cd ..

colcon build

source install/setup.sh

```

</details>


## Usage

<details>
<summary>Show launch commands and PS4/PS5 controller teleop</summary>

Source your workspace and launch your robot via:

```bash
ros2 launch roverrobotics_driver <robot>.launch.py
```
*Valid ``<robot>`` options are: ``zero, pro, mini, mini_2wd, miti, miti_65, max, mega``*

Alternatively,
You may launch with a teleop node which will try to connect to a joystick:
```bash
ros2 launch roverrobotics_driver <robot>_teleop.launch.py
```

### What is launched with this?
Our launch files launch (1) The Robot Driver, (2) The robot description, (3) an accessories launch, and (4) A PS5 Controller Driver.
(1) The Robot Driver: responsible for interfacing with our robot and handling velocity commands as well as publishing wheel odometry
(2) The Robot Description: responsible for publishing to the /robot_description topic and providing transforms between the base_link, chassis_link, and payload_link. Edit the URDF for your robot to define new frames or remove links
(3) Accessories Launch: a convenience launch for sensor packages to run when the robot is launched. The IMU and the GPS are not in it: each has its own launch file and service so that losing one never stops the robot.
(4) PS5 Controller Driver: handles input from the PS5 (DualSense) Controller

The teleop launch files use ``ps5_controller.launch.py`` by default. To use a PS4 controller instead, either pass ``--gamepad ps4`` to ``setup_rover.sh``, or edit the robot's ``*_teleop.launch.py`` to include ``ps4_controller.launch.py``. Button and axis mappings live in ``config/ps4_controller_config.yaml`` and ``config/ps5_controller_config.yaml``; the ``*_jp6`` variants carry the mapping used on JetPack 6 and newer Jetson images, where the pad enumerates differently.

#### Controller buttons

| Control | Action |
| --- | --- |
| Left stick, vertical | Forward and reverse speed |
| Right stick, horizontal | Turn rate |
| D-pad up / down | Raise / lower the linear speed scale, up to the robot's speed limit |
| D-pad left / right | Raise / lower the turn speed scale, up to the robot's turn limit |
| **Cross (✕)** | **Software emergency stop.** Latches the robot stopped until reset. |
| **Circle (○)** | **Reset the emergency stop.** The robot resumes on the next stick input. |

The Rover Pro adds the flipper on L2 / R2 and a few controller features of its own; see *Teleop on the Rover Pro (PS5)* under [Rover Pro](#rover-pro).

#### What the controller tells you

The controller's light bar and rumble report what the robot is doing, so you can watch the robot instead of a screen. One rule per colour: **red means stopped and you can clear it from the pad; magenta means something is broken and no button will help.**

| Light bar | Meaning | What to do |
| --- | --- | --- |
| Dim green | Idle, you have control | Drive |
| Green | Driving | — |
| **Red, steady** | Software emergency stop engaged | Press Circle to release |
| **Red, slow blink** | Stopped because the controller link dropped | Press Circle once back in range |
| **Orange, steady** | Released, but a stick is still held | Centre the sticks |
| **Magenta, fast blink** | A motor controller is not answering, or the driver has died | Go and look at the robot; see ``/diagnostics`` |
| **Magenta, slow blink** | The robot software is not running at all | The light is frozen at its last state; restart the service |
| Dim magenta, steady | Waiting for the driver at start-up | Normal for a few seconds after boot |
| **Cyan, 1 Hz / 3 Hz** | Robot battery low (25%) / critical (10%), read with the motors at rest | Charge the robot |
| **Yellow, five flashes a minute** | The **controller's own** battery is below 20% | Charge the controller before it drops the link |
| Blue | Autonomy has the wheels | — |

Rumble carries the same information for when the controller is not in view:

| Feel | Meaning |
| --- | --- |
| One long buzz | Emergency stop engaged, or the robot stopped itself when the link dropped |
| Three firm taps | A motor controller is not answering, or the driver has died |
| One short tap | Speed scale changed with the D-pad |
| Two light taps | A D-pad press was refused because the speed is already at its limit, or a command was clipped by the limit |
| Soft tap every 2 s | The controller link is degrading; you are near the edge of range |
| Heartbeat, slow then doubled | Robot battery low, then critical |
| Five buzzes a minute, left side | The controller's own battery is low |

The robot battery level is worked out from the pack voltage, which dips while the motors pull hard and rises while they brake. The controller therefore reads the level only once the sticks have been still for 3 s, and keeps the last reading while you drive, so driving no longer sets off the critical warning on a battery that is only low. A battery that really drops shows it at the next pause. Commands from navigation do not count as driving here, so during autonomy the level is read as it comes.

On a PS5 controller the triggers also stiffen into a wall you cannot pull through while the robot is stopped by an emergency stop or a fault. PS4 controllers have no adaptive triggers and simply ignore this.

This needs write access to the controller's raw device, which the install scripts' udev rules grant to the ``plugdev`` group. Without it the driver logs one line and the controller works exactly as before, minus the light and rumble. Controllers that are not PlayStation pads have no programmable light, so they get rumble only.

The estop buttons work on both the PS4 and the PS5 controller. They are defined in ``config/topics.yaml`` by button name (``A`` for Cross, ``B`` for Circle), and every controller config maps those names to the correct physical buttons for its kernel driver, so no per-controller change is needed. A single press sends a single message; holding the button does not repeat it.


#### When the controller goes out of range

If a controller connected to the robot goes out of range, its link can stall without disconnecting, and the joystick driver keeps repeating the last stick position ([ros-drivers/joystick_drivers#92](https://github.com/ros-drivers/joystick_drivers/issues/92)), so the robot would keep driving. The input manager watches the controller's own report stream instead: a connected PS4 or PS5 controller sends several hundred reports a second even with the sticks still. If none arrive for 0.5 s, it sends one stop command and ignores the sticks until the controller is back **and the operator presses the emergency-stop reset button (Circle)**. Centred sticks are not accepted as proof: after a controller powers off and on, the joystick driver reports a stick that is still held as centred until it next moves, so a held stick would have re-armed the robot on its own. It needs read access to the controller's raw device, which the install scripts' udev rules give; without it, it logs a warning and the controller works as before. Commands from anything else, such as navigation or remote teleoperation, are not affected.

</details>


## Driver Configuration

<details>
<summary>Show driver configuration parameters</summary>

Each robot has a config file in ``roverrobotics_driver/config`` (for example ``mega_config.yaml``) that is loaded by its launch file. The parameters below control the drivetrain.

### Connection

**CAN robots require the ``rovercan`` udev rule.** Kernel CAN numbering is not stable: a host with onboard CAN controllers claims ``can0`` through ``can3``, so a USB-CAN adapter can enumerate as ``can4`` on one boot and something else on the next. A hardcoded ``can0`` then configures an onboard controller that has nothing attached, and the driver reports a healthy connection on a bus that carries no traffic. The udev rule pins the adapter to the fixed name ``rovercan`` regardless of enumeration order.

``setup_rover.sh`` installs the rule. If you build manually (Option 2 above), install it yourself before running the driver, or the interface will not exist:

```bash
cd ~/rover_install_scripts_ros2/udev
sudo cp 99-can-usb.rules /etc/udev/rules.d/99-can-usb.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
```

Confirm with ``ip -br link``, which should list ``rovercan``.

| Parameter | Description |
| --- | --- |
| ``robot_type`` | Robot model: ``zero``, ``pro``, ``mini``, ``mini_2wd``, ``miti``, ``max``, ``mega``. |
| ``comm_type`` | ``can`` or ``serial``. |
| ``device_port`` | CAN interface or serial device. All CAN configs ship with ``rovercan``, the persistent name given to the USB-CAN adapter by the udev rule that ``setup_rover.sh`` installs. See the note below if you are building manually. |

### Identification

| Parameter | Description |
| --- | --- |
| ``serial_number`` | Free text identifying this unit. Published latched on ``rover_<robot_type>/serial_number``. Any format works: digits, letters, dashes, any length. Defaults to empty, in which case the driver logs a warning at startup. |

### Kinematics

| Parameter | Description |
| --- | --- |
| ``wheel_radius`` | Wheel radius in meters. Must match the fitted wheel, as it scales both odometry and commanded velocity. |
| ``wheel_base`` | Distance between left and right wheel centers, in meters. |
| ``robot_length`` | Distance between front and rear wheel centers, in meters. |
| ``motor_pole_pairs`` | Pole pairs in the drive motor, i.e. half the pole count. A VESC reports electrical RPM, and mechanical RPM is electrical RPM divided by this. **Mini and MITI are 30-pole, so 15.0; MAX and MEGA are 20-pole, so 10.0.** Getting it wrong scales every wheel speed and all of wheel odometry by the same factor. |
| ``gear_ratio`` | Motor revolutions per wheel revolution on geared drivetrains. Applied to the RPM feedback to convert motor RPM to wheel RPM. The MEGA and MAX are geared; the Mini and MITI are direct drive and must stay at ``1.0``, which makes the conversion a no-op. Values of zero or less are rejected and treated as ``1.0``. |

The MAX is supported with 13 inch (``max_130_config.yaml``, nominal radius 0.1651, calibrated effective radius 0.155) and 15 inch (``max_150_config.yaml``, radius 0.1905) wheels. The 6.5 inch and 10 inch variants are no longer supported and their configs and URDFs have been removed. Selecting the wrong config silently scales odometry and commanded velocity, so confirm the radius matches the wheels actually fitted.

**Effective track width on skid-steer robots.** The tyres slide sideways in a turn, so the robot rotates less than its wheel speeds imply. Setting ``wheel_base`` to the *effective* track width instead of the measured distance between wheel centers corrects both sides at once: a commanded turn rate produces that turn rate, and wheel odometry reports the rotation that actually happens. To measure it, command a pivot (for example 1.0 rad/s), record the true wheel speed and the IMU yaw rate once settled, and compute ``2 × wheel surface speed ÷ IMU yaw rate``. On a MITI (measured wheel base 0.387 m) this gave **0.60 m**: pivots went from 66% to 91% of the commanded rate and odometry yaw matched the IMU within 1% in arcs. On a MAX 130 (measured wheel base 0.4953 m) it gave **0.90 m**: pivots went from 53% to 99% and arcs from 49% to 98% of the commanded rate. The value depends on tyres and floor, so navigation should still fuse IMU yaw.

**Effective wheel radius.** A loaded tyre rolls on a slightly smaller radius than its nominal size. Drive a measured straight line, compare the tape distance with the wheel revolutions counted by the VESC tachometer, and set ``wheel_radius`` to the result. On the MAX 130 this gave 0.155 instead of the nominal 0.1651, and moved odometry from +5.8% to within 1% of the tape.

### Wheel trim

| Parameter | Description |
| --- | --- |
| ``wheel_trim_fl`` | Scale factor applied to the front-left wheel target speed. |
| ``wheel_trim_fr`` | Front-right scale factor. |
| ``wheel_trim_rl`` | Rear-left scale factor. |
| ``wheel_trim_rr`` | Rear-right scale factor. |

All four default to ``1.0``. Use them to compensate for a wheel that runs fast or slow relative to the others, for example after replacing a single motor. Reduce the fast wheel rather than increasing the slow one, so the robot keeps its commanded top speed.

### Velocity handling

| Parameter | Description |
| --- | --- |
| ``max_velocity_step`` | Maximum reduction in linear velocity per 50 ms cycle, applied to forward motion only. Limits how sharply the robot decelerates when a command drops. **0.75 on every CAN robot**, chosen by testing on hardware (the Rover Pro uses 0.2 and applies it to reversing too; see *Configuring ``pro_config.yaml``* under [Rover Pro](#rover-pro)): the earlier 0.05 made the robot coast noticeably after the stick was released. On the CAN robots the motor library also caps acceleration at 5 m/s^2 relative to the measured speed, and that cap is the one in effect at any value above about 0.25, so small changes here have no effect. |
| ``cmd_vel_timeout_sec`` | If no new message arrives on the velocity topic within this period, the velocity targets are zeroed and the robot ramps to a stop. The same silence also releases the hold after an emergency-stop release, a stall stop and (Rover Pro) a link recovery. Defaults to ``0.3``. Must be 0.2 to 5.0 s: at least two periods of a 10 Hz publisher, the slowest rate supported, so a continuous command stream never looks like silence; a value outside that range (or not a number) gives an ERROR at start-up and the default. |
| ``boot_grace_sec`` | How long after the driver starts it waits for the robot's first data before treating silence as a fault. Defaults to ``5.0``; ``0`` restores the old behaviour of failing immediately. The driver starts with the machine, while the motor controllers are still powering on, and it used to shut the whole robot software down if its first check found no data yet. This window applies **only before the first message ever arrives** - once the robot has sent data, a later loss is still reported immediately. |
| ``estop_release_deadband`` | After the software emergency stop is released, commands are ignored until the control is back near neutral, and this is the threshold for "near neutral" in m/s and rad/s. Defaults to ``0.1``, below any deliberate stick input. Prevents a release from re-applying a command the operator is still holding. The Rover Pro's resume gate (after a link loss or board restart) uses the same threshold. Must be 0.001 to 0.3: at 0 no command counts as centred, a large value would let a deliberate command count as one; a value outside that range gives an ERROR at start-up and the default. |
| ``max_linear_acceleration`` | Gentle start, CAN robots, opt-in (``0`` = off, the default). While the commanded forward speed is rising, the command given to the wheel controller climbs at this rate in m/s^2 instead of the built-in 5 m/s^2. Slowing down and stopping are not affected. The command is ramped, not the measured speed, so a speed dip caused by turning is corrected at the normal rate. **1.5 on the MAX 130.** |
| ``max_angular_acceleration`` | The same for turning, in rad/s^2 (``0`` = off, built-in 30 rad/s^2). Applies while a turn builds up; easing off a turn is immediate, and reversing the turn direction goes through zero first. **4.0 on the MAX 130**, where it lowered the peak motor current at the start of a pivot from standstill from 37 A to 21 A (median). |

The timeout is a safety stop for a lost or stalled publisher. Any node commanding the robot must publish continuously, not once per change of speed.

The timeout is measured on a monotonic clock, so a wall-clock jump (for example NTP correcting the time shortly after boot) can neither trigger it falsely nor disable it. Velocity commands containing ``NaN`` or infinity are rejected, logged and treated as a stop (the robot ramps down). They still count as activity, so a stream of them does not release the hold after an emergency-stop release, a stall stop or a link recovery; they never count as a zero command either, so only a real zero or silence releases those holds. A command smaller than 0.001 in both ``linear.x`` and ``angular.z`` is treated as a stop, so a planner that publishes a tiny residual such as ``1e-9`` still brings the robot fully to rest.

The timeout is logged once, as ``cmd_vel timeout ... HALT.``, when commands stop arriving after the robot has been driven; it is not repeated while the robot sits idle.

### Stopping and braking

These parameters shape how a CAN robot comes to rest when the commanded speed drops. The braking band is off unless a config enables it, so a robot without these keys behaves exactly as before.

| Parameter | Description |
| --- | --- |
| ``rest_wheel_rpm`` | Below this wheel speed, a wheel on a commanded stop is released: its duty is zeroed and its PID reset, so leftover duty cannot rock it back and forth. Default ``8.0``. Accepted range (0, 30]. |
| ``brake_band_duty`` | Enables the braking band (``0.0`` = off). While a wheel is rolling faster than its target, its duty is not allowed to fall more than this far below the duty that would hold its current speed. This bounds the braking current, and with it the energy pushed back into the battery. Valid 0.0 to 0.5. |
| ``brake_band_rpm`` | Above this wheel speed the band narrows in proportion to 1/rpm, so braking current stays roughly constant as speed rises instead of growing with it. |
| ``rpm_per_duty`` | Wheel rpm produced by one unit of duty with no load, i.e. the motor's back-EMF constant expressed at the wheel. The band is computed from it. With the band enabled, values outside 300 to 340 are rejected as a likely typo and the band is switched off. |
| ``release_hold_s`` | Optional. Keeps the motors actively braked for this many seconds after the wheels read zero before releasing them, which can help hold the robot on a slope. ``0.0`` (default) releases immediately. Accepted range 0 to 1. |
| ``brake_momentum_carry`` | Opt-in (default ``false``). The band hands a wheel back to the PID when its speed rises during braking, which is how a downhill roll is detected. A robot released in the middle of a short push keeps speeding up for about 0.1 to 0.2 s from momentum, which that rule mistook for a hill, so some stops were firm and others soft. With this on, a rise within the first 200 ms of a stop is followed rather than treated as a hill; a real downhill roll is still handed to the PID, at most 200 ms later. **On for the MAX 130.** |

**Why the braking band exists.** The wheel controller accumulates duty and lowers it gradually on a stop. Without the band it overshoots through zero and briefly commands the opposite direction while the wheel is still turning, which on a VESC means plugging the motor: the robot stops with a sharp kick and can rock. At high speed the same controller can brake hard enough to push the battery's regenerative current past what its protection circuit accepts, which opens the charge path and lets the bus voltage climb far above the pack voltage. The band removes both: duty lands on zero at low speed and the motor's own short-circuit brake finishes the stop, and braking current is capped at speed.

**Shipped values.** Only the MAX configs enable the band:

```yaml
    rest_wheel_rpm: 8.0
    brake_band_duty: 0.10         # MAX 150; 0.20 on the MAX 130
    brake_band_rpm: 160.0
    brake_momentum_carry: false   # true on the MAX 130
    rpm_per_duty: 325.0
    release_hold_s: 0.0
```

**Choosing ``brake_band_duty``.** The band sets how firmly the robot stops. On an unloaded MAX 130, 0.10 gave about 1.1 m/s^2 (1.8 s from 2.2 m/s) and 0.20 gave about 2.4 m/s^2 (0.9 s from 2.2 m/s). With 0.20 and ``brake_momentum_carry`` on, all 35 pad stops in a recorded drive stayed on the band with a peak motor current of 15 to 31 A, and the bus voltage stayed within 1.7 V of the pack voltage.

**Calibrating ``rpm_per_duty``.** Put the robot on a stand with the wheels clear of the ground, drive it at three or four steady speeds (for example 1, 2, 3 and 3.8 m/s) and read the wheel rpm and duty from the VESC status frames. Divide rpm by duty at each speed and use the value measured at the higher speeds. On the MAX 130 this measured 322 to 329, so 325 is used. Stay within 320 to 335 unless you have measured otherwise: higher values brake harder and can trip the battery protection, lower values brake more softly and can let the robot roll further downhill.

The band applies in ``INDEPENDENT_WHEEL`` mode only. It does not act during an emergency stop, which always brakes as hard as the motors allow.

### Speed feedback at low speed

On CAN robots the driver takes each wheel's speed from the VESC status message (electrical RPM). With hall-sensored motors, the VESC reports roughly **half the real speed below its *Hall Interpolation ERPM* setting** (VESC Tool, Motor Settings → FOC → Hall Sensors; default 500) and the correct speed above it. Everything built on that value is then wrong at low speed: the wheel controller holds the under-reading at target, so the robot drives too fast, and odometry under-reports distance by the same factor.

Measured on a MITI (direct-drive hub motors, 15 pole pairs), true speed from the VESC tachometer ÷ reported speed:

| Command | True eRPM | Interp. 500 | Interp. 150 | Interp. 50 |
| --- | --- | --- | --- | --- |
| 0.05 m/s | 57 | – | 2.1 | 1.2 |
| 0.1 m/s | 113 | 2.2–2.6 | 2.1 | 1.03–1.09 |
| 0.2 m/s | 228 | 1.5–2.3 | 1.00 | 1.00 |
| 0.4 m/s | 452 | 1.01–1.11 | 0.99 | 1.00 |
| 0.8 m/s | 905 | 0.99 | 0.99 | 0.99 |

**Fix: set *Hall Interpolation ERPM* to 50 on every VESC** and write the configuration. On the MITI this brought odometry within 0.5% of a tape measurement at 0.2 m/s (it was 32% short before). Below about 100 eRPM (≈0.07 m/s on a MITI) the reported speed is still unreliable because too few hall edges arrive. The setting lives in the VESCs, not in this repository, so it must be applied to each robot. Direct-drive robots are the most affected; geared robots spin their motors faster at the same ground speed, but a MAX with hall sensors at the default setting is still affected below about 0.18 m/s.

``use_tachometer_speed`` (default ``false``) is a fallback that computes each wheel's speed from the VESC tachometer (CAN status 5) instead. It is correct at every speed but updates more slowly at low speed, so it is best left off once the VESC setting above is applied. It requires status 5 to be enabled on every VESC; a wheel whose tachometer goes quiet falls back to the status value.

**Where to see the tachometer.** No topic carries the tachometer on its own. With ``use_tachometer_speed: true`` the tachometer speed *replaces* the wheel speed everywhere the driver publishes it: ``/joint_states`` ``velocity``, ``/robot_status`` indices 1, 6, 11 and 16, and the wheel odometry. With it ``false`` (the default) the driver still decodes the tachometer but publishes nothing from it. To compare the two sources directly, read the CAN bus:

```bash
candump -ta rovercan,1B00:1FF00   # status 5 frames, ID 0x1B0N for VESC N
```

Bytes 0-3 are the tachometer, a signed 32-bit count that grows by 6 per electrical revolution (on a MITI, 6 × 15 = 90 counts per wheel revolution); bytes 4-5 are the bus voltage × 10. Wheel rpm = change in count ÷ 6 ÷ seconds × 60 ÷ ``motor_pole_pairs`` ÷ ``gear_ratio``. VESC Tool shows the same counter as *Tachometer* in its realtime data. Status 5 must be enabled on each VESC (VESC Tool, App Settings → General → CAN Status Message Rate).

### Feedforward and launch control

Feedforward gives each wheel the duty its target speed needs straight away, from a calibrated model of the motor, so the PID only has to correct the small remainder. The result is faster response without overshoot and a quieter drive at low gains. It applies to ``INDEPENDENT_WHEEL`` mode, is opt-in per robot, and is enabled on the MITI and the MAX 130. Every parameter defaults to off; with ``ff_rpm_per_duty`` at 0 the controller behaves exactly as without it.

| Parameter | Description |
| --- | --- |
| ``ff_rpm_per_duty`` | Enables feedforward. Each wheel is given ``ff_static_duty + abs(target rpm) / ff_rpm_per_duty`` immediately, and the PID only corrects the remainder. Measured under load on the ground, not on a stand. |
| ``ff_static_duty`` | Duty needed just to keep the wheels rolling (friction). |
| ``ff_turn_duty`` | Extra duty that helps a pivot break the tyres free. It acts only on the turning part of a command, so it adds no forward push in an arc, and fades out as each wheel reaches its target. |
| ``ff_calibration_voltage`` | Battery voltage at which the feedforward was calibrated (0 = off). The feedforward is scaled by ``calibration voltage ÷ battery voltage`` (limited to 0.7–1.4), so the same duty-per-speed holds as the battery drains or on a fuller pack. Uses the voltage the VESCs report. |
| ``low_speed_trust_rpm`` | Below this wheel speed the speed feedback is treated as unreliable: after a command change the PID stays out for the full launch window and then runs at 25% strength. Around 100 eRPM expressed in wheel rpm (7.0 on a MITI). |
| ``wheel_speed_filter`` | Smoothing of the speed the PID sees (0 = off, 0.5 = moderate). Does not affect odometry. |
| ``ff_correction_decay`` | Per-cycle decay applied to the PID's correction on top of the feedforward (``0`` = the standard output decay of 0.989; ``1.0`` = no decay; otherwise 0.9 to 1.0). With the standard decay the correction leaks away, which leaves a steady speed error; on the MAX 130 the inner wheels of an arc ran 11 to 17% fast. ``1.0`` removed that error and halved the current at the start of an arc (34.7 A to 18.9 A). |
| ``ff_correction_release`` | Opt-in (default ``false``). The launch hold keeps the PID out after a command change, which also froze a correction that no longer fits. With this on, a stale correction is cleared at once: when a wheel still rolling one way must reverse (driving forward, then pivoting), and when a correction points away from the wheel's new target (after a turn ends). On the MAX 130 it shortened the forward drift before a pivot from 0.16 m to 0.08 m, and the dip in forward speed after a turn while weaving from 20% (up to 49%) to 4% (up to 8%). |

With feedforward on, the controller also: ramps the feedforward toward the command at the acceleration limits; keeps the PID out after each command change until that wheel reaches 85% of its target (at most 0.6 s), which removes the launch overshoot; never drives a rolling wheel backwards on a stop; and only cuts small duties to zero (a VESC brake) for wheels meant to be stopped, which removes the stop-go jerk when crawling. Emergency stop, stale feedback and the command timeout bypass all of it. Odometry and ``/joint_states`` are never affected by these parameters.

**Calibration.** On the ground, drive steady speeds in both directions (for example ±0.1, 0.2, 0.4 and 0.6 m/s), record the settled duty and true wheel rpm from the VESC status frames, and fit ``duty = static + rpm / rpm_per_duty``. The values depend on the robot model, its tyres and the floor; set ``ff_calibration_voltage`` to the battery voltage during calibration. After calibrating, retune the gains lower (see *Motor control gains*). The complete MITI settings, calibrated at 39.4 V:

```yaml
    wheel_base: 0.60              # effective track width, see Kinematics
    motor_control_p_gain: 0.0002
    motor_control_i_gain: 0.00002
    motor_control_d_gain: 0.00002
    ff_rpm_per_duty: 877.0
    ff_static_duty: 0.0072
    ff_turn_duty: 0.06
    ff_calibration_voltage: 39.4
    wheel_speed_filter: 0.5
    low_speed_trust_rpm: 7.0
    use_tachometer_speed: false
```

The MAX 130 settings, calibrated at 40.3 V without payload (*Hall Interpolation ERPM* 50 on every VESC):

```yaml
    wheel_radius: 0.155           # effective radius, see Kinematics
    wheel_base: 0.90              # effective track width, see Kinematics
    motor_control_p_gain: 0.0005
    motor_control_i_gain: 0.0
    motor_control_d_gain: 0.000025
    ff_rpm_per_duty: 322.0
    ff_static_duty: 0.021
    ff_turn_duty: 0.0
    ff_calibration_voltage: 40.3
    ff_correction_decay: 1.0
    ff_correction_release: true
    low_speed_trust_rpm: 2.0
```

On the ground this drove 3.015 m on the tape for 3.0 m commanded, with odometry within 0.5%, pivots at 102% and arcs at 103% of the commanded turn rate.

### Diagnostics

| Parameter | Description |
| --- | --- |
| ``odometry_frequency`` | Publish rate for the wheel odometry topic, in Hz. |
| ``linear_covariance`` / ``yaw_covariance`` | Uncertainty published on the odometry **twist**, i.e. the measured velocity. |
| ``pose_linear_covariance`` / ``pose_yaw_covariance`` | Uncertainty published on the odometry **pose**. The pose is dead reckoned from wheel rotation, so it drifts and these must not be zero. A fusion node reads an all-zero covariance as "no uncertainty" and will trust wheel odometry over every other sensor. |
| ``robot_status_frequency`` | Publish rate for the robot status topic, in Hz. |

### Battery

| Parameter | Description |
| --- | --- |
| ``battery_cells`` | Cells in series in the battery pack: 10 on the Mini, MITI, MAX and MEGA (36 V nominal, 42 V full), 4 on the Zero. |
| ``battery_max_cell_voltage`` | Cell voltage reported as 100%. Default ``4.2``. |
| ``battery_min_cell_voltage`` | Cell voltage reported as 0%. Default ``3.4``: 34 V on the standard 10-cell (36 V nominal) pack, which leaves a small reserve above the battery protection cut-off. |
| ``battery_voltage_multiplier`` | Correction for the voltage the motor controller reports, measured against a meter. ``1.025`` on the MITI, ``1.0`` elsewhere. |

The percentage these produce is described under ``battery_status``.

### Motor control gains

| Parameter | Description |
| --- | --- |
| ``motor_control_p_gain`` | On the CAN robots the controller output is **added** to the previous duty every cycle, so this gain behaves as the integral term: it sets how quickly duty ramps toward the target and how small the steady-state speed error is. |
| ``motor_control_i_gain`` | Because the output is accumulated, this acts as a double integrator. Keep it at zero unless feedforward is enabled; with feedforward the MITI uses a small value to remove the last steady-state error. Larger values cause overshoot. |
| ``motor_control_d_gain`` | On the CAN robots this behaves as the proportional term, and provides the damping. Too low and the wheels overshoot and ring after a speed change; too high and turning in place goes unstable. |

Retune the gains if you change ``motor_pole_pairs``, ``gear_ratio``, wheel size, motors or the VESC *Hall Interpolation ERPM*. The controller's feedback is the measured wheel speed, so anything that changes that number changes the effective loop gain.

Shipped gains, tuned on hardware:

| Robot | ``p_gain`` | ``i_gain`` | ``d_gain`` | Notes |
| --- | --- | --- | --- | --- |
| Mini | 0.0008 | 0.0 | 0.00006 | Tuned on a Mini, Orin Nano, ROS 2 Jazzy |
| MITI | 0.0002 | 0.00002 | 0.00002 | With feedforward. Requires *Hall Interpolation ERPM* 50 on every VESC; see *Speed feedback at low speed* |
| MAX 130 | 0.0005 | 0.0 | 0.000025 | With feedforward, tuned without payload. Without feedforward use 0.0012 / 0.0 / 0.00006 (tuned with a 50 to 70 lb payload) |
| MAX 150 | 0.0012 | 0.0 | 0.00006 | PID only, no feedforward; same drivetrain as the MAX 130, verify on the first unit |
| MEGA | 0.0012 | 0.0 | 0.000005 | |

### Control mode

| Parameter | Description |
| --- | --- |
| ``control_mode`` | ``INDEPENDENT_WHEEL`` (also accepted as ``closed_loop``) runs the per-wheel PID against measured wheel speed and is the default. ``TRACTION_CONTROL`` runs one PID per side and cuts power to the faster wheel on that side; it is experimental, and on a MITI it doubled speed ripple when turning in place, so it is not recommended. On the Mini, MITI, MAX and MEGA any other value is treated as ``INDEPENDENT_WHEEL``, because ``OPEN_LOOP`` would command full duty on those robots; the driver logs a warning. The mode in use is logged at startup. |

### Speed limits and steering response

| Parameter | Description |
| --- | --- |
| ``linear_top_speed`` | Upper bound on commanded forward speed, m/s. Applies to every source of ``cmd_vel``, the gamepad included. Defaults to 0, which means no bound. |
| ``angular_top_speed`` | Upper bound on commanded yaw rate, rad/s. Defaults to 0, which means no bound. |
| ``angular_a_coef``, ``angular_b_coef``, ``angular_c_coef`` | Coefficients of a quadratic that scales the commanded yaw rate by the robot's measured forward speed: ``scale = a*v^2 + b*v + c``. Use it to reduce steering authority as the robot speeds up. All three default to 0. |
| ``angular_min_scale``, ``angular_max_scale`` | Clamp on that scale factor. Both default to 1.0, which makes the quadratic inert: **leave them at 1.0 unless you are deliberately tuning steering response**, because with the coefficients at 0 the raw scale would otherwise clamp to zero and the robot would not turn. |

### Topics and frames

| Parameter | Description |
| --- | --- |
| ``speed_topic`` | Velocity command topic the driver subscribes to. Defaults to ``/cmd_vel/managed``; the shipped configs set ``/cmd_vel``. |
| ``odom_topic`` | Odometry publish topic, ``/odometry/wheels`` on the shipped configs. |
| ``odom_frame_id`` / ``odom_child_frame_id`` | Frame names in the odometry message, normally ``odom`` and ``base_link``. |
| ``publish_tf`` | Whether the driver broadcasts the odom to base_link transform. **False on every shipped config**, because the transform is normally published by a localisation node fusing wheel odometry with other sensors. Setting it true while such a node runs gives two publishers of the same transform. |
| ``robot_status_topic`` / ``robot_info_topic`` | Where the status and info arrays are published. |
| ``trim_topic`` | Rover Pro only: runtime steering trim, ``/trim_event``. On the Mini, MITI, MAX and MEGA it is ignored (the driver logs once); use ``wheel_trim_fl`` / ``fr`` / ``rl`` / ``rr`` instead. |

### Emergency stop

| Parameter | Description |
| --- | --- |
| ``estop_trigger_topic`` | A ``std_msgs/Bool`` of ``true`` here latches the robot stopped. Default ``/soft_estop/trigger``. |
| ``estop_reset_topic`` | A ``std_msgs/Bool`` of ``true`` here clears it. Default ``/soft_estop/reset``. |
| ``estop_status_topic`` | Where the current estop state is published (see below). Default ``/soft_estop/status``. |
| ``estop_state`` | State at startup. ``true`` makes the robot boot already stopped, so it cannot move until the estop is reset. ``false`` on every shipped config. |

Every shipped config lists these keys explicitly with their values, so each robot's estop setup is visible in its config file.

**How the emergency stop behaves.** When the trigger arrives, the next control cycle (30 ms) sends a duty of zero to every VESC, which short-circuits the motors and brakes as hard as they allow. Stick and ``cmd_vel`` input is ignored while the stop is latched. The wheel controller's accumulated duty, PIDs and braking state are cleared, so when the stop is reset the robot resumes from rest with no jump; it moves again only when a new, non-zero command arrives.

From the controller, press **Cross (✕)** to stop and **Circle (○)** to reset. From a terminal:

```bash
ros2 topic pub --once /soft_estop/trigger std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /soft_estop/reset   std_msgs/msg/Bool "{data: true}"
```

**Checking the estop state.** The driver publishes the current state as a latched ``std_msgs/Bool`` on ``/soft_estop/status``: ``true`` while the estop is engaged, ``false`` when released. It is sent at startup and on every change, and a subscriber that joins later receives the current value immediately.

```bash
ros2 topic echo --once /soft_estop/status     # current state
ros2 topic echo /soft_estop/status            # follow changes live
```

The driver log records the same information:

```bash
journalctl -u roverrobotics -b --no-pager --grep "Estop state is|Software Estop" | tail -1   # current state
journalctl -u roverrobotics -f --grep "Estop state is|Software Estop"                        # live
```

``Estop state is currently active/inactive`` is the state the driver started in; ``Software Estop activated/deactivated`` marks each change. Neither the topic nor the log sees a physical e-stop or power switch.

Measured on a loaded MAX 130: from 2.4 m/s the robot stops in about 0.65 s; from full speed (about 4.6 m/s) in about 1.4 s. An emergency stop at full speed returns a large amount of energy to the battery and briefly raised the bus to about 55 V in testing, so do not use it as the routine way of stopping at top speed.

</details>


## Published Topics and Units

<details>
<summary>Show topics, message types and units</summary>

All values are SI, following standard ROS message conventions. The message types carry no unit metadata, so they are listed here.

### `/joint_states` (`sensor_msgs/JointState`)

One entry per driven wheel, named after the URDF joints ``fl_wheel_to_chassis``, ``fr_wheel_to_chassis``, ``rl_wheel_to_chassis``, ``rr_wheel_to_chassis``. Published at ``odometry_frequency``.

| field | unit | meaning |
| --- | --- | --- |
| ``position`` | radians | Cumulative angle that wheel has rotated since the driver started. It is not wrapped to one revolution, and it resets when the node restarts. Multiply by ``wheel_radius`` for distance that wheel has covered. |
| ``velocity`` | radians/second | Current rotational speed of that wheel. Multiply by ``wheel_radius`` for that wheel's ground speed in m/s. |

``position`` is integrated from ``velocity`` inside the driver rather than read from the VESC tachometer, so it accumulates drift and any lost CAN frame is lost distance. Use ``velocity`` when you want an instantaneous measurement, for example when balancing wheel trims.

Only robots with four driven wheels publish this (Mini, MITI, MAX, MEGA). The Rover Pro, Zero and Mini 2WD have different joints in their URDFs and are not covered.

### `/odometry/wheels` (`nav_msgs/Odometry`)

| field | unit |
| --- | --- |
| ``pose.pose.position`` | metres |
| ``pose.pose.orientation`` | quaternion |
| ``twist.twist.linear.x`` | metres/second |
| ``twist.twist.angular.z`` | radians/second |

The pose is integrated from the **instantaneous** wheel velocity. The rolling mean is used only for the published twist, because integrating a smoothed velocity makes the pose lag the robot by half the averaging window and turns every acceleration into position error.

Yaw is wrapped to [-pi, pi] rather than accumulating without bound.

Covariance is a row-major 6x6 over (x, y, z, roll, pitch, yaw), so the diagonal is at indices 0, 7, 14, 21, 28, 35. Pose x/y/yaw and twist vx/vyaw come from the parameters above. Lateral velocity is structurally zero on a differential drive, so its covariance is near zero rather than being given the forward-velocity value. z, roll and pitch are not observable on a planar drive and are published as 1e6 so a fusion node ignores them instead of trusting a zero.

**The pose is not corrected by anything.** It drifts, and on a skid-steer the yaw drifts fastest because turning requires the wheels to scrape. Fuse it with an IMU or a scan matcher for anything that needs absolute position.

#### Resetting the pose

```bash
ros2 topic pub --once /roverrobotics_driver/reset_odometry std_msgs/msg/Empty "{}"
```

Zeroes x, y and yaw without restarting the driver. Useful at the start of a measured test run.

### `/cmd_vel` (`geometry_msgs/Twist`, subscribed)

| field | unit | meaning |
| --- | --- | --- |
| ``linear.x`` | metres/second | Forward speed. Positive is forward. |
| ``angular.z`` | radians/second | Yaw rate. Positive is counter-clockwise (turning left). |

``linear.y``, ``linear.z``, ``angular.x`` and ``angular.y`` are ignored on a differential drive.

The teleop ceiling comes from the controller config, not the driver. In ``ps4_controller_config.yaml`` and ``ps5_controller_config.yaml`` the ``scale`` entry sets the value at full stick deflection, so ``LEFT_JOY_VERT: scale: 1.25`` means full forward stick publishes ``linear.x = 1.25`` m/s, and ``RIGHT_JOY_HORIZ: scale: 2.5`` means full sideways stick publishes ``angular.z = 2.5`` rad/s. Raise or lower those to change the robot's top teleop speed.

To change the teleop feel for one robot type without editing those shared files, add a ``joy_manager`` block to that robot's config; its ``*_teleop.launch.py`` passes it to the controller launch. The Rover Pro and the MAX use this. The MAX 130 block starts at 1.25 m/s and 1.25 rad/s at full stick, adds 0.3125 per D-pad press and stops at 1.875 on both axes:

```yaml
joy_manager:
  ros__parameters:
    start_lin_throttle: 1.0     # x the stick scale 1.25 = 1.25 m/s
    lin_increment: 0.25
    max_lin_speed: 1.875
    start_ang_throttle: 0.5     # x the stick scale 2.5 = 1.25 rad/s
    ang_increment: 0.125
    max_ang_speed: 1.875
```

``topics.yaml`` sets a fleet-wide ``max_lin_speed`` of 2.5 m/s and ``max_ang_speed`` of 5.0 rad/s under ``throttle``, which applies to every robot that does not define its own ``joy_manager`` block. A robot's own block overrides it.

``max_lin_speed`` and ``max_ang_speed`` also stop the D-pad: a press that would take full stick past the cap sets the multiplier so that full stick lands exactly on it, and a press made at the cap is refused with two taps on the controller. Full stick therefore always reaches the cap and never goes past it, however the D-pad was pressed before. ``max_teleop.launch.py`` reads the same config file as ``max.launch.py``; if you switch ``max.launch.py`` to ``max_130_config.yaml``, switch ``max_teleop.launch.py`` too.

### `rover_<robot_type>/battery_status` (`sensor_msgs/BatteryState`)

| field | unit | notes |
| --- | --- | --- |
| ``voltage`` | volts | bus voltage measured at the motor controller; on the Rover Pro, battery section A (register 24) times ``battery_volts_per_count_a``, NaN (unknown) while the reading is stale, while the board boots or while register 24 reads 0 |
| ``current`` | amps | input current of one motor controller, **not the battery current**; see the note below |
| ``percentage`` | **percent, 0 to 100** | estimated from voltage; see the notes below |
| ``present`` | bool | true whenever the driver has a live connection to the robot |
| ``power_supply_status`` | enum | UNKNOWN on the CAN robots; on the Rover Pro, from the dock state (register 38); see the note below |

``header.stamp`` is set from the node clock on every publish.

**``percentage`` is deliberately 0 to 100, not the 0 to 1 that the message definition specifies.** Rover Robotics publishes the state of charge directly because it is what customers already read and it is easier to interpret in a terminal. A generic battery widget that assumes the ROS convention will therefore read it 100 times too high. Divide by 100 if you are feeding a tool that expects the standard range.

**``current`` does not measure the battery.** The robots have no battery current sensor. The value is the input current reported by one motor controller (the VESC with CAN ID 1, the only one that sends its input-current status), so it covers one of four motors and excludes the other three, the computer and accessories. It is positive while that motor drives and negative while it regenerates during braking. Use it as a rough indication of that motor's load, not of the battery.

**``percentage`` is an estimate from voltage,** mapped linearly from ``battery_min_cell_voltage`` to ``battery_max_cell_voltage`` times ``battery_cells`` after applying ``battery_voltage_multiplier`` (see *Battery*); on a 10-cell pack that is 34 V (0%) to 42 V (100%). There is no load compensation: it drops while the motors draw current and rises again at rest, so read it with the robot idle.

**On the Rover Pro with firmware 20007 or later, ``percentage`` is the packs' own state of charge** (SMBus RelativeStateOfCharge of battery A and B, registers 34 and 36): the mean of the two when both are valid, the one that is valid otherwise. A reading counts as valid at 0–100 % and less than 10 s old; battery A is not used while the I2C2 bus is stuck, because the board then keeps its last value. Only when neither pack reports does the driver fall back to the voltage map (register 24, 750–970 counts), which swings with load (6–89 % was seen while driving). The driver logs the source when it starts and whenever it changes ("battery percentage source: smbus_soc_a+b …"), and ``/diagnostics`` shows it as ``percentage_source`` in ``rover_pro: battery``. Older Pro firmware always uses the voltage map.

**``power_supply_status``** is UNKNOWN on the CAN robots (Mini, MITI, MAX and MEGA). Detecting charging needs a current sensor on the battery, which these robots do not have: a charger connected to the battery never passes through a motor controller, and the only negative current a motor controller sees is its own motor regenerating. On the Rover Pro it comes from the dock: the board reads the docking station's charger and register 38 holds 0xDADA while the robot sits on the dock (the board then powers the robot from one battery section at a time, alternating). Off the dock it reads 0xFFFF (no charger device answers); only 0xDADA counts as docked. On the dock it is CHARGING, or FULL at 100%; off the dock (any other non-zero value) it is DISCHARGING, because the robot then runs from its packs; UNKNOWN until register 38 has answered, while it reads 0 (the board has not read the charger yet), while the board boots, or when its last reading is more than a few poll periods (at least 5 s) old. The voltage follows the same rule: NaN rather than a stale value or the 0 V a booting board reports, and the voltage-map ``percentage`` is then NaN too. No current reading is used: the board's battery current registers do not change while the robot charges on the dock (they only measure discharge). ``/diagnostics`` shows ``on_dock_charging`` and ``charger_state_raw`` in ``rover_pro: battery``; ``on_dock_charging`` is empty (unknown) while register 38 reads 0 or its reading is old.

**Rover Pro ``voltage`` calibration.** The two battery sections are in parallel on one bus; ``voltage`` is section A (register 24) times ``battery_volts_per_count_a``, and ``/diagnostics`` shows both sections (``battery_a_volts`` / ``battery_b_volts`` with their raw counts and scales). The nominal divider gives 0.01708 V per count, which read about 1 % low against a meter at the battery terminals; the measured scale was constant at rest and under load. ``pro_config.yaml`` carries the values measured in the acceptance test of one robot (0.01724 for A, 0.01719 for B); measure each robot and set its own. Values outside 0.0160–0.0185 are refused with an ERROR and the default is used. ``voltage`` is published on every identified firmware build (NaN until register 24 answers).

Fields the VESCs do not report are left at their defaults: ``temperature``, ``charge``, ``capacity``, ``design_capacity``, ``power_supply_health``, ``power_supply_technology``, ``location``, ``cell_voltage`` and ``cell_temperature``.

### `rover_<robot_type>/serial_number` (`std_msgs/String`)

The unit's serial number, taken from the ``serial_number`` parameter in the robot config. It is free text, so any scheme works: digits, letters, dashes, any length.

Published **once at startup with transient-local (latched) durability**, so a subscriber that starts later still receives it without the driver republishing. Read it with:

```bash
ros2 topic echo /rover_miti/serial_number --once
```

The parameter defaults to an empty string. When it is unset the driver still publishes, and logs a warning at startup so a missing serial is visible rather than silent. To set it, edit the robot's config file and restart the driver:

```yaml
roverrobotics_driver:
  ros__parameters:
    serial_number: "MITI-2024-0042"
```

### `/soft_estop/status` (`std_msgs/Bool`)

``true`` while the software emergency stop is engaged, ``false`` when it is released. Latched (transient-local), published at startup and on every change. See *Emergency stop*.

### `/robot_info` (`std_msgs/Float32MultiArray`)

Five values: robot GUID, firmware version, speed limit, fan speed and fault flag.

Two caveats. It is **not published periodically**: it publishes only when a ``std_msgs/Bool`` of ``true`` arrives on ``robot_info_request_topic`` (default ``/robot_info/request``). And because the message is ``Float32MultiArray``, any value above 16,777,216 loses precision silently, so it is not a suitable place for a serial number. Use ``serial_number`` above instead.

### `/robot_status` (`std_msgs/Float32MultiArray`)

A flat, unlabelled array. Indices 0-19 are five values per motor in the order id, rpm, current, temperature, MOSFET temperature, for motors 1 to 4. So per-wheel RPM sits at indices 1, 6, 11 and 16. RPM here is **wheel** RPM, after the pole-pair and gear-ratio conversion. Prefer ``/joint_states`` for per-wheel work.


### `/diagnostics` (`diagnostic_msgs/DiagnosticArray`, 5 Hz)

Why the robot will or will not move, in the standard ROS diagnostics format, so ``rqt_robot_monitor`` and the usual tooling read it without any extra work. One status, named ``roverrobotics_driver: drivetrain``.

``level`` is **OK** when the robot is ready, **WARN** for an engaged software emergency stop, and **ERROR** when something is wrong that an operator cannot clear from the controller: a motor controller that has stopped answering, or no data at all.

| Key | Meaning |
| --- | --- |
| ``motion_blocked_by`` | ``none``, ``soft_estop``, ``stale_vesc`` or ``cmd_timeout`` — why the control loop is refusing to move |
| ``soft_estop`` | ``true`` while the **software** emergency stop is engaged |
| ``stale_vesc`` | 0 when every motor controller is fresh, else the id of the stalest |
| ``vesc1_age_ms`` … ``vesc4_age_ms`` | How long since each motor controller last reported, in ms. Capped at 100000, reported as "none received" in the log |
| ``cmd_age_ms`` | Age of the last velocity command when the control loop last looked |

The driver holds every motor stopped while any motor controller's feedback is stale, and before this topic existed it said so only on its standard error stream: a robot with a dead wheel looked healthy on every topic. The per-wheel ages matter because one unplugged connector often silences two motor controllers, which a single id would not tell you.

**This reports the software emergency stop only.** The hardware emergency stops are not wired to the computer, and nothing in this message speaks for them.

### Timestamps

Every message type that has a header carries a stamp set from the node clock: ``/odometry/wheels``, ``/joint_states``, ``rover_<type>/battery_status`` and the ``odom`` transform.

``/robot_status``, ``/robot_info`` and ``rover_<type>/serial_number`` use ``std_msgs`` types, which have **no header field at all**, so they cannot carry a timestamp. A timestamp also cannot be smuggled into the ``Float32MultiArray`` payload, because a ROS epoch time needs 31 bits and ``float32`` holds only 24 bits of mantissa, so the value would be silently rounded. Giving those topics a stamp would mean changing their message types.

Per-wheel RPM and battery state are both available on stamped topics already: use ``/joint_states`` and ``rover_<type>/battery_status`` when you need to correlate readings in time.

</details>


## Rover Pro

<details>
<summary>Show Rover Pro firmware, configuration, teleop and troubleshooting</summary>

**In this section:**

- [What's new for the Rover Pro](#whats-new-for-the-rover-pro)
- [Which firmware does my robot run?](#which-firmware-does-my-robot-run)
- [Firmware compatibility](#firmware-compatibility)
- [Updating the firmware](#updating-the-firmware)
- [Control modes](#control-modes)
- [Why the robot holds still](#why-the-robot-holds-still)
- [Configuring `pro_config.yaml`](#configuring-pro_configyaml)
- [Closed-loop options (`fw.cl_flags`)](#closed-loop-options-fwcl_flags)
- [Teleop on the Rover Pro (PS5)](#teleop-on-the-rover-pro-ps5)
- [Tuning](#tuning)
- [Rover Pro diagnostics](#rover-pro-diagnostics)
- [Rover Pro troubleshooting](#rover-pro-troubleshooting)

The Rover Pro differs from the other robots: it is a tracked robot with a front flipper, it talks to one motor board over USB serial (``/dev/rover-pro``) instead of CAN, and that board runs its own firmware with an optional speed controller. Everything in this section applies to the Pro only. Its settings live in ``roverrobotics_driver/config/pro_config.yaml``, its controller mapping in ``roverrobotics_driver/config/topics_pro.yaml``. Start it with ``ros2 launch roverrobotics_driver pro.launch.py`` (driver only) or ``pro_teleop.launch.py`` (driver and PS5 controller).

> [!IMPORTANT]
> **Update the driver and the firmware together.** Each firmware build changes what the board can do (closed-loop speed control, a stored settings table, start-up and safety behaviour), and the driver has to know the build to use it safely. This driver identifies the build at every connection and enables only what that build supports. A driver older than this one does not know firmware 2.0.3 (BuildNO 20003) and later: with it the track speed reads at half its value and the battery data is invalid. Order: **update and build the driver first, then flash the firmware, then start the driver and check the version it reports** (see *Which firmware does my robot run?*). The recommended firmware is **2.0.9 (BuildNO 20009)**.

### What's new for the Rover Pro

Compared with the previous driver, which drove every Pro in open loop with no knowledge of the firmware:

- **Firmware identification.** The driver reads the firmware's BuildNO, version, source hash, build date and capabilities at every connection, logs them, and publishes them as read-only parameters (``firmware_build``, ``firmware_version``), a service (``~/get_robot_info``), a latched topic (``firmware_info``) and in ``/diagnostics``. On a build it does not know it holds the motors stopped (``allow_unknown_firmware``).
- **``control_mode: auto`` is the shipped mode.** Firmware closed loop (the board regulates the track speed) on firmware 2.0.9, open loop on 2.0.8 and older. The previous driver shipped ``OPEN_LOOP``. ``OPEN_LOOP`` and ``INDEPENDENT_WHEEL`` are still accepted. See *Control modes*.
- **Firmware parameters from ``pro_config.yaml``.** On 2.0.4 and later the speed controller's parameters (``fw.*``) are written to the board at every start and after every board restart, checked against the board's own ranges, with per-firmware values in ``fw_layout_*`` blocks. On 2.0.9 the driver writes ``fw.cl_flags`` **15** (stick-slip hold and the direction glitch filter on, the firmware default too); 2.0.8 keeps 3.
- **Speed limits.** A speed ceiling on every ``cmd_vel`` source, 1.5 m/s and 4.84 rad/s (``speed_ceiling_enabled``). The PS5 pad reaches at most 1.10 m/s and 4.84 rad/s. ``max_velocity_step`` is 0.2 (4 m/s²) and also limits reversals (the previous file had 0.75). Acceleration limits 1.5 m/s² and 15 rad/s².
- **No drive-off after an interruption.** After a lost link, a board restart, a firmware parameter write or a control-mode step into or out of the firmware closed loop, commands are ignored until a zero command arrives or the commands stop for ``cmd_vel_timeout_sec``. See *Why the robot holds still*.
- **E-stop and stall holds.** After a software emergency-stop release, and after a stall stop (``stall_action: stop``), the robot waits for the sticks to be centred. A command the driver rejects still counts as a command, so a held stick never releases a hold by "silence".
- **``NaN`` or infinite commands stop the robot** instead of being passed on, and do not count as silence either.
- **Factory reset needs the protection permission.** ``~/factory_reset_firmware_params`` is refused unless ``allow_firmware_protection_params`` is ``true``, because the firmware's reset also relaxes the protection limits until the next reboot. A refused reset leaves ``fw.*`` unchanged. Protection limits are never written without that permission.
- **Battery.** ``battery_status.voltage`` uses a measured scale per battery section (``battery_volts_per_count_a`` / ``_b``; the old fixed scale read about 1 % low), and is ``NaN`` rather than a stale or boot-time value. On 2.0.7 and later ``percentage`` is the packs' own state of charge.
- **Charging status from the dock.** ``power_supply_status`` is CHARGING (FULL at 100 %) while the robot sits on the dock, read from the dock charger register, and DISCHARGING off the dock. The previous driver guessed it from the sign of a current that does not change while charging.
- **Diagnostics.** One ``/diagnostics`` status per area (``rover_pro: link``, ``board``, ``firmware``, ``controller``, ``battery``, ``safety`` and more), each with what to check first, a one-screen summary (``rover_pro_doctor``) and an aggregator config for ``rqt_robot_monitor``. The link status counts serial frames the computer could not send (``tx_dropped_frames``, ``tx_write_errors``); a partly written frame is discarded rather than finished late.
- **Setpoint dither (optional, off).** ``pro_setpoint_dither`` averages out the rounding of slow closed-loop setpoints.
- **PS5 teleop.** The flipper is on **L2 / R2**, with a trigger click where the flipper starts to move, a stall cue, speed-step LEDs and a dropped-controller stop. See *Teleop on the Rover Pro (PS5)*.

### Which firmware does my robot run?

Start the driver (``pro.launch.py``, or the robot service) and use any of the following. The examples show a robot on 2.0.9.

**Start-up log.** One line when the build is identified, then the control mode ``auto`` chose:

```text
[roverrobotics_driver]: Firmware: 20009 (fw 2.0.9, src 0abbf2e6, 2026-12-07), profile caps_0x5dff, identified by registers
[roverrobotics_driver]: control mode firmware_closed_loop: auto: FW 20009 (layout 0x0130): firmware_closed_loop
```

``20009`` is the BuildNO, ``fw 2.0.9`` the version, ``src`` the source hash (compare it with the release manifest), then the build date. If a different build appears while the driver runs (a reflash) it logs ``Firmware changed: was …, now …``. Older firmware shows less: ``10009 (1.0.9 family)``, ``20002 (fw 2.0.2, 1.0.9 lineage)``.

**Read-only parameters.** Set by the driver once the build is identified (``0`` and empty before):

```console
$ ros2 param get /roverrobotics_driver firmware_build
Integer value is: 20009
$ ros2 param get /roverrobotics_driver firmware_version
String value is: 2.0.9
```

**Service ``~/get_robot_info``** (``std_srvs/srv/Trigger``). ``success`` is true once the build is identified; ``message`` is JSON with the version, source hash, build date and capabilities (shortened here):

```console
$ ros2 service call /roverrobotics_driver/get_robot_info std_srvs/srv/Trigger
response:
std_srvs.srv.Trigger_Response(success=True, message='{"summary": "20009 (fw 2.0.9, src 0abbf2e6, 2026-12-07)", "serial_number": "", "build_no": "20009", "family": "id_registers", "version": "2.0.9", "source_hash": "0abbf2e6", "build_date": "2026-12-07", "capabilities": "0x5dff", "profile": "caps_0x5dff", "resolved_by": "registers", "firmware_state": "resolved", "motion_allowed": "true", ...}')
```

The same values are on the latched topic ``/firmware_info`` (``diagnostic_msgs/DiagnosticStatus``): ``ros2 topic echo --once /firmware_info``.

**``/diagnostics``, status ``rover_pro: firmware``.** The message carries the summary, the values add the parameter layout and the state of the board's settings table:

```console
$ ros2 topic echo /diagnostics | grep -A 12 "name: 'rover_pro: firmware'"
  name: 'rover_pro: firmware'
  message: ok, 20009 (fw 2.0.9, src 0abbf2e6, 2026-12-07)
  ...
  - key: build_no
    value: '20009'
  - key: version
    value: 2.0.9
```

**``rover_pro_doctor``.** One screen for every Rover Pro status, worst first; the firmware line shows the build, version, layout and table state:

```console
$ ros2 run roverrobotics_driver rover_pro_doctor
Rover Pro ?: OK  (0 error, 0 warn, 0 stale, 13 ok)
...
OK    firmware     ok, 20009 (fw 2.0.9, src 0abbf2e6, 2026-12-07)
                   build_no=20009  version=2.0.9  param_layout=0x0130  param_status_bits=LOADED
```

(``?`` is the ``serial_number`` from ``pro_config.yaml``; set it to see the robot's serial there.)

### Firmware compatibility

The firmware is published in the Rover Pro firmware repository, **[RoverRobotics/roverpro-firmware](https://github.com/RoverRobotics/roverpro-firmware)**: the hex files are attached to its GitHub releases, each with a manifest giving the BuildNO, source hash and md5, and its README has the release notes and the flashing procedure. **Use 2.0.9.** The driver reads the BuildNO and the board's parameter layout at every connection; the layout, not the BuildNO, decides which firmware parameters exist and what their ranges are.

| Version | BuildNO | Parameter layout | Status | What works with this driver | ``control_mode: auto`` gives |
| --- | --- | --- | --- | --- | --- |
| **2.0.9** | 20009 | 0x0130 (48 parameters) | **Recommended** | Everything below, plus the new closed-loop options (``fw.cl_flags`` 0–511, 15 written), ``fw.flip_ramp``, the battery soft limit ``fw_protection.bat_ilim_pct``, and the 2.0.9 values in ``/diagnostics`` (direction changes, break-away kicks, boot record, fan start-up, I2C2 bus clears, derates) | **``firmware_closed_loop``** |
| 2.0.8-rc2 (and rc1) | 20008 | 0x012E (46) | Previous build; safe rollback from 2.0.9 | Closed-loop precision parameters ``fw.est_edges`` … ``fw.cl_flags`` (0–3, 3 written), the ``fw_profile`` A/B switch, ``~/controller_state`` fields 26–28. Tell rc1 and rc2 apart by the source hash | ``open_loop`` |
| 2.0.7 | 20007 | 0x0120 (32) | Superseded | ``fw.ol_ramp``, ``fw.u_slew``, battery-overcurrent back-off and fan values, closed-loop range down to ``pro_bytes_per_mps`` 28.2, the thermal, battery protection and I2C2 statuses, the packs' state of charge as ``percentage``. ``fw.sp_accel`` must be 2000–32000 | ``open_loop`` |
| 2.0.6 | 20006 | 0x0117 (23) | Superseded | As 2.0.5, plus the board-ready gate (motors held until the board reports ready) and ``fw.flipper_offset`` | ``open_loop`` |
| 2.0.5 | 20005 | 0x0117 | Superseded | As 2.0.4; saving the table works (off by default) | ``open_loop`` |
| 2.0.4 | 20004 | 0x0117 | Superseded | ``firmware_closed_loop``, ``fw.*`` ids 0–22, ``~/controller_state``. **Do not save the parameter table on 2.0.4**: a saved table stops the board from starting correctly (fixed in 2.0.5) | ``open_loop`` |
| 2.0.3 | 20003 | none | Superseded | ``open_loop`` and ``host_closed_loop``; identity registers (version, source hash, date) | ``open_loop`` |
| 2.0.2 | 20002 | none | Original shipped baseline | ``open_loop`` and ``host_closed_loop``. No firmware parameters; ``firmware_closed_loop`` falls back to ``open_loop`` with an ERROR | ``open_loop`` |
| 1.0.9, 2.0.0 | 10009 | none | Original releases | As 2.0.2 | ``open_loop`` |
| Any other build | — | — | Unknown | **Motors held stopped**, ERROR in ``/diagnostics``. ``allow_unknown_firmware: true`` drives it on a conservative profile at your own risk | — |

What the shipped ``pro_config.yaml`` gives each firmware:

| | 2.0.3 and older | 2.0.4–2.0.6 | 2.0.7 | 2.0.8 | 2.0.9 |
| --- | --- | --- | --- | --- | --- |
| Control mode with ``auto`` | ``open_loop`` | ``open_loop`` | ``open_loop`` | ``open_loop`` | ``firmware_closed_loop`` |
| ``firmware_closed_loop`` possible | no | yes | yes | yes | yes |
| Firmware parameters written | none | ids 0–22 | ids 0–31 | ids 0–45 | ids 0–47 |
| Per-firmware block applied | — | ``fw_layout_0117`` | ``fw_layout_0120`` | ``fw_layout_012e`` | ``fw_layout_012e``, then ``fw_layout_0130`` |
| ``fw.kp`` / ``fw.meas_alpha`` | — | 150 / 0 | 150 / 800 | 250 / 0 | 250 / 0 |
| ``fw.tach_fault_u`` | — | 150 | 150 | 150 | 400 |
| ``fw.cl_flags`` (range) | — | — | — | 3 (0–3) | 15 (0–511) |
| Closed-loop range (``pro_bytes_per_mps``) | — | ≥ 47 | ≥ 28.2 | ≥ 28.2 | ≥ 28.2 |
| ``fw.flipper_offset`` | no | 2.0.6 only | yes | yes | yes |
| ``fw.flip_ramp``, ``fw_protection.bat_ilim_pct`` | no | no | no | no | yes |
| ``fw_profile`` (A/B against the 2.0.7 controller) | no | no | no | yes | yes |

### Updating the firmware

> [!CAUTION]
> **A PICkit flash erases the board's stored settings table and the flipper calibration offset** (and a serial bootloader, if one was installed). The board then runs on its firmware defaults plus the values the driver writes from ``pro_config.yaml`` at every start, so it drives as configured, but the flipper offset reads "never calibrated". Moving from 1.0.9 to any later build also loses the flipper offset, because the memory layout changed. A serial bootloader is expected to keep both, but this is not verified; see the firmware repository.

The full procedure, the bootloader option and how to restore the flipper offset are in the firmware repository's README (*Flashing*). In short, with a PICkit and MPLAB IPE:

1. Update this driver and build it (``colcon build``) **before** flashing.
2. Stop the robot software so nothing holds the serial port (``sudo systemctl stop roverrobotics``). Put the robot on a stand with the tracks off the ground.
3. Keep the hex of the build you have now, so you can roll back.
4. Device **PIC24FJ256GB106**, the board powered by the robot (not by the PICkit), load the release hex, program, then power-cycle the robot. A cold start takes up to about 20 s before the board reports ready; the driver holds the motors until then.
5. Start the robot software and check the version and source hash (see *Which firmware does my robot run?*) against the release manifest. After a PICkit flash ``rover_pro: firmware`` shows ``NO_TABLE`` and ``DIRTY``: expected, the board runs on defaults plus the values the driver wrote.
6. Check the flipper angle at a known pose and restore or recalibrate the offset if needed (below).

**Upgrading from 1.0.9 or 2.0.0 (BuildNO 10009).** Those builds store only the flipper angle offset, and a PICkit flash erases it, so the flipper must be recalibrated after the upgrade; nothing else needs migrating. The full guide is in the firmware repository, **[docs/upgrading-to-2.0.9.md](https://github.com/RoverRobotics/roverpro-firmware/blob/release/2.1/docs/upgrading-to-2.0.9.md)** (based on the firmware sources and the release images; not yet confirmed on a robot). In short:

1. **Before flashing**, on the old build: move the flipper until ``angle_deg`` in ``rover_pro: flipper`` reads about 0 (``ros2 run roverrobotics_driver rover_pro_doctor --all``) and mark that pose. The old builds have no register that reports the offset itself.
2. Flash 2.0.9 with a PICkit as above. ``rover_pro: flipper`` then reports ``flipper offset not calibrated``.
3. Put the flipper back in the marked pose, robot stopped, and read ``angle_deg`` again. With ``offset_deg`` ``not calibrated``, that angle is the offset; if an offset is already stored, use ``(angle_deg + offset_deg) mod 360``.
4. Write it: ``ros2 param set /roverrobotics_driver fw.flipper_offset <offset>``. The board stores it in flash at once. Keep ``flipper_offset: -1`` in ``pro_config.yaml`` so the driver leaves the board's value (or set this chassis's value there to have it written at every start).
5. Check: ``angle_deg`` about 0 at the marked pose and ``offset_deg`` shows the value, also after a power cycle.

The driver has no command for the board's own calibration (cmd 250, three identical frames at neutral); it only writes the offset parameter. The raw-serial calibration is described in the firmware guide.

**Rolling back** from 2.0.9 to 2.0.8-rc2 is safe. With ``control_mode: auto`` the driver selects open loop on 2.0.8 by itself and keeps ``fw.cl_flags`` at 3. Rolling back to 2.0.0 or 1.0.9 needs a PICkit and erases the flipper offset again; recalibrate on the old build (see the firmware guide).

### Control modes

``control_mode`` in ``pro_config.yaml`` picks **one** speed loop. All modes send the same command bytes to the board (125 = stop, 50 bytes per m/s per track); they differ in who regulates the speed.

| Mode | Who controls the speed | Use it for |
| --- | --- | --- |
| ``auto`` (shipped) | ``firmware_closed_loop`` on 2.0.9 (parameter layout 0x0130), ``open_loop`` on 2.0.8 and older. Never ``host_closed_loop``. | The default |
| ``firmware_closed_loop`` | The board's own speed controller (2.0.4 and later); the byte is a speed setpoint. Falls back to ``open_loop`` with an ERROR on older firmware. | Navigation and anything that needs the commanded speed to be the real speed |
| ``open_loop`` | Nobody: the byte is a motor duty. Load, slope and battery voltage decide the real speed, and a track only starts moving at about 0.16 m/s (dead band). ``/diagnostics`` stays **WARN** "speed not regulated". | Driving by hand; the behaviour of older firmware |
| ``host_closed_loop`` | The driver's per-track PID on the computer, using the track speeds the board reports (``motor_control_*_gain``, optional feedforward ``host_ff.*``). ``INDEPENDENT_WHEEL``, ``TRACTION_CONTROL`` and ``closed_loop`` select this mode too. | Firmware without a closed loop |

**How ``auto`` decides.** At every connection (start, board restart, link loss) the driver reads the board's parameter layout while the motors are held neutral, and enters or leaves the firmware closed loop through a checked mode step (an armed command the board confirms) before it reports the board ready. A 2.0.9 board that does not report the closed-loop capability stays in ``open_loop``; so does any board until its layout is read. The start-up log and ``control_mode_source`` in ``rover_pro: controller`` say which mode was chosen and why; with an explicit mode it reads ``control_mode <mode> (configured)``.

**An explicit mode wins.** ``open_loop``, ``host_closed_loop`` or ``firmware_closed_loop`` in ``pro_config.yaml`` (or a launch override) turns ``auto`` off for every firmware. At run time, with the robot stopped (a request while moving is refused with the reason):

```bash
ros2 param set /roverrobotics_driver control_mode open_loop   # explicit, turns auto off
ros2 param set /roverrobotics_driver control_mode auto        # back to auto, applied at once
```

When the board enters or leaves its closed loop, the resume rule applies afterwards (commands ignored until a zero command or silence).

**Do not combine ``host_closed_loop`` with the firmware closed loop.** On a board in firmware closed loop the bytes are speed setpoints, and a second loop on top would fight the board's. The modes are exclusive by design: selecting ``host_closed_loop`` takes the board out of its closed loop first, and ``auto`` never picks it.

**Do not run Nav2 in open loop.** The driver checks once a second which nodes publish on ``speed_topic`` and gives a WARN when a Nav2 node (``nav2_node_patterns``) drives the robot in ``open_loop``.

> [!WARNING]
> **A board in firmware closed loop stays in closed loop when the computer stops talking to it.** A clean stop of the driver switches the board back to open loop. If the driver crashes or is killed, or the USB cable comes out, the board's communication watchdog cuts the motor effort after about 0.33 s and the tracks stop, **but the board does not revert to open loop**. This driver checks and sets the mode every time it connects, so it is not affected. Anything else that drives the board (an older driver, your own program) would inherit closed loop without knowing it: set ``control_mode open_loop`` (robot stopped) before handing the port over, or power-cycle the robot.

### Why the robot holds still

The driver keeps the motors neutral, or ignores commands, in these cases. Each one shows in ``/diagnostics`` (``rover_pro_doctor`` prints them first).

| Hold | Shown as | Released by |
| --- | --- | --- |
| Hardware emergency stop pressed | Nothing: the hardware e-stops are not wired to the computer | Release the button |
| Software emergency stop (Cross, or ``/soft_estop/trigger``) | ``rover_pro: safety`` "soft e-stop active"; ``/soft_estop/status`` true | Circle (or ``/soft_estop/reset``), then centre the sticks: "release refused: centre the sticks" until then |
| After a lost link, a board restart, a firmware parameter write or a control-mode step into or out of the firmware closed loop | ``rover_pro: safety`` "waiting for a zero command after link recovery" | A zero command (sticks centred), or no command for ``cmd_vel_timeout_sec`` |
| Stall stop (``stall_action: stop``) | ``rover_pro: controller`` "stopped after a track stall"; ``drive_left`` / ``drive_right`` "track not moving" | A command back at 0 (below 0.01), or silence |
| Board starting up or busy | ``rover_pro: board`` "board not ready (…)" (cold start: up to about 20–25 s) or "firmware busy (…)" during a parameter write | Wait; power-cycle if it stays |
| Firmware not identified or unknown | ``rover_pro: firmware`` "identifying the firmware", "firmware not identified … still trying" or "unknown firmware build …: motion blocked" | Wait / check the link; flash a supported build, or ``allow_unknown_firmware: true`` |
| Link down | ``rover_pro: link`` "no valid reply for … ms; motors held neutral" or "… missing" | Check the USB cable and the board power |
| No command | ``rover_pro: safety`` "no velocity command for … s -> halted" | Normal when nothing drives; otherwise check the publisher |
| ``NaN`` or infinite command | The robot stops; the command is not applied | Fix the publisher |
| Battery overcurrent latched (2.0.7 and later) | ``rover_pro: battery`` "battery overcurrent latched" | A zero command, then drive more gently |

A command the driver ignores (held, ``NaN``, sent while the link is down or before the board's first reply) still counts as a command: a stream that keeps arriving never releases a hold, and each hold keeps its own release rule. "Silence" means nothing arrives on the velocity topic, whatever the reason. A publisher that paused during an outage counts as silent: an autonomy stack (Nav2) that resumes its goal more than ``cmd_vel_timeout_sec`` after the link is back drives without sending a zero first. Its command is computed after the recovery, so it is fresh, not stale; cancel the goal if that is not wanted. The first start is not held.

### Configuring ``pro_config.yaml``

Edit ``roverrobotics_driver/config/pro_config.yaml`` and rebuild (or use a launch override). The file is the source of truth: the ``fw.*`` values are written to the board at every start. Parameters marked *start-up* need a driver restart; the others can be changed with ``ros2 param set`` while the robot is stopped.

**Safe to change** (the values you would normally adjust):

| Parameter | Shipped | What it does |
| --- | --- | --- |
| ``serial_number`` | ``""`` | The robot's serial, shown in ``/diagnostics`` and on ``rover_pro/serial_number``. |
| ``control_mode`` | ``auto`` | See *Control modes*. |
| ``speed_ceiling_enabled``, ``linear_top_speed``, ``angular_top_speed`` | ``true``, 1.5 m/s, 4.84 rad/s | Speed ceiling on every ``cmd_vel`` source. Lower it freely; ``false`` lifts it, for tuning runs only. |
| ``max_linear_acceleration`` / ``max_angular_acceleration`` / ``max_angular_deceleration`` | 1.5 m/s² / 15.0 rad/s² / 0 | Ramp limits. ``0`` = unlimited; an unlimited turn deceleration stops a turn as soon as you let go. |
| ``max_velocity_step`` | 0.2 | Largest drop in commanded speed per 50 ms when slowing or reversing (4 m/s²). ``0`` = unlimited. |
| ``cmd_vel_timeout_sec`` | 0.3 | Stop after this long without a command. 0.2–5.0 s, otherwise ERROR and the default. |
| ``joy_manager`` block (``lin_increment``, ``ang_increment``, ``max_lin_speed``, ``max_ang_speed``, ``start_*_throttle``, ``flipper_min_effort``, ``flipper_max_effort``) | 0.22 / 0.22 / 1.10 / 4.84 / 0.66, 1.1 / 28 / 55 | PS5 pad speed steps, ceilings and flipper effort band. |
| ``battery_volts_per_count_a`` / ``_b`` | 0.01724 / 0.01719 | Battery voltage per ADC count, section A (``battery_status.voltage``) and B (``/diagnostics``). Measure each robot with a meter at the battery terminals and set its own; 0.0160–0.0185, otherwise ERROR and the default. *Start-up.* |
| ``stall_action`` | ``warn`` | ``stop``: on a stall the command ramps to zero and the robot waits for a zero command. |
| ``tracking_*``, ``stall_*``, ``monitor_settle_s`` | | Thresholds of the tracking and stall monitor (report only). |
| ``thermal_warn_c`` / ``thermal_error_c`` / ``fan_fault_s`` | 45 / 55 °C / 10 s | 2.0.7 and later: temperature WARN / ERROR levels, fan lag before an ERROR. |
| ``pro_setpoint_dither`` | ``false`` | ``firmware_closed_loop`` only. The board takes whole command bytes (0.020 m/s per track), so slow turns on the spot are rounded (0.1 rad/s asks for 0.020 m/s per track instead of 0.030). ``true`` carries the rounding left-over to the next frame so the average is the commanded speed. *Start-up.* |
| ``open_loop_ff`` | ``false`` | Open loop only: adds ``host_ff.ks_*`` to small commands so they clear the dead band. |
| ``pro_poll_rate_hz`` | 110 | Serial frames per second, 20–150 (the board answers about 245). Use 150 and ``pro_poll_telemetry_min_share`` 0.7 for closed-loop tuning runs. *Start-up.* |
| ``diagnostics_pro_hz``, ``diag_*`` | 2 Hz | Rate and WARN thresholds of the Rover Pro statuses. |
| ``trim_topic`` | ``/trim_event`` | Runtime steering trim. |

**Change only if you know why** (tuning, or a specific firmware):

| Parameter | What it does |
| --- | --- |
| ``fw.*`` | The firmware speed controller's parameters in firmware units (gains, feedforward, setpoint slews, speed-sensor timeouts, …). Written to the board's RAM at every start and after every board restart, then read back; a value outside the board's own range is not written and gives an ERROR. Live: ``ros2 param set /roverrobotics_driver fw.kp 180`` (robot stopped), RAM only. See *Tuning*. |
| ``fw_layout_0117`` / ``fw_layout_0120`` / ``fw_layout_012e`` / ``fw_layout_0130`` | Per-firmware replacements of single ``fw.*`` values, applied only on a board with that layout (2.0.4–2.0.6 / 2.0.7 / 2.0.8 / 2.0.9; a 2.0.9 board gets the ``012e`` values first, then the ``0130`` ones). Shipped: ``meas_alpha: 0`` on 0117; ``meas_alpha: 0``, ``kp: 250`` on 012e; ``tach_fault_u: 400``, ``cl_flags: 15`` on 0130. A value for one firmware only goes here, not in ``fw``. *Start-up.* |
| ``fw.cl_flags`` | Closed-loop options; see below. |
| ``fw_profile`` | 2.0.8 and 2.0.9: ``configured`` or ``20007`` (the 2.0.7 controller on the same flash, for an A/B comparison). Robot stopped. |
| ``pro_bytes_per_mps`` | Closed-loop speed range in ``firmware_closed_loop``. ``0`` = 50 bytes per m/s (2.5 m/s at full command); ``40`` gives 3.1 m/s. Below 47 needs 2.0.7 or later. *Start-up.* |
| ``host_ff.*``, ``motor_control_*_gain`` | Feedforward and PID of ``host_closed_loop``. |
| ``pro_poll_*`` | How the serial frames are shared between registers. |

**Leave as shipped** unless you accept the risk:

| Parameter | Why |
| --- | --- |
| ``allow_firmware_protection_params`` / ``fw_protection.*`` (``false``) | Protection limits: communication watchdog, battery-overcurrent trip and back-off, current limits, low-voltage warning, fan profile, and on 2.0.9 the battery soft limit ``bat_ilim_pct`` (used only with ``cl_flags`` bit 5). Written only when this is ``true``; otherwise the board keeps its own values and ``/diagnostics`` shows both. Also required for ``~/factory_reset_firmware_params``, which loads the firmware defaults for every parameter, protection limits included, into RAM (not saved; a reboot restores the saved values). |
| ``allow_firmware_param_save`` (``false``) | Allows ``~/save_firmware_params`` to store the current values in the board's flash. Not needed: the YAML is re-applied at every start. Never save on 2.0.4. |
| ``allow_unknown_firmware`` (``false``) | ``true`` drives an unrecognised build on a conservative profile. |
| ``device_port``, ``comm_type``, ``robot_type`` | Fixed for the Pro. |

### Closed-loop options (``fw.cl_flags``)

``fw.cl_flags`` switches optional parts of the firmware speed controller on and off, one bit each; add up the values of the bits you want. ``rover_pro: controller`` shows the value as ``cl_flags`` and the bits that are on as ``cl_flags_bits``.

| Bit | Value | Name in ``cl_flags_bits`` | Firmware | What it does | Firmware default |
| --- | --- | --- | --- | --- | --- |
| 0 | 1 | ``slew_integration`` | 2.0.8 and later | Slew-aware integration in the controller's integral term | on |
| 1 | 2 | ``start_without_p`` | 2.0.8 and later | No P term while the speed sensor has no reading, no I term until it is overdue | on |
| 2 | 4 | ``stick`` | 2.0.9 | Stick-slip hold and break-away kick: a short push to get a stuck track moving at low speed | on |
| 3 | 8 | ``dir_glitch`` | 2.0.9 | Direction glitch filter: back steps of a rocking motor are cancelled instead of blanking the speed reading | on |
| 4 | 16 | ``thermal_derate`` | 2.0.9 | Thermal derate: the drive power is capped from 60 °C | off |
| 5 | 32 | ``bat_ilim`` | 2.0.9 | Battery soft limit: the drive power is capped before the battery-overcurrent trip, at ``fw_protection.bat_ilim_pct`` of the trip level | off |
| 6 | 64 | ``voltage_ff`` | 2.0.9 | Feedforward scaled by the battery voltage | off |
| 7 | 128 | ``timer4_sched`` | 2.0.9 | Runs the speed loop from a hardware timer at a steady 100 Hz | off |
| 8 | 256 | ``lowv_derate`` | 2.0.9 | Low-voltage derate: the drive power is capped when a battery section drops below 13.2 V (down to 40 % at 12.4 V) | off |

The firmware default is ``3`` on 2.0.8 and ``15`` (bits 0 to 3) on 2.0.9; a 2.0.9 board that starts with a 2.0.8 table saved in flash adds bits 2 and 3 to it. The shipped YAML matches: ``3`` on 2.0.8, ``15`` on 2.0.9 from ``fw_layout_0130``. Bits 4–8 stay off: their thresholds are not yet validated on the ground. A 2.0.8 board only accepts 0–3, so a 2.0.9-only value goes in ``fw_layout_0130``, not in ``fw``.

### Teleop on the Rover Pro (PS5)

``pro_teleop.launch.py`` uses ``topics_pro.yaml`` and the ``joy_manager`` block of ``pro_config.yaml``.

| Control | Action |
| --- | --- |
| Left stick, vertical | Forward and reverse speed |
| Right stick, horizontal | Turn rate |
| **L2 / R2** | **Flipper**, one direction each (R2 = positive ``angular.y``, L2 = negative); pressing both cancels. The flipper only moves **past the click** in the trigger travel, about halfway |
| D-pad up / down | Linear speed step up / down; the five player LEDs show the step as a bar, all five lit at the ceiling |
| D-pad left / right | Turn speed step |
| Cross (✕) / Circle (○) | Software emergency stop / reset, as on every robot |

The flipper command is the raw effort on ``cmd_vel`` ``angular.y`` (±125 = full power; positive lowers the flipper on the chassis tested). Trigger travel past the click maps onto ``flipper_min_effort`` to ``flipper_max_effort`` (28 to 55), so the flipper moves from the first bit of travel after the click. The D-pad turn step does not scale it. A larger value is clamped to ±125. The flipper goes to neutral on an emergency stop, a ``cmd_vel`` timeout and a lost link. Full stick reaches at most 1.10 m/s and 4.84 rad/s from the pad.

The PS5 features below are switched on in the ``ps5_features`` block of ``topics_pro.yaml``; every key can be overridden with ``--ros-args -p <name>:=<value>``. Other robots do not have the block, so they are unaffected.

- **Trigger click** (``ps5_flipper_feel``): both triggers get a light click where the flipper effort starts. ``flipper_click_zone`` (3–8, tenths of travel) moves it, ``flipper_click_strength`` (1–8) sets how firm it is. During an emergency stop or a fault the triggers stiffen into a wall instead.
- **Stall cue**: if you hold the flipper trigger but the flipper angle moves less than ``flipper_stall_deg`` (2°) for ``flipper_stall_s`` (1.0 s), both triggers buzz and the controller rumbles once, for example at the end of travel or against an obstacle. Moving again, releasing or reversing re-arms it. No cue when the flipper angle is not readable.
- **Speed LEDs** (``ps5_speed_leds``): the player LEDs show the linear speed step. With ``speed_leds_flash`` they blink off once when a step up is refused at the ceiling.
- **Dropped-controller stop** (``ps5_drop_stop``): a controller that falls (free fall for 120 ms, or a hard impact from calm) triggers the software emergency stop, a strong rumble and a log line with the measured values. Shaking the controller while driving does not trigger it. Release with Circle as usual. It reads the controller's motion sensors; if the log says ``drop stop off: cannot read …``, give the robot user access to the controller's input devices (the ``input`` group).

### Tuning

- **Watch the controller.** ``ros2 topic echo /roverrobotics_driver/controller_state`` publishes setpoint, measured speed, effort and integral per track at 20 Hz in every mode, with the same layout; the field names are in ``layout.dim[0].label``. Fields 2–13 are NaN while the link is down or the data is stale (field 19 ``valid`` = 0).
- **Tune live, then keep it in the YAML.** ``fw.*``, ``host_ff.*``, ``motor_control_*_gain``, the ramp limits and the monitor thresholds can all be set with ``ros2 param set`` while the robot is stopped. A live ``fw.*`` change goes to the board's RAM only; copy the values you keep into ``pro_config.yaml``.
- **One controller at a time.** Tune the firmware controller in ``firmware_closed_loop`` (``fw.kp``, ``fw.ki``, ``fw.ks_*``, ``fw.kv_*``, and on 2.0.8 and 2.0.9 ``fw.ks_run_*``, ``fw.ka``), or the host controller in ``host_closed_loop`` (``motor_control_*_gain``, ``host_ff.*``, in the same units as the firmware's ``ks`` / ``kv``). ``host_ff.ks_*`` takes 0–3000, ``host_ff.kv_*`` 0–20000 and the gains any number ≥ 0; a value outside that is refused live, and at start-up gives an ERROR and 0 (the gains: their default).
- **A/B on 2.0.8 and 2.0.9:** ``ros2 param set /roverrobotics_driver fw_profile 20007`` and back to ``configured`` compares the two controllers on one flash.
- For telemetry-heavy tuning runs, set ``pro_poll_rate_hz`` 150 and ``pro_poll_telemetry_min_share`` 0.7 so the controller registers are read more often.
- Track-speed calibration (kinematics, effective track width) and the final ground tuning are not finished; the shipped feedforward values come from measurements with the tracks off the ground.

### Rover Pro diagnostics

The Rover Pro publishes one ``/diagnostics`` status per area, named ``rover_pro: <area>``, ``diagnostics_pro_hz`` times a second (2 Hz). Each status says what is wrong and how bad it is, carries an ``action`` value (what to check first), and always carries its key values, even when everything is OK, so a recording shows the trend before a fault.

- **One screen:** ``ros2 run roverrobotics_driver rover_pro_doctor`` (``--watch`` to refresh every second, ``--all`` for every value). Exit code 0 all OK, 1 WARN, 2 ERROR, 3 stale or no data.
- **Tree view:** ``ros2 launch roverrobotics_driver pro.launch.py diagnostics_aggregator:=true``, then ``rqt_robot_monitor``; the statuses appear as ``Rover Pro/link``, ``Rover Pro/board``, and so on.

| Status | Covers |
| --- | --- |
| ``link`` | Serial link lost, port missing, bad frames, another program on the port, frames the computer could not send (``tx_dropped_frames``, ``tx_write_errors``: WARN while any were dropped in the last ``diag_poll_window_s``) |
| ``board`` | Board starting up or not ready, unexpected board resets, clock jumps |
| ``firmware`` | Build, version, source hash, parameter layout; unknown build, settings table problems, a ``pro_config.yaml`` value the board refused |
| ``controller`` | Control mode requested and active and why (``control_mode_source``), open loop in use, Nav2 driving in open loop, stall hold, ``cl_flags`` |
| ``drive_left`` / ``drive_right`` | Track not following its command, stalled track, controller at its limit, speed-sensor fault, motor current |
| ``flipper`` | Flipper angle invalid, flipper not moving, offset not calibrated |
| ``battery`` | Battery-overcurrent trip and latch, battery level, pack communication, section A/B voltages (``battery_a_volts``, ``battery_b_volts``, raw counts and scales), dock state (``on_dock_charging``, ``charger_state_raw``; OK note "on the dock, charging") |
| ``thermal`` | Over-temperature, fan not following its command, temperature sensor missing |
| ``safety`` | Software emergency stop, ``cmd_vel`` timeout, waiting for the sticks to be centred (after an emergency-stop release, a lost link or a board restart) |
| ``teleop`` | Controller disconnected or its battery low |
| ``odometry`` | Odometry paused or stale |
| ``polling`` | Register rates below target |

The driver also publishes the older statuses (``diagnostics_legacy: true``, read by scripts): ``roverrobotics_driver: drivetrain`` (why the robot will or will not move, ``control_mode``, ``speed_regulated``, the tracking and stall monitor), ``roverrobotics_driver: firmware controller`` (1 Hz: settings table status, faults, every firmware parameter as value, range, default and target), and on 2.0.7 and later ``roverrobotics_driver: thermal``, ``roverrobotics_driver: battery protection`` and ``roverrobotics_driver: i2c2``.

#### Extra values on firmware 2.0.9

These values appear only on a 2.0.9 board (empty while a register has not been read yet):

| Status | Values | When it warns |
| --- | --- | --- |
| ``drive_left`` / ``drive_right`` | ``diro_changes``, ``diro_changes_per_s`` (speed-sensor direction changes), ``diro_glitches_forgiven``, ``diro_glitches_per_s`` (one-edge changes ignored by ``cl_flags`` bit 3), ``breakaway_kicks`` (``cl_flags`` bit 2), ``tach_interval_probe`` | WARN when the direction flickers faster than ``diag_fw9_diro_warn_hz`` (``0`` = off, the default): the speed reading can drop to 0 at low speed. |
| ``controller`` | ``cl_flags``, ``cl_flags_bits``, ``ff_voltage_scale`` (``cl_flags`` bit 6), ``loop_samples_per_s`` (100 = no sample lost), ``flipper_reversals_zero_first``, ``a3930_flags``, ``a3930_flag_changes`` (motor driver chip flags) | WARN when the voltage feedforward has no valid battery voltage, when the timer-driven loop (bit 7) loses samples, or when a motor driver fault flag changes. |
| ``battery`` | ``boot_power_bus_path``, ``boot_battery_name_a`` / ``_b`` (what the board saw at boot), ``soft_limit``, ``soft_limit_cap_duty``, ``soft_limit_engagements`` (bit 5), ``lowv_derate``, ``lowv_cap_duty``, ``lowv_state`` (bit 8), ``oc_counter_now``, ``oc_counter_max_seen`` (how close the battery-overcurrent trip came, out of 11), ``test_hook``, ``test_hook_injections``, ``last_trip_injected`` | WARN when the battery was not recognised at boot, the soft limit or low-voltage derate caps the drive, the battery is low, the overcurrent counter reached 8, or the bench test hook is unlocked or caused the last trip. |
| ``thermal`` | ``fan_startup_status``, ``fan_startup``, ``fan_startup_retries``, ``fan_late_burst``, ``fan_startup_wait_ms`` (fan start-up at boot), ``fan_tach``, ``fan_rotation``, ``fan_boot_rotation_s`` (fan speed sensor), ``fan_chip_reg1c``, ``i2c2_bus_clears``, ``i2c2_errors_total``, ``i2c2_timeouts_total``, ``i2c2_bus_state``, ``thermal_derate``, ``thermal_cap_duty``, ``thermal_effective_c`` (bit 4) | ERROR when the fan start-up failed, the fan is not spinning, the fan controller cannot be reached, or the thermal derate has no valid temperature. WARN when an I2C2 line stays stuck, the bus is cleared more than ``diag_fw9_i2c2_clears_warn_per_min`` times a minute, or the thermal derate limits the drive. ``fan_rotation: tach_unavailable`` means the fan's speed sensor does not report on this robot; that is not a fault. |

The legacy ``roverrobotics_driver: firmware controller`` status also shows ``speed_plausibility_rejects_left`` / ``_right``: readings the firmware's speed check rejected since boot (counts to 31, then starts again at 0).

### Rover Pro troubleshooting

**The robot does not move.** Run ``ros2 run roverrobotics_driver rover_pro_doctor`` and look at the first lines, then see *Why the robot holds still*. The usual causes, in order: an emergency stop (hardware or software), the sticks not centred after an e-stop release or a recovery, the board still starting (up to about 20–25 s after power-on), a firmware the driver does not know, a stall hold, or a lost link.

Common ``/diagnostics`` messages:

| Status | Message (start) | What to do |
| --- | --- | --- |
| ``firmware`` | ``unknown firmware build … motion blocked (allow_unknown_firmware is false)`` | The build is not in the compatibility table. Flash 2.0.9, or set ``allow_unknown_firmware: true`` if you accept the conservative profile. |
| ``firmware`` | ``firmware not identified (…): motors held neutral, still trying`` | The board answers but has not reported its build. Check ``rover_pro: link``; power-cycle the robot if it stays. |
| ``firmware`` | ``settings not as configured: fw.<name> = … outside the board's [min, max], not written`` | A ``pro_config.yaml`` value is outside this firmware's range; the board keeps its own value. Fix it, or put a firmware-specific value in that firmware's ``fw_layout_*`` block. On 2.0.7 and later ``fw.sp_accel`` cannot be 0. |
| ``firmware`` | ``NO_TABLE`` / ``DIRTY`` in ``param_status_bits`` | Expected after a PICkit flash: the board runs on defaults plus the driver's values. |
| ``controller`` | ``firmware_closed_loop needs FW 20004 or later`` / ``… refused: the board's parameter layout …`` | The firmware has no closed loop, or its layout is unknown. The robot drives in open loop. |
| ``controller`` | ``open_loop: speed not regulated`` | The robot runs in ``open_loop``: expected on 2.0.8 and older with ``auto``. Flash 2.0.9 or choose a closed loop for navigation. |
| ``controller`` | ``Nav2 (…) commanding in open_loop`` | Do not navigate in open loop; see above. |
| ``safety`` | ``waiting for a zero command after link recovery`` | Centre the sticks or let go of the pad (a zero ``cmd_vel``). |
| ``safety`` | ``release refused: centre the sticks`` | The e-stop was released while a stick was held. Centre it. |
| ``board`` | ``board not ready (…), robot will not move`` | The board is starting; wait. If it stays, power-cycle the robot. |
| ``board`` | ``… watchdog/trap resets since power-up`` | The board restarted on its own. Capture a bag of ``/diagnostics`` and the driver log and report it. |
| ``link`` | ``/dev/rover-pro missing`` / ``no valid reply for … ms`` | USB cable, board power, udev rule. |
| ``link`` | ``… also opened by pid …`` | Another program holds the port; stop it (``sudo fuser /dev/rover-pro`` shows who). Only one program may use the port. |
| ``link`` | ``serial frames dropped …`` | The computer could not send frames (``tx_dropped_frames``): an overloaded computer or a failing USB link. |
| ``drive_left`` / ``drive_right`` | ``track not moving for … s at … m/s commanded`` | In open loop a track does not move below about 0.16 m/s: use a closed loop or ``open_loop_ff``. In a closed loop, check for a blocked track or a heavy load. |
| ``drive_left`` / ``drive_right`` | ``tach lost, running on feedforward`` | Check that track's motor connector (speed-sensor wires). |
| ``battery`` | ``battery overcurrent latched`` | Release the sticks (or publish zero velocity), then drive more gently. |
| ``thermal`` | ``I2C2 bus stuck`` | A device holds the board's I2C2 bus: temperatures, fan duty and battery A's state of charge cannot be read (the percentage then comes from battery B or the voltage). Power-cycle with the main switch; a soft reset of the board does not clear it. |
| ``thermal`` | ``fan NOT spinning`` / ``fan start-up failed`` | Check the fan and its connector. |
| ``flipper`` | ``flipper offset not calibrated`` | Expected after a PICkit flash; restore or recalibrate the offset. |

**The flipper does not move with a light trigger press.** It only moves past the click, about halfway down the trigger. If it never moves, check ``rover_pro: flipper`` and the ``flipper_min_effort`` setting.

**The fan runs while driving.** On 2.0.7 and later the fan has a floor while the tracks move and for 5 s after (``fw_protection.fan_motion_min``).

**``battery_status.voltage`` or ``percentage`` is NaN, or ``power_supply_status`` is UNKNOWN.** The reading is stale, the board is booting, or the board has not read the dock charger yet. It fills in within a few seconds once the link is up.

**Another tool cannot open ``/dev/rover-pro``.** Stop the robot software first (``sudo systemctl stop roverrobotics``) and check that nothing else has the port open (``sudo fuser /dev/rover-pro``).

</details>


## Adding Sensors (IMU, LiDAR, GPS, Camera)

<details>
<summary>Show sensor setup</summary>

Every sensor is added with the same five steps. Do them in order, and check each one before moving on:

1. **Install its software.** Done by the install script if you said yes to that sensor.
2. **Plug it in and check its name.** The install script gives each sensor a fixed name, such as ``/dev/bno055``, so it is found the same way after every reboot.
3. **Switch it on** in ``accessories.yaml`` by changing ``active: false`` to ``active: true``.
4. **Build and restart** (see *Step 4: Change a setting* above).
5. **Check its data** with ``ros2 topic hz <topic>``. A number of messages per second means it works.

All sensors are switched on in the same file:

```bash
nano ~/rover_workspace/src/roverrobotics_ros2/roverrobotics_driver/config/accessories.yaml
```

**If the IMU, the 2D LiDAR or the camera is switched on but unplugged or broken, the robot software stops and restarts every few seconds, and the robot will not drive.** This is deliberate, so a missing sensor is never silently ignored. To drive without it, set it back to ``active: false``, then build and restart.

### BNO055 IMU

The IMU measures how the robot turns and tilts. Navigation uses it to keep its heading accurate.

The IMU runs as its own service, ``rover-bno055.service``, not with the robot software, so an IMU that drops out never stops the robot.

1. **Software.** Say yes to the IMU in ``setup_rover.sh``, or run ``./setup_rover.sh --with-imu`` again. This installs a ``bno055`` package with fixes for the startup timing and for a sensor that goes away while running, and it installs the service, which clears the IMU's serial port before every start.
2. **Plug it in and check its name:**
   ```bash
   ls -l /dev/bno055
   ```
   You should see a line ending in ``-> ttyUSB0`` (or another number). If you get *No such file or directory*, see *Sensor not found* below.
3. **Switch it on.** In ``accessories.yaml``, under ``bno055:``, set:
   ```yaml
   bno055:
     ros__parameters:
       active: true
       uart_port: "/dev/bno055"
   ```
4. **Build, then restart the IMU:**
   ```bash
   sudo systemctl restart rover-bno055
   ```
5. **Check it:**
   ```bash
   ros2 topic hz /imu/data
   ```
   You should see about 39 messages per second. Turn the robot by hand and watch the turn rate with ``ros2 topic echo /imu/data --field angular_velocity``.

The IMU's rate is set by ``data_query_frequency`` and ``uart_timeout`` under ``bno055`` in ``accessories.yaml``, and those two are deliberately **40** and **0.03**. They were measured, not guessed, and they are easy to get wrong in both directions: asking for a higher rate than the sensor can serve makes the reading *less* reliable, not more, and shortening the timeout past about 0.03 s stops the sensor working at all. See *Steadier IMU timing* under *Release Notes - October 2026* before changing either.

**Switching it off** is the same in reverse: ``active: false``, build, restart ``rover-bno055``. While it is off, ``systemctl status rover-bno055`` shows the service as *skipped*. That is normal.

What the service takes care of: it waits for an IMU that appears late at boot, starts as soon as the IMU is plugged in, clears the serial port before every start and power-cycles the bridge over USB when the port is missing entirely, restarts the IMU if ``/imu/data`` goes silent, and says plainly in its log when the sensor needs its power removed, which no restart can do for it. A missing IMU never stops the robot driving. Its log is ``journalctl -u rover-bno055``.

The IMU's position on the robot is ``imu_link`` in the robot model (``roverrobotics_description/urdf/accessories/imu.urdf``). If you mount it somewhere else, update the position there.

### RPLIDAR S2 (2D LiDAR)

The 2D LiDAR measures distances all around the robot in one flat slice. Mapping (SLAM) and navigation use it to see walls and obstacles.

1. **Software.** Say yes to the LiDAR in ``setup_rover.sh``, or run ``./setup_rover.sh --with-lidar`` again.
2. **Plug it in and check its name:**
   ```bash
   ls -l /dev/rplidar
   ```
3. **Switch it on.** In ``accessories.yaml``, under ``rplidar:``, set:
   ```yaml
   rplidar:
     ros__parameters:
       active: true
       serial_port: "/dev/rplidar"
   ```
4. **Build and restart.** The LiDAR starts spinning.
5. **Check it:**
   ```bash
   ros2 topic hz /scan
   ```
   You should see about 10 scans per second (``scan_frequency`` in the same file).

The LiDAR's position on the robot is ``lidar_link`` (``roverrobotics_description/urdf/accessories/rplidar_s2.urdf``).

### SICK multiScan136 (3D LiDAR)

The 3D LiDAR sees in 3D, not only in one flat slice. It connects over Ethernet rather than USB.

1. **Software.** It is not installed by the install script. Build ``sick_scan_xd`` in your workspace by following [its instructions](https://github.com/SICKAG/sick_scan_xd) for ROS 2.
2. **Network.** Connect it to the robot's Ethernet port and give the robot's port an address on the scanner's network (the scanner's default is ``192.168.0.1``).
3. **Switch it on.** In ``accessories.yaml``, under ``multiscan:``, set ``active: true``, ``hostname`` to the scanner's address and ``udp_receiver_ip`` to the robot's own address on that network. Leave the other lines as they are.
4. **Build and restart.**
5. **Check it:**
   ```bash
   ros2 topic hz /sick/points
   ```

### GPS (jazzy branch)

The GPS is a **u-blox ZED-F9P** receiver on USB. Unlike the other sensors it runs as its own service, ``rover-ublox.service``, not with the robot software, so a GPS that drops out never stops the robot. It is supported on the ``jazzy`` branch.

1. **Software.** Run ``./setup_rover.sh --with-gps`` (or tick GPS in the installer). This installs the GPS driver, the service and its watchdog. The GPS stays off until step 3.
2. **Plug it in and check its name:**
   ```bash
   ls -l /dev/ublox-gps
   ```
   If the GPS is switched on, plugging it in starts it by itself.
3. **Switch it on.** In ``accessories.yaml``, under ``ublox_gps_node:``, set:
   ```yaml
   ublox_gps_node:
     ros__parameters:
       active: true
   ```
   The other settings in that block (update rate, satellite systems, ``frame_id: gps_link``) suit the ZED-F9P; leave them unless you know you need a change.
4. **Make sure your robot's model has the GPS on it.** The GPS position is published in the frame ``gps_link``, and navigation can only use it if the robot model says where that frame is. **None of the robot models include the GPS by default.** Open your robot's model, for example ``roverrobotics_description/urdf/miti.urdf`` (the MAX uses ``max_130.urdf`` or ``max_150.urdf``), and add this line under ``<!-- Part Includes - Payload, Sensors, Etc.. -->``, next to the other sensors:
   ```xml
   <xacro:include filename="$(find roverrobotics_description)/urdf/accessories/gps.urdf" />
   ```
   Then set where the GPS antenna sits on your robot in ``roverrobotics_description/urdf/accessories/gps.urdf``: the ``origin xyz`` of ``gps_to_payload`` is its position in metres from ``payload_link`` (forward, left, up). The model is loaded by the robot software, so this step needs the robot software restarted too (step 5).
5. **Build and restart** the GPS, and the robot software if you changed the model in step 4:
   ```bash
   cd ~/rover_workspace
   colcon build
   sudo systemctl restart rover-ublox
   sudo systemctl restart roverrobotics    # only after a model change
   ```
   Check that the robot model now has the GPS: ``ros2 run tf2_ros tf2_echo base_link gps_link`` should print a position, not an error.
6. **Check it:**
   ```bash
   ros2 topic hz /fix
   ```
   You should see about 8 messages per second. ``/fix`` is published even before the receiver has a satellite fix; check ``status`` in ``ros2 topic echo /fix`` and take the receiver outdoors with a clear view of the sky.

**Switching it off** is the same in reverse: ``active: false``, build, restart ``rover-ublox``. While it is off, ``systemctl status rover-ublox`` shows the service as *skipped*. That is normal.

What the service takes care of: it waits for a receiver that appears late at boot, starts the GPS as soon as the receiver is plugged in, power-cycles the receiver over USB before each start, retries a missing receiver every few seconds and then once a minute, and restarts the GPS if ``/fix`` goes silent. It does not restart for a missing satellite fix, which a restart cannot cure. Its log is ``journalctl -u rover-ublox``.

The GPS position on the robot is ``gps_link`` (``roverrobotics_description/urdf/accessories/gps.urdf``). The simulation also publishes a simulated ``/fix``.

### Intel RealSense camera

The install script installs the camera software when you say yes to RealSense. There are two ways to run the camera; use **one** of them, not both:

- **As its own service (recommended):** run ``./setup_rover.sh --with-rs-service``. The camera then starts at boot on its own and is restarted automatically if its frames stop. Leave ``realsense`` set to ``active: false`` in ``accessories.yaml``.
- **With the robot software:** set ``realsense`` to ``active: true`` in ``accessories.yaml``, then build and restart.

Check it with ``ros2 topic list | grep camera``. Plug the camera into a USB port on the computer itself, not the USB-C port used to flash a Jetson: that port does not work for devices.

### Sensor not found

If ``ls -l /dev/<name>`` says *No such file or directory*:

1. Unplug the sensor and plug it back in, then try again.
2. Run ``lsusb`` with the sensor plugged in and look for its line. If it is missing, the cable or the USB port is the problem.
3. If it is listed, the device rules may be missing: re-run ``./setup_rover.sh`` (it installs them by default), then unplug and replug the sensor.
4. Sensors from another manufacturer may have a different USB ID than the ones in the device rules. Find the ID with ``lsusb`` (the ``xxxx:yyyy`` after ``ID``) and add a line for it to ``udev/55-roverrobotics.rules`` in ``rover_install_scripts_ros2``, following the lines already there. Then install the rules:
   ```bash
   cd ~/rover_install_scripts_ros2/udev
   sudo cp 55-roverrobotics.rules /etc/udev/rules.d/55-roverrobotics.rules
   sudo udevadm control --reload-rules
   sudo udevadm trigger
   ```
   If two sensors share the same ID, tell them apart with ``ATTRS{serial}=="..."`` (shown by ``lsusb -v``).

### Installing the sensor software by hand

Only needed if you did not use the install script:

```bash
cd ~/rover_workspace/src
git clone -b fix-startup-race https://github.com/ssharma0704/bno055.git
git clone -b ros2 https://github.com/Slamtec/rplidar_ros.git
cd ~/rover_workspace
source /opt/ros/${ROS_DISTRO}/setup.bash
colcon build
source install/setup.bash
```

The ``bno055`` branch above is ``flynneva/bno055`` with the startup fix from its pull request 85.

</details>


## Robot Description Setup

<details>
<summary>Show robot description and sensor links</summary>

Our ROS2 packages now implement URDF setups for all Rover Robots! The ``roverrobotics_description`` package implements all of the URDF configs and launches. You can view a URDF using the following:
```bash
ros2 launch roverrobotics_description display_<robot>.launch.py
```
*Valid ``<robot>`` options are: ``2wd_rover, 4wd_rover, flipper, mini, mini_2wd, miti, miti_65, max, mega``*

The 2wd_rover and 4wd_rover replace the Rover Zero and Rover Pro since they have the same footprint. The 2wd_rover implements our chassis with two driven front wheels and two rear casters and the 4wd_rover implements our chassis with 4 driven wheels in a skid steer configuration.

**IMPORTANT:** Our launch files for the Rover Pro and Rover Zero launch the 4wd version by default. If you have a 2wd version then you **MUST** edit the launch file for the pro/zero. These launch files are found in the ``roverrobotics_driver`` package within the ``launch`` folder. At the top of the launch files there is a default_model_path. Change ``rover_4wd.urdf -> rover_2wd.urdf or flipper.urdf`` if you are using a 2wd rover or flipper, respectively.

### Transformations and Sensor Links
Transformations and Sensor Links/Frames can be easily made in the URDF file for your robot. Within the ``roverrobotics_description``  package we have provided two example sensors in the ``urdf/accessories`` folder that connect to a Rover Development Payload. You may use these as examples to create your own sensor links.

**By Default:**
Our launch files launch the robot state publisher that publishes the following transforms:
```
base_link -> chassis_link
chassis_link -> All Two/Four Wheel Links or Flipper Links
```
There are some accessories that can also be enabled. These are the example sensors. They provide the following additional transforms:
```
base_link -> chassis_link
chassis_link -> All Two/Four Wheel Links or Flipper Links
chassis_link -> payload_link
payload_link -> lidar_link
payload_link -> imu_link
```
Please view the URDF file for your robot before deploying to ensure that you have the correct links made and the sensors you want to be added to the URDF setup correctly. There are more instructions in each robots URDF file.

Additionally,
Here are some more resources for understanding transformations, urdf, and gazebo:

[(1) Gazebo Sim Docs](https://gazebosim.org/docs)

[(2) Gazebo ROS Docs](https://docs.ros.org/en/humble/Tutorials/Advanced/Simulators/Gazebo/Gazebo.html)

[(3) Gazebo Sim ROS Installation](https://gazebosim.org/docs/garden/ros_installation)

[(4) ROS URDF Docs](https://docs.ros.org/en/humble/Tutorials/Intermediate/URDF/URDF-Main.html)

Here is an example that places a RPLidar S2 relative to the ``base_link`` instead of the payload and adds the gazebo plugin to run a lidar simulation:

```xml
<robot xmlns:xacro="http://www.ros.org/wiki/xacro"  name="rplidar_s2">
	<link name="lidar_link">
		<visual>
			<origin xyz="0 0 0" rpy="-1.57 0 3.1415"/>
			<geometry>
				<mesh filename="file://$(find roverrobotics_description)/meshes/rplidar_s2.dae"/>
			</geometry>
		</visual>
		<collision>
			<origin xyz="0 0 0" rpy="-1.57 0 3.1415"/>
			<geometry>
				<mesh filename="file://$(find roverrobotics_description)/meshes/rplidar_s2.dae"/>
			</geometry>
		</collision>
	</link>

	<joint name="lidar_to_payload" type="fixed">
		<parent link="base_link"/> <!-- NOTICE THE PARENT LINK IS BASE_LINK -->
		<child link="lidar_link"/>
		<origin xyz="0.0 0.0 0.0" rpy="0 0 0"/>
	</joint>
</robot>
```

</details>


## Navigation2 and Slam Toolbox

<details>
<summary>Show Navigation2 and Slam Toolbox setup</summary>

We have provided launch files and configs for Navigation2 and Slam Toolbox. They are available in the ``roverrobotics_driver`` package.

They are optional, so ``rosdep install`` does not install them. Install them once before using these launch files:
```bash
sudo apt install ros-$ROS_DISTRO-navigation2 ros-$ROS_DISTRO-nav2-bringup ros-$ROS_DISTRO-slam-toolbox ros-$ROS_DISTRO-robot-localization
```
Without them, ``navigation_launch.py`` stops with ``No module named 'nav2_common'``.

They can be launched with the following launch commands:
```
ros2 launch roverrobotics_driver slam_launch.py
ros2 launch roverrobotics_driver navigation_launch.py map_file_name:=<path_to_map_file>
```

If you are using simulation, specify the use_sim_time parameter to be true:
```
ros2 launch roverrobotics_driver slam_launch.py use_sim_time:=true
ros2 launch roverrobotics_driver navigation_launch.py use_sim_time:=true map_file_name:=<path_to_map_file>
```

Note the parameter map_file_name. When using nav2, it is required to specify the absolute path to your map without any extension. Please use the slam toolbox plugin in rviz2 to save and serialize map files. For instance, if I saved my map as my_map, I would have the following files:

my_map.pgm
my_map.yaml
my_map.posegraph
my_map.data

To properly launch nav2, I would run:

``ros2 launch roverrobotics_driver navigation_launch.py map_file_name:=/path/to/map/my_map``

Note, I omit any extensions when specifying the map and just use the name of the map. This way slam toolbox localization loads the map using all files specified above.

These tools require the following transformations:
```
base_link -> odom   ## Provided by the robot_localization package
odom -> map         ## Provided by slam_toolbox
```

We highly recommend reading through the documentation for Nav2, Slam Toolbox, and Robot Localization to understand how navigation and slam works and walk through our provided configs to familiarize yourself with the concepts. Linked below are the docs for these packages.

[(1) Robot Localization Github](https://github.com/cra-ros-pkg/robot_localization) | 
[Robot Localization Tutorial by Automatic Addison](https://automaticaddison.com/sensor-fusion-using-the-robot-localization-package-ros-2/)

[(2) Navigation2 Documentation](https://navigation.ros.org/) | 
[Navigation2 Github](https://github.com/ros-planning/navigation2)

[(3) Slam Toolbox Github and Docs](https://github.com/SteveMacenski/slam_toolbox)

We also recommend these ROS2 tutorial playlists from [Articulated Robotics](https://www.youtube.com/@ArticulatedRobotics/featured):

[(1) Getting Ready to Build with ROS](https://www.youtube.com/playlist?list=PLunhqkrRNRhYYCaSTVP-qJnyUPkTxJnBt)

[(2) Various ROS Tutorials from simulation to building a robot to software](https://www.youtube.com/playlist?list=PLunhqkrRNRhYAffV8JDiFOatQXuU-NnxT)


---

</details>


## Simulation with Gazebo

<details>
<summary>Show simulation setup</summary>

The simulation has its own repository: **[Rover Land](https://github.com/RoverRobotics/rover_land)** (ROS 2 Jazzy, Gazebo Harmonic). It has test worlds (a mobility course with ramps, stairs and rubble, a warehouse with loading docks, an apartment, a farm and a city block), every Rover robot including the tracked Pro with flippers, several robots in one world, a drone, and PS5/PS4 driving. Its README walks through the whole install, starting from a fresh Ubuntu 24.04.

The robot models it uses are the ones in this repository (``roverrobotics_description``), so the simulated robots match the real ones; Rover Land's ``rover.repos`` fetches this repository for you:

```bash
mkdir -p ~/rover_ws/src && cd ~/rover_ws/src
git clone -b jazzy https://github.com/RoverRobotics/rover_land.git
vcs import < rover_land/rover.repos
cd ~/rover_ws && rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --packages-up-to roverrobotics_gazebo
source install/setup.bash
ros2 launch roverrobotics_gazebo world.launch.py
```

The package inside Rover Land keeps the name ``roverrobotics_gazebo``, so existing launch commands (``ros2 launch roverrobotics_gazebo <robot>_gazebo.launch.py``) still work once it is installed. If you have an older clone of this repository that still contains ``roverrobotics_gazebo/``, ``git pull`` first, or colcon reports two packages with the same name.

</details>


## Troubleshooting

<details>
<summary>Show troubleshooting</summary>

**The robot stops responding a few seconds after the driver starts, or never responds after boot.** If ``/joy`` and ``/cmd_vel`` stop reaching the driver roughly 20 to 30 seconds after every start, while the controller stays connected, the ROS 2 middleware has stopped delivering messages between processes on the robot. On an Orin Nano running JetPack 6 (L4T R36.4) this was traced to Fast DDS's shared-memory transport. Switching the robot to Cyclone DDS fixes it:

```bash
sudo apt install ros-${ROS_DISTRO}-rmw-cyclonedds-cpp
echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> ~/.bashrc
```

Also add ``export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`` near the top of ``/usr/sbin/roverrobotics`` so the service uses it, then restart the service. Every process that talks to the robot, including any diagnostic script, should use the same middleware.

**A new controller will not pair.** If a Bluetooth scan finds no devices at all, reset the adapter and scan again:

```bash
sudo systemctl restart bluetooth
sudo hciconfig hci0 reset
```

A PS4 controller must reconnect itself: after pairing, press its PS button rather than connecting from the robot.

**The controller pairs but the robot does not see it** (no ``/dev/input/js0``). Run ``bluetoothctl info <address>``: ``Bonded: no`` means the pairing was not saved, which happens when the computer's Bluetooth is not pairable, and the controller is then refused. Run ``bluetoothctl remove <address>`` and ``bluetoothctl pairable on``, put the controller back in pairing mode and pair again; ``Bonded: yes`` means it worked.

**``VESC n feedback stale ... holding all motors stopped``.** The driver stops the robot when any motor controller has not reported its speed for 250 ms, because the wheel controller would otherwise keep driving that wheel on a frozen speed reading. One such line at startup, before the first status frames arrive, is normal. If it repeats, check that VESC's power and CAN wiring.

**``CAN interface <name> not found``, followed by ``Error when connecting to robot``.** The ``device_port`` in the robot config does not exist. On CAN robots it should be ``rovercan``; confirm with ``ip -br link`` and see *Connection*.

**The controller and the robot stop when the robot leaves the WiFi, and come back when it returns.** By default Cyclone DDS ties all ROS traffic to the WiFi address, including messages between programs on the robot itself, so losing the WiFi stops the controller, the input manager and the driver from hearing each other. The log shows ``ddsi_udp_conn_write ... failed with retcode -1``. Re-run ``./setup_rover.sh --with-cyclone``: it sets up Cyclone so the robot's own traffic goes over loopback, which never goes away, and the WiFi and Ethernet ports are optional extras for laptops on the network. Tested on Humble and Jazzy with the WiFi off for 20 seconds: no gap. See the install scripts' README for details.

**The wheels keep turning for about a second after the service is stopped.** When the driver exits cleanly it sends a brake command to every motor controller, but only if systemd lets it shut down in order. The service installed by ``setup_rover.sh`` does this (``KillMode=mixed``, ``KillSignal=SIGINT``). On a robot installed before this change, re-run ``./setup_rover.sh --with-service``. A hard crash or ``kill -9`` cannot send the brake; to cover that case, set a *Timeout Brake Current* on each VESC in VESC Tool so the controllers brake rather than coast.

</details>


## Release Notes — December 2026

<details>
<summary>Show December 2026 release notes</summary>

This release brings full support for the Rover Pro's power board, firmware 2.0.4 to 2.0.9 (BuildNO 20004 to 20009), and makes the Rover Pro use the board's own closed-loop speed control on firmware 2.0.9. It adds detailed Rover Pro status on ``/diagnostics`` and a one-command health check, a battery voltage that is right and a charging status from the dock, PS5 flipper control, and a set of safety changes: the robot no longer drives off on an old command after a link loss or a board restart, a NaN or out-of-range command stops the robot instead of driving it, and protection limits are never changed without permission. Firmware 2.0.9 itself is released in the [roverpro-firmware](https://github.com/RoverRobotics/roverpro-firmware/releases) repository. Every change was tested in unit tests against a simulated power board and on a Rover Pro on a stand, on concrete and on a rubber mat.

### Highlights

- **Firmware closed loop on 2.0.9, automatically.** ``control_mode: auto`` (the shipped value) runs the board's own speed controller on firmware 2.0.9 and keeps open loop on 2.0.8 and older. Slow driving and slow turns in place are smooth: on concrete at 0.2 rad/s the tracks no longer stick or read zero, and no reading passes 0.09 m/s. See *Control modes* under *Rover Pro*.
- **Know which firmware a robot runs.** The startup log, the read-only parameters ``firmware_build`` and ``firmware_version`` (for example ``"2.0.9"``), the ``~/get_robot_info`` service and ``/diagnostics`` all report it. See *Which firmware does my robot run?*.
- **One-command health check.** ``ros2 run roverrobotics_driver rover_pro_doctor`` prints every Rover Pro subsystem (link, board, firmware, controller, each track, flipper, battery, thermal, safety, teleop, odometry, polling), worst first, with what to check.
- **No drive-off after a link loss or a board restart.** After the serial link drops, the board restarts, a firmware setting is written or the control mode changes, commands are ignored until a zero command arrives or the command stream goes quiet. A held stick or a queued command can no longer move the robot by surprise.
- **Battery voltage you can trust.** The Rover Pro voltage was about twice the real value; it is now measured per battery section with calibration values from a multimeter check, and reports unknown instead of a stale or start-up value. The charging status comes from the dock's own signal.
- **PS5 flipper control** on L2/R2, with the speed step shown on the controller's LEDs.
- **Shipping limits on.** 1.5 m/s and 4.84 rad/s top speed on every command source; the PS5 reaches 1.10 m/s and 4.84 rad/s.

### Bug fixes

- **Fixed a NaN or very large command driving at full power.** The motor command was converted to an integer before it was limited, so NaN or a huge value became full reverse (and a huge flipper command full lift). It is now limited first, and a non-finite command stops the robot.
- **Fixed a factory reset of the firmware parameters relaxing protection limits.** A reset also loaded the default protection limits into the board, and the driver later wrote them back after a restart, without ``allow_firmware_protection_params``. A factory reset now needs that permission, and protection limits are never written without it.
- **Fixed a sign typo in the host feed-forward settings reversing the robot.** Start-up values are now range-checked the same way as values set at run time; a bad value is refused with an error and the default is used.
- **Fixed the Rover Pro battery voltage reading about twice the real value.**
- **Fixed charging being guessed from a current reading that never sees the charger.** The charging status now comes from the dock register.
- **Fixed a partly sent serial frame being left on the line** after a write timed out; it is now discarded, and dropped frames are counted on ``/diagnostics``.
- **Fixed the controller drop-out stop dying silently** on an unexpected error in its reader; it now logs and keeps running.
- **Fixed rejected commands counting as silence** for the emergency stop, the stall hold and the post-recovery hold, so a NaN stream or commands sent before the first board reply can no longer release a hold.

### Improvements

- **Rover Pro firmware 2.0.4 to 2.0.9 supported,** each identified at every connection by its build number and parameter layout. The firmware parameters in ``pro_config.yaml`` are written to the board and range-checked against that firmware's limits.
- **Detailed Rover Pro ``/diagnostics``:** 13 statuses with the firmware's own telemetry, the reason when the robot holds still, and an aggregator configuration.
- **``fw.cl_flags`` 15 on firmware 2.0.9** (low-speed stick-slip handling and the direction-signal filter); 2.0.8 keeps 3.
- **Optional setpoint dither** (``pro_setpoint_dither``, off by default): the board takes speed in steps of 0.02 m/s per side, so a slow turn is rounded; the dither makes the average match the command.
- **Per-robot battery calibration** parameters (``battery_volts_per_count_a`` / ``_b``).
- **Tests on every pull request:** 159 protocol tests against a simulated power board, 58 diagnostics tests, the config checks, and all input-manager tests now run in CI.

### Upgrading a Rover Pro

Update the firmware and this driver together. Robots on firmware 1.0.9 or 2.0.0 lose the flipper calibration when 2.0.9 is flashed with a PICkit and need the flipper recalibrated afterwards; see *Updating the firmware* under *Rover Pro* and the firmware repository's [upgrade guide](https://github.com/RoverRobotics/roverpro-firmware/blob/release/2.1/docs/upgrading-to-2.0.9.md). Other robots are not affected by the Rover Pro changes; the shared emergency-stop and serial-link changes behave as before for them.

</details>

## Release Notes — November 2026

<details>
<summary>Show November 2026 release notes</summary>

This release follows the October release. It adds test worlds for the robots and then moves the simulation into its own repository, Rover Land, fixes the MAX model and the driver's declared dependencies, and runs a CI workflow with unit tests on every pull request.

### Highlights

- **Simulation now lives in its own repository, [Rover Land](https://github.com/RoverRobotics/rover_land).** The ``roverrobotics_gazebo`` package moved there with its history and the same package name; Rover Land fetches this repository for the robot models. See *Simulation with Gazebo*.
- **Rover Land test worlds:** a proving ground, a farm, a warehouse, an apartment and a city, with a world launcher, a world generator and moving tracks on the Rover Pro model.
- **CI on every pull request.** A GitHub Actions workflow builds the packages and runs the unit tests: drive kinematics, the PID, the VESC protocol, motion control, the config checks and the teleop.

### Bug fixes

- **Fixed ``max.urdf``.** It held an early copy of the MITI model (robot name ``rover_miti``) and pointed at a mesh that does not exist. It now includes ``max_150.urdf``, the MAX with 15 in wheels, so the old file name still loads the right robot.
- **Fixed missing run-time dependencies.** The launch files use ``robot_state_publisher``, ``joint_state_publisher``, ``xacro``, ``joy_linux``, ``roverrobotics_input_manager`` and PyYAML, but ``package.xml`` did not list them, so rosdep did not install them. They are now declared.

### Improvements

- **Navigation2 install command** in *Navigation2 and Slam Toolbox*: Navigation2, SLAM Toolbox and robot_localization are optional and not installed by rosdep, and ``navigation_launch.py`` fails without them.
- **LICENSE and NOTICE name the copyright owner,** Rover Robotics Inc.

</details>

## Release Notes — October 2026

<details>
<summary>Show October 2026 release notes</summary>

This release follows the September release. It reports the robot's state on the controller's light bar and rumble, publishes why the robot will or will not move on ``/diagnostics``, stops the robot when the controller goes out of range, fixes a driver freeze on ROS 2 Jazzy, corrects the battery current reading, moves the controller emergency stop to Cross, verifies the MAX 130 drive update on ROS 2 Jazzy, adds GPS to the jazzy branch and adds a beginner guide to this README. It also stops the controller's D-pad at the speed limit and keeps load sag from setting off the battery warning. Every change listed here was tested on hardware before release.

### Highlights

- **The controller shows what the robot is doing.** Its light bar and rumble report driving, both emergency stops, a lost link, a silent motor controller, and both batteries, so an operator can watch the robot instead of a screen. See *What the controller tells you*.
- **The robot now says why it will not move,** on ``/diagnostics`` in the standard ROS format. A motor controller that stops answering used to be visible only in the driver's standard error stream, so a robot with a dead wheel looked healthy on every topic.
- **The robot stops when the controller goes out of range.** Within 0.5 s of the controller's last report, instead of driving on for up to 15 s.
- **No driver freeze on ROS 2 Jazzy.** The driver now runs on the single-threaded executor.
- **MAX 130 drive update verified on ROS 2 Jazzy,** with the same stand and ground results as on Humble. See *MAX 130 drive update* under *Release Notes — September 2026*.
- **GPS on the jazzy branch,** a u-blox ZED-F9P run by its own service.
- **The IMU keeps itself running, and never stops the robot.** It has its own service, which clears its serial port before every start, waits for it at boot, restarts it if it goes quiet and says when the sensor needs its power removed.
- **A sensor that dies no longer stops the robot driving.** The LiDAR and camera are restarted in place instead of shutting the robot software down.
- **Steadier IMU timing.** The longest gap between IMU messages drops from 0.72 s to 0.096 s, so anything that reads the IMU sees a far more even stream.
- **Releasing the emergency stop no longer re-applies a held command.** The robot waits for the control to return to neutral, or for the command stream to stop, before it will drive again.
- **An engaged emergency stop now holds the wheels** instead of letting them turn freely once they have stopped.
- **The driver no longer shuts down at startup** when the motor controllers have not sent their first data yet.
- **Beginner guide** for installing, driving and changing a setting without prior ROS knowledge.
- **The D-pad stops at the speed limit.** A press past the limit is refused with two taps, and full stick always reaches the limit exactly.
- **Driving no longer sets off the battery warning.** The controller reads the robot battery with the motors at rest, so load sag on a battery that is only low no longer looks critical.

### Bug fixes

- **Fixed a dead sensor taking the robot down with it.** Any accessory that exited used to shut the whole robot software down, so losing the IMU cost about 10 s with no driving. The LiDAR and camera are now restarted in place, and the IMU has its own service.
- **Fixed the IMU driver never recovering a sensor that goes away while running.** It caught every read failure and carried on publishing nothing, so a sensor unplugged or wedged mid-run left the topic silent indefinitely. It now gives up after about 3 s of failed reads and lets its service restart it, with the serial port cleared first.
- **Fixed the IMU driver's startup retry, which could never succeed.** Its second and later attempts failed on an unrelated error that also hid the real cause in the log. A sensor whose port is not ready yet now gets six real attempts, two seconds apart.
- **Fixed the emergency stop release re-applying a held command at full torque.** Releasing the stop cleared the stop but left the previously commanded velocity in place, and the acceleration ramp only ever ramps down, so the next control cycle applied the full pre-stop command. An emergency stop does not make an operator let go of the stick. The release now clears the stored command and waits for the operator to let go, which is accepted either as a command near neutral or as the command stream stopping - covering a keyboard, a gamepad, and a controller attached to the robot alike.
- **Fixed an engaged emergency stop letting the wheels turn freely.** On the CAN robots the stop braked the wheels and then, as soon as they read zero, switched the motors to a released state, while the stop stayed latched so the operator could not brake with the motors either. A robot stopped on a slope could roll away. The brake is now held for as long as the stop is engaged. This costs nothing: a stationary motor generates no voltage, so holding draws no current.
- **Fixed the driver shutting down when it had no data yet at startup.** The driver comes up with the machine, and a check that found no motor-controller data would log a fatal error and shut the whole robot software down, costing a restart cycle on boots where the timing went the wrong way. It now waits ``boot_grace_sec`` for the first message. A loss of data after the robot has started talking is still reported immediately, so nothing about the stale-data protection changed. The same change also fixed four places that shut the node down and then carried on to use the data anyway.
- **Fixed ``battery_status.current`` decoding.** The motor controller's input current was read as unsigned with ten times too small a scale; it is now signed and correctly scaled, so it reads negative while the motor regenerates.
- **Removed false charging reports.** The CAN robots derived CHARGING from that motor current, which a charger never passes through; ``power_supply_status`` is now UNKNOWN on them.
- **Fixed the robot driving on when the controller goes out of range.** The joystick driver kept repeating the last stick position after the Bluetooth link stalled, for 14.6 s in a test at 1.25 m/s, until Linux declared the controller disconnected. The input manager now stops the robot 0.5 s after the controller's reports stop, and waits for centred sticks before driving again. See *When the controller goes out of range*.
- **Fixed a silent motor controller being invisible outside the robot.** The control loop already held every motor stopped when a motor controller's feedback went stale, and reported it only on its standard error stream. Two disconnected motor controllers left the robot refusing to move while every ROS topic looked normal. It is now on ``/diagnostics``, with the age of each motor controller's last report, and the controller goes magenta.
- **Fixed the out-of-range stop re-arming itself.** Driving resumed once the sticks read centred, but after a controller powers off and on, the joystick driver reports a stick that is still held as centred until it next moves. A controller held forward through a dropout therefore satisfied the check, and the robot would take the full command the moment the stick twitched. Re-arming now requires a deliberate press of the reset button.
- **Fixed a crash on a short joystick message.** A ``/joy`` message with fewer axes or buttons than the controller mapping expects killed the input manager, which also stops the out-of-range protection. Out-of-range entries now hold their last value and warn once.
- **Fixed the driver freezing on ROS 2 Jazzy.** Jazzy's multi-threaded executor can permanently stop running a callback group ([ros2/rclcpp#3240](https://github.com/ros2/rclcpp/issues/3240)); the driver then stays alive but publishes nothing and ignores ``/cmd_vel``. It happened within a minute on every start under ``rmw_zenoh``, and is rarer with Fast DDS. The driver now uses the single-threaded executor. All its callbacks were already in one callback group, which runs them one at a time, so nothing ran in parallel before either and the robot drives the same.
- **Fixed the D-pad raising the speed past its limit.** ``max_lin_speed`` and ``max_ang_speed`` capped the published command but not the D-pad multiplier, so once the robot was at its limit each further press raised the multiplier with nothing to show for it, and the operator then had to press down several times before the robot slowed. A press that would go past the limit is now refused with two taps on the controller. A clipped turn command now reports itself too; only a clipped speed command did.
- **Fixed full stick getting stuck below the speed limit.** The D-pad moves the multiplier in fixed steps and stops at zero, so pressing it all the way down and back up put the multiplier on a different set of steps, and the step that would have reached the limit then overshot it and was refused. On a MITI limited to 1.5 m/s, full stick stayed at 1.25 m/s. A press that would overshoot now lands exactly on the limit, and only a press made at the limit is refused.
- **Fixed driving setting off the critical battery warning.** The robot battery level comes from the pack voltage, which dips under load, so on a battery just under the 25% warning, driving read below 10% and the controller switched to the critical buzz every 10 s, then back once the robot stopped. Braking does the opposite and can briefly hide a low battery. The controller now reads the level only after the sticks have been still for 3 s and holds the last reading while driving.

### Improvements

- **GPS on the jazzy branch.** A u-blox ZED-F9P switched on and off in ``accessories.yaml`` (``ublox_gps_node``) and run by its own service, so a GPS that drops out never stops the robot. See *GPS (jazzy branch)* under *Adding Sensors*.
- **Beginner guide.** *New here? Start with this* walks through installing, driving, everyday commands and changing a setting without prior ROS knowledge, and *Adding Sensors* gives step-by-step setup and checks for the BNO055 IMU, RPLIDAR S2, SICK multiScan136, GPS and RealSense.
- **Lower processor load from the controller.** The joystick driver published about 311 messages a second, which cost the input manager 72% of a processor core for no benefit, since the control loop runs every 30 ms. Coalescing them to 50 Hz more than halves it, to 32%, and nothing about driving changes.
- **Package version 1.1.0** on every package, with a current maintainer.
- **Removed the unused ``diagnostics_frequency`` setting** from every robot config.
- **No build warnings on Jazzy** from the deprecated ``rcppmath`` rolling-mean name; Humble keeps the name it supports.

### Steadier IMU timing

The IMU was asking the sensor for a reading every 10 ms while each reading took about 20 ms, so the read loop had no spare time at all. A single serial read that timed out cost 100 ms and the loop could never catch up, so those timeouts accumulated: the worst gap measured between IMU messages was **0.72 s**, with 279 gaps over 0.1 s in a 150 s sample, on a robot with nothing wrong with it.

``data_query_frequency`` is now **40** instead of 100, which leaves the loop time to recover, and ``uart_timeout`` is **0.03** instead of 0.1, which is still about five times what the reading actually needs. Measured afterwards on two robots: **worst gap 0.096 s, and no gap over 0.1 s** across 11,636 messages, with no failed reads and no driver restarts.

The trade is deliberate and worth understanding. The published rate falls from about 49 to about 39 messages per second and the typical gap doubles from 16 ms to 32 ms, in exchange for the worst case improving roughly sevenfold. For anything that fuses the IMU, the occasional 0.72 s hole was the problem, not the average rate.

Two warnings if you are tempted to tune these. Raising ``data_query_frequency`` back up does not give you a faster IMU: it removes the loop's spare time and brings the long gaps back. And lowering ``uart_timeout`` to 0.02 **breaks the sensor** - measured at 6.3 messages per second, gaps over 8 s, repeated read failures and the IMU node restarting itself. 0.03 is close to the floor.

Validated on two MITI robots with the same sensor and cabling. The cause is in the read loop rather than in any particular robot, so the same settings should suit the others, but they have not been measured there.

### Changes to be aware of

- **The controller emergency stop moved to Cross (✕),** and Circle (○) now releases it; Triangle no longer does anything. Tell anyone who drives the robots.
- **The IMU no longer starts with the robot software.** It has its own launch file, ``imu.launch.py``, started by ``rover-bno055.service``. It is still switched on and off in ``accessories.yaml`` as before. If you launch the robot software by hand without that service, start the IMU with ``ros2 launch roverrobotics_driver imu.launch.py``.
- **Releasing the emergency stop no longer drives immediately if a control is still held.** The robot waits for the control to be centred, or for the command stream to stop, and says so in its log. Tell anyone who drives the robots: after releasing the stop, let go and push again.
- **An engaged emergency stop now holds the wheels.** They can no longer be pushed by hand, or roll on a slope, while the stop is latched. Releasing the stop releases the wheels as before.
- **Releasing an out-of-range stop needs a button press.** After the controller comes back, the robot stays stopped until the reset button (Circle) is pressed. Centred sticks are no longer accepted, because a held stick can read as centred after the controller power-cycles. Tell anyone who drives the robots.
- **New topic ``/diagnostics``.** Published at 5 Hz by the driver. If you already run a diagnostics aggregator, the driver's status appears under ``roverrobotics_driver: drivetrain``.
- **The controller light bar and rumble need write access to the controller,** granted by the install scripts' udev rules to the ``plugdev`` group. On a robot set up before this release, re-run ``setup_rover.sh`` or the feature stays off with one line in the log.
- **``power_supply_status`` is UNKNOWN on the CAN robots,** instead of FULL, DISCHARGING or NOT_CHARGING derived from one motor's current. Monitoring that keyed on those values should use ``percentage`` and ``voltage``.
- **The D-pad stops at the speed limit.** Every robot has a limit, from its own ``joy_manager`` block or from ``topics.yaml``. Pressing D-pad up at the limit now only gives two taps, and partial stick can no longer be made faster by pressing past it.
- **The battery warning on the controller lags while driving.** The level is held from the last time the robot rested for 3 s, so a battery that drops during a long continuous drive shows it at the next pause rather than immediately.

### Known issues

- Charging is not reported on the CAN robots, which have no battery current sensor: ``power_supply_status`` is UNKNOWN, and ``battery_status.current`` is one motor controller's input current, not the battery's (see the ``battery_status`` section).
- With Fast DDS, or with Cyclone DDS set up by hand, losing the WiFi can stop all ROS traffic on the robot until the WiFi returns. Cyclone DDS set up by ``setup_rover.sh --with-cyclone`` does not have this problem; Fast DDS has not been tested for it.

### Development timeline

A dated record of the work in this release, for reference.

| Date | Work | Verified on |
| --- | --- | --- |
| 2026-10-01 | Verified the MAX 130 drive update on ROS 2 Jazzy: stand speed sweep and pivot, ground speed hold with tape measure, pivots, arcs, forward-to-pivot, and two recorded controller drives, one with the commands logged. Added the beginner guide and the step-by-step sensor setup to this README. | MAX 130 on an Orin Nano, JetPack 7: stand 99.6 to 100.2% at 0.1 to 0.8 m/s; tape 3.02 m for 3.0 m commanded, odometry −0.5%; pivot 102%; arc 99%; stops after a quick stick release 0.46 to 0.86 s from up to 1.87 m/s; top speed held at the 1.875 m/s controller limit |
| 2026-10-01 | Fixed the ``battery_status.current`` decoding (signed, correct scale) and set ``power_supply_status`` to UNKNOWN on the CAN robots, which cannot detect charging. Removed the unused ``diagnostics_frequency`` setting from every robot config. Set every package to version 1.1.0 with a current maintainer. Removed the build warnings on Jazzy from the deprecated ``rcppmath`` rolling-mean name, keeping Humble on the name it supports. Moved the controller emergency stop to Cross, with Circle to release it. | MAX 130 on a stand, ROS 2 Jazzy: published ``current`` equal to the motor controller's own report, +0.4 to +0.5 A driving and −0.1 A while braking (the old decoding turned that −0.1 A into 655 A); ``power_supply_status`` UNKNOWN throughout. Controller emergency stop on a PS4 controller: Cross engaged and Circle released it on every press, within 10 ms. Driver builds without warnings on ROS 2 Humble and Jazzy |
| 2026-10-02 | Added the GPS (jazzy branch) and verified on hardware: a cold power-up with the driver answering its first command, a stop when motor controllers go silent, the wheel revolution count, the turn settling after a pivot, and the robot software surviving a loss of WiFi with Cyclone DDS set up by the install scripts. | MAX 130 and MITI on ROS 2 Jazzy, Orin Nano: driver moving the wheels 0.14 to 0.16 s after its first command after power-up; with two motor controllers disconnected all wheels held stopped within 0.75 s; tachometer 10.00 to 10.02 revolutions for 10 counted by eye; 0.55 degree settle after a pivot; no gap in controller or odometry messages with the WiFi off for 20 s (ROS 2 Humble too) |
| 2026-10-05 | Reproduced the ROS 2 Jazzy executor freeze (ros2/rclcpp#3240) and fixed it by moving the driver to the single-threaded executor. | MITI on a stand, Orin Nano, ROS 2 Jazzy: with commands at 100 Hz, the multi-threaded driver froze in 4 of 4 runs under rmw_zenoh, the single-threaded driver in none; Fast DDS and Cyclone DDS unaffected either way; the same scripted drive with both executors gave the same starts, stops (0.14 to 0.34 s, no reverse duty), steady speed (100.7 to 101.5%) and currents |
| 2026-10-06 | Measured the robot driving on with a controller out of range and added the controller link check to the input manager. Added ``pairable on`` to the controller pairing steps, after a PS5 paired without its pairing being saved and was refused. | MITI on a stand, Orin Nano, ROS 2 Jazzy: before, 14.6 s of driving at 1.25 m/s after the last controller report (PS4); after, the wheels stopped 0.84 to 0.90 s after the last report with a PS4 and a PS5 going out of Bluetooth range, and 0.72 s after a PS5 was unplugged from USB (0.5 s detection plus braking), with no stick command passed on while the link was down and no false stop in idle pauses of up to 149 s |
| 2026-10-08 | Moved the IMU out of the accessories launch into its own launch file and service, with the serial port cleared before every start, a wait for an IMU that appears late, a restart if the topic goes quiet and a plain message when only removing the sensor's power can help. Fixed the IMU driver's startup retry, which could never succeed, and made it give up and let the service restart it after a run of failed reads instead of publishing nothing. Changed the remaining accessories to restart in place rather than shut the robot software down. | MITI on an Orin AGX, ROS 2 Humble: killing the IMU process cost 10 s with no driving before and none after, the driver's restart count unchanged. Cold boot twice: IMU configured once, ``/imu/data`` 45 to 54 Hz, odometry 15.000 Hz, camera 14.99 Hz. Booted with the IMU unplugged: driver 0 restarts, odometry 15.001 Hz, robot fully drivable, retry bounded to one attempt per 30 s. Plugged the IMU in with the robot running and gave no command: publishing 2 s later. Serial port taken away under the running driver: it gave up 3.0 s later and was publishing again 11.1 s after the port vanished, with one restart. Against a port that never answers: six retries two seconds apart, each reporting the real cause |
| 2026-10-09 | Fixed three faults in the emergency stop and startup paths. Releasing the stop no longer re-applies a command the operator is still holding: the stored command is cleared and driving waits for the control to be centred or for the command stream to stop. An engaged stop now holds the wheels instead of releasing them once they read zero. The driver no longer shuts the robot software down when the motor controllers have not sent their first data yet, with a new ``boot_grace_sec`` window that applies only before the first message ever arrives. | MITI on an Orin AGX, ROS 2 Humble, wheels clear of the ground. Release gate, driven from a remote operator's gamepad through a cloud dashboard: across 14 stop-and-release cycles it refused 12 commands that would previously have been applied at full torque, and both of its release conditions occurred in normal use - 5 cleared by a centred command, 7 by the command stream stopping; the longest refusal was 3.0 s while the stick was held, and 5 to 50 ms when it was not; the wheels were confirmed stopped throughout; 0 driver restarts. Held brake: the motor controllers' indicators stay lit while the stop is engaged and go out when it is released. Startup window: a cold power cycle showed the first data arriving 16 ms after the check, with no fatal error and no restart, where previously that timing lost about 8 s and a restart cycle; with no motor-controller data at all it still reported the fault after 5.0 s and behaved exactly as before; a late connection 3 s after start recovered with 0 restarts. |
| 2026-10-09 | Steadied the IMU's timing: ``data_query_frequency`` 100 to 40 and ``uart_timeout`` 0.1 to 0.03 in ``accessories.yaml``, so the read loop has time to absorb a slow reading instead of falling permanently behind. | Two MITI robots, measured by differencing the timestamps the IMU itself puts on each message, cross-checked against arrival times. Before: 49.4 messages per second, worst gap 720 ms, 279 gaps over 100 ms in 150 s. After: 38.8 per second, worst gap 96 ms, no gap over 100 ms across 11,636 messages, no failed reads and no restarts; the second robot agreed to within 0.1 ms on every percentile. Intermediate settings were measured too: leaving the timeout at 0.1 and only lowering the rate halved the worst gap to 240 ms, so the timeout is the dominant term; and 50 with a 0.02 timeout broke the sensor outright at 6.3 per second with gaps over 8 s. |
| 2026-10-14 | Added the controller light bar and rumble: driving and idle, both emergency stops, the out-of-range stop, a dead driver, both batteries and a stack that is no longer running, with a matching set of taps and buzzes. Hardened the out-of-range stop to require the reset button rather than centred sticks, after measuring that a held stick reads as centred once the controller has power-cycled. Guarded the controller mapping against a short ``/joy`` message, which used to kill the input manager and with it the out-of-range protection. | MITI on a jack, Orin Nano, ROS 2 Jazzy, PS4 controller over Bluetooth: every state seen or felt on the pad. Held stick through a controller power-cycle reported ``+0.00`` for 4.7 and 7.0 s in two runs before jumping back to ``+0.97``; after the change the robot stayed stopped for 16 s until the reset button was pressed, with no command published in between. Link quality measured while walking out of range: 50 to 175 ms report gaps for about 30 s before the link dropped |
| 2026-10-15 | Published why the robot will or will not move on ``/diagnostics``, including the age of every motor controller's last report and a single field naming what is blocking motion. Removed the stop-gap ``/robot_health`` topic it replaced. Coalesced the joystick driver's output to 50 Hz. Added the controller's own battery to the light bar, read from the kernel's power-supply entry. | MITI on a jack, Orin Nano, ROS 2 Jazzy: one motor controller unplugged, ``level`` ERROR with ``motion_blocked_by=stale_vesc`` in the same second as the driver's own decision, the controller magenta until it was reconnected, then OK again; the per-motor ages showed two controllers silent (372 and 376 ms) where the summary named one. ``/robot_status`` unchanged at 33 values. ``/joy`` 311 to 34 Hz and the input manager 72% to 32% of a processor core. Controller battery warning fired on its own at 15%. Adaptive triggers confirmed on a DualSense; the emergency stop reset was re-tested and does not re-apply a stored command |
| 2026-10-19 | Stopped the D-pad at the speed limit: a press that would raise the multiplier past ``max_lin_speed`` or ``max_ang_speed`` is refused, with two taps on the controller, and a clipped turn command now reports itself as a clipped speed command did. | MITI on an Orin Nano, ROS 2 Jazzy, limits 1.5 m/s and 2.5 rad/s, driven on 2026-10-20: full stick reached 1.5 m/s and 2.5 rad/s, a D-pad up press at the limit was refused with two taps, 0 driver restarts |
| 2026-10-23 | Made a D-pad press that would overshoot the speed limit land on it instead of being refused, after full stick was found stuck at 1.25 m/s on a robot limited to 1.5 m/s. Made the controller read the robot battery level only with the motors at rest, after driving set off the critical battery buzz on a battery just under the low warning. | MITI on a jack, AGX Thor, ROS 2 Jazzy with rmw_zenoh, PS5 controller over Bluetooth, limits 1.5 m/s and 2.5 rad/s. D-pad: before, full stick peaked at 1.25 m/s in four of four pushes after the D-pad had been pressed to zero and back; after, with the D-pad pressed down six times and then up until refused, full stick gave 1.50 m/s in three of three pushes and full turn 2.50 rad/s in three of three, with no command mixing speed and turn. Battery, pack at 36.0 V (24.7%): before, the critical buzz every 10 s while driving; after, only the low buzz every 30 s. Both changes also checked against a simulated press sequence and clock. The input manager is the same Python on Humble but has not been run on a Humble robot |

---

</details>


## Release Notes — September 2026

<details>
<summary>Show September 2026 release notes</summary>

This release is a reliability and driving-quality update for every CAN robot (Mini, MITI, MAX and MEGA). It makes wheel speed and odometry correct, fixes a runaway-wheel defect, makes stops smooth and battery-safe, adds a controller emergency stop and battery calibration, and brings the Humble and Jazzy branches to the same driver code. The MITI also gains accurate low-speed driving with feedforward wheel control. Every change listed here was tested on hardware before release.

### Highlights

- **Correct speed and odometry on every robot.** Wheel speed was under-reported by 10% on the Mini and MITI and by 40% on the MAX and MEGA. It is now exact, and odometry measures true distance.
- **Accurate, smooth low-speed driving on the MITI.** Low-speed wheel speed is now read correctly, and feedforward wheel control gives launches without overshoot, faster pivots and the quietest drive of all settings tested. See *MITI drive update* below.
- **Smooth, battery-safe stopping.** A new braking band removes the jolt at the end of a stop and keeps regenerative braking within what the battery accepts, including from full speed.
- **Emergency stop on the controller.** Circle stops the robot; Triangle resets it. Works on PS4 and PS5 controllers. The buttons moved to Cross and Circle in October; see *Release Notes — October 2026*.
- **Retuned motor control.** New PID gains for the Mini, MITI and MAX, tuned on hardware with the corrected speed feedback.
- **Battery percentage from a calibrated voltage,** configurable per pack, with 0% set above the battery protection cut-off.
- **One driver for Humble and Jazzy.** Both branches carry identical driver code and configs.

### MITI drive update

These changes are opt-in per robot. They are enabled on the MITI, and can be enabled on other robots after the same calibration.

- **Low-speed speed reading.** Below their *Hall Interpolation ERPM* setting (default 500) the VESCs reported about half the real wheel speed, so the MITI drove up to 2.2 times too fast at low speed and odometry came up 32% short. With the setting at 50, odometry is within 0.5% of a tape measure at 0.2 m/s. See *Speed feedback at low speed*.
- **Feedforward wheel control** with battery-voltage compensation, a turn assist, a launch hold and low-speed handling. On the ground it held steady speed to about 1% of the command and launched with at most 2% overshoot. See *Feedforward and launch control*.
- **Turn rates that match the command.** ``wheel_base`` is now the effective track width, 0.60 m, so pivots and arcs reach about 90% of the commanded rate (66% before) and wheel odometry yaw matches the IMU. See *Kinematics*.
- **Required on every MITI:** set *Hall Interpolation ERPM* to 50 and enable CAN status 5 on each VESC in VESC Tool, then write the configuration. The new MITI gains are tuned for this setting.

### MAX 130 drive update

These changes are opt-in and enabled only in ``max_130_config.yaml``; the MAX 150 and every other robot drive as before. All values were measured on a MAX 130 without payload.

- **Calibrated geometry.** Effective wheel radius 0.155 and effective track width 0.90 m: the robot now drives 3.015 m on the tape for 3.0 m commanded, and pivots and arcs reach 98 to 103% of the commanded turn rate (53% and 49% before). See *Kinematics*.
- **Feedforward with lower gains.** Calibrated at 40.3 V; steady speed at 100% of the command, with about half the duty ripple of the PID alone. See *Feedforward and launch control*.
- **Arcs and pivots that hold their rate.** The PID correction no longer leaks away (``ff_correction_decay``), and a stale correction is cleared at once (``ff_correction_release``): no forward creep before a pivot and no speed dip after a turn.
- **Firm, consistent stops.** ``brake_band_duty`` 0.20 with ``brake_momentum_carry``: every stop now follows the band, about 0.9 s from 2.2 m/s, where before some stops were soft (1.8 s) and others hard. See *Stopping and braking*.
- **Gentle starts and turns.** ``max_linear_acceleration`` 1.5 and ``max_angular_acceleration`` 4.0: launch current fell from about 30 A to 16 A (median) and pivot-start current from 37 A to 21 A. Stops are unchanged. See *Velocity handling*.
- **Controller limits.** Full stick gives 1.25 m/s and 1.25 rad/s, and the D-pad raises both to at most 1.875 in two presses. See ``/cmd_vel`` under *Published Topics and Units*.
- **Required:** *Hall Interpolation ERPM* 50 on every VESC, and ``max.launch.py`` and ``max_teleop.launch.py`` both pointing at ``max_130_config.yaml``.
- **Same on Jazzy (October).** The Jazzy branch carries identical MAX 130 code and settings, and was verified on a MAX 130 with an Orin Nano on JetPack 7: the same stand and ground results as on Humble.

### What's new

- **Braking band** (``brake_band_duty``, ``brake_band_rpm``, ``rpm_per_duty``). Bounds how hard the wheel controller may brake a rolling wheel. Enabled on the MAX 130 and MAX 150; off by default elsewhere. See *Stopping and braking*.
- **Feedforward** (``ff_rpm_per_duty``, ``ff_static_duty``, ``ff_turn_duty``, ``ff_calibration_voltage``, ``low_speed_trust_rpm``) and **speed smoothing for the PID** (``wheel_speed_filter``). Enabled on the MITI. See *Feedforward and launch control*.
- **Tachometer speed source** (``use_tachometer_speed``), an optional fallback that reads wheel speed from the VESC tachometer (CAN status 5).
- **Battery calibration** (``battery_cells``, ``battery_max_cell_voltage``, ``battery_min_cell_voltage``, ``battery_voltage_multiplier``) and ``power_supply_status`` on ``battery_status`` (Rover Pro only; UNKNOWN on the CAN robots). See *Battery*.
- **Configurable rest release** (``rest_wheel_rpm``). The speed below which a stopped wheel is released, previously fixed in code.
- **Optional release hold** (``release_hold_s``). Keeps the motors braked briefly after the wheels read zero; off by default.
- **Controller emergency stop.** ``topics.yaml`` maps Circle to ``/soft_estop/trigger`` and Triangle to ``/soft_estop/reset`` (Cross and Circle since October). The input manager gained a button-to-``std_msgs/Bool`` topic type to support it.
- **Estop status topic.** ``/soft_estop/status`` publishes the current estop state as a latched ``std_msgs/Bool``.
- **Per-wheel joint states.** ``/joint_states`` now publishes each wheel's angle and true angular velocity.
- **Odometry reset.** Publish to ``/roverrobotics_driver/reset_odometry`` to zero the pose without restarting the driver.
- **Unit serial number.** A new ``serial_number`` parameter is published once, latched, on ``rover_<robot_type>/serial_number``.
- **Per-wheel trims** (``wheel_trim_fl`` / ``fr`` / ``rl`` / ``rr``) to balance a wheel that runs fast or slow.
- **Pose covariance parameters** (``pose_linear_covariance``, ``pose_yaw_covariance``) so sensor-fusion nodes weight wheel odometry correctly.
- **Command timeout and deceleration limit** (``cmd_vel_timeout_sec``, ``max_velocity_step``). The robot stops by itself if its velocity publisher goes quiet.
- **Controller speed overrides.** The PS5 launch accepts ``lin_increment``, ``ang_increment``, ``max_lin_speed``, ``max_ang_speed``, ``start_lin_throttle`` and ``start_ang_throttle`` so a robot can adjust its teleop feel without editing shared files.
- **Feedforward correction options** (``ff_correction_decay``, ``ff_correction_release``). Enabled on the MAX 130. See *Feedforward and launch control*.
- **Gentle start limits** (``max_linear_acceleration``, ``max_angular_acceleration``). Limit how fast forward speed and turn rate build up, without changing stops. Enabled on the MAX 130. See *Velocity handling*.
- **Braking momentum carry** (``brake_momentum_carry``). Keeps a stop on the braking band when the robot is released while still speeding up. Enabled on the MAX 130. See *Stopping and braking*.
- **Per-robot controller limits.** ``max_teleop.launch.py`` reads a ``joy_manager`` block from the MAX config, as ``pro_teleop.launch.py`` does for the Pro. See ``/cmd_vel`` under *Published Topics and Units*.
- **Launch supervision.** Every robot launch ends when the driver or an accessory node exits, so the service restarts the whole stack cleanly instead of respawning one node in a half-working stack.

### Bug fixes

- **Fixed a wheel that could run away.** The driver stored motor commands in a four-element array indexed by VESC IDs 1 to 4, so the rear-right wheel's command was written past the end of the array. This could corrupt neighbouring data, send a wheel an unintended command, and trigger a false "no data from robot" shutdown.
- **Fixed wheel speed and odometry scale.** Electrical-to-mechanical RPM conversion was hardcoded for one motor type. It now uses the new ``motor_pole_pairs`` parameter (15.0 on the Mini and MITI, 10.0 on the MAX and MEGA) and was verified at a 1.000 ratio against measured distance on hardware.
- **Fixed the jolt and rocking at the end of a stop.** On most stops the wheel controller briefly commanded reverse duty to a wheel that was still turning, which plugged the motor. With the braking band enabled this no longer happens: in ground testing, reverse commands to a rolling wheel dropped from 54% of stops to none.
- **Fixed battery over-voltage when stopping from high speed.** Hard regenerative braking could open the battery's protection circuit and drive the bus from 42 V to over 72 V, after which the motors cut out and the robot coasted. With the braking band, stops from full speed peaked at 42 V in testing.
- **Fixed a stop being ignored when a planner sends a near-zero command.** A command such as ``1e-9`` from a navigation stack was not recognised as a stop, which disabled the release at rest. Commands below 0.001 are now treated as stops.
- **Fixed duty wind-up.** The accumulated wheel duty is now clamped to the motor limit, so a wheel that slipped or stalled can no longer build up seconds of hidden full-power command.
- **Fixed a clean restart after an emergency stop or command timeout.** Controller state is now cleared while stopped, so the robot does not jump when it resumes.
- **Fixed the command timeout depending on the wall clock.** It now uses a monotonic clock, so a time correction after boot can neither trigger nor disable it.
- **Invalid velocity commands are rejected.** ``NaN`` or infinite values are ignored and logged instead of being sent to the motors.
- **The driver now shuts down cleanly.** Worker threads are stopped and joined, the CAN socket is closed, and CAN reads time out, so stopping or restarting the service no longer hangs.
- **Fixed an undefined result from the VESC message parser** for unrecognised frames.
- **Fixed ``gear_ratio`` of zero** causing division by zero; values of zero or less are now treated as 1.0.
- **Fixed the control mode setting being ignored.** ``control_mode`` is now honoured, and ``OPEN_LOOP``, which would command full duty on the CAN robots, is refused with a warning.
- **Fixed odometry pose lag and yaw drift.** The pose is now integrated from instantaneous wheel speed, and yaw is wrapped to [-pi, pi].
- **Fixed the wheels running on after the driver stops.** The driver's last command was a driving command, so the motor controllers kept driving for about a second and then coasted. It now sends a brake to all four controllers on exit: on a stand at 1 m/s the wheels stopped in 0.26 s instead of 1.7 s.
- **Fixed ``estop_state`` being ignored.** The driver logged "Estop state is currently active" but the robot still drove. The configured state is now applied at startup.
- **Fixed a robot running on stale feedback.** If one motor controller stopped reporting, its wheel was controlled from a frozen speed reading. The driver now stops the robot when any controller is silent for 250 ms.
- **Fixed crash loops from configuration.** A whole number such as ``8`` instead of ``8.0`` in a robot config made the driver crash and restart continuously; numeric parameters now accept both.
- **Fixed a wrong CAN interface being reported as connected.** A ``device_port`` that does not exist is now reported as an error instead of a silent "Connected" with no motor commands sent.
- **Fixed ``/robot_info`` requests.** Requests on ``robot_info_request_topic`` now work; previously the estop reset triggered it instead.
- **Removed log flooding.** The command-timeout warning was printed every 2 seconds while idle (about 43,000 lines a day); it is now logged once per stop.
- **Removed the unused trim file on CAN robots.** ``/trim_event`` and ``~/robot.config`` had no effect on the Mini, MITI, MAX and MEGA wheel control; a malformed file could crash the driver, and building its path wrote into the ``HOME`` environment string. The per-wheel ``wheel_trim_*`` parameters replace it. The Rover Pro keeps its trim.
- **Hardened the VESC and CAN layer.** An unknown command type no longer terminates the driver, CAN write failures are reported, and the ``SET_CURRENT`` command is scaled in milliamps as the VESC expects.

### Improvements

- **Stable CAN interface naming.** All CAN configs now use ``rovercan``, a fixed name given to the USB-CAN adapter by a udev rule, so the driver can no longer bind to an unused onboard CAN controller after a reboot.
- **PS5 is the default controller** in every teleop launch. PS4 remains fully supported.
- **Deceleration tuned on hardware.** ``max_velocity_step`` is 0.75 on every robot; the earlier 0.05 made the robot coast after the stick was released.
- **Clearer startup logging.** The driver logs its gear ratio, pole pairs, control mode, braking settings and serial number at startup, and warns about invalid settings.

### Changes to be aware of

- **Retune custom gains.** Correcting the speed feedback changed the effective loop gain by about +11% on the Mini and MITI and +67% on the MAX and MEGA. Gains tuned against the old feedback should be retuned; the shipped gains already are.
- **MITI: set *Hall Interpolation ERPM* to 50 before using the new gains.** Do not combine it with the previous MITI gains (P 0.0007, D 0.00009): on a stand they produced large current swings.
- **MITI: ``wheel_base`` is now 0.60,** the effective track width rather than the 0.387 m between wheel centers. It depends on tyres and floor, so navigation should still fuse IMU yaw.
- **MAX 6.5 inch and 10 inch variants are no longer supported.** Their configs and URDFs were removed. The MAX is supported with 13 inch and 15 inch wheels.
- **``device_port`` is now ``rovercan``.** Manual installs must install the udev rule described under *Connection*.
- **Re-run ``setup_rover.sh --with-service`` on existing robots.** The brake-on-exit needs the service to stop gracefully (``KillMode=mixed``, ``KillSignal=SIGINT``), which the updated install script sets; see *Troubleshooting*. The service also restarts the stack when a node exits: a manual ``ros2 launch`` now ends instead of respawning the driver.
- **CAN robots now refuse to drive on stale feedback.** A motor controller that stops reporting brings the robot to a stop instead of letting it drive on.
- **Battery percentage is now configurable per pack** (see *Battery*). With the defaults a 10-cell pack still reads 0% at 34 V and 100% at 42 V. The MITI applies a 1.025 correction to the reported voltage, measured against a meter, so it reads slightly higher than before at the same pack voltage.
- **With the BNO055 enabled, use a ``bno055`` package with the startup-retry fix** (flynneva/bno055 pull request 85). Without it the IMU node can exit at boot before its serial port appears, and the stack restarts until the port is ready.
- **MAX 130: new gains assume feedforward.** P 0.0005 / D 0.000025 are tuned together with the MAX 130 feedforward. If you turn feedforward off, go back to P 0.0012 / D 0.00006.
- **MAX 130: the controller is slower by default.** Full stick is now 1.25 m/s and 1.25 rad/s (1.25 m/s and 2.5 rad/s before), with a ceiling of 1.875 on both.
- **Stopping from 160 to 215 rpm takes 0.1 to 0.25 s longer on the MAX** with the braking band enabled, and stops from full speed take about 2.1 to 2.9 s. This is the cost of keeping regenerative braking within what the battery accepts.

### Known issues

- An emergency stop at full speed brakes as hard as the motors allow and briefly raised the bus to about 55 V in testing. It is safe to use, but it should not be the routine way to stop at top speed.
- On some JetPack 6 systems, Fast DDS can stop delivering messages between processes shortly after start. Use Cyclone DDS as described under *Troubleshooting*.
- The braking band's default values were measured on a MAX 130. Confirm ``rpm_per_duty`` on the first MAX 150 before relying on it for hard stops.
- Below about 0.07 m/s on the MITI the VESC speed reading is still unreliable (too few hall edges), so a small bump can remain when starting at a crawl.
- Feedforward is calibrated for the MITI and the MAX 130 only. Other robots use the PID alone until calibrated.
- The MAX 130 values were measured without payload. With a heavy payload, check the feedforward and the stop distance.
- On the MAX 130, a hard turn while driving at 2.2 m/s or faster can still draw 40 to 50 A for a moment as the inner wheels are braked through zero. The controller limits keep the robot below that speed from the pad.
- The controller's D-pad multiplier is not capped: pressing past ``max_lin_speed`` or ``max_ang_speed`` makes partial stick faster until the D-pad is pressed back down. Fixed in October 2026: the D-pad now stops at the cap.

### Development timeline

A dated record of the work in this release, for reference.

| Date | Work | Verified on |
| --- | --- | --- |
| 2026-09-16 | Fixed the runaway-wheel defect (out-of-range motor command array). Added clean driver shutdown: thread stop and join, CAN read timeout, virtual destructors, and a safe default in the VESC message parser. | Drive-tested on an AGX Thor test rover |
| 2026-09-17 | Corrected wheel speed and odometry scale with the new ``motor_pole_pairs`` parameter. Standardised CAN naming on ``rovercan``. Removed the MAX 6.5 and 10 inch variants. Made PS5 the default controller. Set ``max_velocity_step`` to 0.75 on every robot. Added the command timeout, per-wheel trims, serial number and pose covariance parameters. | Odometry ratio 1.000 on a MITI and a MEGA; full change set validated on a freshly installed MITI |
| 2026-09-21 | Brought up a Mini on an Orin Nano Super with ROS 2 Jazzy from this release; CAN communication verified. | Mini |
| 2026-09-22 | Tuned the Mini's PID gains (P 0.0008, D 0.00006) and verified the PS5 controller over Bluetooth. Tuned the MAX 130 with a 50 to 70 lb payload across nine recorded runs (P 0.0012, D 0.00006). Identified that the remaining stop jolt was not caused by the gains. | Mini; MAX 130 |
| 2026-09-23 | Traced the stop jolt to reverse duty sent to still-rolling wheels, and found that hard stops from high speed were tripping the battery protection. Built a simulator from recorded CAN data to evaluate fixes, rejected a first design that failed at speed, and developed the braking band. Added the controller emergency stop. | Stand tests and ground tests on the MAX 130 with payload |
| 2026-09-24 | Traced intermittent loss of controller input to the Fast DDS shared-memory transport and moved the test robot to Cyclone DDS. Tested the emergency stop from speed. Finalised and cleaned up the driver code, applied the MAX 130 settings to the MAX 150, merged the release into the Humble and Jazzy branches, and updated this documentation. Verified the remaining open defects one by one on a stand and fixed them: brake on driver exit, ``estop_state`` at startup, the ``/soft_estop/status`` topic, stale-feedback stop, configuration crash loops, CAN interface errors, ``/robot_info`` requests, log flooding, the unused trim file and the VESC codec. | MAX 130 on a stand and on the ground |
| 2026-09-25 | Traced the MITI's low-speed speed and odometry error to the VESC *Hall Interpolation ERPM* setting, confirmed with the VESC tachometer and by counting wheel revolutions, and set it to 50. Added the tachometer speed source. Measured the effective track width (``wheel_base`` 0.60). Developed feedforward with a turn assist, launch hold and low-speed handling, fixing each defect found on the stand, and calibrated it on the ground against true wheel speed. | MITI: odometry within 0.5% of tape at 0.2 m/s; pivots 91% and arcs 90% of commanded turn rate; launches at 0.3 and 0.6 m/s without overshoot |
| 2026-09-28 | Compared feedforward against the PID alone, with low gains and with the previous MITI gains, on a stand and in 12 ground runs with the robot reset between runs; feedforward gave the steadiest drive and the smallest launch overshoot. Added battery-voltage compensation. Confirmed steady speed at about 101% of the command in a 10 s hold. | MITI: straight-line odometry −1.0% with feedforward, −1.2% with low gains, −8.7% with the previous gains; launch peak 102% |
| 2026-09-29 | Added battery calibration, set 0% to 3.4 V per cell, and verified the release on two MITIs, including a cold power cycle. | Two MITIs |
| 2026-09-29 | Calibrated the MAX 130 without payload: *Hall Interpolation ERPM* 50, effective wheel radius 0.155 and track width 0.90, and feedforward from stand and ground holds in both directions. | MAX 130: tape 3.015 m for 3.0 m commanded, odometry −0.5%; pivot 104%, arc 98% |
| 2026-09-30 | Lowered the MAX 130 gains for feedforward and added ``ff_correction_decay``. Traced the forward creep before a pivot to a correction frozen by the launch hold and added ``ff_correction_release``. Traced inconsistent stops to the braking band handing a still-accelerating wheel to the PID; set ``brake_momentum_carry`` and ``brake_band_duty`` 0.20. Added the gentle start limits, then moved them from the measured speed to the command after a speed dip while weaving, and extended ``ff_correction_release`` to corrections left over from a turn. Added the MAX controller limits. Each change was tested on a stand and then in a recorded pad drive. | MAX 130: arc 103%, pivot 102%; forward drift before a pivot 0.16 → 0.08 m; 35 of 35 stops on the band; launch current median 31 → 16 A; weaving speed dip median 20% → 4%; pivot-start current median 37 → 21 A |

</details>
