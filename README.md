# Robot Arm: 5-axis robotic arm with ROS 2 and ESP32-S3

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![MoveIt 2](https://img.shields.io/badge/MoveIt-2-1F6FEB)](https://moveit.ai/)
[![ESP-IDF 5.5](https://img.shields.io/badge/ESP--IDF-5.5-E7352C?logo=espressif&logoColor=white)](https://docs.espressif.com/projects/esp-idf/en/v5.5.1/esp32s3/)
[![ESP32-S3](https://img.shields.io/badge/MCU-ESP32--S3-E7352C?logo=espressif&logoColor=white)](https://www.espressif.com/en/products/socs/esp32-s3)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

A 5-degree-of-freedom robotic arm driven by stepper motors. MoveIt 2 plans the trajectory on the PC, ROS 2 sends the whole trajectory over UART to an ESP32-S3, and the firmware interpolates it with splines and generates the step pulses for all 5 axes from a single timer, so every axis moves in sync and without jerks.

<!--
  Photos or GIF of the robot. Save them in docs/images/ and remove this comment.

  ![Robotic arm](docs/images/robot_arm.jpg)
  ![Demo](docs/images/demo.gif)
-->

## Contents

- [Architecture](#architecture)
- [How it works](#how-it-works)
- [Repository structure](#repository-structure)
- [Requirements](#requirements)
- [Firmware (ESP32-S3)](#firmware-esp32-s3)
- [ROS 2 workspace](#ros-2-workspace)
- [UART protocol](#uart-protocol)
- [Axis configuration](#axis-configuration)
- [Pending / Future work](#pending--future-work)
- [Credits](#credits)
- [License](#license)

## Architecture

```mermaid
flowchart LR
    subgraph PC["PC · ROS 2 Jazzy"]
        MG["MoveIt 2<br/>(move_group)"]
        PS["moveit_planning_service<br/>PlanPath service"]
        TC["teleop_controller"]
        UB["uart_bridge"]
        MG <-->|"plan()"| PS
        TC -->|"PlanPath (x, y, z)"| PS
        PS -->|"RobotTrajectory"| TC
        TC -->|"/motor_angles"| UB
    end

    subgraph ESP["ESP32-S3 · FreeRTOS"]
        RX["uart_rx_task<br/>(core 0)"]
        SP["Cubic Hermite spline<br/>interpolation (core 1)"]
        ISR["GPTimer ISR<br/>40 kHz · DDA"]
        RX -->|"trajectory queue"| SP
        SP -->|"5 ms segments"| ISR
    end

    UB -->|"UART 115200 8N1<br/>CRC8 frame"| RX
    ISR -->|"STEP / DIR"| DRV["Stepper<br/>drivers"]
    DRV --> MOT["Motors<br/>J1 … J5"]
```

## How it works

1. **Planning.** `teleop_controller` sends an end-effector `x y z` position (in metres, `base_link` frame) to the `PlanPath` service. `moveit_planning_service` plans with OMPL for the `arm` group (position only, no orientation), and MoveIt adds timing with `AddTimeOptimalParameterization`. The service uses 50 % of the maximum velocity and acceleration in `joint_limits.yaml`.
2. **Sending the full trajectory.** The service replies right away with the trajectory and, at the same time, executes it on the simulated ros2_control controller (`asyncExecute`), so `/joint_states` and RViz follow the robot. `teleop_controller` orders the joints as J1…J5, converts the angles to degrees, computes the `delta_t` between points and, if the trajectory has more than 200 points, keeps 200 evenly spaced ones. `uart_bridge` builds the frame with a CRC8 and sends it in a single write.
3. **Interpolation on the ESP32.** `uart_rx_task` validates the frame and puts the trajectory in a queue. `motor_control_task` converts each point to steps and computes the velocity at each point: it uses finite differences with the Fritsch–Carlson limit so the motion does not overshoot the target, and it starts and ends at rest. With that it interpolates using **cubic Hermite splines**, which give a continuous velocity, and samples the spline every 5 ms. Each sample becomes a *segment* (how many steps each axis takes and over how long).
4. **Step generation.** A **single GPTimer ISR at 40 kHz** consumes the segments and spreads the steps of all 5 axes with a DDA (Bresenham). Because every axis runs off the same clock, they cannot drift apart, and the DIR pin switches at the exact instant, followed by one tick with no steps so the driver has setup time. A 64-segment queue, about 320 ms of motion, keeps the ISR from running out of data.

The firmware also has these safeguards:
- **Per-axis speed:** if a segment exceeds an axis's `MAX_STEP_HZ`, that segment is stretched instead of losing steps.
- **Start point:** it rejects the trajectory if its first point is more than 2° away from the robot's actual position.

## Repository structure

```
Robot_arm/
├── esp32_firmware/                          ESP-IDF firmware for the ESP32-S3
│   ├── main/main.c                          EN pin, trajectory queue and task startup
│   ├── main/tasks/robot_config.h            Pins, mechanics, rotation directions and limits for each axis
│   ├── main/tasks/uart_rx.c                 UART frame reception and validation
│   ├── main/tasks/motor.c / motor.h         Spline interpolation and step generator (GPTimer)
│   └── sdkconfig                            ESP-IDF configuration (target esp32s3)
└── ros2_ws/src/
    ├── robot_arm_interfaces/                PlanPath.srv service
    ├── robot_arm_urdf_meshes_description/   URDF exported from SolidWorks, STL meshes, and RViz and Gazebo launch files
    ├── robot_arm_moveit_config/             MoveIt 2 configuration (Setup Assistant), limits and controllers
    ├── robot_arm_operation/                 moveit_planning_service and move_group launch with simulated ros2_control
    └── robot_arm_driver/                    teleop_controller (client) and uart_bridge (serial bridge to the ESP32)
```

## Requirements

**Hardware**
- ESP32-S3; the `sdkconfig` is set up for 32 MB of flash.
- 6 stepper motors with 200 steps/rev (J2 uses two) and STEP/DIR drivers. All drivers share the EN pin, which is active low.
- A connection between the PC and the ESP32-S3's **UART0**, for example through the board's USB-UART converter.

**Software**
- **ROS 2 Jazzy** and **MoveIt 2**. Tested on Windows with **WSL2** and **Ubuntu 24.04.4 LTS**.
- `colcon` and `rosdep`.
- **ESP-IDF v5.5.1** on Windows, with the ESP-IDF extension for VS Code.
- [**usbipd-win**](https://github.com/dorssel/usbipd-win), to pass the ESP32's USB port through to WSL2.

## Firmware (ESP32-S3)

The firmware is built and flashed **from Windows**, with the ESP-IDF extension for VS Code and the board's `COMx` port. The port number varies from one computer to another; you can find it in Device Manager.

The `esp32s3` target is already set in the repository's `sdkconfig`. Do not run `idf.py set-target`, because it regenerates the `sdkconfig` with the default values.

To build and flash, open the `esp32_firmware` folder in VS Code, select the `COMx` port in the extension and use *Build, Flash and Monitor*. If you prefer the command line, these are the equivalent commands in an ESP-IDF terminal:

```bash
cd esp32_firmware
idf.py build
idf.py -p COMx flash monitor
```

At startup, the firmware prints the steps per degree and the maximum speed of each axis. The ESP-IDF console also goes out on UART0, at the same baud rate as the data link, so close the monitor (`Ctrl+]`) before passing the port to WSL2.

> [!IMPORTANT]
> The firmware assumes that **all joints are at 0°** at power-on, matching `initial_positions.yaml` in MoveIt. Place the arm in that position before powering the drivers.

## ROS 2 workspace

### Build

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```

### Pass the USB port to WSL2

`uart_bridge` runs inside WSL2, so the ESP32's USB port has to be passed from Windows to WSL2 with usbipd. Run these commands in Windows PowerShell:

```powershell
# 1. List the USB devices and note the ESP32's BUSID
usbipd list

# 2. Share the device (only once, in PowerShell as administrator)
usbipd bind --busid <id>

# 3. Attach it to WSL2 (every time the board is plugged in or WSL restarts)
usbipd attach --wsl --busid <id>
```

Inside WSL2, the port shows up as `/dev/ttyUSB0` or `/dev/ttyACM0`, depending on the board's USB converter. You can check with `ls /dev/ttyUSB* /dev/ttyACM*`.

> [!WARNING]
> While the device is attached to WSL2, Windows cannot see it and cannot flash it. To flash from Windows again, detach it first:
>
> ```powershell
> usbipd detach --busid <id>
> ```

### Run

Open four terminals, run `source install/setup.bash` in each one and launch these commands in order:

```bash
# 1. MoveIt (move_group), RViz, robot_state_publisher and simulated ros2_control
ros2 launch robot_arm_operation move_group.launch.py

# 2. PlanPath planning service
ros2 launch robot_arm_operation moveit_planning_service.launch.py

# 3. Serial bridge to the ESP32 (defaults to /dev/ttyUSB0)
ros2 run robot_arm_driver uart_bridge --ros-args -p port:=/dev/ttyUSB0

# 4. Interactive client
ros2 run robot_arm_driver teleop_controller
```

`teleop_controller` asks for the target position in metres, in the `base_link` frame:

```
Posición objetivo (x y z) o 'q' para salir: 0.121 -0.385 0.531
```

With all joints at 0°, the end effector sits about 0.76 m high.

**`teleop_controller` parameters**

| Parameter | Default | Description |
|---|---|---|
| `joint_names` | `[]` | MoveIt joint names in the ESP32's J1…J5 order. If empty, the trajectory's order is used. `moveit_planning_service` prints them at startup. |
| `max_waypoints` | `200` | Maximum number of points per trajectory. Must match `MAX_WAYPOINTS` in `robot_config.h`. |

> [!TIP]
> If you do not have permission to open `/dev/ttyUSB0`, add your user to the `dialout` group (`sudo usermod -aG dialout $USER`) and log in again.

## UART protocol

Link settings: 115200 baud, 8N1, no flow control. Floats are 32-bit IEEE-754, little-endian, which is the native byte order of both the x86 PC and the ESP32.

| Field | Type | Bytes | Content |
|---|---|---|---|
| Start | `uint8` | 1 | `0xAA` |
| `num_points` | `float32` | 4 | N, number of points (2 to 200) |
| Points | N × 6 `float32` | 24·N | For each point: J1, J2, J3, J4, J5 in degrees and `delta_t` in seconds since the previous point (0 for the first one) |
| CRC8 | `uint8` | 1 | Polynomial `0x07`, initial value `0x00`. Computed over every byte between `0xAA` and the CRC. |
| End | `uint8` | 1 | `0xBB` |

Each frame is `7 + 24·N` bytes long, up to 4807 bytes for N = 200. The ESP32 discards the frame when:
- The end byte or the CRC does not match.
- `num_points` is out of range.
- A value is not finite, or a `delta_t` is negative.
- More than 100 ms pass without bytes in the middle of a frame.

## Axis configuration

All values come from [`robot_config.h`](esp32_firmware/main/tasks/robot_config.h). The motors have 200 steps/rev and the EN pin is GPIO 1.

| Axis | STEP | DIR | Microstepping | Pulleys (motor → output) | Ratio | Steps/° | Max steps/s | Max speed (°/s) |
|---|---|---|---|---|---|---|---|---|
| J1 | GPIO 12 | GPIO 11 | 1/16 | 10 → 100 | 10 : 1 | 88.89 | 1000 | 11.25 |
| J2 | GPIO 5 | GPIO 4 (L) · GPIO 6 (R) | 1/32 | 14 → 77 | 5.5 : 1 | 97.78 | 5000 | 51.14 |
| J3 | GPIO 13 | GPIO 14 | 1/4 | 10 → 61 | 6.1 : 1 | 13.56 | 250 | 18.44 |
| J4 | GPIO 8 | GPIO 18 | 1/8 | 10 → 10 | 1 : 1 | 4.44 | 500 | 112.50 |
| J5 | GPIO 16 | GPIO 7 | 1/8 | 10 → 45 | 4.5 : 1 | 20.00 | 500 | 25.00 |

- **Formulas:** steps/° = 200 × microstepping × ratio / 360; max speed = `MAX_STEP_HZ` / (steps/°).
- **J2:** driven by two motors that share the STEP signal. The motors are mounted mirrored, so their DIR pins (L and R) are driven at opposite levels and both motors turn the joint in the same direction.
- **MoveIt limits:** `joint_limits.yaml` uses maximum velocities just below the firmware's: 0.19, 0.89, 0.32, 1.96 and 0.43 rad/s.
- **Joint range:** ±90° (±1.5708 rad) for every joint, according to the URDF.

## Pending / Future work

- [ ] **Feedback to the PC.** `uart_bridge` only writes, and `/joint_states` comes from the simulated controller, not the real robot. The ESP32 could report its position and the end of each trajectory.
- [ ] **Stop and cancel.** There is no command to stop the robot in the middle of a trajectory. If a new one arrives while the robot is moving, the ESP32 runs it afterwards, or rejects it if its start does not match the actual position (±2°).
- [ ] **Separate console and data.** ESP-IDF logs and the data frames share UART0. The data link could move to another UART, or the console to USB-Serial-JTAG.
- [ ] **Orientation targets.** The service only uses `setPositionTarget`; it cannot request the end-effector orientation yet.
- [ ] **Gripper.** The SRDF defines a `hand` group, but `Joint_ee` is fixed and there is no actuator.
- [ ] **Single source for `MAX_WAYPOINTS`.** It currently has to be kept in sync by hand in `robot_config.h` and in the `max_waypoints` parameter.
- [ ] **Package metadata.** `robot_arm_interfaces` and `robot_arm_operation` still have `TODO` as the description in their `package.xml`.
- [ ] **Tests and continuous integration.**

## Credits

The mechanical design is based on the [BCN3D Moveo](https://github.com/BCN3D/BCN3D-Moveo) by BCN3D Technologies, modified by Sergio Garcia to fit the motors that were available.

## License

The code in this repository (the ESP32 firmware and the ROS 2 packages) is licensed under the [MIT License](LICENSE).

The mechanical design and the STL meshes derived from the BCN3D Moveo keep the license of the original project: the [MIT License](https://github.com/BCN3D/BCN3D-Moveo/blob/master/LICENSE), Copyright (c) 2016 BCN3D Technologies.
