# SHEAR: Shaping Contact-Rich Assembly Policies with 1-DOF Compressive Force Feedback at Demonstration Time

**Junsheng Ding, Yaoshi Luo, Yanbing Liu, Weihang Li, Benjamin Busam, Michael Beetz**
*IEEE Robotics and Automation Letters (RA-L), 2026 · presented at ICRA 2027*

[Project page](https://jdi-5701.github.io/SHEAR) · [Paper (arXiv)](https://arxiv.org/abs/2612.16675) · [Video](https://jdi-5701.github.io/SHEAR/#video)

SHEAR is a compressive force-rendering mechanism that extends SpaceMouse-based
demonstration collection with a low-cost (~$50) 1-DOF haptic knob. The contact
force is projected onto the operator's commanded motion direction and rendered
as resistance on the knob that also sets the progression, closing a kinesthetic
loop while keeping the SpaceMouse workflow.

This repository contains everything needed to build and run the knob:

| Folder | Contents |
|---|---|
| [`firmware/`](firmware) | ESP32 firmware (PlatformIO + SimpleFOC): FOC motor control, force rendering, UDP |
| [`hardware/`](hardware) | 3D-printable enclosure (`*.stl`) and [bill of materials](hardware/BOM.md) |
| [`ros2/`](ros2) | Host-side ROS 2 nodes: SpaceMouse driver, knob UDP bridge, teleoperation interface |

## How it works

<p align="center"><img src="docs/teleoperation.png" width="720" alt="SHEAR teleoperation"></p>

The **direction hand** sets the motion direction **d** with the SpaceMouse. The
**progression hand** turns the knob to set the step length δ and feels the contact
force projected onto **d** as resistive torque.

<p align="center"><img src="docs/knob_detail.png" width="560" alt="Knob zones"></p>

The knob range is split into a **sensing zone** (feel the contact, robot holds still),
an **engagement zone** (robot advances, 40 Hz vibration cue), and a **virtual wall**.

## System architecture

<p align="center"><img src="docs/architecture.svg" width="900" alt="SHEAR system architecture"></p>

## 1. Hardware

<p align="center"><img src="docs/render_cutaway.jpg" width="720" alt="SHEAR haptic knob, section view"></p>

| Component | Part |
|---|---|
| MCU + driver | [MKS DUAL FOC V3.2 Plus](https://github.com/makerbase-motor/MKS-DUALFOC) (ESP32 + 2-channel BLDC driver; channel M1 used) |
| Motor | GBM2804 gimbal BLDC (0.124 Nm peak), direct drive |
| Encoder | AS5600 12-bit magnetic encoder (I2C) |
| Power | USB-C PD trigger board, 12 V |
| Enclosure | 3D-printed PLA, `hardware/SHEAR_haptic_knob_case.stl` + `SHEAR_haptic_knob_bottom.stl` (units: mm) |

Full list with prices: [`hardware/BOM.md`](hardware/BOM.md) (~$50 total).

**Wiring (MKS DUAL FOC, channel M1)** — as used in `firmware/src/motor_task.h` / `.cpp`:
motor phases to the M1 terminal (`BLDCDriver3PWM(26, 27, 14, 12)`),
AS5600 to the M1 encoder I2C bus (SDA 23, SCL 5), 12 V from the PD trigger to the power terminal.

New to this board? Makerbase's own SimpleFOC examples in
[MKS-DUALFOC / Test Code](https://github.com/makerbase-motor/MKS-DUALFOC) are a good
first test before flashing SHEAR — e.g. the dual AS5600 test (check the encoder reads)
and the closed-loop velocity example (check motor, pole pairs, and direction).

## 2. Firmware (`firmware/`)

Built with [PlatformIO](https://platformio.org/) (ESP32 Arduino core) and
[SimpleFOC](https://github.com/simplefoc/Arduino-FOC) 2.2.1. FOC runs at ~200 Hz.

1. Set your network in `firmware/src/wifi_task.cpp`:
   ```cpp
   const char* ssid     = "YOUR_SSID";
   const char* password = "YOUR_PASSWORD";
   IPAddress   ip(192, 168, 1, 200);      // ESP32 static IP
   IPAddress   server(192, 168, 1, 100);  // host PC running the ROS 2 nodes
   ```
2. Build and flash: `cd firmware && pio run -t upload`

**UDP protocol (~80 Hz, two fixed 4-byte packets)**

| Direction | Struct | Field | Type | Meaning |
|---|---|---|---|---|
| ESP32 → host | `MotorMsg` | `knob_state` | int32 | `1000 * (current_angle - initial_angle)` |
| host → ESP32 | `ForceMsg` | `force_cmd` | float | commanded voltage (projected force), clamped to ±0.15 V |

**Knob zones**

- **Sensing** (`knob_state < 1000`): force is rendered, no motion command, so the operator can feel the contact before committing.
- **Engagement** (`1000 ≤ knob_state ≤ 2400`): the robot advances along the SpaceMouse direction with step length `δ = (θ − θ_eng) / (θ_max − θ_eng)`; a 40 Hz vibrotactile cue confirms engagement.
- **Virtual wall** (`knob_state > 2400`): upper clamp.

## 3. ROS 2 teleoperation (`ros2/`)

| File | Node | Role |
|---|---|---|
| `space_mouse_ros_driver.py` | `spacemouse_node` | Reads the SpaceMouse, publishes a calibrated 6-DOF command |
| `SHEAR_haptic_knob_udp_driver.py` | `knob_interface` | UDP bridge to the knob (`/knob_state` in, `/knob_force_command` out) |
| `SHEAR_teleoperation_interface.py` | `fri_real_control` | Composes direction + progression into TCP pose commands |

| Topic | Type | Publisher | Subscriber |
|---|---|---|---|
| `/spacemouse/raw_command` | `geometry_msgs/Twist` | `spacemouse_node` | `fri_real_control` |
| `/spacemouse/buttons` | `std_msgs/Int8MultiArray` | `spacemouse_node` | — |
| `/knob_state` | `std_msgs/Int32` | `knob_interface` | `fri_real_control` |
| `/knob_force_command` | `std_msgs/Float64` | `fri_real_control` | `knob_interface` |
| `/world/tcp_pose` | `geometry_msgs/PoseStamped` | robot (external) | `fri_real_control` |
| `/world/ft_data` | `geometry_msgs/WrenchStamped` | F/T sensor (external) | `fri_real_control` |
| `/world/tcp_command` | `geometry_msgs/PoseStamped` | `fri_real_control` | robot controller (external) |
| `/reset_kuka` | `std_msgs/Bool` | user / script | `fri_real_control` |
| `/human_action` | `geometry_msgs/Twist` | `fri_real_control` | logging |
| `/world/haptic_visualization` | `visualization_msgs/MarkerArray` | `fri_real_control` | RViz |


The robot driver, F/T sensor publisher, and TCP pose source are external and must
provide the topics marked *external*.

**Dependencies:** ROS 2 (rclpy), numpy, scipy, [pyspacemouse](https://pypi.org/project/pyspacemouse/).

**Configuration:** in `SHEAR_haptic_knob_udp_driver.py` set `ESP32_IP` (must match the
firmware's static IP), `ESP32_PORT = 5000`, `PC_PORT = 5001`. The projected force is
fed back with gain `γ = -0.04`.

**Run** (one terminal each, after sourcing ROS 2):
```bash
python3 ros2/space_mouse_ros_driver.py
python3 ros2/SHEAR_haptic_knob_udp_driver.py
python3 ros2/SHEAR_teleoperation_interface.py
```
Keep the SpaceMouse still at startup for bias calibration. Control runs at 15 Hz,
matching the policy execution rate.

## ⚠️ Safety

**Keep your hand on the knob whenever force feedback is active — it can rotate
abruptly under rendered torque if released.** Software limits are enforced
(20 N in the interface, ±0.15 V at the knob), but treat the robot as live during
all teleoperation.

## Citation

```bibtex
@article{ding2026shear,
  title   = {{SHEAR}: Shaping Contact-Rich Assembly Policies with 1-{DOF} Compressive Force Feedback at Demonstration Time},
  author  = {Ding, Junsheng and Luo, Yaoshi and Liu, Yanbing and Li, Weihang and Busam, Benjamin and Beetz, Michael},
  journal = {IEEE Robotics and Automation Letters},
  year    = {2026}
}
```

## Acknowledgements

The haptic knob builds on these open-source projects — thank you:

- [SmartKnob](https://github.com/scottbez1/smartknob) by Scott Bezek — the haptic-knob idea; the FreeRTOS `Task` base class in `firmware/src/task.h` is adapted from it (Apache-2.0, see [`NOTICE`](NOTICE)).
- [DengFOC](https://github.com/ToanTech/DengFOC_Lib) by ToanTech (灯哥) — FOC tutorials and reference designs that guided the motor-control setup.
- [SimpleFOC](https://github.com/simplefoc/Arduino-FOC) — the FOC motor-control library the firmware runs on.
- [MKS DUAL FOC](https://github.com/makerbase-motor/MKS-DUALFOC) by Makerbase — driver board and SimpleFOC example code.

## License

Copyright 2026 Junsheng Ding. Released under the [Apache License 2.0](LICENSE); see [`NOTICE`](NOTICE) for third-party attribution.
