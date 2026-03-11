# ROS Twist Mux Safety Layer

A lightweight robotics safety layer built on **ROS Noetic** that combines multiple velocity command sources and enforces a hardware-integrated safety stop using ultrasonic sensors.

This implementation was developed for a mobile robot platform using:
- Arduino Mega safety controller
- A02YYUW waterproof ultrasonic sensors *(serial-based, passive read)*
- URM37 ultrasonic sensors *(trigger/echo-based with ISR)*
- ROS `twist_mux` velocity command arbitration

The safety layer sits between navigation commands and the robot base, acting as a final gate before motion commands are executed.

---

## System Architecture

A typical mobile robot may receive velocity commands from several sources simultaneously — teleoperation, autonomous navigation, or debug nodes. Without coordination, these commands may conflict. The `twist_mux` node resolves this by selecting which command controls the robot based on configurable priority rules.

In addition to command prioritization, the system introduces **safety locks**. When a safety lock is triggered by sensors, all motion commands are blocked and the robot stops immediately.

### Command Flow

```
Teleop Node             Navigation Stack
     |                        |
     | /cmd_vel_teleop         | /cmd_vel_nav
     | (priority: 100)         | (priority: 50)
     |                        |
     ----------+--------------
               |
           twist_mux
               |
       Safety Lock Topic
     (/a02/allstop, priority: 255)
               |
               v
           /cmd_vel
               |
           Robot Base
```

If `/a02/allstop` becomes active, `twist_mux` overrides all incoming commands and outputs zero velocity. The lock priority of **255** ensures it supersedes all velocity inputs.

---

## Repository Structure

```
.
├── arduino/
│   ├── a022yuw_arduino_sketch.ino      # A02YYUW sensor sketch
│   └── urm37_arduino_sketch.ino        # URM37 sensor sketch
│
├── safety_twist_mux/
│   ├── config/
│   │   ├── twist_mux_topics.yaml       # Velocity topic priorities
│   │   └── twist_mux_locks.yaml        # Safety lock configuration
│   └── launch/
│       └── twist_mux.launch            # Launch file for twist_mux node
│
└── images/
    └── twist_mux_architecture.png      # Architecture diagram
```

---

## Arduino Sketches

Two sensor sketches are provided depending on which ultrasonic sensor hardware is used.

### `a022yuw_arduino_sketch.ino` — A02YYUW Waterproof Ultrasonic Sensor

Reads four A02YYUW sensors using a serial frame protocol (header byte `0xFF` + 2 data bytes + checksum). Uses Hardware Serial ports for three sensors (BL, FL, FR) and SoftwareSerial for the fourth (BR).

**Pin Assignment:**

| Sensor | Port | RX Pin |
|---|---|---|
| BL (Back-Left) | Serial1 | Pin 19 |
| FL (Front-Left) | Serial2 | Pin 17 |
| FR (Front-Right) | Serial3 | Pin 15 |
| BR (Back-Right) | SoftwareSerial | Pin 11 |

**Key Parameters:**

| Parameter | Value | Description |
|---|---|---|
| `STOP_THRESHOLD_CM` | 50 cm | Obstacle stop distance |
| `READ_TIMEOUT_MS` | 200 ms | Per-sensor read timeout |
| `US_OKpin` | Pin 7 | Heartbeat output (LOW when stopped) |
| Baud rate | 57600 | ROS serial communication |

**Published Topics:**

| Topic | Type | Description |
|---|---|---|
| `/a02/BL/dist_cm` | `std_msgs/Float32` | Back-left distance (cm) |
| `/a02/FL/dist_cm` | `std_msgs/Float32` | Front-left distance (cm) |
| `/a02/FR/dist_cm` | `std_msgs/Float32` | Front-right distance (cm) |
| `/a02/BR/dist_cm` | `std_msgs/Float32` | Back-right distance (cm) |
| `/all/stop` | `std_msgs/Bool` | Aggregate safety stop flag |

The `clamp()` function returns `0` for any reading at or below the threshold, and the stop flag aggregates across all four sensors — if **any** sensor is within range, the stop is triggered.

---

### `urm37_arduino_sketch.ino` — URM37 Ultrasonic Sensor

Reads four URM37 sensors using trigger/echo pulse timing via hardware interrupt service routines (ISRs). Sensors are fired sequentially in a round-robin schedule with a 6 ms guard time between triggers to prevent acoustic crosstalk.

**Pin Assignment:**

| Sensor | TRIG Pin | ECHO Pin | Interrupt |
|---|---|---|---|
| BL (Back-Left) | 22 | 2 | `INT4` |
| FL (Front-Left) | 24 | 3 | `INT5` |
| FR (Front-Right) | 26 | 20 | `INT3` |
| BR (Back-Right) | 28 | 21 | `INT2` |

> **Note:** ECHO pins must be hardware interrupt-capable pins on the Arduino Mega.

**Key Parameters:**

| Parameter | Value | Description |
|---|---|---|
| `min_cm` | 5.0 cm | Minimum valid detection range |
| `guardtime` | 6000 µs | Delay between sensor triggers |
| `ECHO_timeout` | 15000 µs | Max echo wait (~50 cm range) |
| Publish rate | 10 Hz (100 ms) | ROS topic publish frequency |
| Baud rate | 57600 | ROS serial communication |

**Published Topics:**

| Topic | Type | Description |
|---|---|---|
| `/urm/BL/dist_cm` | `std_msgs/Float32` | Back-left distance (cm) |
| `/urm/FL/dist_cm` | `std_msgs/Float32` | Front-left distance (cm) |
| `/urm/FR/dist_cm` | `std_msgs/Float32` | Front-right distance (cm) |
| `/urm/BR/dist_cm` | `std_msgs/Float32` | Back-right distance (cm) |
| `/safety/stop` | `std_msgs/Bool` | Aggregate safety stop flag |

Per-sensor stop topics (`/urm/BL/stop`, etc.) are defined but not advertised by default — they are available for debugging and fault detection if needed.

The ISR records ECHO pulse width on `CHANGE` interrupts. Pulse width is converted to distance using `50 µs = 1 cm`. A timeout handler resets stale ISR state if no ECHO is received within the timeout window.

---

## twist_mux Configuration

### `twist_mux_topics.yaml`

```yaml
topics:
  - name    : teleop
    topic   : /cmd_vel_teleop
    timeout : 0.5
    priority: 100

  - name    : nav
    topic   : /cmd_vel_nav
    timeout : 0.5
    priority: 50
```

`twist_mux` selects the highest-priority topic that is actively publishing. If a topic goes silent beyond its timeout, it is skipped and the next priority source takes over.

### `twist_mux_locks.yaml`

```yaml
locks:
  - name    : a02_ultrasound_allstop
    topic   : /a02/allstop
    timeout : 0.0
    priority: 255
```

The lock uses `std_msgs/Bool`. When `True`, it immediately blocks all velocity output regardless of priority. `timeout: 0.0` disables the watchdog — the lock is only driven by the Boolean value published by the Arduino.

### `twist_mux.launch`

```xml
<launch>
  <node pkg="twist_mux" type="twist_mux" name="twist_mux" output="screen">
    <remap from="cmd_vel_out" to="/cmd_vel" />
    <rosparam file="$(find safety_twist_mux)/config/twist_mux_topics.yaml" command="load" />
    <rosparam file="$(find safety_twist_mux)/config/twist_mux_locks.yaml" command="load" />
  </node>
</launch>
```

The output topic is remapped from the default `cmd_vel_out` to `/cmd_vel` for compatibility with standard robot base controllers.

---

## Safety Logic

### A02YYUW

The Arduino reads each sensor, applies the stop threshold via `clamp()`, and aggregates across all four sensors:

```cpp
bool stop = false;
if (distBL_cm <= STOP_THRESHOLD_CM) stop = true;
if (distFL_cm <= STOP_THRESHOLD_CM) stop = true;
if (distFR_cm <= STOP_THRESHOLD_CM) stop = true;
if (distBR_cm <= STOP_THRESHOLD_CM) stop = true;

msgStop.data = stop;
pubStop.publish(&msgStop);
digitalWrite(US_OKpin, stop ? LOW : HIGH); // hardware heartbeat
```

### URM37

ISRs capture pulse width asynchronously. The main loop reads fresh measurements, converts to distance, and evaluates stop state:

```cpp
BL_stop = (BL_cm == 0.0f); // 0 means out-of-range or below min_cm
bool agg = (BL_stop || FL_stop || FR_stop || BR_stop);
ALLstopmsg.data = agg;
pub_ALLstop.publish(&ALLstopmsg);
```

Once the stop topic becomes active, `twist_mux` locks velocity output to zero until the topic clears.

---

## Design Motivation

`twist_mux` was chosen over a custom velocity arbitration node for the following reasons:

- Reliable, widely-used ROS package with active community support
- Priority-based arbitration configurable entirely through YAML — no code changes needed
- Built-in safety lock mechanism decoupled from navigation logic
- Easier debugging and long-term maintenance

This design keeps safety logic **separate from navigation logic**, reducing coupling between subsystems and making it straightforward to swap sensor backends without touching arbitration code.

---

## Prerequisites

Tested on:
- **OS:** Ubuntu 20.04
- **ROS:** Noetic

Install required ROS packages:

```bash
sudo apt-get install ros-noetic-twist-mux
sudo apt-get install ros-noetic-rosserial-arduino
sudo apt-get install ros-noetic-rosserial-python
```

---

## Installation

Clone the repository into your catkin workspace and build:

```bash
cd ~/catkin_ws/src
git clone <repository-url>
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

---

## Usage

### Step 1 — Start ROS Core

```bash
roscore
```

### Step 2 — Run the Ultrasonic Sensor Node

Ensure the Arduino Mega is connected, then launch the rosserial bridge:

```bash
rosrun rosserial_python serial_node.py _port:=/dev/arduino_mega _baud:=57600
```

Verify sensor output:

```bash
# A02YYUW
rostopic echo /a02/FL/dist_cm
rostopic echo /all/stop

# URM37
rostopic echo /urm/FL/dist_cm
rostopic echo /safety/stop
```

### Step 3 — Launch the Twist Mux Safety Layer

```bash
roslaunch safety_twist_mux twist_mux.launch
```

The multiplexer will monitor velocity command topics, apply safety locks, and publish the arbitrated output to `/cmd_vel`.

---

## Future Improvements

- [ ] **Unified stop topic** — Standardise the stop topic name across both sketches (`/all/stop` vs `/safety/stop`) for easier configuration
- [ ] **Sensor Fusion** — Combine ultrasonic sensors with LiDAR safety zones for more robust obstacle detection
- [ ] **Dynamic Safety Distances** — Adjust stop thresholds based on current robot velocity
- [ ] **Costmap Integration** — Feed ultrasonic data into the navigation stack's obstacle layer
- [ ] **Hardware Watchdog** — Add `timeout` to the lock config so a silent Arduino triggers a stop automatically
- [ ] **ROS Diagnostics** — Publish diagnostic messages to monitor per-sensor health in real time

---

## License

This repository is intended for educational, research, and portfolio purposes.
