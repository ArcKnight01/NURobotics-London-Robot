<h1 align="center">NURobotics-London-Robot</h1>

<p align="center">
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3-3776AB" alt="Python 3" /></a>
  <a href="https://www.raspberrypi.com/software/"><img src="https://img.shields.io/badge/Raspberry%20Pi%20OS-32--bit-C51A4A" alt="Raspberry Pi OS 32-bit" /></a>
  <a href="#license"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT License" /></a>
</p>

**Key Dependencies:** [NumPy](https://numpy.org/), [OpenCV](https://opencv.org/), [gpiozero](https://gpiozero.readthedocs.io/), [Adafruit CircuitPython BNO055](https://github.com/adafruit/Adafruit_CircuitPython_BNO055), [apriltag](https://pypi.org/project/apriltag/)

**Documentation:** [technical document](https://docs.google.com/document/d/1x95HRRY2IjaurOZZFUa4TBfEYou3pGcw90neMIvEJIw/edit?usp=sharing) · [project page](https://www.aidanrc.com/unibots-uk-2023)

Raspberry Pi 4B robot software for the Northeastern University – London Robotics Team's entry to UniBots UK 2023: drive, sonar avoidance, IMU fusion and onboard vision.

## Table of Contents

- [Description](#description)
- [Hardware Architecture](#hardware-architecture)
- [Wiring](#wiring)
- [Hardware Setup](#hardware-setup)
- [Software Architecture](#software-architecture)
- [Dependencies](#dependencies)
- [Installation](#installation)
- [Usage](#usage)
- [Authors and Contributors](#authors-and-contributors)
- [Acknowledgements](#acknowledgements)
- [License](#license)

## Description

This repository contains the hardware and software stack for the robot developed by the Northeastern University – London Robotics Team for the UniBots UK 2023 inter-collegiate robotics competition. The design uses a Raspberry Pi 4B controller and Python modules that are orchestrated by `AutonomousController.py` to coordinate drive motors, servos, ultrasonic sensors, the RGB status indicator, the camera gimbal, the ADCS (IMU fusion) stack, and onboard vision processing.
For additional project documentation, media, and competition results, see: [https://www.aidanrc.com/unibots-uk-2023](https://www.aidanrc.com/unibots-uk-2023)
The technical document for this project is contained [here](https://docs.google.com/document/d/1x95HRRY2IjaurOZZFUa4TBfEYou3pGcw90neMIvEJIw/edit?usp=sharing).

## Hardware Architecture  
| Component                | Description                                  | Interface       |
|--------------------------|----------------------------------------------|-----------------|
| Raspberry Pi 4B          | Main compute and control board               | USB / GPIO      |
| Motor drivers            | Dual‐motor and servo control drivers         | PWM / GPIO      |
| Ultrasonic Sonar (L) | Obstacle detection (left direction)       | GPIO (Trig/Echo)|
| Ultrasonic Sonar (R)  | Obstacle detection (right direction)          | GPIO (Trig/Echo)|
| BNO055 IMU               | Orientation and motion sensing (yaw/pitch/roll)| I²C           |
| Camera Module            | Front-facing vision for image processing     | CSI             |
| Chassis & Wheels         | Mobile drive base                            | —               |

## Wiring

### Pinout Summary

| Peripheral                | BCM Pin(s) (BCM numbering)              | Notes |
|---------------------------|-----------------------------------------|-------|
| Drive motor 1             | IN1 → 14 · IN2 → 15 · PWM/EN → 18       | Configured via `motor1_pins` |
| Drive motor 2             | IN1 → 8 · IN2 → 7 · PWM/EN → 12         | Configured via `motor2_pins` |
| Drive motor 3             | IN1 → 6 · IN2 → 5 · PWM/EN → 13         | Configured via `motor3_pins` |
| Drive motor 4             | IN1 → 20 · IN2 → 26 · PWM/EN → 19       | Configured via `motor4_pins` |
| Optional motor 5 / intake | IN1 → 9 · IN2 → 11 · PWM/EN → 10        | Disabled by default (`motor5_pins`) |
| Optional motor 6 / intake | IN1 → 27 · IN2 → 17 · PWM/EN → 22       | Disabled by default (`motor6_pins`) |
| Left HC-SR04 sonar        | Echo → 0 · Trigger → 1                  | Set with `distance_sensor_left_pin` |
| Right HC-SR04 sonar       | Echo → 21 · Trigger → 16                | Set with `distance_sensor_right_pin` |
| Camera pan servo          | Signal → 10                             | `top_servo_pin` argument |
| Camera tilt servo         | Signal → 9                              | `bottom_servo_pin` argument |
| RGB LED (common anode/cathode) | Red → 23 · Green → 24 · Blue → 25  | Configured via `rgb_pins` |
| User start button         | Signal → 4                              | Provided through `button_pin` |
| Buzzer                    | Signal → 11                             | Controlled through `buzzer_pin` |
| BNO055 IMU (I²C)          | SDA → 2 · SCL → 3                       | Uses Raspberry Pi I²C bus |
| Camera                    | CSI connector                           | Raspberry Pi camera interface |

Pins can be reconfigured in software by supplying alternative values to the constructor arguments of `AutonomousController` (for example `motor*_pins`, `distance_sensor_*_pin`, `rgb_pins`, `button_pin`, `*_servo_pin`, or `buzzer_pin`). 

## Hardware Setup

### 1. Prepare the Raspberry Pi  
- Flash the Raspberry Pi OS (32-bit) onto the SD card.  
- Enable SSH, I2C, and camera via `raspi-config`.
- To connect to the pi:
```bash
ssh pi@robotpi.local
fish
```

### 2. Wire the Hardware

Follow the pinout summary above to connect sensors, motors, IMU and camera. A wiring diagram is contained in the technical document.
Ensure power supply is stable (typically 5 V logic + 12 V drive) and all grounds are common.

### 3. Calibrate Sensors

Run the IMU calibration routine within [`ADCS_System.py`](./ADCS_System.py) and record fresh offsets before each event.

Verify sonar readings in a safe environment.

## Software Architecture
- **Operating System:** Raspberry Pi OS (32-bit)
- **Language:** Python 3.x
- **Key Libraries:** `numpy`, `opencv-python`, `RPi.GPIO`, `smbus2`, `adafruit-circuitpython-bno055`, `gpiozero`
- **Runtime Orchestration:** `AutonomousController.py` instantiates and coordinates all subsystems, runs the timed competition routine, and exposes helper methods for motion, perception, and telemetry logging.
- **Subsystem Modules:**
  - [`DCMotors.py`](./DCMotors.py) — wraps `gpiozero.Motor` objects into individually addressable drive motors and a `DriveMotors` helper that provides tank steering and stop routines.
  - [`Sonar.py`](./Sonar.py) — manages HC-SR04 ultrasonic sensors for left/right obstacle ranging and avoidance checks.
  - [`Servo_Motors.py`](./Servo_Motors.py) — provides a light abstraction over `gpiozero.Servo` with degree-based positioning and reset helpers.
  - [`RGB_Indicator.py`](./RGB_Indicator.py) — controls the tri-colour status LED to signal robot state or errors.
  - [`CameraMount.py`](./CameraMount.py) — couples two `ServoMotor` instances to aim the camera, including a sweep (`revolve`) routine for scanning.
  - [`ADCS_System.py`](./ADCS_System.py) — configures the BNO055 IMU, handles calibration, fuses acceleration/gyro/magnetometer readings, and logs telemetry to CSV for post-run analysis.
  - [`Image_Processor.py`](./Image_Processor.py) — captures frames from the PiCamera, performs buoy detection, triggers feedback via the buzzer, and logs frames for review.
  - [`Camera_Util.py`](./Camera_Util.py) — vision utility functions (AprilTag detection, buoy colour filtering, geometric helpers) consumed by the image processor.

### Data Flow

```mermaid
%%{init: {'flowchart': {'curve': 'step'}}}%%
flowchart LR
    IMU["BNO055 IMU"] -->|I2C| ADCS["ADCS_System.py"]
    SONAR["HC-SR04 sonars (L/R)"] -->|"GPIO Trig/Echo"| SONPY["Sonar.py"]
    CAM["Pi Camera"] -->|CSI| IMG["Image_Processor.py<br/>(Camera_Util.py)"]
    BTN["Start button"] -->|GPIO| CTRL["AutonomousController.py"]
    ADCS -->|"heading & telemetry"| CTRL
    SONPY -->|"left/right ranges"| CTRL
    IMG -->|"detections"| CTRL
    CTRL -->|"tank steering"| DRIVE["DCMotors.py"]
    CTRL -->|"pan & tilt"| MOUNT["CameraMount.py<br/>(Servo_Motors.py)"]
    CTRL -->|"state colour"| RGB["RGB_Indicator.py"]
    ADCS -->|CSV| LOG["csv-data/"]
```

### Control Loop (Pseudocode)

```text
initialize AutonomousController

while robot_active:
    update ADCS, sonar, and image processing modules
    derive motion plan from current mission phase
    command drive motors and camera mount
    log telemetry
```

### File Structure

<details>
<summary>Show file structure</summary>

```text
NURobotics-London-UniBots-Robot/
├── Archived/
├── Frames/
├── Tests/
│   ├── gpio_indiv_motor_test.py
│   ├── gpio_led_test.py
│   └── image_test.py
├── csv-data/
├── fiducial_tests/
├── images/
├── ADCS_System.py
├── ADCS_Util.py
├── AutonomousController.py
├── CameraMount.py
├── Camera_Util.py
├── DCMotors.py
├── DualSonarSystem.py
├── Image_Processor.py
├── Power.py
├── RGB_Indicator.py
├── Robot.py
├── RobotClock.py
├── Sensor.py
├── Servo_Motors.py
├── SetPins.py
├── Sonar.py
├── imu_data.csv
├── imu_data1.csv
└── README.md
```

</details>

## Dependencies

- [NumPy](https://numpy.org/), [OpenCV](https://opencv.org/), [gpiozero](https://gpiozero.readthedocs.io/), [smbus2](https://pypi.org/project/smbus2/), [Adafruit CircuitPython BNO055](https://github.com/adafruit/Adafruit_CircuitPython_BNO055), [apriltag](https://pypi.org/project/apriltag/), `picamera`, `pyserial`, `colorzero`, `psutil`, `matplotlib`, `simpleaudio`
- System: Raspberry Pi OS (32-bit), `pigpio` daemon, `RPi.GPIO`

## Installation

### 1. Clone the Repository
```bash
git clone https://github.com/ArcKnight01/NURobotics-London-Robot.git
cd NURobotics-London-Robot
```

### 2. Install System Packages
```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y python3-pip python3-rpi.gpio python3-opencv python3-picamera \
    python3-matplotlib python3-psutil python3-numpy pigpio
```

### 3. Install Python Dependencies
The autonomous controller, image processor, and camera utilities require the following Python packages:

- `numpy`
- `opencv-python`
- `adafruit-circuitpython-bno055`
- `gpiozero` (including TonalBuzzer support)
- `smbus2`
- `pyserial`
- `colorzero`
- `psutil`
- `picamera`
- `apriltag`
- `matplotlib`
- `simpleaudio`

Install the following with `pip`:

```bash
pip3 install numpy opencv-python adafruit-circuitpython-bno055 gpiozero smbus2 pyserial \
    colorzero psutil picamera apriltag matplotlib simpleaudio
```

We should have used a .env in our project, in the future, we would want to use a .env for pip installs.

### 4. Additional Setup Notes
- Enable the Pi camera interface and I2C using `sudo raspi-config` (or the non-interactive `raspi-config nonint` commands) before running the software.
- Start the `pigpiod` daemon so `gpiozero` can provide hardware PWM for servos and the TonalBuzzer:
  ```bash
  sudo systemctl enable --now pigpiod
  ```
- If AprilTag detection is required on development machines without camera hardware, ensure the `apriltag` Python wheel is installed and OpenCV can access images from the `Frames/` directory.

## Usage

### `AutonomousController.py` — run the system

```bash
python3 AutonomousController.py     # Runs the autonomous controller loop
```

The `AutonomousController.py` entry point enables an automatic start mode (`automatic_start=True`) that bypasses the physical
start button for bench testing, drives a predefined sequence via `driveForTime`, and continuously logs timing/power status.
Toggle ultrasound avoidance by setting `autonomousController.ultrasound_enabled = True` (or calling
`autonomousController.switch_ultrasound_enable()`), and gate motor motion via the `motor_enable` flag in the `__main__` loop.
Adjust logging chatter by editing the `verbose` flags used when instantiating `AutonomousController`, `ADCS`, and
`ImageProcessor` near the top of the script.

The script takes no command-line arguments. The `AutonomousController` constructor arguments are:

| Argument | Default | Description |
|---|---|---|
| `verbose` | `False` | Print controller status each loop |
| `motor1_pins` … `motor4_pins` | `(14,15,18)`, `(8,7,12)`, `(6,5,13)`, `(20,26,19)` | Drive motor (IN1, IN2, PWM/EN) pins |
| `motor5_pins`, `motor6_pins` | `(9,11,10)`, `(27,17,22)` | Optional intake motor pins |
| `rgb_pins` | `(23,24,25)` | RGB LED (red, green, blue) pins |
| `button_pin` | `4` | Start button pin |
| `distance_sensor_left_pin` | `(0,1)` | Left sonar (echo, trigger) pins |
| `distance_sensor_right_pin` | `(21,16)` | Right sonar (echo, trigger) pins |
| `top_servo_pin` | `10` | Camera pan servo pin |
| `bottom_servo_pin` | `9` | Camera tilt servo pin |
| `buzzer_pin` | `11` | Buzzer pin |

## Authors and Contributors

- Northeastern University – London Robotics Team

## Acknowledgements

Thank you to the Northeastern London Robotics Team, competition organizers of UniBots UK, and open-source libraries and communities that support robotics development.

## License

This project is released under the MIT License. See the LICENSE file for full details.
