# PlaDyPos hardware notes

Firmware, calibration tools and interface details of the PlaDyPos USV (see the [README](../README.md) for running the package).

## 1. Firmware of the Arduino and the IMU (Ubuntu Server 24.04)

Both the onboard **Arduino Micro** (actuators/safety watchdog) and the **SparkFun 9DoF Razor IMU M0** (attitude and telemetry sensor) are programmed via command-line using `arduino-cli`.

### 1.1 Install Arduino CLI
Download and install the official binary to your system PATH:
```bash
curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | sh
sudo mv bin/arduino-cli /usr/local/bin/
arduino-cli version
```

Ensure your user has read/write permissions for USB serial devices:
```bash
sudo usermod -a -G dialout $USER
# Log out and log back in, or run: newgrp dialout
```

### 1.2 Configure Board Indexes & Cores
Configure the package manager to support both AVR (Arduino Micro) and SAMD (SparkFun Razor M0):
```bash
# Add SparkFun package index URL
arduino-cli config add board_manager.additional_urls https://raw.githubusercontent.com/sparkfun/Arduino_Boards/master/IDE_Board_Manager/package_sparkfun_index.json

# Update board indexes
arduino-cli core update-index

# Install AVR core (for Arduino Micro)
arduino-cli core install arduino:avr

# Install SparkFun SAMD core (for SparkFun 9DoF Razor IMU M0)
arduino-cli core install SparkFun:samd
```

### 1.3 Compile and Upload Arduino Micro Firmware (`usv_bridge`)
The Arduino Micro sketch manages DC-DC regulation, thruster PWM signals, motor telemetry, and the watchdog safety loop.

From the root of your workspace:
```bash
# Compile the sketch
arduino-cli compile --fqbn arduino:avr:micro src/pladypos/arduino/usv_bridge/

# Upload the sketch (verify the port, e.g., /dev/ttyACM0 or /dev/ttyACM1)
arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:micro src/pladypos/arduino/usv_bridge/
```

### 1.4 Compile and Upload SparkFun 9DoF Razor IMU M0 Firmware
The IMU runs the official open-source SparkFun Razor M0 default firmware. It can be cloned temporarily to compile and flash:

1. **Install required libraries:**
```bash
arduino-cli lib install "SparkFun MPU9250-DMP"
arduino-cli lib install "FlashStorage"
```

2. **Clone the official repository to a temporary directory:**
```bash
git clone https://github.com/sparkfun/9DOF_Razor_IMU.git /tmp/9DOF_Razor_IMU
```

3. **Compile the sketch:**
```bash
arduino-cli compile --fqbn SparkFun:samd:samd21_9dof /tmp/9DOF_Razor_IMU/Firmware/_9DoF_Razor_M0_Firmware/
```

4. **Upload the sketch to the IMU:**
```bash
# Verify the serial port (e.g., /dev/ttyACM0 or /dev/ttyACM1)
arduino-cli upload -p /dev/ttyACM0 --fqbn SparkFun:samd:samd21_9dof /tmp/9DOF_Razor_IMU/Firmware/_9DoF_Razor_M0_Firmware/
```
> *Tip: If the serial port is not detected or upload fails, quickly double-press the physical reset button on the Razor IMU M0 board to force it into bootloader mode (the onboard blue/green LED will pulse slowly).*

5. **Clean up temporary files:**
```bash
rm -rf /tmp/9DOF_Razor_IMU
```

## 2. Diagnostic and calibration tools

### 2.1 IMU RViz2 Real-Time Visualization
The onboard launch file (`core.launch.py`) automatically broadcasts the zero-referenced TF transform (`odom -> imu_link`) out of the box:
1. Run the USV launch on the boat:
   ```bash
   ros2 launch pladypos core.launch.py
   ```
2. Open `rviz2` on your GCS:
   ```bash
   rviz2
   ```
3. Set the **Fixed Frame** to `odom`, and add a **TF** or **Axes** display (Reference Frame: `imu_link`). You will see the vehicle's attitude rotating smoothly in real time.

### 2.2 Magnetometer Hard-Iron Calibration
If the magnetic environment changes or the sensor is remounted, run the 40-second calibration routine while drawing figure-8 patterns in the air:
```bash
python3 src/pladypos/src/python_nodes/extras/calibrate_mag.py --port /dev/ttyACM0 --seconds 40
```
This will compute the new hard-iron offsets (`mag_offset_x`, `mag_offset_y`, `mag_offset_z`) to update in `driver_imu.py`.

### 2.3 IMU Physical Axis Verification
To verify the physical orientation and gravitational reading on each axis:
```bash
python3 src/pladypos/src/python_nodes/extras/check_axes.py --port /dev/ttyACM0
```

## 3. Vehicle

* **Dimensions:** 756 x 756 x 280 mm
* **Weight:** 25.0 kg
* **Payload:** 5.0 kg + water displacement
* **Maneuverability:** 4 thrusters in an X-configuration enable omnidirectional motion and dynamic positioning (DP) at arbitrary orientations.
* **Development Context:** The physical platform was designed by LABUST (see [PlaDyFleet Website](https://pladyfleet.fer.hr/pladyfleet/pladypos)). This ROS 2 package update was developed by the German Research Center for Artificial Intelligence (DFKI).

## 4. Thruster order and radio channels

The USV outputs its current thruster efforts on the ROS 2 topic `motor_feedback` (type `std_msgs/Float32MultiArray`) at **30 Hz**. The values represent normalized thruster forces ranging from `-1.0` (maximum reverse thrust) to `1.0` (maximum forward thrust).

The vector contains exactly 4 elements mapped in the following order:

| Index | Physical Location | Abbreviation | Associated Arduino Pin / Output | Description |
| :---: | :---: | :---: | :---: | --- |
| **0** | Front Right | `FR` | Pin `A0` (Thruster 1) | Normalized force of the front-right thruster |
| **1** | Front Left | `FL` | Pin `A1` (Thruster 2) | Normalized force of the front-left thruster |
| **2** | Back Right | `BR` | Pin `A2` (Thruster 3) | Normalized force of the back-right thruster |
| **3** | Back Left | `BL` | Pin `A3` (Thruster 4) | Normalized force of the back-left thruster |

### Radio Control (Spektrum DSMX) Channels
When using manual Spektrum RC control (Channel 4 is set to `1705`), the channel mappings decoded by the bridge are:
* **Channel 1 (surge / $u$):** Advance motion. Range `342` (backward) to `1702` (forward). Center is `1023`.
* **Channel 2 (sway / $v$):** Lateral motion. Range `343` (right) to `1702` (left). Center is `1023`.
* **Channel 3 (yaw / $r$):** Clockwise/counter-clockwise rotation. Range `343` (clockwise) to `1702` (counter-clockwise). Center is `1023`.
* **Channel 4:** Control Mode Switch:
  * `1705` (High): **Radio Control Mode** (takes priority).
  * `343` (Low): **PC / ROS 2 Joystick Mode** (default fallback when radio signal is off).
