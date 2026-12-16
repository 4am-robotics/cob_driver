# cob_sick_s300
This package implements a driver for the Sick S300 Safety laser scanners.
It provides an implementation for both, the old (1.40) and the new (2.10) protocol.
Thus, the old Sick S300 Professional CMS as well as the new Sick S300 Expert are supported.

However, it does not cover the full functionality of the protocol:
- It only handles distance measurements properly
- It only handles no or only one configured measurement range field properly
- It does not handle I/O-data or reflector data
(though it reads the reflector marker field in the distance measurements)

See http://wiki.ros.org/cob_sick_s300 for more details.

## S300 Configuration
Here are a few notes about how to best configure the S300:
- Configure the RS422 output to 500kBaud (otherwise, the scanner only provides a lower frequency)
- Configure the scanner to Continuous Data Output
- Send data via one telegram
- Only configure distances, no I/O or reflector data (otherwise, the scanner only provides a lower frequency).
- Configuration of the measurement ranges
    - For protocol 1.40: only configure one measurement range field with the full range (-45° to 225°) with all values.
    - For protocol 2.10: do not configure a measurement range field
      (otherwise, the scanner only provides a lower frequency).
- If you want to only use certain measurement ranges, do this on the ROS side using e.g. the `cob_scan_filter`
located in this package as well.

## ROS API

The cob_sick_s300 package provides two
configurable nodes for operating with the scanners.

### cob_sick_s300

The `cob_sick_s300` node takes in
[sensor_msgs/msg/LaserScan](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/LaserScan.html)
messages and send this directly to the hardware.

#### Published Topics

- `scan`
  ([sensor_msgs/msg/LaserScan](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/LaserScan.html)):
  Publishes the single scan from a planar laser range-finder.
- `scan_standby`
  ([std_msgs/msg/Bool](https://docs.ros.org/en/rolling/p/std_msgs/msg/Bool.html)):
  Whether this scanner is in standby mode.
- `/diagnostics`
  ([diagnostic_msgs/msg/DiagnosticArray](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticArray.html)):
  Publishes ROS diagnostics for this driver.

#### Parameters

- `port` (`string`, default: `"/dev/ttyUSB0"`): Device address of can
  module, e.g. /dev/ttyScan1\...
- `baud` (`int`, default: `500000`): Baudrate: for most setups 500000
- `scan_duration` (`int`, default: `0.025`): How long one actual scan
  takes (without the internal calibration procedure)
- `scan_cycle_time` (`int`, default: `0.040`): How long the one turn of
  the scan takes (usually 0.040 seconds)
- `inverted` (`boolean`, default: `false`): Wether the scanner is
  mounted upside down or not. NOTE: this flag turns the output of the
  scanner, so you don't need to turn the frame upside down.
- `scan_id` (`int`, default: `7`): Scan_id for Guest/Host-Setups. ID for
  Guest is 8, for Host 7, for regular setups always 7.
- `frame_id` (`string`, default: `"/base_laser_link"`): name of the link
  of the scanner in the robot_description
- `publish_frequency` (`int`, default: `12`): Frequency \[Hz\] of the
  published scan

### cob_scan_filter

The `cob_scan_filter` node takes
[sensor_msgs/msg/LaserScan](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/LaserScan.html)
messages and sends a filtered copy of it to the hardware.

#### Subscribed Topics

- `scan_in`
  ([sensor_msgs/msg/LaserScan](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/LaserScan.html)):
  Receives the scan message.

#### Published Topics

- `scan_out`
  ([sensor_msgs/msg/LaserScan](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/LaserScan.html)):
  Publishes the filtered scan message.

#### Parameters

- `scan_intervals` (`list of scan intervals`, default: `Required`):
  these intervals are included to the scan

## Usage/Examples

This package is not intended to be used directly, but with the
corresponding launch and yaml files from e.g.
[cob_bringup](https://index.ros.org/p/cob_bringup) in the
[cob_robots](https://index.ros.org/p/cob_robots) stack. For starting
use: 

```
roslaunch cob_bringup laser_front.launch
roslaunch cob_bringup laser_rear.launch
```

 For including in your overall launch file
use 

```
<include file="$(find cob_bringup)/components/laser_front.launch" />
<include file="$(find cob_bringup)/components/laser_rear.launch" />
```

 All hardware configuration is done in the
[cob_hardware_config](https://index.ros.org/p/cob_hardware_config)
package. A sample parameter file in
"cob_hardware_config/cob3-3/config/laser_front.yaml" could look like
this 

```
port: /dev/ttyScan1
baud: 500000
scan_duration: 0.025 #no info about that in SICK-docu, but 0.025 is believable and looks good in rviz
scan_cycle_time: 0.040 #SICK-docu says S300 scans every 40ms
inverted: true
scan_id: 7
frame_id: /base_laser_front_link
scan_intervals: [[-1.3526, 1.361357]] #[rad] these intervals are included to the scan
```
