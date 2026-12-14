# ESP32 micro-ROS Peripheral Firmware

Offloads deterministic hardware I/O from the Raspberry Pi 4B companion computer:
- **Status RGB LEDs** (GPIO 25/26/27) synced to `/mission_state_str`
- **Hardware Watchdog Buzzer** (GPIO 14) triggers if Raspberry Pi heartbeat stops for `> 2.0 s`
- **Payload Servo** (GPIO 13 PWM) controlled via `/esp32/payload_cmd` (`std_msgs/Int32`, `0..180` deg)
- **Heartbeat** published on `/esp32/heartbeat` (`std_msgs/Bool`)

## Run Agent on Raspberry Pi 4B
```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
```
