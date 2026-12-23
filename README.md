# RP2350 Steering

C++ ROS 2 Jazzy bridge for the `damvi_ws` SRX vehicle. The node follows the VESC-bound `commands/servo/position` topic (`std_msgs/msg/Float64`) and forwards PWM pulse widths over USB CDC to an RP2350-Zero.

The B200 endpoints measured with the linkage disconnected are `750–2250 µs` in [steering.yaml](config/steering.yaml). The bridge applies the `servo_min` and `servo_max` limits from the vehicle's `vesc.yaml`, so the default `red_damvi` limits of `0.15` and `0.85` yield `975–2025 µs`. The VESC Ackermann converter applies steering gain and offset upstream.

Install this package in the same workspace as `f1tenth_stack` and run `rosdep install --from-paths src --ignore-src -y` before building. Launch the bridge independently with `ros2 launch rp2350_steering steering.launch.py` or use `ros2 launch damvi bringup_launch.py` in the `srx` workspace. The bridge automatically selects a single Pico USB CDC port and checks the steering firmware identity before forwarding commands. If multiple Pico devices are connected, use `serial_port:=/dev/serial/by-id/<device>` for the standalone launch or `rp2350_steering_port:=/dev/serial/by-id/<device>` for DAMVI bringup.

[SRX workspace and RP2350 firmware](https://github.com/rcv-formula/damvi_ws/tree/srx)
