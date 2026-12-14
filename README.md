# Navigation with Nav2

Give Nav2 a goal on the map and it plans a path, updates its view of nearby
obstacles and produces velocity commands. This headless Jazzy module relies
on external mapping, odometry and sensors.

## Before sending a goal

Check that `/map`, `/scan` and `/odom` are updating in a common ROS domain.
The transform chain must connect `map → odom → base_link` and the scanner.
Build from the Open-PiRobot root without starting hardware.

```bash
./Open-PiRobot.sh build nav
./Open-PiRobot.sh check nav
```

The second command checks the host for STM32 and LiDAR. It cannot verify
localisation or the controller. Use the [isolated validation procedure](docs/reference.md#validation)
to exercise planning and cancellation before driving.

## Know which profile is active

| Profile | Velocity path |
| --- | --- |
| [Standalone](config/navigation.yaml) | Nav2 emits `TwistStamped` on `/cmd_vel` with the mux disabled |
| [Open-PiRobot hardware](https://github.com/EmDonato/Open-PiRobot/blob/main/config/navigation.yaml) | Nav2 emits `Twist` on `/cmd_vel/navigation`. The mux combines it with stamped joystick input and publishes `TwistStamped` on `/cmd_vel` |

The manager mounts the hardware profile via `PIROBOT_NAV_CONFIG`. When the
laser mapping stack is ready, select `nav teleoperation` together for manual
override. Monitor `/cmd_vel/selected_source` to see who controls the output.
Releasing the joystick enable button can return control to an active navigation
goal. Cancel the goal when you want autonomous navigation to end.

[Technical reference](docs/reference.md) · [Open-PiRobot](https://github.com/EmDonato/Open-PiRobot) · [System architecture](https://github.com/EmDonato/Open-PiRobot/blob/main/docs/architecture.md)
