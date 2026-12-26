# Engineering notes

What went wrong on the real robot, and what fixed it.

## Two frames facing opposite ways

The arm is mounted on the back of the Kobuki, but it is the front of our robot. `base_link` is therefore turned by 180° from the native Kobuki frame. A static transform publishes it, and `nav2_kobuki_bridge.py` flips the sign of the speeds sent by Nav2. The docking scripts talk to the base directly, so for them "towards the arm" is a negative `linear.x`.

## Ghost obstacles in doorways

The robot kept stopping in the door of the first lab, although there was room to pass. The LiDAR sees the open door leaf at a grazing angle, 5 to 25 cm away, and returns points that are not there. Ignoring everything closer than 30 cm (`obstacle_min_range: 0.30`) in both costmaps cleared the way.

## A robot that changes size

The tray is about 35 cm wide and sits in front of the robot. With the empty-robot footprint, Nav2 planned paths that brought the tray against the door frame. The mission runner now changes the footprint of both costmaps after each pick-up and restores it after each drop-off.

The path follower then refused to cross the door at all: it projects the larger footprint along the path and sees a collision. Its check is switched off while a tray is carried. This is a compromise, listed in the limits of the README.

Two other settings helped the robot stay in the middle of the opening: a lower `cost_scaling_factor` in the global costmap, and a shorter look-ahead distance so that it stops cutting corners.

## Small commands do nothing

At low speed the base performs only 10 to 50 % of what it is asked. Turning on the spot at 0.25 rad/s produced no movement at all. Algorithms written for an ideal base, such as the official charger docking, then stall. We measured the real response and inverted it: the program asks for the speed it wants, and a table gives the command to send.

## Which heading to trust

The heading in `/odom` comes from the gyroscope and froze from time to time during turns. During docking, the heading is computed from the wheel encoders instead. The camera corrects it, but only when the robot is close to the axis of the marker and not turning quickly.

## The camera is late

Between the photo and the position it gives, about 0.18 s go by. At 10 cm/s that is almost 2 cm. The docking script remembers where the robot was when the picture was taken and applies the correction to that moment.

## Chasing millimetres makes things worse

The first versions kept adjusting until the error was under 8 mm. The robot went back and forth, because a correction of a few millimetres is less precise than the error it tries to remove. Wider thresholds gave a better result in less time.

## The side of the charger matters

Docking works from the centre and from one side, and often failed from the other. The staging point is therefore shifted by 12 cm towards the good side (`--charge-lat`). If the robot touches the charger without charging, it swings gently from side to side, and can back up and try again.

## Losing the marker

With Nav2, the LiDAR and the camera all running on the Raspberry Pi, marker detection sometimes drops out for more than 0.4 s. The robot now carries on from its wheels for up to 1.5 s. A hard stop remains at 22 cm from the wall, whatever the camera says.
