# tracking_drone

**Work in progress.** A quadcopter that follows a person using its own camera, built on ROS 2 Humble, PX4 and Gazebo. Everything so far runs in simulation.

![The drone following a walking person in simulation](docs/demo.gif)

*Gazebo simulation at 2× speed. Top left: the drone's own camera, with the detected person boxed in green.*

## How it works

1. A YOLO11n detector finds the person in each camera frame.
2. The bottom of the detection box (the feet) is projected onto the ground, using the camera pose at that frame's timestamp. A Kalman filter smooths the result into a position and velocity.
3. A mission node keeps the drone about 4 m from the person and facing them, and sends setpoints to PX4 in offboard mode.

## Status

- **Works:** following one visible person on flat ground. The drone holds about 4.2–4.7 m while the person walks and stops, and it never lost the person in the test runs.
- **Next:** less lag (about 1.5 s now), losing and re-finding the person, and keeping the right person when someone else crosses.

Everything runs in the Docker image defined in `Dockerfile` (`docker/run.sh` starts it). Setup notes will follow.


### Starting PX4

Inside the container:

    cd /home/bawars/PX4-Autopilot
    PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=tracking make px4_sitl gz_x500_depth

On the first start in a new container, type these at `pxh>`, then restart PX4 so they take effect:

    param set NAV_DLL_ACT 0
    param set UXRCE_DDS_SYNCT 0
    param set SENS_MAG_AUTOCAL 0

`SENS_MAG_AUTOCAL 0` stops PX4 from saving a learned magnetometer offset when it disarms. A saved offset survives restarts in the same container and adds heading error.
