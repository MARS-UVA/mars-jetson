# AprilTag observation gate

The startup launch runs `AprilTagGate` between the blue and orange detectors
and RTAB-Map. To verify it in Gazebo or on a stationary robot, start the
[camera and mapping stack](../startup/README.md) and source
`setup_terminal.sh` in each terminal.

Watch the gated camera frame in one terminal.

```bash
ros2 topic echo /detections --field header.frame_id
```

With a tag visible, request observations in another terminal.

```bash
ros2 topic pub --once /apriltag_gate/open std_msgs/msg/Float32 '{data: 5.0}'
```

Show the tag to each camera in turn. Expect the corresponding frame IDs
while the gate is active and silence when closed. To troubleshoot, inspect
`ros2 topic echo /apriltag/detections` for nonempty detection arrays.

## How requests work

The startup trigger starts batches during the requested window. **An active
batch can wait indefinitely** if tags disappear. The window expiring prevents
new requests and leaves the current one running until the batch fills.

Each `/AprilTagGate` request (`robot_perception_interfaces/srv/AprilTagGate`)
forwards `send_detections` nonempty arrays (default 100) from either camera.
Input `/apriltag/detections` and output `/detections` both use
`apriltag_msgs/msg/AprilTagDetectionArray`. The gate preserves each message's
frame and timestamp. Separate rclpy callback groups let the subscription
run while the service waits and returns the observation details.

Run the callback tests in the built Jazzy workspace without hardware.

```bash
source setup_terminal.sh
python3 -m pytest -q src/robot_perception/test/test_apriltag_gate.py
```
