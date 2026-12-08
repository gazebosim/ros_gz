# Bridge communication between ROS and Gazebo

This package provides a network bridge which enables the exchange of messages
between ROS and Gazebo Transport.

The following message types can be bridged for topics:

| ROS type                                       | Gazebo Transport Type               |
| ---------------------------------------------- | :------------------------------:    |
| actuator_msgs/msg/Actuators                    | gz.msgs.Actuators                   |
| builtin_interfaces/msg/Time                    | gz.msgs.Time                        |
| geometry_msgs/msg/Point                        | gz.msgs.Vector3d                    |
| geometry_msgs/msg/Pose                         | gz.msgs.Pose                        |
| geometry_msgs/msg/PoseArray                    | gz.msgs.Pose_V                      |
| geometry_msgs/msg/PoseStamped                  | gz.msgs.Pose                        |
| geometry_msgs/msg/PoseWithCovariance           | gz.msgs.PoseWithCovariance          |
| geometry_msgs/msg/PoseWithCovarianceStamped    | gz.msgs.PoseWithCovariance          |
| geometry_msgs/msg/Quaternion                   | gz.msgs.Quaternion                  |
| geometry_msgs/msg/Transform                    | gz.msgs.Pose                        |
| geometry_msgs/msg/TransformStamped             | gz.msgs.Pose                        |
| geometry_msgs/msg/Twist                        | gz.msgs.Twist                       |
| geometry_msgs/msg/TwistStamped                 | gz.msgs.Twist                       |
| geometry_msgs/msg/TwistWithCovariance          | gz.msgs.TwistWithCovariance         |
| geometry_msgs/msg/TwistWithCovarianceStamped   | gz.msgs.TwistWithCovariance         |
| geometry_msgs/msg/Vector3                      | gz.msgs.Vector3d                    |
| geometry_msgs/msg/Wrench                       | gz.msgs.Wrench                      |
| geometry_msgs/msg/WrenchStamped                | gz.msgs.Wrench                      |
| gps_msgs/msg/GPSFix                            | gz.msgs.NavSat                      |
| marine_acoustic_msgs/msg/Dvl                   | gz.msgs.DVLVelocityTracking         |
| nav_msgs/msg/Odometry                          | gz.msgs.Odometry                    |
| nav_msgs/msg/Odometry                          | gz.msgs.OdometryWithCovariance      |
| rcl_interfaces/msg/ParameterValue              | gz.msgs.Any                         |
| ros_gz_interfaces/msg/AirSpeed                 | gz.msgs.AirSpeed                    |
| ros_gz_interfaces/msg/Altimeter                | gz.msgs.Altimeter                   |
| ros_gz_interfaces/msg/Contact                  | gz.msgs.Contact                     |
| ros_gz_interfaces/msg/Contacts                 | gz.msgs.Contacts                    |
| ros_gz_interfaces/msg/Dataframe                | gz.msgs.Dataframe                   |
| ros_gz_interfaces/msg/Entity                   | gz.msgs.Entity                      |
| ros_gz_interfaces/msg/EntityWrench             | gz.msgs.EntityWrench                |
| ros_gz_interfaces/msg/Float32Array             | gz.msgs.Float_V                     |
| ros_gz_interfaces/msg/GuiCamera                | gz.msgs.GUICamera                   |
| ros_gz_interfaces/msg/JointWrench              | gz.msgs.JointWrench                 |
| ros_gz_interfaces/msg/Light                    | gz.msgs.Light                       |
| ros_gz_interfaces/msg/LogicalCameraImage       | gz.msgs.LogicalCameraImage          |
| ros_gz_interfaces/msg/LogPlaybackStatistics    | gz.msgs.LogPlaybackStatistics       |
| ros_gz_interfaces/msg/MaterialColor            | gz.msgs.MaterialColor               |
| ros_gz_interfaces/msg/ParamVec                 | gz.msgs.Param                       |
| ros_gz_interfaces/msg/ParamVec                 | gz.msgs.Param_V                     |
| ros_gz_interfaces/msg/SensorNoise              | gz.msgs.SensorNoise                 |
| ros_gz_interfaces/msg/StringVec                | gz.msgs.StringMsg_V                 |
| ros_gz_interfaces/msg/TrackVisual              | gz.msgs.TrackVisual                 |
| ros_gz_interfaces/msg/VideoRecord              | gz.msgs.VideoRecord                 |
| ros_gz_interfaces/msg/WorldStatistics          | gz.msgs.WorldStatistics             |
| rosgraph_msgs/msg/Clock                        | gz.msgs.Clock                       |
| sensor_msgs/msg/BatteryState                   | gz.msgs.BatteryState                |
| sensor_msgs/msg/CameraInfo                     | gz.msgs.CameraInfo                  |
| sensor_msgs/msg/FluidPressure                  | gz.msgs.FluidPressure               |
| sensor_msgs/msg/Image                          | gz.msgs.Image                       |
| sensor_msgs/msg/Imu                            | gz.msgs.IMU                         |
| sensor_msgs/msg/JointState                     | gz.msgs.Model                       |
| sensor_msgs/msg/Joy                            | gz.msgs.Joy                         |
| sensor_msgs/msg/LaserScan                      | gz.msgs.LaserScan                   |
| sensor_msgs/msg/MagneticField                  | gz.msgs.Magnetometer                |
| sensor_msgs/msg/NavSatFix                      | gz.msgs.NavSat                      |
| sensor_msgs/msg/PointCloud2                    | gz.msgs.PointCloudPacked            |
| sensor_msgs/msg/Range                          | gz.msgs.LaserScan                   |
| std_msgs/msg/Bool                              | gz.msgs.Boolean                     |
| std_msgs/msg/ColorRGBA                         | gz.msgs.Color                       |
| std_msgs/msg/Empty                             | gz.msgs.Empty                       |
| std_msgs/msg/Float32                           | gz.msgs.Float                       |
| std_msgs/msg/Float64                           | gz.msgs.Double                      |
| std_msgs/msg/Header                            | gz.msgs.Header                      |
| std_msgs/msg/Int32                             | gz.msgs.Int32                       |
| std_msgs/msg/String                            | gz.msgs.StringMsg                   |
| std_msgs/msg/UInt32                            | gz.msgs.UInt32                      |
| tf2_msgs/msg/TFMessage                         | gz.msgs.Pose_V                      |
| trajectory_msgs/msg/JointTrajectory            | gz.msgs.JointTrajectory             |
| vision_msgs/msg/Detection2D                    | gz.msgs.AnnotatedAxisAligned2DBox   |
| vision_msgs/msg/Detection2DArray               | gz.msgs.AnnotatedAxisAligned2DBox_V |
| vision_msgs/msg/Detection3D                    | gz.msgs.AnnotatedOriented3DBox      |
| vision_msgs/msg/Detection3DArray               | gz.msgs.AnnotatedOriented3DBox_V    |

And the following for services:

| ROS type                             | Gazebo request             | Gazebo response       |
|--------------------------------------|:--------------------------:| --------------------- |
| ros_gz_interfaces/srv/ControlWorld   | gz.msgs.WorldControl       | gz.msgs.Boolean       |
| ros_gz_interfaces/srv/DeleteEntity   | gz.msgs.Entity             | gz.msgs.Boolean       |
| ros_gz_interfaces/srv/SpawnEntity    | gz.msgs.EntityFactory      | gz.msgs.Boolean       |
| ros_gz_interfaces/srv/SetEntityPose  | gz.msgs.Pose               | gz.msgs.Boolean       |

Run `ros2 run ros_gz_bridge parameter_bridge -h` for instructions.

**NOTE**: If during startup, gazebo detects that there is another publisher on `/clock`, it will only create the fully qualified `/world/<worldname>/clock topic`.
Gazebo would be the only `/clock` publisher, the sole source of clock information.

You should create an unidirectional `/clock` bridge:

```bash
ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock
```

An alternative set-up can be using the bridge with the `override_timestamps_with_wall_time` ros parameter set to `true` (default=`false`). In this set-up,
all header timestamps of the outgoing messages will be stamped with the wall time. This can be useful when the simulator has to communicate with an external system that requires wall times.

## Example 1a: Gazebo Transport talker and ROS 2 listener

Start the parameter bridge which will watch the specified topics.

```
# Shell A:
. ~/bridge_ws/install/setup.bash
ros2 run ros_gz_bridge parameter_bridge /chatter@std_msgs/msg/String@gz.msgs.StringMsg
```

Now we start the ROS listener.

```
# Shell B:
. /opt/ros/rolling/setup.bash
ros2 topic echo /chatter
```

Now we start the Gazebo Transport talker.

```
# Shell C:
gz topic -t /chatter -m gz.msgs.StringMsg -p 'data:"Hello"'
```

## Example 1b: ROS 2 talker and Gazebo Transport listener

Start the parameter bridge which will watch the specified topics.

```
# Shell A:
. ~/bridge_ws/install/setup.bash
ros2 run ros_gz_bridge parameter_bridge /chatter@std_msgs/msg/String@gz.msgs.StringMsg
```

Now we start the Gazebo Transport listener.

```
# Shell B:
gz topic -e -t /chatter
```

Now we start the ROS talker.

```
# Shell C:
. /opt/ros/rolling/setup.bash
ros2 topic pub /chatter std_msgs/msg/String "data: 'Hi'" --once
```

## Example 2: Run the bridge and exchange images

In this example, we're going to generate Gazebo Transport images using
Gazebo Sim, that will be converted into ROS images, and visualized with
`rqt_image_viewer`.

First we start Gazebo Sim (don't forget to hit play, or Gazebo Sim won't generate any images).

```
# Shell A:
gz sim sensors_demo.sdf
```

Let's see the topic where camera images are published.

```
# Shell B:
gz topic -l | grep image
/rgbd_camera/depth_image
/rgbd_camera/image
```

Then we start the parameter bridge with the previous topic.

```
# Shell B:
. ~/bridge_ws/install/setup.bash
ros2 run ros_gz_bridge parameter_bridge /rgbd_camera/image@sensor_msgs/msg/Image@gz.msgs.Image
```

Now we start the ROS GUI:

```
# Shell C:
. /opt/ros/rolling/setup.bash
ros2 run rqt_image_view rqt_image_view /rgbd_camera/image
```

You should see the current images in `rqt_image_view` which are coming from
Gazebo (published as Gazebo Msgs over Gazebo Transport).

The screenshot shows all the shell windows and their expected content
(it was taken using ROS 2 Galactic and Gazebo Fortress):

![Gazebo Transport images and ROS rqt](images/bridge_image_exchange.png)


### GZ to ROS frame_id override

The bridge has a parameter named `override_frame_id` that allows users to
override the `frame_id` of messages when bridging topics.

As an example, for sensors like cameras, it is commonly expected that ROS image
data are in a z-forward optical frame, see
[REP-0103](https://www.ros.org/reps/rep-0103.html).
When bridging GZ to ROS `Image` and `CameraInfo` topics, users
typically create a new optical frame with an x to z-forward transformation,
e.g. by using a static transform publisher. Users can then use the
`override_frame_id` parameter to override the `Image` or `CameraInfo` messages'
`frame_id` field to point to the optical frame.

```bash
. ~/bridge_ws/install/setup.bash
ros2 run ros_gz_bridge parameter_bridge /rgbd_camera/image@sensor_msgs/msg/Image@gz.msgs.Image --ros-args -p override_frame_id:=my_custom_optical_frame
```

## Example 3: Static bridge

In this example, we're going to run an executable that starts a bidirectional
bridge for a specific topic and message type. We'll use the `static_bridge`
executable that is installed with the bridge.

The example's code can be found under `ros_gz_bridge/src/static_bridge.cpp`.
In the code, it's possible to see how the bridge is hardcoded to bridge string
messages published on the `/chatter` topic.

Let's give it a try, starting with Gazebo -> ROS 2.

On terminal A, start the bridge:

`ros2 run ros_gz_bridge static_bridge`

On terminal B, we start a ROS 2 listener:

`ros2 topic echo /chatter std_msgs/msg/String`

And terminal C, publish an Gazebo message:

`gz topic -t /chatter -m gz.msgs.StringMsg -p 'data:"Hello"'`

At this point, you should see the ROS 2 listener echoing the message.

Now let's try the other way around, ROS 2 -> Gazebo.

On terminal D, start an Gazebo listener:

`gz topic -e -t /chatter`

And on terminal E, publish a ROS 2 message:

`ros2 topic pub /chatter std_msgs/msg/String 'data: "Hello"' -1`

You should see the Gazebo listener echoing the message.

## Example 4: Service bridge

It's possible to make ROS service requests into Gazebo. Let's try unpausing the simulation.

On terminal A, start the service bridge:

`ros2 run ros_gz_bridge parameter_bridge /world/shapes/control@ros_gz_interfaces/srv/ControlWorld`

On terminal B, start Gazebo, it will be paused by default:

`gz sim shapes.sdf`

On terminal C, make a ROS request to unpause simulation:

```
ros2 service call /world/<world_name>/control ros_gz_interfaces/srv/ControlWorld "{world_control: {pause: false}}"
```

## Example 5: Configuring the Bridge via YAML

When configuring many topics, it is easier to use a file-based configuration in a markup
language. In this case, the `ros_gz` bridge supports using a YAML file to configure the
various parameters.

The configuration file must be a YAML array of maps.
An example configuration for 5 bridges is below, showing the various ways that a
bridge may be specified:

```yaml
 # Set just topic name, applies to both
- topic_name: "chatter"
  ros_type_name: "std_msgs/msg/String"
  gz_type_name: "gz.msgs.StringMsg"

# Set just ROS topic name, applies to both
- ros_topic_name: "chatter_ros"
  ros_type_name: "std_msgs/msg/String"
  gz_type_name: "gz.msgs.StringMsg"

# Set just GZ topic name, applies to both
- gz_topic_name: "chatter_gz"
  ros_type_name: "std_msgs/msg/String"
  gz_type_name: "gz.msgs.StringMsg"

# Set each topic name explicitly
- ros_topic_name: "chatter_both_ros"
  gz_topic_name: "chatter_both_gz"
  ros_type_name: "std_msgs/msg/String"
  gz_type_name: "gz.msgs.StringMsg"

# Full set of configurations
- ros_topic_name: "ros_chatter"
  gz_topic_name: "gz_chatter"
  ros_type_name: "std_msgs/msg/String"
  gz_type_name: "gz.msgs.StringMsg"
  subscriber_queue: 5       # Default 10 if qos_profile is empty, otherwise not set by default
  publisher_queue: 6        # Default 10 if qos_profile is empty, otherwise not set by default
  lazy: true                # Default "false"
  direction: BIDIRECTIONAL  # Default "BIDIRECTIONAL" - Bridge both directions
                            # "GZ_TO_ROS" - Bridge Gz topic to ROS
                            # "ROS_TO_GZ" - Bridge ROS topic to Gz
  qos_profile: SENSOR_DATA  # Default is a default-constructed QoS with appropriate queue size
  frame_id: "map"           # Optional: Override the frame_id in the ROS message header
```

`subscriber_queue` and `publisher_queue` only apply to the ROS side of the
bridge. Gazebo Transport has no queue size setting, so they have no effect on
the Gazebo publisher or subscriber.

To run the bridge node with the above configuration:
```bash
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=$WORKSPACE/ros_gz/ros_gz_bridge/test/config/full.yaml
```

## Example 6: Configuring the Bridge via XML Launch file

Another way how many topics can be bridged easily is using the XML launch file tags.

Use tag `<ros_gz_bridge>` and add `<topic>` and `<service>` subelements, one for each bridged topic/service:

```XML
<launch>
  <arg name="world_name" default="empty" />
  <arg name="robot_name" default="robot" />
  <ros_gz_bridge bridge_name="clock_bridge">
    <topic ros_topic_name="/clock" gz_topic_name="/clock"
           ros_type_name="rosgraph_msgs/msg/Clock" gz_type_name="gz.msgs.Clock"
           lazy="False" direction="GZ_TO_ROS" qos_profile="CLOCK" />
  </ros_gz_bridge>
  <ros_gz_bridge bridge_name="test_bridge">
    <topic ros_topic_name="/camera/image" gz_topic_name="/world/$(var world_name)/model/$(var robot_name)/camera/sensor/image"
           ros_type_name="sensor_msgs/msg/Image" gz_type_name="gz.msgs.Image"
           lazy="True" direction="GZ_TO_ROS" frame_id="camera_optical_frame" />
    <service service_name="/world/$(var world_name)/control"
             ros_type_name="ros_gz_interfaces/srv/ControlWorld"
             gz_req_type_name="gz.msgs.WorldControl" gz_rep_type_name="gz.msgs.Boolean" />
  </ros_gz_bridge>
</launch>
```

This approach has the benefit over YAML config files that world and robot names can be easily parametrized
as shown in this example. YAML config does not support any substitutions.

You can even combine this approach and YAML config. Just add config file to `<ros_gz_bridge config_file="PATH/to/yaml">`.
Bridges from both the YAML file and the XML launch tags will be added.

## Example 7: Configuring the Bridge via Python Launch file

Similarly, bridges can be configured in Python launch files by listing the different bridge names under the bridge_names parameter,
and configuring the settings for the bridge under the set of parameters using the bridge.bridge_name.setting naming convention:

```Python
Node(
    package="ros_gz_bridge",
    executable="parameter_bridge",
    parameters=[
        {"bridge_names": ["clock_bridge"]},
        {"bridges.clock_bridge.ros_topic_name": "/clock"},
        {"bridges.clock_bridge.gz_topic_name": "/clock"},
        {"bridges.clock_bridge.ros_type_name": "rosgraph_msgs/msg/Clock"},
        {"bridges.clock_bridge.gz_type_name": "gz.msgs.Clock"},
        {"bridges.clock_bridge.direction": "GZ_TO_ROS"},
        {"bridges.clock_bridge.lazy": "False"},
        {"bridges.clock_bridge.qos_profile": "CLOCK"},
    ],
)
```

## Example 8: Using ROS namespace with the Bridge

When spawning multiple robots inside the same ROS environment, it is convenient to use namespaces to avoid overlapping topic names.
There are three main types of namespaces: relative, global (`/`) and private (`~/`). For more information, refer to ROS documentation.
Namespaces are applied to Gazebo topic both when specified as `topic_name` as well as `gz_topic_name`.

By default, the Bridge will not apply ROS namespace on the Gazebo topics. To enable this feature, use parameter `expand_gz_topic_names`.
Let's test our topic with namespace:

```bash
# Shell A:
. ~/bridge_ws/install/setup.bash
ros2 run ros_gz_bridge parameter_bridge chatter@std_msgs/msg/String@ignition.msgs.StringMsg \
  --ros-args -p expand_gz_topic_names:=true -r __ns:=/demo
```

Now we start the Gazebo Transport listener.

```bash
# Shell B:
gz topic -e -t /demo/chatter
```

Now we start the ROS talker.

```bash
# Shell C:
. /opt/ros/rolling/setup.bash
ros2 topic pub /demo/chatter std_msgs/msg/String "data: 'Hi from inside of a namespace'" --once
```

By changing `chatter` to `/chatter` or `~/chatter` you can obtain different results.

## Example 9: Automated bridging

Automated bridging creates bridges for topics and services that appear on both ROS and Gazebo with matching names and compatible types.

**Note:** CLI tools such as `ros2 topic echo` and `gz topic -e` may not work as expected when used as endpoints to trigger automated bridging.
- `ros2 topic echo` requires an explicitly specified message type if no ROS publisher exists yet. For example, `ros2 topic echo /odom` will fail to trigger automated bridging if no ROS publisher exists on `/odom`, because the message type cannot be determined. In contrast, `ros2 topic echo /odom nav_msgs/msg/Odometry` explicitly specifies the message type, allowing the subscriber to be created and automated bridging to be triggered if a matching Gazebo publisher exists.
- `gz topic -e` creates a raw subscription whose discovered Gazebo message type is `google.protobuf.Message`, so the automated bridge cannot determine the corresponding ROS-Gazebo type mapping.


The `automated_bridge.include_patterns` and `automated_bridge.exclude_patterns` parameters accept [regular expression](https://en.wikipedia.org/wiki/Regular_expression) patterns.

Automated bridging only considers topics and services that match at least one of the include patterns (if specified), and skips any that match an exclude pattern. Exclude patterns take priority over include patterns.

### Command line

Start `parameter_bridge` without listing individual topics or services:

```bash
ros2 run ros_gz_bridge parameter_bridge \
  --ros-args -p automated_bridge.enable:=true \
  -p "automated_bridge.exclude_patterns:=['/clock', '/world/.*/stats']" \
  -p "automated_bridge.include_patterns:=['/robot1/.*']"
```

Both `include_patterns` and `exclude_patterns` are optional. You can also pass manually configured topic or service arguments to the same command.

### ROS parameter YAML file

Save the parameters in `auto_bridge_params.yaml`:

```yaml
ros_gz_bridge:
  ros__parameters:
    automated_bridge:
      enable: true
      exclude_patterns:
        - /clock
        - /world/.*/stats
      include_patterns:
        - /robot.*
```

Start the bridge with the parameter file:

```bash
ros2 run ros_gz_bridge parameter_bridge \
  --ros-args --params-file auto_bridge_params.yaml
```

This ROS parameter file is different from the bridge configuration YAML file passed through `config_file` in Example 5.

### XML launch

Pass the parameters inside the `<ros_gz_bridge>` tag:

```xml
<launch>
  <ros_gz_bridge bridge_name="auto_bridge">
    <param name="automated_bridge.enable" value="true" />
    <param name="automated_bridge.exclude_patterns"
           value="['/clock', '/world/.*/stats']" />
    <param name="automated_bridge.include_patterns"
           value="['/robot1.*']" />
  </ros_gz_bridge>
</launch>
```

### Python launch

Pass the parameters to `parameter_bridge` through a launch `Node`:

```python
Node(
    package="ros_gz_bridge",
    executable="parameter_bridge",
    parameters=[{
        "automated_bridge.enable": True,
        "automated_bridge.exclude_patterns": [
            "/clock",
            "/world/.*/stats",
        ],
        "automated_bridge.include_patterns": [
            "/robot1.*",
        ],
    }],
),
```

## API

ROS 2 Parameters:

* `subscription_heartbeat`
    * type: int
    * default: 1000
    * description: Period (ms) at which the node checks for new subscribers for
      lazy bridges.
* `config_file`
    * type: string
    * default: ""
    * description: YAML file to be loaded as the bridge configuration
* `expand_gz_topic_names`
    * type: bool
    * default: false
    * description: Enable or disable ROS namespace applied on GZ topics.
* `override_timestamps_with_wall_time`
    * type: bool
    * default: false
    * direction: GZ to ROS
    * description: Override the header.stamp field of outgoing messages with
      wall time.
 * `override_frame_id`
    * type: string
    * default: ""
    * direction: GZ to ROS
    * description: Override the `header.frame_id` field with a new string value.
* `automated_bridge.enable`
    * type: bool
    * default: false
    * description: Periodically discover matching ROS and Gazebo topics and
      services, and create bridges for them.
* `automated_bridge.exclude_patterns`
    * type: string array
    * default: []
    * description: Regular expressions that match complete topic or service
      names to exclude from automated bridging. Read when the node starts.
* `automated_bridge.include_patterns`
    * type: string array
    * default: []
    * description: Regular expressions that match complete topic or service
      names eligible for automated bridging. Read when the node starts.
