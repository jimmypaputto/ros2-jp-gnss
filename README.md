# ros2-jp-gnss

ROS 2 Jazzy driver for the Jimmy Paputto GNSS HATs for Raspberry Pi: the L1 GNSS HAT
(u-blox NEO-M9N), the L1/L5 GNSS RTK HAT (NEO-F9P) and the L1/L5 GNSS TIME HAT (NEO-F10T).
Get the HATs at [jimmypaputto.com](https://jimmypaputto.com).

The node is built on the [gnsshat](https://github.com/jimmypaputto/gnsshat) library and
detects the connected HAT by itself. The repository has two packages:

- `jp_gnss_hat`: the node, its launch file and configs
- `jp_gnss_hat_msgs`: the messages and services, the only package a machine that reads the
  node's data needs

## What it does

The node reads its configuration from a YAML file, configures the receiver and publishes
every navigation epoch on `/gnss/navigation`: position, velocity, time, DOP, geofencing and
RF status. Satellites and the RF spectrum have their own topics. With
`publish_standard_topics: true` it also publishes the standard `/gps/fix`, `/gps/vel` and
`/gps/time_reference`, for `robot_localization`, nav2 and the like. The full list is in
[Topics, services and messages](#topics-services-and-messages).

On the RTK HAT, a base publishes its corrections on `/gnss/rtk/corrections` and a rover
applies whatever arrives there. Base and rover can also exchange corrections through an
NTRIP caster. See [RTK setup](#rtk-setup).

## Installation

The node runs in Docker: the image `ghcr.io/jimmypaputto/jp-gnss-hat:jazzy` has ROS 2 Jazzy,
gnsshat, the node and the gnsshat web visualization. To build natively instead, see
[Build from source](#build-from-source).

### 1. Install Docker

Follow the official guide: [Install Docker Engine on Debian](https://docs.docker.com/engine/install/debian/).

### 2. Start the node

```bash
git clone https://github.com/jimmypaputto/ros2-jp-gnss.git
cd ros2-jp-gnss/docker
mkdir config
cp ../jp_gnss_hat/config/gnss_config.yaml config/
sudo docker compose up -d
```

The first `up` downloads the prebuilt image from the GitHub Container Registry. This starts
two containers, and starts them again after a reboot:

- `gnss`: the node
- `visualization`: the web app at **http://\<pi-address\>:5000**

The node reads its configuration from **`docker/config/gnss_config.yaml`**, and only from
there. To change the configuration, edit that file and restart:
`sudo docker compose restart`. The folder is ignored by git, so your config survives
`git pull`; `jp_gnss_hat/config/` only holds the templates you copy from.

The visualization only talks to the node over ROS 2, so it never gets in the way of the
node. If you have just started, play with it: it shows the position, the satellites, the RF
spectrum and every topic of the node, and lets you change the whole configuration, RTK
included, and save it to the YAML file. To run the node alone:
`sudo docker compose up -d gnss`.

| Task | Command (in `ros2-jp-gnss/docker`) |
|------|---------|
| Start | `sudo docker compose up -d` |
| Logs | `sudo docker compose logs -f gnss` |
| Restart | `sudo docker compose restart` |
| ROS 2 shell in the container | `sudo docker compose exec gnss /entrypoint.sh bash` |
| Update | `git pull && sudo docker compose pull && sudo docker compose up -d` |

### 3. Read the data in your node

The container uses the host network, so the node is visible to every ROS 2 machine on the
LAN with the same `ROS_DOMAIN_ID` (`0` by default; to change it, set it in `docker/.env`
and run `sudo docker compose up -d`).

Build `jp_gnss_hat_msgs` in your workspace. It needs only ROS 2, no HAT and no gnsshat:

```bash
cd ~/ros2_ws/src
git clone https://github.com/jimmypaputto/ros2-jp-gnss.git
cd ~/ros2_ws
colcon build --packages-select jp_gnss_hat_msgs
source install/setup.bash
```

Subscribe to the navigation topic, in Python:

```python
import rclpy
from rclpy.node import Node
from jp_gnss_hat_msgs.msg import Navigation


class GnssListener(Node):
    def __init__(self):
        super().__init__('gnss_listener')
        self.create_subscription(Navigation, '/gnss/navigation', self.on_navigation, 10)

    def on_navigation(self, msg):
        pvt = msg.pvt
        self.get_logger().info(
            f'{pvt.latitude:.7f} {pvt.longitude:.7f} fix_type={pvt.fix_type} '
            f'h_acc={pvt.horizontal_accuracy:.2f} m')


rclpy.init()
rclpy.spin(GnssListener())
```

or in C++ (add `jp_gnss_hat_msgs` to `find_package` and the target's dependencies):

```cpp
#include <rclcpp/rclcpp.hpp>
#include <jp_gnss_hat_msgs/msg/navigation.hpp>

using jp_gnss_hat_msgs::msg::Navigation;

class GnssListener : public rclcpp::Node
{
public:
    GnssListener()
    :   Node("gnss_listener"),
        subscription_(create_subscription<Navigation>("/gnss/navigation", 10,
            std::bind(&GnssListener::onNavigation, this, std::placeholders::_1)))
    {
    }

private:
    void onNavigation(const Navigation& msg)
    {
        RCLCPP_INFO(get_logger(), "%.7f %.7f fix_type=%u h_acc=%.2f m",
            msg.pvt.latitude, msg.pvt.longitude, msg.pvt.fix_type,
            msg.pvt.horizontal_accuracy);
    }

    rclcpp::Subscription<Navigation>::SharedPtr subscription_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GnssListener>());
    rclcpp::shutdown();
}
```

> [!IMPORTANT]
> With `node_id` set in the config, the topic is `/gnss/<node_id>/navigation`.
> If a standard `sensor_msgs/NavSatFix` is all you need, set `publish_standard_topics: true`
> and subscribe to `/gps/fix`. Then you do not need `jp_gnss_hat_msgs` at all.

### Build from source

On a Pi with ROS 2 Jazzy built from source
([guide](https://docs.ros.org/en/jazzy/Installation/Alternatives/Ubuntu-Development-Setup.html)):

```bash
source ~/ros2_jazzy/install/setup.bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/jimmypaputto/ros2-jp-gnss.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to jp_gnss_hat
source install/setup.bash
ros2 launch jp_gnss_hat gnss.launch.py config_file:=/path/to/gnss_config.yaml
```

gnsshat is taken from the system when installed (`sudo make install` in gnsshat), otherwise
CMake fetches it from GitHub. Supported gnsshat release: `v3.0.1`.

## Configuration

The node reads one YAML file. Every key, with comments, is in
[jp_gnss_hat/config/gnss_config.yaml](jp_gnss_hat/config/gnss_config.yaml); ready configs
(RTK base, RTK rover, geofencing, no timepulse) are in
[jp_gnss_hat/config/examples/](jp_gnss_hat/config/examples). The documentation
[describes every key](https://docs.jimmypaputto.com/gnss-hat/ros2/configuration/).

A minimal config: 5 Hz navigation, timepulse on, standard topics:

```yaml
measurement_rate_hz: 5
publish_standard_topics: true

timepulse:
  active: true
  fixed_pulse:
    frequency: 1
    pulse_width: 0.1
  polarity: rising
```

**Save to flash.** With `save_to_flash: true` the receiver keeps the configuration in its
flash memory. On the next start it already has it, so the node skips configuring the
receiver and starts faster. The flash takes only a limited number of writes: use it once,
for a configuration that goes to production and will not change, not while you experiment.

## RTK setup

Two Pis with the RTK HAT on the same network and the same `ROS_DOMAIN_ID`. The base sits
still with a clear view of the sky, the rover moves.

### Option A: config files

1. On the base Pi, `docker/config/gnss_config.yaml`:

   ```yaml
   node_id: my_base_node
   measurement_rate_hz: 5
   publish_standard_topics: false

   rtk:
     mode: base
     base:
       type: survey_in
       min_observation_time_s: 180
       required_accuracy_m: 2.0
   ```

2. On the rover Pi, `docker/config/gnss_config.yaml`:

   ```yaml
   node_id: my_rover_node
   measurement_rate_hz: 5
   publish_standard_topics: true

   rtk:
     mode: rover
   ```

3. Start both: `sudo docker compose up -d`.

The base publishes nothing until the survey-in ends, so the first corrections come after at
least `min_observation_time_s`. Then the rover's `pvt.fix_quality` turns to `5`
(`FIX_QUALITY_FLOAT_RTK`) and `4` (`FIX_QUALITY_FIXED_RTK`), and `pvt.last_correction_age`
shows how fresh the corrections are.
A base with a known position uses `type: fixed_lla` or `fixed_ecef` instead of survey-in, see
[gnss_config.yaml](jp_gnss_hat/config/gnss_config.yaml).

### Option B: web app

1. Start both Pis with the default config (step 2 of [Installation](#installation)).
2. Open **http://\<base-pi\>:5000** → *Configuration*:
   - *ROS 2 → Node ID*: `my_base_node` (the node saves it and restarts under the new name)
   - *RTK → Mode*: Base, *Survey-In*, set the observation time and accuracy
   - *ROS 2*: tick *Save to YAML*
   - *Send Config*
3. Same on **http://\<rover-pi\>:5000**: Node ID `my_rover_node`, *RTK → Mode*: Rover,
   *Save to YAML*, *Send Config*.

*Save to YAML* writes the configuration to `docker/config/gnss_config.yaml`, so it survives a
restart.

### NTRIP

Instead of `/gnss/rtk/corrections`, or next to it, corrections can go through an NTRIP
caster. There are two ways:

- **YAML**: the node itself connects to the caster. This is the way for a permanent setup.
- **Web app**: the *NTRIP* tab: a client on the rover, and on the base a caster of its own or
  a server pushing to a remote caster. It runs in the web app, not in the node, and stops
  with it, so it is for testing.

Use one of them, not both: the rover would get corrections from two sources.

For the YAML way, add `ntrip` to the `rtk` section. Rover, taking corrections from a caster
(e.g. a public RTK network):

```yaml
rtk:
  mode: rover
  ntrip:
    host: caster.example.com
    port: 2101
    mountpoint: MOUNT
    username: user
    password: pass
    gga_interval_s: 10   # send the position to the caster (VRS mountpoints need it), 0 = off
```

Base, sending its corrections to a caster:

```yaml
rtk:
  mode: base
  base:
    type: survey_in
    min_observation_time_s: 180
    required_accuracy_m: 2.0
  ntrip:
    host: caster.example.com
    port: 2101
    mountpoint: MOUNT
    username: user
    password: pass
```

The password is stored in the YAML file in plain text.

## Topics, services and messages

Names below are for an empty `node_id`. With `node_id: my_rover_node` the node is
`jp_gnss_hat_my_rover_node` and every `/gnss/...` name gets `my_rover_node/` inserted
(`/gnss/my_rover_node/navigation`), except `/gnss/rtk/corrections`. Give every node in the
network its own `node_id`. The `/gps/*`
topics are never prefixed, so only one node in the network should publish them.

Enumerated fields are numbers; the message defines a constant for each value, e.g.
`GnssConfig.DYNAMIC_MODEL_AUTOMOTIVE` or `PositionVelocityTime.FIX_QUALITY_FIXED_RTK`
(`ros2 interface show jp_gnss_hat_msgs/msg/GnssConfig` lists them).

### Published

| Topic | Type | When |
|-------|------|------|
| `/gnss/navigation` | `jp_gnss_hat_msgs/Navigation` | every epoch |
| `/gnss/satellites` | `jp_gnss_hat_msgs/Satellites` | every epoch |
| `/gnss/rf_spectrum` | `jp_gnss_hat_msgs/RfSpectrum` | about once a second (not on the TIME HAT) |
| `/gps/fix` | `sensor_msgs/NavSatFix` | `publish_standard_topics: true` |
| `/gps/vel` | `geometry_msgs/TwistWithCovarianceStamped` | `publish_standard_topics: true` |
| `/gps/time_reference` | `sensor_msgs/TimeReference` | `publish_standard_topics: true`, valid UTC time and date |
| `/gnss/rtk/corrections` | `jp_gnss_hat_msgs/RtkCorrections` | RTK base |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | every second: warns when another node has the same name or publishes on the same topics |

`/gnss/rtk/corrections` is subscribed by an RTK rover.

Every header carries `frame_id` from the config (default `gnss_link`). For
`robot_localization` or nav2, publish a transform from your robot to it, e.g.
`ros2 run tf2_ros static_transform_publisher --frame-id base_link --child-frame-id gnss_link`.
`NavSatFix.altitude` is the height above the WGS84 ellipsoid; the height above sea level is
`Navigation.pvt.altitude_msl`.

### Services

| Service | Type | Does |
|---------|------|------|
| `/gnss/get_config` | `GetGnssConfig` | returns the current configuration |
| `/gnss/set_config` | `SetGnssConfig` | applies a new configuration; `save_to_yaml: true` also writes it to the YAML file |
| `/gnss/geofencing_cfg` | `GetGeofencingCfg` | returns only the geofencing part of `get_config`, so you don't have to fetch the whole config |
| `/gnss/set_node_id` | `SetNodeId` | renames the node: saves `node_id` to the YAML and restarts the node |

`set_config` replaces the whole configuration, and a field left out of the request takes its
default. Take the config from `get_config`, change what you need and send it back. The NTRIP
settings are not in the message; they stay as in the YAML.

```bash
ros2 service call /gnss/set_node_id jp_gnss_hat_msgs/srv/SetNodeId "{node_id: my_rover_node}"
```

### Messages

All in [jp_gnss_hat_msgs/msg](jp_gnss_hat_msgs/msg), each field described in its file:

| Message | Where | Contents |
|---------|-------|----------|
| `Navigation` | `/gnss/navigation` | one epoch: `hat_name` and the four below |
| `PositionVelocityTime` | `Navigation.pvt` | fix, position, NED velocity, accuracy, RTK correction age, UTC time |
| `DilutionOverPrecision` | `Navigation.dop` | DOP values |
| `GeofencingNav` | `Navigation.geofencing` | geofencing state, per fence and combined |
| `RfBlock` | `Navigation.rf_blocks[]` | jamming, antenna, AGC and noise of one RF block |
| `Satellites` | `/gnss/satellites` | every satellite the receiver sees |
| `SatelliteInfo` | `Satellites.satellites[]` | one satellite |
| `RfSpectrum` | `/gnss/rf_spectrum` | spectrum of every RF block |
| `RfBlockSpectrum` | `RfSpectrum.blocks[]` | spectrum of one RF block |
| `RtkCorrections` | `/gnss/rtk/corrections` | one epoch of the base |
| `Rtcm3Frame` | `RtkCorrections.frames[]` | one RTCM3 frame |
| `GnssConfig` | `get_config`, `set_config` | the configuration, with `Geofence`, `NavigationFilters` and `Constellations` |
