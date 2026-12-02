# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

from typing import NamedTuple, TypedDict

class DataInit(TypedDict):
    """Connection initialization parameters stored by ``MAVLinCS``."""
    address: str
    target_system: int | None
    source_system: int
    source_component: int
    baud: int
    sysid_to_request_home: None|int|list[int]|tuple[int]
    pos_rate: float
    dialect: str
    command_ack_to_hide: None|int|list[int]|tuple[int]

class GPSPosition(NamedTuple):
    """Global GPS coordinates from ``GLOBAL_POSITION_INT``."""
    lat: float
    """Latitude in degrees."""
    lon: float
    """Longitude in degrees."""
    relative_alt: float
    """Relative altitude in meters."""
    alt: float
    """Absolute altitude (MSL) in meters."""

class LocalPosition(NamedTuple):
    """Local NED position from ``LOCAL_POSITION_NED``."""
    x: float
    """North coordinate in meters."""
    y: float
    """East coordinate in meters."""
    z: float
    """Down coordinate in meters."""

class Angles(NamedTuple):
    """Euler attitude angles from ``ATTITUDE``."""
    roll: float
    """Rotation around the longitudinal axis (front-back), in ``[-pi, +pi]`` rad."""
    pitch: float
    """Rotation around the lateral axis (left-right), in ``[-pi, +pi]`` rad."""
    yaw: float
    """Rotation around the vertical axis (up-down), in ``[-pi, +pi]`` rad."""

class AnglesRates(NamedTuple):
    """Angular velocities from ``ATTITUDE``."""
    rollspeed: float
    """Rotation speed around the longitudinal axis (front-back) in rad/s."""
    pitchspeed: float
    """Rotation speed around the lateral axis (left-right) in rad/s."""
    yawspeed: float
    """Rotation speed around the vertical axis (up-down) in rad/s."""

class Speed(NamedTuple):
    """NED velocity vector from ``GLOBAL_POSITION_INT``."""
    vx: float
    """Velocity in m/s towards North."""
    vy: float
    """Velocity in m/s towards East."""
    vz: float
    """Velocity in m/s downwards."""

class VfrHud(NamedTuple):
    """Aeronautical HUD metrics from ``VFR_HUD``."""
    airspeed: float
    """Current airspeed in m/s."""
    groundspeed: float
    """Current horizontal ground speed in m/s."""
    heading: int | float
    """Current compass heading in degrees (``0``-``360``, ``0`` = North)."""
    throttle: int | float
    """Current throttle setting in percent (``0``-``100``)."""
    alt: float
    """Current altitude (MSL) in meters."""
    climb: float
    """Current climb rate in m/s."""

class Wind(NamedTuple):
    """Wind speed and direction estimate from ``WIND``."""
    direction: float
    """Wind direction (direction wind is coming from) in degrees, normalized to ``[0, 360)`` (``0`` = North, ``90`` = East)."""
    speed: float
    """Horizontal wind speed in the ground plane in m/s."""
    speed_z: float
    """Vertical wind speed in m/s."""

class NavControllerOutput(NamedTuple):
    """Navigation controller state from ``NAV_CONTROLLER_OUTPUT``."""
    nav_roll: float
    """Current desired roll in degrees."""
    nav_pitch: float
    """Current desired pitch in degrees."""
    nav_bearing: int | float
    """Current desired heading in degrees."""
    target_bearing: int | float
    """Bearing to the current waypoint/target in degrees."""
    wp_dist: int | float
    """Distance to the active waypoint in meters."""
    alt_error: float
    """Current altitude error in meters."""
    aspd_error: float
    """Current airspeed error in m/s."""
    xtrack_error: float
    """Current crosstrack error on the X-Y plane in meters."""

class EkfStatus(NamedTuple):
    """EKF health flags and innovation variances from ``EKF_STATUS_REPORT``."""
    flags: int | float
    """``EKF_STATUS_FLAGS`` bitmask indicating active EKF estimator states."""
    velocity_variance: float
    """Velocity variance ratio (values ``>= 1.0`` indicate poor health)."""
    pos_horiz_variance: float
    """Horizontal position variance ratio (values ``>= 1.0`` indicate poor health)."""
    pos_vert_variance: float
    """Vertical position variance ratio (values ``>= 1.0`` indicate poor health)."""
    compass_variance: float
    """Compass variance ratio (values ``>= 1.0`` indicate poor health)."""
    terrain_alt_variance: float
    """Terrain altitude variance ratio (values ``>= 1.0`` indicate poor health)."""

class GpsInfo(NamedTuple):
    """Detailed GPS receiver diagnostics from ``GPS_RAW_INT``."""
    fix_type: int | float
    """``GPS_FIX_TYPE`` numeric fix status."""
    fix_type_str: str
    """``GPS_FIX_TYPE`` enum name (e.g., ``GPS_FIX_TYPE_3D_FIX``)."""
    satellites_visible: int | float
    """Number of visible satellites."""
    hdop: float
    """Horizontal dilution of position (HDOP, unitless)."""
    vdop: float
    """Vertical dilution of position (VDOP, unitless)."""
    groundspeed: float
    """GPS ground speed in m/s."""
    cog: float
    """Course over ground in degrees (``0``-``360``)."""

class BatteryStatus(NamedTuple):
    """Detailed battery telemetry from ``BATTERY_STATUS`` / ``SYS_STATUS``."""
    voltage: float
    """Total battery pack voltage in volts (V)."""
    current: float
    """Battery current draw in amperes (A)."""
    remaining: int | float
    """Remaining battery capacity in percent (``0``-``100``)."""
    consumed_mah: float
    """Consumed battery charge in milliampere-hours (mAh)."""
    temperature: float
    """Battery temperature in degrees Celsius."""
    cell_voltages: tuple[float, ...]
    """Per-cell voltages in volts (V), or an empty tuple if unavailable."""
    time_remaining: int | float
    """Estimated remaining battery time in seconds."""

class Rangefinder(NamedTuple):
    """Distance sensor / rangefinder telemetry from ``DISTANCE_SENSOR`` and ``RANGEFINDER``."""
    distance: float
    """Measured distance in meters (AGL or obstacle range)."""
    min_distance: float
    """Minimum measurable distance in meters."""
    max_distance: float
    """Maximum measurable distance in meters."""
    orientation: int | float
    """``MAV_SENSOR_ORIENTATION`` mounting orientation."""
    signal_quality: int | float
    """Measurement signal quality percentage (``1``-``100``)."""
    voltage: float
    """Analog rangefinder output voltage in volts (V)."""

class RadioStatus(NamedTuple):
    """Telemetry radio link diagnostics from ``RADIO_STATUS``."""
    rssi: int | float
    """Local (GCS) received signal strength indicator."""
    remrssi: int | float
    """Remote (vehicle) received signal strength indicator."""
    txbuf: int | float
    """Remaining free radio transmit buffer space in percent."""
    noise: int | float
    """Local background noise level."""
    remnoise: int | float
    """Remote background noise level."""
    rxerrors: int | float
    """Count of radio receive errors."""
    fixed: int | float
    """Count of error-corrected packets."""

class RcChannels(NamedTuple):
    """RC receiver channel PWM readings and link RSSI from ``RC_CHANNELS``."""
    chancount: int | float
    """Total number of active RC channels received."""
    channels: tuple[int, ...]
    """Active RC channel PWM values in microseconds (``chan1_raw``..``chanN_raw``)."""
    rssi: int | float
    """RC receive signal strength indicator (``0``-``254``)."""

class SensorHealth(NamedTuple):
    """Onboard sensor health diagnostic snapshot from ``SYS_STATUS``."""
    gyro: bool | None
    """3D gyroscope health (``True`` healthy, ``False`` unhealthy, ``None`` absent)."""
    accel: bool | None
    """3D accelerometer health (``True`` healthy, ``False`` unhealthy, ``None`` absent)."""
    mag: bool | None
    """3D magnetometer health (``True`` healthy, ``False`` unhealthy, ``None`` absent)."""
    baro: bool | None
    """Absolute pressure / barometer health (``True`` healthy, ``False`` unhealthy, ``None`` absent)."""
    airspeed: bool | None
    """Differential pressure / airspeed sensor health (``True`` healthy, ``False`` unhealthy, ``None`` absent)."""
    gps: bool | None
    """GPS receiver health (``True`` healthy, ``False`` unhealthy, ``None`` absent)."""
    rc_receiver: bool | None
    """RC receiver health (``True`` healthy, ``False`` unhealthy, ``None`` absent)."""
    battery: bool | None
    """Battery monitor health (``True`` healthy, ``False`` unhealthy, ``None`` absent)."""
    prearm_check: bool | None
    """Overall pre-arm check status (``True`` ready, ``False`` failing, ``None`` absent)."""
    present_flags: int | float
    """Raw ``onboard_control_sensors_present`` bitmask."""
    enabled_flags: int | float
    """Raw ``onboard_control_sensors_enabled`` bitmask."""
    health_flags: int | float
    """Raw ``onboard_control_sensors_health`` bitmask."""

class Vibration(NamedTuple):
    """IMU vibration levels and accelerometer clipping counts from ``VIBRATION``."""
    vibration_x: float
    """Vibration level along the X axis in m/s²."""
    vibration_y: float
    """Vibration level along the Y axis in m/s²."""
    vibration_z: float
    """Vibration level along the Z axis in m/s²."""
    clipping_0: int | float
    """Accelerometer 0 clipping event count."""
    clipping_1: int | float
    """Accelerometer 1 clipping event count."""
    clipping_2: int | float
    """Accelerometer 2 clipping event count."""

class GimbalAngles(NamedTuple):
    """Gimbal attitude angles in degrees from ``GIMBAL_DEVICE_ATTITUDE_STATUS``."""
    roll: float
    """Roll in degrees."""
    pitch: float
    """Pitch in degrees."""
    yaw: float
    """Yaw in degrees."""

class HomePosition(NamedTuple):
    """Vehicle HOME coordinates from ``HOME_POSITION``."""
    latitude_home: float
    """HOME latitude in degrees."""
    longitude_home: float
    """HOME longitude in degrees."""
    altitude_home: float
    """HOME altitude (MSL) in meters."""

class EkfOrigin(NamedTuple):
    """EKF global origin from ``GPS_GLOBAL_ORIGIN``."""
    latitude: float
    """EKF origin latitude in degrees."""
    longitude: float
    """EKF origin longitude in degrees."""
    altitude: float
    """EKF origin altitude (MSL) in meters."""

class GeographicPoint(NamedTuple):
    """2D GPS coordinate pair."""
    latitude: float
    """Latitude of the GPS point in degrees."""
    longitude: float
    """Longitude of the GPS point in degrees."""

class MissionItem(NamedTuple):
    """Single MAVLink mission, geofence, or rally item."""
    command: int
    """``MAV_CMD`` | Waypoint action (e.g., ``mavutil.mavlink.MAV_CMD_NAV_WAYPOINT``)."""
    x: float = 0.0
    """Latitude in degrees (global frame) or X position in meters (local frame)."""
    y: float = 0.0
    """Longitude in degrees (global frame) or Y position in meters (local frame)."""
    z: float = 0.0
    """Altitude in meters (relative or absolute, depending on ``frame``)."""
    frame: int = 3
    """``MAV_FRAME`` | Coordinate system of the waypoint (default is ``3`` = ``MAV_FRAME_GLOBAL_RELATIVE_ALT``)."""
    param1: float = 0.0
    """Command-specific ``param1``."""
    param2: float = 0.0
    """Command-specific ``param2``."""
    param3: float = 0.0
    """Command-specific ``param3``."""
    param4: float = 0.0
    """Command-specific ``param4``."""

class MissionPlan(NamedTuple):
    """Complete mission plan loaded from or saved to a ``.waypoints`` or ``.plan`` file."""
    waypoints: list[MissionItem]
    """Ordered list of flight mission items (1st element = 1st mission command; excludes ArduPilot's internal seq 0 HOME slot)."""
    geofence: list[MissionItem] | tuple[MissionItem, ...] = ()
    """List of geofence items (``MAV_CMD_NAV_FENCE_*``)."""
    rally_points: list[MissionItem] | tuple[MissionItem, ...] = ()
    """List of rally point items (``MAV_CMD_NAV_RALLY_POINT``)."""
    home_position: HomePosition | None = None
    """Planned HOME position (latitude, longitude, altitude MSL) if specified in the file."""
