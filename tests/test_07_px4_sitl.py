import math
import os
import signal
import subprocess
import time
import pytest
from pymavlink import mavutil
from pyMAVLinCS import MAVLinCS
from pyMAVLinCS.setup_logger import setup_logger, default_logger


@pytest.fixture(scope="module")
def px4_sitl(tmp_path_factory):
    """Starts headless PX4 SIH SITL (sihsim_quadx) on offboard UDP port 14540 and tears it down after the module."""
    workspace = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    build_dir = os.path.join(workspace, "tests", "PX4-Autopilot", "build", "px4_sitl_sih")
    px4_bin = os.path.join(build_dir, "bin", "px4")
    etc_dir = os.path.join(build_dir, "etc")

    if not os.path.isfile(px4_bin):
        raise FileNotFoundError(
            f"PX4 SIH binary not found at {px4_bin}. "
            "Build it with: make -C tests/PX4-Autopilot px4_sitl_sih"
        )

    workdir = str(tmp_path_factory.mktemp("px4_sitl_run"))

    # Provide a minimal px4-rc.mavlink in workdir (prepended to PATH) so PX4 opens only
    # the dedicated offboard/API UDP channel (14580 -> 14540) without broadcasting or
    # forwarding on GCS port 14550 (zero cross-talk with ArduPilot SITL instances).
    mavlink_rc = os.path.join(workdir, "px4-rc.mavlink")
    with open(mavlink_rc, "w", encoding="utf-8") as f:
        f.write(
            "#!/bin/sh\n"
            "mavlink start -x -u 14580 -r 4000000 -o 14540\n"
        )
    os.chmod(mavlink_rc, 0o755)

    env = os.environ.copy()
    env["PATH"] = f"{workdir}:{env.get('PATH', '')}"
    env["PX4_SYS_AUTOSTART"] = "10040"      # 10040_sihsim_quadx (built-in 6-DOF SIH quadrotor)
    env["PX4_ROS2_MIDDLEWARE"] = "none"     # Disable unused uXRCE-DDS/Zenoh overhead

    cmd = [px4_bin, "-d", "-s", "etc/init.d-posix/rcS", "-w", workdir, etc_dir]
    process = subprocess.Popen(
        cmd,
        cwd=build_dir,
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )

    try:
        # PX4's API/Offboard MAVLink link streams to UDP port 14540 (no conflict with ArduPilot 14550/14560/14570)
        yield "udpin:127.0.0.1:14540"
    finally:
        try:
            pgid = os.getpgid(process.pid)
            os.killpg(pgid, signal.SIGTERM)
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(os.getpgid(process.pid), signal.SIGKILL)
            process.wait()
        except ProcessLookupError:
            pass


@pytest.fixture(scope="module")
def px4_drone(px4_sitl, tmp_path_factory):
    """Initializes MAVLinCS connected to PX4 SIH SITL and waits for 3D GPS fix."""
    setup_logger(logger=default_logger, debug_mode=True, add_timestamp_to_console=True)
    tlog_file = str(tmp_path_factory.mktemp("logs") / "pytest_px4_sitl.tlog")
    prev_dialect = getattr(mavutil, "current_dialect", "ardupilotmega")

    print(f"\nConnecting to PX4 SITL at {px4_sitl}...")
    mav = MAVLinCS(
        address=px4_sitl,
        dialect="common",
        timeout_heartbeat=30,
        mavlogfile=tlog_file,
        relative_path_to_cwd=False,
        pos_rate=10,
    )

    try:
        assert mav.wait_gps_3d_fix(timeout=30) is True, "Timeout: No 3D GPS Fix on PX4 SITL"

        # Wait for PX4 EKF2 to publish GLOBAL_POSITION_INT, LOCAL_POSITION_NED, and ATTITUDE
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            gps = mav.position_gps()
            loc = mav.position_local()
            ang = mav.angles()
            if (
                not math.isnan(gps.lat)
                and not math.isnan(loc.x)
                and not math.isnan(ang.yaw)
            ):
                break
            time.sleep(0.2)
        else:
            pytest.fail("PX4 SITL EKF2 did not publish global/local position within 30s.")

        yield mav
    finally:
        mav.mission_ended = False
        mav.allow_actions = True
        mav.close()
        if prev_dialect and prev_dialect != getattr(mavutil, "current_dialect", None):
            mavutil.set_dialect(prev_dialect)


def test_px4_telemetry_and_modes(px4_drone):
    """Verifies PX4 autopilot detection, basic telemetry, link health, and flight mode switching."""
    assert px4_drone.dialect == "common"
    assert px4_drone.autopilot_int() == mavutil.mavlink.MAV_AUTOPILOT_PX4
    assert px4_drone.autopilot_str() == "MAV_AUTOPILOT_PX4"
    assert px4_drone.vehicle_type_int() == mavutil.mavlink.MAV_TYPE_QUADROTOR
    assert px4_drone.is_connected() is True
    assert 0.0 <= px4_drone.last_heartbeat_age() < 3.0
    assert px4_drone.master.target_system in px4_drone.discovered_systems(max_age=3.0)
    assert px4_drone.gps_3d_fix() is True

    gps = px4_drone.position_gps()
    assert not math.isnan(gps.lat) and not math.isnan(gps.lon)
    loc = px4_drone.position_local()
    assert not math.isnan(loc.x) and not math.isnan(loc.y) and not math.isnan(loc.z)
    angles = px4_drone.angles()
    assert not math.isnan(angles.roll) and not math.isnan(angles.pitch) and not math.isnan(angles.yaw)

    # PX4 streams ESTIMATOR_STATUS -> ekf_status() fallback must return valid flags and ratios
    px4_drone.set_msg_rate("ESTIMATOR_STATUS", 5, timeout_ack=2)
    ekf_deadline = time.monotonic() + 5.0
    ekf = px4_drone.ekf_status()
    while math.isnan(ekf.flags) and time.monotonic() < ekf_deadline:
        time.sleep(0.1)
        ekf = px4_drone.ekf_status()
    assert not math.isnan(ekf.flags) and int(ekf.flags) > 0
    assert not math.isnan(ekf.velocity_variance) and not math.isnan(ekf.pos_horiz_variance)

    mapping = px4_drone.mode_mapping()
    assert isinstance(mapping, dict)
    for expected_mode in ("STABILIZED", "ALTCTL", "POSCTL", "LOITER", "MISSION", "RTL", "LAND", "OFFBOARD", "ORBIT", "PRECLAND", "DESCEND"):
        assert expected_mode in mapping

    # Switch modes by name
    for target_mode in ("STABILIZED", "ALTCTL", "POSCTL", "LOITER"):
        assert px4_drone.set_mode(target_mode, timeout_ack=3, timeout_set_mode=4) is True
        assert px4_drone.mode() == target_mode

    # Switch mode using raw PX4 (base_mode, custom_main_mode, custom_sub_mode) tuple
    stab_tuple = mapping["STABILIZED"]
    assert px4_drone.set_mode(stab_tuple, timeout_ack=3, timeout_set_mode=4) is True
    assert px4_drone.mode() == "STABILIZED"
    assert px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4) is True
    assert px4_drone.mode() == "LOITER"


def test_px4_arm_and_disarm(px4_drone):
    """Verifies arming and disarming on PX4 SITL once preflight checks pass."""
    assert px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4) is True

    # Wait for PX4 EKF2 heading/preflight checks to allow arming
    deadline = time.monotonic() + 25.0
    armed = False
    while time.monotonic() < deadline:
        if px4_drone.arm(timeout_ack=3, timeout_arming=5):
            armed = True
            break
        time.sleep(1.0)
    assert armed is True, "PX4 SITL refused to arm before timeout"
    assert px4_drone.motors_armed() is True
    assert px4_drone.motors_disarmed() is False

    time.sleep(0.5)
    assert px4_drone.disarm(timeout_ack=3, timeout_disarming=5) is True
    assert px4_drone.motors_disarmed() is True
    assert px4_drone.motors_armed() is False

    # Verify arming from a non-armable PX4 mode (LAND) automatically switches to LOITER first
    # and sensor_health().prearm_check reflects armability (False in LAND, True in LOITER)
    assert px4_drone.set_mode("LAND", timeout_ack=3, timeout_set_mode=4) is True
    assert px4_drone.mode() == "LAND"
    time.sleep(1.2)
    assert px4_drone.sensor_health().prearm_check is False
    assert px4_drone.arm(timeout_ack=3, timeout_arming=5) is True
    assert px4_drone.mode() == "LOITER"
    assert px4_drone.motors_armed() is True
    assert px4_drone.disarm(timeout_ack=3, timeout_disarming=5) is True
    assert px4_drone.motors_disarmed() is True
    time.sleep(1.2)
    assert px4_drone.sensor_health().prearm_check is True


def test_px4_parameters_int32_and_float(px4_drone, tmp_path):
    """Verifies PX4 INT32 (byte-union) and FLOAT parameter read, write, cache, and file export/load on live SITL."""
    # 1. Read INT32 parameter (SYS_AUTOSTART must decode to 10040, not ~1.407e-41)
    autostart = px4_drone.get_parameter("SYS_AUTOSTART", timeout=3.0)
    assert autostart == 10040.0
    assert px4_drone.get_parameter("SYS_AUTOSTART", use_cache=True) == 10040.0

    # 2. Read FLOAT parameter
    takeoff_alt = px4_drone.get_parameter("MIS_TAKEOFF_ALT", timeout=3.0)
    assert not math.isnan(takeoff_alt) and takeoff_alt > 0.0

    # 3. Write INT32 parameter with param_type=None (auto-resolved) and restore original value
    orig_dll_act = px4_drone.get_parameter("NAV_DLL_ACT", timeout=3.0)
    assert not math.isnan(orig_dll_act)
    new_dll_act = 1 if int(orig_dll_act) != 1 else 0
    try:
        assert px4_drone.write_parameter("NAV_DLL_ACT", new_dll_act, timeout_ack=3.0) is True
        assert px4_drone.get_parameter("NAV_DLL_ACT", use_cache=False, timeout=3.0) == float(new_dll_act)
    finally:
        assert px4_drone.write_parameter("NAV_DLL_ACT", int(orig_dll_act), timeout_ack=3.0) is True

    # 4. Write FLOAT parameter and restore original value
    new_alt = takeoff_alt + 1.5
    try:
        assert px4_drone.write_parameter("MIS_TAKEOFF_ALT", new_alt, timeout_ack=3.0) is True
        assert math.isclose(
            px4_drone.get_parameter("MIS_TAKEOFF_ALT", use_cache=False, timeout=3.0),
            new_alt,
            rel_tol=1e-5,
        )
    finally:
        assert px4_drone.write_parameter("MIS_TAKEOFF_ALT", takeoff_alt, timeout_ack=3.0) is True

    # 5. Download full parameter table, verify decoded INT32/FLOAT values, and export/parse roundtrip
    all_params = px4_drone.get_all_parameters(timeout=20.0)
    assert all_params is not None and len(all_params) > 100
    assert all_params["SYS_AUTOSTART"] == 10040.0
    assert math.isclose(all_params["MIS_TAKEOFF_ALT"], takeoff_alt, rel_tol=1e-5)

    out_file = tmp_path / "px4_sitl_dump.param"
    assert px4_drone.export_parameters(out_file, parameters=all_params) is True
    loaded = px4_drone.load_parameters(out_file, apply=False)
    assert loaded is not None
    assert loaded["SYS_AUTOSTART"] == 10040.0


def test_px4_set_mode_offboard(px4_drone):
    """Verifies switching to OFFBOARD on PX4 SITL (PX4 emits dynamic base_mode != px4_map[OFFBOARD][0])."""
    import threading

    stop_stream = threading.Event()

    def stream_setpoints():
        while not stop_stream.is_set():
            px4_drone.set_local_pos_target(x=0.0, y=0.0, z=0.0)
            time.sleep(0.1)

    streamer = threading.Thread(target=stream_setpoints, daemon=True)
    streamer.start()
    try:
        # PX4 requires offboard setpoints streamed before accepting OFFBOARD mode
        time.sleep(0.6)
        assert px4_drone.set_mode("OFFBOARD", timeout_ack=3, timeout_set_mode=4) is True
        assert px4_drone.mode() == "OFFBOARD"
    finally:
        stop_stream.set()
        streamer.join(timeout=2.0)
        assert px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4) is True


def test_px4_takeoff_relative_and_amsl(px4_drone):
    """Verifies PX4 takeoff with HOME-relative altitude (default) and airborne altitude update with is_amsl=True."""
    assert px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4) is True
    home = px4_drone.wait_for_home(timeout=5.0)
    if math.isnan(home.altitude_home):
        home = px4_drone.request_home_position(timeout_ack=3, timeout_home_reception=3)
    assert not math.isnan(home.altitude_home)

    # Arm vehicle
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        if px4_drone.arm(timeout_ack=3, timeout_arming=5):
            break
        time.sleep(0.5)
    assert px4_drone.motors_armed() is True

    try:
        # Refresh HOME after arming (PX4 updates HOME upon arming)
        time.sleep(0.5)
        home_alt = px4_drone.home_position().altitude_home
        assert not math.isnan(home_alt)

        # 1. Ground takeoff to 10 m relative (converted internally to home_alt + 10 m AMSL)
        assert px4_drone.takeoff(10.0, precision=1.5, timeout_ack=3, timeout_takeoff=25) is True
        gps = px4_drone.position_gps()
        assert abs(gps.alt - (home_alt + 10.0)) < 2.5

        # 2. Already airborne: climb to home_alt + 16 m using is_amsl=True (via DO_REPOSITION)
        target_amsl = home_alt + 16.0
        assert px4_drone.takeoff(target_amsl, is_amsl=True, precision=1.5, timeout_ack=3, timeout_takeoff=25) is True
        gps = px4_drone.position_gps()
        assert abs(gps.alt - target_amsl) < 2.5
    finally:
        # Land and wait for PX4 auto-disarm so subsequent tests start cleanly on the ground
        px4_drone.set_mode("LAND", timeout_ack=3, timeout_set_mode=4)
        assert px4_drone.wait_motors_disarmed(timeout=35) is True
        px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4)


def test_px4_do_reposition_live(px4_drone):
    """Verifies PX4 DO_REPOSITION with REL->AMSL conversion and INT32_MAX hold-current lat/lon (no Null Island flyaway)."""
    assert px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4) is True
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        if px4_drone.arm(timeout_ack=3, timeout_arming=5):
            break
        time.sleep(0.5)
    assert px4_drone.motors_armed() is True

    try:
        time.sleep(0.5)
        home_alt = px4_drone.home_position().altitude_home
        assert not math.isnan(home_alt)
        assert px4_drone.takeoff(10.0, precision=1.5, timeout_ack=3, timeout_takeoff=25) is True

        # 1. Reposition ~15 m North and climb to 15 m relative (default MAV_FRAME_GLOBAL_RELATIVE_ALT)
        start_gps = px4_drone.position_gps()
        target_lat, target_lon = px4_drone.cartesian_to_geographic_point(start_gps.lat, start_gps.lon, 15.0, 0.0)
        assert px4_drone.do_reposition(target_lat, target_lon, 15.0, force_guided=True, timeout_ack=3) is True
        assert px4_drone.wait_proximity_with_gps_pos(target_lat, target_lon, radius_acceptance=3.0, timeout=25) is True
        gps_after_xy = px4_drone.position_gps()
        assert abs(gps_after_xy.alt - (home_alt + 15.0)) < 2.5

        # 2. Altitude-only reposition (hold current lat/lon via INT32_MAX, must NOT fly toward (0, 0))
        assert px4_drone.do_reposition(altitude=20.0, force_guided=True, timeout_ack=3) is True
        alt_deadline = time.monotonic() + 20.0
        while time.monotonic() < alt_deadline:
            gps_cur = px4_drone.position_gps()
            if abs(gps_cur.alt - (home_alt + 20.0)) < 1.5:
                break
            time.sleep(0.2)
        gps_final = px4_drone.position_gps()
        assert abs(gps_final.alt - (home_alt + 20.0)) < 2.5
        drift_m = px4_drone.distance_between_two_gps_points(
            lat_i=gps_after_xy.lat,
            lat_f=gps_final.lat,
            lon_i=gps_after_xy.lon,
            lon_f=gps_final.lon,
        )
        assert drift_m < 5.0, f"Horizontal drift too large during altitude-only reposition: {drift_m:.1f} m"
    finally:
        px4_drone.set_mode("LAND", timeout_ack=3, timeout_set_mode=4)
        assert px4_drone.wait_motors_disarmed(timeout=40) is True
        px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4)


def test_px4_change_altitude_live(px4_drone):
    """Verifies PX4 change_altitude() with relative->AMSL conversion and direct AMSL + ignored rate on live SITL."""
    assert px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4) is True
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        if px4_drone.arm(timeout_ack=3, timeout_arming=5):
            break
        time.sleep(0.5)
    assert px4_drone.motors_armed() is True

    try:
        time.sleep(0.5)
        home_alt = px4_drone.home_position().altitude_home
        assert not math.isnan(home_alt)
        assert px4_drone.takeoff(10.0, precision=1.5, timeout_ack=3, timeout_takeoff=25) is True
        # PX4 DO_CHANGE_ALTITUDE requires LOITER (Hold) or GUIDED_COURSE
        assert px4_drone.wait_mode_changed("LOITER", timeout=10) is True

        # 1. Climb to 16 m relative (converted internally to home_alt + 16 m AMSL)
        assert px4_drone.change_altitude(16.0, timeout_ack=3) is True
        alt_deadline = time.monotonic() + 20.0
        while time.monotonic() < alt_deadline:
            if abs(px4_drone.position_gps().alt - (home_alt + 16.0)) < 1.5:
                break
            time.sleep(0.2)
        assert abs(px4_drone.position_gps().alt - (home_alt + 16.0)) < 2.5

        # 2. Descend to home_alt + 12 m using MAV_FRAME_GLOBAL and rate=1.5 (ignored with warning on PX4)
        target_amsl = home_alt + 12.0
        assert px4_drone.change_altitude(
            target_amsl, frame=mavutil.mavlink.MAV_FRAME_GLOBAL, rate=1.5, timeout_ack=3
        ) is True
        alt_deadline = time.monotonic() + 20.0
        while time.monotonic() < alt_deadline:
            if abs(px4_drone.position_gps().alt - target_amsl) < 1.5:
                break
            time.sleep(0.2)
        assert abs(px4_drone.position_gps().alt - target_amsl) < 2.5
    finally:
        px4_drone.set_mode("LAND", timeout_ack=3, timeout_set_mode=4)
        assert px4_drone.wait_motors_disarmed(timeout=40) is True
        px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4)


def test_px4_land_live(px4_drone):
    """Verifies PX4 land() via MAV_CMD_NAV_LAND and automatic disarm on live SITL."""
    assert px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4) is True
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        if px4_drone.arm(timeout_ack=3, timeout_arming=5):
            break
        time.sleep(0.5)
    assert px4_drone.motors_armed() is True

    try:
        time.sleep(0.5)
        assert px4_drone.takeoff(8.0, precision=1.5, timeout_ack=3, timeout_takeoff=25) is True
        assert px4_drone.land(timeout_ack=3, timeout_set_mode=5, timeout_land=40) is True
        assert px4_drone.motors_disarmed() is True
        assert px4_drone.landed_state() == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
    finally:
        if px4_drone.motors_armed():
            px4_drone.set_mode("LAND", timeout_ack=3, timeout_set_mode=4)
            px4_drone.wait_motors_disarmed(timeout=40)
        px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4)


def test_px4_start_mission_live(px4_drone):
    """Verifies uploading and starting a mission on PX4 SITL via start_mission()."""
    from pyMAVLinCS.mavtypes import MissionItem

    assert px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4) is True
    gps = px4_drone.position_gps()
    wp1_lat, wp1_lon = px4_drone.cartesian_to_geographic_point(gps.lat, gps.lon, 15.0, 0.0)
    mission = [
        MissionItem(
            command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            x=gps.lat,
            y=gps.lon,
            z=10.0,
            param4=math.nan,
        ),
        MissionItem(
            command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            x=wp1_lat,
            y=wp1_lon,
            z=10.0,
            param4=math.nan,
        ),
    ]
    assert px4_drone.upload_mission(mission, timeout=10.0) is True

    try:
        # Ensure preflight checks pass before start_mission() auto-arms and starts the mission
        deadline = time.monotonic() + 20.0
        started = False
        while time.monotonic() < deadline:
            if px4_drone.start_mission(timeout=5):
                started = True
                break
            time.sleep(0.5)
        assert started is True
        assert px4_drone.mode() == "MISSION"
        assert px4_drone.wait_mission_item_reached(seq=0, timeout=25) is True
    finally:
        if px4_drone.motors_armed():
            px4_drone.land(timeout_ack=3, timeout_set_mode=5, timeout_land=45)
        px4_drone.clear_waypoints(timeout=5.0)
        px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4)


def test_px4_loiter_here_live(px4_drone):
    """Verifies PX4 loiter_here(): DO_ORBIT (radius+ccw), default LOITER hold, and altitude-only hold on live SITL."""
    assert px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4) is True
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        if px4_drone.arm(timeout_ack=3, timeout_arming=5):
            break
        time.sleep(0.5)
    assert px4_drone.motors_armed() is True

    try:
        time.sleep(0.5)
        home_alt = px4_drone.home_position().altitude_home
        assert not math.isnan(home_alt)
        assert px4_drone.takeoff(10.0, precision=1.5, timeout_ack=3, timeout_takeoff=25) is True

        # 1. Parameterized orbit (radius=10 m, CCW) -> enters PX4 ORBIT mode (main=3, sub=1)
        assert px4_drone.loiter_here(radius=10.0, ccw=True, timeout_ack=3) is True
        orbit_deadline = time.monotonic() + 5.0
        while time.monotonic() < orbit_deadline:
            if (px4_drone.custom_main_mode(), px4_drone.custom_sub_mode()) == (3, 1):
                break
            time.sleep(0.1)
        assert (px4_drone.custom_main_mode(), px4_drone.custom_sub_mode()) == (3, 1)
        assert px4_drone.mode() == "ORBIT"

        # 2. Default loiter_here() returns to AUTO.LOITER (4, 3)
        assert px4_drone.loiter_here(timeout_ack=3, timeout_set_mode=5) is True
        assert px4_drone.mode() == "LOITER"

        # 3. Altitude-only loiter_here(altitude=15.0) climbs to home_alt + 15 m via DO_REPOSITION
        assert px4_drone.loiter_here(altitude=15.0, timeout_ack=3) is True
        alt_deadline = time.monotonic() + 20.0
        while time.monotonic() < alt_deadline:
            if abs(px4_drone.position_gps().alt - (home_alt + 15.0)) < 1.5:
                break
            time.sleep(0.2)
        assert abs(px4_drone.position_gps().alt - (home_alt + 15.0)) < 2.5
    finally:
        if px4_drone.motors_armed():
            px4_drone.land(timeout_ack=3, timeout_set_mode=5, timeout_land=45)
        px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4)


def test_px4_upload_mission_non_spatial_commands_live(px4_drone):
    """Verifies PX4 accepts non-spatial mission commands (DO_CHANGE_SPEED, DO_JUMP, RTL) auto-normalized to MAV_FRAME_MISSION."""
    from pyMAVLinCS.mavtypes import MissionItem

    gps = px4_drone.position_gps()
    wp1_lat, wp1_lon = px4_drone.cartesian_to_geographic_point(gps.lat, gps.lon, 20.0, 0.0)
    # Deliberately leave default frame=MAV_FRAME_GLOBAL_RELATIVE_ALT on non-spatial commands
    mission = [
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, x=gps.lat, y=gps.lon, z=10.0, param4=math.nan),
        MissionItem(command=mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, param1=1.0, param2=5.0, param3=-1.0),
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, x=wp1_lat, y=wp1_lon, z=10.0, param4=math.nan),
        MissionItem(command=mavutil.mavlink.MAV_CMD_DO_JUMP, param1=3.0, param2=1.0),  # 1-based -> seq 2 on PX4
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH),
    ]
    try:
        assert px4_drone.upload_mission(mission, timeout=10.0) is True
        downloaded = px4_drone.download_mission(timeout=10.0)
        assert downloaded is not None and len(downloaded) == 5
        assert [wp.command for wp in downloaded] == [wp.command for wp in mission]
        assert downloaded[1].frame == mavutil.mavlink.MAV_FRAME_MISSION
        assert downloaded[3].frame == mavutil.mavlink.MAV_FRAME_MISSION
        assert downloaded[4].frame == mavutil.mavlink.MAV_FRAME_MISSION
    finally:
        px4_drone.clear_waypoints(timeout=5.0)


def test_px4_upload_plan_file_with_null_yaw_live(px4_drone, tmp_path):
    """Verifies QGC .plan null params[3] (yaw) stay NaN on PX4 instead of locking heading to 0 deg North."""
    import json

    gps = px4_drone.position_gps()
    wp1_lat, wp1_lon = px4_drone.cartesian_to_geographic_point(gps.lat, gps.lon, 25.0, 0.0)
    plan_file = tmp_path / "px4_qgc_null_yaw.plan"
    plan_file.write_text(json.dumps({
        "fileType": "Plan",
        "version": 1,
        "mission": {
            "version": 2,
            "items": [
                {"type": "SimpleItem", "doJumpId": 1, "command": 22, "frame": 3, "params": [None, 0, 0, None, gps.lat, gps.lon, 10.0]},
                {"type": "SimpleItem", "doJumpId": 2, "command": 16, "frame": 3, "params": [0, 0, 0, None, wp1_lat, wp1_lon, 10.0]},
                {"type": "SimpleItem", "doJumpId": 3, "command": 20, "frame": 2, "params": [None, None, None, None, None, None, None]},
            ],
        },
        "geoFence": {"version": 1, "polygons": [], "circles": []},
        "rallyPoints": {"version": 2, "points": []},
    }), encoding="utf-8")

    try:
        assert px4_drone.upload_mission_file(plan_file, timeout=10.0) is True
        downloaded = px4_drone.download_mission(timeout=10.0)
        assert downloaded is not None and len(downloaded) == 3
        # PX4 stores unset yaw as NaN (not 0.0 rad = North!)
        assert math.isnan(downloaded[0].param4)
        assert math.isnan(downloaded[1].param4)
    finally:
        px4_drone.clear_waypoints(timeout=5.0)


def test_px4_send_landing_target_accepted_live(px4_drone):
    """Verifies send_landing_target() defaults to MAV_FRAME_LOCAL_NED on PX4 SITL without unsupported-frame STATUSTEXT."""
    received_texts = []
    px4_drone.set_statustext_callback(lambda st: received_texts.append(st.text))
    try:
        px4_drone.send_landing_target(0.0, 0.0, 0.0)
        time.sleep(0.5)
        assert not any("unsupported" in t.lower() and "landing target" in t.lower() for t in received_texts)
    finally:
        px4_drone.set_statustext_callback(None)


def test_px4_timesync_and_odometry_live(px4_drone):
    """Verifies TimesyncHandler latency and monotonic timestamp alignment for vision/odometry on PX4 SITL."""
    deadline = time.monotonic() + 5.0
    lat_ms = math.nan
    while time.monotonic() < deadline:
        assert px4_drone.send_timesync() is True
        time.sleep(0.25)
        lat_ms = px4_drone.get_latence_ms_with_sysidcompid((px4_drone.master.target_system, 1))
        if not math.isnan(lat_ms):
            break
    assert not math.isnan(lat_ms) and 0.0 <= lat_ms < 500.0

    sent_ts = {}
    prev_cb = px4_drone._additional_send_callback
    px4_drone.set_additional_send_callback(
        lambda m: sent_ts.__setitem__(m.get_type(), getattr(m, "time_usec", getattr(m, "usec", None)))
    )
    try:
        mono_before = px4_drone.timesync_handler._ts1 // 1000
        assert px4_drone.send_odometry(x=0.0, y=0.0, z=0.0, q=[1.0, 0.0, 0.0, 0.0]) is True
        assert px4_drone.send_vision_position_estimate(0.0, 0.0, 0.0) is True
        mono_after = px4_drone.timesync_handler._ts1 // 1000
        assert mono_before <= sent_ts["ODOMETRY"] <= mono_after
        assert mono_before <= sent_ts["VISION_POSITION_ESTIMATE"] <= mono_after
    finally:
        px4_drone.set_additional_send_callback(prev_cb)


def test_px4_set_actuator_live(px4_drone):
    """Verifies set_actuator() (MAV_CMD_DO_SET_ACTUATOR) is accepted by PX4 SITL."""
    assert px4_drone.set_actuator(1, 0.5, timeout_ack=3) is True
    assert px4_drone.set_actuator(6, -1.0, timeout_ack=3) is True
    assert px4_drone.set_actuator(1, 0.0, timeout_ack=3) is True


def test_px4_change_speed_live(px4_drone):
    """Verifies change_speed() (set cruise speed + reset with speed=-1.0) is accepted by PX4 SITL."""
    assert px4_drone.change_speed(6.0, speed_type=mavutil.mavlink.SPEED_TYPE_GROUNDSPEED, timeout_ack=3) is True
    assert px4_drone.change_speed(-1.0, timeout_ack=3) is True


def test_px4_change_heading_live(px4_drone):
    """Verifies PX4 multirotor change_heading() rotates yaw in LOITER (absolute + relative) on live SITL."""
    def angular_diff_deg(a: float, b: float) -> float:
        return abs(((a - b + 180.0) % 360.0) - 180.0)

    assert px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4) is True
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        if px4_drone.arm(timeout_ack=3, timeout_arming=5):
            break
        time.sleep(0.5)
    assert px4_drone.motors_armed() is True

    try:
        time.sleep(0.5)
        assert px4_drone.takeoff(10.0, precision=1.5, timeout_ack=3, timeout_takeoff=25) is True
        assert px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4) is True

        initial_hdg = px4_drone.heading()
        assert not math.isnan(initial_hdg)
        target_hdg = (initial_hdg + 90.0) % 360.0

        assert px4_drone.change_heading(target_hdg, timeout_ack=3) is True
        yaw_deadline = time.monotonic() + 15.0
        while time.monotonic() < yaw_deadline:
            if angular_diff_deg(px4_drone.heading(), target_hdg) <= 15.0:
                break
            time.sleep(0.25)
        assert angular_diff_deg(px4_drone.heading(), target_hdg) <= 15.0, (
            f"Heading did not reach {target_hdg} deg (current={px4_drone.heading()})"
        )

        # Relative CCW rotation (-45 deg)
        expected_rel = (px4_drone.heading() - 45.0) % 360.0
        assert px4_drone.change_heading(45.0, relative=True, direction=-1, timeout_ack=3) is True
        yaw_deadline = time.monotonic() + 15.0
        while time.monotonic() < yaw_deadline:
            if angular_diff_deg(px4_drone.heading(), expected_rel) <= 15.0:
                break
            time.sleep(0.25)
        assert angular_diff_deg(px4_drone.heading(), expected_rel) <= 15.0, (
            f"Relative heading did not reach {expected_rel} deg (current={px4_drone.heading()})"
        )
    finally:
        if px4_drone.motors_armed():
            px4_drone.land(timeout_ack=3, timeout_set_mode=5, timeout_land=45)
        px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4)


def test_px4_do_follow_live(px4_drone):
    """Verifies PX4 multirotor enters FOLLOWME and streams FOLLOW_TARGET via do_follow() on live SITL."""
    import threading

    assert px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4) is True
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        if px4_drone.arm(timeout_ack=3, timeout_arming=5):
            break
        time.sleep(0.5)
    assert px4_drone.motors_armed() is True

    leader = mavutil.mavlink.MAVLink(None, srcSystem=2, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
    follow_sent = []
    prev_cb = px4_drone._additional_send_callback

    def inject_leader(pkt):
        msg = px4_drone.master.mav.parse_char(pkt)
        assert msg is not None
        px4_drone.master.post_message(msg)
        px4_drone.mavthread.push_msg(msg)

    def on_send(m):
        if m.get_type() == "COMMAND_LONG" and m.target_system == 2:
            inject_leader(leader.command_ack_encode(
                m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                px4_drone.master.source_system, px4_drone.master.source_component,
            ).pack(leader))
        elif m.get_type() == "FOLLOW_TARGET":
            follow_sent.append(m)

    try:
        time.sleep(0.5)
        assert px4_drone.takeoff(8.0, precision=1.5, timeout_ack=3, timeout_takeoff=25) is True

        gps = px4_drone.position_gps()
        tgt_lat, tgt_lon = px4_drone.cartesian_to_geographic_point(gps.lat, gps.lon, 20.0, 0.0)
        inject_leader(leader.global_position_int_encode(
            1000, int(round(tgt_lat * 1e7)), int(round(tgt_lon * 1e7)),
            int(round(gps.alt * 1000)), 0, 0, 0, 0, 0,
        ).pack(leader))

        px4_drone.set_additional_send_callback(on_send)
        t = threading.Thread(target=px4_drone.do_follow, kwargs={"target_system": 2}, daemon=True)
        t.start()

        wait_deadline = time.monotonic() + 10.0
        while time.monotonic() < wait_deadline and len(follow_sent) < 3:
            inject_leader(leader.global_position_int_encode(
                int((time.monotonic() * 1000) % 2**31),
                int(round(tgt_lat * 1e7)), int(round(tgt_lon * 1e7)),
                int(round(gps.alt * 1000)), 0, 0, 0, 0, 0,
            ).pack(leader))
            time.sleep(0.2)

        assert px4_drone.mode() == "FOLLOWME"
        assert len(follow_sent) >= 3

        px4_drone.allow_actions = False
        t.join(timeout=3.0)
        assert not t.is_alive()
    finally:
        px4_drone.set_additional_send_callback(prev_cb)
        px4_drone.allow_actions = True
        if px4_drone.motors_armed():
            px4_drone.land(timeout_ack=3, timeout_set_mode=5, timeout_land=45)
        px4_drone.set_mode("LOITER", timeout_ack=3, timeout_set_mode=4)


def test_px4_mission_current_geofence_and_rally_live(px4_drone):
    """Verifies PX4 mission upload sets current_seq=0, scales DO_SET_ACTUATOR x/y, and accepts normalized geofence & rally."""
    from pyMAVLinCS.mavtypes import MissionItem

    gps = px4_drone.position_gps()
    wp1_lat, wp1_lon = px4_drone.cartesian_to_geographic_point(gps.lat, gps.lon, 20.0, 0.0)
    mission = [
        MissionItem(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, gps.lat, gps.lon, 10.0, param4=math.nan),
        MissionItem(mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, wp1_lat, wp1_lon, 10.0, param4=math.nan),
        MissionItem(mavutil.mavlink.MAV_CMD_DO_SET_ACTUATOR, x=0.25, y=math.nan, z=0.0, frame=mavutil.mavlink.MAV_FRAME_MISSION, param1=0.5, param2=math.nan, param3=math.nan, param4=math.nan),
        MissionItem(mavutil.mavlink.MAV_CMD_DO_JUMP, 0.0, 0.0, 0.0, param1=2.0, param2=1.0),
    ]
    fence = [
        MissionItem(mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION, gps.lat, gps.lon, 50.0, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT, param1=250.0),
    ]
    rally = [(gps.lat, gps.lon, 15.0)]

    try:
        assert px4_drone.upload_mission(mission, timeout=10.0) is True
        time.sleep(0.5)
        assert px4_drone.current_waypoint_seq() == 0

        downloaded = px4_drone.download_mission(timeout=10.0)
        assert downloaded is not None and len(downloaded) == 4
        assert math.isclose(downloaded[2].x, 0.25, abs_tol=1e-4)
        assert math.isnan(downloaded[2].y)

        assert px4_drone.upload_geofence(fence, timeout=10.0) is True
        assert px4_drone.upload_rally_points(rally, timeout=10.0) is True
    finally:
        px4_drone.clear_waypoints(mission_type=mavutil.mavlink.MAV_MISSION_TYPE_MISSION, timeout=5.0)
        px4_drone.clear_waypoints(mission_type=mavutil.mavlink.MAV_MISSION_TYPE_FENCE, timeout=5.0)
        px4_drone.clear_waypoints(mission_type=mavutil.mavlink.MAV_MISSION_TYPE_RALLY, timeout=5.0)


def test_px4_param_error_live(px4_drone):
    """Verifies PARAM_ERROR fast-fail on PX4 SITL for unknown param, type mismatch (7), and unsupported type (6)."""
    # 1. Unknown parameter fails fast via PARAM_ERROR(DOES_NOT_EXIST) instead of waiting for 5s timeout
    t0 = time.monotonic()
    assert math.isnan(px4_drone.get_parameter("NO_SUCH_PARAM", timeout=5.0, retry_timeout=2.0))
    assert (time.monotonic() - t0) < 1.5

    # 2. Type mismatch (REAL32 on INT32 param NAV_DLL_ACT) fails fast even when value matches current value
    cur = px4_drone.get_parameter("NAV_DLL_ACT", timeout=3.0)
    assert not math.isnan(cur)
    t0 = time.monotonic()
    assert px4_drone.write_parameter(
        "NAV_DLL_ACT", cur, param_type=mavutil.mavlink.MAV_PARAM_TYPE_REAL32, timeout_ack=5.0,
    ) is False
    assert (time.monotonic() - t0) < 1.5

    # 3. Unsupported type (UINT8 on PX4) fails fast via PARAM_ERROR(TYPE_UNSUPPORTED=6)
    t0 = time.monotonic()
    assert px4_drone.write_parameter(
        "NAV_DLL_ACT", int(cur), param_type=mavutil.mavlink.MAV_PARAM_TYPE_UINT8, timeout_ack=5.0,
    ) is False
    assert (time.monotonic() - t0) < 1.5
