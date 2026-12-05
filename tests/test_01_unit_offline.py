import logging
import math
import time
import pytest
from pymavlink import mavutil
from pyMAVLinCS import MAVLinCS, MCC, MissionItem, setup_logger
from pyMAVLinCS.mavecstra import MavLogger, StatustextReceiver
from pyMAVLinCS.mission_control_code import EMPTY


def test_quaternion_to_euler():
    # Identity quaternion (w=1, x=0, y=0, z=0) -> roll=0, pitch=0, yaw=0
    angles = MAVLinCS.quaternion_to_euler([1.0, 0.0, 0.0, 0.0])
    assert math.isclose(angles.roll, 0.0, abs_tol=1e-6)
    assert math.isclose(angles.pitch, 0.0, abs_tol=1e-6)
    assert math.isclose(angles.yaw, 0.0, abs_tol=1e-6)

    # 90 degrees yaw rotation around Z: w=cos(pi/4), z=sin(pi/4)
    s = math.sqrt(0.5)
    angles_yaw90 = MAVLinCS.quaternion_to_euler([s, 0.0, 0.0, s])
    assert math.isclose(angles_yaw90.roll, 0.0, abs_tol=1e-6)
    assert math.isclose(angles_yaw90.pitch, 0.0, abs_tol=1e-6)
    assert math.isclose(angles_yaw90.yaw, math.pi / 2, abs_tol=1e-6)

    # Gimbal lock clamping safety (sinp slightly > 1.0 due to floating-point inaccuracy)
    angles_pitch90 = MAVLinCS.quaternion_to_euler([s, 0.0, s + 1e-7, 0.0])
    assert math.isclose(angles_pitch90.pitch, math.pi / 2, abs_tol=1e-5)


def test_distance_between_two_local_points():
    # 3-4-5 triangle in 2D (z ignored)
    d2d = MAVLinCS.distance_between_two_local_points(0.0, 3.0, 0.0, 4.0)
    assert math.isclose(d2d, 5.0, rel_tol=1e-5)

    # When one Z is NaN or None -> falls back to 2D distance
    d2d_nan = MAVLinCS.distance_between_two_local_points(0.0, 3.0, 0.0, 4.0, z_i=0.0, z_f=math.nan)
    assert math.isclose(d2d_nan, 5.0, rel_tol=1e-5)

    # In 3D
    d3d = MAVLinCS.distance_between_two_local_points(0.0, 3.0, 0.0, 4.0, 0.0, 12.0)
    assert math.isclose(d3d, 13.0, rel_tol=1e-5)


def test_geographic_projections_roundtrip():
    lat0, lon0 = -35.363261, 149.165237
    # Cartesian projection: +100m North, +50m East
    pt = MAVLinCS.cartesian_to_geographic_point(lat0, lon0, north_displacement=100.0, east_displacement=50.0)

    # Inverse calculation (positive North and East)
    dn, de = MAVLinCS.geographic_to_cartesian_point(lat0, lon0, pt.latitude, pt.longitude)
    assert math.isclose(dn, 100.0, rel_tol=1e-2)
    assert math.isclose(de, 50.0, rel_tol=1e-2)

    # Inverse calculation in South-West direction (negative displacements)
    dn_sw, de_sw = MAVLinCS.geographic_to_cartesian_point(pt.latitude, pt.longitude, lat0, lon0)
    assert math.isclose(dn_sw, -100.0, rel_tol=1e-2)
    assert math.isclose(de_sw, -50.0, rel_tol=1e-2)

    # Direct distance between the two GPS points (2D and 3D with alt and relative_alt)
    dist_2d = MAVLinCS.distance_between_two_gps_points(lat0, pt.latitude, lon0, pt.longitude)
    expected_2d = math.hypot(100.0, 50.0)
    assert math.isclose(dist_2d, expected_2d, rel_tol=1e-2)

    # Same latitude branch (abs(lat2 - lat1) < 1e-15)
    dist_same_lat = MAVLinCS.distance_between_two_gps_points(lat0, lat0, lon0, pt.longitude)
    assert math.isclose(dist_same_lat, 50.0, rel_tol=1e-2)

    # 3D with absolute altitude
    dist_3d_alt = MAVLinCS.distance_between_two_gps_points(
        lat0, pt.latitude, lon0, pt.longitude, alt_i=10.0, alt_f=60.0
    )
    assert math.isclose(dist_3d_alt, math.hypot(expected_2d, 50.0), rel_tol=1e-2)

    # 3D with relative altitude
    dist_3d_rel = MAVLinCS.distance_between_two_gps_points(
        lat0, pt.latitude, lon0, pt.longitude, relative_alt_i=0.0, relative_alt_f=50.0
    )
    assert math.isclose(dist_3d_rel, math.hypot(expected_2d, 50.0), rel_tol=1e-2)

    # Priority: alt takes precedence over relative_alt when both are provided
    dist_priority = MAVLinCS.distance_between_two_gps_points(
        lat0, pt.latitude, lon0, pt.longitude,
        relative_alt_i=0.0, relative_alt_f=500.0,
        alt_i=10.0, alt_f=60.0,
    )
    assert math.isclose(dist_priority, dist_3d_alt, rel_tol=1e-5)


def test_polar_projection():
    lat0, lon0 = 48.7098, 2.1355
    pt_north = MAVLinCS.polar_to_geographic_point(lat0, lon0, distance_m=50.0, bearing=0.0)
    assert pt_north.latitude > lat0
    assert math.isclose(pt_north.longitude, lon0, abs_tol=1e-5)


def test_mcc_registration_lookup_and_subclassing():
    code = MCC(value=9001, name="PYTEST_MCC_1", level="INFO", description="Unit test")
    assert MCC.get(9001) == code
    assert MCC.get_name("PYTEST_MCC_1") == code
    assert MCC.get(999999) == EMPTY
    assert MCC.get_name("NON_EXISTENT_MCC") == EMPTY
    assert int(code) == 9001
    assert code == 9001
    assert code == "PYTEST_MCC_1"
    assert (code == 3.14) is False
    assert repr(code) == "[INFO][PYTEST_MCC_1] Unit test"
    assert code in {code}

    # Check duplicate prevention
    with pytest.raises(ValueError):
        MCC(value=9001, name="OTHER_NAME", level="INFO", description="Duplicate value")
    with pytest.raises(ValueError):
        MCC(value=9002, name="PYTEST_MCC_1", level="INFO", description="Duplicate name")

    # Subclassing creates an isolated registry containing EMPTY
    class SubMCC(MCC):
        pass

    assert SubMCC.get(0) == EMPTY
    assert SubMCC.get_name("EMPTY") == EMPTY
    assert SubMCC.get(9001) == EMPTY  # Isolated from base MCC
    sub_code = SubMCC(value=9001, name="PYTEST_MCC_1", level="DEBUG", description="In subclass")
    assert SubMCC.get(9001) == sub_code


def test_statustext_receiver_chunk_reassembly():
    receiver = StatustextReceiver()
    key = (1, 1)
    assert receiver.last_statustext_from_sysidcompid(key) is None

    class DummyStatustext:
        def __init__(self, text, severity=6, mid=42, chunk_seq=0, timestamp=None):
            self.text = text
            self.severity = severity
            self.id = mid
            self.chunk_seq = chunk_seq
            self._timestamp = timestamp or time.time()

        def get_srcSystem(self):
            return 1

        def get_srcComponent(self):
            return 1

    # Chunk 0 (exact 50 chars -> expects more chunks)
    chunk0_text = "A" * 50
    msg0 = DummyStatustext(text=chunk0_text, mid=10, chunk_seq=0)
    assert receiver.parse(msg0) is None

    # Chunk 1 (< 50 chars -> completes the message)
    chunk1_text = "BCDEF"
    msg1 = DummyStatustext(text=chunk1_text, mid=10, chunk_seq=1)
    completed = receiver.parse(msg1)
    assert completed is not None
    assert completed.text == "A" * 50 + "BCDEF"
    assert receiver.last_statustext_from_sysidcompid(key) == completed

    # Duplicate message within 2 seconds is suppressed
    msg_dup = DummyStatustext(text="A" * 50 + "BCDEF", mid=0, chunk_seq=0)
    assert receiver.parse(msg_dup) is None

    # Expired incomplete multi-chunk sequences (e.g. lost trailing chunk) are purged
    short_receiver = StatustextReceiver(pending_timeout=0.05)
    lost_chunk0 = DummyStatustext(text="X" * 50, mid=77, chunk_seq=0)
    assert short_receiver.parse(lost_chunk0) is None
    assert key in short_receiver._statustexts_by_sysidcompid
    assert 77 in short_receiver._statustexts_by_sysidcompid[key]
    assert short_receiver.purge_expired() == 0  # Still fresh

    time.sleep(0.08)
    # Reusing the same mid=77 after expiration starts a fresh message (old chunk is purged first)
    fresh_msg = DummyStatustext(text="FRESH", mid=77, chunk_seq=0)
    res = short_receiver.parse(fresh_msg)
    assert res is not None and res.text == "FRESH"
    assert short_receiver._statustexts_by_sysidcompid == {}

    # Explicit purge_expired() cleans up orphaned entries and removes empty sysid/compid buckets
    orphan = DummyStatustext(text="Y" * 50, mid=88, chunk_seq=0)
    assert short_receiver.parse(orphan) is None
    time.sleep(0.08)
    assert short_receiver.purge_expired() == 1
    assert short_receiver._statustexts_by_sysidcompid == {}


def test_send_statustext_chunking_and_severity_offline():
    """Tests send_statustext() default severity (INFO), empty text, auto msg_id, and 50-byte boundary reassembly."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        sent = []
        mav.set_additional_send_callback(lambda m: sent.append(m))

        # 1. Default severity is MAV_SEVERITY_INFO (6); empty text sends 1 chunk; deprecated msg_id is ignored
        assert mav.send_statustext("", msg_id=42) is True
        assert len(sent) == 1
        assert sent[0].severity == mavutil.mavlink.MAV_SEVERITY_INFO and sent[0].id == 0

        # 2. Multi-chunk exact 100-byte message: auto non-zero msg_id + empty terminal chunk -> round-trips cleanly
        sent.clear()
        payload = "A" * 50 + "B" * 50
        assert mav.send_statustext(payload) is True
        assert len(sent) == 3
        assert sent[0].id > 0 and all(m.id == sent[0].id for m in sent)

        receiver = StatustextReceiver()
        reassembled = None
        for m in sent:
            pkt = m.pack(mav.master.mav)
            decoded = mav.master.mav.decode(bytearray(pkt))
            reassembled = receiver.parse(decoded)
        assert reassembled is not None and reassembled.text == payload
    finally:
        mav.close()


def test_mavlogger_and_setup_logger(tmp_path):
    # 1. Test MavLogger binary .tlog creation and writing (auto-adds .tlog on disk)
    tlog_base = str(tmp_path / "test_flight")
    mav_logger = MavLogger(file=tlog_base, relative_path_to_cwd=False)
    assert mav_logger.file is not None

    mav = mavutil.mavlink.MAVLink(None, srcSystem=255, srcComponent=190)
    hb_msg = mav.heartbeat_encode(
        mavutil.mavlink.MAV_TYPE_GCS,
        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
        0, 0, 0
    )
    hb_msg.pack(mav)
    mav_logger.log(hb_msg)
    mav_logger.close()
    assert mav_logger.file is None

    tlog_path = tmp_path / "test_flight.tlog"
    assert tlog_path.exists()
    assert tlog_path.stat().st_size == 8 + len(hb_msg.get_msgbuf())

    # 2. Test setup_logger with file output and idempotency
    log_path = tmp_path / "unit_test.log"
    custom_logger = logging.getLogger("unit_test_logger_instance")
    custom_logger.handlers.clear()
    setup_logger(
        logger=custom_logger,
        log_file=str(log_path),
        relative_path_to_cwd=False,
        debug_mode=True,
        add_timestamp_to_console=True,
        add_timestamp_to_file=True,
    )
    # Calling setup_logger a second time should be a no-op (no duplicate handlers)
    handler_count = len(custom_logger.handlers)
    setup_logger(logger=custom_logger, log_file=str(log_path), relative_path_to_cwd=False)
    assert len(custom_logger.handlers) == handler_count

    custom_logger.info("Hello pyMAVLinCS logger")
    for h in custom_logger.handlers:
        h.flush()
    assert log_path.exists()
    assert "Hello pyMAVLinCS logger" in log_path.read_text(encoding="utf-8")


def test_offline_open_close_and_thread_lifecycle(tmp_path):
    # Test connection with timeout_heartbeat=0 (no SITL required), thread activity, close(), and re-open()
    mav = MAVLinCS(
        address="udpin:127.0.0.1:0",
        timeout_heartbeat=0,
        pos_rate=0,
        mavlogfile=None,
    )
    assert mav.mavthread.is_thread_active() is True
    assert mav.dialect == "ardupilotmega"
    # Before any message is received, getters return safe defaults (NaN / None / UNKNOWN)
    assert math.isnan(mav.position_gps().lat)
    assert math.isnan(mav.position_local().x)
    assert math.isnan(mav.angles().roll)
    assert math.isnan(mav.angular_rates().rollspeed)
    assert math.isnan(mav.speed().vx)
    assert math.isnan(mav.speed_module())
    assert math.isnan(mav.vfr_hud().airspeed)
    assert math.isnan(mav.airspeed())
    assert math.isnan(mav.groundspeed())
    assert math.isnan(mav.heading())
    assert math.isnan(mav.throttle())
    assert math.isnan(mav.climb_rate())
    assert math.isnan(mav.wind().speed)
    assert math.isnan(mav.nav_controller_output().xtrack_error)
    assert math.isnan(mav.ekf_status().flags)
    assert mav.airspeed_healthy() is None
    assert mav.motors_armed() is None
    assert mav.motors_disarmed() is None
    assert mav.mode() == "UNKNOWN"
    assert mav.autopilot_str() == "UNKNOWN"
    assert math.isnan(mav.autopilot_int())
    assert mav.vehicle_type_str() == "UNKNOWN"
    assert math.isnan(mav.vehicle_type_int())
    assert math.isnan(mav.vtol_state())
    assert mav.vtol_state_str() == "UNKNOWN"
    assert math.isnan(mav.landed_state())
    assert mav.landed_state_str() == "UNKNOWN"
    assert math.isnan(mav.custom_mode())
    assert math.isnan(mav.base_mode())
    assert math.isnan(mav.custom_main_mode())
    assert math.isnan(mav.custom_sub_mode())
    assert math.isnan(mav.battery_percentage())
    assert math.isnan(mav.battery_voltage())
    assert mav.gps_3d_fix() is None
    assert math.isnan(mav.servo_pwm(1))
    assert math.isnan(mav.gimbal_angles().pitch)
    assert math.isnan(mav.current_waypoint_seq())
    assert mav.is_waypoint_mission_completed() is None
    assert math.isnan(mav.home_position().latitude_home)
    assert math.isnan(mav.ekf_origin().latitude)
    assert math.isnan(mav.get_distance_with_gps_pos(0.0, 0.0))
    assert math.isnan(mav.get_distance_with_local_pos(0.0, 0.0))
    assert mav.mode_mapping() is None

    # Re-opening while still active cleanly closes the previous master socket/thread
    first_master = mav.master
    mav.open(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0)
    assert mav.master is not first_master
    assert first_master.port.fileno() == -1
    assert mav.mavthread.is_thread_active() is True

    mav.close()
    assert mav.mavthread.is_thread_active() is False
    assert mav.master is None

    # Re-open after close(), verifying open() ignores non-vehicle HEARTBEATs on compid=1
    import socket, threading
    probe_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe_sock.bind(("127.0.0.1", 0))
    udp_port = probe_sock.getsockname()[1]
    probe_sock.close()

    def send_heartbeats():
        time.sleep(0.08)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            gcs_mav = mavutil.mavlink.MAVLink(None, srcSystem=99, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
            veh_mav = mavutil.mavlink.MAVLink(None, srcSystem=42, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
            gcs_hb = gcs_mav.heartbeat_encode(
                mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0
            ).pack(gcs_mav)
            veh_hb = veh_mav.heartbeat_encode(
                mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0, 4
            ).pack(veh_mav)
            s.sendto(gcs_hb, ("127.0.0.1", udp_port))
            time.sleep(0.03)
            s.sendto(veh_hb, ("127.0.0.1", udp_port))
        finally:
            s.close()

    sender = threading.Thread(target=send_heartbeats, daemon=True)
    sender.start()
    mav.open(address=f"udpin:127.0.0.1:{udp_port}", timeout_heartbeat=2.0, pos_rate=0)
    sender.join(timeout=2.0)
    assert mav.master.target_system == 42
    assert mav.mavthread.is_thread_active() is True
    mav.close()
    assert mav.mavthread.is_thread_active() is False

    # Context manager (__enter__ / __exit__) closes connection on normal exit and on exception
    with MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None) as ctx_mav:
        assert ctx_mav.mavthread.is_thread_active() is True
    assert ctx_mav.mavthread.is_thread_active() is False

    with pytest.raises(RuntimeError, match="boom"):
        with MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None) as err_mav:
            assert err_mav.mavthread.is_thread_active() is True
            raise RuntimeError("boom")
    assert err_mav.mavthread.is_thread_active() is False


def test_upload_mission_offline_handshake_and_retries():
    # Initialize an offline MAVLinCS instance without waiting for a heartbeat
    mav = MAVLinCS(
        address="udpin:127.0.0.1:0",
        timeout_heartbeat=0,
        pos_rate=0,
        mavlogfile=None,
    )
    try:
        # 1. Input validation edge cases
        assert mav.upload_mission([], clear_existing=False) is False
        assert mav.upload_mission([{"x": 1.0, "y": 2.0}], clear_existing=False) is False
        assert mav.upload_mission([(16, 1.0)], clear_existing=False) is False
        assert mav.upload_mission([12345], clear_existing=False) is False
        assert mav.upload_mission([(16, 0.0, 0.0, 10.0)], clear_existing=False, timeout=0) is False

        # 2. Simulate an autopilot responding to MISSION_COUNT & MISSION_ITEM_INT
        #    Including a simulated dropped first MISSION_COUNT to test automatic retry!
        sent_messages = []
        count_attempts = 0
        item1_attempts = 0
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

        def push_incoming(msg):
            msg.pack(ap_mav)
            msg._timestamp = time.time()
            mav.mavthread.push_msg(msg)

        def on_gcs_send(m):
            nonlocal count_attempts, item1_attempts
            sent_messages.append(m)
            mtype = m.get_type()
            if mtype == "MISSION_CLEAR_ALL":
                ack = ap_mav.mission_ack_encode(
                    mav.master.source_system,
                    mav.master.source_component,
                    mavutil.mavlink.MAV_MISSION_ACCEPTED,
                    mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                )
                push_incoming(ack)
            elif mtype == "MISSION_COUNT":
                count_attempts += 1
                # Drop the 1st MISSION_COUNT to trigger a retry, respond on the 2nd
                if count_attempts >= 2:
                    req0 = ap_mav.mission_request_encode(
                        mav.master.source_system,
                        mav.master.source_component,
                        0,
                        mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                    )
                    push_incoming(req0)
            elif mtype == "MISSION_ITEM_INT":
                if m.seq == 0:
                    req1 = ap_mav.mission_request_int_encode(
                        mav.master.source_system,
                        mav.master.source_component,
                        1,
                        mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                    )
                    push_incoming(req1)
                elif m.seq == 1:
                    item1_attempts += 1
                    # Drop the 1st transmission of seq=1 to trigger a retry, accept on the 2nd
                    if item1_attempts >= 2:
                        req2 = ap_mav.mission_request_int_encode(
                            mav.master.source_system,
                            mav.master.source_component,
                            2,
                            mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                        )
                        push_incoming(req2)
                elif m.seq == 2:
                    req3 = ap_mav.mission_request_int_encode(
                        mav.master.source_system,
                        mav.master.source_component,
                        3,
                        mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                    )
                    push_incoming(req3)
                elif m.seq == 3:
                    ack = ap_mav.mission_ack_encode(
                        mav.master.source_system,
                        mav.master.source_component,
                        mavutil.mavlink.MAV_MISSION_ACCEPTED,
                        mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                    )
                    push_incoming(ack)

        mav.set_additional_send_callback(on_gcs_send)

        # Mix MissionItem, dict, and tuple formats (without any manual seq 0 HOME; ArduPilot seq 0 is prepended automatically)
        mixed_waypoints = [
            {"command": mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, "lat": 48.0, "lon": 2.0, "alt": 10.0},
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, x=48.001, y=2.001, z=15.0),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0.0, 0.0, 0.0),
        ]

        ok = mav.upload_mission(
            waypoints=mixed_waypoints,
            clear_existing=True,
            timeout=5.0,
            retry_timeout=0.05,
            max_retries=3,
        )
        assert ok is True
        assert count_attempts == 2
        assert item1_attempts == 2
        # Verify MISSION_COUNT was 4 on ArduPilot (1 auto-prepended seq 0 HOME + 3 real items)
        sent_counts = [m.count for m in sent_messages if m.get_type() == "MISSION_COUNT"]
        assert sent_counts[-1] == 4
    finally:
        mav.close()


def test_get_and_write_parameter_offline():
    mav = MAVLinCS(
        address="udpin:127.0.0.1:0",
        timeout_heartbeat=0,
        pos_rate=0,
        mavlogfile=None,
    )
    try:
        # 1. Input validation edge cases
        assert math.isnan(mav.get_parameter(""))
        assert math.isnan(mav.get_parameter("PARAM_NAME_TOO_LONG_17"))
        assert math.isnan(mav.get_parameter("SYSID_MYGCS", timeout=0))
        assert mav.write_parameter("", 1.0) is False
        assert mav.write_parameter("PARAM_NAME_TOO_LONG_17", 1.0) is False
        assert mav.write_parameter("SYSID_MYGCS", math.nan) is False
        assert mav.write_parameter("SYSID_MYGCS", math.inf) is False

        # 2. timeout_ack=0 sends PARAM_SET without waiting for confirmation
        assert mav.write_parameter("SYSID_MYGCS", 255, timeout_ack=0) is True

        # 3. Simulate autopilot parameter protocol with packet loss & read-only rejection
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        param_set_attempts = 0
        param_read_attempts = 0
        param_list_requested = False

        def push_param_value(name: str, val: float):
            pkt = ap_mav.param_value_encode(
                name.encode("ascii"),
                float(val),
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                100,
                0,
            ).pack(ap_mav)
            msg = mav.master.mav.decode(bytearray(pkt))
            mav.master.post_message(msg)

        def on_gcs_send(m):
            nonlocal param_set_attempts, param_read_attempts, param_list_requested
            mtype = m.get_type()
            if mtype == "PARAM_REQUEST_LIST":
                param_list_requested = True
                push_param_value("RTL_ALT", 1500.0)
            elif mtype == "PARAM_SET":
                pid = (m.param_id.decode("ascii", errors="ignore") if isinstance(m.param_id, bytes) else str(m.param_id)).rstrip("\x00")
                if pid == "WPNAV_SPEED":
                    param_set_attempts += 1
                    # Drop the 1st PARAM_SET to trigger a retry, confirm on the 2nd
                    if param_set_attempts >= 2:
                        push_param_value("WPNAV_SPEED", m.param_value)
                elif pid == "READONLY_PARAM":
                    # Simulate ArduPilot rejecting a read-only parameter by returning old_value=10.0
                    push_param_value("READONLY_PARAM", 10.0)
            elif mtype == "PARAM_REQUEST_READ":
                pid = (m.param_id.decode("ascii", errors="ignore") if isinstance(m.param_id, bytes) else str(m.param_id)).rstrip("\x00")
                if pid == "BATT_LOW_VOLT":
                    param_read_attempts += 1
                    # Drop the 1st PARAM_REQUEST_READ to trigger a retry, reply on the 2nd
                    if param_read_attempts >= 2:
                        push_param_value("BATT_LOW_VOLT", 10.5)

        mav.set_additional_send_callback(on_gcs_send)

        # Write parameter with retry and confirmation
        assert mav.write_parameter(
            "WPNAV_SPEED",
            500.0,
            timeout_ack=2.0,
            retry_timeout=0.05,
            max_retries=3,
        ) is True
        assert param_set_attempts == 2

        # Write read-only parameter -> returns False because confirmed value (10.0) != requested (99.0)
        assert mav.write_parameter("READONLY_PARAM", 99.0, timeout_ack=1.0) is False

        # Read parameter with retry
        val = mav.get_parameter("BATT_LOW_VOLT", timeout=2.0, retry_timeout=0.05, max_retries=3)
        assert math.isclose(val, 10.5, rel_tol=1e-5)
        assert param_read_attempts == 2

        # Subsequent call with use_cache=True returns cached value from master.param_state without network request
        assert "BATT_LOW_VOLT" in mav.master.param_state[(1, 1)].params
        cached_val = mav.get_parameter("BATT_LOW_VOLT", use_cache=True)
        assert math.isclose(cached_val, 10.5, rel_tol=1e-5)
        assert param_read_attempts == 2

        # Request all parameters to populate cache
        assert mav.request_all_parameters() is True
        assert param_list_requested is True
        assert math.isclose(mav.get_parameter("RTL_ALT", use_cache=True), 1500.0, rel_tol=1e-5)
    finally:
        mav.close()


def test_parameter_bitmask_precision_and_cache_safety_offline():
    """Tests exact integer/bitmask verification, cache preservation on timeouts, and component-scoped param_count."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        cam = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_CAMERA)
        reply_mode = {"active": True, "bitmask_reply": 176126}

        def push(sender, name: str, val: float, count: int, idx: int):
            pkt = sender.param_value_encode(
                name.encode("ascii"), float(val), mavutil.mavlink.MAV_PARAM_TYPE_REAL32, count, idx
            ).pack(sender)
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)

        def on_send(m):
            if not reply_mode["active"]:
                return
            mtype = m.get_type()
            if mtype == "PARAM_SET":
                pid = (m.param_id.decode("ascii", errors="ignore") if isinstance(m.param_id, bytes) else str(m.param_id)).rstrip("\x00")
                if pid == "LOG_BITMASK":
                    push(ap, pid, reply_mode["bitmask_reply"], 2, 0)
                elif pid == "PILOT_THR_FILT":
                    push(ap, pid, m.param_value, 2, 1)
            elif mtype == "PARAM_REQUEST_LIST":
                push(ap, "LOG_BITMASK", 176127, 2, 0)
                push(ap, "PILOT_THR_FILT", 0.1, 2, 1)

        mav.set_additional_send_callback(on_send)

        # 1. Bitmask 1-bit mismatch (176126 vs 176127) must fail; exact match & float32 0.1 must succeed
        assert mav.write_parameter("LOG_BITMASK", 176127, timeout_ack=0.5) is False
        reply_mode["bitmask_reply"] = 176127
        assert mav.write_parameter("LOG_BITMASK", 176127, timeout_ack=0.5) is True
        assert mav.write_parameter("PILOT_THR_FILT", 0.1, timeout_ack=0.5) is True

        # 2. Failed get_all_parameters() / timed-out write_parameter() must NOT wipe previously cached table
        table = mav.get_all_parameters(timeout=1.0)
        assert table == {"LOG_BITMASK": 176127.0, "PILOT_THR_FILT": pytest.approx(0.1, rel=1e-6)}
        reply_mode["active"] = False
        assert mav.write_parameter("LOG_BITMASK", 0, timeout_ack=0.05, retry_timeout=0.04, max_retries=0) is False
        assert mav.get_all_parameters(timeout=0.05, retry_timeout=0.04, max_retries=0, use_cache=False) is None
        assert mav.get_all_parameters(timeout=0, use_cache=True) == table

        # 3. Companion PARAM_VALUE(param_count=1) must not spoof autopilot param_count; autopilot count change invalidates cache
        push(cam, "CAM_MODE", 1.0, 1, 0)
        assert mav.get_all_parameters(timeout=0, use_cache=True) == table
        push(ap, "LOG_BITMASK", 176127, 5, 65535)
        assert mav.get_all_parameters(timeout=0, use_cache=True) is None
        push(ap, "LOG_BITMASK", 176127, 1, 65535)
        assert mav.get_all_parameters(timeout=0, use_cache=True) is None
    finally:
        mav.close()


def test_landing_and_return_path_commands_offline():
    mav = MAVLinCS(
        address="udpin:127.0.0.1:0",
        timeout_heartbeat=0,
        pos_rate=0,
        mavlogfile=None,
    )
    try:
        # Invalid altitude validation on do_go_around
        assert mav.do_go_around(altitude=-5.0) is False
        assert mav.do_go_around(altitude=math.nan) is False
        assert mav.do_go_around(altitude=math.inf) is False

        # Simulate autopilot COMMAND_ACK responses
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        recorded_cmds = []

        def push_ack(command: int, result: int):
            ack = ap_mav.command_ack_encode(
                command,
                result,
                0,
                0,
                mav.master.source_system,
                mav.master.source_component,
            )
            ack.pack(ap_mav)
            ack._timestamp = time.time()
            mav.mavthread.push_msg(ack)

        def on_gcs_send(m):
            if m.get_type() == "COMMAND_LONG":
                recorded_cmds.append((m.command, m.param1))
                if m.command == mavutil.mavlink.MAV_CMD_DO_RETURN_PATH_START:
                    push_ack(m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED)
                elif m.command == mavutil.mavlink.MAV_CMD_DO_LAND_START:
                    push_ack(m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED)
                elif m.command == mavutil.mavlink.MAV_CMD_DO_GO_AROUND:
                    # Accept non-zero altitude, refuse zero altitude to test both branches
                    res = (
                        mavutil.mavlink.MAV_RESULT_ACCEPTED
                        if m.param1 > 0
                        else mavutil.mavlink.MAV_RESULT_FAILED
                    )
                    push_ack(m.command, res)

        mav.set_additional_send_callback(on_gcs_send)

        assert mav.do_return_path_start(timeout_ack=1.0) is True
        assert mav.do_land_start(timeout_ack=1.0) is True
        assert mav.do_go_around(altitude=50.0, timeout_ack=1.0) is True
        assert mav.do_go_around(altitude=0.0, timeout_ack=1.0) is False

        assert recorded_cmds == [
            (mavutil.mavlink.MAV_CMD_DO_RETURN_PATH_START, 0.0),
            (mavutil.mavlink.MAV_CMD_DO_LAND_START, 0.0),
            (mavutil.mavlink.MAV_CMD_DO_GO_AROUND, 50.0),
            (mavutil.mavlink.MAV_CMD_DO_GO_AROUND, 0.0),
        ]
    finally:
        mav.close()


def test_land_vehicle_types_offline():
    """Tests land() offline across Multirotor (LAND), VTOL/QuadPlane (QLAND), and Fixed-Wing (DO_LAND_START -> AUTO / AUTOLAND fallback)."""
    scenarios = [
        # (mav_type, vtol_state, accept_do_land_start, accept_autoland, expected_result, expected_cmds, expected_final_mode)
        (
            mavutil.mavlink.MAV_TYPE_QUADROTOR,
            mavutil.mavlink.MAV_VTOL_STATE_MC,  # ArduCopter reports MAV_VTOL_STATE_MC in EXTENDED_SYS_STATE
            False,
            False,
            True,
            [(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 9.0)],  # Copter LAND = 9
            "LAND",
        ),
        (
            mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR,
            mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
            False,
            False,
            True,
            [(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 20.0)],  # Plane QLAND = 20
            "QLAND",
        ),
        (
            getattr(mavutil.mavlink, "MAV_TYPE_VTOL_TAILSITTER", mavutil.mavlink.MAV_TYPE_VTOL_RESERVED2),
            mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
            False,
            False,
            True,
            [(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 20.0)],  # Plane QLAND = 20 (mapped via Fixed-Wing fallback)
            "QLAND",
        ),
        (
            mavutil.mavlink.MAV_TYPE_FIXED_WING,
            mavutil.mavlink.MAV_VTOL_STATE_FW,  # QuadPlane with Q_MAV_TYPE=0 detected via EXTENDED_SYS_STATE
            False,
            False,
            True,
            [(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 20.0)],  # Plane QLAND = 20
            "QLAND",
        ),
        (
            mavutil.mavlink.MAV_TYPE_FIXED_WING,
            mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
            True,  # Mission contains DO_LAND_START
            False,
            True,
            [(mavutil.mavlink.MAV_CMD_DO_LAND_START, 0.0)],  # DO_LAND_START -> AUTO (10)
            "AUTO",
        ),
        (
            mavutil.mavlink.MAV_TYPE_FIXED_WING,
            mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
            False,  # No DO_LAND_START in mission -> fallback to AUTOLAND (26)
            True,
            True,
            [
                (mavutil.mavlink.MAV_CMD_DO_LAND_START, 0.0),
                (mavutil.mavlink.MAV_CMD_DO_SET_MODE, 26.0),
            ],
            "AUTOLAND",
        ),
        (
            mavutil.mavlink.MAV_TYPE_FIXED_WING,
            mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
            False,  # Both DO_LAND_START and AUTOLAND refused -> returns False
            False,
            False,
            [
                (mavutil.mavlink.MAV_CMD_DO_LAND_START, 0.0),
                (mavutil.mavlink.MAV_CMD_DO_SET_MODE, 26.0),
            ],
            "GUIDED",
        ),
    ]

    for mav_type, vtol_state, accept_dls, accept_autoland, expected_ok, expected_cmds, expected_mode in scenarios:
        mav = MAVLinCS(
            address="udpin:127.0.0.1:0",
            timeout_heartbeat=0,
            pos_rate=0,
            mavlogfile=None,
        )
        try:
            mav.master.target_system = 1
            ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
            recorded_cmds = []

            def inject(msg):
                pkt = msg.pack(ap_mav)
                decoded = mav.master.mav.decode(bytearray(pkt))
                decoded._timestamp = time.time()
                mav.master.post_message(decoded)
                mav.mavthread.push_msg(decoded)

            def send_hb(custom_mode: int, armed: bool):
                base_mode = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                if armed:
                    base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                inject(ap_mav.heartbeat_encode(
                    mav_type,
                    mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                    base_mode,
                    custom_mode,
                    mavutil.mavlink.MAV_STATE_ACTIVE,
                ))

            # Initial armed heartbeat in GUIDED mode (4 for Copter, 15 for Plane/VTOL)
            guided_mode_id = 4 if mav_type == mavutil.mavlink.MAV_TYPE_QUADROTOR else 15
            send_hb(guided_mode_id, armed=True)
            inject(ap_mav.extended_sys_state_encode(
                vtol_state,
                mavutil.mavlink.MAV_LANDED_STATE_IN_AIR,
            ))

            def on_gcs_send(m):
                if m.get_type() != "COMMAND_LONG":
                    return
                recorded_cmds.append((m.command, m.param2))
                if m.command == mavutil.mavlink.MAV_CMD_DO_LAND_START:
                    if accept_dls:
                        inject(ap_mav.command_ack_encode(
                            m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                            mav.master.source_system, mav.master.source_component,
                        ))
                        # Switch to AUTO (10) and simulate touchdown + disarm
                        send_hb(10, armed=False)
                    else:
                        inject(ap_mav.command_ack_encode(
                            m.command, mavutil.mavlink.MAV_RESULT_FAILED, 0, 0,
                            mav.master.source_system, mav.master.source_component,
                        ))
                elif m.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                    target_mode = int(m.param2)
                    if target_mode == 26 and not accept_autoland:
                        inject(ap_mav.command_ack_encode(
                            m.command, mavutil.mavlink.MAV_RESULT_FAILED, 0, 0,
                            mav.master.source_system, mav.master.source_component,
                        ))
                    else:
                        inject(ap_mav.command_ack_encode(
                            m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                            mav.master.source_system, mav.master.source_component,
                        ))
                        send_hb(target_mode, armed=False)

            mav.set_additional_send_callback(on_gcs_send)

            result = mav.land(timeout_ack=1.0, timeout_set_mode=1.0, timeout_land=2.0)
            assert result is expected_ok
            assert recorded_cmds == expected_cmds
            assert mav.mode() == expected_mode
        finally:
            mav.close()


def test_takeoff_vehicle_types_offline():
    """Tests takeoff() offline across Multirotor (GUIDED+NAV_TAKEOFF), VTOL/QuadPlane (GUIDED+NAV_TAKEOFF/goto), and Fixed-Wing (TKOFF_ALT/TKOFF_LVL_PITCH + TAKEOFF mode)."""
    # 1. Invalid inputs
    mav_inv = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        assert mav_inv.takeoff(0.0) is False
        assert mav_inv.takeoff(-5.0) is False
        assert mav_inv.takeoff(math.nan) is False
        assert mav_inv.takeoff(math.inf) is False
        assert mav_inv.takeoff(10.0, pitch=math.nan) is False
    finally:
        mav_inv.close()

    def run_takeoff_case(
        mav_type: int,
        vtol_state: int,
        landed_state: int,
        altitude: float,
        pitch: float,
        final_rel_alt: float,
        accept_tkoff_alt: bool = True,
        update_tkoff_params: bool = False,
        start_rel_alt: float|None = None,
    ):
        mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
        try:
            mav.master.target_system = 1
            ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
            recorded_cmds = []
            recorded_params = {}
            recorded_gotos = []

            def inject(msg):
                pkt = msg.pack(ap_mav)
                decoded = mav.master.mav.decode(bytearray(pkt))
                decoded._timestamp = time.time()
                mav.master.post_message(decoded)
                mav.mavthread.push_msg(decoded)

            def send_hb(custom_mode: int):
                inject(ap_mav.heartbeat_encode(
                    mav_type,
                    mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
                    custom_mode,
                    mavutil.mavlink.MAV_STATE_ACTIVE,
                ))

            def send_gps(rel_alt_m: float):
                inject(ap_mav.global_position_int_encode(
                    1000, int(48.0 * 1e7), int(2.0 * 1e7), int(rel_alt_m * 1000), int(rel_alt_m * 1000), 0, 0, 0, 0
                ))

            # Initial heartbeat in STABILIZE (0 for Copter, 2 for Plane/VTOL) so mode switch is also verified
            init_mode = 0 if mav_type == mavutil.mavlink.MAV_TYPE_QUADROTOR else 2
            send_hb(init_mode)
            init_alt = start_rel_alt if start_rel_alt is not None else (0.0 if landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND else 10.0)
            send_gps(init_alt)
            inject(ap_mav.extended_sys_state_encode(vtol_state, landed_state))

            def on_gcs_send(m):
                mtype = m.get_type()
                if mtype == "PARAM_SET":
                    pid = (m.param_id.decode("ascii", errors="ignore") if isinstance(m.param_id, bytes) else str(m.param_id)).rstrip("\x00")
                    recorded_params[pid] = m.param_value
                    if pid == "TKOFF_ALT" and not accept_tkoff_alt:
                        inject(ap_mav.param_value_encode(pid.encode("ascii"), 50.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32, 100, 0))
                    else:
                        inject(ap_mav.param_value_encode(pid.encode("ascii"), m.param_value, mavutil.mavlink.MAV_PARAM_TYPE_REAL32, 100, 0))
                elif mtype == "SET_POSITION_TARGET_GLOBAL_INT":
                    recorded_gotos.append(m.alt)
                    send_gps(final_rel_alt)
                elif mtype == "COMMAND_LONG":
                    recorded_cmds.append((m.command, m.param1, m.param2, m.param7))
                    if m.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                        target_mode = int(m.param2)
                        inject(ap_mav.command_ack_encode(
                            m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                            mav.master.source_system, mav.master.source_component,
                        ))
                        send_hb(target_mode)
                        if target_mode == 13:  # ArduPlane TAKEOFF mode
                            send_gps(final_rel_alt)
                    elif m.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                        inject(ap_mav.command_ack_encode(
                            m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                            mav.master.source_system, mav.master.source_component,
                        ))
                        send_gps(final_rel_alt)

            mav.set_additional_send_callback(on_gcs_send)
            ok = mav.takeoff(
                altitude=altitude,
                pitch=pitch,
                precision=1.0,
                timeout_ack=1.0,
                timeout_set_mode=1.0,
                timeout_takeoff=2.0,
                update_tkoff_params=update_tkoff_params,
            )
            return ok, mav.mode(), recorded_cmds, recorded_params, recorded_gotos
        finally:
            mav.close()

    # 2. Multirotor (ArduCopter reports MAV_VTOL_STATE_MC) on ground -> GUIDED + MAV_CMD_NAV_TAKEOFF
    ok, mode, cmds, params, gotos = run_takeoff_case(
        mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_VTOL_STATE_MC,
        mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND, altitude=12.0, pitch=0.0, final_rel_alt=12.0
    )
    assert ok is True and mode == "GUIDED" and params == {} and gotos == []
    assert cmds == [
        (mavutil.mavlink.MAV_CMD_DO_SET_MODE, float(mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), 4.0, 0.0),
        (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0.0, 0.0, 12.0),
    ]

    # 3. VTOL QuadPlane (MAV_TYPE_VTOL_QUADROTOR) on ground -> GUIDED + MAV_CMD_NAV_TAKEOFF (pitch forced to 0)
    ok, mode, cmds, params, gotos = run_takeoff_case(
        mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR, mavutil.mavlink.MAV_VTOL_STATE_MC,
        mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND, altitude=20.0, pitch=15.0, final_rel_alt=20.0
    )
    assert ok is True and mode == "GUIDED" and params == {} and gotos == []
    assert cmds == [
        (mavutil.mavlink.MAV_CMD_DO_SET_MODE, float(mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), 15.0, 0.0),
        (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0.0, 0.0, 20.0),
    ]

    # 3b. QuadPlane on ground with non-zero start_rel_alt (5m above HOME): climbs by +15m to 20m rel_alt
    ok, mode, cmds, params, gotos = run_takeoff_case(
        mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR, mavutil.mavlink.MAV_VTOL_STATE_MC,
        mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND, altitude=15.0, pitch=0.0, final_rel_alt=20.0, start_rel_alt=5.0
    )
    assert ok is True and mode == "GUIDED" and cmds[-1] == (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0.0, 0.0, 15.0)

    # 4. QuadPlane reporting MAV_TYPE_FIXED_WING (Q_MAV_TYPE=0) + vtol_state=MC -> detected as VTOL -> GUIDED + NAV_TAKEOFF
    ok, mode, cmds, params, gotos = run_takeoff_case(
        mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_VTOL_STATE_MC,
        mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND, altitude=25.0, pitch=0.0, final_rel_alt=25.0
    )
    assert ok is True and mode == "GUIDED" and params == {} and gotos == []
    assert cmds == [
        (mavutil.mavlink.MAV_CMD_DO_SET_MODE, float(mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), 15.0, 0.0),
        (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0.0, 0.0, 25.0),
    ]

    # 5. VTOL already airborne -> GUIDED + SET_POSITION_TARGET_GLOBAL_INT (no NAV_TAKEOFF)
    ok, mode, cmds, params, gotos = run_takeoff_case(
        mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR, mavutil.mavlink.MAV_VTOL_STATE_MC,
        mavutil.mavlink.MAV_LANDED_STATE_IN_AIR, altitude=30.0, pitch=0.0, final_rel_alt=30.0
    )
    assert ok is True and mode == "GUIDED" and gotos == [30.0]
    assert cmds == [
        (mavutil.mavlink.MAV_CMD_DO_SET_MODE, float(mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), 15.0, 0.0),
    ]

    # 6. Pure Fixed-Wing default (update_tkoff_params=False) -> does NOT modify TKOFF_ALT / TKOFF_LVL_PITCH, enters TAKEOFF mode
    ok, mode, cmds, params, gotos = run_takeoff_case(
        mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
        mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND, altitude=40.0, pitch=15.0, final_rel_alt=42.0
    )
    assert ok is True and mode == "TAKEOFF" and gotos == [] and params == {}
    assert cmds == [
        (mavutil.mavlink.MAV_CMD_DO_SET_MODE, float(mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), 13.0, 0.0),
    ]

    # 7. Pure Fixed-Wing with update_tkoff_params=True & pitch=15 -> writes TKOFF_ALT & TKOFF_LVL_PITCH, enters TAKEOFF mode
    ok, mode, cmds, params, gotos = run_takeoff_case(
        mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
        mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND, altitude=40.0, pitch=15.0, final_rel_alt=42.0,
        update_tkoff_params=True
    )
    assert ok is True and mode == "TAKEOFF" and gotos == []
    assert params == {"TKOFF_ALT": 40.0, "TKOFF_LVL_PITCH": 15.0}

    # 8. Pure Fixed-Wing with update_tkoff_params=True & pitch=0 -> writes only TKOFF_ALT (preserves autopilot TKOFF_LVL_PITCH)
    ok, mode, cmds, params, gotos = run_takeoff_case(
        mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
        mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND, altitude=35.0, pitch=0.0, final_rel_alt=35.0,
        update_tkoff_params=True
    )
    assert ok is True and mode == "TAKEOFF" and params == {"TKOFF_ALT": 35.0}

    # 9. Pure Fixed-Wing with update_tkoff_params=True and negative pitch or refused TKOFF_ALT -> returns False
    ok, _, _, _, _ = run_takeoff_case(
        mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
        mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND, altitude=40.0, pitch=-5.0, final_rel_alt=40.0,
        update_tkoff_params=True
    )
    assert ok is False
    ok, _, _, _, _ = run_takeoff_case(
        mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
        mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND, altitude=40.0, pitch=15.0, final_rel_alt=40.0,
        accept_tkoff_alt=False, update_tkoff_params=True
    )
    assert ok is False

    # 10. ArduCopter ground takeoff with rangefinder AGL offset: completes on EXTENDED_SYS_STATE TAKEOFF -> IN_AIR
    mav_rf = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav_rf.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

        def push(msg):
            decoded = mav_rf.master.mav.parse_char(msg.pack(ap))
            mav_rf.master.post_message(decoded)
            mav_rf.mavthread.push_msg(decoded)

        push(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
            4, mavutil.mavlink.MAV_STATE_ACTIVE,
        ))
        push(ap.global_position_int_encode(0, int(48.0 * 1e7), int(2.0 * 1e7), 0, 0, 0, 0, 0, 0))
        push(ap.extended_sys_state_encode(mavutil.mavlink.MAV_VTOL_STATE_MC, mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND))

        def on_send(m):
            if m.get_type() == "COMMAND_LONG" and m.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                push(ap.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav_rf.master.source_system, mav_rf.master.source_component,
                ))
                # Simulate rangefinder AGL takeoff hovering at 7.5m rel_alt (target was 10m AGL)
                push(ap.global_position_int_encode(0, int(48.0 * 1e7), int(2.0 * 1e7), 7500, 7500, 0, 0, 0, 0))
                push(ap.extended_sys_state_encode(mavutil.mavlink.MAV_VTOL_STATE_MC, mavutil.mavlink.MAV_LANDED_STATE_TAKEOFF))
                def finish_takeoff():
                    time.sleep(0.08)
                    push(ap.extended_sys_state_encode(mavutil.mavlink.MAV_VTOL_STATE_MC, mavutil.mavlink.MAV_LANDED_STATE_IN_AIR))
                import threading
                threading.Thread(target=finish_takeoff, daemon=True).start()

        mav_rf.set_additional_send_callback(on_send)
        assert mav_rf.takeoff(altitude=10.0, precision=0.5, timeout_ack=1.0, timeout_takeoff=1.0) is True
    finally:
        mav_rf.close()


def test_vtol_state_and_transition_offline():
    """Tests vtol_state(), vtol_state_str(), and vtol_transition() offline across ArduPilot and PX4 behaviors."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

        def inject(msg):
            pkt = msg.pack(ap_mav)
            decoded = mav.master.mav.decode(bytearray(pkt))
            decoded._timestamp = time.time()
            mav.master.post_message(decoded)
            mav.mavthread.push_msg(decoded)

        # 1. Verify vtol_state() and vtol_state_str() for all valid MAV_VTOL_STATE values
        for state_val, state_name in [
            (mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED, "MAV_VTOL_STATE_UNDEFINED"),
            (mavutil.mavlink.MAV_VTOL_STATE_TRANSITION_TO_FW, "MAV_VTOL_STATE_TRANSITION_TO_FW"),
            (mavutil.mavlink.MAV_VTOL_STATE_TRANSITION_TO_MC, "MAV_VTOL_STATE_TRANSITION_TO_MC"),
            (mavutil.mavlink.MAV_VTOL_STATE_MC, "MAV_VTOL_STATE_MC"),
            (mavutil.mavlink.MAV_VTOL_STATE_FW, "MAV_VTOL_STATE_FW"),
        ]:
            inject(ap_mav.extended_sys_state_encode(state_val, mavutil.mavlink.MAV_LANDED_STATE_IN_AIR))
            assert mav.vtol_state() == state_val
            assert mav.vtol_state_str() == state_name

        # 2. Invalid target states (including strings and bools) & invalid timeout_transition must be rejected before sending
        for bad_state in (
            mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
            mavutil.mavlink.MAV_VTOL_STATE_TRANSITION_TO_FW,
            mavutil.mavlink.MAV_VTOL_STATE_TRANSITION_TO_MC,
            99,
            "FW",
            "MC",
            "INVALID",
            True,
            False,
        ):
            assert mav.vtol_transition(bad_state) is False
        assert mav.vtol_transition(mavutil.mavlink.MAV_VTOL_STATE_FW, timeout_transition=-1.0) is False
        assert mav.vtol_transition(mavutil.mavlink.MAV_VTOL_STATE_FW, timeout_transition=math.nan) is False

        # 3. Simulate ArduPlane QuadPlane in AUTO mode
        inject(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR,
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
            10,  # AUTO
            mavutil.mavlink.MAV_STATE_ACTIVE,
        ))
        inject(ap_mav.extended_sys_state_encode(
            mavutil.mavlink.MAV_VTOL_STATE_MC,
            mavutil.mavlink.MAV_LANDED_STATE_IN_AIR,
        ))

        recorded = []
        ack_result = [mavutil.mavlink.MAV_RESULT_ACCEPTED]
        auto_complete = [True]

        def on_gcs_send(m):
            if m.get_type() == "COMMAND_LONG" and m.command == mavutil.mavlink.MAV_CMD_DO_VTOL_TRANSITION:
                recorded.append((m.param1, m.param2))
                inject(ap_mav.command_ack_encode(
                    m.command, ack_result[0], 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))
                if ack_result[0] == mavutil.mavlink.MAV_RESULT_ACCEPTED and auto_complete[0]:
                    target = int(m.param1)
                    in_prog = (
                        mavutil.mavlink.MAV_VTOL_STATE_TRANSITION_TO_FW
                        if target == mavutil.mavlink.MAV_VTOL_STATE_FW
                        else mavutil.mavlink.MAV_VTOL_STATE_TRANSITION_TO_MC
                    )
                    inject(ap_mav.extended_sys_state_encode(in_prog, mavutil.mavlink.MAV_LANDED_STATE_IN_AIR))
                    inject(ap_mav.extended_sys_state_encode(target, mavutil.mavlink.MAV_LANDED_STATE_IN_AIR))

        mav.set_additional_send_callback(on_gcs_send)

        # ArduPilot resets force_immediate (param2=0) + waits for FW completion
        assert mav.vtol_transition(mavutil.mavlink.MAV_VTOL_STATE_FW, force_immediate=True, timeout_ack=1.0, timeout_transition=2.0) is True
        assert mav.vtol_state() == mavutil.mavlink.MAV_VTOL_STATE_FW
        assert recorded[-1] == (float(mavutil.mavlink.MAV_VTOL_STATE_FW), 0.0)

        # Transition back to MC using enum int + timeout_transition=0 (immediate return after ACK)
        assert mav.vtol_transition(mavutil.mavlink.MAV_VTOL_STATE_MC, timeout_ack=1.0, timeout_transition=0) is True
        assert recorded[-1] == (float(mavutil.mavlink.MAV_VTOL_STATE_MC), 0.0)

        # Timeout while waiting for transition that never completes
        auto_complete[0] = False
        inject(ap_mav.extended_sys_state_encode(
            mavutil.mavlink.MAV_VTOL_STATE_MC,
            mavutil.mavlink.MAV_LANDED_STATE_IN_AIR,
        ))
        assert mav.vtol_transition(mavutil.mavlink.MAV_VTOL_STATE_FW, timeout_ack=1.0, timeout_transition=0.15) is False

        # Refused ACK returns False
        ack_result[0] = mavutil.mavlink.MAV_RESULT_FAILED
        assert mav.vtol_transition(mavutil.mavlink.MAV_VTOL_STATE_FW, timeout_ack=1.0) is False

        # 4. Simulate PX4 autopilot: force_immediate=True preserves param2=1.0
        ack_result[0] = mavutil.mavlink.MAV_RESULT_ACCEPTED
        auto_complete[0] = True
        inject(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR,
            mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
            0,
            mavutil.mavlink.MAV_STATE_ACTIVE,
        ))
        assert mav.vtol_transition(mavutil.mavlink.MAV_VTOL_STATE_MC, force_immediate=True, timeout_ack=1.0, timeout_transition=1.0) is True
        assert recorded[-1] == (float(mavutil.mavlink.MAV_VTOL_STATE_MC), 1.0)
    finally:
        mav.close()


def test_quadplane_qmode_detection_without_extended_sys_state_offline():
    """Tests _is_vtol_and_fixed_wing() Q-mode fallback on QuadPlane (Q_MAV_TYPE=0) before EXTENDED_SYS_STATE arrives."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

        def inject(msg):
            decoded = mav.master.mav.parse_char(msg.pack(ap_mav))
            mav.master.post_message(decoded)

        # QuadPlane with Q_MAV_TYPE=0 (MAV_TYPE_FIXED_WING) in QLOITER(19), no EXTENDED_SYS_STATE yet
        inject(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 19, mavutil.mavlink.MAV_STATE_ACTIVE,
        ))
        assert mav._is_vtol_and_fixed_wing(1) == (True, False)

        # Pure Fixed-Wing in FBWA(5) with no EXTENDED_SYS_STATE -> fixed-wing
        inject(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 5, mavutil.mavlink.MAV_STATE_ACTIVE,
        ))
        assert mav._is_vtol_and_fixed_wing(1) == (False, True)

        # Once EXTENDED_SYS_STATE arrives with MAV_VTOL_STATE_MC, detected as VTOL even in FBWA
        inject(ap_mav.extended_sys_state_encode(mavutil.mavlink.MAV_VTOL_STATE_MC, mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND))
        assert mav._is_vtol_and_fixed_wing(1) == (True, False)
    finally:
        mav.close()


def test_mode_and_mode_mapping_fallbacks_offline():
    """Tests mode() and mode_mapping() fallbacks for ArduPilot VTOL and Copter MAV_TYPEs not in pymavlink's default map."""
    cases = [
        (mavutil.mavlink.MAV_TYPE_VTOL_RESERVED2, 20, "QLAND", "AUTOLAND"),
    ]
    if hasattr(mavutil.mavlink, "MAV_TYPE_VTOL_GYRODYNE"):
        cases.append((mavutil.mavlink.MAV_TYPE_VTOL_GYRODYNE, 20, "QLAND", "AUTOLAND"))
    if hasattr(mavutil.mavlink, "MAV_TYPE_GENERIC_MULTIROTOR"):
        cases.append((mavutil.mavlink.MAV_TYPE_GENERIC_MULTIROTOR, 9, "LAND", "GUIDED"))

    for mav_type, custom_mode, expected_mode, extra_mode in cases:
        mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
        try:
            mav.master.target_system = 1
            ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

            def inject(msg):
                pkt = msg.pack(ap_mav)
                decoded = mav.master.mav.decode(bytearray(pkt))
                decoded._timestamp = time.time()
                mav.master.post_message(decoded)

            # 1. HIGH_LATENCY2 fallback (before any HEARTBEAT is received)
            inject(ap_mav.high_latency2_encode(
                0, mav_type, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, custom_mode,
                *([0] * 23)
            ))
            assert mav.mode() == expected_mode

            # 2. HEARTBEAT mode() and mode_mapping()
            inject(ap_mav.heartbeat_encode(
                mav_type,
                mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                custom_mode,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            ))
            assert mav.mode() == expected_mode
            mapping = mav.mode_mapping()
            assert mapping is not None
            assert expected_mode in mapping and extra_mode in mapping
            assert mapping[expected_mode] == custom_mode
        finally:
            mav.close()


def test_arm_non_armable_modes_offline():
    """Tests arm() mode checks for ArduPlane/QuadPlane (INITIALISING, QLAND, QRTL, AUTOTUNE) and ArduCopter (AUTO_RTL, AUTOTUNE, FLIP, SYSTEMID, AVOID_ADSB, AUTOROTATE)."""
    def run_arm_case(mav_type: int, init_mode_id: int):
        mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
        try:
            mav.master.target_system = 1
            ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
            recorded_cmds = []

            def inject(msg):
                pkt = msg.pack(ap_mav)
                decoded = mav.master.mav.decode(bytearray(pkt))
                decoded._timestamp = time.time()
                mav.master.post_message(decoded)
                mav.mavthread.push_msg(decoded)

            def send_hb(custom_mode: int, armed: bool = False):
                base_mode = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                if armed:
                    base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                inject(ap_mav.heartbeat_encode(
                    mav_type,
                    mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                    base_mode,
                    custom_mode,
                    mavutil.mavlink.MAV_STATE_ACTIVE,
                ))

            current_mode = [init_mode_id]
            send_hb(init_mode_id, armed=False)

            def on_gcs_send(m):
                if m.get_type() != "COMMAND_LONG":
                    return
                recorded_cmds.append((m.command, m.param2))
                inject(ap_mav.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))
                if m.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                    current_mode[0] = int(m.param2)
                    send_hb(current_mode[0], armed=False)
                elif m.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                    send_hb(current_mode[0], armed=True)

            mav.set_additional_send_callback(on_gcs_send)
            ok = mav.arm(timeout_ack=1.0, timeout_arming=1.0)
            return ok, mav.mode(), recorded_cmds
        finally:
            mav.close()

    # 1. ArduPlane INITIALISING (mode 16) -> blocked without sending any command
    ok, mode, cmds = run_arm_case(mavutil.mavlink.MAV_TYPE_FIXED_WING, 16)
    assert ok is False and mode == "INITIALISING" and cmds == []

    # 2. QuadPlane QLAND (20) and QRTL (21) -> switches to GUIDED (15) before arming
    for q_mode_id in (20, 21):
        ok, mode, cmds = run_arm_case(mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR, q_mode_id)
        assert ok is True and mode == "GUIDED"
        assert cmds == [
            (mavutil.mavlink.MAV_CMD_DO_SET_MODE, 15.0),
            (mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0),
        ]

    # 3. ArduCopter non-armable modes -> switches to GUIDED (4) before arming
    # AUTOTUNE(15), FLIP(14), SYSTEMID(25), AVOID_ADSB(19), AUTOROTATE(26), AUTO_RTL(27)
    for copter_mode_id in (14, 15, 19, 25, 26, 27):
        ok, mode, cmds = run_arm_case(mavutil.mavlink.MAV_TYPE_QUADROTOR, copter_mode_id)
        assert ok is True and mode == "GUIDED"
        assert cmds == [
            (mavutil.mavlink.MAV_CMD_DO_SET_MODE, 4.0),
            (mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0),
        ]

    # 4. ArduPlane armable modes (AUTOTUNE=8, AUTO=10, CIRCLE=1) -> arm directly without switching to GUIDED
    for plane_mode_id, expected_name in ((8, "AUTOTUNE"), (10, "AUTO"), (1, "CIRCLE")):
        ok, mode, cmds = run_arm_case(mavutil.mavlink.MAV_TYPE_FIXED_WING, plane_mode_id)
        assert ok is True and mode == expected_name
        assert cmds == [(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0)]

    # 5. ArduCopter FLOWHOLD (22) IS armable -> arms directly
    ok, mode, cmds = run_arm_case(mavutil.mavlink.MAV_TYPE_QUADROTOR, 22)
    assert ok is True and mode == "FLOWHOLD"
    assert cmds == [(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0)]

    # 6. Rover: RTL(11)/SMART_RTL(12) switch to GUIDED(15); AUTO(10)/FOLLOW(6) arm directly
    for rover_non_armable in (11, 12):
        ok, mode, cmds = run_arm_case(mavutil.mavlink.MAV_TYPE_GROUND_ROVER, rover_non_armable)
        assert ok is True and mode == "GUIDED"
        assert cmds == [(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 15.0), (mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0)]
    for rover_armable in (10, 6):
        ok, _, cmds = run_arm_case(mavutil.mavlink.MAV_TYPE_GROUND_ROVER, rover_armable)
        assert ok is True and cmds == [(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0)]

    # 7. ArduSub: all modes arm directly (e.g., AUTO=3)
    ok, mode, cmds = run_arm_case(mavutil.mavlink.MAV_TYPE_SUBMARINE, 3)
    assert ok is True and mode == "AUTO"
    assert cmds == [(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0)]


def test_aeronautical_and_flight_status_telemetry_offline():
    """Tests landed_state(), landed_state_str(), nav_controller_output(), airspeed_healthy(), and ekf_status() offline."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

        def inject(msg):
            pkt = msg.pack(ap_mav)
            decoded = mav.master.mav.decode(bytearray(pkt))
            decoded._timestamp = time.time()
            mav.master.post_message(decoded)

        # 1. landed_state() & landed_state_str()
        for val, name in [
            (mavutil.mavlink.MAV_LANDED_STATE_UNDEFINED, "MAV_LANDED_STATE_UNDEFINED"),
            (mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND, "MAV_LANDED_STATE_ON_GROUND"),
            (mavutil.mavlink.MAV_LANDED_STATE_IN_AIR, "MAV_LANDED_STATE_IN_AIR"),
            (mavutil.mavlink.MAV_LANDED_STATE_TAKEOFF, "MAV_LANDED_STATE_TAKEOFF"),
            (mavutil.mavlink.MAV_LANDED_STATE_LANDING, "MAV_LANDED_STATE_LANDING"),
        ]:
            inject(ap_mav.extended_sys_state_encode(mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED, val))
            assert mav.landed_state() == val
            assert mav.landed_state_str() == name

        # 2. nav_controller_output()
        inject(ap_mav.nav_controller_output_encode(12.5, -3.25, 90, 95, 250, 1.5, -0.75, 4.25))
        nav = mav.nav_controller_output()
        assert math.isclose(nav.nav_roll, 12.5, rel_tol=1e-5)
        assert math.isclose(nav.nav_pitch, -3.25, rel_tol=1e-5)
        assert nav.nav_bearing == 90
        assert nav.target_bearing == 95
        assert nav.wp_dist == 250
        assert math.isclose(nav.alt_error, 1.5, rel_tol=1e-5)
        assert math.isclose(nav.aspd_error, -0.75, rel_tol=1e-5)
        assert math.isclose(nav.xtrack_error, 4.25, rel_tol=1e-5)

        # ArduPlane (FW & QuadPlane) sends aspd_error in cm/s (PR#7933) -> converted to m/s; PX4 stays m/s
        inject(ap_mav.nav_controller_output_encode(0.0, 0.0, 0, 0, 0, 0.0, 250.0, 0.0))
        for mtype, ap_type, expected_aspd in [
            (mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 2.5),
            (mavutil.mavlink.MAV_TYPE_VTOL_TILTROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 2.5),
            (mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_AUTOPILOT_PX4, 250.0),
        ]:
            inject(ap_mav.heartbeat_encode(mtype, ap_type, 0, 0, mavutil.mavlink.MAV_STATE_ACTIVE))
            assert math.isclose(mav.nav_controller_output().aspd_error, expected_aspd, rel_tol=1e-5)

        # 3. airspeed_healthy(): not present -> None, present & healthy -> True, present & unhealthy -> False
        bit = mavutil.mavlink.MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE
        inject(ap_mav.sys_status_encode(0, 0, 0, 0, 12000, -1, 100, 0, 0, 0, 0, 0, 0))
        assert mav.airspeed_healthy() is None
        inject(ap_mav.sys_status_encode(bit, bit, bit, 0, 12000, -1, 100, 0, 0, 0, 0, 0, 0))
        assert mav.airspeed_healthy() is True
        inject(ap_mav.sys_status_encode(bit, bit, 0, 0, 12000, -1, 100, 0, 0, 0, 0, 0, 0))
        assert mav.airspeed_healthy() is False

        # 4. ekf_status()
        ekf_flags = (
            mavutil.mavlink.EKF_ATTITUDE
            | mavutil.mavlink.EKF_VELOCITY_HORIZ
            | mavutil.mavlink.EKF_POS_HORIZ_ABS
        )
        inject(ap_mav.ekf_status_report_encode(ekf_flags, 0.12, 0.08, 0.05, 0.03, 0.0))
        ekf = mav.ekf_status()
        assert ekf.flags == ekf_flags
        assert math.isclose(ekf.velocity_variance, 0.12, rel_tol=1e-5)
        assert math.isclose(ekf.pos_horiz_variance, 0.08, rel_tol=1e-5)
        assert math.isclose(ekf.pos_vert_variance, 0.05, rel_tol=1e-5)
        assert math.isclose(ekf.compass_variance, 0.03, rel_tol=1e-5)
        assert math.isclose(ekf.terrain_alt_variance, 0.0, abs_tol=1e-6)
    finally:
        mav.close()


def test_return_to_launch_vehicle_types_offline():
    """Tests return_to_launch() offline across Copter (RTL), Fixed-Wing (RTL), ArduPlane QuadPlane (QRTL / use_qrtl=False), and PX4 VTOL (RTL)."""
    cases = [
        # (autopilot, mav_type, vtol_state, use_qrtl, expected_cmd, expected_param2, expected_mode)
        (
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_TYPE_QUADROTOR,
            mavutil.mavlink.MAV_VTOL_STATE_MC,
            True,
            mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            0.0,
            "GUIDED",
        ),
        (
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_TYPE_FIXED_WING,
            mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
            True,
            mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            0.0,
            "RTL",
        ),
        (
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR,
            mavutil.mavlink.MAV_VTOL_STATE_FW,
            True,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            21.0,  # Plane QRTL = 21
            "QRTL",
        ),
        (
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_TYPE_FIXED_WING,
            mavutil.mavlink.MAV_VTOL_STATE_FW,  # QuadPlane with Q_MAV_TYPE=0
            True,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            21.0,
            "QRTL",
        ),
        (
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR,
            mavutil.mavlink.MAV_VTOL_STATE_FW,
            False,  # Explicit standard RTL
            mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            0.0,
            "RTL",
        ),
        (
            mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR,
            mavutil.mavlink.MAV_VTOL_STATE_FW,
            True,  # PX4 uses MAV_CMD_NAV_RETURN_TO_LAUNCH
            mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            0.0,
            None,
        ),
    ]

    for autopilot, mav_type, vtol_state, use_qrtl, exp_cmd, exp_p2, exp_mode in cases:
        mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
        try:
            mav.master.target_system = 1
            ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
            recorded = []

            def inject(msg):
                pkt = msg.pack(ap_mav)
                decoded = mav.master.mav.decode(bytearray(pkt))
                decoded._timestamp = time.time()
                mav.master.post_message(decoded)
                mav.mavthread.push_msg(decoded)

            init_mode = 4 if mav_type == mavutil.mavlink.MAV_TYPE_QUADROTOR else 15
            inject(ap_mav.heartbeat_encode(
                mav_type,
                autopilot,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
                init_mode,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            ))
            inject(ap_mav.extended_sys_state_encode(vtol_state, mavutil.mavlink.MAV_LANDED_STATE_IN_AIR))

            def on_gcs_send(m):
                if m.get_type() != "COMMAND_LONG":
                    return
                recorded.append((m.command, m.param2))
                inject(ap_mav.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))
                if m.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                    inject(ap_mav.heartbeat_encode(
                        mav_type,
                        autopilot,
                        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
                        int(m.param2),
                        mavutil.mavlink.MAV_STATE_ACTIVE,
                    ))
                elif m.command == mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH and autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA and mav_type != mavutil.mavlink.MAV_TYPE_QUADROTOR:
                    inject(ap_mav.heartbeat_encode(
                        mav_type,
                        autopilot,
                        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
                        11,  # Plane RTL
                        mavutil.mavlink.MAV_STATE_ACTIVE,
                    ))

            mav.set_additional_send_callback(on_gcs_send)
            assert mav.return_to_launch(use_qrtl=use_qrtl, timeout_ack=1.0, timeout_set_mode=1.0) is True
            assert recorded == [(exp_cmd, exp_p2)]
            if exp_mode is not None:
                assert mav.mode() == exp_mode
        finally:
            mav.close()


def test_arduplane_unconditional_ack_mode_check_offline():
    """Tests that start_mission(), loiter_here(), and return_to_launch() return False on ArduPlane if ACK=ACCEPTED but mode does not change."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

        def push(msg):
            decoded = mav.master.mav.parse_char(msg.pack(ap))
            mav.master.post_message(decoded)
            mav.mavthread.push_msg(decoded)

        # Armed ArduPlane stuck in GUIDED (mode 15) even when commands return MAV_RESULT_ACCEPTED
        push(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
            15, mavutil.mavlink.MAV_STATE_ACTIVE,
        ))
        mav.set_additional_send_callback(lambda m: (
            push(ap.command_ack_encode(
                m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                mav.master.source_system, mav.master.source_component,
            )) if m.get_type() == "COMMAND_LONG" else None
        ))

        assert mav.start_mission(timeout=0.15) is False
        assert mav.loiter_here(timeout_ack=0.5, timeout_set_mode=0.15) is False
        assert mav.return_to_launch(timeout_ack=0.5, timeout_set_mode=0.15) is False
    finally:
        mav.close()


def test_download_mission_offline_handshake_and_retries():
    """Tests download_mission() offline: zero timeout, empty mission, packet-loss retries, global/local/legacy item unscaling, and error ACK."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        assert mav.download_mission(timeout=0) is None

        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

        def push_incoming(msg):
            msg.pack(ap_mav)
            msg._timestamp = time.time()
            mav.mavthread.push_msg(msg)

        # 1. Empty mission (count=0) -> returns [] and sends MISSION_ACK(ACCEPTED)
        acks_sent = []

        def on_send_empty(m):
            mtype = m.get_type()
            if mtype == "MISSION_REQUEST_LIST":
                push_incoming(ap_mav.mission_count_encode(
                    mav.master.source_system, mav.master.source_component, 0
                ))
            elif mtype == "MISSION_ACK":
                acks_sent.append(m.type)

        mav.set_additional_send_callback(on_send_empty)
        assert mav.download_mission(timeout=2.0, retry_timeout=0.05) == []
        assert acks_sent == [mavutil.mavlink.MAV_MISSION_ACCEPTED]

        # 2. Full download with retries + global INT (1e7), local INT (1e4), and legacy MISSION_ITEM
        list_attempts = 0
        seq1_attempts = 0
        acks_sent.clear()

        def on_send_full(m):
            nonlocal list_attempts, seq1_attempts
            mtype = m.get_type()
            if mtype == "MISSION_REQUEST_LIST":
                list_attempts += 1
                if list_attempts >= 2:  # Drop 1st request to verify retry
                    push_incoming(ap_mav.mission_count_encode(
                        mav.master.source_system, mav.master.source_component, 4
                    ))
            elif mtype == "MISSION_REQUEST_INT":
                if m.seq == 0:
                    # ArduPilot wire seq 0 = HOME (automatically stripped by download_mission)
                    push_incoming(ap_mav.mission_item_int_encode(
                        mav.master.source_system, mav.master.source_component, 0,
                        mavutil.mavlink.MAV_FRAME_GLOBAL,
                        mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 1,
                        0.0, 0.0, 0.0, 0.0,
                        int(48.0 * 1e7), int(2.0 * 1e7), 120.0,
                    ))
                elif m.seq == 1:
                    seq1_attempts += 1
                    if seq1_attempts >= 2:  # Drop 1st request for seq 1 to verify retry
                        push_incoming(ap_mav.mission_item_int_encode(
                            mav.master.source_system, mav.master.source_component, 1,
                            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 1,
                            1.0, 2.0, 3.0, 4.0,
                            int(48.1234567 * 1e7), int(2.7654321 * 1e7), 50.0,
                        ))
                elif m.seq == 2:
                    push_incoming(ap_mav.mission_item_int_encode(
                        mav.master.source_system, mav.master.source_component, 2,
                        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                        mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 1,
                        0.0, 0.0, 0.0, 0.0,
                        int(12.5 * 1e4), int(-8.25 * 1e4), -20.0,
                    ))
                elif m.seq == 3:
                    # Legacy MISSION_ITEM (already float, no scaling)
                    push_incoming(ap_mav.mission_item_encode(
                        mav.master.source_system, mav.master.source_component, 3,
                        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                        mavutil.mavlink.MAV_CMD_DO_LAND_START, 0, 1,
                        0.0, 0.0, 0.0, 0.0,
                        48.5, 2.5, 0.0,
                    ))
            elif mtype == "MISSION_ACK":
                acks_sent.append(m.type)

        mav.set_additional_send_callback(on_send_full)
        downloaded = mav.download_mission(timeout=5.0, retry_timeout=0.05, max_retries=3)
        assert downloaded is not None and len(downloaded) == 3
        assert list_attempts == 2 and seq1_attempts == 2
        assert acks_sent == [mavutil.mavlink.MAV_MISSION_ACCEPTED]

        assert downloaded[0].command == mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
        assert math.isclose(downloaded[0].x, 48.1234567, abs_tol=1e-6)
        assert math.isclose(downloaded[0].y, 2.7654321, abs_tol=1e-6)
        assert math.isclose(downloaded[0].z, 50.0, rel_tol=1e-5)
        assert downloaded[0].param1 == 1.0 and downloaded[0].param4 == 4.0

        assert downloaded[1].frame == mavutil.mavlink.MAV_FRAME_LOCAL_NED
        assert math.isclose(downloaded[1].x, 12.5, abs_tol=1e-4)
        assert math.isclose(downloaded[1].y, -8.25, abs_tol=1e-4)
        assert math.isclose(downloaded[1].z, -20.0, rel_tol=1e-5)

        assert downloaded[2].command == mavutil.mavlink.MAV_CMD_DO_LAND_START
        assert math.isclose(downloaded[2].x, 48.5, abs_tol=1e-5)
        assert math.isclose(downloaded[2].y, 2.5, abs_tol=1e-5)

        # 3. Error MISSION_ACK -> returns None
        def on_send_error(m):
            if m.get_type() == "MISSION_REQUEST_LIST":
                push_incoming(ap_mav.mission_ack_encode(
                    mav.master.source_system, mav.master.source_component,
                    mavutil.mavlink.MAV_MISSION_ERROR,
                ))

        mav.set_additional_send_callback(on_send_error)
        assert mav.download_mission(timeout=2.0, retry_timeout=0.05) is None

        # 4. No response (max_retries exceeded) -> returns None
        mav.set_additional_send_callback(lambda m: None)
        assert mav.download_mission(timeout=2.0, retry_timeout=0.02, max_retries=1) is None
    finally:
        mav.close()


def test_non_location_mission_items_scaling_offline():
    """Tests that send_waypoint() and download_mission() do not scale x/y on non-location commands."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

        def push(msg):
            decoded = mav.master.mav.parse_char(msg.pack(ap_mav))
            mav.master.post_message(decoded)
            mav.mavthread.push_msg(decoded)

        push(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0, mavutil.mavlink.MAV_STATE_ACTIVE
        ))

        sent = []
        mav.set_additional_send_callback(lambda m: sent.append(m))

        # Upload: location command scales by 1e7, non-location commands stay unscaled even in GLOBAL frame
        assert mav.send_waypoint(1, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, x=48.85, y=2.35, z=30.0) is True
        assert (sent[-1].x, sent[-1].y) == (int(48.85 * 1e7), int(2.35 * 1e7))

        assert mav.send_waypoint(2, frame=mavutil.mavlink.MAV_FRAME_GLOBAL, command=mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, param1=-45.0, x=16, y=0, z=0.0) is True
        assert (sent[-1].x, sent[-1].y) == (16, 0)

        assert mav.send_waypoint(3, frame=mavutil.mavlink.MAV_FRAME_GLOBAL, command=mavutil.mavlink.MAV_CMD_DO_DIGICAM_CONTROL, x=1, y=2, z=0.0) is True
        assert (sent[-1].x, sent[-1].y) == (1, 2)

        # Download: ArduPilot sends frame=MAV_FRAME_GLOBAL (0) for non-location commands -> must remain unscaled
        wire_items = [
            (0, mavutil.mavlink.MAV_FRAME_GLOBAL, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, int(48.85 * 1e7), int(2.35 * 1e7), 50.0),
            (1, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, int(48.86 * 1e7), int(2.36 * 1e7), 30.0),
            (2, mavutil.mavlink.MAV_FRAME_GLOBAL, mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, 16, 0, 0.0),
            (3, mavutil.mavlink.MAV_FRAME_GLOBAL, mavutil.mavlink.MAV_CMD_DO_DIGICAM_CONTROL, 1, 2, 0.0),
        ]

        def on_dl(m):
            if m.get_type() == "MISSION_REQUEST_LIST":
                push(ap_mav.mission_count_encode(mav.master.source_system, mav.master.source_component, len(wire_items)))
            elif m.get_type() == "MISSION_REQUEST_INT":
                seq, frame, cmd, x, y, z = wire_items[m.seq]
                push(ap_mav.mission_item_int_encode(
                    mav.master.source_system, mav.master.source_component, seq, frame, cmd, 0, 1, 0, 0, 0, 0, x, y, z
                ))

        mav.set_additional_send_callback(on_dl)
        downloaded = mav.download_mission(timeout=2.0)
        assert len(downloaded) == 3
        assert math.isclose(downloaded[0].x, 48.86, abs_tol=1e-6) and math.isclose(downloaded[0].y, 2.36, abs_tol=1e-6)
        assert (downloaded[1].x, downloaded[1].y) == (16.0, 0.0)
        assert (downloaded[2].x, downloaded[2].y) == (1.0, 2.0)
    finally:
        mav.close()


def test_set_current_waypoint_offline():
    """Tests set_current_waypoint() offline: input validation, ArduPilot vs PX4 seq=-1, reset flag, and denied ACK."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

        def inject(msg):
            pkt = msg.pack(ap_mav)
            decoded = mav.master.mav.decode(bytearray(pkt))
            decoded._timestamp = time.time()
            mav.master.post_message(decoded)
            mav.mavthread.push_msg(decoded)

        # Simulate ArduPlane autopilot
        inject(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_FIXED_WING,
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            10,  # AUTO
            mavutil.mavlink.MAV_STATE_ACTIVE,
        ))

        # 1. Invalid inputs rejected before sending
        for bad in (-2, "3", True, False, 1.5):
            assert mav.set_current_waypoint(bad) is False
        assert mav.set_current_waypoint(-1, reset=False) is False
        assert mav.set_current_waypoint(-1, reset=True) is False  # Rejected on ArduPilot

        recorded = []

        def on_gcs_send(m):
            if m.get_type() == "COMMAND_LONG" and m.command == mavutil.mavlink.MAV_CMD_DO_SET_MISSION_CURRENT:
                recorded.append((m.param1, m.param2))
                res = mavutil.mavlink.MAV_RESULT_DENIED if m.param1 >= 10 else mavutil.mavlink.MAV_RESULT_ACCEPTED
                inject(ap_mav.command_ack_encode(
                    m.command, res, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))

        mav.set_additional_send_callback(on_gcs_send)

        # 2. Valid jumps & reset flag
        assert mav.set_current_waypoint(3, timeout_ack=1.0) is True
        assert mav.set_current_waypoint(1, reset=True, timeout_ack=1.0) is True
        # Out-of-range sequence denied by autopilot
        assert mav.set_current_waypoint(99, timeout_ack=1.0) is False

        # 3. PX4 allows seq=-1 with reset=True
        inject(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_FIXED_WING,
            mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            0,
            mavutil.mavlink.MAV_STATE_ACTIVE,
        ))
        assert mav.set_current_waypoint(-1, reset=True, timeout_ack=1.0) is True

        assert recorded == [
            (3.0, 0.0),
            (1.0, 1.0),
            (99.0, 0.0),
            (-1.0, 1.0),
        ]
    finally:
        mav.close()


def test_rally_points_and_geofence_offline():
    """Tests upload_rally_points(), download_rally_points(), upload_geofence(), and download_geofence() offline."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1

        # 1. Validation edge cases
        assert mav.upload_rally_points([]) is False
        assert mav.upload_rally_points([(48.0, 2.0)]) is False  # Bad tuple length
        assert mav.upload_rally_points([MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, x=48.0, y=2.0, z=50.0)]) is False
        assert mav.upload_rally_points([(48.0, 2.0, 50.0, mavutil.mavlink.MAV_FRAME_LOCAL_NED)]) is False

        assert mav.upload_geofence([]) is False
        assert mav.upload_geofence([{"lat": 48.0, "lon": 2.0}]) is False  # Missing command
        assert mav.upload_geofence([MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, x=48.0, y=2.0, z=0.0)]) is False
        assert mav.upload_geofence([
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, param1=2, x=48.0, y=2.0, z=0.0)
        ]) is False  # < 3 vertices
        assert mav.upload_geofence([
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION, param1=0.0, x=48.0, y=2.0, z=0.0)
        ]) is False  # radius <= 0
        assert mav.upload_geofence([
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT, frame=mavutil.mavlink.MAV_FRAME_LOCAL_NED, x=0.0, y=0.0, z=0.0)
        ]) is False  # Non-global frame
        assert mav.upload_geofence([
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, param1=3, x=48.0, y=2.0, z=0.0),
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, param1=3, x=48.1, y=2.0, z=0.0),
        ]) is False  # Incomplete polygon (2 of 3 vertices)
        assert mav.upload_geofence([
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, param1=3, x=48.0, y=2.0, z=0.0),
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, param1=3, x=48.1, y=2.0, z=0.0),
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, param1=3, x=48.1, y=2.1, z=0.0),
        ]) is False  # Mixed polygon type mid-polygon
        assert mav.upload_geofence([
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT, x=48.0, y=2.0, z=0.0),
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT, x=48.1, y=2.1, z=0.0),
        ]) is False  # Duplicate return point
        assert mav.upload_geofence([
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION, param1=50.0, x=95.0, y=2.0, z=0.0),
        ]) is False  # Latitude out of [-90, 90]

        # 2. Simulate full MAVLink 2 mission/fence/rally storage on autopilot
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        storage: dict[int, list] = {
            mavutil.mavlink.MAV_MISSION_TYPE_FENCE: [],
            mavutil.mavlink.MAV_MISSION_TYPE_RALLY: [],
        }
        expected_count: dict[int, int] = {}

        def push(msg):
            msg.pack(ap_mav)
            msg._timestamp = time.time()
            mav.mavthread.push_msg(msg)

        def on_send(m):
            mtype = m.get_type()
            mt = getattr(m, "mission_type", mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
            if mtype == "MISSION_CLEAR_ALL":
                storage[mt] = []
                push(ap_mav.mission_ack_encode(
                    mav.master.source_system, mav.master.source_component,
                    mavutil.mavlink.MAV_MISSION_ACCEPTED, mission_type=mt,
                ))
            elif mtype == "MISSION_COUNT":
                expected_count[mt] = m.count
                storage[mt] = []
                if m.count > 0:
                    push(ap_mav.mission_request_int_encode(
                        mav.master.source_system, mav.master.source_component, 0, mission_type=mt,
                    ))
                else:
                    push(ap_mav.mission_ack_encode(
                        mav.master.source_system, mav.master.source_component,
                        mavutil.mavlink.MAV_MISSION_ACCEPTED, mission_type=mt,
                    ))
            elif mtype == "MISSION_ITEM_INT":
                storage[mt].append(m)
                if m.seq + 1 < expected_count[mt]:
                    push(ap_mav.mission_request_int_encode(
                        mav.master.source_system, mav.master.source_component, m.seq + 1, mission_type=mt,
                    ))
                else:
                    push(ap_mav.mission_ack_encode(
                        mav.master.source_system, mav.master.source_component,
                        mavutil.mavlink.MAV_MISSION_ACCEPTED, mission_type=mt,
                    ))
            elif mtype == "MISSION_REQUEST_LIST":
                push(ap_mav.mission_count_encode(
                    mav.master.source_system, mav.master.source_component, len(storage.get(mt, [])), mission_type=mt,
                ))
            elif mtype == "MISSION_REQUEST_INT":
                stored = storage[mt][m.seq]
                push(ap_mav.mission_item_int_encode(
                    mav.master.source_system, mav.master.source_component, m.seq,
                    stored.frame, stored.command, 0, 1,
                    stored.param1, stored.param2, stored.param3, stored.param4,
                    stored.x, stored.y, stored.z, mission_type=mt,
                ))

        mav.set_additional_send_callback(on_send)

        # 3. Upload & download Rally Points (tuple + dict + MissionItem)
        rally_in = [
            (48.1, 2.1, 60.0),
            {"lat": 48.2, "lon": 2.2, "alt": 75.0},
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_RALLY_POINT, x=48.3, y=2.3, z=80.0),
        ]
        assert mav.upload_rally_points(rally_in, clear_existing=True, timeout=5.0) is True
        rally_out = mav.download_rally_points(timeout=5.0)
        assert rally_out is not None and len(rally_out) == 3
        assert all(r.command == mavutil.mavlink.MAV_CMD_NAV_RALLY_POINT for r in rally_out)
        assert math.isclose(rally_out[0].x, 48.1, abs_tol=1e-6) and math.isclose(rally_out[2].z, 80.0, rel_tol=1e-5)

        # 4. Upload & download Geofence (polygon inclusion + exclusion circle + return point)
        fence_in = [
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT, x=48.0, y=2.0, z=0.0),
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, param1=3, x=48.01, y=2.01, z=0.0),
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, param1=3, x=48.01, y=2.02, z=0.0),
            MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, param1=3, x=48.02, y=2.015, z=0.0),
            {"command": mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION, "param1": 45.0, "lat": 48.012, "lon": 2.015},
        ]
        assert mav.upload_geofence(fence_in, clear_existing=True, timeout=5.0) is True
        fence_out = mav.download_geofence(timeout=5.0)
        assert fence_out is not None and len(fence_out) == 5
        assert fence_out[0].command == mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT
        assert fence_out[4].command == mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION
        assert math.isclose(fence_out[4].param1, 45.0, rel_tol=1e-5)
    finally:
        mav.close()


def test_loiter_altitude_and_heading_commands_offline():
    """Tests loiter_here(), change_altitude(), and change_heading() offline across ArduPlane and ArduCopter."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

        def inject(msg):
            pkt = msg.pack(ap_mav)
            decoded = mav.master.mav.decode(bytearray(pkt))
            decoded._timestamp = time.time()
            mav.master.post_message(decoded)
            mav.mavthread.push_msg(decoded)

        # ArduPlane in GUIDED mode with valid GPS position
        inject(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_FIXED_WING,
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
            15,  # GUIDED
            mavutil.mavlink.MAV_STATE_ACTIVE,
        ))
        inject(ap_mav.global_position_int_encode(
            1000, int(48.1 * 1e7), int(2.2 * 1e7), int(120.0 * 1000), int(55.0 * 1000), 0, 0, 0, 0
        ))

        # 1. Invalid inputs rejected before sending
        assert mav.loiter_here(radius=-10.0) is False
        assert mav.loiter_here(radius=math.nan) is False
        assert mav.loiter_here(altitude=math.inf) is False

        assert mav.change_altitude(math.nan) is False
        assert mav.change_altitude(50.0, frame=mavutil.mavlink.MAV_FRAME_LOCAL_NED) is False
        assert mav.change_altitude(50.0, rate=-1.0) is False
        assert mav.change_altitude(0.0, rate=2.0) is False
        assert mav.change_altitude(-1.0, rate=2.0) is False

        assert mav.change_heading(-1.0) is False
        assert mav.change_heading(360.0) is False
        assert mav.change_heading(math.nan) is False
        assert mav.change_heading(90.0, heading_type=99) is False
        assert mav.change_heading(90.0, heading_type=True) is False
        assert mav.change_heading(90.0, max_accel=-1.0) is False

        recorded = []

        def on_send(m):
            mtype = m.get_type()
            if mtype == "COMMAND_LONG":
                recorded.append(("LONG", m.command, m.param1, m.param2, m.param3, m.param4))
                if m.command == mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM:
                    inject(ap_mav.heartbeat_encode(
                        mavutil.mavlink.MAV_TYPE_FIXED_WING,
                        mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
                        12,  # Plane LOITER
                        mavutil.mavlink.MAV_STATE_ACTIVE,
                    ))
                inject(ap_mav.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))
            elif mtype == "COMMAND_INT":
                recorded.append(("INT", m.command, m.frame, m.param1, m.param2, m.param3, m.param4, m.x, m.y, m.z))
                inject(ap_mav.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))

        mav.set_additional_send_callback(on_send)

        # 2. loiter_here(): default -> NAV_LOITER_UNLIM; custom radius/ccw/alt -> DO_REPOSITION at current GPS
        assert mav.loiter_here(timeout_ack=1.0, timeout_set_mode=1.0) is True
        assert recorded[-1][0:2] == ("LONG", mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM)
        assert mav.mode() == "LOITER"

        assert mav.loiter_here(radius=75.0, ccw=True, altitude=65.0, timeout_ack=1.0) is True
        assert recorded[-1][0:2] == ("INT", mavutil.mavlink.MAV_CMD_DO_REPOSITION)
        assert recorded[-1][5] == 75.0  # param3 = loiter_radius
        assert recorded[-1][6] == 1.0   # param4 = ccw
        assert recorded[-1][7] == int(48.1 * 1e7) and recorded[-1][8] == int(2.2 * 1e7)
        assert recorded[-1][9] == 65.0  # z = altitude

        # 3. change_altitude() on ArduPlane: default -> DO_CHANGE_ALTITUDE; with rate -> GUIDED_CHANGE_ALTITUDE
        assert mav.change_altitude(80.0, timeout_ack=1.0) is True
        assert recorded[-1] == ("LONG", mavutil.mavlink.MAV_CMD_DO_CHANGE_ALTITUDE, 80.0, float(mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT), 0.0, 0.0)

        assert mav.change_altitude(90.0, rate=2.5, timeout_ack=1.0) is True
        assert recorded[-1][0:2] == ("INT", mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_ALTITUDE)
        assert recorded[-1][5] == 2.5 and recorded[-1][9] == 90.0

        # 3b. change_speed() with rate on ArduPlane -> MAV_CMD_GUIDED_CHANGE_SPEED (AIRSPEED only)
        assert mav.change_speed(20.0, speed_type=mavutil.mavlink.SPEED_TYPE_AIRSPEED, rate=1.5, timeout_ack=1.0) is True
        assert recorded[-1][0:2] == ("INT", mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_SPEED)
        assert recorded[-1][3:6] == (float(mavutil.mavlink.SPEED_TYPE_AIRSPEED), 20.0, 1.5)
        assert mav.change_speed(20.0, speed_type=mavutil.mavlink.SPEED_TYPE_GROUNDSPEED, rate=1.5, timeout_ack=1.0) is False
        assert mav.change_speed(20.0, speed_type=mavutil.mavlink.SPEED_TYPE_AIRSPEED, rate=-1.0, timeout_ack=1.0) is False

        # 4. change_heading() on ArduPlane: COG + DEFAULT cancel
        assert mav.change_heading(135.0, heading_type=mavutil.mavlink.HEADING_TYPE_COURSE_OVER_GROUND, max_accel=4.0, timeout_ack=1.0) is True
        assert recorded[-1][0:2] == ("INT", mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_HEADING)
        assert recorded[-1][3:6] == (0.0, 135.0, 4.0)

        assert mav.change_heading(heading_type=mavutil.mavlink.HEADING_TYPE_DEFAULT, timeout_ack=1.0) is True
        assert recorded[-1][3] == float(mavutil.mavlink.HEADING_TYPE_DEFAULT)

        # 5. change_altitude() on ArduCopter -> delegates to DO_REPOSITION at current GPS
        inject(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR,
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
            4,  # GUIDED
            mavutil.mavlink.MAV_STATE_ACTIVE,
        ))
        assert mav.change_altitude(20.0, rate=1.0, timeout_ack=1.0) is True
        assert recorded[-1][0:2] == ("INT", mavutil.mavlink.MAV_CMD_DO_REPOSITION)
        assert recorded[-1][9] == 20.0

        # 5b. change_speed() with rate on ArduCopter ignores rate and falls back to DO_CHANGE_SPEED
        assert mav.change_speed(6.0, rate=1.0, timeout_ack=1.0) is True
        assert recorded[-1][0:2] == ("LONG", mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED)

        # 6. change_heading() on ArduCopter -> MAV_CMD_CONDITION_YAW (absolute, relative, and invalid kwargs)
        assert mav.change_heading(-1.0) is False
        assert mav.change_heading(361.0) is False
        assert mav.change_heading(90.0, yaw_rate=-5.0) is False
        assert mav.change_heading(90.0, yaw_rate=True) is False
        assert mav.change_heading(90.0, direction=2) is False
        assert mav.change_heading(90.0, direction=True) is False
        assert mav.change_heading(90.0, relative=1) is False

        assert mav.change_heading(90.0, timeout_ack=1.0) is True
        assert recorded[-1] == ("LONG", mavutil.mavlink.MAV_CMD_CONDITION_YAW, 90.0, 0.0, 0.0, 0.0)

        assert mav.change_heading(45.0, yaw_rate=30.0, direction=-1, relative=True, timeout_ack=1.0) is True
        assert recorded[-1] == ("LONG", mavutil.mavlink.MAV_CMD_CONDITION_YAW, 45.0, 30.0, -1.0, 1.0)

        assert mav.change_heading(360.0, yaw_rate=60.0, direction=1, relative=True, timeout_ack=1.0) is True
        assert recorded[-1] == ("LONG", mavutil.mavlink.MAV_CMD_CONDITION_YAW, 360.0, 60.0, 1.0, 1.0)
    finally:
        mav.close()


def test_do_reposition_hold_current_offline(caplog):
    """Tests do_reposition() hold-current substitution and ArduPilot speed/yaw warnings vs PX4."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

        def inject(msg):
            decoded = mav.master.mav.decode(bytearray(msg.pack(ap_mav)))
            decoded._timestamp = time.time()
            mav.master.post_message(decoded)
            mav.mavthread.push_msg(decoded)

        recorded = []
        def on_send(m):
            if m.get_type() == "COMMAND_INT" and m.command == mavutil.mavlink.MAV_CMD_DO_REPOSITION:
                recorded.append((m.frame, m.x, m.y, m.z))
                inject(ap_mav.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))

        mav.set_additional_send_callback(on_send)

        # ArduPilot without GPS: partial reposition fails cleanly
        inject(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 4, mavutil.mavlink.MAV_STATE_ACTIVE
        ))
        assert mav.do_reposition(altitude=50.0, timeout_ack=1.0) is False
        assert mav.do_reposition(latitude=math.inf, longitude=2.0, altitude=10.0, timeout_ack=1.0) is False

        # ArduPilot with cached GPS: NaN / (0, 0) / rel-alt 0 substitute current position
        inject(ap_mav.global_position_int_encode(0, int(48.85 * 1e7), int(2.35 * 1e7), 120000, 35000, 0, 0, 0, 0))
        assert mav.do_reposition(latitude=48.86, longitude=2.36, timeout_ack=1.0) is True
        assert recorded[-1] == (mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, int(48.86 * 1e7), int(2.36 * 1e7), 35.0)

        assert mav.do_reposition(altitude=50.0, timeout_ack=1.0) is True
        assert recorded[-1] == (mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, int(48.85 * 1e7), int(2.35 * 1e7), 50.0)

        assert mav.do_reposition(latitude=0.0, longitude=0.0, altitude=0.0, timeout_ack=1.0) is True
        assert recorded[-1] == (mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, int(48.85 * 1e7), int(2.35 * 1e7), 35.0)

        assert mav.do_reposition(latitude=48.86, longitude=2.36, frame=mavutil.mavlink.MAV_FRAME_GLOBAL, timeout_ack=1.0) is True
        assert recorded[-1] == (mavutil.mavlink.MAV_FRAME_GLOBAL, int(48.86 * 1e7), int(2.36 * 1e7), 120.0)

        assert mav.do_reposition(latitude=48.86, longitude=2.36, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT, timeout_ack=1.0) is False

        # ArduCopter warns when speed > 0 or finite yaw is passed
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.do_reposition(latitude=48.86, longitude=2.36, altitude=30.0, speed=8.0, yaw=1.5, timeout_ack=1.0) is True
        assert "change_speed()" in caplog.text
        assert "change_heading()" in caplog.text

        # ArduRover supports speed > 0 (no speed warning), still warns on yaw
        inject(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_GROUND_ROVER, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 15, mavutil.mavlink.MAV_STATE_ACTIVE
        ))
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.do_reposition(latitude=48.86, longitude=2.36, altitude=0.0, speed=3.0, yaw=1.0, timeout_ack=1.0) is True
        assert "change_speed()" not in caplog.text
        assert "change_heading()" in caplog.text

        # PX4: speed / yaw do not warn, hold-current lat/lon uses INT32_MAX, and relative alt converts to AMSL
        inject(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4, 0, 0, mavutil.mavlink.MAV_STATE_ACTIVE
        ))
        inject(ap_mav.home_position_encode(
            int(48.85 * 1e7), int(2.35 * 1e7), 100000,
            0.0, 0.0, 0.0, [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0,
        ))
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.do_reposition(latitude=48.86, longitude=2.36, speed=8.0, yaw=1.5, timeout_ack=1.0) is True
        assert "DO_REPOSITION" not in caplog.text
        assert recorded[-1][:3] == (mavutil.mavlink.MAV_FRAME_GLOBAL, int(48.86 * 1e7), int(2.36 * 1e7))
        assert math.isnan(recorded[-1][3])
        assert mav.do_reposition(altitude=50.0, timeout_ack=1.0) is True
        assert recorded[-1] == (mavutil.mavlink.MAV_FRAME_GLOBAL, 2147483647, 2147483647, 150.0)
    finally:
        mav.close()


def test_guided_setpoints_offline():
    """Tests set_gps_pos_target(), set_local_pos_target(), and set_speed() validation, frames, and ArduPlane handling."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        sent = []

        def inject(msg):
            decoded = mav.master.mav.parse_char(msg.pack(ap_mav))
            mav.master.post_message(decoded)
            mav.mavthread.push_msg(decoded)

        def on_send(m):
            sent.append(m)
            if m.get_type() == "COMMAND_INT" and m.command == mavutil.mavlink.MAV_CMD_DO_REPOSITION:
                inject(ap_mav.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))

        mav.set_additional_send_callback(on_send)

        # ArduCopter: yaw=None accepted, set_speed uses MAV_FRAME_LOCAL_NED, non-finite inputs rejected
        inject(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 4, mavutil.mavlink.MAV_STATE_ACTIVE
        ))
        assert mav.set_gps_pos_target(48.85, 2.35, 20.0, yaw=None) is True
        assert sent[-1].get_type() == "SET_POSITION_TARGET_GLOBAL_INT"
        assert sent[-1].type_mask & mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE

        assert mav.set_local_pos_target(10.0, 5.0, -15.0, yaw=None) is True
        assert sent[-1].get_type() == "SET_POSITION_TARGET_LOCAL_NED"
        assert sent[-1].coordinate_frame == mavutil.mavlink.MAV_FRAME_LOCAL_NED

        assert mav.set_speed(2.0, -1.0, 0.0, yaw=None) is True
        assert sent[-1].get_type() == "SET_POSITION_TARGET_LOCAL_NED"
        assert sent[-1].coordinate_frame == mavutil.mavlink.MAV_FRAME_LOCAL_NED

        assert mav.set_gps_pos_target(math.nan, 2.35, 20.0) is False
        assert mav.set_local_pos_target(1.0, math.inf, -5.0) is False
        assert mav.set_speed(1.0, math.nan, 0.0) is False
        assert mav.set_speed(1.0, 0.0, 0.0, yaw=math.inf) is False

        # ArduPlane (FW & QuadPlane): set_gps_pos_target delegates to DO_REPOSITION; local/speed return False
        for mav_type in (mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR):
            inject(ap_mav.heartbeat_encode(
                mav_type, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 15, mavutil.mavlink.MAV_STATE_ACTIVE
            ))
            assert mav.set_gps_pos_target(48.86, 2.36, 50.0) is True
            assert sent[-1].get_type() == "COMMAND_INT"
            assert sent[-1].command == mavutil.mavlink.MAV_CMD_DO_REPOSITION
            assert mav.set_local_pos_target(10.0, 0.0, -50.0) is False
            assert mav.set_speed(15.0, 0.0, 0.0) is False
    finally:
        mav.close()


def test_set_home_offline():
    """Tests set_home() and set_home_current_pos() validation, allow_actions guard, and COMMAND_ACK handling."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        recorded = []
        ack_result = [mavutil.mavlink.MAV_RESULT_ACCEPTED]

        def on_send(m):
            if m.get_type() == "COMMAND_INT" and m.command == mavutil.mavlink.MAV_CMD_DO_SET_HOME:
                recorded.append((m.param1, m.x, m.y, m.z))
                pkt = ap_mav.command_ack_encode(
                    m.command, ack_result[0], 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ).pack(ap_mav)
                decoded = mav.master.mav.decode(bytearray(pkt))
                decoded._timestamp = time.time()
                mav.mavthread.push_msg(decoded)

        mav.set_additional_send_callback(on_send)

        # Missing or non-finite coordinates are explicitly rejected without sending
        for bad_args in (
            (None, 2.35, 100.0),
            (48.85, None, 100.0),
            (48.85, 2.35, None),
            (math.nan, 2.35, 100.0),
            (48.85, math.inf, 100.0),
            (True, 2.35, 100.0),
        ):
            assert mav.set_home(*bad_args, timeout_ack=1.0) is False
        assert recorded == []

        # Valid set_home() and set_home_current_pos() wait for COMMAND_ACK
        assert mav.set_home(48.85, 2.35, 120.5, timeout_ack=1.0) is True
        assert recorded[-1] == (0.0, int(48.85 * 1e7), int(2.35 * 1e7), 120.5)
        assert mav.set_home_current_pos(timeout_ack=1.0) is True
        assert recorded[-1] == (1.0, 0, 0, 0.0)

        # Denied ACK returns False
        ack_result[0] = mavutil.mavlink.MAV_RESULT_DENIED
        assert mav.set_home(48.85, 2.35, 120.5, timeout_ack=1.0) is False
        assert mav.set_home_current_pos(timeout_ack=1.0) is False

        # allow_actions=False blocks both commands
        mav.allow_actions = False
        assert mav.set_home(48.85, 2.35, 120.5, timeout_ack=1.0) is False
        assert mav.set_home_current_pos(timeout_ack=1.0) is False
    finally:
        mav.close()


def test_ekf_origin_and_landing_target_validation_offline(caplog):
    """Tests set_ekf_origin() validation/allow_actions and send_landing_target() finite/zero-distance/frame guards."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        hb = mav.master.mav.parse_char(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 4, 4
        ).pack(ap))
        mav.master.post_message(hb)

        sent = []
        mav.set_additional_send_callback(lambda m: sent.append(m))

        # set_ekf_origin(): reject non-finite, out-of-range, allow_actions=False; accept valid
        assert mav.set_ekf_origin(math.nan, 2.35, 100.0) is False
        assert mav.set_ekf_origin(95.0, 2.35, 100.0) is False
        assert mav.set_ekf_origin(48.85, 185.0, 100.0) is False
        mav.allow_actions = False
        assert mav.set_ekf_origin(48.85, 2.35, 100.0) is False
        mav.allow_actions = True
        assert mav.set_ekf_origin(48.85, 2.35, 100.5) is True
        origins = [m for m in sent if m.get_type() == "SET_GPS_GLOBAL_ORIGIN"]
        assert len(origins) == 1
        assert (origins[0].latitude, origins[0].longitude, origins[0].altitude) == (488500000, 23500000, 100500)

        # send_landing_target(): reject NaN, skip (0,0,0) on ArduPilot with warning, support LOCAL_FRD
        sent.clear()
        mav.send_landing_target(math.nan, 0.0, 1.0)
        caplog.clear()
        with caplog.at_level("WARNING"):
            mav.send_landing_target(0.0, 0.0, 0.0)
        assert "zero distance" in caplog.text
        assert not [m for m in sent if m.get_type() == "LANDING_TARGET"]

        mav.send_landing_target(0.3, -0.4, 1.2, frame=mavutil.mavlink.MAV_FRAME_LOCAL_FRD)
        targets = [m for m in sent if m.get_type() == "LANDING_TARGET"]
        assert len(targets) == 1
        assert targets[0].frame == mavutil.mavlink.MAV_FRAME_LOCAL_FRD
        assert math.isclose(targets[0].distance, 1.3, rel_tol=1e-5)
    finally:
        mav.close()


def test_request_home_race_and_sysid_parsing_offline():
    """Tests request_home_position() when HOME_POSITION arrives >10ms before COMMAND_ACK, and sysid_to_request_home tuple/bool handling."""
    mav = MAVLinCS(
        address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None,
        sysid_to_request_home=(1, 2, True),
    )
    try:
        assert mav._sysid_to_request_home == {1, 2}
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

        def push(msg):
            decoded = mav.master.mav.parse_char(msg.pack(ap))
            mav.master.post_message(decoded)
            mav.mavthread.push_msg(decoded)

        def on_send(m):
            if m.get_type() == "COMMAND_LONG" and m.command == mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE:
                # ArduPilot sends HOME_POSITION first, then COMMAND_ACK (simulate 40ms link gap)
                push(ap.home_position_encode(
                    int(48.85 * 1e7), int(2.35 * 1e7), 120000,
                    0.0, 0.0, 0.0, [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0,
                ))
                time.sleep(0.04)
                push(ap.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))

        mav.set_additional_send_callback(on_send)
        home = mav.request_home_position(timeout_ack=1.0, timeout_home_reception=0.2)
        assert math.isclose(home.latitude_home, 48.85, abs_tol=1e-5)
        assert math.isclose(home.longitude_home, 2.35, abs_tol=1e-5)
        assert math.isclose(home.altitude_home, 120.0, abs_tol=1e-3)
    finally:
        mav.close()

    mav_bool = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None, sysid_to_request_home=True)
    try:
        assert mav_bool._sysid_to_request_home == set()
    finally:
        mav_bool.close()


def test_do_follow_offline():
    """Tests do_follow() omits raw SCALED_IMU acceleration (bit 2) and exits cleanly on mission_ended."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        follower_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        leader_mav = mavutil.mavlink.MAVLink(None, srcSystem=2, srcComponent=1)

        def inject(src_mav, msg):
            decoded = mav.master.mav.parse_char(msg.pack(src_mav))
            mav.master.post_message(decoded)
            mav.mavthread.push_msg(decoded)

        inject(follower_mav, follower_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4, mavutil.mavlink.MAV_STATE_ACTIVE,
        ))
        inject(leader_mav, leader_mav.global_position_int_encode(0, int(48.85 * 1e7), int(2.35 * 1e7), 50000, 10000, 100, -50, 0, 0))
        inject(leader_mav, leader_mav.scaled_imu_encode(0, 0, 0, -1000, 0, 0, 0, 0, 0, 0))

        follow_msgs = []
        mode_cmds = []

        def on_send(m):
            if m.get_type() == "COMMAND_LONG":
                src = leader_mav if m.target_system == 2 else follower_mav
                if m.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                    mode_cmds.append(int(m.param2))
                    inject(follower_mav, follower_mav.heartbeat_encode(
                        mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, int(m.param2), mavutil.mavlink.MAV_STATE_ACTIVE,
                    ))
                inject(src, src.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))
            elif m.get_type() == "FOLLOW_TARGET":
                follow_msgs.append(m)
                mav.mission_ended = True

        mav.set_additional_send_callback(on_send)
        mav.do_follow(target_system=2)

        assert len(follow_msgs) == 1
        assert follow_msgs[0].est_capabilities == (1 | 2)
        assert list(follow_msgs[0].acc) == [0.0, 0.0, 0.0]
        assert mode_cmds == [23]  # FOLLOW only, no dead GUIDED switch on mission_ended
    finally:
        mav.close()


def test_gimbal_commands_and_dual_gimbal_offline():
    """Tests gimbal YAW_LOCK alignment on ArduPilot, rate-only control, target_system/gimbal_device_id, and dual-gimbal attitude isolation."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap1 = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        ap2 = mavutil.mavlink.MAVLink(None, srcSystem=2, srcComponent=1)

        def inject(src, msg):
            decoded = mav.master.mav.parse_char(msg.pack(src))
            mav.master.post_message(decoded)
            mav.mavthread.push_msg(decoded)

        inject(ap1, ap1.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 4, mavutil.mavlink.MAV_STATE_ACTIVE
        ))

        sent = []
        def on_send(m):
            if m.get_type() in ("COMMAND_LONG", "COMMAND_INT"):
                sent.append(m)
                src = ap2 if m.target_system == 2 else ap1
                inject(src, src.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))

        mav.set_additional_send_callback(on_send)

        # ArduPilot: yaw_in_earth_frame=False clears YAW_LOCK even with default lock_yaw=True
        assert mav.set_gimbal_angles(pitch=-90.0, yaw=0.0, yaw_in_earth_frame=False, gimbal_device_id=1, timeout_ack=1.0) is True
        assert not (int(sent[-1].param5) & mavutil.mavlink.GIMBAL_MANAGER_FLAGS_YAW_LOCK)
        assert int(sent[-1].param7) == 1

        # Rate-only control leaves pitch/yaw as NaN
        assert mav.set_gimbal_angles(pitch_rate=10.0, yaw_rate=-5.0, timeout_ack=1.0) is True
        assert math.isnan(sent[-1].param1) and math.isnan(sent[-1].param2)
        assert (sent[-1].param3, sent[-1].param4) == (10.0, -5.0)
        assert int(sent[-1].param5) & mavutil.mavlink.GIMBAL_MANAGER_FLAGS_YAW_LOCK

        # target_system and gimbal_device_id forwarded in retract/neutral/target
        assert mav.set_gimbal_retract(gimbal_device_id=2, target_system=2, timeout_ack=1.0) is True
        assert (sent[-1].target_system, int(sent[-1].param7)) == (2, 2)
        assert mav.set_gimbal_neutral(gimbal_device_id=2, target_system=2, timeout_ack=1.0) is True
        assert (sent[-1].target_system, int(sent[-1].param7)) == (2, 2)
        assert mav.set_gimbal_target(48.85, 2.35, 100.0, target_system=2, timeout_ack=1.0) is True
        assert sent[-1].target_system == 2

        # Dual-gimbal GIMBAL_DEVICE_ATTITUDE_STATUS isolation (MNT1=1 vs MNT2=2)
        q_pitch_neg45 = [math.cos(-math.pi / 8), 0.0, math.sin(-math.pi / 8), 0.0]  # pitch = -45 deg
        q_identity = [1.0, 0.0, 0.0, 0.0]  # pitch = 0 deg
        inject(ap1, ap1.gimbal_device_attitude_status_encode(
            0, 0, 0, 0, q_pitch_neg45, 0.0, 0.0, 0.0, 0, math.nan, math.nan, gimbal_device_id=1
        ))
        inject(ap1, ap1.gimbal_device_attitude_status_encode(
            0, 0, 0, 0, q_identity, 0.0, 0.0, 0.0, 0, math.nan, math.nan, gimbal_device_id=2
        ))
        assert math.isclose(mav.gimbal_angles().pitch, -45.0, abs_tol=1e-2)
        assert math.isclose(mav.gimbal_angles(gimbal_device_id=1).pitch, -45.0, abs_tol=1e-2)
        assert math.isclose(mav.gimbal_angles(gimbal_device_id=2).pitch, 0.0, abs_tol=1e-2)
    finally:
        mav.close()


def test_parachute_and_landing_gear_offline():
    """Tests release_parachute() and set_landing_gear() offline (input validation, MAVLink params, and ACKs)."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

        def inject(msg):
            pkt = msg.pack(ap_mav)
            decoded = mav.master.mav.decode(bytearray(pkt))
            decoded._timestamp = time.time()
            mav.master.post_message(decoded)
            mav.mavthread.push_msg(decoded)

        # 1. Invalid inputs rejected before sending
        for bad_action in (-1, 3, 99, True, False, "RELEASE"):
            assert mav.release_parachute(action=bad_action) is False
        for bad_deploy in (0, 1, -1, "down", None):
            assert mav.set_landing_gear(deploy=bad_deploy) is False
        for bad_id in (-2, True, False, 0.5, "all"):
            assert mav.set_landing_gear(deploy=True, landing_gear_id=bad_id) is False

        recorded = []
        ack_result = [mavutil.mavlink.MAV_RESULT_ACCEPTED]

        def on_send(m):
            if m.get_type() == "COMMAND_LONG":
                recorded.append((m.command, m.param1, m.param2))
                inject(ap_mav.command_ack_encode(
                    m.command, ack_result[0], 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))

        mav.set_additional_send_callback(on_send)

        # 2. release_parachute(): default PARACHUTE_RELEASE, ENABLE, DISABLE, and refused ACK
        assert mav.release_parachute(timeout_ack=1.0) is True
        assert recorded[-1] == (mavutil.mavlink.MAV_CMD_DO_PARACHUTE, float(mavutil.mavlink.PARACHUTE_RELEASE), 0.0)

        assert mav.release_parachute(action=mavutil.mavlink.PARACHUTE_ENABLE, timeout_ack=1.0) is True
        assert recorded[-1] == (mavutil.mavlink.MAV_CMD_DO_PARACHUTE, float(mavutil.mavlink.PARACHUTE_ENABLE), 0.0)

        assert mav.release_parachute(action=mavutil.mavlink.PARACHUTE_DISABLE, timeout_ack=1.0) is True
        assert recorded[-1] == (mavutil.mavlink.MAV_CMD_DO_PARACHUTE, float(mavutil.mavlink.PARACHUTE_DISABLE), 0.0)

        ack_result[0] = mavutil.mavlink.MAV_RESULT_FAILED
        assert mav.release_parachute(timeout_ack=1.0) is False

        # 3. set_landing_gear(): deploy=True (param2=0), deploy=False (param2=1), custom gear ID, and refused ACK
        ack_result[0] = mavutil.mavlink.MAV_RESULT_ACCEPTED
        assert mav.set_landing_gear(deploy=True, timeout_ack=1.0) is True
        assert recorded[-1] == (mavutil.mavlink.MAV_CMD_AIRFRAME_CONFIGURATION, -1.0, 0.0)

        assert mav.set_landing_gear(deploy=False, timeout_ack=1.0) is True
        assert recorded[-1] == (mavutil.mavlink.MAV_CMD_AIRFRAME_CONFIGURATION, -1.0, 1.0)

        assert mav.set_landing_gear(deploy=True, landing_gear_id=0, timeout_ack=1.0) is True
        assert recorded[-1] == (mavutil.mavlink.MAV_CMD_AIRFRAME_CONFIGURATION, 0.0, 0.0)

        ack_result[0] = mavutil.mavlink.MAV_RESULT_UNSUPPORTED
        assert mav.set_landing_gear(deploy=False, timeout_ack=1.0) is False
    finally:
        mav.close()


def test_mission_file_import_export_offline(tmp_path):
    """Tests plug-and-play load_mission_file(), save_mission_file(), upload_mission_file(), and download_mission_file() across MP, QGC, ArduPilot, and PX4."""
    import json
    from pathlib import Path
    from pymavlink import mavwp
    from pyMAVLinCS import MissionPlan
    from pyMAVLinCS.mavtypes import HomePosition

    repo_root = Path(__file__).resolve().parent.parent

    # 1. Real ArduPilot WPL 110 mission, zero-home WPL 110, fence WPL 110, rally WPL 110, and QGC .plan files
    sample_wpl = repo_root / "tests" / "ardupilot" / "Tools" / "autotest" / "ArduCopter_Tests" / "CopterMission" / "copter_mission.txt"
    if sample_wpl.exists():
        loaded_wpl = MAVLinCS.load_mission_file(sample_wpl)
        assert isinstance(loaded_wpl, MissionPlan)
        # 13 lines in file -> seq 0 HOME extracted to home_position + 12 actual flight items in waypoints
        assert len(loaded_wpl.waypoints) == 12
        assert loaded_wpl.waypoints[0].command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
        assert loaded_wpl.home_position is not None
        assert math.isclose(loaded_wpl.home_position.latitude_home, -35.362881, abs_tol=1e-6)

    zero_home_wpl = repo_root / "tests" / "ardupilot" / "Tools" / "autotest" / "ArduPlane_Tests" / "BootInAUTO" / "mission.txt"
    if zero_home_wpl.exists():
        loaded_zh = MAVLinCS.load_mission_file(zero_home_wpl)
        assert loaded_zh.home_position is None
        assert loaded_zh.waypoints[0].command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF

    fence_wpl = repo_root / "tests" / "ardupilot" / "modules" / "mavlink" / "pymavlink" / "tests" / "fence-110.txt"
    if fence_wpl.exists():
        loaded_fence = MAVLinCS.load_mission_file(fence_wpl)
        assert loaded_fence.waypoints == []
        assert len(loaded_fence.geofence) == 10
        assert loaded_fence.geofence[0].command == mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION

    rally_wpl = repo_root / "tests" / "ardupilot" / "modules" / "mavlink" / "pymavlink" / "tests" / "rally-110.txt"
    if rally_wpl.exists():
        loaded_rally = MAVLinCS.load_mission_file(rally_wpl)
        assert loaded_rally.waypoints == []
        assert len(loaded_rally.rally_points) >= 2
        assert loaded_rally.rally_points[0].command == mavutil.mavlink.MAV_CMD_NAV_RALLY_POINT

    sample_plan = repo_root / "tests" / "ardupilot" / "libraries" / "SITL" / "examples" / "Webots" / "mission_test_sitl.plan"
    if sample_plan.exists():
        loaded_qgc = MAVLinCS.load_mission_file(sample_plan)
        assert len(loaded_qgc.waypoints) == 6
        assert loaded_qgc.waypoints[0].command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
        assert loaded_qgc.home_position is not None
        assert math.isclose(loaded_qgc.home_position.altitude_home, 584.04, rel_tol=1e-4)

    # 2. Full roundtrip: WPL 110 (.waypoints) + pymavlink.mavwp interoperability + Mission Planner cmd=0 quirk
    waypoints = [
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, x=48.100000, y=2.200000, z=45.0, param1=15.0),
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, x=48.102500, y=2.203500, z=50.0, param1=2.0),
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH),
    ]
    wpl_file = tmp_path / "mission.waypoints"
    MAVLinCS.save_mission_file(wpl_file, waypoints, home_position=(48.100000, 2.200000, 120.0))

    # pymavlink.mavwp sees 4 WPL rows (seq 0 HOME + 3 mission items)
    loader = mavwp.MAVWPLoader()
    assert loader.load(str(wpl_file)) == 1 + len(waypoints)

    wpl_reloaded = MAVLinCS.load_mission_file(wpl_file)
    assert len(wpl_reloaded.waypoints) == len(waypoints)
    assert wpl_reloaded.home_position == HomePosition(48.100000, 2.200000, 120.0)
    assert wpl_reloaded.waypoints[0].command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
    assert math.isclose(wpl_reloaded.waypoints[0].param1, 15.0, rel_tol=1e-6)
    assert math.isclose(wpl_reloaded.waypoints[1].x, 48.102500, abs_tol=1e-6)

    # Cross-format conversion: MissionPlan without HOME -> .waypoints -> .plan -> MissionPlan (never eats WP1!)
    in_air_wps = [
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, x=48.111, y=2.222, z=30.0),
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, x=48.115, y=2.228, z=35.0),
    ]
    in_air_plan_path = tmp_path / "in_air.plan"
    in_air_wpl_path = tmp_path / "in_air.waypoints"
    MAVLinCS.save_mission_file(in_air_plan_path, in_air_wps)
    assert MAVLinCS.load_mission_file(in_air_plan_path).waypoints == in_air_wps
    MAVLinCS.save_mission_file(in_air_wpl_path, MAVLinCS.load_mission_file(in_air_plan_path))
    assert MAVLinCS.load_mission_file(in_air_wpl_path).waypoints == in_air_wps

    # Mission Planner seq 0 command=0 quirk + comments/blank lines
    mp_quirk = tmp_path / "mp_home_zero.waypoints"
    mp_quirk.write_text(
        "QGC WPL 110\n"
        "# comment line\n\n"
        "0\t1\t0\t0\t0\t0\t0\t0\t48.1\t2.2\t100.0\t1\n"
        "1\t0\t3\t22\t15\t0\t0\t0\t48.1\t2.2\t30.0\t1\n",
        encoding="utf-8",
    )
    mp_loaded = MAVLinCS.load_mission_file(mp_quirk)
    assert len(mp_loaded.waypoints) == 1
    assert mp_loaded.waypoints[0].command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
    assert mp_loaded.home_position == HomePosition(48.1, 2.2, 100.0)

    # 3. Full roundtrip: QGroundControl .plan (waypoints + home + inclusion/exclusion polygons & circles + breachReturn + rally)
    geofence = [
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT, x=48.1005, y=2.2005, z=60.0, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT),
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, param1=4.0, x=48.09, y=2.19, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT),
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, param1=4.0, x=48.11, y=2.19, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT),
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, param1=4.0, x=48.11, y=2.21, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT),
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, param1=4.0, x=48.09, y=2.21, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT),
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, param1=3.0, x=48.101, y=2.201, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT),
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, param1=3.0, x=48.102, y=2.201, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT),
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, param1=3.0, x=48.1015, y=2.202, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT),
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION, param1=500.0, x=48.10, y=2.20, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT),
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION, param1=40.0, x=48.103, y=2.203, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT),
    ]
    rally_points = [
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_RALLY_POINT, x=48.105, y=2.205, z=65.0, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT),
        MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_RALLY_POINT, x=48.095, y=2.195, z=70.0, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT),
    ]
    plan_file = tmp_path / "full_flight.plan"
    MAVLinCS.save_mission_file(
        plan_file,
        waypoints=waypoints,
        geofence=geofence,
        rally_points=rally_points,
        home_position=HomePosition(48.100000, 2.200000, 120.0),
    )

    raw_doc = json.loads(plan_file.read_text(encoding="utf-8"))
    assert raw_doc["fileType"] == "Plan"
    assert len(raw_doc["mission"]["items"]) == 3
    assert len(raw_doc["geoFence"]["polygons"]) == 2
    assert len(raw_doc["geoFence"]["circles"]) == 2
    assert len(raw_doc["rallyPoints"]["points"]) == 2

    reloaded_plan = MAVLinCS.load_mission_file(plan_file)
    assert reloaded_plan.waypoints == waypoints
    assert reloaded_plan.geofence == geofence
    assert reloaded_plan.rally_points == rally_points
    assert reloaded_plan.home_position == HomePosition(48.100000, 2.200000, 120.0)

    # Save directly from MissionPlan object -> identical reload
    plan_file_copy = tmp_path / "copy.plan"
    MAVLinCS.save_mission_file(plan_file_copy, reloaded_plan)
    assert MAVLinCS.load_mission_file(plan_file_copy) == reloaded_plan

    # NaN param4 (default yaw) serializes cleanly to JSON null (strict RFC 8259 JSON) and 0.0 in WPL 110
    nan_yaw_wp = [MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, x=48.1, y=2.2, z=25.0, param4=math.nan)]
    nan_plan_path = tmp_path / "nan_yaw.plan"
    nan_wpl_path = tmp_path / "nan_yaw.waypoints"
    MAVLinCS.save_mission_file(nan_plan_path, nan_yaw_wp)
    assert json.loads(nan_plan_path.read_text(encoding="utf-8"))["mission"]["items"][0]["params"][3] is None
    MAVLinCS.save_mission_file(nan_wpl_path, nan_yaw_wp)
    assert len(MAVLinCS.load_mission_file(nan_wpl_path).waypoints) == 1

    # 4. ComplexItems (TransectStyleComplexItem.Items, fwLandingPattern, vtolLandingPattern, unexpanded error) + DO_JUMP doJumpId remapping
    complex_plan = tmp_path / "complex.plan"
    complex_plan.write_text(json.dumps({
        "fileType": "Plan",
        "version": 1,
        "mission": {
            "version": 2,
            "items": [
                {"type": "SimpleItem", "doJumpId": 1, "command": 22, "frame": 3, "params": [15, 0, 0, None, 48.1, 2.2, 50]},
                {
                    "type": "ComplexItem",
                    "doJumpId": 5,  # Non-contiguous doJumpId (e.g. items 2..4 deleted in QGC)
                    "complexItemType": "survey",
                    "TransectStyleComplexItem": {
                        "Items": [
                            {"type": "SimpleItem", "command": 16, "frame": 3, "params": [0, 0, 0, None, 48.11, 2.21, 50]},
                            {"type": "SimpleItem", "command": 16, "frame": 3, "params": [0, 0, 0, None, 48.12, 2.22, 50]},
                        ]
                    },
                },
                {"type": "SimpleItem", "doJumpId": 9, "command": 177, "frame": 2, "params": [5, 2, 0, 0, 0, 0, 0]},
                {
                    "type": "ComplexItem",
                    "complexItemType": "fwLandingPattern",
                    "altitudesAreRelative": True,
                    "landingApproachCoordinate": [48.13, 2.23, 40],
                    "landCoordinate": [48.10, 2.20, 0],
                    "loiterRadius": 75.0,
                    "loiterClockwise": False,
                },
            ],
        },
        "geoFence": {"version": 1, "polygons": [[[48.0, 2.0], [48.1, 2.0], [48.1, 2.1]]]},
        "rallyPoints": {"version": 2, "points": []},
    }), encoding="utf-8")
    parsed_complex = MAVLinCS.load_mission_file(complex_plan)
    # 1 TAKEOFF + 2 survey WPs + 1 DO_JUMP + 3 fwLandingPattern items (DO_LAND_START, LOITER_TO_ALT, NAV_LAND) = 7
    assert len(parsed_complex.waypoints) == 7
    assert parsed_complex.waypoints[3].command == mavutil.mavlink.MAV_CMD_DO_JUMP
    assert parsed_complex.waypoints[3].param1 == 2.0  # doJumpId 5 -> 2nd item in waypoints!
    assert parsed_complex.waypoints[4].command == mavutil.mavlink.MAV_CMD_DO_LAND_START
    assert parsed_complex.waypoints[5].command == mavutil.mavlink.MAV_CMD_NAV_LOITER_TO_ALT
    assert parsed_complex.waypoints[5].param2 == -75.0  # CCW
    assert parsed_complex.waypoints[6].command == mavutil.mavlink.MAV_CMD_NAV_LAND
    assert len(parsed_complex.geofence) == 3

    # Unexpanded ComplexItem raises ValueError instead of silently truncating mission
    unexpanded = tmp_path / "unexpanded.plan"
    unexpanded.write_text(json.dumps({
        "fileType": "Plan",
        "version": 1,
        "mission": {"version": 2, "items": [{"type": "ComplexItem", "complexItemType": "survey"}]},
    }), encoding="utf-8")
    with pytest.raises(ValueError, match="ComplexItem"):
        MAVLinCS.load_mission_file(unexpanded)

    # Invalid / unsupported inputs
    with pytest.raises(FileNotFoundError):
        MAVLinCS.load_mission_file(tmp_path / "does_not_exist.plan")
    bad_file = tmp_path / "bad.waypoints"
    bad_file.write_text("INVALID HEADER\n", encoding="utf-8")
    with pytest.raises(ValueError):
        MAVLinCS.load_mission_file(bad_file)
    with pytest.raises(ValueError):
        MAVLinCS.save_mission_file(tmp_path / "unknown.xyz", waypoints)

    # 5. Offline upload_mission_file() & download_mission_file() across BOTH ArduPilot (drifted HOME) and PX4!
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        storage: dict[int, list] = {}
        expected_count: dict[int, int] = {}
        is_px4 = [False]

        def push(msg):
            pkt = msg.pack(ap_mav)
            decoded = mav.master.mav.decode(bytearray(pkt))
            decoded._timestamp = time.time()
            mav.master.post_message(decoded)
            mav.mavthread.push_msg(decoded)

        def on_send(m):
            mtype = m.get_type()
            mt = getattr(m, "mission_type", mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
            if mtype == "MISSION_CLEAR_ALL":
                storage[mt] = []
                push(ap_mav.mission_ack_encode(
                    mav.master.source_system, mav.master.source_component,
                    mavutil.mavlink.MAV_MISSION_ACCEPTED, mission_type=mt,
                ))
            elif mtype == "MISSION_COUNT":
                expected_count[mt] = m.count
                storage[mt] = []
                if m.count > 0:
                    push(ap_mav.mission_request_int_encode(
                        mav.master.source_system, mav.master.source_component, 0, mission_type=mt,
                    ))
                else:
                    push(ap_mav.mission_ack_encode(
                        mav.master.source_system, mav.master.source_component,
                        mavutil.mavlink.MAV_MISSION_ACCEPTED, mission_type=mt,
                    ))
            elif mtype == "MISSION_ITEM_INT":
                # Simulate ArduPilot overwriting wire seq 0 with its actual drifted GPS HOME (48.1008, 2.2009, 125m)
                if not is_px4[0] and mt == mavutil.mavlink.MAV_MISSION_TYPE_MISSION and m.seq == 0:
                    m = ap_mav.mission_item_int_encode(
                        0, 0, 0, mavutil.mavlink.MAV_FRAME_GLOBAL, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 1,
                        0, 0, 0, 0, int(48.1008 * 1e7), int(2.2009 * 1e7), 125.0, mission_type=mt,
                    )
                storage[mt].append(m)
                if len(storage[mt]) < expected_count[mt]:
                    push(ap_mav.mission_request_int_encode(
                        mav.master.source_system, mav.master.source_component, len(storage[mt]), mission_type=mt,
                    ))
                else:
                    push(ap_mav.mission_ack_encode(
                        mav.master.source_system, mav.master.source_component,
                        mavutil.mavlink.MAV_MISSION_ACCEPTED, mission_type=mt,
                    ))
            elif mtype == "MISSION_REQUEST_LIST":
                push(ap_mav.mission_count_encode(
                    mav.master.source_system, mav.master.source_component, len(storage.get(mt, [])), mission_type=mt,
                ))
            elif mtype == "MISSION_REQUEST_INT":
                stored = storage[mt][m.seq]
                push(ap_mav.mission_item_int_encode(
                    mav.master.source_system, mav.master.source_component, m.seq,
                    stored.frame, stored.command, 0, 1,
                    stored.param1, stored.param2, stored.param3, stored.param4,
                    stored.x, stored.y, stored.z, mission_type=mt,
                ))

        mav.set_additional_send_callback(on_send)

        # 5a. ArduPilot: wire has 1 + 3 = 4 items; drifted HOME never duplicates into downloaded .plan or .waypoints!
        push(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR,
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            0, 0, mavutil.mavlink.MAV_STATE_STANDBY,
        ))
        assert mav.upload_mission_file(plan_file, timeout=5.0) is True
        assert len(storage[mavutil.mavlink.MAV_MISSION_TYPE_MISSION]) == 1 + len(waypoints)
        assert len(storage[mavutil.mavlink.MAV_MISSION_TYPE_FENCE]) == len(geofence)
        assert len(storage[mavutil.mavlink.MAV_MISSION_TYPE_RALLY]) == len(rally_points)

        dl_plan_path = tmp_path / "downloaded_ap.plan"
        assert mav.download_mission_file(dl_plan_path, timeout=5.0) is True
        dl_plan = MAVLinCS.load_mission_file(dl_plan_path)
        assert len(dl_plan.waypoints) == len(waypoints)
        assert dl_plan.waypoints[0].command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
        assert len(dl_plan.geofence) == len(geofence)
        assert len(dl_plan.rally_points) == len(rally_points)
        assert math.isclose(dl_plan.home_position.latitude_home, 48.1008, abs_tol=1e-5)

        dl_wpl_path = tmp_path / "downloaded_ap.waypoints"
        assert mav.download_mission_file(dl_wpl_path, timeout=5.0) is True
        dl_wpl = MAVLinCS.load_mission_file(dl_wpl_path)
        assert len(dl_wpl.waypoints) == len(waypoints)
        assert math.isclose(dl_wpl.home_position.latitude_home, 48.1008, abs_tol=1e-5)

        # Mission Planner .fen and .ral standalone WPL 110 downloads & re-uploads
        dl_fen_path = tmp_path / "downloaded_ap.fen"
        dl_ral_path = tmp_path / "downloaded_ap.ral"
        assert mav.download_mission_file(dl_fen_path, timeout=5.0) is True
        assert mav.download_mission_file(dl_ral_path, timeout=5.0) is True
        assert MAVLinCS.load_mission_file(dl_fen_path).geofence == geofence
        assert MAVLinCS.load_mission_file(dl_ral_path).rally_points == rally_points

        # 5b. PX4: wire has exact item count (no seq 0 HOME), and DO_JUMP shifts to 0-based on wire & back to 1-based!
        is_px4[0] = True
        push(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR,
            mavutil.mavlink.MAV_AUTOPILOT_PX4,
            0, 0, mavutil.mavlink.MAV_STATE_STANDBY,
        ))
        assert mav.upload_mission_file(complex_plan, timeout=5.0) is True
        px4_wire = storage[mavutil.mavlink.MAV_MISSION_TYPE_MISSION]
        assert len(px4_wire) == 7  # No fake seq 0 HOME sent to PX4!
        assert px4_wire[0].command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
        assert px4_wire[3].command == mavutil.mavlink.MAV_CMD_DO_JUMP
        assert px4_wire[3].param1 == 1.0  # 0-based index 1 on PX4 wire (2nd item)
        px4_dl = mav.download_mission(timeout=5.0)
        assert len(px4_dl) == 7
        assert px4_dl[3].param1 == 2.0  # Restored to 1-based item #2!

        # Missing file / invalid extension return False gracefully
        assert mav.upload_mission_file(tmp_path / "missing.plan") is False
        assert mav.download_mission_file(tmp_path / "bad.xyz") is False
    finally:
        mav.close()


def test_pause_and_resume_mission_offline(tmp_path):
    """Tests pause_mission() and resume_mission() across ArduCopter, ArduPlane/VTOL, and PX4."""
    from pymavlink.dialects.v20 import ardupilotmega as mavlink2

    mav = MAVLinCS(
        address="udpout:127.0.0.1:14596",
        timeout_heartbeat=0,
        mavlogfile=str(tmp_path / "pause_resume.tlog"),
        relative_path_to_cwd=False,
        pos_rate=0,
    )
    try:
        mav.master.target_system = 1
        ap_mav = mavlink2.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)

        def inject(msg):
            raw = msg.pack(ap_mav)
            parsed = mav.master.mav.parse_char(raw)
            if parsed is not None:
                parsed._timestamp = time.time()
                mav.master.sysid_state[1].messages[parsed.get_type()] = parsed
                mav.mavthread.push_msg(parsed)

        def set_vehicle(mav_type, autopilot, custom_mode=0, base_mode=mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED, vtol_state=None):
            inject(ap_mav.heartbeat_encode(
                mav_type,
                autopilot,
                base_mode,
                custom_mode,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            ))
            if vtol_state is not None:
                inject(ap_mav.extended_sys_state_encode(
                    vtol_state,
                    mavutil.mavlink.MAV_LANDED_STATE_IN_AIR,
                ))

        recorded = []
        pause_ack = [mavutil.mavlink.MAV_RESULT_ACCEPTED]
        vehicle_cfg = {"mav_type": mavutil.mavlink.MAV_TYPE_QUADROTOR, "autopilot": mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA}

        def on_send(m):
            if m.get_type() != "COMMAND_LONG":
                return
            recorded.append((m.command, m.param1, m.param2, m.param3))
            if m.command == mavutil.mavlink.MAV_CMD_DO_PAUSE_CONTINUE:
                if pause_ack[0] is not None:
                    inject(ap_mav.command_ack_encode(
                        m.command, pause_ack[0], 0, 0,
                        mav.master.source_system, mav.master.source_component,
                    ))
            elif m.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                inject(ap_mav.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))
                # Update simulated HEARTBEAT to the newly requested mode
                if vehicle_cfg["autopilot"] == mavutil.mavlink.MAV_AUTOPILOT_PX4:
                    px4_custom = (int(m.param2) << 16) | (int(m.param3) << 24)
                    set_vehicle(vehicle_cfg["mav_type"], vehicle_cfg["autopilot"], custom_mode=px4_custom, base_mode=int(m.param1))
                else:
                    set_vehicle(vehicle_cfg["mav_type"], vehicle_cfg["autopilot"], custom_mode=int(m.param2))

        mav.set_additional_send_callback(on_send)

        # 1. ArduCopter in AUTO: native MAV_CMD_DO_PAUSE_CONTINUE pause (param1=0) and resume (param1=1)
        copter_modes = mavutil.mode_mapping_byname(mavutil.mavlink.MAV_TYPE_QUADROTOR)
        vehicle_cfg.update(mav_type=mavutil.mavlink.MAV_TYPE_QUADROTOR, autopilot=mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        set_vehicle(mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, custom_mode=copter_modes["AUTO"])

        assert mav.pause_mission(timeout_ack=1.0) is True
        assert recorded[-1] == (mavutil.mavlink.MAV_CMD_DO_PAUSE_CONTINUE, 0.0, 0.0, 0.0)
        assert mav.resume_mission(timeout_ack=1.0) is True
        assert recorded[-1] == (mavutil.mavlink.MAV_CMD_DO_PAUSE_CONTINUE, 1.0, 0.0, 0.0)

        # 2. ArduCopter refused DO_PAUSE_CONTINUE: returns False when force=False, falls back to BRAKE when force=True
        recorded.clear()
        pause_ack[0] = mavutil.mavlink.MAV_RESULT_FAILED
        assert mav.pause_mission(force=False, timeout_ack=1.0, timeout_set_mode=1.0) is False
        assert len(recorded) == 1 and recorded[0][0] == mavutil.mavlink.MAV_CMD_DO_PAUSE_CONTINUE
        assert mav.mode() == "AUTO"

        recorded.clear()
        assert mav.pause_mission(force=True, timeout_ack=1.0, timeout_set_mode=1.0) is True
        assert recorded[0][0] == mavutil.mavlink.MAV_CMD_DO_PAUSE_CONTINUE
        assert recorded[1][0] == mavutil.mavlink.MAV_CMD_DO_SET_MODE
        assert int(recorded[1][2]) == copter_modes["BRAKE"]
        assert mav.mode() == "BRAKE"

        assert mav.resume_mission(timeout_ack=1.0, timeout_set_mode=1.0) is True
        assert recorded[-1][0] == mavutil.mavlink.MAV_CMD_DO_SET_MODE
        assert int(recorded[-1][2]) == copter_modes["AUTO"]
        assert mav.mode() == "AUTO"

        # 3. ArduCopter timeout (timeout_ack=0) must NOT fall back to BRAKE even with force=True
        recorded.clear()
        pause_ack[0] = None
        assert mav.pause_mission(force=True, timeout_ack=0) is False
        assert len(recorded) == 1 and recorded[0][0] == mavutil.mavlink.MAV_CMD_DO_PAUSE_CONTINUE
        assert mav.mode() == "AUTO"

        # 4. ArduPlane Fixed-Wing: pauses directly via LOITER and resumes via AUTO (no DO_PAUSE_CONTINUE sent)
        plane_modes = mavutil.mode_mapping_byname(mavutil.mavlink.MAV_TYPE_FIXED_WING)
        vehicle_cfg.update(mav_type=mavutil.mavlink.MAV_TYPE_FIXED_WING, autopilot=mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        set_vehicle(mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, custom_mode=plane_modes["AUTO"], vtol_state=mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED)
        recorded.clear()

        assert mav.pause_mission(timeout_ack=1.0, timeout_set_mode=1.0) is True
        assert len(recorded) == 1 and recorded[0][0] == mavutil.mavlink.MAV_CMD_DO_SET_MODE
        assert int(recorded[0][2]) == plane_modes["LOITER"]
        assert mav.mode() == "LOITER"

        assert mav.resume_mission(timeout_ack=1.0, timeout_set_mode=1.0) is True
        assert recorded[-1][0] == mavutil.mavlink.MAV_CMD_DO_SET_MODE
        assert int(recorded[-1][2]) == plane_modes["AUTO"]
        assert mav.mode() == "AUTO"

        # 5. ArduPlane QuadPlane/VTOL: QLOITER when hovering in MC, LOITER when flying in FW, AUTO on resume
        vehicle_cfg.update(mav_type=mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR, autopilot=mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        set_vehicle(mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, custom_mode=plane_modes["AUTO"], vtol_state=mavutil.mavlink.MAV_VTOL_STATE_MC)
        assert mav.pause_mission(timeout_ack=1.0, timeout_set_mode=1.0) is True
        assert mav.mode() == "QLOITER"
        assert mav.resume_mission(timeout_ack=1.0, timeout_set_mode=1.0) is True
        assert mav.mode() == "AUTO"

        set_vehicle(mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, custom_mode=plane_modes["AUTO"], vtol_state=mavutil.mavlink.MAV_VTOL_STATE_FW)
        assert mav.pause_mission(timeout_ack=1.0, timeout_set_mode=1.0) is True
        assert mav.mode() == "LOITER"
        assert mav.resume_mission(timeout_ack=1.0, timeout_set_mode=1.0) is True
        assert mav.mode() == "AUTO"

        # 6. PX4: switches directly to LOITER (Hold) on pause and MISSION on resume (no DO_PAUSE_CONTINUE sent)
        px4_mission = mavutil.px4_map["MISSION"]
        px4_loiter = mavutil.px4_map["LOITER"]
        vehicle_cfg.update(mav_type=mavutil.mavlink.MAV_TYPE_QUADROTOR, autopilot=mavutil.mavlink.MAV_AUTOPILOT_PX4)
        set_vehicle(
            mavutil.mavlink.MAV_TYPE_QUADROTOR,
            mavutil.mavlink.MAV_AUTOPILOT_PX4,
            custom_mode=(px4_mission[1] << 16) | (px4_mission[2] << 24),
            base_mode=px4_mission[0],
        )
        recorded.clear()
        assert mav.pause_mission(timeout_ack=1.0, timeout_set_mode=1.0) is True
        assert len(recorded) == 1 and recorded[0][0] == mavutil.mavlink.MAV_CMD_DO_SET_MODE
        assert (int(recorded[0][2]), int(recorded[0][3])) == (px4_loiter[1], px4_loiter[2])
        assert mav.mode() == "LOITER"

        assert mav.resume_mission(timeout_ack=1.0, timeout_set_mode=1.0) is True
        assert recorded[-1][0] == mavutil.mavlink.MAV_CMD_DO_SET_MODE
        assert (int(recorded[-1][2]), int(recorded[-1][3])) == (px4_mission[1], px4_mission[2])
        assert mav.mode() == "MISSION"

        # 7. Safety guards
        mav.allow_actions = False
        assert mav.pause_mission() is False
        assert mav.resume_mission() is False
        mav.allow_actions = True
        mav.mission_ended = True
        assert mav.pause_mission() is False
        assert mav.resume_mission() is False
    finally:
        mav.close()


def test_wait_mission_item_reached_offline(tmp_path):
    """Tests wait_mission_item_reached() matching, filtering, timeouts, invalid seq, and mission_ended abort."""
    import threading
    from pymavlink.dialects.v20 import ardupilotmega as mavlink2

    mav = MAVLinCS(
        address="udpout:127.0.0.1:14597",
        timeout_heartbeat=0,
        mavlogfile=str(tmp_path / "wait_item_reached.tlog"),
        relative_path_to_cwd=False,
        pos_rate=0,
    )
    try:
        mav.master.target_system = 1
        ap1 = mavlink2.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        ap2 = mavlink2.MAVLink(None, srcSystem=2, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)

        def inject(ap_mav, seq):
            raw = ap_mav.mission_item_reached_encode(seq).pack(ap_mav)
            parsed = mav.master.mav.parse_char(raw)
            if parsed is not None:
                parsed._timestamp = time.time()
                mav.mavthread.push_msg(parsed)

        # 1. Invalid seq values rejected immediately
        for bad_seq in (-1, True, False, 1.5, "1"):
            assert mav.wait_mission_item_reached(bad_seq, timeout=1.0) is False

        # 2. Zero timeout returns None immediately
        assert mav.wait_mission_item_reached(1, timeout=0) is None

        # 3. Ignores other seq (seq=1) and wrong source_system (sysid=2, seq=2), succeeds on (sysid=1, seq=2)
        def feeder():
            time.sleep(0.05)
            inject(ap1, 1)
            time.sleep(0.05)
            inject(ap2, 2)
            time.sleep(0.05)
            inject(ap1, 2)

        t = threading.Thread(target=feeder, daemon=True)
        t.start()
        assert mav.wait_mission_item_reached(2, timeout=2.0) is True
        t.join(timeout=1.0)

        # 4. Timeout returns None when target seq does not arrive
        assert mav.wait_mission_item_reached(99, timeout=0.2) is None

        # 5. mission_ended aborts blocking wait and returns None
        def stopper():
            time.sleep(0.1)
            mav.mission_ended = True

        t_stop = threading.Thread(target=stopper, daemon=True)
        t_stop.start()
        assert mav.wait_mission_item_reached(5, timeout=5.0) is None
        t_stop.join(timeout=1.0)
    finally:
        mav.close()


def test_sensor_and_preflight_diagnostics_offline(tmp_path):
    """Tests gps_info, battery_status, rangefinder, radio_status, rc_channels, sensor_health, and vibration offline."""
    from pymavlink.dialects.v20 import ardupilotmega as mavlink2

    mav = MAVLinCS(
        address="udpout:127.0.0.1:14598",
        timeout_heartbeat=0,
        mavlogfile=str(tmp_path / "sensor_diag.tlog"),
        relative_path_to_cwd=False,
        pos_rate=0,
    )
    try:
        mav.master.target_system = 1
        ap = mavlink2.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)

        def inject(msg, ts=None):
            raw = msg.pack(ap)
            parsed = mav.master.mav.parse_char(raw)
            assert parsed is not None
            parsed._timestamp = ts if ts is not None else time.time()
            mav.master.post_message(parsed)

        # 1. Defaults when no messages have been received
        g0 = mav.gps_info()
        assert math.isnan(g0.fix_type) and g0.fix_type_str == "UNKNOWN" and math.isnan(g0.hdop) and math.isnan(g0.satellites_visible)

        b0 = mav.battery_status()
        assert math.isnan(b0.voltage) and math.isnan(b0.current) and math.isnan(b0.remaining) and b0.cell_voltages == ()

        r0 = mav.rangefinder()
        assert math.isnan(r0.distance) and math.isnan(r0.min_distance) and math.isnan(r0.voltage)

        rad0 = mav.radio_status()
        assert math.isnan(rad0.rssi) and math.isnan(rad0.remrssi) and math.isnan(rad0.rxerrors)

        rc0 = mav.rc_channels()
        assert math.isnan(rc0.chancount) and rc0.channels == () and math.isnan(rc0.rssi)

        sh0 = mav.sensor_health()
        assert sh0.gyro is None and sh0.gps is None and sh0.battery is None and math.isnan(sh0.present_flags)

        vib0 = mav.vibration()
        assert math.isnan(vib0.vibration_x) and math.isnan(vib0.clipping_0)

        # 2. gps_info() with valid values and unknown sentinels
        inject(ap.gps_raw_int_encode(
            0, 3, int(48.8 * 1e7), int(2.3 * 1e7), 50000,
            125, 210, 1450, 9050, 12
        ))
        g1 = mav.gps_info()
        assert g1.fix_type == 3 and g1.fix_type_str == "GPS_FIX_TYPE_3D_FIX"
        assert g1.satellites_visible == 12
        assert math.isclose(g1.hdop, 1.25) and math.isclose(g1.vdop, 2.10)
        assert math.isclose(g1.groundspeed, 14.5) and math.isclose(g1.cog, 90.5)

        inject(ap.gps_raw_int_encode(0, 0, 0, 0, 0, 65535, 65535, 65535, 65535, 255))
        g2 = mav.gps_info()
        assert g2.fix_type == 0 and math.isnan(g2.satellites_visible) and math.isnan(g2.hdop) and math.isnan(g2.cog)

        # 3. battery_status(): SYS_STATUS fallback first, then full BATTERY_STATUS
        present_bits = (
            mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_GYRO
            | mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_ACCEL
            | mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_MAG
            | mavutil.mavlink.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
            | mavutil.mavlink.MAV_SYS_STATUS_SENSOR_GPS
            | mavutil.mavlink.MAV_SYS_STATUS_SENSOR_BATTERY
            | mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
        )
        health_bits = present_bits & ~mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_MAG  # mag unhealthy
        inject(ap.sys_status_encode(
            present_bits, present_bits, health_bits,
            500, 16200, 1550, 82, 0, 0, 0, 0, 0, 0
        ))
        b_sys = mav.battery_status()
        assert math.isclose(b_sys.voltage, 16.2)
        assert math.isclose(b_sys.current, 15.5)
        assert b_sys.remaining == 82
        assert b_sys.cell_voltages == () and math.isnan(b_sys.consumed_mah) and math.isnan(b_sys.temperature)

        voltages = [4150, 4140, 4160, 4150] + [65535] * 6
        inject(ap.battery_status_encode(
            0, 0, 0, 3250, voltages, 1230, 850, -1, 78,
            time_remaining=640, charge_state=1, voltages_ext=[0, 0, 0, 0], mode=0, fault_bitmask=0
        ))
        b_full = mav.battery_status()
        assert len(b_full.cell_voltages) == 4
        assert math.isclose(b_full.cell_voltages[0], 4.15)
        assert math.isclose(b_full.voltage, 16.6, abs_tol=1e-6)
        assert math.isclose(b_full.current, 12.3)
        assert b_full.remaining == 78
        assert math.isclose(b_full.consumed_mah, 850.0)
        assert math.isclose(b_full.temperature, 32.5)
        assert b_full.time_remaining == 640

        # High-voltage pack (> 65.534 V) encoded with 65534 mV chunks (ArduPilot & PX4)
        hv_voltages = [65534, 6466] + [65535] * 8
        inject(ap.battery_status_encode(
            0, 0, 0, 32767, hv_voltages, -1, -1, -1, -1,
            time_remaining=0, charge_state=0, voltages_ext=[0, 0, 0, 0], mode=0, fault_bitmask=0
        ))
        b_hv = mav.battery_status()
        assert math.isclose(b_hv.voltage, 72.0, abs_tol=1e-6)

        # Multi-battery isolation (id=0 vs id=1)
        inject(ap.battery_status_encode(
            1, 0, 0, 32767, [12400] + [65535] * 9, 250, -1, -1, 50,
            time_remaining=0, charge_state=0, voltages_ext=[0, 0, 0, 0], mode=0, fault_bitmask=0
        ))
        assert math.isclose(mav.battery_status(battery_id=0).voltage, 72.0, abs_tol=1e-6)
        assert math.isclose(mav.battery_status(battery_id=1).voltage, 12.4, abs_tol=1e-6)
        assert math.isnan(mav.battery_status(battery_id=2).voltage)

        # 4. sensor_health() verified against injected SYS_STATUS
        sh = mav.sensor_health()
        assert sh.gyro is True and sh.accel is True and sh.mag is False
        assert sh.baro is True and sh.gps is True and sh.battery is True and sh.prearm_check is True
        assert sh.airspeed is None and sh.rc_receiver is None
        assert sh.present_flags == present_bits and sh.health_flags == health_bits

        # Telemetry edge cases: battery_percentage=-1 -> NaN, ARMING_CHECK=0 -> prearm_check=None, equator gps_3d_fix, wind [0, 360)
        inject(ap.sys_status_encode(
            present_bits, present_bits & ~mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK,
            health_bits & ~mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK,
            500, 16200, -1, -1, 0, 0, 0, 0, 0, 0
        ))
        assert math.isnan(mav.battery_percentage())
        assert mav.sensor_health().prearm_check is None

        inject(ap.gps_raw_int_encode(0, 3, 0, int(2.3 * 1e7), 50000, 100, 100, 0, 0, 10))
        assert mav.gps_3d_fix() is True

        inject(ap.wind_encode(-90.0, 5.5, 0.2))
        assert math.isclose(mav.wind().direction, 270.0)
        inject(ap.wind_encode(360.0, 5.5, 0.2))
        assert math.isclose(mav.wind().direction, 0.0)

        # 5. rangefinder(): DISTANCE_SENSOR then newer RANGEFINDER
        t0 = time.time()
        inject(ap.distance_sensor_encode(
            1000, 20, 4000, 345, 0, 0,
            mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_270, 0,
            0.0, 0.0, [0.0, 0.0, 0.0, 0.0], 88
        ), ts=t0)
        r_ds = mav.rangefinder()
        assert math.isclose(r_ds.distance, 3.45)
        assert math.isclose(r_ds.min_distance, 0.20) and math.isclose(r_ds.max_distance, 40.0)
        assert r_ds.orientation == mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_270
        assert r_ds.signal_quality == 88 and math.isnan(r_ds.voltage)

        inject(ap.rangefinder_encode(4.12, 1.85), ts=t0 + 1.0)
        r_both = mav.rangefinder()
        assert math.isclose(r_both.distance, 4.12, abs_tol=1e-5)
        assert math.isclose(r_both.voltage, 1.85, abs_tol=1e-5)
        assert math.isclose(r_both.max_distance, 40.0)

        # Multi-instance DISTANCE_SENSOR isolation (downward id=0 vs forward proximity id=10)
        inject(ap.distance_sensor_encode(
            1001, 20, 4000, 950, 0, 10,
            mavutil.mavlink.MAV_SENSOR_ROTATION_NONE, 0,
            0.0, 0.0, [0.0, 0.0, 0.0, 0.0], 95
        ), ts=t0 + 2.0)
        assert math.isclose(mav.rangefinder(sensor_id=10).distance, 9.5)
        assert math.isclose(mav.rangefinder(orientation=mavutil.mavlink.MAV_SENSOR_ROTATION_NONE).distance, 9.5)
        assert math.isclose(mav.rangefinder(orientation=mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_270).distance, 4.12, abs_tol=1e-5)

        # Multi-port SERVO_OUTPUT_RAW isolation (port=0 ch 1-16 vs port=1 ch 17-32)
        inject(ap.servo_output_raw_encode(0, 0, 1100, 1200, 0, 0, 0, 0, 0, 0))
        inject(ap.servo_output_raw_encode(0, 1, 1700, 1800, 0, 0, 0, 0, 0, 0))
        assert mav.servo_pwm(1) == 1100
        assert mav.servo_pwm(17) == 1700
        assert math.isnan(mav.servo_pwm(33))

        # 6. radio_status()
        inject(ap.radio_status_encode(190, 185, 95, 42, 45, 3, 12))
        rad = mav.radio_status()
        assert rad.rssi == 190 and rad.remrssi == 185 and rad.txbuf == 95
        assert rad.noise == 42 and rad.remnoise == 45 and rad.rxerrors == 3 and rad.fixed == 12

        inject(ap.radio_status_encode(255, 255, 100, 255, 255, 0, 0))
        rad_unk = mav.radio_status()
        assert math.isnan(rad_unk.rssi) and math.isnan(rad_unk.remrssi) and math.isnan(rad_unk.noise)

        # 7. rc_channels()
        chans = [1500, 1500, 1100, 1500, 1800, 1000, 1500, 1500] + [65535] * 10
        inject(ap.rc_channels_encode(1234, 8, *chans, 210))
        rc = mav.rc_channels()
        assert rc.chancount == 8
        assert rc.channels == (1500, 1500, 1100, 1500, 1800, 1000, 1500, 1500)
        assert rc.rssi == 210

        # 8. vibration()
        inject(ap.vibration_encode(1000, 4.5, 5.2, 7.8, 0, 2, 1))
        vib = mav.vibration()
        assert math.isclose(vib.vibration_x, 4.5, abs_tol=1e-5)
        assert math.isclose(vib.vibration_y, 5.2, abs_tol=1e-5)
        assert math.isclose(vib.vibration_z, 7.8, abs_tol=1e-5)
        assert (vib.clipping_0, vib.clipping_1, vib.clipping_2) == (0, 2, 1)
    finally:
        mav.close()


def test_vision_position_and_odometry_offline(tmp_path):
    """Tests send_vision_position_estimate() and send_odometry() offline (payloads, covariances, validation, guards)."""
    mav = MAVLinCS(
        address="udpout:127.0.0.1:14599",
        timeout_heartbeat=0,
        mavlogfile=str(tmp_path / "vio_odom.tlog"),
        relative_path_to_cwd=False,
        pos_rate=0,
    )
    try:
        sent = []
        mav.set_additional_send_callback(lambda m: sent.append(m))

        # 1. send_vision_position_estimate(): default unknown covariance (NaN in [0]), 6-element diagonal, 21-element full
        assert mav.send_vision_position_estimate(x=1.5, y=-2.0, z=-3.5, roll=0.1, pitch=-0.05, yaw=1.57, reset_counter=2, time_usec=123456) is True
        vpe1 = sent[-1]
        assert vpe1.get_type() == "VISION_POSITION_ESTIMATE"
        assert vpe1.usec == 123456 and vpe1.reset_counter == 2
        assert math.isclose(vpe1.x, 1.5, abs_tol=1e-5) and math.isclose(vpe1.z, -3.5, abs_tol=1e-5)
        assert math.isnan(vpe1.covariance[0]) and len(vpe1.covariance) == 21

        assert mav.send_vision_position_estimate(
            x=0.0, y=0.0, z=-1.0, covariance=(0.01, 0.02, 0.03, 0.04, 0.05, 0.06)
        ) is True
        vpe2 = sent[-1]
        for idx, expected in zip((0, 6, 11, 15, 18, 20), (0.01, 0.02, 0.03, 0.04, 0.05, 0.06)):
            assert math.isclose(vpe2.covariance[idx], expected, abs_tol=1e-6)
        assert vpe2.covariance[1] == 0.0

        full_cov = [float(i) * 0.001 for i in range(21)]
        assert mav.send_vision_position_estimate(x=0.0, y=0.0, z=0.0, covariance=full_cov) is True
        assert math.isclose(sent[-1].covariance[20], 0.02, abs_tol=1e-6)

        # Invalid inputs for send_vision_position_estimate()
        assert mav.send_vision_position_estimate(math.nan, 0.0, 0.0) is False
        assert mav.send_vision_position_estimate(0.0, 0.0, 0.0, covariance=[0.1, 0.2]) is False
        assert mav.send_vision_position_estimate(0.0, 0.0, 0.0, reset_counter=300) is False
        assert mav.send_vision_position_estimate(0.0, 0.0, 0.0, time_usec=-1) is False

        # 2. send_odometry(): full 6-DoF pose + twist, and partial/default NaN fields
        assert mav.send_odometry(
            x=2.0, y=3.0, z=-4.0,
            q=(1.0, 0.0, 0.0, 0.0),
            vx=0.5, vy=-0.2, vz=0.1,
            rollspeed=0.01, pitchspeed=0.02, yawspeed=0.03,
            pose_covariance=(0.05, 0.05, 0.05, 0.01, 0.01, 0.02),
            velocity_covariance=(0.1, 0.1, 0.1, 0.02, 0.02, 0.02),
            reset_counter=4,
            estimator_type=mavutil.mavlink.MAV_ESTIMATOR_TYPE_VIO,
            quality=95,
            time_usec=999000,
        ) is True
        od1 = sent[-1]
        assert od1.get_type() == "ODOMETRY"
        assert od1.time_usec == 999000 and od1.reset_counter == 4 and od1.quality == 95
        assert od1.frame_id == mavutil.mavlink.MAV_FRAME_LOCAL_NED
        assert od1.child_frame_id == mavutil.mavlink.MAV_FRAME_BODY_FRD
        assert od1.estimator_type == mavutil.mavlink.MAV_ESTIMATOR_TYPE_VIO
        assert math.isclose(od1.x, 2.0) and math.isclose(od1.vx, 0.5)
        assert list(od1.q) == [1.0, 0.0, 0.0, 0.0]
        assert math.isclose(od1.pose_covariance[20], 0.02, abs_tol=1e-6)
        assert math.isclose(od1.velocity_covariance[0], 0.1, abs_tol=1e-6)

        assert mav.send_odometry(x=1.0, y=2.0, z=-1.0) is True
        od2 = sent[-1]
        assert all(math.isnan(v) for v in od2.q)
        assert math.isnan(od2.vx) and math.isnan(od2.pose_covariance[0]) and math.isnan(od2.velocity_covariance[0])

        # Invalid inputs for send_odometry()
        assert mav.send_odometry(q=[1.0, 0.0, 0.0]) is False
        assert mav.send_odometry(quality=-2) is False
        assert mav.send_odometry(quality=101) is False
        assert mav.send_odometry(reset_counter=-1) is False
        assert mav.send_odometry(pose_covariance=[1.0, 2.0]) is False
        assert mav.send_odometry(velocity_covariance=[1.0]) is False
        assert mav.send_odometry(frame_id=True) is False
        assert mav.send_odometry(child_frame_id=False) is False

        # Autopilot-aware default frame_id: LOCAL_FRD on ArduPilot, LOCAL_NED on PX4
        mav.master.target_system = 1
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        for autopilot, expected_frame in (
            (mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, mavutil.mavlink.MAV_FRAME_LOCAL_FRD),
            (mavutil.mavlink.MAV_AUTOPILOT_PX4, mavutil.mavlink.MAV_FRAME_LOCAL_NED),
        ):
            pkt = ap_mav.heartbeat_encode(
                mavutil.mavlink.MAV_TYPE_QUADROTOR, autopilot, 0, 0, mavutil.mavlink.MAV_STATE_ACTIVE
            ).pack(ap_mav)
            mav.master.post_message(mav.master.mav.decode(bytearray(pkt)))
            assert mav.send_odometry(x=1.0, y=2.0, z=-3.0, q=(1.0, 0.0, 0.0, 0.0)) is True
            assert sent[-1].frame_id == expected_frame

        # 3. Safety guards
        mav.allow_actions = False
        assert mav.send_vision_position_estimate(0.0, 0.0, 0.0) is False
        assert mav.send_odometry(x=0.0, y=0.0, z=0.0) is False
        mav.allow_actions = True
        mav.mission_ended = True
        assert mav.send_vision_position_estimate(0.0, 0.0, 0.0) is False
        assert mav.send_odometry(x=0.0, y=0.0, z=0.0) is False
    finally:
        mav.close()


def test_all_parameters_and_param_files_offline(tmp_path):
    """Tests get_all_parameters() (with dropped-index recovery), export_parameters(), and load_parameters() offline."""
    from pathlib import Path
    from pymavlink.dialects.v20 import ardupilotmega as mavlink2

    mav = MAVLinCS(
        address="udpout:127.0.0.1:14600",
        timeout_heartbeat=0,
        mavlogfile=str(tmp_path / "all_params.tlog"),
        relative_path_to_cwd=False,
        pos_rate=0,
    )
    try:
        mav.master.target_system = 1
        ap = mavlink2.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)

        param_store = [
            ("ARMING_CHECK", 0.0, mavutil.mavlink.MAV_PARAM_TYPE_INT32),
            ("PILOT_THR_FILT", 0.5, mavutil.mavlink.MAV_PARAM_TYPE_REAL32),
            ("WPNAV_SPEED", 500.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32),
            ("LOG_BITMASK", 65535.0, mavutil.mavlink.MAV_PARAM_TYPE_INT32),
        ]
        drop_once = {2}  # Simulate dropping index 2 during PARAM_REQUEST_LIST stream
        written = []

        def emit_param(idx):
            name, val, ptype = param_store[idx]
            raw = ap.param_value_encode(name.encode("ascii"), float(val), ptype, len(param_store), idx).pack(ap)
            parsed = mav.master.mav.parse_char(raw)
            assert parsed is not None
            parsed._timestamp = time.time()
            mav.master.post_message(parsed)

        def on_send(m):
            mtype = m.get_type()
            if mtype == "PARAM_REQUEST_LIST":
                for idx in range(len(param_store)):
                    if idx in drop_once:
                        drop_once.remove(idx)
                        continue
                    emit_param(idx)
            elif mtype == "PARAM_REQUEST_READ":
                if 0 <= m.param_index < len(param_store):
                    emit_param(m.param_index)
            elif mtype == "PARAM_SET":
                pid = m.param_id.decode("ascii").rstrip("\x00") if isinstance(m.param_id, bytes) else str(m.param_id).rstrip("\x00")
                written.append((pid, float(m.param_value), int(m.param_type)))
                for idx, (n, _, pt) in enumerate(param_store):
                    if n == pid:
                        param_store[idx] = (n, float(m.param_value), pt)
                        emit_param(idx)
                        break

        mav.set_additional_send_callback(on_send)

        # 1. get_all_parameters() recovers dropped index 2 via PARAM_REQUEST_READ
        all_p = mav.get_all_parameters(timeout=3.0, retry_timeout=0.1, max_retries=3)
        assert all_p is not None
        assert len(all_p) == 4
        assert list(all_p.keys()) == sorted(all_p.keys())
        assert math.isclose(all_p["WPNAV_SPEED"], 500.0)
        assert math.isclose(all_p["PILOT_THR_FILT"], 0.5)

        # 2. Cached retrieval with timeout=0 & use_cache=True
        cached = mav.get_all_parameters(timeout=0, use_cache=True)
        assert cached == all_p
        assert mav.get_all_parameters(timeout=0, use_cache=False) is None

        # 3. export_parameters() both from explicit dict and auto-download, then parse back
        out_param = tmp_path / "subdir" / "backup.param"
        assert mav.export_parameters(out_param, parameters=all_p) is True
        content = out_param.read_text(encoding="utf-8")
        assert "ARMING_CHECK,0" in content
        assert "PILOT_THR_FILT,0.5" in content
        assert "LOG_BITMASK,65535" in content

        out_parm = tmp_path / "backup.parm"
        assert mav.export_parameters(out_parm, separator=" ", timeout=3.0, use_cache=True) is True
        assert "WPNAV_SPEED 500" in out_parm.read_text(encoding="utf-8")

        # 4. load_parameters() with mixed formats: .param (comma), .parm (space + hex + comments), QGC 5-column .params
        mixed_file = tmp_path / "profile.param"
        mixed_file.write_text(
            "# Flight profile\n"
            "PILOT_THR_FILT,1.25  # inline comment\n"
            "WPNAV_SPEED\t750\n"
            "LOG_BITMASK 0xFFFF\n"
            "1\t1\tARMING_CHECK\t0\t6\n",
            encoding="utf-8",
        )
        parsed_only = mav.load_parameters(mixed_file, apply=False)
        assert parsed_only == {
            "PILOT_THR_FILT": 1.25,
            "WPNAV_SPEED": 750.0,
            "LOG_BITMASK": 65535.0,
            "ARMING_CHECK": 0.0,
        }

        # Apply with skip_unchanged=True: ARMING_CHECK (0) and LOG_BITMASK (65535) skipped; 2 changed params written
        written.clear()
        applied = mav.load_parameters(mixed_file, apply=True, skip_unchanged=True, timeout_ack=1.0)
        assert applied is not None and len(applied) == 4
        written_names = [w[0] for w in written]
        assert set(written_names) == {"PILOT_THR_FILT", "WPNAV_SPEED"}
        assert math.isclose(param_store[1][1], 1.25)
        assert math.isclose(param_store[2][1], 750.0)

        # QGC 5-column Type (6 = MAV_PARAM_TYPE_INT32) is forwarded when applying; invalid Type is rejected
        written.clear()
        applied_all = mav.load_parameters(mixed_file, apply=True, skip_unchanged=False, timeout_ack=1.0)
        assert applied_all is not None and len(applied_all) == 4
        written_types = {w[0]: w[2] for w in written}
        assert written_types["ARMING_CHECK"] == mavutil.mavlink.MAV_PARAM_TYPE_INT32
        assert written_types["PILOT_THR_FILT"] == mavutil.mavlink.MAV_PARAM_TYPE_REAL32

        bad_type_file = tmp_path / "bad_type.params"
        bad_type_file.write_text("1\t1\tARMING_CHECK\t0\t99\n", encoding="utf-8")
        assert mav.load_parameters(bad_type_file, apply=False) is None

        # skip_unchanged=True on an empty cache automatically preloads via PARAM_REQUEST_LIST and skips unchanged params
        mav.master.param_state[(1, 1)].params.clear()
        mav._param_counts.clear()
        written.clear()
        applied_preloaded = mav.load_parameters(mixed_file, apply=True, skip_unchanged=True, timeout_ack=1.0)
        assert applied_preloaded is not None and len(applied_preloaded) == 4
        assert written == []

        # 5. Parse real ArduPilot .parm files shipped in tests/ardupilot/Tools/autotest/default_params
        default_params_dir = Path(__file__).resolve().parent / "ardupilot" / "Tools" / "autotest" / "default_params"
        if default_params_dir.is_dir():
            for sample_file in sorted(default_params_dir.glob("*.parm"))[:10]:
                loaded = mav.load_parameters(sample_file, apply=False)
                assert loaded is not None and len(loaded) > 0, f"Failed to parse {sample_file.name}"

        # 6. Error handling and safety guards
        assert mav.load_parameters(tmp_path / "does_not_exist.param", apply=False) is None
        bad_file = tmp_path / "bad.param"
        bad_file.write_text("BROKEN LINE WITH THREE TOKENS\n", encoding="utf-8")
        assert mav.load_parameters(bad_file, apply=False) is None

        mav.allow_actions = False
        assert mav.load_parameters(mixed_file, apply=True) is None
        mav.allow_actions = True
        mav.mission_ended = True
        assert mav.get_all_parameters(timeout=1.0) is None
        assert mav.export_parameters(tmp_path / "aborted.param") is False
        assert mav.load_parameters(mixed_file, apply=True) is None
    finally:
        mav.close()


def test_monotonic_clock_resilience_offline(monkeypatch):
    """Tests that wait loops, boot timers, message freshness, and TIMESYNC RTT ignore wall-clock (NTP/GPS) jumps."""
    import threading
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        real_time = time.time
        real_time_ns = time.time_ns
        offset_s = [0.0]

        monkeypatch.setattr(time, "time", lambda: real_time() + offset_s[0])
        monkeypatch.setattr(time, "time_ns", lambda: real_time_ns() + int(offset_s[0] * 1e9))

        # 1. time_boot / time_boot_ms must not jump or become negative when wall clock shifts +/- 3600 s
        offset_s[0] = -3600.0
        assert 0 <= mav.time_boot < 10
        assert 0 <= mav.time_boot_ms < 10_000
        offset_s[0] = +3600.0
        assert 0 <= mav.time_boot < 10
        assert 0 <= mav.time_boot_ms < 10_000

        # 1b. time_boot_ms stays unbounded for GCS callers, while uint32_t MAVLink messages mask & 0xFFFFFFFF
        saved_boot = mav._time_boot
        sent_nvi = []
        mav.set_additional_send_callback(lambda m: sent_nvi.append(m) if m.get_type() == "NAMED_VALUE_INT" else None)
        mav._time_boot = time.monotonic() - (0x100000000 / 1000.0) - 0.5
        assert mav.time_boot_ms > 0xFFFFFFFF
        assert mav.send_named_value_int(1, "UPTIME") is True
        assert sent_nvi and 0 <= sent_nvi[-1].time_boot_ms < 5_000
        mav.set_additional_send_callback(None)
        mav._time_boot = saved_boot

        # 2. recv_match(), wait_motors_armed(), and wait_for_home() must honor real timeout
        # even if wall-clock jumps backward (no hang) or forward (no premature timeout) mid-wait.
        for jump in (-3600.0, +3600.0):
            offset_s[0] = 0.0

            def _trigger_jump():
                time.sleep(0.04)
                offset_s[0] = jump

            for fn in (
                lambda: mav.recv_match(type="HEARTBEAT", blocking=True, timeout=0.12),
                lambda: mav.wait_motors_armed(timeout=0.12),
                lambda: mav.wait_for_home(timeout=0.12),
            ):
                offset_s[0] = 0.0
                t = threading.Thread(target=_trigger_jump, daemon=True)
                t0 = time.monotonic()
                t.start()
                fn()
                elapsed = time.monotonic() - t0
                t.join(timeout=1.0)
                assert 0.10 <= elapsed < 0.60, f"Wall-clock jump {jump:+}s broke timeout (elapsed={elapsed:.3f}s)"

        # 3. get_msg(max_age=...) must stay accurate even if wall clock jumped +3600 s when msg arrived
        # and then snapped back (regression check for NTP backward step).
        offset_s[0] = +3600.0
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        hb_pkt = ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR,
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            4,
            mavutil.mavlink.MAV_STATE_ACTIVE,
        ).pack(ap_mav)
        hb_decoded = mav.master.mav.decode(bytearray(hb_pkt))
        mav.master.post_message(hb_decoded)
        offset_s[0] = 0.0
        assert mav.get_msg("HEARTBEAT", max_age=5.0) is not None
        assert mav.get_msg("HEARTBEAT", max_age=0.0) is None

        # 4. TimesyncHandler RTT must stay near 0 ms despite +/- 3600 s wall-clock jump
        offset_s[0] = 0.0
        ts_handler = mav.timesync_handler
        ts1 = ts_handler._ts1
        ts_handler._all_ts1_sent.append(ts1)
        offset_s[0] = +3600.0

        pkt = ap_mav.timesync_encode(tc1=123456, ts1=ts1).pack(ap_mav)
        decoded = mav.master.mav.decode(bytearray(pkt))
        assert ts_handler.parse(decoded) is True
        latency_ms = ts_handler.get_latence_ms_with_sysidcompid((1, 1))
        assert isinstance(latency_ms, float) and 0.0 <= latency_ms < 1000.0

        # Incoming TIMESYNC request (tc1=0) triggers a reply
        replies = []
        mav.set_additional_send_callback(lambda m: replies.append(m) if m.get_type() == "TIMESYNC" else None)
        req_pkt = ap_mav.timesync_encode(tc1=0, ts1=999999).pack(ap_mav)
        req_msg = mav.master.mav.decode(bytearray(req_pkt))
        assert ts_handler.parse(req_msg) is False
        assert len(replies) == 1 and replies[0].tc1 != 0 and replies[0].ts1 == 999999
        mav.set_additional_send_callback(None)
    finally:
        mav.close()


def test_concurrent_recv_match_and_commands_offline():
    """Tests thread-safe concurrent recv_match()/wait_command_ack()/upload_mission() on MavThread."""
    import threading

    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap_mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

        def decode_and_push(msg, delay: float = 0.0, wall_ts: float | None = None, mono_ts: float | None = None):
            pkt = msg.pack(ap_mav)

            def _deliver():
                if delay > 0:
                    time.sleep(delay)
                decoded = mav.master.mav.decode(bytearray(pkt))
                if wall_ts is not None:
                    decoded._timestamp = wall_ts
                else:
                    decoded._timestamp = time.time()
                if mono_ts is not None:
                    decoded._mavlincs_monotonic_ts = mono_ts
                mav.master.post_message(decoded)
                mav.mavthread.push_msg(decoded)

            if delay > 0:
                threading.Thread(target=_deliver, daemon=True).start()
            else:
                _deliver()

        # Seed autopilot heartbeat (ArduCopter) so set_gimbal_angles / change_speed / upload_mission proceed
        decode_and_push(ap_mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR,
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            4,
            mavutil.mavlink.MAV_STATE_ACTIVE,
        ))

        # 1. Concurrent multi-thread commands: gimbal + speed + mission upload + telemetry noise
        cmd_ack_result = {
            mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL: mavutil.mavlink.MAV_RESULT_ACCEPTED,
            mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW: mavutil.mavlink.MAV_RESULT_ACCEPTED,
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED: mavutil.mavlink.MAV_RESULT_ACCEPTED,
        }
        mission_total = [0]

        def on_gcs_send(m):
            mtype = m.get_type()
            if mtype == "COMMAND_LONG":
                res = cmd_ack_result.get(m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED)
                ack = ap_mav.command_ack_encode(
                    m.command, res, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                )
                # Slight staggered delay so ACKs interleave across threads
                delay = 0.015 if m.command == mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED else 0.005
                decode_and_push(ack, delay=delay)
            elif mtype == "MISSION_COUNT":
                mission_total[0] = int(m.count)
                req = ap_mav.mission_request_int_encode(
                    mav.master.source_system, mav.master.source_component,
                    0, mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                )
                decode_and_push(req, delay=0.01)
            elif mtype in ("MISSION_ITEM_INT", "MISSION_ITEM"):
                next_seq = int(m.seq) + 1
                if next_seq < mission_total[0]:
                    req = ap_mav.mission_request_int_encode(
                        mav.master.source_system, mav.master.source_component,
                        next_seq, mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                    )
                    decode_and_push(req, delay=0.01)
                else:
                    ack = ap_mav.mission_ack_encode(
                        mav.master.source_system, mav.master.source_component,
                        mavutil.mavlink.MAV_MISSION_ACCEPTED,
                        mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                    )
                    decode_and_push(ack, delay=0.01)

        mav.set_additional_send_callback(on_gcs_send)

        stop_noise = threading.Event()
        barrier = threading.Barrier(3)
        results = {}

        def noise_feeder():
            while not stop_noise.is_set():
                decode_and_push(ap_mav.attitude_encode(0, 0.1, 0.2, 0.3, 0.0, 0.0, 0.0))
                time.sleep(0.004)

        def gimbal_worker():
            barrier.wait(timeout=2.0)
            results["gimbal"] = [
                mav.set_gimbal_angles(pitch=-30.0 - i, yaw=0.0, timeout_ack=1.5)
                for i in range(5)
            ]

        def speed_worker():
            barrier.wait(timeout=2.0)
            results["speed"] = [
                mav.change_speed(speed=5.0 + i, timeout_ack=1.5)
                for i in range(5)
            ]

        def mission_worker():
            barrier.wait(timeout=2.0)
            wps = [
                (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 48.0, 2.0, 20.0),
                (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 48.001, 2.001, 25.0),
                (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 48.002, 2.002, 30.0),
            ]
            results["mission"] = mav.upload_mission(wps, clear_existing=False, timeout=3.0)

        t_noise = threading.Thread(target=noise_feeder, daemon=True)
        t_gimbal = threading.Thread(target=gimbal_worker, daemon=True)
        t_speed = threading.Thread(target=speed_worker, daemon=True)
        t_mission = threading.Thread(target=mission_worker, daemon=True)

        t_noise.start()
        t_gimbal.start()
        t_speed.start()
        t_mission.start()

        for t in (t_gimbal, t_speed, t_mission):
            t.join(timeout=5.0)
            assert not t.is_alive(), "Concurrent worker hung!"
        stop_noise.set()
        t_noise.join(timeout=1.0)

        assert results["gimbal"] == [True] * 5
        assert results["speed"] == [True] * 5
        assert results["mission"] is True

        # 2. Same-thread IN_PROGRESS -> ACCEPTED and no duplicate consumption on next call
        mav.set_additional_send_callback(None)
        cmd_id = mavutil.mavlink.MAV_CMD_DO_SET_MODE
        decode_and_push(ap_mav.command_ack_encode(
            cmd_id, mavutil.mavlink.MAV_RESULT_IN_PROGRESS, 0, 0,
            mav.master.source_system, mav.master.source_component,
        ))
        decode_and_push(ap_mav.command_ack_encode(
            cmd_id, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
            mav.master.source_system, mav.master.source_component,
        ), delay=0.02)
        assert mav.wait_command_ack(command=cmd_id, timeout=1.0) is True
        # Second call with no new ACK must time out (not re-read the already-consumed ACCEPTED ACK)
        assert mav.wait_command_ack(command=cmd_id, timeout=0.06) is None

        # 3. Brand-new thread isolation: Thread B must NOT match Thread A's recent ACCEPTED ACK
        mav.set_additional_send_callback(on_gcs_send)
        cmd_ack_result[mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED] = mavutil.mavlink.MAV_RESULT_ACCEPTED
        res_a = []
        t_a = threading.Thread(target=lambda: res_a.append(mav.change_speed(8.0, timeout_ack=1.0)), daemon=True)
        t_a.start()
        t_a.join(timeout=2.0)
        assert res_a == [True]

        # Now autopilot refuses Thread B's command; Thread B must see FAILED (False), not Thread A's ACCEPTED
        cmd_ack_result[mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED] = mavutil.mavlink.MAV_RESULT_FAILED
        res_b = []
        t_b = threading.Thread(target=lambda: res_b.append(mav.change_speed(12.0, timeout_ack=1.0)), daemon=True)
        t_b.start()
        t_b.join(timeout=2.0)
        assert res_b == [False]

        # 4. Non-blocking recv_match, expired filtering, and ring-overflow cursor fast-forward
        mav.set_additional_send_callback(None)
        # Drain current thread cursor
        while mav.recv_match(blocking=False) is not None:
            pass
        assert mav.recv_match(blocking=False) is None

        # Push an expired message followed by a fresh message
        decode_and_push(
            ap_mav.vfr_hud_encode(1.0, 2.0, 90, 50, 10.0, 0.0),
            mono_ts=time.monotonic() - 5.0,
        )
        decode_and_push(ap_mav.vfr_hud_encode(9.0, 10.0, 180, 60, 20.0, 1.0))
        fresh = mav.recv_match(type="VFR_HUD", blocking=False)
        assert fresh is not None and math.isclose(fresh.airspeed, 9.0, rel_tol=1e-5)
        assert mav.recv_match(type="VFR_HUD", blocking=False) is None

        # Overflow ring buffer (> queue_maxsize) and ensure cursor fast-forwards cleanly
        overflow_count = mav.mavthread._queue_maxsize + 50
        for _ in range(overflow_count):
            decode_and_push(ap_mav.attitude_encode(0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        decode_and_push(ap_mav.vfr_hud_encode(42.0, 42.0, 270, 75, 30.0, 2.0))
        after_overflow = mav.recv_match(type="VFR_HUD", blocking=False)
        assert after_overflow is not None and math.isclose(after_overflow.airspeed, 42.0, rel_tol=1e-5)
    finally:
        mav.close()


def test_link_monitoring_and_discovered_systems_offline():
    """Tests last_heartbeat_age(), is_connected(), discovered_systems(), and link lost/restored callbacks."""
    import threading

    mav = MAVLinCS(
        address="udpin:127.0.0.1:0",
        timeout_heartbeat=0,
        pos_rate=0,
        mavlogfile=None,
        connection_timeout=0.15,
    )
    try:
        mav.master.target_system = 1

        # 1. Before any HEARTBEAT is received
        assert math.isnan(mav.last_heartbeat_age())
        assert mav.is_connected() is False
        assert mav.discovered_systems() == []
        assert mav.discovered_systems(vehicles_only=False) == []

        def send_hb(src_sys: int, src_comp: int, mav_type: int, autopilot: int):
            sender = mavutil.mavlink.MAVLink(None, srcSystem=src_sys, srcComponent=src_comp)
            pkt = sender.heartbeat_encode(
                mav_type,
                autopilot,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                4,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(sender)
            decoded = mav.master.mav.parse_char(pkt)
            assert decoded is not None
            mav.master.post_message(decoded)

        lost_events: list[int] = []
        restored_events: list[int] = []
        lost_ev = threading.Event()
        restored_ev = threading.Event()

        def on_lost(sysid: int):
            # Calling link getters inside callback must never deadlock
            assert mav.is_connected(sysid, max_age=0.15) is False
            _ = mav.discovered_systems()
            lost_events.append(sysid)
            lost_ev.set()

        def on_restored(sysid: int):
            assert mav.is_connected(sysid, max_age=0.15) is True
            restored_events.append(sysid)
            restored_ev.set()

        mav.set_connection_lost_callback(on_lost, timeout=0.15)
        mav.set_connection_restored_callback(on_restored)

        # 2. Multi-vehicle discovery + non-vehicle component filtering (GCS & gimbal)
        send_hb(1, mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        send_hb(2, mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_AUTOPILOT_PX4)
        send_hb(255, mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER, mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID)
        send_hb(1, mavutil.mavlink.MAV_COMP_ID_GIMBAL, mavutil.mavlink.MAV_TYPE_GIMBAL, mavutil.mavlink.MAV_AUTOPILOT_INVALID)

        assert mav.discovered_systems() == [1, 2]
        assert mav.discovered_systems(max_age=3.0) == [1, 2]
        assert mav.discovered_systems(vehicles_only=False) == [1, 2, 255]
        assert mav.is_connected() is True
        assert mav.is_connected(2) is True
        assert mav.is_connected(255) is False  # GCS is not an autopilot
        assert mav.is_connected(99) is False
        assert mav.is_connected(max_age=0.0) is False
        assert mav.is_connected(max_age=-1.0) is False
        assert mav.is_connected(max_age=math.nan) is False
        assert mav.discovered_systems(max_age=0.0) == []
        assert 0.0 <= mav.last_heartbeat_age(1) < 1.0
        assert 0.0 <= mav.last_heartbeat_age(2) < 1.0
        assert math.isnan(mav.last_heartbeat_age(255))
        # Initial discovery must NOT trigger restored callback
        assert lost_events == []
        assert restored_events == []

        # 3. Keep sysid=1 alive (plus send gimbal HBs on sysid=2!) while sysid=2 autopilot goes silent
        # Gimbal HBs on sysid=2 must NOT keep autopilot sysid=2 alive!
        deadline = time.monotonic() + 0.6
        while time.monotonic() < deadline and not lost_ev.is_set():
            send_hb(1, mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
            send_hb(2, mavutil.mavlink.MAV_COMP_ID_GIMBAL, mavutil.mavlink.MAV_TYPE_GIMBAL, mavutil.mavlink.MAV_AUTOPILOT_INVALID)
            time.sleep(0.04)

        assert lost_ev.is_set(), "Expected connection_lost_callback for sysid=2"
        # Wait one more tick to ensure lost callback does not fire repeatedly while still lost
        send_hb(1, mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        time.sleep(0.08)
        assert lost_events == [2]
        assert mav.is_connected(1, max_age=0.15) is True
        assert mav.is_connected(2, max_age=0.15) is False
        assert mav.discovered_systems(max_age=0.15) == [1]
        assert mav.discovered_systems() == [1, 2]

        # 4. Restore sysid=2 -> restored callback fires exactly once
        send_hb(2, mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_AUTOPILOT_PX4)
        send_hb(2, mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_AUTOPILOT_PX4)
        assert restored_ev.is_set()
        assert restored_events == [2]
        assert mav.is_connected(2, max_age=0.15) is True

        # 5. Closing resets link tracking state
        mav.close()
        assert mav.is_connected() is False
        assert math.isnan(mav.last_heartbeat_age())
        assert mav.discovered_systems() == []
    finally:
        if mav.mavthread.is_thread_active():
            mav.close()


def test_vehicle_heartbeat_isolation_offline():
    """Tests that peripheral HEARTBEATs sharing the same sysid do not clobber autopilot state."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1

        def inject_hb(compid, mav_type, autopilot, base_mode=0, custom_mode=0):
            src = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=compid)
            pkt = src.heartbeat_encode(mav_type, autopilot, base_mode, custom_mode, mavutil.mavlink.MAV_STATE_ACTIVE).pack(src)
            msg = mav.master.mav.parse_char(pkt)
            mav.master.post_message(msg)

        # Peripheral HEARTBEAT before autopilot: ignored by vehicle getters
        inject_hb(mavutil.mavlink.MAV_COMP_ID_GIMBAL, mavutil.mavlink.MAV_TYPE_GIMBAL, mavutil.mavlink.MAV_AUTOPILOT_INVALID)
        assert mav.motors_armed() is None
        assert mav.mode() == "UNKNOWN"
        assert math.isnan(mav.autopilot_int())
        assert mav.mode_mapping() is None

        # Autopilot HEARTBEAT (armed ArduCopter in GUIDED mode)
        inject_hb(
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
            mavutil.mavlink.MAV_TYPE_QUADROTOR,
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
            4,  # GUIDED
        )

        # Peripheral HEARTBEATs on the same sysid clobber pymavlink's cache, not vehicle getters
        inject_hb(mavutil.mavlink.MAV_COMP_ID_GIMBAL, mavutil.mavlink.MAV_TYPE_GIMBAL, mavutil.mavlink.MAV_AUTOPILOT_INVALID)
        inject_hb(mavutil.mavlink.MAV_COMP_ID_CAMERA, mavutil.mavlink.MAV_TYPE_CAMERA, mavutil.mavlink.MAV_AUTOPILOT_INVALID)
        inject_hb(mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER, mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavutil.mavlink.MAV_AUTOPILOT_INVALID)

        assert mav.motors_armed() is True
        assert mav.motors_disarmed() is False
        assert mav.mode() == "GUIDED"
        assert mav.autopilot_int() == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
        assert mav.vehicle_type_int() == mavutil.mavlink.MAV_TYPE_QUADROTOR
        assert "GUIDED" in mav.mode_mapping()
    finally:
        mav.close()


def test_command_target_component_ack_and_confirmation_offline():
    """Tests set_msg_rate()/reboot() target AUTOPILOT1 with confirmation=0 and wait_command_ack() filters source_component."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        gimbal = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_GIMBAL)
        sent = []

        def push(src, msg):
            decoded = mav.master.mav.parse_char(msg.pack(src))
            mav.mavthread.push_msg(decoded)

        def on_send(m):
            if m.get_type() == "COMMAND_LONG":
                sent.append((m.command, m.target_component, m.confirmation, m.param2))
                # Peripheral replies UNSUPPORTED first, then autopilot replies ACCEPTED
                push(gimbal, gimbal.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_UNSUPPORTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))
                push(ap, ap.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))

        mav.set_additional_send_callback(on_send)

        assert mav.set_msg_rate("ATTITUDE", 10, timeout_ack=1.0) is True
        assert sent[-1] == (mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, 0, 100000)

        # rate=0 resets to default interval (0); rate=-1 disables stream (-1); other negative/non-finite rejected
        assert mav.set_msg_rate("ATTITUDE", 0, timeout_ack=1.0) is True
        assert sent[-1][3] == 0
        assert mav.set_msg_rate("ATTITUDE", -1, timeout_ack=1.0) is True
        assert sent[-1][3] == -1
        assert mav.set_msg_rate("ATTITUDE", -2, timeout_ack=1.0) is False
        assert mav.set_msg_rate("ATTITUDE", math.nan, timeout_ack=1.0) is False

        assert mav.reboot(timeout_ack=1.0) is True
        assert sent[-1][:3] == (mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, 0)

        # set_servo() accepts 0 (disable) and [500, 2500]; rejects out-of-range/non-finite
        for valid_pwm in (0, 500, 1500, 2500):
            assert mav.set_servo(servo_channel=9, pwm=valid_pwm, timeout_ack=1.0) is True
            assert sent[-1][0] == mavutil.mavlink.MAV_CMD_DO_SET_SERVO
            assert sent[-1][3] == valid_pwm
        for invalid_pwm in (-1, 499, 2501, math.nan):
            assert mav.set_servo(servo_channel=9, pwm=invalid_pwm, timeout_ack=1.0) is False
    finally:
        mav.close()


def test_rover_and_boat_commands_offline():
    """Tests pause_mission(), resume_mission(), loiter_here(), change_speed(), and land() on ArduPilot Rover/Boat."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        sent_cmds = []

        def inject(msg):
            decoded = mav.master.mav.parse_char(msg.pack(ap))
            mav.master.post_message(decoded)
            mav.mavthread.push_msg(decoded)

        def send_hb(mode_id, mav_type=mavutil.mavlink.MAV_TYPE_GROUND_ROVER):
            inject(ap.heartbeat_encode(
                mav_type, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id, mavutil.mavlink.MAV_STATE_ACTIVE,
            ))

        def on_send(m):
            if m.get_type() == "COMMAND_LONG":
                sent_cmds.append((m.command, m.param1, m.param2))
                if m.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                    send_hb(int(m.param2))
                inject(ap.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ))

        mav.set_additional_send_callback(on_send)
        send_hb(10)  # AUTO

        # pause_mission() and loiter_here() switch to HOLD (4); resume_mission() switches to AUTO (10)
        assert mav.pause_mission(timeout_ack=1.0, timeout_set_mode=1.0) is True
        assert mav.mode() == "HOLD"
        assert mav.resume_mission(timeout_ack=1.0, timeout_set_mode=1.0) is True
        assert mav.mode() == "AUTO"
        assert mav.loiter_here(timeout_ack=1.0) is True
        assert mav.mode() == "HOLD"

        # change_speed() rejects climb/descent and speed <= 0; accepts positive groundspeed
        assert mav.change_speed(2.0, speed_type=mavutil.mavlink.SPEED_TYPE_CLIMB_SPEED, timeout_ack=1.0) is False
        assert mav.change_speed(-1.0, timeout_ack=1.0) is False
        assert mav.change_speed(3.5, timeout_ack=1.0) is True
        assert sent_cmds[-1] == (mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, float(mavutil.mavlink.SPEED_TYPE_GROUNDSPEED), 3.5)

        # land() cleanly rejected on Rover and Boat
        assert mav.land(timeout_ack=1.0) is False
        send_hb(10, mav_type=mavutil.mavlink.MAV_TYPE_SURFACE_BOAT)
        assert mav.land(timeout_ack=1.0) is False
    finally:
        mav.close()


def test_safety_guards_and_invalid_inputs(drone):
    # PWM out of bounds (must be 0 or in [500, 2500])
    assert drone.set_servo(servo_channel=9, pwm=-1) is False
    assert drone.set_servo(servo_channel=9, pwm=499) is False
    assert drone.set_servo(servo_channel=9, pwm=2501) is False

    # NaN coordinates in set_gimbal_target and invalid inputs in change_speed
    assert drone.set_gimbal_target(math.nan, 2.0, 10.0) is False
    assert drone.change_speed(math.nan) is False
    assert drone.change_speed(5.0, speed_type=99) is False
    assert drone.change_speed(speed=-1.0, throttle=50.0) is False

    # Invalid flight mode names and tuples
    assert drone.set_mode("UNKNOWN_MODE_XYZ") is False
    assert drone.set_mode((1, 2)) is False
    assert drone.wait_mode_changed("UNKNOWN_MODE_XYZ", timeout=1) is False
    assert drone.wait_mode_changed((1, 2), timeout=1) is False

    # Invalid message frequency (negative other than -1, or non-finite), or invalid message type
    assert drone.set_msg_rate("ATTITUDE", rate=-5) is False
    assert drone.set_msg_rate("ATTITUDE", rate=math.nan) is False
    assert drone.set_msg_rate("UNKNOWN_MAV_MSG_XYZ", rate=2) is False

    # Zero-timeout early returns on all wait_* methods
    assert drone.wait_motors_armed(timeout=0) is None
    assert drone.wait_motors_disarmed(timeout=0) is None
    assert drone.wait_mode_changed("GUIDED", timeout=0) is None
    assert drone.wait_gps_3d_fix(timeout=0) is None
    assert drone.wait_proximity_with_gps_pos(0.0, 0.0, timeout=0) is None
    assert drone.wait_proximity_with_local_pos(0.0, 0.0, timeout=0) is None
    assert math.isnan(drone.wait_for_home(timeout=0).latitude_home)
    assert drone.wait_command_ack(command=400, timeout=0) is None
    assert drone.wait_mission_ack(timeout=0) is None
    assert drone.wait_mission_item_reached(1, timeout=0) is None

    # Test blocking via allow_actions = False
    drone.allow_actions = False
    assert drone.arm() is False
    assert drone.disarm() is False
    assert drone.takeoff(10.0) is False
    assert drone.land() is False
    assert drone.vtol_transition(mavutil.mavlink.MAV_VTOL_STATE_FW) is False
    assert drone.return_to_launch() is False
    assert drone.do_land_start() is False
    assert drone.do_go_around() is False
    assert drone.do_return_path_start() is False
    assert drone.set_mode("GUIDED") is False
    assert drone.set_gps_pos_target(0.0, 0.0, 10.0) is False
    assert drone.do_reposition(0.0, 0.0, 10.0) is False
    assert drone.set_local_pos_target(0.0, 0.0, -10.0) is False
    assert drone.set_speed(1.0, 0.0, 0.0) is False
    assert drone.change_speed(5.0) is False
    assert drone.loiter_here() is False
    assert drone.change_altitude(20.0) is False
    assert drone.change_heading(90.0) is False
    assert drone.release_parachute() is False
    assert drone.set_landing_gear(True) is False
    assert drone.set_servo(9, 1500) is False
    assert drone.set_gimbal_target(0.0, 0.0, 10.0) is False
    assert drone.set_gimbal_angles(-45.0, 0.0) is False
    assert drone.set_gimbal_neutral() is False
    assert drone.set_gimbal_retract() is False
    assert drone.write_parameter("SYSID_MYGCS", 255, mavutil.mavlink.MAV_PARAM_TYPE_INT16) is False
    assert drone.send_waypoint_count(1) is False
    assert drone.send_waypoint(0) is False
    assert drone.clear_waypoints() is False
    assert drone.upload_mission([(16, 0.0, 0.0, 10.0)]) is False
    assert drone.upload_rally_points([(48.0, 2.0, 50.0)]) is False
    assert drone.upload_geofence([(mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT, 48.0, 2.0, 0.0)]) is False
    assert drone.upload_mission_file("nonexistent.plan") is False
    assert drone.start_mission() is False
    assert drone.pause_mission() is False
    assert drone.resume_mission() is False
    assert drone.set_current_waypoint(1) is False
    assert drone.reboot() is False
    assert drone.do_follow(target_system=2) is None
    assert drone.do_follow_with_takeoff(target_system=2) is None
    assert drone.send_landing_target(0.0, 0.0, 1.0) is None
    assert drone.send_vision_position_estimate(0.0, 0.0, 0.0) is False
    assert drone.send_odometry(x=0.0, y=0.0, z=0.0) is False

    # Test blocking via mission_ended = True
    drone.allow_actions = True
    drone.mission_ended = True
    assert drone.arm() is False
    assert drone.disarm() is False
    assert drone.takeoff(10.0) is False
    assert drone.land() is False
    assert drone.vtol_transition(mavutil.mavlink.MAV_VTOL_STATE_FW) is False
    assert drone.return_to_launch() is False
    assert drone.do_land_start() is False
    assert drone.do_go_around() is False
    assert drone.do_return_path_start() is False
    assert drone.pause_mission() is False
    assert drone.resume_mission() is False
    assert drone.set_current_waypoint(1) is False
    assert drone.loiter_here() is False
    assert drone.change_altitude(20.0) is False
    assert drone.change_heading(90.0) is False
    assert drone.release_parachute() is False
    assert drone.set_landing_gear(True) is False
    assert drone.do_follow(target_system=2) is None
    assert drone.do_follow_with_takeoff(target_system=2) is None
    assert drone.send_landing_target(0.0, 0.0, 1.0) is None
    assert drone.send_vision_position_estimate(0.0, 0.0, 0.0) is False
    assert drone.send_odometry(x=0.0, y=0.0, z=0.0) is False
    assert drone.set_home(0.0, 0.0, 0.0) is False
    assert drone.set_home_current_pos() is False
    assert drone.set_ekf_origin(0.0, 0.0, 0.0) is False
    assert math.isnan(drone.request_home_position().latitude_home)
    assert math.isnan(drone.get_parameter("SYSID_MYGCS"))
    assert drone.get_all_parameters(timeout=1.0) is None
    assert drone.export_parameters("aborted.param") is False
    assert drone.load_parameters("nonexistent.param", apply=True) is None
    assert drone.download_mission() is None
    assert drone.download_rally_points() is None
    assert drone.download_geofence() is None
    assert drone.upload_mission_file("nonexistent.plan") is False
    assert drone.download_mission_file("out.plan") is False
    assert drone.send_timesync() is False
    assert drone.send_statustext("Should fail") is False
    assert drone.send_named_value_int(1, "TEST") is False
    assert drone.send_mcc(MCC.get(9001)) is False
    assert drone.wait_motors_armed(timeout=1) is None
    assert drone.wait_motors_disarmed(timeout=1) is None
    assert drone.wait_mode_changed("GUIDED", timeout=1) is None
    assert drone.wait_gps_3d_fix(timeout=1) is None
    assert drone.wait_proximity_with_gps_pos(0.0, 0.0, timeout=1) is None
    assert drone.wait_proximity_with_local_pos(0.0, 0.0, timeout=1) is None
    assert math.isnan(drone.wait_for_home(timeout=1).latitude_home)
    assert drone.wait_command_ack(command=400, timeout=1) is None
    assert drone.wait_mission_ack(timeout=1) is None
    assert drone.wait_mission_item_reached(1, timeout=1) is None
    assert drone.recv_match(type="HEARTBEAT", blocking=True, timeout=1) is None


def test_px4_parameters_byte_union_offline(tmp_path):
    """Tests PX4 byte-union INT32/integer parameter decoding, encoding, auto-type resolution, cache, and file I/O."""
    import struct

    # 1. Pure codec roundtrip across all MAVLink integer parameter types (including NaN-bit-pattern -1)
    for ptype, samples in (
        (mavutil.mavlink.MAV_PARAM_TYPE_UINT8, (0, 1, 255)),
        (mavutil.mavlink.MAV_PARAM_TYPE_INT8, (-128, -1, 0, 127)),
        (mavutil.mavlink.MAV_PARAM_TYPE_UINT16, (0, 1000, 65535)),
        (mavutil.mavlink.MAV_PARAM_TYPE_INT16, (-32768, -1, 0, 32767)),
        (mavutil.mavlink.MAV_PARAM_TYPE_UINT32, (0, 10040, 4294967295)),
        (mavutil.mavlink.MAV_PARAM_TYPE_INT32, (-2147483648, -1, 0, 1, 10040, 305419896, 2147483647)),
    ):
        for val in samples:
            wire = MAVLinCS._encode_param_value(val, ptype, byte_union=True)
            assert MAVLinCS._decode_param_value(wire, ptype, byte_union=True) == float(val)

    # Reject non-integers, booleans, and out-of-range values for byte-union integer types
    for bad_val in (1.5, True, 2**31, -(2**31) - 1):
        with pytest.raises(ValueError):
            MAVLinCS._encode_param_value(bad_val, mavutil.mavlink.MAV_PARAM_TYPE_INT32, byte_union=True)

    # 2. Full simulated PX4 autopilot enforcing strict param_type + 4-byte union storage
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        px4 = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)

        # Inject a PX4 HEARTBEAT so autopilot_int() == MAV_AUTOPILOT_PX4
        hb_pkt = px4.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR,
            mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            0,
            mavutil.mavlink.MAV_STATE_STANDBY,
        ).pack(px4)
        hb_msg = mav.master.mav.parse_char(hb_pkt)
        assert hb_msg is not None
        mav._recv_msg_callback(hb_msg)
        mav.master.post_message(hb_msg)
        assert mav.autopilot_int() == mavutil.mavlink.MAV_AUTOPILOT_PX4

        # Simulated PX4 parameter store: [name, value, param_type]
        param_store = [
            ["SYS_AUTOSTART", 10040, mavutil.mavlink.MAV_PARAM_TYPE_INT32],
            ["COM_DISARM_PRFLT", -1, mavutil.mavlink.MAV_PARAM_TYPE_INT32],
            ["MIS_YAWMODE", 1, mavutil.mavlink.MAV_PARAM_TYPE_INT32],
            ["MIS_TAKEOFF_ALT", 12.5, mavutil.mavlink.MAV_PARAM_TYPE_REAL32],
        ]
        by_name = {entry[0]: idx for idx, entry in enumerate(param_store)}
        received_sets = []

        def pack_px4(val, ptype):
            if ptype == mavutil.mavlink.MAV_PARAM_TYPE_INT32:
                return struct.unpack("<f", struct.pack("<i", int(val)))[0]
            return float(val)

        def unpack_px4(wire_f, ptype):
            if ptype == mavutil.mavlink.MAV_PARAM_TYPE_INT32:
                return struct.unpack("<i", struct.pack("<f", wire_f))[0]
            return float(wire_f)

        def emit_param(idx):
            name, val, ptype = param_store[idx]
            pkt = px4.param_value_encode(
                name.encode("ascii"), pack_px4(val, ptype), ptype, len(param_store), idx
            ).pack(px4)
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav._recv_msg_callback(msg)
            mav.master.post_message(msg)

        def on_send(m):
            mtype = m.get_type()
            if mtype == "PARAM_REQUEST_READ":
                pid = m.param_id.decode("ascii", errors="ignore").rstrip("\x00") if isinstance(m.param_id, bytes) else str(m.param_id).rstrip("\x00")
                if pid in by_name:
                    emit_param(by_name[pid])
                elif 0 <= m.param_index < len(param_store):
                    emit_param(m.param_index)
            elif mtype == "PARAM_REQUEST_LIST":
                for idx in range(len(param_store)):
                    emit_param(idx)
            elif mtype == "PARAM_SET":
                pid = m.param_id.decode("ascii", errors="ignore").rstrip("\x00") if isinstance(m.param_id, bytes) else str(m.param_id).rstrip("\x00")
                received_sets.append((pid, m.param_value, m.param_type))
                if pid in by_name:
                    idx = by_name[pid]
                    expected_type = param_store[idx][2]
                    if m.param_type == expected_type:
                        param_store[idx][1] = unpack_px4(m.param_value, expected_type)
                    # PX4 always replies with the stored value (unchanged on type mismatch)
                    emit_param(idx)

        mav.set_additional_send_callback(on_send)

        # Read INT32 (positive & negative -1 whose wire float is NaN) and REAL32
        assert mav.get_parameter("SYS_AUTOSTART", timeout=1.0) == 10040.0
        assert mav.get_parameter("COM_DISARM_PRFLT", timeout=1.0) == -1.0
        assert math.isclose(mav.get_parameter("MIS_TAKEOFF_ALT", timeout=1.0), 12.5, rel_tol=1e-6)

        # Cached reads return the exact decoded values (no double-decoding!)
        assert mav.get_parameter("SYS_AUTOSTART", use_cache=True) == 10040.0
        assert mav.get_parameter("COM_DISARM_PRFLT", use_cache=True) == -1.0

        # write_parameter() with param_type=None auto-resolves uncached INT32 via prior read
        assert mav.write_parameter("MIS_YAWMODE", 3, timeout_ack=1.0) is True
        assert param_store[by_name["MIS_YAWMODE"]][1] == 3
        assert received_sets[-1][2] == mavutil.mavlink.MAV_PARAM_TYPE_INT32
        assert struct.unpack("<i", struct.pack("<f", received_sets[-1][1]))[0] == 3

        # write_parameter() with explicit INT32 writes byte-union (never float bits 0x3f800000!)
        assert mav.write_parameter("MIS_YAWMODE", 2, param_type=mavutil.mavlink.MAV_PARAM_TYPE_INT32, timeout_ack=1.0) is True
        assert param_store[by_name["MIS_YAWMODE"]][1] == 2

        # Fractional float or out-of-range int rejected locally before sending
        prev_sets = len(received_sets)
        assert mav.write_parameter("MIS_YAWMODE", 2.5, timeout_ack=1.0) is False
        assert mav.write_parameter("MIS_YAWMODE", 2**31, timeout_ack=1.0) is False
        assert len(received_sets) == prev_sets

        # get_all_parameters() + cached reuse return true decoded values
        all_params = mav.get_all_parameters(timeout=2.0)
        assert all_params == {
            "COM_DISARM_PRFLT": -1.0,
            "MIS_TAKEOFF_ALT": 12.5,
            "MIS_YAWMODE": 2.0,
            "SYS_AUTOSTART": 10040.0,
        }
        assert mav.get_all_parameters(use_cache=True, timeout=0) == all_params

        # export_parameters() + load_parameters() roundtrip (2-col .param and 5-col QGC .params)
        out_param = tmp_path / "px4_export.param"
        assert mav.export_parameters(out_param, use_cache=True) is True
        parsed = mav.load_parameters(out_param, apply=False)
        assert parsed == all_params

        qgc_file = tmp_path / "px4_update.params"
        qgc_file.write_text(
            "1\t1\tMIS_YAWMODE\t0\t6\n"
            "1\t1\tCOM_DISARM_PRFLT\t-1\t6\n"
            "MIS_TAKEOFF_ALT,20.0\n",
            encoding="utf-8",
        )
        received_sets.clear()
        applied = mav.load_parameters(qgc_file, apply=True, skip_unchanged=True, timeout_ack=1.0)
        assert applied is not None and len(applied) == 3
        # COM_DISARM_PRFLT (-1) was unchanged and skipped; MIS_YAWMODE (0) and MIS_TAKEOFF_ALT (20.0) were written
        assert {entry[0] for entry in received_sets} == {"MIS_YAWMODE", "MIS_TAKEOFF_ALT"}
        assert param_store[by_name["MIS_YAWMODE"]][1] == 0
        assert math.isclose(param_store[by_name["MIS_TAKEOFF_ALT"]][1], 20.0, rel_tol=1e-6)
    finally:
        mav.close()


def test_px4_wait_mode_changed_ignores_dynamic_base_mode_offline():
    """Tests PX4 mode confirmation in wait_mode_changed()/set_mode() when PX4 emits dynamic base_mode flags."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        px4 = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)

        def push_px4_hb(base_mode: int, main_mode: int, sub_mode: int = 0):
            custom_mode = ((sub_mode & 0xFF) << 24) | ((main_mode & 0xFF) << 16)
            pkt = px4.heartbeat_encode(
                mavutil.mavlink.MAV_TYPE_QUADROTOR,
                mavutil.mavlink.MAV_AUTOPILOT_PX4,
                base_mode,
                custom_mode,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(px4)
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav._recv_msg_callback(msg)
            mav.master.post_message(msg)

        # OFFBOARD: PX4 emits base_mode=17 (1|16) or 1, never 29 (px4_map["OFFBOARD"] = (29, 6, 0))
        push_px4_hb(base_mode=17, main_mode=6, sub_mode=0)
        assert mav.wait_mode_changed("OFFBOARD", timeout=0.5) is True

        # FOLLOWME: PX4 emits base_mode=17, never 29 (px4_map["FOLLOWME"] = (29, 4, 8))
        push_px4_hb(base_mode=17, main_mode=4, sub_mode=8)
        assert mav.wait_mode_changed("FOLLOWME", timeout=0.5) is True

        # MANUAL on Fixed-Wing / Rover: PX4 emits base_mode=65 (1|64), never 81 (px4_map["MANUAL"] = (81, 1, 0))
        push_px4_hb(base_mode=65, main_mode=1, sub_mode=0)
        assert mav.wait_mode_changed("MANUAL", timeout=0.5) is True

        # HITL + ARMED: MAV_MODE_FLAG_HIL_ENABLED (32) and SAFETY_ARMED (128) set in base_mode
        push_px4_hb(base_mode=29 | 32 | 128, main_mode=4, sub_mode=3)
        assert mav.wait_mode_changed("LOITER", timeout=0.5) is True

        # Negative cases: wrong sub_mode or CUSTOM_MODE_ENABLED cleared must not match
        assert mav.wait_mode_changed("MISSION", timeout=0.15) is False
        push_px4_hb(base_mode=16, main_mode=6, sub_mode=0)  # bit 0 (CUSTOM_MODE_ENABLED) cleared
        assert mav.wait_mode_changed("OFFBOARD", timeout=0.15) is False
    finally:
        mav.close()


def test_px4_and_ardupilot_takeoff_amsl_offline():
    """Tests PX4 takeoff (REL->AMSL, NaN params, FW pitch, already-airborne DO_REPOSITION) and is_amsl on both autopilots."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        sent_cmds = []

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def push_hb(autopilot: int, vtype: int, custom_mode: int = 0):
            inject(ap.heartbeat_encode(
                vtype, autopilot,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
                custom_mode, mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(ap))

        def push_gps(rel_alt_m: float, amsl_alt_m: float):
            inject(ap.global_position_int_encode(
                1000, int(47.3977 * 1e7), int(8.5456 * 1e7),
                int(amsl_alt_m * 1000), int(rel_alt_m * 1000), 0, 0, 0, 0,
            ).pack(ap))

        def push_home(amsl_alt_m: float):
            inject(ap.home_position_encode(
                int(47.3977 * 1e7), int(8.5456 * 1e7), int(amsl_alt_m * 1000),
                0.0, 0.0, 0.0, [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0,
            ).pack(ap))

        def push_landed_state(state: int):
            inject(ap.extended_sys_state_encode(
                mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED, state,
            ).pack(ap))

        def on_send(m):
            mtype = m.get_type()
            if mtype in ("COMMAND_LONG", "COMMAND_INT"):
                sent_cmds.append(m)
                inject(ap.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ).pack(ap))

        mav.set_additional_send_callback(on_send)

        # 1. PX4 Multirotor ground takeoff (is_amsl=False -> HOME 488.0 + 15.0 = 503.0 m AMSL, NaN params1..6)
        push_hb(mavutil.mavlink.MAV_AUTOPILOT_PX4, mavutil.mavlink.MAV_TYPE_QUADROTOR)
        push_gps(rel_alt_m=0.0, amsl_alt_m=488.0)
        push_home(amsl_alt_m=488.0)
        push_landed_state(mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND)

        sent_cmds.clear()
        assert mav.takeoff(15.0, timeout_ack=1.0, timeout_takeoff=0) is True
        assert len(sent_cmds) == 1
        cmd = sent_cmds[0]
        assert cmd.get_type() == "COMMAND_LONG"
        assert cmd.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
        assert all(math.isnan(p) for p in (cmd.param1, cmd.param2, cmd.param3, cmd.param4, cmd.param5, cmd.param6))
        assert math.isclose(cmd.param7, 503.0, abs_tol=1e-3)

        # 2. PX4 ground takeoff with is_amsl=True sends altitude directly
        sent_cmds.clear()
        assert mav.takeoff(512.0, is_amsl=True, timeout_ack=1.0, timeout_takeoff=0) is True
        assert math.isclose(sent_cmds[0].param7, 512.0, abs_tol=1e-3)

        # 3. PX4 Fixed-Wing forwards non-zero pitch in param1 while keeping param4=NaN (no GUIDED_COURSE North)
        push_hb(mavutil.mavlink.MAV_AUTOPILOT_PX4, mavutil.mavlink.MAV_TYPE_FIXED_WING)
        sent_cmds.clear()
        assert mav.takeoff(30.0, pitch=12.0, timeout_ack=1.0, timeout_takeoff=0) is True
        assert math.isclose(sent_cmds[0].param1, 12.0, abs_tol=1e-3)
        assert math.isnan(sent_cmds[0].param4)
        assert math.isclose(sent_cmds[0].param7, 518.0, abs_tol=1e-3)

        # 4. PX4 already airborne delegates to COMMAND_INT(DO_REPOSITION) with INT32_MAX lat/lon and AMSL z
        push_hb(mavutil.mavlink.MAV_AUTOPILOT_PX4, mavutil.mavlink.MAV_TYPE_QUADROTOR)
        push_gps(rel_alt_m=10.0, amsl_alt_m=498.0)
        push_landed_state(mavutil.mavlink.MAV_LANDED_STATE_IN_AIR)
        sent_cmds.clear()
        assert mav.takeoff(20.0, timeout_ack=1.0, timeout_takeoff=0) is True
        assert len(sent_cmds) == 1
        cmd = sent_cmds[0]
        assert cmd.get_type() == "COMMAND_INT"
        assert cmd.command == mavutil.mavlink.MAV_CMD_DO_REPOSITION
        assert cmd.frame == mavutil.mavlink.MAV_FRAME_GLOBAL
        assert cmd.x == 2147483647 and cmd.y == 2147483647
        assert math.isnan(cmd.param4)
        assert math.isclose(cmd.z, 508.0, abs_tol=1e-3)

        # 5. PX4 fails safely when is_amsl=False and HOME_POSITION cannot be obtained
        mav.master.messages.pop("HOME_POSITION", None)
        mav.master.sysid_state[1].messages.pop("HOME_POSITION", None)
        assert mav.takeoff(15.0, timeout_ack=0.1, timeout_takeoff=0) is False

        # 6. ArduCopter with is_amsl=True converts AMSL -> HOME-relative altitude (and rejects <= HOME)
        push_hb(mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, mavutil.mavlink.MAV_TYPE_QUADROTOR, custom_mode=4)  # GUIDED
        push_gps(rel_alt_m=0.0, amsl_alt_m=500.0)
        push_home(amsl_alt_m=500.0)
        push_landed_state(mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND)
        sent_cmds.clear()
        assert mav.takeoff(520.0, is_amsl=True, timeout_ack=1.0, timeout_takeoff=0) is True
        assert sent_cmds[0].command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
        assert math.isclose(sent_cmds[0].param7, 20.0, abs_tol=1e-3)
        assert mav.takeoff(495.0, is_amsl=True, timeout_ack=1.0, timeout_takeoff=0) is False
    finally:
        mav.close()


def test_px4_do_reposition_amsl_and_int32_max_offline():
    """Tests PX4 DO_REPOSITION: REL->AMSL conversion, INT32_MAX hold-current lat/lon, terrain rejection, and yaw preservation on FW/VTOL."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        px4 = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        sent = []

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def push_hb(vtype: int):
            inject(px4.heartbeat_encode(
                vtype, mavutil.mavlink.MAV_AUTOPILOT_PX4,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
                (4 << 16) | (3 << 24), mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(px4))

        def push_home(amsl_alt_m: float):
            inject(px4.home_position_encode(
                int(47.3977 * 1e7), int(8.5456 * 1e7), int(amsl_alt_m * 1000),
                0.0, 0.0, 0.0, [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0,
            ).pack(px4))

        def on_send(m):
            if m.get_type() in ("COMMAND_INT", "COMMAND_LONG"):
                sent.append(m)
                inject(px4.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ).pack(px4))

        mav.set_additional_send_callback(on_send)
        push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR)
        push_home(488.0)

        # 1. Default RELATIVE frame converts altitude via HOME (488 + 30 = 518 AMSL) and sends MAV_FRAME_GLOBAL
        sent.clear()
        assert mav.do_reposition(47.3980, 8.5460, 30.0, force_guided=True, timeout_ack=1.0) is True
        cmd = sent[0]
        assert cmd.frame == mavutil.mavlink.MAV_FRAME_GLOBAL
        assert cmd.x == int(round(47.3980 * 1e7)) and cmd.y == int(round(8.5460 * 1e7))
        assert math.isclose(cmd.z, 518.0, abs_tol=1e-3)
        assert cmd.param2 == 1.0

        # 2. Hold-current lat/lon (NaN or (0, 0)) sends INT32_MAX (never 0 Null Island!)
        for args in ((math.nan, math.nan, 25.0), (0.0, 0.0, 25.0), (None, None, 25.0)):
            sent.clear()
            assert mav.do_reposition(*args, timeout_ack=1.0) is True
            assert sent[0].x == 2147483647 and sent[0].y == 2147483647
            assert math.isclose(sent[0].z, 513.0, abs_tol=1e-3)

        # 3. Hold-current altitude (None / NaN / 0 in relative frame) sends z=NaN
        for alt in (None, math.nan, 0.0):
            sent.clear()
            assert mav.do_reposition(47.3980, 8.5460, alt, timeout_ack=1.0) is True
            assert math.isnan(sent[0].z)

        # 4. Direct AMSL frame (MAV_FRAME_GLOBAL) passes z unmodified even without HOME_POSITION
        mav.master.messages.pop("HOME_POSITION", None)
        mav.master.sysid_state[1].messages.pop("HOME_POSITION", None)
        sent.clear()
        assert mav.do_reposition(47.3980, 8.5460, 525.0, frame=mavutil.mavlink.MAV_FRAME_GLOBAL, timeout_ack=1.0) is True
        assert sent[0].frame == mavutil.mavlink.MAV_FRAME_GLOBAL
        assert math.isclose(sent[0].z, 525.0, abs_tol=1e-3)

        # 5. Relative frame without HOME_POSITION fails safely (no crash to low AMSL)
        assert mav.do_reposition(47.3980, 8.5460, 30.0, timeout_ack=0.1) is False

        # 6. Terrain frame is rejected safely on PX4
        push_home(488.0)
        sent.clear()
        assert mav.do_reposition(47.3980, 8.5460, 30.0, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT, timeout_ack=1.0) is False
        assert sent == []

        # 7. PX4 Fixed-Wing / VTOL preserves param4 (yaw) instead of overwriting with ccw (0.0/1.0)
        push_hb(mavutil.mavlink.MAV_TYPE_VTOL_TILTROTOR)
        sent.clear()
        assert mav.do_reposition(47.3980, 8.5460, 20.0, yaw=1.57, ccw=True, timeout_ack=1.0) is True
        assert math.isclose(sent[0].param4, 1.57, abs_tol=1e-4)
        sent.clear()
        assert mav.do_reposition(47.3980, 8.5460, 20.0, timeout_ack=1.0) is True
        assert math.isnan(sent[0].param4)
    finally:
        mav.close()


def test_px4_change_altitude_amsl_and_rate_offline(caplog):
    """Tests PX4 change_altitude(): REL->AMSL conversion, terrain rejection, direct AMSL, and rate ignored with warning."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        px4 = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        sent = []

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        inject(px4.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
            (4 << 16) | (3 << 24), mavutil.mavlink.MAV_STATE_ACTIVE,
        ).pack(px4))
        inject(px4.home_position_encode(
            int(47.3977 * 1e7), int(8.5456 * 1e7), 488000,
            0.0, 0.0, 0.0, [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0,
        ).pack(px4))

        def on_send(m):
            if m.get_type() in ("COMMAND_LONG", "COMMAND_INT"):
                sent.append(m)
                inject(px4.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ).pack(px4))

        mav.set_additional_send_callback(on_send)

        # 1. Default RELATIVE frame converts altitude via HOME (488 + 35 = 523 AMSL) and sends MAV_FRAME_GLOBAL
        sent.clear()
        assert mav.change_altitude(35.0, timeout_ack=1.0) is True
        assert len(sent) == 1
        assert sent[0].get_type() == "COMMAND_LONG"
        assert sent[0].command == mavutil.mavlink.MAV_CMD_DO_CHANGE_ALTITUDE
        assert math.isclose(sent[0].param1, 523.0, abs_tol=1e-3)
        assert sent[0].param2 == float(mavutil.mavlink.MAV_FRAME_GLOBAL)

        # 2. Passing rate on PX4 logs a warning, ignores rate, and still sends DO_CHANGE_ALTITUDE (not GUIDED_CHANGE_ALTITUDE)
        sent.clear()
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.change_altitude(40.0, rate=2.0, timeout_ack=1.0) is True
        assert "ignored on PX4" in caplog.text
        assert sent[0].command == mavutil.mavlink.MAV_CMD_DO_CHANGE_ALTITUDE
        assert math.isclose(sent[0].param1, 528.0, abs_tol=1e-3)

        # 3. Direct AMSL frame (MAV_FRAME_GLOBAL) works even without HOME_POSITION
        mav.master.messages.pop("HOME_POSITION", None)
        mav.master.sysid_state[1].messages.pop("HOME_POSITION", None)
        sent.clear()
        assert mav.change_altitude(540.0, frame=mavutil.mavlink.MAV_FRAME_GLOBAL, timeout_ack=1.0) is True
        assert math.isclose(sent[0].param1, 540.0, abs_tol=1e-3)
        assert sent[0].param2 == float(mavutil.mavlink.MAV_FRAME_GLOBAL)

        # 4. Relative frame without HOME_POSITION fails safely
        assert mav.change_altitude(35.0, timeout_ack=0.1) is False

        # 5. Terrain frame is rejected safely on PX4 without sending
        sent.clear()
        assert mav.change_altitude(35.0, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT, timeout_ack=1.0) is False
        assert sent == []
    finally:
        mav.close()


def test_px4_land_offline():
    """Tests PX4 land(): NAV_LAND command with NaN params, LAND and DESCEND mode handling, mode-abort, and Rover rejection."""
    import threading

    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        px4 = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        sent = []
        scenario = {"ack": mavutil.mavlink.MAV_RESULT_ACCEPTED, "target_sub": 6, "abort_to_loiter": False}

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def push_hb(vtype: int, main_mode: int, sub_mode: int, armed: bool):
            base = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (
                mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0
            )
            custom = ((sub_mode & 0xFF) << 24) | ((main_mode & 0xFF) << 16)
            inject(px4.heartbeat_encode(
                vtype, mavutil.mavlink.MAV_AUTOPILOT_PX4, base, custom, mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(px4))

        def on_send(m):
            if m.get_type() == "COMMAND_LONG" and m.command == mavutil.mavlink.MAV_CMD_NAV_LAND:
                sent.append(m)
                inject(px4.command_ack_encode(
                    m.command, scenario["ack"], 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ).pack(px4))
                if scenario["ack"] == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    # Enter LAND (4, 6) or DESCEND (4, 20), then either disarm or abort to LOITER
                    push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR, 4, scenario["target_sub"], armed=True)

                    def finish():
                        time.sleep(0.08)
                        if scenario["abort_to_loiter"]:
                            push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR, 4, 3, armed=True)
                        else:
                            push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR, 4, scenario["target_sub"], armed=False)

                    threading.Thread(target=finish, daemon=True).start()

        mav.set_additional_send_callback(on_send)

        # 1. Standard PX4 landing -> NAV_LAND with NaN params, LAND (4, 6), auto-disarm -> True
        push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR, 4, 3, armed=True)
        sent.clear()
        assert mav.land(timeout_ack=1.0, timeout_set_mode=1.0, timeout_land=2.0) is True
        assert len(sent) == 1
        assert all(math.isnan(getattr(sent[0], f"param{i}")) for i in range(1, 8))

        # 2. PX4 emergency fallback to DESCEND (4, 20) when local position is unavailable -> True
        scenario["target_sub"] = 20
        push_hb(mavutil.mavlink.MAV_TYPE_VTOL_TILTROTOR, 4, 3, armed=True)
        assert mav.land(timeout_ack=1.0, timeout_set_mode=1.0, timeout_land=2.0) is True

        # 3. Pilot overrides out of LAND into LOITER before disarm -> returns False
        scenario["target_sub"] = 6
        scenario["abort_to_loiter"] = True
        push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR, 4, 3, armed=True)
        assert mav.land(timeout_ack=1.0, timeout_set_mode=1.0, timeout_land=2.0) is False

        # 4. Refused NAV_LAND ACK -> returns False
        scenario["abort_to_loiter"] = False
        scenario["ack"] = mavutil.mavlink.MAV_RESULT_TEMPORARILY_REJECTED
        push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR, 4, 3, armed=True)
        assert mav.land(timeout_ack=1.0, timeout_set_mode=1.0, timeout_land=2.0) is False

        # 5. PX4 Rover is rejected safely without sending NAV_LAND
        scenario["ack"] = mavutil.mavlink.MAV_RESULT_ACCEPTED
        push_hb(mavutil.mavlink.MAV_TYPE_GROUND_ROVER, 4, 3, armed=True)
        sent.clear()
        assert mav.land(timeout_ack=1.0, timeout_set_mode=1.0, timeout_land=2.0) is False
        assert sent == []
    finally:
        mav.close()


def test_px4_start_mission_offline():
    """Tests PX4 start_mission(): auto-arming, MAV_CMD_MISSION_START, MISSION mode confirmation, and denial."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        px4 = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        sent_cmds = []
        scenario = {"mission_ack": mavutil.mavlink.MAV_RESULT_ACCEPTED, "enter_mission": True}

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def push_hb(main_mode: int, sub_mode: int, armed: bool):
            base = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (
                mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0
            )
            custom = ((sub_mode & 0xFF) << 24) | ((main_mode & 0xFF) << 16)
            inject(px4.heartbeat_encode(
                mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
                base, custom, mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(px4))

        def on_send(m):
            if m.get_type() == "COMMAND_LONG":
                sent_cmds.append(m.command)
                if m.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                    inject(px4.command_ack_encode(
                        m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                        mav.master.source_system, mav.master.source_component,
                    ).pack(px4))
                    push_hb(4, 3, armed=True)  # LOITER armed
                elif m.command == mavutil.mavlink.MAV_CMD_MISSION_START:
                    inject(px4.command_ack_encode(
                        m.command, scenario["mission_ack"], 0, 0,
                        mav.master.source_system, mav.master.source_component,
                    ).pack(px4))
                    if scenario["mission_ack"] == mavutil.mavlink.MAV_RESULT_ACCEPTED and scenario["enter_mission"]:
                        push_hb(4, 4, armed=True)  # AUTO.MISSION

        mav.set_additional_send_callback(on_send)

        # 1. Disarmed PX4 -> arms first, sends MISSION_START, confirms MISSION (4, 4) -> True
        push_hb(4, 3, armed=False)
        sent_cmds.clear()
        assert mav.start_mission(timeout=1.0) is True
        assert sent_cmds == [mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, mavutil.mavlink.MAV_CMD_MISSION_START]

        # 2. Mission denied (e.g. no valid mission uploaded) -> returns False
        scenario["mission_ack"] = mavutil.mavlink.MAV_RESULT_DENIED
        push_hb(4, 3, armed=True)
        assert mav.start_mission(timeout=1.0) is False

        # 3. ACK accepted but PX4 does not enter MISSION mode -> returns False
        scenario["mission_ack"] = mavutil.mavlink.MAV_RESULT_ACCEPTED
        scenario["enter_mission"] = False
        push_hb(4, 3, armed=True)
        assert mav.start_mission(timeout=0.3) is False
    finally:
        mav.close()


def test_px4_loiter_here_offline():
    """Tests PX4 loiter_here(): default LOITER mode, altitude-only DO_REPOSITION, and radius/ccw DO_ORBIT."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        px4 = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        sent = []

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def push_hb(main_mode: int, sub_mode: int):
            custom = ((sub_mode & 0xFF) << 24) | ((main_mode & 0xFF) << 16)
            inject(px4.heartbeat_encode(
                mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
                custom, mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(px4))

        def on_send(m):
            if m.get_type() in ("COMMAND_LONG", "COMMAND_INT"):
                sent.append(m)
                inject(px4.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ).pack(px4))
                if m.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                    push_hb(int(m.param2), int(m.param3))

        mav.set_additional_send_callback(on_send)
        push_hb(4, 4)  # MISSION
        inject(px4.home_position_encode(
            int(47.3977 * 1e7), int(8.5456 * 1e7), 488000,
            0.0, 0.0, 0.0, [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0,
        ).pack(px4))

        # 1. Default loiter_here() switches to AUTO.LOITER via DO_SET_MODE (never NAV_LOITER_UNLIM)
        sent.clear()
        assert mav.loiter_here(timeout_ack=1.0, timeout_set_mode=1.0) is True
        assert sent[0].command == mavutil.mavlink.MAV_CMD_DO_SET_MODE
        assert (int(sent[0].param2), int(sent[0].param3)) == (4, 3)

        # 2. Altitude-only delegates to DO_REPOSITION (AMSL + INT32_MAX + force_guided)
        sent.clear()
        assert mav.loiter_here(altitude=20.0, timeout_ack=1.0) is True
        assert sent[0].command == mavutil.mavlink.MAV_CMD_DO_REPOSITION
        assert sent[0].x == 2147483647 and sent[0].y == 2147483647
        assert math.isclose(sent[0].z, 508.0, abs_tol=1e-3)

        # 3. Parameterized orbit CW & CCW sends COMMAND_INT(DO_ORBIT) with +/-radius, INT32_MAX, and AMSL z
        sent.clear()
        assert mav.loiter_here(radius=15.0, ccw=False, timeout_ack=1.0) is True
        assert sent[0].get_type() == "COMMAND_INT"
        assert sent[0].command == mavutil.mavlink.MAV_CMD_DO_ORBIT
        assert math.isclose(sent[0].param1, 15.0, abs_tol=1e-3)
        assert sent[0].x == 2147483647 and sent[0].y == 2147483647
        assert math.isnan(sent[0].z)

        sent.clear()
        assert mav.loiter_here(radius=12.0, ccw=True, altitude=25.0, timeout_ack=1.0) is True
        assert sent[0].command == mavutil.mavlink.MAV_CMD_DO_ORBIT
        assert math.isclose(sent[0].param1, -12.0, abs_tol=1e-3)
        assert math.isclose(sent[0].z, 513.0, abs_tol=1e-3)

        # 4. Terrain frame rejected safely on PX4 DO_ORBIT
        sent.clear()
        assert mav.loiter_here(
            radius=12.0, altitude=25.0, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT, timeout_ack=1.0
        ) is False
        assert sent == []
    finally:
        mav.close()


def test_px4_upload_mission_frame_normalization_offline():
    """Tests that PX4 upload_mission() normalizes non-spatial commands to MAV_FRAME_MISSION while ArduPilot keeps global frames."""
    from pyMAVLinCS import mavtypes

    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        received_items = []
        expected_count = {"n": 0}

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def on_send(m):
            mtype = m.get_type()
            if mtype == "MISSION_CLEAR_ALL":
                inject(ap.mission_ack_encode(
                    mav.master.source_system, mav.master.source_component,
                    mavutil.mavlink.MAV_MISSION_ACCEPTED, m.mission_type,
                ).pack(ap))
            elif mtype == "MISSION_COUNT":
                received_items.clear()
                expected_count["n"] = m.count
                inject(ap.mission_request_int_encode(
                    mav.master.source_system, mav.master.source_component, 0, m.mission_type,
                ).pack(ap))
            elif mtype == "MISSION_ITEM_INT":
                received_items.append(m)
                if m.seq + 1 < expected_count["n"]:
                    inject(ap.mission_request_int_encode(
                        mav.master.source_system, mav.master.source_component, m.seq + 1, m.mission_type,
                    ).pack(ap))
                else:
                    inject(ap.mission_ack_encode(
                        mav.master.source_system, mav.master.source_component,
                        mavutil.mavlink.MAV_MISSION_ACCEPTED, m.mission_type,
                    ).pack(ap))

        mav.set_additional_send_callback(on_send)

        mission = [
            mavtypes.MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, x=47.39, y=8.54, z=15.0),
            mavtypes.MissionItem(command=mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, param1=1.0, param2=6.0),
            mavtypes.MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, x=47.40, y=8.55, z=15.0),
            mavtypes.MissionItem(command=mavutil.mavlink.MAV_CMD_DO_JUMP, param1=3.0, param2=1.0),
            mavtypes.MissionItem(command=mavutil.mavlink.MAV_CMD_DO_SET_ROI, param1=mavutil.mavlink.MAV_ROI_LOCATION, x=47.40, y=8.55, z=0.0),
            mavtypes.MissionItem(command=mavutil.mavlink.MAV_CMD_DO_SET_ROI, param1=mavutil.mavlink.MAV_ROI_WPNEXT),
            mavtypes.MissionItem(command=mavutil.mavlink.MAV_CMD_DO_LAND_START, x=47.39, y=8.54, z=0.0),
            mavtypes.MissionItem(command=mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH),
        ]

        # 1. PX4: non-spatial items normalized to MAV_FRAME_MISSION; spatial items & ROI_LOCATION keep global frame
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, (4 << 16) | (3 << 24), mavutil.mavlink.MAV_STATE_STANDBY,
        ).pack(ap))
        assert mav.upload_mission(mission, timeout=3.0) is True
        assert len(received_items) == len(mission)
        assert received_items[0].frame == mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT  # NAV_TAKEOFF
        assert received_items[1].frame == mavutil.mavlink.MAV_FRAME_MISSION              # DO_CHANGE_SPEED
        assert received_items[2].frame == mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT  # NAV_WAYPOINT
        assert received_items[3].frame == mavutil.mavlink.MAV_FRAME_MISSION              # DO_JUMP
        assert received_items[3].param1 == 2.0                                           # shifted 1-based -> 0-based
        assert received_items[4].frame == mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT  # DO_SET_ROI (LOCATION)
        assert received_items[5].frame == mavutil.mavlink.MAV_FRAME_MISSION              # DO_SET_ROI (WPNEXT)
        assert received_items[6].frame == mavutil.mavlink.MAV_FRAME_MISSION              # DO_LAND_START
        assert received_items[7].frame == mavutil.mavlink.MAV_FRAME_MISSION              # NAV_RETURN_TO_LAUNCH

        # 2. ArduPilot: DO_LAND_START retains its global frame and scaled coordinates (zero regression)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 10, mavutil.mavlink.MAV_STATE_STANDBY,
        ).pack(ap))
        assert mav.upload_mission(mission, timeout=3.0) is True
        # seq 0 is HOME on ArduPilot, so DO_LAND_START is at index 7
        assert received_items[7].command == mavutil.mavlink.MAV_CMD_DO_LAND_START
        assert received_items[7].frame == mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT
        assert received_items[7].x == int(round(47.39 * 1e7))
    finally:
        mav.close()


def test_px4_plan_null_nan_and_send_waypoint_nan_offline(tmp_path):
    """Tests QGC .plan null->NaN preservation for PX4, ArduPilot NaN sanitization, and NaN x/y handling in send_waypoint()."""
    import json

    plan_file = tmp_path / "qgc_nulls.plan"
    plan_file.write_text(json.dumps({
        "fileType": "Plan",
        "version": 1,
        "mission": {
            "version": 2,
            "items": [
                {"type": "SimpleItem", "doJumpId": 1, "command": 22, "frame": 3, "params": [None, 0, 0, None, 47.39, 8.54, 15]},
                {"type": "SimpleItem", "doJumpId": 2, "command": 16, "frame": 3, "params": [0, 0, 0, None, 47.40, 8.55, 15]},
                {"type": "SimpleItem", "doJumpId": 3, "command": 20, "frame": 2, "params": [None, None, None, None, None, None, None]},
            ],
        },
        "geoFence": {"version": 1, "polygons": [], "circles": []},
        "rallyPoints": {"version": 2, "points": []},
    }), encoding="utf-8")

    # 1. load_mission_file() preserves JSON null in params[0..3] as NaN (no forced 0 deg North yaw!)
    plan = MAVLinCS.load_mission_file(plan_file)
    assert math.isnan(plan.waypoints[0].param1) and math.isnan(plan.waypoints[0].param4)
    assert math.isnan(plan.waypoints[1].param4)
    assert all(math.isnan(getattr(plan.waypoints[2], f"param{i}")) for i in range(1, 5))
    assert plan.waypoints[2].x == 0.0 and plan.waypoints[2].y == 0.0 and plan.waypoints[2].z == 0.0

    # 2. Upload to PX4 preserves NaN in param1..4; upload to ArduPilot sanitizes disallowed NaN to 0.0
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        received = []
        expected = {"n": 0}

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def on_send(m):
            mtype = m.get_type()
            if mtype == "MISSION_CLEAR_ALL":
                inject(ap.mission_ack_encode(
                    mav.master.source_system, mav.master.source_component,
                    mavutil.mavlink.MAV_MISSION_ACCEPTED, m.mission_type,
                ).pack(ap))
            elif mtype == "MISSION_COUNT":
                received.clear()
                expected["n"] = m.count
                inject(ap.mission_request_int_encode(
                    mav.master.source_system, mav.master.source_component, 0, m.mission_type,
                ).pack(ap))
            elif mtype == "MISSION_ITEM_INT":
                received.append(m)
                if m.seq + 1 < expected["n"]:
                    inject(ap.mission_request_int_encode(
                        mav.master.source_system, mav.master.source_component, m.seq + 1, m.mission_type,
                    ).pack(ap))
                else:
                    inject(ap.mission_ack_encode(
                        mav.master.source_system, mav.master.source_component,
                        mavutil.mavlink.MAV_MISSION_ACCEPTED, m.mission_type,
                    ).pack(ap))

        mav.set_additional_send_callback(on_send)

        # PX4 preserves NaN in param1/param4
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, (4 << 16) | (3 << 24), mavutil.mavlink.MAV_STATE_STANDBY,
        ).pack(ap))
        assert mav.upload_mission(plan, timeout=3.0) is True
        assert math.isnan(received[0].param1) and math.isnan(received[0].param4)
        assert math.isnan(received[1].param4)

        # send_waypoint() encodes NaN x/y as INT32_MAX on PX4 instead of crashing int(round(NaN))
        received.clear()
        assert mav.send_waypoint(0, frame=mavutil.mavlink.MAV_FRAME_MISSION, command=mavutil.mavlink.MAV_CMD_DO_SET_ACTUATOR, x=math.nan, y=math.nan) is True
        assert received[0].x == 2147483647 and received[0].y == 2147483647

        # ArduPilot sanitizes disallowed NaN (param1 of TAKEOFF, param1..4 of RTL) to 0.0 while keeping param4 NaN on WAYPOINT
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_STANDBY,
        ).pack(ap))
        assert mav.upload_mission(plan, timeout=3.0) is True
        assert received[1].param1 == 0.0 and math.isnan(received[1].param4)  # TAKEOFF (seq 1 after HOME)
        assert math.isnan(received[2].param4)                                 # WAYPOINT
        assert all(getattr(received[3], f"param{i}") == 0.0 for i in range(1, 5))  # RTL
    finally:
        mav.close()


def test_px4_send_landing_target_frame_offline(caplog):
    """Tests send_landing_target() auto-frame resolution (LOCAL_NED on PX4, BODY_FRD on ArduPilot) and PX4 frame warning."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        sent = []

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        mav.set_additional_send_callback(lambda m: sent.append(m) if m.get_type() == "LANDING_TARGET" else None)

        # 1. PX4 default frame -> MAV_FRAME_LOCAL_NED (no warning)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
        ).pack(ap))
        caplog.clear()
        with caplog.at_level("WARNING"):
            mav.send_landing_target(1.0, 2.0, 0.0)
        assert len(sent) == 1
        assert sent[0].frame == mavutil.mavlink.MAV_FRAME_LOCAL_NED
        assert sent[0].position_valid == 1
        assert "MAV_FRAME_LOCAL_NED" not in caplog.text

        # 2. PX4 explicit unsupported frame (BODY_FRD) logs warning
        caplog.clear()
        with caplog.at_level("WARNING"):
            mav.send_landing_target(1.0, 2.0, 3.0, frame=mavutil.mavlink.MAV_FRAME_BODY_FRD)
        assert "MAV_FRAME_LOCAL_NED" in caplog.text

        # 3. ArduPilot default frame -> still MAV_FRAME_BODY_FRD with distance_m (zero regression)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
        ).pack(ap))
        sent.clear()
        mav.send_landing_target(3.0, 4.0, 0.0)
        assert len(sent) == 1
        assert sent[0].frame == mavutil.mavlink.MAV_FRAME_BODY_FRD
        assert math.isclose(sent[0].distance, 5.0, abs_tol=1e-4)
    finally:
        mav.close()


def test_px4_sensor_timestamp_matches_timesync_clock_offline():
    """Tests that PX4 vision/odometry/landing timestamps use monotonic_ns()//1000 matching TimesyncHandler, while ArduPilot keeps epoch time_usec."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        sent = {}

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        mav.set_additional_send_callback(lambda m: sent.__setitem__(m.get_type(), m))

        # 1. PX4: all 3 sensor messages use monotonic_ns() // 1000 aligned with TimesyncHandler._ts1 // 1000
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
        ).pack(ap))
        mono_before = mav.timesync_handler._ts1 // 1000
        mav.send_landing_target(0.0, 0.0, 0.0)
        assert mav.send_vision_position_estimate(0.0, 0.0, 0.0) is True
        assert mav.send_odometry(x=0.0, y=0.0, z=0.0) is True
        mono_after = mav.timesync_handler._ts1 // 1000

        for mtype in ("LANDING_TARGET", "VISION_POSITION_ESTIMATE", "ODOMETRY"):
            ts = getattr(sent[mtype], "time_usec", getattr(sent[mtype], "usec", None))
            assert mono_before <= ts <= mono_after, f"{mtype} ts={ts} not in monotonic range [{mono_before}, {mono_after}]"

        # Explicit time_usec still overrides default on PX4
        assert mav.send_vision_position_estimate(0.0, 0.0, 0.0, time_usec=123456) is True
        assert sent["VISION_POSITION_ESTIMATE"].usec == 123456
        assert mav.send_odometry(x=0.0, y=0.0, z=0.0, time_usec=654321) is True
        assert sent["ODOMETRY"].time_usec == 654321

        # 2. ArduPilot: keeps UNIX epoch self.time_usec unchanged (zero regression)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
        ).pack(ap))
        epoch_before = int(time.time() * 1e6) - 10_000
        mav.send_landing_target(1.0, 0.0, 0.0)
        assert mav.send_vision_position_estimate(0.0, 0.0, 0.0) is True
        assert mav.send_odometry(x=0.0, y=0.0, z=0.0) is True
        epoch_after = int(time.time() * 1e6) + 10_000

        for mtype in ("LANDING_TARGET", "VISION_POSITION_ESTIMATE", "ODOMETRY"):
            ts = getattr(sent[mtype], "time_usec", getattr(sent[mtype], "usec", None))
            assert epoch_before <= ts <= epoch_after
    finally:
        mav.close()


def test_px4_gimbal_configure_roi_and_rate_only_offline():
    """Tests PX4 gimbal control acquisition (DO_GIMBAL_MANAGER_CONFIGURE), ROI handover recovery, and rate-only SET_ATTITUDE."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        sent = []
        # Simulate PX4 InputMavlinkGimbalV2 primary controller state
        primary = {"sysid": 0, "compid": 0}

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def ack(cmd, result):
            inject(ap.command_ack_encode(
                cmd, result, 0, 0, mav.master.source_system, mav.master.source_component,
            ).pack(ap))

        def on_send(m):
            mtype = m.get_type()
            sent.append(m)
            if mtype == "COMMAND_LONG":
                if m.command == mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE:
                    p1, p2 = int(round(m.param1)), int(round(m.param2))
                    if p1 == -3 and p2 == -3:
                        primary["sysid"], primary["compid"] = 0, 0
                    elif 0 <= p1 <= 255 and 0 <= p2 <= 255:
                        primary["sysid"], primary["compid"] = p1, p2
                    ack(m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED)
                elif m.command == mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW:
                    if primary["sysid"] == mav.master.source_system and primary["compid"] == mav.master.source_component:
                        ack(m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED)
                    else:
                        ack(m.command, mavutil.mavlink.MAV_RESULT_DENIED)
            elif mtype == "COMMAND_INT" and m.command == mavutil.mavlink.MAV_CMD_DO_SET_ROI_LOCATION:
                # PX4 InputMavlinkGimbalV2::_process_vehicle_roi() returns primary control to autopilot (1, 1)
                primary["sysid"], primary["compid"] = 1, 1
                ack(m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED)

        mav.set_additional_send_callback(on_send)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
        ).pack(ap))

        # 1. First set_gimbal_angles() gets DENIED -> auto-configures primary control -> retries -> ACCEPTED
        sent.clear()
        assert mav.set_gimbal_angles(pitch=-45.0, yaw=10.0, timeout_ack=1.0) is True
        cmds = [m.command for m in sent if m.get_type() == "COMMAND_LONG"]
        assert cmds == [
            mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
            mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE,
            mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
        ]

        # 2. Subsequent call succeeds directly without redundant CONFIGURE
        sent.clear()
        assert mav.set_gimbal_angles(pitch=-20.0, yaw=0.0, timeout_ack=1.0) is True
        assert [m.command for m in sent] == [mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW]

        # 3. set_gimbal_target() gives primary control back to PX4 autopilot; set_gimbal_neutral() auto-recovers
        assert mav.set_gimbal_target(47.39, 8.54, 500.0, timeout_ack=1.0) is True
        assert primary == {"sysid": 1, "compid": 1}
        sent.clear()
        assert mav.set_gimbal_neutral(timeout_ack=1.0) is True
        cmds = [m.command for m in sent if m.get_type() == "COMMAND_LONG"]
        assert cmds == [
            mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
            mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE,
            mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
        ]

        # 4. Rate-only (pitch=NaN, yaw=NaN) on PX4 uses GIMBAL_MANAGER_SET_ATTITUDE with q=[NaN]*4 and rad/s
        sent.clear()
        assert mav.set_gimbal_angles(pitch_rate=15.0, yaw_rate=-30.0, timeout_ack=1.0) is True
        assert len(sent) == 1 and sent[0].get_type() == "GIMBAL_MANAGER_SET_ATTITUDE"
        assert all(math.isnan(v) for v in sent[0].q)
        assert math.isnan(sent[0].angular_velocity_x)
        assert math.isclose(sent[0].angular_velocity_y, math.radians(15.0), abs_tol=1e-5)
        assert math.isclose(sent[0].angular_velocity_z, math.radians(-30.0), abs_tol=1e-5)

        # 5. After ROI handover, rate-only re-acquires primary control before GIMBAL_MANAGER_SET_ATTITUDE
        assert mav.set_gimbal_target(47.39, 8.54, 500.0, timeout_ack=1.0) is True
        sent.clear()
        assert mav.set_gimbal_angles(pitch_rate=10.0, yaw_rate=0.0, timeout_ack=1.0) is True
        assert [m.get_type() for m in sent] == ["COMMAND_LONG", "GIMBAL_MANAGER_SET_ATTITUDE"]
        assert sent[0].command == mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE

        # 6. Explicit release via configure_gimbal_control(primary=False) sends (-3, -3)
        sent.clear()
        assert mav.configure_gimbal_control(primary=False, timeout_ack=1.0) is True
        assert sent[0].param1 == -3.0 and sent[0].param2 == -3.0
        assert primary == {"sysid": 0, "compid": 0}

        # 7. ArduPilot rate-only still uses DO_GIMBAL_MANAGER_PITCHYAW directly (zero regression)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
        ).pack(ap))
        primary["sysid"], primary["compid"] = mav.master.source_system, mav.master.source_component
        sent.clear()
        assert mav.set_gimbal_angles(pitch_rate=15.0, yaw_rate=-30.0, timeout_ack=1.0) is True
        assert len(sent) == 1 and sent[0].get_type() == "COMMAND_LONG"
        assert sent[0].command == mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW
    finally:
        mav.close()


def test_px4_mode_mapping_decode_and_high_latency2_offline():
    """Tests up-to-date PX4 mode_mapping(), (main_mode, sub_mode) decoding in mode(), and HIGH_LATENCY2 fallback."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        px4 = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def push_hb(main_mode: int, sub_mode: int):
            custom = ((sub_mode & 0xFF) << 24) | ((main_mode & 0xFF) << 16)
            inject(px4.heartbeat_encode(
                mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, custom, mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(px4))

        # 1. All legacy + modern PX4 modes decode accurately (ORBIT/POSITION_SLOW no longer misreported as POSCTL)
        expected_pairs = [
            ((3, 0), "POSCTL"),
            ((3, 1), "ORBIT"),
            ((3, 2), "POSITION_SLOW"),
            ((4, 3), "LOITER"),
            ((4, 9), "PRECLAND"),
            ((4, 10), "VTOL_TAKEOFF"),
            ((4, 11), "EXTERNAL1"),
            ((4, 18), "EXTERNAL8"),
            ((4, 19), "GUIDED_COURSE"),
            ((4, 20), "DESCEND"),
            ((10, 0), "TERMINATION"),
            ((11, 0), "ALTITUDE_CRUISE"),
            ((12, 0), "MANUAL_PARKING"),
        ]
        for (main_m, sub_m), name in expected_pairs:
            push_hb(main_m, sub_m)
            assert mav.mode() == name
            assert mav.custom_main_mode() == main_m
            assert mav.custom_sub_mode() == sub_m

        mapping = mav.mode_mapping()
        assert mapping is not None
        for (_pair, name) in expected_pairs:
            assert name in mapping

        # 2. HIGH_LATENCY2 fallback (no HEARTBEAT): uint16 custom_mode = (sub_mode << 8) | main_mode
        mav._vehicle_heartbeats.clear()
        mav.master.messages.pop("HEARTBEAT", None)
        mav.master.sysid_state[1].messages.pop("HEARTBEAT", None)
        hl2_orbit = (1 << 8) | 3  # ORBIT (main=3, sub=1)
        inject(px4.high_latency2_encode(
            0, mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
            hl2_orbit, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        ).pack(px4))
        assert mav.mode() == "ORBIT"
        assert mav.custom_main_mode() == 3
        assert mav.custom_sub_mode() == 1
    finally:
        mav.close()


def test_px4_arm_non_armable_modes_and_force_warning_offline(caplog):
    """Tests PX4 arm(): auto-switch to LOITER from non-armable modes (LAND/RTL/DESCEND/ORBIT) and force=True warning."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        px4 = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        sent_cmds = []
        allow_mode_switch = {"ok": True}

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def push_hb(main_mode: int, sub_mode: int, armed: bool):
            base = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (
                mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0
            )
            custom = ((sub_mode & 0xFF) << 24) | ((main_mode & 0xFF) << 16)
            inject(px4.heartbeat_encode(
                mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
                base, custom, mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(px4))

        def on_send(m):
            if m.get_type() == "COMMAND_LONG":
                sent_cmds.append(m.command)
                if m.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                    res = mavutil.mavlink.MAV_RESULT_ACCEPTED if allow_mode_switch["ok"] else mavutil.mavlink.MAV_RESULT_DENIED
                    inject(px4.command_ack_encode(
                        m.command, res, 0, 0, mav.master.source_system, mav.master.source_component,
                    ).pack(px4))
                    if allow_mode_switch["ok"]:
                        push_hb(int(m.param2), int(m.param3), armed=False)
                elif m.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                    inject(px4.command_ack_encode(
                        m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                        mav.master.source_system, mav.master.source_component,
                    ).pack(px4))
                    push_hb(4, 3, armed=True)

        mav.set_additional_send_callback(on_send)

        # 1. Non-armable PX4 modes (LAND, RTL, DESCEND, ORBIT) automatically switch to LOITER before arming
        for main_m, sub_m in ((4, 6), (4, 5), (4, 20), (3, 1)):
            push_hb(main_m, sub_m, armed=False)
            sent_cmds.clear()
            assert mav.arm(timeout_ack=1.0, timeout_arming=1.0) is True
            assert sent_cmds == [mavutil.mavlink.MAV_CMD_DO_SET_MODE, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]

        # 2. Already in LOITER -> arms directly without redundant DO_SET_MODE
        push_hb(4, 3, armed=False)
        sent_cmds.clear()
        assert mav.arm(timeout_ack=1.0, timeout_arming=1.0) is True
        assert sent_cmds == [mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM]

        # 3. force=True logs explicit warning on PX4
        push_hb(4, 3, armed=False)
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.arm(force=True, timeout_ack=1.0, timeout_arming=1.0) is True
        assert "PX4 ignores force=True" in caplog.text

        # 4. If leaving non-armable mode fails (e.g. TERMINATION), arm() aborts before sending ARM
        allow_mode_switch["ok"] = False
        push_hb(10, 0, armed=False)
        sent_cmds.clear()
        assert mav.arm(timeout_ack=1.0, timeout_arming=1.0) is False
        assert sent_cmds == [mavutil.mavlink.MAV_CMD_DO_SET_MODE]
    finally:
        mav.close()


def test_px4_wind_cov_fallback_offline():
    """Tests wind() fallback to MAVLink common WIND_COV (PX4) and priority of ArduPilot WIND."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        # Before any wind message -> all NaN
        w0 = mav.wind()
        assert math.isnan(w0.direction) and math.isnan(w0.speed) and math.isnan(w0.speed_z)

        # WIND_COV cardinal directions (coming-from convention matching ArduPilot WIND)
        cases = [
            (-5.0, 0.0, 0.0, 0.0, 5.0),      # from North (blowing South)
            (0.0, -4.0, 0.0, 90.0, 4.0),     # from East (blowing West)
            (3.0, 0.0, 0.0, 180.0, 3.0),     # from South (blowing North)
            (0.0, 6.0, -0.5, 270.0, 6.0),    # from West (blowing East)
            (0.0, 0.0, 0.0, 0.0, 0.0),       # calm wind
        ]
        for wx, wy, wz, exp_dir, exp_spd in cases:
            inject(ap.wind_cov_encode(1000, wx, wy, wz, 0.1, 0.1, 100.0, 0.1, 0.1).pack(ap))
            w = mav.wind()
            assert math.isclose(w.direction, exp_dir, abs_tol=1e-4)
            assert math.isclose(w.speed, exp_spd, abs_tol=1e-4)
            assert math.isclose(w.speed_z, wz, abs_tol=1e-4)

        # NaN wind_x/wind_y produces NaN direction & speed
        inject(ap.wind_cov_encode(2000, math.nan, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0).pack(ap))
        w_nan = mav.wind()
        assert math.isnan(w_nan.direction) and math.isnan(w_nan.speed)

        # ArduPilot WIND takes priority over WIND_COV when both are present
        inject(ap.wind_cov_encode(3000, 0.0, -10.0, 0.0, 0.1, 0.1, 100.0, 0.1, 0.1).pack(ap))
        inject(ap.wind_encode(225.0, 7.5, 0.25).pack(ap))
        w_ap = mav.wind()
        assert math.isclose(w_ap.direction, 225.0, abs_tol=1e-4)
        assert math.isclose(w_ap.speed, 7.5, abs_tol=1e-4)
        assert math.isclose(w_ap.speed_z, 0.25, abs_tol=1e-4)
    finally:
        mav.close()


def test_px4_ekf_status_fallback_offline():
    """Tests ekf_status() fallback to MAVLink common ESTIMATOR_STATUS (PX4) and priority of ArduPilot EKF_STATUS_REPORT."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        # Before any message -> all NaN
        ekf0 = mav.ekf_status()
        assert math.isnan(ekf0.flags) and math.isnan(ekf0.velocity_variance)

        # PX4 ESTIMATOR_STATUS fallback
        inject(ap.estimator_status_encode(
            1000, 0x001F, 0.12, 0.23, 0.34, 0.45, 0.56, 0.67, 0.8, 1.2,
        ).pack(ap))
        ekf_px4 = mav.ekf_status()
        assert ekf_px4.flags == 0x001F
        assert math.isclose(ekf_px4.velocity_variance, 0.12, abs_tol=1e-5)
        assert math.isclose(ekf_px4.pos_horiz_variance, 0.23, abs_tol=1e-5)
        assert math.isclose(ekf_px4.pos_vert_variance, 0.34, abs_tol=1e-5)
        assert math.isclose(ekf_px4.compass_variance, 0.45, abs_tol=1e-5)
        assert math.isclose(ekf_px4.terrain_alt_variance, 0.56, abs_tol=1e-5)

        # ArduPilot EKF_STATUS_REPORT takes priority when present
        inject(ap.ekf_status_report_encode(0x01FF, 0.01, 0.02, 0.03, 0.04, 0.05).pack(ap))
        ekf_ap = mav.ekf_status()
        assert ekf_ap.flags == 0x01FF
        assert math.isclose(ekf_ap.velocity_variance, 0.01, abs_tol=1e-5)
        assert math.isclose(ekf_ap.terrain_alt_variance, 0.05, abs_tol=1e-5)
    finally:
        mav.close()


def test_px4_sensor_health_prearm_check_offline():
    """Tests sensor_health().prearm_check on PX4 (health-bit only) vs ArduPilot (requires present+enabled)."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        prearm = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        # 1. PX4: MAV_SYS_STATUS_PREARM_CHECK only set in health (not present/enabled)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_STANDBY,
        ).pack(ap))
        inject(ap.sys_status_encode(0, 0, prearm, 0, 12000, -1, 100, 0, 0, 0, 0, 0, 0).pack(ap))
        assert mav.sensor_health().prearm_check is True
        inject(ap.sys_status_encode(0, 0, 0, 0, 12000, -1, 100, 0, 0, 0, 0, 0, 0).pack(ap))
        assert mav.sensor_health().prearm_check is False

        # 2. ArduPilot: requires present & enabled (when cleared, returns None — zero regression)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_STANDBY,
        ).pack(ap))
        inject(ap.sys_status_encode(prearm, 0, prearm, 0, 12000, -1, 100, 0, 0, 0, 0, 0, 0).pack(ap))
        assert mav.sensor_health().prearm_check is None
    finally:
        mav.close()


def test_px4_set_actuator_and_set_servo_warning_offline(caplog):
    """Tests set_actuator() (MAV_CMD_DO_SET_ACTUATOR) validation/encoding and PX4 warning in set_servo()."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        px4 = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        sent = []

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def on_send(m):
            if m.get_type() == "COMMAND_LONG":
                sent.append(m)
                res = (
                    mavutil.mavlink.MAV_RESULT_ACCEPTED
                    if m.command == mavutil.mavlink.MAV_CMD_DO_SET_ACTUATOR
                    else mavutil.mavlink.MAV_RESULT_UNSUPPORTED
                )
                inject(px4.command_ack_encode(
                    m.command, res, 0, 0, mav.master.source_system, mav.master.source_component,
                ).pack(px4))

        mav.set_additional_send_callback(on_send)
        inject(px4.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_STANDBY,
        ).pack(px4))

        # 1. Valid actuator channels 1 and 6 -> only target param set, other 5 are NaN, param7=0.0
        sent.clear()
        assert mav.set_actuator(1, 0.75, timeout_ack=1.0) is True
        assert sent[0].command == mavutil.mavlink.MAV_CMD_DO_SET_ACTUATOR
        assert math.isclose(sent[0].param1, 0.75, abs_tol=1e-5)
        assert all(math.isnan(getattr(sent[0], f"param{i}")) for i in range(2, 7))
        assert sent[0].param7 == 0.0

        sent.clear()
        assert mav.set_actuator(6, -1.0, timeout_ack=1.0) is True
        assert math.isclose(sent[0].param6, -1.0, abs_tol=1e-5)
        assert all(math.isnan(getattr(sent[0], f"param{i}")) for i in range(1, 6))

        # 2. Invalid indices or out-of-range values rejected locally without sending
        sent.clear()
        for bad_idx, bad_val in ((0, 0.0), (7, 0.0), (True, 0.0), (1, 1.5), (1, -1.5), (1, math.nan), (1, True)):
            assert mav.set_actuator(bad_idx, bad_val, timeout_ack=1.0) is False
        assert sent == []

        # 3. set_servo() on PX4 logs clear warning pointing to set_actuator()
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.set_servo(1, 1500, timeout_ack=1.0) is False
        assert "set_actuator()" in caplog.text
    finally:
        mav.close()


def test_px4_change_heading_mc_vtol_and_fw_offline(caplog):
    """Tests PX4 change_heading(): DO_REPOSITION on MC/VTOL-MC (abs + relative + warnings) and GUIDED_CHANGE_HEADING on FW/VTOL-FW."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        px4 = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        sent = []

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def push_hb(vtype: int, main_mode: int, sub_mode: int):
            custom = ((sub_mode & 0xFF) << 24) | ((main_mode & 0xFF) << 16)
            inject(px4.heartbeat_encode(
                vtype, mavutil.mavlink.MAV_AUTOPILOT_PX4,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
                custom, mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(px4))

        def on_send(m):
            if m.get_type() == "COMMAND_INT":
                sent.append(m)
                inject(px4.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ).pack(px4))

        mav.set_additional_send_callback(on_send)

        # 1. PX4 Multirotor in LOITER: absolute heading delegates to DO_REPOSITION(yaw=rad, force_guided=False)
        push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR, 4, 3)  # AUTO.LOITER
        sent.clear()
        assert mav.change_heading(90.0, timeout_ack=1.0) is True
        assert len(sent) == 1
        assert sent[0].command == mavutil.mavlink.MAV_CMD_DO_REPOSITION
        assert sent[0].param2 == 0.0  # force_guided=False
        assert math.isclose(sent[0].param4, math.radians(90.0), abs_tol=1e-5)
        assert sent[0].x == 2147483647 and sent[0].y == 2147483647 and math.isnan(sent[0].z)

        # 2. PX4 Multirotor relative heading without heading telemetry fails cleanly
        sent.clear()
        assert mav.change_heading(45.0, relative=True, timeout_ack=1.0) is False
        assert sent == []

        # 3. PX4 Multirotor relative heading (CCW -45 deg from 100 deg -> 55 deg) + ignored-param warnings
        inject(px4.vfr_hud_encode(0.0, 0.0, 100, 50, 10.0, 0.0).pack(px4))
        sent.clear()
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.change_heading(45.0, relative=True, direction=-1, yaw_rate=30.0, timeout_ack=1.0) is True
        assert len(sent) == 1 and sent[0].command == mavutil.mavlink.MAV_CMD_DO_REPOSITION
        assert math.isclose(sent[0].param4, math.radians(55.0), abs_tol=1e-5)
        assert "yaw_rate" in caplog.text

        # Non-LOITER mode & absolute direction log warnings
        push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR, 3, 0)  # POSCTL
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.change_heading(180.0, direction=1, timeout_ack=1.0) is True
        assert "LOITER" in caplog.text and "direction" in caplog.text

        # 4. PX4 VTOL switches strategy by EXTENDED_SYS_STATE.vtol_state (MC -> DO_REPOSITION, FW -> GUIDED_CHANGE_HEADING)
        push_hb(mavutil.mavlink.MAV_TYPE_VTOL_TILTROTOR, 4, 3)  # LOITER
        inject(px4.extended_sys_state_encode(
            mavutil.mavlink.MAV_VTOL_STATE_MC, mavutil.mavlink.MAV_LANDED_STATE_IN_AIR,
        ).pack(px4))
        sent.clear()
        assert mav.change_heading(270.0, timeout_ack=1.0) is True
        assert sent[0].command == mavutil.mavlink.MAV_CMD_DO_REPOSITION
        assert math.isclose(sent[0].param4, math.radians(270.0), abs_tol=1e-5)

        inject(px4.extended_sys_state_encode(
            mavutil.mavlink.MAV_VTOL_STATE_FW, mavutil.mavlink.MAV_LANDED_STATE_IN_AIR,
        ).pack(px4))
        push_hb(mavutil.mavlink.MAV_TYPE_VTOL_TILTROTOR, 4, 19)  # GUIDED_COURSE
        sent.clear()
        assert mav.change_heading(120.0, timeout_ack=1.0) is True
        assert sent[0].command == mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_HEADING
        assert sent[0].param1 == float(mavutil.mavlink.HEADING_TYPE_COURSE_OVER_GROUND)
        assert math.isclose(sent[0].param2, 120.0, abs_tol=1e-5)

        # 5. PX4 Fixed-Wing warns on non-COG heading_type, max_accel > 0, and non-GUIDED_COURSE mode
        push_hb(mavutil.mavlink.MAV_TYPE_FIXED_WING, 4, 3)  # LOITER (not GUIDED_COURSE)
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.change_heading(
                45.0,
                heading_type=mavutil.mavlink.HEADING_TYPE_HEADING,
                max_accel=3.0,
                timeout_ack=1.0,
            ) is True
        assert "HEADING_TYPE_COURSE_OVER_GROUND" in caplog.text
        assert "max_accel" in caplog.text
        assert "GUIDED_COURSE" in caplog.text
    finally:
        mav.close()


def test_px4_gimbal_yaw_lock_guard_and_retract_warning_offline(caplog):
    """Tests PX4 YAW_LOCK vs yaw_in_earth_frame guard in set_gimbal_angles() and RETRACT no-op warning in set_gimbal_retract()."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        sent = []

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def on_send(m):
            if m.get_type() == "COMMAND_LONG":
                sent.append(m)
                inject(ap.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ).pack(ap))

        mav.set_additional_send_callback(on_send)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
        ).pack(ap))

        # 1. Mismatched lock_yaw=True, yaw_in_earth_frame=False on PX4 clears YAW_LOCK and logs warning
        sent.clear()
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.set_gimbal_angles(pitch=-30.0, yaw=15.0, lock_yaw=True, yaw_in_earth_frame=False, timeout_ack=1.0) is True
        assert (int(sent[0].param5) & mavutil.mavlink.GIMBAL_MANAGER_FLAGS_YAW_LOCK) == 0
        assert "PX4 uses YAW_LOCK alone" in caplog.text

        # 2. Consistent lock_yaw=True, yaw_in_earth_frame=True on PX4 sets YAW_LOCK without warning
        sent.clear()
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.set_gimbal_angles(pitch=-30.0, yaw=15.0, lock_yaw=True, yaw_in_earth_frame=True, timeout_ack=1.0) is True
        assert (int(sent[0].param5) & mavutil.mavlink.GIMBAL_MANAGER_FLAGS_YAW_LOCK) != 0
        assert "YAW_LOCK" not in caplog.text

        # 3. set_gimbal_retract() on PX4 warns about unimplemented RETRACT flag
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.set_gimbal_retract(timeout_ack=1.0) is True
        assert "GIMBAL_MANAGER_FLAGS_RETRACT" in caplog.text
        assert "set_gimbal_neutral()" in caplog.text

        # 4. ArduPilot set_gimbal_retract() logs no PX4 warning (zero regression)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
        ).pack(ap))
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.set_gimbal_retract(timeout_ack=1.0) is True
        assert "PX4" not in caplog.text
    finally:
        mav.close()


def test_px4_change_speed_warnings_offline(caplog):
    """Tests PX4 change_speed() warnings for CLIMB/DESCENT speed types, FW GROUNDSPEED, and MC AIRSPEED."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        px4 = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        sent = []

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def push_hb(vtype: int, autopilot: int = mavutil.mavlink.MAV_AUTOPILOT_PX4):
            inject(px4.heartbeat_encode(
                vtype, autopilot, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(px4))

        def on_send(m):
            if m.get_type() == "COMMAND_LONG" and m.command == mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED:
                sent.append(m)
                inject(px4.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ).pack(px4))

        mav.set_additional_send_callback(on_send)

        # 1. PX4 Multirotor: GROUNDSPEED clean; CLIMB_SPEED & AIRSPEED warn
        push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR)
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.change_speed(8.0, speed_type=mavutil.mavlink.SPEED_TYPE_GROUNDSPEED, timeout_ack=1.0) is True
        assert caplog.text == ""

        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.change_speed(3.0, speed_type=mavutil.mavlink.SPEED_TYPE_CLIMB_SPEED, timeout_ack=1.0) is True
        assert "CLIMB_SPEED/DESCENT_SPEED" in caplog.text

        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.change_speed(8.0, speed_type=mavutil.mavlink.SPEED_TYPE_AIRSPEED, timeout_ack=1.0) is True
        assert "FlightModeManager" in caplog.text

        # 2. PX4 Fixed-Wing: AIRSPEED clean; GROUNDSPEED warns
        push_hb(mavutil.mavlink.MAV_TYPE_FIXED_WING)
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.change_speed(18.0, speed_type=mavutil.mavlink.SPEED_TYPE_AIRSPEED, timeout_ack=1.0) is True
        assert caplog.text == ""

        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.change_speed(18.0, speed_type=mavutil.mavlink.SPEED_TYPE_GROUNDSPEED, timeout_ack=1.0) is True
        assert "FixedWingModeManager" in caplog.text

        # 3. ArduCopter CLIMB_SPEED still works without PX4 warning (zero regression)
        push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR, autopilot=mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.change_speed(3.0, speed_type=mavutil.mavlink.SPEED_TYPE_CLIMB_SPEED, timeout_ack=1.0) is True
        assert "PX4" not in caplog.text
    finally:
        mav.close()


def test_px4_do_go_around_warnings_offline(caplog):
    """Tests PX4 do_go_around() warnings for non-FW/VTOL vehicles and ignored altitude parameter."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def push_hb(vtype: int, autopilot: int = mavutil.mavlink.MAV_AUTOPILOT_PX4):
            inject(ap.heartbeat_encode(
                vtype, autopilot, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(ap))

        def on_send(m):
            if m.get_type() == "COMMAND_LONG" and m.command == mavutil.mavlink.MAV_CMD_DO_GO_AROUND:
                inject(ap.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ).pack(ap))

        mav.set_additional_send_callback(on_send)

        # 1. PX4 Multirotor with altitude > 0 logs both warnings
        push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR)
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.do_go_around(altitude=30.0, timeout_ack=1.0) is True
        assert "Fixed-Wing/VTOL" in caplog.text
        assert "MIS_LND_ABRT_ALT" in caplog.text

        # 2. PX4 Fixed-Wing with default altitude=0.0 logs no warning
        push_hb(mavutil.mavlink.MAV_TYPE_FIXED_WING)
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.do_go_around(altitude=0.0, timeout_ack=1.0) is True
        assert caplog.text == ""

        # 3. ArduPlane with altitude=30.0 logs no PX4 warning (zero regression)
        push_hb(mavutil.mavlink.MAV_TYPE_FIXED_WING, autopilot=mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.do_go_around(altitude=30.0, timeout_ack=1.0) is True
        assert "PX4" not in caplog.text
    finally:
        mav.close()


def test_px4_unsupported_commands_warnings_and_parachute_compid_offline(caplog):
    """Tests PX4 unsupported warnings for release_parachute(), set_landing_gear(), do_return_path_start(), and parachute target_component."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        chute = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_PARACHUTE)
        sent = []

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def on_send(m):
            if m.get_type() == "COMMAND_LONG":
                sent.append(m)
                if m.target_component == mavutil.mavlink.MAV_COMP_ID_PARACHUTE:
                    inject(chute.command_ack_encode(
                        m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                        mav.master.source_system, mav.master.source_component,
                    ).pack(chute))
                else:
                    res = (
                        mavutil.mavlink.MAV_RESULT_UNSUPPORTED
                        if mav.autopilot_int() == mavutil.mavlink.MAV_AUTOPILOT_PX4
                        else mavutil.mavlink.MAV_RESULT_ACCEPTED
                    )
                    inject(ap.command_ack_encode(
                        m.command, res, 0, 0,
                        mav.master.source_system, mav.master.source_component,
                    ).pack(ap))

        mav.set_additional_send_callback(on_send)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
        ).pack(ap))

        # 1. release_parachute() to AUTOPILOT1 warns on PX4; external MAV_COMP_ID_PARACHUTE succeeds without warning
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.release_parachute(timeout_ack=1.0) is False
        assert "MAV_CMD_DO_PARACHUTE" in caplog.text and "UNSUPPORTED" in caplog.text

        caplog.clear()
        sent.clear()
        with caplog.at_level("WARNING"):
            assert mav.release_parachute(target_component=mavutil.mavlink.MAV_COMP_ID_PARACHUTE, timeout_ack=1.0) is True
        assert sent[0].target_component == mavutil.mavlink.MAV_COMP_ID_PARACHUTE
        assert caplog.text == ""
        assert mav.release_parachute(target_component=999, timeout_ack=1.0) is False

        # 2. set_landing_gear() and do_return_path_start() warn clearly on PX4
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.set_landing_gear(True, timeout_ack=1.0) is False
        assert "MAV_CMD_AIRFRAME_CONFIGURATION" in caplog.text and "UNSUPPORTED" in caplog.text

        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.do_return_path_start(timeout_ack=1.0) is False
        assert "MAV_CMD_DO_RETURN_PATH_START" in caplog.text and "UNSUPPORTED" in caplog.text

        # 3. ArduPilot logs zero PX4 warnings (zero regression)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_FIXED_WING, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
        ).pack(ap))
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.release_parachute(timeout_ack=1.0) is True
            assert mav.set_landing_gear(True, timeout_ack=1.0) is True
            assert mav.do_return_path_start(timeout_ack=1.0) is True
        assert "PX4" not in caplog.text
    finally:
        mav.close()


def test_px4_do_follow_mc_and_fw_rejection_offline():
    """Tests PX4 do_follow(): switches to FOLLOWME on MC, streams FOLLOW_TARGET, exits on mode change, and rejects FW/VTOL-FW."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        follower = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        leader = mavutil.mavlink.MAVLink(None, srcSystem=2, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        mode_cmds = []
        follow_msgs = []

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def push_hb(vtype: int, main_mode: int, sub_mode: int):
            custom = ((sub_mode & 0xFF) << 24) | ((main_mode & 0xFF) << 16)
            inject(follower.heartbeat_encode(
                vtype, mavutil.mavlink.MAV_AUTOPILOT_PX4,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
                custom, mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(follower))

        def on_send(m):
            mtype = m.get_type()
            if mtype == "COMMAND_LONG":
                src = leader if m.target_system == 2 else follower
                if m.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                    mode_cmds.append((int(m.param2), int(m.param3)))
                    push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR, int(m.param2), int(m.param3))
                inject(src.command_ack_encode(
                    m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED, 0, 0,
                    mav.master.source_system, mav.master.source_component,
                ).pack(src))
            elif mtype == "FOLLOW_TARGET":
                follow_msgs.append(m)
                if len(follow_msgs) >= 2:
                    # Leave FOLLOWME -> LOITER to verify clean exit
                    push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR, 4, 3)

        mav.set_additional_send_callback(on_send)

        # 1. PX4 Multirotor enters FOLLOWME (4, 8), streams multiple FOLLOW_TARGET msgs, exits on mode change
        push_hb(mavutil.mavlink.MAV_TYPE_QUADROTOR, 4, 3)  # LOITER
        inject(leader.global_position_int_encode(
            1000, int(47.3977 * 1e7), int(8.5456 * 1e7), 500_000, 10_000, 200, -100, 0, 0,
        ).pack(leader))
        mav.do_follow(target_system=2)
        assert mode_cmds == [(4, 8)]  # AUTO.FOLLOW_TARGET (FOLLOWME)
        assert len(follow_msgs) == 2
        assert follow_msgs[0].lat == int(47.3977 * 1e7)
        assert math.isclose(follow_msgs[0].alt, 500.0, abs_tol=1e-3)
        assert math.isclose(follow_msgs[0].vel[0], 2.0, abs_tol=1e-3)

        # 2. PX4 Fixed-Wing and VTOL-in-FW are rejected without sending DO_SET_MODE
        mode_cmds.clear()
        push_hb(mavutil.mavlink.MAV_TYPE_FIXED_WING, 4, 3)
        mav.do_follow(target_system=2)
        assert mode_cmds == []

        push_hb(mavutil.mavlink.MAV_TYPE_VTOL_TILTROTOR, 4, 3)
        inject(follower.extended_sys_state_encode(
            mavutil.mavlink.MAV_VTOL_STATE_FW, mavutil.mavlink.MAV_LANDED_STATE_IN_AIR,
        ).pack(follower))
        mav.do_follow_with_takeoff(target_system=2)
        assert mode_cmds == []
    finally:
        mav.close()


def test_px4_mission_fence_rally_strict_rules_offline(caplog):
    """Tests PX4 strict mission/geofence/rally rules: seq0 current=1, TERRAIN/DO_JUMP checks, fence z=0, DO_SET_ACTUATOR 1e7, dataman warnings."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        received = []
        state = {"count": 0, "mtype": 0}

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def on_send(m):
            t = m.get_type()
            if t == "MISSION_CLEAR_ALL":
                inject(ap.mission_ack_encode(
                    mav.master.source_system, mav.master.source_component,
                    mavutil.mavlink.MAV_MISSION_ACCEPTED, m.mission_type,
                ).pack(ap))
            elif t == "MISSION_COUNT":
                received.clear()
                state["count"] = m.count
                state["mtype"] = m.mission_type
                inject(ap.mission_request_int_encode(
                    mav.master.source_system, mav.master.source_component, 0, m.mission_type,
                ).pack(ap))
            elif t == "MISSION_ITEM_INT":
                received.append(m)
                if m.seq + 1 < state["count"]:
                    inject(ap.mission_request_int_encode(
                        mav.master.source_system, mav.master.source_component, m.seq + 1, state["mtype"],
                    ).pack(ap))
                else:
                    inject(ap.mission_ack_encode(
                        mav.master.source_system, mav.master.source_component,
                        mavutil.mavlink.MAV_MISSION_ACCEPTED, state["mtype"],
                    ).pack(ap))

        mav.set_additional_send_callback(on_send)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, (4 << 16) | (3 << 24), mavutil.mavlink.MAV_STATE_STANDBY,
        ).pack(ap))

        # 1. Mission on PX4: seq 0 gets current=1, seq >= 1 gets current=0; DO_SET_ACTUATOR scales x/y by 1e7; ROI_LOCATION param1->0
        mission = [
            MissionItem(mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 47.39, 8.54, 15.0),
            MissionItem(mavutil.mavlink.MAV_CMD_DO_SET_ACTUATOR, x=0.5, y=math.nan, z=0.0, frame=mavutil.mavlink.MAV_FRAME_MISSION, param1=0.25),
            MissionItem(mavutil.mavlink.MAV_CMD_DO_SET_ROI_LOCATION, 47.40, 8.55, 10.0, param1=1.0),
            MissionItem(mavutil.mavlink.MAV_CMD_DO_JUMP, 0.0, 0.0, 0.0, param1=1.0, param2=2.0),  # 1-based -> wire 0 (< seq 3)
        ]
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.upload_mission(mission, timeout=3.0) is True
        assert [m.current for m in received] == [1, 0, 0, 0]
        assert received[1].x == 5_000_000 and received[1].y == 2147483647
        assert received[2].param1 == 0.0 and "DO_SET_ROI_LOCATION" in caplog.text
        assert received[3].param1 == 0.0 and received[3].param2 == 2.0

        # 2. PX4 rejects TERRAIN_ALT, LOCAL_NED, forward DO_JUMP, and infinite DO_JUMP (param2=-1) early
        assert mav.upload_mission([MissionItem(mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 47.39, 8.54, 15.0, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT)], timeout=3.0) is False
        assert mav.upload_mission([MissionItem(mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1.0, 2.0, -5.0, frame=mavutil.mavlink.MAV_FRAME_LOCAL_NED)], timeout=3.0) is False
        assert mav.upload_mission([
            MissionItem(mavutil.mavlink.MAV_CMD_DO_JUMP, 0.0, 0.0, 0.0, param1=2.0, param2=1.0),  # forward jump
            MissionItem(mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 47.39, 8.54, 15.0),
        ], timeout=3.0) is False
        assert mav.upload_mission([
            MissionItem(mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 47.39, 8.54, 15.0),
            MissionItem(mavutil.mavlink.MAV_CMD_DO_JUMP, 0.0, 0.0, 0.0, param1=1.0, param2=-1.0),  # infinite jump
        ], timeout=3.0) is False

        # 3. Geofence on PX4 forces z=0.0 on circle/polygon (keeps z on RETURN_POINT), sets current=0, warns > 64 items
        fence = [
            MissionItem(mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION, 47.39, 8.54, 120.0, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT, param1=200.0),
            MissionItem(mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT, 47.39, 8.54, 50.0, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT),
        ]
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.upload_geofence(fence, timeout=3.0) is True
        assert received[0].z == 0.0 and received[0].current == 0
        assert received[1].z == 50.0
        assert "MAV_MISSION_INVALID_PARAM7" in caplog.text

        # Rally > 32 items warns on PX4
        rally = [(47.39, 8.54, 30.0)] * 33
        caplog.clear()
        with caplog.at_level("WARNING"):
            assert mav.upload_rally_points(rally, timeout=5.0) is True
        assert "at most 32 rally points" in caplog.text

        # 4. ArduPilot keeps TERRAIN_ALT, infinite DO_JUMP, and non-zero fence z untouched (zero regression)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_STANDBY,
        ).pack(ap))
        assert mav.upload_mission([
            MissionItem(mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 47.39, 8.54, 15.0, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT),
            MissionItem(mavutil.mavlink.MAV_CMD_DO_JUMP, 0.0, 0.0, 0.0, param1=1.0, param2=-1.0),
        ], timeout=3.0) is True
        assert received[0].current == 0
        assert mav.upload_geofence([
            MissionItem(mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION, 47.39, 8.54, 120.0, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_INT, param1=200.0),
        ], timeout=3.0) is True
        assert received[0].z == 120.0
    finally:
        mav.close()


def test_px4_offboard_setpoint_debug_hint_offline(caplog):
    """Tests PX4 OFFBOARD debug hint on set_gps_pos_target(), set_local_pos_target(), and set_speed()."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        ap = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def push_px4_hb(main_mode: int, sub_mode: int = 0):
            custom = ((sub_mode & 0xFF) << 24) | ((main_mode & 0xFF) << 16)
            inject(ap.heartbeat_encode(
                mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, custom, mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(ap))

        # 1. PX4 in LOITER (outside OFFBOARD): all 3 setpoint methods log DEBUG hint
        push_px4_hb(4, 3)  # LOITER
        for call in (
            lambda: mav.set_gps_pos_target(47.39, 8.54, 10.0),
            lambda: mav.set_local_pos_target(1.0, 2.0, -5.0),
            lambda: mav.set_speed(1.0, 0.0, 0.0),
        ):
            caplog.clear()
            with caplog.at_level("DEBUG", logger=mav.logger.name):
                assert call() is True
            assert "outside OFFBOARD mode" in caplog.text and ">= 2 Hz" in caplog.text

        # 2. PX4 in OFFBOARD (main=6, sub=0): no outside-OFFBOARD hint
        push_px4_hb(6, 0)  # OFFBOARD
        caplog.clear()
        with caplog.at_level("DEBUG", logger=mav.logger.name):
            assert mav.set_gps_pos_target(47.39, 8.54, 10.0) is True
            assert mav.set_local_pos_target(1.0, 2.0, -5.0) is True
            assert mav.set_speed(1.0, 0.0, 0.0) is True
        assert "outside OFFBOARD mode" not in caplog.text

        # 3. ArduPilot: never logs PX4 OFFBOARD hint (zero regression)
        inject(ap.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4, mavutil.mavlink.MAV_STATE_ACTIVE,
        ).pack(ap))
        caplog.clear()
        with caplog.at_level("DEBUG", logger=mav.logger.name):
            assert mav.set_gps_pos_target(47.39, 8.54, 10.0) is True
            assert mav.set_local_pos_target(1.0, 2.0, -5.0) is True
            assert mav.set_speed(1.0, 0.0, 0.0) is True
        assert "OFFBOARD" not in caplog.text
    finally:
        mav.close()


def test_px4_param_error_fast_fail_offline(caplog):
    """Tests PARAM_ERROR fast failure (including PX4 codes 6..8 and read-only echo race) in get_parameter() / write_parameter()."""
    mav = MAVLinCS(address="udpin:127.0.0.1:0", timeout_heartbeat=0, pos_rate=0, mavlogfile=None)
    try:
        mav.master.target_system = 1
        px4 = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        next_err = {"code": 1, "echo_same": False, "wrong_target": False}

        def inject(pkt):
            msg = mav.master.mav.parse_char(pkt)
            assert msg is not None
            mav.master.post_message(msg)
            mav.mavthread.push_msg(msg)

        def on_send(m):
            t = m.get_type()
            if t in ("PARAM_REQUEST_READ", "PARAM_SET"):
                pid = m.param_id if isinstance(m.param_id, bytes) else m.param_id.encode("ascii")
                tgt_sys = 99 if next_err["wrong_target"] else mav.master.source_system
                inject(px4.param_error_encode(
                    tgt_sys, mav.master.source_component, pid, -1, next_err["code"],
                ).pack(px4))
                if next_err["echo_same"] and t == "PARAM_SET":
                    # Simulate PX4 echoing current value right after PARAM_ERROR(READ_ONLY)
                    inject(px4.param_value_encode(pid, m.param_value, m.param_type, 1, 0).pack(px4))
                if next_err["wrong_target"] and t == "PARAM_REQUEST_READ":
                    inject(px4.param_value_encode(pid, 42.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32, 1, 0).pack(px4))

        mav.set_additional_send_callback(on_send)
        inject(px4.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_QUADROTOR, mavutil.mavlink.MAV_AUTOPILOT_PX4,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
        ).pack(px4))

        # 1. get_parameter() fast-fails on DOES_NOT_EXIST (1) and PX4 READ_FAIL (8)
        for code, name in ((1, "DOES_NOT_EXIST"), (8, "READ_FAIL")):
            next_err.update(code=code, echo_same=False, wrong_target=False)
            caplog.clear()
            t0 = time.monotonic()
            with caplog.at_level("ERROR"):
                val = mav.get_parameter("NO_PARAM", timeout=3.0, retry_timeout=1.0)
            assert math.isnan(val)
            assert (time.monotonic() - t0) < 0.5
            assert name in caplog.text

        # 2. write_parameter() returns False on READ_ONLY (5) even when PX4 echoes identical PARAM_VALUE
        next_err.update(code=5, echo_same=True, wrong_target=False)
        caplog.clear()
        with caplog.at_level("ERROR"):
            ok = mav.write_parameter("RO_PARAM", 1.0, param_type=mavutil.mavlink.MAV_PARAM_TYPE_REAL32, timeout_ack=3.0)
        assert ok is False
        assert "READ_ONLY" in caplog.text

        # 3. PX4 codes 6 (TYPE_UNSUPPORTED) and 7 (TYPE_MISMATCH) decode cleanly and fail fast
        for code, name in ((6, "TYPE_UNSUPPORTED"), (7, "TYPE_MISMATCH")):
            next_err.update(code=code, echo_same=True, wrong_target=False)
            caplog.clear()
            with caplog.at_level("ERROR"):
                ok = mav.write_parameter("TYPED_PARAM", 1.0, param_type=mavutil.mavlink.MAV_PARAM_TYPE_REAL32, timeout_ack=3.0)
            assert ok is False
            assert name in caplog.text

        # 4. PARAM_ERROR addressed to another GCS is ignored
        next_err.update(code=1, echo_same=False, wrong_target=True)
        assert math.isclose(mav.get_parameter("OTHER_GCS", timeout=2.0), 42.0, abs_tol=1e-5)
    finally:
        mav.close()
