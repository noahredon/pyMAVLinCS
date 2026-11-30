import math
import time
from pyMAVLinCS import MAVLinCS


def test_guided_full_flight_sequence(drone):
    # 0. Ground arming (wait_motors_armed) and explicit disarm() verification
    assert drone.arm(timeout_ack=3, timeout_arming=0) is True
    assert drone.wait_motors_armed(timeout=10) is True
    assert drone.motors_armed() is True
    assert drone.disarm(timeout_ack=3, timeout_disarming=10) is True
    assert drone.motors_disarmed() is True

    # 1. Arm and Takeoff to 10m
    assert drone.arm(timeout_ack=3, timeout_arming=10) is True
    assert drone.motors_armed() is True
    assert drone.motors_disarmed() is False

    assert drone.takeoff(altitude=10.0, precision=1.0, timeout_takeoff=35) is True
    assert abs(drone.position_gps().relative_alt - 10.0) < 1.5

    # 2. Vertical repositioning via takeoff() while the drone is already in the air (14m)
    assert drone.takeoff(altitude=14.0, precision=1.0, timeout_takeoff=25) is True
    assert abs(drone.position_gps().relative_alt - 14.0) < 1.5

    # 2b. Yaw orientation in place on ArduCopter via change_heading() (MAV_CMD_CONDITION_YAW)
    assert drone.change_heading(90.0, yaw_rate=60.0, timeout_ack=3) is True
    start_yaw = time.time()
    reached_90 = False
    while time.time() - start_yaw < 15.0:
        hdg = drone.heading()
        if not math.isnan(hdg) and min(abs(hdg - 90.0), 360.0 - abs(hdg - 90.0)) < 12.0:
            reached_90 = True
            break
        time.sleep(0.2)
    assert reached_90 is True, f"ArduCopter did not yaw toward 90 deg (heading={drone.heading()})"

    assert drone.change_heading(45.0, yaw_rate=60.0, direction=1, relative=True, timeout_ack=3) is True
    start_yaw = time.time()
    reached_135 = False
    while time.time() - start_yaw < 15.0:
        hdg = drone.heading()
        if not math.isnan(hdg) and min(abs(hdg - 135.0), 360.0 - abs(hdg - 135.0)) < 12.0:
            reached_135 = True
            break
        time.sleep(0.2)
    assert reached_135 is True, f"ArduCopter did not relative-yaw toward 135 deg (heading={drone.heading()})"

    # 3. Movement in NED local coordinates (+12m North, +8m East, -14m Down) with change_speed()
    assert drone.change_speed(speed=6.0) is True
    loc_start = drone.position_local()
    tx, ty, tz = loc_start.x + 12.0, loc_start.y + 8.0, -14.0
    assert drone.set_local_pos_target(x=tx, y=ty, z=tz, yaw=math.radians(45)) is True
    assert drone.wait_proximity_with_local_pos(x=tx, y=ty, z=tz, radius_acceptance=1.8, timeout=30) is True

    # 4. GPS movement via polar projection (20m bearing 135°)
    gps_now = drone.position_gps()
    target_gps = MAVLinCS.polar_to_geographic_point(
        lat_origine=gps_now.lat, lon_origine=gps_now.lon, distance_m=20.0, bearing=135.0
    )
    assert drone.set_gps_pos_target(
        latitude=target_gps.latitude,
        longitude=target_gps.longitude,
        relative_altitude=14.0,
        yaw=math.radians(135),
    ) is True
    assert drone.wait_proximity_with_gps_pos(
        lat=target_gps.latitude,
        lon=target_gps.longitude,
        relative_alt=14.0,
        radius_acceptance=1.8,
        timeout=30,
    ) is True

    # 5. Servo PWM, Gimbal commands, and Landing Target streaming
    assert drone.set_servo(servo_channel=9, pwm=1850) is True
    time.sleep(0.4)
    assert math.isclose(drone.servo_pwm(9), 1850, abs_tol=5)
    assert drone.set_servo(servo_channel=9, pwm=1150) is True

    home = drone.home_position()
    if not math.isnan(home.latitude_home):
        assert drone.set_gimbal_target(
            latitude=home.latitude_home,
            longitude=home.longitude_home,
            altitude=home.altitude_home,
        ) is True

    # Gimbal orientation / mode commands (returns bool depending on SITL mount config)
    assert isinstance(drone.set_gimbal_neutral(timeout_ack=1), bool)
    assert isinstance(drone.set_gimbal_angles(pitch=-45.0, yaw=0.0, timeout_ack=1), bool)
    assert isinstance(drone.set_gimbal_retract(timeout_ack=1), bool)

    # Stream a precision landing target offset in BODY_FRD frame and external VIO/odometry packets
    drone.send_landing_target(x=0.2, y=-0.1, z=14.0)
    assert drone.send_vision_position_estimate(x=0.0, y=0.0, z=-14.0, yaw=0.0) is True
    assert drone.send_odometry(x=0.0, y=0.0, z=-14.0, q=[1.0, 0.0, 0.0, 0.0], vx=0.0, vy=0.0, vz=0.0) is True

    # 6. Speed control (set_speed) for 6 seconds at 3.5 m/s
    target_speed = 3.5
    max_measured_speed = 0.0
    for i in range(30):
        angle = 2 * math.pi * (i / 30)
        vx = target_speed * math.cos(angle)
        vy = target_speed * math.sin(angle)
        assert drone.set_speed(vx=vx, vy=vy, vz=0.0, yaw=angle) is True
        time.sleep(0.2)
        spd = drone.speed_module()
        if not math.isnan(spd):
            max_measured_speed = max(max_measured_speed, spd)

    assert max_measured_speed > 2.0, f"The drone did not accelerate as expected (max={max_measured_speed} m/s)"
    assert drone.set_speed(vx=0.0, vy=0.0, vz=0.0) is True
    time.sleep(1.5)

    # 7. Test Return-To-Launch (RTL) transition, then Land and verify disarmament
    assert drone.return_to_launch(timeout_ack=3) is True
    assert drone.wait_mode_changed("RTL", timeout=5) is True
    assert drone.land(timeout_land=60) is True
    assert drone.motors_disarmed() is True
