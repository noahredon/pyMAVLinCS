# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

import time
import math
from pymavlink import mavutil

from pyMAVLinCS import mavtypes
from pyMAVLinCS._system import _System


class _FlightControl(_System):
    """Flight control, navigation, VTOL transitions, HOME/EKF origin, gimbal, servo, parachute, and landing gear."""

    def set_servo(self,
            servo_channel: int,
            pwm: int,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Sets the PWM output of a servo channel using ``MAV_CMD_DO_SET_SERVO``.

        Args:
            servo_channel (int): Servo channel number.
            pwm (int): PWM value in microseconds: ``0`` to disable the PWM signal, or a value in ``[500, 2500]``. Standard RC servos typically operate in ``1000``-``2000`` us (``1500`` us neutral), while extended-range servos (e.g., 180 deg / payload releases) may use ``500``-``2500`` us.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): ``COMMAND_ACK`` wait timeout in seconds. Default: ``2``.

        Returns:
            bool: ``True`` if the command was accepted by the flight controller, ``False`` otherwise.

        Note:
            - Standard RC servos default to ``1000``-``2000`` us (ArduPilot defaults: ``SERVOn_MIN=1100``,
              ``SERVOn_TRIM=1500``, ``SERVOn_MAX=1900``); ``500``-``2500`` us is accepted for extended-range
              actuators and ``0`` turns off the PWM output.
            - On **ArduPilot**, ``MAV_CMD_DO_SET_SERVO`` only controls channels whose ``SERVOn_FUNCTION`` is
              ``0`` (Disabled), ``1`` (RCPassThru), or another compatible auxiliary function.
            - On **PX4**, ``MAV_CMD_DO_SET_SERVO`` is not supported; use ``set_actuator()`` instead.
        """
        self.logger.debug("Setting servo..")
        timeout_ack = kwargs.get('timeout_ack', 2)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to set servo")
            return False
        if not self.allow_actions:
            self.logger.warning("Actions not allowed: Impossible to set servo")
            return False
        if isinstance(pwm, bool) or not isinstance(pwm, (int, float)) or not math.isfinite(pwm) or (pwm != 0 and (pwm < 500 or pwm > 2500)):
            self.logger.critical("PWM: %s must be 0 or between 500 and 2500", pwm)
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system
        if self.autopilot_int(source_system=target_system) == mavutil.mavlink.MAV_AUTOPILOT_PX4:
            self.logger.warning(
                "PX4 does not support MAV_CMD_DO_SET_SERVO; use set_actuator() (MAV_CMD_DO_SET_ACTUATOR) instead"
            )
        self.master.mav.command_long_send(
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_CMD_DO_SET_SERVO, # Command to control a servo
            0, # confirmation
            servo_channel, # param1 (Instance)
            pwm, # param2 (PWM)
            0,0,0,0,0 # param3-7 (unused)
        )
        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted:
            self.logger.info("Servo set")
        elif accepted is None: # End of mission or Timeout
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Servo setting timed out")
        else: # Refused
            self.logger.error("Servo setting failed")
        return bool(accepted)

    def set_actuator(self,
            actuator_index: int,
            value: float,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Sets an auxiliary actuator output using ``MAV_CMD_DO_SET_ACTUATOR`` (PX4 / MAVLink common).

        Targets PX4 logical actuator channels (``actuator_index`` in ``1``..``6``),
        leaving the other 5 channels unchanged (sent as ``NaN``).

        Args:
            actuator_index (int): Actuator set channel index in ``[1, 6]``.
            value (float): Normalized actuator output in ``[-1.0, 1.0]``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): ``COMMAND_ACK`` wait timeout in seconds. Default: ``2``.

        Returns:
            bool: ``True`` if the command was accepted by the flight controller, ``False`` otherwise.

        Note:
            - On **PX4**, assign the desired physical output (PWM, DShot, CAN) to
              ``Peripheral_via_Actuator_Set1..6`` in QGroundControl / output configuration parameters.
            - On **ArduPilot**, use ``set_servo()`` (``MAV_CMD_DO_SET_SERVO``) for PWM outputs.
        """
        self.logger.debug("Setting actuator %s to %s..", actuator_index, value)
        timeout_ack = kwargs.get('timeout_ack', 2)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to set actuator")
            return False
        if not self.allow_actions:
            self.logger.warning("Actions not allowed: Impossible to set actuator")
            return False
        if isinstance(actuator_index, bool) or not isinstance(actuator_index, int) or not (1 <= actuator_index <= 6):
            self.logger.error("Invalid actuator_index: %s (must be an int in [1, 6])", actuator_index)
            return False
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not (-1.0 <= value <= 1.0):
            self.logger.error("Invalid actuator value: %s (must be a finite number in [-1.0, 1.0])", value)
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        params = [math.nan] * 6
        params[actuator_index - 1] = float(value)
        self.master.mav.command_long_send(
            target_system,
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
            mavutil.mavlink.MAV_CMD_DO_SET_ACTUATOR,
            0,  # confirmation
            params[0], params[1], params[2], params[3], params[4], params[5],
            0.0,  # param7: actuator group index (0 = primary set 1..6)
        )
        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_DO_SET_ACTUATOR,
            source_system=target_system,
            timeout=timeout_ack,
        )
        if accepted:
            self.logger.info("Actuator %s set to %s", actuator_index, value)
        elif accepted is None:
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Actuator setting timed out")
        else:
            self.logger.error("Actuator setting failed")
        return bool(accepted)

    def release_parachute(self,
            action: int = mavutil.mavlink.PARACHUTE_RELEASE,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Controls or releases the vehicle's parachute.

        Args:
            action (int): ``PARACHUTE_ACTION``:

                - ``PARACHUTE_DISABLE``: Disable automatic parachute release.
                - ``PARACHUTE_ENABLE``: Enable automatic parachute release.
                - ``PARACHUTE_RELEASE``: Immediately release the parachute (default).
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **target_component (int): Target MAVLink component ID. Defaults to ``MAV_COMP_ID_AUTOPILOT1`` (pass ``MAV_COMP_ID_PARACHUTE`` to address an external MAVLink parachute controller).
            **timeout_ack (float|None): ``COMMAND_ACK`` waiting timeout in seconds. ``0`` skips waiting (returns ``False``). ``None`` means no timeout. Default: ``2``.

        Returns:
            bool: ``True`` if the command was accepted by the flight controller, ``False`` otherwise.

        Note:
            - Supported on **ArduPilot** (requires firmware built with ``HAL_PARACHUTE_ENABLED``).
            - On ArduPlane, ``PARACHUTE_RELEASE`` is rejected (returns ``False``) if the parachute is disabled (``CHUTE_ENABLED = 0``), already released, or below ``CHUTE_ALT_MIN`` once airborne.
            - On ArduPilot, releasing the parachute also automatically deploys the landing gear if ``AP_LANDINGGEAR_ENABLED``.
            - **Not natively supported on PX4 Autopilot**: PX4's Commander returns ``MAV_RESULT_UNSUPPORTED`` for incoming
              ``MAV_CMD_DO_PARACHUTE`` commands (PX4 only triggers parachutes via ``MAV_CMD_DO_FLIGHTTERMINATION``).
              Pass ``target_component=mavutil.mavlink.MAV_COMP_ID_PARACHUTE`` to address an external MAVLink parachute module directly.
        """
        self.logger.info("Sending DO_PARACHUTE (action=%s)..", action)
        timeout_ack = kwargs.get('timeout_ack', 2)
        target_component = kwargs.get('target_component', mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to send parachute command")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to send parachute command")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        valid_actions = (
            mavutil.mavlink.PARACHUTE_DISABLE,
            mavutil.mavlink.PARACHUTE_ENABLE,
            mavutil.mavlink.PARACHUTE_RELEASE,
        )
        if isinstance(action, bool) or not isinstance(action, int) or action not in valid_actions:
            self.logger.error(
                "Invalid parachute action: %s (must be PARACHUTE_DISABLE/0, PARACHUTE_ENABLE/1, or PARACHUTE_RELEASE/2)",
                action,
            )
            return False
        if isinstance(target_component, bool) or not isinstance(target_component, int) or not (0 <= target_component <= 255):
            self.logger.error("Invalid target_component: %s (must be an int in [0, 255])", target_component)
            return False

        if target_system is None:
            target_system = self.master.target_system

        if (
            target_component == mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
            and self.autopilot_int(source_system=target_system) == mavutil.mavlink.MAV_AUTOPILOT_PX4
        ):
            self.logger.warning(
                "PX4 autopilot does not accept incoming MAV_CMD_DO_PARACHUTE (returns UNSUPPORTED); "
                "use MAV_CMD_DO_FLIGHTTERMINATION or pass target_component=MAV_COMP_ID_PARACHUTE for an external parachute module"
            )

        self.master.mav.command_long_send(
            target_system, # target_system
            target_component, # target_component
            mavutil.mavlink.MAV_CMD_DO_PARACHUTE, # command
            0, # confirmation
            float(action), # param1 (PARACHUTE_ACTION)
            0,0,0,0,0,0 # param2-7 (unused)
        )

        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_DO_PARACHUTE,
            source_system=target_system,
            timeout=timeout_ack,
            source_component=target_component,
        )
        if accepted:
            self.logger.info("Parachute command accepted (action=%s)", action)
        elif accepted is None: # End of mission or Timeout
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Parachute command timed out")
        else: # Refused
            self.logger.error("Parachute command failed or refused (action=%s)", action)
        return bool(accepted)

    def set_landing_gear(self,
            deploy: bool,
            landing_gear_id: int = -1,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Deploys or retracts the vehicle's landing gear using ``MAV_CMD_AIRFRAME_CONFIGURATION``.

        Args:
            deploy (bool): Target landing gear state: ``True`` to deploy (down), ``False`` to retract (up).
            landing_gear_id (int): Landing gear instance ID (``-1`` for all landing gear, ``>= 0`` for a specific gear). Default: ``-1``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): ``COMMAND_ACK`` waiting timeout in seconds. ``0`` skips waiting (returns ``False``). ``None`` means no timeout. Default: ``2``.

        Returns:
            bool: ``True`` if the command was accepted by the flight controller, ``False`` otherwise.

        Note:
            - Supported across **ArduPilot** vehicles when compiled with ``AP_LANDINGGEAR_ENABLED``.
            - Physical servo actuation on ArduPilot requires ``LGR_ENABLE = 1`` and a servo channel assigned to landing gear control (``SERVOn_FUNCTION = 29``).
            - **Not supported on PX4**: PX4 returns ``MAV_RESULT_UNSUPPORTED`` for ``MAV_CMD_AIRFRAME_CONFIGURATION``
              (landing gear on PX4 is managed automatically by ``FlightModeManager`` or via RC switch).
        """
        self.logger.info("Setting landing gear (deploy=%s, id=%s)..", deploy, landing_gear_id)
        timeout_ack = kwargs.get('timeout_ack', 2)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to set landing gear")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to set landing gear")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False
        if not isinstance(deploy, bool):
            self.logger.error("Invalid deploy value: %s (must be a bool: True=deploy, False=retract)", deploy)
            return False
        if isinstance(landing_gear_id, bool) or not isinstance(landing_gear_id, int) or landing_gear_id < -1:
            self.logger.error("Invalid landing_gear_id: %s (must be an int >= -1)", landing_gear_id)
            return False

        if target_system is None:
            target_system = self.master.target_system

        if self.autopilot_int(source_system=target_system) == mavutil.mavlink.MAV_AUTOPILOT_PX4:
            self.logger.warning(
                "PX4 does not support MAV_CMD_AIRFRAME_CONFIGURATION for landing gear control (returns UNSUPPORTED); "
                "landing gear on PX4 is managed by FlightModeManager / RC"
            )

        # MAV_CMD_AIRFRAME_CONFIGURATION param2: 0 = Down/Deploy, 1 = Up/Retract
        gear_position = 0.0 if deploy else 1.0

        self.master.mav.command_long_send(
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_CMD_AIRFRAME_CONFIGURATION, # command
            0, # confirmation
            float(landing_gear_id), # param1 (Landing gear ID: -1 for all)
            gear_position, # param2 (Landing gear position: 0=Deploy/Down, 1=Retract/Up)
            0,0,0,0,0 # param3-7 (reserved)
        )

        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_AIRFRAME_CONFIGURATION,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted:
            self.logger.info("Landing gear command accepted (deploy=%s)", deploy)
        elif accepted is None: # End of mission or Timeout
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Landing gear command timed out")
        else: # Refused
            self.logger.error("Landing gear command failed or refused (deploy=%s)", deploy)
        return bool(accepted)

    def configure_gimbal_control(self,
            primary: bool = True,
            gimbal_device_id: int = 0,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Acquires or releases primary gimbal manager control via ``MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE``.

        Required on **PX4** (``InputMavlinkGimbalV2``) before sending ``DO_GIMBAL_MANAGER_PITCHYAW`` or
        ``GIMBAL_MANAGER_SET_ATTITUDE`` (otherwise PX4 returns ``MAV_RESULT_DENIED`` or ignores attitude
        setpoints). Also useful after ``set_gimbal_target()``, which returns primary control to PX4's autopilot.

        Args:
            primary (bool): If ``True``, assigns this GCS/companion ``(source_system, source_component)`` as the
                primary gimbal controller. If ``False``, releases primary control (``sysid = -3, compid = -3``).
                Default: ``True``.
            gimbal_device_id (int): Target gimbal device ID (``0`` = primary/all). Default: ``0``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): ``COMMAND_ACK`` wait timeout in seconds. Default: ``3``.

        Returns:
            bool: ``True`` if ``COMMAND_ACK`` was accepted, ``False`` otherwise.
        """
        self.logger.debug("Configuring gimbal control (primary=%s, device=%s)..", primary, gimbal_device_id)
        timeout_ack = kwargs.get('timeout_ack', 3)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to configure gimbal control")
            return False
        if not self.allow_actions:
            self.logger.warning("Actions not allowed: Impossible to configure gimbal control")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        sysid_primary = float(self.master.source_system) if primary else -3.0
        compid_primary = float(self.master.source_component) if primary else -3.0

        self.master.mav.command_long_send(
            target_system,
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
            mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE,
            0,  # confirmation
            sysid_primary,   # param1: primary sysid (-3 = release)
            compid_primary,  # param2: primary compid (-3 = release)
            -1.0,            # param3: secondary sysid (-1 = unchanged)
            -1.0,            # param4: secondary compid (-1 = unchanged)
            0.0,             # param5: unused
            0.0,             # param6: unused
            float(int(gimbal_device_id)),  # param7: gimbal device ID
        )
        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE,
            source_system=target_system,
            timeout=timeout_ack,
        )
        key = (target_system, int(gimbal_device_id))
        if accepted:
            with self._link_lock:
                if primary:
                    self._px4_gimbal_configured.add(key)
                else:
                    self._px4_gimbal_configured.discard(key)
            self.logger.info("Gimbal control configured (primary=%s)", primary)
        elif accepted is None:
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Gimbal control configuration timed out")
        else:
            self.logger.error("Gimbal control configuration failed")
        return bool(accepted)

    def _send_gimbal_pitchyaw_with_px4_configure(
        self,
        target_system: int,
        pitch: float,
        yaw: float,
        pitch_rate: float,
        yaw_rate: float,
        flags: int,
        gimbal_device_id: int,
        timeout_ack: float|None,
        is_px4: bool,
    ) -> bool|None:
        """Sends ``DO_GIMBAL_MANAGER_PITCHYAW``; on PX4, auto-acquires primary control once on ``DENIED``."""
        def _send_once():
            self.master.mav.command_long_send(
                target_system,
                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
                mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
                0,
                float(pitch),
                float(yaw),
                float(pitch_rate),
                float(yaw_rate),
                flags,
                0,
                int(gimbal_device_id),
            )
            return self.wait_command_ack(
                command=mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
                source_system=target_system,
                timeout=timeout_ack,
            )

        accepted = _send_once()
        if accepted is False and is_px4:
            self.logger.info("PX4 denied DO_GIMBAL_MANAGER_PITCHYAW; acquiring primary gimbal control and retrying..")
            if self.configure_gimbal_control(
                primary=True,
                gimbal_device_id=gimbal_device_id,
                target_system=target_system,
                timeout_ack=timeout_ack,
            ):
                accepted = _send_once()
        return accepted

    def set_gimbal_target(self,
            latitude: float,
            longitude: float,
            altitude: float,
            gimbal_device_id: int = 0,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Commands the gimbal to track a target GPS position (ROI) using ``MAV_CMD_DO_SET_ROI_LOCATION``.

        Args:
            latitude (float): Target latitude in degrees.
            longitude (float): Target longitude in degrees.
            altitude (float): Target absolute altitude (MSL) in meters.
            gimbal_device_id (int): Component ID of the gimbal device to address (or ``1``-``6`` for a non-MAVLink gimbal; ``0`` for primary/all). Default: ``0``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float): ``COMMAND_ACK`` wait timeout in seconds. Default: ``3``.

        Returns:
            bool: ``True`` if the command was accepted, ``False`` otherwise.

        Note:
            On **ArduPilot**, ``MAV_CMD_DO_SET_ROI_LOCATION`` ignores ``gimbal_device_id`` (``param1``) and
            always applies the ROI to the primary mount.
        """
        self.logger.debug("Setting Gimbal Target..")
        timeout_ack = kwargs.get('timeout_ack', 3)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to set Gimbal target")
            return False
        if not self.allow_actions:
            self.logger.warning("Actions not allowed: Impossible to set Gimbal target")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False
        if not (math.isfinite(latitude) and math.isfinite(longitude) and math.isfinite(altitude)):
            self.logger.error("Invalid non-finite coordinates for Gimbal target!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        self.master.mav.command_int_send(
            target_system,
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_CMD_DO_SET_ROI_LOCATION,
            0, # current
            0, # autocontinue
            gimbal_device_id, # param1 (Gimbal device ID)
            0,0,0, # param2-4 (unused)
            int(round(latitude * 1e7)),
            int(round(longitude * 1e7)),
            float(altitude)
        )
        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_DO_SET_ROI_LOCATION,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted:
            # On PX4, DO_SET_ROI_LOCATION transfers primary gimbal control back to the autopilot
            with self._link_lock:
                self._px4_gimbal_configured.discard((target_system, int(gimbal_device_id)))
                self._px4_gimbal_configured.discard((target_system, 0))
            self.logger.info("Gimbal Target set")
        elif accepted is None: # End of mission or Timeout
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Gimbal Target setting timed out")
        else: # Refused
            self.logger.error("Gimbal Target setting failed")
        return bool(accepted)

    def set_gimbal_angles(self,
            pitch: float = math.nan,
            yaw: float = math.nan,
            pitch_rate: float = 0.0,
            yaw_rate: float = 0.0,
            lock_pitch: bool = True,
            lock_yaw: bool = True,
            yaw_in_earth_frame: bool = True,
            gimbal_device_id: int = 0,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Orients the gimbal using ``MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW`` (angles or angular rates).

        Args:
            pitch (float): Target pitch angle in degrees (``NaN`` for rate-only control). Default: ``NaN``.
            yaw (float): Target yaw angle in degrees (``NaN`` for rate-only control). Default: ``NaN``.
            pitch_rate (float): Pitch angular rate in deg/s (used when ``pitch`` and ``yaw`` are ``NaN`` on ArduPilot). Default: ``0.0``.
            yaw_rate (float): Yaw angular rate in deg/s (used when ``pitch`` and ``yaw`` are ``NaN`` on ArduPilot). Default: ``0.0``.
            lock_pitch (bool): If ``True``, locks pitch relative to the horizon. Default: ``True``.
            lock_yaw (bool): If ``True``, locks yaw relative to North (Earth frame). Default: ``True``.
            yaw_in_earth_frame (bool): If ``True``, interprets ``yaw`` in Earth frame; otherwise vehicle frame. Default: ``True``.
            gimbal_device_id (int): Target gimbal instance (``0`` = primary, ``1`` = ``MNT1``, ``2`` = ``MNT2``). Default: ``0``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float): Maximum wait time for ``COMMAND_ACK`` in seconds. Default: ``3``.

        Returns:
            bool: ``True`` if ``COMMAND_ACK`` was accepted, ``False`` otherwise.

        Note:
            - **ArduPilot specifics**:

                - Works across all ``MNT1_TYPE`` backends (servo, MAVLink, Siyi, Gremsy, etc.).
                - Angle control and rate control are mutually exclusive: when both ``pitch`` and ``yaw`` are finite,
                  ``pitch_rate`` and ``yaw_rate`` are ignored. For rate control, pass ``pitch=math.nan, yaw=math.nan``
                  (passing only one ``NaN`` returns ``MAV_RESULT_FAILED``).
                - ArduPilot ignores ``YAW_IN_EARTH_FRAME`` / ``YAW_IN_VEHICLE_FRAME`` and decides Earth vs vehicle
                  frame solely from ``GIMBAL_MANAGER_FLAGS_YAW_LOCK``. On ArduPilot, ``YAW_LOCK`` is therefore set
                  only when both ``lock_yaw`` and ``yaw_in_earth_frame`` are ``True``.
            - **PX4 specifics**:

                - PX4 requires primary gimbal control (``MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE``) before accepting
                  ``DO_GIMBAL_MANAGER_PITCHYAW`` or ``GIMBAL_MANAGER_SET_ATTITUDE`` (and reclaims control after
                  ``set_gimbal_target()``). ``pyMAVLinCS`` automatically acquires primary control on PX4 when
                  needed (or you can call ``configure_gimbal_control()`` explicitly).
                - For pure rate control (``pitch=NaN, yaw=NaN``), PX4's ``DO_GIMBAL_MANAGER_PITCHYAW`` replaces
                  ``NaN`` angles with ``0°``; ``pyMAVLinCS`` therefore sends ``GIMBAL_MANAGER_SET_ATTITUDE`` with
                  ``q=[NaN, NaN, NaN, NaN]`` and angular rates in rad/s on PX4.
                - Like ArduPilot, PX4 ignores ``YAW_IN_EARTH_FRAME`` / ``YAW_IN_VEHICLE_FRAME`` and selects Earth vs
                  vehicle yaw frame solely via ``GIMBAL_MANAGER_FLAGS_YAW_LOCK``. On PX4, ``YAW_LOCK`` is therefore
                  set only when both ``lock_yaw`` and ``yaw_in_earth_frame`` are ``True``.
        """
        self.logger.debug("Setting Gimbal Angles..")
        timeout_ack = kwargs.get('timeout_ack', 3)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to set Gimbal angles")
            return False
        if not self.allow_actions:
            self.logger.warning("Actions not allowed: Impossible to set Gimbal angles")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        autopilot = self.autopilot_int(source_system=target_system)
        is_ardupilot = (autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        is_px4 = (autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4)

        # Construct bitmask flags
        flags = mavutil.mavlink.GIMBAL_MANAGER_FLAGS_ROLL_LOCK
        if lock_pitch:
            flags |= mavutil.mavlink.GIMBAL_MANAGER_FLAGS_PITCH_LOCK

        if is_ardupilot or is_px4:
            if lock_yaw != yaw_in_earth_frame:
                self.logger.warning(
                    "%s uses YAW_LOCK alone for Earth vs vehicle yaw frame (got lock_yaw=%s, yaw_in_earth_frame=%s); "
                    "using vehicle frame (YAW_LOCK=0)",
                    "ArduPilot" if is_ardupilot else "PX4",
                    lock_yaw,
                    yaw_in_earth_frame,
                )
            effective_yaw_lock = bool(lock_yaw and yaw_in_earth_frame)
        else:
            effective_yaw_lock = bool(lock_yaw)

        if effective_yaw_lock:
            flags |= mavutil.mavlink.GIMBAL_MANAGER_FLAGS_YAW_LOCK
        if yaw_in_earth_frame:
            flags |= mavutil.mavlink.GIMBAL_MANAGER_FLAGS_YAW_IN_EARTH_FRAME
        else:
            flags |= mavutil.mavlink.GIMBAL_MANAGER_FLAGS_YAW_IN_VEHICLE_FRAME

        # PX4 rate-only control: DO_GIMBAL_MANAGER_PITCHYAW replaces NaN angles with 0 deg; use GIMBAL_MANAGER_SET_ATTITUDE
        if is_px4 and math.isnan(pitch) and math.isnan(yaw):
            key = (target_system, int(gimbal_device_id))
            with self._link_lock:
                has_control = key in self._px4_gimbal_configured
            if not has_control:
                if not self.configure_gimbal_control(
                    primary=True,
                    gimbal_device_id=gimbal_device_id,
                    target_system=target_system,
                    timeout_ack=timeout_ack,
                ):
                    return False
            self.master.mav.gimbal_manager_set_attitude_send(
                target_system,
                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
                flags,
                int(gimbal_device_id),
                [math.nan, math.nan, math.nan, math.nan],
                math.nan,
                math.radians(float(pitch_rate)),
                math.radians(float(yaw_rate)),
            )
            self.logger.info("Gimbal angular rates set via GIMBAL_MANAGER_SET_ATTITUDE")
            return True

        accepted = self._send_gimbal_pitchyaw_with_px4_configure(
            target_system=target_system,
            pitch=pitch,
            yaw=yaw,
            pitch_rate=pitch_rate,
            yaw_rate=yaw_rate,
            flags=flags,
            gimbal_device_id=gimbal_device_id,
            timeout_ack=timeout_ack,
            is_px4=is_px4,
        )
        if accepted:
            self.logger.info("Gimbal Angles set")
        elif accepted is None: # End of mission or Timeout
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Gimbal Angles setting timed out")
        else: # Refused
            self.logger.error("Gimbal Angles setting failed")
        return bool(accepted)

    def set_gimbal_retract(self,
            gimbal_device_id: int = 0,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Sets the gimbal to retract position (no stabilization).

        Args:
            gimbal_device_id (int): Target gimbal instance (``0`` = primary, ``1`` = ``MNT1``, ``2`` = ``MNT2``). Default: ``0``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float): Maximum wait time for ``COMMAND_ACK`` in seconds. Default: ``3``.

        Returns:
            bool: ``True`` if ``COMMAND_ACK`` was accepted, ``False`` otherwise.

        Note:
            - **PX4 specifics**: PX4's built-in gimbal module does not implement ``GIMBAL_MANAGER_FLAGS_RETRACT``
              (it is a no-op even when acknowledged as ``ACCEPTED``). Use :meth:`set_gimbal_neutral` instead on PX4.
        """
        self.logger.debug("Setting Gimbal Retract..")
        timeout_ack = kwargs.get('timeout_ack', 3)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to set Gimbal Retract")
            return False
        if not self.allow_actions:
            self.logger.warning("Actions not allowed: Impossible to set Gimbal Retract")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        if self.autopilot_int(source_system=target_system) == mavutil.mavlink.MAV_AUTOPILOT_PX4:
            self.logger.warning(
                "PX4 gimbal module does not implement GIMBAL_MANAGER_FLAGS_RETRACT "
                "(command may be acknowledged without moving the gimbal); use set_gimbal_neutral() instead"
            )

        self.master.mav.command_long_send(
            target_system,
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
            mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
            0, 0, 0, 0, 0,
            mavutil.mavlink.GIMBAL_MANAGER_FLAGS_RETRACT, 0, int(gimbal_device_id)
        )
        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted:
            self.logger.info("Gimbal Retract set")
        elif accepted is None: # End of mission or Timeout
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Gimbal Retract setting timed out")
        else: # Refused
            self.logger.error("Gimbal Retract setting failed")
        return bool(accepted)

    def set_gimbal_neutral(self,
            gimbal_device_id: int = 0,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Sets the gimbal to neutral position (``roll = pitch = yaw = 0``).

        Args:
            gimbal_device_id (int): Target gimbal instance (``0`` = primary, ``1`` = ``MNT1``, ``2`` = ``MNT2``). Default: ``0``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float): Maximum wait time for ``COMMAND_ACK`` in seconds. Default: ``3``.

        Returns:
            bool: ``True`` if ``COMMAND_ACK`` was accepted, ``False`` otherwise.
        """
        self.logger.debug("Setting Gimbal Neutral..")
        timeout_ack = kwargs.get('timeout_ack', 3)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to set Gimbal Neutral")
            return False
        if not self.allow_actions:
            self.logger.warning("Actions not allowed: Impossible to set Gimbal Neutral")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        is_px4 = (self.autopilot_int(source_system=target_system) == mavutil.mavlink.MAV_AUTOPILOT_PX4)
        accepted = self._send_gimbal_pitchyaw_with_px4_configure(
            target_system=target_system,
            pitch=0.0,
            yaw=0.0,
            pitch_rate=0.0,
            yaw_rate=0.0,
            flags=mavutil.mavlink.GIMBAL_MANAGER_FLAGS_NEUTRAL,
            gimbal_device_id=gimbal_device_id,
            timeout_ack=timeout_ack,
            is_px4=is_px4,
        )
        if accepted:
            self.logger.info("Gimbal Neutral set")
        elif accepted is None: # End of mission or Timeout
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Gimbal Neutral setting timed out")
        else: # Refused
            self.logger.error("Gimbal Neutral setting failed")
        return bool(accepted)

    def request_home_position(self,
            target_system: int|None = None,
            **kwargs
        ) -> mavtypes.HomePosition:
        """Requests and waits to receive the vehicle's ``HOME_POSITION``.

        Args:
            target_system (int|None): Target MAVLink system ID for the request. Defaults to the master's ID.
            **timeout_ack (float|None): ``COMMAND_ACK`` wait timeout in seconds. ``0`` skips waiting (returns ``(NaN, NaN, NaN)``). ``None`` means no timeout. Default: ``2``.
            **timeout_home_reception (float|None): Timeout in seconds for receiving ``HOME_POSITION`` after ACK. ``0`` skips waiting (returns ``(NaN, NaN, NaN)``). ``None`` means no timeout. Default: ``2``.

        Returns:
            mavtypes.HomePosition:
                - latitude_home (float): HOME latitude in degrees.
                - longitude_home (float): HOME longitude in degrees.
                - altitude_home (float): HOME altitude (MSL) in meters.

        Note:
            - All returned values are ``NaN`` if no ``HOME_POSITION`` has been received.
            - Freshness is measured from before sending ``MAV_CMD_REQUEST_MESSAGE`` so ``HOME_POSITION`` packets
              that ArduPilot transmits immediately prior to ``COMMAND_ACK`` are not missed on higher-latency links.
        """
        self.logger.info("Requesting HOME..")
        timeout_ack = kwargs.get('timeout_ack', 2)
        timeout_home_reception = kwargs.get('timeout_home_reception', 2)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to request HOME")
            return mavtypes.HomePosition(latitude_home=math.nan, longitude_home=math.nan, altitude_home=math.nan)
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return mavtypes.HomePosition(latitude_home=math.nan, longitude_home=math.nan, altitude_home=math.nan)

        if target_system is None:
            target_system = self.master.target_system

        t_mono_before = time.monotonic()
        t_wall_before = time.time()
        self.master.mav.command_long_send(
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, # Command to request a message
            0, # confirmation
            mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION, # param1 (Message ID)
            0,0,0,0,0,0 # param2-7 (unused)
        )
        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted is None:
            self.logger.critical("Unable to obtain HOME: ACK timeout")
            return mavtypes.HomePosition(latitude_home=math.nan, longitude_home=math.nan, altitude_home=math.nan)
        elif not accepted:
            self.logger.error("Unable to obtain HOME: refused")
            return mavtypes.HomePosition(latitude_home=math.nan, longitude_home=math.nan, altitude_home=math.nan)

        home = self.wait_for_home(
            source_system=target_system,
            timeout=timeout_home_reception,
            _min_mono_ts=t_mono_before,
            _min_wall_ts=t_wall_before,
        )
        if math.isnan(home.latitude_home) or math.isnan(home.longitude_home) or math.isnan(home.altitude_home):
            self.logger.critical("Unable to receive HOME")
        return home

    def set_home(self,
            latitude: float,
            longitude: float,
            altitude: float,
            roll: float|None = None,
            pitch: float|None = None,
            yaw: float|None = None,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Sets the vehicle's HOME position using ``MAV_CMD_DO_SET_HOME``.

        Args:
            latitude (float): HOME latitude in degrees.
            longitude (float): HOME longitude in degrees.
            altitude (float): HOME altitude (MSL) in meters.
            roll (float|None): Surface roll in degrees (``[-180, +180]``). ``None`` sends ``NaN``.
            pitch (float|None): Surface pitch in degrees (``[-90, +90]``). ``None`` sends ``NaN``.
            yaw (float|None): Yaw in degrees (``[-180, +180]``). ``None`` sends ``NaN``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): ``COMMAND_ACK`` waiting timeout in seconds. ``0`` skips waiting (returns ``False``). ``None`` means no timeout. Default: ``2``.

        Returns:
            bool: ``True`` if the command was accepted by the flight controller, ``False`` otherwise.

        Note:
            - ``latitude``, ``longitude``, and ``altitude`` must all be finite numbers; use ``set_home_current_pos()``
              to set HOME to the vehicle's current position.
            - On **ArduPilot**, ``roll``, ``pitch``, and ``yaw`` are ignored, setting HOME locks it against automatic
              overwrite on arming, and passing ``(latitude=0, longitude=0)`` is interpreted as "use current location".
        """
        self.logger.debug('Setting HOME..')
        timeout_ack = kwargs.get('timeout_ack', 2)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to set HOME")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Impossible to set HOME")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        for label, val in (("latitude", latitude), ("longitude", longitude), ("altitude", altitude)):
            if val is None or isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
                self.logger.error(
                    "Invalid or missing %s for set_home: %s (must be a finite number; use set_home_current_pos() for current location)",
                    label,
                    val,
                )
                return False

        if target_system is None:
            target_system = self.master.target_system

        lat_int = int(round(latitude * 1e7))
        lon_int = int(round(longitude * 1e7))
        alt_float = float(altitude)

        if roll is None:
            roll = math.nan
        elif roll == 0:
            roll = 0.01
        if pitch is None:
            pitch = math.nan
        elif pitch == 0:
            pitch = 0.01
        if yaw is None:
            yaw = math.nan

        self.master.mav.command_int_send(
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_FRAME_GLOBAL, # frame
            mavutil.mavlink.MAV_CMD_DO_SET_HOME, # command
            0, # current (unused)
            0, # autocontinue (unused)
            0, # param1 (Use Current)
            roll, # param2 (Roll)
            pitch, # param3 (Pitch)
            yaw, # param4 (Yaw)
            lat_int, # x
            lon_int, # y
            alt_float # z
        )

        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_DO_SET_HOME,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted:
            self.logger.info("HOME set")
        elif accepted is None:
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Set HOME timed out")
        else:
            self.logger.error("Set HOME failed or denied")
        return bool(accepted)

    def set_home_current_pos(self,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Sets the HOME position to the vehicle's current location using ``MAV_CMD_DO_SET_HOME``.

        Args:
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): ``COMMAND_ACK`` waiting timeout in seconds. ``0`` skips waiting (returns ``False``). ``None`` means no timeout. Default: ``2``.

        Returns:
            bool: ``True`` if the command was accepted by the flight controller, ``False`` otherwise.

        Note:
            On **ArduPilot**, this locks the HOME location against automatic overwrite on arming and requires a valid
            EKF/GPS position (returns ``False`` if unavailable).
        """
        self.logger.debug('Setting HOME..')
        timeout_ack = kwargs.get('timeout_ack', 2)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to set HOME")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Impossible to set HOME")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        self.master.mav.command_int_send(
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_FRAME_GLOBAL, # frame
            mavutil.mavlink.MAV_CMD_DO_SET_HOME, # command
            0, # current (unused)
            0, # autocontinue (unused)
            1, # param1 (Use Current)
            0, # param2 (Roll)
            0, # param3 (Pitch)
            0, # param4 (Yaw)
            0, # x
            0, # y
            0 # z
        )

        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_DO_SET_HOME,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted:
            self.logger.info("HOME set")
        elif accepted is None:
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Set HOME timed out")
        else:
            self.logger.error("Set HOME failed or denied")
        return bool(accepted)

    def set_ekf_origin(self,
            latitude: float,
            longitude: float,
            altitude: float,
            target_system: int|None = None
        ) -> bool:
        """Sets the vehicle's EKF origin via ``SET_GPS_GLOBAL_ORIGIN``.

        Args:
            latitude (float): EKF origin latitude in degrees.
            longitude (float): EKF origin longitude in degrees.
            altitude (float): EKF origin altitude (MSL) in meters.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.

        Returns:
            bool: ``True`` if the message was sent, ``False`` otherwise.

        Note:
            - Requires finite coordinates within ``[-90, 90]`` deg latitude and ``[-180, 180]`` deg longitude.
            - On **ArduPilot**, ``SET_GPS_GLOBAL_ORIGIN`` is accepted once per boot (before the EKF locks its
              origin from GPS).
        """
        self.logger.debug('Setting EKF origin..')
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to set EKF origin")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Impossible to set EKF origin")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False
        for label, val in (("latitude", latitude), ("longitude", longitude), ("altitude", altitude)):
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
                self.logger.error("Invalid %s for set_ekf_origin(): %s", label, val)
                return False
        if not (-90.0 <= latitude <= 90.0) or not (-180.0 <= longitude <= 180.0):
            self.logger.error("Out-of-range EKF origin coordinates: lat=%s, lon=%s", latitude, longitude)
            return False

        if target_system is None:
            target_system = self.master.target_system

        lat_int = int(round(latitude * 1e7))
        lon_int = int(round(longitude * 1e7))
        alt_mm = int(round(altitude * 1e3))

        self.master.mav.set_gps_global_origin_send(
            target_system, # target_system
            lat_int, # latitude
            lon_int, # longitude
            alt_mm, # altitude
            self.time_usec # time_usec
        )

        self.logger.debug('EKF origin set')
        return True

    def arm(self,
            force: bool = False,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Arms the vehicle using ``MAV_CMD_COMPONENT_ARM_DISARM``.

        Args:
            force (bool): If ``True``, bypasses pre-arm safety checks (force arm). Default: ``False``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): ``COMMAND_ACK`` wait timeout in seconds. ``0`` skips waiting (returns ``False``). ``None`` means no timeout. Default: ``2``.
            **timeout_arming (float|None): Arming wait timeout in seconds. ``0`` skips waiting after ACK (returns the ACK result as ``bool``). ``None`` means no timeout. Default: ``4``.

        Returns:
            bool: ``True`` if the vehicle was armed, ``False`` otherwise.

        Note:
            - On **ArduPilot**, if the vehicle is in an initialization mode (``INITIALISING`` / ``INITIALIZING`` /
              ``PREFLIGHT`` / ``CALIBRATION``), arming is refused unless ``force=True``. If the current mode does not
              allow arming for the detected vehicle class (Copter, Plane/QuadPlane, Rover/Boat, or Sub), ``arm()``
              automatically switches to ``GUIDED`` before sending the arm command.
            - On **PX4**, if the vehicle is in a mode that prevents arming (``RTL``, ``LAND``, ``PRECLAND``,
              ``FOLLOWME``, ``ORBIT``, ``DESCEND``, or ``TERMINATION``), ``arm()`` automatically switches to ``LOITER``
              (Hold) before sending the arm command. Note that PX4 ignores ``force=True`` for external
              MAVLink arm commands and still enforces preflight checks.
        """
        self.logger.info("Arming..")
        timeout_ack = kwargs.get('timeout_ack', 2)
        timeout_arming = kwargs.get('timeout_arming', 4)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to arm")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Impossible to arm")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        if not force and self.motors_armed(source_system=target_system):
            self.logger.info("Vehicle already armed: arming process stopped")
            return True

        autopilot = self.autopilot_int(source_system=target_system)
        if autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
            # Check current flight mode
            custom_mode = self.mode(source_system=target_system)
            if not force and custom_mode in ("INITIALIZING", "INITIALISING", "PREFLIGHT", "CALIBRATION"):
                self.logger.error("Initializing: impossible to arm")
                return False

            vtype = self.vehicle_type_int(source_system=target_system)
            if vtype in self._COPTER_MAV_TYPES:
                non_armable_modes = {
                    "AUTO", "AUTO_RTL", "AUTOTUNE", "AVOID_ADSB", "AUTOROTATE",
                    "BRAKE", "CIRCLE", "FLIP", "FOLLOW", "LAND", "RTL",
                    "SMART_RTL", "SMARTRTL", "SYSTEMID",
                }
            elif vtype == mavutil.mavlink.MAV_TYPE_FIXED_WING or vtype in self._VTOL_MAV_TYPES:
                non_armable_modes = {"RTL", "QLAND", "QRTL"}
            elif vtype in self._ROVER_MAV_TYPES:
                non_armable_modes = {"RTL", "SMART_RTL", "SMARTRTL"}
            elif vtype == mavutil.mavlink.MAV_TYPE_SUBMARINE:
                non_armable_modes = set()
            else:
                non_armable_modes = {"RTL", "SMART_RTL", "SMARTRTL", "LAND", "QLAND", "QRTL"}

            if custom_mode in non_armable_modes:
                self.logger.warning("Mode %s not armable: trying to change mode to GUIDED", custom_mode)
                mod_changed = self.set_mode(
                    mode="GUIDED",
                    target_system=target_system
                )
                if not force and not mod_changed:
                    self.logger.critical("Not the right mode, impossible to arm")
                    return False
        elif autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4:
            if force:
                self.logger.warning(
                    "PX4 ignores force=True (param2=21196) on external MAVLink arm commands and still enforces preflight checks"
                )
            px4_non_armable_modes = ("RTL", "LAND", "PRECLAND", "FOLLOWME", "ORBIT", "DESCEND", "TERMINATION")
            current_mode = self.mode(source_system=target_system)
            if current_mode in px4_non_armable_modes:
                self.logger.warning("Mode %s not armable on PX4: switching to LOITER before arming", current_mode)
                mod_changed = self.set_mode(
                    mode="LOITER",
                    target_system=target_system,
                    timeout_ack=timeout_ack,
                )
                if not mod_changed:
                    self.logger.critical("Unable to leave non-armable PX4 mode %s, impossible to arm", current_mode)
                    return False
        else:
            self.logger.info("Mode check before arming not implemented for autopilot %s", autopilot)

        # Send arming request
        self.master.mav.command_long_send(
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, # command
            0, # confirmation
            1, # param1 (Arm)
            21196 if force else 0, # param2 (Force)
            0,0,0,0,0 # param3-7 (unused)
        )
        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted is None: # End of mission or Timeout
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Arming timed out")
            return False
        elif not accepted: # Refused
            self.logger.error("Arming failed")
            return False

        if timeout_arming == 0:
            self.logger.warning("Vehicle sent an ACK but isn't armed yet")
            return True

        armed = self.wait_motors_armed(
            source_system=target_system,
            timeout=timeout_arming
        )
        return bool(armed)

    def disarm(self,
            force: bool = False,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Disarms the vehicle using ``MAV_CMD_COMPONENT_ARM_DISARM``.

        Args:
            force (bool): If ``True``, forces disarming even in flight (emergency). Default: ``False``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): ``COMMAND_ACK`` wait timeout in seconds. ``0`` skips waiting (returns ``False``). ``None`` means no timeout. Default: ``2``.
            **timeout_disarming (float|None): Disarming wait timeout in seconds. ``0`` skips waiting after ACK (returns the ACK result as ``bool``). ``None`` means no timeout. Default: ``4``.

        Returns:
            bool: ``True`` if the vehicle was disarmed, ``False`` otherwise.
        """
        self.logger.info("Disarming..")
        timeout_ack = kwargs.get('timeout_ack', 2)
        timeout_disarming = kwargs.get('timeout_disarming', 4)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to disarm")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Impossible to disarm")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        self.master.mav.command_long_send(
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, # command
            0, # confirmation
            0, # param1 (Disarm)
            21196 if force else 0, # param2 (Force)
            0,0,0,0,0 # param3-7 (unused)
        )
        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted is None: # End of mission or Timeout
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Disarming timed out")
            return False
        elif not accepted: # Refused
            self.logger.error("Disarming failed")
            return False

        if timeout_disarming == 0:
            self.logger.warning("Vehicle sent an ACK but isn't disarmed yet")
            return True

        disarmed = self.wait_motors_disarmed(
            source_system=target_system,
            timeout=timeout_disarming
        )
        return bool(disarmed)

    def set_mode(self,
            mode: str|int|tuple[int, int, int],
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Changes the vehicle's flight mode using ``MAV_CMD_DO_SET_MODE``.

        Args:
            mode (str|int|tuple[int, int, int]): Target flight mode: mode name (``str``, e.g., ``GUIDED``), ArduPilot mode ID (``int``), or PX4 ``(MAV_MODE_FLAG, custom_main_mode, custom_sub_mode)`` tuple.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): ``COMMAND_ACK`` wait timeout in seconds. ``0`` skips waiting (returns ``False``). ``None`` means no timeout. Default: ``2``.
            **timeout_set_mode (float|None): Mode change wait timeout in seconds. ``0`` skips waiting (returns the ACK result as ``bool``). ``None`` means no timeout. Default: ``4``.

        Returns:
            bool: ``True`` if the mode change succeeded, ``False`` otherwise.
        """
        self.logger.info("Setting Mode..")
        timeout_ack = kwargs.get('timeout_ack', 2)
        timeout_set_mode = kwargs.get('timeout_set_mode', 4)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to change mode")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Impossible to change mode")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        # Look up IDs associated with the flight mode string
        if isinstance(mode, str):
            mode_mapping = self.mode_mapping(source_system=target_system)
            if mode_mapping is not None and mode in mode_mapping:
                key = mode_mapping[mode]
            else:
                self.logger.error("Trying to change mode. Unknown mode %s", mode)
                self.logger.debug("mode_mapping(%s): %s", target_system, mode_mapping)
                return False
        else:
            key = mode

        # Decompose the IDs
        if isinstance(key, int):
            base_mode = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            custom_main_mode = key
            custom_sub_mode = 0
        elif isinstance(key, tuple):
            if len(key) != 3:
                self.logger.error("Trying to change mode. Invalid mode: %s", key)
                return False
            base_mode = key[0]
            custom_main_mode = key[1]
            custom_sub_mode = key[2]
        else:
            self.logger.critical("Trying to change mode. Invalid mode: %s", key)
            return False

        self.master.mav.command_long_send(
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_CMD_DO_SET_MODE, # command
            0, # confirmation
            base_mode, # param1 (Mode)
            custom_main_mode, # param2 (Custom Mode)
            custom_sub_mode, # param3 (Custom Submode)
            0,0,0,0  # param4-7 (unused)
        )

        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted is None: # End of mission or Timeout
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Setting Mode timed out")
            return False
        elif not accepted: # Refused
            self.logger.error("Setting Mode failed")
            return False

        if timeout_set_mode == 0:
            self.logger.warning("Vehicle sent an ACK but mode isn't changed yet")
            return True

        mod_changed = self.wait_mode_changed(
            mode=mode,
            source_system=target_system,
            timeout=timeout_set_mode
        )
        return bool(mod_changed)

    @staticmethod
    def _is_finite_number(val) -> bool:
        """Returns True if ``val`` is a finite int/float (excluding bool)."""
        return not isinstance(val, bool) and isinstance(val, (int, float)) and math.isfinite(val)

    def _log_px4_offboard_hint(self, target_system: int) -> None:
        """Logs a debug hint when sending an OFFBOARD setpoint to PX4 outside ``OFFBOARD`` mode."""
        if self.autopilot_int(source_system=target_system) == mavutil.mavlink.MAV_AUTOPILOT_PX4:
            cur_mode = self.mode(source_system=target_system)
            if cur_mode not in ("OFFBOARD", "UNKNOWN"):
                self.logger.debug(
                    "PX4 setpoint sent outside OFFBOARD mode (current: %s); "
                    "stream setpoints continuously at >= 2 Hz before and during OFFBOARD mode",
                    cur_mode,
                )

    def set_gps_pos_target(self,
            latitude: float,
            longitude: float,
            relative_altitude: float,
            yaw: float|None = math.nan,
            target_system: int|None = None
        ) -> bool:
        """Sends a GPS position setpoint via ``SET_POSITION_TARGET_GLOBAL_INT`` (or ``MAV_CMD_DO_REPOSITION`` on ArduPlane).

        Args:
            latitude (float): Target latitude (deg).
            longitude (float): Target longitude (deg).
            relative_altitude (float): Target altitude relative to HOME (m).
            yaw (float|None): Target yaw angle (rad). Set to ``None`` or ``NaN`` to ignore. Default: ``NaN``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.

        Returns:
            bool: ``True`` if the setpoint was sent (or accepted on ArduPlane), ``False`` otherwise.

        Note:
            - Set ``yaw`` to ``None`` or ``NaN`` if no specific heading is required.
            - **ArduPlane / QuadPlane**: Because ArduPlane's ``SET_POSITION_TARGET_GLOBAL_INT`` handler ignores
              ``lat_int``/``lon_int`` (altitude only), this method automatically delegates to ``do_reposition()``
              (``MAV_CMD_DO_REPOSITION`` in ``MAV_FRAME_GLOBAL_RELATIVE_ALT``). ``yaw`` is ignored on ArduPlane.
            - **PX4**: Requires ``OFFBOARD`` mode and continuous setpoint streaming at ``>= 2 Hz``
              (``COM_OF_LOSS_T = 0.5 s``) **before** calling ``set_mode("OFFBOARD")`` and throughout
              ``OFFBOARD`` flight. Because ``MAV_FRAME_GLOBAL_RELATIVE_ALT_INT`` is sent, PX4 also requires a
              valid ``HOME_POSITION`` altitude (otherwise PX4 drops the message without enabling offboard control).
        """
        self.logger.debug("Setting GPS position target..")
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to set GPS position target")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Impossible to set GPS position target")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        for label, val in (("latitude", latitude), ("longitude", longitude), ("relative_altitude", relative_altitude)):
            if not self._is_finite_number(val):
                self.logger.error("Invalid %s for set_gps_pos_target: %s (must be finite)", label, val)
                return False

        ignore_yaw = (yaw is None) or (not isinstance(yaw, bool) and isinstance(yaw, (int, float)) and math.isnan(yaw))
        if not ignore_yaw and not self._is_finite_number(yaw):
            self.logger.error("Invalid yaw for set_gps_pos_target: %s (must be finite, NaN, or None)", yaw)
            return False

        if target_system is None:
            target_system = self.master.target_system

        is_ardupilot = (self.autopilot_int(source_system=target_system) == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        if is_ardupilot and any(self._is_vtol_and_fixed_wing(target_system)):
            if not ignore_yaw:
                self.logger.warning("yaw parameter is ignored by set_gps_pos_target() on ArduPlane/QuadPlane")
            return self.do_reposition(
                latitude=latitude,
                longitude=longitude,
                altitude=relative_altitude,
                frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                target_system=target_system,
            )

        type_mask = 0b000000000000
        for b in [
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        ]:
            type_mask |= b
        if ignore_yaw:
            yaw_val = 0.0
            type_mask |= mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
        else:
            yaw_val = float(yaw)

        self._log_px4_offboard_hint(target_system)
        self.master.mav.set_position_target_global_int_send(
            self.time_boot_ms & 0xFFFFFFFF, # time_boot_ms
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, # coordinate_frame
            type_mask, # type_mask
            int(round(latitude * 1e7)), # lat_int
            int(round(longitude * 1e7)), # lon_int
            float(relative_altitude), # relative_alt
            0,0,0, # vx, vy, vz
            0,0,0, # afx, afy, afz
            yaw_val,0 # yaw, yaw_rate
        )
        self.logger.info("GPS position target set")
        return True

    def set_local_pos_target(self,
            x: float,
            y: float,
            z: float,
            yaw: float|None = math.nan,
            target_system: int|None = None
        ) -> bool:
        """Sends a local NED position setpoint via ``SET_POSITION_TARGET_LOCAL_NED``.

        Args:
            x (float): Target North coordinate (m).
            y (float): Target East coordinate (m).
            z (float): Target Down coordinate (m).
            yaw (float|None): Target yaw angle (rad). Set to ``None`` or ``NaN`` to ignore. Default: ``NaN``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.

        Returns:
            bool: ``True`` if the message was sent, ``False`` otherwise.

        Note:
            - Set ``yaw`` to ``None`` or ``NaN`` if no specific heading is required.
            - **ArduPlane / QuadPlane**: Not supported; returns ``False``.
              Use ``set_gps_pos_target()`` or ``do_reposition()`` instead.
            - **PX4**: Requires ``OFFBOARD`` mode and continuous setpoint streaming at ``>= 2 Hz``
              (``COM_OF_LOSS_T = 0.5 s``) **before** calling ``set_mode("OFFBOARD")`` and throughout
              ``OFFBOARD`` flight.
        """
        self.logger.debug("Setting local position target..")
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to set local position target")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Impossible to set local position target")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        for label, val in (("x", x), ("y", y), ("z", z)):
            if not self._is_finite_number(val):
                self.logger.error("Invalid %s for set_local_pos_target: %s (must be finite)", label, val)
                return False

        ignore_yaw = (yaw is None) or (not isinstance(yaw, bool) and isinstance(yaw, (int, float)) and math.isnan(yaw))
        if not ignore_yaw and not self._is_finite_number(yaw):
            self.logger.error("Invalid yaw for set_local_pos_target: %s (must be finite, NaN, or None)", yaw)
            return False

        if target_system is None:
            target_system = self.master.target_system

        is_ardupilot = (self.autopilot_int(source_system=target_system) == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        if is_ardupilot and any(self._is_vtol_and_fixed_wing(target_system)):
            self.logger.error(
                "set_local_pos_target() is not supported on ArduPlane/QuadPlane "
                "(use set_gps_pos_target() or do_reposition() instead)"
            )
            return False

        type_mask = 0b000000000000
        for b in [
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        ]:
            type_mask |= b
        if ignore_yaw:
            yaw_val = 0.0
            type_mask |= mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
        else:
            yaw_val = float(yaw)

        self._log_px4_offboard_hint(target_system)
        self.master.mav.set_position_target_local_ned_send(
            self.time_boot_ms & 0xFFFFFFFF, # time_boot_ms
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_FRAME_LOCAL_NED, # coordinate_frame
            type_mask, # type_mask
            float(x), float(y), float(z), # x, y, z
            0,0,0, # vx, vy, vz
            0,0,0, # afx, afy, afz
            yaw_val,0 # yaw, yaw_rate
        )
        self.logger.info("Local position target set")
        return True

    def set_speed(self,
            vx: float,
            vy: float,
            vz: float,
            yaw: float|None = math.nan,
            target_system: int|None = None
        ) -> bool:
        """Sends a local NED velocity setpoint via ``SET_POSITION_TARGET_LOCAL_NED``.

        Args:
            vx (float): Velocity towards North in m/s.
            vy (float): Velocity towards East in m/s.
            vz (float): Velocity downwards in m/s.
            yaw (float|None): Target yaw angle (rad). Set to ``None`` or ``NaN`` to ignore. Default: ``NaN``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.

        Returns:
            bool: ``True`` if the message was sent, ``False`` otherwise.

        Note:
            - Set ``yaw`` to ``None`` or ``NaN`` if no specific heading is required.
            - **ArduPlane / QuadPlane**: Not supported; returns ``False``.
              Use ``change_speed()`` instead.
            - **PX4**: Requires ``OFFBOARD`` mode and continuous setpoint streaming at ``>= 2 Hz``
              (``COM_OF_LOSS_T = 0.5 s``) **before** calling ``set_mode("OFFBOARD")`` and throughout
              ``OFFBOARD`` flight.
        """
        self.logger.debug("Setting speed..")
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to set speed")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Impossible to set speed")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        for label, val in (("vx", vx), ("vy", vy), ("vz", vz)):
            if not self._is_finite_number(val):
                self.logger.error("Invalid %s for set_speed: %s (must be finite)", label, val)
                return False

        ignore_yaw = (yaw is None) or (not isinstance(yaw, bool) and isinstance(yaw, (int, float)) and math.isnan(yaw))
        if not ignore_yaw and not self._is_finite_number(yaw):
            self.logger.error("Invalid yaw for set_speed: %s (must be finite, NaN, or None)", yaw)
            return False

        if target_system is None:
            target_system = self.master.target_system

        is_ardupilot = (self.autopilot_int(source_system=target_system) == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        if is_ardupilot and any(self._is_vtol_and_fixed_wing(target_system)):
            self.logger.error(
                "set_speed() is not supported on ArduPlane/QuadPlane (use change_speed() instead)"
            )
            return False

        type_mask = 0b000000000000
        for b in [
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE,
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        ]:
            type_mask |= b
        if ignore_yaw:
            yaw_val = 0.0
            type_mask |= mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
        else:
            yaw_val = float(yaw)

        self._log_px4_offboard_hint(target_system)
        self.master.mav.set_position_target_local_ned_send(
            self.time_boot_ms & 0xFFFFFFFF, # time_boot_ms
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_FRAME_LOCAL_NED, # coordinate_frame
            type_mask, # type_mask
            0,0,0, # x, y, z
            float(vx), float(vy), float(vz), # vx, vy, vz
            0,0,0, # afx, afy, afz
            yaw_val,0 # yaw, yaw_rate
        )
        self.logger.debug("Speed set")
        return True

    def change_speed(self,
            speed: float = -1.0,
            speed_type: int = mavutil.mavlink.SPEED_TYPE_GROUNDSPEED,
            throttle: float = -1.0,
            rate: float|None = None,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Changes the vehicle's target speed and/or throttle setpoint.

        - When ``rate=None`` (default): sends ``MAV_CMD_DO_CHANGE_SPEED``.
        - When ``rate`` is specified (``>= 0``) on **ArduPlane**: sends ``MAV_CMD_GUIDED_CHANGE_SPEED``
          (``GUIDED`` mode, ``SPEED_TYPE_AIRSPEED`` only) to slew airspeed smoothly at up to ``rate`` m/s².

        The value persists until it is overridden or there is a flight mode change.

        Args:
            speed (float): Target speed in m/s (``-1.0`` indicates no change; ``-2.0`` on ArduPlane restores default airspeed).

                - On ArduCopter: must be strictly positive (``> 0``).
                - On ArduPlane (``SPEED_TYPE_AIRSPEED``): must be within ``[AIRSPEED_MIN, AIRSPEED_MAX]``, or ``-2.0`` (``> 0`` when ``rate`` is set).
            speed_type (int): ``SPEED_TYPE`` — Type of speed controlled by ``speed``:

                - ``SPEED_TYPE_AIRSPEED``: Airspeed (treated as groundspeed on ArduCopter for GCS compatibility).
                - ``SPEED_TYPE_GROUNDSPEED``: Groundspeed (horizontal NE speed on ArduCopter, min groundspeed on ArduPlane).
                - ``SPEED_TYPE_CLIMB_SPEED``: Climb speed (ArduCopter only).
                - ``SPEED_TYPE_DESCENT_SPEED``: Descent speed (ArduCopter only).
            throttle (float): Target throttle percentage in ``(0, 100]`` (``-1.0`` indicates no change). Used on ArduPlane when speed is not changed (ignored when ``rate`` is set).
            rate (float|None): Optional acceleration limit in m/s² (``0.0`` = maximum acceleration) using
                ``MAV_CMD_GUIDED_CHANGE_SPEED`` (ArduPlane ``GUIDED`` mode and ``SPEED_TYPE_AIRSPEED`` only;
                ignored with a warning on other vehicle types). ``None`` uses ``MAV_CMD_DO_CHANGE_SPEED``. Default: ``None``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): ``COMMAND_ACK`` wait timeout in seconds. ``0`` skips waiting (returns ``False``). ``None`` means no timeout. Default: ``2``.

        Returns:
            bool: ``True`` if the command was accepted by the flight controller, ``False`` otherwise.

        Note:
            - On **ArduPlane**, ``MAV_CMD_DO_CHANGE_SPEED`` requires ``GUIDED`` or ``AUTO`` mode, while
              ``MAV_CMD_GUIDED_CHANGE_SPEED`` (``rate != None``) requires ``GUIDED`` mode and
              ``SPEED_TYPE_AIRSPEED`` with ``speed`` inside ``[AIRSPEED_MIN, AIRSPEED_MAX]``.
            - On **ArduPilot Rover / Boat**, ``speed`` must be strictly positive (``> 0``), ``throttle`` is ignored,
              and ``SPEED_TYPE_CLIMB_SPEED`` / ``SPEED_TYPE_DESCENT_SPEED`` are not supported.
            - On **PX4**, ``MAV_CMD_DO_CHANGE_SPEED`` resets Navigator's cruising speed to default whenever
              ``speed <= 0`` (e.g. ``-1.0`` or ``-2.0``), and applies ``throttle`` (or resets cruising throttle) in that
              case. ``SPEED_TYPE_CLIMB_SPEED`` and ``SPEED_TYPE_DESCENT_SPEED`` are not supported by PX4. Use
              ``SPEED_TYPE_AIRSPEED`` on PX4 Fixed-Wing/VTOL (required by ``FixedWingModeManager``) and
              ``SPEED_TYPE_GROUNDSPEED`` on PX4 Multirotors (required by ``FlightModeManager``).
        """
        self.logger.debug("Sending speed change command (speed=%s, type=%s, throttle=%s, rate=%s)..", speed, speed_type, throttle, rate)
        timeout_ack = kwargs.get('timeout_ack', 2)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to change speed")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to change speed")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False
        if math.isnan(speed) or math.isinf(speed) or math.isnan(throttle) or math.isinf(throttle):
            self.logger.error("Invalid NaN/Inf value for change_speed (speed=%s, throttle=%s)", speed, throttle)
            return False
        if rate is not None and (isinstance(rate, bool) or not isinstance(rate, (int, float)) or not math.isfinite(rate) or rate < 0):
            self.logger.error("Invalid speed change rate: %s (must be >= 0 or None)", rate)
            return False
        if speed_type not in (
            mavutil.mavlink.SPEED_TYPE_AIRSPEED,
            mavutil.mavlink.SPEED_TYPE_GROUNDSPEED,
            mavutil.mavlink.SPEED_TYPE_CLIMB_SPEED,
            mavutil.mavlink.SPEED_TYPE_DESCENT_SPEED,
        ):
            self.logger.error("Invalid speed_type: %s", speed_type)
            return False
        if speed <= 0 and speed not in (-1.0, -2.0):
            self.logger.error("Invalid speed value %s: must be > 0 (or -1 for no change, -2 for default airspeed)", speed)
            return False
        if speed == -2.0 and speed_type != mavutil.mavlink.SPEED_TYPE_AIRSPEED:
            self.logger.error("speed=-2.0 (restore default) is only supported with SPEED_TYPE_AIRSPEED")
            return False

        if target_system is None:
            target_system = self.master.target_system

        autopilot = self.autopilot_int(source_system=target_system)
        is_on_ardupilot = bool(autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        is_on_px4 = bool(autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4)
        vtype = self.vehicle_type_int(source_system=target_system)
        is_copter = bool(vtype in self._COPTER_MAV_TYPES)
        is_rover = bool(vtype in self._ROVER_MAV_TYPES)
        is_plane = bool(vtype in (mavutil.mavlink.MAV_TYPE_FIXED_WING, *self._VTOL_MAV_TYPES))

        if rate is not None and is_on_ardupilot and is_plane:
            if speed_type != mavutil.mavlink.SPEED_TYPE_AIRSPEED:
                self.logger.error(
                    "MAV_CMD_GUIDED_CHANGE_SPEED (rate != None) only supports SPEED_TYPE_AIRSPEED on ArduPlane"
                )
                return False
            if speed <= 0:
                self.logger.error(
                    "MAV_CMD_GUIDED_CHANGE_SPEED requires a strictly positive airspeed on ArduPlane (got %s)",
                    speed,
                )
                return False
            if throttle != -1.0:
                self.logger.warning("Throttle parameter is ignored when using MAV_CMD_GUIDED_CHANGE_SPEED (rate != None)")
            self.master.mav.command_int_send(
                target_system, # target_system
                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
                mavutil.mavlink.MAV_FRAME_GLOBAL, # frame (unused)
                mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_SPEED, # command
                0, # current (unused)
                0, # autocontinue (unused)
                float(mavutil.mavlink.SPEED_TYPE_AIRSPEED), # param1 (Speed type)
                float(speed), # param2 (Target airspeed in m/s)
                float(rate), # param3 (Max acceleration in m/s^2; 0 = max)
                0.0, # param4 (unused)
                0, # x (unused)
                0, # y (unused)
                0.0 # z (unused)
            )
            cmd_id = mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_SPEED
        else:
            if rate is not None:
                self.logger.warning("Speed acceleration 'rate' parameter is only supported on ArduPlane; ignoring rate=%s", rate)

            if is_on_ardupilot and is_copter:
                if throttle != -1.0:
                    self.logger.warning("Throttle parameter (param3) is ignored on ArduCopter")
                    throttle = -1.0
                if speed <= 0:
                    self.logger.error("On ArduCopter, target speed must be strictly positive (got %s)", speed)
                    return False

            if is_on_ardupilot and is_rover:
                if speed_type in (mavutil.mavlink.SPEED_TYPE_CLIMB_SPEED, mavutil.mavlink.SPEED_TYPE_DESCENT_SPEED):
                    self.logger.error("CLIMB_SPEED and DESCENT_SPEED are not supported on ArduPilot Rover/Boat")
                    return False
                if throttle != -1.0:
                    self.logger.warning("Throttle parameter (param3) is ignored on ArduPilot Rover/Boat")
                    throttle = -1.0
                if speed <= 0:
                    self.logger.error("On ArduPilot Rover/Boat, target speed must be strictly positive (got %s)", speed)
                    return False

            if is_on_px4:
                if speed_type in (mavutil.mavlink.SPEED_TYPE_CLIMB_SPEED, mavutil.mavlink.SPEED_TYPE_DESCENT_SPEED):
                    self.logger.warning(
                        "PX4 does not support CLIMB_SPEED/DESCENT_SPEED in DO_CHANGE_SPEED; "
                        "Navigator treats speed as horizontal cruise speed"
                    )
                elif is_plane and speed > 0 and speed_type == mavutil.mavlink.SPEED_TYPE_GROUNDSPEED:
                    self.logger.warning(
                        "PX4 FixedWingModeManager requires SPEED_TYPE_AIRSPEED (0) on Fixed-Wing/VTOL; "
                        "SPEED_TYPE_GROUNDSPEED is ignored in ALTCTL/POSCTL"
                    )
                elif is_copter and speed > 0 and speed_type == mavutil.mavlink.SPEED_TYPE_AIRSPEED:
                    self.logger.warning(
                        "PX4 FlightModeManager requires SPEED_TYPE_GROUNDSPEED (1) for multirotor cruise speed override; "
                        "SPEED_TYPE_AIRSPEED is ignored by FlightModeManager"
                    )

            # On ArduPlane, SPEED_TYPE_GROUNDSPEED does not ignore speed=-1.0 before checking throttle;
            # using SPEED_TYPE_AIRSPEED when speed==-1.0 ensures only throttle_cruise is updated.
            effective_speed_type = mavutil.mavlink.SPEED_TYPE_AIRSPEED if speed == -1.0 else speed_type

            self.master.mav.command_long_send(
                target_system, # target_system
                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
                mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, # command
                0, # confirmation
                float(effective_speed_type), # param1 (Speed type)
                float(speed), # param2 (Speed in m/s)
                float(throttle), # param3 (Throttle %)
                0,0,0,0 # param4-7 (Reserved)
            )
            cmd_id = mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED

        accepted = self.wait_command_ack(
            command=cmd_id,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted:
            self.logger.info("Speed change command accepted")
        elif accepted is None: # Mission end or Timeout
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Speed change command timed out")
        else: # Refused
            self.logger.error("Speed change command failed or denied")
        return bool(accepted)

    def loiter_here(self,
            radius: float = 0.0,
            ccw: bool = False,
            altitude: float|None = None,
            frame: int = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Commands the vehicle to hold / loiter immediately at its current position.

        - **ArduPilot**:
            - Default parameters: sends ``MAV_CMD_NAV_LOITER_UNLIM`` (switches to ``LOITER``, or ``HOLD`` on Rover/Boat).
            - With ``radius > 0``, ``ccw=True``, or ``altitude``: delegates to ``do_reposition()`` at current GPS coordinates.
        - **PX4**:
            - Default parameters: switches to ``LOITER`` (Hold) mode via ``set_mode("LOITER")``.
            - With ``altitude`` only: delegates to ``do_reposition()`` (``force_guided=True``).
            - With ``radius > 0`` (or ``ccw=True``): sends ``COMMAND_INT(MAV_CMD_DO_ORBIT)`` (supported on both
              Multirotor and Fixed-Wing; negative ``param1`` encodes CCW, ``x/y = INT32_MAX``, and ``z`` is converted to AMSL).

        Args:
            radius (float): Loiter/orbit radius in meters (``0.0`` uses autopilot default). Must be >= 0. Default: 0.0.
            ccw (bool): Orbit direction: ``False`` for clockwise, ``True`` for counter-clockwise (requires ``radius > 0`` on ArduPlane and PX4). Default: False.
            altitude (float|None): Optional target altitude in meters (according to ``frame``). ``None`` keeps current altitude. Default: None.
            frame (int): ``MAV_FRAME`` coordinate frame for ``altitude``. Default: ``MAV_FRAME_GLOBAL_RELATIVE_ALT_INT``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): ACK waiting timeout in seconds. 0 means no wait (returns False). None means no timeout. Default: 2.
            **timeout_set_mode (float|None): Mode change verification timeout in seconds on ArduPlane and PX4 default hold (``0`` skips verification). Default: ``4``.

        Returns:
            bool: True if the loiter command was accepted by the flight controller, False otherwise.

        Note:
            - On **ArduPlane**, specifying ``ccw=True`` with ``radius=0.0`` will not change orbit direction.
            - On **ArduPlane**, ``MAV_CMD_NAV_LOITER_UNLIM`` unconditionally returns ``MAV_RESULT_ACCEPTED`` even if
              ``plane.set_mode(LOITER)`` fails; default ``loiter_here()`` therefore confirms ``LOITER`` mode via
              ``wait_mode_changed()`` (when ``timeout_set_mode != 0``).
            - On **ArduPilot Rover / Boat**, default ``loiter_here()`` switches to ``HOLD`` mode (Rover does not
              implement ``MAV_CMD_NAV_LOITER_UNLIM``).
            - On **PX4**, ``MAV_CMD_DO_ORBIT`` requires the vehicle to be airborne and enforces ``radius`` within
              ``[1.0, MC_ORBIT_RAD_MAX]`` on Multirotors. Terrain frames are not supported on PX4.
        """
        self.logger.info("Commanding loiter at current position (radius=%s, ccw=%s, alt=%s)..", radius, ccw, altitude)
        timeout_ack = kwargs.get('timeout_ack', 2)
        timeout_set_mode = kwargs.get('timeout_set_mode', 4)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to loiter")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to loiter")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if not math.isfinite(radius) or radius < 0:
            self.logger.error("Invalid loiter radius: %s (must be >= 0)", radius)
            return False
        has_alt = altitude is not None and not math.isnan(altitude)
        if altitude is not None and not math.isnan(altitude) and not math.isfinite(altitude):
            self.logger.error("Invalid loiter altitude: %s", altitude)
            return False

        if target_system is None:
            target_system = self.master.target_system

        autopilot = self.autopilot_int(source_system=target_system)
        is_ardupilot = (autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        is_px4 = (autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4)

        if is_px4:
            # Default hold: AUTO.LOITER (Hold) mode
            if radius == 0.0 and not ccw and not has_alt:
                return self.set_mode(
                    mode="LOITER",
                    target_system=target_system,
                    timeout_ack=timeout_ack,
                    timeout_set_mode=timeout_set_mode,
                )

            # Altitude-only hold: delegate to do_reposition() (handles REL->AMSL and INT32_MAX)
            if radius == 0.0 and not ccw:
                return self.do_reposition(
                    altitude=float(altitude),
                    frame=frame,
                    force_guided=True,
                    target_system=target_system,
                    timeout_ack=timeout_ack,
                )

            # Parameterized orbit (MC and FW): MAV_CMD_DO_ORBIT via COMMAND_INT
            if ccw and radius == 0.0:
                self.logger.warning(
                    "PX4 DO_ORBIT requires radius > 0 to set ccw direction; using autopilot default radius/direction"
                )
                orbit_radius = math.nan
            else:
                orbit_radius = -float(radius) if ccw else float(radius)

            rel_frames = (
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            )
            msl_frames = (
                mavutil.mavlink.MAV_FRAME_GLOBAL,
                mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
            )
            if has_alt:
                if frame in rel_frames:
                    target_amsl = self._rel_alt_to_amsl(altitude, target_system=target_system, timeout_ack=timeout_ack)
                    if target_amsl is None:
                        return False
                elif frame in msl_frames:
                    target_amsl = float(altitude)
                else:
                    self.logger.error(
                        "PX4 DO_ORBIT does not support frame %s; "
                        "use MAV_FRAME_GLOBAL or MAV_FRAME_GLOBAL_RELATIVE_ALT",
                        frame,
                    )
                    return False
            else:
                target_amsl = math.nan

            self.master.mav.command_int_send(
                target_system,
                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
                mavutil.mavlink.MAV_FRAME_GLOBAL,
                mavutil.mavlink.MAV_CMD_DO_ORBIT,
                0,  # current (unused)
                0,  # autocontinue (unused)
                orbit_radius,  # param1: +radius (CW) / -radius (CCW) / NaN (default)
                math.nan,  # param2: tangential velocity (NaN = default)
                math.nan,  # param3: yaw behavior (NaN = default)
                math.nan,  # param4: reserved
                2147483647,  # x (INT32_MAX): current latitude
                2147483647,  # y (INT32_MAX): current longitude
                target_amsl,  # z: AMSL altitude or NaN (keep current)
            )
            accepted = self.wait_command_ack(
                command=mavutil.mavlink.MAV_CMD_DO_ORBIT,
                source_system=target_system,
                timeout=timeout_ack,
            )
            if accepted:
                self.logger.info("Orbit command accepted")
            elif accepted is None:
                if self.mission_ended:
                    self.logger.critical("Mission ended")
                else:
                    self.logger.critical("DO_ORBIT timed out")
            else:
                self.logger.error("DO_ORBIT failed or refused")
            return bool(accepted)

        # Default hold: HOLD mode on ArduPilot Rover/Boat, else MAV_CMD_NAV_LOITER_UNLIM
        if radius == 0.0 and not ccw and not has_alt:
            if is_ardupilot and self.vehicle_type_int(source_system=target_system) in self._ROVER_MAV_TYPES:
                self.logger.info("Holding ArduPilot Rover/Boat position via HOLD mode..")
                return self.set_mode(
                    mode="HOLD",
                    target_system=target_system,
                    timeout_ack=timeout_ack,
                )
            self.master.mav.command_long_send(
                target_system, # target_system
                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
                mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, # command
                0, # confirmation
                0,0,0,0,0,0,0 # param1-7 (unused by ArduPilot)
            )
            accepted = self.wait_command_ack(
                command=mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM,
                source_system=target_system,
                timeout=timeout_ack
            )
            if accepted:
                if is_ardupilot and any(self._is_vtol_and_fixed_wing(target_system)) and timeout_set_mode != 0:
                    if not self.wait_mode_changed(mode="LOITER", source_system=target_system, timeout=timeout_set_mode):
                        self.logger.error("NAV_LOITER_UNLIM ACK accepted on ArduPlane, but vehicle did not enter LOITER mode")
                        return False
                self.logger.info("Loiter command accepted")
            elif accepted is None:
                if self.mission_ended:
                    self.logger.critical("Mission ended")
                else:
                    self.logger.critical("NAV_LOITER_UNLIM timed out")
            else:
                self.logger.error("NAV_LOITER_UNLIM failed or refused")
            return bool(accepted)

        # Parameterized loiter at current GPS position via DO_REPOSITION
        gps = self.position_gps(source_system=target_system)
        if math.isnan(gps.lat) or math.isnan(gps.lon):
            self.logger.error("No GPS position received: unable to loiter with custom parameters")
            return False

        if ccw and radius == 0.0:
            self.logger.warning("ArduPlane DO_REPOSITION only applies ccw direction when radius > 0")

        if has_alt:
            target_alt = float(altitude)
        elif frame in (mavutil.mavlink.MAV_FRAME_GLOBAL, mavutil.mavlink.MAV_FRAME_GLOBAL_INT):
            target_alt = gps.alt
        else:
            target_alt = gps.relative_alt

        if math.isnan(target_alt):
            self.logger.error("No altitude available: unable to loiter with custom parameters")
            return False

        return self.do_reposition(
            latitude=gps.lat,
            longitude=gps.lon,
            altitude=target_alt,
            frame=frame,
            loiter_radius=float(radius),
            ccw=ccw,
            force_guided=True,
            target_system=target_system,
            timeout_ack=timeout_ack,
        )

    def change_altitude(self,
            altitude: float,
            frame: int = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            rate: float|None = None,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Changes the vehicle's target altitude in flight without changing its horizontal target.

        - On **ArduPlane** with ``rate=None``: sends ``MAV_CMD_DO_CHANGE_ALTITUDE`` (works in ``GUIDED``, ``LOITER``, and ``AUTO`` modes).
        - On **ArduPlane** with ``rate`` specified (``>= 0``): sends ``MAV_CMD_GUIDED_CHANGE_ALTITUDE``.
        - On **ArduCopter**: updates target altitude at the current horizontal GPS position via ``do_reposition()`` in ``GUIDED`` mode.
        - On **PX4**: sends ``MAV_CMD_DO_CHANGE_ALTITUDE`` with an AMSL altitude (automatically converted from HOME-relative frames; ``rate`` is ignored with a warning).

        Args:
            altitude (float): Target altitude in meters (according to ``frame``).
            frame (int): Global ``MAV_FRAME`` for ``altitude``. Default: ``MAV_FRAME_GLOBAL_RELATIVE_ALT``.
            rate (float|None): Optional vertical slew rate in m/s (``0.0`` = maximum rate) using
                ``MAV_CMD_GUIDED_CHANGE_ALTITUDE`` (ArduPlane ``GUIDED`` mode only; ignored with a warning on
                ArduCopter and PX4). ``None`` uses ``MAV_CMD_DO_CHANGE_ALTITUDE``. Default: None.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): ACK waiting timeout in seconds. 0 means no wait (returns False). None means no timeout. Default: 2.

        Returns:
            bool: True if the command was accepted by the flight controller, False otherwise.

        Note:
            - On **ArduPlane** with ``rate=None``, ``MAV_CMD_DO_CHANGE_ALTITUDE`` updates ``next_WP_loc`` and
              unconditionally returns ``MAV_RESULT_ACCEPTED`` for any valid global frame without checking the
              current flight mode (so it returns ``True`` even in ``MANUAL``/``FBWA``/``QHOVER`` where the target
              is not followed, and in ``AUTO`` it only overrides the current waypoint until the next waypoint is
              reached).
            - When using ``rate`` on **ArduPlane**, ``MAV_CMD_GUIDED_CHANGE_ALTITUDE`` strictly requires ``GUIDED``
              mode and denies ``altitude == 0`` or ``altitude == -1``.
            - On **PX4**, ``MAV_CMD_DO_CHANGE_ALTITUDE`` ignores ``frame`` and always treats ``altitude`` as AMSL.
              ``pyMAVLinCS`` converts ``MAV_FRAME_GLOBAL_RELATIVE_ALT*`` to AMSL via ``HOME_POSITION``,
              rejects terrain frames, and ignores ``rate`` with a warning. PX4 requires the vehicle to be armed
              and already in ``LOITER`` (Hold) or ``GUIDED_COURSE`` mode.
        """
        self.logger.info("Changing target altitude to %s m (frame=%s, rate=%s)..", altitude, frame, rate)
        timeout_ack = kwargs.get('timeout_ack', 2)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to change altitude")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to change altitude")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if not math.isfinite(altitude):
            self.logger.error("Invalid target altitude: %s", altitude)
            return False
        valid_frames = (
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT,
            mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT_INT,
        )
        if frame not in valid_frames:
            self.logger.error("Unsupported altitude frame: %s (must be a global MAV_FRAME_GLOBAL*)", frame)
            return False
        if rate is not None and (not math.isfinite(rate) or rate < 0):
            self.logger.error("Invalid altitude change rate: %s (must be >= 0 or None)", rate)
            return False

        if target_system is None:
            target_system = self.master.target_system

        autopilot = self.autopilot_int(source_system=target_system)
        is_ardupilot = (autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        is_px4 = (autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4)
        is_copter = (self.vehicle_type_int(source_system=target_system) in self._COPTER_MAV_TYPES)

        # ArduCopter does not implement DO_CHANGE_ALTITUDE / GUIDED_CHANGE_ALTITUDE
        if is_ardupilot and is_copter:
            if rate is not None:
                self.logger.warning("Altitude slew rate parameter is ignored on ArduCopter")
            gps = self.position_gps(source_system=target_system)
            if math.isnan(gps.lat) or math.isnan(gps.lon):
                self.logger.error("No GPS position received: unable to change altitude on ArduCopter")
                return False
            return self.do_reposition(
                latitude=gps.lat,
                longitude=gps.lon,
                altitude=float(altitude),
                frame=frame,
                force_guided=False,
                target_system=target_system,
                timeout_ack=timeout_ack,
            )

        send_altitude = float(altitude)
        send_frame = frame
        effective_rate = rate

        if is_px4:
            rel_frames = (
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            )
            msl_frames = (
                mavutil.mavlink.MAV_FRAME_GLOBAL,
                mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
            )
            if frame not in rel_frames and frame not in msl_frames:
                self.logger.error(
                    "PX4 DO_CHANGE_ALTITUDE does not support frame %s; "
                    "use MAV_FRAME_GLOBAL or MAV_FRAME_GLOBAL_RELATIVE_ALT",
                    frame,
                )
                return False
            if rate is not None:
                self.logger.warning(
                    "Altitude slew rate parameter is ignored on PX4 "
                    "(MAV_CMD_GUIDED_CHANGE_ALTITUDE is not supported); using MAV_CMD_DO_CHANGE_ALTITUDE"
                )
                effective_rate = None
            if frame in rel_frames:
                amsl = self._rel_alt_to_amsl(altitude, target_system=target_system, timeout_ack=timeout_ack)
                if amsl is None:
                    return False
                send_altitude = amsl
            send_frame = mavutil.mavlink.MAV_FRAME_GLOBAL

        if effective_rate is not None:
            if send_altitude == 0.0 or send_altitude == -1.0:
                self.logger.error("MAV_CMD_GUIDED_CHANGE_ALTITUDE does not allow altitude=0 or -1 on ArduPlane")
                return False
            self.master.mav.command_int_send(
                target_system, # target_system
                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
                send_frame, # coordinate frame
                mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_ALTITUDE, # command
                0, # current (unused)
                0, # autocontinue (unused)
                0.0, # param1 (reserved)
                0.0, # param2 (reserved)
                float(effective_rate), # param3 (rate of change in m/s; 0 = max rate)
                0.0, # param4 (reserved)
                0, # x (unused)
                0, # y (unused)
                send_altitude # z (target altitude)
            )
            cmd_id = mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_ALTITUDE
        else:
            self.master.mav.command_long_send(
                target_system, # target_system
                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
                mavutil.mavlink.MAV_CMD_DO_CHANGE_ALTITUDE, # command
                0, # confirmation
                send_altitude, # param1 (altitude; AMSL on PX4)
                float(send_frame), # param2 (MAV_FRAME)
                0,0,0,0,0 # param3-7 (unused)
            )
            cmd_id = mavutil.mavlink.MAV_CMD_DO_CHANGE_ALTITUDE

        accepted = self.wait_command_ack(
            command=cmd_id,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted:
            self.logger.info("Altitude change accepted")
        elif accepted is None:
            if self.mission_ended:
                self.logger.critical("Mission ended")
            else:
                self.logger.critical("Altitude change timed out")
        else:
            self.logger.error("Altitude change failed or denied")
        return bool(accepted)

    def change_heading(self,
            heading: float = 0.0,
            heading_type: int = mavutil.mavlink.HEADING_TYPE_COURSE_OVER_GROUND,
            max_accel: float = 0.0,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Commands a target heading, course-over-ground, or yaw orientation.

        Automatically adapts to the autopilot and vehicle type:

        - **ArduPlane (Fixed-Wing / VTOL)**: Sends ``MAV_CMD_GUIDED_CHANGE_HEADING`` to slew the aircraft's
          flight path smoothly toward the requested heading or ground course at up to ``max_accel`` centripetal
          acceleration. Pass ``heading_type=mavutil.mavlink.HEADING_TYPE_DEFAULT`` to cancel the guided heading
          override and return to normal ``GUIDED`` navigation / loitering.
        - **PX4 (Fixed-Wing / VTOL in FW / Rover)**: Sends ``MAV_CMD_GUIDED_CHANGE_HEADING``. PX4 only accepts
          this command when armed in ``GUIDED_COURSE`` mode with ``HEADING_TYPE_COURSE_OVER_GROUND`` (``0``);
          ``HEADING_TYPE_HEADING`` / ``HEADING_TYPE_DEFAULT`` are denied and ``max_accel`` is ignored.
        - **ArduCopter (Multirotors)**: Sends ``MAV_CMD_CONDITION_YAW`` to rotate the vehicle's nose yaw in place
          (without changing horizontal position), supporting absolute or relative angles, custom angular rate
          (``yaw_rate``), and rotation direction (``direction``).
        - **PX4 (Multirotors / VTOL in MC)**: Delegates to `do_reposition` with ``yaw`` in radians and
          ``force_guided=False`` (requires ``LOITER`` mode; ``MAV_CMD_GUIDED_CHANGE_HEADING`` and
          ``MAV_CMD_CONDITION_YAW`` are rejected by PX4 on multirotors). Supports ``relative=True`` using the
          current heading; ``yaw_rate``, absolute ``direction``, and ``max_accel`` are ignored by PX4.

        Args:
            heading (float): Target heading / yaw angle in degrees (``0`` = North, ``90`` = East):

                - On ArduPlane / PX4 FW & Rover: strictly in ``[0.0, 360.0)``.
                - On ArduCopter / PX4 Multirotor: in ``[0.0, 360.0]`` (absolute heading when ``relative=False``, or angular offset when ``relative=True``).

                Default: ``0.0``.
            heading_type (int): [ArduPlane / PX4 FW & Rover] ``HEADING_TYPE``:

                - ``HEADING_TYPE_COURSE_OVER_GROUND``: Track ground course (wind-compensated; the only value accepted by PX4).
                - ``HEADING_TYPE_HEADING``: Vehicle magnetic/true nose heading (ArduPlane only).
                - ``HEADING_TYPE_DEFAULT``: Cancel guided heading override (ArduPlane only).

                Default: ``HEADING_TYPE_COURSE_OVER_GROUND``. Ignored on ArduCopter and PX4 Multirotor.
            max_accel (float): [ArduPlane] Maximum centripetal acceleration in m/s² (turn rate limit; ``>= 0``). ArduPlane clamps values below ``0.05`` to ``0.05`` m/s². Default: ``0.0``. Ignored on ArduCopter and PX4.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **yaw_rate (float): [ArduCopter] Yaw rotation speed in deg/s (``>= 0``; ``0.0`` uses the autopilot's default yaw slew rate). Default: ``0.0``. Ignored on PX4 (configured via ``MPC_YAWRAUTO_MAX``).
            **direction (int): [ArduCopter / PX4 Multirotor relative] Turn direction: ``-1`` (counter-clockwise), ``0`` (shortest path for absolute heading, or clockwise for relative offset), ``1`` (clockwise). Ignored for absolute headings on PX4 Multirotor. Default: ``0``.
            **relative (bool): [ArduCopter / PX4 Multirotor] If ``True``, ``heading`` is treated as a relative angular offset from the current yaw; if ``False``, as an absolute heading. Default: ``False``.
            **timeout_ack (float|None): ``COMMAND_ACK`` waiting timeout in seconds. ``0`` skips waiting (returns ``False``). ``None`` means no timeout. Default: ``2``.

        Returns:
            bool: ``True`` if the command was accepted by the flight controller, ``False`` otherwise.

        Note:
            - On **ArduPlane**, requires ``GUIDED`` mode (and ``AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED``, enabled by default).
            - On **ArduCopter**, rotates the nose yaw in ``GUIDED`` (or ``AUTO``) mode without altering horizontal position.
            - On **PX4**, requires ``LOITER`` mode on Multirotor / VTOL-in-MC, or ``GUIDED_COURSE`` mode on Fixed-Wing / VTOL-in-FW / Rover.
        """
        self.logger.info("Changing target heading to %s deg..", heading)
        timeout_ack = kwargs.get('timeout_ack', 2)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to change heading")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to change heading")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        autopilot = self.autopilot_int(source_system=target_system)
        vehicle_type = self.vehicle_type_int(source_system=target_system)
        is_arducopter = (
            autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
            and vehicle_type in self._COPTER_MAV_TYPES
        )
        is_px4 = (autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4)
        is_px4_mc = is_px4 and (
            vehicle_type in self._COPTER_MAV_TYPES
            or (
                vehicle_type in self._VTOL_MAV_TYPES
                and self.vtol_state(source_system=target_system) == mavutil.mavlink.MAV_VTOL_STATE_MC
            )
        )

        # ArduCopter (Multirotors): MAV_CMD_CONDITION_YAW
        if is_arducopter:
            yaw_rate = kwargs.get('yaw_rate', 0.0)
            direction = kwargs.get('direction', 0)
            relative = kwargs.get('relative', False)

            if not math.isfinite(heading) or heading < 0.0 or heading > 360.0:
                self.logger.error("Invalid target yaw angle: %s (must be in [0.0, 360.0])", heading)
                return False
            if isinstance(yaw_rate, bool) or not isinstance(yaw_rate, (int, float)) or not math.isfinite(yaw_rate) or yaw_rate < 0.0:
                self.logger.error("Invalid yaw_rate: %s (must be >= 0)", yaw_rate)
                return False
            if isinstance(direction, bool) or not isinstance(direction, int) or direction not in (-1, 0, 1):
                self.logger.error("Invalid yaw direction: %s (must be -1, 0, or 1)", direction)
                return False
            if not isinstance(relative, bool):
                self.logger.error("Invalid relative flag: %s (must be bool)", relative)
                return False

            self.master.mav.command_long_send(
                target_system, # target_system
                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
                mavutil.mavlink.MAV_CMD_CONDITION_YAW, # command
                0, # confirmation
                float(heading), # param1 (target angle in degrees [0, 360])
                float(yaw_rate), # param2 (angular speed in deg/s, 0 = default)
                float(direction), # param3 (direction: -1 CCW, 0 shortest, +1 CW)
                1.0 if relative else 0.0, # param4 (0 = absolute, 1 = relative)
                0, 0, 0 # param5-7 (unused)
            )
            accepted = self.wait_command_ack(
                command=mavutil.mavlink.MAV_CMD_CONDITION_YAW,
                source_system=target_system,
                timeout=timeout_ack
            )
            if accepted:
                self.logger.info("Yaw change accepted (angle=%s deg, relative=%s)", heading, relative)
            elif accepted is None:
                if self.mission_ended:
                    self.logger.critical("Mission ended")
                else:
                    self.logger.critical("CONDITION_YAW timed out")
            else:
                self.logger.error("CONDITION_YAW failed or denied")
            return bool(accepted)

        # PX4 Multirotor (or VTOL in MC state): MAV_CMD_DO_REPOSITION with yaw in radians
        if is_px4_mc:
            yaw_rate = kwargs.get('yaw_rate', 0.0)
            direction = kwargs.get('direction', 0)
            relative = kwargs.get('relative', False)

            if isinstance(heading, bool) or not isinstance(heading, (int, float)) or not math.isfinite(heading) or heading < 0.0 or heading > 360.0:
                self.logger.error("Invalid target yaw angle: %s (must be in [0.0, 360.0])", heading)
                return False
            if isinstance(yaw_rate, bool) or not isinstance(yaw_rate, (int, float)) or not math.isfinite(yaw_rate) or yaw_rate < 0.0:
                self.logger.error("Invalid yaw_rate: %s (must be >= 0)", yaw_rate)
                return False
            if isinstance(direction, bool) or not isinstance(direction, int) or direction not in (-1, 0, 1):
                self.logger.error("Invalid yaw direction: %s (must be -1, 0, or 1)", direction)
                return False
            if not isinstance(relative, bool):
                self.logger.error("Invalid relative flag: %s (must be bool)", relative)
                return False

            if yaw_rate > 0.0:
                self.logger.warning("PX4 multirotor change_heading() via DO_REPOSITION ignores yaw_rate=%s (use MPC_YAWRAUTO_MAX)", yaw_rate)
            if not relative and direction != 0:
                self.logger.warning("PX4 multirotor change_heading() via DO_REPOSITION ignores direction=%s for absolute headings", direction)
            if math.isfinite(max_accel) and max_accel > 0.0:
                self.logger.warning("PX4 multirotor change_heading() ignores max_accel=%s", max_accel)

            cur_mode = self.mode(source_system=target_system)
            if cur_mode not in ("LOITER", "UNKNOWN"):
                self.logger.warning("PX4 multirotor change_heading() via DO_REPOSITION requires LOITER mode (current: %s)", cur_mode)

            if relative:
                curr_hdg = self.heading(source_system=target_system)
                if math.isnan(curr_hdg):
                    curr_yaw = self.angles(source_system=target_system).yaw
                    if not math.isnan(curr_yaw):
                        curr_hdg = math.degrees(curr_yaw) % 360.0
                if math.isnan(curr_hdg):
                    self.logger.error("Cannot compute relative heading on PX4: current heading unavailable")
                    return False
                sign = -1.0 if direction == -1 else 1.0
                target_heading = (curr_hdg + sign * float(heading)) % 360.0
            else:
                target_heading = float(heading) % 360.0

            return self.do_reposition(
                yaw=math.radians(target_heading),
                force_guided=False,
                target_system=target_system,
                timeout_ack=timeout_ack,
            )

        # ArduPlane / PX4 FW & Rover / other: MAV_CMD_GUIDED_CHANGE_HEADING
        valid_types = (
            mavutil.mavlink.HEADING_TYPE_COURSE_OVER_GROUND,
            mavutil.mavlink.HEADING_TYPE_HEADING,
            mavutil.mavlink.HEADING_TYPE_DEFAULT,
        )
        if isinstance(heading_type, bool) or not isinstance(heading_type, int) or heading_type not in valid_types:
            self.logger.error("Invalid heading_type: %s (must be HEADING_TYPE_COURSE_OVER_GROUND/0, HEADING_TYPE_HEADING/1, or HEADING_TYPE_DEFAULT/2)", heading_type)
            return False
        if not math.isfinite(heading) or heading < 0.0 or heading >= 360.0:
            self.logger.error("Invalid target heading: %s (must be in [0.0, 360.0))", heading)
            return False
        if not math.isfinite(max_accel) or max_accel < 0.0:
            self.logger.error("Invalid max_accel: %s (must be >= 0)", max_accel)
            return False

        if is_px4:
            if heading_type != mavutil.mavlink.HEADING_TYPE_COURSE_OVER_GROUND:
                self.logger.warning(
                    "PX4 GUIDED_CHANGE_HEADING only supports HEADING_TYPE_COURSE_OVER_GROUND (0); heading_type=%s will be denied",
                    heading_type,
                )
            if max_accel > 0.0:
                self.logger.warning("PX4 GUIDED_CHANGE_HEADING ignores max_accel=%s", max_accel)
            cur_mode = self.mode(source_system=target_system)
            if cur_mode not in ("GUIDED_COURSE", "UNKNOWN"):
                self.logger.warning("PX4 GUIDED_CHANGE_HEADING requires GUIDED_COURSE mode (current: %s)", cur_mode)

        self.master.mav.command_int_send(
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_FRAME_GLOBAL, # frame (unused)
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_HEADING, # command
            0, # current (unused)
            0, # autocontinue (unused)
            float(heading_type), # param1 (HEADING_TYPE)
            float(heading), # param2 (target heading in degrees [0, 360))
            float(max_accel), # param3 (max centripetal acceleration in m/s^2)
            0.0, # param4 (reserved)
            0, # x (unused)
            0, # y (unused)
            0.0 # z (unused)
        )

        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_HEADING,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted:
            self.logger.info("Heading change accepted")
        elif accepted is None:
            if self.mission_ended:
                self.logger.critical("Mission ended")
            else:
                self.logger.critical("GUIDED_CHANGE_HEADING timed out")
        else:
            self.logger.error("GUIDED_CHANGE_HEADING failed or denied")
        return bool(accepted)

    def do_reposition(self,
            latitude: float|None = math.nan,
            longitude: float|None = math.nan,
            altitude: float|None = math.nan,
            frame: int = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            speed: float = -1.0,
            loiter_radius: float = 0.0,
            ccw: bool = False,
            yaw: float = math.nan,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Commands the vehicle to reposition to a specific 3D GPS location using ``MAV_CMD_DO_REPOSITION``.

        Args:
            latitude (float|None): Target latitude in degrees. Set to ``None``, ``0``, or ``NaN`` to hold the current latitude.
            longitude (float|None): Target longitude in degrees. Set to ``None``, ``0``, or ``NaN`` to hold the current longitude.
            altitude (float|None): Target altitude in meters (interpreted according to ``frame``). Set to ``None``, ``0`` (relative frame), or ``NaN`` to hold the current altitude.
            frame (int): ``MAV_FRAME`` — Coordinate and altitude reference frame:

                - ``MAV_FRAME_GLOBAL``: Altitude (MSL).
                - ``MAV_FRAME_GLOBAL_RELATIVE_ALT``: Altitude relative to the HOME position.
                - ``MAV_FRAME_GLOBAL_TERRAIN_ALT``: Altitude relative to terrain height (requires rangefinder or terrain database).
            speed (float): Desired ground speed in m/s (``-1.0`` or ``0.0`` uses the vehicle's default waypoint speed). Ignored by ArduCopter, ArduPlane/QuadPlane, and ArduSub (supported on PX4 and ArduPilot Rover/Boat); use ``change_speed()`` on ArduPilot aircraft.
            loiter_radius (float): [Fixed-Wing only] Loiter radius in meters around the target point (``0.0`` uses the default autopilot parameter).
            ccw (bool): [Fixed-Wing only] Counter-clockwise loiter direction (``False`` = clockwise, ``True`` = counter-clockwise). Overrides ``yaw`` on ArduPlane.
            yaw (float): Target yaw in radians (``NaN`` to let the autopilot control heading). Supported on PX4; ignored by ArduPilot (use ``change_heading()`` or ``set_gps_pos_target()`` on ArduCopter, or ``ccw`` for orbit direction on ArduPlane).
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **force_guided (bool): Switch to ``GUIDED`` / ``HOLD`` mode before sending the command. Default: ``False``.
            **timeout_ack (float|None): ``COMMAND_ACK`` wait timeout in seconds. ``0`` skips waiting (returns ``False``). ``None`` means no timeout. Default: ``2``.

        Returns:
            bool: ``True`` if the command was accepted, ``False`` otherwise.

        Note:
            - **ArduPilot specifics**: ArduPilot rejects ``NaN`` altitudes, ``(lat=0, lon=0)``, and ``altitude=0`` in
              relative-altitude frames with ``MAV_RESULT_DENIED``. When any of those "hold current" values are used
              on ArduPilot, ``pyMAVLinCS`` automatically substitutes the vehicle's current GPS latitude, longitude,
              and/or altitude from ``position_gps()`` (requires a cached ``GLOBAL_POSITION_INT`` message). For
              ``MAV_FRAME_GLOBAL_TERRAIN_ALT`` / ``MAV_FRAME_GLOBAL_TERRAIN_ALT_INT``, an explicit finite ``altitude``
              must be provided.
            - **ArduPilot ignored parameters**: ArduCopter, ArduPlane/QuadPlane, and ArduSub ignore ``speed``, and
              all ArduPilot vehicle types ignore ``yaw`` as a heading setpoint. Passing ``speed > 0`` or a finite
              ``yaw`` on those ArduPilot vehicles logs a warning; use ``change_speed()`` / ``change_heading()`` /
              ``set_gps_pos_target()`` instead.
            - **PX4 specifics**: PX4's ``MAV_CMD_DO_REPOSITION`` always interprets ``z`` as AMSL.
              ``pyMAVLinCS`` automatically converts relative altitudes to AMSL,
              and preserves ``yaw`` on all vehicle types (``loiter_radius`` and ``ccw`` are ignored by PX4).
        """
        self.logger.debug("Sending DO_REPOSITION..")
        force_guided = kwargs.get('force_guided', False)
        timeout_ack = kwargs.get('timeout_ack', 2)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to reposition")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to reposition")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        for label, val in (("latitude", latitude), ("longitude", longitude), ("altitude", altitude)):
            if val is not None and math.isinf(val):
                self.logger.error("Invalid infinite %s for DO_REPOSITION: %s", label, val)
                return False

        if target_system is None:
            target_system = self.master.target_system

        autopilot = self.autopilot_int(source_system=target_system)
        is_on_ardupilot = bool(autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        is_on_px4 = bool(autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4)
        vtype = self.vehicle_type_int(source_system=target_system)
        is_copter = bool(vtype in self._COPTER_MAV_TYPES)
        is_fixed_wing = bool(vtype in (
            mavutil.mavlink.MAV_TYPE_FIXED_WING,
            *self._VTOL_MAV_TYPES,
        ))
        is_rover = bool(vtype in self._ROVER_MAV_TYPES)

        if is_on_ardupilot:
            if speed is not None and not math.isnan(speed) and speed > 0 and not is_rover:
                self.logger.warning(
                    "DO_REPOSITION 'speed' (param1=%s) is ignored by ArduPilot on this vehicle type "
                    "(only Rover/Boat supports it); use change_speed() instead",
                    speed,
                )
            if yaw is not None and not math.isnan(yaw):
                if is_fixed_wing:
                    self.logger.warning(
                        "DO_REPOSITION 'yaw' (param4=%s) is ignored on ArduPlane "
                        "(param4 controls loiter direction via 'ccw')",
                        yaw,
                    )
                else:
                    self.logger.warning(
                        "DO_REPOSITION 'yaw' (param4=%s) is ignored by ArduPilot; "
                        "use change_heading() or set_gps_pos_target() instead",
                        yaw,
                    )
        elif is_on_px4:
            if (loiter_radius is not None and not math.isnan(loiter_radius) and loiter_radius != 0.0) or ccw:
                self.logger.warning(
                    "DO_REPOSITION 'loiter_radius' (param3=%s) and 'ccw' (%s) are ignored by PX4; "
                    "use loiter_here() (MAV_CMD_DO_ORBIT) for parameterized loiter",
                    loiter_radius, ccw,
                )

        lat_missing = (latitude is None or math.isnan(latitude))
        lon_missing = (longitude is None or math.isnan(longitude))
        alt_missing = (altitude is None or math.isnan(altitude))
        rel_frames = (
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        )
        msl_frames = (
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
        )
        both_zero = (not lat_missing and latitude == 0.0) and (not lon_missing and longitude == 0.0)
        send_frame = frame

        if is_on_ardupilot:
            # ArduPilot rejects NaN altitudes, (0, 0) coordinates, and alt=0 in relative frames
            need_lat = lat_missing or both_zero
            need_lon = lon_missing or both_zero
            need_alt = alt_missing or (frame in rel_frames and altitude == 0.0)

            eff_lat, eff_lon, eff_alt = latitude, longitude, altitude
            if need_lat or need_lon or need_alt:
                gps = self.position_gps(source_system=target_system)
                if need_lat:
                    if math.isnan(gps.lat):
                        self.logger.error("Cannot hold current latitude on ArduPilot: no GPS position available")
                        return False
                    eff_lat = gps.lat
                if need_lon:
                    if math.isnan(gps.lon):
                        self.logger.error("Cannot hold current longitude on ArduPilot: no GPS position available")
                        return False
                    eff_lon = gps.lon
                if need_alt:
                    if frame in rel_frames:
                        eff_alt = gps.relative_alt
                    elif frame in msl_frames:
                        eff_alt = gps.alt
                    else:
                        self.logger.error(
                            "ArduPilot requires an explicit finite altitude for DO_REPOSITION in frame %s",
                            frame,
                        )
                        return False
                    if math.isnan(eff_alt):
                        self.logger.error("Cannot hold current altitude on ArduPilot: no GPS altitude available")
                        return False

            lat_int = int(round(eff_lat * 1e7))
            lon_int = int(round(eff_lon * 1e7))
            alt_float = float(eff_alt)
        elif is_on_px4:
            # PX4 COMMAND_INT uses INT32_MAX (2147483647) for "hold current" lat/lon and always expects AMSL z
            if frame not in rel_frames and frame not in msl_frames:
                self.logger.error(
                    "PX4 DO_REPOSITION does not support frame %s; use MAV_FRAME_GLOBAL or MAV_FRAME_GLOBAL_RELATIVE_ALT",
                    frame,
                )
                return False

            lat_int = 2147483647 if (lat_missing or both_zero) else int(round(latitude * 1e7))
            lon_int = 2147483647 if (lon_missing or both_zero) else int(round(longitude * 1e7))
            send_frame = mavutil.mavlink.MAV_FRAME_GLOBAL

            if alt_missing or (frame in rel_frames and altitude == 0.0):
                alt_float = math.nan
            elif frame in rel_frames:
                amsl = self._rel_alt_to_amsl(altitude, target_system=target_system, timeout_ack=timeout_ack)
                if amsl is None:
                    return False
                alt_float = amsl
            else:
                alt_float = float(altitude)
        else:
            # Generic MAVLink fallback
            lat_int = 0 if lat_missing else int(round(latitude * 1e7))
            lon_int = 0 if lon_missing else int(round(longitude * 1e7))
            alt_float = math.nan if alt_missing else float(altitude)

        # ArduCopter requires already being in GUIDED mode before accepting DO_REPOSITION
        if force_guided and is_on_ardupilot and is_copter:
            if self.mode(source_system=target_system) != "GUIDED":
                self.logger.info("Switching to GUIDED mode before DO_REPOSITION..")
                if not self.set_mode(mode="GUIDED", target_system=target_system, timeout_ack=timeout_ack):
                    self.logger.error("Failed to switch to GUIDED mode: aborting reposition")
                    return False

        # Set MAV_DO_REPOSITION_FLAGS_CHANGE_MODE (bit 0 = 1) if force_guided is enabled
        flags = mavutil.mavlink.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE if force_guided else 0

        # Determine param4: ArduPlane uses param4 for loiter direction (0=CW, 1=CCW),
        # while Copter/PX4 use param4 for Yaw (in radians, or NaN for default)
        if is_on_ardupilot and is_fixed_wing:
            param4 = 1.0 if ccw else 0.0
        else:
            param4 = float(yaw) if yaw is not None else math.nan

        self.master.mav.command_int_send(
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            send_frame, # coordinate frame
            mavutil.mavlink.MAV_CMD_DO_REPOSITION, # command
            0, # current (unused)
            0, # autocontinue (unused)
            float(speed), # param1: Ground speed in m/s (-1 for default)
            float(flags), # param2: Bitmask (MAV_DO_REPOSITION_FLAGS)
            float(loiter_radius), # param3: Loiter radius in m for Planes (0 for default)
            param4, # param4: Loiter direction (ArduPlane) or Yaw in rad (Copter/PX4)
            lat_int, # x: Latitude * 1e7 (INT32_MAX on PX4 to hold current)
            lon_int, # y: Longitude * 1e7 (INT32_MAX on PX4 to hold current)
            alt_float # z: Altitude in meters (AMSL on PX4)
        )

        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted:
            self.logger.info("Reposition command accepted")
        elif accepted is None: # Mission end or Timeout
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Reposition command timed out")
        else: # Refused
            self.logger.error("Reposition command failed or denied")
        return bool(accepted)

    _QUADPLANE_MODES = frozenset((
        "QSTABILIZE", "QHOVER", "QLOITER", "QLAND",
        "QRTL", "QAUTOTUNE", "QACRO", "LOITERALTQLAND",
    ))

    def _is_vtol_and_fixed_wing(self, target_system: int) -> tuple[bool, bool]:
        """Detects whether the target vehicle is a VTOL/QuadPlane or a pure Fixed-Wing.

        Note:
            On ArduPilot QuadPlanes with ``Q_MAV_TYPE = 0`` (reporting ``MAV_TYPE_FIXED_WING``),
            VTOL detection uses ``EXTENDED_SYS_STATE.vtol_state`` when available, and falls back
            to checking for active QuadPlane Q-modes if no ``EXTENDED_SYS_STATE`` has been received yet.
        """
        vtype = self.vehicle_type_int(source_system=target_system)
        vs = self.vtol_state(source_system=target_system)
        has_vtol_state = bool(not math.isnan(vs) and vs != mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED)
        in_q_mode = (
            math.isnan(vs)
            and self.mode(source_system=target_system) in self._QUADPLANE_MODES
        )
        is_vtol = (vtype in self._VTOL_MAV_TYPES) or (
            vtype == mavutil.mavlink.MAV_TYPE_FIXED_WING and (has_vtol_state or in_q_mode)
        )
        is_fixed_wing = (vtype == mavutil.mavlink.MAV_TYPE_FIXED_WING) and not is_vtol
        return is_vtol, is_fixed_wing

    def _get_home_altitude_amsl(
        self, target_system: int, timeout_ack: float|None = 2.0
    ) -> float|None:
        """Returns ``HOME_POSITION.altitude_home`` (AMSL, m), requesting it once if not cached."""
        home_alt = self.home_position(source_system=target_system).altitude_home
        if not math.isnan(home_alt):
            return float(home_alt)
        req_timeout = 2.0 if (timeout_ack is None or timeout_ack == 0) else float(timeout_ack)
        home = self.request_home_position(
            target_system=target_system,
            timeout_ack=req_timeout,
            timeout_home_reception=req_timeout,
        )
        if not math.isnan(home.altitude_home):
            return float(home.altitude_home)
        self.logger.error("HOME_POSITION unavailable: cannot convert between relative and AMSL altitude")
        return None

    def _rel_alt_to_amsl(
        self, rel_alt: float, target_system: int, timeout_ack: float|None = 2.0
    ) -> float|None:
        """Converts an altitude relative to HOME (m) into AMSL (m) using ``HOME_POSITION``."""
        home_alt = self._get_home_altitude_amsl(target_system=target_system, timeout_ack=timeout_ack)
        if home_alt is None:
            return None
        return home_alt + float(rel_alt)

    def _amsl_to_rel_alt(
        self, amsl_alt: float, target_system: int, timeout_ack: float|None = 2.0
    ) -> float|None:
        """Converts an AMSL altitude (m) into an altitude relative to HOME (m) using ``HOME_POSITION``."""
        home_alt = self._get_home_altitude_amsl(target_system=target_system, timeout_ack=timeout_ack)
        if home_alt is None:
            return None
        return float(amsl_alt) - home_alt

    def takeoff(self,
            altitude: float,
            pitch: float = 0,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Perform an automated takeoff. Make sure to arm the vehicle beforehand.

        Automatically adapts the takeoff strategy to the autopilot and vehicle type:

        - **Multirotors / VTOL / QuadPlane (ArduPilot)**: Takeoff in ``GUIDED`` mode
          (vertical takeoff; if already airborne, updates target altitude).
        - **Fixed-Wing (ArduPlane)**: Switches to ``TAKEOFF`` flight mode
          (using the autopilot's configured ``TKOFF_ALT``, ``TKOFF_LVL_PITCH``, and ``TKOFF_DIST`` parameters by default).

        Args:
            altitude (float): Target takeoff altitude in meters. Interpreted as relative to HOME by default
                (must be strictly positive), or as AMSL (Mean Sea Level) when ``is_amsl=True``.
            pitch (float): Minimum takeoff pitch angle (deg). Ignored on VTOL vertical takeoff, only written to
                ``TKOFF_LVL_PITCH`` on ArduPlane if ``update_tkoff_params=True`` and ``pitch > 0``, and only
                forwarded on PX4 Fixed-Wing when non-zero. Default: ``0``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **is_amsl (bool): If ``True``, ``altitude`` is interpreted directly as an AMSL altitude (m). If ``False`` (default), ``altitude`` is relative to HOME.
            **precision (float): Required altitude precision in meters to consider the takeoff successful. Default: ``1``.
            **timeout_ack (float|None): Timeout while waiting for command/parameter ACKs. ``0`` means no waiting (returns ``False``). ``None`` means no timeout. Default: ``2``.
            **timeout_set_mode (float|None): Timeout while waiting for the mode change. Default: ``4``.
            **timeout_takeoff (float|None): Timeout while waiting for the takeoff to complete. ``0`` means no waiting (returns the ack/mode result as ``bool``). ``None`` means no timeout. Default: ``None``.
            **update_tkoff_params (bool): Fixed-Wing (ArduPlane) only. If ``True``, overwrites ``TKOFF_ALT`` (and ``TKOFF_LVL_PITCH`` when ``pitch > 0``) on the autopilot before entering ``TAKEOFF`` mode. Default: ``False`` (does not modify autopilot parameters).

        Returns:
            bool: Takeoff result.

        Note:
            - On **PX4**, ``MAV_CMD_NAV_TAKEOFF`` expects an AMSL altitude: when ``is_amsl=False`` (default),
              it converts ``altitude`` using ``HOME_POSITION.altitude_home``.
            - On Fixed-Wing (ArduPlane), ``TAKEOFF`` mode climbs at ``TKOFF_LVL_PITCH`` to ``TKOFF_ALT`` and then
              loiters at ``TKOFF_DIST`` meters ahead of the takeoff point. By default (``update_tkoff_params=False``),
              ``takeoff()`` does **not** modify these parameters on the flight controller: make sure ``altitude`` does
              not exceed the aircraft's configured ``TKOFF_ALT`` (ArduPlane default: 50 m), otherwise waiting for
              ``altitude`` will time out once the aircraft levels off at ``TKOFF_ALT``. Pass
              ``update_tkoff_params=True`` if you explicitly want ``takeoff()`` to write ``TKOFF_ALT`` / ``TKOFF_LVL_PITCH``
              (note that ArduPilot persists parameter writes to EEPROM).
            - On Fixed-Wing (ArduPlane), make sure the aircraft is armed before calling ``takeoff()``
              (or arm right after if calling with ``timeout_takeoff=0``).
            - On VTOL / QuadPlane (ArduPlane), vertical takeoff in ``GUIDED`` mode requires the vehicle to be
              armed beforehand; ``pitch`` is ignored during vertical VTOL climb. When ``is_amsl=False``,
              ``altitude`` is interpreted as an offset above the vehicle's current position, not above HOME.
            - On **ArduCopter** with an active downward rangefinder configured as terrain source
              (``TERRAIN_FROM_RANGEFINDER``) and ``altitude`` within rangefinder range, ArduPilot interprets
              ``altitude`` as AGL above the rangefinder rather than above HOME.
        """
        self.logger.debug("Starting takeoff..")
        is_amsl = bool(kwargs.get('is_amsl', False))
        precision = kwargs.get('precision', 1)
        timeout_ack = kwargs.get('timeout_ack', 2)
        timeout_set_mode = kwargs.get('timeout_set_mode', 4)
        timeout_takeoff = kwargs.get('timeout_takeoff', None)
        update_tkoff_params = kwargs.get('update_tkoff_params', False)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to takeoff")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to takeoff")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False
        if not math.isfinite(altitude) or (not is_amsl and altitude <= 0):
            self.logger.error("Invalid takeoff altitude: %s (must be %s)", altitude, "finite" if is_amsl else "> 0")
            return False
        if not math.isfinite(pitch):
            self.logger.error("Invalid takeoff pitch: %s", pitch)
            return False

        if target_system is None:
            target_system = self.master.target_system

        _, _, relative_alt, current_amsl = self.position_gps(source_system=target_system)
        if math.isnan(relative_alt) or (is_amsl and math.isnan(current_amsl)):
            self.logger.error("No position received: impossible to takeoff with safety")
            return False

        autopilot = self.autopilot_int(source_system=target_system)
        is_ardupilot = (autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        is_px4 = (autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4)
        is_vtol, is_fixed_wing = self._is_vtol_and_fixed_wing(target_system)

        goto_sent = False
        target_rel_alt = float(altitude)
        target_amsl: float|None = float(altitude) if is_amsl else None
        cmd_alt = float(altitude)

        if is_px4:
            if not is_amsl:
                target_amsl = self._rel_alt_to_amsl(altitude, target_system=target_system, timeout_ack=timeout_ack)
                if target_amsl is None:
                    return False

            m = self.get_msg(
                msg_type="EXTENDED_SYS_STATE",
                source_system=target_system
            )
            already_airborne = bool(
                m and (
                    m.landed_state == mavutil.mavlink.MAV_LANDED_STATE_IN_AIR
                    or m.landed_state == mavutil.mavlink.MAV_LANDED_STATE_TAKEOFF
                )
            )
            if already_airborne:
                self.logger.info(
                    "PX4 vehicle already airborne: updating target altitude to %.2f m AMSL via DO_REPOSITION..",
                    target_amsl,
                )
                self.master.mav.command_int_send(
                    target_system,
                    mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
                    mavutil.mavlink.MAV_FRAME_GLOBAL,
                    mavutil.mavlink.MAV_CMD_DO_REPOSITION,
                    0,  # current
                    0,  # autocontinue
                    -1.0,  # param1: default groundspeed
                    float(mavutil.mavlink.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE),  # param2: switch to LOITER
                    0.0,  # param3: reserved
                    math.nan,  # param4: keep current yaw
                    2147483647,  # x (INT32_MAX): hold current latitude
                    2147483647,  # y (INT32_MAX): hold current longitude
                    target_amsl,  # z: target altitude AMSL (m)
                )
                accepted = self.wait_command_ack(
                    command=mavutil.mavlink.MAV_CMD_DO_REPOSITION,
                    source_system=target_system,
                    timeout=timeout_ack
                )
                if accepted is None:
                    if self.mission_ended:
                        self.logger.critical("End of mission")
                    else:
                        self.logger.critical("Takeoff altitude update failed: ack timeout")
                    return False
                elif not accepted:
                    self.logger.error("Takeoff altitude update failed: refused")
                    return False
                goto_sent = True
            else:
                effective_pitch = float(pitch) if (is_fixed_wing and pitch != 0) else math.nan
                self.logger.info(
                    "Sending PX4 takeoff request to %s: (alt_amsl=%.2f m, pitch=%s)..",
                    target_system, target_amsl, effective_pitch,
                )
                self.master.mav.command_long_send(
                    target_system,
                    mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                    0,  # confirmation
                    effective_pitch,  # param1: pitch (FW only; NaN otherwise)
                    math.nan,  # param2: unused
                    math.nan,  # param3: unused
                    math.nan,  # param4: yaw (NaN = keep current heading; 0 forces GUIDED_COURSE North on FW)
                    math.nan,  # param5: latitude (NaN = current)
                    math.nan,  # param6: longitude (NaN = current)
                    target_amsl,  # param7: target altitude AMSL (m)
                )
                accepted = self.wait_command_ack(
                    command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                    source_system=target_system,
                    timeout=timeout_ack
                )
                if accepted is None:
                    if self.mission_ended:
                        self.logger.critical("End of mission")
                    else:
                        self.logger.critical("Takeoff failed: ack timeout")
                    return False
                elif not accepted:
                    self.logger.error("Takeoff failed: refused")
                    return False
                goto_sent = True
        elif is_ardupilot and is_fixed_wing:
            if is_amsl:
                rel_from_amsl = self._amsl_to_rel_alt(target_amsl, target_system=target_system, timeout_ack=timeout_ack)
                if rel_from_amsl is None:
                    return False
                if rel_from_amsl <= 0:
                    self.logger.error(
                        "Invalid AMSL takeoff altitude %.2f m: resolved relative altitude %.2f m must be > 0",
                        target_amsl, rel_from_amsl,
                    )
                    return False
                cmd_alt = rel_from_amsl
                target_rel_alt = rel_from_amsl

            if update_tkoff_params:
                if pitch < 0:
                    self.logger.error("Invalid Fixed-Wing takeoff pitch: %s (must be >= 0)", pitch)
                    return False

                if not self.write_parameter(
                    parameter="TKOFF_ALT",
                    value=float(cmd_alt),
                    target_system=target_system,
                    timeout_ack=timeout_ack
                ):
                    self.logger.error("Failed to set TKOFF_ALT parameter: takeoff aborted")
                    return False

                if pitch > 0:
                    if not self.write_parameter(
                        parameter="TKOFF_LVL_PITCH",
                        value=float(pitch),
                        target_system=target_system,
                        timeout_ack=timeout_ack
                    ):
                        self.logger.error("Failed to set TKOFF_LVL_PITCH parameter: takeoff aborted")
                        return False
            elif pitch != 0:
                self.logger.warning(
                    "Fixed-Wing takeoff uses the autopilot's configured TKOFF_ALT and TKOFF_LVL_PITCH "
                    "(pitch=%s not written; pass update_tkoff_params=True to overwrite them)",
                    pitch,
                )

            # ArduPlane fixed-wing rejects COMMAND_LONG(MAV_CMD_NAV_TAKEOFF); use TAKEOFF mode
            expected_mode = "TAKEOFF"
            if self.mode(source_system=target_system) != expected_mode:
                self.logger.info("Switching to TAKEOFF mode for Fixed-Wing takeoff..")
                mod_changed = self.set_mode(
                    mode=expected_mode,
                    target_system=target_system,
                    timeout_ack=timeout_ack,
                    timeout_set_mode=timeout_set_mode
                )
                if not mod_changed:
                    self.logger.critical("Takeoff aborted")
                    return False

            goto_sent = True
        else:
            expected_mode = "GUIDED"
            # Find the correct flight mode
            if is_ardupilot:
                if is_vtol and pitch != 0:
                    self.logger.warning("Pitch parameter (%s) is ignored for VTOL vertical takeoff", pitch)
                if self.mode(source_system=target_system) != expected_mode:
                    self.logger.warning("Mode %s != GUIDED", self.mode(source_system=target_system))
                    mod_changed = self.set_mode(
                        mode=expected_mode,
                        target_system=target_system,
                        timeout_ack=timeout_ack,
                        timeout_set_mode=timeout_set_mode
                    )
                    if not mod_changed:
                        self.logger.critical("Takeoff aborted")
                        return False
            else:
                self.logger.info("No mode check: device is not running ArduPilot")

            m = self.get_msg(
                msg_type="EXTENDED_SYS_STATE",
                source_system=target_system
            )
            already_airborne = bool(
                m and (
                    m.landed_state == mavutil.mavlink.MAV_LANDED_STATE_IN_AIR
                    or m.landed_state == mavutil.mavlink.MAV_LANDED_STATE_TAKEOFF
                )
            )
            if already_airborne and (is_vtol or pitch == 0):
                # Send an upward goto when already airborne (vertical climb on Copter / VTOL)
                self.logger.info("Vehicle already in the air: sending goto request instead of normal takeoff..")
                current_lat, current_lon, _, _ = self.position_gps(source_system=target_system)
                goto_frame = (
                    mavutil.mavlink.MAV_FRAME_GLOBAL_INT
                    if is_amsl
                    else mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
                )
                self.master.mav.set_position_target_global_int_send(
                    self.time_boot_ms & 0xFFFFFFFF, # time_boot_ms
                    target_system, # target_system
                    mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
                    goto_frame, # coordinate_frame
                    0b110111111000, # type_mask
                    int(current_lat * 1e7), # lat_int
                    int(current_lon * 1e7), # lon_int
                    float(target_amsl if is_amsl else altitude), # altitude (AMSL or relative)
                    0,0,0, # vx, vy, vz
                    0,0,0, # afx, afy, afz
                    0,0 # yaw, yaw_rate
                )
                goto_sent = True

            else:
                if is_amsl:
                    if is_ardupilot and is_vtol:
                        # QuadPlane::do_user_takeoff() offsets upward from current_loc rather than HOME
                        cmd_alt = target_amsl - current_amsl
                        if cmd_alt <= 0:
                            self.logger.error(
                                "Invalid AMSL takeoff altitude %.2f m: must be above current altitude %.2f m",
                                target_amsl, current_amsl,
                            )
                            return False
                    else:
                        rel_from_amsl = self._amsl_to_rel_alt(
                            target_amsl, target_system=target_system, timeout_ack=timeout_ack
                        )
                        if rel_from_amsl is None:
                            return False
                        if rel_from_amsl <= 0:
                            self.logger.error(
                                "Invalid AMSL takeoff altitude %.2f m: resolved relative altitude %.2f m must be > 0",
                                target_amsl, rel_from_amsl,
                            )
                            return False
                        cmd_alt = rel_from_amsl
                        target_rel_alt = rel_from_amsl
                elif is_ardupilot and is_vtol:
                    # QuadPlane::do_user_takeoff() offsets upward from current_loc rather than HOME
                    start_rel_alt = self.position_gps(source_system=target_system).relative_alt
                    if not math.isnan(start_rel_alt):
                        target_rel_alt = start_rel_alt + float(altitude)

                effective_pitch = 0 if (is_ardupilot and is_vtol) else pitch
                self.logger.info("Sending takeoff request to %s: (alt, pitch): (%s, %s)..", target_system, cmd_alt, effective_pitch)
                self.master.mav.command_long_send(
                    target_system, # target_system
                    mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, # command
                    0, # confirmation
                    effective_pitch, # param1 (Pitch)
                    0,0, # params2-3 (unused)
                    0, #param4 (Yaw)
                    0, # param5 (Latitude)
                    0, # param6 (Longitude)
                    cmd_alt # param7 (Altitude)
                )
                accepted = self.wait_command_ack(
                    command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                    source_system=target_system,
                    timeout=timeout_ack
                )
                if accepted is None: # End of mission or Timeout
                    if self.mission_ended:
                        self.logger.critical("End of mission")
                    else:
                        self.logger.critical("Takeoff failed: ack timeout")
                    return False
                elif not accepted: # Refused
                    self.logger.error("Takeoff failed: refused")
                    return False

        def _altitude_reached(rel_alt: float, amsl_alt: float) -> bool:
            if is_px4 or is_amsl:
                if is_fixed_wing:
                    return amsl_alt >= target_amsl - precision
                return abs(amsl_alt - target_amsl) < precision
            if is_ardupilot and is_fixed_wing:
                return rel_alt >= target_rel_alt - precision
            return abs(rel_alt - target_rel_alt) < precision

        _, _, relative_alt, current_amsl = self.position_gps(source_system=target_system)
        if _altitude_reached(relative_alt, current_amsl):
            self.logger.info("Takeoff succeeded")
            return True

        if timeout_takeoff == 0:
            self.logger.warning("Vehicle accepted the takeoff but has not taken off yet")
            return True

        # Wait for correct positioning
        start_time = time.monotonic()
        seen_takeoff_state = False
        while True:
            if self.mission_ended:
                self.logger.critical("Mission stopped: stopping wait for takeoff completion")
                return False

            _, _, relative_alt, current_amsl = self.position_gps(source_system=target_system)
            if _altitude_reached(relative_alt, current_amsl):
                self.logger.info("Altitude reached: stopping wait for takeoff completion")
                return True

            if is_ardupilot and not is_fixed_wing and not goto_sent:
                ls = self.landed_state(source_system=target_system)
                if ls == mavutil.mavlink.MAV_LANDED_STATE_TAKEOFF:
                    seen_takeoff_state = True
                elif seen_takeoff_state and ls == mavutil.mavlink.MAV_LANDED_STATE_IN_AIR:
                    self.logger.info("Takeoff completed (EXTENDED_SYS_STATE: TAKEOFF -> IN_AIR)")
                    return True

            if not goto_sent and not is_vtol:
                if not self.mission_ended and self.allow_actions:
                    m = self.get_msg(
                        msg_type="EXTENDED_SYS_STATE",
                        source_system=target_system
                    )
                    # pitch==0 means that you want to takeoff vertically, MAV_LANDED_STATE_IN_AIR means takeoff is complete
                    if pitch == 0 and m and m.landed_state == mavutil.mavlink.MAV_LANDED_STATE_IN_AIR:
                        self.logger.info("Sending goto repositioning request to %s. alt: %s..", target_system, altitude)
                        current_lat, current_lon, _, _ = self.position_gps(source_system=target_system)
                        goto_frame = (
                            mavutil.mavlink.MAV_FRAME_GLOBAL_INT
                            if is_amsl
                            else mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
                        )
                        self.master.mav.set_position_target_global_int_send(
                            self.time_boot_ms & 0xFFFFFFFF, # time_boot_ms
                            target_system, # target_system
                            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
                            goto_frame, # coordinate_frame
                            0b110111111000, # type_mask
                            int(current_lat * 1e7), # lat_int
                            int(current_lon * 1e7), # lon_int
                            float(target_amsl if is_amsl else altitude), # altitude (AMSL or relative)
                            0,0,0, # vx, vy, vz
                            0,0,0, # afx, afy, afz
                            0,0 # yaw, yaw_rate
                        )
                        goto_sent = True

            if timeout_takeoff is not None and start_time + timeout_takeoff < time.monotonic():
                self.logger.critical("Timeout: stopping wait for takeoff completion")
                return False

            if is_ardupilot:
                if self.mode(source_system=target_system) != expected_mode:
                    self.logger.warning("Mode changed: stopping wait for takeoff completion")
                    return False

            time.sleep(0.05)

    def land(self,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Perform an automated landing.

        Automatically adapts the landing strategy to the autopilot and vehicle type:

        - **Multirotors (ArduCopter)**: Switches to ``LAND`` flight mode and waits for touchdown and disarm.
        - **VTOL / QuadPlane (ArduPlane)**: Switches to ``QLAND`` flight mode (vertical descent) and waits for touchdown and disarm.
          Detected via ``MAV_TYPE_VTOL_*`` or a non-undefined ``EXTENDED_SYS_STATE.vtol_state`` (for QuadPlanes reporting ``MAV_TYPE_FIXED_WING``).
        - **Fixed-Wing (ArduPlane)**: Triggers the mission landing sequence via ``do_land_start()`` (``MAV_CMD_DO_LAND_START`` -> ``AUTO`` mode).
          If no ``MAV_CMD_DO_LAND_START`` sequence is present in the mission, falls back to ``AUTOLAND`` flight mode (ArduPlane 4.6+), then waits for touchdown and disarm.
        - **PX4 (Multirotor / Fixed-Wing / VTOL)**: Sends ``MAV_CMD_NAV_LAND`` (which handles vertical landing,
          automatic VTOL back-transition, and emergency fallback to ``DESCEND`` when local position is unavailable),
          confirms entry into ``LAND`` / ``DESCEND``, and waits for touchdown and auto-disarm (``COM_DISARM_LAND``).

        Args:
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): Timeout while waiting for the ack. Default: 2.
            **timeout_set_mode (float|None): Timeout while waiting for the mode change. Default: 3.
            **timeout_land (float|None): Timeout while waiting for the landing (motors disarmed) to complete. 0 skips waiting (returns False). None means no timeout. Default: None.

        Returns:
            bool: Result of the operation.

        Note:
            - On **PX4**, automatic disarm after touchdown depends on the ``COM_DISARM_LAND`` parameter (default: 2 s).
              If ``COM_DISARM_LAND`` is disabled (``<= 0``), waiting for disarm will time out.
            - On Fixed-Wing (ArduPlane), mission-based landing requires a ``MAV_CMD_DO_LAND_START`` item followed by
              a landing sequence (ending with ``MAV_CMD_NAV_LAND``) in the uploaded mission. Without one, ``land()``
              falls back to ArduPlane's ``AUTOLAND`` mode (requires ArduPlane 4.6+, aircraft airborne, and a captured
              takeoff direction).
            - On Fixed-Wing (ArduPlane), automatic disarm after touchdown depends on the ``LAND_DISARMDELAY`` parameter
              (default: 20 s). If ``LAND_DISARMDELAY`` is set to 0, the aircraft will not auto-disarm on landing and
              waiting for disarm will time out unless handled accordingly.
            - On VTOL / QuadPlane, if you prefer to execute a planned mission landing (e.g., ``NAV_VTOL_LAND``)
              instead of vertical ``QLAND`` at the current position, call ``do_land_start()`` directly.
            - Not supported on **Rover / Boat** vehicles (returns ``False``; use ``loiter_here()`` or
              ``set_mode("HOLD")`` to stop).
        """
        self.logger.info("Landing..")
        timeout_ack = kwargs.get('timeout_ack', 2)
        timeout_set_mode = kwargs.get('timeout_set_mode', 3)
        timeout_land = kwargs.get('timeout_land', None)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to land")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to land")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        autopilot = self.autopilot_int(source_system=target_system)
        is_ardupilot = (autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        is_px4 = (autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4)
        if not is_ardupilot and not is_px4:
            self.logger.error("Landing not implemented for autopilot %s", autopilot)
            return False
        if self.vehicle_type_int(source_system=target_system) in self._ROVER_MAV_TYPES:
            self.logger.error("Landing is not supported on Rover/Boat vehicles (use loiter_here() or set_mode('HOLD') instead)")
            return False

        # PX4 AUTO.LAND = (4, 6), AUTO.DESCEND = (4, 20) (force-fallback when local position is unavailable)
        px4_land_modes = ((4, 6), (4, 20))

        if is_px4:
            expected_mode = "LAND/DESCEND"
            self.master.mav.command_long_send(
                target_system,
                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
                mavutil.mavlink.MAV_CMD_NAV_LAND,
                0,  # confirmation
                math.nan, math.nan, math.nan, math.nan,  # param1-4 (abort alt, land mode, unused, yaw)
                math.nan, math.nan, math.nan,  # param5-7 (lat, lon, alt: land at current position)
            )
            accepted = self.wait_command_ack(
                command=mavutil.mavlink.MAV_CMD_NAV_LAND,
                source_system=target_system,
                timeout=timeout_ack,
            )
            if accepted is None:
                if self.mission_ended:
                    self.logger.critical("End of mission")
                else:
                    self.logger.critical("Landing failed: ack timeout")
                return False
            elif not accepted:
                self.logger.error("Landing failed: refused")
                return False

            if timeout_set_mode != 0:
                mode_deadline = None if timeout_set_mode is None else (time.monotonic() + float(timeout_set_mode))
                while True:
                    if self.mission_ended:
                        self.logger.critical("Mission stopped: stopping wait for LAND mode")
                        return False
                    cur_px4_mode = (
                        self.custom_main_mode(source_system=target_system),
                        self.custom_sub_mode(source_system=target_system),
                    )
                    if cur_px4_mode in px4_land_modes or self.motors_disarmed(source_system=target_system):
                        break
                    if mode_deadline is not None and time.monotonic() > mode_deadline:
                        self.logger.critical("Landing failed: PX4 did not enter LAND or DESCEND mode")
                        return False
                    time.sleep(0.05)
        else:
            is_vtol, is_fixed_wing = self._is_vtol_and_fixed_wing(target_system)

            if is_vtol:
                expected_mode = "QLAND"
                if not self.set_mode(
                    mode=expected_mode,
                    target_system=target_system,
                    timeout_ack=timeout_ack,
                    timeout_set_mode=timeout_set_mode
                ):
                    self.logger.critical("Landing failed")
                    return False
            elif is_fixed_wing:
                if self.do_land_start(target_system=target_system, timeout_ack=timeout_ack):
                    expected_mode = "AUTO"
                    if timeout_set_mode != 0:
                        if not self.wait_mode_changed(
                            mode=expected_mode,
                            source_system=target_system,
                            timeout=timeout_set_mode
                        ):
                            self.logger.critical("Landing failed: vehicle did not enter AUTO mode after DO_LAND_START")
                            return False
                else:
                    if self.mission_ended:
                        self.logger.critical("Mission stopped: Unable to land")
                        return False
                    self.logger.warning("DO_LAND_START unavailable or refused: falling back to AUTOLAND mode..")
                    expected_mode = "AUTOLAND"
                    if not self.set_mode(
                        mode=expected_mode,
                        target_system=target_system,
                        timeout_ack=timeout_ack,
                        timeout_set_mode=timeout_set_mode
                    ):
                        self.logger.critical("Landing failed")
                        return False
            else:
                expected_mode = "LAND"
                if not self.set_mode(
                    mode=expected_mode,
                    target_system=target_system,
                    timeout_ack=timeout_ack,
                    timeout_set_mode=timeout_set_mode
                ):
                    self.logger.critical("Landing failed")
                    return False

        if timeout_land == 0:
            self.logger.warning("Null timeout: not waiting for landing")
            return False

        self.logger.info("Waiting for landing (mode: %s)..", expected_mode)
        start_time = time.monotonic()
        while True:
            disarmed = self.motors_disarmed(source_system=target_system)
            if self.mission_ended:
                self.logger.critical("Mission stopped: stopping wait for landing")
                return False

            if disarmed:
                self.logger.info("Drone disarmed: stopping wait for landing")
                return True

            if is_ardupilot:
                if self.mode(source_system=target_system) != expected_mode:
                    self.logger.error("Mode changed: stopping wait for landing")
                    return False
            elif is_px4:
                cur_px4_mode = (
                    self.custom_main_mode(source_system=target_system),
                    self.custom_sub_mode(source_system=target_system),
                )
                if cur_px4_mode not in px4_land_modes:
                    self.logger.error("Mode changed: stopping wait for landing")
                    return False

            if timeout_land is not None and time.monotonic() > start_time + timeout_land:
                self.logger.error("Timeout: stopping wait for landing")
                return bool(disarmed)
            time.sleep(0.05)

    def vtol_transition(self,
            state: int,
            force_immediate: bool = False,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Requests a VTOL transition between Multicopter (MC) and Fixed-Wing (FW) states using ``MAV_CMD_DO_VTOL_TRANSITION``.

        Args:
            state (int): Target ``MAV_VTOL_STATE``. Only ``MAV_VTOL_STATE_MC`` or ``MAV_VTOL_STATE_FW`` are allowed.
            force_immediate (bool): Sets ``param2 = 1`` to force an immediate/emergency transition (PX4 quadchute). Ignored on ArduPilot QuadPlane. Default: False.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): ACK wait timeout in seconds. 0 means no wait (returns False). None means no timeout. Default: 2.
            **timeout_transition (float|None): Timeout in seconds while waiting for ``vtol_state()`` to reach ``state`` after ACK acceptance. 0 skips waiting (returns True once ACK is accepted). None means no timeout. Default: 0.

        Returns:
            bool: True if the transition command was accepted (and completed if ``timeout_transition != 0``), False otherwise.

        Note:
            - On ArduPlane (QuadPlane), this command is only accepted while in ``AUTO`` flight mode.
              Outside ``AUTO`` mode, QuadPlane transitions are performed by switching between Q-modes (e.g., ``QLOITER``)
              and fixed-wing modes (e.g., ``FBWA``, ``CRUISE``, ``GUIDED``).
            - On PX4, this command is supported across modes and ``force_immediate=True`` triggers an immediate transition (use with caution depending on airspeed and flight envelope).
        """
        self.logger.info("Requesting VTOL transition (state=%s)..", state)
        timeout_ack = kwargs.get('timeout_ack', 2)
        timeout_transition = kwargs.get('timeout_transition', 0)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to perform VTOL transition")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to perform VTOL transition")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if timeout_transition is not None and (not math.isfinite(timeout_transition) or timeout_transition < 0):
            self.logger.error("Invalid timeout_transition: %s (must be >= 0 or None)", timeout_transition)
            return False

        # Strictly validate target VTOL state (only MC=3 and FW=4 int enum values are valid)
        if isinstance(state, bool) or not isinstance(state, int) or state not in (
            mavutil.mavlink.MAV_VTOL_STATE_MC,
            mavutil.mavlink.MAV_VTOL_STATE_FW,
        ):
            self.logger.error(
                "Invalid VTOL transition target state: %s (only MAV_VTOL_STATE_MC or MAV_VTOL_STATE_FW are allowed)",
                state,
            )
            return False
        target_state = state

        if target_system is None:
            target_system = self.master.target_system

        is_ardupilot = (self.autopilot_int(source_system=target_system) == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        param2 = 1 if force_immediate else 0
        if is_ardupilot:
            if force_immediate:
                self.logger.warning("force_immediate (param2) is ignored on ArduPilot QuadPlane")
                param2 = 0
            cur_mode = self.mode(source_system=target_system)
            if cur_mode != "AUTO":
                self.logger.warning(
                    "ArduPlane QuadPlane only accepts MAV_CMD_DO_VTOL_TRANSITION in AUTO mode (current mode: %s)",
                    cur_mode,
                )

        self.master.mav.command_long_send(
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_CMD_DO_VTOL_TRANSITION, # command
            0, # confirmation
            float(target_state), # param1 (MAV_VTOL_STATE_MC or MAV_VTOL_STATE_FW)
            float(param2), # param2 (0=normal, 1=force immediate on PX4)
            0,0,0,0,0 # param3-7 (unused)
        )

        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_DO_VTOL_TRANSITION,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted is None: # Mission end or timeout
            if self.mission_ended:
                self.logger.critical("Mission ended")
            else:
                self.logger.critical("DO_VTOL_TRANSITION timed out")
            return False
        elif not accepted: # Refused
            self.logger.error("DO_VTOL_TRANSITION failed or refused")
            return False

        self.logger.info("VTOL transition accepted (target state: %s)", mavutil.mavlink.enums["MAV_VTOL_STATE"][target_state].name)

        if timeout_transition == 0:
            return True

        self.logger.info("Waiting for VTOL transition to complete..")
        start_time = time.monotonic()
        while True:
            if self.mission_ended:
                self.logger.critical("Mission stopped: stopping wait for VTOL transition")
                return False

            if self.vtol_state(source_system=target_system) == target_state:
                self.logger.info("VTOL transition completed")
                return True

            if timeout_transition is not None and time.monotonic() > start_time + timeout_transition:
                self.logger.error("Timeout: stopping wait for VTOL transition")
                return False

            time.sleep(0.05)

    def return_to_launch(self,
            target_system: int|None = None,
            use_qrtl: bool = True,
            **kwargs
        ) -> bool:
        """Send a Return-To-Launch (RTL / QRTL) request.

        - **VTOL / QuadPlane (ArduPlane)** (``use_qrtl=True``): Switches to ``QRTL`` flight mode
          so the vehicle flies back to HOME (or the nearest Rally Point) and performs an automatic vertical VTOL landing.
        - **Multirotors (ArduCopter), Fixed-Wing (ArduPlane), PX4, or QuadPlane** (``use_qrtl=False``): standard RTL.

        Args:
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            use_qrtl (bool): On ArduPlane VTOL / QuadPlane, use ``QRTL`` mode instead of ``MAV_CMD_NAV_RETURN_TO_LAUNCH``. Default: ``True``.
            **timeout_ack (float|None): ACK waiting timeout. Default: ``2``.
            **timeout_set_mode (float|None): Mode change wait timeout used when switching to ``QRTL`` on QuadPlane (or confirming ``RTL`` on ArduPlane). Default: ``4``.

        Returns:
            bool: Result of the request.

        Note:
            - On ArduPlane QuadPlane, standard RTL (``use_qrtl=False``) circles indefinitely above HOME unless
              ``Q_RTL_MODE`` is configured otherwise, whereas ``QRTL`` (``use_qrtl=True``) returns and lands vertically.
            - On **ArduPlane** (Fixed-Wing / QuadPlane), ``MAV_CMD_NAV_RETURN_TO_LAUNCH`` unconditionally returns
              ``MAV_RESULT_ACCEPTED`` even if ``plane.set_mode(RTL)`` fails; ``return_to_launch()`` therefore
              confirms ``RTL`` mode via ``wait_mode_changed()`` (when ``timeout_set_mode != 0``).
        """
        self.logger.debug("RTL..")
        timeout_ack = kwargs.get('timeout_ack', 2)
        timeout_set_mode = kwargs.get('timeout_set_mode', 4)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to RTL")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to RTL")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        is_ardupilot = (self.autopilot_int(source_system=target_system) == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        is_vtol, is_fixed_wing = self._is_vtol_and_fixed_wing(target_system)

        if is_ardupilot and is_vtol and use_qrtl:
            self.logger.info("Switching VTOL/QuadPlane to QRTL mode..")
            if self.set_mode(
                mode="QRTL",
                target_system=target_system,
                timeout_ack=timeout_ack,
                timeout_set_mode=timeout_set_mode
            ):
                self.logger.info("QRTL started")
                return True
            self.logger.error("QRTL failed")
            return False

        self.master.mav.command_long_send(
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, # command
            0, # confirmation
            0,0,0,0,0,0,0 # param1-7 (unused)
        )

        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted:
            if is_ardupilot and (is_vtol or is_fixed_wing) and timeout_set_mode != 0:
                if not self.wait_mode_changed(mode="RTL", source_system=target_system, timeout=timeout_set_mode):
                    self.logger.error("RTL ACK accepted on ArduPlane, but vehicle did not enter RTL mode")
                    return False
            self.logger.info("RTL started")
        elif accepted is None: # Mission end or timeout
            if self.mission_ended:
                self.logger.critical("Mission ended")
            else:
                self.logger.critical("RTL timed out")
        else: # Refused
            self.logger.error("RTL failed")
        return bool(accepted)

    def _can_follow(self) -> bool:
        """Checks whether the connected vehicle supports ``FOLLOW`` (ArduPilot) or ``FOLLOWME`` (PX4 MC) mode."""
        autopilot = self.autopilot_int()
        if autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
            return True
        if autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4:
            vtype = self.vehicle_type_int()
            if vtype in self._COPTER_MAV_TYPES or (
                vtype in self._VTOL_MAV_TYPES
                and self.vtol_state() != mavutil.mavlink.MAV_VTOL_STATE_FW
            ):
                return True
            self.logger.error("PX4 FOLLOWME mode is only supported on Multirotor / VTOL in MC state")
            return False
        self.logger.error("FOLLOW is only supported on ArduPilot and PX4 Multirotors")
        return False

    def do_follow_with_takeoff(self, target_system: int):
        """Follow a moving vehicle (+ takeoff). Supported on ArduPilot and PX4 Multirotors.

        Args:
            target_system (int): MAVLink ID of the vehicle to follow.

        Note:
            Takes off to 5 m and then delegates to :meth:`do_follow`. Make sure the vehicle is armed beforehand.
            On ArduPilot, requires ``FOLL_ENABLE = 1`` and ``FOLL_SYSID = 0`` (or this GCS's ``source_system``) on the follower.
        """
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to follow")
            return
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to follow")
            return
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return

        if not self._can_follow():
            return
        takeoff_succeded = self.takeoff(altitude=5)
        if not takeoff_succeded:
            return
        self.do_follow(target_system=target_system)

    def do_follow(self, target_system: int):
        """Follow a moving vehicle using ``FOLLOW_TARGET``. Supported on ArduPilot and PX4 Multirotors.

        Args:
            target_system (int): MAVLink ID of the vehicle to follow.

        Note:
            - **ArduPilot**: Switches to ``FOLLOW`` mode (requires ``FOLL_ENABLE = 1`` and ``FOLL_SYSID = 0`` or
              this GCS's ``source_system`` on the follower).
            - **PX4**: Supported on Multirotors (and VTOL in MC state); switches to ``FOLLOWME``
              (``AUTO.FOLLOW_TARGET``) and streams ``FOLLOW_TARGET`` (``lat``, ``lon``, ``alt``, ``vel``).
              The vehicle must already be armed/airborne (``FOLLOWME`` does not permit arming on PX4).
            - Acceleration is intentionally left unset since ``SCALED_IMU`` contains body-frame specific force
              (including gravity) rather than NED linear acceleration.
            - Blocks until ``mission_ended`` is ``True``, ``allow_actions`` becomes ``False``, or the vehicle
              leaves ``FOLLOW`` / ``FOLLOWME`` mode. Exiting via ``mission_ended`` or ``allow_actions`` does not
              send a mode change (switch mode explicitly afterwards if needed, e.g. ``set_mode("GUIDED")``,
              ``set_mode("LOITER")``, or ``land()``).
        """
        self.logger.debug("Following..")
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to follow")
            return
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to follow")
            return
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return

        if not self._can_follow():
            return
        is_px4 = (self.autopilot_int() == mavutil.mavlink.MAV_AUTOPILOT_PX4)
        self.logger.info("Initializing %s..", "FOLLOWME" if is_px4 else "FOLLOW")

        rate = max(10, self.data_init["pos_rate"]) # Minimum 10 Hz
        self.set_msg_rate(
            msg_type="GLOBAL_POSITION_INT",
            rate=rate,
            target_system=target_system
        )
        self.set_msg_rate(
            msg_type="ATTITUDE_QUATERNION",
            rate=rate,
            target_system=target_system
        )
        self.set_msg_rate(
            msg_type="ATTITUDE",
            rate=rate,
            target_system=target_system
        )

        self.logger.info("Waiting for GPS..")
        while self.get_msg(
            msg_type="GLOBAL_POSITION_INT",
            source_system=target_system
        ) is None:
            if self.mission_ended:
                self.logger.critical("Mission stopped: follow stopped")
                return
            time.sleep(0.05)
        self.logger.info("GPS received")

        if self.mission_ended:
            self.logger.critical("Mission stopped: follow stopped")
            return

        if is_px4:
            follow_mode_name = "FOLLOWME"
            mod_changed = self.set_mode(mode=follow_mode_name)
        else:
            follow_mode_name = "FOLLOW"
            mode_mapping = self.mode_mapping()
            if mode_mapping is None or "FOLLOW" not in mode_mapping:
                mode_id = 23 # Do not change; works on ArduCopter
            else:
                mode_id = mode_mapping["FOLLOW"]
            mod_changed = self.set_mode(mode=mode_id)

        if not mod_changed:
            self.logger.critical("Mission stopped: Mode isn't %s", follow_mode_name)
            return

        self.logger.info("Follow started")

        while True:
            if self.mission_ended or not self.allow_actions:
                self.logger.critical("Mission stopped: follow stopped")
                return
            if (self.mode() != follow_mode_name) if is_px4 else (self.custom_mode() != mode_id):
                self.logger.error("Mode != %s: follow stopped", follow_mode_name)
                return

            global_position_int = self.get_msg(
                msg_type="GLOBAL_POSITION_INT",
                source_system=target_system,
                max_age=1.0
            )
            if global_position_int is None:
                self.logger.warning("Target GPS data lost or stale (>1s): skipping follow_target_send")
                time.sleep(0.1)
                continue

            lat = global_position_int.lat
            lon = global_position_int.lon
            alt = global_position_int.alt / 1000
            vx = global_position_int.vx / 100
            vy = global_position_int.vy / 100
            vz = global_position_int.vz / 100

            est_capabilities = 1 | 2

            attitude_quaternion = self.get_msg(
                msg_type="ATTITUDE_QUATERNION",
                source_system=target_system,
                max_age=0.5
            )
            attitude = self.get_msg(
                msg_type="ATTITUDE",
                source_system=target_system,
                max_age=0.5
            )

            if attitude_quaternion and attitude:
                q1 = attitude_quaternion.q1
                q2 = attitude_quaternion.q2
                q3 = attitude_quaternion.q3
                q4 = attitude_quaternion.q4
                rollspeed = attitude.rollspeed
                pitchspeed = attitude.pitchspeed
                yawspeed = attitude.yawspeed
                est_capabilities |= 8
            else:
                q1, q2, q3, q4 = 0, 0, 0, 0
                rollspeed, pitchspeed, yawspeed = 0, 0, 0

            self.master.mav.follow_target_send(
                self.time_boot_ms,  # timestamp (ms)
                est_capabilities, # est_capabilities (indicating which data is sent)
                lat, # Latitude (WGS84) (degE7)
                lon, # Longitude (WGS84) (degE7)
                alt, # Altitude (MSL) (m)
                [vx, vy, vz], # vel (m/s)
                [0, 0, 0], # acc (unused)
                [q1, q2, q3, q4], # attitude_q
                [rollspeed, pitchspeed, yawspeed], # rates
                [0, 0, 0], # position cov
                0 # custom_state
            )
            time.sleep(0.1) # 10 Hz

    def send_landing_target(self,
            x: float,
            y: float,
            z: float,
            frame: int|None = None
        ):
        """Sends a precision landing target observation via ``LANDING_TARGET`` (``position_valid=1``).

        Args:
            x (float): X coordinate in meters (in ``frame``: Front ``+`` / Back ``-`` in ``BODY_FRD``; North in ``LOCAL_NED``).
            y (float): Y coordinate in meters (in ``frame``: Right ``+`` / Left ``-`` in ``BODY_FRD``; East in ``LOCAL_NED``).
            z (float): Z coordinate in meters (in ``frame``: Down ``+`` / Up ``-``).
            frame (int|None): ``MAV_FRAME`` coordinate frame. When ``None`` (default), automatically selects
                ``MAV_FRAME_LOCAL_NED`` on PX4 and ``MAV_FRAME_BODY_FRD`` on ArduPilot/other autopilots.

        Note:
            - On **ArduPilot**, ``MAV_FRAME_BODY_FRD`` (default) and ``MAV_FRAME_LOCAL_FRD`` are supported
              (relative offset from the vehicle); passing ``(0, 0, 0)`` logs a warning and skips sending
              because ArduPilot silently drops zero-distance observations.
            - On **PX4**, ``LANDING_TARGET`` with ``position_valid=1`` only supports ``MAV_FRAME_LOCAL_NED``
              (absolute target position in the local EKF origin frame; any other frame is dropped by PX4).
        """
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to send a landing target")
            return
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to send a landing target")
            return
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return
        for label, val in (("x", x), ("y", y), ("z", z)):
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
                self.logger.error("Invalid %s for send_landing_target(): %s", label, val)
                return

        self.logger.debug("Sending landing target..")
        autopilot = self.autopilot_int()
        is_ardupilot = (autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        is_px4 = (autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4)

        if frame is None:
            frame = mavutil.mavlink.MAV_FRAME_LOCAL_NED if is_px4 else mavutil.mavlink.MAV_FRAME_BODY_FRD

        if is_ardupilot:
            if frame not in (mavutil.mavlink.MAV_FRAME_BODY_FRD, mavutil.mavlink.MAV_FRAME_LOCAL_FRD):
                self.logger.warning(
                    "ArduPilot AC_PrecLand only supports MAV_FRAME_BODY_FRD and MAV_FRAME_LOCAL_FRD (got frame=%s)",
                    frame,
                )
            distance_m = math.sqrt(x**2 + y**2 + z**2)
            if distance_m <= 0.0:
                self.logger.warning(
                    "Skipping LANDING_TARGET with zero distance (0, 0, 0): ArduPilot AC_PrecLand requires distance > 0"
                )
                return
        else:
            if is_px4 and frame != mavutil.mavlink.MAV_FRAME_LOCAL_NED:
                self.logger.warning(
                    "PX4 LANDING_TARGET with position_valid=1 only supports MAV_FRAME_LOCAL_NED (got frame=%s)",
                    frame,
                )
            distance_m = 0.0
        self.master.mav.landing_target_send(
            self._default_sensor_time_usec(), # time_usec
            0, # target_num
            frame, # frame
            0,0, # angle_x, angle_y (ignored)
            distance_m, # distance
            0,0, # size_x, size_y (ignored)
            x, y, z, # x, y, z
            [1, 0, 0, 0], # q
            mavutil.mavlink.LANDING_TARGET_TYPE_VISION_OTHER, # type
            1 # position_valid
        )
        self.logger.debug("Landing Target sent")

    def _default_sensor_time_usec(self) -> int:
        """Returns the default microsecond timestamp for external vision/odometry/landing messages.

        Uses ``time.monotonic_ns() // 1000`` on PX4 to match the clock base sent in ``TIMESYNC``
        replies (required by PX4's ``_mavlink_timesync.sync_stamp()``), and ``self.time_usec``
        (UNIX epoch) on ArduPilot/other autopilots.
        """
        if self.autopilot_int() == mavutil.mavlink.MAV_AUTOPILOT_PX4:
            return time.monotonic_ns() // 1000
        return self.time_usec

    @staticmethod
    def _normalize_covariance_21(cov: list[float]|tuple[float, ...]|None) -> list[float]:
        """Normalizes a covariance specification into a 21-element upper-triangular 6x6 row-major list."""
        if cov is None:
            return [math.nan] + [0.0] * 20
        if not isinstance(cov, (list, tuple)):
            raise ValueError("Covariance must be None, a 6-element diagonal sequence, or a 21-element sequence")
        if len(cov) == 6:
            out = [0.0] * 21
            for idx, val in zip((0, 6, 11, 15, 18, 20), cov):
                out[idx] = float(val)
            return out
        if len(cov) == 21:
            return [float(v) for v in cov]
        raise ValueError(f"Covariance length must be 6 or 21, got {len(cov)}")

    def send_vision_position_estimate(self,
            x: float,
            y: float,
            z: float,
            roll: float = 0.0,
            pitch: float = 0.0,
            yaw: float = 0.0,
            covariance: list[float]|tuple[float, ...]|None = None,
            reset_counter: int = 0,
            **kwargs
        ) -> bool:
        """Sends an external vision pose estimate via ``VISION_POSITION_ESTIMATE`` for GPS-denied navigation.

        Args:
            x (float): Local North (X) position in meters.
            y (float): Local East (Y) position in meters.
            z (float): Local Down (Z) position in meters.
            roll (float): Roll angle in radians. Default: ``0.0``.
            pitch (float): Pitch angle in radians. Default: ``0.0``.
            yaw (float): Yaw angle in radians. Default: ``0.0``.
            covariance (list[float]|tuple[float, ...]|None): Pose 6x6 covariance (states ``x, y, z, roll, pitch, yaw``):

                - ``None``: Unknown covariance (sets first element to ``NaN`` per MAVLink specification).
                - 6-element sequence: Diagonal variances ``(var_x, var_y, var_z, var_roll, var_pitch, var_yaw)``,
                  automatically expanded into the 21-element upper-right triangle.
                - 21-element sequence: Full row-major upper-right triangle of the 6x6 covariance matrix.

                Default: ``None``.
            reset_counter (int): Estimate reset counter (``0``-``255``), incremented whenever the VIO/SLAM estimator resets. Default: ``0``.
            **time_usec (int|None): Timestamp in microseconds since UNIX epoch or system boot. Defaults to ``time.monotonic_ns() // 1000`` on PX4 (matching ``TIMESYNC``) and ``self.time_usec`` on ArduPilot.

        Returns:
            bool: ``True`` if the ``VISION_POSITION_ESTIMATE`` message was sent, ``False`` otherwise.

        Note:
            - Works with both **ArduPilot** (``VISO_TYPE = 1``) and **PX4** (``EKF2_EV_CTRL``).
            - Coordinates use the local NED frame (``x`` = North, ``y`` = East, ``z`` = Down).
        """
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to send VISION_POSITION_ESTIMATE")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to send VISION_POSITION_ESTIMATE")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        time_usec = kwargs.get('time_usec', None)
        for label, val in (("x", x), ("y", y), ("z", z), ("roll", roll), ("pitch", pitch), ("yaw", yaw)):
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
                self.logger.error("Invalid %s value for VISION_POSITION_ESTIMATE: %s", label, val)
                return False
        if isinstance(reset_counter, bool) or not isinstance(reset_counter, int) or not (0 <= reset_counter <= 255):
            self.logger.error("Invalid reset_counter: %s (must be an int in [0, 255])", reset_counter)
            return False
        if time_usec is None:
            ts = self._default_sensor_time_usec()
        elif isinstance(time_usec, bool) or not isinstance(time_usec, int) or time_usec < 0:
            self.logger.error("Invalid time_usec: %s (must be a non-negative int)", time_usec)
            return False
        else:
            ts = time_usec

        try:
            cov_21 = _FlightControl._normalize_covariance_21(covariance)
        except (ValueError, TypeError) as exc:
            self.logger.error("Invalid covariance for VISION_POSITION_ESTIMATE: %s", exc)
            return False

        self.logger.debug("Sending VISION_POSITION_ESTIMATE (x=%.3f, y=%.3f, z=%.3f)..", x, y, z)
        self.master.mav.vision_position_estimate_send(
            ts,
            float(x),
            float(y),
            float(z),
            float(roll),
            float(pitch),
            float(yaw),
            cov_21,
            reset_counter,
        )
        return True

    def send_odometry(self,
            x: float = math.nan,
            y: float = math.nan,
            z: float = math.nan,
            q: list[float]|tuple[float, float, float, float]|None = None,
            vx: float = math.nan,
            vy: float = math.nan,
            vz: float = math.nan,
            rollspeed: float = math.nan,
            pitchspeed: float = math.nan,
            yawspeed: float = math.nan,
            frame_id: int|None = None,
            child_frame_id: int = mavutil.mavlink.MAV_FRAME_BODY_FRD,
            pose_covariance: list[float]|tuple[float, ...]|None = None,
            velocity_covariance: list[float]|tuple[float, ...]|None = None,
            reset_counter: int = 0,
            estimator_type: int = mavutil.mavlink.MAV_ESTIMATOR_TYPE_VIO,
            quality: int = 0,
            **kwargs
        ) -> bool:
        """Sends external 6-DoF odometry (pose and/or twist) via ``ODOMETRY`` for VIO / SLAM / ROS navigation.

        Args:
            x (float): X position in meters (``NaN`` if not provided). Default: ``NaN``.
            y (float): Y position in meters (``NaN`` if not provided). Default: ``NaN``.
            z (float): Z position in meters (``NaN`` if not provided). Default: ``NaN``.
            q (list[float]|tuple[float, float, float, float]|None): Attitude quaternion ``[w, x, y, z]`` representing
                rotation from ``child_frame_id`` to ``frame_id``. ``None`` sends ``[NaN, NaN, NaN, NaN]`` (unknown).
                Default: ``None``.
            vx (float): Linear velocity along X in m/s (``NaN`` if not provided). Default: ``NaN``.
            vy (float): Linear velocity along Y in m/s (``NaN`` if not provided). Default: ``NaN``.
            vz (float): Linear velocity along Z in m/s (``NaN`` if not provided). Default: ``NaN``.
            rollspeed (float): Roll angular rate in rad/s (``NaN`` if not provided). Default: ``NaN``.
            pitchspeed (float): Pitch angular rate in rad/s (``NaN`` if not provided). Default: ``NaN``.
            yawspeed (float): Yaw angular rate in rad/s (``NaN`` if not provided). Default: ``NaN``.
            frame_id (int|None): ``MAV_FRAME`` reference frame for position and orientation. When ``None``,
                automatically selects ``MAV_FRAME_LOCAL_FRD`` on **ArduPilot** and ``MAV_FRAME_LOCAL_NED`` on
                **PX4** / other autopilots. Default: ``None``.
            child_frame_id (int): ``MAV_FRAME`` reference frame for linear and angular velocities. Default: ``MAV_FRAME_BODY_FRD``.
            pose_covariance (list[float]|tuple[float, ...]|None): Pose 6x6 covariance (``None`` for unknown, 6 diagonal variances, or 21 upper-triangular entries). Default: ``None``.
            velocity_covariance (list[float]|tuple[float, ...]|None): Velocity 6x6 covariance (``None`` for unknown, 6 diagonal variances, or 21 upper-triangular entries). Default: ``None``.
            reset_counter (int): Estimate reset counter (``0``-``255``), incremented on estimator reset. Default: ``0``.
            estimator_type (int): ``MAV_ESTIMATOR_TYPE`` indicating the odometry source. Default: ``MAV_ESTIMATOR_TYPE_VIO``.
            quality (int): Odometry quality metric: ``-1`` (failed), ``0`` (unknown), or ``1``-``100`` (worst to best). Default: ``0``.
            **time_usec (int|None): Timestamp in microseconds since UNIX epoch or system boot. Defaults to ``time.monotonic_ns() // 1000`` on PX4 (matching ``TIMESYNC``) and ``self.time_usec`` on ArduPilot.

        Returns:
            bool: ``True`` if the ``ODOMETRY`` message was sent, ``False`` otherwise.

        Note:
            - Works with both **ArduPilot** (``VISO_TYPE = 1``) and **PX4** (``EKF2_EV_CTRL``).
            - Any unused position, orientation, or velocity fields may be left as ``NaN`` (or ``None`` for ``q``).
            - **ArduPilot specifics**:

                - ArduPilot's ``ODOMETRY`` handler strictly requires ``frame_id = MAV_FRAME_LOCAL_FRD`` and
                  ``child_frame_id = MAV_FRAME_BODY_FRD`` (any other combination is silently ignored). Leaving
                  ``frame_id=None`` automatically selects ``MAV_FRAME_LOCAL_FRD`` on ArduPilot.
                - ArduPilot rotates linear velocity ``(vx, vy, vz)`` into earth frame using ``q`` (``vel_earth = q * vel_body``).
                  Always provide a valid quaternion ``q`` when sending linear velocities (and on EKF2, also when
                  sending pose), otherwise measurements become ``NaN`` and are discarded by the EKF.
                - On EKF3, pose-only odometry (finite ``x, y, z, q`` with ``vx, vy, vz = NaN``) is supported.
                  Angular rates (``rollspeed``, ``pitchspeed``, ``yawspeed``) and ``velocity_covariance`` are
                  not consumed by ArduPilot's ``handle_odometry``.
        """
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to send ODOMETRY")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to send ODOMETRY")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        is_ardupilot = (self.autopilot_int() == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)
        if frame_id is None:
            resolved_frame_id = (
                mavutil.mavlink.MAV_FRAME_LOCAL_FRD
                if is_ardupilot
                else mavutil.mavlink.MAV_FRAME_LOCAL_NED
            )
        elif isinstance(frame_id, bool) or not isinstance(frame_id, int):
            self.logger.error("Invalid frame_id for ODOMETRY: %s (must be an int or None)", frame_id)
            return False
        else:
            resolved_frame_id = frame_id

        if isinstance(child_frame_id, bool) or not isinstance(child_frame_id, int):
            self.logger.error("Invalid child_frame_id for ODOMETRY: %s (must be an int)", child_frame_id)
            return False

        time_usec = kwargs.get('time_usec', None)
        if q is None:
            quat = [math.nan, math.nan, math.nan, math.nan]
        elif isinstance(q, (list, tuple)) and len(q) == 4 and all(
            not isinstance(v, bool) and isinstance(v, (int, float)) for v in q
        ):
            quat = [float(v) for v in q]
        else:
            self.logger.error("Invalid quaternion q for ODOMETRY: %s (must be None or 4 floats [w, x, y, z])", q)
            return False

        if isinstance(reset_counter, bool) or not isinstance(reset_counter, int) or not (0 <= reset_counter <= 255):
            self.logger.error("Invalid reset_counter: %s (must be an int in [0, 255])", reset_counter)
            return False
        if isinstance(quality, bool) or not isinstance(quality, int) or not (-1 <= quality <= 100):
            self.logger.error("Invalid quality: %s (must be an int in [-1, 100])", quality)
            return False
        if time_usec is None:
            ts = self._default_sensor_time_usec()
        elif isinstance(time_usec, bool) or not isinstance(time_usec, int) or time_usec < 0:
            self.logger.error("Invalid time_usec: %s (must be a non-negative int)", time_usec)
            return False
        else:
            ts = time_usec

        try:
            pose_cov_21 = _FlightControl._normalize_covariance_21(pose_covariance)
            vel_cov_21 = _FlightControl._normalize_covariance_21(velocity_covariance)
        except (ValueError, TypeError) as exc:
            self.logger.error("Invalid covariance for ODOMETRY: %s", exc)
            return False

        if is_ardupilot:
            if (
                resolved_frame_id != mavutil.mavlink.MAV_FRAME_LOCAL_FRD
                or child_frame_id != mavutil.mavlink.MAV_FRAME_BODY_FRD
            ):
                self.logger.warning(
                    "ArduPilot only accepts ODOMETRY with frame_id=MAV_FRAME_LOCAL_FRD and "
                    "child_frame_id=MAV_FRAME_BODY_FRD (got frame_id=%s, child_frame_id=%s); "
                    "message will be ignored by ArduPilot",
                    resolved_frame_id,
                    child_frame_id,
                )
            if any(not math.isnan(v) for v in (vx, vy, vz)) and any(math.isnan(v) for v in quat):
                self.logger.warning(
                    "ArduPilot rotates ODOMETRY linear velocity using quaternion q; "
                    "sending velocity without a valid q causes velocity measurements to be discarded by EKF"
                )

        self.logger.debug("Sending ODOMETRY (frame=%s, child_frame=%s)..", resolved_frame_id, child_frame_id)
        self.master.mav.odometry_send(
            ts,
            int(resolved_frame_id),
            int(child_frame_id),
            float(x),
            float(y),
            float(z),
            quat,
            float(vx),
            float(vy),
            float(vz),
            float(rollspeed),
            float(pitchspeed),
            float(yawspeed),
            pose_cov_21,
            vel_cov_21,
            reset_counter,
            int(estimator_type),
            quality,
        )
        return True

    def do_land_start(self,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Triggers an autonomous mission landing sequence using ``MAV_CMD_DO_LAND_START``.

        Commands the flight controller to jump to the closest ``MAV_CMD_DO_LAND_START`` marker in the loaded mission and switch to ``AUTO`` mode to execute the landing pattern.

        Args:
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): ``COMMAND_ACK`` waiting timeout in seconds. ``0`` skips waiting (returns ``False``). ``None`` means no timeout. Default: ``2``.

        Returns:
            bool: ``True`` if the command was accepted by the flight controller, ``False`` otherwise.

        Note:
            - Supported on **ArduPlane**, **ArduCopter** (4.2+, switches to ``AUTO`` / ``AUTO_RTL``), and **PX4**.
            - Fails (returns ``False``) if no ``MAV_CMD_DO_LAND_START`` marker is present in the uploaded mission.
            - If multiple ``MAV_CMD_DO_LAND_START`` markers exist in the mission, ArduPilot chooses the closest one
              in 3D (latitude, longitude, altitude) to the vehicle's current location (or uses the
              coordinates of the following waypoint if the marker's coordinates are 0).
            - On **PX4**, Navigator acknowledges ``ACCEPTED`` as soon as a ``MAV_CMD_DO_LAND_START`` marker is found
              and queues an internal ``MAV_CMD_MISSION_START`` asynchronously — before Commander confirms the
              transition to ``MISSION`` mode. Verify ``mode() == "MISSION"`` if mode transition confirmation is required.
        """
        self.logger.info("Starting mission landing sequence (DO_LAND_START)..")
        timeout_ack = kwargs.get('timeout_ack', 2)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to start landing sequence")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to start landing sequence")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        self.master.mav.command_long_send(
            target_system, # target_system
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
            mavutil.mavlink.MAV_CMD_DO_LAND_START, # command
            0, # confirmation
            0,0,0,0,0,0,0 # param1-7 (ignored)
        )

        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_DO_LAND_START,
            source_system=target_system,
            timeout=timeout_ack
        )
        if accepted:
            self.logger.info("Landing sequence started")
        elif accepted is None: # Mission end or timeout
            if self.mission_ended:
                self.logger.critical("Mission ended")
            else:
                self.logger.critical("DO_LAND_START timed out")
        else: # Refused
            self.logger.error("DO_LAND_START failed or refused")
        return bool(accepted)
