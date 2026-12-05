# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

import os
import time
import logging
import math
import threading
from typing import Callable
import geopy
from geopy import Point
from geopy.distance import geodesic
from pymavlink import mavutil

from pyMAVLinCS.mavecstra import MavThread, TimesyncHandler, StatustextReceiver, MavLogger
from pyMAVLinCS import mavtypes
from pyMAVLinCS.mission_control_code import MCC, EMPTY
from pyMAVLinCS.setup_logger import default_logger


class _Core:
    """Core connection lifecycle, message I/O, telemetry getters, and geometry helpers."""

    _COPTER_MAV_TYPES = tuple(dict.fromkeys(
        getattr(mavutil.mavlink, name)
        for name in (
            "MAV_TYPE_QUADROTOR",
            "MAV_TYPE_HEXAROTOR",
            "MAV_TYPE_OCTOROTOR",
            "MAV_TYPE_TRICOPTER",
            "MAV_TYPE_HELICOPTER",
            "MAV_TYPE_COAXIAL",
            "MAV_TYPE_DECAROTOR",
            "MAV_TYPE_DODECAROTOR",
            "MAV_TYPE_GENERIC_MULTIROTOR",
        )
        if hasattr(mavutil.mavlink, name)
    ))

    _VTOL_MAV_TYPES = tuple(dict.fromkeys(
        getattr(mavutil.mavlink, name)
        for name in (
            "MAV_TYPE_VTOL_DUOROTOR",
            "MAV_TYPE_VTOL_TAILSITTER_DUOROTOR",
            "MAV_TYPE_VTOL_QUADROTOR",
            "MAV_TYPE_VTOL_TAILSITTER_QUADROTOR",
            "MAV_TYPE_VTOL_TILTROTOR",
            "MAV_TYPE_VTOL_TAILSITTER",
            "MAV_TYPE_VTOL_RESERVED2",
            "MAV_TYPE_VTOL_FIXEDROTOR",
            "MAV_TYPE_VTOL_RESERVED3",
            "MAV_TYPE_VTOL_RESERVED4",
            "MAV_TYPE_VTOL_RESERVED5",
            "MAV_TYPE_VTOL_GYRODYNE",
        )
        if hasattr(mavutil.mavlink, name)
    ))

    _ROVER_MAV_TYPES = tuple(dict.fromkeys(
        getattr(mavutil.mavlink, name)
        for name in (
            "MAV_TYPE_GROUND_ROVER",
            "MAV_TYPE_SURFACE_BOAT",
        )
        if hasattr(mavutil.mavlink, name)
    ))

    # PX4 custom flight modes: name -> (base_mode, custom_main_mode, custom_sub_mode)
    # Aligned with PX4 src/modules/commander/px4_custom_mode.h while preserving legacy pymavlink px4_map names.
    _PX4_MODE_MAP: dict[str, tuple[int, int, int]] = {
        "MANUAL":          (81, 1, 0),
        "ALTCTL":          (81, 2, 0),
        "POSCTL":          (81, 3, 0),
        "ORBIT":           (81, 3, 1),   # Command-triggered (DO_ORBIT); read-only in DO_SET_MODE
        "POSITION_SLOW":   (81, 3, 2),
        "READY":           (29, 4, 1),
        "TAKEOFF":         (29, 4, 2),
        "LOITER":          (29, 4, 3),
        "MISSION":         (29, 4, 4),
        "RTL":             (29, 4, 5),
        "LAND":            (29, 4, 6),
        "RTGS":            (29, 4, 7),   # Legacy name kept for backward compatibility
        "FOLLOWME":        (29, 4, 8),
        "PRECLAND":        (29, 4, 9),
        "VTOL_TAKEOFF":    (29, 4, 10),  # Command-triggered; read-only in DO_SET_MODE
        "EXTERNAL1":       (29, 4, 11),
        "EXTERNAL2":       (29, 4, 12),
        "EXTERNAL3":       (29, 4, 13),
        "EXTERNAL4":       (29, 4, 14),
        "EXTERNAL5":       (29, 4, 15),
        "EXTERNAL6":       (29, 4, 16),
        "EXTERNAL7":       (29, 4, 17),
        "EXTERNAL8":       (29, 4, 18),
        "GUIDED_COURSE":   (29, 4, 19),
        "DESCEND":         (29, 4, 20),  # Read-only fallback in DO_SET_MODE
        "ACRO":            (65, 5, 0),
        "OFFBOARD":        (29, 6, 0),
        "STABILIZED":      (81, 7, 0),
        "RATTITUDE":       (65, 8, 0),   # Legacy name kept for backward compatibility
        "TERMINATION":     (29, 10, 0),  # Read-only in DO_SET_MODE
        "ALTITUDE_CRUISE": (81, 11, 0),
        "MANUAL_PARKING":  (81, 12, 0),
    }
    _PX4_MODE_BY_PAIR: dict[tuple[int, int], str] = {
        (main_mode, sub_mode): name
        for name, (_base, main_mode, sub_mode) in _PX4_MODE_MAP.items()
    }

    def __init__(self,
            address: str,
            baud: int = 57600,
            source_system: int = 255,
            source_component: int = mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER,
            target_system: int|None = None,
            dialect: str = "ardupilotmega",
            mcc_class = MCC,
            logger: logging.Logger = default_logger,
            mavlogfile: str|None = 'mav.tlog',
            relative_path_to_cwd: bool = True,
            **kwargs
        ):
        """Initializes the MAVLink connection.

        Args:
            address (str): Connection address (e.g., serial port or UDP/TCP endpoint such as ``"udpin:127.0.0.1:14550"``).
            baud (int): Connection baudrate for serial links. Default: ``57600``.
            source_system (int): Ground station MAVLink system ID. Default: ``255``.
            source_component (int): Ground station ``MAV_COMPONENT``. Default: ``MAV_COMP_ID_MISSIONPLANNER``.
            target_system (int|None): MAVLink system ID of the target flight controller. Default: ``None``.
            dialect (str): MAVLink dialect, required when ``timeout_heartbeat == 0`` (``ardupilotmega`` for ArduPilot, ``common`` for PX4). Default: ``ardupilotmega``.
            mcc_class (type[MCC]): ``MCC`` base class used in your code (gives access to your custom MCCs). Default: ``MCC``.
            logger (logging.Logger): Logger instance to use. Default: ``default_logger``.
            mavlogfile (str|None): Filename for binary MAVLink ``.tlog`` recording. Default: ``"mav.tlog"``.
            relative_path_to_cwd (bool): Whether the ``.tlog`` path is relative to the current working directory. Default: ``True``.
            **timeout_heartbeat (float|None): Timeout in seconds while waiting for a ``HEARTBEAT`` before raising an exception. Default: ``None``.
            **pos_rate (float): Rate (Hz) at which the flight controller streams position updates. Default: ``4``.
            **send_automatic_timesync (bool): Whether to send ``TIMESYNC`` messages at regular intervals. Default: ``False``.
            **timesync_delay (int): Delay (in seconds) between automatic ``TIMESYNC`` messages. Default: ``3``.
            **send_automatic_home_request (bool): Whether to request the ``HOME_POSITION`` at regular intervals. Default: ``False``.
            **home_request_delay (int): Delay (in seconds) between automatic ``HOME_POSITION`` requests. Default: ``3``.
            **sysid_to_request_home (None|int|set|list[int]|tuple[int]): System ID(s) to which ``HOME_POSITION`` requests are sent regularly. Default: ``None``.
            **command_ack_to_hide (None|int|set|list[int]|tuple[int]): ``MAV_CMD`` ID(s) whose ``COMMAND_ACK`` logs are downgraded to debug level. Default: ``None``.
            **connection_timeout (float): Inactivity timeout in seconds (without vehicle ``HEARTBEAT``) before triggering ``connection_lost_callback``. Default: ``3.0``.

        Note:
            - If ``target_system`` is ``None``, the MAVLink ID of the first detected vehicle is used as target.
            - If ``mavlogfile`` is ``None``, no ``.tlog`` file will be generated.
            - If ``timeout_heartbeat`` is ``None``, waits indefinitely until a valid ``HEARTBEAT`` is received (does not raise an exception).
            - If ``timeout_heartbeat`` is ``0``, no ``HEARTBEAT`` wait is performed; requires the correct MAVLink dialect.
            - If ``sysid_to_request_home`` is ``None``, ``HOME_POSITION`` requests are sent only to the target flight controller.
            - If ``pos_rate <= 0``, position streaming is not requested.
        """
        logger.debug("Initializing MAVLinCS..")

        # ------
        # kwargs
        # ------

        timeout_heartbeat = kwargs.get('timeout_heartbeat', None)
        pos_rate = kwargs.get('pos_rate', 4)
        send_automatic_timesync = kwargs.get('send_automatic_timesync', False)
        timesync_delay = kwargs.get('timesync_delay', 3)
        send_automatic_home_request = kwargs.get('send_automatic_home_request', False)
        home_request_delay = kwargs.get('home_request_delay', 3)
        sysid_to_request_home = kwargs.get('sysid_to_request_home', None)
        command_ack_to_hide = kwargs.get('command_ack_to_hide', mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE)
        connection_timeout = kwargs.get('connection_timeout', 3.0)
        if isinstance(connection_timeout, bool) or math.isnan(connection_timeout) or connection_timeout <= 0:
            logger.warning("Invalid connection_timeout %s: falling back to 3.0 s", connection_timeout)
            connection_timeout = 3.0

        # -----------------------
        # User-provided variables
        # -----------------------

        self.logger: logging.Logger = logger
        """Logger in use."""

        self.data_init: mavtypes.DataInit = {
            "address": address,
            "target_system": target_system,
            "source_system": source_system,
            "source_component": source_component,
            "baud": baud,
            "sysid_to_request_home": sysid_to_request_home,
            "pos_rate": pos_rate,
            "dialect": dialect,
            "command_ack_to_hide": command_ack_to_hide
        }
        """Initialization data."""

        # -----------------
        # General variables
        # -----------------

        self.statustext_receiver: StatustextReceiver = StatustextReceiver()
        """STATUSTEXT management object."""
        self._statustext_msg_id: int = 0

        self.timesync_handler: TimesyncHandler = TimesyncHandler(
            master=None,
            send_automatic_timesync=send_automatic_timesync,
            timesync_delay=timesync_delay,
            logger=logger
        )
        """TIMESYNC management object."""

        self.mcc_class = mcc_class
        """MCC base class used in your code (gives access to your custom MCCs)."""

        self.mcc: set = set()
        """Set containing received and sent MCCs."""

        self.master: mavutil.mavfile|None = None 
        """Master object used to communicate via MAVLink."""

        self.mission_ended: bool = False
        """Indicates whether the code should stop (prevents further actions and stops blocking functions)."""

        self.allow_actions: bool = True
        """Indicates whether flight command sending is allowed (arming, disarming, mode switching, etc.)."""

        self._send_automatic_home_request: bool = send_automatic_home_request
        self._home_request_delay: int = home_request_delay
        self._sysid_to_request_home: set = set()
        self._command_ack_to_hide: set = set()

        self._mavlogger: MavLogger = MavLogger(file=mavlogfile, relative_path_to_cwd=relative_path_to_cwd)
        self._time_boot: float = time.monotonic()

        self._additional_recv_msg_callback: Callable|None = None     
        self._additional_send_callback: Callable|None = None
        self._mcc_callback: Callable|None = None
        self._statustext_callback: Callable|None = None

        self._link_lock: threading.Lock = threading.Lock()
        self._connection_timeout: float = float(connection_timeout)
        self._last_heartbeat_mono: dict[int, float] = {}
        self._all_heartbeat_mono: dict[int, float] = {}
        self._vehicle_heartbeats: dict[int, object] = {}
        self._gimbal_attitudes: dict[tuple[int, int], object] = {}
        self._px4_gimbal_configured: set[tuple[int, int]] = set()
        self._param_counts: dict[tuple[int, int], int] = {}
        self._param_types: dict[tuple[int, int], dict[str, int]] = {}
        self._lost_systems: set[int] = set()
        self._connection_lost_callback: Callable|None = None
        self._connection_restored_callback: Callable|None = None

        self.mavthread: MavThread = MavThread(
            mavlincs=self
        )
        """Thread management object."""

        # Open connection
        self.open(
            address=address,
            baud=baud,
            source_system=source_system,
            source_component=source_component,
            target_system=target_system,
            dialect=dialect,
            timeout_heartbeat=timeout_heartbeat,
            pos_rate=pos_rate
        )

    @property
    def time_boot(self) -> int:
        """Time since startup in seconds."""
        return int(time.monotonic() - self._time_boot)

    @property
    def time_boot_ms(self) -> int:
        """Time since startup in milliseconds."""
        return int((time.monotonic() - self._time_boot) * 1e3)

    @property
    def time_usec(self) -> int:
        """Unix timestamp in microseconds."""
        return int(time.time() * 1e6)

    @property
    def dialect(self) -> str|None:
        """Returns the MAVLink dialect currently in use.

        Returns:
            str|None: MAVLink dialect name (e.g., ``ardupilotmega``, ``common``).

        Note:
            The case ``dialect is None`` is not expected to occur on an active connection.
        """
        return getattr(mavutil, 'current_dialect', None)

    def get_msg(self,
            msg_type: str,
            source_system: int|None = None,
            max_age: float|None = None
        ) -> any:
        """Returns the last received MAVLink message of a given type from ``source_system``.

        Args:
            msg_type (str): MAVLink message type name (e.g., ``GLOBAL_POSITION_INT``, ``HEARTBEAT``).
            source_system (int|None): MAVLink source system ID of the message. Defaults to the master's ID.
            max_age (float|None): Maximum age in seconds for the cached message to be considered valid. Default: ``None``.

        Returns:
            MAVLink_message|None: The cached MAVLink message if available and fresh, else ``None``.

        Note:
            - Returns ``None`` if the message has not been received yet or exceeds ``max_age``.
            - For ``HEARTBEAT``, on multi-component vehicles (gimbal, camera, companion sharing the same
              ``sysid``), prefer the high-level vehicle getters (``mode()``, ``motors_armed()``,
              ``autopilot_int()``, etc.), which filter for ``MAV_COMP_ID_AUTOPILOT1``.
        """
        if self.master is None:
            return None
        if source_system is None:
            source_system = self.master.target_system
        if source_system not in self.master.sysid_state:
            return None
        m = self.master.sysid_state[source_system].messages.get(msg_type, None)
        if m is not None and max_age is not None:
            if max_age <= 0:
                return None
            mono_ts = getattr(m, "_mavlincs_monotonic_ts", None)
            if mono_ts is not None:
                if time.monotonic() - mono_ts > max_age:
                    return None
            elif time.time() - getattr(m, "_timestamp", 0) > max_age:
                return None
        return m

    def _resolve_ardupilot_mode_map(self, mav_type: int, by_name: bool = False) -> dict|None:
        """Resolves ArduPilot mode mapping with fallbacks for MAV_TYPEs missing from pymavlink's AP_MAV_TYPE_MODE_MAP."""
        lookup = mavutil.mode_mapping_byname if by_name else mavutil.mode_mapping_bynumber
        mapping = lookup(mav_type)
        if mapping is not None:
            return mapping
        if mav_type in self._VTOL_MAV_TYPES:
            return lookup(mavutil.mavlink.MAV_TYPE_FIXED_WING)
        if mav_type in self._COPTER_MAV_TYPES:
            return lookup(mavutil.mavlink.MAV_TYPE_QUADROTOR)
        return None

    def mode_mapping(self, source_system: int|None = None) -> dict|None:
        """Returns a dictionary mapping flight mode names to their IDs, or ``None`` if unknown.

        Args:
            source_system (int|None): MAVLink system ID of the vehicle. Defaults to the master's ID.

        Returns:
            dict|None: Dictionary mapping mode names (``str``) to mode IDs (``int`` on ArduPilot, ``tuple[int, int, int]`` on PX4), or ``None`` if unavailable.

        Note:
            Returns ``None`` if no valid autopilot ``HEARTBEAT`` has been received.
            Peripheral components sharing the same ``sysid`` (gimbals, cameras, companions, ADS-B) are ignored.
        """
        hb = self._get_vehicle_heartbeat(source_system=source_system)
        if hb is None:
            return None

        mav_type = hb.type
        mav_autopilot = hb.autopilot
        if mav_autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4:
            return dict(self._PX4_MODE_MAP)
        if mav_type is None:
            return None
        if mav_autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
            return self._resolve_ardupilot_mode_map(mav_type, by_name=True)
        return mavutil.mode_mapping_byname(mav_type)

    def open(self,
            address: str,
            baud: int = 57600,
            source_system: int = 255,
            source_component: int = mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER,
            target_system: int|None = None,
            dialect: str = "ardupilotmega",
            **kwargs
        ):
        """Opens a MAVLink connection after closing any previously active connection.

        Args:
            address (str): Connection address (e.g., serial port or UDP/TCP endpoint).
            baud (int): Baud rate for serial connections. Default: ``57600``.
            source_system (int): MAVLink system ID for the ground station. Default: ``255``.
            source_component (int): MAVLink component ID (``MAV_COMPONENT``) for the ground station. Default: ``MAV_COMP_ID_MISSIONPLANNER``.
            target_system (int|None): MAVLink system ID of the flight controller. If ``None``, the first detected vehicle is used.
            dialect (str): MAVLink 2 dialect (e.g., ``ardupilotmega`` for ArduPilot, ``common`` for PX4). Default: ``ardupilotmega``.
            **timeout_heartbeat (float|None): Time in seconds to wait for a ``HEARTBEAT`` before raising an exception (``None`` = wait indefinitely, ``0`` = skip waiting). Default: ``None``.
            **pos_rate (float): Frequency (Hz) at which the flight controller streams position messages. Default: ``4``.

        Note:
            - Initializes the MAVLink protocol version and dialect.
            - Sets up callbacks for sending and receiving MAVLink messages.
            - Starts the background ``MavThread`` for message handling.
            - If ``pos_rate <= 0``, position streaming is not requested.
        """
        timeout_heartbeat = kwargs.get('timeout_heartbeat', None)
        pos_rate = kwargs.get('pos_rate', 4)

        # Cleanly tear down any previously active connection before reopening (without closing _mavlogger)
        if self.mavthread.is_thread_active():
            self.mavthread.stop_thread()
        if self.master is not None:
            try:
                self.master.close()
            except Exception:
                self.logger.exception("Error while closing previous MAVLink connection")
            self.master = None

        self.logger.debug("Loading MAVLink version and dialect..")
        os.environ['MAVLINK20'] = '1'
        os.environ.pop('MAVLINK09', None)
        mavutil.set_dialect(dialect=dialect)
        self.logger.debug("MAVLink version and dialect loaded")

        self.logger.debug("Creating master object..")
        self.master: mavutil.mavfile = mavutil.mavlink_connection(
            device=address,
            baud=baud,
            source_system=source_system,
            source_component=source_component,
            autoreconnect=True
        )

        try:
            with self._link_lock:
                self._last_heartbeat_mono.clear()
                self._all_heartbeat_mono.clear()
                self._vehicle_heartbeats.clear()
                self._gimbal_attitudes.clear()
                self._px4_gimbal_configured.clear()
                self._param_counts.clear()
                self._param_types.clear()
                self._lost_systems.clear()
            self.master.first_byte = False
            self.master.mav.set_callback(self._recv_msg_callback)
            self.master.mav.set_send_callback(self._send_callback)
            self.timesync_handler.set_master(self.master)
            self.mavthread.set_master()

            self.logger.debug("Master object created")

            if timeout_heartbeat != 0:
                self.logger.info("Waiting for HEARTBEAT%s", f" from ({target_system}:1)" if target_system else "")
                start_time = time.monotonic()
                while True:
                    timeout_left = None
                    if timeout_heartbeat is not None:
                        timeout_left = start_time + timeout_heartbeat - time.monotonic()
                        if timeout_left <= 0:
                            raise TimeoutError("No HEARTBEAT received")

                    hb = self.master.recv_match(type="HEARTBEAT", blocking=True, timeout=timeout_left)
                    if not hb:
                        raise TimeoutError("No HEARTBEAT received")

                    self.logger.info("HEARTBEAT received from (%s:%s)", hb.get_srcSystem(), hb.get_srcComponent())
                    if (target_system is None or hb.get_srcSystem() == target_system) and self._is_vehicle_heartbeat(hb):
                        self.master.target_system = hb.get_srcSystem()
                        self.master.target_component = mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
                        self.logger.info("Stop waiting for HEARTBEAT")
                        break
            else:
                self.logger.info("No timeout for HEARTBEAT specified")
                self.master.target_system = 1 if target_system is None else target_system
                self.master.target_component = mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1

            self._sysid_to_request_home.clear()
            sysid_to_request_home = self.data_init.get("sysid_to_request_home", None)
            if isinstance(sysid_to_request_home, int) and not isinstance(sysid_to_request_home, bool):
                self._sysid_to_request_home.add(sysid_to_request_home)
            elif isinstance(sysid_to_request_home, (list, set, tuple)):
                for sysid in sysid_to_request_home:
                    if isinstance(sysid, int) and not isinstance(sysid, bool):
                        self._sysid_to_request_home.add(sysid)
                    else:
                        self.logger.warning("Wrong sysid to request home : %s", sysid)
            elif sysid_to_request_home is None:
                self._sysid_to_request_home.add(self.master.target_system)
            else:
                self.logger.warning("Wrong sysid to request home : %s", sysid_to_request_home)

            command_ack_to_hide = self.data_init["command_ack_to_hide"]
            self._command_ack_to_hide.clear()
            if isinstance(command_ack_to_hide, int):
                if command_ack_to_hide in mavutil.mavlink.enums["MAV_CMD"]:
                    self._command_ack_to_hide.add(command_ack_to_hide)
                else:
                    self.logger.warning("%s is not a MAV_CMD", command_ack_to_hide)
            elif isinstance(command_ack_to_hide, (list, set, tuple)):
                for cmd in command_ack_to_hide:
                    if isinstance(cmd, int):
                        if cmd in mavutil.mavlink.enums["MAV_CMD"]:
                            self._command_ack_to_hide.add(cmd)
                        else:
                            self.logger.warning("%s is not a MAV_CMD", cmd)
                    else:
                        self.logger.warning("%s is not a MAV_CMD", cmd)
            elif command_ack_to_hide is not None:
                self.logger.warning("%s does not represent any MAV_CMD", command_ack_to_hide)

            # Start MAV thread
            self.mavthread.start_thread()

            if timeout_heartbeat != 0 and pos_rate>0:
                for msg_type, rate in [("GLOBAL_POSITION_INT", pos_rate), ("LOCAL_POSITION_NED", pos_rate), ("ATTITUDE", pos_rate), ("VFR_HUD", pos_rate), ("EXTENDED_SYS_STATE", 2)]:
                    self.set_msg_rate(msg_type=msg_type, rate=rate)

            # Request an immediate EXTENDED_SYS_STATE on ArduPilot FIXED_WING to detect QuadPlane (Q_MAV_TYPE = 0)
            if (
                timeout_heartbeat != 0
                and self.autopilot_int() == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
                and self.vehicle_type_int() == mavutil.mavlink.MAV_TYPE_FIXED_WING
            ):
                self.master.mav.command_long_send(
                    self.master.target_system,
                    mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
                    mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
                    0,
                    mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE,
                    0, 0, 0, 0, 0, 0,
                )

            self.logger.info("Connection initialized")
        except (KeyboardInterrupt, Exception) as e:
            if self.mavthread.is_thread_active():
                self.mavthread.stop_thread()
            try:
                if self.master is not None:
                    self.master.close()
            except Exception:
                pass
            self.master = None
            raise e

    def close(self):
        """Closes the connection with the flight controller and stops all related threads."""
        self.logger.info("Closing connection..")
        
        # Stop background MAV thread
        self.mavthread.stop_thread()

        # Reset link-health tracking state
        with self._link_lock:
            self._last_heartbeat_mono.clear()
            self._all_heartbeat_mono.clear()
            self._vehicle_heartbeats.clear()
            self._gimbal_attitudes.clear()
            self._px4_gimbal_configured.clear()
            self._param_counts.clear()
            self._param_types.clear()
            self._lost_systems.clear()
        
        # Close master MAVLink connection
        try:
            if self.master is not None:
                self.master.close()
        except Exception:
            self.logger.exception("Error while closing MAVLink connection")
        self.master = None
        
        # Close internal MAV logger
        self._mavlogger.close()
        
        self.logger.info("Connection closed")

    def __enter__(self) -> "MAVLinCS":
        """Enters the runtime context related to this object.

        Returns:
            MAVLinCS: The active MAVLinCS instance.
        """
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> bool:
        """Exits the runtime context and ensures the connection and threads are properly closed.

        Args:
            exc_type (type[BaseException]|None): Exception type if an exception was raised in the ``with`` block, else ``None``.
            exc_val (BaseException|None): Exception instance if an exception was raised, else ``None``.
            exc_tb (TracebackType|None): Traceback if an exception was raised, else ``None``.

        Returns:
            bool: ``False`` so that any exception raised inside the ``with`` block is propagated.
        """
        self.close()
        return False

    def recv_match(self, condition=None, type=None, blocking=False, timeout=None, source_system=None, source_component=None):
        """Receives the next MAVLink message matching the given filters (similar to pymavlink's ``recv_match``).

        Args:
            condition (str|None): Optional pymavlink condition expression evaluated against received messages. Default: ``None``.
            type (str|list[str]|set[str]|None): Message type name or collection of type names to match. Default: ``None``.
            blocking (bool): If ``True``, waits until a matching message arrives or ``timeout`` expires. Default: ``False``.
            timeout (float|None): Maximum wait time in seconds when ``blocking=True`` (``None`` waits indefinitely). Default: ``None``.
            source_system (int|list[int]|set[int]|None): Filter by source MAVLink system ID(s). Default: ``None``.
            source_component (int|list[int]|set[int]|None): Filter by source MAVLink component ID(s). Default: ``None``.

        Returns:
            MAVLink_message|None: The matching MAVLink message, or ``None`` if none was received before timeout or mission end.
        """
        if type is not None and not isinstance(type, list) and not isinstance(type, set):
            type = [type]
        if source_system is not None and not isinstance(source_system, list) and not isinstance(source_system, set):
            source_system = [source_system]
        if source_component is not None and not isinstance(source_component, list) and not isinstance(source_component, set):
            source_component = [source_component]
        start_time = time.monotonic()
        while True:
            if self.mission_ended:
                return None
            if self.master is None:
                return None
            if timeout is not None and start_time + timeout < time.monotonic():
                return None
            m = self.mavthread.recv_msg()
            if m is None:
                if blocking:
                    wait_s = 0.05
                    if timeout is not None:
                        remaining = (start_time + timeout) - time.monotonic()
                        if remaining <= 0:
                            return None
                        wait_s = min(0.05, remaining)
                    self.mavthread.select(wait_s)
                    continue
                return None
            if type is not None and not m.get_type() in type:
                continue
            if source_system is not None and not m.get_srcSystem() in source_system:
                continue
            if source_component is not None and not m.get_srcComponent() in source_component:
                continue
            if condition is not None:
                base_msgs = getattr(self.master.sysid_state.get(m.get_srcSystem()), 'messages', {'MAV' : self.master}) if self.master else {}
                try:
                    eval_context = base_msgs.copy()
                except Exception:
                    eval_context = {'MAV' : self.master}
                eval_context[m.get_type()] = m
                if not mavutil.evaluate_condition(condition, eval_context):
                    continue
            return m

    def set_msg_rate(self,
            msg_type: str|int,
            rate: float,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Changes the streaming frequency of a specific MAVLink message using ``MAV_CMD_SET_MESSAGE_INTERVAL``.

        Args:
            msg_type (str|int): MAVLink message type name (e.g., ``"GLOBAL_POSITION_INT"``) or numeric message ID.
            rate (float): Desired transmission frequency in Hz (``> 0``), ``0`` to reset the message to its firmware default rate, or ``-1`` to disable streaming.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **target_component (int): Target MAVLink component ID. Default: ``MAV_COMP_ID_AUTOPILOT1``.
            **timeout_ack (float|None): ``COMMAND_ACK`` wait timeout in seconds. ``0`` skips waiting (returns ``False``). ``None`` means no timeout. Default: ``2``.

        Returns:
            bool: ``True`` if the request was accepted by the flight controller, ``False`` otherwise.

        Note:
            - Defaults to targeting ``MAV_COMP_ID_AUTOPILOT1`` so peripheral components sharing the same ``sysid``
              (gimbals, cameras, companions) do not emit conflicting ``MAV_RESULT_UNSUPPORTED`` ACKs.
            - Per the ``MAV_CMD_SET_MESSAGE_INTERVAL`` specification (ArduPilot and PX4), ``rate=0`` sends
              ``interval=0`` (reset to default rate) and ``rate=-1`` sends ``interval=-1`` (disable stream).
        """
        self.logger.debug("Setting Msg Rate..")
        timeout_ack = kwargs.get('timeout_ack', 2)
        target_component = kwargs.get('target_component', mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to set msg rate")
            return False
        if isinstance(rate, bool) or not isinstance(rate, (int, float)) or not math.isfinite(rate) or (rate < 0 and rate != -1):
            self.logger.critical("Rate: %s must be > 0, 0 (default rate), or -1 (disable stream)", rate)
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        # Search for message ID
        if isinstance(msg_type, str):
            msg_id = getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{msg_type}", math.nan)
            if math.isnan(msg_id):
                self.logger.error("Wrong Msg Type: %s", msg_type)
                return False
        else:
            msg_id = msg_type

        if rate == 0:
            interval_us = 0
        elif rate == -1:
            interval_us = -1
        else:
            interval_us = int(10**6 / rate)

        self.master.mav.command_long_send(
            target_system, # target_system
            target_component, # target_component
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, # command
            0, # confirmation
            msg_id, # param1 (Message ID)
            interval_us, # param2 (Interval in us; 0=default, -1=disable)
            0,0,0,0,0 # param3-7 (unused)
        )
        ack_comp = None if target_component == mavutil.mavlink.MAV_COMP_ID_ALL else target_component
        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            source_system=target_system,
            timeout=timeout_ack,
            source_component=ack_comp,
        )
        if accepted:
            self.logger.info("Msg Rate set")
        elif accepted is None: # End of mission or Timeout
            if self.mission_ended:
                self.logger.critical("End of mission")
            else:
                self.logger.critical("Msg Rate setting timed out")
        else: # Refused
            self.logger.error("Msg Rate setting failed")
        return bool(accepted)

    def wait_command_ack(self,
            command: int,
            source_system: int|None = None,
            timeout: float|None = 2,
            source_component: int|None = mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
        ) -> bool|None:
        """Waits to receive a specific ``COMMAND_ACK`` and checks whether the command was accepted.

        Args:
            command (int): ``MAV_CMD`` identifier to wait for.
            source_system (int|None): MAVLink source system ID of the ``COMMAND_ACK``. Defaults to the master's ID.
            timeout (float|None): Timeout in seconds while waiting for ``COMMAND_ACK``. ``0`` skips waiting (returns ``None``). ``None`` means no timeout.
            source_component (int|None): MAVLink source component ID of the ``COMMAND_ACK`` (``None`` accepts any component). Default: ``MAV_COMP_ID_AUTOPILOT1``.

        Returns:
            bool|None: ``True`` if accepted, ``False`` if refused, or ``None`` if the mission ended or timed out.

        Note:
            - Returns ``None`` if ``mission_ended`` is ``True`` or no matching ``COMMAND_ACK`` is received before ``timeout``.
            - Defaults to filtering ``source_component=MAV_COMP_ID_AUTOPILOT1`` so peripheral components sharing the
              same ``sysid`` (gimbals, cameras, companions) cannot intercept or fail autopilot command ACKs.
        """
        if timeout == 0: # No result desired
            self.logger.debug("Zero timeout: not waiting for COMMAND_ACK")
            return None

        self.logger.debug("Waiting for COMMAND_ACK..")
        if self.mission_ended:
            self.logger.critical("Mission stopped: stop waiting for COMMAND_ACK")
            return None

        if source_system is None:
            source_system = self.master.target_system

        condition = (
            f"COMMAND_ACK.command == {command} and "
            f"getattr(COMMAND_ACK, 'target_system', {self.master.source_system}) == {self.master.source_system} and "
            f"getattr(COMMAND_ACK, 'target_component', {self.master.source_component}) == {self.master.source_component}"
        )
        start_time = time.monotonic()
        while True:
            remaining = None
            if timeout is not None:
                remaining = (start_time + timeout) - time.monotonic()
                if remaining <= 0:
                    self.logger.error("Timeout: stop waiting for COMMAND_ACK")
                    return None

            m = self.recv_match(
                type="COMMAND_ACK",
                condition=condition,
                blocking=True,
                timeout=remaining,
                source_system=source_system,
                source_component=source_component,
            )
            if self.mission_ended:
                self.logger.critical("Mission stopped: stop waiting for COMMAND_ACK")
                return None
            if m is None:
                self.logger.error("Timeout: stop waiting for COMMAND_ACK")
                return None
            if m.result == mavutil.mavlink.MAV_RESULT_IN_PROGRESS:
                self.logger.debug("COMMAND_ACK in progress, continuing wait..")
                continue
            self.logger.debug(f"COMMAND_ACK received with code {m.result}: stop waiting for COMMAND_ACK")
            return bool(m.result == mavutil.mavlink.MAV_RESULT_ACCEPTED)

    def _is_vehicle_heartbeat(self, m) -> bool:
        """Returns True if ``m`` is a vehicle/autopilot HEARTBEAT (excludes GCS, gimbals, companions, ADS-B)."""
        if m.get_srcComponent() != mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1:
            return False
        if self.master is not None:
            return bool(self.master.probably_vehicle_heartbeat(m))
        return m.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID

    def _get_vehicle_heartbeat(self, source_system: int|None = None):
        """Returns the last autopilot HEARTBEAT for ``source_system``, immune to peripheral component clobbering."""
        if self.master is None:
            return None
        if source_system is None:
            source_system = self.master.target_system
        with self._link_lock:
            hb = self._vehicle_heartbeats.get(source_system)
        if hb is not None:
            return hb
        # Fallback for callers/tests injecting HEARTBEAT directly into pymavlink's cache
        hb = self.get_msg(msg_type="HEARTBEAT", source_system=source_system)
        if hb is not None and not self._is_vehicle_heartbeat(hb):
            return None
        return hb

    def _check_link_timeouts(self):
        """Checks tracked vehicles for HEARTBEAT timeouts and fires ``connection_lost_callback`` once per loss."""
        now = time.monotonic()
        newly_lost: list[tuple[int, float]] = []
        with self._link_lock:
            timeout = self._connection_timeout
            cb = self._connection_lost_callback
            for sysid, last_ts in self._last_heartbeat_mono.items():
                if sysid in self._lost_systems:
                    continue
                age = now - last_ts
                if age > timeout:
                    self._lost_systems.add(sysid)
                    newly_lost.append((sysid, age))
        for sysid, age in newly_lost:
            self.logger.warning("Connection lost with system %s (no HEARTBEAT for %.1fs)", sysid, age)
            if cb is not None:
                try:
                    cb(sysid)
                except Exception:
                    self.logger.exception("Error in connection_lost_callback for system %s", sysid)

    def last_heartbeat_age(self, source_system: int|None = None) -> float:
        """Returns the elapsed time in seconds since the last vehicle ``HEARTBEAT`` from ``source_system``.

        Args:
            source_system (int|None): MAVLink system ID of the vehicle. Defaults to the master's target system ID.

        Returns:
            float: Elapsed seconds since the last autopilot ``HEARTBEAT``, or ``NaN`` if none has been received yet.
        """
        if self.master is None:
            return math.nan
        if source_system is None:
            source_system = self.master.target_system
        with self._link_lock:
            last_ts = self._last_heartbeat_mono.get(source_system)
        if last_ts is None:
            return math.nan
        return max(0.0, time.monotonic() - last_ts)

    def is_connected(self, source_system: int|None = None, max_age: float = 3.0) -> bool:
        """Checks whether a vehicle has sent a ``HEARTBEAT`` within the last ``max_age`` seconds.

        Args:
            source_system (int|None): MAVLink system ID of the vehicle. Defaults to the master's target system ID.
            max_age (float): Maximum allowed ``HEARTBEAT`` age in seconds. Default: ``3.0``.

        Returns:
            bool: ``True`` if a recent autopilot ``HEARTBEAT`` was received within ``max_age``, ``False`` otherwise.
        """
        if isinstance(max_age, bool) or max_age is None or math.isnan(max_age) or max_age <= 0:
            return False
        age = self.last_heartbeat_age(source_system=source_system)
        return not math.isnan(age) and age <= max_age

    def discovered_systems(self, max_age: float|None = None, vehicles_only: bool = True) -> list[int]:
        """Lists MAVLink system IDs discovered on the link via ``HEARTBEAT`` messages.

        Args:
            max_age (float|None): Optional maximum ``HEARTBEAT`` age in seconds to return only currently active systems (``None`` returns all systems seen since open). Default: ``None``.
            vehicles_only (bool): If ``True``, returns only autopilots (``MAV_COMP_ID_AUTOPILOT1`` excluding GCS, gimbals, companions, and ADS-B). If ``False``, includes all systems emitting ``HEARTBEAT``. Default: ``True``.

        Returns:
            list[int]: Sorted list of discovered MAVLink system IDs.
        """
        if self.master is None:
            return []
        if max_age is not None and (isinstance(max_age, bool) or math.isnan(max_age) or max_age <= 0):
            return []
        now = time.monotonic()
        with self._link_lock:
            table = self._last_heartbeat_mono if vehicles_only else self._all_heartbeat_mono
            if max_age is None:
                return sorted(table.keys())
            return sorted(sysid for sysid, ts in table.items() if (now - ts) <= max_age)

    def set_connection_lost_callback(self, callback: Callable|None, timeout: float|None = None):
        """Registers a callback executed once whenever a vehicle stops sending ``HEARTBEAT`` messages.

        Args:
            callback (Callable|None): Callable accepting 1 argument (the lost vehicle ``sysid: int``), or ``None`` to clear it.
            timeout (float|None): Optional new inactivity threshold in seconds (must be ``> 0``; ``None`` keeps current ``connection_timeout``). Default: ``None``.

        Note:
            Executes on the background MAVLink thread — avoid slow or blocking operations.
        """
        with self._link_lock:
            if timeout is not None:
                if isinstance(timeout, bool) or math.isnan(timeout) or timeout <= 0:
                    self.logger.error("Invalid connection timeout: %s (must be > 0)", timeout)
                else:
                    self._connection_timeout = float(timeout)
            self._connection_lost_callback = callback

    def set_connection_restored_callback(self, callback: Callable|None):
        """Registers a callback executed whenever a previously lost vehicle resumes sending ``HEARTBEAT`` messages.

        Args:
            callback (Callable|None): Callable accepting 1 argument (the restored vehicle ``sysid: int``), or ``None`` to clear it.

        Note:
            Executes synchronously inside the receive callback — avoid slow or blocking operations.
        """
        with self._link_lock:
            self._connection_restored_callback = callback

    def _recv_msg_callback(self, m):
        try:
            m._mavlincs_monotonic_ts = time.monotonic()
            self._mavlogger.log(m)
            # Analysis
            if m.get_type() == "HEARTBEAT":
                sysid = m.get_srcSystem()
                ts = m._mavlincs_monotonic_ts
                restored_cb = None
                was_restored = False
                with self._link_lock:
                    self._all_heartbeat_mono[sysid] = ts
                    if self._is_vehicle_heartbeat(m):
                        self._last_heartbeat_mono[sysid] = ts
                        self._vehicle_heartbeats[sysid] = m
                        if sysid in self._lost_systems:
                            self._lost_systems.discard(sysid)
                            restored_cb = self._connection_restored_callback
                            was_restored = True
                if was_restored:
                    self.logger.info("Connection restored with system %s", sysid)
                    if restored_cb is not None:
                        try:
                            restored_cb(sysid)
                        except Exception:
                            self.logger.exception("Error in connection_restored_callback for system %s", sysid)
            elif m.get_type() == "COMMAND_ACK" and getattr(m, "target_system", self.master.source_system) == self.master.source_system and getattr(m, "target_component", self.master.source_component) == self.master.source_component:
                # Check that the COMMAND_ACK is intended for us
                if m.command in mavutil.mavlink.enums["MAV_CMD"]:
                    command = mavutil.mavlink.enums["MAV_CMD"][m.command].name[8:]
                else:
                    command = f"UNKNOWN MAV_CMD ({m.command})"
                if m.result in mavutil.mavlink.enums["MAV_RESULT"]:
                    result = mavutil.mavlink.enums["MAV_RESULT"][m.result].name[11:]
                else:
                    result = f"UNKNOWN MAV_RESULT ({m.result})"
                if m.command not in self._command_ack_to_hide:
                    self.logger.info("Got COMMAND_ACK: %s: %s", command, result)
                else:
                    self.logger.debug("Got COMMAND_ACK: %s: %s", command, result)
            elif m.get_type() == "MISSION_ACK" and m.target_system == self.master.source_system and m.target_component == self.master.source_component:
                # Check that the MISSION_ACK is intended for us
                if m.mission_type in mavutil.mavlink.enums["MAV_MISSION_TYPE"]:
                    t = mavutil.mavlink.enums["MAV_MISSION_TYPE"][m.mission_type].name[12:]
                else:
                    t = f"UNKNOWN MAV_MISSION_TYPE ({m.mission_type})"
                if m.type in mavutil.mavlink.enums["MAV_MISSION_RESULT"]:
                    res = mavutil.mavlink.enums["MAV_MISSION_RESULT"][m.type].name[12:]
                else:
                    res = f"UNKNOWN MAV_MISSION_RESULT ({m.type})"
                self.logger.info("Got MISSION_ACK: %s: %s", t, res)
            elif m.get_type() == "STATUSTEXT":
                result = self.statustext_receiver.parse(m)
                if result is not None: # A STATUSTEXT sequence has been completed
                    self.logger.info("AP: %s", result.text)
                    if self._statustext_callback is not None:
                        self._statustext_callback(result)
            elif m.get_type() == "NAMED_VALUE_INT":
                if m.name == "MCC": # This is an MCC
                    mcc = self.mcc_class.get(value=m.value)
                    self.logger.info(mcc.description)
                    self.mcc.add(mcc)
                    # MCC analysis
                    if self._mcc_callback is not None:
                        self._mcc_callback(mcc)
            elif m.get_type() == "TIMESYNC":
                self.timesync_handler.parse(m)
            elif m.get_type() == "GIMBAL_DEVICE_ATTITUDE_STATUS":
                sysid = m.get_srcSystem()
                dev_id = int(getattr(m, "gimbal_device_id", 0) or m.get_srcComponent())
                with self._link_lock:
                    self._gimbal_attitudes[(sysid, dev_id)] = m
            elif m.get_type() == "PARAM_VALUE":
                key = (m.get_srcSystem(), m.get_srcComponent())
                pcount = int(getattr(m, "param_count", 0))
                raw_id = getattr(m, "param_id", "")
                pid = (
                    raw_id.decode("ascii", errors="ignore").rstrip("\x00")
                    if isinstance(raw_id, bytes)
                    else str(raw_id).rstrip("\x00")
                )
                ptype = int(getattr(m, "param_type", mavutil.mavlink.MAV_PARAM_TYPE_REAL32))
                with self._link_lock:
                    if pcount > 0:
                        self._param_counts[key] = pcount
                    if pid:
                        self._param_types.setdefault(key, {})[pid] = ptype
            if self._additional_recv_msg_callback is not None:
                self._additional_recv_msg_callback(m)
        except Exception:
            self.logger.exception('Error in recv_msg_callback')

    def set_additional_recv_msg_callback(self, callback: Callable|None):
        """Registers an additional callback executed on every received MAVLink message.

        Args:
            callback (Callable|None): Callable accepting 1 argument (the received ``MAVLink_message``), or ``None`` to clear it.

        Note:
            Executes synchronously inside the receive callback - avoid slow or blocking operations.
        """
        self._additional_recv_msg_callback = callback

    def set_mcc_callback(self, callback: Callable|None):
        """Registers a callback executed whenever an ``MCC`` is received.

        Args:
            callback (Callable|None): Callable accepting 1 argument (the received ``MCC`` instance), or ``None`` to clear it.

        Note:
            Executes synchronously inside the receive callback — avoid slow or blocking operations.
        """
        self._mcc_callback = callback

    def set_statustext_callback(self, callback: Callable|None):
        """Registers a callback executed whenever a complete ``STATUSTEXT`` message is received.

        Args:
            callback (Callable|None): Callable accepting 1 argument (the reassembled ``STATUSTEXT`` ``MAVLink_message``), or ``None`` to clear it.

        Note:
            Executes synchronously inside the receive callback — avoid slow or blocking operations.
        """
        self._statustext_callback = callback

    def _send_callback(self, m):
        try:
            self._mavlogger.log(m)
            if m.get_type() == "NAMED_VALUE_INT":
                if m.name == "MCC": # MCC
                    mcc = self.mcc_class.get(value=m.value)
                    self.logger.info(mcc.description)
                    if mcc != EMPTY:
                        self.mcc.add(mcc)
            elif m.get_type() == "TIMESYNC":
                self.timesync_handler.timesync_sent_callback(m)
            if self._additional_send_callback is not None:
                self._additional_send_callback(m)
        except Exception:
            self.logger.exception('Error in send_callback')

    def set_additional_send_callback(self, callback: Callable|None):
        """Registers an additional callback executed on every outgoing MAVLink message.

        Args:
            callback (Callable|None): Callable accepting 1 argument (the sent ``MAVLink_message``), or ``None`` to clear it.
        """
        self._additional_send_callback = callback

    def position_gps(self, source_system: int|None = None) -> mavtypes.GPSPosition:
        """Returns the current GPS position from ``GLOBAL_POSITION_INT``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            mavtypes.GPSPosition:
                - lat (float): Latitude in degrees.
                - lon (float): Longitude in degrees.
                - relative_alt (float): Relative altitude in meters.
                - alt (float): Absolute altitude (MSL) in meters.

        Note:
            All returned values are ``NaN`` if no ``GLOBAL_POSITION_INT`` message has been received.
        """
        m = self.get_msg(
            msg_type="GLOBAL_POSITION_INT",
            source_system=source_system
        )
        if m:
            lat, lon, relative_alt, alt = m.lat / 1e7, m.lon / 1e7, m.relative_alt / 1e3, m.alt / 1e3
        else:
            lat, lon, relative_alt, alt = math.nan, math.nan, math.nan, math.nan
        return mavtypes.GPSPosition(lat=lat, lon=lon, relative_alt=relative_alt, alt=alt)

    def position_local(self, source_system: int|None = None) -> mavtypes.LocalPosition:
        """Returns the current local NED position from ``LOCAL_POSITION_NED``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            mavtypes.LocalPosition:
                - x (float): North (m).
                - y (float): East (m).
                - z (float): Down (m).

        Note:
            All returned values are ``NaN`` if no ``LOCAL_POSITION_NED`` message has been received.
        """
        m = self.get_msg(
            msg_type="LOCAL_POSITION_NED",
            source_system=source_system
        )
        if m:
            x, y, z = m.x, m.y, m.z
        else:
            x, y, z = math.nan, math.nan, math.nan
        return mavtypes.LocalPosition(x=x, y=y, z=z)

    def angles(self, source_system: int|None = None) -> mavtypes.Angles:
        """Returns the current attitude Euler angles from ``ATTITUDE``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            mavtypes.Angles:
                - roll (float): Rotation around the longitudinal axis (front-back), in ``[-pi, +pi]`` rad.
                - pitch (float): Rotation around the lateral axis (left-right), in ``[-pi, +pi]`` rad.
                - yaw (float): Rotation around the vertical axis (up-down), in ``[-pi, +pi]`` rad.

        Note:
            All returned values are ``NaN`` if no ``ATTITUDE`` message has been received.
        """
        m = self.get_msg(
            msg_type="ATTITUDE",
            source_system=source_system
        )
        if m:
            roll, pitch, yaw = m.roll, m.pitch, m.yaw
        else:
            roll, pitch, yaw = math.nan, math.nan, math.nan
        return mavtypes.Angles(roll=roll, pitch=pitch, yaw=yaw)

    def angular_rates(self, source_system: int|None = None) -> mavtypes.AnglesRates:
        """Returns the current angular velocities from ``ATTITUDE``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            mavtypes.AnglesRates:
                - rollspeed (float): Rotation speed around the longitudinal axis (front-back) in rad/s.
                - pitchspeed (float): Rotation speed around the lateral axis (left-right) in rad/s.
                - yawspeed (float): Rotation speed around the vertical axis (up-down) in rad/s.

        Note:
            All returned values are ``NaN`` if no ``ATTITUDE`` message has been received.
        """
        m = self.get_msg(
            msg_type="ATTITUDE",
            source_system=source_system
        )
        if m:
            rollspeed, pitchspeed, yawspeed = m.rollspeed, m.pitchspeed, m.yawspeed
        else:
            rollspeed, pitchspeed, yawspeed = math.nan, math.nan, math.nan
        return mavtypes.AnglesRates(rollspeed=rollspeed, pitchspeed=pitchspeed, yawspeed=yawspeed)

    def speed(self, source_system: int|None = None) -> mavtypes.Speed:
        """Returns the current NED velocity components from ``GLOBAL_POSITION_INT``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            mavtypes.Speed:
                - vx (float): Velocity in m/s towards North.
                - vy (float): Velocity in m/s towards East.
                - vz (float): Velocity in m/s downwards.

        Note:
            All returned values are ``NaN`` if no ``GLOBAL_POSITION_INT`` message has been received.
        """
        m = self.get_msg(
            msg_type="GLOBAL_POSITION_INT",
            source_system=source_system
        )
        if m:
            vx, vy, vz = m.vx / 1e2, m.vy / 1e2, m.vz / 1e2
        else:
            vx, vy, vz = math.nan, math.nan, math.nan
        return mavtypes.Speed(vx=vx, vy=vy, vz=vz)

    def speed_module(self, source_system: int|None = None) -> float:
        """Returns the 3D velocity magnitude computed from ``speed()``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            float: 3D speed magnitude in m/s.

        Note:
            Returns ``NaN`` if no velocity data has been received.
        """
        vx, vy, vz = self.speed(source_system=source_system)
        if math.isnan(vx) or math.isnan(vy) or math.isnan(vz):
            return math.nan
        return math.sqrt(vx**2+vy**2+vz**2)

    def vfr_hud(self, source_system: int|None = None) -> mavtypes.VfrHud:
        """Returns aeronautical HUD metrics from ``VFR_HUD``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            mavtypes.VfrHud:
                - airspeed (float): Current airspeed in m/s.
                - groundspeed (float): Current horizontal ground speed in m/s.
                - heading (int|float): Current compass heading in degrees (``0``-``360``, ``0`` = North).
                - throttle (int|float): Current throttle setting in percent (``0``-``100``).
                - alt (float): Current altitude (MSL) in meters.
                - climb (float): Current climb rate in m/s.

        Note:
            All returned values are ``NaN`` if no ``VFR_HUD`` message has been received.
        """
        m = self.get_msg(
            msg_type="VFR_HUD",
            source_system=source_system
        )
        if m:
            return mavtypes.VfrHud(
                airspeed=float(m.airspeed),
                groundspeed=float(m.groundspeed),
                heading=int(m.heading),
                throttle=int(m.throttle),
                alt=float(m.alt),
                climb=float(m.climb)
            )
        return mavtypes.VfrHud(
            airspeed=math.nan,
            groundspeed=math.nan,
            heading=math.nan,
            throttle=math.nan,
            alt=math.nan,
            climb=math.nan
        )

    def airspeed(self, source_system: int|None = None) -> float:
        """Returns the current airspeed (calibrated/indicated on fixed-wing aircraft) from ``VFR_HUD``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            float: Airspeed in m/s.

        Note:
            Returns ``NaN`` if no ``VFR_HUD`` message has been received.
        """
        m = self.get_msg(
            msg_type="VFR_HUD",
            source_system=source_system
        )
        if m:
            return float(m.airspeed)
        return math.nan

    def groundspeed(self, source_system: int|None = None) -> float:
        """Returns the current horizontal ground speed from ``VFR_HUD``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            float: Ground speed in m/s.

        Note:
            Returns ``NaN`` if no ``VFR_HUD`` message has been received.
        """
        m = self.get_msg(
            msg_type="VFR_HUD",
            source_system=source_system
        )
        if m:
            return float(m.groundspeed)
        return math.nan

    def heading(self, source_system: int|None = None) -> int|float:
        """Returns the current compass heading from ``VFR_HUD``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            int|float: Heading in degrees (``0``-``360``, ``0`` = North).

        Note:
            Returns ``NaN`` if no ``VFR_HUD`` message has been received.
        """
        m = self.get_msg(
            msg_type="VFR_HUD",
            source_system=source_system
        )
        if m:
            return int(m.heading)
        return math.nan

    def throttle(self, source_system: int|None = None) -> int|float:
        """Returns the current throttle percentage from ``VFR_HUD``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            int|float: Throttle in percent (``0``-``100``).

        Note:
            Returns ``NaN`` if no ``VFR_HUD`` message has been received.
        """
        m = self.get_msg(
            msg_type="VFR_HUD",
            source_system=source_system
        )
        if m:
            return int(m.throttle)
        return math.nan

    def climb_rate(self, source_system: int|None = None) -> float:
        """Returns the current vertical climb rate (variometer) from ``VFR_HUD``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            float: Climb rate in m/s.

        Note:
            Returns ``NaN`` if no ``VFR_HUD`` message has been received.
        """
        m = self.get_msg(
            msg_type="VFR_HUD",
            source_system=source_system
        )
        if m:
            return float(m.climb)
        return math.nan

    def wind(self, source_system: int|None = None) -> mavtypes.Wind:
        """Returns the wind estimate from ``WIND`` (ArduPilot) or ``WIND_COV`` (PX4 / MAVLink common).

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            mavtypes.Wind:
                - direction (float): Wind direction (that wind is coming from) in degrees, normalized to ``[0, 360)`` (``0`` = North, ``90`` = East).
                - speed (float): Horizontal wind speed in ground plane in m/s.
                - speed_z (float): Vertical wind speed in m/s.

        Note:
            - Prefers ArduPilot's ``WIND`` message when available, and falls back to ``WIND_COV`` (PX4)
              converting ``(wind_x, wind_y)`` (North/East m/s) to speed and coming-from direction.
            - All returned values are ``NaN`` if neither ``WIND`` nor ``WIND_COV`` has been received.
        """
        m = self.get_msg(
            msg_type="WIND",
            source_system=source_system
        )
        if m:
            raw_dir = float(m.direction)
            return mavtypes.Wind(
                direction=(raw_dir % 360.0) if not math.isnan(raw_dir) else math.nan,
                speed=float(m.speed),
                speed_z=float(m.speed_z)
            )
        m_cov = self.get_msg(
            msg_type="WIND_COV",
            source_system=source_system
        )
        if m_cov:
            wx = float(m_cov.wind_x)
            wy = float(m_cov.wind_y)
            wz = float(m_cov.wind_z)
            if math.isnan(wx) or math.isnan(wy):
                speed = math.nan
                direction = math.nan
            else:
                speed = math.hypot(wx, wy)
                direction = 0.0 if speed == 0.0 else (math.degrees(math.atan2(-wy, -wx)) % 360.0)
            return mavtypes.Wind(
                direction=direction,
                speed=speed,
                speed_z=wz
            )
        return mavtypes.Wind(
            direction=math.nan,
            speed=math.nan,
            speed_z=math.nan
        )

    def nav_controller_output(self, source_system: int|None = None) -> mavtypes.NavControllerOutput:
        """Navigation controller output.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            mavtypes.NavControllerOutput:
                - nav_roll (float): Current desired roll in degrees.
                - nav_pitch (float): Current desired pitch in degrees.
                - nav_bearing (int|float): Current desired heading in degrees.
                - target_bearing (int|float): Bearing to current waypoint/target in degrees.
                - wp_dist (int|float): Distance to active waypoint in meters.
                - alt_error (float): Current altitude error in meters.
                - aspd_error (float): Current airspeed error in m/s.
                - xtrack_error (float): Current crosstrack error on x-y plane in meters.

        Note:
            - All returned values are ``NaN`` if no ``NAV_CONTROLLER_OUTPUT`` message has been received.
            - Use ``set_msg_rate("NAV_CONTROLLER_OUTPUT", rate)`` if your flight controller does not stream it by default.
            - On **ArduPlane** (Fixed-Wing / QuadPlane), ``NAV_CONTROLLER_OUTPUT.aspd_error`` is historically sent in
              ``cm/s`` (ArduPilot PR#7933); ``pyMAVLinCS`` automatically divides it by ``100.0`` so ``aspd_error`` is
              always returned in **m/s** consistently across ArduPilot and PX4.
        """
        m = self.get_msg(
            msg_type="NAV_CONTROLLER_OUTPUT",
            source_system=source_system
        )
        if m:
            aspd_error = float(m.aspd_error)
            if (
                self.autopilot_int(source_system=source_system) == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
                and self.vehicle_type_int(source_system=source_system) in (
                    mavutil.mavlink.MAV_TYPE_FIXED_WING,
                    *self._VTOL_MAV_TYPES,
                )
            ):
                aspd_error /= 100.0
            return mavtypes.NavControllerOutput(
                nav_roll=float(m.nav_roll),
                nav_pitch=float(m.nav_pitch),
                nav_bearing=int(m.nav_bearing),
                target_bearing=int(m.target_bearing),
                wp_dist=int(m.wp_dist),
                alt_error=float(m.alt_error),
                aspd_error=aspd_error,
                xtrack_error=float(m.xtrack_error),
            )
        return mavtypes.NavControllerOutput(
            nav_roll=math.nan,
            nav_pitch=math.nan,
            nav_bearing=math.nan,
            target_bearing=math.nan,
            wp_dist=math.nan,
            alt_error=math.nan,
            aspd_error=math.nan,
            xtrack_error=math.nan,
        )

    def motors_armed(self, source_system: int|None = None) -> bool|None:
        """Returns the motor arming status from ``HEARTBEAT``.

        Args:
            source_system (int|None): MAVLink system ID to check. Defaults to the master's ID.

        Returns:
            bool|None: ``True`` if the vehicle is armed, ``False`` otherwise, or ``None`` if unavailable.

        Note:
            Returns ``None`` if no autopilot ``HEARTBEAT`` has been received.
            Ignores ``HEARTBEAT`` messages from peripheral components sharing the same ``sysid``.
        """
        hb = self._get_vehicle_heartbeat(source_system=source_system)
        if hb is None:
            return None
        return bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def motors_disarmed(self, source_system: int|None = None) -> bool|None:
        """Returns the motor disarming status from ``HEARTBEAT``.

        Args:
            source_system (int|None): MAVLink system ID to check. Defaults to the master's ID.

        Returns:
            bool|None: ``True`` if the vehicle is disarmed, ``False`` otherwise, or ``None`` if unavailable.

        Note:
            Returns ``None`` if no autopilot ``HEARTBEAT`` (``MAV_COMP_ID_AUTOPILOT1``) has been received.
            Ignores ``HEARTBEAT`` messages from peripheral components sharing the same ``sysid``.
        """
        hb = self._get_vehicle_heartbeat(source_system=source_system)
        if hb is None:
            return None
        return not bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def mode(self, source_system: int|None = None) -> str:
        """Returns the current flight mode name (e.g., ``GUIDED``, ``AUTO``, ``RTL``).

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            str: Flight controller mode name.

        Note:
            Returns ``UNKNOWN`` if no valid autopilot ``HEARTBEAT`` has been received.
            Ignores ``HEARTBEAT`` messages from peripheral components sharing the same ``sysid``.
        """
        if float(mavutil.mavlink.WIRE_PROTOCOL_VERSION) >= 1:
            # MAVLink 1 or MAVLink 2
            hb = self._get_vehicle_heartbeat(source_system=source_system)
            if hb:
                if (
                    hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
                    and (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED)
                ):
                    mode_map = self._resolve_ardupilot_mode_map(hb.type, by_name=False)
                    if mode_map and hb.custom_mode in mode_map:
                        return mode_map[hb.custom_mode]
                elif (
                    hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4
                    and (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED)
                ):
                    pair = ((hb.custom_mode & 0xFF0000) >> 16, (hb.custom_mode & 0xFF000000) >> 24)
                    if pair in self._PX4_MODE_BY_PAIR:
                        return self._PX4_MODE_BY_PAIR[pair]
                return mavutil.mode_string_v10(hb)
            # Fallback: we check HIGH_LATENCY2
            high_latency2 = self.get_msg(
                msg_type="HIGH_LATENCY2",
                source_system=source_system
            )
            if high_latency2:
                if high_latency2.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
                    mode_map = self._resolve_ardupilot_mode_map(high_latency2.type, by_name=False)
                    if mode_map and high_latency2.custom_mode in mode_map:
                        return mode_map[high_latency2.custom_mode]
                elif high_latency2.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4:
                    # PX4 HIGH_LATENCY2 packs main_mode in low byte and sub_mode in high byte of uint16 custom_mode
                    pair = (high_latency2.custom_mode & 0xFF, (high_latency2.custom_mode >> 8) & 0xFF)
                    if pair in self._PX4_MODE_BY_PAIR:
                        return self._PX4_MODE_BY_PAIR[pair]
                return mavutil.mode_string_v10(high_latency2)
            return "UNKNOWN"
        elif float(mavutil.mavlink.WIRE_PROTOCOL_VERSION) == 0.9:
            # MAVLink 0.9
            sys_status = self.get_msg(
                msg_type="SYS_STATUS",
                source_system=source_system
            )
            if sys_status:
                return mavutil.mode_string_v09(sys_status)
            return "UNKNOWN"
        return "UNKNOWN"

    def custom_mode(self, source_system: int|None = None) -> int|float:
        """Returns ``HEARTBEAT.custom_mode`` (integer flight mode on ArduPilot; encodes Custom Main/Sub Mode on PX4).

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            int|float: Raw ``custom_mode`` value.

        Note:
            Returns ``NaN`` if no autopilot ``HEARTBEAT`` has been received.
        """
        hb = self._get_vehicle_heartbeat(source_system=source_system)
        if hb:
            return hb.custom_mode
        # Fallback: we check HIGH_LATENCY2
        high_latency2 = self.get_msg(
            msg_type="HIGH_LATENCY2",
            source_system=source_system
        )
        if high_latency2:
            if high_latency2.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4:
                return int(high_latency2.custom_mode) << 16
            return high_latency2.custom_mode
        return math.nan

    def base_mode(self, source_system: int|None = None) -> int|float:
        """Returns ``HEARTBEAT.base_mode`` (``MAV_MODE_FLAG`` bitmask; partially characterizes the mode on PX4).

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            int|float: Raw ``base_mode`` bitmask.

        Note:
            Returns ``NaN`` if no autopilot ``HEARTBEAT`` has been received.
        """
        hb = self._get_vehicle_heartbeat(source_system=source_system)
        if hb:
            return hb.base_mode
        return math.nan

    def custom_main_mode(self, source_system: int|None = None) -> int|float:
        """Returns the PX4 Custom Main Mode extracted from ``HEARTBEAT.custom_mode``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            int|float: Flight controller Custom Main Mode.

        Note:
            Returns ``NaN`` if no ``HEARTBEAT`` message has been received.
        """
        custom_mode = self.custom_mode(source_system=source_system)
        if math.isnan(custom_mode):
            return math.nan
        return (custom_mode & 0xFF0000) >> 16

    def custom_sub_mode(self, source_system: int|None = None) -> int|float:
        """Returns the PX4 Custom Sub Mode extracted from ``HEARTBEAT.custom_mode``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            int|float: Flight controller Custom Sub Mode.

        Note:
            Returns ``NaN`` if no ``HEARTBEAT`` message has been received.
        """
        custom_mode = self.custom_mode(source_system=source_system)
        if math.isnan(custom_mode):
            return math.nan
        return (custom_mode & 0xFF000000) >> 24

    def autopilot_int(self, source_system: int|None = None) -> int|float:
        """Returns the autopilot firmware identifier (``MAV_AUTOPILOT``).

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            int|float: ``MAV_AUTOPILOT`` numeric identifier.

        Note:
            Returns ``NaN`` if no autopilot ``HEARTBEAT`` has been received.
        """
        m = self._get_vehicle_heartbeat(source_system=source_system)
        if m:
            return m.autopilot
        return math.nan

    def autopilot_str(self, source_system: int|None = None) -> str:
        """Returns the autopilot firmware name.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            str: ``MAV_AUTOPILOT`` enum name (e.g., ``MAV_AUTOPILOT_PX4``, ``MAV_AUTOPILOT_ARDUPILOTMEGA``).

        Note:
            Returns ``UNKNOWN`` if no valid autopilot ``HEARTBEAT`` has been received.
        """
        m = self._get_vehicle_heartbeat(source_system=source_system)
        if m:
            if m.autopilot not in mavutil.mavlink.enums["MAV_AUTOPILOT"]:
                return f"UNKNOWN: {m.autopilot}"
            return mavutil.mavlink.enums["MAV_AUTOPILOT"][m.autopilot].name
        return "UNKNOWN"

    def vehicle_type_int(self, source_system: int|None = None) -> int|float:
        """Returns the vehicle type identifier (``MAV_TYPE``).

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            int|float: ``MAV_TYPE`` numeric identifier.

        Note:
            Returns ``NaN`` if no autopilot ``HEARTBEAT`` has been received.
        """
        m = self._get_vehicle_heartbeat(source_system=source_system)
        if m:
            return m.type
        return math.nan

    def vehicle_type_str(self, source_system: int|None = None) -> str:
        """Returns the vehicle type name.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            str: ``MAV_TYPE`` enum name (e.g., ``MAV_TYPE_FIXED_WING``, ``MAV_TYPE_QUADROTOR``).

        Note:
            Returns ``UNKNOWN`` if no valid autopilot ``HEARTBEAT`` has been received.
        """
        m = self._get_vehicle_heartbeat(source_system=source_system)
        if m:
            if m.type not in mavutil.mavlink.enums["MAV_TYPE"]:
                return f"UNKNOWN: {m.type}"
            return mavutil.mavlink.enums["MAV_TYPE"][m.type].name
        return "UNKNOWN"

    def vtol_state(self, source_system: int|None = None) -> int|float:
        """Current VTOL state.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            int|float: ``MAV_VTOL_STATE`` numeric value, or ``NaN`` if no ``EXTENDED_SYS_STATE`` message has been received.

        Note:
            - Returns ``MAV_VTOL_STATE_UNDEFINED`` on non-VTOL Fixed-Wing ArduPlane aircraft.
            - Returns ``MAV_VTOL_STATE_MC`` on ArduCopter multirotors.
        """
        m = self.get_msg(
            msg_type="EXTENDED_SYS_STATE",
            source_system=source_system
        )
        if m:
            return m.vtol_state
        return math.nan

    def vtol_state_str(self, source_system: int|None = None) -> str:
        """Current VTOL state.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            str: ``MAV_VTOL_STATE`` enum name, or ``UNKNOWN`` if no valid data has been received.
        """
        m = self.get_msg(
            msg_type="EXTENDED_SYS_STATE",
            source_system=source_system
        )
        if m:
            if m.vtol_state not in mavutil.mavlink.enums["MAV_VTOL_STATE"]:
                return f"UNKNOWN: {m.vtol_state}"
            return mavutil.mavlink.enums["MAV_VTOL_STATE"][m.vtol_state].name
        return "UNKNOWN"

    def landed_state(self, source_system: int|None = None) -> int|float:
        """Current landed state.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            int|float: ``MAV_LANDED_STATE`` numeric value, or ``NaN`` if no ``EXTENDED_SYS_STATE`` message has been received.
        """
        m = self.get_msg(
            msg_type="EXTENDED_SYS_STATE",
            source_system=source_system
        )
        if m:
            return m.landed_state
        return math.nan

    def landed_state_str(self, source_system: int|None = None) -> str:
        """Current landed state.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            str: ``MAV_LANDED_STATE`` enum name, or ``UNKNOWN`` if no valid data has been received.
        """
        m = self.get_msg(
            msg_type="EXTENDED_SYS_STATE",
            source_system=source_system
        )
        if m:
            if m.landed_state not in mavutil.mavlink.enums["MAV_LANDED_STATE"]:
                return f"UNKNOWN: {m.landed_state}"
            return mavutil.mavlink.enums["MAV_LANDED_STATE"][m.landed_state].name
        return "UNKNOWN"

    def battery_percentage(self, source_system: int|None = None) -> int|float:
        """Returns the remaining battery percentage from ``SYS_STATUS`` (requires battery monitor configuration).

        Args:
            source_system (int|None): MAVLink source system ID. Defaults to the master's ID.

        Returns:
            int|float: Remaining battery percentage (``0``-``100``).

        Note:
            Returns ``NaN`` if no ``SYS_STATUS`` message has been received or if the flight controller reports
            ``-1`` (remaining capacity unknown).
        """
        m = self.get_msg(
            msg_type="SYS_STATUS",
            source_system=source_system
        )
        if m:
            return int(m.battery_remaining) if m.battery_remaining != -1 else math.nan
        return math.nan

    def battery_voltage(self, source_system: int|None = None) -> float:
        """Returns the current battery voltage from ``SYS_STATUS``.

        Args:
            source_system (int|None): MAVLink source system ID. Defaults to the master's ID.

        Returns:
            float: Battery voltage in volts (V).

        Note:
            Returns ``NaN`` if no ``SYS_STATUS`` message has been received.
        """
        m = self.get_msg(
            msg_type="SYS_STATUS",
            source_system=source_system
        )
        if m:
            return m.voltage_battery / 1e3 if m.voltage_battery != 65535 else math.nan
        return math.nan

    def gps_3d_fix(self, source_system: int|None = None) -> bool|None:
        """Returns whether the vehicle has a 3D GPS fix from ``GPS_RAW_INT``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            bool|None: ``True`` if a 3D GPS fix is active, ``False`` otherwise, or ``None`` if unavailable.

        Note:
            Returns ``None`` if no ``GPS_RAW_INT`` message has been received.
        """
        m = self.get_msg(
            msg_type="GPS_RAW_INT",
            source_system=source_system
        )
        if m is None:
            return None
        return bool(m.fix_type >= 3 and (m.lat != 0 or m.lon != 0))

    def airspeed_healthy(self, source_system: int|None = None) -> bool|None:
        """Airspeed / differential-pressure (Pitot) sensor health.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            bool|None:
                - ``True`` if an airspeed sensor is present and healthy.
                - ``False`` if an airspeed sensor is present but unhealthy / failed.
                - ``None`` if no ``SYS_STATUS`` message has been received or no airspeed sensor is present on the vehicle.
        """
        m = self.get_msg(
            msg_type="SYS_STATUS",
            source_system=source_system
        )
        if m is None:
            return None
        bit = mavutil.mavlink.MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE
        if not (m.onboard_control_sensors_present & bit):
            return None
        return bool(m.onboard_control_sensors_health & bit)

    def ekf_status(self, source_system: int|None = None) -> mavtypes.EkfStatus:
        """EKF health flags and innovation variance ratios from ``EKF_STATUS_REPORT`` (ArduPilot) or ``ESTIMATOR_STATUS`` (PX4).

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            mavtypes.EkfStatus:
                - flags (int|float): ``EKF_STATUS_FLAGS`` (ArduPilot) or ``ESTIMATOR_STATUS_FLAGS`` (PX4) bitmask.
                - velocity_variance (float): Velocity variance ratio (``vel_ratio`` on PX4).
                - pos_horiz_variance (float): Horizontal position variance ratio (``pos_horiz_ratio`` on PX4).
                - pos_vert_variance (float): Vertical position variance ratio (``pos_vert_ratio`` on PX4).
                - compass_variance (float): Compass/heading variance ratio (``mag_ratio`` on PX4).
                - terrain_alt_variance (float): Terrain/HAGL altitude variance ratio (``hagl_ratio`` on PX4).

        Note:
            - Prefers ArduPilot's ``EKF_STATUS_REPORT`` when available, and falls back to MAVLink common
              ``ESTIMATOR_STATUS`` (PX4).
            - All returned values are ``NaN`` if neither message has been received. Use
              ``set_msg_rate("EKF_STATUS_REPORT", rate)`` or ``set_msg_rate("ESTIMATOR_STATUS", rate)`` if needed.
        """
        m = self.get_msg(
            msg_type="EKF_STATUS_REPORT",
            source_system=source_system
        )
        if m:
            return mavtypes.EkfStatus(
                flags=int(m.flags),
                velocity_variance=float(m.velocity_variance),
                pos_horiz_variance=float(m.pos_horiz_variance),
                pos_vert_variance=float(m.pos_vert_variance),
                compass_variance=float(m.compass_variance),
                terrain_alt_variance=float(m.terrain_alt_variance),
            )
        m_est = self.get_msg(
            msg_type="ESTIMATOR_STATUS",
            source_system=source_system
        )
        if m_est:
            return mavtypes.EkfStatus(
                flags=int(m_est.flags),
                velocity_variance=float(m_est.vel_ratio),
                pos_horiz_variance=float(m_est.pos_horiz_ratio),
                pos_vert_variance=float(m_est.pos_vert_ratio),
                compass_variance=float(m_est.mag_ratio),
                terrain_alt_variance=float(m_est.hagl_ratio),
            )
        return mavtypes.EkfStatus(
            flags=math.nan,
            velocity_variance=math.nan,
            pos_horiz_variance=math.nan,
            pos_vert_variance=math.nan,
            compass_variance=math.nan,
            terrain_alt_variance=math.nan,
        )

    def gps_info(self, source_system: int|None = None) -> mavtypes.GpsInfo:
        """Returns detailed GPS receiver diagnostics from ``GPS_RAW_INT``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            mavtypes.GpsInfo:
                - fix_type (int|float): ``GPS_FIX_TYPE`` numeric fix status.
                - fix_type_str (str): ``GPS_FIX_TYPE`` enum name (e.g., ``GPS_FIX_TYPE_3D_FIX``).
                - satellites_visible (int|float): Number of visible satellites.
                - hdop (float): Horizontal dilution of position (HDOP).
                - vdop (float): Vertical dilution of position (VDOP).
                - groundspeed (float): GPS ground speed in m/s.
                - cog (float): Course over ground in degrees (``0``-``360``).

        Note:
            Numeric fields are ``NaN`` (and ``fix_type_str`` is ``UNKNOWN``) if no ``GPS_RAW_INT`` message has been
            received or if the flight controller reports an unknown sentinel value.
        """
        m = self.get_msg(
            msg_type="GPS_RAW_INT",
            source_system=source_system
        )
        if m is None:
            return mavtypes.GpsInfo(
                fix_type=math.nan,
                fix_type_str="UNKNOWN",
                satellites_visible=math.nan,
                hdop=math.nan,
                vdop=math.nan,
                groundspeed=math.nan,
                cog=math.nan,
            )

        fix_type = int(m.fix_type)
        gps_fix_enums = mavutil.mavlink.enums.get("GPS_FIX_TYPE", {})
        fix_type_str = gps_fix_enums[fix_type].name if fix_type in gps_fix_enums else f"UNKNOWN: {fix_type}"
        satellites = int(m.satellites_visible) if m.satellites_visible != 255 else math.nan
        hdop = (m.eph / 100.0) if m.eph != 65535 else math.nan
        vdop = (m.epv / 100.0) if m.epv != 65535 else math.nan
        groundspeed = (m.vel / 100.0) if m.vel != 65535 else math.nan
        cog = (m.cog / 100.0) if m.cog != 65535 else math.nan

        return mavtypes.GpsInfo(
            fix_type=fix_type,
            fix_type_str=fix_type_str,
            satellites_visible=satellites,
            hdop=hdop,
            vdop=vdop,
            groundspeed=groundspeed,
            cog=cog,
        )

    def battery_status(self,
            source_system: int|None = None,
            battery_id: int = 0
        ) -> mavtypes.BatteryStatus:
        """Returns detailed battery telemetry from ``BATTERY_STATUS`` (with ``SYS_STATUS`` fallback).

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.
            battery_id (int): Battery instance ID (``0`` = primary ``BATT1``, ``1`` = ``BATT2``, etc.). Default: ``0``.

        Returns:
            mavtypes.BatteryStatus:
                - voltage (float): Total battery pack voltage in volts (V).
                - current (float): Battery current draw in amperes (A).
                - remaining (int|float): Remaining battery capacity in percent (``0``-``100``).
                - consumed_mah (float): Consumed charge in milliampere-hours (mAh).
                - temperature (float): Battery temperature in degrees Celsius.
                - cell_voltages (tuple[float, ...]): Valid per-cell voltages in volts (V), or ``()`` if unavailable.
                - time_remaining (int|float): Estimated remaining battery time in seconds.

        Note:
            - Unavailable fields default to ``NaN`` (and ``cell_voltages`` to ``()``).
            - Use ``set_msg_rate("BATTERY_STATUS", rate)`` if your flight controller does not stream ``BATTERY_STATUS`` by default.
            - When per-cell measurements are unavailable, both **ArduPilot** and **PX4** place total pack voltage in
              ``voltages`` (splitting packs above ``65.534 V`` across ``65534 mV`` chunks). ``voltage`` is computed by
              summing all non-``65535`` entries, and ``cell_voltages`` reflects those reported entries.
        """
        empty = mavtypes.BatteryStatus(
            voltage=math.nan,
            current=math.nan,
            remaining=math.nan,
            consumed_mah=math.nan,
            temperature=math.nan,
            cell_voltages=(),
            time_remaining=math.nan,
        )
        if isinstance(battery_id, bool) or not isinstance(battery_id, int) or battery_id < 0:
            return empty

        m_bat = self.get_msg(msg_type=f"BATTERY_STATUS[{battery_id}]", source_system=source_system)
        if m_bat is None:
            raw_bat = self.get_msg(msg_type="BATTERY_STATUS", source_system=source_system)
            if raw_bat is not None and int(getattr(raw_bat, "id", 0)) == battery_id:
                m_bat = raw_bat
        m_sys = self.get_msg(msg_type="SYS_STATUS", source_system=source_system) if battery_id == 0 else None
        if m_bat is None and m_sys is None:
            return empty

        cell_voltages: list[float] = []
        voltage = math.nan
        current = math.nan
        remaining: int|float = math.nan
        consumed_mah = math.nan
        temperature = math.nan
        time_remaining: int|float = math.nan

        if m_bat is not None:
            raw_cells = list(getattr(m_bat, "voltages", ()))
            for mv in raw_cells:
                if mv != 65535:
                    cell_voltages.append(mv / 1000.0)
            for mv in getattr(m_bat, "voltages_ext", ()):
                if mv not in (0, 65535):
                    cell_voltages.append(mv / 1000.0)
            if cell_voltages:
                voltage = sum(cell_voltages)
            if m_bat.current_battery != -1:
                current = m_bat.current_battery / 100.0
            if m_bat.battery_remaining != -1:
                remaining = int(m_bat.battery_remaining)
            if m_bat.current_consumed != -1:
                consumed_mah = float(m_bat.current_consumed)
            if m_bat.temperature != 32767:
                temperature = m_bat.temperature / 100.0
            raw_time = getattr(m_bat, "time_remaining", 0)
            if raw_time > 0:
                time_remaining = int(raw_time)

        if m_sys is not None:
            if math.isnan(voltage) and m_sys.voltage_battery != 65535:
                voltage = m_sys.voltage_battery / 1000.0
            if math.isnan(current) and m_sys.current_battery != -1:
                current = m_sys.current_battery / 100.0
            if math.isnan(remaining) and m_sys.battery_remaining != -1:
                remaining = int(m_sys.battery_remaining)

        return mavtypes.BatteryStatus(
            voltage=voltage,
            current=current,
            remaining=remaining,
            consumed_mah=consumed_mah,
            temperature=temperature,
            cell_voltages=tuple(cell_voltages),
            time_remaining=time_remaining,
        )

    def rangefinder(self,
            source_system: int|None = None,
            sensor_id: int|None = None,
            orientation: int|None = None
        ) -> mavtypes.Rangefinder:
        """Returns rangefinder / distance sensor measurements from ``DISTANCE_SENSOR`` and/or ``RANGEFINDER``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.
            sensor_id (int|None): Optional ``DISTANCE_SENSOR.id`` to select a specific sensor instance
                (e.g., ``0`` for primary rangefinder; avoids mixing with proximity/obstacle sensors). Default: ``None``.
            orientation (int|None): Optional ``MAV_SENSOR_ORIENTATION`` filter (e.g.,
                ``MAV_SENSOR_ROTATION_PITCH_270`` for downward AGL). Default: ``None``.

        Returns:
            mavtypes.Rangefinder:
                - distance (float): Measured distance in meters (AGL or obstacle distance).
                - min_distance (float): Minimum measurable distance in meters.
                - max_distance (float): Maximum measurable distance in meters.
                - orientation (int|float): ``MAV_SENSOR_ORIENTATION`` mounting orientation.
                - signal_quality (int|float): Signal quality percentage (``1``-``100``).
                - voltage (float): Analog rangefinder voltage in volts (V) from ``RANGEFINDER``.

        Note:
            - All unavailable fields are ``NaN``. When both ``DISTANCE_SENSOR`` and ``RANGEFINDER`` match,
              ``distance`` uses the most recently received message.
            - On **ArduPilot** vehicles with multiple rangefinders or a 360-degree proximity LiDAR (which also emits
              ``DISTANCE_SENSOR``), pass ``sensor_id`` or ``orientation`` to isolate the desired sensor.
            - The ``RANGEFINDER`` message (primary downward sensor) is only merged when ``sensor_id`` is ``None`` or
              ``0`` and ``orientation`` is ``None`` or ``MAV_SENSOR_ROTATION_PITCH_270``.
        """
        empty = mavtypes.Rangefinder(
            distance=math.nan,
            min_distance=math.nan,
            max_distance=math.nan,
            orientation=math.nan,
            signal_quality=math.nan,
            voltage=math.nan,
        )
        if sensor_id is not None and (isinstance(sensor_id, bool) or not isinstance(sensor_id, int) or sensor_id < 0):
            return empty

        m_ds = None
        if sensor_id is not None:
            m_ds = self.get_msg(msg_type=f"DISTANCE_SENSOR[{sensor_id}]", source_system=source_system)
            if m_ds is None:
                raw_ds = self.get_msg(msg_type="DISTANCE_SENSOR", source_system=source_system)
                if raw_ds is not None and int(getattr(raw_ds, "id", -1)) == sensor_id:
                    m_ds = raw_ds
            if m_ds is not None and orientation is not None and int(m_ds.orientation) != orientation:
                m_ds = None
        elif orientation is not None:
            raw_ds = self.get_msg(msg_type="DISTANCE_SENSOR", source_system=source_system)
            if raw_ds is not None:
                instances = getattr(raw_ds, "_instances", None)
                candidates = list(instances.values()) if isinstance(instances, dict) and instances else [raw_ds]
                matching = [c for c in candidates if int(c.orientation) == orientation]
                if matching:
                    m_ds = max(
                        matching,
                        key=lambda c: (
                            getattr(c, "_mavlincs_monotonic_ts", None)
                            if getattr(c, "_mavlincs_monotonic_ts", None) is not None
                            else getattr(c, "_timestamp", 0.0)
                        ),
                    )
        else:
            m_ds = self.get_msg(msg_type="DISTANCE_SENSOR", source_system=source_system)

        use_rf_msg = (
            sensor_id in (None, 0)
            and orientation in (None, mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_270)
        )
        m_rf = self.get_msg(msg_type="RANGEFINDER", source_system=source_system) if use_rf_msg else None
        if m_ds is None and m_rf is None:
            return empty

        distance = math.nan
        min_distance = math.nan
        max_distance = math.nan
        orientation_out: int|float = math.nan
        signal_quality: int|float = math.nan
        voltage = math.nan

        if m_ds is not None:
            distance = m_ds.current_distance / 100.0
            min_distance = m_ds.min_distance / 100.0
            max_distance = m_ds.max_distance / 100.0
            orientation_out = int(m_ds.orientation)
            sq = getattr(m_ds, "signal_quality", 0)
            if sq > 0:
                signal_quality = int(sq)

        if m_rf is not None:
            voltage = float(m_rf.voltage)
            if m_ds is None:
                rf_is_newer = True
            else:
                rf_mono = getattr(m_rf, "_mavlincs_monotonic_ts", None)
                ds_mono = getattr(m_ds, "_mavlincs_monotonic_ts", None)
                if rf_mono is not None and ds_mono is not None:
                    rf_is_newer = (rf_mono >= ds_mono)
                else:
                    rf_is_newer = (getattr(m_rf, "_timestamp", 0) >= getattr(m_ds, "_timestamp", 0))
            if rf_is_newer:
                distance = float(m_rf.distance)

        return mavtypes.Rangefinder(
            distance=distance,
            min_distance=min_distance,
            max_distance=max_distance,
            orientation=orientation_out,
            signal_quality=signal_quality,
            voltage=voltage,
        )

    def radio_status(self, source_system: int|None = None) -> mavtypes.RadioStatus:
        """Returns telemetry radio link diagnostics from ``RADIO_STATUS``.

        Args:
            source_system (int|None): MAVLink system ID of the radio/vehicle. Defaults to the master's ID.

        Returns:
            mavtypes.RadioStatus:
                - rssi (int|float): Local (GCS) signal strength indicator.
                - remrssi (int|float): Remote (vehicle) signal strength indicator.
                - txbuf (int|float): Remaining free transmit buffer space in percent.
                - noise (int|float): Local background noise level.
                - remnoise (int|float): Remote background noise level.
                - rxerrors (int|float): Receive error count.
                - fixed (int|float): Count of error-corrected packets.

        Note:
            All returned values are ``NaN`` if no ``RADIO_STATUS`` message has been received (or for fields reported as ``255`` unknown).
        """
        m = self.get_msg(msg_type="RADIO_STATUS", source_system=source_system)
        if m is None:
            return mavtypes.RadioStatus(
                rssi=math.nan,
                remrssi=math.nan,
                txbuf=math.nan,
                noise=math.nan,
                remnoise=math.nan,
                rxerrors=math.nan,
                fixed=math.nan,
            )
        return mavtypes.RadioStatus(
            rssi=int(m.rssi) if m.rssi != 255 else math.nan,
            remrssi=int(m.remrssi) if m.remrssi != 255 else math.nan,
            txbuf=int(m.txbuf),
            noise=int(m.noise) if m.noise != 255 else math.nan,
            remnoise=int(m.remnoise) if m.remnoise != 255 else math.nan,
            rxerrors=int(m.rxerrors),
            fixed=int(m.fixed),
        )

    def rc_channels(self, source_system: int|None = None) -> mavtypes.RcChannels:
        """Returns RC receiver channel PWM values and RSSI from ``RC_CHANNELS``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            mavtypes.RcChannels:
                - chancount (int|float): Total number of active RC channels received.
                - channels (tuple[int, ...]): Raw PWM values in microseconds for active channels (``chan1_raw`` to ``chanN_raw``).
                - rssi (int|float): RC receive signal strength indicator (``0``-``254``).

        Note:
            Returns ``chancount=NaN``, ``channels=()``, ``rssi=NaN`` if no ``RC_CHANNELS`` message has been received.
            ``rssi`` is ``NaN`` when reported as ``255`` (unknown).
        """
        m = self.get_msg(msg_type="RC_CHANNELS", source_system=source_system)
        if m is None:
            return mavtypes.RcChannels(
                chancount=math.nan,
                channels=(),
                rssi=math.nan,
            )
        chancount = int(m.chancount)
        n_active = max(0, min(chancount, 18))
        channels = tuple(int(getattr(m, f"chan{i}_raw")) for i in range(1, n_active + 1))
        rssi = int(m.rssi) if m.rssi != 255 else math.nan
        return mavtypes.RcChannels(
            chancount=chancount,
            channels=channels,
            rssi=rssi,
        )

    def sensor_health(self, source_system: int|None = None) -> mavtypes.SensorHealth:
        """Returns a pre-flight onboard sensor health diagnostic snapshot from ``SYS_STATUS``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            mavtypes.SensorHealth:
                - gyro (bool|None): 3D gyroscope health.
                - accel (bool|None): 3D accelerometer health.
                - mag (bool|None): 3D magnetometer health.
                - baro (bool|None): Barometer (absolute pressure) health.
                - airspeed (bool|None): Airspeed (differential pressure) sensor health.
                - gps (bool|None): GPS receiver health.
                - rc_receiver (bool|None): RC receiver health.
                - battery (bool|None): Battery monitor health.
                - prearm_check (bool|None): Overall pre-arm check status.
                - present_flags (int|float): Raw ``onboard_control_sensors_present`` bitmask.
                - enabled_flags (int|float): Raw ``onboard_control_sensors_enabled`` bitmask.
                - health_flags (int|float): Raw ``onboard_control_sensors_health`` bitmask.

        Note:
            - Each boolean field is ``True`` if the sensor is present and healthy, ``False`` if present and unhealthy,
              or ``None`` if not present on the vehicle (or if no ``SYS_STATUS`` message has been received).
            - For ``prearm_check``, on **ArduPilot** also returns ``None`` when pre-arm checks are disabled
              (``onboard_control_sensors_enabled`` bit cleared, e.g., ``ARMING_CHECK = 0``). On **PX4**,
              ``MAV_SYS_STATUS_PREARM_CHECK`` is only reported in ``onboard_control_sensors_health``
              (never in ``present`` or ``enabled``), so ``prearm_check`` reflects ``bool(health & bit)`` directly.
        """
        m = self.get_msg(msg_type="SYS_STATUS", source_system=source_system)
        if m is None:
            return mavtypes.SensorHealth(
                gyro=None,
                accel=None,
                mag=None,
                baro=None,
                airspeed=None,
                gps=None,
                rc_receiver=None,
                battery=None,
                prearm_check=None,
                present_flags=math.nan,
                enabled_flags=math.nan,
                health_flags=math.nan,
            )

        present = int(m.onboard_control_sensors_present)
        enabled = int(m.onboard_control_sensors_enabled)
        health = int(m.onboard_control_sensors_health)
        is_px4 = (self.autopilot_int(source_system=source_system) == mavutil.mavlink.MAV_AUTOPILOT_PX4)

        def _check(bit: int, require_enabled: bool = False) -> bool|None:
            if not (present & bit) or (require_enabled and not (enabled & bit)):
                return None
            return bool(health & bit)

        prearm_bit = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
        prearm_check = bool(health & prearm_bit) if is_px4 else _check(prearm_bit, require_enabled=True)

        return mavtypes.SensorHealth(
            gyro=_check(mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_GYRO),
            accel=_check(mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_ACCEL),
            mag=_check(mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_MAG),
            baro=_check(mavutil.mavlink.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE),
            airspeed=_check(mavutil.mavlink.MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE),
            gps=_check(mavutil.mavlink.MAV_SYS_STATUS_SENSOR_GPS),
            rc_receiver=_check(mavutil.mavlink.MAV_SYS_STATUS_SENSOR_RC_RECEIVER),
            battery=_check(mavutil.mavlink.MAV_SYS_STATUS_SENSOR_BATTERY),
            prearm_check=prearm_check,
            present_flags=present,
            enabled_flags=enabled,
            health_flags=health,
        )

    def vibration(self, source_system: int|None = None) -> mavtypes.Vibration:
        """Returns IMU vibration levels and accelerometer clipping counts from ``VIBRATION``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            mavtypes.Vibration:
                - vibration_x (float): X-axis vibration level in m/s².
                - vibration_y (float): Y-axis vibration level in m/s².
                - vibration_z (float): Z-axis vibration level in m/s².
                - clipping_0 (int|float): First accelerometer clipping count.
                - clipping_1 (int|float): Second accelerometer clipping count.
                - clipping_2 (int|float): Third accelerometer clipping count.

        Note:
            All returned values are ``NaN`` if no ``VIBRATION`` message has been received.
            Use ``set_msg_rate("VIBRATION", rate)`` if your flight controller does not stream it by default.
        """
        m = self.get_msg(msg_type="VIBRATION", source_system=source_system)
        if m is None:
            return mavtypes.Vibration(
                vibration_x=math.nan,
                vibration_y=math.nan,
                vibration_z=math.nan,
                clipping_0=math.nan,
                clipping_1=math.nan,
                clipping_2=math.nan,
            )
        return mavtypes.Vibration(
            vibration_x=float(m.vibration_x),
            vibration_y=float(m.vibration_y),
            vibration_z=float(m.vibration_z),
            clipping_0=int(m.clipping_0),
            clipping_1=int(m.clipping_1),
            clipping_2=int(m.clipping_2),
        )

    def servo_pwm(self, servo_channel: int, source_system: int|None = None) -> float:
        """Returns the current PWM output of a servo channel from ``SERVO_OUTPUT_RAW``.

        Args:
            servo_channel (int): Servo channel (``1``-``32`` on ArduPilot/MAVLink 2).
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            float: PWM value in microseconds (typically ``1000``-``2000``).

        Note:
            Returns ``NaN`` if ``servo_channel`` is out of range or no matching ``SERVO_OUTPUT_RAW``
            message has been received.
        """
        if isinstance(servo_channel, bool) or not isinstance(servo_channel, int) or not (1 <= servo_channel <= 32):
            return math.nan
        port = (servo_channel - 1) // 16
        local_ch = ((servo_channel - 1) % 16) + 1
        m = self.get_msg(msg_type=f"SERVO_OUTPUT_RAW[{port}]", source_system=source_system)
        if m is None:
            raw = self.get_msg(msg_type="SERVO_OUTPUT_RAW", source_system=source_system)
            if raw is not None and int(getattr(raw, "port", 0)) == port:
                m = raw
        if m is None:
            return math.nan
        return getattr(m, f"servo{local_ch}_raw", math.nan)

    def gimbal_angles(self,
            source_system: int|None = None,
            gimbal_device_id: int = 0
        ) -> mavtypes.GimbalAngles:
        """Returns the current gimbal attitude angles in degrees from ``GIMBAL_DEVICE_ATTITUDE_STATUS``.

        Args:
            source_system (int|None): MAVLink system ID of the vehicle. Defaults to the master's ID.
            gimbal_device_id (int): Gimbal instance / device ID (``0`` = primary gimbal, ``1`` = ``MNT1``,
                ``2`` = ``MNT2``, or MAVLink component ID ``154``-``159``). Default: ``0``.

        Returns:
            mavtypes.GimbalAngles:
                - roll (float): Roll in degrees.
                - pitch (float): Pitch in degrees.
                - yaw (float): Yaw in degrees.

        Note:
            - All returned values are ``NaN`` if no matching ``GIMBAL_DEVICE_ATTITUDE_STATUS`` has been received.
            - On **ArduPilot**, ``yaw`` is reported in **body frame** (relative to the vehicle nose).
        """
        if self.master is None:
            return mavtypes.GimbalAngles(roll=math.nan, pitch=math.nan, yaw=math.nan)
        if source_system is None:
            source_system = self.master.target_system

        with self._link_lock:
            if gimbal_device_id == 0:
                m = self._gimbal_attitudes.get((source_system, 1))
            else:
                m = self._gimbal_attitudes.get((source_system, int(gimbal_device_id)))

        if m is None:
            raw = self.get_msg(msg_type="GIMBAL_DEVICE_ATTITUDE_STATUS", source_system=source_system)
            if raw is not None and (
                gimbal_device_id == 0
                or int(getattr(raw, "gimbal_device_id", 0) or raw.get_srcComponent()) == int(gimbal_device_id)
            ):
                m = raw

        if m is None:
            return mavtypes.GimbalAngles(roll=math.nan, pitch=math.nan, yaw=math.nan)
        roll, pitch, yaw = _Core.quaternion_to_euler(q=m.q)
        return mavtypes.GimbalAngles(roll=math.degrees(roll), pitch=math.degrees(pitch), yaw=math.degrees(yaw))

    def current_waypoint_seq(self, source_system: int|None = None) -> int|float:
        """Returns the active mission waypoint sequence number from ``MISSION_CURRENT``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            int|float: Active waypoint sequence number.

        Note:
            Returns ``NaN`` if no ``MISSION_CURRENT`` message has been received.
        """
        m = self.get_msg(
            msg_type="MISSION_CURRENT",
            source_system=source_system
        )
        if m:
            return m.seq
        return math.nan

    def is_waypoint_mission_completed(self, source_system: int|None = None) -> bool|None:
        """Checks whether the active waypoint mission is completed using ``MISSION_CURRENT``.

        Args:
            source_system (int|None): MAVLink system ID of the device. Defaults to the master's ID.

        Returns:
            bool|None: ``True`` if the mission is completed, ``False`` otherwise, or ``None`` if unavailable.

        Note:
            Returns ``None`` if no ``MISSION_CURRENT`` message has been received.
        """
        m = self.get_msg(
            msg_type="MISSION_CURRENT",
            source_system=source_system
        )
        if m is None:
            return None
        if hasattr(m, "mission_state") and m.mission_state != mavutil.mavlink.MISSION_STATE_UNKNOWN:
            return bool(m.mission_state == mavutil.mavlink.MISSION_STATE_COMPLETE)
        return False

    def home_position(self, source_system: int|None = None) -> mavtypes.HomePosition:
        """Returns the cached ``HOME_POSITION`` coordinates.

        Args:
            source_system (int|None): MAVLink source system ID. Defaults to the master's ID.

        Returns:
            mavtypes.HomePosition:
                - latitude_home (float): HOME latitude in degrees.
                - longitude_home (float): HOME longitude in degrees.
                - altitude_home (float): HOME altitude (MSL) in meters.

        Note:
            All returned values are ``NaN`` if no ``HOME_POSITION`` message has been received.
        """
        m = self.get_msg(
            msg_type="HOME_POSITION",
            source_system=source_system
        )
        if m:
            lat, lon, alt = m.latitude / 1e7, m.longitude / 1e7, m.altitude / 1e3
        else:
            lat, lon, alt = math.nan, math.nan, math.nan
        return mavtypes.HomePosition(latitude_home=lat, longitude_home=lon, altitude_home=alt)

    def ekf_origin(self, source_system: int|None = None) -> mavtypes.EkfOrigin:
        """Returns the cached EKF origin from ``GPS_GLOBAL_ORIGIN``.

        Args:
            source_system (int|None): MAVLink source system ID. Defaults to the master's ID.

        Returns:
            mavtypes.EkfOrigin:
                - latitude (float): EKF origin latitude in degrees.
                - longitude (float): EKF origin longitude in degrees.
                - altitude (float): EKF origin altitude (MSL) in meters.

        Note:
            All returned values are ``NaN`` if no ``GPS_GLOBAL_ORIGIN`` message has been received.
        """
        m = self.get_msg(
            msg_type="GPS_GLOBAL_ORIGIN",
            source_system=source_system
        )
        if m:
            lat, lon, alt = m.latitude / 1e7, m.longitude / 1e7, m.altitude / 1e3
        else:
            lat, lon, alt = math.nan, math.nan, math.nan
        return mavtypes.EkfOrigin(latitude=lat, longitude=lon, altitude=alt)

    def get_distance_with_gps_pos(self,
            lat: float,
            lon: float,
            relative_alt: float|None = None,
            alt: float|None = None
        ) -> float:
        """Distance between the flight controller and a GPS point.

        Args:
            lat (float): Latitude of the GPS point (in degrees).
            lon (float): Longitude of the GPS point (in degrees).
            relative_alt (float): Relative altitude of the GPS point (in meters).
            alt (float): Absolute altitude (MSL) of the GPS point (in meters).

        Returns:
            float: Distance in meters.

        Note:
            - If ``relative_alt`` is ``None`` or ``NaN``, relative altitude difference is ignored.
            - If ``alt`` is ``None`` or ``NaN``, absolute altitude difference is ignored.
            - If both ``relative_alt`` and ``alt`` are provided, ``alt`` takes priority.
            - Returns ``NaN`` if no GPS data has been received.
        """
        gps = self.position_gps()
        if math.isnan(gps.lat) or math.isnan(gps.lon) or math.isnan(gps.relative_alt) or math.isnan(gps.alt):
            return math.nan
        return _Core.distance_between_two_gps_points(
            lat_i=gps.lat,
            lat_f=lat,
            lon_i=gps.lon,
            lon_f=lon,
            relative_alt_i=gps.relative_alt,
            relative_alt_f=relative_alt,
            alt_i=gps.alt,
            alt_f=alt
        )

    def get_distance_with_local_pos(self,
            x: float,
            y: float,
            z: float|None = None
        ) -> float:
        """Distance between the flight controller and a point in local coordinates.

        Args:
            x (float): North (m).
            y (float): East (m).
            z (float|None): Down (m).

        Returns:
            float: Distance in meters.

        Note:
            - If ``z`` is ``None`` or ``NaN``, the vertical (Down) distance is ignored.
            - Returns ``NaN`` if no local position data has been received.
        """
        localpos = self.position_local()
        if math.isnan(localpos.x) or math.isnan(localpos.y) or math.isnan(localpos.z):
            return math.nan
        return _Core.distance_between_two_local_points(
            x_i=localpos.x,
            x_f=x,
            y_i=localpos.y,
            y_f=y,
            z_i=localpos.z,
            z_f=z
        )

    def get_latence_ms_with_sysidcompid(self, key: tuple[int, int]) -> float:
        """Returns the estimated one-way link latency to ``(sysid, compid)`` in milliseconds.

        Args:
            key (tuple[int, int]): Target ``(sysid, compid)`` tuple.

        Returns:
            float: Estimated one-way latency in milliseconds.

        Note:
            Returns ``NaN`` if no ``TIMESYNC`` response has been received.
        """
        return self.timesync_handler.get_latence_ms_with_sysidcompid(key=key)

    def last_statustext_from_sysidcompid(self, key: tuple[int, int]):
        """Returns the last complete ``STATUSTEXT`` message received from ``(sysid, compid)``.

        Args:
            key (tuple[int, int]): Source ``(sysid, compid)`` tuple.

        Returns:
            MAVLink_message|None: Last complete ``STATUSTEXT`` message received, or ``None``.

        Note:
            Returns ``None`` if no complete ``STATUSTEXT`` has been received from ``key``.
        """
        return self.statustext_receiver.last_statustext_from_sysidcompid(key=key)

    @staticmethod
    def quaternion_to_euler(q: list) -> mavtypes.Angles:
        """Converts a quaternion ``[w, x, y, z]`` into Euler angles.

        Args:
            q (list[float]): Quaternion components ``[w, x, y, z]``.

        Returns:
            mavtypes.Angles: Corresponding ``(roll, pitch, yaw)`` Euler angles in radians.
        """
        w, x, y, z = q

        # Standard formulas for quaternion -> Euler conversion (Z-Y-X convention)
        sinp = 2 * (w * y - z * x)
        sinp = max(min(sinp, 1.0), -1.0)

        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(sinp)
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        return mavtypes.Angles(roll=roll, pitch=pitch, yaw=yaw)

    @staticmethod
    def distance_between_two_gps_points(
            lat_i: float,
            lat_f: float,
            lon_i: float,
            lon_f: float,
            relative_alt_i: float|None = None,
            relative_alt_f: float|None = None,
            alt_i: float|None = None,
            alt_f: float|None = None
        ) -> float:
        """Distance between two GPS points.

        Args:
            lat_i (float): Latitude of the initial GPS point (in degrees).
            lat_f (float): Latitude of the final GPS point (in degrees).
            lon_i (float): Longitude of the initial GPS point (in degrees).
            lon_f (float): Longitude of the final GPS point (in degrees).
            relative_alt_i (float): Relative altitude of the initial GPS point (in meters).
            relative_alt_f (float): Relative altitude of the final GPS point (in meters).
            alt_i (float): Absolute altitude (MSL) of the initial GPS point (in meters).
            alt_f (float): Absolute altitude (MSL) of the final GPS point (in meters).

        Returns:
            float: Distance in meters.

        Note:
            - If ``relative_alt_i`` or ``relative_alt_f`` is ``None`` or ``NaN``, the relative altitude difference is ignored.
            - If ``alt_i`` or ``alt_f`` is ``None`` or ``NaN``, the absolute altitude difference is ignored.
            - If both ``relative_alt_*`` and ``alt_*`` fields are provided, ``alt_*`` takes priority.
        """
        lat1 = math.radians(lat_f)
        lon1 = math.radians(lon_f)
        lat2 = math.radians(lat_i)
        lon2 = math.radians(lon_i)
        if abs(lat2-lat1) < 1.0e-15:
            q = math.cos(lat1)
        else:
            q = (lat2-lat1)/math.log(math.tan(lat2/2+math.pi/4)/math.tan(lat1/2+math.pi/4))
        d = math.sqrt((lat2-lat1)**2 + q**2 * (lon2-lon1)**2)
        dist = d * 6378100.0
        if alt_i is not None and not math.isnan(alt_i) and alt_f is not None and not math.isnan(alt_f):
            return math.sqrt(dist**2 + (alt_f - alt_i)**2) # Return the 3D distance
        if relative_alt_i is not None and not math.isnan(relative_alt_i) and relative_alt_f is not None and not math.isnan(relative_alt_f):
            return math.sqrt(dist**2 + (relative_alt_f-relative_alt_i)**2)
        return dist

    @staticmethod
    def distance_between_two_local_points(
            x_i: float,
            x_f: float,
            y_i: float,
            y_f: float,
            z_i: float|None = None,
            z_f: float|None = None
        ) -> float:
        """Distance between two points in local coordinates.

        Args:
            x_i (float): North coordinate of the initial point (m).
            x_f (float): North coordinate of the final point (m).
            y_i (float): East coordinate of the initial point (m).
            y_f (float): East coordinate of the final point (m).
            z_i (float|None): Down coordinate of the initial point (m).
            z_f (float|None): Down coordinate of the final point (m).

        Returns:
            float: Distance in meters.

        Note:
            If ``z_i`` or ``z_f`` is ``None`` or ``NaN``, the Down distance is ignored.
        """
        if z_i is not None and not math.isnan(z_i) and z_f is not None and not math.isnan(z_f):
            return math.sqrt((x_f-x_i)**2+(y_f-y_i)**2+(z_f-z_i)**2)
        return math.sqrt((x_f-x_i)**2+(y_f-y_i)**2)

    @staticmethod
    def cartesian_to_geographic_point(
            lat_origine: float,
            lon_origine: float,
            north_displacement: float,
            east_displacement: float
        ) -> mavtypes.GeographicPoint:
        """Computes the GPS coordinates reached from an origin point given North/East displacements.

        Args:
            lat_origine (float): Latitude of the origin point (deg).
            lon_origine (float): Longitude of the origin point (deg).
            north_displacement (float): North displacement (m).
            east_displacement (float): East displacement (m).

        Returns:
            mavtypes.GeographicPoint:
                - latitude (float): Resulting latitude (deg).
                - longitude (float): Resulting longitude (deg).
        """
        start_point = (lat_origine, lon_origine)
        distance_meters = math.sqrt(north_displacement**2 + east_displacement**2)
        bearing = math.degrees(math.atan2(east_displacement, north_displacement))
        new_point = geopy.distance.distance(meters=distance_meters).destination(start_point, bearing)
        return mavtypes.GeographicPoint(latitude=new_point.latitude, longitude=new_point.longitude)

    @staticmethod
    def polar_to_geographic_point(
            lat_origine: float,
            lon_origine: float,
            distance_m: float,
            bearing: float
        ) -> mavtypes.GeographicPoint:
        """Computes the GPS coordinates reached from an origin point given a distance and bearing.

        Args:
            lat_origine (float): Latitude of the origin point (deg).
            lon_origine (float): Longitude of the origin point (deg).
            distance_m (float): Geodesic distance (m).
            bearing (float): Bearing angle in degrees (``0`` = North, ``90`` = East).

        Returns:
            mavtypes.GeographicPoint:
                - latitude (float): Resulting latitude (deg).
                - longitude (float): Resulting longitude (deg).
        """
        start_point = (lat_origine, lon_origine)
        new_point = geopy.distance.distance(meters=distance_m).destination(start_point, bearing)
        return mavtypes.GeographicPoint(latitude=new_point.latitude, longitude=new_point.longitude)

    @staticmethod
    def geographic_to_cartesian_point(
            lat_i: float,
            lon_i: float,
            lat_f: float,
            lon_f: float
        ) -> tuple[float, float]:
        """Computes the north and east displacements in meters
        to go from point i to point f.

        Args:
            lat_i (float): Latitude of the initial point (deg).
            lon_i (float): Longitude of the initial point (deg).
            lat_f (float): Latitude of the final point (deg).
            lon_f (float): Longitude of the final point (deg).

        Returns:
            tuple:
                - delta_north (float): North displacement (m).
                - delta_east (float): East displacement (m).
        """
        # North displacement (latitude difference, same longitude)
        delta_north = _Core.distance_between_two_gps_points(
            lat_i=lat_i,
            lat_f=lat_f,
            lon_i=lon_i,
            lon_f=lon_i
        )
        if lat_f < lat_i:
            delta_north *= -1

        # East displacement (longitude difference, same latitude)
        delta_east = _Core.distance_between_two_gps_points(
            lat_i=lat_i,
            lat_f=lat_i,
            lon_i=lon_i,
            lon_f=lon_f
        )
        if lon_f < lon_i:
            delta_east *= -1

        return delta_north, delta_east
