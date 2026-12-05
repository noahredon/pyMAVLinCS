# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

import os
import struct
import time
import math
import unicodedata
from pathlib import Path
from pymavlink import mavutil

from pyMAVLinCS import mavtypes
from pyMAVLinCS.mission_control_code import MCC, EMPTY
from pyMAVLinCS._core import _Core


class _System(_Core):
    """System configuration, parameters, MCC/STATUSTEXT/TIMESYNC messaging, and wait helpers."""

    def reboot(self,
            force=False,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Reboots the autopilot using ``MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN``.

        Args:
            force (bool): Whether to perform a forced reboot (not recommended; for reference only). Default: ``False``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **target_component (int): Target MAVLink component ID. Default: ``MAV_COMP_ID_AUTOPILOT1``.
            **timeout_ack (float|None): ``COMMAND_ACK`` waiting timeout in seconds. Default: ``2``.

        Returns:
            bool: ``True`` if the reboot command was accepted, ``False`` otherwise.

        Note:
            Defaults to targeting ``MAV_COMP_ID_AUTOPILOT1`` (avoiding unintended reboot commands or conflicting ACKs
            from peripheral components sharing the same ``sysid``).
        """
        self.logger.debug("Rebooting..")
        timeout_ack = kwargs.get('timeout_ack', 2)
        target_component = kwargs.get('target_component', mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to reboot")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to reboot")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        self.master.mav.command_long_send(
            target_system, # target_system
            target_component, # target_component
            mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, # command
            0, # confirmation
            1, # param1 (Autopilot)
            0, # param2 (Companion)
            0, # param3 (Component action)
            0, # param4 (Component ID)
            0, # param5 (unused)
            20190226 if force else 0, # param6 (force)
            0 # param7 (unused)
        )

        ack_comp = None if target_component == mavutil.mavlink.MAV_COMP_ID_ALL else target_component
        accepted = self.wait_command_ack(
            command=mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            source_system=target_system,
            timeout=timeout_ack,
            source_component=ack_comp,
        )
        if accepted:
            self.logger.info("Reboot accepted")
        elif accepted is None: # Mission end or timeout
            if self.mission_ended:
                self.logger.critical("Mission ended")
            else:
                self.logger.critical("Rebooting timed out")
        else: # Refused
            self.logger.error("Rebooting failed")
        return bool(accepted)

    # Integer MAV_PARAM_TYPE wire layouts (little-endian 4-byte union used by PX4)
    _PX4_INT_PARAM_FORMATS: dict[int, tuple[str, int, int]] = {
        mavutil.mavlink.MAV_PARAM_TYPE_UINT8:  ("<B3x", 0, 255),
        mavutil.mavlink.MAV_PARAM_TYPE_INT8:   ("<b3x", -128, 127),
        mavutil.mavlink.MAV_PARAM_TYPE_UINT16: ("<H2x", 0, 65535),
        mavutil.mavlink.MAV_PARAM_TYPE_INT16:  ("<h2x", -32768, 32767),
        mavutil.mavlink.MAV_PARAM_TYPE_UINT32: ("<I", 0, 4294967295),
        mavutil.mavlink.MAV_PARAM_TYPE_INT32:  ("<i", -2147483648, 2147483647),
    }

    @staticmethod
    def _decode_param_id(param_id: str|bytes) -> str:
        """Decodes a MAVLink ``param_id`` field into a NUL-stripped ASCII string."""
        if isinstance(param_id, bytes):
            return param_id.decode("ascii", errors="ignore").rstrip("\x00")
        return str(param_id).rstrip("\x00")

    def _is_px4_autopilot(self, target_system: int) -> bool:
        """Returns ``True`` if ``target_system`` is identified as a PX4 autopilot."""
        return self.autopilot_int(source_system=target_system) == mavutil.mavlink.MAV_AUTOPILOT_PX4

    @staticmethod
    def _decode_param_value(raw_value: float, param_type: int, byte_union: bool = False) -> float:
        """Decodes a wire ``PARAM_VALUE.param_value`` float into its numeric value.

        PX4 stores integer parameters in the raw 4 bytes of the IEEE-754 ``float`` field
        (C byte-union per the MAVLink specification), whereas ArduPilot float-casts all values.
        """
        if byte_union and param_type in _System._PX4_INT_PARAM_FORMATS:
            fmt, _, _ = _System._PX4_INT_PARAM_FORMATS[param_type]
            return float(struct.unpack(fmt, struct.pack("<f", float(raw_value)))[0])
        return float(raw_value)

    @staticmethod
    def _encode_param_value(value: float|int, param_type: int, byte_union: bool = False) -> float:
        """Encodes a numeric value into the wire ``PARAM_SET.param_value`` float.

        When ``byte_union`` is ``True`` (PX4) and ``param_type`` is an integer ``MAV_PARAM_TYPE``,
        packs the integer into its exact 4-byte representation reinterpreted as IEEE-754 ``float32``.
        Raises ``ValueError`` if ``value`` is non-integral or outside the type's integer bounds.
        """
        if byte_union and param_type in _System._PX4_INT_PARAM_FORMATS:
            fmt, min_val, max_val = _System._PX4_INT_PARAM_FORMATS[param_type]
            if isinstance(value, bool):
                raise ValueError(f"Boolean value {value!r} is not valid for integer parameter")
            fval = float(value)
            if not math.isfinite(fval) or not fval.is_integer():
                raise ValueError(f"Non-integer value {value!r} for MAV_PARAM_TYPE {param_type}")
            ival = int(value) if isinstance(value, int) else int(fval)
            if ival < min_val or ival > max_val:
                raise ValueError(
                    f"Value {ival} out of range [{min_val}, {max_val}] for MAV_PARAM_TYPE {param_type}"
                )
            return struct.unpack("<f", struct.pack(fmt, ival))[0]
        return float(value)

    def _record_param_meta(self, param_key: tuple[int, int], msg) -> tuple[str, int]:
        """Records ``param_count`` and ``param_type`` metadata from a ``PARAM_VALUE`` message."""
        pcount = int(getattr(msg, "param_count", 0))
        pid = _System._decode_param_id(msg.param_id)
        ptype = int(getattr(msg, "param_type", mavutil.mavlink.MAV_PARAM_TYPE_REAL32))
        with self._link_lock:
            if pcount > 0:
                self._param_counts[param_key] = pcount
            if pid:
                self._param_types.setdefault(param_key, {})[pid] = ptype
        return pid, ptype

    _MAV_PARAM_ERROR_NAMES = {
        0: "NO_ERROR",
        1: "DOES_NOT_EXIST",
        2: "VALUE_OUT_OF_RANGE",
        3: "PERMISSION_DENIED",
        4: "COMPONENT_NOT_FOUND",
        5: "READ_ONLY",
        6: "TYPE_UNSUPPORTED",
        7: "TYPE_MISMATCH",
        8: "READ_FAIL",
    }

    @classmethod
    def _param_error_name(cls, code: int) -> str:
        """Returns the MAVLink ``MAV_PARAM_ERROR`` name (including PX4 codes 6..8)."""
        return cls._MAV_PARAM_ERROR_NAMES.get(int(code), f"UNKNOWN({code})")

    def _match_param_error(self, msg, target_system: int, parameter: str) -> int|None:
        """Returns the non-zero ``PARAM_ERROR.error`` code if ``msg`` rejects ``parameter`` for this GCS."""
        if (
            msg.get_type() != "PARAM_ERROR"
            or msg.get_srcSystem() != target_system
            or msg.get_srcComponent() != mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
        ):
            return None
        if msg.target_system not in (0, self.master.source_system):
            return None
        if msg.target_component not in (0, self.master.source_component):
            return None
        raw_pid = msg.param_id
        pid = (
            raw_pid.decode("ascii", errors="ignore").rstrip("\x00")
            if isinstance(raw_pid, (bytes, bytearray))
            else str(raw_pid).rstrip("\x00")
        )
        err = int(msg.error)
        if pid == parameter and err != 0:
            return err
        return None

    def _decode_cached_param(self, param_key: tuple[int, int], name: str, raw_val: float, target_system: int) -> float:
        """Decodes a single cached wire value from ``master.param_state``."""
        is_px4 = self._is_px4_autopilot(target_system)
        with self._link_lock:
            ptype = self._param_types.get(param_key, {}).get(name, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        return _System._decode_param_value(raw_val, ptype, byte_union=is_px4)

    def _decode_cached_params(
        self, param_key: tuple[int, int], raw_params: dict[str, float], target_system: int
    ) -> dict[str, float]:
        """Decodes a cached wire parameter dictionary from ``master.param_state``."""
        is_px4 = self._is_px4_autopilot(target_system)
        with self._link_lock:
            types_map = dict(self._param_types.get(param_key, {}))
        return {
            name: _System._decode_param_value(
                val,
                types_map.get(name, mavutil.mavlink.MAV_PARAM_TYPE_REAL32),
                byte_union=is_px4,
            )
            for name, val in sorted(raw_params.items())
        }

    @staticmethod
    def _param_values_match(
        actual: float,
        expected: float|int,
        tolerance: float|None = None,
        exact_int: bool = False,
    ) -> bool:
        """Compares a confirmed MAVLink parameter value against an expected value.

        When ``tolerance`` is ``None`` (default):
        - Exact integer parameters (``exact_int=True``, e.g. PX4 ``INT32`` byte-union) or integers
          (and whole floats) within the IEEE-754 float32 exact integer range ``[-16777216, 16777216]``
          (``±2^24``) require exact equality so bitmasks and integer parameters never false-match.
        - Other floating-point values use ``math.isclose(..., rel_tol=1e-6, abs_tol=1e-6)``.

        When ``tolerance`` is explicitly provided, uses ``math.isclose(..., rel_tol=tolerance, abs_tol=tolerance)``.
        """
        actual_f = float(actual)
        expected_f = float(expected)
        if tolerance is not None:
            tol = float(tolerance)
            return math.isclose(actual_f, expected_f, rel_tol=tol, abs_tol=tol)
        if exact_int or (
            (isinstance(expected, int) and not isinstance(expected, bool) and abs(expected) <= 16777216)
            or (isinstance(expected, float) and expected.is_integer() and abs(expected) <= 16777216.0)
        ):
            return actual_f == expected_f
        return math.isclose(actual_f, expected_f, rel_tol=1e-6, abs_tol=1e-6)

    def get_parameter(self,
            parameter: str,
            use_cache: bool = False,
            target_system: int|None = None,
            **kwargs
        ) -> float:
        """Requests and returns the value of a flight controller parameter.

        Args:
            parameter (str): Parameter name (1 to 16 ASCII characters, e.g., ``PILOT_THR_FILT`` or ``WPNAV_SPEED``).
            use_cache (bool): If ``True`` and the parameter has already been received, returns the cached value immediately without sending a network request. Default: ``False``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout (float|None): Overall timeout in seconds while waiting for ``PARAM_VALUE``. ``0`` skips waiting (returns cached value if ``use_cache=True``, else ``NaN``). ``None`` means no overall timeout. Default: ``2.0``.
            **retry_timeout (float): Timeout in seconds before re-sending ``PARAM_REQUEST_READ`` if no response is received. Default: ``0.5``.
            **max_retries (int): Maximum consecutive retries on timeout. Default: ``3``.

        Returns:
            float: Decoded parameter value, or ``NaN`` if unavailable or timed out.

        Note:
            On PX4, integer parameters (``MAV_PARAM_TYPE_INT32``, etc.) are automatically unpacked
            into their true numeric value.
        """
        self.logger.debug("Getting parameter %s..", parameter)
        timeout = kwargs.get('timeout', 2.0)
        retry_timeout = float(kwargs.get('retry_timeout', 0.5))
        max_retries = int(kwargs.get('max_retries', 3))

        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to get parameter")
            return math.nan
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return math.nan
        if not isinstance(parameter, str) or not parameter or len(parameter) > 16:
            self.logger.error("Invalid parameter name '%s': must be 1 to 16 characters", parameter)
            return math.nan

        if target_system is None:
            target_system = self.master.target_system

        param_key = (target_system, mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        pstate = self.master.param_state.get(param_key)

        if use_cache and pstate is not None and parameter in pstate.params:
            return self._decode_cached_param(param_key, parameter, pstate.params[parameter], target_system)

        if timeout == 0:
            self.logger.warning("Zero timeout: not waiting for parameter %s", parameter)
            return math.nan

        is_px4 = self._is_px4_autopilot(target_system)
        received = {"done": False, "value": math.nan, "error": None}

        def _param_read_hook(_mavfile, msg):
            err = self._match_param_error(msg, target_system, parameter)
            if err is not None:
                received["error"] = err
                return
            if (
                msg.get_type() == "PARAM_VALUE"
                and msg.get_srcSystem() == target_system
                and msg.get_srcComponent() == mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
            ):
                pid, ptype = self._record_param_meta(param_key, msg)
                if pid == parameter:
                    received["value"] = _System._decode_param_value(msg.param_value, ptype, byte_union=is_px4)
                    received["done"] = True

        self.master.message_hooks = [*self.master.message_hooks, _param_read_hook]
        try:
            start_time = time.monotonic()
            last_send_time = start_time
            self.master.mav.param_request_read_send(
                target_system,
                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
                parameter.encode("ascii"),
                -1
            )

            retries = 0
            while True:
                if self.mission_ended:
                    self.logger.critical("Mission stopped: stop waiting for parameter %s", parameter)
                    return math.nan

                if received["error"] is not None:
                    err_code = received["error"]
                    self.logger.error(
                        "Failed to read parameter %s: PARAM_ERROR %s (%s)",
                        parameter, self._param_error_name(err_code), err_code,
                    )
                    return math.nan

                if received["done"]:
                    val = received["value"]
                    self.logger.info("Got parameter %s = %s", parameter, val)
                    return val

                now = time.monotonic()
                if timeout is not None and now - start_time >= timeout:
                    self.logger.error("Timeout: unable to read parameter %s", parameter)
                    return math.nan

                if now - last_send_time >= retry_timeout:
                    retries += 1
                    if retries > max_retries:
                        self.logger.error("Failed to read parameter %s: max retries (%s) exceeded", parameter, max_retries)
                        return math.nan

                    self.logger.warning(
                        "No PARAM_VALUE received for %s: retrying PARAM_REQUEST_READ (attempt %s/%s)..",
                        parameter, retries, max_retries
                    )
                    last_send_time = time.monotonic()
                    self.master.mav.param_request_read_send(
                        target_system,
                        mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
                        parameter.encode("ascii"),
                        -1
                    )

                time.sleep(0.02)
        finally:
            if self.master is not None:
                self.master.message_hooks = [h for h in self.master.message_hooks if h is not _param_read_hook]

    def request_all_parameters(self, target_system: int|None = None) -> bool:
        """Requests the flight controller to stream all its parameters (``PARAM_REQUEST_LIST``) so they are cached.

        Args:
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.

        Returns:
            bool: ``True`` if the request was sent, ``False`` otherwise.
        """
        self.logger.debug("Requesting all parameters..")
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to request all parameters")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if target_system is None:
            target_system = self.master.target_system

        self.master.mav.param_request_list_send(
            target_system,
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
        )
        self.logger.info("All parameters requested")
        return True

    def get_all_parameters(self,
            timeout: float|None = 15.0,
            target_system: int|None = None,
            **kwargs
        ) -> dict[str, float]|None:
        """Downloads and returns the complete parameter table from the flight controller.

        Args:
            timeout (float|None): Overall download timeout in seconds. ``0`` skips waiting (returns cached complete
                table if ``use_cache=True``, else ``None``). ``None`` means no overall timeout. Default: ``15.0``.
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **use_cache (bool): If ``True`` and a complete table is already cached for ``target_system``, returns it
                immediately without re-downloading. Default: ``False``.
            **retry_timeout (float): Inactivity timeout in seconds before re-requesting the list or missing parameter
                indices. Default: ``1.0``.
            **max_retries (int): Maximum consecutive inactivity retries before aborting. Default: ``3``.

        Returns:
            dict[str, float]|None: Dictionary mapping parameter names to float values (sorted alphabetically), or
            ``None`` if aborted, timed out, or failed.

        Note:
            - Parameters are accumulated into a local dictionary and only replace the cached table once all
              indices have been received, so a failed or timed-out download never wipes out a previously
              cached table.
            - If the autopilot's ``param_count`` changes (e.g. after toggling an ArduPilot ``*_ENABLE``
              parameter), ``use_cache=True`` detects the mismatch and an in-progress download restarts
              cleanly.
            - On PX4, integer parameters (``MAV_PARAM_TYPE_INT32``, etc.) are automatically unpacked
              into their true numeric values.
        """
        self.logger.info("Downloading full parameter table..")
        use_cache = bool(kwargs.get('use_cache', False))
        retry_timeout = float(kwargs.get('retry_timeout', 1.0))
        max_retries = int(kwargs.get('max_retries', 3))

        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to download parameters")
            return None
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return None

        if target_system is None:
            target_system = self.master.target_system

        param_key = (target_system, mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        pstate = self.master.param_state.get(param_key)
        with self._link_lock:
            expected_count = self._param_counts.get(param_key, 0)
        if expected_count == 0:
            last_pv = self.get_msg(msg_type="PARAM_VALUE", source_system=target_system)
            if (
                last_pv is not None
                and last_pv.get_srcComponent() == mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
                and getattr(last_pv, "param_count", 0) > 0
            ):
                expected_count = int(last_pv.param_count)
        if (
            use_cache
            and pstate is not None
            and expected_count > 0
            and len(pstate.params) == expected_count
        ):
            return self._decode_cached_params(param_key, pstate.params, target_system)

        if timeout == 0:
            self.logger.warning("Zero timeout: not waiting for parameter table")
            return None

        # Accumulate received parameters locally via a temporary pymavlink message_hook so
        # a failed or aborted download never clears an existing cached parameter table.
        is_px4 = self._is_px4_autopilot(target_system)
        state = {"count": 0, "indices": set(), "params": {}, "raw_params": {}, "count_changed": False}

        def _param_hook(_mavfile, msg):
            if (
                msg.get_type() == "PARAM_VALUE"
                and msg.get_srcSystem() == target_system
                and msg.get_srcComponent() == mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
            ):
                pcount = int(msg.param_count)
                pidx = int(msg.param_index)
                pid, ptype = self._record_param_meta(param_key, msg)
                if pcount > 0:
                    if state["count"] > 0 and pcount != state["count"]:
                        state["indices"].clear()
                        state["params"].clear()
                        state["raw_params"].clear()
                        state["count_changed"] = True
                    state["count"] = pcount
                if 0 <= pidx < 65535 and (state["count"] == 0 or pidx < state["count"]) and pid:
                    state["indices"].add(pidx)
                    state["raw_params"][pid] = float(msg.param_value)
                    state["params"][pid] = _System._decode_param_value(msg.param_value, ptype, byte_union=is_px4)

        self.master.message_hooks = [*self.master.message_hooks, _param_hook]
        try:
            start_time = time.monotonic()
            last_activity = start_time
            last_seen_len = 0
            retries = 0

            self.master.mav.param_request_list_send(
                target_system,
                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
            )

            while True:
                if self.mission_ended:
                    self.logger.critical("Mission stopped: aborting parameter download")
                    return None

                if state["count_changed"]:
                    state["count_changed"] = False
                    last_seen_len = len(state["indices"])
                    last_activity = time.monotonic()
                    retries = 0
                    self.logger.warning(
                        "Autopilot parameter count changed mid-download (%d): restarting parameter list request..",
                        state["count"]
                    )
                    self.master.mav.param_request_list_send(
                        target_system,
                        mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
                    )
                    continue

                count = state["count"]
                cur_len = len(state["indices"])

                if count > 0 and cur_len >= count:
                    if param_key not in self.master.param_state:
                        self.master.param_state[param_key] = mavutil.param_state()
                    self.master.param_state[param_key].params = dict(state["raw_params"])
                    with self._link_lock:
                        self._param_counts[param_key] = count
                    result = {name: float(val) for name, val in sorted(state["params"].items())}
                    self.logger.info("Downloaded complete parameter table (%d parameters)", len(result))
                    return result

                now = time.monotonic()
                if cur_len > last_seen_len:
                    last_seen_len = cur_len
                    last_activity = now
                    retries = 0

                if timeout is not None and now - start_time >= timeout:
                    self.logger.error(
                        "Timeout: parameter table download incomplete (%d/%s received)",
                        cur_len, count if count > 0 else "?"
                    )
                    return None

                if now - last_activity >= retry_timeout:
                    retries += 1
                    if retries > max_retries:
                        self.logger.error(
                            "Failed to download parameter table: max retries (%d) exceeded (%d/%s received)",
                            max_retries, cur_len, count if count > 0 else "?"
                        )
                        return None

                    last_activity = now
                    if count == 0:
                        self.logger.warning(
                            "No PARAM_VALUE received yet: retrying PARAM_REQUEST_LIST (attempt %d/%d)..",
                            retries, max_retries
                        )
                        self.master.mav.param_request_list_send(
                            target_system,
                            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
                        )
                    else:
                        missing = [i for i in range(count) if i not in state["indices"]]
                        batch = missing[:20]
                        self.logger.warning(
                            "Missing %d/%d parameters: requesting batch of %d indices (attempt %d/%d)..",
                            len(missing), count, len(batch), retries, max_retries
                        )
                        for idx in batch:
                            self.master.mav.param_request_read_send(
                                target_system,
                                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
                                b"",
                                idx
                            )

                time.sleep(0.02)
        finally:
            if self.master is not None:
                self.master.message_hooks = [h for h in self.master.message_hooks if h is not _param_hook]

    @staticmethod
    def _format_param_value(val: float) -> str:
        """Formats a numeric parameter value cleanly for ArduPilot .param files."""
        fval = float(val)
        if fval.is_integer() and abs(fval) < 1e12:
            return str(int(fval))
        if fval != 0.0 and abs(fval) < 1e-6:
            return f"{fval:.7g}"
        return f"{fval:.6f}".rstrip("0").rstrip(".")

    @staticmethod
    def _parse_param_file_with_types(filepath: str|os.PathLike) -> tuple[dict[str, float], dict[str, int]]:
        """Parses an ArduPilot (.param/.parm) or QGroundControl (.params) file into (values, optional MAV_PARAM_TYPEs)."""
        path = Path(filepath)
        params: dict[str, float] = {}
        param_types: dict[str, int] = {}
        valid_param_types = {
            k for k in mavutil.mavlink.enums["MAV_PARAM_TYPE"]
            if k != mavutil.mavlink.MAV_PARAM_TYPE_ENUM_END
        }
        with path.open("r", encoding="utf-8") as fh:
            for line_no, raw_line in enumerate(fh, start=1):
                line = raw_line.split("#", 1)[0].strip()
                if not line:
                    continue
                tokens = line.replace(",", " ").split()
                ptype: int|None = None
                if len(tokens) == 2:
                    name, val_str = tokens[0], tokens[1]
                elif len(tokens) == 5:
                    # QGroundControl .params format: Vehicle-Id Component-Id Name Value Type
                    name, val_str = tokens[2], tokens[3]
                    try:
                        ptype = int(tokens[4])
                    except ValueError as exc:
                        raise ValueError(f"Invalid MAV_PARAM_TYPE at line {line_no}: {tokens[4]!r}") from exc
                    if ptype not in valid_param_types:
                        raise ValueError(f"Unsupported MAV_PARAM_TYPE at line {line_no}: {ptype}")
                else:
                    raise ValueError(f"Invalid parameter entry at line {line_no}: {raw_line.strip()!r}")

                if not name or len(name) > 16:
                    raise ValueError(f"Invalid parameter name at line {line_no}: {name!r}")
                if val_str.lower().startswith("0x"):
                    val = float(int(val_str, 16))
                else:
                    val = float(val_str)
                if not math.isfinite(val):
                    raise ValueError(f"Non-finite parameter value at line {line_no}: {val_str!r}")
                params[name] = val
                if ptype is not None:
                    param_types[name] = ptype
                else:
                    param_types.pop(name, None)
        return params, param_types

    @staticmethod
    def _parse_param_file(filepath: str|os.PathLike) -> dict[str, float]:
        """Parses an ArduPilot (.param/.parm) or QGroundControl (.params) parameter file into a dict."""
        params, _ = _System._parse_param_file_with_types(filepath)
        return params

    def export_parameters(self,
            filepath: str|os.PathLike,
            parameters: dict[str, float]|None = None,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Exports flight controller parameters to a standard ``.param`` file (ArduPilot and PX4).

        If ``parameters`` is not provided, automatically downloads the complete parameter table from the flight
        controller via ``get_all_parameters()`` before writing the file.

        Args:
            filepath (str|os.PathLike): Destination ``.param`` / ``.parm`` file path. Parent directories are created automatically.
            parameters (dict[str, float]|None): Optional parameter dictionary to export directly (offline). If ``None``, downloads all parameters from the vehicle. Default: ``None``.
            target_system (int|None): Target MAVLink system ID (used when ``parameters`` is ``None``). Defaults to the master's ID.
            **separator (str): Delimiter between parameter name and value (``","`` for standard Mission Planner ``.param``, or ``" "`` / ``"\\t"`` for MAVProxy ``.parm``). Default: ``","``.
            **timeout (float|None): Overall download timeout in seconds when ``parameters`` is ``None``. Default: ``15.0``.
            **use_cache (bool): Pass-through to ``get_all_parameters()`` when ``parameters`` is ``None``. Default: ``False``.

        Returns:
            bool: ``True`` if the parameter file was written successfully, ``False`` otherwise.
        """
        separator = str(kwargs.get('separator', ","))
        if parameters is None:
            params = self.get_all_parameters(
                timeout=kwargs.get('timeout', 15.0),
                target_system=target_system,
                use_cache=kwargs.get('use_cache', False),
                retry_timeout=kwargs.get('retry_timeout', 1.0),
                max_retries=kwargs.get('max_retries', 3),
            )
            if params is None:
                return False
        else:
            params = dict(parameters)

        try:
            out_path = Path(filepath)
            out_path.parent.mkdir(parents=True, exist_ok=True)
            lines = ["# Parameters exported by pyMAVLinCS"]
            for name in sorted(params.keys()):
                val = params[name]
                if not isinstance(name, str) or not name or len(name) > 16:
                    raise ValueError(f"Invalid parameter name: {name!r}")
                if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
                    raise ValueError(f"Invalid value for parameter '{name}': {val!r}")
                lines.append(f"{name}{separator}{_System._format_param_value(val)}")
            out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
            self.logger.info("Exported %d parameters to %s", len(params), out_path)
            return True
        except (OSError, ValueError) as exc:
            self.logger.error("Failed to export parameters to '%s': %s", filepath, exc)
            return False

    def load_parameters(self,
            filepath: str|os.PathLike,
            apply: bool = True,
            target_system: int|None = None,
            **kwargs
        ) -> dict[str, float]|None:
        """Loads parameters from an ArduPilot ``.param`` / ``.parm`` (or QGroundControl ``.params``) file and optionally applies them to the flight controller.

        Supports comma-separated (``NAME,VALUE``), whitespace/tab-separated (``NAME VALUE``), hexadecimal values
        (``0x...``), ``#`` comments, and 5-column QGroundControl ``.params`` files.

        Args:
            filepath (str|os.PathLike): Path to the parameter file to load.
            apply (bool): If ``True``, writes each parameter to the flight controller using ``write_parameter()``. If ``False``, only parses and returns the dictionary without sending anything. Default: ``True``.
            target_system (int|None): Target MAVLink system ID (used when ``apply=True``). Defaults to the master's ID.
            **skip_unchanged (bool): When ``apply=True``, skips writing parameters whose current value already matches within ``tolerance`` (speeds up restoring full backups). If the local parameter cache is empty or incomplete, automatically preloads it via ``get_all_parameters(use_cache=True)``. Default: ``False``.
            **cache_timeout (float|None): Timeout in seconds when preloading the parameter table for ``skip_unchanged=True``. Default: ``15.0``.
            **timeout_ack (float|None): Per-parameter ``PARAM_VALUE`` confirmation timeout in seconds. Default: ``2.0``.
            **retry_timeout (float): Per-parameter retry timeout in seconds. Default: ``0.5``.
            **max_retries (int): Per-parameter max retries on timeout. Default: ``3``.
            **tolerance (float|None): Value verification tolerance passed to ``write_parameter()``. ``None`` (default) uses exact matching for integers within ``[-2^24, 2^24]`` and ``1e-6`` for floats.

        Returns:
            dict[str, float]|None:
                - When ``apply=False``: Dictionary of all parsed parameters, or ``None`` if reading/parsing failed.
                - When ``apply=True``: Dictionary of parameters successfully applied/confirmed on the vehicle, or
                  ``None`` if the file could not be read or actions are blocked.

        Note:
            - When loading 5-column QGroundControl ``.params`` files, column 5 (``MAV_PARAM_TYPE``) is
              forwarded to ``write_parameter()``.
            - When loading 2-column ``.param`` / ``.parm`` files, ``param_type=None`` is passed to
              ``write_parameter()`` so PX4 parameter types (e.g. ``MAV_PARAM_TYPE_INT32``) are
              automatically resolved while ArduPilot continues to use ``MAV_PARAM_TYPE_REAL32``.
        """
        try:
            parsed, param_types = _System._parse_param_file_with_types(filepath)
        except (OSError, ValueError) as exc:
            self.logger.error("Failed to load parameter file '%s': %s", filepath, exc)
            return None

        if not apply:
            return parsed

        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to apply parameters")
            return None
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to apply parameters")
            return None
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return None

        if target_system is None:
            target_system = self.master.target_system

        skip_unchanged = bool(kwargs.get('skip_unchanged', False))
        cache_timeout = kwargs.get('cache_timeout', 15.0)
        timeout_ack = kwargs.get('timeout_ack', 2.0)
        retry_timeout = float(kwargs.get('retry_timeout', 0.5))
        max_retries = int(kwargs.get('max_retries', 3))
        tolerance = kwargs.get('tolerance', None)
        if tolerance is not None:
            tolerance = float(tolerance)

        param_key = (target_system, mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        cached_params: dict[str, float] = {}
        if skip_unchanged:
            preloaded = self.get_all_parameters(
                timeout=cache_timeout,
                target_system=target_system,
                use_cache=True,
                retry_timeout=retry_timeout,
                max_retries=max_retries,
            )
            if preloaded is not None:
                cached_params = preloaded
            else:
                pstate = self.master.param_state.get(param_key)
                cached_params = (
                    self._decode_cached_params(param_key, pstate.params, target_system)
                    if pstate is not None else {}
                )
                self.logger.warning(
                    "Unable to preload full parameter table for skip_unchanged; falling back to existing cache (%d params)",
                    len(cached_params),
                )

        applied: dict[str, float] = {}
        for name, value in parsed.items():
            if self.mission_ended:
                self.logger.critical("Mission stopped: aborting parameter load")
                break

            if skip_unchanged:
                current_val = cached_params.get(name)
                if current_val is not None and _System._param_values_match(current_val, value, tolerance=tolerance):
                    applied[name] = float(current_val)
                    continue

            ok = self.write_parameter(
                parameter=name,
                value=value,
                param_type=param_types.get(name, None),
                target_system=target_system,
                timeout_ack=timeout_ack,
                retry_timeout=retry_timeout,
                max_retries=max_retries,
                tolerance=tolerance,
            )
            if ok:
                applied[name] = value

        self.logger.info("Applied %d/%d parameters from %s", len(applied), len(parsed), filepath)
        return applied

    def write_parameter(self,
            parameter: str,
            value: float|int,
            param_type: int|None = None,
            target_system: int|None = None,
            **kwargs
        ) -> bool:
        """Modifies a flight controller parameter and waits for ``PARAM_VALUE`` confirmation.

        Args:
            parameter (str): Parameter name (1 to 16 ASCII characters).
            value (float|int): Desired parameter value.
            param_type (int|None): ``MAV_PARAM_TYPE`` parameter type. When ``None`` (default):
                uses ``MAV_PARAM_TYPE_REAL32`` on ArduPilot/unknown autopilots, and automatically
                resolves the parameter's exact type on PX4 (from the local metadata cache or via a
                prior ``get_parameter()`` read).
            target_system (int|None): Target MAVLink system ID. Defaults to the master's ID.
            **timeout_ack (float|None): Timeout in seconds while waiting for the confirming ``PARAM_VALUE``. ``0`` skips waiting after sending (returns ``True`` immediately). ``None`` means no overall timeout. Default: ``2.0``.
            **retry_timeout (float): Timeout in seconds before re-sending ``PARAM_SET`` if no ``PARAM_VALUE`` is received. Default: ``0.5``.
            **max_retries (int): Maximum consecutive retries on timeout. Default: ``3``.
            **tolerance (float|None): Relative/absolute tolerance when verifying the confirmed parameter value. ``None`` (default) requires exact equality for PX4 integer parameters and for integers within the IEEE-754 float32 exact integer range ``[-16777216, 16777216]`` (e.g. bitmasks like ``LOG_BITMASK`` / ``ARMING_CHECK``), and uses ``1e-6`` for non-integer floats.

        Returns:
            bool: ``True`` if the parameter was set and confirmed (or sent when ``timeout_ack=0``), ``False`` otherwise.

        Note:
            - On PX4, integer parameters (``MAV_PARAM_TYPE_INT32``, etc.) are automatically packed
              and unpacked using the 4-byte union representation required by PX4.
            - Confirmation listens via a temporary ``PARAM_VALUE`` message hook scoped to
              ``target_system`` and ``MAV_COMP_ID_AUTOPILOT1``, leaving the cached parameter table
              untouched if the write times out or is sent with ``timeout_ack=0``.
        """
        # Note: some parameters require a reboot to take effect (check Mission Planner / QGC when changing them manually)
        self.logger.debug("Writing parameter %s = %s..", parameter, value)
        timeout_ack = kwargs.get('timeout_ack', 2.0)
        retry_timeout = float(kwargs.get('retry_timeout', 0.5))
        max_retries = int(kwargs.get('max_retries', 3))
        tolerance = kwargs.get('tolerance', None)
        if tolerance is not None:
            tolerance = float(tolerance)

        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to write parameter")
            return False
        if not self.allow_actions:
            self.logger.error("Actions not allowed: Unable to write parameter")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False
        if not isinstance(parameter, str) or not parameter or len(parameter) > 16:
            self.logger.error("Invalid parameter name '%s': must be 1 to 16 characters", parameter)
            return False
        if math.isnan(value) or math.isinf(value):
            self.logger.error("Invalid parameter value for %s: %s", parameter, value)
            return False

        if target_system is None:
            target_system = self.master.target_system

        param_key = (target_system, mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        is_px4 = self._is_px4_autopilot(target_system)

        if param_type is None:
            if is_px4:
                with self._link_lock:
                    resolved_type = self._param_types.get(param_key, {}).get(parameter)
                if resolved_type is None and timeout_ack != 0:
                    self.get_parameter(
                        parameter=parameter,
                        use_cache=False,
                        target_system=target_system,
                        timeout=timeout_ack,
                        retry_timeout=retry_timeout,
                        max_retries=max_retries,
                    )
                    with self._link_lock:
                        resolved_type = self._param_types.get(param_key, {}).get(parameter)
                if resolved_type is None:
                    if timeout_ack == 0:
                        self.logger.warning(
                            "Unknown PX4 parameter type for %s with timeout_ack=0; defaulting to MAV_PARAM_TYPE_REAL32",
                            parameter,
                        )
                        resolved_type = mavutil.mavlink.MAV_PARAM_TYPE_REAL32
                    else:
                        self.logger.error("Unable to resolve PX4 parameter type for %s", parameter)
                        return False
                param_type = resolved_type
            else:
                param_type = mavutil.mavlink.MAV_PARAM_TYPE_REAL32

        try:
            wire_value = _System._encode_param_value(value, param_type, byte_union=is_px4)
        except ValueError as exc:
            self.logger.error("Invalid parameter value for %s: %s", parameter, exc)
            return False

        if timeout_ack == 0:
            self.master.mav.param_set_send(
                target_system, # target_system
                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
                parameter.encode("ascii"), # param_id
                wire_value, # param_value
                param_type # param_type
            )
            self.logger.info("Parameter request sent (no confirmation wait)")
            return True

        confirmed = {"received": False, "value": math.nan, "error": None}

        def _param_set_hook(_mavfile, msg):
            err = self._match_param_error(msg, target_system, parameter)
            if err is not None:
                confirmed["error"] = err
                return
            if (
                msg.get_type() == "PARAM_VALUE"
                and msg.get_srcSystem() == target_system
                and msg.get_srcComponent() == mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
            ):
                pid, ptype = self._record_param_meta(param_key, msg)
                if pid == parameter:
                    confirmed["value"] = _System._decode_param_value(msg.param_value, ptype, byte_union=is_px4)
                    confirmed["received"] = True

        self.master.message_hooks = [*self.master.message_hooks, _param_set_hook]
        try:
            start_time = time.monotonic()
            last_send_time = start_time
            self.master.mav.param_set_send(
                target_system, # target_system
                mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
                parameter.encode("ascii"), # param_id
                wire_value, # param_value
                param_type # param_type
            )

            exact_int = is_px4 and param_type in _System._PX4_INT_PARAM_FORMATS
            retries = 0
            while True:
                if self.mission_ended:
                    self.logger.critical("Mission stopped: stop waiting for parameter %s confirmation", parameter)
                    return False

                if confirmed["error"] is not None:
                    err_code = confirmed["error"]
                    self.logger.error(
                        "Parameter %s write refused: PARAM_ERROR %s (%s)",
                        parameter, self._param_error_name(err_code), err_code,
                    )
                    return False

                if confirmed["received"]:
                    confirmed_val = confirmed["value"]
                    if _System._param_values_match(
                        confirmed_val, value, tolerance=tolerance, exact_int=exact_int
                    ):
                        self.logger.info("Parameter %s set to %s", parameter, confirmed_val)
                        return True
                    self.logger.error(
                        "Parameter %s write refused (expected %s, got %s)",
                        parameter, value, confirmed_val
                    )
                    return False

                now = time.monotonic()
                if timeout_ack is not None and now - start_time >= timeout_ack:
                    self.logger.critical("Setting parameter %s timed out", parameter)
                    return False

                if now - last_send_time >= retry_timeout:
                    retries += 1
                    if retries > max_retries:
                        self.logger.critical(
                            "Setting parameter %s failed: max retries (%s) exceeded",
                            parameter, max_retries
                        )
                        return False

                    self.logger.warning(
                        "No PARAM_VALUE confirmation for %s: retrying PARAM_SET (attempt %s/%s)..",
                        parameter, retries, max_retries
                    )
                    last_send_time = time.monotonic()
                    self.master.mav.param_set_send(
                        target_system,
                        mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
                        parameter.encode("ascii"),
                        wire_value,
                        param_type
                    )

                time.sleep(0.02)
        finally:
            if self.master is not None:
                self.master.message_hooks = [h for h in self.master.message_hooks if h is not _param_set_hook]

    def send_timesync(self) -> bool:
        """Broadcasts a ``TIMESYNC`` message to measure one-way connection latencies.

        Returns:
            bool: ``True`` if the message was sent, ``False`` otherwise.
        """
        self.logger.debug("Sending TIMESYNC..")
        if self.mission_ended:
            self.logger.critical("Mission stopped: Impossible to send TIMESYNC")
            return False
        return self.timesync_handler.send_timesync()

    def send_statustext(self,
            text: str,
            severity: int = mavutil.mavlink.MAV_SEVERITY_INFO,
            msg_id: int = 0
        ) -> bool:
        """Sends a ``STATUSTEXT`` message (automatically split into chunks when longer than 50 bytes).

        Args:
            text (str): Text message to send (non-ASCII characters are normalized to ASCII).
            severity (int): ``MAV_SEVERITY`` severity level. Default: ``MAV_SEVERITY_INFO``.
            msg_id (int): **Deprecated**. Chunk group IDs are now assigned automatically.

        Returns:
            bool: ``True`` if the ``STATUSTEXT`` was sent, ``False`` otherwise.
        """
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to send a STATUSTEXT")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if msg_id != 0:
            self.logger.warning(
                "msg_id parameter in send_statustext() is deprecated and ignored; chunk IDs are managed automatically"
            )

        try:
            encoded = text.encode('ascii')
        except Exception:
            encoded = unicodedata.normalize('NFKD', text).encode('ascii', 'ignore')

        max_chunk_size = 50
        chunks = [encoded[i:i+max_chunk_size] for i in range(0, len(encoded), max_chunk_size)] or [b""]
        if len(chunks) > 1 and len(chunks[-1]) == max_chunk_size:
            chunks.append(b"")

        if len(chunks) > 1:
            self._statustext_msg_id = (getattr(self, "_statustext_msg_id", 0) % 65535) + 1
            effective_msg_id = self._statustext_msg_id
        else:
            effective_msg_id = 0

        self.logger.debug("Sending statustext (%s chunk(s), id=%s): %s", len(chunks), effective_msg_id, text)
        for i, chunk in enumerate(chunks):
            self.master.mav.statustext_send(
                severity,
                chunk.ljust(max_chunk_size, b'\0'),
                effective_msg_id,
                i
            )
            if i == len(chunks) - 1:
                break # No need to sleep unnecessarily
            time.sleep(0.1)  # 10Hz
        self.logger.info("Statustext sent")
        return True

    def send_named_value_int(self, value: int, name = ""):
        """Sends a ``NAMED_VALUE_INT`` message.

        Args:
            value (int): Integer payload value.
            name (str): Key name (up to 10 ASCII characters).

        Returns:
            bool: ``True`` if the ``NAMED_VALUE_INT`` was sent, ``False`` otherwise.
        """
        if self.mission_ended:
            self.logger.critical("Mission stopped: Unable to send a NAMED_VALUE_INT")
            return False
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return False

        if len(name) > 10: # Limit
            name = name[:10]
            self.logger.warning("NAMED_VALUE_INT name too long: truncated")
        self.logger.debug("Sending named value int: %s", value)
        self.master.mav.named_value_int_send(
            self.time_boot_ms & 0xFFFFFFFF, # time_boot_ms
            name.encode("ascii"), # name
            value # value
        )
        return True

    def send_mcc(self, mcc: MCC) -> bool:
        """Sends an ``MCC`` (Mission Control Code) via ``NAMED_VALUE_INT``.

        Args:
            mcc (MCC): ``MCC`` object to transmit.

        Returns:
            bool: ``True`` if the ``MCC`` was sent, ``False`` otherwise.
        """
        self.logger.debug("Sending MCC..")
        mcc_sent = self.send_named_value_int(value=mcc.value, name="MCC")
        if mcc_sent:
            self.logger.debug("MCC sent")
        else:
            self.logger.debug("MCC not sent")
        return mcc_sent

    def check_mcc(self, mcc: MCC) -> bool:
        """Checks whether a specific ``MCC`` has been received.

        Args:
            mcc (MCC): ``MCC`` to check for.

        Returns:
            bool: ``True`` if the ``MCC`` is present in the received set, ``False`` otherwise.
        """
        return bool(mcc in self.mcc)

    def delete_mcc(self, mcc: MCC):
        """Removes an ``MCC`` from the received set.

        Args:
            mcc (MCC): ``MCC`` to remove.
        """
        self.mcc.discard(mcc)

    def wait_motors_armed(self, source_system: int|None = None, timeout: float|None = 4) -> bool|None:
        """Waits until the vehicle's motors are armed.

        Args:
            source_system (int|None): MAVLink source system ID to monitor. Defaults to the master's ID.
            timeout (float|None): Waiting timeout in seconds. ``0`` skips waiting (returns ``None``). ``None`` means no timeout.

        Returns:
            bool|None: ``True`` once motors are armed, ``False`` if timed out, or ``None`` if ``mission_ended`` or no data was received.

        Note:
            Returns ``None`` if ``mission_ended`` is ``True`` or no ``HEARTBEAT`` data is received before ``timeout``.
        """
        if timeout == 0:
            self.logger.warning("Zero timeout: not waiting for armament")
            return None

        self.logger.info("Waiting for armament..")
        start_time = time.monotonic()
        while True:
            armed = self.motors_armed(source_system=source_system)
            if self.mission_ended:
                self.logger.critical("Mission stopped: stop waiting for armament")
                return None

            if armed:
                self.logger.info("Drone armed: stop waiting for armament")
                return True

            if timeout is not None and time.monotonic() > start_time + timeout:
                self.logger.error("Timeout: stop waiting for armament")
                return armed
            time.sleep(0.05)

    def wait_motors_disarmed(self, source_system: int|None = None, timeout: float|None = 4) -> bool|None:
        """Waits until the vehicle's motors are disarmed.

        Args:
            source_system (int|None): MAVLink source system ID to monitor. Defaults to the master's ID.
            timeout (float|None): Waiting timeout in seconds. ``0`` skips waiting (returns ``None``). ``None`` means no timeout.

        Returns:
            bool|None: ``True`` once motors are disarmed, ``False`` if timed out, or ``None`` if ``mission_ended`` or no data was received.

        Note:
            Returns ``None`` if ``mission_ended`` is ``True`` or no ``HEARTBEAT`` data is received before ``timeout``.
        """
        if timeout == 0:
            self.logger.warning("Zero timeout: not waiting for disarmament")
            return None

        self.logger.info("Waiting for disarmament..")
        start_time = time.monotonic()
        while True:
            disarmed = self.motors_disarmed(source_system=source_system)
            if self.mission_ended:
                self.logger.critical("Mission stopped: stop waiting for disarmament")
                return None

            if disarmed:
                self.logger.info("Drone disarmed: stop waiting for disarmament")
                return True

            if timeout is not None and time.monotonic() > start_time + timeout:
                self.logger.error("Timeout: stop waiting for disarmament")
                return disarmed
            time.sleep(0.05)

    def wait_mode_changed(self,
            mode: str|int|tuple[int, int, int],
            source_system: int|None = None,
            timeout: float|None = 4
        ) -> bool|None:
        """Waits until the vehicle enters the target flight mode.

        Args:
            mode (str|int|tuple[int, int, int]): Target flight mode: mode name (``str``), ArduPilot mode ID (``int``), or PX4 ``(MAV_MODE_FLAG, custom_main_mode, custom_sub_mode)`` tuple.
            source_system (int|None): MAVLink source system ID to monitor. Defaults to the master's ID.
            timeout (float|None): Waiting timeout in seconds. ``0`` skips waiting (returns ``None``). ``None`` means no timeout.

        Returns:
            bool|None: ``True`` if the mode matched, ``False`` if timed out, or ``None`` if ``mission_ended`` or no data was received.

        Note:
            Returns ``None`` if ``mission_ended`` is ``True`` or no ``HEARTBEAT`` data is received before ``timeout``.
        """
        if timeout == 0:
            self.logger.warning("Zero timeout: not waiting for mode change")
            return None

        # Lookup IDs to identify the flight mode (if given as str)
        if isinstance(mode, str):
            mode_mapping = self.mode_mapping(source_system=source_system)
            if mode_mapping is not None and mode in mode_mapping:
                key = mode_mapping[mode]
            else:
                self.logger.critical("Waiting for mode change: Unknown mode %s", mode)
                self.logger.debug("mode_mapping(%s): %s", source_system, mode_mapping)
                return False
        else:
            key = mode

        # Decompose IDs
        if isinstance(key, int):
            base_mode = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            custom_main_mode = key
            custom_sub_mode = 0
        elif isinstance(key, tuple):
            if len(key) != 3:
                self.logger.error("Waiting for mode change: Invalid mode %s", key)
                return False
            for i in key:
                if not isinstance(i, int):
                    self.logger.error("Waiting for mode change: Invalid mode %s", key)
                    return False
            base_mode = key[0]
            custom_main_mode = key[1]
            custom_sub_mode = key[2]
        else:
            self.logger.error("Waiting for mode change: Invalid mode %s", key)
            return False

        self.logger.info("Waiting for mode change..")
        # Wait for mode change
        start_time = time.monotonic()
        while True:
            if self.mission_ended:
                self.logger.critical("Mission stopped: stop waiting for mode change")
                return None

            if self.autopilot_int(source_system=source_system) == mavutil.mavlink.MAV_AUTOPILOT_PX4:
                current_base = self.base_mode(source_system=source_system)
                if (
                    not math.isnan(current_base)
                    and bool(int(current_base) & mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED)
                    and self.custom_main_mode(source_system=source_system) == custom_main_mode
                    and self.custom_sub_mode(source_system=source_system) == custom_sub_mode
                ):
                    self.logger.info("Mode changed: stop waiting for mode change")
                    return True
            else:
                if self.custom_mode(source_system=source_system) == custom_main_mode:
                    self.logger.info("Mode changed: stop waiting for mode change")
                    return True

            if timeout is not None and time.monotonic() > start_time + timeout:
                self.logger.error("Timeout: stop waiting for mode change")
                if math.isnan(self.base_mode(source_system=source_system)) or math.isnan(self.custom_mode(source_system=source_system)):
                    return None
                return False
            time.sleep(0.05)

    def wait_gps_3d_fix(self, source_system: int|None = None, timeout: float|None = None) -> bool|None:
        """Waits until the vehicle achieves a 3D GPS fix.

        Args:
            source_system (int|None): MAVLink source system ID to monitor. Defaults to the master's ID.
            timeout (float|None): Waiting timeout in seconds. ``0`` skips waiting (returns ``None``). ``None`` means no timeout.

        Returns:
            bool|None: ``True`` if a 3D GPS fix is achieved, ``False`` if timed out, or ``None`` if ``mission_ended`` or no data was received.

        Note:
            Returns ``None`` if ``mission_ended`` is ``True`` or no ``GPS_RAW_INT`` data is received before ``timeout``.
        """
        if timeout == 0:
            self.logger.warning("Zero timeout: not waiting for GPS 3D fix")
            return None

        self.logger.info("Waiting for GPS 3D fix..")
        start_time = time.monotonic()
        while True:
            gps_3d_fixed = self.gps_3d_fix(source_system=source_system)
            if self.mission_ended:
                self.logger.critical("Mission stopped: stop waiting for GPS 3D fix")
                return None

            if gps_3d_fixed:
                self.logger.info("GPS 3D fix achieved: stop waiting for GPS 3D fix")
                return True

            if timeout is not None and time.monotonic() > start_time + timeout:
                self.logger.error("Timeout: stop waiting for GPS 3D fix")
                return gps_3d_fixed
            time.sleep(0.05)

    def wait_proximity_with_gps_pos(self,
            lat: float,
            lon: float,
            relative_alt: float|None = None,
            alt: float|None = None,
            radius_acceptance: float = 1,
            timeout: float|None = None
        ) -> bool|None:
        """Waits until the vehicle is within ``radius_acceptance`` meters of a target GPS point.

        Args:
            lat (float): Latitude of the target GPS point (degrees).
            lon (float): Longitude of the target GPS point (degrees).
            relative_alt (float|None): Optional relative altitude of the target point (meters).
            alt (float|None): Optional absolute altitude (MSL) of the target point (meters).
            radius_acceptance (float): Distance threshold in meters to consider the point reached.
            timeout (float|None): Waiting timeout in seconds. ``0`` skips waiting (returns ``None``). ``None`` means no timeout.

        Returns:
            bool|None: ``True`` if within proximity, ``False`` if timed out, or ``None`` if ``mission_ended`` or no GPS data was received.

        Note:
            Returns ``None`` if ``mission_ended`` is ``True`` or no GPS data is received before ``timeout``.
        """
        if timeout == 0:
            self.logger.warning("Zero timeout: not waiting for proximity")
            return None

        self.logger.info("Waiting for proximity..")
        start_time = time.monotonic()
        while True:
            distance_prox = self.get_distance_with_gps_pos(
                lat=lat,
                lon=lon,
                relative_alt=relative_alt,
                alt=alt
            )
            if self.mission_ended:
                self.logger.critical("Mission stopped: stop waiting for proximity")
                return None

            if distance_prox <= radius_acceptance:
                self.logger.info("Proximity reached: stop waiting for proximity")
                return True

            if timeout is not None and time.monotonic() > start_time + timeout:
                self.logger.error("Timeout: stop waiting for proximity")
                if math.isnan(distance_prox):
                    return None
                return False
            time.sleep(0.05)

    def wait_proximity_with_local_pos(self,
            x: float,
            y: float,
            z: float|None = None,
            radius_acceptance: float = 1,
            timeout: float|None = None
        ) -> bool|None:
        """Waits until the vehicle is within ``radius_acceptance`` meters of a local NED point.

        Args:
            x (float): North coordinate (m).
            y (float): East coordinate (m).
            z (float|None): Optional Down coordinate (m).
            radius_acceptance (float): Distance threshold in meters to consider the point reached.
            timeout (float|None): Waiting timeout in seconds. ``0`` skips waiting (returns ``None``). ``None`` means no timeout.

        Returns:
            bool|None: ``True`` if within proximity, ``False`` if timed out, or ``None`` if ``mission_ended`` or no local position data was received.

        Note:
            Returns ``None`` if ``mission_ended`` is ``True`` or no local position data is received before ``timeout``.
        """
        if timeout == 0:
            self.logger.warning("Zero timeout: not waiting for proximity")
            return None

        self.logger.info("Waiting for proximity..")
        start_time = time.monotonic()
        while True:
            distance_prox = self.get_distance_with_local_pos(
                x=x,
                y=y,
                z=z
            )
            if self.mission_ended:
                self.logger.critical("Mission stopped: stop waiting for proximity")
                return None

            if distance_prox <= radius_acceptance:
                self.logger.info("Proximity reached: stop waiting for proximity")
                return True

            if timeout is not None and time.monotonic() > start_time + timeout:
                self.logger.error("Timeout: stop waiting for proximity")
                if math.isnan(distance_prox):
                    return None
                return False
            time.sleep(0.05)

    def wait_for_home(self,
            source_system: int|None = None,
            timeout: float|None = None,
            **kwargs
        ) -> mavtypes.HomePosition:
        """Waits to receive a ``HOME_POSITION`` message.

        Args:
            source_system (int|None): MAVLink source system ID to monitor. Defaults to the master's ID.
            timeout (float|None): Reception waiting timeout in seconds. ``0`` skips waiting (returns ``(NaN, NaN, NaN)``). ``None`` means no timeout.

        Returns:
            mavtypes.HomePosition:
                - latitude_home (float): HOME latitude (deg).
                - longitude_home (float): HOME longitude (deg).
                - altitude_home (float): HOME altitude (MSL, m).

        Note:
            All returned values are ``NaN`` if ``mission_ended`` is ``True`` or no ``HOME_POSITION`` is received before ``timeout``.
        """
        mono_start_time = time.monotonic()
        min_mono_ts = kwargs.get("_min_mono_ts", None)
        min_wall_ts = kwargs.get("_min_wall_ts", None)
        mono_threshold = (min_mono_ts - 0.01) if min_mono_ts is not None else (mono_start_time - 0.01)
        wall_threshold = (min_wall_ts - 0.01) if min_wall_ts is not None else (time.time() - 0.01)

        if timeout == 0: # No result desired
            self.logger.warning("Zero timeout: not waiting for HOME")
            return mavtypes.HomePosition(
                latitude_home=math.nan,
                longitude_home=math.nan,
                altitude_home=math.nan
            )

        self.logger.info("Waiting for HOME..")
        while True:
            if self.mission_ended:
                self.logger.critical("Mission stopped: stop waiting for HOME")
                return mavtypes.HomePosition(
                    latitude_home=math.nan,
                    longitude_home=math.nan,
                    altitude_home=math.nan
                )

            m = self.get_msg(msg_type="HOME_POSITION", source_system=source_system)
            if m is not None:
                mono_ts = getattr(m, "_mavlincs_monotonic_ts", None)
                is_fresh = mono_ts >= mono_threshold if mono_ts is not None else getattr(m, "_timestamp", 0) >= wall_threshold
                if is_fresh: # Received after search started
                    self.logger.info("HOME received: stop waiting for HOME")
                    return mavtypes.HomePosition(
                        latitude_home=m.latitude / 1e7,
                        longitude_home=m.longitude / 1e7,
                        altitude_home=m.altitude / 1e3
                    )

            if timeout is not None and time.monotonic() > mono_start_time + timeout:
                self.logger.error("Timeout: stop waiting for HOME")
                return mavtypes.HomePosition(
                    latitude_home=math.nan,
                    longitude_home=math.nan,
                    altitude_home=math.nan
                )

            time.sleep(0.05)

    def wait_mission_ack(self,
            mission_type: int|None = None,
            source_system: int|None = None,
            timeout: float|None = 2
        ) -> bool|None:
        """Waits to receive a ``MISSION_ACK`` and checks whether it was accepted.

        Args:
            mission_type (int|None): ``MAV_MISSION_TYPE`` filter. ``None`` matches any mission type.
            source_system (int|None): MAVLink source system ID of the ``MISSION_ACK``. Defaults to ``master.target_system``.
            timeout (float|None): Timeout in seconds while waiting for ``MISSION_ACK``. ``0`` skips waiting (returns ``None``). ``None`` means no timeout.

        Returns:
            bool|None: ``True`` if ``MISSION_ACK`` was accepted, ``False`` if refused, or ``None`` if ``mission_ended`` or timed out.

        Note:
            Returns ``None`` if ``mission_ended`` is ``True`` or no matching ``MISSION_ACK`` is received before ``timeout``.
        """
        if timeout == 0:
            self.logger.debug("Zero timeout: not waiting for MISSION_ACK")
            return None

        self.logger.debug("Waiting for MISSION_ACK..")
        if self.mission_ended:
            self.logger.critical("Mission stopped: stop waiting for MISSION_ACK")
            return None

        if source_system is None:
            source_system = self.master.target_system

        condition = (
            f"({mission_type is None} or getattr(MISSION_ACK, 'mission_type', {mission_type}) == {mission_type}) and "
            f"MISSION_ACK.target_system == {self.master.source_system} and "
            f"MISSION_ACK.target_component == {self.master.source_component}"
        )

        m = self.recv_match(
            type="MISSION_ACK",
            condition=condition,
            blocking=True,
            timeout=timeout,
            source_system=source_system
        )

        if m:
            self.logger.debug("MISSION_ACK received: stop waiting for MISSION_ACK")
            return bool(m.type == mavutil.mavlink.MAV_MISSION_ACCEPTED)
        elif self.mission_ended:
            self.logger.critical("Mission stopped: stop waiting for MISSION_ACK")
            return None
        else:
            self.logger.error("Timeout: stop waiting for MISSION_ACK")
            return None

    def wait_mission_item_reached(self,
            seq: int,
            timeout: float|None = None,
            source_system: int|None = None
        ) -> bool|None:
        """Waits until a ``MISSION_ITEM_REACHED`` message is received for a specific mission sequence index.

        Args:
            seq (int): Mission item sequence number to wait for (``>= 0``).
            timeout (float|None): Waiting timeout in seconds. ``0`` skips waiting (returns ``None``). ``None`` means no timeout. Default: ``None``.
            source_system (int|None): MAVLink source system ID to monitor. Defaults to ``master.target_system``.

        Returns:
            bool|None: ``True`` once ``MISSION_ITEM_REACHED`` with ``seq`` is received, ``False`` if ``seq`` is invalid, or ``None`` if ``timeout == 0``, ``mission_ended`` is ``True``, or the wait timed out.

        Note:
            - ``seq`` matches the flight controller's MAVLink sequence numbering (same as ``current_waypoint_seq()``
              and ``set_current_waypoint()``): on ArduPilot, the first flight mission item is ``1`` (``0`` is HOME);
              on PX4, the first mission item is ``0``.
            - Returns ``None`` if ``mission_ended`` is ``True`` or no matching ``MISSION_ITEM_REACHED`` is received before ``timeout``.
        """
        if timeout == 0:
            self.logger.warning("Zero timeout: not waiting for MISSION_ITEM_REACHED")
            return None
        if isinstance(seq, bool) or not isinstance(seq, int) or seq < 0:
            self.logger.error("Invalid mission item sequence number: %s (must be an integer >= 0)", seq)
            return False
        if self.mission_ended:
            self.logger.critical("Mission stopped: stop waiting for MISSION_ITEM_REACHED")
            return None
        if self.master is None:
            self.logger.error("Master object is not defined!")
            return None

        if source_system is None:
            source_system = self.master.target_system

        self.logger.info("Waiting for MISSION_ITEM_REACHED (seq=%s)..", seq)
        m = self.recv_match(
            type="MISSION_ITEM_REACHED",
            condition=f"MISSION_ITEM_REACHED.seq == {seq}",
            blocking=True,
            timeout=timeout,
            source_system=source_system
        )

        if m is not None:
            self.logger.info("Mission item seq=%s reached", seq)
            return True
        if self.mission_ended:
            self.logger.critical("Mission stopped: stop waiting for MISSION_ITEM_REACHED")
            return None
        self.logger.error("Timeout: stop waiting for MISSION_ITEM_REACHED (seq=%s)", seq)
        return None
