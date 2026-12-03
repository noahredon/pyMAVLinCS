# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

import os
import threading
import time
import struct
import logging
from math import nan
from collections import deque
from pymavlink import mavutil


class MavThread:
    """Manages background MAVLink reception, periodic ``HEARTBEAT`` sending, and thread-safe transmission."""
    def __init__(self,
            mavlincs,
            queue_maxsize: int = 500,
            msg_timeout: float = 1.0
        ):
        """Initializes the background MAVLink thread manager.

        Args:
            mavlincs (MAVLinCS): Linked ``MAVLinCS`` instance.
            queue_maxsize (int): Maximum number of buffered messages in the receive ring buffer. Default: ``500``.
            msg_timeout (float): Maximum age in seconds before a buffered message is ignored as stale. Default: ``1.0``.
        """
        mavlincs.logger.debug("Initializing MavThread..")

        self._mavlincs = mavlincs
        self._nb_heartbeat_since_last_home_request: int = mavlincs._home_request_delay

        # Lock for sending messages in multi-threaded context
        self._send_lock = threading.Lock()

        # Thread
        self._thread: threading.Thread | None = None

        # Arguments for proper thread shutdown
        self._disable_thread: threading.Event = threading.Event()
        self._thread_disabled: threading.Event = threading.Event()

        # Thread is initially disabled
        self._thread_disabled.set()

        # Non-destructive sequence-indexed ring buffer with per-thread cursors
        self._lock: threading.Lock = threading.Lock()
        self._cond: threading.Condition = threading.Condition(self._lock)
        self._queue_maxsize: int = max(1, int(queue_maxsize))
        self._ring: deque = deque(maxlen=self._queue_maxsize)
        self._next_seq: int = 0
        self._thread_local: threading.local = threading.local()
        self._last_msg_timeout: float = msg_timeout

        self._mavlincs.logger.debug("MavThread initialized")

    def __send(self, mavmsg, force_mavlink1: bool = False) -> None:
        """send a MAVLink message, multi-thread safe"""
        if self._mavlincs.master is None:
            return
        # Initialize a brand-new thread's cursor right before transmitting so it will not
        # falsely match an older ACK sent earlier by another thread, while still catching
        # replies arriving immediately (or synchronously inside send_callback).
        if not hasattr(self._thread_local, "cursor"):
            with self._lock:
                self._thread_local.cursor = self._next_seq
        with self._send_lock:
            buf = mavmsg.pack(self._mavlincs.master.mav, force_mavlink1=force_mavlink1)
            self._mavlincs.master.write(buf)
            self._mavlincs.master.mav.seq = (self._mavlincs.master.mav.seq + 1) % 256
            self._mavlincs.master.mav.total_packets_sent += 1
            self._mavlincs.master.mav.total_bytes_sent += len(buf)
        if self._mavlincs.master.mav.send_callback is not None and self._mavlincs.master.mav.send_callback_args is not None and self._mavlincs.master.mav.send_callback_kwargs is not None:
            self._mavlincs.master.mav.send_callback(mavmsg, *self._mavlincs.master.mav.send_callback_args, **self._mavlincs.master.mav.send_callback_kwargs)

    def set_master(self):
        """Sets the new master."""
        # Adding a threading.Lock to the master.mav.send method
        self._mavlincs.master.mav.send = self.__send

    def is_thread_active(self) -> bool:
        """Indicates whether the background thread is currently running.

        Returns:
            bool: ``True`` if the thread is active, ``False`` otherwise.
        """
        return not self._thread_disabled.is_set()

    def start_thread(self):
        """Starts the background reception and ``HEARTBEAT`` thread."""
        if not self.is_thread_active(): # Thread is closed
            self._mavlincs.logger.debug("Starting Thread..")
            with self._cond:
                self._ring.clear()
            self._thread_disabled.clear()
            self._disable_thread.clear()
            self._thread = threading.Thread(target=self._thread_func, args=(), daemon=True)
            self._thread.start() # Begin listening to messages + sending HEARTBEATs
            self._mavlincs.logger.debug("Thread started")
        else:
            self._mavlincs.logger.warning("Thread already started but attempting to start it: aborting")

    def stop_thread(self):
        """Stops the Thread."""
        if self.is_thread_active(): # Thread is open
            self._mavlincs.logger.debug("Closing Thread..")
            self._disable_thread.set()
            with self._cond:
                self._cond.notify_all()
            self._thread_disabled.wait()
            if self._thread is not None:
                self._thread.join(timeout=0.3)
            self._mavlincs.logger.debug("Thread closed")
        else:
            self._mavlincs.logger.warning("Thread already closed but attempting to close it: aborting")

    def push_msg(self, msg) -> None:
        """Appends a single incoming MAVLink message to the broadcast ring buffer and wakes waiting threads.

        Args:
            msg (MAVLink_message): Incoming MAVLink message to publish.
        """
        with self._cond:
            self._ring.append((self._next_seq, msg))
            self._next_seq += 1
            self._cond.notify_all()

    def push_msgs(self, msgs) -> None:
        """Appends a batch of incoming MAVLink messages to the broadcast ring buffer and wakes waiting threads.

        Args:
            msgs (Iterable[MAVLink_message]): Incoming MAVLink messages to publish.
        """
        if not msgs:
            return
        with self._cond:
            for m in msgs:
                self._ring.append((self._next_seq, m))
                self._next_seq += 1
            self._cond.notify_all()

    def recv_msg(self):
        """Returns the next unread, non-expired MAVLink message for the calling thread.

        Each thread maintains an independent read cursor over the bounded receive ring buffer,
        so concurrent ``recv_match()`` / ``wait_command_ack()`` calls across multiple threads
        never consume or discard messages intended for other threads.

        Returns:
            MAVLink_message|None: Next unread valid message for this thread, or ``None`` if none is available.
        """
        t_mono = time.monotonic()
        t_wall = None

        with self._lock:
            cursor = getattr(self._thread_local, "cursor", 0)
            if not self._ring or cursor >= self._next_seq:
                return None

            # Fast-forward cursor if the ring buffer has moved past it
            oldest_seq = self._ring[0][0]
            if cursor < oldest_seq:
                cursor = oldest_seq

            start_idx = cursor - oldest_seq
            ring_len = len(self._ring)
            for idx in range(start_idx, ring_len):
                seq, m = self._ring[idx]
                mono_ts = getattr(m, "_mavlincs_monotonic_ts", None)
                if mono_ts is not None:
                    expired = (t_mono - mono_ts) > self._last_msg_timeout
                else:
                    if t_wall is None:
                        t_wall = time.time()
                    expired = (t_wall - getattr(m, "_timestamp", 0)) > self._last_msg_timeout
                if expired:
                    continue
                self._thread_local.cursor = seq + 1
                return m

            # All remaining buffered messages were expired
            self._thread_local.cursor = self._next_seq
            return None

    def select(self, timeout):
        """Waits up to ``timeout`` seconds until at least one unread message is available for the calling thread.

        Args:
            timeout (float|None): Maximum wait time in seconds.

        Returns:
            bool: ``True`` if unread messages are available, ``False`` on timeout.
        """
        with self._cond:
            cursor = getattr(self._thread_local, "cursor", 0)

            def _has_unread() -> bool:
                return (
                    self._next_seq > cursor
                    and bool(self._ring)
                    and self._ring[-1][0] >= cursor
                )

            if _has_unread():
                return True
            return self._cond.wait_for(_has_unread, timeout=timeout)

    def _heartbeat_sent_callback(self):
        self._mavlincs.timesync_handler._heartbeat_sent_callback()
        if self._mavlincs._send_automatic_home_request:
            if self._nb_heartbeat_since_last_home_request >= self._mavlincs._home_request_delay:
                for sysid in self._mavlincs._sysid_to_request_home:
                    self._mavlincs.master.mav.command_long_send(
                        sysid, # target_system
                        mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1, # target_component
                        mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, # Command to request a message
                        0, # confirmation
                        mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION, # param1 (Message ID)
                        0,0,0,0,0,0 # param2-7 (unused)
                    )
                self._nb_heartbeat_since_last_home_request = 1
            else:
                self._nb_heartbeat_since_last_home_request += 1

    def _thread_func(self):
        try:
            t_last_hb = time.monotonic() - 1.0
            list_msgs = []

            while not self._disable_thread.is_set(): # As long as we want to stay connected
                try:
                    t = time.monotonic()
                    if t - t_last_hb >= 1:
                        if self._mavlincs.master.source_component in [
                            mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER,
                            mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER2,
                            mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER3,
                            mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER4
                        ]:
                            mav_type = mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER
                        elif self._mavlincs.master.source_component == mavutil.mavlink.MAV_COMP_ID_GPS:
                            mav_type = mavutil.mavlink.MAV_TYPE_GPS
                        else:
                            mav_type = mavutil.mavlink.MAV_TYPE_GCS
                        self._mavlincs.master.mav.heartbeat_send(mav_type, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                        t_last_hb = t
                        self._heartbeat_sent_callback()
                except Exception:
                    if not self._disable_thread.is_set():
                        self._mavlincs.logger.exception('Error while sending HEARTBEAT')

                if self._disable_thread.is_set():
                    break

                list_msgs.clear()
                batch_limit = min(self._queue_maxsize, 64)
                try:
                    for _ in range(batch_limit):
                        if self._disable_thread.is_set():
                            break
                        m = self._mavlincs.master.recv_msg()
                        if m is None:
                            break
                        list_msgs.append(m)
                except Exception:
                    if not self._disable_thread.is_set():
                        self._mavlincs.logger.exception('Error while receiving MAVLink message')
                finally:
                    if list_msgs:
                        self.push_msgs(list_msgs)

                if self._disable_thread.is_set():
                    break

                try:
                    self._mavlincs._check_link_timeouts()
                except Exception:
                    if not self._disable_thread.is_set():
                        self._mavlincs.logger.exception('Error while checking link timeouts')

                try:
                    self._mavlincs.master.select(0.05)
                except Exception:
                    time.sleep(0.05)
        except Exception:
            if not self._disable_thread.is_set():
                self._mavlincs.logger.exception('Error in Thread')
        finally:
            with self._cond:
                self._cond.notify_all()
            self._thread_disabled.set()


class _PendingText(object):
    """Handles the reception of a single statustext"""
    def __init__(self):
        self.expected_count = None
        self.severity = None
        self.chunks = {}
        self.start_time = time.monotonic()
        self.last_chunk_time = time.monotonic()

    def add_chunk(self, m): # m is a statustext message
        self.severity = m.severity
        self.last_chunk_time = time.monotonic()
        if hasattr(m, 'chunk_seq'):
            # mavlink extensions are present.
            chunk_seq = m.chunk_seq
            mid = m.id
        else:
            # Note that m.id may still exist!  It will
            # contain the value 253, STATUSTEXT's mavlink
            # message id.  Thus our reliance on the
            # presence of chunk_seq.
            chunk_seq = 0
            mid = 0
        self.chunks[chunk_seq] = m.text

        if len(m.text) != 50 or mid == 0:
            self.expected_count = chunk_seq + 1

    def complete(self):
        return (self.expected_count is not None and
                self.expected_count == len(self.chunks))

    def accumulated_statustext(self):
        next_expected_chunk = 0
        out = ""
        for chunk_seq in sorted(self.chunks.keys()):
            if chunk_seq != next_expected_chunk:
                out += " ... "
                next_expected_chunk = chunk_seq
            if isinstance(self.chunks[chunk_seq], str):
                out += self.chunks[chunk_seq]
            else:
                out += self.chunks[chunk_seq].decode(errors="ignore")
            next_expected_chunk += 1

        return out


class StatustextReceiver:
    """Manages the reception and reassembly of multi-chunk ``STATUSTEXT`` messages."""
    def __init__(self, pending_timeout: float = 5.0):
        """Initializes the ``STATUSTEXT`` receiver.

        Args:
            pending_timeout (float): Maximum inactivity duration in seconds before an incomplete multi-chunk
                ``STATUSTEXT`` sequence is purged. Default: ``5.0``.
        """
        self._pending_timeout: float = float(pending_timeout)
        self._statustexts_by_sysidcompid: dict[tuple[int, int], dict[int, _PendingText]] = {}
        self._last_statustext: dict = {}
        self._last_statustext_time: dict[tuple[int, int], float] = {}

    def purge_expired(self, now: float|None = None) -> int:
        """Removes expired incomplete multi-chunk ``STATUSTEXT`` sequences whose last chunk exceeded ``pending_timeout``.

        Args:
            now (float|None): Current monotonic timestamp in seconds (defaults to ``time.monotonic()``).

        Returns:
            int: Number of expired incomplete entries removed.
        """
        if now is None:
            now = time.monotonic()
        removed = 0
        empty_keys = []
        for key, pending_by_mid in self._statustexts_by_sysidcompid.items():
            expired_mids = [
                mid for mid, pending in pending_by_mid.items()
                if now - pending.last_chunk_time > self._pending_timeout
            ]
            for mid in expired_mids:
                del pending_by_mid[mid]
                removed += 1
            if not pending_by_mid:
                empty_keys.append(key)
        for key in empty_keys:
            del self._statustexts_by_sysidcompid[key]
        return removed
    
    def last_statustext_from_sysidcompid(self, key: tuple[int, int]):
        """Returns the last complete ``STATUSTEXT`` received from ``(sysid, compid)``.

        Args:
            key (tuple[int, int]): Source ``(sysid, compid)`` tuple.

        Returns:
            MAVLink_message|None: Last complete ``STATUSTEXT`` received, or ``None`` if none exists.
        """
        return self._last_statustext.get(key, None)
    
    def parse(self, m):
        """Feeds an incoming ``STATUSTEXT`` chunk into the receiver.

        Args:
            m (MAVLink_message): Incoming ``STATUSTEXT`` message chunk.

        Returns:
            MAVLink_message|None: Reassembled ``STATUSTEXT`` message once complete, or ``None`` if incomplete.
        """
        now = time.monotonic()
        self.purge_expired(now=now)

        key = (m.get_srcSystem(), m.get_srcComponent())
        if key not in self._statustexts_by_sysidcompid:
            self._statustexts_by_sysidcompid[key] = {}
        if hasattr(m, 'chunk_seq'):
            mid = m.id
        else:
            # m.id will have the value of 253, STATUSTEXT mavlink id
            mid = 0
        if mid not in self._statustexts_by_sysidcompid[key]:
            self._statustexts_by_sysidcompid[key][mid] = _PendingText()

        pending: _PendingText = self._statustexts_by_sysidcompid[key][mid]
        pending.add_chunk(m)
        if pending.complete():
            # all chunks received!
            out = pending.accumulated_statustext()
            del self._statustexts_by_sysidcompid[key][mid]
            if not self._statustexts_by_sysidcompid[key]:
                del self._statustexts_by_sysidcompid[key]
            last_t = self._last_statustext_time.get(key)
            if key not in self._last_statustext or out != self._last_statustext[key].text or last_t is None or now > last_t + 2:
                m.text = out
                self._last_statustext[key] = m
                self._last_statustext_time[key] = now
                return m
        return None


class TimesyncHandler:
    """Manages the MAVLink ``TIMESYNC`` protocol and estimates one-way link latency."""
    def __init__(self,
            master: mavutil.mavfile,
            send_automatic_timesync: bool,
            timesync_delay: int,
            logger: logging.Logger
        ):
        """Initializes the ``TIMESYNC`` handler.

        Args:
            master (mavutil.mavfile): Active pymavlink master connection.
            send_automatic_timesync (bool): Whether to broadcast ``TIMESYNC`` automatically.
            timesync_delay (int): Delay (in ``HEARTBEAT`` intervals / seconds) between automatic ``TIMESYNC`` broadcasts.
            logger (logging.Logger): Logger instance to use.
        """
        self._logger: logging.Logger = logger
        self._master: mavutil.mavfile = master
        self._lock: threading.Lock = threading.Lock()
        self._latence_ms_by_sysidcompid: dict[tuple[int, int], float] = {}
        self._all_ts1_sent: list[int] = []
        self._send_automatic_timesync: bool = send_automatic_timesync
        self._timesync_delay: int = timesync_delay
        self._nb_heartbeat_since_last_timesync: int = timesync_delay # Counts HEARTBEAT messages for TIMESYNC
    
    @property
    def _ts1(self) -> int:
        return time.monotonic_ns()

    def set_master(self, master: mavutil.mavfile):
        """Sets the master to use.

        Args:
            master (mavutil.mavfile): Master connection.
        """
        with self._lock:
            self._master = master
            self._all_ts1_sent.clear()
            self._latence_ms_by_sysidcompid.clear()

    def send_timesync(self) -> bool:
        """Broadcasts a ``TIMESYNC`` request to measure connection latencies.

        Returns:
            bool: ``True`` if the message was sent, ``False`` otherwise.
        """
        # To check different latencies, use latency = self.get_latence_ms_with_sysidcompid(key)
        if self._master is None:
            self._logger.error("Master object is not defined!")
            return False
        self._master.mav.timesync_send(0, self._ts1)
        return True
    
    def timesync_sent_callback(self, m):
        """Records outgoing ``TIMESYNC`` request timestamps.

        Args:
            m (MAVLink_message): Sent ``TIMESYNC`` message.
        """
        if m.tc1 == 0: # Sending a request
            with self._lock:
                if m.ts1 not in self._all_ts1_sent:
                    self._all_ts1_sent.append(m.ts1)
                if len(self._all_ts1_sent) > 10:
                    self._all_ts1_sent.pop(0) # Prevent list from growing too large
    
    def _heartbeat_sent_callback(self):
        """Called on each outgoing ``HEARTBEAT``."""
        if self._send_automatic_timesync:
            if self._nb_heartbeat_since_last_timesync >= self._timesync_delay:
                self.send_timesync()
                self._nb_heartbeat_since_last_timesync = 1
            else:
                self._nb_heartbeat_since_last_timesync += 1
    
    def parse(self, m) -> bool:
        """Processes an incoming ``TIMESYNC`` message (updates latency on responses, replies to requests).

        Args:
            m (MAVLink_message): Received ``TIMESYNC`` message.

        Returns:
            bool: ``True`` if ``m`` is a response to one of our ``TIMESYNC`` requests, ``False`` otherwise.
        """
        tc1 = m.tc1
        ts1 = m.ts1
        with self._lock:
            is_our_response = (tc1 != 0 and ts1 in self._all_ts1_sent)
        if is_our_response: # Response to one of our TIMESYNC
            round_trip_ns = max(time.monotonic_ns() - ts1, 0) # Avoid internal clock errors
            latency_ns = round_trip_ns / 2.0
            key = (m.get_srcSystem(), m.get_srcComponent())
            latency_ms = latency_ns / 1e6
            with self._lock:
                self._latence_ms_by_sysidcompid[key] = latency_ms
            if not self._send_automatic_timesync:
                self._logger.debug("New latency with %s: %.3f ms", key, latency_ms)
            return True
        else:
            if tc1 == 0 and self._master is not None: # It is a request
                self._master.mav.timesync_send(self._ts1, ts1)
            return False
    
    def get_latence_ms_with_sysidcompid(self, key: tuple[int, int]) -> float:
        """Returns the estimated one-way latency between our system and ``(sysid, compid)`` in ms.

        Args:
            key (tuple[int, int]): Target ``(sysid, compid)`` tuple.

        Returns:
            float: Estimated one-way latency in milliseconds, or ``NaN`` if no data has been received.
        """
        with self._lock:
            return self._latence_ms_by_sysidcompid.get(key, nan)


class MavLogger:
    """Records MAVLink traffic into a standard binary ``.tlog`` file."""
    def __init__(self, file: str | None, relative_path_to_cwd: bool = True):
        """Initializes the binary ``.tlog`` logger.

        Args:
            file (str|None): Output ``.tlog`` file path, or ``None`` to disable logging.
            relative_path_to_cwd (bool): If ``True``, resolves ``file`` relative to the current working directory. Default: ``True``.
        """
        self.file = file
        if file is not None:
            # Ensure .tlog suffix
            if not file.endswith(".tlog"):
                file += ".tlog"

            if relative_path_to_cwd:
                cwd = os.getcwd()
                tlog_path = os.path.join(cwd, file)
            else:
                tlog_path = file

            self._lock = threading.Lock()
            # Open once in append mode; creates file if it doesn't exist
            self._tlog_handle = open(tlog_path, "wb")  # clear existing
            self._tlog_handle.close()
            self._tlog_handle = open(tlog_path, "ab")  # keep open for append

    def log(self, m):
        """Logs a MAVLink message.

        Args:
            m (MAVLink_message): MAVLink message.
        """
        if self.file is not None and m.get_type() != 'BAD_DATA':
            ts = int(time.time() * 1e6) & ~3  # microseconds aligned to 4
            binary_data = struct.pack(">Q", ts) + m.get_msgbuf()
            with self._lock:
                if self._tlog_handle is not None:
                    self._tlog_handle.write(binary_data)

    def close(self):
        """Safely closes the binary log file."""
        if self.file is not None:
            with self._lock:
                if self._tlog_handle:
                    self._tlog_handle.close()
                    self.file = None
                    self._tlog_handle = None
