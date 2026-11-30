# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

import logging
import time
from datetime import datetime
import os

# Global start time for elapsed_ms
_program_start_time = time.monotonic()


# ========= CONSOLE COLORS ========= #
try:
    from colorama import Fore, Style, init as colorama_init
    colorama_init()
    _ENABLE_COLORS = True
except ImportError:
    _ENABLE_COLORS = False

_COLORS = {
    logging.DEBUG: Fore.CYAN,
    logging.INFO: Fore.WHITE,
    logging.WARNING: Fore.YELLOW,
    logging.ERROR: Fore.RED,
    logging.CRITICAL: Fore.RED + Style.BRIGHT,
} if _ENABLE_COLORS else {}
_RESET = Style.RESET_ALL if _ENABLE_COLORS else ""


# ========= CONSOLE FORMATTER ========= #
class _ConsoleFormatterNoDebug(logging.Formatter):
    def __init__(self, add_timestamp: bool):
        self.add_timestamp = add_timestamp
        super().__init__("%(message)s")  # Message will be built manually

    def format(self, record):
        timestamp = ""
        if self.add_timestamp:
            timestamp = datetime.now().strftime("%H:%M:%S") + " | "

        if record.levelno == logging.DEBUG or record.levelno == logging.INFO:
            level = ""  # no [DEBUG] or [INFO]
        else:
            level = f"[{record.levelname}]"
        color = _COLORS.get(record.levelno, "") if _ENABLE_COLORS else ""

        if timestamp or level:
            if color and level:
                msg = f"{timestamp}{color}{level}{_RESET} {record.getMessage()}"
            else:
                msg = f"{timestamp}{level} {record.getMessage()}"
        else:
            msg = record.getMessage()
        if record.exc_info:
            # Append formatted traceback
            msg += "\n" + self.formatException(record.exc_info)
        return msg

class _ConsoleFormatterDebug(logging.Formatter):
    def __init__(self, add_timestamp: bool):
        self.add_timestamp = add_timestamp
        super().__init__("%(message)s")  # Message will be built manually

    def format(self, record):
        timestamp = ""
        if self.add_timestamp:
            timestamp = datetime.now().strftime("%H:%M:%S") + " | "

        level = f"[{record.levelname}]"
        color = _COLORS.get(record.levelno, "") if _ENABLE_COLORS else ""

        if color:
            msg = f"{timestamp}{color}{level}{_RESET} {record.getMessage()}"
        else:
            msg = f"{timestamp}{level} {record.getMessage()}"
        if record.exc_info:
            # Append formatted traceback
            msg += "\n" + self.formatException(record.exc_info)
        return msg


# ========= FILE FORMATTER ========= #
class _FileFormatter(logging.Formatter):
    def __init__(self, add_timestamp: bool):
        self.add_timestamp = add_timestamp
        # Minimal template, everything built manually
        super().__init__("%(message)s")

    def format(self, record):
        # Elapsed time since program start
        elapsed_ms = int((time.monotonic() - _program_start_time) * 1000)

        # Optional readable timestamp
        timestamp = ""
        if self.add_timestamp:
            timestamp = " | " + datetime.now().strftime("%H:%M:%S")

        module_line = f"{record.module}:{record.lineno}"

        if timestamp:
            msg = (
                f"{elapsed_ms} ms | {module_line}"
                f"{timestamp} | [{record.levelname}] {record.getMessage()}"
            )
        else:
            msg = (
                f"{elapsed_ms} ms | {module_line}"
                f"[{record.levelname}] {record.getMessage()}"
            )

        if record.exc_info:
            msg += "\n" + self.formatException(record.exc_info)
        return msg


# ========= LOGGER SETUP ========= #
def setup_logger(
        logger: logging.Logger,
        log_file: str|None = None,
        relative_path_to_cwd: bool = True,
        clear_existing_logs: bool = True,
        debug_mode: bool = False,
        add_timestamp_to_console: bool = False,
        add_timestamp_to_file: bool = False
    ) -> None:
    """Configures console and optional file handlers on a ``logging.Logger`` instance.

    Args:
        logger (logging.Logger): Logger instance to configure.
        log_file (str|None): Output log file path, or ``None`` to disable file logging. Default: ``None``.
        relative_path_to_cwd (bool): If ``True``, resolves ``log_file`` relative to the current working directory. Default: ``True``.
        clear_existing_logs (bool): If ``True``, overwrites ``log_file`` (``w``); otherwise appends (``a``). Default: ``True``.
        debug_mode (bool): If ``True``, sets level to ``logging.DEBUG``; otherwise ``logging.INFO``. Default: ``False``.
        add_timestamp_to_console (bool): If ``True``, prefixes console logs with ``HH:MM:SS``. Default: ``False``.
        add_timestamp_to_file (bool): If ``True``, includes ``HH:MM:SS`` timestamps in log file entries. Default: ``False``.
    """
    if logger.handlers:  # logger already configured
        return  # Skip configuration
        
    if debug_mode:
        level = logging.DEBUG
    else:
        level = logging.INFO
    logger.setLevel(level)

    # --- Prevent duplicates: skip if already configured
    existing_handler_names = {h.name for h in logger.handlers}

    # ========= CONSOLE ========= #
    if "console" not in existing_handler_names:
        console_handler = logging.StreamHandler()
        console_handler.name = "console"
        if debug_mode:
            console_handler.setFormatter(_ConsoleFormatterDebug(add_timestamp_to_console))
        else:
            console_handler.setFormatter(_ConsoleFormatterNoDebug(add_timestamp_to_console))
        logger.addHandler(console_handler)

    # ========= FILE ========= #
    if log_file is not None and "file" not in existing_handler_names:
        if relative_path_to_cwd:
            cwd = os.getcwd()
            abs_path = os.path.join(cwd, log_file)
        else:
            abs_path = log_file
        mode = "w" if clear_existing_logs else "a"
        file_handler = logging.FileHandler(abs_path, mode=mode, encoding="utf-8")
        file_handler.name = "file"
        file_handler.setFormatter(_FileFormatter(add_timestamp_to_file))
        logger.addHandler(file_handler)


default_logger = logging.getLogger(__name__)
setup_logger(logger=default_logger)
