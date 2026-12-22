"""Logging and error reporting."""

import traceback

import cw.core

from ... import config

_app = cw.core.Application.get()
_ui = _app.userInterface


def log(message: str, level=cw.core.LogLevels.InfoLogLevel, force_console: bool = False):
    """Writes to the log file, and to the text command window in debug mode or when asked."""
    print(message)
    if config.DEBUG or force_console:
        _app.log(message, level, cw.core.LogTypes.ConsoleLogType)
    _app.log(message, level, cw.core.LogTypes.FileLogType)


def handle_error(name: str, show_message_box: bool = False):
    """Logs the exception being handled; shows it too in debug mode or when asked."""
    text = f"{name} failed:\n{traceback.format_exc()}"
    log(text, cw.core.LogLevels.ErrorLogLevel)
    if config.DEBUG or show_message_box:
        _ui.messageBox(text)
