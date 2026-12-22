"""A new script. `run` is called once when the script is started."""

import traceback

import cw.core


def run(_context: str):
    """Shows a message box and ends; edit this function to do the script's work."""
    app = cw.core.Application.get()
    ui = app.userInterface
    try:
        ui.messageBox('Hello from a new script.')
    except:  # noqa: E722 - every failure is reported to the user
        ui.messageBox('The script failed:\n{}'.format(traceback.format_exc()))
