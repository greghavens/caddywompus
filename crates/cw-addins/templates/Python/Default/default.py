"""A new script. `run` is called once when the script is started."""

import traceback

import cw.core
import cw.fusion

app = cw.core.Application.get()
ui = app.userInterface


def run(_context: str):
    """Shows the name of the active document; edit this function to do the script's work."""
    try:
        ui.messageBox(f'The active document is "{app.activeDocument.name}".')
    except:  # noqa: E722 - every failure is written to the log
        app.log(f'The script failed:\n{traceback.format_exc()}')
