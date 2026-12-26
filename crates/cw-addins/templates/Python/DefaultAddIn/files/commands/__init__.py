"""The add-in's commands. Each module has `start` and `stop`."""

from .commandDialog import entry as command_dialog
from .paletteSend import entry as palette_send
from .paletteShow import entry as palette_show

commands = [command_dialog, palette_show, palette_send]


def start():
    """Creates every command."""
    for command in commands:
        command.start()


def stop():
    """Removes every command."""
    for command in commands:
        command.stop()
