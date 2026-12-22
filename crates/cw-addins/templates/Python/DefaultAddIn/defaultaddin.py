"""A new add-in: `run` starts its commands, `stop` removes them again."""

from . import commands
from .lib import fusionAddInUtils as futil


def run(_context: str):
    """Called when the add-in starts."""
    try:
        commands.start()
    except:  # noqa: E722 - every failure is reported
        futil.handle_error('run')


def stop(_context: str):
    """Called when the add-in stops: releases its handlers and removes its commands."""
    try:
        futil.clear_handlers()
        commands.stop()
    except:  # noqa: E722 - every failure is reported
        futil.handle_error('stop')
