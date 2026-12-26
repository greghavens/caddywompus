"""Keeps event handlers alive for as long as the add-in runs.

An event does not keep its handlers alive: a handler nobody references is collected and
stops being called. This module holds every handler until `clear_handlers` runs.
"""

import sys
from typing import Callable

import cw.core

from .general_utils import handle_error

# Every handler the add-in created, kept alive here.
_handlers = []


def add_handler(event: cw.core.Event, callback: Callable, *, name: str = None,
                local_handlers: list = None):
    """Connects `callback` to `event` and keeps the handler alive.

    With `local_handlers` the handler is kept in that list instead (a command keeps the
    handlers of one dialog this way and drops them when the dialog closes).
    """
    module = sys.modules[event.__module__]
    handler_class = getattr(module, event.__class__.__name__ + 'Handler')
    handler_name = name or callback.__name__

    class _Handler(handler_class):
        def __init__(self):
            super().__init__()

        def notify(self, args):
            try:
                callback(args)
            except:  # noqa: E722 - every failure is reported
                handle_error(handler_name)

    handler = _Handler()
    event.add(handler)
    (local_handlers if local_handlers is not None else _handlers).append(handler)
    return handler


def clear_handlers():
    """Drops every kept handler."""
    _handlers.clear()
