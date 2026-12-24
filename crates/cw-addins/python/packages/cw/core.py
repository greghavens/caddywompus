# The core namespace of the caddywompus API: the application, documents, user interface,
# geometry and the classes every other namespace builds on.

from . import _core

_core._populate(globals(), 'core', _core)


def eventDirectorCallNotify(_self: "PyObject *", eventargs: "PyObject *") -> "PyObject *":
    return _core.eventDirectorCallNotify(_self, eventargs)


def cw_terminate() -> "void":
    return _core.cw_terminate()


def get_cw_autoTerminate() -> "bool":
    return _core.get_cw_autoTerminate()


def set_cw_autoTerminate(value: "bool") -> "void":
    return _core.set_cw_autoTerminate(value)


def cw_doEvents() -> "void":
    return _core.cw_doEvents()


import sys
if 'cw' in sys.modules:
    sys.modules['cw'].terminate = cw_terminate
    sys.modules['cw'].autoTerminate = lambda value = None: get_cw_autoTerminate() if value == None else set_cw_autoTerminate(value)
    sys.modules['cw'].doEvents = cw_doEvents
