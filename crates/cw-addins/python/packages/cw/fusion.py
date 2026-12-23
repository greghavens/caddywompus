# The fusion namespace of the caddywompus API.

from . import _core
from . import core

_core._populate(globals(), 'fusion', _core)
