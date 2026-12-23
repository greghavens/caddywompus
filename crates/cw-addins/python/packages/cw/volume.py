# The volume namespace of the caddywompus API.

from . import _core
from . import core

_core._populate(globals(), 'volume', _core)
