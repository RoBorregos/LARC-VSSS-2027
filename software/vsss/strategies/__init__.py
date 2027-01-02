"""Strategy catalog. To add a new one: create its file and register it here."""
# Why must a strategy be imported before it can be added to the dictionary?

from .basic import Basic
from .rrt_recover import RRTRecoverStriker
from .rrt_striker import RRTStriker
from .still import Still

# The key is the name used in the command line: --blue basic
STRATEGIES = {
    "still": Still,
    "basic": Basic,
    "rrt": RRTStriker,
    "rrt_recover": RRTRecoverStriker,
}
