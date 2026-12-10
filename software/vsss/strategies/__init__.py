"""Strategy catalog. To add a new one: create its file and register it here."""
# Why must a strategy be imported before it can be added to the dictionary?

from .still import Still
from .basic import Basic

# The key is the name used in the command line: --blue basic
STRATEGIES = {
    "still": Still,
    "basic": Basic,
}
