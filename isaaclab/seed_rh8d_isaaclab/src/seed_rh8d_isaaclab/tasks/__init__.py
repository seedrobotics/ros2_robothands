"""Reference tasks. Importing this package registers them with gymnasium
(Isaac Lab's CLI imports it through the isaaclab.tasks entry point)."""
from . import franka_lift  # noqa: F401
from . import hand_reorient  # noqa: F401,E402
