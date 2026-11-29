"""Every test starts from the simulation's own module-wide settings.

run.use_base() sets the base's limits as module-wide values in world.py and navigation.py (MAX_ACCEL,
HEADING_DEADBAND, CLOSE_PLAN, ...). A test that picks the real base left them set for the tests after it:
test_speed_and_pace's turn test failed whenever it ran after one of those (pytest -n 4 showed it), and
passed in the usual order only because a test in between happened to set them back. So each test gets
back the values from import time, also for any setting added later.
"""
import pytest

from hmc import navigation, world

MODULES = (world, navigation)


def _settings():
    return [(module, name, value) for module in MODULES for name, value in vars(module).items()
            if name.isupper() and isinstance(value, (bool, int, float, str, type(None)))]


@pytest.fixture(autouse=True)
def module_wide_settings_as_imported():
    saved = _settings()
    yield
    for module, name, value in saved:
        setattr(module, name, value)
