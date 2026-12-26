"""The four bad-link scenarios, flown by real autopilot code in simulation."""
import pytest

from badlink.report import why
from badlink.rules import SCENARIOS


@pytest.mark.parametrize("key", [s.key for s in SCENARIOS])
def test_drone_reacts_safely(flights, key):
    result = flights[key]
    if result.error:
        pytest.fail(f"The test could not finish:\n{result.error}", pytrace=False)
    failed = [f"{c.name}: {c.measured} (limit: {c.limit})" for c in result.checks if not c.ok]
    if failed:
        pytest.fail("\n".join([why(result), *failed]), pytrace=False)
