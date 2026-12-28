"""With NO_SKIPS=1 (CI sets it), a skipped test fails the run.

The tests skip, with a hint, when what they read from upstream/ was not fetched. CI fetches all of
it, so a skip there means a fetch or a path went wrong, not that a test had nothing to run against.
"""
import os

import pytest


def pytest_sessionfinish(session, exitstatus):
    if not os.environ.get("NO_SKIPS") or exitstatus != pytest.ExitCode.OK:
        return
    reporter = session.config.pluginmanager.get_plugin("terminalreporter")
    skipped = reporter.stats.get("skipped", []) if reporter else []
    if skipped:
        reporter.write_sep("=", f"NO_SKIPS is set and {len(skipped)} test(s) skipped", red=True)
        session.exitstatus = pytest.ExitCode.TESTS_FAILED
