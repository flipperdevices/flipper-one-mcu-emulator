"""The scenario runner shared by the PD and Type-C CTS tests.

A CTS test class runs each of its scenarios once (the first test that needs
it) and keeps its failures (pd.Failure) by name. Per scenario it has
test_<scenario>, which passes but for the scenario's known gaps (gaps.py),
and per known gap test_gap_<scenario>_<check>, which fails as expected until
the firmware is fixed (then it succeeds unexpectedly: drop the scenario from
GAPS). build() adds them, from the class's SCENARIOS and GAPS.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import gaps  # noqa: E402
from f1emu import pd  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")
FULL = os.environ.get("F1EMU_CTS") == "full"


class Scenario:
    """One scenario: its name, what runs it (fn(case) or the name of a
    method of the case), whether it is of the full set only, and the extra
    the class keeps with it (`role`, `revs` for PD)."""

    def __init__(self, name, run, full=False, **more):
        self.name = name
        self.run = run
        self.full = full
        self.__dict__.update(more)


class ScenarioCase(unittest.TestCase):
    """SCENARIOS: name -> Scenario. GAPS: see gaps.py; TAG: the class's test
    condition, a suffix of the GAPS keys that are its own ("@rev2").
    GAP_PREFIXES: (prefix, replacement) cut from a check in a test_gap_
    name. A subclass sets up `results` ({}) with its emulator and runs a
    scenario in run_scenario."""

    SCENARIOS = {}
    GAPS = {}
    TAG = ""
    GAP_PREFIXES = ()

    def scenario(self, name):
        """The failures of scenario `name`, run once per class."""
        sc = self.SCENARIOS.get(name)
        if sc is None:
            raise unittest.SkipTest(f"{name} is not run here")
        if sc.full and not FULL:
            raise unittest.SkipTest("full set only (F1EMU_CTS=full)")
        if name not in self.results:
            self.results[name] = self.run_scenario(sc)
        return self.results[name]

    def run_scenario(self, sc):
        return sc.run(self) if callable(sc.run) else getattr(self, sc.run)()

    def verify(self, name):
        """Scenario `name` passes but for its own known gaps, each naming
        the check and, where one check covers different faults, the cause."""
        known = gaps.checks(self.GAPS, name, self.TAG)
        bad = [f for f in self.scenario(name) if not pd.allowed(f, known)]
        self.assertFalse(bad, "\n".join(map(repr, bad)))


def _scenario_test(name):
    def test(self):
        self.verify(name)
    return test


def _gap_test(name, check, reason):
    @unittest.expectedFailure
    def test(self):
        hit = [f for f in self.scenario(name) if pd.allows(check, f)]
        self.assertFalse(hit, f"{reason}:\n" + "\n".join(map(repr, hit)))
    return test


def build(cls):
    """Adds test_<scenario> per scenario and test_gap_* per known gap of the
    class's scenarios under its condition: a GAPS key with the class's TAG,
    or, in a class without one, a key without a tag."""
    for name in cls.SCENARIOS:
        setattr(cls, "test_" + gaps.slug(name), _scenario_test(name))
    for key, check, reason in gaps.entries(cls.GAPS):
        if cls.TAG:
            name = key[:-len(cls.TAG)] if key.endswith(cls.TAG) else None
        else:
            name = key
        if name in cls.SCENARIOS:
            short = check
            for prefix, repl in cls.GAP_PREFIXES:
                short = short.replace(prefix, repl)
            setattr(cls, "test_gap_" + gaps.slug(key + "_" + short), _gap_test(name, check, reason))
    return cls
