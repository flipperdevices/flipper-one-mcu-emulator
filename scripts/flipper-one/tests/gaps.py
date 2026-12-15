"""Known gaps of the firmware, shared by the PD and Type-C CTS tests.

A test's GAPS maps (scenario, check) to what the firmware does instead. The
scenario is one name or a tuple of the names that show that same fault; the
check may name a cause after ":" (pd.allows). A scenario name with a tag
("ALL.4/src@rev2") is a gap of that test condition only.
"""


def entries(gaps):
    """GAPS flat: (scenario, check, reason), one per scenario."""
    for (keys, check), reason in gaps.items():
        for key in (keys,) if isinstance(keys, str) else keys:
            yield key, check, reason


def checks(gaps, name, tag=""):
    """The known gaps of scenario `name` under the condition `tag`: entries
    keyed with it (every condition) or with it and the tag."""
    return [check for key, check, _ in entries(gaps) if key == name or (tag and key == name + tag)]


def slug(text):
    return "".join(c if c.isalnum() else "_" for c in text).lower()
