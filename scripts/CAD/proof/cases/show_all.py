"""Show all bodies brings back the ones that are hidden."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _two_bodies   # noqa: E402
from _two_bodies import shows   # noqa: E402,F401

VERBS = ["show_all"]
VIEW = True


def fixture(app):
    _two_bodies.fixture(app)
    for body in (0, 1):
        app.call("set_body_visible", body=body, visible=False)


def apply(app):
    app.verb("show_all")


def check(before, after):
    return None if (before, after) == ([False, False], [True, True]) else "pickable %s -> %s" % (before, after)
