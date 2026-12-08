"""Hide the picked body: it leaves the screen, the other one stays."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _two_bodies import SPOTS, fixture, pick_body, shows   # noqa: E402,F401

VERBS = ["hide_body"]
VIEW = True


def apply(app):
    pick_body(app, SPOTS[0])
    app.verb("hide_body")


def check(before, after):
    return None if (before, after) == ([True, True], [False, True]) else "pickable %s -> %s" % (before, after)
