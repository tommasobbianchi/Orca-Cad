"""Isolate the picked body: every other body leaves the screen."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _two_bodies import SPOTS, fixture, pick_body, shows   # noqa: E402,F401

VERBS = ["isolate_body"]
VIEW = True


def apply(app):
    pick_body(app, SPOTS[1])
    app.verb("isolate_body")


def check(before, after):
    return None if (before, after) == ([True, True], [False, True]) else "pickable %s -> %s" % (before, after)
