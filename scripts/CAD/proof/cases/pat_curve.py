"""Copies of a body along a sketched line."""
VERBS = ['pat_curve']


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.call("extrude", sketch=0, distance=10, boolean="new")
    app.sketch({"entities": [{"type": "line", "p0": [0, 0], "p1": [0, 200]}]})


def apply(app):
    app.call("pattern_on_curve", body=0, sketch=2, entity=0, count=3)
