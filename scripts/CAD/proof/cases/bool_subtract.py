"""bool_subtract of two overlapping bodies."""
VERBS = ["bool_subtract"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.verb("extrude")
    app.confirm()
    app.sketch({"rect": [-10, -35, 10, 35]})
    app.call("extrude", sketch=2, distance=10, mode="new")   # a second body (sketch 0, extrude 1, sketch 2)


def apply(app):
    app.verb("bool_subtract")
    app.confirm()
