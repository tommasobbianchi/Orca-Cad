"""bool_intersect of two overlapping bodies."""
VERBS = ["bool_intersect"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.verb("extrude")
    app.confirm()
    app.sketch({"rect": [-100, -10, 100, 10]})
    app.call("extrude", sketch=2, distance=10, mode="new")   # a second body (sketch 0, extrude 1, sketch 2)


def apply(app):
    app.verb("bool_intersect")
    app.confirm()
