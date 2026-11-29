"""Extrude with the sketch picked from the tree (no click in the view)."""
VERBS = ['extrude']


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})


def apply(app):
    app.verb("extrude")
    app.confirm()
