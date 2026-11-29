"""Extrude the sketch into a surface."""
VERBS = ['surf_extrude']


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})


def apply(app):
    app.verb("surf_extrude")
    app.confirm()
