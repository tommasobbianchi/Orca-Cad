"""Mirror on an extruded sketch, card defaults."""
VERBS = ['mirror']


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.verb("extrude")
    app.confirm()


def apply(app):
    app.verb("mirror")
    app.confirm()
