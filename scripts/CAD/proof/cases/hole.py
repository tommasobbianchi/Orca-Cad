"""A hole drilled in the top face of an extruded sketch."""
VERBS = ["hole"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.verb("extrude")
    app.confirm()


def apply(app):
    app.view("top")
    app.click(dx=40, dy=30)   # the top face
    app.verb("hole")
    app.confirm()
