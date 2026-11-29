"""Project the sketch onto a plane (Use)."""
VERBS = ["project"]
SUPPRESS_LAST = True


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})


def apply(app):
    app.view("iso")
    app.verb("project")
    app.confirm()
    app.verb("extrude")   # the projected sketch must carry the edit through
    app.confirm()
