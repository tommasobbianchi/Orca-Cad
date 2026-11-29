"""Thread feature beside a body."""
VERBS = ["thread"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.call("extrude", sketch=0, distance=10)


def apply(app):
    app.view("iso")
    app.verb("thread")
    app.confirm()
