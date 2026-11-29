"""Move a body; the card's default move."""
VERBS = ["transform"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.call("extrude", sketch=0, distance=10)


def apply(app):
    app.view("iso")
    app.verb("transform")
    app.confirm(xf_dx=25)
