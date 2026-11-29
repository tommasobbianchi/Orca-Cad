"""Offset a sheet made from the sketch."""
VERBS = ["surf_offset"]


def fixture(app, w):
    app.sketch({"entities": [{"type": "line", "p0": [0, 0], "p1": [w, 0]}]})
    app.verb("surf_extrude")
    app.confirm()


def apply(app):
    app.view("front")
    app.verb("surf_offset")
    app.click_world(5, 0, 5)
    app.confirm()
