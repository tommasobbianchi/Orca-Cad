"""Thicken the picked top face."""
VERBS = ["thicken"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.call("extrude", sketch=0, distance=10)


def apply(app):
    app.view("top")
    app.verb("thicken")
    app.click_world(5, 3, 10)
    app.confirm()
