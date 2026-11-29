"""Draft on an extruded sketch, card defaults."""
VERBS = ['draft']


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.verb("extrude")
    app.confirm()


def apply(app):
    app.view("front")
    app.verb("draft")
    app.click_world(0, -20, 5)   # the front side face
    app.confirm()
