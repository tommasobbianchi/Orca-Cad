"""Helix curve. Makes no solid: it must undo, reload and leave the model alone."""
VERBS = ["helix"]
EDIT = False
SAME_SHAPE_OK = True


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.call("extrude", sketch=0, distance=10)


def apply(app):
    app.view("iso")
    app.verb("helix")
    app.confirm()
