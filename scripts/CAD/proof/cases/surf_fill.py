"""Fill the sketch outline with a face."""
VERBS = ["surf_fill"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})


def apply(app):
    app.view("iso")
    app.verb("surf_fill")
    app.confirm()
