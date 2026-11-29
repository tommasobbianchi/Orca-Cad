"""Base flange from the sketch."""
VERBS = ["sheet_base"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})


def apply(app):
    app.view("iso")
    app.verb("sheet_base")
    app.confirm()
