"""Flange on an end edge of a base flange."""
VERBS = ["sheet_flange"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.verb("sheet_base")
    app.confirm()


def apply(app):
    app.view("top")
    app.verb("sheet_flange")
    app.click_world(0, 20, 2.5)   # the end edge that keeps its place when the width changes
    app.confirm()
