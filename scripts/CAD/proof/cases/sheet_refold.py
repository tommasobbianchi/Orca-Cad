"""Refold an unfolded sheet."""
VERBS = ["sheet_refold"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.verb("sheet_base")
    app.confirm()
    app.view("top")
    app.verb("sheet_flange")
    app.click_world(0, 20, 2.5)   # the end edge that keeps its place when the width changes
    app.confirm()
    app.verb("sheet_unfold")
    app.confirm()


def apply(app):
    app.verb("sheet_refold")
    app.confirm()
