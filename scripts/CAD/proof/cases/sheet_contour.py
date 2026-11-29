"""Contour flange from an open chain."""
VERBS = ["sheet_contour"]


def fixture(app, w):
    app.sketch({"entities": [{"type": "line", "p0": [-w / 2, 0], "p1": [w / 2, 0]}, {"type": "line", "p0": [w / 2, 0], "p1": [w / 2, 20]}]}, plane="XZ")


def apply(app):
    app.view("iso")
    app.verb("sheet_contour")
    app.confirm()
