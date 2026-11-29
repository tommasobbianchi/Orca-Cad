"""A new sheet rule re-makes the flange."""
VERBS = ["sheet_rule"]
SAME_SHAPE_OK = True


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.verb("sheet_base")
    app.confirm()


def apply(app):
    app.verb("sheet_rule")
    app.confirm(sheet_thickness=4)
