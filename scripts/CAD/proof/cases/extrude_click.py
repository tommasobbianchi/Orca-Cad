"""Click the profile in the 3D view, then Extrude (the path that copied the lines)."""
VERBS = ['extrude']


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})


def apply(app):
    app.view("top")
    app.click()
    app.key("E", "shift")
    app.confirm()
