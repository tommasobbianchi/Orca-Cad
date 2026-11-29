"""Cut on an extruded sketch, card defaults."""
VERBS = ['cut']


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]}, plane="XZ")   # the body straddles the card's default plane
    app.verb("extrude")
    app.confirm()


def apply(app):
    app.verb("cut")
    app.confirm()
