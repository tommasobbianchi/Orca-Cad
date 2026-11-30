"""A tie rod sealed into a bar, entered from the end face clicked in the viewport."""
VERBS = ["tie_rod"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -15, w / 2, 15]})
    app.call("extrude", sketch=0, distance=25)


def apply(app):
    app.view("right")
    app.click()   # the end face
    app.verb("tie_rod")
    app.confirm()
