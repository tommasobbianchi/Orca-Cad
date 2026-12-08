"""Shared by the view cases: two separate boxes, and which of them can be picked on screen.
They sit one above the other in the top view: the side panel covers the left of the canvas."""
SPOTS = (-20, 20)   # y of each box centre


def fixture(app):
    for n, y in enumerate(SPOTS):
        app.sketch({"rect": [-10, y - 10, 10, y + 10]})
        app.call("extrude", sketch=2 * n, distance=10, mode="new")
    app.view("top")


def nothing(app):
    app.click_world(25, 0, 0)   # empty bed beside the boxes: drop the selection


def pick(app, y):
    """Click the top face of the box at y from a clean selection: the offer's selection kind (0 = nothing there)."""
    nothing(app)
    app.click_world(3, y + 3, 10)
    return app.call("ui.inspect")["selection_kind"]


def pick_body(app, y):
    """A second click on the same face takes the whole body, which is where the body tools are offered."""
    pick(app, y)
    app.click_world(3, y + 3, 10)


def shows(app):
    seen = [pick(app, y) != 0 for y in SPOTS]
    nothing(app)
    return seen
