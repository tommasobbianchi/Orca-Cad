"""Delete a picked face of a chamfered box and heal."""
VERBS = ["delete_face"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.call("extrude", sketch=0, distance=10)
    app.call("chamfer", distance=3, where={"extreme": "max_z", "kind": "line", "parallel": "x"})


def apply(app):
    app.view("top")
    app.verb("delete_face")
    app.click_world(5, 18.5, 8.5)
    app.confirm(add_delete_face=1)
