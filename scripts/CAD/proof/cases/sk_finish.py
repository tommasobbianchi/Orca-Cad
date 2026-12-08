"""Finish sketch keeps the drawn sketch as a feature and leaves sketch mode; an extrude of it shows what was kept."""
VERBS = ["sk_finish"]
SUPPRESS_LAST = True   # a sketch alone has no solid


def fixture(app, w):
    app.call("sketch_begin", plane="XY")
    app.call("sketch_add", rect=[-w / 2, -20, w / 2, 20])


def apply(app):
    app.verb("sk_finish")
    if app.call("ui.inspect")["sketch_open"]:
        raise RuntimeError("still in sketch mode")
    if app.measure()["features"] != ["Sketch"]:
        raise RuntimeError("the sketch was not kept: %s" % app.measure()["features"])
    app.call("extrude", sketch=0, distance=10)
