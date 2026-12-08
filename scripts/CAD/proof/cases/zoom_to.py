"""Zoom to selection frames the picked body, beside the sidebar."""
VERBS = ['zoom_to']
VIEW = True


def fixture(app):
    for rect, h in (([-150, -100, 0, 100], 5), ([100, -5, 110, 5], 5)):
        s = app.sketch({"rect": rect})
        app.call("extrude", sketch=s, distance=h, boolean="new")
    app.view("top")


def shows(app):
    o = app.call("describe_scene")["modeling_origin"]
    return [round(app.call("ui.worldToScreen", point=[o[0] + x, o[1], o[2] + 5])["x"]) for x in (100, 110)]


def apply(app):
    app.click_world(106, 2, 5)
    app.verb("zoom_to")


def check(before, after):
    return None if after[1] - after[0] > 3 * (before[1] - before[0]) and after[0] > 440 else "%s -> %s" % (before, after)
