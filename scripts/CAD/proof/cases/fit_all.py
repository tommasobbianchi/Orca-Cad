"""Fit view frames every body, including one that was outside the screen."""
VERBS = ["fit_all"]
VIEW = True
FAR = 400


def fixture(app):
    app.sketch({"rect": [-10, -10, 10, 10]})
    app.call("extrude", sketch=0, distance=10)
    app.view("top")   # framed on the first box only
    app.sketch({"rect": [FAR - 10, -10, FAR + 10, 10]})
    app.call("extrude", sketch=2, distance=10, mode="new")


def shows(app):
    """Which box centres fall inside the canvas."""
    o = app.call("describe_scene")["modeling_origin"]
    c = app.call("ui.inspect")["canvas"]
    out = []
    for x in (0, FAR):
        p = app.call("ui.worldToScreen", point=[o[0] + x, o[1], o[2] + 10])
        out.append(0 <= p["x"] <= c["width"] and 0 <= p["y"] <= c["height"])
    return out


def apply(app):
    app.verb("fit_all")


def check(before, after):
    return None if (before, after) == ([True, False], [True, True]) else "on screen %s -> %s" % (before, after)
