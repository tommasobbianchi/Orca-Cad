"""bool_subtract with a clearance bound to a variable: the pocket is the tool plus a gap, and follows both."""
VERBS = ["bool_subtract"]


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.verb("extrude")
    app.confirm()
    app.sketch({"rect": [-10, -35, 10, 35]})
    app.call("extrude", sketch=2, distance=10, mode="new")   # the tool: 20 wide, right across the target


def apply(app):
    app.call("set_variable", name="fit", expr="1")
    app.verb("bool_subtract")
    app.confirm(bool_clearance=0.5)   # through the card
    app.call("set_feature_expr", feature=len(app.measure()["features"]) - 1, field="bool_clearance", expr="fit")


def check(app, before, after):
    def volume():
        return app.measure()["bodies"][0][0]

    height = after["bodies"][0][-1] - after["bodies"][0][-4]
    at1 = volume()
    app.call("set_variable", name="fit", expr="3")
    at3 = volume()
    app.call("set_variable", name="fit", expr="1")
    expect = 2 * (3 - 1) * 40 * height   # two walls of the pocket, each moving 2 mm over the 40 mm depth
    if abs((at1 - at3) - expect) > 1:
        return "the variable moved the pocket by %.1f mm3, expected %.1f" % (at1 - at3, expect)
    if abs(volume() - at1) > 0.1:
        return "restoring the variable did not restore the pocket"
    return None
