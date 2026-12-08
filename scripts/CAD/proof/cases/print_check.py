"""Print check turns on and lists its notes."""
VERBS = ['print_check']
VIEW = True


def fixture(app):
    if app.call("ui.inspect")["print_check_on"]:
        app.verb("print_check")
    app.sketch({"rect": [-60, -15, 60, 15]})
    app.call("extrude", sketch=0, distance=20, boolean="new")


def shows(app):
    d = app.call("ui.inspect")
    return d["print_check_on"], sorted(n["kind"] for n in d["print_notes"])


def apply(app):
    app.verb("print_check")


def check(before, after):
    return None if after[0] and after[1] else "check on %s, notes %s" % after
