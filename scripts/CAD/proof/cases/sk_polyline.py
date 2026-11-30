"""A polyline through three clicks.  Each segment opens a length then an angle field: Enter accepts each, a last Enter ends the chain."""

VERBS = ["sk_polyline"]
SKETCH = True


def apply(app):
    app.verb("sk_polyline")
    app.click_world(-30, -15, 0)
    app.click_world(20, -15, 0)
    app.key("Return")           # length
    app.key("Return")           # angle
    app.click_world(10, 20, 0)
    app.key("Return")
    app.key("Return")
    app.key("Return")           # end the open chain
    app.key("Escape")


def check(before, after):
    lines = [e for e in after["entities"] if e["type"] == "line"]
    if len(lines) != 2:
        return "drew %d lines, want 2" % len(lines)
    return None if lines[0]["p1"] == lines[1]["p0"] else "the two segments are not joined"
