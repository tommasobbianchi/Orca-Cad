"""Include the face's edges in a sketch drawn on it: the reference lines must follow the body."""
VERBS = ["sk_include"]
SAME_SHAPE_OK = True   # a sketch adds no solid


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.call("extrude", sketch=0, distance=10)


def apply(app):
    app.view("top")
    top = app.call("query_topology", type="face", where={"normal": "+z"})["faces"][0]["id"]
    app.call("sketch_begin", face=top)
    app.verb("sk_include")
    app.call("sketch_commit")


def observe(app):
    """The end points of every reference line, wherever the sketch is."""
    if len(app.call("inspect_design")["features"]) < 3:
        return []
    app.call("sketch_edit", sketch=2)
    ents = app.call("sketch_describe")["entities"]
    app.call("sketch_cancel")
    return sorted([round(c, 2) for p in sorted([e["p0"], e["p1"]]) for c in p] for e in ents)
