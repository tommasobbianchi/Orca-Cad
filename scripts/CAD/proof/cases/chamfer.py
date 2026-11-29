"""Chamfer an edge picked on the solid; it must survive a sketch edit."""
VERBS = ['chamfer']


def fixture(app, w):
    app.sketch({"rect": [-w / 2, -20, w / 2, 20]})
    app.verb("extrude")
    app.confirm()


def apply(app):
    edges = app.call("query_topology")["edges"]
    app.call("chamfer", edge=max(edges, key=lambda e: (e["p0"][2] + e["p1"][2], e["length"]))["id"])
