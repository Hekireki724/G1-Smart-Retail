"""Headless clearance tests for the rendered outdoor OBJ batches, in metres.

The build also verifies the original collision and lidar trees. Here we check the
other direction: even camera-only geometry must not intrude into traversable space.
"""
from pathlib import Path

import numpy as np


def _read(mesh):
    vertices, faces = [], []
    with mesh.open(encoding="ascii") as stream:
        for line in stream:
            if line.startswith("v "):
                vertices.append([float(v) for v in line.split()[1:]])
            elif line.startswith("f "):
                faces.append([int(v.split("/")[0])-1 for v in line.split()[1:]])
    points = np.asarray(vertices)
    ids = np.asarray(faces)
    if (not len(faces) or ids.shape[1] != 3 or ids.min() < 0 or ids.max() >= len(points)
            or points.shape[1] != 3 or not np.isfinite(points).all()):
        raise ValueError(f"Invalid street mesh {mesh.name}")
    return points[ids]


def _box(collider):
    pose = np.fromstring(collider.findtext("pose"), sep=" ")
    size = np.fromstring(collider.findtext("geometry/box/size"), sep=" ")
    if pose.shape != (6,) or size.shape != (3,) or pose[3:].any():
        raise ValueError("Expected unrotated street collider " + collider.get("name"))
    return pose[:3], size


def _first_surface(triangles, names, x, side, z):
    """Cast a street-to-door ray in ±y, with barycentrics in the x-z plane."""
    origin = triangles[:, 0]
    a = triangles[:, 1]-origin
    b = triangles[:, 2]-origin
    dx, dz = x-origin[:, 0], z-origin[:, 2]
    det = a[:, 0]*b[:, 2]-a[:, 2]*b[:, 0]
    # A front-facing triangle has its normal pointing back into the street.
    forward = det*side > 1e-9
    denom = np.where(forward, det, 1.)
    u = (dx*b[:, 2]-dz*b[:, 0])/denom
    v = (dz*a[:, 0]-dx*a[:, 2])/denom
    depth = (origin[:, 1]+u*a[:, 1]+v*b[:, 1])*side
    hit = forward & (u >= 0) & (v >= 0) & (u+v <= 1.) & (depth > 0)
    if not np.any(hit):
        raise ValueError(f"No rendered door at x={x}")
    idx = np.argmin(np.where(hit, depth, np.inf))
    return names[idx], float(depth[idx])


def check(root, folder):
    link = root.find(".//link[@name='fixtures']")
    batches = {}
    for v in link.findall("visual"):
        name = v.get("name")
        if not name.startswith("market_"):
            continue
        if (int(v.findtext("visibility_flags")) != 4 or v.find("pose") is not None
                or v.find("geometry/mesh/scale") is not None):
            raise ValueError(f"Unexpected visibility, local transform or scale on {name}")
        path = Path(v.findtext("geometry/mesh/uri"))
        if path.resolve().parent != Path(folder).resolve():
            raise ValueError(f"Unresolved street asset {path.name}")
        batches[name] = _read(path)
    triangles = np.concatenate(list(batches.values()))
    names = np.repeat(list(batches), [len(items) for items in batches.values()])
    low, high = triangles.min(axis=1), triangles.max(axis=1)

    def intersects(a, b):
        return (low < b).all(axis=1) & (high > a).all(axis=1)

    def clear(zone, a, b):
        hits = intersects(a, b)
        if hits.any():
            raise ValueError(f"Street decor intrudes on {zone}: {np.unique(names[hits])}")

    # All road and sidewalk markings are painted on one plane at z=.009.
    clear("traffic and sidewalks", (-26, -6.5, .015), (26, 6.5, 2.05))
    clear("pedestrian crossing", (-1.15, -8, .015), (1.15, 8, 2.05))
    clear("market portal", (16.95, 5.35, .015), (19.05, 7.45, 2.05))

    physical = {c.get("name").split("__")[0]: _box(c) for c in link.findall("collision")}
    doors = {}
    projection = intersects((-26, -18, .015), (26, 18, 2.05))
    lower, upper = low[projection, :2], high[projection, :2]
    supported = np.zeros(len(lower), dtype=bool)
    # Maximum projection beyond the footprint, including sills and frame trim.
    # This stays well inside the existing 300 mm navigation clearance.
    trim = .10
    for key, (centre, size) in physical.items():
        extent = .5*size[:2]+trim
        supported |= ((lower >= centre[:2]-extent) & (upper <= centre[:2]+extent)).all(axis=1)
    if not supported.all():
        offenders = names[projection][~supported]
        raise ValueError(f"No collider near low street geometry {np.unique(offenders)}")

    shelves = 0
    for side in (-1, 1):
        for i in range(4):
            key = f"house_{side}_{i}"
            centre, size = physical[key]
            store = (side, i) == (1, 3)
            door_x = centre[0]+(.52 if store else 2.01)
            wall_y = centre[1]*side-size[1]/2
            expected = "market_fenestration" if store else "market_townhouses"
            surface, depth = _first_surface(triangles, names, door_x, side, 1.12)
            if surface != expected or not -.01 <= depth-wall_y <= .20:
                raise ValueError(f"{key} entrance is missing or obscured by {surface}")
            doors[key] = round(float(depth-wall_y), 4)
            if store:
                continue
            top, dims = physical[f"parcel_{key}_top"]
            if not (np.allclose(top, (centre[0]+1.25, 7.62*side, .835)) and
                    np.allclose(dims, (.58, .32, .05))):
                raise ValueError(f"Misaligned receiving table at {key}")
            # Includes both payload bays, the whole support top and the reach from
            # the G1's stance. The tiny address plaque lies below this volume.
            a, b = sorted((6.815*side, 7.835*side))
            clear(key+" parcel approach", (top[0]-.64, a, .80), (top[0]+.64, b, 1.80))
            shelves += 1
    return dict(new_triangles=len(triangles), projection_checked=int(projection.sum()),
                projection_tolerance_m=trim, unsupported_triangles=0,
                road_and_sidewalk_clear_height_m=2.05, crosswalk_clear=True,
                market_portal_clear=True, entrance_recess_m=doors,
                parcel_workspaces_clear=shelves)
