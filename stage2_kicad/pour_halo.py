"""Keepout geometry for a trunk pour: the pour plus a halo, with doors for the pour's own branch pads (shapely only, units mm, KiCad y-down is fine).

Why (12-06): Freerouting treats a DSN (plane ...) as a conduction area, not as an obstacle, and the keepout written for it (stage2c_dsn.py) is pulled 0.8 mm
INSIDE the pour so that branch tracks of the pour's own net still reach the plane. A foreign track may then run 0.2 mm from that keepout = 1.0 mm from the pour
edge, while the KiCad zone filler (project rules, .kicad_dru) keeps 3 mm (mains) / 2.5 mm (bus) from foreign copper and cuts a bay into the pour for every track
or via closer than that. This module builds the obstacle that keeps foreign copper out of that halo in the router, without a clearance class:

    keepout = (pour grown by HALO) - doors

    HALO = rule clearance - default clearance of the router (0.2 mm): the router keeps the default clearance from the keepout edge, so foreign copper ends
           at HALO + 0.2 = rule clearance from the pour edge
    doors  = for every pad of the pour's own net outside the pour (a bleeder, snubber or divider branch): the pad itself and a corridor from the pad into the
             pour (0.8 mm inside the edge), so that the branch can still be routed to the plane
             + for every pad of another net inside the halo: the pad and a corridor to the outside, so that it can still be routed out

The pour polygon itself stays blocked (as before). Everything is geometry; no clearance class is needed in the DSN."""
from shapely.geometry import LineString, Point
from shapely.ops import nearest_points, unary_union


def halo_keepout(pour, halo_mm, inset_mm, own_pads, foreign_pads, board_area=None, corridor_half_mm=0.8, own_reach_mm=25.0):
    """pour: shapely Polygon; own_pads / foreign_pads: lists of shapely polygons on the pour's layer.
    returns (keepout geometry, report dict)."""
    zone = pour.buffer(halo_mm, quad_segs=4)
    if board_area is not None:
        zone = zone.intersection(board_area)
    doors, own_doors, foreign_doors, trapped_inside = [], 0, 0, 0
    for pad in own_pads:
        distance = pad.distance(pour)
        if distance <= 0.0 or distance > own_reach_mm:
            continue   # touching or overlapping the pour: connected through the plane already
        start, end = nearest_points(pad, pour)
        direction = (end.x - start.x, end.y - start.y)
        length = max((direction[0] ** 2 + direction[1] ** 2) ** 0.5, 1e-9)
        reach = inset_mm + 0.4   # past the pour edge, so that a track ends on the plane
        target = (end.x + direction[0] / length * reach, end.y + direction[1] / length * reach)
        centre = pad.centroid
        doors.append(pad.buffer(0.3))
        doors.append(LineString([(centre.x, centre.y), target]).buffer(corridor_half_mm, cap_style=2))
        own_doors += 1
    for pad in foreign_pads:
        if not pad.intersects(zone):
            continue
        if pad.intersects(pour):
            trapped_inside += 1   # a pad of another net inside the pour itself: nothing to open (trunk router should not do that)
            continue
        centre = pad.centroid
        exit_point = nearest_points(Point(centre.x, centre.y), zone.exterior if zone.geom_type == 'Polygon' else zone.boundary)[1]
        doors.append(pad.buffer(0.4))
        doors.append(LineString([(centre.x, centre.y), (exit_point.x, exit_point.y)]).buffer(0.6, cap_style=2))
        foreign_doors += 1
    keepout = zone.difference(unary_union(doors)) if doors else zone
    return keepout, {'own_doors': own_doors, 'foreign_doors': foreign_doors, 'pads_inside_pour': trapped_inside, 'halo_mm': halo_mm}
