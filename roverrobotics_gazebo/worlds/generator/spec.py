"""Numbers shared by the world geometry (gen_worlds.py) and the sign textures (gen_assets.py), so the
signs, zones.yaml and the geometry cannot disagree.

Developed by Rover Robotics (roverrobotics.com). Apache-2.0, like the roverrobotics_gazebo package.
"""

# rubble lane: RUBBLE_N box chunks, footprint sides RUBBLE_SIZE, box height RUBBLE_BOX_H, centre at
# RUBBLE_SINK x height, so each chunk stands (0.5 + RUBBLE_SINK) x its height proud (tilts up to 0.3 rad)
RUBBLE_N = 70
RUBBLE_SIZE = (0.06, 0.22)
RUBBLE_BOX_H = (0.05, 0.15)
RUBBLE_SINK = 0.3
# gravel lane: spheres of radius GRAVEL_R, centre GRAVEL_SINK x r below the floor
GRAVEL_R = (0.025, 0.05)
GRAVEL_SINK = 0.4
# high-friction lane (rubber mat; concrete 1.2, grass 1.0)
GRIP_MU = 2.0
# wet lane
WET_MU = 0.35
WET_RAMP_DEG = 15


def _cm(v):
    return ('%.1f' % (v * 100)).rstrip('0').rstrip('.')


def rubble_proud():
    k = 0.5 + RUBBLE_SINK
    return RUBBLE_BOX_H[0] * k, RUBBLE_BOX_H[1] * k


def rubble_text():
    lo, hi = rubble_proud()
    return '%d static concrete chunks %s-%s cm across, %s-%s cm high' % (
        RUBBLE_N, _cm(RUBBLE_SIZE[0]), _cm(RUBBLE_SIZE[1]), _cm(lo), _cm(hi))


def gravel_proud():
    k = 1.0 - GRAVEL_SINK
    return GRAVEL_R[0] * k, GRAVEL_R[1] * k


def gravel_text():
    lo, hi = gravel_proud()
    return 'Half-buried spheres, %s-%s cm proud' % (_cm(lo), _cm(hi))


def sign_texts():
    """Sub-lines of the course signs that carry measured numbers."""
    lo, hi = rubble_proud()
    glo, ghi = gravel_proud()
    return {
        'rubble': 'chunks %s-%s cm high' % (_cm(lo), _cm(hi)),
        'gravel': 'bumps %s-%s cm' % (_cm(glo), _cm(ghi)),
        'wet': 'mu %.2f, %d deg ramp' % (WET_MU, WET_RAMP_DEG),
    }


# ----------------------------------------------------------------------------- farm (pg_farm)
# rows run north (+y) from the south headland; numbers used by the geometry, the signs and zones.yaml
FARM_ROW_Y0 = 31.0             # south end of the crop rows and corn rows
FARM_ROW_LEN = 18.0
LETTUCE_ROWS = 6
LETTUCE_PITCH = 1.0            # ridge centre to ridge centre
RIDGE_W, RIDGE_H = 0.35, 0.12  # raised soil ridge (furrow clear width = pitch - ridge width)
CORN_ROWS = 3
CORN_PITCH = 0.9               # stalk line to stalk line
CORN_H = (1.5, 2.0)
TREE_ROWS = 3
TREE_ROW_PITCH = 4.5
TREE_PITCH = 3.5
TREES_PER_ROW = 6
APPLE_R, APPLE_MASS = 0.04, 0.18
APPLE_Z = (0.65, 1.75)         # pickable apples hang at these heights (centre)
BED_N = 3
BED_PITCH = 2.0
BED_W, BED_H, BED_LEN = 0.8, 0.35, 12.0
STRAW_MASS = 0.02
GRAPE_MASS = 0.12


def furrow_w():
    return LETTUCE_PITCH - RIDGE_W


def farm_sign_texts():
    return {
        'crop_rows': 'ridges %g m apart, furrow %g m' % (LETTUCE_PITCH, round(furrow_w(), 2)),
        'corn_rows': 'rows %g m apart, %g-%g m tall' % (CORN_PITCH, CORN_H[0], CORN_H[1]),
        'orchard': 'rows %g m, apples %g-%g m' % (TREE_ROW_PITCH, APPLE_Z[0] - 0.05, APPLE_Z[1] + 0.05),
        'strawberries': 'raised beds %g m high' % BED_H,
    }


# ----------------------------------------------------------------------------- city (rover_sidewalk)
# Pedestrian + vehicle signals at crosswalks A and B, one fixed-time cycle driven by sim time
# (scripts/city_traffic.py reads these numbers from worlds/city_traffic.yaml, written by the generator).
SIGNAL_CYCLE = 40.0            # s
PED_WALK = 14.0                # pedestrian green [0, PED_WALK) of the cycle, red otherwise
VEH_GREEN = (16.0, 35.0)       # vehicle green; 2 s all-red after the walk ends
VEH_AMBER = 3.0                # vehicle amber after green, then red (2 s all-red before the next walk)
CROSSING_OFFSET = {'a': 0.0, 'b': 20.0}   # cycle start of each crossing (sim time mod SIGNAL_CYCLE)
# scripted traffic: two lanes, vehicles drive the length of the road and re-enter at the far end
LANE_Y = 1.8                   # lane centre |y| (travel lanes are 0..3 m; island edge 0.6, parked cars from 3.1)
ROAD_END = 58.0                # vehicles enter / leave the road here (the asphalt runs to +-59.5)
CAR_SPEED = 5.0                # m/s cruise
CAR_ACCEL, CAR_DECEL = 1.5, 3.0
# porches on the south houses: (door x, kind, porch floor height above the footpath)
PORCHES = [(27.25, 'ramp', 0.15), (35.0, 'step', 0.10), (41.5, 'stairs', 0.51)]
PORCH_RAMP = 12.0              # 1:12
STAIR_RISE, STAIR_RUN = 0.17, 0.28


def signal_state(t, crossing):
    """(pedestrian, vehicle) state of a crossing at sim time t: ('green'|'red', 'green'|'amber'|'red')."""
    ph = (t - CROSSING_OFFSET[crossing]) % SIGNAL_CYCLE
    ped = 'green' if ph < PED_WALK else 'red'
    if VEH_GREEN[0] <= ph < VEH_GREEN[1]:
        veh = 'green'
    elif VEH_GREEN[1] <= ph < VEH_GREEN[1] + VEH_AMBER:
        veh = 'amber'
    else:
        veh = 'red'
    return ped, veh
