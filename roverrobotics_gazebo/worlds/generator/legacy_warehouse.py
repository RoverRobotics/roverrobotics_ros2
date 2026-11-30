"""Writes worlds/warehouse.sdf: the legacy warehouse world, rebuilt from primitives (run by gen_worlds.py).

Developed by Rover Robotics (roverrobotics.com). Apache-2.0, like the roverrobotics_gazebo package.

The earlier warehouse.sdf pulled Gazebo Fuel models at run time, several of them licensed CC BY-NC-ND
or CC BY-NC (OpenRobotics/Warehouse, MovAi shelves and pallet box). This version keeps the layout
(same names and poses for the shelves, pallet box, barriers, chairs, table and people) but builds
everything from SDF primitives, or uses the people vendored in models/ (CC0 / CC BY 4.0). It loads
offline and needs no third-party download.
"""

import math
import os

from paths import OUT_WORLDS
from sdfgen import M, Mesh, Model, point_light, pose_str, surface, textured, world_header

PI = math.pi
X0, X1, Y0, Y1, H = -15.8, 16.2, -24.8, 26.8, 8.0      # inner walls and height of the building
DESC = ('Warehouse: shelving rows, a pallet box, jersey barriers, chairs, a table and people in a\n'
        '  32 x 52 m hall (rebuilt from primitives; no downloaded models).')


def shelf(name, x, y, yaw, length, depth, height, levels):
    """Steel shelving unit: four uprights, shelf decks and boxes on them. Uprights, decks and the boxes
    on the bottom shelf collide; the boxes higher up are visual only."""
    m = Model(name, (x, y, 0, 0, 0, yaw))
    for sx in (-1, 1):
        for sy in (-1, 1):
            m.box((sx * (length / 2 - 0.04), sy * (depth / 2 - 0.04), height / 2), (0.08, 0.08, height),
                  M['rack_blue'])
    for i in range(levels):
        z = 0.15 + i * (height - 0.3) / max(1, levels - 1)
        m.box((0, 0, z), (length, depth, 0.04), M['steel'])
        if i < levels - 1:
            for k in range(int(length // 1.2)):
                bx = -length / 2 + 0.6 + k * 1.2
                h = 0.3 + 0.1 * ((k + i) % 3)
                m.box((bx, 0, z + 0.02 + h / 2), (0.9, depth - 0.15, h), M['cardboard'], collide=(i == 0))
    return m


def barrier(name, x, y, yaw):
    """Concrete jersey barrier, 4 m long, 0.81 m high (base 0.6 m, top 0.15 m)."""
    m = Model(name, (x, y, 0, 0, 0, yaw))
    m.box((0, 0, 0.15), (4.0, 0.6, 0.3), M['concrete'])
    m.box((0, 0, 0.555), (4.0, 0.15, 0.51), M['concrete'])
    for s in (1, -1):
        m.box((0, s * 0.15, 0.42), (4.0, 0.2, 0.25), M['concrete'], rpy=(s * 0.5, 0, 0), collide=False)
    return m


def chair(name, x, y, yaw):
    m = Model(name, (x, y, 0, 0, 0, yaw))
    m.box((0, 0, 0.225), (0.45, 0.45, 0.45), M['wood_furn'])
    m.box((-0.21, 0, 0.67), (0.04, 0.45, 0.45), M['wood_furn'])
    return m


def table(name, x, y, yaw):
    m = Model(name, (x, y, 0, 0, 0, yaw))
    m.box((0, 0, 0.73), (1.5, 0.8, 0.04), M['wood_light'])
    for sx in (-0.7, 0.7):
        for sy in (-0.35, 0.35):
            m.box((sx, sy, 0.355), (0.05, 0.05, 0.71), M['steel'])
    return m


def build():
    out = [world_header('warehouse', desc=DESC)]
    lights = [point_light('warehouse_light_%d' % i, (lx, ly, H - 0.5), 18.0, 0.9)
              for i, (lx, ly) in enumerate(((-8, -16), (8, -16), (-8, 0), (8, 0), (-8, 16), (8, 16)))]
    out += lights
    g = Model('ground_plane')
    g.items.append('<collision name="plane"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane>'
                   '</geometry>%s</collision>' % surface(1.0))
    g.items.append('<visual name="grass"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane>'
                   '</geometry>%s</visual>' % M['grass_dark'])
    out.append(g.xml())
    b = Model('warehouse')
    t = 0.3
    floor = Mesh()
    floor.quad(((X0 + X1) / 2, (Y0 + Y1) / 2, 0.003), (1, 0, 0), (0, 1, 0), X1 - X0, Y1 - Y0,
               ((X1 - X0) / 4.0, (Y1 - Y0) / 4.0))
    b.mesh(floor.write('legacy_warehouse_floor'), textured('concrete_polished.png', 0.6), shadows=False, name='floor')
    b.box(((X0 + X1) / 2, Y0 - t / 2, H / 2), (X1 - X0 + 2 * t, t, H), M['wall_whs'])
    b.box(((X0 + X1) / 2, Y1 + t / 2, H / 2), (X1 - X0 + 2 * t, t, H), M['wall_whs'])
    b.box((X0 - t / 2, (Y0 + Y1) / 2, H / 2), (t, Y1 - Y0, H), M['wall_whs'])
    b.box((X1 + t / 2, (Y0 + Y1) / 2, H / 2), (t, Y1 - Y0, H), M['wall_whs'])
    b.box(((X0 + X1) / 2, (Y0 + Y1) / 2, H + 0.1), (X1 - X0 + 2 * t, Y1 - Y0 + 2 * t, 0.2), M['wall_whs'])
    for x in (-8.0, 0.0, 8.0):        # columns
        for y in (-12.0, 12.0):
            b.box((x, y, H / 2), (0.4, 0.4, H), M['concrete_dark'])
    out.append(b.xml())
    models = []
    pb = Model('pallet_box_0', (-4, 12, 0, 0, 0, 0))
    pb.box((0, 0, 0.072), (1.2, 1.0, 0.144), M['pallet'])
    pb.box((0, 0, 0.144 + 0.5), (1.1, 0.9, 1.0), M['cardboard'])
    models.append(pb)
    for name, x, y, yaw in (('shelf_big_0', -8.5, -13, 0), ('shelf_big_1', 6.5, -13, 0), ('shelf_big_2', -1.5, -13, 0),
                            ('shelf_big_3', 3.5, 9.5, 1.57), ('shelf_big_4', -1.3, 18.5, 1.57)):
        models.append(shelf(name, x, y, yaw, 4.8, 1.1, 2.8, 4))
    for name, x, y, yaw in (('shelf_3', 13.5, 4.5, 0), ('shelf_4', 10, 4.5, 0), ('shelf_5', 13.5, -21, 0),
                            ('shelf_6', 13.5, -15, 0), ('shelf_7', 0.4, -2, 0), ('shelf_0', -10, 21.5, 1.57),
                            ('shelf_1', -7, 23.6, 1.57), ('shelf_2', -4, 21.5, 1.57)):
        models.append(shelf(name, x, y, yaw, 2.0, 0.6, 2.0, 4))
    for name, x, y, yaw in (('barrier_0', -10.4, 14.75, 1.57), ('barrier_1', -10.4, 10.5, 1.57),
                            ('barrier_2', -10.4, 6.5, 1.57), ('barrier_3', -12.85, 4.85, 0)):
        models.append(barrier(name, x, y, yaw))
    for name, x, y, yaw in (('chair_0', 14.3, -5.5, 3), ('chair_1', 14.3, -4, -3), ('fchair_0', -11.5, 6.4, -1.8),
                            ('fchair1', -14, 6.5, 1.9)):
        models.append(chair(name, x, y, yaw))
    models.append(table('table0', -12.7, 6.5, 0))
    out += [m.xml() for m in models]
    # people: vendored models (CC BY 4.0, see ATTRIBUTION.md), standing where the Fuel people stood
    for name, (x, y, yaw) in (('person_0', (14.65, -10, -1.57)), ('person_1', (1, -1, 1.57)),
                              ('person_2', (-12, 15, 0))):
        out.append('<include><uri>model://FemaleVisitor</uri><name>%s</name><pose>%s</pose></include>\n'
                   % (name, pose_str((x, y, 0, 0, 0, yaw))))
    out.append('</world>\n</sdf>\n')
    os.makedirs(OUT_WORLDS, exist_ok=True)
    path = os.path.join(OUT_WORLDS, 'warehouse.sdf')
    with open(path, 'w') as fh:
        fh.write(''.join(out))
    return path


if __name__ == '__main__':
    print(build())
