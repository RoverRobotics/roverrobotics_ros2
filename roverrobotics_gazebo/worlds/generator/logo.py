#!/usr/bin/env python3
"""Rover Robotics logo: textures, the billboard model and placement helpers for the worlds.

Developed by Rover Robotics (roverrobotics.com). The code is Apache-2.0 like the package; the
logo artwork itself is (c) Rover Robotics, a trademark, and not covered by that licence
(see worlds/ATTRIBUTION.md).

    python3 logo.py --import <horizontal.png> <vertical.png>   # once, from the official files
    python3 gen_assets.py                                      # derived sign textures (calls make_textures)
    python3 gen_worlds.py                                      # billboard model.sdf + placements

Packaged logos (models/rover_robotics_logo/materials/textures), all RGBA, black or white on
transparent, at most 2048 px on the long side:
  rr_logo_horizontal.png, rr_logo_horizontal_white.png, rr_logo_vertical.png
Derived opaque textures: rr_logo_billboard.png (welcome billboard), rr_logo_ad_panel.png (bus stop).

Decals are single-sided quads with an albedo map whose alpha channel is used as an alpha test by
gz-sim (threshold 0.5), offset 2-7 mm in front of their backing surface. A panel that can be seen
from behind gets its own back-facing decal, so no face shows a mirrored or unlit logo.
"""

import argparse
import os

import cv2
import numpy as np

from paths import OUT_PKG, SRC_PKG

MODEL = 'rover_robotics_logo'
SRC_TEX_DIR = os.path.join(SRC_PKG, 'models', MODEL, 'materials', 'textures')   # packaged logo files (inputs)
MODEL_DIR = os.path.join(OUT_PKG, 'models', MODEL)
TEX_DIR = os.path.join(MODEL_DIR, 'materials', 'textures')
MESH_DIR = os.path.join(MODEL_DIR, 'meshes')
URI = 'model://%s/' % MODEL
TEX_URI = URI + 'materials/textures/'
QUAD_X = URI + 'meshes/logo_quad_x.obj'   # unit quad facing +x (spans y, z)
QUAD_Z = URI + 'meshes/logo_quad_z.obj'   # unit quad facing +z (spans x, y; image top towards +y)

H_ASPECT = 3439.0 / 1356.0   # width / height of the horizontal logo (official file)
V_ASPECT = 1356.0 / 2065.0
CHARCOAL = (0.13, 0.14, 0.15)
WHITE_GLOW = (0.3, 0.3, 0.3)   # white decals: a little emissive so they read white, not grey, in shade
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'


# ----------------------------------------------------------------------------- textures

def _fit(img, max_side=2048):
    h, w = img.shape[:2]
    s = min(1.0, float(max_side) / max(h, w))
    if s < 1.0:
        img = cv2.resize(img, (int(round(w * s)), int(round(h * s))), interpolation=cv2.INTER_AREA)
    return img


def _write(path, img):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    cv2.imwrite(path, img, [cv2.IMWRITE_PNG_COMPRESSION, 9])


def _mono(alpha, value):
    out = np.zeros(alpha.shape + (4,), np.uint8)
    out[..., :3] = value
    out[..., 3] = alpha
    return out


def import_sources(h_path, v_path):
    """Downscale the official RGBA files (keep aspect and alpha) into the model."""
    for src, name in ((h_path, 'rr_logo_horizontal'), (v_path, 'rr_logo_vertical')):
        img = cv2.imread(src, cv2.IMREAD_UNCHANGED)
        assert img is not None and img.ndim == 3 and img.shape[2] == 4, src
        alpha = _fit(img[..., 3])
        _write(os.path.join(SRC_TEX_DIR, name + '.png'), _mono(alpha, 0))
        if name == 'rr_logo_horizontal':
            _write(os.path.join(SRC_TEX_DIR, name + '_white.png'), _mono(alpha, 255))
        print('%s: %dx%d -> %dx%d' % (name, img.shape[1], img.shape[0], alpha.shape[1], alpha.shape[0]))


def _alpha(name):
    img = cv2.imread(os.path.join(SRC_TEX_DIR, name), cv2.IMREAD_UNCHANGED)
    return img[..., 3].astype(float) / 255.0


def _paste(canvas, alpha, colour, cx, cy, width):
    """Composite a logo (alpha mask) of the given pixel width, centred at (cx, cy)."""
    h = int(round(alpha.shape[0] * width / float(alpha.shape[1])))
    a = cv2.resize(alpha, (width, h), interpolation=cv2.INTER_AREA)[..., None]
    x0, y0 = cx - width // 2, cy - h // 2
    roi = canvas[y0:y0 + h, x0:x0 + width]
    roi[:] = roi * (1 - a) + np.array(colour)[None, None, :] * a
    return y0, y0 + h


def _text(canvas, text, cx, baseline, px, colour, spacing=0.0):
    """Centred text, cap height ~px, in DejaVu Sans Bold through PIL. There is deliberately no
    fallback font: a different font would silently change the committed sign textures."""
    rgb = tuple(int(c * 255) for c in colour)
    try:
        from PIL import Image, ImageDraw, ImageFont
        font = ImageFont.truetype(FONT, int(px * 1.38))
    except (ImportError, OSError) as e:
        raise SystemExit('logo.py needs Pillow and %s (Ubuntu: python3-pil, fonts-dejavu-core): %s' % (FONT, e))
    im = Image.fromarray((canvas * 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    widths = [d.textlength(ch, font=font) for ch in text]
    total = sum(widths) + spacing * px * (len(text) - 1)
    x = cx - total / 2.0
    for ch, w in zip(text, widths):
        d.text((x, baseline), ch, font=font, fill=rgb, anchor='ls')
        x += w + spacing * px
    canvas[:] = np.asarray(im).astype(float) / 255.0


def make_textures():
    """Opaque sign faces derived from the packaged logos (run by gen_assets.py)."""
    if not os.path.exists(os.path.join(SRC_TEX_DIR, 'rr_logo_horizontal.png')):
        print('logo textures missing: run logo.py --import first')
        return
    hz = _alpha('rr_logo_horizontal.png')
    vt = _alpha('rr_logo_vertical.png')
    ink = (0.04, 0.04, 0.04)
    paper = (0.97, 0.97, 0.96)
    grey = (0.35, 0.36, 0.38)

    # welcome billboard face, 4.0 x 1.75 m -> 2048 x 896
    c = np.ones((896, 2048, 3)) * np.array(paper)
    _paste(c, hz, ink, 1024, 330, 1360)
    c[640:646, 424:1624] = grey
    _text(c, 'PROVING GROUND', 1024, 760, 74, ink, spacing=0.18)
    _text(c, 'roverrobotics.com', 1024, 846, 36, grey, spacing=0.04)
    _write(os.path.join(TEX_DIR, 'rr_logo_billboard.png'), (np.clip(c, 0, 1) * 255).astype(np.uint8)[..., ::-1])

    # bus stop advertising panel face, 0.84 x 1.6 m -> 1076 x 2048
    c = np.ones((2048, 1076, 3)) * np.array(paper)
    _paste(c, vt, ink, 538, 860, 760)
    c[1600:1606, 238:838] = grey
    _text(c, 'roverrobotics.com', 538, 1730, 52, grey, spacing=0.03)
    _write(os.path.join(TEX_DIR, 'rr_logo_ad_panel.png'), (np.clip(c, 0, 1) * 255).astype(np.uint8)[..., ::-1])
    # Rover Land entrance arch at the hub, 6.4 x 2.0 m -> 2048 x 640 (same face on both sides of the arch)
    c = np.ones((640, 2048, 3)) * np.array(paper)
    _paste(c, hz, ink, 450, 320, 740)
    c[110:530, 905:911] = grey
    _text(c, 'ROVER LAND', 1475, 330, 94, ink, spacing=0.05)
    _text(c, 'PROVING GROUND', 1475, 450, 46, grey, spacing=0.16)
    _write(os.path.join(TEX_DIR, 'rr_rover_land_arch.png'), (np.clip(c, 0, 1) * 255).astype(np.uint8)[..., ::-1])

    # farm entrance gate panel, 3.2 x 1.6 m -> 2048 x 1024
    green = (0.16, 0.42, 0.14)
    c = np.ones((1024, 2048, 3)) * np.array(paper)
    _text(c, 'ROVER LAND FARM', 1024, 230, 120, ink, spacing=0.06)
    _text(c, 'row crops / orchard / strawberries / vineyard', 1024, 340, 44, grey, spacing=0.03)
    _paste(c, hz, ink, 1024, 650, 1000)
    c[930:1024, :] = green
    _text(c, 'roverrobotics.com', 1024, 995, 40, paper, spacing=0.04)
    _write(os.path.join(TEX_DIR, 'rr_logo_farm_gate.png'), (np.clip(c, 0, 1) * 255).astype(np.uint8)[..., ::-1])

    # Rover Robotics store fascia in the sidewalk world's shop row, 3.6 x 0.46 m -> 2048 x 262
    c = np.ones((262, 2048, 3)) * np.array(CHARCOAL)
    _paste(c, hz, (0.97, 0.97, 0.96), 520, 131, 560)
    c[40:222, 1000:1005] = (0.55, 0.56, 0.58)
    _text(c, 'ROBOT STORE', 1520, 150, 66, (0.97, 0.97, 0.96), spacing=0.08)
    _text(c, 'pickup + delivery   roverrobotics.com', 1520, 222, 28, (0.70, 0.71, 0.73), spacing=0.03)
    _write(os.path.join(TEX_DIR, 'rr_logo_shop_sign.png'), (np.clip(c, 0, 1) * 255).astype(np.uint8)[..., ::-1])
    print('logo sign textures written')


# ----------------------------------------------------------------------------- meshes + model

def _quad_obj(path, normal_axis):
    # unit quad centred at the origin; UV (0,0) bottom-left of the image as seen from the normal side
    if normal_axis == 'x':
        v = [(0, -0.5, -0.5), (0, 0.5, -0.5), (0, 0.5, 0.5), (0, -0.5, 0.5)]
        n = (1, 0, 0)
    else:
        v = [(-0.5, -0.5, 0), (0.5, -0.5, 0), (0.5, 0.5, 0), (-0.5, 0.5, 0)]
        n = (0, 0, 1)
    with open(path, 'w') as fh:
        fh.write('# generated by worlds/generator/logo.py\nmtllib logo_quad.mtl\nusemtl logo_quad\n')
        for p in v:
            fh.write('v %g %g %g\n' % p)
        for t in ((0, 0), (1, 0), (1, 1), (0, 1)):
            fh.write('vt %g %g\n' % t)
        fh.write('vn %g %g %g\n' % n)
        fh.write('f 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n')


def material(tex, rough=0.9, emissive=None):
    """PBR albedo map; the PNG alpha (if any) is the alpha test. Matte, so no sun glare on signs.
    emissive: optional glow, applied through an emissive_map of the same texture so that only the
    light parts glow and black print stays black (a plain <emissive> colour is added to every pixel,
    in linear space: 0.12 lifted the black print to sRGB ~0.38 grey)."""
    em = ''
    emap = ''
    if emissive:
        em = '<emissive>%s %s %s 1</emissive>' % emissive
        emap = '<emissive_map>%s%s</emissive_map>' % (TEX_URI, tex)
    return ('<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>%s'
            '<double_sided>false</double_sided><pbr><metal><albedo_map>%s%s</albedo_map>%s'
            '<roughness>%s</roughness><metalness>0</metalness></metal></pbr></material>'
            % (em, TEX_URI, tex, emap, rough))


def _col(rgb):
    r, g, b = rgb
    return ('<material><ambient>%s %s %s 1</ambient><diffuse>%s %s %s 1</diffuse>'
            '<specular>0.05 0.05 0.05 1</specular></material>' % (r, g, b, r, g, b))


def _pose(p):
    p = tuple(p) + (0.0,) * (6 - len(p))
    return ' '.join(('%.4f' % v).rstrip('0').rstrip('.') if abs(v) > 5e-5 else '0' for v in p)


def _quad(name, uri, mat, pose, sx, sy, sz):
    return ('<visual name="%s"><pose>%s</pose><geometry><mesh><uri>%s</uri><scale>%s %s %s</scale></mesh>'
            '</geometry>%s<cast_shadows>false</cast_shadows></visual>'
            % (name, _pose(pose), uri, sx, sy, sz, mat))


def _box(name, pose, size, mat, shadows=True):
    sh = '' if shadows else '<cast_shadows>false</cast_shadows>'
    return ('<visual name="%s"><pose>%s</pose><geometry><box><size>%s %s %s</size></box></geometry>%s%s</visual>'
            % (name, _pose(pose), size[0], size[1], size[2], mat, sh))


def _cyl(name, pose, r, length, mat):
    return ('<visual name="%s"><pose>%s</pose><geometry><cylinder><radius>%s</radius><length>%s</length>'
            '</cylinder></geometry>%s</visual>' % (name, _pose(pose), r, length, mat))


def _collision(name, pose, geom):
    return '<collision name="%s"><pose>%s</pose><geometry>%s</geometry></collision>' % (name, _pose(pose), geom)


def billboard_visuals():
    """Welcome billboard: two posts, a 4.2 x 1.85 m charcoal board, the billboard face on +x and a
    white logo on the back. Board centre 2.1 m above the ground. The posts and the board collide
    (robots and the drone cannot pass through them); the logo decals are visual only."""
    v = []
    for i, y in enumerate((-1.7, 1.7)):
        v.append(_cyl('post_%d' % i, (-0.09, y, 1.5), 0.05, 3.0, _col((0.22, 0.23, 0.24))))
        v.append(_collision('post_%d_c' % i, (-0.09, y, 1.5),
                            '<cylinder><radius>0.05</radius><length>3.0</length></cylinder>'))
    v.append(_box('board', (0, 0, 2.1), (0.08, 4.2, 1.85), _col(CHARCOAL)))
    v.append(_collision('board_c', (0, 0, 2.1), '<box><size>0.08 4.2 1.85</size></box>'))
    v.append(_quad('face', QUAD_X, material('rr_logo_billboard.png', 0.85, (0.12, 0.12, 0.12)), (0.0405, 0, 2.1),
                   1, 4.0, 1.75))
    v.append(_quad('back_logo', QUAD_X, material('rr_logo_horizontal_white.png', 0.9, WHITE_GLOW),
                   (-0.0405, 0, 2.1, 0, 0, np.pi), 1, 2.6, round(2.6 / H_ASPECT, 4)))
    return v


def write_model():
    """meshes, model.config and model.sdf (the billboard, usable with <include>)."""
    os.makedirs(MESH_DIR, exist_ok=True)
    with open(os.path.join(MESH_DIR, 'logo_quad.mtl'), 'w') as fh:
        fh.write('# placeholder; the SDF <material> applies\nnewmtl logo_quad\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nd 1\nillum 1\n')
    _quad_obj(os.path.join(MESH_DIR, 'logo_quad_x.obj'), 'x')
    _quad_obj(os.path.join(MESH_DIR, 'logo_quad_z.obj'), 'z')
    with open(os.path.join(MODEL_DIR, 'model.config'), 'w') as fh:
        fh.write('<?xml version="1.0"?>\n<model>\n  <name>rover_robotics_logo</name>\n  <version>1.0</version>\n'
                 '  <sdf version="1.9">model.sdf</sdf>\n'
                 '  <author><name>Rover Robotics</name><email>info@roverrobotics.com</email></author>\n'
                 '  <description>Rover Robotics welcome billboard (static; posts and board collide) and the Rover Robotics '
                 'logo textures used by the Rover test worlds. Logo (c) Rover Robotics, a trademark of Rover '
                 'Robotics, included with the company\'s permission; not covered by the package licence.'
                 '</description>\n</model>\n')
    with open(os.path.join(MODEL_DIR, 'model.sdf'), 'w') as fh:
        fh.write('<?xml version="1.0"?>\n<!-- Developed by Rover Robotics (roverrobotics.com). Generated by '
                 'roverrobotics_gazebo/worlds/generator/logo.py.\n     Logo (c) Rover Robotics (trademark); '
                 'see worlds/ATTRIBUTION.md. -->\n<sdf version="1.9">\n<model name="rover_robotics_billboard">\n'
                 '  <static>true</static>\n  <link name="link">\n    '
                 + '\n    '.join(billboard_visuals()) + '\n  </link>\n</model>\n</sdf>\n')


# ----------------------------------------------------------------------------- placements

def include_billboard(name, x, y, yaw, z=0.0):
    return ('<include><uri>%s</uri><name>%s</name><pose>%s</pose></include>\n'
            % (URI.rstrip('/'), name, _pose((x, y, z, 0, 0, yaw))))


def _variant_material(variant):
    return material('rr_logo_%s.png' % variant, 0.9, WHITE_GLOW if variant.endswith('white') else None)


def wall_logo(model, pos, yaw, width, variant='horizontal', name=None):
    """Logo decal on a vertical surface; readable side along yaw. pos = decal centre (put it
    2-5 mm in front of the surface). variant: horizontal | horizontal_white | vertical."""
    aspect = V_ASPECT if variant == 'vertical' else H_ASPECT
    nm = model._name('logo', name)
    model.items.append(_quad(nm, QUAD_X, _variant_material(variant), tuple(pos) + (0, 0, yaw),
                             1, width, round(width / aspect, 4)))


def wall_face(model, pos, yaw, w, h, tex, name=None, emissive=None):
    """Opaque derived face (billboard / ad panel texture) on a vertical surface."""
    nm = model._name('logoface', name)
    model.items.append(_quad(nm, QUAD_X, material(tex, 0.8, emissive), tuple(pos) + (0, 0, yaw), 1, w, h))


def floor_logo(model, pos, yaw, width, variant='horizontal', name=None):
    """Floor decal facing up; the top of the logo points along yaw + 90 deg."""
    nm = model._name('logo', name)
    model.items.append(_quad(nm, QUAD_Z, _variant_material(variant), tuple(pos) + (0, 0, yaw),
                             width, round(width / H_ASPECT, 4), 1))


def panel(model, pos, yaw, size, name=None):
    """Charcoal backing panel (visual only), size = (thickness, width, height)."""
    nm = model._name('logopanel', name)
    model.items.append(_box(nm, tuple(pos) + (0, 0, yaw), size, _col(CHARCOAL), shadows=True))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--import', dest='src', nargs=2, metavar=('HORIZONTAL', 'VERTICAL'),
                    help='official RGBA logo files to downscale into the model')
    a = ap.parse_args()
    if a.src:
        import_sources(*a.src)
    make_textures()
    write_model()
