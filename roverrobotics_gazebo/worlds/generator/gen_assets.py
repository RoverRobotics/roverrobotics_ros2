#!/usr/bin/env python3
"""Generate the textures and fiducial markers used by the Rover test worlds.

Developed by Rover Robotics (roverrobotics.com). Apache-2.0, like the roverrobotics_gazebo package.

Everything here is procedural (numpy + OpenCV), so the output is free of third-party artwork.
Writes into ../../models/rr_world_assets and ../../models/rr_markers. The Rover Robotics logo
sign faces are derived from the packaged logo files by logo.make_textures() (the logo is
(c) Rover Robotics and not under the package licence; see worlds/ATTRIBUTION.md).

    python3 gen_assets.py

Markers (black square side; every texture has a one-cell white quiet zone):
  ArUco DICT_4X4_50 and AprilTag 36h11, IDs and sizes in MARKERS below.
"""

import os

import cv2
import numpy as np

import spec
from paths import OUT_PKG

ASSETS = os.path.join(OUT_PKG, 'models', 'rr_world_assets')
MARKERS_DIR = os.path.join(OUT_PKG, 'models', 'rr_markers')
TEX = os.path.join(ASSETS, 'materials', 'textures')
MTEX = os.path.join(MARKERS_DIR, 'materials', 'textures')

RNG = np.random.default_rng(20261123)
N = 512

# name: (dictionary, id) ; the world generator places them and documents the sizes
MARKERS = {
    'aruco_4x4_50_id10': ('4x4', 10),
    'aruco_4x4_50_id11': ('4x4', 11),
    'aruco_4x4_50_id12': ('4x4', 12),
    'aruco_4x4_50_id20': ('4x4', 20),
    'aruco_4x4_50_id21': ('4x4', 21),
    'aruco_4x4_50_id30': ('4x4', 30),
    'aruco_4x4_50_id31': ('4x4', 31),
    'aruco_4x4_50_id32': ('4x4', 32),
    'aruco_4x4_50_id40': ('4x4', 40),
    'aruco_4x4_50_id41': ('4x4', 41),
    'aruco_4x4_50_id42': ('4x4', 42),
    'aruco_4x4_50_id43': ('4x4', 43),
    'aruco_4x4_50_id44': ('4x4', 44),
    'aruco_4x4_50_id45': ('4x4', 45),
    'aruco_4x4_50_id46': ('4x4', 46),
    'aruco_4x4_50_id47': ('4x4', 47),
    # farm (rows, crates) and the apartment fruit drop
    'aruco_4x4_50_id4': ('4x4', 4),
    'aruco_4x4_50_id5': ('4x4', 5),
    'aruco_4x4_50_id6': ('4x4', 6),
    'aruco_4x4_50_id7': ('4x4', 7),
    'aruco_4x4_50_id8': ('4x4', 8),
    'aruco_4x4_50_id22': ('4x4', 22),
    'aruco_4x4_50_id23': ('4x4', 23),
    'aruco_4x4_50_id24': ('4x4', 24),
    'aruco_4x4_50_id25': ('4x4', 25),
    'aruco_4x4_50_id26': ('4x4', 26),
    'aruco_4x4_50_id27': ('4x4', 27),
    'aruco_4x4_50_id28': ('4x4', 28),
    'aruco_4x4_50_id29': ('4x4', 29),
    'aruco_4x4_50_id33': ('4x4', 33),
    'aruco_4x4_50_id34': ('4x4', 34),
    'aruco_4x4_50_id35': ('4x4', 35),
    'aruco_4x4_50_id36': ('4x4', 36),
    'aruco_4x4_50_id37': ('4x4', 37),
    'aruco_4x4_50_id38': ('4x4', 38),
    'aruco_4x4_50_id39': ('4x4', 39),
    'aruco_4x4_50_id48': ('4x4', 48),
    'aruco_4x4_50_id49': ('4x4', 49),
    # sidewalk city: shop pickup points 0/1/2/9, house doors 13/14/15, parcel box 17
    'aruco_4x4_50_id0': ('4x4', 0),
    'aruco_4x4_50_id1': ('4x4', 1),
    'aruco_4x4_50_id2': ('4x4', 2),
    'aruco_4x4_50_id9': ('4x4', 9),
    'aruco_4x4_50_id13': ('4x4', 13),
    'aruco_4x4_50_id14': ('4x4', 14),
    'aruco_4x4_50_id15': ('4x4', 15),
    'aruco_4x4_50_id17': ('4x4', 17),
    'apriltag_36h11_id0': ('36h11', 0),
    'apriltag_36h11_id1': ('36h11', 1),
    'apriltag_36h11_id2': ('36h11', 2),
    'apriltag_36h11_id5': ('36h11', 5),
}

DICTS = {
    '4x4': cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
    '36h11': cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),
}


def _draw(d, marker_id, side):
    if hasattr(cv2.aruco, 'generateImageMarker'):
        return cv2.aruco.generateImageMarker(d, marker_id, side, borderBits=1)
    return cv2.aruco.drawMarker(d, marker_id, side, borderBits=1)


def detect(img, d):
    """IDs found in a grayscale image (OpenCV 4.6 and 4.7+ APIs)."""
    if hasattr(cv2.aruco, 'ArucoDetector'):
        _, ids, _ = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers(img)
    else:
        _, ids, _ = cv2.aruco.detectMarkers(img, d, parameters=cv2.aruco.DetectorParameters_create())
    return sorted(int(i) for i in ids.flatten()) if ids is not None else []


def periodic_noise(n, scale, rng=RNG):
    """Tileable noise: white noise low-pass filtered in the frequency domain."""
    white = rng.standard_normal((n, n))
    fy = np.fft.fftfreq(n)[:, None]
    fx = np.fft.fftfreq(n)[None, :]
    f = np.sqrt(fx * fx + fy * fy)
    filt = np.exp(-(f * n / scale) ** 2)
    out = np.real(np.fft.ifft2(np.fft.fft2(white) * filt))
    out -= out.mean()
    return out / (out.std() + 1e-9)


def fbm(n, scales, weights):
    acc = np.zeros((n, n))
    for s, w in zip(scales, weights):
        acc += w * periodic_noise(n, s)
    return acc


def to_img(rgb):
    return np.clip(rgb * 255.0, 0, 255).astype(np.uint8)[:, :, ::-1]


def colorize(base, field, amp):
    base = np.asarray(base, dtype=float)
    return base[None, None, :] * (1.0 + amp * field[:, :, None])


def save(path, img):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    cv2.imwrite(path, img, [cv2.IMWRITE_PNG_COMPRESSION, 9])


def tex_concrete(base=(0.62, 0.61, 0.58), amp=0.10, name='concrete'):
    f = fbm(N, [6, 24, 90, 250], [0.5, 0.3, 0.25, 0.2])
    img = colorize(base, f, amp)
    pits = RNG.random((N, N)) > 0.997
    img[pits] *= 0.6
    save(os.path.join(TEX, name + '.png'), to_img(img))


def tex_asphalt():
    f = fbm(N, [8, 60, 250], [0.3, 0.3, 0.6])
    img = colorize((0.22, 0.22, 0.23), f, 0.12)
    speck = RNG.random((N, N))
    img[speck > 0.985] = img[speck > 0.985] * 1.8
    img[speck < 0.01] *= 0.5
    save(os.path.join(TEX, 'asphalt.png'), to_img(img))


def tex_grass():
    f = fbm(N, [5, 20, 120, 250], [0.4, 0.3, 0.4, 0.3])
    g = fbm(N, [10, 200], [0.5, 0.5])
    img = np.zeros((N, N, 3))
    img[..., 0] = 0.20 + 0.05 * f + 0.04 * g
    img[..., 1] = 0.38 + 0.08 * f
    img[..., 2] = 0.12 + 0.03 * f
    save(os.path.join(TEX, 'grass.png'), to_img(img))


def tex_dirt():
    f = fbm(N, [6, 30, 120], [0.4, 0.4, 0.4])
    img = colorize((0.42, 0.34, 0.25), f, 0.15)
    save(os.path.join(TEX, 'dirt.png'), to_img(img))


def tex_pavers():
    """4 x 4 square pavers per tile, 2 % joint."""
    f = fbm(N, [10, 60], [0.5, 0.5])
    img = colorize((0.66, 0.63, 0.58), f, 0.06)
    cells = 4
    c = N // cells
    for i in range(cells):
        for j in range(cells):
            shade = 1.0 + 0.06 * RNG.standard_normal()
            img[i * c:(i + 1) * c, j * c:(j + 1) * c] *= shade
    joint = 5
    for k in range(cells):
        img[k * c:k * c + joint, :] = (0.35, 0.34, 0.32)
        img[:, k * c:k * c + joint] = (0.35, 0.34, 0.32)
    save(os.path.join(TEX, 'pavers.png'), to_img(img))


def tex_tile():
    f = fbm(N, [20, 120], [0.5, 0.5])
    img = colorize((0.86, 0.85, 0.82), f, 0.03)
    cells = 4
    c = N // cells
    for k in range(cells):
        img[k * c:k * c + 4, :] = (0.55, 0.55, 0.53)
        img[:, k * c:k * c + 4] = (0.55, 0.55, 0.53)
    save(os.path.join(TEX, 'tile.png'), to_img(img))


def tex_wood():
    """Planks along u, 8 planks per tile."""
    img = np.zeros((N, N, 3))
    planks = 8
    h = N // planks
    x = np.arange(N)[None, :]
    for p in range(planks):
        tone = 1.0 + 0.10 * RNG.standard_normal()
        grain = 0.05 * np.sin(x / (6 + 3 * RNG.random()) + RNG.random() * 6)
        stripe = periodic_noise(N, 40)[p * h:(p + 1) * h, :] * 0.05
        base = np.array((0.55, 0.38, 0.22)) * tone
        img[p * h:(p + 1) * h] = base[None, None, :] * (1 + grain + stripe)[..., None]
        img[p * h:p * h + 2] *= 0.55
        off = int(RNG.integers(0, N))
        img[p * h:(p + 1) * h, off:off + 2] *= 0.6
    save(os.path.join(TEX, 'wood.png'), to_img(img))


def tex_carpet():
    f = fbm(N, [4, 30], [0.6, 0.4])
    img = colorize((0.48, 0.16, 0.14), f, 0.08)
    yy, xx = np.mgrid[0:N, 0:N]
    border = ((xx % 128) < 8) | ((yy % 128) < 8)
    img[border] = img[border] * 0.6 + np.array((0.75, 0.62, 0.30)) * 0.4
    save(os.path.join(TEX, 'carpet.png'), to_img(img))


def tex_facade(name, wall, window):
    """6 m x 6 m of facade: 2 storeys x 3 windows."""
    f = fbm(N, [10, 80], [0.5, 0.5])
    img = colorize(wall, f, 0.05)
    for row in range(2):
        for col in range(3):
            x0 = int((col * 2.0 + 0.5) / 6.0 * N)
            x1 = int((col * 2.0 + 1.5) / 6.0 * N)
            y0 = int((row * 3.0 + 0.9) / 6.0 * N)
            y1 = int((row * 3.0 + 2.4) / 6.0 * N)
            img[y0 - 6:y1 + 6, x0 - 6:x1 + 6] = (0.85, 0.85, 0.83)
            grad = np.linspace(1.15, 0.8, y1 - y0)[:, None, None]
            img[y0:y1, x0:x1] = np.array(window)[None, None, :] * grad
            xm = (x0 + x1) // 2
            img[y0:y1, xm - 2:xm + 2] = (0.85, 0.85, 0.83)
    save(os.path.join(TEX, name + '.png'), to_img(img))


def tex_hazard():
    """Yellow / black 45 degree stripes."""
    yy, xx = np.mgrid[0:N, 0:N]
    band = ((xx + yy) // (N // 8)) % 2 == 0
    img = np.zeros((N, N, 3))
    img[band] = (0.95, 0.78, 0.05)
    img[~band] = (0.08, 0.08, 0.08)
    save(os.path.join(TEX, 'hazard.png'), to_img(img))


def tex_wet():
    f = fbm(N, [8, 50, 200], [0.3, 0.4, 0.5])
    img = colorize((0.30, 0.31, 0.33), f, 0.10)
    puddle = fbm(N, [3, 6], [0.6, 0.4]) > 0.3
    img[puddle] = img[puddle] * 0.65 + np.array((0.25, 0.30, 0.36)) * 0.35
    save(os.path.join(TEX, 'wet_concrete.png'), to_img(img))


def tex_ice():
    f = fbm(N, [6, 40, 200], [0.3, 0.4, 0.5])
    img = colorize((0.80, 0.88, 0.95), f, 0.06)
    for _ in range(40):
        p0 = RNG.integers(0, N, 2)
        p1 = p0 + RNG.integers(-120, 120, 2)
        cv2.line(img, tuple(int(v) for v in p0), tuple(int(v) for v in p1),
                 (0.97, 0.98, 1.0), 1, cv2.LINE_AA)
    save(os.path.join(TEX, 'ice.png'), to_img(img))


def tex_rubber():
    """High-friction rubber mat: dark grey with a raised-dot pattern."""
    f = fbm(N, [10, 60, 220], [0.3, 0.4, 0.5])
    img = colorize((0.16, 0.16, 0.17), f, 0.05)
    step = 32
    for yy in range(step // 2, N, step):
        for xx in range(step // 2 + (yy // step % 2) * step // 2, N, step):
            cv2.circle(img, (xx, yy), 6, (0.24, 0.24, 0.25), -1, cv2.LINE_AA)
    save(os.path.join(TEX, 'rubber_mat.png'), to_img(img))


def tex_soil():
    """Tilled field soil: darker and coarser than dirt.png, with clods."""
    f = fbm(N, [4, 16, 60, 200], [0.45, 0.35, 0.3, 0.3])
    img = colorize((0.33, 0.25, 0.17), f, 0.18)
    clod = periodic_noise(N, 40) > 1.6
    img[clod] *= 1.25
    save(os.path.join(TEX, 'soil.png'), to_img(img))


def tex_mulch():
    """Black plastic mulch film on the strawberry beds: near black, faint folds."""
    f = fbm(N, [3, 12], [0.6, 0.4])
    img = colorize((0.06, 0.06, 0.065), f, 0.25)
    save(os.path.join(TEX, 'mulch.png'), to_img(img))


def tex_gravel_track():
    """Compacted farm track: grey-brown fines with pebbles."""
    f = fbm(N, [5, 30, 150], [0.4, 0.3, 0.4])
    img = colorize((0.52, 0.47, 0.40), f, 0.10)
    speck = RNG.random((N, N))
    img[speck > 0.97] *= 1.3
    img[speck < 0.03] *= 0.7
    save(os.path.join(TEX, 'gravel_track.png'), to_img(img))


def sign(name, text, sub='', bg=(0.10, 0.30, 0.62), fg=(1, 1, 1)):
    w, h = 512, 256
    img = np.zeros((h, w, 3))
    img[:] = bg
    cv2.rectangle(img, (8, 8), (w - 9, h - 9), fg, 6)
    font = cv2.FONT_HERSHEY_DUPLEX
    scale = 2.2
    while True:
        (tw, th), _ = cv2.getTextSize(text, font, scale, 4)
        if tw < w - 50 or scale < 0.6:
            break
        scale -= 0.1
    y = 120 if sub else (h + th) // 2
    cv2.putText(img, text, ((w - tw) // 2, y), font, scale, fg, 4, cv2.LINE_AA)
    if sub:
        s2 = 1.1
        while True:
            (sw, sh), _ = cv2.getTextSize(sub, font, s2, 2)
            if sw < w - 50 or s2 < 0.5:
                break
            s2 -= 0.05
        cv2.putText(img, sub, ((w - sw) // 2, 200), font, s2, fg, 2, cv2.LINE_AA)
    save(os.path.join(TEX, 'signs', 'sign_' + name + '.png'), to_img(img))


def marker_texture(dict_key, marker_id, cell_px=64):
    d = DICTS[dict_key]
    bits = d.markerSize + 2
    side = bits * cell_px
    m = _draw(d, marker_id, side)
    out = np.full((side + 2 * cell_px, side + 2 * cell_px), 255, np.uint8)
    out[cell_px:cell_px + side, cell_px:cell_px + side] = m
    return out, bits


def landing_pad(outer_id=16, inner_id=3, cell_px=96):
    """Large 4x4_50 marker whose central 2x2 data cells are white (IDs 16 and 45 qualify).

    A small marker sits inside that white block. Each data cell keeps more than 85 % white,
    so the large marker still decodes, and the small one is readable at close range.
    """
    d = DICTS['4x4']
    big, bits = marker_texture('4x4', outer_id, cell_px)
    inner_side = int(round(0.75 * cell_px))  # 0.75 cell = small marker black side
    small = _draw(d, inner_id, inner_side)
    c = big.shape[0] // 2
    half = inner_side // 2
    big[c - half:c - half + inner_side, c - half:c - half + inner_side] = small
    return big, bits, inner_side / cell_px


def main():
    os.makedirs(TEX, exist_ok=True)
    os.makedirs(MTEX, exist_ok=True)
    tex_concrete()
    tex_concrete((0.72, 0.71, 0.68), 0.05, 'concrete_polished')
    tex_concrete((0.55, 0.53, 0.50), 0.14, 'concrete_rough')
    tex_asphalt()
    tex_grass()
    tex_dirt()
    tex_pavers()
    tex_tile()
    tex_wood()
    tex_carpet()
    tex_facade('facade_brick', (0.55, 0.30, 0.22), (0.30, 0.40, 0.50))
    tex_facade('facade_render', (0.82, 0.78, 0.68), (0.25, 0.35, 0.45))
    tex_facade('facade_grey', (0.55, 0.56, 0.58), (0.22, 0.30, 0.40))
    tex_hazard()
    tex_wet()
    tex_ice()
    tex_rubber()
    tex_soil()
    tex_mulch()
    tex_gravel_track()

    signs = {
        'start': ('START', 'proving ground hub'),
        'ramp_05': ('RAMP 5 deg', 'h 0.5 m'), 'ramp_10': ('RAMP 10 deg', 'h 0.5 m'),
        'ramp_15': ('RAMP 15 deg', 'h 0.5 m'), 'ramp_20': ('RAMP 20 deg', 'h 0.5 m'),
        'ramp_25': ('RAMP 25 deg', 'h 0.5 m'), 'ramp_30': ('RAMP 30 deg', 'h 0.5 m'),
        'stairs_indoor': ('STAIRS 17/28', '7 up, landing, 7 down'),
        'stairs_steep': ('STAIRS 20/22', '5 up, landing, 5 down'),
        'step_05': ('STEP 5 cm', ''), 'step_10': ('STEP 10 cm', ''),
        'step_15': ('STEP 15 cm', ''), 'step_20': ('STEP 20 cm', ''),
        'curb': ('CURBS 10 / 15 cm', 'up and down'),
        'gaps': ('GAPS 10/20/30 cm', 'on a 0.3 m deck'),
        'rubble': ('RUBBLE', spec.sign_texts()['rubble']),
        'gravel': ('GRAVEL', spec.sign_texts()['gravel']),
        'side_slope_10': ('SIDE SLOPE 10 deg', ''), 'side_slope_20': ('SIDE SLOPE 20 deg', ''),
        'corridor': ('CORRIDOR', '1.0 / 0.75 / 0.6 m'),
        'ice': ('LOW FRICTION', 'mu 0.05'), 'wet': ('WET FLOOR', spec.sign_texts()['wet']),
        'high_friction': ('HIGH FRICTION', 'mu %.1f rubber mat' % spec.GRIP_MU),
        'thresholds': ('THRESHOLDS', '1 / 2 / 3 cm, 2 cm bevel'),
        'warehouse': ('WAREHOUSE', ''), 'loading_dock': ('LOADING DOCK', 'edge 1.2 m'),
        'apartment': ('APARTMENT', ''), 'docking': ('DOCKING', 'ArUco 4x4_50 + tag36h11'),
        'drone_pad': ('DRONE PAD', 'ArUco 16 / 3'), 'humanoid': ('WALKWAYS', 'stairs, doors, tables'),
        'bus_stop': ('BUS STOP', 'route 1'),
        'farm': ('ROVER LAND FARM', 'rows, orchard, berries, vines'),
        'crop_rows': ('CROP ROWS', spec.farm_sign_texts()['crop_rows']),
        'corn_rows': ('CORN ROWS', spec.farm_sign_texts()['corn_rows']),
        'orchard': ('APPLE ORCHARD', spec.farm_sign_texts()['orchard']),
        'strawberries': ('STRAWBERRIES', spec.farm_sign_texts()['strawberries']),
        'vineyard': ('VINEYARD', 'grapes on a trellis'),
        'harvest': ('HARVEST CRATES', 'ArUco 4 / 5 / 6'),
        'fruit_drop': ('FRUIT DROP', 'ArUco 48, table 0.6 m'),
    }
    for k, (t, s) in signs.items():
        sign(k, t, s)
    sign('ped_crossing', 'PED XING', '', bg=(0.95, 0.80, 0.05), fg=(0.05, 0.05, 0.05))
    import city_assets
    city_assets.make(TEX, sign)

    for name, (dk, mid) in MARKERS.items():
        img, _ = marker_texture(dk, mid)
        save(os.path.join(MTEX, name + '.png'), img)
    pad, _, ratio = landing_pad()
    save(os.path.join(MTEX, 'landing_pad_aruco16_with_3.png'), pad)

    # self-check: every texture decodes to its own ID
    for name, (dk, mid) in MARKERS.items():
        img = cv2.imread(os.path.join(MTEX, name + '.png'), cv2.IMREAD_GRAYSCALE)
        img = cv2.resize(img, (256, 256), interpolation=cv2.INTER_AREA)
        found = detect(img, DICTS[dk])
        assert found == [mid], (name, found)
    img = cv2.imread(os.path.join(MTEX, 'landing_pad_aruco16_with_3.png'), cv2.IMREAD_GRAYSCALE)
    found = detect(img, DICTS['4x4'])
    assert found == [3, 16], found
    print('markers ok; landing pad inner/outer cell ratio %.2f' % ratio)

    import logo
    logo.make_textures()


if __name__ == '__main__':
    main()
