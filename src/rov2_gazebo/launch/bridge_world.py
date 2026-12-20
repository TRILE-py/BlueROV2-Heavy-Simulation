"""Build the Cầu Mới survey scene from dimensions in metres."""

import json
import math
import random
import xml.etree.ElementTree as ET


def child(parent, tag, value=None, **attributes):
    element = ET.SubElement(parent, tag, attributes)
    if value is not None:
        element.text = (' '.join(str(item) for item in value)
                        if isinstance(value, (list, tuple)) else str(value))
    return element


def solid(link, name, kind, dimensions, pose=(0, 0, 0, 0, 0, 0),
          color=None, texture=None, collision=True, decorative=False):
    for tag in ('visual', 'collision') if collision else ('visual',):
        shape = child(link, tag, name=name)
        child(shape, 'pose', pose)
        geometry = child(child(shape, 'geometry'), kind)
        if kind == 'mesh':
            child(geometry, 'uri', dimensions.as_uri())
        elif kind == 'box':
            child(geometry, 'size', dimensions)
        elif kind == 'ellipsoid':
            child(geometry, 'radii', dimensions)
        else:
            child(geometry, 'radius', dimensions[0])
            child(geometry, 'length', dimensions[1])
        if tag == 'visual':
            if decorative:
                child(shape, 'visibility_flags', 2)
                child(shape, 'cast_shadows', 'false')
            material = child(shape, 'material')
            child(material, 'ambient', (*color, 1))
            child(material, 'diffuse', (*color, 1))
            if texture:
                pbr = child(child(material, 'pbr'), 'metal')
                child(pbr, 'albedo_map', texture.as_uri())
                child(pbr, 'roughness', 0.95)
                child(pbr, 'metalness', 0.0)


def texture(path, base, seed, concrete=False, growth=0.0):
    from PIL import Image

    rng = random.Random(seed)
    size = 256
    fields = []
    for resolution in (8, 29):
        layer = Image.new('L', (resolution, resolution))
        layer.putdata([rng.randrange(256) for _ in range(resolution ** 2)])
        fields.append(layer.resize((size, size), getattr(Image, 'Resampling', Image).BICUBIC).load())
    pixels = []
    for y in range(size):
        for x in range(size):
            broad, fine = (field[x, y] / 255 - .5 for field in fields)
            grain = rng.gauss(0, 5.5)
            shift = 43 * broad + 28 * fine + grain
            algae = max(0.0, (y / size - .56 + .5 * broad) * growth)
            if concrete:
                seam = min(abs(y - line) for line in (52, 119, 181))
                shift -= 22 if seam <= 1 and fine > -.35 else 0
                if broad + fine < -.64:
                    shift += 37  # pale exposed aggregate in chipped patches
            rgb = [component + shift - algae * strength
                   for component, strength in zip(base, (105, 77, 109))]
            pixels.append(tuple(round(max(0, min(255, channel))) for channel in rgb))
    image = Image.new('RGB', (size, size))
    image.putdata(pixels)
    image.save(path)


def write_mesh(path, points, uvs, faces):
    normals = [[0., 0., 0.] for _ in points]
    for face in faces:
        a, b, c = (points[index] for index in face)
        u = [v - w for v, w in zip(b, a)]
        v = [v - w for v, w in zip(c, a)]
        normal = (u[1]*v[2] - u[2]*v[1], u[2]*v[0] - u[0]*v[2], u[0]*v[1] - u[1]*v[0])
        for index in face:
            for axis, component in enumerate(normal):
                normals[index][axis] += component
    material = path.with_name('mesh_material.mtl')
    if not material.exists():
        material.write_text('newmtl scene_material\nKd 0.50 0.47 0.42\nKa 0.50 0.47 0.42\n')
    with path.open('w') as file:
        file.write(f'mtllib {material.name}\nusemtl scene_material\n')
        for vertex in points:
            file.write('v {:.5f} {:.5f} {:.5f}\n'.format(*vertex))
        for uv in uvs:
            file.write('vt {:.5f} {:.5f}\n'.format(*uv))
        for normal in normals:
            length = math.hypot(*normal) or 1.0
            file.write('vn {:.5f} {:.5f} {:.5f}\n'.format(*(axis/length for axis in normal)))
        file.write('s 1\n')
        for face in faces:
            indices = ' '.join(f'{index+1}/{index+1}/{index+1}' for index in face)
            file.write(f'f {indices}\n')


def shell(path, contours, closed=False, repeats=1):
    # Adjacent rings share topology. Duplicate the UV seam for a continuous wrap.
    points, uvs, faces = [], [], []
    width = len(contours[0]) + 1
    rim = [*contours[0], contours[0][0]]
    widths = [0.]
    for start, end in zip(rim, rim[1:]):
        widths.append(widths[-1] + math.dist(start[:2], end[:2]))
    bottom, top = contours[0][0][2], contours[-1][0][2]
    for ring in contours:
        for col, point in enumerate([*ring, ring[0]]):
            points.append(point)
            uvs.append((repeats * widths[col] / widths[-1],
                        max(0., min(1., (point[2] - bottom) / (top - bottom)))))
    for row in range(len(contours) - 1):
        for col in range(width - 1):
            a = row * width + col
            faces += [(a, a + 1, a + width + 1), (a, a + width + 1, a + width)]
    if closed:
        for offset, invert in ((0, True), (len(points) - width, False)):
            for col in range(1, width - 2):
                face = (offset, offset + col, offset + col + 1)
                faces.append(face[::-1] if invert else face)
    write_mesh(path, points, uvs, faces)


def rounded_cap(path, cap):
    half_x, half_y = cap['length'] / 2, cap['width'] / 2
    radius = cap['corner_radius']
    bevel = min(.09, cap['height'] / 5, radius / 3)
    rng = random.Random(14)
    outline = []
    for quadrant, (cx, cy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        for step in range(9):
            angle = (quadrant + step / 8) * math.pi / 2
            outline.append((cx, cy, math.cos(angle), math.sin(angle), rng.uniform(-.012, .012)))
    rings = []
    for height, inset in ((0, bevel), (bevel, 0),
                          (cap['height'] - bevel, 0), (cap['height'], bevel)):
        rings.append([(cx * (half_x - radius) + dx * (radius - inset),
                       cy * (half_y - radius) + dy * (radius - inset),
                       height + chip)
                      for cx, cy, dx, dy, chip in outline])
    shell(path, rings, closed=True, repeats=4)


def pile_profile(path, radius, length, damaged):
    rings = []
    for fraction in (0, .43, .55, .58, .65, .71, .75, .80, 1):
        ring = []
        for index in range(32):
            angle = index * math.tau / 32
            broken = damaged and .55 <= fraction <= .80 and 13 <= index <= 22
            recession = radius * (0.19 + .10 * math.sin(index * 5 + fraction * 31)) if broken else 0
            r = radius - recession
            ring.append((r * math.cos(angle), r * math.sin(angle), fraction * length))
        rings.append(ring)
    shell(path, rings)


def bed_height(x, y, river):
    edge = abs(y) - river['channel_width'] / 2 + .6 * math.sin(x * .37)
    rise = min(5.8, max(0.0, edge * 2.1))
    ripple = .06 * math.cos(x * 1.1 + y) + .07 * math.sin(x * .5 - y * .8)
    shelf = max(0.0, edge) * .16 * math.sin(x * 1.8 - y * 2)
    return -river['water_depth'] + rise + ripple + shelf


def terrain(path, river):
    points, uv, faces = [], [], []
    nx, ny = 65, 49
    for j in range(ny):
        y = river['width'] * (j / (ny - 1) - .5)
        for i in range(nx):
            x = river['length'] * (i / (nx - 1) - .5)
            points.append((x, y, bed_height(x, y, river)))
            uv.append((i / (nx - 1) * 7, j / (ny - 1) * 4))
    for j in range(ny - 1):
        for i in range(nx - 1):
            a = j * nx + i
            faces += [(a, a + 1, a + nx), (a + 1, a + nx + 1, a + nx)]
    write_mesh(path, points, uv, faces)


def add_bridge(world, config_path, assets):
    config = json.loads(config_path.read_text())
    river, cap, piles, pier, deck = (config[key] for key in ('river', 'cap', 'piles', 'pier', 'deck'))
    cap_z = cap['underside_z']
    margin = .23
    radius = piles['diameter'] / 2
    pile_bottom = -river['water_depth'] - margin
    pile_length = cap_z - pile_bottom + .06
    water_box = world.find(".//model[@name='water_surface']//size")
    water_box.text = f"{river['length']} {river['width']} 0.015"
    world.find('include/pose').text = ' '.join(map(str, config['rov_spawn']))

    concrete = assets / 'concrete.png'
    wet = assets / 'concrete_waterline.png'
    bed = assets / 'riverbed.png'
    texture(concrete, (153, 139, 121), 81, concrete=True)
    texture(wet, (144, 132, 112), 44, concrete=True, growth=1.3)
    texture(bed, (112, 94, 70), 60)
    ground = assets / 'riverbed.obj'
    terrain(ground, river)
    cap_mesh = assets / 'rounded_cap.obj'
    rounded_cap(cap_mesh, cap)
    piles_mesh = [assets / 'concrete_pile.obj', assets / 'spalled_pile.obj']
    for damaged, path in enumerate(piles_mesh):
        pile_profile(path, radius, pile_length, bool(damaged))

    site = child(world, 'model', name='cau_moi')
    child(site, 'static', 'true')
    bridge = child(site, 'link', name='bridge_structure')
    landscape = child(site, 'link', name='river_landscape')
    solid(landscape, 'channel_and_banks', 'mesh', ground, color=(.52, .44, .33), texture=bed)
    solid(bridge, 'rounded_pile_cap', 'mesh', cap_mesh, (0, 0, cap_z, 0, 0, 0),
          color=(.46, .40, .32), texture=wet)
    pier_base = cap_z + cap['height']
    pier_top = pier_base + pier['height']
    solid(bridge, 'rectangular_concrete_pier', 'box',
          (pier['length'], pier['width'], pier['height']),
          (0, 0, (pier_base + pier_top) / 2, 0, 0, 0), color=(.52, .43, .35), texture=concrete)
    solid(bridge, 'bearing_head', 'box', (pier['length'] + .46, pier['width'] + .38, .50),
          (0, 0, pier_top, 0, 0, 0), color=(.56, .45, .35), texture=concrete)
    for index in range(deck['girder_count']):
        x = deck['width'] * ((index + .5) / deck['girder_count'] - .5)
        color = (.43 + .04 * (index % 2), .38, .30)
        solid(bridge, f'girder_web_{index}', 'box', (.24, river['width'], .65),
              (x, 0, pier_top + .50, 0, 0, 0), color=color)
        solid(bridge, f'girder_flange_{index}', 'box', (.46, river['width'], .18),
              (x, 0, pier_top + .26, 0, 0, 0), color=(.48, .40, .32))
    slab_z = pier_top + .82 + deck['thickness'] / 2
    solid(bridge, 'deck', 'box', (deck['width'], river['width'], deck['thickness']),
          (0, 0, slab_z, 0, 0, 0), color=(.39, .36, .33))
    for side in (-1, 1):
        bearing_y = side * (river['width'] / 2 - .72)
        foot = bed_height(0, bearing_y, river) - .65
        abutment_height = pier_top + .17 - foot
        solid(bridge, f'abutment_{side}', 'box', (deck['width'] + .30, 1.44, abutment_height),
              (0, bearing_y, foot + abutment_height / 2, 0, 0, 0),
              color=(.54, .48, .40), texture=concrete)
        solid(bridge, f'parapet_{side}', 'box', (.24, river['width'], .63),
              (side * (deck['width'] / 2 - .18), 0, slab_z + deck['thickness'] / 2 + .315, 0, 0, 0),
              color=(.56, .52, .46))

    for row in range(piles['rows']):
        y = (row - (piles['rows'] - 1) / 2) * piles['row_spacing']
        for col in range(piles['per_row']):
            x = (col - (piles['per_row'] - 1) / 2) * piles['pitch']
            name = f'pile_{row+1}_{col+1}'
            damaged = (row, col) in ((0, 1), (0, 2), (1, 3))
            solid(bridge, name, 'mesh', piles_mesh[damaged], (x, y, pile_bottom, 0, 0, 0),
                  color=(.44, .41, .35), texture=wet, collision=False)
            proxy = child(bridge, 'collision', name=f'{name}_proxy')
            child(proxy, 'pose', (x, y, pile_bottom + pile_length / 2, 0, 0, 0))
            cylinder = child(child(proxy, 'geometry'), 'cylinder')
            child(cylinder, 'radius', radius)
            child(cylinder, 'length', pile_length)
            if damaged:
                for bar, angle in enumerate((2.78, 3.19, 3.60, 4.00)):
                    r = radius * .88
                    solid(bridge, f'{name}_steel_{bar}', 'cylinder', (.012, pile_length * .21),
                          (x+r*math.cos(angle), y+r*math.sin(angle), pile_bottom+pile_length*.675,
                           0, 0, 0), color=(.30, .13, .07), collision=False, decorative=True)

    rng = random.Random(128)
    for side in (-1, 1):
        for index in range(23):
            x = rng.uniform(-river['length'] * .47, river['length'] * .47)
            y = side * (river['width'] * .5 - rng.uniform(.25, 1.45))
            z = bed_height(x, y, river)
            if z < .25:
                continue
            sizes = (rng.uniform(.18, .54), rng.uniform(.15, .42), rng.uniform(.12, .31))
            tone = rng.uniform(.22, .38)
            solid(landscape, f'bank_stone_{side}_{index}', 'ellipsoid', sizes,
                  (x, y, z + .05, 0, rng.uniform(-.25, .25), rng.uniform(0, math.tau)),
                  color=(tone, tone * .94, tone * .85), collision=False, decorative=True)
        for index in range(15):
            x = river['length'] * ((index + .5) / 15 - .5) + rng.uniform(-1.45, 1.45)
            y = side * (river['width']/2 - rng.uniform(.3, 1.1))
            if abs(x) < deck['width'] / 2 + 1.0:
                continue
            z = bed_height(x, y, river)
            height = rng.uniform(2.0, 3.8)
            name = f'tree_{side}_{index}'
            solid(landscape, name, 'cylinder', (.09, height+.5),
                  (x,y,z+(height-.5)/2,0,0,0), color=(.26,.20,.13), collision=False, decorative=True)
            for branch in range(3):
                solid(landscape, f'{name}_crown_{branch}', 'ellipsoid',
                      (rng.uniform(.9,1.65),rng.uniform(.9,1.6),rng.uniform(.65,1.25)),
                      (x+rng.uniform(-.8,.8),y+rng.uniform(-.8,.8),z+height+branch*.39,0,0,0),
                      color=(.14+branch*.035,.25+branch*.065,.105), collision=False, decorative=True)


def bridge_gui(share, assets):
    """Use the normal controls and an overview camera for the survey world."""
    original = (share / 'worlds' / 'rov2_gui.config').read_text().split('?>', 1)[1]
    config = ET.fromstring(f'<config>{original}</config>')
    config.find("plugin[@filename='MinimalScene']/camera_pose").text = '-14 -16 9 0 0.38 0.85'
    plugin = child(config, 'plugin', filename='CameraTracking', name='Camera tracking')
    gui = child(plugin, 'gz-gui')
    for key, value, kind in (('state', 'floating', 'string'), ('showTitleBar', 'false', 'bool'),
                             ('width', '5', 'double'), ('height', '5', 'double')):
        child(gui, 'property', value, key=key, type=kind)
    output = assets / 'bridge_gui.config'
    output.write_text('<?xml version="1.0"?>\n' + '\n'.join(
        ET.tostring(element, encoding='unicode') for element in config))
    return str(output)
