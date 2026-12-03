"""Check the staged female mesh and material data without Unreal or Blender."""

from argparse import ArgumentParser
from collections import Counter
import json
import math
import mmap
from pathlib import Path
import struct


def resolve_member(root, member):
    if not isinstance(member, str) or not member:
        raise ValueError(f'Invalid asset reference: {member!r}')
    path = root.joinpath(member).resolve(strict=True)
    if not path.is_relative_to(root) or not path.is_file():
        raise ValueError(f'Asset is outside the output directory or not a regular file: {member}')
    return path


def inspect_mesh(path, slots):
    with path.open('rb') as handle, mmap.mmap(handle.fileno(), length=0, access=mmap.ACCESS_READ) as data:
        view = memoryview(data)
        try:
            magic, vertices, triangles = struct.unpack_from('<4sII', view)
            triangle_offset = 12 + 32 * vertices
            if magic != b'ANM1' or not vertices or not triangles or len(view) != triangle_offset + 16 * triangles:
                raise ValueError(f'Unexpected mesh format or truncated data: {path}')
            with view[12:triangle_offset] as vertex_data:
                for index, row in enumerate(struct.iter_unpack('<8f', vertex_data)):
                    if not all(map(math.isfinite, row)):
                        raise ValueError(f'Invalid vertex attributes: {path} row {index}')
                    length_squared = row[3] ** 2 + row[4] ** 2 + row[5] ** 2
                    if abs(length_squared - 1) > 0.001:
                        raise ValueError(f'Non-unit normal: {path} row {index}')
            with view[triangle_offset:] as triangle_data:
                for index, (a, b, c, slot) in enumerate(struct.iter_unpack('<IIII', triangle_data)):
                    if max(a, b, c) >= vertices or slot >= slots:
                        raise ValueError(f'Mesh index or material slot out of bounds: {path} row {index}')
        finally:
            view.release()
    return vertices, triangles


def verify(root):
    root = root.resolve(strict=True)
    manifest = json.loads((root / 'anatomy.json').read_text(encoding='utf-8'))
    if manifest['version'] != 1 or manifest['coordinates'] != 'blender_meters':
        raise ValueError('Unsupported anatomy schema or coordinate system')
    materials = manifest['materials']
    layers = {layer['id'] for layer in manifest['layers']}
    files = set()
    identifiers = set()
    texture_files = set()
    approximate_layers = set()
    approximate_kinds = {'fill', 'marrow'}
    kinds = Counter()
    triangle_total = 0
    for part in manifest['parts']:
        identifier = part['id']
        file = resolve_member(root, part['file'])
        if identifier in identifiers or file in files:
            raise ValueError(f'Duplicate part identifier or data file: {identifier}')
        identifiers.add(identifier)
        files.add(file)
        if part['layer'] not in layers or part['kind'] not in {'skin', 'sheet', 'open', 'solid'} | approximate_kinds:
            raise ValueError(f'Unknown layer or topology type: {identifier}')
        if part['kind'] in approximate_kinds:
            if not part.get('approximate'):
                raise ValueError(f'Approximation is missing its label: {identifier}')
            approximate_layers.add(part['layer'])
        kinds[part['kind']] += 1
        slots = part['materials']
        if not slots or any(material not in materials for material in slots):
            raise ValueError(f'Missing material: {identifier}')
        vertices, triangles = inspect_mesh(file, len(slots))
        if vertices != part['vertices'] or triangles != part['triangles']:
            raise ValueError(f'Manifest mesh counts do not match binary: {identifier}')
        triangle_total += triangles
        if part.get('volume_file'):
            wall = resolve_member(root, part['volume_file'])
            _, wall_triangles = inspect_mesh(wall, len(slots))
        if part['kind'] == 'skin' and (not part.get('volume_file') or
                                      wall_triangles <= triangles or not 0 < part['thickness_m'] < 0.01):
            raise ValueError(f'Invalid inward skin layer: {identifier}')
    for material in materials.values():
        color = material['base_color']
        if len(color) != 4 or not all(map(math.isfinite, color)):
            raise ValueError(f'Invalid linear RGBA values: {color}')
        for field in ('color', 'normal', 'opacity', 'bump', 'specular'):
            if field not in material:
                continue
            image = resolve_member(root, material[field])
            with image.open('rb') as handle:
                magic = handle.read(8)
            if magic != b'\x89PNG\r\n\x1a\n' and not magic.startswith(b'\xff\xd8\xff'):
                raise ValueError(f'Invalid texture file: {image}')
            texture_files.add(image)
    native_parts = len(identifiers) - sum(kinds[kind] for kind in approximate_kinds)
    if native_parts != 197 or kinds['skin'] != 1 or len(layers - approximate_layers) != 20:
        raise ValueError(f'Incomplete female model: {len(identifiers)} parts, {len(layers)} layers, {dict(kinds)}')
    print(f'Validated {len(identifiers)} parts, {len(layers)} layers, {triangle_total:,} triangles and {len(texture_files)} textures.')
    print('Topology categories:', dict(kinds))


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('output', nargs='?', type=Path, default=Path(__file__).resolve().parents[1] / 'AnatomyData')
    verify(parser.parse_args().output)
