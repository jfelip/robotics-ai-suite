# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Convert the Poly Haven (CC0) apple and banana into simulation meshes.

Inputs are the 1k glTF packages of ``food_apple_01`` and ``bananas`` from
https://polyhaven.com. The output meshes are Z-up, centred on their bounding
box (the convention of the object catalog) and scaled to the catalog sizes.
Collision geometry is a set of convex pieces.

Usage: prepare_food_assets.py <polyhaven_dir> <output_dir>
"""

from pathlib import Path
import sys

import numpy as np
from PIL import Image
import trimesh

APPLE_DIAMETER_M = 0.08
BANANA_LENGTH_M = 0.18
BANANA_SOURCE_MESH = 'mesh.011'
BANANA_COLLISION_PIECES = 3
# The apple is about 25 px across in the cameras: a 1k texture aliases into speckle there.
APPLE_TEXTURE_PIXELS = 64


def to_z_up(mesh: trimesh.Trimesh) -> trimesh.Trimesh:
    """Rotate a glTF (Y-up) mesh to Z-up."""
    mesh.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    return mesh


def center_and_scale(mesh: trimesh.Trimesh, scale: float) -> trimesh.Trimesh:
    """Scale uniformly and move the bounding-box centre to the origin."""
    mesh.apply_scale(scale)
    mesh.apply_translation(-mesh.bounds.mean(axis=0))
    return mesh


def convex_pieces(mesh: trimesh.Trimesh, count: int, axis: int) -> list[trimesh.Trimesh]:
    """Split a mesh into ``count`` slabs along ``axis`` and hull each one."""
    low, high = mesh.bounds[:, axis]
    edges = np.linspace(low, high, count + 1)
    pieces = []
    for start, end in zip(edges[:-1], edges[1:]):
        centers = mesh.triangles_center[:, axis]
        mask = (centers >= start) & (centers <= end)
        if mask.sum() >= 4:
            pieces.append(mesh.submesh([np.where(mask)[0]], append=True).convex_hull)
    return pieces


def downsample_texture(texture: Path, pixels: int) -> None:
    """Area-average a square texture to ``pixels`` square, so it does not alias at small sizes."""
    image = Image.open(texture).convert('RGB')
    image.resize((pixels, pixels), Image.Resampling.BOX).save(texture)


def export_visual(mesh: trimesh.Trimesh, directory: Path, name: str) -> None:
    mesh.export(directory / f'{name}.obj', include_texture=True, mtl_name=f'{name}.mtl')
    # trimesh writes a dark, shiny default material that dims the texture.
    material = directory / f'{name}.mtl'
    text = material.read_text()
    for key, value in (('Ka', '1 1 1'), ('Kd', '1 1 1'), ('Ks', '0.05 0.05 0.05')):
        text = '\n'.join(f'{key} {value}' if line.startswith(f'{key} ') else line
                         for line in text.splitlines())
    material.write_text(text + '\n')


def main(source: Path, output: Path) -> None:
    apple = trimesh.load(source / 'food_apple_01/food_apple_01.gltf', force='mesh')
    to_z_up(apple)
    scale = APPLE_DIAMETER_M / max(apple.extents[0], apple.extents[1])
    center_and_scale(apple, scale)
    apple_dir = output / 'apple'
    apple_dir.mkdir(parents=True, exist_ok=True)
    export_visual(apple, apple_dir, 'apple')
    downsample_texture(apple_dir / 'food_apple_01.png', APPLE_TEXTURE_PIXELS)
    apple.convex_hull.export(apple_dir / 'apple_collision.obj')
    print('apple extents', apple.extents.round(4).tolist())

    scene = trimesh.load(source / 'bananas/bananas.gltf')
    node = next(n for n in scene.graph.nodes_geometry
                if scene.graph[n][1] == BANANA_SOURCE_MESH)
    transform, geometry_name = scene.graph[node]
    banana = scene.geometry[geometry_name].copy()
    banana.apply_transform(transform)
    to_z_up(banana)
    # Long axis to X, curvature to Y, thickness to Z.
    extents = banana.extents
    long_axis = int(np.argmax(extents))
    if long_axis != 0:
        angle = np.pi / 2 if long_axis == 1 else 0.0
        banana.apply_transform(trimesh.transformations.rotation_matrix(angle, [0, 0, 1]))
    center_and_scale(banana, BANANA_LENGTH_M / banana.extents[0])
    banana_dir = output / 'banana'
    banana_dir.mkdir(parents=True, exist_ok=True)
    export_visual(banana, banana_dir, 'banana')
    # Give the texture a descriptive name.
    (banana_dir / 'Material.008.png').rename(banana_dir / 'banana_diffuse.png')
    mtl = banana_dir / 'banana.mtl'
    mtl.write_text(mtl.read_text().replace('Material.008.png', 'banana_diffuse.png'))
    for index, piece in enumerate(convex_pieces(banana, BANANA_COLLISION_PIECES, axis=0)):
        piece.export(banana_dir / f'banana_collision_{index}.obj')
    print('banana extents', banana.extents.round(4).tolist())


if __name__ == '__main__':
    main(Path(sys.argv[1]), Path(sys.argv[2]))
