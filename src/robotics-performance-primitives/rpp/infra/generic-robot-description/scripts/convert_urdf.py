#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Resolves package:// and file:// URIs in a URDF for PyBullet.

Collada (.dae) and STL (.stl) meshes are converted to OBJ with trimesh, and
multi-material OBJ files are packed into single-material atlases, because
PyBullet only renders the first material of an OBJ. The resolved URDF is written
to the requested output file. Converted meshes are written next to the URDF, or
into the generic_robot_description share when the package path is read-only.
"""

import argparse
import hashlib
import os
import shutil
import subprocess
import tempfile
import warnings
import xml.etree.ElementTree as ET
from pathlib import Path

# Suppress warnings (e.g. scipy/numpy version mismatch) before importing
# trimesh, so that nothing leaks to stderr and breaks ros2 launch Command.
warnings.filterwarnings('ignore')

import numpy as np  # noqa: E402
import trimesh  # noqa: E402


def _file_md5(path):
    """Compute MD5 hex digest of a file's contents.  Returns '' if unreadable."""
    try:
        h = hashlib.md5(usedforsecurity=False)
        with open(path, 'rb') as f:
            for chunk in iter(lambda: f.read(65536), b''):
                h.update(chunk)
        return h.hexdigest()
    except Exception:
        return ''


def _get_mtl_dependencies(obj_path):
    """List the MTL file and the texture files that an OBJ depends on.

    Args:
        obj_path: OBJ file to inspect.

    Returns:
        Absolute paths of the MTL file and of its textures that exist on disk.
    """
    deps = []
    obj_dir = os.path.dirname(os.path.abspath(obj_path))
    try:
        with open(obj_path) as f:
            for line in f:
                if line.startswith('mtllib '):
                    mtl_name = line.strip().split(None, 1)[1]
                    mtl_path = os.path.join(obj_dir, mtl_name)
                    if os.path.isfile(mtl_path):
                        deps.append(mtl_path)
                        # Parse MTL for texture map references
                        with open(mtl_path) as mf:
                            for mline in mf:
                                mline = mline.strip()
                                if mline.startswith(('map_Kd', 'map_Ks', 'map_Ka',
                                                     'map_Bump', 'map_bump', 'bump',
                                                     'map_d', 'map_Ns', 'map_Pr',
                                                     'map_Pm', 'norm')):
                                    # Texture filename is the last token
                                    # (skip any MTL options like -s, -o, etc.)
                                    tex_name = mline.split()[-1]
                                    tex_path = os.path.join(obj_dir, tex_name)
                                    if os.path.isfile(tex_path):
                                        deps.append(tex_path)
                    break  # Only one mtllib per OBJ
    except Exception:
        pass
    return deps


# Bump when the conversion output changes so stale /tmp caches are regenerated.
CONVERTER_CACHE_VERSION = "5"

# PyBullet gives a link without an inertial element a mass of 1 kg. Such a link is a frame, so
# it gets this negligible mass and inertia instead.
FRAME_MASS_KG = 1.0e-3
FRAME_INERTIA = 1.0e-7


def _hash_mesh_dependencies(urdf_content, urdf_dir):
    """Hashes the mesh files a URDF references, with their MTL and textures.

    The cache is invalidated when any mesh asset changes, even when the URDF
    file itself is unchanged.
    """
    mesh_hashes = []
    for line in urdf_content.split('\n'):
        if 'filename="' not in line:
            continue
        mesh_ref = line.split('filename="')[1].split('"')[0]
        if not mesh_ref:
            continue
        mesh_abs = mesh_ref if os.path.isabs(mesh_ref) else os.path.join(urdf_dir, mesh_ref)
        if not os.path.isfile(mesh_abs):
            continue
        # Hash the mesh file itself
        mesh_hashes.append(mesh_abs + ':' + _file_md5(mesh_abs))
        # For OBJ files, also hash MTL + texture dependencies
        if mesh_abs.lower().endswith('.obj'):
            for dep in _get_mtl_dependencies(mesh_abs):
                mesh_hashes.append(dep + ':' + _file_md5(dep))
    return hashlib.sha256('\n'.join(sorted(mesh_hashes)).encode()).hexdigest()


def _cache_paths(urdf_file):
    """Build the cache directory and file paths for a URDF file."""
    base_cache = os.path.join(tempfile.gettempdir(), "urdf_conversion_cache")
    os.makedirs(base_cache, exist_ok=True)
    key = hashlib.sha256(os.path.abspath(urdf_file).encode()).hexdigest()[:16]
    entry_dir = os.path.join(base_cache, key)
    return (entry_dir,
            os.path.join(entry_dir, "source_hash.txt"),
            os.path.join(entry_dir, "resolved.urdf"))


_SWATCH_SIZE = 8


def _material_image(material):
    """Return the diffuse/base-colour texture of a trimesh material, or None."""
    if material is None:
        return None
    for attr in ('image', 'baseColorTexture'):
        image = getattr(material, attr, None)
        if image is not None:
            return image
    return None


def _as_textured(geom):
    """Give a geometry TextureVisuals: its own texture+UVs, or a flat-colour swatch."""
    from PIL import Image

    visual = geom.visual
    material = getattr(visual, 'material', None)
    image = _material_image(material)
    uv = getattr(visual, 'uv', None)
    if image is not None and uv is not None and len(uv) == len(geom.vertices):
        image = image.convert('RGBA')
        uv = np.asarray(uv, dtype=float)
    else:
        if material is not None and hasattr(material, 'main_color'):
            color = material.main_color
        elif getattr(visual, 'kind', None) is not None:
            color = visual.main_color
        else:
            color = (255, 255, 255, 255)
        image = Image.new('RGBA', (_SWATCH_SIZE, _SWATCH_SIZE), tuple(int(c) for c in color))
        uv = np.full((len(geom.vertices), 2), 0.5)
    # White Kd: the texture carries the colour (Kd multiplies it in PyBullet and pyrender).
    geom.visual = trimesh.visual.TextureVisuals(
        uv=uv,
        material=trimesh.visual.material.SimpleMaterial(
            image=image, diffuse=[255, 255, 255, 255], ambient=[255, 255, 255, 255],
            specular=[20, 20, 20, 255]))
    return geom


def _export_textured_obj(mesh, dst):
    """Write OBJ + MTL + PNG named after dst so outputs in one directory never collide."""
    name = os.path.splitext(os.path.basename(dst))[0]
    out_dir = os.path.dirname(dst)
    text, assets = trimesh.exchange.obj.export_obj(
        mesh, include_normals=True, return_texture=True, mtl_name=name + '.mtl')
    renames = {old: name + os.path.splitext(old)[1]
               for old in assets if not old.endswith('.mtl')}
    for old, data in assets.items():
        if old.endswith('.mtl'):
            data = data.decode()
            for src_name, dst_name in renames.items():
                data = data.replace(src_name, dst_name)
            data = data.encode()
        with open(os.path.join(out_dir, renames.get(old, old)), 'wb') as f:
            f.write(data)
    with open(dst, 'w') as f:
        f.write(text)


def _convert_mesh_to_obj(src, dst):
    """Convert a mesh to a single-material textured OBJ (OBJ + MTL + PNG).

    Textured parts keep their UV-mapped images and flat-coloured parts become colour swatches,
    all packed into one texture atlas. PyBullet only uses the first material (map_Kd) of an OBJ
    and ignores vertex colours, so this is the one format that renders the same in PyBullet,
    pyrender and RViz. Colourless meshes (STL) are exported as plain geometry.

    Returns True on success, False on failure.
    """
    try:
        # colcon --symlink-install links each mesh file individually; trimesh only finds the
        # MTL/texture siblings next to the real file.
        loaded = trimesh.load(os.path.realpath(src))
        os.makedirs(os.path.dirname(dst), exist_ok=True)

        geoms = loaded.dump() if isinstance(loaded, trimesh.Scene) else [loaded]
        geoms = [g for g in geoms if isinstance(g, trimesh.Trimesh) and len(g.faces)]
        if not geoms:
            raise ValueError('no triangle geometry')
        if all(getattr(g.visual, 'kind', None) is None for g in geoms):
            trimesh.util.concatenate(geoms).export(dst, file_type='obj')
            return True

        mesh = trimesh.util.concatenate([_as_textured(g) for g in geoms])
        # concatenate() replaces the white material of the parts with trimesh's default (Kd 0.4),
        # which darkens the whole atlas in PyBullet. The colours are in the texture,
        # so Kd stays white.
        mesh.visual.material.diffuse = np.array([255, 255, 255, 255], dtype=np.uint8)
        mesh.visual.material.ambient = np.array([255, 255, 255, 255], dtype=np.uint8)
        _export_textured_obj(mesh, dst)
        return True
    except Exception as exc:
        print(f"ERROR: mesh conversion failed {src} → {dst}: {exc}")
        return False


def _ros2_share(package_name: str) -> str:
    """Return the share directory of a ROS 2 package, or '' when unknown."""
    try:
        result = subprocess.run(
            ['ros2', 'pkg', 'prefix', package_name, '--share'],
            capture_output=True, text=True, check=False,
        )
    except OSError:
        return ''
    return result.stdout.strip()


def _filename_attribute(line: str) -> str:
    """Return the value of the first filename attribute on a URDF line."""
    return line.split('filename="')[1].split('"')[0]


def _resolve_in(urdf_dir: str, name: str) -> str:
    """Resolve a mesh path against the URDF directory unless it is absolute."""
    return name if os.path.isabs(name) else os.path.join(urdf_dir, name)


def _copy_mesh_files(source_dir: str, target_dir: str) -> None:
    """Copy the visible entries of source_dir into target_dir, like `cp -r src/*`."""
    target = Path(target_dir)
    target.mkdir(parents=True, exist_ok=True)
    source = Path(source_dir)
    if not source.is_dir():
        return
    for entry in source.iterdir():
        if entry.name.startswith('.'):
            continue
        if entry.is_dir():
            shutil.copytree(entry, target / entry.name, dirs_exist_ok=True)
        else:
            shutil.copy(entry, target / entry.name)


def _give_frames_inertia(urdf: str) -> str:
    """Adds a negligible inertial element to each link that has none.

    Without it PyBullet gives a massless frame 1 kg, so the simulated robot is heavier than the
    arm and its gravity torques exceed the joint limits.
    """
    root = ET.fromstring(urdf)  # nosec B314
    for link in root.iter('link'):
        if link.find('inertial') is not None:
            continue
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'origin', xyz='0 0 0', rpy='0 0 0')
        ET.SubElement(inertial, 'mass', value=str(FRAME_MASS_KG))
        ET.SubElement(inertial, 'inertia', ixx=str(FRAME_INERTIA), iyy=str(FRAME_INERTIA),
                      izz=str(FRAME_INERTIA), ixy='0', ixz='0', iyz='0')
    return ET.tostring(root, encoding='unicode')


def _redirect_to_generic_share(urdf: str, package_path: str) -> str:
    """Points a read-only package path at a writable copy in generic_robot_description."""
    print(f'WARNING: No write permissions to the package path: {package_path}')
    print('WARNING: Saving converted meshes to generic_robot_description/meshes')
    generic_share = _ros2_share('generic_robot_description')
    urdf = urdf.replace(package_path, generic_share)
    _copy_mesh_files(os.path.join(package_path, 'meshes'),
                     os.path.join(generic_share, 'meshes'))
    return urdf


def _resolve_package_uris(urdf: str, suppress_output: bool) -> str:
    """Replace package:// URIs with the share directories of their packages."""
    for line in [line for line in urdf.split('\n') if 'package://' in line]:
        rest = line.split('package://')[1]
        package_name = rest.split('/')[0]
        package_path = _ros2_share(package_name)
        if not package_path:
            print(f'WARNING: cannot resolve package {package_name}; leaving its URI as is')
            continue
        urdf = urdf.replace(f'package://{package_name}/', package_path + '/')
        if not suppress_output:
            resolved = os.path.join(package_path, rest.partition('/')[2])
            print(f'Resolved package URI: {line} -> {resolved}')
        if not os.access(package_path, os.W_OK):
            urdf = _redirect_to_generic_share(urdf, package_path)
    return urdf


def _convert_mesh_references(
    urdf: str,
    urdf_dir: str,
    extensions: tuple[str, ...],
    fallback_message: str,
    suppress_output: bool,
) -> str:
    """Replace URDF mesh references with OBJ files converted from them.

    Args:
        urdf: URDF text to rewrite.
        urdf_dir: Directory that relative mesh paths are resolved against.
        extensions: Lower- and upper-case extensions to convert, e.g. ('.dae', '.DAE').
        fallback_message: Printed when a conversion fails and the reference is kept.
        suppress_output: Skips progress messages when True.

    Returns:
        The rewritten URDF text.
    """
    for line in [line for line in urdf.split('\n') if any(e in line for e in extensions)]:
        if 'filename="' not in line:
            continue
        mesh_file = _filename_attribute(line)
        obj_file = mesh_file
        for extension in extensions:
            obj_file = obj_file.replace(extension, '.obj')
        if not suppress_output:
            print(f'Converting {mesh_file} ===> {obj_file}')
        if _convert_mesh_to_obj(_resolve_in(urdf_dir, mesh_file), _resolve_in(urdf_dir, obj_file)):
            urdf = urdf.replace(mesh_file, obj_file)
        else:
            print(fallback_message)
    return urdf


def _declares_mtl(obj_path: str) -> bool:
    """Return True when an existing OBJ file references an external MTL file."""
    if not os.path.isfile(obj_path):
        return False
    try:
        with open(obj_path) as fobj:
            head = fobj.read(1024)
    except Exception:
        return False
    return 'mtllib' in head


def _repack_obj_references(
    urdf: str, urdf_dir: str, baked_dir: str, suppress_output: bool
) -> str:
    """Packs multi-material OBJ references into single-material atlas OBJs.

    OBJ files whose textures already resolve next to them are referenced by their
    real path instead. Source meshes are never modified.

    Args:
        urdf: URDF text to rewrite.
        urdf_dir: Directory that relative mesh paths are resolved against.
        baked_dir: Directory that receives the packed OBJ files.
        suppress_output: Skips progress messages when True.

    Returns:
        The rewritten URDF text.
    """
    obj_lines = [line for line in urdf.split('\n')
                 if ('.obj' in line or '.OBJ' in line) and 'filename="' in line]
    for line in obj_lines:
        obj_file = _filename_attribute(line)
        obj_abs = _resolve_in(urdf_dir, obj_file)
        if not _declares_mtl(obj_abs):
            continue
        if any(not dep.lower().endswith('.mtl') for dep in _get_mtl_dependencies(obj_abs)):
            real_obj = os.path.realpath(obj_abs)
            if not suppress_output:
                print(f'Keeping textured OBJ {obj_file} ===> {real_obj}')
            urdf = urdf.replace(obj_file, real_obj)
            continue

        # The hash prefix avoids basename collisions across packages.
        name_hash = hashlib.sha256(obj_abs.encode()).hexdigest()[:8]
        baked_obj = os.path.join(baked_dir, f'{name_hash}_{os.path.basename(obj_file)}')
        if not suppress_output:
            print(f'Packing materials {obj_file} ===> {baked_obj}')
        if _convert_mesh_to_obj(obj_abs, baked_obj):
            urdf = urdf.replace(obj_file, baked_obj)
        else:
            print(f'Keeping original OBJ reference: {obj_file}')
    return urdf


def _conversion_hash(urdf: str, urdf_dir: str) -> str:
    """Hashes the converter version, the URDF text and every referenced mesh asset."""
    urdf_hash = hashlib.sha256(urdf.encode()).hexdigest()
    mesh_hash = _hash_mesh_dependencies(urdf, urdf_dir)
    return hashlib.sha256((CONVERTER_CACHE_VERSION + urdf_hash + mesh_hash).encode()).hexdigest()


def _missing_mesh_files(urdf: str, base_dir: str) -> list[str]:
    """List the mesh files referenced by a URDF that are missing on disk.

    Args:
        urdf: URDF text whose mesh references are checked.
        base_dir: Directory that relative mesh paths are resolved against.

    Returns:
        The referenced paths that do not exist.
    """
    missing = []
    for line in urdf.split('\n'):
        if 'filename="' not in line:
            continue
        mesh_path = _filename_attribute(line)
        if mesh_path and not os.path.exists(_resolve_in(base_dir, mesh_path)):
            missing.append(mesh_path)
    return missing


def _restore_cached_conversion(
    urdf_file: str,
    output_file: str,
    current_hash: str,
    hash_file: str,
    cached_resolved: str,
) -> bool:
    """Copy a previous conversion to output_file when it is still valid.

    Returns:
        True when the cached URDF was used, False when conversion must run.
    """
    if not (os.path.exists(hash_file) and os.path.exists(cached_resolved)):
        return False
    try:
        with open(hash_file) as hf:
            if hf.read().strip() != current_hash:
                return False
        missing = _missing_mesh_files(
            Path(cached_resolved).read_text(),
            os.path.dirname(os.path.abspath(output_file)),
        )
        if missing:
            print(f'Cache invalidated: {len(missing)} mesh file(s) missing on disk:')
            for mesh in missing[:5]:
                print(f'  - {mesh}')
            return False
        shutil.copyfile(cached_resolved, output_file)
        print(f'Using cached conversion for {urdf_file} -> {output_file}')
        return True
    except Exception as e:
        print(f'Cache read failed, continuing without cache: {e}')
        return False


def _write_cache(
    entry_dir: str, hash_file: str, cached_resolved: str, output_file: str, current_hash: str
) -> None:
    """Store the conversion result so the next run can reuse it."""
    try:
        os.makedirs(entry_dir, exist_ok=True)
        with open(hash_file, 'w') as hf:
            hf.write(current_hash)
        shutil.copyfile(output_file, cached_resolved)
        print(f'Cached conversion at {cached_resolved}')
    except Exception as e:
        print(f'Failed to write cache: {e}')


def resolve_uris(urdf_file: str, output_file: str, suppress_output: bool = False) -> None:
    """Write a URDF whose URIs and mesh references are usable by PyBullet.

    Args:
        urdf_file: Input URDF file.
        output_file: Path of the resolved URDF to write.
        suppress_output: Skips progress messages when True.
    """
    urdf = Path(urdf_file).read_text()
    urdf_dir = os.path.dirname(os.path.abspath(urdf_file))
    current_hash = _conversion_hash(urdf, urdf_dir)
    entry_dir, hash_file, cached_resolved = _cache_paths(urdf_file)
    if _restore_cached_conversion(urdf_file, output_file, current_hash, hash_file,
                                  cached_resolved):
        return

    urdf = _resolve_package_uris(urdf, suppress_output)
    urdf = urdf.replace('file://', '')
    urdf = _convert_mesh_references(
        urdf, urdf_dir, ('.dae', '.DAE'),
        'Keeping original DAE file in URDF.', suppress_output)
    # Some mesh loaders do not parse STL meshes, so they are converted as well.
    urdf = _convert_mesh_references(
        urdf, urdf_dir, ('.stl', '.STL'),
        'Keeping original STL reference in URDF.', suppress_output)
    urdf = _repack_obj_references(urdf, urdf_dir, os.path.join(entry_dir, 'meshes'),
                                  suppress_output)

    urdf = _give_frames_inertia(urdf)
    Path(output_file).write_text(urdf)
    print(f'Wrote resolved URDF to {output_file}')
    _write_cache(entry_dir, hash_file, cached_resolved, output_file, current_hash)


def main() -> None:
    """Parse the command line and resolves the given URDF."""
    parser = argparse.ArgumentParser(
        description='Resolve package:// and file:// URIs in a URDF file')
    parser.add_argument('urdf_file', type=str, help='Input URDF file')
    parser.add_argument('output_file', type=str, help='Output file')
    parser.add_argument('--suppress_output', action='store_true', help='Suppress output')
    args = parser.parse_args()
    resolve_uris(args.urdf_file, args.output_file, args.suppress_output)


if __name__ == '__main__':
    main()
