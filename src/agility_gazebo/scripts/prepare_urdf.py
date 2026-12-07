#!/usr/bin/env python3

import argparse
import xml.etree.ElementTree as ET

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import hashlib
import math
import numpy as np
import trimesh

from urllib.parse import urlparse, unquote

def fix_head_inertia(root):
    """
    Add missing inertial properties using the
    OpenFleX MuJoCo reference model.
    """

    head_links = [
        'head_pitch_link',
        'head_yaw_link'
    ]

    for name in head_links:

        link = root.find(f"./link[@name='{name}']")

        if link is None:
            raise RuntimeError(f'Link not found: {name}')

        if link.find('inertial') is not None:
            continue

        inertial = ET.SubElement(link, 'inertial')

        ET.SubElement(inertial, 'origin', {
            'xyz': '0 0 0',
            'rpy': '0 0 0'
        })

        ET.SubElement(inertial, 'mass', {
            'value': '0.5'
        })

        ET.SubElement(inertial, 'inertia', {
            'ixx': '0.002',
            'ixy': '0.0',
            'ixz': '0.0',
            'iyy': '0.002',
            'iyz': '0.0',
            'izz': '0.002'
        })

        print(f'[FIX] Added inertia: {name}')


def remove_real_hardware(root):
    """
    Remove original ros2_control hardware interfaces.
    Simulated interfaces will be added later.
    """

    for control in root.findall('ros2_control'):

        name = control.get('name')

        root.remove(control)

        print(f'[REMOVE] Hardware interface: {name}')


def resolve_mesh_paths(root):
    """
    Convert package:// mesh references into
    absolute file paths.
    """

    count = 0

    for mesh in root.iter('mesh'):

        filename = mesh.get('filename', '')

        if not filename.startswith('package://'):
            continue

        relative_uri = filename.removeprefix('package://')

        package, relative_path = relative_uri.split('/', 1)

        package_dir = Path(
            get_package_share_directory(package)
        )

        mesh_path = (
            package_dir / relative_path
        ).resolve()

        if not mesh_path.is_file():
            raise FileNotFoundError(
                f'Mesh not found: {mesh_path}'
            )

        mesh.set('filename', mesh_path.as_uri())

        count += 1

    print(f'[FIX] Resolved {count} mesh references')

def fix_negative_collision_scales(root, output_dir):
    """
    Bake negative collision mesh scales into mesh vertices
    to ensure compatibility with the DART physics engine.
    """

    mesh_dir = Path(output_dir) / 'generated_meshes'
    mesh_dir.mkdir(parents=True, exist_ok=True)

    corrected = 0
    generated = {}

    for link in root.findall('link'):

        for collision in link.findall('collision'):

            mesh_element = collision.find('geometry/mesh')

            if mesh_element is None:
                continue

            scale = [
                float(value)
                for value in mesh_element.get(
                    'scale', '1 1 1'
                ).split()
            ]

            if len(scale) != 3 or any(
                value == 0 or not math.isfinite(value)
                for value in scale
            ):
                raise ValueError(
                    f'Invalid scale in {link.get("name")}: {scale}'
                )

            if all(value > 0 for value in scale):
                continue

            # Resolve the original mesh path
            filename = mesh_element.get('filename')
            parsed = urlparse(filename)

            if parsed.scheme == 'file':
                original_path = Path(unquote(parsed.path))
            elif not parsed.scheme:
                original_path = Path(filename)
            else:
                raise ValueError(
                    f'Unsupported mesh URI: {filename}'
                )

            original_path = original_path.resolve()

            if not original_path.is_file():
                raise FileNotFoundError(original_path)

            # Reuse meshes with identical transformations
            key = (str(original_path), tuple(scale))

            if key not in generated:

                digest = hashlib.sha256(
                    repr(key).encode()
                ).hexdigest()[:12]

                new_path = mesh_dir / (
                    f'{original_path.stem}_{digest}.stl'
                )

                geometry = trimesh.load(
                    str(original_path),
                    force='mesh',
                    process=False
                )

                if (
                    not isinstance(geometry, trimesh.Trimesh)
                    or len(geometry.faces) == 0
                ):
                    raise RuntimeError(
                        f'Invalid mesh: {original_path}'
                    )

                # Apply the complete scale, including reflection
                transform = np.diag([
                    scale[0],
                    scale[1],
                    scale[2],
                    1.0
                ])

                geometry.apply_transform(transform)

                geometry.export(str(new_path))

                generated[key] = new_path

                print(f'[MESH] Generated: {new_path.name}')

            new_path = generated[key]

            # Scale is already incorporated into the vertices
            mesh_element.set(
                'filename',
                new_path.resolve().as_uri()
            )

            mesh_element.set('scale', '1 1 1')

            corrected += 1

            print(
                f'[FIX] Collision: {link.get("name")} '
                f'{scale} -> [1, 1, 1]'
            )

    print('\n===== COLLISION MESH CORRECTION =====')
    print(f'Corrected references: {corrected}')
    print(f'Generated mesh files: {len(generated)}')



def relax_zero_limits(root):
    """
    Joints start at 0. When 0 is also a joint limit (fingers, arm
    joint4), DART's limit constraint can catch the joint a hair past
    the limit after the model settles, and while a limit is active it
    overrides the velocity servo, freezing the joint for good. Move
    such limits slightly away from 0 so the rest position (and the
    nominal "closed" command 0) stay strictly inside the range.
    """

    margins = {'prismatic': 0.001, 'revolute': 0.01}
    relaxed = 0

    for joint in root.findall('joint'):

        margin = margins.get(joint.get('type'))
        limit = joint.find('limit')

        if margin is None or limit is None:
            continue

        lower = float(limit.get('lower', '0'))
        upper = float(limit.get('upper', '0'))

        if lower == 0.0:
            limit.set('lower', str(-margin))
        elif upper == 0.0:
            limit.set('upper', str(margin))
        else:
            continue

        relaxed += 1
        print(
            f'[FIX] Limit at rest position: {joint.get("name")} '
            f'[{lower}, {upper}] -> '
            f'[{limit.get("lower")}, {limit.get("upper")}]'
        )

    print(f'[FIX] Relaxed {relaxed} joint limits at the rest position')


def origin_matrix(origin):
    """URDF <origin> (xyz, fixed-axis rpy) as a 4x4 transform."""

    matrix = np.eye(4)

    if origin is None:
        return matrix

    rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()]
    matrix = trimesh.transformations.euler_matrix(*rpy, axes='sxyz')
    matrix[:3, 3] = [float(v) for v in origin.get('xyz', '0 0 0').split()]

    return matrix


# Tire of the swerve wheels, from swerve_description (swerve.urdf.xacro:
# wheel_radius, wheel_width). The wheel mesh also contains the hub, so a
# cylinder fitted to it is 128 mm wide and 19 mm off the steering axis, which
# makes the base turn 10-20 % faster or slower than commanded.
WHEEL_TIRE = {'radius': 0.075, 'length': 0.06}


def simplify_collisions(root):
    """
    Replace each collision mesh by its tightest oriented box or
    bounding cylinder (smaller volume wins). Mesh-vs-mesh and
    mesh-vs-ground checks dominated the step time: with the original
    meshes (346k triangles) the simulation ran at ~0.17x real time,
    with primitives it reaches real time. Visual meshes are untouched.
    Must run after fix_negative_collision_scales (uses baked meshes).
    """

    replaced = 0

    for link in root.findall('link'):

        for collision in link.findall('collision'):

            mesh_element = collision.find('geometry/mesh')

            if mesh_element is None:
                continue

            if link.get('name').endswith('_wheel_link'):
                # Tire centered on the steering axis, along the wheel axle (y)
                geometry = collision.find('geometry')
                geometry.remove(mesh_element)
                ET.SubElement(geometry, 'cylinder', {
                    'radius': str(WHEEL_TIRE['radius']),
                    'length': str(WHEEL_TIRE['length'])
                })
                origin = collision.find('origin')
                if origin is None:
                    origin = ET.SubElement(collision, 'origin')
                origin.set('xyz', '0 0 0')
                origin.set('rpy', f'{math.pi / 2} 0 0')
                replaced += 1
                print(f'[FIX] Collision {link.get("name")}: mesh -> tire '
                      f'cylinder r={WHEEL_TIRE["radius"]} '
                      f'w={WHEEL_TIRE["length"]}')
                continue

            path = unquote(urlparse(mesh_element.get('filename')).path)
            mesh = trimesh.load(path, force='mesh', process=False)

            scale = [
                float(v) for v in mesh_element.get('scale', '1 1 1').split()
            ]
            mesh.apply_transform(np.diag([*scale, 1.0]))

            box = mesh.bounding_box_oriented
            cylinder = mesh.bounding_cylinder
            primitive = cylinder if cylinder.volume < box.volume else box

            pose = (
                origin_matrix(collision.find('origin'))
                @ primitive.primitive.transform
            )
            rpy = trimesh.transformations.euler_from_matrix(
                pose, axes='sxyz'
            )

            geometry = collision.find('geometry')
            geometry.remove(mesh_element)

            if primitive is cylinder:
                ET.SubElement(geometry, 'cylinder', {
                    'radius': f'{cylinder.primitive.radius:.5f}',
                    'length': f'{cylinder.primitive.height:.5f}'
                })
                shape = 'cylinder'
            else:
                ET.SubElement(geometry, 'box', {
                    'size': ' '.join(
                        f'{v:.5f}' for v in box.primitive.extents
                    )
                })
                shape = 'box'

            origin = collision.find('origin')

            if origin is None:
                origin = ET.SubElement(collision, 'origin')

            origin.set('xyz', ' '.join(f'{v:.6f}' for v in pose[:3, 3]))
            origin.set('rpy', ' '.join(f'{v:.6f}' for v in rpy))

            replaced += 1
            print(f'[FIX] Collision {link.get("name")}: mesh -> {shape}')

    print(f'[FIX] Simplified {replaced} collision meshes')


def validate_model(root):

    links = {
        link.get('name'): link
        for link in root.findall('link')
    }

    movable_joints = [
        joint
        for joint in root.findall('joint')
        if joint.get('type') != 'fixed'
    ]

    missing_inertia = []

    for joint in movable_joints:

        child = joint.find('child').get('link')

        link = links[child]

        if link.find('inertial') is None:
            missing_inertia.append(child)

    if missing_inertia:
        raise RuntimeError(
            f'Missing inertia: {missing_inertia}'
        )

    total_mass = sum(
        float(mass.get('value'))
        for mass in root.findall('link/inertial/mass')
    )

    print('\n===== SIMULATION MODEL =====')
    print(f'Links: {len(links)}')
    print(f'Movable joints: {len(movable_joints)}')
    print(f'Total mass: {total_mass:.3f} kg')
    print('All movable links have inertial properties.')


def main():

    parser = argparse.ArgumentParser(
        description='Prepare OpenFleX URDF for Gazebo'
    )

    parser.add_argument('--input', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument(
        '--collision',
        choices=['simple', 'mesh'],
        default='simple',
        help='simple: fitted boxes/cylinders (real time); '
             'mesh: original collision meshes (accurate, ~5x slower)'
    )

    args = parser.parse_args()

    tree = ET.parse(args.input)
    root = tree.getroot()

    output = Path(args.output).resolve()

    output.parent.mkdir(
        parents=True,
        exist_ok=True
    )

    # Physical model corrections
    fix_head_inertia(root)

    # Keep the rest position off DART joint limits
    relax_zero_limits(root)

    # Remove real hardware interfaces
    remove_real_hardware(root)

    # Resolve original mesh references
    resolve_mesh_paths(root)

    # Fix negative collision scales
    fix_negative_collision_scales(
        root,
        output.parent
    )

    # Replace collision meshes by fitted primitives (default)
    if args.collision == 'simple':
        simplify_collisions(root)

    # Validate the resulting model
    validate_model(root)

    ET.indent(tree, space='  ')

    tree.write(
        output,
        encoding='utf-8',
        xml_declaration=True
    )

    print(f'\n[SUCCESS] Model saved to: {output}')



if __name__ == '__main__':
    main()
