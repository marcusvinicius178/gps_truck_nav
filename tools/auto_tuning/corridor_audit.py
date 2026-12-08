#!/usr/bin/env python3
"""Bounded read-only audit of this CTVI straight-trial corridor, not a planner.

The optional live queries request entity_info through `gz model -p` only.
No ROS node, publisher, world edit, authorization or actuator is created.
"""

import argparse
import ast
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_ackermann_geometry import PoseGraph, parse_pose
from ackermann_adapter import private_evidence_file

EXPECTED_INCLUDES = ('ground_plane', 'sun', 'ctvi', 'arocs_truck_candidate')
INSPECTION_MARGIN_M = 1.0  # Inspection allowance, not a stopping-distance claim.
MAX_TRAVEL_M = 10.0      # Existing terminal guard; never a requested distance.
NOMINAL_TRAVEL_M = 3.3


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def finite_values(text, size):
    values = [float(x) for x in text.split()]
    if len(values) != size or not all(math.isfinite(x) for x in values):
        raise ValueError('Expected finite vector of length ' + str(size))
    return values


def zero_pose(element):
    position, rotation = parse_pose(element)
    if element is not None and (element.get('relative_to') or element.get('frame')):
        raise ValueError('External terrain pose frame requires independent inspection')
    return all(abs(x) < 1e-8 for x in position) and all(
        abs(rotation[i][j] - int(i == j)) < 1e-8 for i in range(3) for j in range(3))


def resolve_model(name, paths):
    cache = Path.home() / '.gazebo/models' / name
    if cache.exists() and cache.parent not in paths:
        raise ValueError('Unreviewed Gazebo home-cache candidate: ' + str(cache))
    for directory in paths:
        folder = directory / name
        if not folder.is_dir():
            continue
        descriptor = folder / 'model.config'
        if not descriptor.is_file():
            raise ValueError('Selected model directory lacks model.config: ' + str(folder))
        choices = ET.parse(descriptor).getroot().findall('sdf')
        names = {item.text.strip() for item in choices if item.text}
        if names != {'model.sdf'}:
            raise ValueError('Model SDF version selection requires separate review: ' + name)
        selected = folder / 'model.sdf'
        if not selected.is_file():
            raise ValueError('Selected model SDF absent: ' + str(selected))
        return selected
    raise ValueError('Unresolved model include: model://' + name)


def planar_environment(path, include):
    root = ET.parse(path).getroot()
    if not zero_pose(include.find('pose')):
        raise ValueError('Terrain include pose changed')
    if root.findall('.//include') or root.findall('.//plugin'):
        raise ValueError('Nested includes/plugins need separate environment inspection')
    models = root.findall('model')
    if not models and root.findall('light'):
        return {'kind': 'LIGHT_ONLY', 'model_names': [], 'collisions': []}
    if len(models) != 1 or models[0].findall('model'):
        raise ValueError('Expected one unnested environment model')
    model = models[0]
    if model.findtext('static', 'false').strip() not in ('true', '1') or not zero_pose(model.find('pose')):
        raise ValueError('Environment must remain static at the reviewed origin')
    collisions = []
    for link in model.findall('link'):
        if not zero_pose(link.find('pose')):
            raise ValueError('Environment link pose changed')
        for collision in link.findall('collision'):
            if not zero_pose(collision.find('pose')):
                raise ValueError('Environment collision pose changed')
            geometry = collision.find('geometry')
            if geometry is None or [item.tag for item in geometry] != ['plane']:
                raise ValueError('Non-plane environmental collision requires geometric review')
            normal = finite_values(geometry.findtext('plane/normal', ''), 3)
            size = finite_values(geometry.findtext('plane/size', ''), 2)
            if normal != [0.0, 0.0, 1.0] or min(size) <= 0:
                raise ValueError('Unreviewed plane normal/size')
            collisions.append({'name': collision.get('name'), 'link': link.get('name'),
                               'normal': normal, 'height_world_m': 0.0,
                               'sdf_size_m': size, 'ode_collision_extent': 'INFINITE_PLANE'})
    if not collisions:
        raise ValueError('Environment model has no confirmed supporting collision')
    return {'kind': 'FLAT_SUPPORT', 'model_names': [model.get('name')], 'collisions': collisions}


def collision_bounds(model):
    graph = PoseGraph(model)
    bounds = [[math.inf, -math.inf] for _ in range(3)]
    count = 0
    for link in model.findall('link'):
        for collision in link.findall('collision'):
            center, rotation = graph.collision_pose(link.get('name'), collision)
            shapes = list(collision.find('geometry'))
            if len(shapes) != 1:
                raise ValueError('Ambiguous truck collision geometry')
            shape = shapes[0]
            if shape.tag == 'cylinder':
                radius, length = float(shape.findtext('radius')), float(shape.findtext('length'))
                extents = [radius * math.sqrt(rotation[i][0] ** 2 + rotation[i][1] ** 2)
                           + length / 2 * abs(rotation[i][2]) for i in range(3)]
            elif shape.tag == 'box':
                size = finite_values(shape.findtext('size', ''), 3)
                extents = [sum(abs(rotation[i][j]) * size[j] / 2 for j in range(3)) for i in range(3)]
            else:
                raise ValueError('Truck collision shape outside reviewed primitive contract')
            if not all(math.isfinite(v) and v >= 0 for v in extents):
                raise ValueError('Invalid collision extent')
            for i in range(3):
                bounds[i] = [min(bounds[i][0], center[i] - extents[i]),
                             max(bounds[i][1], center[i] + extents[i])]
            count += 1
    if not count:
        raise ValueError('No truck collision geometry')
    return {'count': count, 'model_aabb_xyz_m': bounds}


def swept_polygon(spawn, distance, margin):
    x, y, _, _, _, yaw = spawn
    c, s = math.cos(yaw), math.sin(yaw)
    return [[x + a * c - b * s, y + a * s + b * c] for a, b in (
        (-4.8025 - margin, -1.739 - margin), (4.8025 + distance + margin, -1.739 - margin),
        (4.8025 + distance + margin, 1.739 + margin), (-4.8025 - margin, 1.739 + margin))]


def pose_snapshot(name, *, runner=subprocess.run):
    # Source-reviewed fixed query branch: no pose-setting, spawn or delete flags.
    command = ['gz', 'model', '-w', 'default', '-m', name, '-p']
    started = time.monotonic()
    result = runner(command, capture_output=True, text=True, timeout=3, check=False,
                    env={**os.environ, 'GAZEBO_MASTER_URI': 'http://127.0.0.1:11345'})
    if result.returncode != 0 or len(result.stdout) > 4096 or len(result.stderr) > 8192:
        raise ValueError('Gazebo pose query failed: ' + name)
    values = finite_values(result.stdout.strip(), 6)  # gz can print an error with exit 0.
    return {'name': name, 'command': command, 'pose_world_xyz_rpy': values,
            'started_monotonic_s': started, 'finished_monotonic_s': time.monotonic(),
            'returncode': result.returncode, 'stderr': result.stderr}


def check_live_prepare(session, source_model_sha, *, now=None):
    manifest = json.loads((session / 'manifest.json').read_text())
    heartbeat = json.loads((session / 'guard_heartbeat.json').read_text())
    now = time.monotonic() if now is None else now  # Sample after the snapshot.
    adapter = heartbeat.get('adapter', {})
    if (manifest.get('mode') != 'prepare' or manifest.get('fault_drill') != 'none'
            or manifest.get('model_sha256') != source_model_sha
            or heartbeat.get('run_id') != manifest.get('run_id')
            or heartbeat.get('mode') != 'prepare' or heartbeat.get('ready') is not True
            or not 0 <= now - heartbeat.get('monotonic_s', 0) < 1.0
            or adapter.get('publisher_created') is not False
            or adapter.get('observations_ready') is not True):
        raise ValueError('Fresh coherent read-only preparation with no actuator publisher required')
    return manifest


def audit(config, share, paths, *, world=None, session=None, runner=subprocess.run):
    config, share = Path(config), Path(share)
    source_model = config / 'plant_candidate/models/arocs_truck_candidate/model.sdf'
    world_path = Path(world) if world else config / 'plant_candidate/worlds/ctvi_plant_candidate.world'
    urdf = config / 'plant_candidate/urdf/arocs_truck_candidate.urdf'
    nav = config / 'plant_candidate/navigation/candidate20kmh.yaml'
    report = {'schema_version': 1, 'status': 'CORRIDOR_UNVERIFIED', 'scope': 'STRAIGHT_SIMULATION_ONLY',
              'motion_authorized': False, 'reasons': [], 'files': [], 'environment': [],
              'runtime': None, 'model_search_path': [str(p) for p in paths],
              'nominal_requested_distance_m': NOMINAL_TRAVEL_M,
              'terminal_displacement_limit_m': MAX_TRAVEL_M, 'inspection_margin_m': INSPECTION_MARGIN_M}
    try:
        for path in (source_model, world_path, urdf, nav):
            report['files'].append({'path': str(path), 'sha256': sha(path)})
        world_node = ET.parse(world_path).getroot().find('world')
        if world_node is None or world_node.find('physics').get('type') != 'ode':
            raise ValueError('Expected reviewed ODE world')
        includes = world_node.findall('include')
        names = tuple(node.findtext('uri', '').removeprefix('model://') for node in includes)
        if names != EXPECTED_INCLUDES or world_node.findall('model') or world_node.findall('plugin'):
            raise ValueError('World inventory changed; refusing partial corridor audit')
        spawn = finite_values(includes[-1].findtext('pose', ''), 6)
        if spawn[3:5] != [0.0, 0.0]:
            raise ValueError('Nonplanar spawn needs separate audit')
        rear = ET.parse(urdf).getroot().find("joint[@name='rear_axle_nav_fixed']")
        if rear is None or rear.find('origin').get('xyz') != '-3.502 0 0' or rear.find('origin').get('rpy') != '0 0 0':
            raise ValueError('Rear axle frame changed')
        footprints = re.findall(r"footprint:\s*'([^']+)'", nav.read_text())
        expected = [[-1.3005, -1.739], [8.3045, -1.739], [8.3045, 1.739], [-1.3005, 1.739]]
        if len(footprints) != 3 or any(ast.literal_eval(p) != expected for p in footprints):
            raise ValueError('Reviewed candidate footprint changed')
        model = ET.parse(source_model).getroot().find('model')
        report['truck_collision_bounds'] = collision_bounds(model)
        bounds = report['truck_collision_bounds']['model_aabb_xyz_m']
        if (bounds[0][0] < -4.8025 - INSPECTION_MARGIN_M
                or bounds[0][1] > 4.8025 + INSPECTION_MARGIN_M
                or bounds[1][0] < -1.739 - INSPECTION_MARGIN_M
                or bounds[1][1] > 1.739 + INSPECTION_MARGIN_M):
            raise ValueError('Truck collision envelope exceeds inspected footprint margin')
        report['truck_collisions_inside_inspected_margin'] = True
        c, s = math.cos(spawn[5]), math.sin(spawn[5])
        report.update(spawn_world_xyz_rpy=spawn, longitudinal_positive_world_xy=[c, s],
                      rear_axle_initial_world_xy=[spawn[0] - 3.502 * c, spawn[1] - 3.502 * s],
                      footprint_length_width_m=[9.605, 3.478],
                      swept_nominal_world_xy=swept_polygon(spawn, NOMINAL_TRAVEL_M, INSPECTION_MARGIN_M),
                      swept_limit_world_xy=swept_polygon(spawn, MAX_TRAVEL_M, INSPECTION_MARGIN_M),
                      guard_disk_radius_m=MAX_TRAVEL_M + math.hypot(8.3045, 1.739) + INSPECTION_MARGIN_M,
                      coordinate_scope='GAZEBO_WORLD; spherical heading is not a model-pose rotation')
        for name, include in zip(names[:-1], includes[:-1]):
            try:
                path = resolve_model(name, paths)
                item = {'uri': 'model://' + name, 'path': str(path), 'sha256': sha(path)}
                item.update(planar_environment(path, include))
                report['environment'].append(item)
            except (ValueError, OSError, ET.ParseError) as error:
                report['reasons'].append(str(error))
        if report['reasons']:
            raise ValueError('Environment includes are not fully verified')
        report['static_status'] = 'CORRIDOR_CLEAR'
        report['coplanar_support_collisions'] = sum(len(x['collisions']) for x in report['environment'])
        if session is None:
            raise ValueError('Live owned preparation poses not yet observed')
        session = Path(session)
        manifest = check_live_prepare(session, sha(source_model))
        presentation = resolve_model('arocs_truck_candidate', paths)
        source_tree, presented_tree = ET.parse(source_model), ET.parse(presentation)
        for tree in (source_tree, presented_tree):
            for sensor in tree.findall('.//sensor'):
                if sensor.get('type') == 'ray':
                    for flag in sensor.findall('visualize'):
                        flag.text = 'GUI_ONLY'
        if ET.tostring(source_tree.getroot()) != ET.tostring(presented_tree.getroot()):
            raise ValueError('Resolved truck presentation changes physical source')
        runtime_world = ET.parse(session / 'observation_world.world').getroot()
        expected_world = ET.parse(world_path).getroot()
        for tree in (runtime_world, expected_world):
            for gui in list(tree.find('world').findall('gui')):
                tree.find('world').remove(gui)
            for element in tree.iter():
                if element.text is not None:
                    element.text = element.text.strip()
                if element.tail is not None:
                    element.tail = element.tail.strip()
        if ET.tostring(runtime_world) != ET.tostring(expected_world):
            raise ValueError('Runtime world differs from reviewed source beyond GUI')
        report['files'].extend({'path': str(p), 'sha256': sha(p)} for p in
                               (presentation, session / 'observation_world.world'))
        poses = [pose_snapshot(name, runner=runner) for name in
                 [model.get('name')] + [n for x in report['environment'] for n in x['model_names']]]
        check_live_prepare(session, sha(source_model))  # No stale/failed preparation can approve.
        actual = poses[0]['pose_world_xyz_rpy']
        yaw_delta = math.atan2(math.sin(actual[5] - spawn[5]), math.cos(actual[5] - spawn[5]))
        if (math.hypot(actual[0] - spawn[0], actual[1] - spawn[1]) > 0.25 or abs(yaw_delta) > 0.05
                or max(abs(actual[i]) for i in (2, 3, 4)) > 0.05):
            raise ValueError('Settled truck pose outside inspected planar neighborhood')
        if any(max(abs(x) for x in pose['pose_world_xyz_rpy']) > 1e-5 for pose in poses[1:]):
            raise ValueError('Live supporting plane pose differs from source')
        report.update(status='CORRIDOR_CLEAR', runtime={'run_id': manifest['run_id'],
                      'image_id': manifest['image_id'], 'source_commit': manifest['source']['commit'],
                      'poses': poses, 'no_actuator_publisher': True})
    except (ValueError, OSError, KeyError, TypeError, AttributeError, ET.ParseError, subprocess.TimeoutExpired) as error:
        report['reasons'].append(str(error))
    report['limitations'] = ['Geometry audit is not motion authorization or braking validation.',
                            'Two coplanar floor collisions are preserved; contact dynamics remain to be measured.',
                            'Geometry is read from resolved SDFs; live queries confirm poses, not a live collision dump.',
                            'Native Gazebo world edits are prohibited; inspected fresh owned world must remain unchanged.']
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo', type=Path)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--share', type=Path)
    parser.add_argument('--model-path')
    parser.add_argument('--session-dir', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    if args.repo:
        if args.config or args.share or args.session_dir:
            parser.error('--repo cannot be combined with container/session selection')
        config = args.repo / 'config/auto_tuning'
        share = args.repo / 'src/gps_truck_nav/truck_bringup'
    else:
        if not args.config or not args.share:
            parser.error('--config and --share are required inside the image')
        config, share = args.config, args.share
    # The launch prepends installed models and builtins to the inherited paths.
    primary = [share / 'models', Path('/usr/share/gazebo-11/models')]
    if args.session_dir:
        primary += [args.session_dir / 'presentation_models']
    primary += [config / 'plant_candidate/models', config / 'models']
    extra = (args.model_path or os.environ.get('GAZEBO_MODEL_PATH', '')).split(os.pathsep)
    paths = list(dict.fromkeys(primary + [Path(x) for x in extra if x]))
    report = audit(config, share, paths, session=args.session_dir)
    parent = args.output.parent.stat()
    with private_evidence_file(args.output, (parent.st_uid, parent.st_gid)) as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({'status': report['status'], 'output': str(args.output), 'reasons': report['reasons']}))
    return 0 if report['status'] == 'CORRIDOR_CLEAR' else 2


if __name__ == '__main__':
    raise SystemExit(main())
