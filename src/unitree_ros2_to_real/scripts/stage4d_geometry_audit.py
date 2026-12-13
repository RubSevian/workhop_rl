#!/usr/bin/env python3
## @file stage4d_geometry_audit.py
# @brief Reproducible Stage4D collision-geometry audit and optional walk recorder.
"""Reproducible Stage4D collision-geometry audit and optional walk recorder.

The tool only reads the authoritative MJCF and `/stage4d/joint_states`; it has
no publishers and cannot influence navigation.  `--record-seconds` captures
collision-geometry extents expressed in the base/vehicle frame.
"""
import argparse
import json
import math
import statistics
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

COLLISION_CLASSES = {"go2_collision", "go2_foot"}


## @brief Parse the configured fixed-length numeric vector.
# @param text Serialized input or diagnostic text to parse.
# @param n Required numeric-vector length.
# @param default Explicit fallback used only when the source attribute is absent.
# @return The result produced by `list` after the preceding validation/projection steps. The computed or
#   retained `values` value.
# @throws ValueError when the explicit error branch is reached.
def vec(text, n, default=None):
    if text is None:
        return list(default if default is not None else [0.0] * n)
    values = [float(x) for x in text.split()]
    if len(values) != n:
        raise ValueError(f"expected {n} values, got {values}: {text!r}")
    return values


## @brief Construct the identity transform used by the geometry calculation.
# @return 3x3 identity rotation matrix.
def eye():
    return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


## @brief Multiply the supplied transform matrices in the stated order.
# @param a Left 3x3 rotation matrix.
# @param b Right 3x3 rotation matrix composed after a.
# @return Composed 3x3 matrix a times b.
def mm(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


## @brief Apply the supplied matrix to the vector coordinates.
# @param a 3x3 rotation matrix.
# @param v XYZ vector to rotate; output retains its length units.
# @return Rotated three-component vector in the input vector units.
def mv(a, v):
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


## @brief Add corresponding vector components for the geometry frame-chain calculation.
# @param a First three-component vector.
# @param b Second vector expressed in the same frame and units.
# @return Three componentwise sums in the common input frame and units.
def add(a, b):
    return [a[i] + b[i] for i in range(3)]


## @brief Construct the axis-angle rotation matrix used by the MJCF geometry traversal.
# @param axis Rotation-axis vector, normalized by the geometry helper.
# @param angle Measured or candidate angle in radians.
# @return 3x3 rotation matrix; a zero-length axis produces the identity matrix.
def rot_axis(axis, angle):
    x, y, z = axis
    n = math.sqrt(x*x + y*y + z*z)
    if not n:
        return eye()
    x, y, z = x/n, y/n, z/n
    c, s, t = math.cos(angle), math.sin(angle), 1.0-math.cos(angle)
    return [[t*x*x+c, t*x*y-s*z, t*x*z+s*y],
            [t*x*y+s*z, t*y*y+c, t*y*z-s*x],
            [t*x*z-s*y, t*y*z+s*x, t*z*z+c]]


## @brief Convert a normalized MJCF quaternion into a rotation matrix.
# @param q MJCF rotation quaternion ordered (w,x,y,z), normalized internally.
# @return 3x3 rotation matrix; a zero-norm quaternion produces the identity matrix.
def quat_rot(q):
    w, x, y, z = q
    n = math.sqrt(w*w + x*x + y*y + z*z)
    if not n:
        return eye()
    w, x, y, z = w/n, x/n, y/n, z/n
    return [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]


## @brief Compute the requested empirical quantile from recorded finite samples.
# @param values Observed numeric/status values used by this diagnostic or geometry calculation.
# @param fraction Requested empirical quantile fraction in [0, 1].
# @return Linearly interpolated empirical quantile in the sample units, or None for no samples.
def percentile(values, fraction):
    values = sorted(values)
    if not values:
        return None
    index = (len(values)-1) * fraction
    lo, hi = int(math.floor(index)), int(math.ceil(index))
    return values[lo] if lo == hi else values[lo] + (values[hi]-values[lo]) * (index-lo)


## @brief Read MJCF geometry and evaluate named collision extents for offline Stage4D audits.
class Geometry:
    ## @brief Parse the selected MJCF and retain its named body/joint/geometry records.
    # @param xml_path Selected MJCF/XML robot or scene description path.
    # @throws RuntimeError when `MJCF has no body named 'base'`.
    # @throws RuntimeError when `MJCF has no home keyframe`.
    def __init__(self, xml_path):
        self.xml_path = str(xml_path)
        self.root = ET.parse(xml_path).getroot()
        self.base = self.root.find('.//body[@name="base"]')
        if self.base is None:
            raise RuntimeError("MJCF has no body named 'base'")
        key = self.root.find('.//key[@name="home"]')
        if key is None:
            raise RuntimeError("MJCF has no home keyframe")
        values = vec(key.get('qpos'), len(key.get('qpos').split()))
        # base freejoint consumes 7 qpos entries; leg joints follow in MJCF order.
        names = [
            'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
            'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
            'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
            'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
        ]
        self.home = dict(zip(names, values[7:19]))
        self.joint_names = names
        self.named = {body.get('name'): body for body in self.base.findall('.//body')}

    ## @brief Return axis-aligned world/base-frame XY extents for all collision geoms.
    # @param joint_values Measured or selected joint coordinates used for the geometry traversal.
    # @return The computed or retained `boxes` value.
    def collision_boxes(self, joint_values):
        """Return axis-aligned world/base-frame XY extents for all collision geoms."""
        boxes = []

        ## @brief Traverse MJCF child bodies while composing the current world/base collision placements.
        # @param body Measured body pose and its localization identity.
        # @param pos Current translated body position in the geometry traversal.
        # @param rot Current composed body rotation matrix in the geometry traversal.
        def walk(body, pos, rot):
            # A body transform is parent transform then its XML body pose and its
            # hinge rotation.  The Go2 legs each have one joint at zero local pos.
            body_pos = add(pos, mv(rot, vec(body.get('pos'), 3)))
            body_rot = mm(rot, quat_rot(vec(body.get('quat'), 4, [1, 0, 0, 0])))
            joint = body.find('joint')
            if joint is not None:
                angle = joint_values.get(joint.get('name'), 0.0)
                body_rot = mm(body_rot, rot_axis(vec(joint.get('axis'), 3), angle))
            for geom in body.findall('geom'):
                if geom.get('class') not in COLLISION_CLASSES:
                    continue
                gpos = add(body_pos, mv(body_rot, vec(geom.get('pos'), 3)))
                grot = mm(body_rot, quat_rot(vec(geom.get('quat'), 4, [1, 0, 0, 0])))
                shape = geom.get('type', 'sphere')
                size = vec(geom.get('size'), len(geom.get('size', '').split()))
                if shape == 'box':
                    half = size[:3]
                elif shape == 'cylinder':
                    half = [size[0], size[0], size[1]]
                elif shape == 'sphere':
                    half = [size[0], size[0], size[0]]
                else:
                    continue
                ext = [sum(abs(grot[i][j]) * half[j] for j in range(3)) for i in range(3)]
                boxes.append({'name': geom.get('name', geom.get('class', 'unnamed')),
                              'center': gpos, 'half': ext, 'shape': shape, 'body': body.get('name', '')})
            for child in body.findall('body'):
                walk(child, body_pos, body_rot)

        walk(self.base, [0.0, 0.0, 0.0], eye())
        return boxes

    ## @brief Calculate the planar union bounds of predicate-selected collision boxes, or return None for an
    #   empty selection.
    # @param boxes Named axis-aligned geometry bounds in the stated world/base frame.
    # @param predicate Selector deciding which named geometry bounds contribute to the diagnostic extent.
    # @return min_x/max_x/min_y/max_y bounds in metres, or None when no boxes match.
    @staticmethod
    def extent(boxes, predicate=lambda _: True):
        selected = [b for b in boxes if predicate(b)]
        if not selected:
            return None
        return {
            'min_x': min(b['center'][0]-b['half'][0] for b in selected),
            'max_x': max(b['center'][0]+b['half'][0] for b in selected),
            'min_y': min(b['center'][1]-b['half'][1] for b in selected),
            'max_y': max(b['center'][1]+b['half'][1] for b in selected),
        }

    ## @brief Report the MJCF home-pose body, rigid assembly, leg and foot envelopes separately in metres.
    # @return Mapping containing `source_mjcf`, `home_joint_angles_rad`, `base_body_box`,
    #   `rigid_collision_envelope_including_head`, `nominal_standing_feet`, `nominal_full_leg_envelope`,
    #   `hips`, `collision_geoms`, `notes`.
    # @throws RuntimeError when `base_collision missing`.
    def static_report(self):
        boxes = self.collision_boxes(self.home)
        central = next((b for b in boxes if b['name'] == 'base_collision'), None)
        if central is None:
            raise RuntimeError('base_collision missing')
        body = self.extent([central])
        rigid = self.extent(boxes, lambda b: not b['body'].startswith(('FL_', 'FR_', 'RL_', 'RR_')))
        leg = self.extent(boxes, lambda b: b['body'].startswith(('FL_', 'FR_', 'RL_', 'RR_')))
        feet = self.extent(boxes, lambda b: '_foot_collision' in b['name'])
        hips = {}
        for name in ('FL_hip', 'FR_hip', 'RL_hip', 'RR_hip'):
            pos = vec(self.named[name].get('pos'), 3)
            hips[name] = {'x': pos[0], 'y': pos[1]}
        return {
            'source_mjcf': self.xml_path,
            'home_joint_angles_rad': self.home,
            'base_body_box': body,
            'rigid_collision_envelope_including_head': rigid,
            'nominal_standing_feet': feet,
            'nominal_full_leg_envelope': leg,
            'hips': hips,
            'collision_geoms': boxes,
            'notes': [
                'base_body_box is only the named central base_collision box.',
                'nominal_full_leg_envelope is calculated from collision geoms at MJCF home qpos.',
                'runtime recorder below must be used before assigning a swing/sway margin.'
            ]
        }


## @brief Summarize measured run samples for geometry-clearance and displacement diagnostics.
# @param samples Recorded measured/commanded samples retained for offline statistics or geometry checks.
# @return Mapping containing `sample_count`. The computed or retained `output` value.
def summarise_samples(samples):
    if not samples:
        return {'sample_count': 0}
    keys = ('min_x', 'max_x', 'min_y', 'max_y')
    output = {'sample_count': len(samples)}
    for key in keys:
        vals = [s[key] for s in samples]
        # "p95 extent" means outward absolute extent, not a signed percentile.
        output[f'{key}_max_observed'] = min(vals) if key.startswith('min_') else max(vals)
    widths = [s['max_y']-s['min_y'] for s in samples]
    lengths = [s['max_x']-s['min_x'] for s in samples]
    output.update({
        'width_p95': percentile(widths, .95), 'width_max': max(widths),
        'length_p95': percentile(lengths, .95), 'length_max': max(lengths),
        'left_extent_p95': percentile([-s['min_y'] for s in samples], .95),
        'right_extent_p95': percentile([s['max_y'] for s in samples], .95),
        'front_extent_p95': percentile([s['max_x'] for s in samples], .95),
        'rear_extent_p95': percentile([-s['min_x'] for s in samples], .95),
    })
    return output


## @brief Extract named Stage4D scene geometry and report axis-aligned free separation of legacy corridor
#   pairs.
# @param scene Coherent measured body, arm and leg geometry with original source stamps.
# @return Mapping containing `source_scene`, `named_stage4d_geoms`, `named_corridor_pairs`.
def scene_report(scene):
    root = ET.parse(scene).getroot()
    geoms = []
    for geom in root.findall('.//geom'):
        name = geom.get('name', '')
        if not name.startswith('stage4d_'):
            continue
        pos = vec(geom.get('pos'), 3); size = vec(geom.get('size'), len(geom.get('size', '').split()))
        geoms.append({'name': name, 'type': geom.get('type', 'sphere'), 'pos': pos, 'size': size})
    pairs = []
    by_name = {g['name']: g for g in geoms}
    for number in ('01', '02', '03', '04', '05'):
        left = by_name.get(f'stage4d_corridor_left_{number}')
        right = by_name.get(f'stage4d_corridor_right_{number}')
        if not left or not right:
            continue
        # Actual closest free separation for axis-aligned boxes.  We report the
        # centre-axis separation as well because these legacy labels do not
        # prove that the two geoms form a traversable lane.
        dx = abs(left['pos'][0]-right['pos'][0]) - left['size'][0]-right['size'][0]
        dy = abs(left['pos'][1]-right['pos'][1]) - left['size'][1]-right['size'][1]
        pairs.append({'pair': number, 'free_x': dx, 'free_y': dy,
                      'centre_distance_xy': math.hypot(left['pos'][0]-right['pos'][0], left['pos'][1]-right['pos'][1]),
                      'interpretation': 'Named pair shares y; it is not a documented lateral corridor. Do not use as the controlled gap suite.'})
    return {'source_scene': str(scene), 'named_stage4d_geoms': geoms, 'named_corridor_pairs': pairs}


## @brief Write the static MJCF geometry audit and optionally record measured simulation joint envelopes.
# @details Uses existing ROS endpoints `/stage4d/joint_states`.
# @throws SystemExit when the explicit error branch is reached.
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--xml', default=None, help='authoritative go2_rars01.xml')
    parser.add_argument('--scene', default=None, help='Stage4D MuJoCo scene XML')
    parser.add_argument('--output', required=True, help='JSON output path')
    parser.add_argument('--record-seconds', type=float, default=0.0, help='record /stage4d/joint_states for this duration')
    args, unknown = parser.parse_known_args()
    if unknown:
        parser.error(f'unrecognized arguments: {unknown}')
    root = Path(__file__).resolve().parents[2]
    xml = Path(args.xml) if args.xml else root / 'unitree_mujoco/unitree_robots/go2_rars01/go2_rars01.xml'
    geometry = Geometry(xml)
    report = {'static': geometry.static_report()}
    if args.scene:
        report['scene'] = scene_report(Path(args.scene))
    if args.record_seconds > 0.0:
        try:
            import rclpy
            from rclpy.node import Node
            from sensor_msgs.msg import JointState
        except ImportError as exc:
            raise SystemExit(f'ROS 2 Python environment required for recording: {exc}')
        rclpy.init()
        node = Node('stage4d_collision_envelope_recorder')
        samples = {'full_collision': [], 'leg_collision': [], 'foot_collision': []}
        ## @brief Require all named geometry joints, then sample the full, leg and foot envelopes from
        #   measured simulator joints.
        # @param msg Received ROS message; its original header/producer metadata remain authoritative.
        #   Reads `name`, `position`.
        def callback(msg):
            joints = dict(zip(msg.name, msg.position))
            if not all(name in joints for name in geometry.joint_names):
                return
            boxes = geometry.collision_boxes(joints)
            snapshots = {
                'full_collision': Geometry.extent(boxes),
                'leg_collision': Geometry.extent(boxes, lambda b: b['body'].startswith(('FL_', 'FR_', 'RL_', 'RR_'))),
                'foot_collision': Geometry.extent(boxes, lambda b: '_foot_collision' in b['name']),
            }
            for key, ext in snapshots.items():
                if ext:
                    samples[key].append(ext)
        sub = node.create_subscription(JointState, '/stage4d/joint_states', callback, 20)
        end = time.monotonic() + args.record_seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_subscription(sub); node.destroy_node(); rclpy.shutdown()
        report['runtime_collision_envelope_vehicle_frame'] = {key: summarise_samples(value) for key, value in samples.items()}
        report['runtime_input'] = '/stage4d/joint_states'
    Path(args.output).parent.mkdir(parents=True, exist_ok=True)
    Path(args.output).write_text(json.dumps(report, indent=2, sort_keys=True) + '\n')
    print(json.dumps({'output': args.output, 'static': report['static']['nominal_full_leg_envelope'],
                      'runtime_samples': report.get('runtime_collision_envelope_vehicle_frame', {}).get('leg_collision', {}).get('sample_count', 0)}, indent=2))

if __name__ == '__main__':
    main()
