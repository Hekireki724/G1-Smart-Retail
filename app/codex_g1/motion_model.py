"""Select the physical G1 model at spawn; keep the reference model available."""
import copy
import hashlib
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET


LEG_JOINTS = tuple(f'{side}_{name}_joint' for side in ('left', 'right')
                   for name in ('hip_pitch', 'hip_roll', 'hip_yaw', 'knee', 'ankle_pitch', 'ankle_roll'))


def fast_model(source):
    """Pair the longer DART step with stabilised articulated joints."""
    from .locomotion_policy import LocomotionPolicy
    policy = LocomotionPolicy(inference=False)
    tree = ET.parse(source)
    model = tree.find('model')
    plugin = next(p for p in model.findall('plugin') if p.findtext('module_name') == 'locomotion_system')
    if plugin.findtext('implicit_damping') != 'true':
        raise ValueError('Fast stepping requires the implicit ankle and arm servos')
    # Keep both scan periods aligned with the physics grid.
    for lidar in model.findall(".//sensor[@type='gpu_lidar']"):
        lidar.find('update_rate').text = '20'
    fraction = .2
    friction = []
    for i, name in enumerate(policy.names):
        joint = model.find(f"joint[@name='{name}']")
        # At 10 ms, solving dry friction as a hard constraint can lock the
        # tiny wrist links. Move the same torque limits to the motor model.
        loss = joint.find('axis/dynamics/friction')
        friction.append(loss.text)
        loss.text = '0'
        # Approximate the reference model's rotor inertia on the light
        # leg and waist links. Waist pitch drives the already heavy torso.
        if i < 14:
            link = model.find(f"link[@name='{joint.findtext('child')}']")
            for field in ('ixx', 'iyy', 'izz'):
                entry = link.find('inertial/inertia/' + field)
                entry.text = str(float(entry.text) + .01)
        if i < 15 and i not in (5, 11):  # ankle rolls already have the entire derivative gain
            damping = joint.find('axis/dynamics/damping')
            damping.text = str(float(damping.text) + fraction * policy.kd[i])
    ET.SubElement(plugin, 'joint_friction').text = ' '.join(friction)
    ET.SubElement(plugin, 'implicit_fraction').text = str(fraction)
    ET.SubElement(plugin, 'physics_step').text = str(policy.dt / 2)
    return cache_model(tree, 'fast_models')


def select_model(source, mode, *, fast=False):
    if mode == 'articulated':
        return fast_model(source) if fast else source
    if mode != 'locked':
        raise ValueError(f'Unknown G1 motion mode: {mode}')
    root = Path(__file__).resolve().parents[1]
    tree = ET.parse(source)
    model = tree.find('model')
    for name in LEG_JOINTS:
        joint = model.find(f"joint[@name='{name}']")
        joint.set('type', 'fixed')
        joint.remove(joint.find('axis'))
    # The historical planar base supplies world-aligned rails and a yaw joint.
    # A passive vertical rail lets gravity load the real sole collisions.
    legacy = ET.parse(root.parent/'navigation/g1_navigation_planar.sdf').find('model')
    for name in ('planar_x', 'planar_y', 'planar_z'):
        link = legacy.find(f"link[@name='{name if name != 'planar_z' else 'planar_x'}']")
        if name == 'planar_z':
            link = copy.deepcopy(link)
            link.set('name', name)
        model.append(link)
    for name in ('world_to_x', 'x_to_y', 'y_to_pelvis'):
        joint = legacy.find(f"joint[@name='{name}']")
        if name == 'y_to_pelvis':
            joint.find('parent').text = 'planar_z'
        limits = joint.find('axis/limit')
        if limits is None:
            limits = ET.SubElement(joint.find('axis'), 'limit')
        ET.SubElement(limits, 'effort').text = '40' if name == 'y_to_pelvis' else '200'
        model.append(joint)
    vertical = ET.SubElement(model,'joint',type='prismatic',name='planar_support')
    ET.SubElement(vertical,'parent').text = 'planar_y'
    ET.SubElement(vertical,'child').text = 'planar_z'
    axis = ET.SubElement(vertical,'axis')
    ET.SubElement(axis,'xyz').text = '0 0 1'
    limits = ET.SubElement(axis,'limit')
    ET.SubElement(limits,'lower').text = '-0.15'
    ET.SubElement(limits,'upper').text = '0.15'
    plugin = next(p for p in model.findall('plugin') if p.findtext('module_name') == 'locomotion_system')
    ET.SubElement(plugin,'motion_mode').text = 'locked'
    # Sliding soles retain their contact geometry but do not oppose the planar motors.
    for link in model.findall('link'):
        if link.get('name') in ('left_ankle_roll_link', 'right_ankle_roll_link'):
            for mu in link.findall('collision/surface/friction/ode/*'):
                if mu.tag in ('mu','mu2'):
                    mu.text = '0.02'
    return cache_model(tree, 'locked_models')


def cache_model(tree, name):
    root = Path(__file__).resolve().parents[1]
    data = ET.tostring(tree.getroot(), encoding='utf-8', xml_declaration=True)
    folder = root/'runtime/cache'/name
    folder.mkdir(parents=True, exist_ok=True)
    output = folder/(hashlib.sha256(data).hexdigest()+'.sdf')
    if not output.exists():
        with tempfile.NamedTemporaryFile(dir=folder, delete=False) as f:
            f.write(data)
        os.replace(f.name, output)
    return output
