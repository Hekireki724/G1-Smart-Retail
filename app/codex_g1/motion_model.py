"""Select the physical G1 model at spawn; the articulated model is used verbatim."""
import copy
import hashlib
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET


LEG_JOINTS = tuple(f'{side}_{name}_joint' for side in ('left', 'right')
                   for name in ('hip_pitch', 'hip_roll', 'hip_yaw', 'knee', 'ankle_pitch', 'ankle_roll'))


def select_model(source, mode):
    if mode == 'articulated':
        return source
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
    data = ET.tostring(tree.getroot(), encoding='utf-8', xml_declaration=True)
    folder = root/'runtime/cache/locked_models'
    folder.mkdir(parents=True, exist_ok=True)
    output = folder/(hashlib.sha256(data).hexdigest()+'.sdf')
    if not output.exists():
        with tempfile.NamedTemporaryFile(dir=folder, delete=False) as f:
            f.write(data)
        os.replace(f.name, output)
    return output
