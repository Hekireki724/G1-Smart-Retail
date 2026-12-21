"""Configure the display cameras without changing navigation RGB, depth or point clouds."""
import copy
import hashlib
import json
import math
import os
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from .market_scene import market_enabled

ROOT = Path(__file__).resolve().parents[1]


def media_profile():
    config = json.loads((ROOT/'config/media_defaults.json').read_text())
    name = os.environ.get('G1_MEDIA_PROFILE', config['default_profile'])
    if name not in config['profiles']:
        raise ValueError('Unknown G1_MEDIA_PROFILE: ' + name)
    return name, config['profiles'][name]


def observer_start(native):
    """Initial SDF pose and equivalent ground-centred orbit for the first gesture."""
    y, z, pitch = (-12.7, 14.4, 0.93) if native else (-7, 13, 1.08)
    orbit = dict(az=-math.pi/2, el=pitch, radius=z/math.sin(pitch),
                 target=[0, y + z/math.tan(pitch), 0])
    return f'0 {y} {z} 0 {pitch} {math.pi/2}', orbit


HEAD_MODEL = 'g1_course_head_display'
HEAD_LINK = 'optical_mount'
HEAD_TRACKING_TOPIC = '/g1_display/head/tracking'


def head_display_model(robot_path, profile):
    # Retain the RGB-D link-relative sensor pose/FOV and the established display clip.
    robot = ET.parse(robot_path)
    original = robot.find(".//link[@name='d435_link']/sensor[@type='rgbd_camera']")
    if original is None:
        raise ValueError('Walking model has no d435 RGB-D sensor')
    sensor = copy.deepcopy(original)
    sensor.set('type','camera');sensor.set('name','head_display_camera')
    sensor.find('topic').text = profile['head_topic']
    sensor.find('update_rate').text = str(profile['head']['hz'])
    for key in ('width','height'):
        sensor.find('camera/image/'+key).text = str(profile['head'][key])
    far = sensor.find('camera/clip/far')
    # The display RGB also supplies picking. Keep the original near/focal
    # calibration across frame rates. Only this camera sees the ceiling layer.
    market = market_enabled()
    if far is not None:
        far.text = '80' if market else '35'
    if market:
        mask = sensor.find('camera/visibility_mask')
        if mask is None:
            mask = ET.SubElement(sensor.find('camera'),'visibility_mask')
        mask.text = '14'
    model=ET.Element('model',name=HEAD_MODEL)
    ET.SubElement(model,'static').text='true'
    ET.SubElement(model,'pose').text='0 0 -100 0 0 0'
    ET.SubElement(model,'link',name=HEAD_LINK).append(sensor)
    plugin=ET.SubElement(model,'plugin',filename='gz-sim-python-system-loader-system',
                         name='gz::sim::systems::PythonSystemLoader')
    ET.SubElement(plugin,'module_name').text='head_camera_system'
    return model


def world_with_head_display(world_path, robot_path, *, crowd=None):
    name, profile=media_profile()
    step = ET.parse(robot_path).findtext('model/plugin/physics_step')
    if name=='legacy' and not crowd and not step:return world_path
    source=Path(world_path).resolve()
    tree=ET.parse(source)
    if step:
        tree.find('world/physics/max_step_size').text = step
    for element in tree.iter():
        if element.tag=='uri' or element.tag.endswith('_map'):
            value=(element.text or '').strip()
            if value and '://' not in value and not Path(value).is_absolute():
                element.text=str((source.parent/value).resolve())
    if crowd:
        from .pedestrians import add_walking_skins
        add_walking_skins(tree.find('world'), crowd, batch=name == 'local_fast')
    if name != 'legacy':
        tree.find('world').append(head_display_model(robot_path,profile))
    data=ET.tostring(tree.getroot(),encoding='utf-8',xml_declaration=True)
    cache=ROOT/'runtime/cache/head_camera_worlds'
    cache.mkdir(parents=True,exist_ok=True)
    output=cache/(hashlib.sha256(data).hexdigest()+'.sdf')
    if not output.is_file():
        with tempfile.NamedTemporaryFile(dir=cache,prefix='.world-',delete=False) as tmp:
            try:
                tmp.write(data)
                tmp.close()
                os.replace(tmp.name,output)
            finally:
                Path(tmp.name).unlink(missing_ok=True)
    return output
