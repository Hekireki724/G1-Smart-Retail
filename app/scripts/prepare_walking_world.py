#!/usr/bin/env python3
"""Prepare B's own dynamic robot and supermarket, retaining shared assets read-only."""
from pathlib import Path
import json
import xml.etree.ElementTree as E
from build_walking_model import build
ROOT=Path(__file__).resolve().parents[1]
def main():
    models=ROOT/'runtime/locomotion/models';models.mkdir(parents=True,exist_ok=True)
    model=build(implicit=True)
    # Both low-mounted scanners would otherwise see the robot's swinging feet.
    # Use object identity via rendering layers, never discard close external hits.
    for visual in model.iter('visual'):
        flags=visual.find('visibility_flags')
        if flags is None:flags=E.SubElement(visual,'visibility_flags')
        flags.text='2'
    for sensor in model.iter('sensor'):
        camera = sensor.find('camera')
        if camera is not None:
            # Display the robot (bit 2) and decorated fixtures (bit 4).
            mask = camera.find('visibility_mask')
            if mask is None:mask = E.SubElement(camera, 'visibility_mask')
            mask.text = '6'
        if sensor.get('type')=='gpu_lidar':
            lidar=sensor.find('lidar')
            mask=lidar.find('visibility_mask')
            if mask is None:mask=E.SubElement(lidar,'visibility_mask')
            mask.text='1'
    E.indent(model)
    E.ElementTree(model).write(models/'g1_walking.sdf',encoding='utf-8',xml_declaration=True)
    world=E.parse(ROOT/'runtime/worlds/g1_supermarket.sdf')
    physics=world.find('world/physics')
    if physics is None:physics=E.SubElement(world.find('world'),'physics',name='walking',type='ignored')
    for tag,value in [('max_step_size','0.002'),('real_time_factor','1.0')]:
        child=physics.find(tag)
        if child is None:child=E.SubElement(physics,tag)
        child.text=value
    # Disable expensive decorative shadows, retaining all geometry and contacts.
    for light in world.findall('.//light'):
        shadow=light.find('cast_shadows')
        if shadow is None:shadow=E.SubElement(light,'cast_shadows')
        shadow.text='false'
    world.write(ROOT/'runtime/worlds/g1_supermarket_walking.sdf',encoding='utf-8',xml_declaration=True)
    manifest_path=ROOT/'data/manifest.json'
    manifest=json.loads(manifest_path.read_text())
    manifest['runtime_world']=str(ROOT/'runtime/worlds/g1_supermarket_walking.sdf')
    manifest['runtime_g1_model']=str(models/'g1_walking.sdf')
    manifest['sensor_profiles']={'lite':str(models/'g1_walking.sdf')}
    manifest['robot']['execution_backend']='joint_policy'
    manifest['robot']['body_joints']=29
    manifest_path.write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
    print('Prepared physical G1 and B supermarket world.')
if __name__=='__main__':main()
