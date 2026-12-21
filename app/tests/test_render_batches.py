"""Check baked Gazebo primitive topology, sensor masks, exclusions and publication."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

from codex_g1 import render_batches as batches


BOX = '<box><size>2 3 5</size></box>'
CYLINDER = '<cylinder><radius>0.25</radius><length>1.5</length></cylinder>'
COLOR = '<ambient>0.3 0.4 0.8 1</ambient><diffuse>0.3 0.4 0.8 1</diffuse>'


def visual(name, shape=BOX, pose='1 -2 3 0.4 -0.7 1.1', material=COLOR, extra=''):
    return (f'<visual name="{name}"><geometry>{shape}</geometry><pose>{pose}</pose>'
            f'<material>{material}</material>{extra}</visual>')


def shop(visuals):
    return ('<sdf version="1.10"><world name="shop"><model name="scene_environment">'
            '<static>true</static><link name="shelves">' + visuals +
            '<collision name="contact"><geometry>'+BOX+'</geometry></collision></link></model>'
            '<model name="milk"><static>false</static><link name="body">' +
            visual('carton')+visual('cap')+'</link></model></world></sdf>')


def signature(element):
    return ET.tostring(element, encoding='unicode')


def successive_rotations(xyz, rpy):
    x,y,z = xyz
    r,p,yaw = rpy
    y,z = y*math.cos(r)-z*math.sin(r), y*math.sin(r)+z*math.cos(r)
    x,z = x*math.cos(p)+z*math.sin(p), -x*math.sin(p)+z*math.cos(p)
    return (x*math.cos(yaw)-y*math.sin(yaw), x*math.sin(yaw)+y*math.cos(yaw), z)


class RenderBatchTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.source = self.folder/'environment.sdf'
        cache = patch.object(batches, 'CACHE_ROOT', self.folder/'cache')
        threshold = patch.object(batches, 'MIN_LINK_VISUALS', 2)
        switch = patch.dict(os.environ, {'G1_RENDER_BATCHES':'1'})
        for patcher in (cache, threshold, switch):
            patcher.start()
            self.addCleanup(patcher.stop)

    def test_positions_normals_uv_and_native_triangle_order(self):
        inputs = (('box', BOX, (2,3,5)), ('cylinder', CYLINDER, (.5,.5,1.5)))
        self.source.write_text(shop(''.join(visual(kind, geom) for kind,geom,scale in inputs)))
        output = batches.render_scene(self.source)
        generated = ET.parse(output).find(".//visual/geometry/mesh/uri")
        self.assertIsNotNone(generated)
        mesh = Path(generated.text)
        self.assertTrue(mesh.is_absolute())
        rows = [line.split() for line in mesh.read_text().splitlines()]
        material_file = mesh.parent / rows[0][1]
        self.assertEqual(rows[0][0], 'mtllib')
        self.assertIn(['usemtl','course_surface'],rows)
        self.assertIn('newmtl course_surface',material_file.read_text().splitlines())
        self.assertIn('Kd 0.3 0.4 0.8',material_file.read_text().splitlines())
        self.assertIn('d 1',material_file.read_text().splitlines())
        raw = json.loads(batches.TEMPLATE.read_text())
        vertices = [[float(v) for v in row[1:]] for row in rows if row[0]=='v']
        normals = [[float(v) for v in row[1:]] for row in rows if row[0]=='vn']
        uv = [[float(v) for v in row[1:]] for row in rows if row[0]=='vt']
        triangles = [row[1:] for row in rows if row[0]=='f']
        vertex_offset = face_offset = 0
        for name, _, scale in inputs:
            template = raw[name]
            for i, (v,n,texcoord) in enumerate(zip(template['vertices'],template['normals'],template['uv'])):
                coords = successive_rotations([v[j]*scale[j] for j in range(3)],(.4,-.7,1.1))
                normal = successive_rotations([n[j]/scale[j] for j in range(3)],(.4,-.7,1.1))
                for j, shift in enumerate((1,-2,3)):
                    self.assertAlmostEqual(vertices[vertex_offset+i][j],coords[j]+shift,places=9)
                    self.assertAlmostEqual(normals[vertex_offset+i][j],normal[j]/math.hypot(*normal),places=9)
                self.assertEqual(uv[vertex_offset+i],texcoord)
            for i, triangle in enumerate(template['triangles']):
                face = [vertex_offset+j+1 for j in triangle]
                self.assertEqual(triangles[face_offset+i],[f'{x}/{x}/{x}' for x in face])
            vertex_offset += len(template['vertices'])
            face_offset += len(template['triangles'])
        self.assertEqual(len(vertices),vertex_offset)
        self.assertEqual(len(triangles),face_offset)

    def test_only_equivalent_opaque_visuals_merge(self):
        mask='<visibility_flags>3</visibility_flags><cast_shadows>false</cast_shadows>'
        ineligible = [visual('transparent',extra='<transparency>.25</transparency>'),
                      visual('alpha',material=COLOR.replace('0.8 1','0.8 0.3')),
                      visual('textured',material=COLOR+'<pbr><metal><albedo_map>/assets/label.png</albedo_map></metal></pbr>'),
                      visual('animated_ref').replace('<pose>', '<pose relative_to="other">'),
                      visual('sphere','<sphere><radius>1</radius></sphere>'),
                      visual('decorated',extra='<plugin name="surface" filename="plugin"/>')]
        eligible = visual('masked_one',extra=mask)+visual('masked_two',CYLINDER,extra=mask)+visual('one')+visual('two')
        self.source.write_text(shop(eligible+''.join(ineligible)))
        before = ET.parse(self.source)
        output = ET.parse(batches.render_scene(self.source))
        vis = output.findall(".//link[@name='shelves']/visual")
        merged = [v for v in vis if v.find('geometry/mesh') is not None]
        self.assertEqual(len(merged),2)
        self.assertEqual({v.findtext('visibility_flags') for v in merged},{None,'3'})
        self.assertEqual({v.findtext('cast_shadows') for v in merged},{None,'false'})
        self.assertEqual(len(vis),len(ineligible)+2)
        self.assertEqual([signature(v) for v in before.findall('.//collision')],
                         [signature(v) for v in output.findall('.//collision')])
        milk = ".//model[@name='milk']"
        self.assertEqual(signature(before.find(milk)),signature(output.find(milk)))
        for item in ineligible:
            name=ET.fromstring(item).get('name')
            self.assertEqual(signature(before.find(f".//visual[@name='{name}']")),signature(output.find(f".//visual[@name='{name}']")))

    def test_cache_reuse_concurrency_and_input_change(self):
        initial = shop(visual('first')+visual('second',CYLINDER))
        self.source.write_text(initial)
        with ThreadPoolExecutor(max_workers=4) as pool:
            paths = list(pool.map(batches.render_scene, [self.source]*4))
        self.assertEqual(len(set(paths)),1)
        self.assertEqual(self.source.read_text(),initial)
        generated = paths[0]
        timestamp = generated.stat().st_mtime_ns
        self.assertEqual(batches.render_scene(self.source).stat().st_mtime_ns,timestamp)
        first_mesh=ET.parse(generated).findtext('.//mesh/uri')
        self.source.write_text(initial.replace('name="shop"', 'name="changed"'))
        second=batches.render_scene(self.source)
        self.assertNotEqual(generated,second)
        self.assertEqual(ET.parse(second).findtext('.//mesh/uri'),first_mesh)
        self.assertEqual(len(list(batches.CACHE_ROOT.rglob('*.obj'))),1)

    def test_lidar_tiles_share_rgb_colours_only_on_static_range_surfaces(self):
        scan = '<visibility_flags>1</visibility_flags>'
        texture = '<pbr><metal><albedo_map>/assets/label.png</albedo_map></metal></pbr>'
        tinted = COLOR.replace('0.8 1', '0.8 0.72')
        origin = '1 1 .8 0 0 0'
        samples = [
            visual('label', pose=origin, material=COLOR+texture, extra=scan),
            visual('plain', CYLINDER, pose=origin, material=COLOR.replace('0.4', '0.9'), extra=scan),
            visual('glass', pose=origin, material=tinted, extra=scan),
            visual('glass2', pose=origin, material=tinted, extra=scan),
        ]
        separate = [
            visual('rgb', pose=origin, material=COLOR+texture, extra='<visibility_flags>4</visibility_flags>'),
            visual('mixed', pose=origin, material=tinted, extra='<visibility_flags>3</visibility_flags>'),
            visual('far', pose='9 1 .8 0 0 0', extra=scan),
            visual('dark', pose=origin, extra=scan+'<cast_shadows>false</cast_shadows>'),
            visual('custom', pose=origin, material=COLOR+texture.replace('albedo_map','normal_map'), extra=scan),
        ]
        self.source.write_text(shop(''.join(samples+separate)))
        original = ET.parse(self.source)
        with patch.dict(os.environ, G1_FAST_SIM='1', G1_LIDAR_BATCHES='0'):
            standard = batches.render_scene(self.source)
        with patch.dict(os.environ, G1_FAST_SIM='1'):
            os.environ.pop('G1_LIDAR_BATCHES', None)
            accelerated = batches.render_scene(self.source)
        self.assertNotEqual(standard, accelerated)
        self.assertEqual(standard, self.source)
        result = ET.parse(accelerated)
        meshes = [v for v in result.iter('visual') if v.find('geometry/mesh') is not None]
        self.assertEqual(len(meshes), 2)
        self.assertEqual({v.findtext('visibility_flags') for v in meshes}, {'1'})
        self.assertEqual({v.findtext('material/diffuse').split()[-1] for v in meshes}, {'1', '0.72'})
        templates = json.loads(batches.TEMPLATE.read_text())
        triangles = 0
        for mesh in meshes:
            self.assertIsNone(mesh.find('material/pbr'))
            lines = Path(mesh.findtext('geometry/mesh/uri')).read_text().splitlines()
            triangles += sum(line.startswith('f ') for line in lines)
        self.assertEqual(triangles, 3*len(templates['box']['triangles']) + len(templates['cylinder']['triangles']))
        for raw in separate:
            name = ET.fromstring(raw).get('name')
            selector = f".//visual[@name='{name}']"
            self.assertEqual(signature(original.find(selector)), signature(result.find(selector)))
        for selector in ('.//collision', ".//model[@name='milk']"):
            self.assertEqual(signature(original.find(selector)), signature(result.find(selector)))

    def test_original_file_for_disable_relative_reference_and_small_group(self):
        self.source.write_text(shop(visual('one')+visual('two')))
        with patch.dict(os.environ, {'G1_RENDER_BATCHES':'0'}):
            self.assertEqual(batches.render_scene(self.source),self.source)
            self.assertFalse(batches.CACHE_ROOT.exists())
        self.source.write_text(shop(visual('one')+visual('two')+
                                   visual('label',material=COLOR+'<pbr><metal><albedo_map>textures/label.png</albedo_map></metal></pbr>')))
        self.assertEqual(batches.render_scene(self.source),self.source)
        self.source.write_text(shop(visual('only')))
        self.assertEqual(batches.render_scene(self.source),self.source)


if __name__ == '__main__':
    unittest.main()
