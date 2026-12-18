"""Regression checks for load continuity, carry clearance and shared rack geometry."""
from pathlib import Path
import json
import unittest
import xml.etree.ElementTree as ET

from codex_g1.extraction import load_profile, shelf_target
from codex_g1.shelf_stock import RACK_Y, STOCK, UPPER_DECK_Z

SCENES = Path(__file__).resolve().parents[1]/'runtime/district/scenes'


class ExtractionTests(unittest.TestCase):
    def test_load_precedes_recentering(self):
        self.assertEqual(load_profile(0.), (0.,1.))
        self.assertEqual(load_profile(.24), (1.,1.))
        self.assertEqual(load_profile(1.15), (1.,1.))
        self.assertEqual(load_profile(2.3), (1.,0.))
        seq = [load_profile(i*.002) for i in range(1300)]
        for (load,offset),(load2,offset2) in zip(seq,seq[1:]):
            self.assertTrue(0 <= load2-load < .013)
            self.assertTrue(0 <= offset-offset2 < .003)

    def test_carry_cannot_push_the_package_back_into_the_rail(self):
        for item in STOCK.values():
            with self.subTest(sku=item['id']):
                x,y,_ = item['pick_dock']
                _,d,h = item['size']
                rail = RACK_Y[item['rack']]-.4425
                last = None
                for mm in range(-35,231):
                    base = [x,y-.001*mm,.795]
                    target = [x,base[1]+.34,1.025]
                    guarded = shelf_target(target,base,item)
                    self.assertLess(target[1]+d/2,rail-.012)
                    if mm <= 50:
                        self.assertLessEqual(target[2]+h/2,UPPER_DECK_Z-.074)
                        self.assertGreater(target[2]-item['pick_center'][2],.075)
                    if mm >= 211:
                        self.assertFalse(guarded)
                        self.assertEqual(target,[x,base[1]+.34,1.025])
                    if last:
                        self.assertLess(max(abs(i-j) for i,j in zip(target,last)),.002)
                    last = target

    def test_shelf_faces_and_upper_stock_in_all_scene_variants(self):
        rows = json.loads((SCENES/'store_f1/products.json').read_text())['products']
        upper = {p['product_id']:p for p in rows if p['sdf_entity'].startswith('display_rack_')
                 and '_L2_' in p['product_id']}
        self.assertEqual(len(upper),262)
        for filename in ('store_f1/geometry.sdf','store_f1/environment.sdf','district.sdf'):
            scene = ET.parse(SCENES/filename)
            local = filename.endswith('geometry.sdf')
            z = lambda e: float(e.findtext('pose').split()[2])
            for name in RACK_Y:
                holder = scene.find(f"world/model[@name='{name}']") if local else scene
                prefix = '' if local else name+'__body__'
                for kind in ('visual','collision'):
                    deck = holder.find(f".//{kind}[@name='{prefix}shelf_2_{kind}']")
                    self.assertAlmostEqual(z(deck),UPPER_DECK_Z)
                    self.assertAlmostEqual(z(holder.find(f".//{kind}[@name='{prefix}top_trim_{kind}']")), UPPER_DECK_Z+.29)
            seen = set()
            for c in scene.iter('collision'):
                sku = c.get('name','').split('__')[-1].removesuffix('_display_body_collision')
                if sku in upper:
                    row = upper[sku]
                    self.assertAlmostEqual(z(c),row['position'][2])
                    self.assertAlmostEqual(z(c)-row['size_xyz_m'][2]/2,UPPER_DECK_Z+.0305)
                    seen.add(sku)
            self.assertEqual(seen,set(upper))
