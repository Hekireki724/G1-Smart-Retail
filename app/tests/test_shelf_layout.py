"""Cross-check the delivered startup world, physical shelf rows, SKU map and approach paths."""
import collections
import json
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

from codex_g1.course_arms import STOCK, product_sdf
from codex_g1.map_oracle import SupermarketMapOracle
from codex_g1.shelf_stock import FRONT_INSET
from codex_g1.station_reverse import station_at

ROOT = Path(__file__).resolve().parents[1]
SCENES = ROOT/'runtime/district/scenes'


def xyz(element, tag='pose'):
    return tuple(map(float,element.findtext(tag,'0 0 0').split()[:3]))


class ShelfLayout(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world = ET.parse(SCENES/'district.sdf').find('world')
        cls.fixtures = ET.parse(SCENES/'store_f1/geometry.sdf').find('world')
        cls.oracle = SupermarketMapOracle(ROOT,SCENES/'store_f1')

    def test_assortment_matches_the_pinned_upstream_if_available(self):
        source = ROOT.parent/'vendor/unitree_slam'
        if not (source/'SOURCE.json').is_file():
            self.skipTest('upstream source tree is optional in a runtime installation')
        reference = json.loads((source/'SOURCE.json').read_text())
        local = json.loads((ROOT/'config/shelf_assortment.json').read_text())
        self.assertEqual(local['upstream'],reference['repo']+'@'+reference['commit'])
        products = json.loads((source/'g1_course/worlds/supermarket/products.json').read_text())
        original = {row['name']:row for row in products if '_placeholder_' in row['source_item']
                    and row['name'].startswith('good_rack_')}
        self.assertEqual({item['original'] for item in local['products']}, set(original))
        for item in local['products']:
            spec = original[item['original']]
            with self.subTest(sku=item['kind']):
                self.assertEqual(item['kind'],spec['sku'])
                self.assertEqual(item['source_item'],spec['source_item'])
                self.assertEqual(item['zone'],spec['zone'])
                self.assertEqual(item['size'],spec['size'])
                self.assertEqual(item['mass'],spec['mass'])
                self.assertEqual(item['name'],{'milk_carton':'盒装牛奶','juice_box':'盒装果汁'}
                                 .get(spec['sku'],spec['label']))

    def test_upstream_variety_and_live_entities(self):
        kinds = collections.Counter(stock['kind'] for stock in STOCK.values())
        self.assertEqual(len(kinds),26)
        self.assertEqual(set(kinds.values()),{2})
        self.assertEqual(len([m for m in self.world.findall('model') if m.get('name') in STOCK]),52)
        for key,stock in STOCK.items():
            with self.subTest(key=key):
                model = self.world.find(f"model[@name='{key}']")
                row = self.oracle.by_id[stock['sku']]
                self.assertEqual(row['sdf_entity'],key)
                self.assertEqual(row['shelf_or_region'],stock['rack'])
                self.assertEqual(tuple(row['position']),stock['pick_center'])
                self.assertEqual(tuple(row['size_xyz_m']),stock['size'])
                self.assertEqual(model.findtext('static'),'false')
                self.assertEqual(xyz(model.find('link/collision/geometry/box'),'size'),stock['size'])
                self.assertAlmostEqual(float(model.findtext('link/inertial/mass')),stock['mass'])
                self.assertLess(math.dist(xyz(model),stock['pick_center']),.0031)
                respawn = ET.fromstring(product_sdf(key)).find('model')
                self.assertEqual(xyz(respawn),xyz(model))
                self.assertIsNone(self.fixtures.find(f"model[@name='{stock['original']}']"))
                for face in ('front','top'):
                    name = 'package_label_'+face
                    for source in (model,respawn):
                        self.assertIsNotNone(source.find(f"link/visual[@name='{name}']"))

    def test_product_and_open_gripper_clear_the_surrounding_shelf(self):
        for key,stock in STOCK.items():
            with self.subTest(key=key):
                rack = self.fixtures.find(f"model[@name='{stock['rack']}']")
                rx,ry,rz = xyz(rack)
                support = rack.find("link/collision[@name='shelf_1_collision']")
                shelf_w,shelf_d,shelf_h = xyz(support,'geometry/box/size')
                x,y,z = stock['pick_center']
                w,d,h = stock['size']
                deck = rz+xyz(support)[2]+shelf_h/2
                if stock['riser_height']:
                    riser = self.fixtures.find(f"model[@name='product_riser_{key}']")
                    px,py,pz = xyz(riser)
                    rw,rd,rh = xyz(riser.find('link/collision'),'geometry/box/size')
                    self.assertEqual((px,py),(x,y))
                    self.assertGreaterEqual(rw,w)
                    self.assertGreaterEqual(rd,d)
                    self.assertAlmostEqual(pz-rh/2,deck)
                    deck=pz+rh/2
                self.assertAlmostEqual(z-h/2,deck)
                self.assertAlmostEqual(y-d/2,ry-shelf_d/2+FRONT_INSET)
                self.assertLess(abs(x-rx)+w/2+.145,shelf_w/2)
                ceiling = rack.find("link/collision[@name='shelf_2_collision']")
                height = rz+xyz(ceiling)[2]-xyz(ceiling,'geometry/box/size')[2]/2
                self.assertGreater(height-(z+h/2+.065),.025)
                others = [(p['pick_center'][0],p['size'][0]) for k,p in STOCK.items()
                          if k!=key and p['rack']==stock['rack']]
                for row in self.oracle.products:
                    if row['sdf_entity']=='display_'+stock['rack'] and '_L1_f_' in row['product_id']:
                        others.append((row['position'][0],row['size_xyz_m'][0]))
                        self.assertAlmostEqual(row['position'][1]-row['size_xyz_m'][1]/2,
                                               y-d/2)
                for ox,ow in others:
                    self.assertGreaterEqual(abs(x-ox)-(w+ow)/2,.145-1.e-6)

    def test_staging_departure_and_loaded_checkout_paths(self):
        grid = self.oracle.grid
        for key,p in STOCK.items():
            with self.subTest(key=key):
                x,y,yaw = p['pick_dock']
                staging=(x,y-.85)
                departure=(x+.85,y-.43)
                arrival=(p['drop_dock'][0],p['drop_dock'][1]-.85)
                self.assertEqual(station_at('store_f1',(x+.04,y),yaw),(x,y))
                self.assertTrue(self.oracle.route(self.oracle.manifest['spawn'][:2],staging)['reachable'])
                self.assertTrue(grid.line_is_free(staging,(x,y)))
                self.assertTrue(grid.line_is_free((x,y),(x,y-.52)))
                self.assertTrue(grid.line_is_free((x,y-.52),departure))
                self.assertTrue(self.oracle.route(departure,arrival)['reachable'])
                self.assertTrue(grid.line_is_free(arrival,p['drop_dock'][:2]))
                top = self.fixtures.find("model[@name='human_interaction_counter']")
                deck = top.find("link/collision[@name='countertop_collision']")
                cx,cy,_ = xyz(top)
                width,depth,_ = xyz(deck,'geometry/box/size')
                radius = math.hypot(*p['size'][:2])/2
                self.assertGreater(width/2-abs(p['drop_center'][0]-cx)-radius,.017)
                self.assertGreater(depth/2-abs(p['drop_center'][1]-cy)-radius,.017)
