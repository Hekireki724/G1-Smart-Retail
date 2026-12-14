import math
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from codex_g1.course_arms import STOCK
from codex_g1.shopping_inventory import ShelfInventory


class District:
    def __init__(self, scene, names):
        self.active = scene
        self.names = set(names)
        self.created = {}

    def entities(self):
        return self.names.copy()

    def remove_models(self, names):
        self.names.difference_update(names)

    def create_models(self, models):
        for xml in models:
            self.create(xml)

    def create(self, xml):
        model = ET.fromstring(xml).find('model')
        key = model.attrib['name']
        if key in self.names:
            raise ValueError('duplicate')
        self.created[key] = list(map(float,model.findtext('pose').split()))
        self.names.add(key)


class InventoryTransitions(unittest.TestCase):
    def setUp(self):
        self.inventory = ShelfInventory(STOCK)
        self.arm = dict(available=True,product_id='course_juice',held=True,inventory={
            key:{'position':list(item['pick_center']), 'rpy':[0.,0.,0.]} for key,item in STOCK.items()})
        self.district = District('store_f1', STOCK)

    def test_held_juice_transfers_without_recreating_it_or_the_milk(self):
        self.inventory.unload(self.district,self.arm,'course_juice')
        self.assertEqual(self.district.names, {'course_juice'})
        self.district.active = 'outdoor'
        self.inventory.load(self.district,'outdoor','course_juice')
        self.assertEqual(self.district.created,{})
        self.inventory.locations['course_juice']=('outdoor',None)
        self.arm['held']=False
        placed=[19.25,-7.53,.9625]
        self.arm['inventory']={'course_juice':{'position':placed,'rpy':[.001,.002,.007]}}
        self.inventory.unload(self.district,self.arm)
        self.district.active='store_f1'
        self.inventory.load(self.district,'store_f1')
        self.assertEqual(self.district.names,set(STOCK)-{'course_juice'})
        self.assertLess(math.dist(self.district.created['course_milk'][:3],STOCK['course_milk']['pick_center']),1e-6)
        self.district.active='outdoor'
        self.district.names.clear()
        self.inventory.load(self.district,'outdoor')
        self.assertEqual(self.district.created['course_juice'],[*placed,.001,.002,.007])

    def test_invalid_second_measurement_keeps_both_entities(self):
        self.arm['held']=False
        self.arm['inventory']['course_juice']['rpy']=None
        with self.assertRaises(RuntimeError):
            self.inventory.unload(self.district,self.arm)
        self.assertEqual(self.district.names,set(STOCK))

    def test_process_restart_preserves_delivered_stock_only_within_the_same_world(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'inventory.json'
            original = ShelfInventory(STOCK,path,'first')
            original.update_locations({'course_juice':('outdoor',[-1.,2.,.9625,0.,0.,0.])})
            self.assertEqual(ShelfInventory(STOCK,path,'first').locations, original.locations)
            self.assertEqual(ShelfInventory(STOCK,path,'next').locations['course_juice'], ('store_f1',None))

    def test_stock_is_per_sku_and_tracks_held_item(self):
        rows={row['id']:row for row in self.inventory.catalog('store_f1',self.arm)}
        self.assertTrue(rows['course_milk']['in_stock'])
        self.assertFalse(rows['course_juice']['in_stock'])
