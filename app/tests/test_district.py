"""Portal routing, scene map integrity, dynamic prediction and cancellable harness."""
import sys, tempfile, threading, unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'web')]
from codex_g1.district import District,scene_route,pedestrian_limit,npc_sdf,pedestrian_yields
from codex_g1.adaptive_speed import load_config,stopping_distance
from g1_chat import ChatManager

class Scenes(unittest.TestCase):
    def setUp(self):self.d=District(SimpleNamespace(root=ROOT,controller=None))
    def test_two_portals_connect_street_to_upstairs(self):
        route=scene_route(self.d.scenes,'outdoor','store_f2')
        self.assertEqual([p['target_scene'] for _,p in route],['store_f1','store_f2'])
        self.assertEqual(scene_route(self.d.scenes,'store_f2','store_f2'),[])
    def test_all_docks_and_portal_arrivals_clear(self):
        for key,catalog in self.d.catalogs.items():
            self.assertGreater(len(catalog.named()),6)
            self.assertTrue(all(p['reachable'] for p in catalog.named()),key)
            for portal in self.d.scenes[key]['portals']:
                grid=self.d.oracles[portal['target_scene']].grid
                ix,iy=grid.grid_index(*portal['arrival'][:2]);self.assertTrue(grid.free[iy,ix],portal['name'])
    def test_unknown_and_empty_queries_do_not_move(self):
        for text in ['未定义的神秘地点','']:
            self.assertEqual(self.d.resolve(text)['status'],'needs_clarification')
    def test_qualified_id_retains_scene(self):
        scene='store_f2';local=self.d.catalogs[scene].named()[0]['location_id']
        result=self.d.resolve(scene+':'+local)
        self.assertEqual((result['scene_id'],result['local_id']),(scene,local))
    def test_default_picker_lists_every_floor_with_unambiguous_ids(self):
        catalog=self.d.search()['locations']
        ids={row['location_id'] for row in catalog}
        self.assertEqual(len(ids),sum(len(c.named()) for c in self.d.catalogs.values()))
        for row in catalog:
            resolved=self.d.resolve(row['location_id'])
            self.assertEqual((resolved['position'],resolved['scene_id']),(row['position'],row['scene_id']))
    def test_all_named_docks_match_dialog_and_spoken_house_numbers(self):
        for row in self.d.search()['locations']:
            with self.subTest(name=row['name']):
                self.assertEqual(self.d.resolve(row['name']).get('location_id'), row['location_id'])
        for name in ('超市入口','去超市大门','室外超市入口'):
            self.assertEqual(self.d.resolve(name)['scene_id'], 'outdoor')
        self.assertEqual(self.d.resolve('请带我到北侧三号住宅')['local_id'], 'house_1_2')
        self.assertEqual(self.d.resolve('南侧一号住宅门旁收货架')['local_id'], 'parcel_house_-1_0')
        self.assertEqual(self.d.resolve('二楼超市入口')['status'], 'needs_clarification')
        self.assertEqual(self.d.resolve('二楼矿泉水')['status'], 'needs_clarification')

    def test_receiving_shelves_support_both_skus_and_reject_an_occupied_release(self):
        import math
        from codex_g1.course_arms import STOCK
        from codex_g1.residential import receiving_site,placement_geometry,require_free_slot
        for address in ('outdoor:house_1_0','outdoor:house_-1_3'):
            for sku,other in [('course_milk','course_juice'),('course_juice','course_milk')]:
                center,dock=receiving_site(address,sku)
                adjacent,_=receiving_site(address,other)
                sign=math.sin(dock[2])
                position=[dock[0],dock[1]+.34*sign,1.03]
                telemetry=dict(product_id=sku,held=True,product_position=position,
                               palms=[[dock[0]+d,position[1],position[2]] for d in (-.075,.075)],
                               inventory={sku:dict(position=position,rpy=[0,0,0]),
                                          other:dict(position=adjacent,rpy=[0,0,math.pi/4])})
                require_free_slot(telemetry,address,sku)
                geometry=placement_geometry(address,sku,center,[0,0,math.pi/4])
                self.assertGreater(geometry['edge_margin_m'],.015)
                self.assertAlmostEqual(geometry['bottom_gap_m'],0.)
                overhang=(center[0],center[1]-.04*sign,center[2])
                self.assertLess(placement_geometry(address,sku,overhang,[0,0,math.pi/4])['edge_margin_m'],0.)
                telemetry['inventory'][other]['position']=center
                with self.assertRaisesRegex(RuntimeError,'占用|净空'):
                    require_free_slot(telemetry,address,sku)
                self.assertEqual(center[2],.86+STOCK[sku]['size'][2]/2)
    def test_every_residential_product_dock_has_a_clear_approach(self):
        from scripts.verify_receiving_sites import verify
        from codex_g1.course_arms import STOCK
        checked=verify(ROOT)
        self.assertEqual(sum(len(entry['slots']) for entry in checked['addresses']),7*len(STOCK))
    def test_natural_floor_prefix_resolves_one_destination(self):
        for query,expected in [('去二楼咖啡休息区',('store_f2','cafe')),
                               ('超市一层收银台前',('store_f1','checkout_front')),
                               ('请带我去邻里超市二楼咖啡休息区',('store_f2','cafe')),
                               ('超市收银台前',('store_f1','checkout_front'))]:
            with self.subTest(query=query):
                result=self.d.resolve(query)
                self.assertEqual((result['scene_id'],result['local_id']),expected)
        self.assertEqual(self.d.resolve('超市二楼收银台前')['status'],'needs_clarification')
    def test_remote_portal_interaction_rejected(self):
        self.d.env.controller=SimpleNamespace(control_pose=lambda:{'position':[100,100,0]})
        with self.assertRaises(ValueError):self.d.transition_to(self.d.scenes['store_f1']['portals'][0])
    def test_checkout_route_ends_at_requested_dock_not_grid_center(self):
        oracle=self.d.oracles['store_f1'];goal=self.d.catalogs['store_f1'].get('checkout_front')['position']
        route=oracle.route([0,-8],goal)
        self.assertTrue(route['reachable'])
        self.assertEqual(route['waypoints'][-1],goal)
        self.assertTrue(all(oracle.grid.line_is_free(a,b) for a,b in zip(route['waypoints'],route['waypoints'][1:])))
    def test_public_stops_and_manipulation_staging_points_allow_full_turns(self):
        import math,xml.etree.ElementTree as E
        from codex_g1.map_builder import _collision_footprints
        from codex_g1.adaptive_speed import rotation_map_is_free
        for scene,oracle in self.d.oracles.items():
            footprints=_collision_footprints(E.parse(oracle.manifest['source_sdf']).find('world'))[0]
            for dock in self.d.catalogs[scene].named():
                x,y=dock['position']
                if dock['kind']=='manipulation':
                    # Arms work beside a shelf. Turn in the aisle, then approach the support face-on.
                    facing=-1 if scene=='outdoor' and y<0 else 1
                    aisle=(x,y-.85*facing)
                    self.assertTrue(oracle.grid.line_is_free(aisle,(x,y)),dock['name'])
                    for rate in (-.17,.17):
                        for offset in (-.04,0.,.04):
                            for angle in (-5,0,5):
                                self.assertTrue(rotation_map_is_free(footprints,(x+offset,y-.06*facing),
                                    facing*math.pi/2+math.radians(angle),rate,load_config()),dock['name'])
                    x,y=aisle
                for i in range(24):
                    self.assertTrue(rotation_map_is_free(footprints,(x,y),i*math.pi/12,.3,load_config()),(scene,dock['name'],i))
    def test_checkout_counter_support_and_directional_clearance(self):
        import math, xml.etree.ElementTree as E
        from codex_g1.course_arms import DROP_CENTER,DROP_DOCK
        from codex_g1.map_builder import _collision_footprints
        from codex_g1.adaptive_speed import rotation_map_is_free
        oracle = self.d.oracles['store_f1']
        footprints = _collision_footprints(E.parse(oracle.manifest['source_sdf']).find('world'))[0]
        top = next(f for f in footprints if f.model=='human_interaction_counter' and f.collision=='countertop_collision')
        half_diagonal = math.hypot(.09,.08)/2
        self.assertLess(top.y-top.hy,DROP_CENTER[1]-half_diagonal)
        self.assertGreater(top.y+top.hy,DROP_CENTER[1]+half_diagonal)
        self.assertAlmostEqual(top.max_z,DROP_CENTER[2]-.10)
        x,y,yaw = DROP_DOCK
        self.assertTrue(oracle.grid.line_is_free((x,y-.85),(x,y)))
        for rate in (-.17,.17):
            for offset in (-.04,0.,.04):
                for angle in (-5,0,5):
                    self.assertTrue(rotation_map_is_free(footprints,(x+offset,y-.06),
                        yaw+math.radians(angle),rate,load_config()))
            self.assertFalse(rotation_map_is_free(footprints,(x,y),yaw,rate,load_config()))
    def test_npc_model_includes_real_collision(self):
        import xml.etree.ElementTree as E
        spec={**self.d.scenes['outdoor']['npcs'][0],'scene_id':'outdoor'}
        model=E.fromstring(npc_sdf(spec)).find('model')
        self.assertIsNotNone(model.find('link/collision/geometry/cylinder'))
        self.assertEqual(model.find('plugin/module_name').text,'npc_system')
    def test_public_mission_preserves_result_without_dense_trajectories(self):
        self.d.mission={'status':'success','legs':[{'status':'success','distance_to_goal_m':.07,'route':{'waypoints':[[0,0]]},'execution':{'path':[[0,0]]*1000,'collision_events':0}}]}
        result=self.d.public_mission()
        self.assertEqual(result['legs'][0]['execution'],{'collision_events':0})
        self.assertEqual(result['legs'][0]['distance_to_goal_m'],.07)
        self.assertEqual(len(self.d.mission['legs'][0]['execution']['path']),1000)

class Avoidance(unittest.TestCase):
    def setUp(self):
        self.cfg=load_config();self.pose={'position':[0,0,0],'yaw':0,'linear_velocity':[1,0,0]}
    def person(self,x,y,vx=0,vy=0):return {'id':'test','position':[x,y],'velocity':[vx,vy],'radius':.28}
    def test_parallel_pedestrian_does_not_impose_lowest_speed(self):
        result=pedestrian_limit(self.pose,1,0,[self.person(0,1.3,1,0)],self.cfg)
        self.assertEqual(result['limit'],self.cfg['max_linear'])
    def test_crossing_person_reduces_speed_before_collision(self):
        result=pedestrian_limit(self.pose,1,0,[self.person(1.3,1,0,-.7)],self.cfg)
        self.assertLess(result['limit'],1)
    def test_close_person_forces_stop(self):
        result=pedestrian_limit(self.pose,1,0,[self.person(.6,0)],self.cfg)
        self.assertEqual(result['limit'],0)
    def test_person_yields_to_parked_robot_but_can_walk_away(self):
        self.assertTrue(pedestrian_yields((1.1,0),(1.08,0),(0,0)))
        self.assertFalse(pedestrian_yields((.9,0),(.92,0),(0,0)))
        self.assertFalse(pedestrian_yields((0,1.4),(.03,1.4),(0,0)))
    def test_measured_fast_stop_fits_braking_envelope(self):
        # Actual isolated Gazebo test: 0.967 m/s -> stationary traveled 1.546 m.
        self.assertGreater(stopping_distance(.967,self.cfg),1.546)

class Harness(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.m=ChatManager(Path(self.temp.name),start=False);self.m.token='now'
    def tearDown(self):self.temp.cleanup()
    def test_one_call_waits_for_server_verified_result(self):
        def api(path,body=None,**kwargs):
            if path=='/district/navigate':return {'id':'m','status':'running','stage':'planning'}
            if path=='/district/mission':
                self.assertEqual(body,{'mission_id':'m'});return {'id':'m','status':'success','scene_id':'store_f2'}
            return {}
        with patch('g1_chat.remote',side_effect=api) as remote,patch('g1_chat.time.sleep'):
            result=self.m.tool('now','navigate',{'destination':'图书区'})
        self.assertEqual(result['status'],'success');self.assertFalse(self.m.motion_lock.locked())
        self.assertEqual([c.args[0] for c in remote.call_args_list],['/oracle/prepare','/district/navigate','/district/mission'])
    def test_revoke_interrupts_single_call_and_cancels_server(self):
        def api(path,body=None,**kwargs):
            if path=='/district/navigate':self.m.token='new';return {'id':'m','status':'running'}
            return {}
        with patch('g1_chat.remote',side_effect=api) as remote:
            with self.assertRaises(PermissionError):self.m.navigate('now','超市')
        self.assertIn('/oracle/cancel',[c.args[0] for c in remote.call_args_list]);self.assertFalse(self.m.motion_lock.locked())
    def test_network_failure_requests_stop_and_releases_owner(self):
        def api(path,body=None,**kwargs):
            if path=='/district/navigate':return {'id':'m','status':'running'}
            if path=='/district/mission':raise TimeoutError('SSH disconnected')
            return {}
        with patch('g1_chat.remote',side_effect=api) as remote,patch('g1_chat.time.sleep'):
            with self.assertRaises(TimeoutError):self.m.navigate('now','超市')
        self.assertIn('/oracle/cancel',[c.args[0] for c in remote.call_args_list]);self.assertTrue(self.m.motion_done.is_set())

if __name__=='__main__':unittest.main()
