import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch
from g1_chat import ChatManager


class ControlTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.manager=ChatManager(Path(self.tmp.name),start=False)
        self.manager.token='current'

    def tearDown(self):self.tmp.cleanup()

    def test_revoked_token_cannot_move(self):
        with patch('g1_chat.remote') as api:
            with self.assertRaises(PermissionError):
                self.manager.tool('old','step',{'actions':['MOVE_FORWARD']})
            api.assert_not_called()

    def test_interrupt_waits_for_old_navigation_and_rejects_old_commands(self):
        active=threading.Event();cancelled=threading.Event()
        def api(path,body=None,**kwargs):
            if path=='/oracle/product':return {'product_id':'milk','navigation_goal':{'reachable':True}}
            if path=='/oracle/navigate':
                active.set();cancelled.wait(3);raise RuntimeError('navigation cancelled by user')
            if path=='/oracle/cancel':cancelled.set()
            return {}
        with patch('g1_chat.remote',side_effect=api):
            self.manager.tool('current','navigate_to_product',{'product_id':'milk'})
            self.assertTrue(active.wait(1))
            with self.assertRaises(RuntimeError):
                self.manager.tool('current','step',{'actions':['TURN_LEFT']})
            self.manager.submit('停止',stop_only=True)
            self.assertTrue(self.manager.motion_done.wait(2))
            deadline=time.monotonic()+2
            while self.manager.phase!='idle' and time.monotonic()<deadline:time.sleep(.01)
            self.assertEqual(self.manager.phase,'idle')
            with self.assertRaises(PermissionError):
                self.manager.tool('current','step',{'actions':['MOVE_FORWARD']})
            self.assertFalse(self.manager.motion_lock.locked())

    def test_async_navigation_reports_actual_result(self):
        def api(path,body=None,**kwargs):
            if path=='/oracle/product':return {'product_id':'milk','navigation_goal':{'reachable':True}}
            if path=='/oracle/navigate':return {'status':'success','distance_to_goal_m':.03,'navigation_seconds':2}
            return {}
        with patch('g1_chat.remote',side_effect=api):
            self.manager.tool('current','navigate_to_product',{'product_id':'milk'})
            self.assertTrue(self.manager.motion_done.wait(1))
            result=self.manager.tool('current','navigation_status',{})
            self.assertEqual(result['status'],'success')
            self.assertEqual(result['distance_to_goal_m'],.03)

    def test_location_navigation_uses_coordinates_api_and_actual_result(self):
        target={'location_id':'checkout_front','name':'收银台前','position':[5.05,-4.65],'reachable':True}
        def api(path,body=None,**kwargs):
            if path=='/oracle/location':return target
            if path=='/oracle/navigate_location':
                self.assertEqual(body['location_id'],'checkout_front')
                return {'status':'success','location':target,'distance_to_goal_m':.04,'navigation_seconds':3}
            if path in ('/oracle/product','/oracle/navigate','/oracle/task'):
                self.fail('named location must not require a product')
            return {}
        with patch('g1_chat.remote',side_effect=api):
            submitted=self.manager.tool('current','navigate_to_location',{'location_id':'checkout_front'})
            self.assertEqual(submitted['status'],'running')
            self.assertTrue(self.manager.motion_done.wait(1))
            result=self.manager.tool('current','navigation_status',{})
            self.assertEqual(result['status'],'success')
            self.assertEqual(result['location']['position'],[5.05,-4.65])

    def test_unreachable_location_never_starts_motion(self):
        with patch('g1_chat.remote',return_value={'reachable':False}) as api:
            with self.assertRaises(ValueError):
                self.manager.tool('current','navigate_to_location',{'location_id':'blocked'})
            api.assert_called_once_with('/oracle/location',{'location_id':'blocked'})
            self.assertFalse(self.manager.motion_lock.locked())

    def test_locations_cannot_be_changed_during_motion(self):
        self.manager.motion_lock.acquire()
        try:
            with patch('g1_chat.remote') as api:
                with self.assertRaises(RuntimeError):
                    self.manager.tool('current','set_map_location',{'location_id':'waiting'})
                api.assert_not_called()
        finally:self.manager.motion_lock.release()

    def test_batch_actions_use_one_remote_execution(self):
        actions=['TURN_LEFT']*6+['MOVE_FORWARD']*2
        def api(path,body=None,**kw):
            if path=='/oracle/actions':return {'status':'completed','completed_actions':8}
            return {}
        with patch('g1_chat.remote',side_effect=api) as remote:
            result=self.manager.tool('current','step',{'actions':actions})
            self.assertEqual(result['status'],'running')
            self.assertTrue(self.manager.motion_done.wait(2))
            self.assertEqual(self.manager.nav['status'],'completed')
            self.assertEqual([c.args[0] for c in remote.call_args_list],['/oracle/prepare','/oracle/actions'])

    def test_batch_limits_reject_before_motion(self):
        with patch('g1_chat.remote') as api:
            for actions in ([],['TURN_LEFT']*13,['MOVE_FORWARD']*5):
                with self.assertRaises(ValueError):self.manager.tool('current','step',{'actions':actions})
            api.assert_not_called()

    def test_idle_chat_stop_preserves_browser_task(self):
        with patch('g1_chat.remote') as api, patch('g1_chat.threading.Thread'):
            self.manager.submit('停止',stop_only=True)
            self.manager._replace_turn(self.manager.generation,'停止',True)
            api.assert_not_called()

    def test_fetch_reports_real_failure_with_matching_id(self):
        def api(path, body=None, **kwargs):
            if path == '/course/task':
                return {'id':'milk-test','status':'running'}
            if path == '/course/state':
                return {'task':{'id':'milk-test','status':'failed','error':'contact'}}
            return {}
        with patch('g1_chat.remote',side_effect=api), patch('g1_chat.time.sleep'):
            result=self.manager.tool('current','fetch_product',{'product':'course_milk','destination':'course_delivery'})
        self.assertEqual(result,{'id':'milk-test','status':'failed','error':'contact'})
        self.assertTrue(self.manager.motion_done.is_set())

    def test_combined_navigation_and_delivery_waits_for_matching_order(self):
        stages = iter(['carrying','outside_with_order','doorstep_released'])
        def api(path, body=None, **kwargs):
            if path == '/district/navigate':
                return {'id':'visit','status':'success','scene_id':'store_f2'}
            if path == '/course/task':
                self.assertEqual(body['mode'], 'delivery')
                self.assertEqual(body['destination'], 'outdoor:house_1_2')
                self.assertEqual(body['product'], 'course_mineral_water')
                return {'id':'water','status':'running'}
            if path == '/course/state':
                stage = next(stages)
                return {'task':dict(id='water',stage=stage,
                                    status='success' if stage=='doorstep_released' else 'running')}
            return {}
        with patch('g1_chat.remote', side_effect=api), patch('g1_chat.time.sleep'):
            visit = self.manager.tool('current','navigate',{'destination':'二楼咖啡休息区'})
            self.assertEqual(visit['scene_id'], 'store_f2')
            result = self.manager.tool('current','fetch_product',
                                       {'product':'course_mineral_water','destination':'outdoor:house_1_2'})
        self.assertEqual(result, {'id':'water','status':'success','stage':'doorstep_released'})
        self.assertTrue(self.manager.motion_done.is_set())

    def test_idle_task_does_not_cancel_but_prefix_is_injected(self):
        from g1_chat import NAVIGATION_TASK_PROMPT
        with patch('g1_chat.remote') as api, patch('g1_chat.shutil.which', return_value='test-codex'), \
             patch('g1_chat.threading.Thread'), patch('g1_chat.subprocess.Popen') as launch:
            self.manager.submit('去收银台')
            self.manager._replace_turn(self.manager.generation,'去收银台',False)
            api.assert_not_called()
            self.assertEqual(launch.call_args.args[0][-1],NAVIGATION_TASK_PROMPT+'去收银台')
            self.assertEqual(self.manager.messages[-1]['text'],'去收银台')
            self.assertIsNone(launch.call_args.kwargs['stderr'])

if __name__=='__main__':unittest.main()
