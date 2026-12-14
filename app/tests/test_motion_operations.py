import json
import os
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from codex_g1.motion_operations import MotionOperations, write_switch


class MotionOperationsTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        (self.root/'runtime/course').mkdir(parents=True)
        self.cancel = threading.Event()
        self.env = SimpleNamespace(root=self.root, controller=SimpleNamespace(
            command_lock=threading.RLock(), navigation_cancel=self.cancel, stop=lambda: None))
        self.operations = MotionOperations(self.env)

    def test_requesting_current_mode_preserves_active_task(self):
        path = self.root/'runtime/locomotion/logs/state.json'
        path.parent.mkdir(parents=True)
        path.write_text(json.dumps({'motion_mode':'articulated'}))
        self.assertTrue(self.operations.acquire(False))
        receipt = self.operations.start('articulated')
        self.assertEqual(receipt['status'], 'success')
        self.assertEqual(self.operations.state()['id'], receipt['id'])
        self.assertFalse(self.cancel.is_set())
        self.assertTrue(self.operations.locked())
        self.operations.release()

    def test_recovery_reserves_admission_while_previous_worker_exits(self):
        entered = threading.Event()
        release = threading.Event()
        def recover(action):
            entered.set()
            release.wait(2)
            return {'action':action}
        self.operations.apply = recover
        self.assertTrue(self.operations.acquire(False))
        receipt = self.operations.start('posture')
        self.assertTrue(self.cancel.wait(1))
        self.assertFalse(self.operations.acquire(False))
        self.operations.release()
        self.assertTrue(entered.wait(1))
        with self.assertRaises(RuntimeError):
            self.operations.start('unstick')
        self.assertFalse(self.operations.acquire(False))
        release.set()
        self.assertTrue(self.operations.acquire(timeout=2))
        self.assertEqual(self.operations.state()['id'], receipt['id'])
        self.assertEqual(self.operations.state()['status'], 'success')
        self.operations.release()

    def test_new_stack_honors_switch_until_supervisor_verifies_physics(self):
        path = self.root/'runtime/locomotion/logs/state.json'
        path.parent.mkdir(parents=True)
        record = dict(operation='locked', status='running', started_at=time.time(), id='switch')
        with patch.dict(os.environ, G1_COURSE_INSTANCE='course'):
            write_switch(self.root, record)
            self.assertFalse(self.operations.acquire(False))
            self.assertIsNone(self.operations.state()['mode'])
            path.write_text(json.dumps({'motion_mode':'locked'}))
            self.assertEqual(self.operations.state()['mode'], 'locked')
            self.assertTrue(self.operations.state()['busy'])
            write_switch(self.root, dict(record,status='success'))
            self.assertTrue(self.operations.acquire(False))
            self.operations.release()
            os.utime(path,(1,1))
            self.assertIsNone(self.operations.state()['mode'])
        with patch.dict(os.environ, G1_COURSE_INSTANCE='next-course'):
            self.assertEqual(self.operations.state()['status'],'idle')
