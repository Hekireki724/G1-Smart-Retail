import unittest
from unittest.mock import Mock
from camera_pose_queue import PoseMailbox


class ObserverPoseTests(unittest.TestCase):
    def setUp(self):
        self.queue=PoseMailbox()
        self.a=dict(az=.3,el=.6,radius=12,target=[0.,0.,.9])
        self.b=dict(self.a,az=.8)

    def test_failed_request_does_not_taint_next_receipt_and_waits_for_a_new_view(self):
        first=self.queue.submit(self.a)
        bad=Mock(side_effect=TimeoutError('set_pose timeout'))
        self.queue.apply_one(bad,lambda:400)
        self.assertEqual(bad.call_count,3)
        self.assertEqual(self.queue.status(401)['failed_seq'],first['seq'])
        nxt=self.queue.submit(self.b)
        self.assertEqual(nxt,dict(queued=True,seq=2))
        self.assertEqual(self.queue.status(401)['error'],'')
        setter=Mock(side_effect=[TimeoutError('once'),None])
        self.queue.apply_one(setter,lambda:412)
        self.assertEqual(setter.call_count,2)
        self.assertFalse(self.queue.status(413)['ready'])
        final=self.queue.status(414)
        self.assertTrue(final['ready'])
        self.assertEqual(final['after_frame_seq'],412)
        self.assertEqual(final['applied_pose'],self.b)
        self.assertEqual(final['applied_seq'],2)

    def test_newer_pose_during_timeout_supersedes_the_old_retry(self):
        self.queue.submit(self.a)
        def failed(view):
            self.queue.submit(self.b)
            raise TimeoutError('obsolete')
        self.queue.apply_one(failed,lambda:90)
        status=self.queue.status(90)
        self.assertEqual((status['requested_seq'],status['applying_seq'],status['failed_seq']),(2,0,0))
        self.assertEqual(status['state'],'queued')
        setter=Mock()
        self.queue.apply_one(setter,lambda:91)
        setter.assert_called_once_with(self.b)
        self.assertTrue(self.queue.status(93)['ready'])

    def test_old_ack_is_recorded_but_cannot_mark_a_newer_view_ready(self):
        self.queue.submit(self.a)
        self.queue.apply_one(lambda view:self.queue.submit(self.b),lambda:20)
        state=self.queue.status(29)
        self.assertEqual(state['applied_seq'],1)
        self.assertEqual(state['requested_seq'],2)
        self.assertFalse(state['ready'])
        self.assertEqual(state['state'],'queued')
