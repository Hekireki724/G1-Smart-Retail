"""Only complete, explicitly published physical orders appear on the dashboard."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'web'))
from g1_live_view import ARM_ROUTES, ARM_STAGES, accepted_arm_images, arm_links


class ArmLinks(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.evidence = Path(temp.name)
        self.review = self.evidence / 'arm-posture-review'
        self.review.mkdir()

    def test_missing_or_invalid_manifest(self):
        self.assertEqual(arm_links(accepted_arm_images(self.evidence)), '')
        for value in ('{', '[]', '{"locked":"../../elsewhere"}'):
            (self.review/'accepted-orders.json').write_text(value)
            self.assertEqual(accepted_arm_images(self.evidence), {})

    def test_audits_images_and_mode_match(self):
        ident = '0'*32
        order, photos = self.evidence/ident, self.review/ident
        order.mkdir()
        photos.mkdir()
        (self.review/'accepted-orders.json').write_text(json.dumps({'locked':ident, 'articulated':ident}))
        (order/'delivery-audit.json').write_text(json.dumps(dict(passed=True, id=ident,
                                                    task_status='success', task_stage='placed')))
        (order/'arm-audit.json').write_text(json.dumps(dict(passed=True, trace=str(order/'trace.gz'), missing_phases=[])))
        frames = {key:dict(image=key+'.jpg') for key in ARM_STAGES}
        (photos/'camera.json').write_text(json.dumps(dict(id=ident,mode='locked',missing=[],
                                                    task_status='success',task_stage='placed',frames=frames)))
        for filename in ['stages.jpg']+[f'{key}.jpg' for key in ARM_STAGES]:
            Image.new('RGB',(8,8)).save(photos/filename)
        published = accepted_arm_images(self.evidence)
        self.assertEqual(published,{ARM_ROUTES['locked']:(photos/'stages.jpg','image/jpeg')})
        self.assertIn(ARM_ROUTES['locked'],arm_links(published))
        (photos/'stages.jpg').write_bytes(b'incomplete')
        self.assertEqual(accepted_arm_images(self.evidence),{})
        Image.new('RGB',(8,8)).save(photos/'stages.jpg')
        (order/'arm-audit.json').write_text(json.dumps(dict(passed=False)))
        self.assertEqual(accepted_arm_images(self.evidence),{})


if __name__ == '__main__':
    unittest.main()
