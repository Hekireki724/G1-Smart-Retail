"""Local, self-contained Gazebo skins. Each file has its own calibrated animation."""
from bisect import bisect_right
from functools import lru_cache
import gzip
import hashlib
import math
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
# DAE time windows, in seconds. One gait cycle = two footsteps.
CHARACTERS = ('visitor', 'casual', 'commuter', 'weekend', 'staff', 'resident')
STRIDES = (.94, 1.03, 1.09, 1.04, .98, .96)
STREET_FACTOR = 1.18
IDLE = 4.
PIVOT = 6.
BLEND = 8.
PHASES = 16


def attach_character(actor, slot):
    """Expand on demand in the instance cache. Resolve textures in the asset directory."""
    folder = ROOT / 'assets/crowd'
    name = CHARACTERS[slot % len(CHARACTERS)]
    packed = (folder / (name + '.dae.gz')).read_bytes()
    cache = ROOT / 'runtime/cache/crowd'
    cache.mkdir(parents=True, exist_ok=True)
    texture_root = (folder.as_posix()+'/').encode()
    digest = hashlib.sha256(texture_root + packed).hexdigest()[:16]
    target = cache / f'{name}-{digest}.dae'
    if not target.exists():
        # A copied instance can move. Keep the install location out of the DAE payload.
        content = gzip.decompress(packed).replace(b'@TEXTURES@/', texture_root)
        with tempfile.NamedTemporaryFile(dir=cache, delete=False) as temp:
            try:
                temp.write(content)
                temp.close()
                os.replace(temp.name, target)
            finally:
                Path(temp.name).unlink(missing_ok=True)
    skin = ET.SubElement(actor, 'skin')
    ET.SubElement(skin, 'filename').text = str(target)
    clip = ET.SubElement(actor, 'animation', name='shop')
    ET.SubElement(clip, 'filename').text = str(target)
    ET.SubElement(clip, 'interpolate_x').text = 'false'


@lru_cache(maxsize=len(CHARACTERS))
def _pelvis_track(slot):
    """Gazebo replaces root translation with the trajectory. Recover it from the clip."""
    source = ROOT / 'assets/crowd' / (CHARACTERS[slot] + '.dae.gz')
    times = positions = bind = None
    with gzip.open(source) as stream:
        for _, track in ET.iterparse(stream):
            if track.get('id') == '_6_15_t_Hips-action':
                inputs, outputs = track.findall('{*}source/{*}float_array')
                times = list(map(float, inputs.text.split()))
                flat = list(map(float, outputs.text.split()))
                positions = list(zip(flat[3::16], flat[7::16], flat[11::16]))
            # The actor renderer retains the rest translation of Hips.
            if track.get('type') == 'JOINT' and track.get('name') == 'Hips':
                matrix = list(map(float, track.findtext('{*}matrix').split()))
                bind = tuple(matrix[3:12:4])
            if bind is not None and positions is not None:
                return times, positions, bind
    raise ValueError(f'Missing hip track in {source}')


class GaitClock:
    """Advance feet by actual travel. Blend toward planted feet when motion stops."""
    def __init__(self, slot, street):
        self.slot = slot % len(STRIDES)
        self.street = int(street)
        self.stride = STRIDES[self.slot] * (STREET_FACTOR if street else 1.)
        self.reset()

    def reset(self):
        self.last = None
        self.phase = (self.slot*.381966) % 1.
        self.weight = 0.
        self.moved = self.turned = -math.inf
        self.pivot = self.idle = 0.

    def offset(self, clock):
        times, positions, _ = _pelvis_track(self.slot)
        end = max(1, min(len(times)-1, bisect_right(times, clock)))
        start = end - 1
        f = (clock-times[start]) / (times[end]-times[start])
        return tuple(a + f*(b-a) for a, b in zip(positions[start], positions[end]))

    def displacement(self, clock):
        """Compensate the retained bind origin before the world transform."""
        bind = _pelvis_track(self.slot)[2]
        return tuple(v-rest for v, rest in zip(self.offset(clock), bind))

    def sample(self, t, xy, yaw):
        if self.last is not None:
            prev, point, angle = self.last
            step = math.dist(point, xy)
            if t < prev or t-prev > .5 or step > .3:
                self.reset()
            else:
                if step > .00025:
                    self.phase = (self.phase + step/self.stride) % 1.
                    self.moved = t
                turn = abs(math.remainder(yaw-angle, math.tau))
                if turn > .002:
                    self.turned = t
                    self.pivot = (self.pivot+turn/1.65) % 1.
        dt = t-self.last[0] if self.last else 0.
        self.last = t, xy, yaw
        walking = t-self.moved < .095
        if walking:
            self.weight = min(1., self.weight+dt/.17)
        else:
            self.weight = max(0., self.weight-dt/.24)
        if self.weight >= 1.:
            return 2*self.street + self.phase
        if self.weight > 0.:
            phase = round(self.phase*PHASES) % PHASES
            self.idle = 0.
            return BLEND + 2*(phase+self.street*PHASES) + self.weight
        if t-self.turned < .10:
            return PIVOT + self.pivot
        self.idle = (self.idle + dt/(4.1+.37*self.slot)) % 1.
        return IDLE + self.idle
