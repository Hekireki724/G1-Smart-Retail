"""Derive shorter strides from the bundled Gazebo walk using its original bones."""
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import numpy as np

ASSETS = Path(__file__).resolve().parents[1]/'assets/pedestrians'


def rotation(matrix):
    # Polar decomposition keeps each interpolated local joint rotation rigid.
    u, _, vt = np.linalg.svd(matrix)
    return u @ vt


def build():
    source = (ASSETS/'walk.dae').read_text()
    tree = ET.fromstring(source)
    for name, stride in [('shop', .57), ('street', .86)]:
        output = source
        amount = stride/1.38424  # measured hips displacement over one recorded stride
        for channel in tree.findall('.//{*}channel'):
            ident = channel.get('source')[1:].replace('sampler', 'output-array')
            data = tree.find(f".//*[@id='{ident}']").text
            mats = np.fromstring(data, sep=' ').reshape(-1,4,4)
            mean = rotation(mats[:,:3,:3].mean(axis=0))
            mats[:,:3,:3] = rotation(mean + amount*(mats[:,:3,:3]-mean))
            if channel.get('target')=='Hips/transform':
                # Gazebo supplies the horizontal trajectory independently of the skeleton.
                mats[:,:3,3] = mats[0,:3,3]+amount*(mats[:,:3,3]-mats[0,:3,3])
                mats[:,0,3] = mats[0,0,3]
                # Shorter swings straighten the supporting knee and increase hip height.
                mats[:,2,3] += .018*(1-amount)
            # Motion capture endpoints differ slightly. Ease the last four frames
            # into the first pose so the moving loop has no joint jump at the seam.
            for i,f in enumerate((.15,.40,.70,1.), start=len(mats)-4):
                mats[i,:3,:3] = rotation((1-f)*mats[i,:3,:3]+f*mats[0,:3,:3])
                mats[i,:3,3] = (1-f)*mats[i,:3,3]+f*mats[0,:3,3]
            pattern = r'(<float_array id="'+re.escape(ident)+r'"[^>]*>)[^<]*'
            output = re.sub(pattern,lambda m:m[1]+' '.join('%.7g'%v for v in mats.ravel()),output,count=1)
        (ASSETS/(name+'_stride.dae')).write_text(output)


if __name__=='__main__':
    build()
