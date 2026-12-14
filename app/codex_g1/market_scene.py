"""Compose RGB decor with the current district. Never write to the source scenes."""
import hashlib
import json
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

APP = Path(__file__).resolve().parents[1]
SCENES = APP / 'runtime/district/scenes'
ASSETS = APP / 'assets/market_v2'
CACHE = APP / 'runtime/cache/market_v2'
FLOORS = ('store_f1','store_f2','outdoor')


def layout_hash(model):
    """Bind artwork to the exact geometry, in metres, independent of installation paths."""
    out = hashlib.sha256()
    for link in model.findall('link'):
        out.update((link.get('name')+'|'+link.findtext('pose','')).encode())
        for node in link:
            if node.tag not in ('visual','collision'):
                continue
            shape = node.find('geometry')[0]
            info = [node.tag,node.get('name'),node.findtext('pose'),node.findtext('visibility_flags'),
                    shape.tag, [(e.tag, Path(e.text).name if e.tag=='uri' else e.text) for e in shape]]
            out.update(repr(info).encode())
    return out.hexdigest()


def market_enabled():
    style = os.environ.get('G1_SCENE_STYLE', 'market')
    if style not in ('market','original'):
        raise ValueError('G1_SCENE_STYLE must be market or original')
    return style == 'market'


def compose(root, recipe, folder):
    """Only mutate visual nodes on the named static fixture links."""
    model = root.find(".//model[@name='scene_environment']")
    if model is None or layout_hash(model) != recipe.get('layout'):
        raise ValueError('Market finish and physical scene differ. Rebuild assets or set G1_SCENE_STYLE=original')
    for part in recipe.findall('part'):
        link = model.find("link[@name='%s']" % part.get('link'))
        old = {v.get('name'):v for v in link.findall('visual')}
        for name in part.findtext('retire','').splitlines():
            v = old[name]
            field = v.find('visibility_flags')
            if int(v.findtext('visibility_flags','4294967295')) & 1:
                if field is None:
                    field = ET.SubElement(v,'visibility_flags')
                field.text = '1'
            else:
                link.remove(v)
        for v in part.findall('visual'):
            if (not v.get('name','').startswith('market_') or v.findtext('visibility_flags') not in ('4','8')
                    or v.get('name') in old or v.find('.//collision') is not None or v.find('.//plugin') is not None):
                raise ValueError('Invalid visual finish')
            for e in v.iter():
                if e.tag == 'uri' or e.tag.endswith('_map'):
                    asset = folder / e.text
                    if asset.resolve().parent != folder.resolve() or not asset.is_file():
                        raise FileNotFoundError(asset)
                    e.text = str(asset.resolve())
            link.append(v)


def verify_install(app=APP):
    """Fail before Gazebo starts if *any* later portal load would lack its assets."""
    base = app/'runtime/district/scenes'
    for scene in FLOORS:
        folder = app/'assets/market_v2'/scene
        recipe = ET.parse(folder/'finish.xml').getroot()
        hashes = {f.name: hashlib.sha256(f.read_bytes()).hexdigest()
                  for f in folder.iterdir() if f.suffix.lower() in ('.obj','.mtl','.png','.jpg','.jpeg')}
        if hashlib.sha256(json.dumps(hashes,sort_keys=True).encode()).hexdigest() != recipe.get('assets'):
            raise ValueError('Incomplete or modified market resources: '+scene)
        root = ET.parse(base/scene/'environment.sdf').getroot()
        compose(root,recipe,folder)
    startup = ET.parse(base/'district.sdf').find(".//model[@name='scene_environment']")
    if layout_hash(startup) != ET.parse(app/'assets/market_v2/store_f1/finish.xml').getroot().get('layout'):
        raise ValueError('Startup and ground-floor layouts differ')


def select(source):
    """Both startup and portal loads pass through this function before batching."""
    if source == SCENES/'district.sdf':
        scene = 'store_f1'
    elif source.name=='environment.sdf' and source.parent.parent==SCENES and source.parent.name in FLOORS:
        scene = source.parent.name
    else:
        return source
    if not market_enabled():
        return source
    if source.name=='district.sdf':
        verify_install()
    folder = ASSETS/scene
    recipe = (folder/'finish.xml').read_bytes()
    data = source.read_bytes()
    key = hashlib.sha256(b'market-v2-1'+data+recipe+str(folder).encode()).hexdigest()
    CACHE.mkdir(parents=True,exist_ok=True)
    target = CACHE/(key+'.sdf')
    if target.is_file():
        return target
    root = ET.fromstring(data)
    compose(root,ET.fromstring(recipe),folder)
    with tempfile.NamedTemporaryFile(dir=CACHE,delete=False) as output:
        ET.ElementTree(root).write(output,encoding='utf-8',xml_declaration=True)
    os.replace(output.name,target)
    return target
