"""Physical package labels. Print geometry and camera calibration share these dimensions."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET

ASSETS = Path(__file__).resolve().parents[1] / 'config/product_labels'
SKUS = (
    'mineral_water', 'sparkling_water', 'green_tea_bottle', 'coffee_can', 'soda_can',
    'milk_carton', 'juice_box', 'yogurt_cup', 'bread', 'biscuit_box', 'snack_bag',
    'chocolate_bar', 'cereal_box', 'crackers_box', 'tissue_pack', 'detergent', 'hand_soap',
    'shampoo', 'toothpaste_box', 'dish_soap', 'cup_noodles', 'instant_rice', 'rice_bag',
    'canned_beans', 'soy_sauce', 'oatmeal_box',
)
MODELS = tuple('course_' + {'milk_carton':'milk','juice_box':'juice'}.get(sku,sku) + suffix
               for suffix in ('','_2') for sku in SKUS)


def label_geometry(size, face):
    """Return printed square width (including its white margin), origin and rotation."""
    w, d, h = size
    if face == 'front':
        return min(.095, .93 * min(w,h)), (0., -d/2-.0025, 0.), math.pi/2
    return min(.095, .93 * min(w,d)), (0., 0., h/2+.0025), 0.


def add_product_markers(model, product_id, size):
    index = MODELS.index(product_id)
    body = model.find("link[@name='body']")
    for i, face in enumerate(('front','top')):
        name = 'package_label_' + face
        if body.find(f"visual[@name='{name}']") is not None:
            continue
        width, origin, roll = label_geometry(size, face)
        vis = ET.SubElement(body,'visual',name=name)
        ET.SubElement(vis,'pose').text = ' '.join(map(str,(*origin,roll,0,0)))
        ET.SubElement(vis,'cast_shadows').text = 'false'
        ET.SubElement(vis,'visibility_flags').text = '4'
        mesh = ET.SubElement(ET.SubElement(vis,'geometry'),'mesh')
        ET.SubElement(mesh,'uri').text = str(ASSETS/'label.obj')
        ET.SubElement(mesh,'scale').text = f'{width} {width} {width}'
        mat = ET.SubElement(vis,'material')
        ET.SubElement(mat,'ambient').text = '1 1 1 1'
        ET.SubElement(mat,'diffuse').text = '1 1 1 1'
        pbr = ET.SubElement(ET.SubElement(mat,'pbr'),'metal')
        ET.SubElement(pbr,'albedo_map').text = str(ASSETS/f'{index*2+i}.png')
        ET.SubElement(pbr,'roughness').text = '1'
        ET.SubElement(pbr,'metalness').text = '0'
