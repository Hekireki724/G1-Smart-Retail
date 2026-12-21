"""Course manipulation assets and a single-writer, acknowledged simulation command channel."""
from pathlib import Path
import fcntl
import json
import math
import os
import time
import uuid
import xml.etree.ElementTree as ET

from .shelf_stock import STOCK, FRONT_INSET, RACK_Y, SHELF_TOP

ROOT = Path(__file__).resolve().parents[1]
RUNTIME = ROOT / "runtime/locomotion/logs"
PRODUCT_ID = 'course_milk'
PICK_DOCK = STOCK[PRODUCT_ID]['pick_dock']
DROP_DOCK = STOCK[PRODUCT_ID]['drop_dock']
PICK_CENTER = STOCK[PRODUCT_ID]['pick_center']
DROP_CENTER = STOCK[PRODUCT_ID]['drop_center']
SHELF_ITEM = STOCK[PRODUCT_ID]['sku']
ORIGINAL_DISPLAY = STOCK[PRODUCT_ID]['original']
PICK_DOCKS = tuple(p['pick_dock'] for p in STOCK.values())
DROP_DOCKS = tuple(dict.fromkeys(p['drop_dock'] for p in STOCK.values()))
SHOP_DOCKS = PICK_DOCKS + DROP_DOCKS


def require_carry_feedback(arm, sim_time=None):
    if arm.get('phase')=='hold_stop':
        raise RuntimeError('上一次取货未确认稳定离架，已停止搬运')
    if arm.get("posture_fault"):
        raise RuntimeError("双臂姿态保护已停车：" + str(arm["posture_fault"]))
    if not (arm.get("available") and arm.get("held")):
        raise RuntimeError("持货或商品状态丢失")
    if sim_time is not None:
        timestamp = arm.get("sim_time")
        if not isinstance(timestamp, (float, int)) or not math.isfinite(timestamp) or abs(sim_time-timestamp) > .6:
            raise RuntimeError("持货或商品状态丢失，双臂反馈过期")


class PickupAlignmentRetry(RuntimeError):
    """A settled empty pickup missed its docking window, or the arms never opened."""


class DeliveryAlignmentRetry(RuntimeError):
    """The loaded robot stopped safely but outside the lateral placement window."""


def product_sdf(product_id=PRODUCT_ID):
    from .product_markers import add_product_markers
    stock = STOCK[product_id]
    sdf = ET.parse(ROOT/'config'/(stock['template']+'.sdf'))
    model = sdf.find('model')
    model.set('name',product_id)
    x,y,z = stock['pick_center']
    model.find('pose').text = f'{x} {y} {z+.003:.6f} 0 0 0'
    add_product_markers(model, product_id, stock['size'])
    return ET.tostring(sdf.getroot(),encoding='unicode')


def integrate_front_display(scene, products):
    # Reuse the shelf's existing front row. Keep static facings wherever the
    # opening hands have clearance, and move them to the same setback as stock.
    for rack, rack_y in RACK_Y.items():
        link = scene.world.find(f"model[@name='display_{rack}']/link")
        if link is None:
            raise ValueError('缺少货架陈列 '+rack)
        prefix = rack+'_L1_f_'
        static_rows = {p['product_id']:p for p in products if
                       p['product_id'].startswith(prefix) and p['sdf_entity']=='display_'+rack}
        movable = [p for p in STOCK.values() if p['rack']==rack]
        by_part = {}
        for part in link:
            name = part.get('name','')
            if name.startswith(prefix):
                # Every member starts with the same position-slot identifier.
                by_part.setdefault(name.split('_',5)[4],[]).append(part)
        for ident,row in static_rows.items():
            x,y,_ = row['position']
            width,depth,_ = row['size_xyz_m']
            parts = by_part.get(ident.split('_',5)[4],[])
            if not parts:
                raise ValueError('缺少陈列商品 '+ident)
            # Opening TCP passes outside the package by 90 mm. Reserve a
            # further 55 mm for the mesh sweep and actual docking error.
            occupied = any(abs(p['pick_center'][0]-x)<(p['size'][0]+width)/2+.145 for p in movable)
            if occupied:
                for part in parts:
                    link.remove(part)
                products.remove(row)
            else:
                new_y = round(rack_y-.415+FRONT_INSET+depth/2,5)
                for part in parts:
                    pose = part.find('pose')
                    values = pose.text.split()
                    values[1] = str(round(float(values[1])+new_y-y,6))
                    pose.text = ' '.join(values)
                row['position'][1]=new_y
                goal = row['navigation_goal']
                gx,gy,_ = goal['position']
                goal['yaw'] = round(math.atan2(new_y-gy,x-gx),6)
                goal['distance_to_product_m'] = round(math.hypot(new_y-gy,x-gx),4)


def add_stations(scene, products):
    integrate_front_display(scene,products)
    by_id = {p['product_id']:p for p in products}
    for stock in STOCK.values():
        source = scene.world.find(f"model[@name='{stock['original']}']")
        if source is not None:
            scene.world.remove(source)
        item = by_id.get(stock['sku'])
        if item is None:
            primary = by_id[STOCK[stock['template']]['sku']]
            item = {**primary, 'product_id':stock['sku'], 'aliases':[]}
            products.append(item)
        riser_name = 'product_riser_'+stock['id']
        old_riser = scene.world.find(f"model[@name='{riser_name}']")
        if old_riser is not None:
            scene.world.remove(old_riser)
        riser = stock['riser_height']
        support = 'shelf_1_collision'
        if riser:
            x,y,_ = stock['pick_center']
            w,d,_ = stock['size']
            scene.box(riser_name,(x,y,SHELF_TOP+riser/2),(w+.008,d+.012,riser),'.56 .59 .56 1')
            support = riser_name+'_collision'
        dock = stock['pick_dock']
        item.update(sdf_entity=stock['id'], position=list(stock['pick_center']), shelf_or_region=stock['rack'],
                    shelf_level=1, shelf_face='front', support_collision=support,
                    role='dynamic_target',role_classification='target',sdf_entity_present=True,
                    aliases=list(dict.fromkeys([*item['aliases'],stock['id'],stock['sku'],stock['name']])),
                    navigation_goal=dict(reachable=True, position=[*dock[:2],0.],
                                         yaw=dock[2],source_rule='full-body two-palm pickup stance'))
        suffix = '' if stock['id']==PRODUCT_ID else '_'+stock['id'].removeprefix('course_')
        scene.place('course_pick'+suffix,stock['zone']+'架 · '+stock['name']+'货位',dock[:2],kind='manipulation')
        scene.place('course_drop'+suffix,'收银台 · '+stock['name']+'结账位',stock['drop_dock'][:2],kind='manipulation')


class ArmClient:
    def __init__(self, runtime=None):
        self.payload = None
        directory = runtime or os.environ.get("G1_RUNTIME_DIR")
        self.logs = Path(directory).resolve() / 'locomotion/logs' if directory else RUNTIME

    @classmethod
    def for_fixture(cls, directory):
        runtime = Path(directory).resolve()
        if (runtime == (ROOT/'runtime').resolve() or runtime != Path(os.environ.get('G1_RUNTIME_DIR','')).resolve()
                or not os.environ.get('GZ_PARTITION','').startswith('g1_course_acceptance_test_')
                or os.environ.get('ROS_DOMAIN_ID','216') == '216'):
            raise RuntimeError('工装需要独立运行目录、Gazebo 分区及 ROS 域')
        return cls(runtime)

    def state(self):
        try:
            state = json.loads((self.logs/'arms_state.json').read_text())
            state['available'] = time.time()-state['wall_time'] < 7
            return state
        except (OSError, ValueError, KeyError):
            return dict(available=False, held=False, product_position=None, sim_time=None)

    def perform(self, action, timeout=120, cancel=None, joints=None, *, placement=None, product_id=None):
        if action == 'select_product' and product_id not in STOCK:
            raise ValueError('未知商品实体')
        if action not in {'select_product','pick','place','rest','reach','carry','home','symmetric_raise','wrist_scan','manual'}:
            raise ValueError('未知双臂动作')
        snapshot=self.state()
        if action=='manual':
            if not isinstance(joints,dict) or not joints or not set(joints)<=set(snapshot.get('joints',{})):
                raise ValueError('请选择已加载的手臂关节')
            if any(not isinstance(v,(int,float)) or not math.isfinite(v) for v in joints.values()):
                raise ValueError('关节目标必须是有限弧度数值')
        if not snapshot['available']:
            raise RuntimeError('Gazebo 双臂状态过期')
        with (self.logs/'arms.lock').open('a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError('双臂正执行其他指令') from None
            token = uuid.uuid4().hex
            cmd = self.logs/'arms_cmd.json'
            def send(value):
                tmp = cmd.with_suffix('.tmp')
                tmp.write_text(json.dumps(dict(token=token,action=value,joints=joints,placement=placement,product_id=product_id)))
                tmp.replace(cmd)
            send(action)
            end = time.monotonic()+timeout
            try:
                while time.monotonic()<end:
                    if cancel and cancel():
                        raise RuntimeError('双臂动作已取消')
                    state = self.state()
                    if not state['available']:
                        raise RuntimeError('Gazebo 双臂反馈中断')
                    if state.get('token') == token:
                        # Keep the fine step until the released package settles
                        # and the hands have fully withdrawn.
                        if self.payload is not None and (state.get('held') or state['status'] != 'running'):
                            self.payload(bool(state.get('held')))
                        if state['status'] == 'failed':
                            if (action == 'pick' and state.get('held') is False and state.get('phase') == 'idle'
                                    and state.get('reason') in ('取货前骨盆与双足支撑未稳定，已停止开臂',
                                                                '取货前实测商品超出双足支撑下的抓取范围，已停止开臂')
                                    and state.get('evidence',{}).get('pickup_stance')):
                                raise PickupAlignmentRetry(state['reason'])
                            raise RuntimeError(state.get('reason') or '执行失败')
                        if state['status'] == 'done':
                            return dict(ok=True,**state)
                    time.sleep(.08)
                raise RuntimeError('等待 Gazebo 双臂实际反馈超时')
            except BaseException:
                send('cancel')
                raise
