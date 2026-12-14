"""Robot recovery under the adapter's exclusive actuator lock."""
import json
import time
import uuid


def recover_robot(env, action):
    if action not in ('spawn', 'posture', 'unstick'):
        raise ValueError('未知机器人复位动作')
    district = env.district
    if district.transition:
        raise RuntimeError('正在切换场景，请在切换结束后重试')
    old_scene = district.active
    initial = district.config['initial_scene']
    cross_floor = action == 'spawn' and old_scene != initial
    folder = env.root / 'runtime/locomotion/logs'
    token = uuid.uuid4().hex
    request = dict(token=token, action=action, scene=old_scene, expires=time.time()+10.)
    tmp = folder / ('recovery-'+token+'.tmp')
    tmp.write_text(json.dumps(request))
    tmp.replace(folder / 'recovery_request.json')
    deadline = time.monotonic()+60.
    while time.monotonic() < deadline:
        try:
            result = json.loads((folder/'recovery_ack.json').read_text())
        except FileNotFoundError:
            result = {}
        if result.get('token') == token:
            break
        time.sleep(.08)
    else:
        raise RuntimeError('等待仿真复位回执超时，请检查实际姿态')
    if not result['ok']:
        raise RuntimeError(result['reason'])
    if cross_floor:
        origin = [*result['position'][:2], result['yaw']]
        target = district.scenes[initial]['spawn']
        district.transition = True
        try:
            try:
                landing = district.load_scene(initial, target, origin)
            except Exception as failure:
                try:
                    district.load_scene(old_scene, origin, target)
                except Exception as rollback:
                    raise RuntimeError(f'出生点场景恢复失败 ({failure})，原场景恢复也失败 ({rollback})') from failure
                raise RuntimeError(f'返回出生点失败，已恢复原场景 ({failure})') from failure
            result = dict(token=token, action=action, ok=True, scene=initial, target=target,
                          origin=result['origin'], released=result['released'], held=False,
                          staging=result, landing=landing, position=landing['position'],
                          yaw=landing['yaw'], sim_time=landing['sim_time'])
        finally:
            district.transition = False
    env.path = []
    env.active = None
    return result
