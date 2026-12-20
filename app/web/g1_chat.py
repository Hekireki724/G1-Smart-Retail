"""Persistent local Astra conversation and exclusive control of remote G1 tools."""
import base64
import io
import json
import math
import os
from pathlib import Path
import secrets
import shutil
import signal
import subprocess
import sys
import threading
import time
import urllib.request
from urllib.parse import quote
from g1_map import render_live_map, SEMANTICS

ROOT = Path(__file__).resolve().parent
from b_config import API_BASE as BASE, STATE_ROOT
TOOLS = ['observe','step','stop','search_products','get_product_location',
         'navigate_to_product','navigation_status','get_live_map','get_robot_state',
         'search_locations','get_location','set_map_location','navigate_to_location','navigate','get_scene','course_catalog','fetch_product']
NAVIGATION_TASK_PROMPT = """【内部导航提示，请勿在回复中复述】
用户要求从货架购物或配送时先查 course_catalog，使用可操作商品 ID 与收银台或住宅 ID 调用 fetch_product，以最终任务状态汇报。住宅订单在收银台模拟结账。
取货楼层以 course_catalog 的商品货位为准。当前只有一楼有可取商品。如果要求在二楼取货，先说明限制，询问是否改从一楼取货，不擅自改地点或下单。若指令是先参观二楼再到一楼取货配送，先导航并确认到达，再调用 fetch_product，后端会自动返回一楼。任一步失败就停止并说明原因。住宅交付需确认商品在门旁收货架放稳。
单独导航且目的地明确时直接调用一次 navigate(destination=自然语言地点名称)，它合并查询、规划、行走、门/电梯切换和等待完成；不需要先查坐标、启动后反复轮询。需要穿门/乘电梯时自动处理；仅到门口不进入用默认 interact=false，要求进门/乘指定电梯用 interact=true。返回 needs_clarification 时根据候选地点问清楚，不能猜。普通到达以 success 和实际场景为准。
环境含室外住宅街、超市一层、超市二层。可用 get_scene 或 search_locations 查询场景和地点；查询才使用这些工具，导航优先一次 navigate。二楼使用电梯切换，不尝试爬楼。NPC 移动时后端会减速、等待或重规划。
不要把 stop 当作导航前置步骤，也不要在动作结束/导航失败后例行调用；后台已在切换任务、结束、失败时处理停车。仅用户要求停止或需中止仍在运行的动作时调用 stop。
需要脱困时，先 get_live_map，再 observe；结合地图中的当前位置、朝向、障碍和相机判断空旷通道方向，不能只看相机反复试转。
方向确认后，使用一次 step(actions=[...]) 批量提交1–12个转向/前进动作（最多4个前进，即1米），连续执行一组；中间不用每步看图、思考或查位姿。返回 running 后用 navigation_status 等待，整组完成再复查地图/相机并重试原目标的地图算法导航。地图工具已含位姿和朝向，不必重复查询。
“无可达路径”可能只是起点贴障，不要原地反复重试同一规划。后端会在遇阻、定位异常或用户停止时中断批次；少量调整仍无改善则说明实际原因，不能假报到达。仅询问时不要移动。
【用户本次任务】
"""


def remote(path, body=None, timeout=20, binary=False):
    req = urllib.request.Request(BASE+path, data=None if body is None else json.dumps(body).encode(),
                                 headers={'Content-Type':'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as response:
            return response.read() if binary else json.load(response)
    except urllib.error.HTTPError as exc:
        raise RuntimeError(json.loads(exc.read()).get('error', str(exc))) from exc


class ChatManager:
    def __init__(self, root=STATE_ROOT, start=True):
        self.root = root
        self.root.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.switch_lock = threading.Lock()
        self.motion_lock = threading.Lock()
        self.course_task_id = None
        self.motion_done = threading.Event(); self.motion_done.set()
        self.generation = 0
        self.token = None
        self.proc = None
        self.thread_id = None
        self.messages = []
        self.phase = 'idle'
        self.nav = {'status':'idle'}
        self.trail = []
        self.map_cache = None
        self.course_overlay = {}
        self.last_recovery = None
        self.state_file = root/'chat_state.json'
        if start and self.state_file.exists():
            saved = json.loads(self.state_file.read_text(encoding='utf-8'))
            self.thread_id = saved.get('thread_id')
            self.messages = saved.get('messages', [])

    def _save(self):
        temp = self.state_file.with_suffix('.tmp')
        temp.write_text(json.dumps({'thread_id':self.thread_id,'messages':self.messages},ensure_ascii=False),encoding='utf-8')
        temp.replace(self.state_file)

    def add(self, role, text, **fields):
        with self.lock:
            self.messages.append({'id':len(self.messages)+1,'role':role,'text':str(text),
                                  'time':time.time(),**fields})
            self._save()

    def snapshot(self):
        with self.lock:
            return {'model':os.environ.get('G1_CODEX_MODEL','gpt-6-astra'),'phase':self.phase,'thread_id':self.thread_id,
                    'messages':list(self.messages),'navigation':dict(self.nav)}

    def submit(self, text, stop_only=False):
        if not isinstance(text,str) or not text.strip() or len(text)>4000:
            raise ValueError('请输入1–4000字的消息')
        with self.lock:
            self.generation += 1
            generation = self.generation
            self.token = None  # Immediately revoke every tool from the previous turn.
            self.phase = 'stopping' if stop_only else 'connecting'
            self.add('user',text)
        threading.Thread(target=self._replace_turn,args=(generation,text,stop_only),daemon=True).start()
        return {'accepted':True,'generation':generation}

    def interrupt_for_recovery(self):
        """Revoke pending tools before a global control operation takes ownership."""
        with self.switch_lock:
            with self.lock:
                self.generation += 1
                self.token = None
                self.phase = 'idle'
            self._terminate()
            if not self.motion_done.is_set():
                self.cancel_owned_motion()
                if not self.motion_done.wait(20):
                    raise RuntimeError('对话导航仍在退出，请稍后重试')
            with self.lock:
                self.nav = {'status':'idle'}

    def _terminate(self):
        if self.proc and self.proc.poll() is None:
            if os.name == 'nt':
                subprocess.run(['taskkill','/PID',str(self.proc.pid),'/T','/F'],
                               stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,
                               creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0),timeout=10)
            else:
                try:
                    os.killpg(self.proc.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                if os.name == 'nt':
                    raise
                # Each model turn owns the process group it created, including its MCP server.
                try:
                    os.killpg(self.proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                self.proc.wait(timeout=5)

    def _replace_turn(self, generation, text, stop_only):
        with self.switch_lock:
            try:
                with self.lock:
                    if generation != self.generation: return
                self.cancel_owned_motion()
                self._terminate()
                if not self.motion_done.wait(20):
                    raise RuntimeError('旧动作尚未退出，已请求停车，请稍后重试')
                with self.lock:
                    if generation != self.generation: return
                    if stop_only:
                        self.phase='idle'
                        self.add('system','当前对话控制已停止，可以输入新目标。')
                        return
                    self.token=secrets.token_hex(24)
                    token=self.token
                    self.phase='thinking'
                env=os.environ.copy()
                env['PYTHONIOENCODING']='utf-8'
                default_command = 'codex'
                launcher = shutil.which(os.environ.get('G1_CODEX_BIN', default_command))
                if launcher is None:
                    raise RuntimeError('未找到 Codex 启动器，可使用课程任务面板，或配置 G1_CODEX_BIN')
                model = os.environ.get('G1_CODEX_MODEL','gpt-6-astra')
                args=[launcher,'exec','--json','--skip-git-repo-check','--sandbox','read-only',
                      '-m',model,'-C',str(ROOT/'astra_chat_session'),
                      '-c','model_reasoning_effort="medium"',
                      '-c','mcp_servers.g1_navigation.command='+json.dumps(sys.executable),
                      '-c','mcp_servers.g1_navigation.args='+json.dumps([str(ROOT/'g1_chat_mcp.py')]),
                      '-c','mcp_servers.g1_navigation.env='+ '{G1_CHAT_TOKEN='+json.dumps(token)+'}',
                      '-c','mcp_servers.g1_navigation.required=true',
                      '-c','mcp_servers.g1_navigation.default_tools_approval_mode="approve"',
                      '-c','mcp_servers.g1_navigation.enabled_tools='+json.dumps(TOOLS),
                      '-c','mcp_servers.g1_navigation.tool_timeout_sec=1820',
                      '-c','mcp_servers.g1_navigation.startup_timeout_sec=45']
                if self.thread_id: args+=['resume',self.thread_id]
                # Inject on every fresh/resumed turn; public history retains only user text.
                args += [NAVIGATION_TASK_PROMPT + text]
                # The course supervisor rotates stderr in .run/web.log.
                with self.lock:
                    if generation != self.generation:
                        return
                    self.proc=subprocess.Popen(args,env=env,start_new_session=(os.name!='nt'),stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,
                                               stderr=None,text=True,encoding='utf-8',errors='replace',
                                               creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
                    proc=self.proc
                threading.Thread(target=self._read_turn,args=(proc,generation),daemon=True).start()
            except Exception as exc:
                with self.lock:
                    if generation==self.generation:
                        self.phase='error';self.add('system','无法启动/切换任务：'+str(exc))

    def _read_turn(self,proc,generation):
        for line in proc.stdout:
            try: event=json.loads(line)
            except ValueError: continue
            with self.lock:
                if generation != self.generation: continue
                if event.get('type')=='thread.started':
                    self.thread_id=event['thread_id'];self._save()
                item=event.get('item',{})
                if event.get('type')=='item.completed' and item.get('type')=='agent_message':
                    self.add('assistant',item.get('text',''))
                if item.get('type')=='mcp_tool_call':
                    if event.get('type')=='item.started':
                        self.phase='tool'
                        self.add('tool','正在调用 '+item.get('tool',''),tool=item.get('tool'),arguments=item.get('arguments'))
                    elif event.get('type')=='item.completed':
                        self.phase='thinking'
                        self.add('tool',item.get('tool','')+' · '+item.get('status',''),
                                 tool=item.get('tool'),status=item.get('status'))
                if event.get('type') in ('error','turn.failed'):
                    self.add('system',event.get('message') or str(event.get('error','模型请求失败')))
        code=proc.wait()
        with self.lock:
            if generation==self.generation:
                self.phase='idle' if code==0 else 'error'
                if code: self.add('system',f'Astra 会话退出（{code}），可重试发送消息。')

    def check(self, token):
        if not token or token != self.token:
            raise PermissionError('任务已更新，旧会话工具权限已撤销')

    def _begin_motion(self, token):
        with self.lock:
            self.check(token)
            if not self.motion_lock.acquire(False): raise RuntimeError('已有动作正在执行，请先停止')
            self.motion_done.clear()
            try: remote('/oracle/prepare',{})
            except Exception:
                self.motion_done.set();self.motion_lock.release();raise

    def cancel_owned_motion(self):
        with self.lock:
            if not self.motion_lock.locked():
                return
            if self.course_task_id:
                remote('/course/cancel',{'task_id':self.course_task_id},timeout=12)
            else:
                remote('/oracle/cancel',{},timeout=12)

    def _finish_motion(self):
        self.motion_done.set();self.motion_lock.release()

    def fetch_product(self, token, args):
        self._begin_motion(token)
        submitted = None
        try:
            with self.lock:
                self.check(token)
                destination = args.get('destination')
                mode = 'delivery' if isinstance(destination,str) and destination.startswith('outdoor:house_') else 'fetch'
                submitted = remote('/course/task', {'mode':mode, 'product':args.get('product'),
                                   'destination':destination,'request_id':secrets.token_hex(16)})
                ident = submitted['id']
                self.course_task_id = ident
                self.nav = {'id':ident,'status':submitted['status']}
            deadline = time.monotonic() + 1780
            current = submitted
            while current.get('status') in ('running','stopping','queued','accepted'):
                self.check(token)
                if time.monotonic() >= deadline:
                    raise TimeoutError('取放超时')
                time.sleep(.8)
                current = remote('/course/state',timeout=10)['task']
                if current.get('id') != ident:
                    raise RuntimeError('任务已被替换')
            with self.lock:
                self.check(token)
                self.nav = {k:current[k] for k in ('id','status','stage','detail','error','collision_events')
                            if k in current}
                return dict(self.nav)
        except Exception:
            if submitted and submitted.get('id'):
                try:
                    remote('/course/cancel',{'task_id':submitted['id']},timeout=10)
                except (RuntimeError,OSError,ValueError):
                    pass  # Completed or superseded before cancellation reached the adapter.
            raise
        finally:
            with self.lock:
                self.course_task_id = None
                self._finish_motion()

    def navigate(self, token, destination, interact=False):
        """One model call; transport heartbeats remain local and cancellable."""
        self._begin_motion(token)
        running = False
        try:
            result=remote('/district/navigate',{'destination':destination,'interact':bool(interact),
                          'request_id':secrets.token_hex(16)},timeout=15)
            deadline=time.monotonic()+1800;previous=None
            while result.get('status')=='running':
                running=True
                with self.lock:
                    self.check(token);self.nav=dict(result)
                    stage=(result.get('stage'),result.get('detail'))
                    if stage!=previous:
                        self.add('tool',result.get('detail') or '正在规划路线',tool='navigate',stage=stage[0])
                        previous=stage
                if time.monotonic()>deadline:raise TimeoutError('导航超时，已请求停车')
                time.sleep(.8)
                with self.lock:self.check(token)
                result=remote('/district/mission',{'mission_id':result['id']},timeout=8)
            running=False
            with self.lock:
                self.check(token);self.nav=dict(result)
            return result
        except Exception as exc:
            if running:
                try:remote('/oracle/cancel',{},timeout=5)
                except Exception:pass  # Server lease also expires if SSH is unavailable.
            with self.lock:
                self.nav={'status':'cancelled' if token!=self.token else 'failed','error':str(exc)}
            raise
        finally:self._finish_motion()

    def _navigate(self,token,target_id,location=False):
        key='location_id' if location else 'product_id'
        tool='navigate_to_location' if location else 'navigate_to_product'
        try:
            with self.lock:
                self.check(token)
                if not location:remote('/oracle/task',{'mode':'manual','products':[target_id]})
            result=remote('/oracle/navigate_location' if location else '/oracle/navigate',
                          {key:target_id,'stop':True},timeout=600)
            with self.lock:
                self.nav={'status':result['status'],key:target_id,
                          'method':'地图算法导航','location':result.get('location'),
                          'distance_to_goal_m':result.get('distance_to_goal_m'),
                          'navigation_seconds':result.get('navigation_seconds'),
                          'collision_events':result.get('execution',{}).get('collision_events'),
                          'actual_path_length_m':result.get('execution',{}).get('actual_path_length_m')}
                if token==self.token:self.add('tool','导航结果：'+result['status'],tool=tool,result=self.nav)
        except Exception as exc:
            with self.lock:
                self.nav={'status':'cancelled' if token!=self.token or 'cancelled' in str(exc) else 'failed',
                          key:target_id,'error':str(exc)}
                if token==self.token:self.add('tool','导航结果：'+str(exc),tool=tool,result=self.nav)
        finally:self._finish_motion()

    def _actions(self, token, actions):
        try:
            with self.lock:self.check(token)
            result=remote('/oracle/actions',{'actions':actions},timeout=600)
            with self.lock:
                self.nav={'kind':'actions',**result}
                if token==self.token:self.add('tool','批量动作结果：'+result['status'],tool='step',result=self.nav)
        except Exception as exc:
            with self.lock:
                self.nav={'kind':'actions','status':'cancelled' if token!=self.token else 'failed','error':str(exc)}
        finally:self._finish_motion()

    def set_course_overlay(self, course):
        task = course.get('task', {})
        arm = course.get('arm', {})
        with self.lock:
            motion = course.get('motion', {})
            if motion.get('id') and motion.get('status') == 'success' and motion['id'] != self.last_recovery:
                self.last_recovery = motion['id']
                self.map_cache = None
                self.trail = []
            self.course_overlay = {
                'at':time.monotonic(),'scene_id':course.get('scene_id'),
                'planned_route':task.get('active_route', []) if task.get('status') == 'running' else [],
                'product_position':arm.get('product_position') if arm.get('available') else None,
            }

    def live_map(self, include_context=False):
        info=remote('/oracle/map');state=remote('/oracle/robot_state')
        if info.get('scene_id') != state.get('scene_id'):
            raise RuntimeError('场景切换中，等待当前楼层地图')
        key=(info.get('map_version'),state.get('scene_id'),state.get('scene_epoch'))
        with self.lock:cached=self.map_cache
        if not cached or cached[0]!=key:
            raw=remote('/oracle/map.png',binary=True)
            latest=remote('/oracle/robot_state')
            if (latest.get('scene_id'),latest.get('scene_epoch')) != key[1:]:
                raise RuntimeError('场景刚切换，正在重取地图')
            with self.lock:self.map_cache=(key,raw);self.trail=[]
        else:raw=cached[1]
        p=state['position']
        with self.lock:
            self.trail.append(p[:2]);self.trail=self.trail[-2000:];trail=list(self.trail)
            overlay = self.course_overlay
            if overlay.get('scene_id') == info.get('scene_id') and time.monotonic() - overlay.get('at',0) < 6:
                info.update(planned_route=overlay.get('planned_route',[]),product_position=overlay.get('product_position'))
        rendered=render_live_map(raw,info,state,trail)
        if include_context:
            return {'image':base64.b64encode(rendered).decode(),'mime':'image/png',
                    'semantics':{**(SEMANTICS if not info.get('scene_id') else {'scene_id':info['scene_id'],'scene_name':info.get('scene_name')}),'robot_state':state,'planner':info.get('planner'),
                                 'named_locations':info.get('named_locations',[])}}
        return rendered

    def tool(self, token, name, args):
        with self.lock:self.check(token)
        if name=='observe':
            result=remote('/call/r2rce__observe_egocentric',{'inputs':{}})
            return {'image':result['outputs']['rgb'],'mime':'image/jpeg'}
        if name=='get_live_map':return self.live_map(include_context=True)
        if name=='get_robot_state':return remote('/oracle/robot_state')
        if name=='get_scene':return remote('/district/state')
        if name=='course_catalog':
            course=remote('/course/state')
            return {k:course[k] for k in ('products','destinations','residences','scene_id')}
        if name=='fetch_product':return self.fetch_product(token,args)
        if name=='navigate':return self.navigate(token,args['destination'],args.get('interact',False))
        if name=='search_locations':return remote('/district/locations?q='+quote(args.get('query','')))
        if name=='get_location':return remote('/oracle/location',{'location_id':args['location_id']})
        if name=='set_map_location':
            with self.lock:
                self.check(token)
                if self.motion_lock.locked():raise RuntimeError('请先停车再修改位置坐标')
                return remote('/oracle/location/save',args)
        if name=='search_products':return remote('/oracle/products?q='+quote(args['query'])+'&limit=20')
        if name=='get_product_location':return remote('/oracle/product',{'product_id':args['product_id']})
        if name=='navigation_status':
            self.motion_done.wait(min(10,max(0,float(args.get('wait_seconds',0)))))
            with self.lock:return dict(self.nav)
        if name=='stop':
            with self.lock:
                self.check(token);self.cancel_owned_motion()
            if not self.motion_done.wait(15):return {'status':'stopping'}
            with self.lock:
                self.nav={**self.nav,'status':'success' if self.nav.get('status')=='success' else 'stopped',
                          'stopped':True}
            return {'status':'stopped'}
        if name=='navigate_to_location':
            if ':' in args['location_id']:return self.navigate(token,args['location_id'])
            location=remote('/oracle/location',{'location_id':args['location_id']})
            if not location.get('reachable'):raise ValueError('该位置没有可达的地图坐标')
            self._begin_motion(token)
            with self.lock:
                self.nav={'status':'running','method':'地图算法导航','location_id':location['location_id'],'location':location}
                submitted=dict(self.nav)
            threading.Thread(target=self._navigate,args=(token,location['location_id'],True),daemon=True).start()
            return submitted
        if name=='navigate_to_product':
            product=remote('/oracle/product',{'product_id':args['product_id']})
            if not product.get('navigation_goal',{}).get('reachable'):raise ValueError('该商品没有可达停靠点')
            self._begin_motion(token)
            with self.lock:self.nav={'status':'running','product_id':product['product_id']}
            threading.Thread(target=self._navigate,args=(token,product['product_id']),daemon=True).start()
            return dict(self.nav)
        if name=='step':
            actions=args['actions'];mapping={'MOVE_FORWARD':1,'TURN_LEFT':2,'TURN_RIGHT':3}
            if (not isinstance(actions,list) or not 1<=len(actions)<=12
                    or any(a not in mapping for a in actions) or actions.count('MOVE_FORWARD')>4):
                raise ValueError('每批1–12个转向/前进动作，最多4个前进（1米）')
            self._begin_motion(token)
            submitted={'kind':'actions','status':'running','actions':actions}
            with self.lock:self.nav=dict(submitted)
            threading.Thread(target=self._actions,args=(token,actions),daemon=True).start()
            return submitted
        raise ValueError('未知工具')


manager = ChatManager()
