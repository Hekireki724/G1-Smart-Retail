"""Tools for the web conversation; token revocation prevents stale robot commands."""
import asyncio
import base64
import json
import os
from pathlib import Path
import sys
import urllib.request
if sys.platform.startswith('linux'):
    vendored = Path(__file__).resolve().parents[2] / 'navigation/python_lib'
    if vendored.is_dir():
        sys.path.append(str(vendored))
from mcp.server.fastmcp import FastMCP, Image
from b_config import WEB_BASE

mcp=FastMCP('g1_navigation',instructions='Use navigate(destination) for a complete navigation task in one call, including lookup, portal/elevator transfers and arrival verification. It waits for completion; do not poll. Only legacy navigate_to_location and step require navigation_status. Never routinely call stop before a task. Recovery: read map then camera and submit a movement batch.')

async def call(name,args=None):
    def request():
        payload={'token':os.environ['G1_CHAT_TOKEN'],'tool':name,'args':args or {}}
        req=urllib.request.Request(WEB_BASE+'/agent/tool',data=json.dumps(payload).encode(),headers={'Content-Type':'application/json'})
        try:
            with urllib.request.urlopen(req,timeout=1810 if name in ('navigate','fetch_product') else 110) as r:return json.load(r)
        except urllib.error.HTTPError as exc:raise RuntimeError(json.loads(exc.read()).get('error',str(exc))) from exc
    return await asyncio.to_thread(request)

@mcp.tool()
async def navigate(destination:str,interact:bool=False)->dict:
    """一次完成地图导航：输入命名地点或 scene:location_id，自动查询、规划、避让 NPC、经过门/电梯切换场景并等待到达。室外/一层/二层可跨场景。默认停在目标；如果目标就是门/电梯且要交互切换，设 interact=true。返回 success 才算到达，needs_clarification 需澄清地点。无需前置查询或后续轮询。"""
    return await call('navigate',{'destination':destination,'interact':interact})

@mcp.tool()
async def course_catalog()->dict:
    """查询可实际取放的商品、货架库存、收银台和可送达住宅的 ID。"""
    return await call('course_catalog')

@mcp.tool()
async def fetch_product(product:str,destination:str)->dict:
    """取指定可操作商品并交付到目标。使用 course_catalog 列出的 ID；等待仿真动作完成并返回真实结果。"""
    return await call('fetch_product',{'product':product,'destination':destination})

@mcp.tool()
async def get_scene()->dict:
    """读取当前场景/楼层、门和电梯可交互范围、NPC 状态及速度上限。仅查询，不移动。"""
    return await call('get_scene')

@mcp.tool()
async def observe()->Image:
    """View current first-person RGB camera."""
    r=await call('observe');return Image(data=base64.b64decode(r['image']),format='jpeg')

@mcp.tool()
async def get_live_map()->list:
    """查看当前场景实时二维地图、命名地点、G1 位置/朝向和轨迹。门/电梯切换后自动更换地图。"""
    r=await call('get_live_map')
    return [Image(data=base64.b64decode(r['image']),format='png'),
            json.dumps(r['semantics'],ensure_ascii=False)]

@mcp.tool()
async def get_robot_state()->dict:
    """Read current robot position, heading and velocities."""
    return await call('get_robot_state')

@mcp.tool()
async def search_locations(query:str='')->dict:
    """查询位置：收银台、货架分区、起点、自定义地点或商品。空字符串列出全部命名地点。返回 location_id、世界坐标（米）和可达性。"""
    return await call('search_locations',{'query':query})

@mcp.tool()
async def get_location(location_id:str)->dict:
    """读取已查询到的位置 ID 对应的名称、可停靠坐标和地图可达性。"""
    return await call('get_location',{'location_id':location_id})

@mcp.tool()
async def set_map_location(location_id:str,name:str,x:float,y:float,aliases:list[str]|None=None)->dict:
    """保存/更新命名地图坐标（gazebo_world_ground_truth，米）。仅在用户要求设定位置时调用，先停车；不得猜测坐标。ID用小写英文数字下划线。拒绝障碍、不可达或地图外坐标。"""
    return await call('set_map_location',{'location_id':location_id,'name':name,'x':x,'y':y,'aliases':aliases or []})

@mcp.tool()
async def navigate_to_location(location_id:str)->dict:
    """地图算法导航：从机器人当前位置规划到命名地点/商品停靠坐标，执行避障行走。先查询位置取得 location_id。返回 running 只是启动，须轮询 navigation_status 确认到达。"""
    return await call('navigate_to_location',{'location_id':location_id})

@mcp.tool()
async def search_products(query:str)->dict:
    """Legacy product-only lookup. Prefer search_locations for general destinations."""
    return await call('search_products',{'query':query})

@mcp.tool()
async def get_product_location(product_id:str)->dict:
    """Inspect a product and its preset navigation dock."""
    return await call('get_product_location',{'product_id':product_id})

@mcp.tool()
async def navigate_to_product(product_id:str)->dict:
    """Start real navigation to the product's preset dock. Returns immediately. Poll navigation_status to confirm arrival; do not claim completion from 'running'."""
    return await call('navigate_to_product',{'product_id':product_id})

@mcp.tool()
async def navigation_status(wait_seconds:float=5)->dict:
    """Wait up to 10 seconds and return the current navigation result."""
    return await call('navigation_status',{'wait_seconds':wait_seconds})

@mcp.tool()
async def step(actions:list[str])->dict:
    """连续执行一批1–12个动作：MOVE_FORWARD=0.25米，TURN_LEFT/RIGHT=15度；最多4个前进（1米）。同向动作合并执行，遇阻/异常中止余下动作。先结合地图和相机判断方向。返回running后轮询navigation_status，整批完成再观察，不必逐步观察。"""
    return await call('step',{'actions':actions})

@mcp.tool()
async def stop()->dict:
    """用户要求停止或中止正在运行的动作时使用。不是导航前置步骤；动作完成/失败已自动停车，无须重复调用。"""
    return await call('stop')

if __name__=='__main__':mcp.run(transport='stdio')
