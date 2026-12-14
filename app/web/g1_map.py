"""Live map rendering with semantic zones supplied by the user."""
import io
import os
from functools import lru_cache
import math
import time
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

SEMANTICS = {
    'source': '用户标注，地图上方为上排货架',
    'shelves': [
        {'map_region':'上排整排','name':'饮品·乳品'},
        {'map_region':'中排左侧','name':'烘培·零食'},
        {'map_region':'中排右侧','name':'日化·清洁'},
        {'map_region':'下排整排','name':'方便食品·粮油'},
    ],
    'checkout': {'map_region':'右下角L形区域','name':'收银台',
                 'dock':'右下角红色点为收银台前停靠点'},
    'legend': {'white':'可通行区域','black':'障碍及安全间距',
               'teal_arrow':'G1实时位置和朝向','blue_line':'已采样轨迹',
               'green_dot':'出生点','red_dot':'收银台前停靠点'},
}


@lru_cache(maxsize=16)
def map_font(size, bold=False):
    candidates = (
        os.environ.get('G1_MAP_FONT'),
        '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
        '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',
        'C:/Windows/Fonts/msyhbd.ttc' if bold else 'C:/Windows/Fonts/msyh.ttc',
        Path(__file__).resolve().parents[1]/'assets/market_v2/FenglinSC.ttf',
    )
    for path in candidates:
        if path and Path(path).is_file():
            return ImageFont.truetype(path, size)
    raise RuntimeError('请设置 G1_MAP_FONT 为可读的中文字体路径')


def render_live_map(raw, info, state, trail):
    width, height, top = 840, 720, 58
    district=bool(info.get('scene_id'))
    if district:
        bounds=info['bounds_m'];height=round(width*(bounds['max_y']-bounds['min_y'])/(bounds['max_x']-bounds['min_x']))
    im=Image.new('RGB',(width,height+top+48),'#102033')
    base=Image.open(io.BytesIO(raw)).convert('RGB').resize((width,height),Image.Resampling.NEAREST)
    im.paste(base,(0,top));draw=ImageDraw.Draw(im)
    regular=map_font
    bold=lambda size:map_font(size, True)
    title,label,small=bold(23),bold(23),regular(15)
    b=info['bounds_m'];p=state['position'];yaw=state['yaw']
    xy=lambda v:((v[0]-b['min_x'])/(b['max_x']-b['min_x'])*width,
                 top+(b['max_y']-v[1])/(b['max_y']-b['min_y'])*height)
    draw.text((16,7),info.get('scene_name','超市实时地图'),font=title,fill='#eef6ff')
    draw.text((16,36),'场景几何地图 · G1 与行人位置实时更新' if district else '分区由用户标注 · 底图为场景几何，位置与朝向实时更新',font=small,fill='#9eb7c9')
    draw.text((505,12),f'G1 ({p[0]:.2f}, {p[1]:.2f}) m  '+time.strftime('%H:%M:%S'),font=small,fill='#a2e3d1')

    def tag(text,cx,cy,color='#9bc3e1',font=label):
        cy+=top
        box=draw.textbbox((0,0),text,font=font)
        w,h=box[2]-box[0],box[3]-box[1]
        left,up=cx-w/2-12,cy-h/2-8
        draw.rounded_rectangle((left,up,left+w+24,up+h+16),radius=7,fill='#152b3b',outline=color,width=1)
        draw.text((cx-w/2,cy-h/2-box[1]),text,font=font,fill=color)

    if info.get('scene_id') == 'outdoor':
        def band(left, bottom, right, upper, color):
            draw.rectangle([xy((left,upper)),xy((right,bottom))],fill=color)
        band(b['min_x'],-3.5,b['max_x'],3.5,'#505a65')
        for sign in (-1,1):
            low, high = sorted((sign*3.5,sign*6.5))
            band(b['min_x'],low,b['max_x'],high,'#c7cab5')
        for stripe in range(9):
            y = -3.3 + stripe*.8
            band(-1.15,y,1.15,y+.4,'#f8f8ef')
    if not district:
        tag('饮品·乳品',475,155,'#9bd9ef')
        tag('烘培·零食',175,332,'#edc796')
        tag('日化·清洁',660,332,'#a4d9bf')
        tag('方便食品·粮油',375,520,'#d8c1ed')
        tag('收银台',752,687,'#efb49f',bold(19))
        checkout=xy(info.get('counter',{}).get('position',[5.05,-4.65]))
        tag('收银台前停靠点',584,checkout[1]-top-16,'#ffb0ac',bold(18))
    for index, location in enumerate(info.get('named_locations', []), 1):
        if not location.get('reachable'):continue
        lx,ly=xy(location['position'])
        draw.ellipse((lx-11,ly-11,lx+11,ly+11),fill='#7042a6',outline='white',width=2)
        draw.text((lx,ly-1),str(index),font=small,fill='white',anchor='mm')
        if district:
            tx=max(75,min(width-75,lx));ty=ly-top-24
            tag(location['name'],tx,ty,'#bcd3e8',regular(14))
    for person in info.get('npcs',[]):
        nx,ny=xy(person['position']);draw.ellipse((nx-7,ny-7,nx+7,ny+7),fill='#ed9829',outline='#503500',width=2)
    route=info.get('planned_route', [])
    if len(route)>1:
        draw.line([xy(point) for point in route], fill='#eea20d', width=5)
    product=info.get('product_position')
    if product and len(product)>=2:
        px,py=xy(product)
        draw.rectangle((px-5,py-5,px+5,py+5),fill='#cf4686',outline='white',width=2)
    if len(trail)>1:draw.line([xy(v) for v in trail],fill='#287aff',width=3)
    x,y=xy(p)
    draw.ellipse((x-9,y-9,x+9,y+9),fill='#00b780',outline='black',width=2)
    draw.line((x,y,x+25*math.cos(yaw),y-25*math.sin(yaw)),fill='#ff5522',width=5)
    footer=top+height+15
    draw.text((16,footer),'白色：可通行   黑色：障碍与安全间距',font=small,fill='#c4d5e4')
    draw.text((367,footer),'● G1 位置 / 橙色朝向',font=small,fill='#75d5b6')
    draw.text((589,footer),'蓝：轨迹  黄：规划  粉：商品',font=small,fill='#c6a7f1')
    out=io.BytesIO();im.save(out,format='PNG');return out.getvalue()
