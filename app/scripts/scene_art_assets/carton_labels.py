"""Draw the two course-owned print labels at their native portrait aspect ratio."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ASSETS = Path(__file__).resolve().parent


def carton_label(kind):
    milk = kind == 'milk'
    background = '#fff8e4'
    ink = '#164c60' if milk else '#385b36'
    im = Image.new('RGB', (512, 768), background)
    pen = ImageDraw.Draw(im)

    def label(y, text, size, color):
        font = ImageFont.truetype(str(ASSETS / 'MarketLabels.ttf'), size)
        pen.text((256, y), text, anchor='mm', font=font, fill=color)

    pen.rectangle((0,0,512,179), fill='#194e60' if milk else '#315638')
    label(67, '枫林街', 64, 'white')
    label(134, 'FENG LIN  /  ' + ('DAIRY' if milk else 'FRUIT'), 27, '#c7e1ca')
    label(282, 'MILK' if milk else 'JUICE', 135, ink)
    label(363, '乳 品' if milk else '果 饮', 51, ink)
    pen.line((62,421,450,421), fill='#d6a56c', width=4)
    if milk:
        pen.ellipse((311,463,398,550), fill='#e9ad69')
        pen.polygon([(0,595),(68,530),(127,562),(211,473),(271,548),(340,509),(403,563),(458,543),(512,577),(512,768),(0,768)], fill='#95b5aa')
        pen.polygon([(0,636),(83,567),(196,611),(254,573),(381,627),(445,584),(512,600),(512,768),(0,768)], fill='#3d817d')
        pen.polygon([(0,654),(107,610),(251,650),(352,632),(512,672),(512,768),(0,768)], fill='#225a6b')
        pen.polygon([(172,660),(202,636),(248,636),(264,658),(264,679),(172,679)], fill='#f5eacd')
        pen.polygon([(163,658),(200,627),(248,627),(273,657),(257,657),(240,639),(206,639),(181,658)], fill='#ce8756')
        pen.rectangle((205,655,218,679), fill='#2e626a')
        pen.rectangle((230,650,239,660), fill='#2e626a')
    else:
        pen.polygon([(0,610),(124,541),(272,612),(396,559),(512,585),(512,768),(0,768)], fill='#d3ae6a')
        pen.polygon([(0,669),(111,633),(254,654),(421,615),(512,638),(512,768),(0,768)], fill='#395c3e')
        pen.ellipse((166,486,339,653), fill='#dc883c', outline='#a5592d', width=4)
        pen.ellipse((198,505,332,639), fill='#fff0b4')
        for n in range(8):
            pen.pieslice((205,511,326,633),n*45+4,n*45+40,fill='#edab42')
        pen.polygon([(246,491),(222,457),(182,448),(180,460),(205,482)],fill='#688652')
    label(722, 'FENG LIN  MARKET', 25, '#d8e9d8')
    return im


if __name__ == '__main__':
    for product in ('milk', 'juice'):
        carton_label(product).save(ASSETS.parents[1] / 'config' / (product + '_front.png'), optimize=True)
