# 货架包装视觉标签

每个 PNG 是一个制作在商品正面或顶面的单独印刷码。下层碰撞体与其尺寸仍由商品模板定义。模型编号与两面的精确变换由 `app/codex_g1/product_markers.py` 定义。黑边正方形宽度为整张贴纸的 75%。像素识别及与包装几何的对应关系见 `app/codex_g1/product_vision.py`。[OpenCV ArUco](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html) · [OpenCV solvePnP](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html)

复生成贴图时，在已配置的联调副本加载 `app/scripts/use_b.sh` 后运行以下 Python。

```python
import cv2
import numpy as np
from codex_g1.product_markers import ASSETS, MODELS

dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
for index in range(2 * len(MODELS)):
    code = cv2.aruco.generateImageMarker(dictionary, index, 96)
    assert cv2.imwrite(str(ASSETS / f'{index}.png'), np.pad(code, 16, constant_values=255))
```
