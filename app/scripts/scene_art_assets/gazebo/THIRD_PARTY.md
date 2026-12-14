# 街景及店内陈列素材

本目录使用 Open Source Robotics Foundation 的 Gazebo Model Database 中的模型。源版本为 `8163eb4b5e7e21985c6591d1c0bfb56468c0093f`。各原始输入文件的 SHA-256 在 `sources.json`，发布方的版权声明随附于 `LICENSE`。全部使用 Creative Commons Attribution 3.0 Unported，可复制和改编，分发时须保留原作者、许可链接及修改说明。[固定版本](https://github.com/osrf/gazebo_models/tree/8163eb4b5e7e21985c6591d1c0bfb56468c0093f) · [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/)

| 源目录 | 模型作者（来自 model.config） | 本课程适配 |
|---|---|---|
| `oak_tree`、`pine_tree` | Louise Poubel | 用 Gazebo 的 Collada 读取器提取网格与 UV，按树干定位并归一化高度。保留原始叶簇网格与 RGBA 图集，在 Ogre 2 启用双面透明纹理，树干单独使用不透明木纹。 |
| `house_1`、`house_2` | Cole Biesemeyer、Nate Koenig | 转为保留 UV 与法线的 OBJ，归一化包围盒以适配原住宅地块，保留原绘制的外墙、窗户与屋顶纹理。 |
| `asphalt_plane` | Thomas Koletschka | 将原 1024 像素路面纹理缩至 512 像素，在车道内重复平铺。 |
| `cloverleaf_interchange` | Cole Biesemeyer、Nate Koenig | 采用其草地纹理，缩至 512 像素、略降饱和度，铺于住宅草坪。 |
| `bowl`、`plastic_cup` | Nate Koenig、Jackie Kay（依次） | 转为局部坐标网格，按柜面高度摆放在熟食、水产、咖啡及家居展柜，并赋予课程釉色。 |
| `cafe_table` | Nate Koenig | 原木板与底座按二楼咖啡桌的实体尺寸使用；相同构件缩放组合成街边长椅的木排座面、倾斜靠背、金属底座与托架，木纹略作调色。 |

源 OBJ 的顶点与法线由 gz-common 5 的 MeshManager::Load / SubMesh 接口读取，纹理 V 坐标转换为 Wavefront 约定。房屋和树皮使用 RGB JPEG，树叶图集维持原 PNG 的逐像素透明度。纹理、几何和材质为本地文件，运行时无需下载。
