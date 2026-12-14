# 步行角色素材

`walk.dae` 来自 Mingfei 发布到 Gazebo Fuel 的 [actor 第 1 版](https://fuel.gazebosim.org/1.0/Mingfei/models/actor/1)，选用其中的 meshes/walk.dae。角色有骨骼、步行动画和内嵌材质。Fuel 将资源标为 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)。原始 DAE 的 SHA-256 为 `49af0df3a319d1cb8ca2cebf02dbd00f625e5d5bec820bc5e109925b18b65c6e`。

本集成的 blue.dae 和 rust.dae 使用同一骨架与人物网格，修改上衣材质颜色，并移除重复动画轨道。三个外观均使用原始文件的步行动画。模型和材质由授权联调成员另行准备，课程启动时直接读取本地文件。

shop_stride.dae 与 street_stride.dae 由 build_walking_clips.py 从上述 CC BY 4.0 素材派生，缩短手足摆幅并平滑循环接缝，分别按 0.57 米和 0.86 米完整跨步标定。
