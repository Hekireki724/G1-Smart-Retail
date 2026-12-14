# 行人识别权重

采用 OpenCV Zoo 发布的 COCO 预训练 NanoDet-Plus-m-1.5x 416，保留模型的 person 类输出，使用 OpenCV DNN 在 CPU 上推理。权重来自 [OpenCV Zoo NanoDet](https://github.com/opencv/opencv_zoo/tree/main/models/object_detection_nanodet)，原始 [Git LFS 指纹](https://raw.githubusercontent.com/opencv/opencv_zoo/main/models/object_detection_nanodet/object_detection_nanodet_2022nov.onnx) 为 `4b82da9944b88577175ee23a459dce2e26e6e4be573def65b1055dc2d9720186`（3,800,954 字节）。目录附有上游 Apache 2.0 许可证。预处理、分布框解码与阈值依据上游示例适配，输出使用原图坐标。
