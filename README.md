# 基于 OpenCV 与牛顿插值的图像断线修复与平滑重构算法 🚀

## 🛠️ 技术栈
<p align="left">
  <img src="https://img.shields.io/badge/C++-00599C?style=for-the-badge&logo=c%2B%2B&logoColor=white" />
  <img src="https://img.shields.io/badge/Qt-41CD52?style=for-the-badge&logo=qt&logoColor=white" />
  <img src="https://img.shields.io/badge/OpenCV-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white" />
</p>

## 🎯 项目背景
在工业视觉或图纸数字化中，经常遇到由于噪声、虚线或扫描模糊导致的“线条断裂”问题。本项目旨在通过**计算机视觉与数值分析算法**，自动提取残缺图像的骨架，并对断点进行智能连线与平滑拟合。

## 💡 核心算法与实现
1. **图像预处理：** 采用高斯模糊、二值化与形态学闭运算（Morphology Close），消除环境噪声并修复微小断点。
2. **骨架提取：** 纯手写 C++ 实现 **Zhang-Suen 细化算法**，将粗线条精准剥离为单像素宽的骨架网络。
3. **拓扑追踪：** 基于 8 邻域搜索，实现独立线段的连通域遍历与坐标点集提取。
4. **断线平滑修复（核心亮点）：** 根据断端欧氏距离寻找最优匹配线段，摒弃生硬的直线连接，采用 **二维牛顿插值多项式（Newton Interpolation）** 生成过渡曲线，实现断线的平滑且自然的桥接。
5. **UI 渲染：** 编写 `MatToQImage` 转换接口，将 OpenCV 矩阵底层数据无缝接入 Qt 框架进行高清展示。

## 🖼️ 效果展示

| 处理前 (原图带有断裂与噪声) | 处理后 (骨架提取 + 牛顿插值平滑修复) |
| :---: | :---: |
| <img src="XIANXIAN.png" width="400"> | <img src="result.png" width="400"> |

> 注：运行本项目需配置好 OpenCV 4.x 环境与 Qt 基础库。
