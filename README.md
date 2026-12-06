# MyCAM

[![build-and-test](https://github.com/MItersdass/mycam-project-2026/actions/workflows/build.yml/badge.svg)](https://github.com/MItersdass/mycam-project-2026/actions/workflows/build.yml)
[![license: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

一个用 C++17 / Qt 6 / OpenCASCADE 写的 **2.5D 轮廓铣 CAM**，从 STEP 三维模型直接生成 Fanuc 风格的 G 代码。

面向学习 CAM 原理、以及快速处理平面类零件（外形切割、挖腔、通孔）。

---

## 它做什么

```
STEP 三维模型
      │  OpenCASCADE 读取
      ▼
  平面顶面 + 孔
      │  提取外轮廓、内环
      ▼
  二维轮廓                        ← 也可以直接读 X,Y 坐标文件
      │  刀具半径偏置（Clipper2）
      ▼
  刀心轨迹（多层 Z）
      │  轮廓铣 或 挖腔
      ▼
  G 代码（Fanuc）                 ← 可校验、可保存
```

界面同时给出 **2D 刀路预览** 和 **3D 立体模型**，参数一改立即重算。

---

## 功能

| 模块 | 能力 |
|---|---|
| **输入** | STEP（`.step` / `.stp`）、纯文本轮廓（每行 `X,Y`） |
| **轮廓提取** | 自动识别水平顶面、外轮廓、内环（孔） |
| **加工策略** | 轮廓铣（外轮廓 + 孔）、挖腔（多圈偏置，自动避让孔） |
| **分层** | 按每刀深度自动分 Z 层，最后一层精确落在底面 |
| **偏置** | Clipper2 稳健偏置，支持凹轮廓与偏置后分裂 |
| **G 代码** | `O` 号、`G21/G90/G54`、换刀主轴、`G43` 长度补偿、`M30` |
| **校验** | 快速移动穿材料、超行程、超深、缺进给 |
| **可视化** | 2D 刀路（缩放平移）、3D 模型 + 刀路（旋转缩放） |
| **安全** | 抬刀高度自动取 `max(安全高度, 毛坯顶面)`，不会在料里飞 |

---

## 构建

### 依赖

| 依赖 | 版本 | 获取方式 |
|---|---|---|
| CMake | ≥ 3.21 | `winget install Kitware.CMake` |
| MSVC | 2022 | Visual Studio Build Tools（C++ 工作负载） |
| Qt 6 | ≥ 6.5 | Qt 官方安装器，选 **MSVC 2022 64-bit** |
| OpenCASCADE | 7.8+ / 8.x | 见下方说明 |
| Clipper2 | 内置 | `third_party/clipper2`，无需安装 |

**OpenCASCADE** 是本项目唯一的重量级依赖。若不便从源码编译，可以使用
[FreeCAD LibPack](https://github.com/FreeCAD/FreeCAD-LibPack/releases) 中的预编译版本：
它包含 OCCT 的头文件、导入库和 DLL，解压即用。

### 编译

```powershell
# 最小构建：只有核心算法 + 界面，不含 STEP 导入
cmake -S . -B build -G "Visual Studio 17 2022" -A x64

# 完整构建：带 STEP 导入与 3D 视图
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 `
      -DMYCAM_ENABLE_OCCT=ON `
      -DMYCAM_OCCT_ROOT="D:/path/to/LibPack-...-x64-Release"

cmake --build build --config Release
```

产物：`build/bin/MyCAM.exe`（Qt 与 OCCT 的运行时 DLL 会自动部署到同一目录）。

> 重新编译前请先关闭正在运行的 `MyCAM.exe`，否则链接会因文件占用失败。

### 选项

| 选项 | 默认 | 说明 |
|---|---|---|
| `MYCAM_ENABLE_OCCT` | `OFF` | 启用 STEP 导入与 3D 视图 |
| `MYCAM_OCCT_ROOT` | 空 | LibPack 根目录（含 `inc` / `lib` / `bin` / `cmake`） |
| `MYCAM_ENABLE_CLIPPER2` | `ON` | 使用内置 Clipper2 做稳健偏置 |

关闭 Clipper2 时会退回手写斜接偏置，**只对凸轮廓严格正确**。

---

## 使用

### 从 STEP 开始

1. `文件 → 导入 STEP 模型`
2. 选择 `samples/plate_with_hole.step`
3. 左侧确认参数（导入时会自动把毛坯顶面/底面设成模型的 Z 范围）
4. 选择加工策略：**轮廓铣** 或 **挖腔**
5. `生成刀路 && G 代码`
6. `校验 G 代码`
7. `保存 G 代码`

### 从坐标文件开始

```
# 注释行以 # 开头
0,0
100,0
100,60
0,60
```

`文件 → 打开轮廓` 载入后立即生成。

---

## 项目结构

```
MyCAM/
├── CMakeLists.txt
├── src/
│   ├── main.cpp
│   ├── model/Tool.h                 点、轮廓、刀具、加工参数、分层规划
│   ├── toolpath/ContourToolpath.*   偏置、轮廓铣、挖腔、避让孔
│   ├── gcode/GCodeWriter.*          G 代码输出
│   ├── gcode/GCodeValidator.*       G 代码静态校验
│   ├── geometry/StepImporter.*      STEP 读取 → 轮廓（需 OCCT）
│   ├── geometry/ContourExtractor.*  轮廓选择与绕向归一
│   ├── render/OcctView.*            2D 刀路预览（纯 Qt）
│   ├── render/OcctViewer.*          3D 模型与刀路（需 OCCT）
│   └── app/
│       ├── MainWindow.*             主窗口与业务编排
│       └── GCodeHighlighter.*       G 代码语法高亮
├── tests/
│   ├── main_test.cpp                核心算法断言
│   └── offset_stress.cpp            凹轮廓偏置压力测试
├── third_party/clipper2/            内置 Clipper2（Boost 许可）
└── samples/                         测试用 STEP 与轮廓文件
```

### 分层原则

| 层 | 职责 | 依赖 |
|---|---|---|
| `model` | 纯数据与几何工具 | 无 |
| `toolpath` | 刀路算法 | `model`、Clipper2 |
| `gcode` | 文本生成与检查 | `model` |
| `geometry` | STEP → 轮廓 | `model`、OCCT |
| `render` | 显示 | Qt（3D 额外需 OCCT） |
| `app` | 界面与编排 | 以上全部 |

**上层依赖下层，`model` 不依赖任何东西**，所以核心算法可以脱离 Qt 和 OCCT 单独编译测试。

---

## 测试

```powershell
cmake -S tests -B tests/build -G "Visual Studio 17 2022" -A x64
cmake --build tests/build --config Release

# 逐个运行
.\tests\build\bin\cam_test.exe
.\tests\build\bin\pocket_test.exe

# 或一次跑完（退出码非 0 表示失败）
ctest --test-dir tests/build -C Release
```

| 目标 | 覆盖内容 |
|---|---|
| `cam_test` | 轮廓面积与绕向、分层规划、凸/凹偏置、刀具过大保护、刀路点数、G 代码关键指令 |
| `pocket_test` | 凹轮廓深度偏置、布尔差分取孔、挖腔圈数、避让孔（孔内切削点必须为 0）、L 形挖腔 |
| `offset_stress` | 打印型诊断，观察手写偏置在反射顶点上的行为（不判失败） |

**测试同时校验两种偏置实现**。把 Clipper2 关掉再跑一次，能直观看到手写斜接在凹轮廓上的差距：

```powershell
cmake -S tests -B tests/build-noclip -G "Visual Studio 17 2022" -A x64 -DMYCAM_ENABLE_CLIPPER2=OFF
cmake --build tests/build-noclip --config Release
.\tests\build-noclip\bin\pocket_test.exe
```

此时凹轮廓与布尔相关的用例会输出 `[LIMIT]`（标记为需要 Clipper2），其余仍须通过。两种配置下退出码都是 `0`。

---

## 已知限制

这是教学/实用工具，不是商业 CAM：

| 限制 | 说明 |
|---|---|
| **只有 2.5D** | 刀具轴线固定垂直于 XY，没有 3D 曲面、没有斜角 |
| **只输出直线** | 圆孔用折线近似（导入时按公差离散），无 `G02/G03` |
| **单一控制器方言** | 输出按 Fanuc 标准；其他系统需要改 `GCodeWriter` |
| **只处理单个实体** | 装配体或一个文件里多个零件时只取最大的那个 |
| **无仿真** | 校验器只做静态规则检查，不做材料去除仿真 |
| **挖腔为同心环** | 效率低于等距环（Zigzag），但实现简单、结果可预测 |

---

## 持续集成

[`.github/workflows/build.yml`](.github/workflows/build.yml) 在每次 push / PR 时于 `windows-2022` 上运行：

| 任务 | 内容 |
|---|---|
| `tests (clipper2=ON)` | 编译并运行全部测试 |
| `tests (clipper2=OFF)` | 同上，验证手写偏置回退路径 |
| `vendored deps present` | 检查 `third_party/clipper2` 的文件未被误删 |

**CI 不构建 GUI**：Qt 与 OpenCASCADE 未安装在 runner 上（Qt 安装器需要账号、OCCT 体积大且构建慢），
因此 **界面、用STEP 导入、3D 视图只在本地验证**。CI 保证的是核心算法与测试始终可编译可运行。

---

## 许可

本项目以 **MIT** 许可发布，见 [LICENSE](LICENSE)。

---

## 第三方

| 组件 | 许可 |
|---|---|
| [Clipper2](https://github.com/AngusJohnson/Clipper2) | Boost Software License 1.0（见 `third_party/clipper2/LICENSE`） |
| Qt 6 | LGPLv3 / 商业授权 |
| OpenCASCADE | LGPL 2.1 with exception |
