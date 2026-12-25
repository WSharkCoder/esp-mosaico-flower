# 开发与构建（BUILD）

一个好玩的小项目：ESP-Mosaico 互动 IDEA **Flower** —— 那个该死的恋爱脑至今没有找着对象。本文档面向想在 Mac 上运行模拟器、改代码、编译固件或发布到 Mosaico Ideas 的同学。

## 目录结构

```text
.
├── README.md                  # 项目介绍
├── BUILD.md                   # 开发与构建文档
├── main/                      # Engine 入口（game_entry.c）
├── components/
│   ├── app_game/              # 纯 C 状态机 / 粒子模型 / 烘焙数据（不依赖图形）
│   └── app_game_runtime/      # Engine 适配、快渲染器、预渲染帧源与设备端基准工具
├── assets_src/                # 烘焙好的图集与预渲染帧（Host 原始资源；设备端裁剪打包进 flower_res 分区）
│   └── text_line_mask.png     # 花语行书字模掩码（由 tools/apply_text_mask.py 写入 fx.dat）
├── game.sim.json              # Host 模拟器源文件清单
├── preview.html               # Host 模拟器网页控制台
├── docs/images/               # README 展示图片
├── release/
│   ├── website/               # Mosaico Ideas 页面文案、封面与页面图片
│   │   └── images/            # 官网正文内嵌页面图片（rest / scatter / tap）
│   └── device/                # 设备端中英文名称 / 描述 / 图标资源
├── tools/
│   ├── apply_text_mask.py     # 将花语字模掩码写入 fx.dat 的 text 帧
│   ├── build_data_partition.py # 生成 flower_res 数据分区镜像（裁剪图集 + 预渲染帧容器）
│   ├── host_cc/cc             # macOS Apple Clang 模拟器编译包装
│   └── make_device_particle_tables.py # 生成设备端精简粒子表（500 花瓣 / 300 亮片）
├── mosaico-ideas.json         # Mosaico Ideas 发布配置
├── CMakeLists.txt
├── partitions.csv
└── sdkconfig.*.defaults
```

## 环境

本项目最初在 `esp-mosaico-vibe` 工作区中以 `projects/flower` 的形式开发，构建依赖工作区里的引擎 Host runner、`submodule/esp-mosaico-utils`、`submodule/esp-mosaico-bsp` 和 `.tools/venv`。在独立克隆中想构建时，把仓库放回 `esp-mosaico-vibe/projects/flower`。

- Python 3.12：工作区 `.tools/venv/bin/python`
- ESP-IDF v6.2.0：`~/esp/esp-idf`（commit `7b9cc1ac79f865983f59bb8ff3ff43eb74ff1dbe`），目标芯片 `esp32s31`
- Engine / BSP / utils：工作区子模块；使用 ESP-IDF 前先 `. ~/esp/esp-idf/export.sh`

以下命令默认在工作区根目录 `esp-mosaico-vibe/` 执行。

## Mac 模拟器

```sh
# 交互式模拟器 + preview.html 控制台（HTTP）
PATH="$PWD/projects/flower/tools/host_cc:$PATH" \
  .tools/venv/bin/python mosaico.py game sim --project projects/flower

# 无界面跑 45 帧，输出 build-host/frame.png
PATH="$PWD/projects/flower/tools/host_cc:$PATH" \
  .tools/venv/bin/python mosaico.py game sim --project projects/flower --headless --frames 45
```

`preview.html` 支持鼠标点击舞台与键盘：`Space` 摇一摇唤醒、`Enter` 再摇吹散、方向键 `↑↓←→` 轻晃、`T` 在花语位置轻点、`P` 暂停、`R` 重置、`C` 覆盖层。Host 模拟器与真机共用同一套 C 模型和渲染代码。

## 固件编译与烧录

```sh
. ~/esp/esp-idf/export.sh
RAYLIB_LITE_ENGINE_ROOT="$PWD/.codex-runs/mosaico/toolchains/raylib-lite-engine/040b84e75640c325bca45515a4135f4b1640fd82" \
PYTHONPATH="$PWD/.tools/venv/lib/python3.12/site-packages" \
  .tools/venv/bin/python mosaico.py game build --project projects/flower \
  --target iris --idf-path "$HOME/esp/esp-idf"
```

产物是 `build/flower-system-update.irisfw`（分区表、约 1.5 MiB 的 `main_app` 与约 11.5 MiB 的 `flower_res` 数据分区镜像），通过 `mosaico.py iris ...` 刷写到设备（不直接使用 `idf.py flash` / esptool）。

## 代码结构

- **`components/app_game`**（纯 C，无图形依赖）
  - `app_game.c`：固定 30 Hz 状态机、手势接受、BMI270 风格 IMU 检测与时间轴
  - `particle_model.c`：基于烘焙数据的解析粒子运动（无状态、无分配）
  - `flower_registry.c` + `generated/`：数据驱动的花种注册表与碎冰蓝玫瑰 33 朵的烘焙数据
- **`components/app_game_runtime`**（Engine ABI 适配与渲染）
  - `app_game_runtime.c`：Engine 适配、输入映射、状态快照与性能统计
  - `render_assets.c` / `flower_device_assets.c`：图集加载；设备端从 `flower_res` 数据分区读取裁剪后的 FLZ1 图集，启动时解压到 PSRAM
  - `flower_device_data.c`：`flower_res` 分区容器（`FLD1`）的只读访问
  - `render_scene.c` / `render_burst.c`：场景合成、礼花筒、花瓣/亮片、摇曳与散落
  - `render_fast.c`：逐像素一致的快渲染器（预合成底板、LUT、双核摇曳行并行）
  - `render_prerender.c` / `flower_device_prerender.c`：串场帧硬件 JPEG 预渲染源（81 帧 + 46 散落帧，设备端从 `flower_res` 分区读帧）
  - `flower_bench.c` / `flower_probe.c`：设备端基准 RPC 与微基准（正常使用不参与）
- **`main/game_entry.c`**：只负责选择 `app_game_runtime` 模块

### 关键实现

- 视觉按 v11 定稿逐像素复刻；Host 与真机共用同一份 C 模型/渲染代码。
- 时间轴（设计秒）：OFF 纯黑 → 摇一摇唤醒 0.6 → 蓄力 → 1.1333 四角齐射 → 1.8933 花束显露 → 3.2834 落定 → 再摇吹散 4.633 → 摇曳 → 轻点花语 → 2.31 秒后回黑循环。
- IMU 阈值：熄屏唤醒 `0.30 g`、活动中再次摇 `0.30 g`、摇晃方向检测 `0.17 g`（释放 `0.08 g`）；带 latch 防止抖动重复触发。
- 摇曳快路径由 core 0 helper 任务与主任务按行切分（默认 split 260 行）；可用设备 RPC `swaycfg <prio> <split> [gcap]` 调试。
- 资源：`assets_src/` 是烘焙好的图集（`petals.dat`、`hero.dat`、`fx.dat`）与预渲染帧（`prerender_v11.bin`、`prerender_scatter_v11.bin`）；Host 直接使用完整原始资源，设备端由 `tools/build_data_partition.py` 裁剪打包成 `flower_res`（`data`/`0x40`）分区镜像并在启动时按需读入 PSRAM。`assets_src/prepare_assets.py` 负责准备 Host 资源并集中定义设备端帧裁剪清单。
- 固件保留 `CONFIG_SPIRAM_XIP_FROM_PSRAM=y`（app 仅 ~1.5 MiB，XIP 副本约 1.5 MB），把大块一次性数据移出 app 镜像，以便 16 MiB PSRAM 标准机也能启动并维持 30 fps 性能。
- 真机自测（ESP-Mosaico，最终 28f9066 固件）：开机约 3.4 秒离开 Idea Run 并标记健康，随即自动播放预渲染唤醒开场（约 3.4–6.1 秒，81 帧 show..reveal）；画面停在花束帧上完成后台烘焙（约 40 秒总就绪），之后进入实时 REST 交互；主流程约 15 ms/帧，摇曳约 40 ms，轻点花语约 50 ms，回黑约 33–34 ms；设备端粒子表 500 花瓣 / 300 亮片（Host 保留 1057 / 600，v11 视觉逐像素一致）。另：`assets_src/game_assets.json` 是固件资源打包要求的空清单，不要删除。

## 发布到 Mosaico Ideas

发布配置在根目录 `mosaico-ideas.json`：分类「感知交互」（29），固件指向 `build/flower-system-update.irisfw`，页面文案、封面与页面图片在 `release/website/`，设备端中英文展示资源在 `release/device/`。

```sh
.tools/venv/bin/python mosaico.py project package --project projects/flower --output dist/flower-release.zip
.tools/venv/bin/python mosaico.py project validate dist/flower-release.zip --json
.tools/venv/bin/python mosaico.py project upload dist/flower-release.zip --update <public_id> --yes --json
```

上传只创建/替换草稿；最终「提交审核 / 发布」在 mosaico.ai 网站手动完成。

## 历史资料

开发期间的完整设计稿（`designs/`）、Host 验证证据（`docs/verification/`）、设计参考脚本与逐轮优化提交记录保存在开发仓库的 `feat/v11-effect` 分支历史中，未包含在精简后的 GitHub 仓库。
