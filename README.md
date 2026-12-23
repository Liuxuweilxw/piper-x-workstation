# PiPER X 工作站 (piper-x-workstation)

> 面向 **AgileX 松灵 PiPER X** 六轴机械臂（100 mm AGX 平行双指夹爪）与腕部 **奥比中光 Orbbec DaBai DC1** 双目 RGB-D / 红外相机的 **纯本地 Windows 11 视觉控制与数据采集工作站**。  
> 零云端外发 · 运行时零额外 pip 依赖 · 多重硬件级安全互锁。

---

## 核心功能特性

- **多重安全互锁的机械臂控制**：
  - **连接自动安全归零 & 断开柔顺停放**：连接真机可选立即按防刮擦路径（先闭合夹爪 → 原地抬高避让桌面 → 高位回正底座 → 折回 0°）安全归零；断开可选「回零复位并断开」（慢速软着陆 + MIT 柔顺阻尼卸力后失能）或「直接断开」，断开后 3D 视图无缝保留实机最后姿态。
  - **双模式精准控制**：支持 6 轴关节角（滑动条、数值键入、微调点动）与末端笛卡尔位姿（`夹爪尖端 TCP` / `法兰中心`、阻尼 LM 数值逆解、测地旋转误差防 180° 翻腕、3D 青色虚影安全预览），每次动作到位前自动锁定下次调节。
  - **动作编排与内置演示**：内置 5 组经正运动学桌面防刮擦校验的演示轨迹（挥手打招呼、鸡头防抖定点稳姿、视觉巡检扫描、空载抓取放置、六轴舒展联检）；支持姿态书签示教、每步独立夹爪宽度/速度/停顿、多轮循环及零风险 **3D 虚影预演**。
  - **Windows 11 Fluent 顶栏一体化遥测**：顶栏胶囊实时聚合运行模式、机型固件、等宽数字 `CAN 0 · 使能轴数 · 帧率`、相机状态、录包状态及当前运动阶段，配合顶栏底边缘 `2px` 零布局抖动流动进度条。
- **官方实机 CAD 三维数字孪生（Three.js）**：
  - 基于松灵官方 MIT 开源 `agx_arm_urdf` 实机网格编译为 4 字节对齐 `PMH1` 二进制模型（`app/web/meshes/piper_x/*.bin`），支持浅色/深色双主题灯光、桌面低高度预警圆盘、腕部 DaBai 相机视锥（FOV）、静止基座目标点标记与实时彩色 3D 点云叠加。
  - **标准 CAD 三维视口交互**：支持 **左键拖动旋转**、**右键拖动 1:1 屏幕像素跟手平移**（同时兼容鼠标中键与 `Shift + 左键`）、**滚轮指数平滑缩放（45% ～ 350%）** 及一键还原视角。
- **奥比中光 DaBai 多流视觉与手眼定位联动（Eye-in-Hand）**：
  - 纯标准库 `ctypes` 封装 `OrbbecSDK v1.10.37`，统一管理 `RGB`、`深度`、`红外` 图像流开关、D2C 软/硬件对齐与 Windows 11 Snap Layout 动态分屏布局选择器。
  - 点击画面即按点击瞬间的观测关节角 `qObs` 冻结静止物体的基座世界坐标（机械臂移动期间目标点保持静止不漂移），支持指尖单点触碰平移标定（原子落盘至 `app/hand_eye.json`）以及自动优选姿态的分步预对准 / 4 步安全抓取规划。
- **多模态同步数据采集与点云导出**：
  - 纯标准库无损编码 16-bit 毫米级深度 PNG、8/16-bit 红外 PNG、RGB 图像、`frames.jsonl` 运动学轨迹与 ASCII `.ply` 彩色点云，支持单帧同步快照、1～15 Hz 连续轨迹录包及一键 ZIP 打包下载（存储于 `datasets/`）。

---

## 快捷键与三维视口操作

| 操作区域 | 输入方式 | 功能说明 |
| :--- | :--- | :--- |
| **三维姿态视口** | 鼠标左键拖动 | 环绕目标中心旋转视角（水平 / 俯仰） |
| **三维姿态视口** | 鼠标右键拖动（或中键 / `Shift + 左键`） | 1:1 屏幕像素跟手平移视口中心 |
| **三维姿态视口** | 鼠标滚轮 | 指数平滑缩放（45% ～ 350%） |
| **三维姿态视口** | 右上角「还原视角」按钮 | 同时复位旋转角、缩放倍率与平移中心偏移 |
| **全局安全热键** | `Space`（非输入框焦点时） | 立即触发软件电子急停并锁定控制器 |
| **全局安全热键** | `Esc` | 关闭弹窗 / 停止 3D 预演 / 清除虚影 / 停止序列播放 |

---

## 项目分层架构

后端采用严格自底向上、由 AST 架构测试强制守护的 **4 层无环依赖架构（DAG）**，前端采用**零构建原生 ES 模块**：

```text
PiPER-X/
├── Start.cmd                      # Windows 便携启动脚本
├── build.py                       # Windows x64 便携离线包构建脚本
├── pyproject.toml                 # 项目元数据、Ruff 与 MyPy 规范配置
├── docs/
│   └── ARCHITECTURE.md            # 分层依赖图、坐标系约定、API 与安全互锁设计规范
├── app/
│   ├── main.py                    # 精简 CLI 启动与信号处理入口
│   ├── core/                      # 第 1 层：领域基础层（纯标准库，零上层依赖）
│   │   ├── config.py              # 路径、MDH 参数、机型配置、告警阈值与原子 JSON 写盘
│   │   ├── errors.py              # 统一异常体系 StationError -> Refused / DepthError / RecorderError
│   │   ├── logging_setup.py       # 结构化日志配置
│   │   ├── kinematics.py          # PiPER X 正运动学唯一真源、阻尼 LM 逆解与多种子防翻腕逆解
│   │   └── safety.py              # 桌面离地高度估算 (fk_min_z / segment_min_z) 与安全回零规划
│   ├── hardware/                  # 第 2 层：硬件驱动适配层
│   │   ├── arm_driver.py          # pyAgxArm CAN 通信适配与 USB-CAN 硬件探测
│   │   ├── orbbec_sdk.py          # OrbbecSDK v1 ctypes C-API 结构体与动态库绑定
│   │   └── depth_camera.py        # 多线程 RGB-D/IR 流控服务与针孔深度测距
│   ├── services/                  # 第 3 层：应用服务层
│   │   ├── controller.py          # 安全互锁运动状态机与声明式指令处理器
│   │   ├── demos.py               # 内置安全演示轨迹编排
│   │   ├── hand_eye.py            # 手眼外参持久化、点触标定与视觉抓取轨迹规划
│   │   └── recorder.py            # 多模态同步录包服务与无损 PNG / PLY 编码器
│   ├── server/                    # 第 4 层：本地 HTTP 传输与终端交互层
│   │   ├── http_handler.py        # 本地回环安全 HTTP 处理器（CSP、会话校验、防路径穿越）
│   │   ├── station.py             # 声明式 RPC 动作路由表与 safe_shutdown 安全停机编排
│   │   └── console.py             # 终端交互式安全控制循环
│   ├── arm.py / demos.py / ...    # 顶层向后兼容导出门面
│   └── web/                       # Windows 11 Fluent Web 界面（零打包原生 ES 模块）
│       ├── index.html / style.css
│       ├── ui.js                  # 工作站主界面协调器
│       ├── scene.js               # Three.js 官方实机 CAD 三维视口（旋转 / 平移 / 缩放 / 虚影 / 点云）
│       ├── vision.js              # 多流画布渲染、动态分屏布局与点云构建
│       ├── js/
│       │   ├── api.js             # 会话初始化与带超时的 RPC 请求客户端
│       │   ├── icons.js           # Fluent SVG 图标注册表
│       │   ├── kinematics.js      # 前端唯一真源 MDH 正运动学、手眼变换与正交相机平移解算
│       │   ├── vision_link.js     # 静止世界目标锁定、手眼标定与视觉抓取交互模块
│       │   └── dataset.js         # 3D 点云投射与数据集录制管理模块
│       └── meshes/piper_x/*.bin   # 松灵官方 PiPER X + 夹爪实机三维网格 (PMH1)
└── tests/
    ├── test_station.py            # 29 项离线全链路安全互锁、CAN 协议、深度流与停机测试
    ├── test_architecture.py       # 10 项分层无环 DAG、门面兼容、安全头、Kabsch 标定与看门狗测试
    └── test_web_modules.mjs       # 6 项 Node.js 原生前端运动学、正交平移与视觉布局单元测试
```

详细架构与坐标系说明请参阅 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)，开发与提交规范请参阅 [CONTRIBUTING.md](CONTRIBUTING.md)。

---

## 快速启动（Windows 10/11 x64）

1. 准备本地 `runtime/` 运行时目录（嵌入式 Python 3.13、`pyAgxArm`、`agx_cando` 以及位于 `runtime/orbbec/bin/x64/` 的 `OrbbecSDK v1.10.37` 动态库；建议保持 `OrbbecSDKConfig_v1.0.xml` 中 `<FileLogLevel>2</FileLogLevel>`）。
2. 双击或在终端运行：
   ```cmd
   Start.cmd
   ```
3. 浏览器将自动打开 `http://127.0.0.1:<端口>/#<一次性会话密钥>`。运行期间请保留终端窗口，支持随时输入以下终端安全命令并回车：
   - `q` / `stop`：安全停机（停录包 → 关相机 → 防刮擦归零 → 软着陆 → 失能 → 断开退出）
   - `d` / `direct`：直接断开并退出（关相机 + 关闭 CAN，不移动机械臂）
   - `e` / `estop`：立即触发电子急停并关闭相机
   - `s` / `status`：打印当前机械臂与相机实时状态
   - `Ctrl+C`：第 1 次触发安全停机；停机途中第 2 次立即电子急停强退

---

## 离线自动化测试

所有测试均在**纯离线模拟**下运行，不会打开任何真实 CAN 设备或驱动物理机械臂：

```powershell
# 运行 Python 后端与架构契约测试（39 项）
runtime\python.exe -X utf8 -m unittest discover -s tests -v

# 运行前端 JS 模块语法检查与 Node 原生单元测试（6 项，需 Node.js >= 20）
node --check app\web\ui.js
node --check app\web\scene.js
node --check app\web\vision.js
node --test tests\test_web_modules.mjs
```

---

## 更新说明 (Changelog)

### v2.1.2 (2026-12-23)
- **双指夹爪软件速度斜坡控制**：针对松灵夹爪 CAN `0x159` 协议无原生速度字段的问题，在后端控制器新增软件斜坡插值；前端提供 `开合速度` 分段控制（`10 | 15 | 30 | 60 mm/s`，默认 `15 mm/s`），滑块、键入值、快捷预设及 `闭合/张开 5 mm` 均可平滑可控推进且急停/锁定可随时打断。
- **控制台与视觉页面布局精修**：
  - 控制台右侧操作栏缩窄为紧凑的 `380–430px`，给左侧 3D 实机视图与相机速览留出更大空间；修复笛卡尔「参考系 / 平移 / 旋转」换行错位。
  - 首页「相机速览」去除底部参数文字行，无留白贴边展示且保留 `object-fit: contain` 完整视野不裁切。
  - 视觉与深度页工具栏合并为单行紧凑布局；各路分辨率 / 位深 / D2C 对齐参数直接标注于对应画面左上角标识旁。
  - 视觉与深度页由左右分栏改为「上方视频视口 + 下方三卡水平等高并排」布局，精简重复分屏模式并统一 1/2/3 路图像窗体为固定 1/3 槽位等大尺寸（少于 3 路自动居中）。

### v2.1.1 (2026-12-23)
- **P0–P3 系统安全与性能加固**：补齐 `jog` 桌面防刮擦与机型自由度校验、DaBai 相机 `4s/6s` 掉线看门狗自动熔断、录包线程安全与实时关节采样、移除 `/depth/*` 对 `Station.gate` 的锁争用、`encode_depth_ply` 变换矩阵外提加速、`?since=<frame_id>` 增量短路拉流、流式 ZIP 导出、3D 点云投射基座系修正、纯标准库多点 Kabsch 刚体手眼标定、色块中心一键锁定、更新 Playwright UI 脚本并新增 GitHub Actions CI 工作流。
- **三维视口交互升级**：新增标准 CAD 三维视口操控——**左键旋转**、**右键 1:1 屏幕跟手平移**（兼容中键及 `Shift + 左键`，自动屏蔽画布右键菜单并切换移动光标）、**滚轮指数平滑缩放（45% ～ 350%）**，「还原视角」同时复位平移中心偏移，并补充正交平移单元测试。
- **顶栏状态一体化整合**：移除正文区顶部独立占行的 `#statusBar`，将真机 `CAN 0 · 使能轴数 · 实时帧率`（启用 `tabular-nums` 等宽数字防抖动）与当前动作阶段整合进顶栏胶囊组，并改用贴合顶栏下沿的 `2px` 流动进度线替代会引起页面上下跳动的等待条。

### v2.1.0 (2026-12-23)
- **全栈架构工程化重构**：后端拆分为 `core / hardware / services / server` 四层无环架构并实现配置/元数据原子写盘；前端拆分为 `app/web/js/*` 原生 ES 模块，统一前后端 MDH 运动学真源；新增 AST 架构契约测试与 Node 前端单测。
- **视觉联动与断开体验修复**：修复断开真机后 3D 模拟姿态跳变、手眼静止目标随腕部移动漂移，以及桌面近距视觉抓取逆解翻腕跳变问题（引入精确测地角、多种子对称夹爪优选与安全过渡中转点）。

---

## 第三方开源许可

- **Three.js r164** (MIT)：`app/web/three.LICENSE`
- **AgileX `agx_arm_urdf` 官方实机三维网格** (MIT)：`app/web/meshes/agx_arm_urdf.LICENSE`
- **pyAgxArm / python-can-agx-cando / OrbbecSDK v1**：位于本地 `runtime/` 目录（未纳入 Git 版本库）。
