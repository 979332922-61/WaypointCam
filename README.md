# 径引凸轮设计工作台 · WaypointCam

为开环打卡小车设计转向凸轮的 Windows 桌面工具。输入车辆几何、传动比和有序打卡点，在同一窗口核对传感器、前轮、主动轮、从动轮四条轨迹、前轮转角、凸轮轮廓与压力角，并把闭合的实际轮廓交给 CAD。

**WaypointCam — Cam Design Workbench** is a Windows desktop tool for designing steering cams for open-loop checkpoint vehicles. Enter the chassis geometry, transmission ratio and checkpoints in driving order to preview the sensor, front, drive and driven tracks, steering angles, cam profile and pressure angle, then export a closed cam profile to CAD.

![径引凸轮设计界面，展示场地轨迹、前轮转角和凸轮轮廓](docs/workbench.png)

> 截图来自 2026-12-13 局部修正版：场地轨迹显示完整地图、车体包络与鼠标坐标；右侧有「压力角」标签；参数区可填地图与车体尺寸。  
> Screenshots show the 2026-12-13 local revision with the full-map view, chassis envelope, cursor coordinates, pressure-angle tab and map/chassis inputs.

## 本版更新 · What's new

### 场地全图、鼠标坐标与车体边界 · Full map, cursor coordinates and chassis clearance

- 场地轨迹图固定显示完整地图 `0..MapX × 0..MapY`（默认 6000×2000 mm，原点 (0,0)），不再只按路线自动缩放；鼠标悬停显示地图坐标（十字虚线 + `X ... Y ...` 读数），方便照着地图布置/修改必过点。
- 参数区新增：**地图长度 X、地图宽度 Y、车体最大长度、车体最大宽度、车体中心相对传感器 Y 偏移**（默认 6000 / 2000 / 250 / 200 / −18.5 mm）。这些字段随 MAT / JSON 设计文件和上次设计记忆保存。
- 每个姿态用旋转矩形包络检查地图边界：车体航向 `f=(Front−Rear)/轴距`、车体中心 `C=Sensor+f·Y偏移`、轴对齐半尺寸 `ex=L/2·|f.x|+W/2·|f.y|`、`ey=L/2·|f.y|+W/2·|f.x|`。状态栏第三行显示“未越界”或“【越界】N 个姿态，最大 X mm”；动画当前帧画出车体矩形（绿=未越界，红=越界）。路线或车体越界时视图会自动扩展以显示越界部分，地图矩形仍完整绘制。
- 这是**预览/诊断**，尚未进入优化器的硬约束；地图原点固定为 (0,0)，暂无轴向/原点变换；车体按最大长×宽的矩形处理，不是真实底部轮廓。真实底盘轮廓和地图轴向确认后应替换/升级。

The route plot now always shows the full map `0..MapX × 0..MapY` (default 6000×2000 mm, origin at (0,0)) and reads out the map coordinates under the cursor. Map size, maximum chassis outline (L×W) and the body-centre Y offset relative to the sensor centre are editable and saved in MAT/JSON and the session memory. Every pose is checked against the map with the rotated-rectangle envelope; the status bar reports “within bounds” or “N poses out of bounds, max X mm”, and the animation frame draws the chassis rectangle in green/red. The view expands to show any out-of-bounds route/chassis while the map rectangle stays complete. This is a preview/diagnostic only — not yet a hard constraint in the optimiser; the map origin is fixed at (0,0) with no axis transform, and the chassis is a rectangular maximum outline, not the real underbody contour.

![鼠标悬停显示场地坐标](docs/map-hover.png)

*鼠标悬停读取地图坐标，用于布置/修改必过点。Hover to read map coordinates when placing or editing checkpoints.*

![动画帧的车体包络与边界](docs/body-boundary.png)

*动画当前帧的车体矩形包络（绿=未越界，红=越界）；状态栏给出逐姿态越界统计。The chassis rectangle at the current animation frame; the status bar reports all-pose boundary violations.*

### 压力角-相位图 · Pressure angle vs cam phase

- 新增「压力角」标签页：横轴凸轮相位 0–360°，纵轴节曲线压力角 α_p（°）。
- 计算与 12 项指标里的“凸轮压力角”完全一致：逐段 `T=P(i+1)−P(i)`、`radial=Polar((φ_i+φ_{i+1})/2)`、`α_p=atan2(|T·radial|,|radial×T|)`，等价于 `tanα_p=|dρ_p/dφ|/ρ_p`。
- 工作段蓝色实线、闭合段灰色虚线；标出 **30° 警告** 与 **45° 硬限** 虚线、最大值红圈及对应相位；底部动画游标同步绿色点。当前示例设计最大压力角约 **44.8° @28°**，已接近 45° 硬限。

The new Pressure Angle tab plots the pitch-curve pressure angle α_p(φ) over 0–360°. It uses the same formula as the 12-item metric: `T=P(i+1)−P(i)`, `radial=Polar((φ_i+φ_{i+1})/2)`, `α_p=atan2(|T·radial|,|radial×T|)`. Working segments are solid blue, the closure sector is dashed grey, 30° warning and 45° limit lines are marked, and the maximum is ringed with its phase.

![压力角-相位图](docs/pressure-angle.png)

*「压力角」标签页：30° 警告/45° 硬限、最大值标记；闭合段为灰虚线。Pressure angle vs phase with warning/limit lines, maximum marker and dashed closure.*

### 轨迹与视图 · Tracks and views

- 场地轨迹同时绘制 **前轮、传感器、主动轮（黑）、从动轮（灰虚线）** 四条轨迹；前轮轨迹按 |δ| 着色：≤5° 蓝、5–15° 橙、>15° 红，并标出最大 |δ| 点。
- 凸轮轮廓图中，工作段实线、闭合段灰虚线并标注“不对应路线”；恢复 **「半径与相位」** 复选框，可切换为理论/实际半径随凸轮相位变化并显示“行驶终点”竖线。
- 状态栏显示最大前轮转角；超过 22° 默认限制时提示。注意该提示与 25°/35° 平滑守卫不是设计 δ_max 硬约束。

The route plot draws all four tracks — front, sensor, drive (black) and driven (dashed grey). The front track is coloured by |δ| (≤5° blue, 5–15° orange, >15° red) and the maximum |δ| point is marked. The cam contour uses solid lines for the working sector and dashed grey for the closure sector; the Radius & Phase checkbox switches the contour to radius-vs-phase curves with the travel-end line. The status bar reports the maximum steering angle and warns when it exceeds the 22° default.

### 必过点编辑、修复与记忆 · Checkpoint editing, repair and memory

- 修改/新增必过点时，优先保留当前控制点做**局部修正**，不再整条重排；若起点出现钩状异常（前 2% 采样 |δ| > 35°）或已有设计落入异常尖角，会修起始钩或改用同路线内置样例的控制点初始化；优化流程内置 25° 平滑守卫，阻止 43° 级尖角。v6 的 12 项加权优化仍是软目标，25° 是快速工具守卫，不是设计 δ_max。
- 关闭窗口时保存上次设计；启动时按“上次设计 > 当前车 > 浙江”选择样例。内置「当前车」样例（当前车车辆参数 + 浙江路线/控制点）。删除 `%APPDATA%\WaypointCam\last.json` 即恢复默认。
- `txt_sw` 导出改为末尾重复首点，首尾闭合。

Editing or adding a checkpoint now prefers a **local repair** of the existing control polygon instead of rebuilding the whole route. A pathological start hook (first 2% of samples with |δ| > 35°) or a design stuck in a sharp-corner basin is repaired by fixing the start hook or initialising from a same-route built-in sample polygon; the optimiser also enforces a 25° smoothing guard to prevent 43°-class spikes. The 12-item weighted v6 optimiser is still a soft objective — 25° is a quick-tool guard, not the design δ_max. The last design is saved on close and restored at startup (last design > Current car > Zhejiang); delete `%APPDATA%\WaypointCam\last.json` to reset.

### 闭合段与导出 · Closure sector and export

- 数据集 **9 理论凸轮 / 10 实际凸轮** 的 txt_sw、CSV、DXF 和理论 STEP 均包含闭合段（示例设计 3849 行，首尾同点；DXF 的 POLYLINE 组码 70=1）；数据集 **0 完整行程 CSV** 按设计只含路线行程，不含凸轮轮廓。
- 界面导出区有提示：“完整闭合凸轮曲线请选「9 理论凸轮 / 10 实际凸轮」（含闭合段）；「完整行程 CSV」只含路线。”
- 已知限制：**实际凸轮 STEP** 在 0°/360° 接缝处可能出现 1 处自交而被 `StepSolid` 拒绝；需要 STEP 时请用「9 理论凸轮」的 STEP，或改用 DXF / txt_sw / CSV。闭合段目前是半径线性插值（C0），尚未升级为 C1 Hermite。

Datasets **9 Theoretical cam / 10 Actual cam** include the closure sector in txt_sw, CSV, DXF and theoretical STEP (this design: 3849 rows with identical first/last point; DXF POLYLINE group 70=1). Dataset **0 Complete travel CSV** contains only the route travel, no cam profile. The UI export hint says to use 9/10 for a complete closed cam. Known limitation: the **actual-cam STEP** can be rejected by `StepSolid` because of one self-intersection at the 0°/360° seam; use the theoretical STEP, DXF, txt_sw or CSV instead. The closure sector is currently linear radius interpolation (C0), not C1 Hermite.

## 第一次运行 · Quick start

下载 [Windows 便携包](https://github.com/979332922-61/WaypointCam/releases/latest/download/WaypointCam-Windows.zip)并解压，双击 `WaypointCam.exe`。软件使用 C#、Windows Forms 和 .NET Framework。示例地图已嵌入程序。

1. 在「路线」选择示例，在参数面板核对轮径、传动比、基圆**直径**、推杆半径、传感器相对车身的位置；同时核对/填写地图长度 X、地图宽度 Y、车体最大长度、车体最大宽度、车体中心相对传感器 Y 偏移（默认 6000×2000 mm、250×200 mm、−18.5 mm）。
2. 将按行驶顺序排列的 X、Y 两列坐标粘贴到必过点表，单位为毫米。若起点和终点都打同一个卡，请保留两行。
3. 点「计算」，查看场地轨迹（固定 0..6000×0..2000 全图，鼠标悬停读坐标）、前轮转角、凸轮轮廓和「压力角」标签页；状态栏给出最大前轮转角、边界是否越界。修改必过点后先点「计算」做局部修正。
4. 「AI 设计」可针对打卡误差或综合指标迭代调整控制点；注意 v6 的 12 项权重是软目标。若结果出现异常尖角，先检查最大 |δ| 的位置和起始段。
5. 导出加工模型时选「10 实际凸轮」。选 STEP 可导出带厚度的实体（若接缝自交被拒绝，改用「9 理论凸轮」STEP 或 DXF / txt_sw / CSV）；选 txt_sw 可导出供 SOLIDWORKS「通过 XYZ 点的曲线」读取的闭合点列。导出后核对轴孔、厚度和基准尺寸。

### English quick start

1. Download and extract the [Windows portable ZIP](https://github.com/979332922-61/WaypointCam/releases/latest/download/WaypointCam-Windows.zip), then run `WaypointCam.exe`. The interface is in Chinese. Select a sample under 路线 (Route) and verify the dimensions under 车辆 (Vehicle), including the base-circle **diameter**; also verify the map length/width, maximum chassis outline and body-centre Y offset relative to the sensor centre (defaults 6000×2000 mm, 250×200 mm, −18.5 mm).
2. Paste X and Y coordinates in millimetres, one checkpoint per row, in driving order. Keep both entries when a checkpoint is visited twice.
3. Select 计算 (Calculate) to preview the full-map route (0..6000×0..2000, cursor coordinates on hover), steering curve, cam profile and the Pressure Angle tab. The status bar reports the maximum steering angle and whether the chassis stays inside the map. After editing checkpoints, click 计算 first to apply the local repair.
4. AI 设计 (Optimize) adjusts the control points iteratively using the 12-item weighted objective (soft, not hard constraints). If a sharp corner appears, check the position of the maximum |δ| and the start segment.
5. Select 10 实际凸轮 (Actual cam profile) for fabrication. Choose STEP for a solid (if the seam self-intersection is rejected, use the 9 理论凸轮 STEP or DXF/txt_sw/CSV), or txt_sw for a closed XYZ point list in SOLIDWORKS. Check the bore, thickness and dimensions in CAD.

## 计算与文件 · Model and files

- 前轮控制点可用贝塞尔融合生成路线；也可改用传感器必过点插值。程序结合车体几何推算传感器和车轮轨迹，由主动轮行程与传动比得到凸轮相位。
- 节曲线与实际轮廓可分开查看；压力角（页面 + 「压力角」标签页 α_p–φ）、前轮峰值转角和车体越界情况用于评估方案。实车打卡精度还受装配、间隙与读卡范围影响；v6 尚未把 UID 窗口/δ_max/压力角阈值/边界做成硬约束。
- 支持 MAT / JSON 设计文件；地图长宽与车体尺寸/偏移作为新字段一并保存。当前 Windows 用户的上次设计保存在 `%APPDATA%\WaypointCam\last.json`。从旧工作台迁移时可直接打开已保存的设计文件。
- 闭合段：工作段之后的未使用角度以线性半径插值补齐到 360°，在工作段/半径-相位图中以灰虚线表示；数据集 9/10 导出包含它，数据集 0 不包含。

The solver uses the ordered checkpoints and vehicle geometry to calculate wheel and sensor paths. Drive-wheel travel and the transmission ratio determine the cam phase. Review the pitch curve, roller-compensated profile, pressure angle (metric and the Pressure Angle tab), peak steering angle and chassis clearance before testing the car. The UID window, δ_max, pressure-angle thresholds and map boundary are still diagnostics/soft targets in v6, not hard constraints. Designs can be saved as MAT or JSON (including the new map/chassis fields). The last session is stored in `%APPDATA%\WaypointCam\last.json`. The closure sector is linear radius interpolation, shown dashed in the plots and included in datasets 9/10 but not dataset 0.

## 已知限制 · Known limitations

- **软约束**：必过点、UID 读卡窗口（W×L、0.1W/0.1L）、δ_max=22°、压力角阈值 30°/45°、地图边界目前主要是评估/预览，不是优化硬约束；25°/35° 是 v6 的平滑守卫，不等于设计 δ_max。当前示例设计 maxδ≈22.7°、最大压力角≈44.8°，需要人工判断。
- **局部最优**：v6 的 12 项加权优化依赖初值，可能出现“抢角”局部最优（历史上曾出现 43.87° 尖角）；本版用局部修正 + 同路线样例初始化 + 25° 守卫缓解，但新路线仍建议多检查最大 |δ| 的位置。
- **实际凸轮 STEP**：0°/360° 接缝自交可能被拒绝；理论 STEP 可用。闭合段目前是 C0 线性插值，非 C1 Hermite。
- **地图/车体**：地图原点固定 (0,0)，无轴向/原点变换；车体是最大长×宽的矩形包络，非真实底部轮廓；真实底盘轮廓与地图轴向确认后应替换。
- **首末重复点**：起点=终点（同一地球点两次经过）时保留两行；有序打卡会按顺序匹配，但重复终点/首点的分配仍需人工核对（尤其是最后一个打卡点的余量）。

- **Soft constraints**: checkpoints, the UID read window (W×L, 0.1W/0.1L), δ_max=22°, 30°/45° pressure-angle thresholds and the map boundary are evaluation/preview aids, not hard optimiser constraints; the 25°/35° limits are v6 smoothing guards, not the design δ_max. Check the maximum steering and pressure angle manually.
- **Local optima**: the v6 weighted optimiser depends on the initial polygon and can land in a sharp-corner local optimum (43.87° occurred historically); local repair, same-route sample initialisation and the 25° guard mitigate this, but always inspect the maximum |δ| location.
- **Actual-cam STEP** may be rejected because of one self-intersection at the 0°/360° seam; the theoretical STEP works. The closure is C0 linear interpolation, not C1 Hermite.
- **Map/chassis**: the map origin is fixed at (0,0) with no axis transform; the chassis is a maximum-outline rectangle, not the real underbody. Replace it once the real contour and field axes are confirmed.
- **Repeated start/end points**: keep both rows when the start and finish are the same checkpoint; the ordered matching still needs manual review of the repeated final gate margin.

## 项目来源 · Credits

[@979332922-61](https://github.com/979332922-61) 在工创赛开环打卡小车的设计过程中构建了 WaypointCam。软件从小车的车辆参数和打卡顺序出发，计算行驶轨迹、前轮转角和凸轮轮廓，方便参赛者核对每个打卡点的偏差，并将设计导入 CAD。[@jinjared](https://github.com/jinjared) 参与了软件的后续修改。

[@979332922-61](https://github.com/979332922-61) built WaypointCam while designing an open-loop checkpoint vehicle for an engineering competition. [@jinjared](https://github.com/jinjared) contributed to subsequent revisions.

## 从源码构建 · Build from source

在安装了 .NET Framework 4.x 64 位 C# 编译器的 Windows 上，在仓库根目录运行：

```bat
build.cmd
```

生成文件为 `dist\WaypointCam.exe`。计算与曲线构建在 `src/Geometry.cs` 和 `src/Designer.cs`，仿真与综合优化在 `src/Simulation.cs`，轮廓和实体导出在 `src/CamExport.cs` 和 `src/StepSolid.cs`，界面、场地/车体边界、压力角图与图表在 `src/Studio.cs`。

On 64-bit Windows with the .NET Framework 4.x C# compiler installed, run `build.cmd` from the repository root. The executable is written to `dist\WaypointCam.exe`. Geometry and route fitting are in `Geometry.cs` and `Designer.cs`, simulation in `Simulation.cs`, and exports in `CamExport.cs` and `StepSolid.cs`; the UI, map/chassis boundary, pressure-angle plot and charts are in `Studio.cs`.
