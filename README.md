# 径引凸轮设计工作台 · WaypointCam

为开环打卡小车设计转向凸轮的 Windows 桌面工具。输入车辆几何、传动比和有序打卡点，在同一窗口核对传感器轨迹、前轮转角和凸轮轮廓，再把实际轮廓交给 CAD。

**WaypointCam — Cam Design Workbench** is a Windows desktop tool for designing steering cams for open-loop checkpoint vehicles. Enter the chassis geometry, transmission ratio and checkpoints in driving order to preview the route, inspect steering angles and export the cam to CAD.

![径引凸轮设计界面，展示场地轨迹、前轮转角和凸轮轮廓](docs/workbench.png)

## 第一次运行 · Quick start

下载 [Windows 便携包](https://github.com/979332922-61/WaypointCam/releases/latest/download/WaypointCam-Windows.zip)并解压，双击 `WaypointCam.exe`。软件使用 C#、Windows Forms 和 .NET Framework。示例地图已嵌入程序。

1. 在「路线」选择示例，在「车辆」核对轮径、传动比、基圆**直径**、推杆半径，以及传感器相对车身的位置。
2. 将按行驶顺序排列的 X、Y 两列坐标粘贴到必过点表，单位为毫米。若起点和终点都打同一个卡，请保留两行。
3. 点「计算」，查看路线和状态栏中的最差有序打卡点。「AI 设计」可针对打卡误差或综合指标迭代调整控制点。回程与去程分别计入有序误差。
4. 导出加工模型时选「10 实际凸轮」。选 STEP 可导出带厚度的实体，选 txt_sw 可导出供 SOLIDWORKS「通过 XYZ 点的曲线」读取的点列。导出后核对轴孔、厚度和基准尺寸。

**English quick start**

1. Download and extract the [Windows portable ZIP](https://github.com/979332922-61/WaypointCam/releases/latest/download/WaypointCam-Windows.zip), then run `WaypointCam.exe`. The interface is in Chinese. Select a sample under 路线 (Route) and verify the dimensions under 车辆 (Vehicle), including the base-circle **diameter**.
2. Paste X and Y coordinates in millimetres, one checkpoint per row, in driving order. Keep both entries when a checkpoint is visited twice.
3. Select 计算 (Calculate) to preview the route and check the largest ordered checkpoint deviation. AI 设计 (Optimize) adjusts the control points iteratively.
4. Select 10 实际凸轮 (Actual cam profile) for fabrication. Choose STEP for a solid or txt_sw for XYZ points in SOLIDWORKS. Check the bore, thickness and dimensions in CAD.

## 计算与文件 · Model and files

- 前轮控制点可用贝塞尔融合生成路线。程序结合车体几何推算传感器和车轮轨迹，由主动轮行程与传动比得到凸轮相位。
- 节曲线与实际轮廓可分开查看；压力角、前轮峰值转角和车体越界情况用于评估方案。实车打卡精度还受装配、间隙与读卡范围影响。
- 支持 MAT / JSON 设计文件。当前 Windows 用户的上次设计保存在 `%APPDATA%\WaypointCam\last.json`。从旧工作台迁移时可直接打开已保存的设计文件。

The solver uses the ordered checkpoints and vehicle geometry to calculate wheel and sensor paths. Drive-wheel travel and the transmission ratio determine the cam phase. Review the pitch curve, roller-compensated profile, pressure angle and chassis clearance before testing the car. Designs can be saved as MAT or JSON. The last session is stored in `%APPDATA%\WaypointCam\last.json`.

## 项目来源 · Credits

[@979332922-61](https://github.com/979332922-61) 在工创赛开环打卡小车的设计过程中构建了 WaypointCam。软件从小车的车辆参数和打卡顺序出发，计算行驶轨迹、前轮转角和凸轮轮廓，方便参赛者核对每个打卡点的偏差，并将设计导入 CAD。[@jinjared](https://github.com/jinjared) 参与了软件的后续修改。

[@979332922-61](https://github.com/979332922-61) built WaypointCam while designing an open-loop checkpoint vehicle for an engineering competition. [@jinjared](https://github.com/jinjared) contributed to subsequent revisions.

## 从源码构建 · Build from source

在安装了 .NET Framework 4.x 64 位 C# 编译器的 Windows 上，在仓库根目录运行：

```bat
build.cmd
```

生成文件为 `dist\WaypointCam.exe`。计算与曲线构建在 `src/Geometry.cs` 和 `src/Designer.cs`，仿真与综合优化在 `src/Simulation.cs`，轮廓和实体导出在 `src/CamExport.cs` 和 `src/StepSolid.cs`。

On 64-bit Windows with the .NET Framework 4.x C# compiler installed, run `build.cmd` from the repository root. The executable is written to `dist\WaypointCam.exe`. Geometry and route fitting are in `Geometry.cs` and `Designer.cs`, simulation in `Simulation.cs`, and exports in `CamExport.cs` and `StepSolid.cs`.
