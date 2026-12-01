## 2026-11-27 晋华变速厚度均匀性（完成）

- 用户要求均匀性持续优化及局部薄带抑制；速度300～700 mm/s，+X送粉，沿用2 μm峰谷差验收，控制点位姿/喷阀不变。
- 纯C++数值目标/空间邻域归JinhuaSpeedOptimizer；完整GPU复核与细化归现有服务；UI只更新说明。保留全部起始未提交变更，修改前备份在外层output/jinhua_uniformity_20261127/before。
- 验证解析梯度/邻域隔离/局部薄带回归、Release/Debug工作台测试和主程序构建；真实A_processed(1).stl、A7.65-houduryh.txt完整730224顶点对照，专门检查旧蓝带。后台运行，不操作或关闭用户窗口，不覆盖旧交付。
- 预算少于8个源/配置文件，无新增依赖或公共SDK变化。
- 完成：6个相关源文件；Release/Debug主程序和工作台回归构建、测试、架构、低CV薄带/墙面邻域/梯度与达标后继续细化回归通过。真实原始输入冷启动5轮432.6秒，完整GPU CV4.087320%、峰谷差1.928960μm，薄带3.546547→4.357490μm，2058位姿逐值不变、速度300～700。证据外层output/jinhua_uniformity_20261127；旧文件和用户窗口保持。

## 2026-11-22 通用通信增加实时 TCP 位姿（完成）

- main；保留全部已有变更，备份外层 output/roboguide_tcp_20261122/before。
- 原生接口已实测：CurPosition.Group(group,2) 为 FANUC WORLD，UF=0、当前UT=1；Formats(2)读XYZ/WPR，Formats(9)读关节。同组Refresh后取两种表示，坐标为控制器WORLD，不等同ROBOGUIDE工作站世界坐标。示教器USER显示会有UF偏移，故UI/CSV显式标注UF/UT与单位。
- Backend Reading/Sample 归纯遥测服务；Qt端口只映射，数字孪生增加TCP分页，CSV追加位姿/有效性/坐标系信息。TCP不支持或读取失败仍保留有效关节采集，位姿标无效，不复用旧位姿。不写控制器，不做工程正解推算。
- 预计9源码文件，无新增依赖/CMake更改；验证纯服务位姿透传/无效数据/CSV、Qt分页/显示失效、真实自动发现工作站读数、Release/Debug构建/回归和主程序启动。

- 结果：两配置构建、启动与遥测/Qt回归通过，架构通过；真实自动发现工站原生150条、Qt152条TCP有效，UF0/UT1，数据与独立接口探测一致，期间静止。Formats(9)改变缓存表示已按每轮重取WORLD/先TCP后关节修正。证据/增量/哈希外层output/roboguide_tcp_20261122。

## 2026-11-22 连续喷涂测量与通用 ROBOGUIDE 通信（完成）

- main；保留全部既有修改，备份外层 output/continuous_spray_roboguide_20261122/before。
- 连续页记录实际播放应用的插值关节姿态与真实测量结果；离散页保留全部原始轨迹点。两者分别保留原轨迹时间/区间与接收单调时间，连续不通过插值喷距值伪造。视图临时选点仍使用独立真实场景。
- 已检查本机 RN COM 类型库：机器人树 Item 从0开始；虚拟机器人 Type=1/ConnectionStatus=3，RobotServer.CurPosition.Group(group,0).Refresh()/Formats(9).Item(1..Count)读取原始关节度。用户提供工站仅用于联调，生产代码不硬编码路径/端口/型号；自动发现当前运行工站，多个时选择。
- 遥测纯C++会话/后台采集/CSV归可复用 runtime service，Qt 仅端口适配与视图控制。当前 SimulationRuntime 为预编译包，服务源码暂放 RobotViewerCore/Telemetry，保持无 Qt/渲染依赖、独立 headless 测试，不修改预编译 SDK。仅依赖系统 COM，无新第三方组件。
- 验证：连续中间姿态真实喷距/角度与分页选点、原离散样本不丢、时间递增、停止/失效/导出；通信发现/采集/错误/CSV时间语义、用户现有工作站实际读数；Release/Debug构建和喷涂/架构回归及启动。改动预算少于35源/配置文件，不扩大为机器人运动控制。

- 实测：Release/Debug主程序及喷涂回归构建/启动通过；遥测状态/CSV两配置通过，架构通过；连续真实中间姿态/独立喷距与角度/分页选点通过。真实工作站自动发现后原生采集150帧，Qt面板采集至少150帧并记录时间，联调时机器人静止。最终证据/增量差异/哈希见外层 output/continuous_spray_roboguide_20261122，使用说明 docs/roboguide_telemetry.md。

## 2026-11-21 LS 导入与真实场景检查（完成）

- main；保留既有所有未提交修改。备份在外层 output/fanuc_speed_scene_20261121/before。
- 领域所有权：ProjectMotionPlanning 解析 FANUC /MN 执行顺序和 /POS WPR，输出通用 StoredMotionPlan；按用户要求与 TXT 相同坐标解释，不猜测 UF/UT 变换，保留编号并提示。没有时间戳的 LS 由长度/指令速度生成名义时间。
- 用户已取消速度分析/绘图，本轮未实现；保留喷涂曲线临时选点。
- 真实小视图经视口端口创建独立场景快照，显示真实机器人/工具/工件和测量线、法向、角弧；历史关节状态和相机独立，不修改主场景。
- 验证：AZ500 全2480点、WPR/重复引用/非法输入/时间戳领域回归；喷涂 Qt 回归与真实小场景，架构检查；VS2019 Release/Debug 主程序。无新依赖。

- 最终：两配置主程序/回归编译通过；Release 领域/架构/喷涂3项通过（最终预览增量喷涂6.32s），Debug领域/喷涂2项通过（14.83s）；AZ500两配置全量导入通过，真实FANUC前三点通用IK与独立FK通过。小相机绕过2m全景下限并考虑裁剪面，隐藏装饰地板；真实工具网格/测量线/角弧截图已检查。证据外层 output/fanuc_speed_scene_20261121。

## 2026-11-21 喷涂方向与交互测量（完成）

- main；目标是 TCP Z+/Z- 统一驱动喷涂范围和测量，图表选点联动不可变采样轨迹及几何检查小视图。
- 所有权：ProjectScene 负责实际 TCP、首个射线交点与有符号角度；MotionPlanning 负责采样身份；独立 Qt 图表负责临时选择和相机，不修改项目或机器人状态。
- 起始主仓与两个子仓已有未提交变更，包括测量烟测和 MoveL；原文件备份到外层 output/spray_inspector_20261121/before。仅修改相关适配、UI 与测量，不改规划算法。
- 方向是分析会话选项，默认 Z+；切换停止采样并失效旧数据。数据快照保留无命中点、原始点号/时刻、真实世界 TCP/交点/法向，避免重开旧图时引用当前机器人末态。
- 验证：现有 C:/b/rs103 和 C:/b/rs103_tests；Release/Debug 主程序与喷涂烟测，正反射线/倾斜角/翻面、图表选点和无命中、导出和回放。无新依赖或项目 schema 修改。
- 最终：Release/Debug 主程序与喷涂回归构建成功；喷涂回归分别 6.59/28.67 秒通过，架构检查通过，两配置主程序启动退出 0。源码、截图、差异与验证索引在外层 output/spray_inspector_20261121；用法 docs/spray_measurement_inspector.md。

## 2026-11-17 80 mm 喷距轨迹质量修正（完成）

- 用户截图确认喷距80mm且已连接；青色TCP抖动和黄色转移大圈可复现，既有30mm几何/元数据通过不足以验收80mm轨迹质量。
- 仅在现有分区算法会话修正沿道工艺法向、目标/枪位显示语义与连接选择；保持原始三角面及SI不变量，不新增机器人优化/依赖。保留此前所有未提交修改，补丁前备份外层output/blade_tcp_quality_20261117/before。
- 检查80mm修正前后曲线/枪位长度、法向二阶波动与转移绕行长度；Release/Debug构建、合成/真实模型、实际Qt80mm流程与旧模式回归。不能仅用5°插值加密掩盖抖动。

- 80mm真实Qt流程Failures:0；170道/20770位姿；独立8294点目标三角面匹配全部通过。法向夹角p99约21.60°→6.27°，关枪转移7.729→2.123m；已加入表面/TCP显式切换，切换不改真实数据。证据在外层output/blade_tcp_quality_20261117。最终测试与部署说明见verification_manifest.json。

- 本轮最终回归：Release 5/5、Debug 2/2（Debug界面162.75s）；两配置主程序新进程退出0。真实80mm界面Failures:0，表面/TCP切换保持共享轨迹不变。


## 2026-11-17 叶片分区曲面规划（完成）

- main；完成用户要求的自动分区与颜色开关、逐区方法、双边界/面中点参考线、沿面偏移、叶身切片及平滑连接；没有加入机器人优化。所有权在 SprayFreeformTrajPlan Session，Qt 工作台仅适配与注册视口显示。
- 保留任务起始的测量烟测、运动规划子仓、F-Cburnner 项目、gun.STL 和已有文档变更。源码备份与初始状态在外层 output/blade_region_implementation_20261117/before。
- VS2019 Release/Debug 主程序及受影响 DLL 构建、两配置启动退出 0；最终 Release 5/5、Debug 2/2。真实 xiuzheng.stl 的实际视口按钮流程、五区连接、共享及两种导出通过（170 道，喷距30mm）；独立参考线/目标点检查通过，详见 audit 与 verification_manifest.json。
- 关键不变量：SI 算法/共享数据、场景变换一次、全原网格保留、禁喷/待审查不生成喷道、参数失效、喷阀/时间/区域保留、后台取消与过期回调隔离。渲染单位归一及短线合并只影响显示。
- 后续入口 docs/blade_region_planning.md。启发式自动分区面向上下平台叶片，展向自动模式在 X/Y/Z 中选择；不把工件网格相交通过等同机器人/喷枪碰撞或膜厚验收。无新依赖或工程schema变更。

## 2026-11-09 平面轨迹优化原生 C++ 迁移（完成）

- main；保留任务开始时全部未提交变更。前置快照、退出生产的Python源/字节码和旧部署包保存在外层output/trajectory_optimization_cpp_20261109；未强制关闭用户程序，曾占用的EXE/两DLL以.before_native_cpp_20261109保留。
- 算法归chaomai_plane/ChaomaiPlaneOptimizer.h/.cpp及原生厚度核：纯C++17，现有Eigen有界活动集最小二乘（检查KKT）、真实截面、保形轨迹、沿道驻留/加速度及完整时序热历史。Qt适配归独立TrajectoryOptimizationService，输入快照/校验/原子输出/缓存/PNG及PDF；控制器std::thread+原子取消+排队回调和代号失效。主窗口不增加算法。
- 删除解释器UI、QProcess和所有生产Python源码/部署，方案JSON编译内嵌，数值对象静态合入PaintingAnalysisWorkbench；不需要外部算法DLL/脚本、网页目录或运行时编译器。不改IK/GA/APF/其他规划方法，全优化对象仍拒绝。无新第三方依赖、公共API重命名或项目schema变动。
- VS2019 Release/Debug主程序和测试构建、两配置启动退出0；各4项CTest通过（工作台/网格适配/均匀性/轨迹数据传递）。Release真实Windows界面在RS2026_PYTHON指向不存在路径且PATH无Python时，优化/32.4万密集复核/比较真实重算/原生图表/指标失效/计算中取消/清理join及旧回调隔离全部通过。Debug最初复用同一验证场，再独立重算普通网格两场，结果、轨迹及时间与Release完全相同，未将缓存命中冒称Debug独立全密集预测。
- 与迁移前Python输出比，轨迹p/q差<6e-17m、时间差<6e-14s，喷阀/顺序一致；47022样本厚度场最大差<0.00005μm。165μm±10%实际通过，普通网格最大8.42735%、CV0.42528%，密集324000点最大7.70962%。严格±5%实际运行5轮拟合，普通7.54634%、密集7.34350%，正确未接受。求解器保持同一约束最小二乘问题，数值解/舍入可与SciPy略有不同，以真实复核判定。
- 缓存人为损坏后校验失败，实际重算并恢复原始SHA；改±9%重用其余相同场并重新验收通过。图表使用真实STL等比例截面、总厚度及同色标铜片热图，Windows字体截图已检查。
- 非成功过程记录：首次导出集依赖用OBJECT内嵌修正；VS长字符串分段；测试补私有JSON头依赖；旧进程占用两DLL备份改名后重建；自动重配置持有现有根配置锁使子检查等待，使用独立CMake配置+MSBuild完成；Debug扩展测试最初未生成，补建后4/4。Debug链接仍有第三方OMPL缺PDB的既有LNK4099警告，不影响成功构建/启动。未声称手动VS F5或物理试喷。
- 最终证据和哈希在output/trajectory_optimization_cpp_20261109/verification_manifest.json；用法docs/trajectory_optimization_workbench.md。已完成约定范围，无后续必做步骤。

## 2026-11-09 轨迹优化提速与图标（完成）

- main；保留上一轮所有未提交成果。改动归chaomai_plane私有数值核/预测包装与缓存，图标归RobotQtViewer资源及工具栏映射；不修改IK、GA/APF、轨迹几何、厚度模型或采样密度。
- 固定XY轴向喷道提前排除整道无贡献点、复用恒定角度/历史指数与精确相邻时间冷却值；独立采样点分块调度，默认最多8线程，环境变量可限定1..16。每点36道时序和历史状态按原顺序。
- 内容寻址缓存绑定全部几何/轨迹时间/喷阀/工艺/网格/积分步长以及源码/DLL哈希，数组校验和+原子写入，损坏或参数变化自动重算。仅复用同一厚度场；新目标/容差下重新评价两网格，显式厚度对比按钮仍实际重算。
- 同机完整基线226.99s→127.92s，约1.77倍/减少43.6%；GUI首轮填充缓存后，±10%改±9%复用三厚度场9.43s。不同输入/需再拟合不能套用热缓存耗时。
- 正常网格前后厚度数组、TXT/CSV/plan逐字节一致，32.4万密集点统计一致；2766点36道全部检查点/tau/lastTime与冻结旧DLL精确一致，移动工具/历史关闭/遮挡关闭分支一致；Release/Debug相同。两配置各9项Python、工作台CTest通过，Release工作台/涂层/轨迹传递4/4通过；两配置主程序构建、实际Release UI优化/重算绘图/失效/取消通过。
- 新增青蓝轨迹/均匀膜层/勾选图标（SVG源+PNG），QRC打包，实际Release工具栏已目视检查且点击成功切换。用户运行进程未停止；占用EXE同目录before_optimization_speed_20261109备份保留，重启加载新版本。证据外层output/trajectory_optimization_speed_20261109。

## 2026-11-09 轨迹优化工作台（完成）

- main；内层仓库起始 git status 干净，保留现有工程和所有轨迹。
- 用户授权同步 XYZR 网页保形铜片均匀性算法。算法归 SMRobotSpray/SprayTrajectoryOptimization/algorithms；Qt 工作台、会话、异步任务归 PaintingAnalysis 包的独立 TrajectoryOptimizationWorkbench 目录。
- 动态工作台 ID smrobot.mode.trajectory-optimization，沿现有贡献注册机制接入，主窗口仅组合左右面板和涂层参数快照。平面专用算法只接受对应 STL 哈希及36道源序；全优化保留独立入口，未实现时禁用，禁止借用平面算法。
- 百分比定义为相对目标膜厚的最大允许偏差，另报告面积加权CV；真实时序/热历史/遮挡复核达标才接受，失败如实报告并保留候选；输出时间/喷阀CSV与TCP文本配套，不覆盖输入。
- 复用现有网页 Python 数值依赖，解释器可配置；VS构建原生CPU核并部署算法，不依赖桌面网页路径或运行时编译器。验证正式VS2019 Release/Debug、导入/对象拒绝/取消/图表及真实模型算法回归。
- 正式VS2019 Release/Debug主程序、目标及新CTest均通过，两配置正常窗口启动退出0；真实Release UI端到端优化/重算绘图/失效/取消通过。165μm±10%：CV20.82%→0.425%，最大偏差8.43%，32.4万点密集复核通过；±5%重新拟合仍有7.70%最大偏差，诚实拒绝。两配置核2766点时序结果相同，网页22032个同坐标铜片样本差<0.00005μm。原数据/工作台传递和均匀性三项回归通过。
- 交付示例在外层results/tongban_uniformity_workbench_20261109；说明docs/trajectory_optimization_workbench.md；证据外层output/trajectory_uniformity_workbench_20261109。旧用户进程保持运行，锁定EXE/两DLL同目录备份，需重启程序加载新工作台。无原逆解/GA/APF修改，未声称手动F5或物理喷涂验证。

## 2026-11-07 等截面单侧扫描替换（完成）

- 已在用户指定内层正式项目替换第三模式为 XYZR 网页新版：保留排道预算/顺序骨架，真实截面外表面有限喷幅拟合瞄准点及倾角，默认 88°，不按膜厚补喷。上下端外关枪缓入缓出连接，默认空移上限 200 mm/s，自动延伸含喷幅/加减速/阀延迟；单向时使用外侧安全回程。
- 算法所有者仍为 SectionSweepTrajPlan；新私有 SectionCoverage 与 UI/适配分离，无新依赖或 Python 运行依赖。公共导出/规划传递沿用原通道；第三模式喷射 +Z、送粉/高斯主轴 +Y、姿态参考 +X，与网页/项目膜厚模型对齐。原切片、UV、逆解及全部既有未提交工作保留。
- tongban 默认 36 道（板面20/管面16）、11169 位姿、约435.268 s。内部6700样本覆盖；独立读取真实Qt PAQ，用网页三维STL遮挡/有限喷幅复核341700样本（交界74256）全部覆盖，TCP穿模/中心射线首命中异常/关枪跨工件高度均0。仅是模型有限采样覆盖，不代表物理膜厚或整机/工具碰撞认证。
- 原 VS2019/x64/C++17 的 Release/Debug 主程序及回归目标已构建；Release最终8/8，Debug几何1/1+文档2/2+真实UI/传递5/5。Debug完整UI五次生成/发布及清除208.15 s，用例预算300 s（Release仍180 s），几何门禁不降低；阶段计时及初次180 s超时记录均保留。私有热点标量计算/连续缓冲遍历将扩展Debug几何回归62.35 s降至25.44 s，不作整机隔离性能承诺。
- PAQ/矩阵/变换导出两配置逐字节相同；PAQ SHA256 85f6878dda9104a43dab56917314b3004c85f501370432501e05062bf47e872c。构建、启动、源码/运行库清单及最终证据见外层 output/section_sweep_coverage_20261107/verification_manifest.json；轨迹交付 results/tongban_single_side_20261107。修改前文件（含未跟踪文件）在证据目录before，旧20261104结果保留。

## 2026-11-04 等截面单侧扫描（完成）

- 用户授权修改内层正式项目：曲面轨迹规划下拉框新增第三种“等截面单侧扫描”，针对 tongban.STL 带管一侧生成轨迹；算法和 UI 分目录，共用模型导入、轨迹数据及清除流程。
- 开始时 main 根仓 git status 干净，规划/工作台运动规划子仓保持原提交；原 VS 解为外层 build/RobotSimulator2026.sln，VS2019、C++17、Release/Debug。
- 所有者：SMRobotSpray/SprayFreeformTrajPlan/SectionSweepTrajPlan 提供纯几何/SI 算法；SimWorkbench/.../SectionSweepWorkbench 提供参数视图和结果适配；现有 controller 负责会话状态/通知和公共数据发布，不在 QWidget 中实现几何算法。
- 不变量：按选定侧排除背面/内壁/射线遮挡目标，固定截面沿轴扫描，回程不翻转喷枪框架，道间非喷涂转移；输入单位转换一次、输出统一毫米，切片/UV 数据与清理规则保持兼容。生成几何轨迹不冒称整机无碰撞。
- 验收：真实 tongban.STL、变换/单位/非等截面拒绝及转移标志回归；Qt 第三页切换/导入/生成/导出/清除/下游数据回归；原 VS 两配置主程序及相关目标构建。证据外层 output/section_sweep_20261104。

- 目前真实 tongban：36 道/8735 位姿，28 个遮挡候选剔除；PAQ/矩阵由 Qt 公共导出生成，Release/Debug 逐字节相同。独立读取 PAQ 检查 8734 TCP 段穿模 0、7200 条有效表面射线遮挡 0。两配置新模式实际 UI 均通过，模型+轨迹平移 10 mm 无二次变换，自动接入运动规划/膜厚；边界插值与禁喷状态已覆盖。
- 正式 VS 两配置主程序已构建并最终启动退出 0；Release 最终 10/10 通过，Debug 扩展 10/10 通过（589.63 s，其中旧切片组合回归 444.43 s）。补充外侧可见性门禁，喷距缩短为 2 mm 仍拒绝管内壁；最终 Debug 几何/真实 UI 两项重测 2/2（136.11 s）。UI 说明裁切及截面标签修正已在两配置重建并截图核对。
- 交付外层 results/tongban_single_side_20261104；运行中的用户 Release 程序未终止。原占用的 EXE/DLL 通过改名保留至证据目录 runtime_preserved 后生成新文件，曾发生运行库占用的部署失败，最终完整构建日志为 build_release_geometry_final.log / build_debug_geometry_final.log；统一终态见 verification_manifest.json。

## 2026-11-02 当前轨迹修复补充（仍需最终整条验收）

21:01 更新：新版原始 2400 点的 GA 已完成并在精确定时后独立控制点验证通过，现已进入 2399 个原始区间的 APF 连接预检。全部 86 条后续顺序补充搜索也与旧冻结对照在种子、预算、尝试数、安全候选和拒绝计数上无差异；初始所选喷涂距离、首尾构型连通记录和 Top-3 图结论逐项一致（`serial_prefix_comparison.json`、`initial_ga_graph_comparison.json`）。整条运动碰撞验收仍未完成。20:57 左右仅将自有旧版对照 PID 11444 从 Normal 改为 BelowNormal，继续保留运行，并在新版 `load_context.json` 记录；两者墙钟时间不能作为隔离测速。

20:27 更新：新版整条并行候选阶段完成 137 轮、411 个点搜索，合并 51276 个安全候选。与旧冻结对照的全部 411 个点逐项核对随机种子、5000 初始预算、8 代、尝试数、候选数量及拒绝计数，无差异；完整并行阶段核对已非部分比较（`parallel_prefix_comparison.json`）。这不是整条通过，后续连续构型链、APF 及独立复验仍在运行。旧冻结对照第三轮 APF 仍有原始区间 958 未通过，已完成其六个邻近点的第三轮反馈 GA 并重进 APF；原因须以完整诊断为准，不把反馈标记直接解释为碰撞或工艺根因。正式碰撞采样日志为 0.000250 rad；最终审计已增加该步长核对。

19:24 更新：新加速版原 VS 两配置主程序/测试构建完成，最终三项回归 Release 23.51 秒、Debug 203.19 秒均 3/3。32 项源码和 57 运行文件已冻结为 graph 清单，两配置部署 SHA 另存 `deployment_manifest_graph.json`。新前端 2 点与后端 12→40 点从零复测通过；二者三种轨迹文件分别与旧版逐字节一致，后端反馈实际复用 6/11 个原始区间几何结果。源码此后不再改变，等待旧冻结对照终态及新版整条复测。

当前正式源码在内层仓库，原 VS 解为外层 `build/RobotSimulator2026.sln`。三点并行 GA、移除降采样、受阻原始区间最多四个中间点、统一 MoveL/编码器圈数播放与导出已经实现，两配置已有构建及真实播放回归证据。

补修前冻结运行 `whole_2400_vs_release_final` 从原始 2400 点启动，已通过初始 GA，首轮 APF 失败后汇总 25 个连接并完成第一轮反馈 GA；第二轮 APF 已接通首轮困难区间，仍在后续区间处理，尚无整条成功。原始输入 SHA 不变。该冻结程序继续作为对照，不冒称当前新源码已完成整条验收。

发现整条额外耗时包括连接图对无关候选对的昂贵门禁，以及局部反馈后重复检查未改变的原始区间。新增精确 Top-M 延后边谓词验证，并在单次不可变场景的流程内，仅复用原始区间的成功几何证书；键保留完整关节角/圈数、运动规则、采样步长/预算。工艺门禁照常执行，最终独立回放不使用证书。涉及 LayeredIkGraph、CdfQueryBatch、CdfQpTrajectoryRepair、GaApfCdfPipeline 及原有回归，无新依赖。Release 首轮新回归已通过；补充微小端点变化/局部缓存保留断言后正在最后增量构建，Debug 与新版原始输入整条从零复测待完成。后续使用 graph 后缀的独立版本/运行记录，必须与旧 final 冻结记录区分。

## 2026-10-28 B 功能更新到 A（已完成）

- 按用户五项要求迁入曲面切片/UV、标定、涂层与论文算法、独立 IK、PostModel、外部规划、虚拟挡板、GPU 搜索及轨迹分段。APF/CDF 采用 B；A 的直接导出/WPR 连续性和 16 份独有碰撞工作台文件保留，7 份共有碰撞文件合并 B 的最近距离及配对改进。
- 默认 `ABB4600-Aburnner.sys.json` 实为 FANUC `m710ic_50_drake`；挂载/TCP/用户坐标系/虚拟挡板保留，无初始轨迹。资源与配置随 RuntimeConfig 增量部署，NVRTC 私有运行库由 ProjectMotionPlanning 的运行时目标部署。
- 原有 main/两个子仓的未提交修改与暂存补丁、覆盖前文件均备份于外层 `output/b_to_a_20261028`。未更改预编译 SDK/许可证、未提交 Git。领域边界检查通过，未迁移的 6 份旧 Qt/优化器文件另存备份。
- 已修复集成导出连接、Windows 测试路径、Debug 模板节数、碰撞结果接口缺口；分段 manifest 原子替换增加有限重试及错误诊断，连续 5 次分段/取消回归通过。ABB 专用测试改用独立场景。
- 独立目录 `C:/b/rs-bmerge-20261028`：Release 68/68，Debug 68/68（66 项 + 2 项延长时限独立复测），均通过。FANUC 两配置实际启动/保存/重开通过；RTX 5050 搜索/IK、GPU 膜厚、标定、真实 UV→238 点→PAQ、跨工作台轨迹传递已通过。最终证据和限制见 `docs/b_to_a_migration_20261028.md`。

## 2026-10-04 Top-1 平滑避障最终交付（以此段为准）

- 本轮已完成：ProjectMotionPlanning原始Cartesian连续IK可选种子、多尺度128→2节点平滑、实际FK边界投影、局部角度恶化保护、真实碰撞/有序100mm走廊门控、单轮QP、最终0.00025rad发布门槛。GUI新增允许等价端点构型勾选项；两端完整TCP位姿保持，中间姿态不锁。
- 最终交付外层results/11111_Top1_Smooth_100mm，源数据build/apf-smooth-top1-delivery。原Top-1的B1→B2切换改为授权的B1→B1连续实际IK，保留J6圈数。11个本轮源文件，旧调用兼容，无新依赖/SDK/项目格式修改；保留所有此前未提交成果。
- 最新独立验收使用导出TXT原始关节线性插值0.00025rad：APF162098次、最终153115次，均0碰撞/0限位；最终最大有序TCP偏移99.20085362mm，端点位置0.000694158mm、姿态0.0000302533度。最终时间、离散速度/加速度检查通过。
- 旧→新：关节长度78.183→54.994rad；TCP超过45度折角1026→65处，95%分位130.523→9.874度；最大关节折角159.713→107.002度。不是处处光滑，仍有局部折角；TCP偏移RMS58.870→66.239mm，平滑与贴近原参考存在取舍。
- 重要：build/apf-smooth-top1-run1虽然几何更平滑且0.001rad通过，但0.00025rad检出1个碰撞段，已排除，禁止重新作为无碰撞结果交付。最终安全候选两阶段在原始顺序下均通过更密验收，未通过改阈值或仅查节点制造成功。
- 最小节点间距0.253040mm，10mm安全余量仍未达到，partial/successIncludingMargin=0保留；当前仿真有限采样验收不等于严格连续碰撞证明或连续动态认证。生成1435.74秒，一轮主QP；保守执行时间5111.849秒，不宣称提速/全局或时间最优。
- 最终Release/Debug构建及各10/10相关回归通过，两配置主程序启动退出0；UTF-8/CRLF和根/两个子仓diff检查通过。日志apf-smooth-dense-gate-*及apf-smooth-{apf,final}-dense-validation.log。Release EXE：C:/b/rs105-merge/Release/bin/RobotQtViewerrx64.exe，SHA256 D0E24A2230EB341B01D2D5C0C074C10888548F930707A5AD30990F680B8D6B02。运行中的用户程序未终止；仅停止过明确属于本轮的过渡试验进程。
- 实现及结果说明docs/apf_smooth_top1.md与交付README.md；最终验收JSON/CSV/PNG/校验和在交付目录。

## 2026-10-04 APF 回折与平滑再修复（进行中）

- 用户要求实际交付接近原之字形的无碰撞平滑轨迹。基线虽通过采样碰撞检查，最大折角159.7度，尚不能满足本轮目标；不将旧产物冒充本轮修复。
- main及根/规划/Workbench子仓全部已有变更保留。算法所有者ProjectMotionPlanning；本轮先改私有PathRefinement及CDF调用，真实回归增加已有路径检查点精化入口，必要时接入合法连续IK种子，GUI只负责输入与显示。
- 计划：按原始有序参考进度进行多尺度平滑，去除受APF弧长及0.06rad盒约束保留的回折；保留100mm硬走廊、完整起终TCP位姿、多圈、实际碰撞配置、0.001rad最终独立复验及单轮QP。先检查点对比，再完整实际流程和Release/Debug验证；预计不超过10源文件，无新依赖。
- 完成验收：可导出的新轨迹、完整采样零碰撞/限位、100mm、起终位姿及明显改善的几何折角/弯曲指标。10mm余量、离散动态限制和连续执行保证分开报告。

## 2026-10-04 已找到11111的100mm可行几何路径（最新）

- 用户最新授权保持原始末端起终完整位姿、允许其他有效逆解构型。已直接从11111原始Cartesian目标求连续实际模型逆解，B1起点→B1终点、保留J6圈数；原Top-1为B1→B2。本实例已完整通过APF和单轮QP后的碰撞/走廊验收，不再是仅有失败诊断。
- 当前URDF六轴均为continuous。有限±180度多逆解搜索窗口不是该模型机械限位；读取limit标签±3不能替代continuous语义。只对模型连续轴做连续提升，有限轴保持真实范围。运行符号J1/J4/J5/J6不改。
- 交付外层results/11111_APF_100mm：initial_continuous_ik.txt、apf_collision_free.txt、final_collision_free.txt、原始Cartesian参考与实际FK比较图、质量和独立验收JSON/CSV/校验和。可导入CDF播放；复算用749点新初始解，100mm、一轮QP。没有在原Top-K按钮后添加自动换种流程，原UI选中结果语义保留。
- 真实GUI完整流程864.230秒，输出4528点；APF和最终碰撞段0。最终对导出TXT独立原始关节线性插值复验60941采样（0.001rad）、APF130568采样，全部0碰撞/0限位。最大有序TCP偏差分别99.99986064/98.10077549mm，起终最大位置0.000691112mm、姿态0.0000303233度，最终时间/速度/离散加速度通过。
- 重要限制：默认10mm安全余量没有达到（最小节点间距0.254626mm）；原repair.success=0且发布_partial几何轨迹，不能报告10mm安全达标或完整执行级认证。中间完整姿态未锁，约40.4度最大偏移；最大关节折角约159.7度，未宣称完全平滑或全局最优。仅密集采样验收，非严格连续碰撞证明。
- 本轮实际源变更仅真实回归main.cpp（候选生成/独立导出复验入口）及该回归CMake（MSVC /bigobj解决新增Eigen诊断的Debug C1128）；领域/UI前轮改动全部保留，无新公共API/依赖/SDK修改。试验性位置投影种子无效，辅助函数已移除。Release/Debug构建及各10/10相关CTest通过，两配置主程序启动退出0，Release新增/bigobj后4项实际UI回归复验通过；最终证据见docs/apf_11111_feasible_path.md。

## 2026-10-04 放开起终构型并求解当前可行路径

- 最新用户授权：保持原始11111的末端起终完整位姿，允许其他有效逆解构型。此前“不更换Top-1起终构型/等待授权”已失效；100mm有序位置走廊和真实0.001rad碰撞验收不变。
- 保留根及规划/Workbench子仓全部未提交变更。先在实际FK、实际有限关节范围下比较连续构型种子和起终逆解；领域拥有构型替换、APF和验收，GUI只传递原始Cartesian/已验证IK快照，不改符号/SDK/依赖。默认一轮QP。
- 实施范围预计不超过8个本轮源文件：私有APF连续参考、CDF候选输入及选择、Workbench接入、真实回归。先独立候选筛查避免重复15分钟固定分支失败；成功标准为正式路径非空、起终完整位姿匹配、100mm有序走廊和全程碰撞/限位复验、最终QP复验。不能将预筛或失败拒绝当成完成。

## 2026-10-04 继续求解实际 Top-1 APF（用户要求完整通过）

- 保留全部未提交成果和100mm上限，不更换初始Top-1、不减弱碰撞或TCP验收。此前仅得到失败诊断，不能算用户目标完成。
- 根因待复现：逐站贪心只在原直连失败后启动势场、不能退回先前站点提前绕行；有限关节盒和最终固定锚点也可能导致人为不可达。先增加独立实际FK/碰撞窗口复现及失败位置观测，避免每次重复整条扫描。
- ProjectMotionPlanning拥有改进后的APF前瞻/回退/逃逸及路径验收；Viewer regression仅用于实际模型证据，不将算法置入Widget。必要时增加按参考序号的势场路径变形，所有接受路径保留原始对应、100mm及实际0.001rad复验。默认一轮QP不变。
- 完成条件：当前11111对应749点Top-1完整APF无碰撞、100mm高密度TCP验收，后续QP最终路径复验和Release/Debug相关回归；不能把增大迭代次数/返回成功标志替代真实通过。若存在真实不可满足条件，用具体几何/限位证据说明，不作无依据的普适APF保证。预计不超过8个本轮源文件，无依赖/SDK修改。

- 本轮已实施：实际 FK 位置投影参考；120mm 前方距离势场（当前位置20mm内优先当前梯度）；早期关节/腕部偏移、位置零空间关节吸引；局部回退分配曲线至之前站点并逐段验收；60/120/240mm锚点扩展，最后使用实际有限关节范围；终点500次积分/关节差停滞指标、走廊投影和间距恢复。无SDK/依赖/public API修改。探索性的穿透弹性带未纳入最终实现。
- 本轮窗口基线 field11 可走至右锚点附近但腕部属另一个构型；增加提前避障后的若干独立窗口尝试仍失败，不能报告修复完成。最新全流程测试会话67345，绝对路径输出外层build/apf-anticipatory-real-results-absolute；性能日志 C:/b/rs105-merge/Release/bin/log/cdf/cdf_20261004_124511_927_38184.log。曾因开发工具传入相对导入路径停在对话框，已仅结束自有测试并用绝对路径重启。
- Release/Debug最新主程序、APF/质量/Headless/Smoke已构建，两配置主程序--smoke-exit-ms1500退出0。新增提前偏移和非线性腕部投影回归。最新全套测试日志apf-anticipatory-ctest-{release,debug}-delivery.log。完整Top-1仍待真实验收；不要将失败诊断或GUI回归退出0记为完整成功。

- 全流程已结束：906.6s，在当前1648→1657修复区间失败；初始1602碰撞段、部分修复后1140，QP=0/正式输出=0。新实现未解决用户要求，且本次失败比此前322.4s更慢，禁止称完整通过/提速。失败诊断仅用于调试。两配置最新各10/10 CTest通过，SHA256 5D28D1A8BAC524545A7105CBEC5B5D2AF2FC5D2CDF01C59F8442F65BE60BD39E。
- 已用request_user_input_async询问：固定当前Top-1起终关节角，还是保持相同TCP起终位姿、允许其他逆解构型。答复前不改变选定初始解。下一步重点是构型约束/多候选，而不是把更长APF搜索伪称保证成功。

## 2026-10-04 APF 保持之字形与 TCP 走廊（最新默认 100 mm）

- 保留上一轮未提交的阶段诊断/二阶QP/定时修改。当前APF只朝区间终点吸引、原路径吸引很弱；全局捷径/弧长重采样可跨越扫描线并改变点对应。关节直线插值的TCP本身也可能产生弯弧，需使用实际TCP核对。
- 用户先指定50mm，后明确改为100mm；最新默认100mm。ProjectMotionPlanning拥有按顺序的参考路径引导、实际FK位置走廊、局部场/步长/振荡控制和完整运动复验；Workbench仅提供参数和实际FK快照，不把算法放进UI。
- 实施：先用有序参考目标替换仅终点吸引，避免任意跨段捷径；保留对应节点/转角和多圈。实际Cartesian参考由原始关节控制点TCP位置之间的折线定义，加密节点继承原始段/比例，不从加密关节插值TCP拟合参考。所设100mm是硬上限，无法连接则明确失败，不扩大走廊或发布越界结果。
- 默认一轮QP、既有碰撞模型/0.001rad验收/符号/播放保持。后续平滑/QP候选也需保留走廊，避免APF合格后又被QP拉离参考。
- 验证：有序之字形/折返/碰撞绕行/硬上限/连续段中点超界/turn与确定性回归，真实11111 Top1的APF与最终碰撞/所设TCP偏移验收，Release/Debug构建和相关测试。预期不超过15个本轮源文件，无新依赖；若所设走廊内无法找到连接，报告失败及区间而不是承诺任意初始构型都可绕开。

- 本轮实现：按有序站点推进、实际 TCP 位置 Jacobian 引导、转角前停止前瞻、参考平面截断、偏移衰减；删除整段捷径/弧长重采样。所有 APF/QP/平滑/最终候选按原始 TCP 折线及对应编号复验所设上限，CDF 增加参数/绿色参考/失败阶段诊断标识。
- 本轮验证：Release/Debug 构建、各 10/10 相关 CTest 与主程序启动通过。真实 Top-1 关节插值本身最大位置偏差 942.902 mm；首次50mm验证的新 APF 在 1360→1403 加密节点（原始控制点约222→229）未找到50mm连接，正确拒绝、不运行QP、不发布优化结果。APF失败不证明不可行，需换起点构型或继续研究受限避障。详见 docs/cdf_apf_shape_corridor.md；不能用上一轮无走廊结果证明本轮完整成功。

- 用户改为100mm后，领域/Widget默认同步为0.10m/100mm，保留可调控件；新Release EXE哈希BDF0F08CA013554BB384619F96954965E29576F77CB1C01ECC89D3C4EDE73599。100mm实际Top1通过原失败区间，随后1660→1813未找到连接，322.4秒后QP=0/输出=0；GUI验证退出0，最新两配置各10/10与主程序启动通过。不能宣称100mm已得到完整可行轨迹。

## 2026-10-03 APF/CDF阶段可观测性与平滑修复

- main起始根/两个规划子仓干净，保留已提交的播放帧同步、全逆解/Top-K及SDK1.0.5；用户路径11111.txt → 全局Top-1 → APF/CDF出现扭曲且无法分阶段检查。
- 源码根因：QP smoothWeight实为一阶差分长度项且所有数值回退削弱/关闭它；以APF密集采样等权追踪导致折角保留；主QP验收要求最小Phi不得下降，即使已安全也拒绝平滑；输出保留重复时间戳且qd/qdd为空，没有执行速度/加速度验收。后处理仅3次小窗口拉直，改进空间有限。
- 修复所有权：ProjectMotionPlanning领域增加阶段快照/统一质量计算/离散时间参数化，修正非均匀参数二阶弯曲QP目标与满足安全阈值下的验收；默认仍一轮QP。Workbench控制器投影视图并拥有会话诊断快照；Widget/新对比窗仅显示。涉及16个源文件/配置，不新增依赖，不迁入MainWindow语义。
- CDF页增加输入/APF/最终阶段选择、逐点应用、动态播放、导出以及质量/关节/TCP/速度加速度对比；显示安全、角度单位/原符号、计算时间与执行时间、TCP相对输入偏差及局部优化边界。原初始栏独立保留，不再被结果覆盖。
- 验收：人工折角/非均匀采样/非法时间/turn/限位/速度加速度回归，真实Top-1数据一次完整优化、高密度碰撞独立复验、UI阶段切换与导出/回放、Release/Debug构建及相关回归。沿用C:/b/rs105-merge，保留用户运行进程。无碰撞不等于严格保持原TCP；明确测量偏差，不宣称非凸全局最优或分段线性轨迹具有连续物理加速度。

- 完成：真实749点Top-1实际TCP与11111.txt复验通过；4592共同节点APF→最终关节长度181.102→73.665 rad、弯曲代价1.43944→0.0858874（约94%下降），仍有最大154.779度折角。最终速度21.4342 deg/s、离散加速度119.7604 deg/s^2、位置/速度/离散加速度/运动碰撞越限均0；独立导入0.001 rad线性插值复验0碰撞段。默认仍一轮QP。
- 实际GUI完整流程退出0，APF阶段4592原始采样点全部播放，应用/导出/停止重启保留报告；完整计算644.339秒（非独占性能基准）。两次最终TXT SHA256一致：500A619461BD20FA1A9B8F17829F3CFDC4F72A60B5734D4193979637D12E08F2。
- 明确保留限制：未达到10mm安全裕量，最终节点Phi=-9.19019mm；TCP相对输入最大偏移993.516mm、姿态151.965度。保守重新定时5463.457秒，不是时间最优；离散加速度通过不代表连续物理加速度认证。详情docs/cdf_stage_quality.md，证据外层build/cdf-quality-results-final和cdf-quality-real-gui-final.log。

- 最终Release/Debug构建和各10/10相关回归、两配置主程序启动通过；修正非法时间曲线、阶段按钮状态与旧窗口关闭问题后补充UI回归通过。最新程序C:/b/rs105-merge/Release/bin/RobotQtViewerrx64.exe（SHA256 4E7DEE67D5AAD2ACA1D99FEDA9FC1F028EF873FECDA0484A22F5D77F02C40343）；源码UTF-8/CRLF和diff检查通过。

## 2026-10-02 修复播放快于画面呈现

- 保留前两轮未提交变更；当前症状为逻辑进度先于可见帧，独立16ms定时器与Qt合并重绘不构成帧同步。
- 本轮不变量：每次显示姿态必须收到QOpenGLWidget frameSwapped确认后才能推进，隐藏/暂停绘制时不积压时间，终点呈现后才完成并自动导出。由RobotViewport持有呈现票据，typed port/adapter提供窄接口，规划控制器拥有预览进度；不更改领域轨迹/符号/采样。
- 每次呈现最多推进1/60秒预览，负载下降后不追赶；原始点全部测量/碰撞检查仍保留。重点验证暂停绘制、恢复无跳跃、最后一帧完成顺序、真实4592点结果和模式切换。构建沿用C:/b/rs105-merge，Release/Debug验证；不终止用户进程。

- 验证完成：Release/Debug构建及各10/10相关回归、两配置主程序启动通过。真实4592点全部校验，444个显示姿态全部收到呈现确认，未呈现覆盖0次；5秒预览目标实测8.972秒，呈现帧间隔P95=24ms，20次模式预览清理、0重载。修复重在显示同步，过载时允许延长时长。日志见外层build/playback-present-*.log。

## 2026-10-02 继续修复 CDF 播放动作不流畅

- 用户确认卡顿指动作不流畅。已有4592点结果关节段长0.024至14.17度；上一轮仍一回调一个点，目标0.1秒实际46.451秒，GUI心跳良好不能代表动作平滑。
- 保留上一轮所有变更（未提交），本轮新增 MotionPlanningCore 预览时间轴，MotionPlanning 控制器16ms帧插值、原始点批量采样/校验、20Hz界面通知和8ms采样预算；CDF按关节弧长分配预览时间，普通轨迹保留有效源时间比例。角度不wrap，原关节折线路径/导出时间不改。
- 时间轴与采样测试覆盖点密度、turn、重复时间、单点、非法数据和稀疏点间连续运动；实际CDF回归加入SceneExplorer运行事件订阅和显示规划面板，验证采样无丢失、响应、模式切换和最终姿态。
- ProjectScene 将每段独立DebugDraw改为完整折线一次绘制，增量缓存全部TCP点，正确保留Gizmo和相机过滤。实际图像回归通过。
- 验证：Release/Debug 主程序和相关目标构建成功，各10项回归通过；实际4592点默认5秒预览在负载下7.069秒完成、309帧、95%帧间隔<=34ms，全部源点采样/碰撞校验及20次模式清理通过。极短0.1秒压力设置实际5.245秒，不宣称严格实时。最新Release EXE为C:/b/rs105-merge/Release/bin/RobotQtViewerrx64.exe。
- 构建继续使用C:/b/rs105-merge；保留用户运行进程。无新增依赖或持久化字段，新增MotionPlanningCore预览时间轴接口。

## 2026-10-02 修复升级后轨迹播放与工作台切换

- 当前 main，开始时根及 MotionPlanningWorkbench 子仓干净；沿用 C:/b/rs105-merge 构建。
- 根因：工作台统一清理预览调用 clearAttachmentBindingPreview，在没有装配预览时也重载文档；播放每点解析所有 StoredMotionPlan、逐关节重复刷新场景，并强制开启与独立校验重复的视口连续碰撞查询。
- 修复归属：typed adapter 的装配预览生命周期、ProjectScene/SimulationRuntime 的整组关节更新、MotionPlanning 播放快照。保持所有播放点/符号/喷涂/轨迹线及独立逐点碰撞校验；真实文档编辑终止失效播放。
- 验证完成：Release/Debug 主程序及回归目标构建、各9项相关回归和两配置启动均通过。2001点播放及20次 clearTaskPreview 事件链回归通过；Release 实际4592点 ABB4600 优化结果全部播放/校验，0碰撞/0无效、0重载，界面心跳最大67ms。无新增依赖、无持久化字段变化，新增批量关节应用接口。

## 2026-10-02 合并 Business Source 1.0.5

- 用户授权将新版所有新增内容整合到当前 main，保留全逆解、构型分类、Top-K/APF/CDF/QP 和 UI 卡顿修复；此次完整版本升级适用多模块范围。
- 原根 HEAD d7c1594，开始时工作树干净。已有 SDK 实际为 1.0.3，部分应用曾局部迁入 1.0.4；不能把所有版本差异当成本地定制。
- 业务源码按文件三方比较/手工合并，SDK 整体更新为 1.0.5。原 740 个业务文件和完整原 SDK 保存在外层 build/upgrade-105/backup；data、thirdparty 和本地依赖配置保留。
- 新版采用 typed viewport ports 与拆分场景系统；本地规划通过独立窄接口接入，保持领域算法归属。喷嘴标定、实际模型 FK 和运行时对象移动/复制需要重点验证。
- 使用独立 C:/b/rs105-merge 进行 CMake、Release/Debug 主程序与新旧回归验证，不覆盖原 build 中运行的程序。Release/Debug 构建与主程序启动通过，两配置各31项回归最终通过（Debug查询首轮180秒超时，独立延长预算复验195.78秒通过）。
- 不改项目持久化格式，不引入额外第三方依赖。实际749点5986逆解候选/双页Top-K及CDF传递通过，最大实际FK误差约0.001mm。完整说明见 docs/upgrade_1_0_5_report.md，文件级清单见 docs/upgrade_1_0_5_file_changes.csv。

# 当前项目快照

## 2026-09-23 Basic Planning 关节导出和轨迹点开关

- 新增“导出关节轨迹”，直接导出当前选中计划的全部关节数据；与 CDF 导出复用 QSaveFile 原子写入。格式匹配 ik_joint_angles.txt：秒、度、六位小数、制表符，导出存储的 IK 角度，不执行回放符号映射。
- 新增默认关闭的“显示轨迹点”；控制器保存会话显示状态，通过原控制点 overlay 的 showPoints 参数控制球形标记，轨迹连线与末端运行轨迹独立。
- 已验证 Debug/Release RobotQtViewer 与回归目标构建，两种配置各 2 项回归通过；2001 行导出完整、角度符号与单位正确、参考表头一致，球标开关经过实际帧缓冲图像比较；Release 主程序启动退出码 0。


## 2026-09-23 Basic Planning 逆解与实际 TCP 对齐

- 任务：修复导入末端轨迹逆解后，关节回放的喷枪顶点偏离目标；保留 Joint1/4/5/6 的既有符号映射。
- 根因：原求解器的固定理想 IRB4600 DH 与旧固定工具矩阵，不等于当前 URDF 安装位姿及已标定喷枪 TCP；原求解器仅验证自身 DH 残差。
- 所有权：ProjectScene 从当前模型、基座、工具创建独立 RobotInstance 快照；ProjectMotionPlanning 通过可选世界坐标 FK 回调求解；MotionPlanning 控制器连接模型快照并转换输入种子的符号约定。快照计算不修改视口机器人。
- 算法：实际 TCP 有限差分 Jacobian、阻尼最小二乘、步长限制和回溯；对输入矩阵的小幅非正交误差做 SO(3) 投影；非法位姿拒绝。
- 兼容：旧 DH API 在未传回调时保留；无新增项目依赖、无项目 schema 变更，旧关节数据需要重新逆解。
- 验证：11111.txt 全部 749 点成功，实际回放位置最大误差由 176.197 mm 降为 0.000994557 mm，RMS 0.000213805 mm，最大姿态误差 0.000045337 度。Debug/Release 主程序编译、IK/喷涂/导入回归各 3 项通过；Release 主程序启动退出码 0。
- 产物：上一级 build/ik-11111-round-trip.csv、ik-11111-round-trip.png、ik-11111-comparison.png；测试入口 RobotQtViewerIkPlaybackSmoke，固定六点样例位于 SprayMeasurementSmokeTest/ik_tcp_poses.txt。


## 2026-09-17 喷涂距离与角度扩展

- 当前工作区为桌面 `RS2026-BusinessSource-1.0.0/RS2026-BusinessSource-1.0.0`，分支 `main`；下方 2026-07 的路径和分支是历史记录。
- 开始时 `ProjectScene.cpp` 有用户已有修改；保留已校准的 ABB4600 枪口坐标及法向，不重做装配标定。
- 不变量：圆锥与测量共用 FK 枪口位姿；距离取沿工具 +Z 的最近正向 STL 交点；角度为法向偏角，正负按工具局部 X 轴右手规则。
- 所有权：ViewerCore 提供非 Qt 几何测量，viewport services 转发，MotionPlanning 控制器持有本次播放采样，Widget 只显示结果和曲线。
- 安全扩展点：已有 `intersectRayTriangle`、AssetManager CPU 网格、`applyJointValuesToRobotRuntime`、QSaveFile。无新第三方依赖，无项目格式变化。
- 核对风险：burnner 是静态机器人链接；不能使用简化碰撞代理代替 STL；播放采样必须在整组关节应用后；无命中使用无效标记而非 0。
- 已验证：上一级 `build` 的 Release 目标 `RobotViewerCore`、`MotionPlanningEditor`、`RobotQtViewer` 编译通过；默认工程隐藏启动退出码 0；新增 spray smoke 覆盖最近交点、角度符号、STL 绕序、FK/目标移动、无命中、播放采样、自动 TXT 导出和双图像素检查并通过。

更新时间：2026-07-20

## 当前基线

- 工作区：`D:/program/src/RS2026_CodexDev`
- 分支：`branch-codex-dev`
- 基线提交：`5f4ca0fda7fed65fc49690b6c0da1860c12fe87a`
- `thirdparty` 与 `data` 子模块处于主仓库记录的提交。
- 当前工作树包含本轮明确执行的 vcpkg 移除、路径修订和历史文档清理。

## 模块现状

- `SMRobotCore`：机器人模型、IO、运动学、运行时、轨迹、碰撞和核心 SDK。
- `SMRobotPlatform`：资产、渲染、场景、相机、项目文档、仿真运行时、传感器和平台 SDK。
- `SMRobotApps`：`RobotViewerCore`、`RobotQtViewer`、QuickStart 和教程。
- `SimWorkbench`：装配、碰撞、运行、运动规划、喷涂、分析和数字孪生工作台。

## 当前架构依据

- GUI/document-view：`docs/architecture/document_view_gui_contract.md`
- Workbench：`docs/architecture/simulation_platform_document_workbench_contract.md`
- SDK：`docs/architecture/modular_simulation_platform_sdk_contract.md`
- DLL component：`docs/architecture/sdk_dll_component_policy.md`

## 构建状态

- 已在 `build/codex_cleanup_check` 使用 CMake 3.31.3 与 Visual Studio 2019 generator 完成 configure/generate。
- configure 使用 `USER_TANGTANG_4090_Windows=ON`，未启用 example、regression 或 tests。
- 本轮尚未执行目标编译和 CTest。
- 当前 Windows 主开发配置依赖 `D:/PreBuild`，使用 `USER_TANGTANG_4090_Windows=ON`。
- 根目录忽略的 `PrebuiltPackages` 早于当前源码，不应作为当前源码的验证产物。

## 当前风险与下一步

- 下一步构建 `RobotQtViewer` 和 `RenderCoreShaderResources`。
- 测试时同时启用 `BuildTests=ON` 与 `BuildRegression=ON`。
- 不复用旧 `PrebuiltPackages` 证明当前源码可构建；SDK 应使用新的 install prefix 生成。
- 仍有效的后续计划见 `plans/README.md`，执行前必须重新核对源码。

## 2026-07-21 Coating Analysis 厚度预测框架实施快照

- 当前分支：`branch-codex-dev`；开始实施前工作树干净。
- 当前任务：执行 `plans/coating_analysis_thickness_prediction_framework_revision_plan.md`，形成模型导入、演示厚度预测、彩色 surface-scalar overlay、厚度色标与 hover 数值探测闭环。
- 领域所有权：`SMRobotSpray/SprayThicknessPrediction` 只生成厚度标量；通用色图进入 `SMRobotPlatform/VisualizationSDK`；`RobotViewerCore` 负责 scene overlay 与精确 probe；`SMRobotWorkbenchPaintingAnalysis` 负责 Qt workbench 编排。
- 当前可复用点：`SceneEntityWorkflowController`、`ViewportReloadWorkflowController`、`RobotQtViewerDocumentViewRegistry`、`RobotQtViewerSelectionModel`、`GeometryDesc::colors`、`ModelNode::setModel(...)`。
- 当前待退役路径：`ProjectRuntimeBuilder` 依据 `burner.stl` 文件名就地修改缓存 `ModelDesc` 的演示着色逻辑，以及 `RobotViewerCore` 对 `SprayThicknessPrediction` 的条件依赖。
- 构建顺序风险：根 `SeqPackages` 当前在 `SMRobotApps` 之后才加入 `SMRobotWorkbenchPaintingAnalysis`；若 `RobotQtViewer` 链接 Painting Analysis 包，需要将该 workbench 包前移到 `SMRobotApps` 之前，但不得改变 Core/Platform 包顺序。
- 预期验证：分别构建 `SprayThicknessPrediction`、`VisualizationSDK`、`RobotViewerCore`、Painting Analysis 实现 target 与 `RobotQtViewer`，运行新增 headless tests，并执行隐藏启动 GUI smoke。

## 2026-07-21 OMPL 阶段 A-E 实施快照

- 当前分支：`branch-codex-dev`；任务目标是执行 `plans/ompl_motion_planning_project_adapter_integration_plan.md` 到阶段 E，形成无 Qt 的 project/collision/OMPL/headless/GLFW 闭环。
- 当前工作树包含另一项 Coating Analysis 实施中的 `RobotViewerCore`、Qt viewport、`VisualizationSDK`、`SprayThicknessPrediction` 和 Painting Analysis 改动；本任务不修改或回退这些文件。
- 主要影响模块：`SMRobotCore/RobotCore`、`SMRobotCore/RobotIO`、`SMRobotPlatform/SimulationRuntime`、`SMRobotMotionPlanning`，以及 motion planning 自己的 regression/feature probe。
- 所有权：`RobotCore` 保存关节限制；`RobotIO` 解析 URDF limit；`SimulationRuntime` 负责批量关节状态及 attachment 更新；`ProjectMotionPlanning` 构建任务私有 runtime/collision snapshot；`MotionPlanningOmpl` 私有封装 OMPL；GLFW probe 只消费正式服务。
- 当前安全扩展点：`RobotJoint` 是普通数据结构；`URDFLoader` 的 limit 解析当前被注释；`ProjectSimulationRuntime` 已有单关节设置、统一 `update()` 和 attachment propagation；`ProjectCollisionRuntime` 已有 detector ID、update/check/result 接口。
- 当前缺口：`MotionPlanningCore` 只有线性插值且公共 request 直接服务旧调用；`SMRobotMotionPlanning` 只有一个 component；`HeadlessProjectCollisionExample` 与 `ProjectGlfwViewer` 目录均缺少 `main.cpp`。
- 目标项目：`config/projects/420-red4600-tool.sys.json`；规划机器人 `Red4600`，静态环境机器人 `ATPPZ350`，工具 `420_tool_attachment`，detector `default_collision`。
- 风险：新增 `RobotJoint` 字段会改变源码级结构布局但不改变虚函数表；必须同步所有 loader 并构建依赖 target。默认场景未必能稳定找到“直线碰撞但可绕行”的构型，若失败应保留 smoke test 并报告，不得削弱 detector。
- 验证顺序：独立 CMake configure；构建 `MotionPlanningCore`、`MotionPlanningOmpl`、`ProjectMotionPlanning`、headless regression 和 `ProjectOmplPlanningViewer`；运行无窗口固定 seed 场景；最后检查可执行依赖不含 Qt。

### 实施完成状态

- 阶段 A-E 已完成，阶段 F 未开始。
- 新增 `MotionPlanningOmpl`、`ProjectMotionPlanning`、`ProjectMotionPlanning-Headless` 和 `ProjectOmplPlanningViewer`；所有规划业务入口位于非 Qt 模块。
- 固定真实项目 fixture 已验证“起终点合法、直线插值碰撞、RRTConnect 可绕行”，并完成最终路径逐段复验、保存/重载和 runtime 回放。
- `build/codex_ompl_stage_e` Release 构建 `ProjectMotionPlanning-Headless`、`ProjectOmplPlanningViewer`、`RobotQtViewer` 通过；CTest 1/1 通过；隐藏 GLFW/OpenGL 运行通过；PE 依赖不含 Qt。
- 下一步若进入阶段 F，应直接复用 `ProjectMotionPlanningService`，Qt 层不得重新构建 OMPL state space 或直接调用 collision backend。

## 2026-09-23 APF 碰撞段预修复

- 分支 main；根仓库和两个相关子模块工作树在任务开始时干净。
- 在 ProjectMotionPlanning 领域服务替换导入轨迹的 OMPL 预修复；Qt workbench 只更新算法文案。通用 OMPL 规划入口保留。
- 不变量：原始关节符号映射、时间戳、后续 QP/CDF 流程保持；两侧安全锚点固定，替换段及完整路径验证通过后才允许优化，不发布碰撞残留路径。
- 采用实际检测器的显式距离查询生成斥力；受限步长、确定性切向脱困和有限迭代，不增加依赖。
- 验证：私有 APF 算法回归、指定 ik_joint_angles.txt 真实网格场景、Release/Debug 规划测试和 RobotQtViewer 构建。离散运动检查不等于连续碰撞证明。

### APF 任务完成状态

- 已实现 APF 安全锚点预修复、0.001 rad 全流程碰撞验收、连续关节解缠输出及真实回放复验，原 QP/CDF 目标与参数保留。
- Release/Debug 各 4 项回归通过；真实输入 749 → 8641 点，修复与导出重新导入后的线性回放均 0 碰撞段。真实文件最终回归采用 1 轮 QP；间距约 0.00675 mm，未达默认 10 mm，按 partial 如实报告。
- 当前用户运行中的 Release EXE 无法覆盖，最新可执行文件另存为同目录 `RobotQtViewer_APFrx64.exe`；Debug 正常构建。
- 细节、哈希及验证命令见 `docs/agent_change_audit.md` 本日章节和同级 build 目录的 `APF-validation-report.md`。

## 2026-09-23 QP 默认单轮调整

- 用户要求当前代码改为一轮 QP；GUI 控件初值、GUI settings、领域 options 和 headless 默认值统一为 1，保留显式轮数设置能力。
- 保留已有 APF、QP 求解器内部迭代和碰撞验收；当前已开始的旧进程任务不会动态改变参数。
- 本轮只调整默认值，不声称解决计算性能；上一轮真实数据单轮完整流程约 1192 秒。

## 2026-09-23 轨迹减点与平滑

- 保留之前未提交的 APF/单轮 QP 工作。本轮算法归属 ProjectMotionPlanning；不调整关节符号、碰撞检测器或场景几何。
- 优化节点间隔独立为 0.04 rad，运动验收仍为最多 0.001 rad；保留原始输入时间点和首尾配置。
- APF 局部段采用有界碰撞验证捷径；QP 前后采用包含接缝的时间加权弯曲代价下降平滑。后平滑不得降低已达到的最小点间距（达到目标后允许保持目标）。
- QP 连续关节统一使用解缠坐标，避免逐点折回正负 pi 引入虚假折角。
- 验证目标：几何与周期关节回归、749 点输入且匹配 GUI 默认参数的单轮全量验证及平滑度对比，Release/Debug 编译和测试。

- 完成：4529 点、0.001 rad 独立回放与再导入均无碰撞段，QP 一轮耗时 870.532 秒，点间距仍未收敛到 10 mm。Release/Debug 各 5 项回归通过。末端曲线对比与限制见同级 build/APF-smoothing-report.md。

## 2026-09-24 多逆解与调试

- 当前相关工作树干净。本轮只新增直接读取末端控制点的多逆解与 Basic Planning 调试入口，保留单逆解和符号映射。
- ProjectMotionPlanning 拥有有限范围多初值搜索、实际 FK 复验、turn 枚举、去重和单解序列组装；Workbench 拥有后台任务与主从表投影，应用仍走 document/runtime 正式入口。
- 数值搜索不保证枚举全部离散根；无机械限位的 continuous 关节采用显式可配置搜索窗口，不把窗口宣称为物理限位。
- 后台单线程独占 FK 快照，支持取消/进度；源项目、轨迹、机器人改变时丢弃过期结果。
- 验证：领域边界/多圈回归、真实 ABB/TCP 多解复验、GUI 单点/选解播放、Release/Debug 构建。

- 完成：多逆解接口、后台任务、可配置搜索窗口、候选主从表、单点应用和选解序列播放均已实现。真实 749 点得到 5986 组有效候选，搜索约 11.45 秒；Release 5 项、Debug 3 项相关回归通过。可执行文件为同级 build/Release/bin/RobotQtViewerrx64.exe。详见本日 audit 和 multi_ik_debug_usage.md。

## 2026-09-24 多解单点应用后结果消失修复

- 保留上一轮未提交的多逆解实现。根因是应用关节角的文档通知触发 ToolSetup::refresh → syncPinnedRobotMountFrames → ViewportPreviewChanged，旧处理无条件清空多解。
- MotionPlanningModuleController 按 preview payload 区分几何变换和显示/焦点状态；只有几何变化使多解失效。复用正式 preview state，不屏蔽消息、不绕过 document mutation。
- 增补跨面板嵌套通知回归，先确认旧实现失败，修复后验证连续应用、候选切换、选解播放及真正基座变换的失效行为。
- 当前用户原 EXE 在运行，Release 修复版另名为同级 build/Release/bin/RobotQtViewer_MultiIKFixrx64.exe。

## 2026-09-24 分层图 Top-M 筛选与 CDF 初始解

- 开始时根仓库及相关子仓工作树干净，基线已包含多逆解和应用后结果保留修复。
- 领域 ProjectMotionPlanning 新增分层图 API：仅相邻层全连接、无节点代价/碰撞检测，以实际未折回关节差和可配置权重精确求 Top-M；回溯存储受显式预算约束，超限报错而非静默裁边。
- Workbench 增加 M/权重、筛选/取消、结果排名与逐点明细，后台计算，源逆解失效时取消旧任务。选中结果以原 IK 符号、度数和时间戳进入现有 CDF 初始栏。
- 本轮不自动执行 APF 或 CDF，不进行碰撞后的最终 Top-K 排名。用户本轮的前 K 组输出按可配置 M 条运动学候选实现。
- 验证：小图穷举对比、turn/同价/无解/取消/预算回归、GUI 到 CDF 符号时间对照、真实 749 点、Release/Debug 构建测试。

- 完成：精确 Top-M API、后台筛选/取消、结果及完整明细、选中候选进入 CDF。Release 4 项/Debug 2 项回归通过；真实 749 点 Top-30 图计算约 0.0095 秒。当前可执行文件恢复为同级 build/Release/bin/RobotQtViewerrx64.exe。

## 2026-09-24 构型选择对比窗口

- 保留当前未提交的 Top-M 实现。新增 Basic Planning 按钮及 Qt 绘图窗口，由 controller 从完整排名结果投影一基逆解编号，不读采样表格，不改变筛选或优化算法。
- 支持任意多选、叠加/分行和控制点区间；源结果失效时关闭旧窗口。编号仅代表当前点内的候选。
- 验证完整序列投影、多选/区间、生命周期、Release/Debug 构建和 GUI 回归。

- 完成：对比窗口及全量只读投影已接入，Release 三项/Debug 一项 GUI 回归通过，749 点单点差异绘图已视觉核对，主程序启动检查退出 0。可执行文件为同级 build/Release/bin/RobotQtViewerrx64.exe。

## 2026-09-28 固定起点构型的 Top-K

- 开始时根仓及相关子仓工作树干净。保留全局 Top-M，额外按首层每个实际逆解（含 turn）独立求 Top-K，K 默认 1、可配置；不硬编码八组，不改变边代价或增加碰撞检查。
- ProjectMotionPlanning 复用精确 DP，固定首层有效前缀；Workbench/controller 持两套结果，结果栏和绘图对话框各两页，两页都可传 CDF，明确起点编号和组内排名。
- 仅新增领域查询接口，保留原 filter；Qt 内部信号携带结果类别，避免跨页取错轨迹。输入/参数失效同时清两套结果和窗口。
- 验证小图按起点穷举、K=1/多条/组合不足/单层/turn/取消/预算，GUI 双页数据和 CDF 逐点对照，Release/Debug 构建测试及真实文件统计。

- 完成：双页结果/双页绘图、每起点独立 Top-K 与 CDF 应用已实现，并显示精确全局榜内名次或 >M。Release 领域及三项 GUI、Debug 两项测试通过；749 点真实文件得到 8 组×3 条，组阶段约 0.0215 秒。原程序在运行，新版交付 build/Release/bin/RobotQtViewer_StartTopKrx64.exe。

## 2026-09-28 CDF/QP 等价提速

- 当前根仓及子仓工作树干净。保留 QP 轮数、矩阵/容差、APF、原始点、平滑参数和 0.001 rad 碰撞验收精度；不依赖修改预编译 Collision/SimulationRuntime SDK。
- 在 ProjectMotionPlanning 引入单次 repair 私有批量查询上下文：独立场景并行评估互不依赖的点/边，精确 double 键缓存重复距离和运动验证，不共享可变碰撞场景、不量化角度。每轮规划重新建立/销毁缓存。
- 保留单工作场景模式用于回归比较；默认按硬件限制最多四个。Qt/CDF 数据和优化约束不变，底层同步接口返回前等待批量工作结束。
- 验证：保留原 baseline EXE 和同输入完整输出；领域小场景单/多工作场景对照、缓存与无缓存对照、原有回归、749 点 GUI 默认参数全程基准以及独立高密度回放、Release/Debug 编译。

- 完成：Release/Debug 各 6 项通过；同一输入 861.754 → 316.912 秒，输出 4529 点 TXT SHA256 完全相同，独立 0.001 rad 复验均 0 碰撞段。原安全间距未达标状态保留。主程序已更新为同级 build/Release/bin/RobotQtViewerrx64.exe，报告见 cdf_qp_performance.md。

## 2026-09-28 Top-K 输入耗时复核

- 用户确认慢输入来自 Top-K，并非上一轮 ik_joint_angles.txt。当前保留此前提速的所有未提交修改。
- GUI 旧入口同步占用 UI 线程且未接 progress；改为 controller 私有快照后台执行和模态阶段窗口，记录 EXE、配置、输入来源、阶段时间。期间文档变化则拒绝提交过期结果。
- APF 梯度探针、碰撞区间扫描和局部 QP 查询复用领域层独立场景批量查询/精确缓存；保持 APF 搜索、有限差分、QP 参数及最终 0.001 rad 新鲜复验。
- 用现有全局 Top-M 第 1 条 749 点候选进行顺序对照；实际用户所选编号尚未明确，不能把该复测当成其具体运行。验证包括 APF 批量等价回归、查询回归、Release/Debug 主程序构建。

- 本轮完成：全局 Top-M 第 1 条实测 1012.320 → 439.964 秒；难段 1660→1813 为 726.794 → 277.199 秒。两版 4592 点导出 TXT 逐字节一致，SHA-256 为 c73a1ea0998ec31a7b4fd5ae2e5bfb579fe0bc5d1cbdc3e8cdfc811b2a4381ce；独立 0.001 rad 复验均 0 碰撞段，安全间距未达标的返回 1 状态保持。
- CMake configure、Release/Debug 主程序与相关目标构建通过；两配置各 6 项领域回归及新 GUI 阶段/线程/过期结果回归通过。阶段窗口已视觉核对，主程序 smoke 退出 0，源码 UTF-8/CRLF 与 diff 检查通过。
- 当前 GUI：同级 build/Release/bin/RobotQtViewerrx64.exe；每次运行日志位于 EXE 同目录 log/cdf，结束摘要给出路径。完整证据/口径见 docs/cdf_qp_performance.md 第二轮；未把第一轮原始文件基准推广为任意 Top-K 的耗时保证。未新增公共 API、第三方依赖或项目持久化字段。

## 2026-09-29 GPU 碰撞查询接入核对

- 当前根仓、MotionPlanning 与 Workbench 保留上轮未提交提速改动；本轮尚未修改算法、编译配置或 EXE。任务是核对并推进 GPU 碰撞/距离查询，保持现有几何与过滤语义。
- NVIDIA 驱动查询及 CUDA Driver API 的 cuInit/cuDeviceGet 成功：RTX 5050 Laptop，8151 MiB 可见显存，compute capability 12.0；驱动 591.91。nvidia-smi 显示的 CUDA 13.1 是驱动支持版本，不是已安装 Toolkit 的证明。
- PATH 未找到 nvcc，标准 NVIDIA GPU Computing Toolkit 目录与本工程内也未找到 CUDA 编译工具/内核。暂未安装任何依赖或声称已执行 GPU 碰撞内核。
- 本工程依赖 PrebuiltPackages 下 Collision/SimulationRuntime；工作区未找到 CollisionWorld.cpp 或 ICollisionBackend.h 的实现源码。CollisionBackendType 只有 Default/Fcl/Coal，CollisionWorld 的 backend_ 为私有，没有公开后端注入接口；ProjectCollisionRuntime 也不公开完整对象/有效碰撞对快照。
- 正确所有者是 Collision：需在后端层接入 GPU 批量碰撞/最小距离/最近点查询，继承 includePairs/excludePairs、ACM、geometryRole/source/group/mask 和对象标识；规划域 CdfQueryBatch 消费批量接口。不能通过显示网格或自行复制筛选规则冒充原检测器。
- 推荐先保持原网格的 GPU 批量后端与 CPU 回退/最终高密度复验；SDF 是另外一种近似路线，不在未经说明时替换。必须将距离误差、碰撞误判、最近点/梯度一致性、CPU/GPU 传输与端到端耗时分开验证，不预先承诺倍数。
- 用户已确认只有当前工程和预编译 SDK。现有接口可读部分几何缓存、显示描述及 ACM 单对查询，但不提供可替换后端或带完整过滤语义的批量场景快照；不能据此宣称可直接替换原 FCL。没有修改预编译 SDK 或在 UI 中伪装 GPU 开关。
- 完整精确后端迁移需要可扩展的 Collision SDK。当前工程内可考虑独立 GPU 距离场辅助 APF/CDF，由 CPU 保留精确运动检查及最终验收，但这是近似搜索路线，会影响梯度和结果轨迹，不能按此前“保持现有功能/查询语义”要求擅自替换。后续须明确是否接受这一范围变化；目前仅完成环境与接口核对，未安装 CUDA Toolkit、未新增 GPU 内核或更改程序。

## 2026-09-30 ABB 构型分类与图表

- 分支 main；开始时根仓和两个相关子仓干净。修改 ProjectMotionPlanning 与 MotionPlanningEditor 及已有 smoke 回归。
- 旧实现按关节数值排序，绘图只投影点内行号。新增实际模型 FK 的肩/肘/腕几何标签，固定 B1～B8；候选身份和 turn 保留，分支边界/未分类不硬塞八类。不是 ABB RAPID confdata。
- 分类归领域结果，controller 统一投影，两页结果与绘图消费同一快照。原始候选选择、播放、Top-M/固定起点 DP 与 CDF 传递不改语义。
- 验证：Release/Debug 目标、真实 11111.txt 全轨迹 FK/构型与周期不变性、GUI 两页/CDF/应用/播放及分层图回归。当前旧 Release 主程序正在运行，必要时另名交付，不终止用户进程。

- 完成：固定 B1～B8 分类、两页结果/对比图和 turn 调试已接入；真实 749 点 5986 候选分类/FK/分层图验证通过。Release/Debug 构建、各四项回归通过，界面视觉核对及新版启动通过。
- 当前新版入口为同级 build/Release/bin/RobotQtViewer_Branchrx64.exe（原 EXE 运行中，未覆盖）。使用前重新执行全逆解和分层图筛选；定义及限制见 docs/ik_configuration_branches.md。

## 2026-09-30 按起点结果表卡顿

- 用户截图明确故障在 Basic Planning 主面板结果分页，K=1；问题为长轨迹明细逐格替换时 ResizeToContents 重复测量，归 UI 临时显示层。
- 三个分层图表统一批量更新期间禁用自动列宽，结束后测量一次；保留全部原始行、固定构型标签、原始候选身份与 CDF 传递。旧版长明细替换 30 秒超时，修复版 749 行约 27–31 ms。
- 回归入口 RobotQtViewerConfigurationTabsSmoke / --configuration-tabs；使用主程序主题、8 起点 K=1，并保留现有真实 IK、播放、分层图与 CDF 传递测试。源码已有构型分类等未提交修改均保留。

- 验收完成：Release/Debug 主程序与 smoke 目标构建通过，两配置各 5/5 回归通过；新版 Release 启动检查退出 0，截图视觉核对及 UTF-8/CRLF、git diff --check 通过。运行中的原 EXE 未覆盖、未终止；交付同级 build/Release/bin/RobotQtViewer_TopKFixrx64.exe，SHA256 4B84F3C0013B718EA8C4B0902AC093E00D253C086A44ECCF429A310B728EFAB0。测试日志 topk-fix-tests-release.log / topk-fix-tests-debug.log。无新增公共 API、第三方依赖或持久化字段。


## 2026-10-05 TCP 扫描线交叉与分图对照

- 分支 main，基线 6489cc4，根仓与规划子仓初始干净；上轮安全结果 results/11111_Top1_Smooth_100mm 只读保留。
- 根因核查：关节 chord 多尺度平滑仅受逐站 100 mm 球形走廊约束，缺乏 TCP 参考形状目标；允许相邻扫描线越线。所有几何改进归 ProjectMotionPlanning，回归程序仅注入真实场景与记录证据。
- 计划先量化参考/旧结果的投影交叉，再试验实际 FK 的形状恢复与碰撞约束精化，修复后接入正式 APF/CDF；默认一轮 QP、端点完整位姿、合法 turn 和 100 mm 不变。最终原始关节线性插值 0.00025 rad 独立复验，不把节点无碰撞等同连续认证。
- 交付独立原始/旧结果/新结果图，统一坐标与指标；Release/Debug 构建、相关回归、真实 Top-1 验收。不得复用已知密采样失败的 run1 候选。

- 实施中：新增 restoreApfTcpShape/refineApfTcpShape，先有序 TCP 圆角参考与碰撞限制位移恢复，再固定该 TCP 曲线投影关节平滑；已接入 APF 快照前和最终 QP 输出前。无 GUI 或公共 API 变更。
- 检查点试验 shape-restored-run2 独立 0.00025 rad 共149563样本、0碰撞/0限位，偏移77.5512mm；TCP >45度折角65→18、最大145.61→94.33度、RMS偏移66.24→16.80mm。只是检查点证据，完整正式流程待最终验收。
- Release/Debug 各10/10初轮回归通过；最终健壮性小修后 Debug3/3通过且主程序启动退出0。完整真实运行写入外层build/apf-shape-top1-delivery及同名log，报告脚本build/report_tcp_shape_delivery.py，拟交付results/11111_Top1_Shape_100mm；结束后补最终结果、Release重编译和audit。

- 本轮最终完成：完整Top-1结果已交付results/11111_Top1_Shape_100mm，4528点/最终138362次0.00025rad独立采样0碰撞，最大偏移87.664mm。新增投影交叉55→7、>45度TCP折角65→11；原始/旧/新已分图。仍未达到10mm余量、保留局部离散折角，完整计算2025.22秒；详见本日audit与交付README。Release/Debug构建/回归/启动均通过，当前EXE为C:/b/rs105-merge/Release/bin/RobotQtViewerrx64.exe。


## 2026-10-08 动态轨迹播放卡顿复查

- 基线 main/bf1c0ea；根仓、MotionPlanning 与 Workbench 子仓初始干净。目标：定位 Motion Planning 动态播放的主视图卡顿与进度超前，保留完整轨迹与校验语义。
- 检查 RobotViewport 呈现票据、controller 采样/测量/通知，以及主程序真实渲染路径；所有者为既有领域服务、viewport 与 typed adapter/controller，遵守两份 GUI 架构契约。
- 使用现成 4528 点结果 results/11111_Top1_Shape_100mm/final_joint_trajectory.txt 复现，不重跑 APF/QP。验证真实呈现、UI 响应、完整采样、跨模式和末帧行为，构建 Release/Debug 并运行相关回归。当前未定位根因，尚未改源码。

- 后续原主窗口定位：LayoutRequest 触发全局语言服务递归重翻译，反复遍历数千行轨迹数据并执行模板正则；单个布局事件约85～99ms，多个事件累积使主视图几百毫秒才更新。原简化测试没有覆盖完整应用语言过滤器，不能代表用户窗口性能。
- 已在 Shared 语言服务加入8MiB近似字节计费的文本命中/未命中缓存、按model数据变化失效的表格翻译缓存；语言/词库变化清缓存。Workbench将播放通知与喷涂读数刷新移到上一姿态frameSwapped确认之后。原布局、轨迹数据、逐点校验与APF/QP保持。
- 原主窗口Release验收：同一4528点最终轨迹，主视口连续碰撞关闭，喷涂测量和末端线显示开启。基线120013ms超时、帧间隔P95=706ms；修复版18181ms/P95=45ms，最终交付版19637ms/P95=46ms、最大49ms；全部4528点完成、0碰撞/0无效。5秒是预览目标，实际随负载延长；不以超时基线计算完整耗时倍数，不宣称固定60FPS。
- 新增仅显式参数启用的原窗口诊断入口 --profile-playback / --profile-playback-report，走原MainWindow、导入按钮和播放按钮；输出帧呈现、UI心跳、源点总数、完整结果和截图。正常启动无新增界面。Release/Debug主程序和Localization目标已构建，两个配置相关5/5回归通过；最终源码UTF-8/CRLF和diff检查通过。交付入口C:/b/rs105-merge/Release/bin/RobotQtViewerrx64.exe。

- 最后补充验证：两配置主程序正常启动 --smoke-exit-ms 1500 均退出0（playback-main-smoke-{release,debug}.log）。Debug原主窗口全轨迹在120142ms触发诊断超时，615帧、P95=233ms、finished=false，未取得完整源点验收；见playback-main-delivery-debug.{log,json}。Debug性能仍较慢，不能把编译/常规回归通过表述为Debug完整播放通过，本轮完整播放与提速结论仅适用于Release。测试进程均已自行退出。

## 2026-10-08 CDF RAPID MOD 导出

- 基线main/1ad4f8a，根仓及Workbench子仓干净。用户要求CDF页新增附件MainModule.mod格式导出；已确认使用当前喷枪TCP并附工具定义。
- 附件格式为MODULE/CONST robtarget/PROC main/MoveL v50 z10 tool0，robconf全零、外轴9E+09。改为当前喷枪工具；位置采用当前实际世界TCP（m转mm），四元数wxyz。未知ABB confdata和负载不猜测，文件与UI标明模板占位和MoveL圆滑路径未复验。
- 所有者为ProjectMotionPlanning导出模块（模型快照/验证/序列化），Workbench只提供CDF最终计划、实际TCP FK快照、按钮和原子保存；保留既有TXT导出。验证全部点而非表格采样、符号/turn、工具相对法兰刚性、四元数精度和格式往返，Release/Debug构建与原主窗口按钮检查。

- 完成：CDF页新按钮、完整TCP MOD与工具定义已接入；Release/Debug构建和各2/2回归通过，两配置原主窗口全部4528点导出/FK核对通过。文件results/CDF_RAPID_Export/MainModule.mod，交付EXE仍为C:/b/rs105-merge/Release/bin/RobotQtViewerrx64.exe；ABB confdata和负载占位以及插补限制见docs/cdf_rapid_export.md。用户旧EXE未终止。


## 2026-10-08 tool0 导出、12 列末端轨迹导入与等价提速

- 基线 main/1ad4f8a，保留上一轮 RAPID 导出及原主窗口诊断未提交修改。用户要求按桌面 MainModule.mod 固定 tool0，保留已有目标坐标语义；12 列导入使用 mm→m、wxyz、显式秒时间和 mm/s→m/s。
- 根因：通用矩阵解析接受任意 >=4 列，每四行拼矩阵，抢先吞掉12列点表；零时间错误回退行号。修复归 ProjectMotionPlanning，Workbench仅默认值和提示，预编译SDK不修改。
- 安全余量领域/UI统一0.0005m。提速不改QP轮数、搜索顺序、随机数、采样与验收条件；优先复用查询工作线程，保留独立场景与同步批次屏障。
- 验证：附件全部行和格式兼容/无效输入、tool0格式及实际FK往返、查询及相同0.5mm参数优化对照；Release/Debug构建和原主窗口导入/导出检查。改余量前后不宣称轨迹不变，等价性只针对同参数提速。

- 本轮实现已完成并构建Release/Debug：tool0模板、234点12列导入、0.5mm默认（含APF隐藏下限移除）、查询线程复用及失败窗口距离提前拒绝。原窗口两配置导入/导出通过；600点同参数对照1199点输出逐字节一致，但64.37→63.71秒改善很小，未证明完整Top-1大幅提速。Release/Debug最终均9/9通过，所有测试已结束；详情见本日audit与cdf_import_tool0_performance.md。GPU追加核对发现底层后端可注入，上层运行时未开放，未更换GPU近似算法。

## 2026-10-08 失败复核、恢复10mm与统一密采样验收

- 最新用户要求恢复安全距离10mm。main/1ad4f8a，保留已有MOD、导入及查询优化未提交变更。
- 失败日志cdf_20261008_175327_123_30612为234点trajectory的Top-1，0.5mm、28个APF区间；0.001rad候选验收后，最终0.00025rad检出7段碰撞并拒绝输出。旧10mm同输入返回2050点但未达到所请求余量，不能声称原结果满足10mm。
- 领域ProjectMotionPlanning统一APF/QP/平滑候选与最终碰撞验收上限0.00025rad；保留最终不走缓存的验证。领域/UI默认恢复0.01m，有限差分步长等无关0.0005值不改。Workbench仅同步默认与日志。
- 原MainWindow诊断增加导入-全逆解-Top1-优化及阶段导出，使用真实234点和同项目配置验证；不使用简化测试窗口替代。Release/Debug构建与相关回归、原窗口完整运行核对输出/碰撞/余量状态。

- 用户纠正本轮复现输入为桌面11111.txt，终止本轮自行启动的234点诊断PID3088，改用11111原完整流程；失败日志仍是234点，但不以其结果冒充用户指定749点复现。

- 完成：11111原主窗口749点Top-1以10mm/一轮QP运行1998.876秒，输出4528点；最终/APF独立0.00025rad分别137279/148061样本，0碰撞/0限位，最终速度/离散加速度通过。最小最终节点间距0.723814mm，10mm未达，partial保留。Release8/8、Debug6/6；两配置构建/启动通过。外层build/Release/bin EXE已备份同步，SHA256 AF3BCDDE3A56E7229B0938AC9024DBA7DE11350AB606659CE918161B6CEF67D3；成果results/11111_Top1_10mm_20261008，详见audit。

## 2026-10-11 播放中的碰撞距离线丢失

- main/33fac4a，开始时工作树干净。用户确认丢失的是主视图最近点连线/数字。
- 播放独立快照仍逐源点做碰撞检查；主视图 ProjectScene 仅使用 SDK Continuous，SDK 另有 ManualNearest / PendingManualRefresh。先以原 MainWindow 验证启用检测后的最近点状态，再在公共场景呈现层按显式可见/距离请求调用 SDK 最近点入口。
- 不修改 SDK、APF/CDF、关节符号、turn、轨迹或播放逐点验收；不自动开启用户关闭的碰撞检测，不恢复每个源点重复主视图查询。
- 验证：原窗口现有4528点CDF产物，启用/关闭检测的基线与修复对照，距离线实际提交及数值变化、Release/Debug构建、相关回归、两入口部署核对。

- 完成：主视图按显式可见最近点请求调用SDK ManualNearest；原MainWindow 4528点验证全部476帧都有距离线，较原Continuous的0帧恢复；Release/Debug构建、各4/4相关回归通过，用户EXE同步并备份。用户2050点额外原窗口播放出现呈现等待，未冒充完整通过。
- 新增核验发现：用户更正的桌面ABB4600_urdf_apf_cdf_qp_trajectory.txt在0.00025rad通过、0.0001rad检出1178→1179段（516.366195秒）机器人—工件碰撞，独立见证姿态复现。结果见外层results/trajectory_check_20261011；仅修显示与诊断输出，未改规划/过滤或原轨迹。交付EXE SHA=B81B637944F7B5044D30D92DAFB0785EAEF51D72ED45E16DF72C72DA2DD21C44。


## 2026-10-12 轨迹变换与逐点最近距离图

- main/33fac4a；保留上轮ProjectScene、原窗口诊断、Headless及文档未提交改动。新增Trajectory Transform第三页和Basic最近距离图，不改变APF/CDF、检测过滤和播放呈现节奏。
- 领域：ProjectMotionPlanning复用导入，整体世界系左乘刚体变换（Rz Ry Rx，先旋转后平移），矩阵mm+秒导出；MotionPlanningCore增加按id删除。变换保留时间/速度并失效旧关节解，经mutateProject通知视图。
- 最近距离以最近一次播放的独立碰撞快照和逐源点runtime角度为准；播放结束后后台查询，不堵塞播放，不以渲染帧替代源点。碰撞为零几何间距、查询错误NaN、注明检测器及完整/部分记录；不当作段间连续碰撞认证。
- 验证领域旋转顺序/单位/元数据/矩阵往返/删除、真实场景距离；Release/Debug构建与原MainWindow导入变换导出删除/短轨迹播放曲线。部署前备份、核对SDK DLL，不终止用户进程。

- 完成：新增第三页和距离图/导出，修复矩阵后置时间戳错位；Release/Debug构建及各4/4回归通过，原MainWindow两格式变换和20点距离图验证通过。真实碰撞返回0mm/collision，不伪造负穿透值。详情和证据见本日audit；交付SHA=034CABF644137E43A86CA01107924AE471FBA77199CFA78333ACA194980773D9，两个Release入口已同步，旧EXE已备份。

## 2026-10-12 CDF FANUC LS 导出

- 在 main/33fac4a 上保留既有轨迹变换、距离图、场景最近点和诊断改动。新增领域 FanucTrajectoryExport 和 CDF 按钮，按桌面 JHA.LS 序列化完整最终 TCP。
- 固定 UF2/UT1、L/400mm/sec/CNT100、模板 N U T 及零 turn；不把 ABB 构型冒充 FANUC 构型，不改变 APF/QP。实际独立 FK、m→mm、RzRyRx WPR、原子保存归相应领域与适配层。
- 验证计划：Release/Debug 构建与导出回归、原 MainWindow 点击导出全部点/FK 对比、两入口部署，未进行目标控制器编译。

- 完成：CDF 新增“导出发那科机器人程序（.LS）...”按钮，全部最终关节点经独立实际 TCP FK 转为 XYZ/WPR；模板 UF2/UT1、400mm/sec、CNT100、N U T/零圈数，ASCII/CRLF/原子保存。新增领域 API，未增加依赖或修改原优化/导出语义。
- Release/Debug 主程序和新回归目标构建通过，两配置各 3/3 导出/导入回归通过。正常启动原 MainWindow 的 CDF 可见按钮导出两配置均通过：4528/4528 点，位置最大误差 8.35237e-7 m、姿态 1.81050e-5 rad（三位小数序列化）；截图与 JSON 为外层 build/fanuc-main-visible-{release,debug}.*。
- 原诊断脚本可能点击隐藏页面；本轮诊断增加真实工作台 action 和按钮可见性核验。显式 --profile-project 路径下工作台动作禁用，最终改用正常启动加载已有 ABB 项目的原窗口验证，没有改变产品工作台切换逻辑。
- 发布至 C:/b/rs105-merge/Release/bin/RobotQtViewerrx64.exe 与外层 build/Release/bin/RobotQtViewerrx64.exe，旧 EXE 保存在 build/backups/fanuc-export-20261012；两入口 SHA256=8C783D19E6630D737689F74AA1285E34D4CA774559315BF18137AEED39AAB42B。桌面 JHA.LS 原模板未修改。
- 使用限制：当前为笛卡尔目标格式导出，FANUC CONFIG/turn 沿用模板而非机器人逆解；UF2/UT1 需匹配实际场景，控制器 L/CNT 路径与原 CDF 关节插值不同。未宣称 FANUC 编译或实机无碰撞已验证，详见 docs/cdf_fanuc_export.md。


## 2026-10-12 Project Assembly / Move Base 无响应修复

- 根因：装配工作台的 panel resolver 随选择在 statusPanel/taskWidget 间切换；初始化只注册 statusPanel，后来 setCurrentWidget(taskWidget) 报 not contained in stack。未纳入布局的子控件仍可能 isVisible=true，不能据此判定可操作。此外 MoveRobotBase/MoveSceneObject 未进入显式打开/置前任务 dock 的菜单分支。
- MainWindow::updateTaskPanel 在选择前按需注册 resolver 返回的新页面；Move Base/Move Object 复用已有任务面板显示入口。SceneExplorerWorkbenchLifecycle 创建备用任务页后先隐藏，避免未注册时覆盖状态页。变换草稿、Apply 的 SceneEntityWorkflow、文档 dirty、预览和 Cancel 机制不变；无依赖或领域 API 改动。
- 新增显式 --profile-move-base <report.json> 原 MainWindow 诊断（沿用 PlaybackWindowProfile 文件），直接触发真实树右键菜单，不使用简化窗口。断言必须是 QStackedWidget 已注册且当前页面，并检查几何尺寸和可见性；覆盖未选中、右键、隐藏 dock 恢复、100mm 预览/取消/Apply/恢复、Motion Planning 往返、burnner 和 ABB 切换。测试不保存项目文件。
- Release/Debug 主程序构建通过；两配置原窗口各 17/17 检查通过，截图确认编辑器完整布局，日志无 not contained in stack。两配置架构边界、场景树投影、工作台生命周期、文档事务、插件回归各 5/5 通过。
- 证据：外层 build/move-base-{baseline,release,debug}.json、.json.png、.log、.err.log；复现脚本 build/test_move_base.ps1；构建及 ctest 日志在 C:/b/rs105-merge/move-base-*.log。
- 已同步 C:/b/rs105-merge/Release/bin/RobotQtViewerrx64.exe 与外层 build/Release/bin/RobotQtViewerrx64.exe；SHA256=8FA8DA16A2981930C8278062263D20C1E2983549A5F3DB78041935A38BD5C9B3。旧 EXE 保存在外层 build/backups/move-base-before-20261012，未终止用户进程。原有 FANUC/CDF/轨迹等未提交修改均保留。


## 2026-10-12 外部 Freeform APF/QP 脚本（已完成）

- 用户要求在项目外创建脚本，输入 freeform_trajectory_paq.txt 与毫米制 A.STL，复用当前 ABB4600/实际喷枪 TCP、全逆解、Top-1、APF/一轮QP，输出原主窗口动画、距离图、FANUC和关节TXT。最新姿态要求是工具局部 Z 轴正/负90度择可行方向，撤销此前Rx/Ry取反。
- 独立目录 C:/Users/14390/Desktop/Freeform_APF_QP，未修改本轮主项目业务源代码。通过CMAKE_PROJECT_INCLUDE外部钩子添加FreeformPlanner目标，Release/Debug构建通过，不部署或替换SDK DLL。原主程序只通过独立SMROBOT_CONFIG_ROOT载入场景。
- 确认 −90° 的2400/2400点均有8个有效解（19200），+90°为0/2400；全局Top-30及Top-1已生成。实际FK复验Top-1最大位置9.9278e-7m、角度7.4012e-7rad，Release/Debug一致。数值多起点沿用GUI搜索范围，不宣称数学穷尽。
- 工件0.001缩放；刚体对齐约平移(1.2,.6,.6)m、RPY(-90,0,-90)度。2000个表面点间距0.9855至1.0023mm；400个引入/引出点约100mm，全部保留。
- 完成13770点、868个APF区间、一轮QP。原0.00025rad验收遗漏7个加密碰撞样本；外部DenseRepair利用URDF运动位移界和实际距离查询，找到13个需要补修的区间，全部以幅度0.0001rad的正弦平方扰动修复（91个邻近点），原业务源码未修改。最终整段自适应验收通过，0.0001rad密采样2556864状态、0碰撞，项目限位/速度/离散加速度违规均0。
- 用户确认无碰撞即可，10mm为可选软目标。节点最小间距0.596690mm；整段几何位移界保守下界0.0100098mm。起终完整TCP位置/角度误差1.57e-9m/1.01e-9rad。中间位姿未锁定，最大位置偏移99.3348mm、法向偏差68.3798度，不能称为严格保法向/喷距的工艺轨迹。验收范围是ABB4600含喷枪对A.STL及关节直线插值，不含FANUC控制器L/CNT插补。
- 最终TXT/LS/距离图/分阶段对比/原MainWindow动画均在外部output/final。LS全部13770点回读FK通过；原窗口播放13563ms，13770/13770点完整、碰撞/无效0，P95帧间隔49ms，录像截图核对通过。最新Release/Debug入口构建及Top-1实际FK一致通过；完成缓存复用测试，默认run.cmd不重复优化。CMAKE_PROJECT_INCLUDE已清除，原主GUI哈希保持8FA8DA16…C9B3，保留此前所有未提交修改。
- GUI兼容副本仅将工件/检测器id映射为默认burnner/cdf_abb4600_burnner_detector，源仍为A.STL，几何/变换/过滤保持不变；已在原MainWindow启动检查2机器人/1检测器和工件显示。

## 2026-10-13 Freeform 内表面喷射方向修正（进行中）

- 用户指出上一版喷枪从外侧喷射。实际drawSprayRange/sprayMeasurement使用TCP +Z，而输入+Z与A.STL内侧面法向一致、背离最近表面；此前绕Z的切向修正未翻转Z。保留已校准工件刚体位置，改用R_original*Rz(±90)*Rx(180)，24点诊断+90全部可解、−90无法完整覆盖。
- 所有者ProjectMotionPlanning增加可选TCP工艺可行性回调，空回调保留当前UI行为；APF、平滑、QP的统一有序路径验收执行回调。外部脚本加入实际网格内侧/喷射朝向条件，并在密采样及最终验收重查。主场景/动画仍用原MainWindow。
- 先保留上一版完整输出及输入快照，重跑全逆解/Top1/APF/一轮QP；无碰撞是硬条件，10mm可选。最终还需确认扫描区喷枪位于内侧且+Z朝向内表面，输出TXT/LS/距离图及原窗口动画。本轮尚未取得新结果。


## 2026-10-13 轨迹点姿态预览（进行中）

- 用户优先要求 Basic Planning 新增“显示轨迹点姿态”。沿用会话控制器和 typed viewport port：widget发意图、controller保存会话开关、ProjectScene接收完整位姿、私有overlay pass批量绘制RGB局部XYZ细线。默认关闭，独立于球状点显示；轴长按范围限定15至40mm。
- 不改原轨迹/逆解/优化，不持久化临时预览；追加showOrientations默认false兼容现有调用。基于SDK RenderCore Geometry(GL_LINES)缓存一次上传/一次draw，避免数千debug.drawLine的分配和draw开销。
- 外部Freeform规划按用户要求保留机器人基座，暂不继续失败规划；最新同名轨迹为世界坐标矩阵格式，需要另行输出不可达点报告。本轮先完成主项目姿态显示。
- 验证：Release/Debug主程序构建，原MainWindow导入矩阵和四元数轨迹、显示/隐藏/球点独立性及大量点预览。旧EXE/SDK已备份于外层build/backups/trajectory-orientations-20261013。


- 本轮姿态显示已完成：Basic Planning 的“显示轨迹点姿态”默认关闭，RGB对应完整位姿的局部XYZ；15~40mm自适应轴长，1像素细线，独立于球状点开关。开关仅更新覆盖层，不重建轨迹表；轨迹替换/变换/删除走现有refresh通知，ProjectScene统一管理预览并缓存单个GL_LINES Geometry。私有pass未加入安装头文件，SDK/DLL未变；应用层typed viewport port追加默认false参数，旧源码调用保持默认行为。
- Release/Debug主程序构建通过，Release兼容回归RobotQtViewerConfigurationTabsSmoke 1/1通过；原MainWindow实测最新矩阵7056点（两配置）及12列四元数7056点（Release），三项均RGB显示通过、关球点姿态独立显示通过、取消后framebuffer逐像素恢复通过。测试禁用诊断窗口鼠标输入避免用户操作干扰，不使用简化窗口。证据在外层build/orientations-{matrix-release,quaternion-release,matrix-debug}.json及截图/日志。
- 编译部署覆盖过的Release lib_coacd.dll/tbb12.dll已从本轮备份恢复，Debug未发现部署差异。CMAKE_PROJECT_INCLUDE外部钩子已清除。用户正在运行外层build/Release/bin/RobotQtViewerrx64.exe（旧版），保留不终止/覆盖；新版在C:/b/rs105-merge/Release/bin/RobotQtViewerrx64.exe及外层build/Release/bin/RobotQtViewer_TrajectoryAxesrx64.exe，SHA256=3898485754431EF1380822AC0F23F01D57CD1E24D0D81F20F9DDA03CCA701465。交付清单为外层build/trajectory-orientations-delivery.json。


## 2026-10-13 轨迹点局部轴姿态旋转（已完成）

- 在现有未提交姿态轴预览改动上继续，保留原世界系整体变换。在Trajectory Transform的“变换轨迹”对话框增加模式选择及局部XYZ轴、角度字段。位置保持不变，使用R_i右乘所选轴旋转；时间/工艺属性不变，旧IK及图结果按原领域规则失效。
- 所有者为ProjectMotionPlanning/TrajectoryControlPointEditing，新增typed轴枚举及旋转API；Widget只收集草稿，controller通过commitMotionPlanUpdate提交并通知原轨迹视图/姿态覆盖层。无SDK、依赖或项目格式变更。
- 验证领域局部/世界旋转区别、局部轴不变、元数据和错误原子性；Release/Debug构建及原MainWindow导入-局部旋转-导出回读（XYZ、正负角及累计旋转），保留旧整体变换回归。备份在外层build/backups/trajectory-local-rotation-20261013。

- 本轮局部轴旋转已完成：Trajectory Transform → 变换轨迹 → 只旋转姿态（各点局部坐标），可选红/绿/蓝对应的X/Y/Z及正负角度。使用R_i * R_axis(theta)，各点位置保持原值；时间及已存速度元数据不变，成功后清除旧关节逆解、全逆解/分层图及关联CDF初始解。原世界坐标整体变换接口和默认模式保持。
- Release/Debug 主程序和领域回归构建通过，两配置各通过ProcessPoseImport、Architecture Boundary、ConfigurationTabs三项检查。领域覆盖三个不同姿态的XYZ±90/450度、反向恢复、轴/位置/元数据不变及错误原子性。原MainWindow实测7056点矩阵Z+90（Release/Debug），四元数样例X+90、Y−90及旧整体世界变换（Release），五项导入-真实弹窗-变换-导出回读-删除检查全部通过；位置最大回读误差4.62e-16m、姿态矩阵误差2.73e-15、时间误差0。截图核对真实轴下拉/角度/帮助文字和更新后的RGB姿态。
- 初次诊断删除断言错误地要求项目所有轨迹清空，现改为仅断言所选导入轨迹被删除（私有测试项目已有其他轨迹）；第一次重跑被文件覆盖确认阻塞，仅关闭本轮带profile参数的测试进程，后续使用独立输出名通过。没有修改生产删除行为或关闭用户程序。
- 原SDK DLL部署覆盖已恢复本轮初始备份，Release/Debug全部DLL哈希与初始相同；外层Release已备份两项不一致依赖并同步已验证的Release运行库。C++七文件CRLF及主仓/两个子仓diff --check通过。原有未提交姿态显示与其他业务改动保留。
- 新版入口：C:/b/rs105-merge/Release/bin/RobotQtViewerrx64.exe及外层build/Release/bin/RobotQtViewerrx64.exe、RobotQtViewer_LocalRotationrx64.exe；SHA256=AA1E0C97D78C470FE8D476FFB112C81F7B0DBAE0173FD1EB8ACF8AF07B2C2143。外层旧主EXE已备份，本轮交付清单build/trajectory-local-rotation-delivery.json；证据为build/local-rotation-{z-release-verified,x-release,y-release,world-release,z-debug}.json及截图/日志。未改用户桌面轨迹输入。

## 2026-10-13 STL 导入单位选择（已完成）

- 用户要求选完STL文件后选择米/毫米。UI对话框属于ProjectAssemblyDialogService，MainWindow只编排选择；SceneEntityWorkflowController在同一项目mutation内设置SceneObjectDesc.visualScale/collisionScale为1或0.001，SDK和项目格式不变。取消不修改项目；非STL保持原行为，旧接口调用默认米。
- 修改前备份于外层build/backups/stl-import-units-20261013，保留现有姿态/轨迹变换等未提交修改。验证米/毫米、保存回读、取消和失败回滚、原MainWindow实际导入；Release/Debug编译及相关回归，恢复部署覆盖的原SDK DLL。

- STL单位功能已完成：Import Object选完.stl/.STL文件后弹出“选择STL模型单位”，可选米(m)或毫米(mm)，默认米。毫米统一按0.001换算，取消不新增对象。非STL仍直接导入；旧workflow调用保留默认米，应用静态库增加typed SceneObjectImportUnit参数，未修改预编译SDK、依赖或项目格式。
- 单位转换由SceneEntityWorkflowController同一原子项目mutation写入已有SceneObjectDesc.visualScale/collisionScale，显示与碰撞采用同一比例；之后沿用viewport reload、失败snapshot restore、dirty和视图通知。没有改写STL顶点源文件。
- Release/Debug主程序及RobotQtViewer-RibbonPcdSmoke构建通过，两配置各通过Architecture Boundary和导入回归（米/毫米双scale、项目保存读取、恢复导入快照、非法单位不修改项目、默认调用）。原MainWindow两配置均完整验证真实Import Object文件选择→取消/米/毫米对话框→视口重载→Save Project As并用SDK回读：两个单位scale正确、取消不增加对象、只新增2对象全部通过；截图核对两项选择和解释文字。使用私有配置副本保留完整ABB/A.STL场景，只移除无关轨迹表，未使用简化窗口或改用户项目。
- 证据：外层build/stl-units-{release,debug}.json、.unit0.png/.unit1.png、.png、.{before,cancelled,after}.sys.json、构建/运行日志。九个源码文件CRLF及git diff --check通过；构建部署覆盖的SDK DLL已恢复，Release/Debug全部DLL与本轮初始备份哈希一致。外层Release两项不一致依赖（lib_coacd.dll/tbb12.dll）先备份再同步已验证C:/b运行库；旧程序备份于build/backups/stl-import-units-20261013，未终止用户运行程序。
- 更新C:/b/rs105-merge/Release/bin/RobotQtViewerrx64.exe及外层build/Release/bin/RobotQtViewerrx64.exe、RobotQtViewer_StlUnitsrx64.exe；SHA256=D1D96AF925A9A4D9F8CEF6DD9A299DA9B6F5D917FC2A6A2C51499A7BBA66587E。保留此前姿态轴/局部姿态变换等所有未提交改动；交付清单build/stl-import-units-delivery.json。


## 2026-10-14 内表面喷涂姿态引导接入 CDF 按钮（已完成）

- 当前 main；保留根 PlaybackWindowProfile、规划子仓姿态变换和 workbench 未提交修改。用户要求把 ryh 外部全 Top-1 后的姿态引导、安全节点选择、APF/一轮QP、局部定时及完整复验接入同一优化按钮。
- 所有者 ProjectMotionPlanning：纯 C++ 共享规划服务，不引入 Python/Qt 领域依赖；GUI 仅发起请求、呈现阶段，外部入口调用相同服务。不加载旧最终轨迹冒充重算。
- 以校准 profile 描述工件世界网格、长轴/中心、工具几何和运动上界；使用当前实际 FK、完整检测器。profile 与场景模型/基座/工件姿态不一致时拒绝执行，普通无 profile 场景沿用原算法。
- 保留原 Cartesian 输入和起终完整位姿；姿态/喷距调整为显式勾选模式，100mm 为原参考硬走廊，碰撞和喷射方向为硬验收。10mm 仍是普通模式默认；本次 profile 明示无碰撞/0.1mm软余量，不以达到10mm标成功。
- 验证：Release/Debug 编译与算法回归；原 MainWindow 真实按钮进行 ryh Top-1 全流程，比较共享脚本路径、引导及最终密验收；部署前后核对 DLL。预计不超过20个源文件，无新依赖或SDK变更。

- 已完成纯C++共享服务、GUI勾选/阶段/报告、外部guided入口及严格缓存。原MainWindow真实ryh全IK/Top1/按钮完整通过，7362点、2088538密状态碰撞/方向违规0、最大原TCP偏移91.255939mm；最新引擎独立复验和原窗口最终播放通过。两配置各5项回归，42个DLL/配置恢复初始SHA，CMake临时注入清除。
- 交付EXE SHA256 D3DAECAF073938C9F1EC663476882E033D65527BE48A89B61812A2450345CF71，C:/b原Release及外层build/Release/bin均同步。外部output/final为共享流程结果，旧数据完整备份；completed.json透明区分早期共享服务计算和最新binary独立验证，不冒充最新QP重算。详见本日audit、docs/cdf_inner_surface_guidance.md及build/spray-guided-button-delivery.json。

## 2026-10-14 Trajectory Transform 机器人程序导出（已完成）

- 用户要求脚本原窗口的Trajectory Transform支持当前导入/变换的new.txt位姿直接导出ABB MOD/FANUC LS，沿用CDF模板。所有者ProjectMotionPlanning新增显式Cartesian导出接口，复用格式化代码；GUI只选择计划和原子保存，不依赖全IK/QP或FK，不修改场景/原轨迹。
- 保留所有前轮未提交改动；预计11个源码文件，无新依赖/SDK变更。验证原CDF导出回归及Cartesian原/变换/奇异姿态/非法输入；Release/Debug构建和原MainWindow真实导入/变换/导出/回读。用户原主程序仍在运行，保留并采用独立输出目录编译，再提供新入口给脚本。

- 已新增“导出 ABB 程序（.mod）...”和“导出发那科程序（.LS）...”两个按钮，直接导出当前Cartesian目标，不依赖全IK/CDF结果。旧CDF导出与新接口共用模板、单位与姿态转换；原窗口验证new.txt 7362点原/局部旋转/世界变换、Debug全点及四元数样例，全回读通过且不改变源计划。两配置各4项回归、11源码ASCII/CRLF/三仓diff检查通过。
- run_ryh.cmd已指向隔离部署的最新版原MainWindow；原结果经最新Native 2088538状态复验、缓存回放通过，保留计算来源，未重算QP。正常Cb/外层Release入口及TransformExport别名也同步，SHA256=F25787AC9F4406CCCFEDBF1308F86F89E3FDEE531C1712612858DF3BCB99E211。原用户窗口保留至其自行退出，SDK每配置42个DLL与初始一致，CMake注入已清除。交付build/transform-program-export-delivery.json及外部README。

## 2026-10-15 ryh 位置贴合、关节平滑与安全减点（已完成）

- 保留三仓全部现有未提交修改；仅改共享 ProjectMotionPlanning 喷涂引导/验收与外部脚本入口，不改 SDK 或导出模板。原 ryh 2600 点，旧结果7362点、最大TCP偏移91.256mm。
- 首先统计原结果；优先原位置调姿候选，增加位置偏差/关节切换代价及连续平滑，然后自适应误差约束减点，所有新关节连接重新碰撞/工艺/原位置走廊验收。输出点数变化必须保留有序原站点对应，不能索引错配。
- 构建Release/Debug与领域回归；用原ryh/Top1在独立输出重算并密验收、对比旧/新位置偏差和光滑度、LS相邻位置间距；原MainWindow复核，不使用简化窗口，不关闭用户进程。现有输出先保留，新结果完整验收后才发布。无新依赖，预计低于15个源码/脚本文件。


- 已实现位置优先调姿、实际FK局部IK/合法turn、二阶束搜索、5/10/20/30mm局部APF走廊、安全误差约束减点与2mm近点合并、全区间喷射方向补修和FANUC等价WPR连续展开。共享服务/脚本均已更新，原全逆解Top-M规则保持。
- 新final3165点（旧7362），原站点实际FK RMS22.0mm（旧70.3mm），最大偏移80.132mm；LS最小点距2.045866mm，无小于2mm点对。同进度整体平滑指标改善3.45%，不声称每关节都改善。
- 1891158密状态碰撞/方向/限位/离散动态违规0，运动界正分离下界0.01000017mm；61度入射门限未放宽。原MainWindow3165点完整播放和录像通过；Release/Debug构建、各8项回归及最新各2项复验通过。SDK42 DLL/配置与初始一致，CMake临时hook清除。
- 实算使用本轮新引导/APF-QP中间检查点，最新共享服务完成减点/补修与完整复验，来源透明，不拿旧final作为新几何。默认run_ryh.cmd已验收缓存，--force才重算；原用户入口不覆盖，新ryh-quality-bin独立部署。详见cdf_inner_surface_guidance.md与外层build/ryh-quality-delivery.json。FANUC控制器编译/L-CNT插补未验。


## 2026-10-16 ryh 往返扫掠段两端覆盖保留（进行中）

- 用户要求保留原轨迹每段外伸覆盖并保证无碰撞。现有2600站点仍在，但表面投影及100mm有序走廊允许纵向缩短，仅整轨迹两端锁定。所有者为共享ProjectMotionPlanning/SprayGuidedRepair。
- 保持原Cartesian/Top-1、机器人/工件/TCP与全部碰撞过滤不变；增加沿工件长轴的覆盖约束，候选生成、APF/QP、减点与独立验收共同执行。姿态仍可调整。
- 修改共享服务私有头/源、回归与外部入口；无公开API/依赖/SDK变更。新结果独立计算验收后替换，旧结果及旧运行目录保留。验证Release/Debug构建、回归、原ryh实际完整碰撞与覆盖误差。

- 补充：严格覆盖带的APF更新需主动投影，单纯bool拒绝容易局部停滞。ProjectCdfQpRepairOptions新增可选tcpStateProjection源接口（默认空），由私有ApfGuidance传递到提议更新与平滑；共享服务用实际FK的轴向Jacobian最小关节修正，保持关节限位，随后仍执行原碰撞/整段工艺检查。无预编译SDK/DLL接口修改。涉及私有APF/CDF/密补修与定向回归，预计12个代码/脚本文件以内。

- 用户进一步允许大幅调姿、优先原TCP位置。固定位置探查确认原先主要遗漏绕工件长轴旋转喷射方向（保持长枪插入轴）的候选；9个困难站点均可原位调姿避碰，保留61度内表面入射规则。共享trackingDesign增加该姿态自由度，在放宽位置前搜索±15至±90度；后续仍验整段碰撞与轴向覆盖，不把安全节点当作完整安全路径。

- 诊断azimuth_v4：引导节点RMS位置偏差2.065mm，仅5点超过1mm；但506–509与2092–2095站点出现约85–119度姿态交接，12轮之前8轮惰性检验仍有4条未连通，未作为成功轨迹发布。进一步在断开连接邻域扩充方位角/小横移/俯仰组合，并对不同探查曲线的合法等价turn按各层参考对齐；azimuth_v5正在从原ryh/原全局Top1完整计算。旧output/final尚未替换。


## 2026-10-16 完整覆盖结果（已完成）

使用未改动的原桌面ryh.txt、固定ABB4600/长喷枪/A.STL、原全局Top-1，本轮最新Native从调姿引导、APF到一轮QP及最终验收完整重算成功，没有复用旧final或旧APF/QP几何。原主窗口完整播放3432/3432点，碰撞/无效状态0、距离覆盖层302/302帧有效；默认脚本缓存核验通过。原GUI优化按钮链接同一共享服务，但本轮未再次执行其长时间完整重算。

| 指标 | 之前3165点结果 | 本轮3432点结果 |
|---|---:|---:|
| 全部2600原站点实际FK位置RMS偏差 | 21.981497mm | 4.950296mm |
| 原始往返端部最大轴向回缩 | 63.230158mm | 1.429140mm |
| 全部原站点最大有序轴向误差 | 63.230158mm | 1.908945mm |
| 全程最大TCP位置偏移 | 80.132mm | 55.512121mm |

实际调姿引导2594/2600点位置误差小于1mm，但不能把该引导指标当成最终轨迹误差。最终仍有少数较大的横向避让，不能声称每个点位置保持不变。原2600站点全部参与实际关节插值FK检查，轴向覆盖缺省2mm；100个远端/99个近端折返点以及整条起终源范围均核对，不再用站点数或整轨迹端点保持代替覆盖验证。

最终从8172计算节点安全减到3432执行节点，独立0.0001rad检查2268062个状态，碰撞/内表面喷射方向/限位/离散速度与加速度违规0。运动界保守连续分离下界0.010043mm，节点最小距离0.113540mm；不是10mm安全距离。61度内表面入射门限保持，实测最大60.993906度。完整起终位姿误差约9.29e-12m/1.52e-11rad，重定时总长824.705s。

为覆盖端部，大幅调姿增加了部分关节运动。相同40000源进度网格的关节二阶差分RMS由0.019393度增至0.022032度，不能声称本轮比旧结果整体更平滑。相对本轮APF种子，碰撞约束平滑降低了关节长度和弯曲代价；QP仅运行一轮，任何未通过碰撞/工艺检查的步长均不采用。模板LS最小相邻点距1.966112mm，有1对低于工程合并目标2mm；2mm不是用户提供的控制器硬门限，安全/覆盖/姿态约束优先，不能声称所有点间距都超过2mm。

新结果已发布到Freeform_APF_QP/runs/ryh_20261014/output/final，旧3165点final完整归档。run_ryh.cmd默认核验并打开新结果，--force按同一共享方法重算，仍耗时较长。入口为C:/b/rs105-merge/Release/ryh-coverage-projection-bin/RobotQtViewerrx64.exe；没有替换用户其他运行窗口。最终关节TXT、FANUC LS、原11111格式TCP矩阵、最小距离图、原/旧/新独立覆盖图、端部对比和原窗口动画均已生成。

Release/Debug主程序和Native构建通过，各4项APF/SprayGuidance/TrajectoryQuality/LayeredIkGraph回归通过；SDK每配置42个DLL保持初始哈希、临时CMake注入清除，无新依赖。当前项目静态源码接口增加可选tcpStateProjection，普通无回调调用保持原逻辑；未改预编译SDK。三仓其他未提交修改保留。

验收范围仍为当前ABB4600含长喷枪对固定A.STL的关节直线插值、刚体网格和数值保护量。FANUC LS仅作格式/位姿回读，ROBOGUIDE控制器的构型、工具/工件标定及L/CNT插补碰撞未验证，不可把此证书用于另一机器人工作站。详见外层build/ryh-coverage-delivery.json及最终目录内验证文件。

## 2026-10-16 ryh1 新轨迹兼容与原主窗口完整流程（进行中）

用户要求使用桌面ryh1.txt，实际通过run_ryh场景、Basic Planning原始导入、全逆解、全局Top-1和CDF按钮得到无碰撞路径。保留此前所有未提交代码、旧ryh及已验证final；本轮优先改外部输入/任务编排，不先改共享规划算法。

新文件为2400个刚体矩阵，位置mm、时间严格递增，范围X=1100.171至2145.508mm，含比旧轨迹更长的外伸段；原位置/姿态均不改。独立Native全IK2400/2400，每层8解、共19200，实际FK位置/姿态误差均小于1e-6，原全连接分层图全局Top-1 cost=712.190545575791。

外部新增trajectory_job.py，按源内容SHA建立隔离runs/ryh1_95c130c7dd8d快照，复用已标定相同几何/位姿/过滤，scene仅重定位输入路径。run_ryh.py支持--trajectory和--scene-only，覆盖验收不再写死2600点；无Top-1时自动全IK/分层图，只有完整验收成功才切换默认活动任务。旧缓存仅允许已知旧launcher哈希的兼容迁移，要求引擎/模型/输入/规划库/Top-1及全部输出哈希相同，不冒充重新规划。

原MainWindow PID42844已从原ryh1.txt执行真实导入、全IK和全局Top-1选择（代价一致），目前正在原CDF按钮的姿态引导/后续APF一轮QP。用户原窗口PID18144保持运行。新结果尚未验收，不能称已无碰撞；未重算旧ryh或修改SDK。后续对实际GUI导出结果独立密碰撞、原2400站点覆盖/动态复验和原主窗口播放，通过后再发布与记录。


### ryh1 首轮真实 GUI 失败及有界 APF 扩展（进行中）

原 MainWindow 全流程失败，2811.2s，QP未启动；2400原站点全部恢复于11084点加密参考。Top-1原节点951处碰撞；调姿引导最大位移19.696mm，但143处SE(3)连接尚未连通。APF在加密47至50区间、5/10/20/30mm均失败，失败导出仅作诊断。

共享SprayGuidedRepair原局部走廊写死上限30mm，未使用原100mm总预算的剩余空间。保持窄范围优先，追加50/75mm及剩余预算尝试，局部走廊+最大引导偏移不超过原100mm；不放宽碰撞、61度方向、2mm轴向覆盖或最终验收。仅改共享源，无API/依赖/SDK变化。隔离ryh1-bounded-apf-bin构建Release/Debug，保留PID18144和旧已验证结果。尚未证明新轨迹可行。

进一步定位：原加密参考前170个节点无几何碰撞，但48/49/55/157喷射方向不通过。独立密过程检查首失败source_time=2.353410869s，方向余弦0.939592685小于cos(20度)，不是无法求IK或必须改变末端位置。工件端沿使原横向射线错过有限内表面，APF只有几何距离力及工艺bool拒绝，不能可靠自行生成前后倾姿态。

在后Top-1姿态引导的首次断开连接扩充中，先增加保持位置的±20/30/45/60度轴向倾角与7种方位角组合；第二轮仍断开才扩充原位置/小倾角候选。原全逆解和Top-M分层图不变。新增有限端沿回归确认同TCP位置下倾斜恢复内表面命中、20/61度门限不变。Release/Debug主程序和Native编译通过，各4项相关回归通过，SDK42DLL/配置已恢复初始SHA。当前PID36952原MainWindow v3正在重新执行ryh1全IK/Top-1/CDF，尚未发布成功结果。v2诊断与我方窗口已主动停止，记录于bounded_v2_aborted.json，用户PID18144保留。


### ryh1 主动固定位置调姿修正（进行中）

v3原MainWindow完整运行至1953s仍有146个调姿连接未通，首个5mm局部APF区间失败，已主动终止我方PID36952，未证明更宽走廊失败；二进制/静态库/日志保存在外部before_aim_projection，用户PID18144保留。

根因是APF现有喷射方向判据只有拒绝，没有朝向内表面的主动投影。私有SprayInnerSurface新增保持TCP位置的射线目标候选，按实际内表面最近三角形、最短转动生成姿态，并继续使用原有正侧/20度喷射锥/61度入射判据。共享局部实际模型IK将候选投回合法关节；APF更新投影与后Top-1连接探查共用，之后完整碰撞/路径检查不变。无SDK或公开接口变化。新增有限端沿、姿态合法、TCP不动及外侧拒绝回归；Release/Debug主程序/Native构建及各4项回归已通过。外部Native正在用真实v1失败引导诊断新修正，尚未发布ryh1结果；仍需原主窗口完整重算和独立验收。

进一步诊断显示，只对APF小步做调姿仍会在原关节弦的工艺无效站点停滞，因此共享喷涂服务在APF前增加实际模型笛卡尔连续IK预处理（20mm平移、0.04rad姿态/关节跨度），每个原始站点原时间和原引导关节均保留；只有整条局部探查的节点均通过实际FK、限位、方向和碰撞才采用，失败边仍交APF。该预处理不把安全节点当作整段安全，后续所有连接继续APF/运动界/密检查。已有细分后仅关闭额外固定插入一个样本，仍保留0.04rad自适应细分及0.00025rad各阶段碰撞检查。射线修正沿最短转动二分寻找最小可行转角，并留1度内部角余量，避免轻微越界直接跳20度。Release/Debug主程序、Native和各4项回归通过。v4原MainWindow PID34348正在从原ryh1全IK/Top-1重算；Native PID21016复用旧失败guide仅作定位，2267边完成笛卡尔节点预处理、132边仍交APF，不是最终无碰撞证书。


### ryh1 APF 逃逸场提前退出修复（验收进行中）

2026-10-16：共享ApfLocalPlanner在某个确定性扰动投影失败时直接return false，导致其余关节方向全部未尝试。现改为仅跳过当前场，保留其他逃逸方向。新增固定锚点、圆形障碍物与轴向投影受限的回归，要求轴向扰动失败后仍由横向场连通，Release/Debug APF及Debug四项领域回归通过。完整ryh1无碰撞结果尚未证明；Native诊断明确复用原失败引导而非旧final，用户PID18144及旧已验证输出保留。


### ryh1 中间瓶颈自适应调姿分层图（进行中）

固定TCP首个困难位置(2.018048870,0.599301194,0.564960684)m、源时间2.353410869s，按实际模型探查1105个方位角/俯仰/滚转姿态，686个IK有效，22个同时无碰撞且满足原喷涂判据。证据保存在外部rim_pose_grid，不是完整可执行轨迹。说明原站点之间存在离散姿态瓶颈，单靠原站点姿态图和事后APF可能选错通道。

共享服务仅在Top-1后的喷涂调姿图内，自适应插入首个不合格笛卡尔探查站点，补充同样实际FK/限位/完整碰撞/工艺筛选的姿态候选，再运行原二阶引导选择。原全逆解/Top-M图及全部2400导入站点、顺序、位置参考不改变。补充临时站点来自原笛卡尔轨迹的有序插值，不从关节FK冒充输入。最多四轮加点，之后仍APF、一轮QP和独立最终验收。

同时修复固定位置调姿投影的非单调可行性：完全对准三角形可能超出61度，但部分转角已经满足20度喷射锥；现先沿旋转弧找可行区间，再二分最小转角，原20/61度门限不变。新增相应有限端沿回归，Release/Debug四项领域回归通过。内点姿态连续携带和固定位置局部搜索仍接受全部最终检查。旧final及用户PID18144保留，v4实际GUI失败、v5/v6中止和各Native诊断均有记录；未发布ryh1无碰撞结论。


### ryh1 APF位置投影顺序与原始站点覆盖（验收进行中）

APF扰动原先先做工艺/喷射投影，再恢复TCP走廊；偏离工件内腔的有限提议会在可恢复位置之前被提前拒绝。现改为先恢复普通位置走廊，再做工艺投影，投影后再核对位置；已在走廊内仍必须执行更窄工艺投影。新增定向回归覆盖上述两条路径，原逃逸场失败后继续尝试其他方向的回归保持。Release/Debug四项领域回归通过。

新增可选profile axial_tracking_scope=source_stations，缺省all_states保持旧行为。仅试验配置允许点间连接在原100mm走廊内绕行，全部原始2400站点及往返端部仍逐点验证2mm轴向覆盖；减点新弦也显式查每个原站点。锚点匹配用按X排序的范围查找，避免每个密样本遍历4800锚点。尚未证明该配置可生成完整ryh1轨迹，不能当作完成结果。

原MainWindow v7与Native为重复旧算法；停止我方v7 PID16680并存gui_workflow_v7_aborted.json，Native21992继续计算，原用户PID18144保留。隔离scope运行目录测试失败引导恢复，不替换旧ryh已验证final，不把checkpoint诊断称为原输入完整重算。


### ryh1 喷射余量势场与局部实测（完整验收进行中）

共享APF增加可选signed process clearance，用于前瞻斥力与有限差分梯度；喷涂服务按实际内表面有向距离、20度锥方向余量和61度入射余量计算，不以势场值取代几何碰撞/整段工艺硬检查。普通调用无回调时保持原计算路径。新增“几何无障碍但工艺禁区需要绕行”回归，Release四项回归通过；Debug主程序/Native已构建，最新版复验仍在进行。新增源码options字段tcpStateClearance，未改预编译SDK或依赖。

固定位置优先的强空空间斥力另测在attitude61，未纳入当前算法（实验被撤回）；实际处理保留原边界抑制策略。外部profile新增可选apf_local_corridors_m、guidance_adaptive_passes、guidance_connection_passes，缺省仍为旧5/10/20/30/50/75mm、4轮插站和12轮连接搜索。当前试验process_corridor61从20mm开始，仅保留全部原站点覆盖，不超过原100mm总预算；不改变原全IK/Top-M定义。

第一局部24原站点诊断在20mm走廊连通54至56困难段，safe anchors42至68，并通过APF整段检查和一轮QP；该局部截取终点不等于原全局终点，最终位姿检查如期拒绝，不能作为完整最终轨迹。80度入射试验也只用于诊断，没有纳入当前61度配置。

当前Native用全2400原输入+原失败GUI-v4引导检查点重算完整APF/QP；原MainWindow v10 PID26256从原ryh1导入、全IK、原全局Top1、生产CDF按钮重新计算，不使用引导检查点。两者结果分别记录，不声称相同几何。原用户PID18144及旧ryh输出保持。尚无ryh1最终证书或可执行final。


### 2026-10-17 ryh1 区间独立走廊与中断后恢复（验收进行中）

CdfQpTrajectoryRepair原先某区间失败后由喷涂包装层从头放宽整条轨迹，丢失已验证局部连接并重复密查询。现对带喷射余量回调的每个区间按20/30/50/75mm及剩余全局预算独立尝试，各自再做三档安全锚点扩展；只保存经过全段几何/工艺检查的替换，边界关节与时间/点数保持。普通APF没有新回调时仍只用原配置走廊。全局100mm预算、全部原站点2mm轴向覆盖和最终原位置/FK检查保持。当前profile可只运行一次最大总预算的服务，局部先窄后宽，不因一段困难重复整条路径。

本轮完整实测又发现1039及1187附近的重复边沿区间均耗尽20mm场搜索后在30mm成功。新增仅限本次repair的空间邻域搜索顺序提示：在120mm邻域优先尝试最近一次完整验证成功的走廊宽度，其余宽度原样保留为回退，不复用旧关节路径或碰撞结论。成功替换依旧完整检查；不是缓存未验收路径。隔离regional-bands版本构建/运行验证中，旧local-bands计算及原MainWindow v11保留。仍无ryh1完整final，尚不切换用户脚本默认结果。

前轮被外部中断，恢复时PID41504、18076、26256及原用户PID18144均已不在，不能据此推断任何轨迹成功；部分日志与检查点保留。原ryh1哈希未变。Release主程序/Native已编译，四项领域回归通过，隔离ryh1-local-bands-bin启动Native28008（完整原输入+先前失败引导，重新APF/QP）及原MainWindow v11 PID16872（原始导入、全IK、全局Top1、生产CDF按钮，无引导检查点）。Debug构建/复验正在执行。尚无ryh1最终验收，旧ryh结果与默认活动任务保持。


### ryh1 喷射势场归一化试验撤回（完整验收进行中）

局部24点诊断曾将喷射方向余量乘40以增强势场；原方法在20mm局部走廊连接成功，而归一化试验耗尽20mm搜索后需30mm，未改善瓶颈，已撤回三个相关源码/测试改动。局部诊断之后完成APF/单轮QP，但因截断终点与原全局终点不同而被最终端点检查拒绝；不将其作为完整失败证明或可执行final。试验进程已自然退出，不重复终止已消失PID39760。SprayGuidedRepair.cpp已与试验前备份逐字节一致。当前regional-bands Native20376与原MainWindow33672仍采用未含归一化的隔离二进制继续运行，不重启长任务。

编译目录的共享静态库曾被试验构建覆盖，正在隔离重建撤回后的源码；运行中regional二进制的计算版本按regional_bands_identity.json与before_process_scale冻结库哈希记录，不能以当前全局库哈希冒充。原输入、模型、碰撞过滤及旧ryh已验收结果不变，ryh1仍未取得完整final。


### ryh1 连续步长对照与外部导出核对（完整验收进行中）

另对相同前24源站点进行0.01rad笛卡尔连续步长诊断：内部规划节点从109增至289，但未连通原边仍为2，初始不合格区间仍为2，未消除瓶颈，已停止我方隔离PID16528并撤回可选step参数，SprayGuidedRepair.cpp恢复为采用版本。不是新的完整轨迹或不可行性证明，两条既有长任务未中断。

外部run_ryh.py新增按任务读取冻结runtime.json的可选选择，核对实际EXE/DLL哈希，规划静态库身份取冻结计算记录，避免后续试验build覆盖全局lib后错误标记旧程序。ryh1尚无完整final，runtime_candidate.json仅准备未激活，默认活动任务未改。finish_gui_run.py改用同一冻结库身份。verify_exports.py增加实际FK生成的11111矩阵格式TCP导出和回读验证；原站点位置误差改用Native实际关节插值FK验收值，TCP直线/Slerp估计单独标注，避免把估算值误称实际原站点误差。对旧ryh结果的独立scratch拷贝进行格式回归通过，没有改变其final，也不作为ryh1规划成功证据。

撤回势场归一化后的隔离regional-rebuild Release/Debug主程序/Native构建通过，各四项领域回归通过。SDK DLL缺失部署检查已增加缺文件恢复，42DLL/配置SHA核对通过。当前仍保留regional-bands Native20376、原MainWindow33672，任务尚在运行，未交付无碰撞结论。


### 2026-10-17 ryh1 必要连接段150mm（验收进行中）

后续现状：早期弧长相位撤回说明已经过构建一致性审计更正，见agent_change_audit.md；当前明确采用喷涂弧长相位。统一Native新鲜完整2400点引导接续APF在加密2077-2080区间失败，QP未启动，之前19处修复不能当整条成功。现增加私有CdfQpRepairCheckpoint.h续算领域入口，重生成实际参考后核对全部q/时间/点数/限位/端点，再重查全部运动；公开API及依赖不变。APF六轴喷涂、局部走廊至少125mm时，原14场失败后补1.10/1.65rad扰动；原场、普通APF、全部硬验收保留。Release/Debug主程序/Native及各四项回归通过，源码CRLF与42DLL基线核对通过。原MainWindow v16 PID44612用ryh1-large-escape-bin从原始导入/全IK/Top1/生产CDF独立重新计算。v15主动停止并留aborted；Native30824等待失败诊断阶段导出，任务内监视7604之后接续新算法。尚无ryh1最终认证，runtime.json/活动任务均未切换。以外部output/current_execution_status.json及实时日志为准。

用户明确允许必要连接段放宽到150mm，全部2400原始站点保留并报告偏差。共享喷涂规划服务新增可选connection_tcp_deviation_m与source_station_tcp_deviation_m，缺省沿用原调用预算；本次隔离配置连接150mm、原站点100mm、原站点轴向覆盖2mm。保留位移后guide锚点到原点的映射，在APF admissible/projection、减点与最终验收中保持原站点边界；不把移动后的guide点当原始参考。各坏区间仍先窄后宽，再尝试100/125mm及剩余预算，不重启整轨迹。独立Native验证读取相同profile配置并分别报告连接与原站点误差。未证明改善的弧长相位已撤回源码，对照二进制与日志保留。固定机器人/工件/碰撞配对/喷向门限，不发布未验收final。下一步先实测348附近瓶颈，再完整真实MainWindow重算、单轮QP、连续及高密度独立验证，全部通过才激活脚本。


### 2026-10-17 ryh1 连续IK预处理源构型保持修复（整条验收进行中）

定位旧Cartesian预处理会将中间修正姿态带到后续原始站点，导致71个已选引导构型变化超过1度、最大约125.245度。其失败参考的关节弦FK最远偏离原参考948.488mm；这是APF前失败输入诊断，不是已交付最终轨迹。证据在外部任务output/cartesian_preconditioning_drift_diagnostic.json。

SprayGuidedRepair仅允许插值内点携带修正姿态，每个源边终点必须回到已选安全构型；数值IK单步跨越0.12rad则拒绝整个预处理边，保留原已选端点交给APF。预处理后断言全部源时间及关节值原样保留；不锁死后续APF的姿态自由度。Release/Debug主程序、Native及各四项领域回归通过，正常CMake部署配置恢复成功。私有续算门禁曾在旧相同参考上实际通过，但参考已改变，当前全APF从新参考重新算，未挪用旧部分路径。

Native46864实际确认全部2400已选构型保留，2244条预处理边、155条交APF、11744内部节点；密扫描12815点，182个不合格区间（旧参考16724点/238区间）。原MainWindow v17 PID30652从原ryh1导入、全IK、全局Top-1、生产CDF按钮独立重算，无引导检查点。以上只证明预处理修复和工作量变化，尚无整条无碰撞final，runtime.json及默认活动任务未切换。


外部report.py补充独立original_path.png、apf_path.png、final_path.png（统一视角/坐标范围）以及全部原站点实际FK位置/轴向误差图original_station_tracking.png。只读取真实验证CSV，不用TCP线性插值估计冒充FK误差；旧ryh文件仅复制到显式old_data临时目录做图像排版核对，旧final未改，也不作为ryh1成功证据。外部报告改动不影响正在计算的领域算法/运行时身份。


### ryh1 私有入口姿态逃逸场与轴向限制对照（实验，未采用为最终流程）

完整endpoint-guard Native46864继续运行，已通过17个局部段并越过旧参考2077对应瓶颈；原MainWindow v17 PID30652仍独立计算。其冻结18ff9ac9库身份、二进制和原2mm轴向限制保持，不把后续全局库冒充该运行版本。默认用户任务和旧已验证结果未改。

为处理后续局部极小值，在六个领域私有源/头/测试文件中添加ApfSeedFields：原14个关节方向场之后、较大通用场之前，尝试绕标定入口的18个保持TCP位置姿态族，并分别从两端构造吸引参考；模型IK、合法turn和限位筛选提议，最终仍由原完整运动/工艺/走廊检查接受。仅扩展私有repairCdfQpWithCheckpoint入参；公开服务Options、SDK与依赖不变。失败族继续其他族，越限/非有限提议不得进入oracle；固定端点和输出点数保持。Release/Debug主程序、Native和四项领域回归全部通过，源CRLF和SDK42DLL基线SHA核对通过。构建正常配置已恢复。当前入口场局部331-420点诊断PID16872仍在运行，不能称已改善整条轨迹。

另用局部365-379源点、原TCP位置和相同安全引导，隔离对照既有可配置axial_tracking_tolerance_m=20mm；原站点100mm与连接150mm球形位置界仍保留，模型/碰撞过滤/20度喷射锥/61度入射不改。该20mm轴向不是已采用参数；优先保留仍在推进的原2mm完整结果。首次对照PID29068因独立Native固定名inner_surface.json未复制而未进入规划，记录setup_failure；复制同SHA几何与运动界后PID5608重试，不能误称算法失败。所有裁剪窗口仅诊断，端点姿态检查可能预期拒绝，绝不能发布为完整final。

外部finisher补充传播显式axial_tracking_tolerance_m（未配置则移除并使用默认2mm），防止将来验证采用配置与手动流程profile不一致；当前v17仍读取原entry150配置。当前源hash在entry_fields_source_hashes.json，隔离runtime_entry_fields_candidate.json；原endpoint源码/库备份before_entry_fields。尚无ryh1可执行最终结果。


### ryh1 原2mm轴向的局部连接对照（全轨迹未验收）

2026-10-17：v14入口几何参考允许碰撞的内部吸引提议进入APF，实际运动接受门禁不变。源365-379局部在75mm走廊完成APF、一轮QP、保守连续几何与高密度喷向检查；裁剪端点不等于原Top-1端点，最终端点检查按预期拒绝，不作为完整final。放宽20mm轴向的局部也连通，但不必据此采用；完整20mm仅隔离对照，原2mm完整Native46864和真实MainWindow30652继续运行。

后续v15私有APF尝试在单个入口参考点生成失败时保留该点原参考而继续后续有效提议，至少一个有效提议才启用，所有接受边仍完整核验。增加缺口回归、入口拒绝原因限量日志；Release/Debug主程序、Native与四项精确匹配领域回归通过，源CRLF保持。隔离局部44868尚运行，无整条证据，不激活脚本默认任务。一次测试目标拼写错误已更正；一次过宽测试正则启动的Periodic测试已主动停止，随后四项精确测试全通过。


### 2026-10-17 ryh1 旧已验证姿态通道参考（v19，整轨迹验收中）

用户确认新轨迹仅扩展两端。实际核对旧2600、新2400点；有序笛卡尔对应动态规划确认大部分原点完全一致，新增开口段距旧原点最多100.0012mm。v14完整APF仍在源395附近耗尽，QP未开始；v18真实主窗口消失且没有完成报告，不能称通过。v16/v17局部都完成APF/QP但裁剪端点不等于整轨迹端点而拒绝，不能发布。

共享SprayGuidedRepair新增可选attitude_reference_file及FNV1a64校验；参考文件明确每个当前原点、旧原点及旧实际runtime弧度关节。只取旧实际FK姿态与偏移作提议，平移到当前原点重新实际模型IK、合法turn/限位、完整碰撞与原喷向检查。首尾仍用当前Top1原位姿；未通过的新端部周围继续旧候选族和连接搜索。公共段保留既有姿态通道，所有连接仍重新APF、单轮QP、连续及密验收，不继承旧安全结论。viewer_scene.py传播该可选路径。无公开API、依赖或SDK变化。

Release/Debug主程序/Native构建及各四项领域回归通过。Native35548首次运输2316/2400节点通过，剩余候选在求；原MainWindow46300从原ryh1导入、全IK、全局Top1、生产CDF独立重算。外部冻结runtime_prior_attitude_candidate.json；默认活动任务和runtime.json仍未激活，旧ryh final不改。CMake目前仍为prior-attitude隔离注入，交付前须恢复正常并核对Debug/Release42SDK DLL。


### ryh1 已验证曲线中间节点的姿态参考（v20，完整验收仍在进行）

v19仅转移离散姿态会移除旧路径中间的安全弯曲，且不必要地将原2mm允许范围内的轴向偏移归零。未发布v19，主动停止Native35548和真实GUI46300，原日志保留。v20参考增加旧实际关节直线曲线中间节点，2400原站点全部保留，附加2072参考节点，共4472。对已满足2mm限制的旧偏移保持，只在越界时恢复轴向；优先保留第一个完整通过的旧参考姿态，失败处才补充新姿态。仍对全部实际运动重新验碰撞、工艺、位置和末端位姿。

共享私有实现支持有序source_time_s参考节点，逐一验证原站点完整覆盖和当前原输入位置；既有普通无参考路径不变。末轮连接图迭代不再生成不会被下一轮使用的候选。Release/Debug主程序和Native构建、各四项领域回归通过；原输入不符/参考文件篡改/遗漏原始站点三项真实引擎拒绝测试通过。42SDK DLL/配置SHA不变，CRLF正确，正常CMake注入已恢复。

外部prepare_attitude_reference.py从旧已验收实际runtime关节曲线和原源时间构造有序参考，动态规划对应2000个完全相同位置和400个开口延伸站点。生成数据与运行数据字节完全一致。finish_gui_run.py仅在真实GUI完成、独立连续/密验收及真实MainWindow播放全通过后复制参考数据和profile到交付场景及任务输入，尚未执行激活。

当前Native29040与原MainWindow5584均用冻结ryh1-reference-knots-bin从原2400点/全局Top1运行，4360/4472参考节点通过，仍在端部姿态与连接搜索；首次连接探查132不合格，不等同132实体碰撞。watcher39136仅等待本次GUI报告后严格验收；无整条final，旧ryh不变。外部状态为output/current_execution_status.json。


### ryh1 端部横向偏移通道试验（尚无整条验收）

独立网格核查已证实旧姿态延伸时长喷枪中段与内壁真实相交，SDK约949mm穿深仅粗值，不作为实际穿入量。固定旧姿态的横向YZ提议覆盖全部200个远端新增离散站点，但最初probe的工艺参考随位置偏移，不能据此声称原喷涂工艺通过。新probe显式提供未移动原点作工艺参考：保留2400原站点和旧曲线节点，并在延伸边每10mm插值，10722节点全部IK有效，7碰撞、540工艺未过，最大相邻关节步14.145度；均为失败候选诊断，不是final。既有服务重验证10400/10722通过。

外部prepare_transverse_reference.py以原轨迹有序对应、端部候选小图和sin平方渐变构造可重复的参考提议；共享SprayGuidedRepair仅对未通过的参考节点，先尝试5至95mm的横向小偏移，保持原参考姿态/turn并重新执行实际IK、喷向、限位、位置与完整碰撞门禁，再回退原姿态族。无公开API、依赖或SDK变更。隔离reference-transverse Release/Debug构建验证待完成，旧二进制冻结继续运行，默认活动任务与旧ryh final未改。必须整条真实MainWindow、APF/单轮QP、独立连续及高密度验收通过才发布。


### 2026-10-17 新显式 STL 场景运行及检测器兼容（整轨迹未完成）

本次输入为 ABB4600-burnner.sys.json（SHA b0b303aab044）和当前 ryh1.txt（SHA 86f5af28c9d6），独立对象 A 保留原毫米缩放0.001及原变换；未复用旧工件URDF、旧安全证书或旧姿态参考。2400点全IK找到19200候选，全局Top1代价523.623345046679。原窗口首次因UI硬编码 obstacleId=burnner 及 robotId target 而提前拒绝，Native完成原站点姿态搜索但在可选加密点2.659053s无安全姿态提前退出；均不是最终成功。

共享ProjectCdfQpTrajectoryRepairService新增只读isCollisionSetupConfigured查询，与ensureCollisionSetup共用工件解析，支持显式RobotObject检测器；MotionPlanningModuleController移除三个重复局部检测函数，初始化、CDF按钮和播放统一使用共享查询。旧RobotRobot保持兼容。新增对象检测器就绪、禁用、缺target、错误机器人及旧机器人型工件回归。SprayGuidedRepair仅移除搜索不到安全姿态的本轮可选加密探针，原始站点始终保留；连接仍需后续APF和完整连续检测通过。未放宽碰撞/工艺门禁。

Release和Debug主程序、Native及四项领域回归均通过。一次测试target拼写错误（缺连字符）已更正，不影响主程序构建。外部launch_scene_workflow支持有独立证据名的attempt；v2原窗口39716、Native27176已重新计算。当前无最终无碰撞结论，runtime.json/active_ryh_job.json未激活，旧结果不动。隔离CMake注入待运行完成后恢复；完整导出、独立密验证及真实MainWindow播放仍待完成。


### 2026-10-17 新场景连接连续性与拐角前瞻（v3，完整验收中）

v2全轨迹尚未到完整APF阶段，发现post-Top1喷涂引导对未知可连边施加1e5惩罚，导致>60度关节步从原始Top1的3处增至219处（>120度143处），不应当将关节直线无法连接等同不可绕行。已主动中止本次v2 GUI39716/Native27176及其watcher，保留证据，未发布final。共享SprayGuidedRepair将该偏好降为可配置guidance_blocked_connection_weight（缺省10）；原全IK分层图完全二部连接未变。

ApfLocalPlanner仅对碰撞前瞻跨过拐角，并将拐角后的首站纳入有限120mm弧长预算；吸引和跟随仍逐站经过并在拐角停止吸引前移。回归覆盖跨角、超预算点不预测及输出原站点不被抄近路。CdfQpTrajectoryRepair对明确允许>=125mm连接范围的喷涂任务优先尝试完整腕部逃逸范围，全部窄范围fallback保留，已有区域成功宽度仍优先；后续轨迹形状恢复、单轮QP及全部硬安全验证不变。

外部任务显式采用planning_configuration_revision=2，并在output/before_planning_profile_revision_2保存上一版profile和metadata。源场景/2400源轨迹/模型/变换/缩放/碰撞过滤均未变；更新后的profile SHA记入metadata，旧运行自身viewer_config_v2与旧profile副本保留。新参数：原站点安全姿态图单次选择，不把困难Cartesian弦逐轮变成大幅换构型；后续连接交APF。以新STL左端截面边界计算开口引导中心[1.2,.6,.62283155]，仅产生经实际IK/碰撞/喷向检查的提议。连接150mm、原站点100mm和轴向2mm覆盖硬门禁保持。参数与prepare_scene新建任务逻辑同步；启动器新增源场景及所有静态输入SHA检查。

最新Release/Debug主程序和Native构建、四项领域回归全部通过；两配置42SDK DLL同既有冻结基线SHA，Debug重新部署的三DLL已恢复基线。原MainWindow45404、Native38972从原输入重新计算；watcher27388仅在当前原窗口四阶段成功后进行独立连续/密碰撞、限位、动态与全源站点覆盖核验和真实MainWindow播放，均通过才激活。当前无完整无碰撞final。早期24点切片仅诊断，均已主动中止且记录aborted，不用于整轨迹验收。隔离CMake注入仍待最后恢复。


### 2026-10-17 原始TCP走廊与安全IK种子分离（v4，184区间连通中）

v3在新150mm授权下实际仅使用79.731886mm局部范围：错误地把全轨迹最大guide偏移70.267114mm从每个局部段统一扣除；且APF位置引导仍贴在移位后的guide上，不是原始路径。已中止v3 GUI45404/Native38972与watcher，未发布final。v3安全引导2400点，相邻>60度7处、>120度2处，相比v2的219/143已显著减少，但不当成最终运动跳变结论。

私有repairCdfQpWithCheckpoint新增可选originalTcpPositions，独立传递每个规划结点按原始源时间插值的位置；原cartesianTargets仍是实际安全种子的完整姿态，原FK一致性验证保留。原始位置逐点数量/有限值/FK缺失均拒绝，回归覆盖不合法数量和NaN。SprayGuidedRepair使用原始位置直接约束150mm连接范围，不再扣全局guide偏移；原站点100mm、轴向2mm、原喷向及全部碰撞门禁不变。APF仅在种子超出原走廊时恢复位置，走廊内已有安全偏移不被强行拉回原碰撞中心线；新增回归验证保留安全offset。无公开API或SDK新增，此处仅私有续算参数扩展。

Release/Debug原主程序及Native构建、各四项领域回归通过。SDK42DLL基线与源CRLF已核对；最终正常CMake配置恢复待执行。原MainWindow25112用ryh1-original-corridor-bin从原ryh1重新全IK/Top1/生产CDF；Native33884仅复用并重新实际验证v3选择的guide，不复用APF/QP或任何碰撞证书，以快速诊断同版后段。当前完整扫描184碰撞/形状不合格区间，首个旧长期失败的56-58及其后两个区间已实际通过swept验证。真实GUI验收watcher38728严格等待当前报告后再完整独立复验与播放，无final/active/runtime.json激活。


### 2026-10-17 新场景 APF 喷向势场尺度诊断（v5 对照，未验收）

v4 Native与原MainWindow都在加密2135-2138附近的转向连接持续搜索，已经通过36个先前局部区间；未进入最终QP或发布final。发现后置喷涂tcpStateClearance用0.1*(cos(theta)-cos(limit))将20度喷向锥的最大软余量限制到6.031mm，而APF影响半径为80mm，因此完全对准仍有约2.31斥力权重；混合势场存在不必要竞争。

SprayGuidedRepair私有helper将每个角度锥的有符号余量按完整合法范围归一到当前APF影响半径；零边界、越界符号、真实喷向admissible、碰撞、位置及全源站点覆盖硬门禁均保持。只修改私有实现/头和SprayGuidanceTests，新增理想对准、边界、越界、合法内部及退化输入回归。Release/Debug与真实新场景对照尚待完成，不能声称已改善或获得整轨迹。v4冻结二进制与进程不覆盖，v5隔离bin为ryh1-angular-potential-bin；默认活动任务和旧已验证结果不变。


v5后续验证：Release/Debug主程序、Native、APF及喷涂测试构建通过；各四项领域回归通过。Debug构建重部署的lib_coacd-D.dll/tbb12_debug.dll已恢复42DLL冻结基线并重新运行Debug四项通过；正常CMake配置曾恢复。真实MainWindow v5 PID21396与Native21796运行中。旧v4原窗口25112及watcher38728主动停止保留记录，Native33884已完整退出为失败：通过37局部段，2135-2138最终在100mm窗口连通，2257-2261各窗口未进入力场迭代，QP轮数0，不能发布。

开始v6投影早退修复对照：ApfLocalPlanner将内部吸引参考的失败投影视为可修复提议而非整条失败；投影在副本上执行，失败/非有限/越限副本丢弃，原有限参考保留。固定端点、实际输出的全程碰撞和工艺/位置硬门禁不变。私有oracle补充未投影参考数量日志；APF测试新增故意使碰撞参考投影失败且污染副本NaN的案例，要求仍找到无碰撞绕行且端点、点数和工艺门禁不变。v6构建/实测尚待完成。v5冻结版本不覆盖；v5后台额外从v4部分路径续算只作诊断，门禁先核对重新生成的全参考与全部q/时间/限位/端点，再重新检查运动，不继承安全证书。


v6验证进展：Release/Debug主程序、Native和APF/喷涂回归目标构建通过，各配置四项领域回归全部通过。两配置42SDK DLL已恢复旧冻结SHA基线，CRLF/源hash核对成功；正常CMake配置已恢复（CMAKE_PROJECT_INCLUDE移除，Copy_RuntimeFor_RobotQtViewer=ON）。v5仅改软角度势场的续算诊断再次在2257-2261未进入力场即失败，0轮QP，原窗口21396、重复Native21796和watcher34144已主动停止且留证；v5续算Native39256自然失败退出，未发布。

v6真实MainWindow35584从原输入重新全逆解/Top1/生产CDF；Native16520用v4部分APF作为诊断，已通过重新生成参考与q/时间/限位/端点一致性门禁，正在重查全部运动/工艺。watcher32940只接受v6真实窗口成功四阶段导出后，独立连续/密检测、原站点实际FK覆盖、动态限制与真实窗口播放均通过才发布。尚无新场景最终无碰撞轨迹，runtime.json与active_ryh_job.json未激活。


### 新场景APF两阶段搜索顺序（v7实验，整轨迹未验收）

v6续算实测已通过旧失败2257-2261和后续2381-2388；日志显示10个投影失败内部参考并未阻断实际APF，修复后实际连接通过完整门禁。当前在2510-2514耗时，多组宽走廊场/锚点仍搜索，真实MainWindow35584独立前进；不是整条成功。

为减少单个宽走廊中先耗尽所有大幅逃逸场的等待，私有ApfFieldStage分All/Basic/Escape，通用APF缺省All保持原次序；喷涂repair先在所有原走廊/原锚点组合尝试原14个普通方向场，再在同样组合尝试全部原几何/大角度逃逸场。未删除任何原搜索场、未改各场迭代预算、端点/碰撞/工艺/位置/原站点门禁。明确>=125mm范围的宽度顺序改为由宽到窄，区域已成功宽度仍最先，其余较宽/较窄fallback都保留。增加阶段回归：Basic不能偷用窄通道几何种子，Escape仍可通过该通道并接受逐边运动核验。v7构建和完整实际效果尚待验证；v6冻结运行不覆盖。


v7对照选择：v5/v6角度标度归一试验未表现稳定改善，前部某些连接需更多方向场；恢复before_angular_potential_v5内SprayGuidedRepair.h/.cpp及SprayGuidanceTests.cpp，退役试验源存output/retired_angular_potential_v5。保留实测有效的v6投影副本/fallback修复和v7完整搜索集的两阶段次序。copy2保留旧mtime的首次恢复没有触发重编译，未运行该中间二进制；已显式刷新三源mtime、实际重编译并核对日志。最终Release构建及四项领域回归通过，v7原MainWindow37076/Native34524已启动（Native只用v4 partial作完整复验后的诊断），Debug构建待完成。v6两进程保留对照，停止watcher32940防止重复发布；当前仅v7 watcher19520允许触发严格验收。无最终新场景无碰撞结论。


v7最终构建核对：原角度势场版本的Release/Debug主程序、Native及两受影响测试目标均构建通过，各配置四项精确匹配领域回归全部通过。42SDK DLL均同原冻结SHA，Debug重部署的两个DLL已恢复；七个相关源/头/测试CRLF与hash核对通过。正常CMake配置恢复完成，未留注入。v7实际运行继续，无整条APF或QP成功，未发布final。更正一次用户进度口误：v6日志出现参考节点2632是扩大锚点的内部节点，并非2510段通过；已向用户明确更正，统计仅以APF interval verified为准。当前v6在2510段继续搜索，只有2257和2381两处新增连接实际通过。


### 2026-10-17 连续关节 APF 大幅逃逸搜索范围（v8，整条尚未验收）

v6已实际通过2257与2381连接，v7仍在2510局部搜索。核对发现全部continuous关节最后一级局部范围仅参考角上下0.75rad，启用的1.10/1.65rad场会被截断；有限硬限位关节最后一级原已使用硬全范围。仅在喷涂引导且TCP连接授权>=125mm的最后一级，将continuous搜索padding扩大至1.75rad；实际模型硬限位、TCP150mm、原站点100mm与轴向2mm、喷向和完整碰撞门禁均未放宽。保留v6失败参考投影副本隔离/fallback修复；撤回未证实有效的v7两阶段调度与角度势场归一试验，原场集和顺序恢复。

新增窄通道回归：0.75rad上限必须失败，1.75rad必须以固定端点通过逐边oracle检查。Release主程序、Native及受影响测试目标构建通过，APF等四项回归通过；42DLL与冻结基线SHA一致、源CRLF和hash核对通过。Debug构建及实际v8场景运行待完成，尚无整条无碰撞轨迹，未激活final或旧活动任务。


v8后续验证：Release/Debug主程序、Native及受影响测试构建全部通过，两配置四项领域回归全部通过；42SDK DLL均核对冻结SHA，Debug两个重部署DLL恢复后再测试通过。正常CMake配置恢复完成。v8真实MainWindow46536重新原输入全IK/Top1/CDF，Native27340仅以完整复验后的v4部分几何诊断，唯一严格watcher26136等待实际窗口四阶段结果后再独立验收。v6/v7旧计算保留对照；v7 watcher19520已停止防重复发布。当前尚无完整APF/QP成功。


### 2026-10-17 APF 原参考 TCP 横向平滑候选（v9 试验，未验收）

v8连续关节范围修复已构建并通过两配置回归，实际Native新增通过2257连接，但仍在2381连接搜索；原MainWindow独立运行到2135附近。未将搜索中间状态或内部节点编号当作连通成功。旧ryh最终轨迹在本次新场景抽查3432节点，843碰撞或无效；同STL几何浮点缩放误差约3e-8m，但本次工件Pitch=pi，旧为0，旧证书不可沿用。

为避免仅扰动关节导致长TCP不受控的大偏移，私有ApfSeedFields新增可选generatePhased回调，提供实际弧长phase及当前参考q，原三参接口保留。喷涂领域增加14组TCP横向候选，幅度25/50/95mm、sin平方进退、以当前参考实际FK为基准，保持轴向位置并限制提议总偏移；实际IK/turn/限位/喷向重新验证，旧18入口姿态族和全部原关节场保留。只改变吸引提议，不接受未经完整碰撞/工艺/走廊检查的边或路径。公开API、SDK、依赖未改。

新增回归覆盖分相位窄通道、正反方向物理phase、固定端点、逐边oracle及越限提议拒绝。四个领域私有源/头/测试使用CRLF，冻结v8运行未覆盖。v9构建/实际效果待验证，bin为ryh1-transverse-pulse-bin；无最终结果发布。


v9最终构建核对：Release/Debug主程序、Native与受影响测试目标全部构建通过，各配置四项精确匹配领域回归通过；42SDK DLL均同冻结SHA，Debug重部署的lib_coacd-D.dll和tbb12_debug.dll恢复后测试通过。源CRLF/hash核对通过，正常CMake配置恢复。真实MainWindow27840从原ryh1/当前指定场景重算全IK、Top1和APF/CDF；Native5960只用本任务v4部分路径、并完整重查作为对照诊断。唯一验收watcher45036等待v9原窗口四阶段及独立证书/播放通过才发布。v8 GUI46536与Native27340保留比较，v8 watcher26136已停止，v7 Native34524仍为诊断。当前无整条结果，不激活runtime.json或旧活动任务。


### 2026-10-17 可选APF几何场单点提议失败不取消整场（v11，待验收）

v9实际日志中2381附近第一局部窗口所有新增14横向场及18入口姿态场在力场迭代前均被取消；某一内部站点未能生成姿态提议，不能等同整段不可连。新增私有allowPartial opt-in（缺省false），仅喷涂几何场启用：逐点提议在副本上生成，失败/NaN/越限副本丢弃，该点继续使用已核对有限/限位的原吸引参考；其它有效点继续；整组没有任何有效新提议则跳过。输出点数、固定端点、完整运动/工艺/位置门禁不变，没有把失败状态当作安全状态。新增partialSeedField日志分清提议失败和实际运动失败。

新增回归覆盖部分提议失败并污染NaN、缺省整场取消、opt-in可通过窄通道、全部失败跳过及越限值不进oracle。只改五个领域私有源/头/测试，无公开API/SDK/依赖变化。v11隔离bin=ryh1-partial-field-bin，当前构建/实场待验证；v9冻结运行及guide3参数对照不覆盖，没有新最终结果。


v11构建与启动核对：Release/Debug主程序、Native与受影响测试目标均构建成功，两配置四项精确匹配领域回归全部通过。42SDK DLL冻结基线SHA一致，Debug重部署两个DLL已恢复；源CRLF/SHA核对通过。正常CMake已恢复（移除CMAKE_PROJECT_INCLUDE，Copy_RuntimeFor_RobotQtViewer=ON）。真实MainWindow42780从原输入重新全IK/Top1/CDF；Native30336仅作重新完整核验后的v4部分路径诊断；唯一严格watcher31156等待完整GUI与独立验收。v8对照已主动停止并记录retired_v8_processes_v11.json。尚无整条无碰撞final，不激活旧任务。



2026-10-17 新场景后置开口姿态连续提议诊断：v11局部停滞94状态单点均无碰撞，15状态对对应原参考喷向不合格，尚非整条成功；v9重复对照已主动停止。guide3参数对照完成：同2400源点，最大guide关节步由178.15降至48.60度、最大TCP偏移43.27mm，但仍有105个Cartesian连接未通过。独立开口提议实验3180个中3150单点安全，不视作连接证书。
基于当前新场景guide3（不是旧ryh最终轨迹）建立开口参考试验：对开口外节点使用两侧内区guide姿态及横向位置平滑延续，保留原x/全部2400站点、位移<=99.5mm；1592提议核验后替换398个外区节点，首末节点不变。新不可变job为原job名加_rim_reference；数据用已有attitude_reference接口仅作吸引提议，生产服务重新核对实际IK/碰撞/工艺/覆盖，没有复用安全证书，原全IK/Top1图不变。没有新增C++/SDK/依赖改动。原MainWindow46864和Native5796均从原输入重新全流程运行，严格watcher已启动、旧watcher31156停止，尚无final。



2026-10-17 当前场景开口参考DP试验：389外区提议经连续性选择，原2400源点全部保留、最大TCP偏移49.29mm、参考最大关节步48.60度。发现生产载入后末点却跳至172.89度：attitude_reference分支无条件用原Top1末端关节覆盖参考，虽然参考末端是相同TCP的另一有效IK分支。用户已允许相同起终位姿的不同逆解。拟在SprayGuidedRepair私有端点选择函数增加profile opt-in attitude_reference_equivalent_endpoints（缺省false兼容旧行为）；只有严格实际FK位置/姿态、有限值和硬限位均通过才保留参考分支/turn，完整safeCandidate及运动/工艺/覆盖/独立验收不变。新增非周期镜像构型、合法多圈、默认分支、非法位姿/角度/限位/NaN/维度回归。三源备份与SHA存_rim_dp/output，v14待构建验收。
外部启动脚本增加--job以及严格快照选择helper，避免发布/再次启动时丢失当前不可变profile变体而误回原profile。匹配输入/自动场景、错误源/目录越界/篡改profile五项校验通过。旧active不变。



v14端点参考修复验证：Release/Debug主程序、Native和受影响测试目标构建成功；各配置四项精确领域回归全通过。两配置42SDK DLL同v11冻结基线；Debug重部署的lib_coacd-D.dll/tbb12_debug.dll恢复后测试通过。正常CMake已恢复。原实际FK核对参考首末点误差分别约1.6e-12m/7.5e-7m、姿态1.1e-12rad/2.2e-7rad，均严格满足原容差。新实际guide最大关节步48.60度，原无条件覆盖导致的172.89度末点突变消失。
当前唯一GUI验收job为原job名加_rim_reference_endpoints；398个开口外点使用当前场景内区姿态平滑提议，2400点及原轴向范围完整、最大guide位移51.68mm。原窗口17440、Native24864运行全流程；唯一watcher45652等待真实四阶段导出后完整独立验证。旧v13 GUI/Native/watcher与guide3 Native已主动停止，记录retired_prior_trials_v14.json；rim12 Native5796仅保留前缀诊断对照。没有完整无碰撞final，旧active未改。


### 2026-10-17 v14开口连接与后置参考连接细化对照（未验收）
真实MainWindow17440继续指定ABB4600-burnner场景与原ryh1的完整全IK/原全局Top1/APF/CDF，36处局部修复已验证，2271-2274加密索引连接仍在扩大锚点搜索；该计数不是剩余碰撞数，没有完整最终轨迹或新的安全证书。旧rim12 Native5796只保留前缀诊断，不可发布。
为定位单轮后置参考选择的连接瓶颈，新建独立不可变job _rim_reference_endpoints_connections3，仅把已有guidance_connection_passes由1改3；原Top1、2400源站点、全部静态几何/碰撞/喷向/100mm源站点及150mm连接范围均不变，无C++/SDK/依赖更改。Native10908仅诊断；第一轮未连接68，第二轮70，尚不能认定细化改善。原GUI与唯一watcher45652继续，ACTIVE不变。输出live_progress.json明确区分局部修复、完整工作流和最终认证，不把中间路径当交付结果。

### 2026-10-17 双向APF已验证前沿拼接（v18，构建/实际验收中）
当前v14原GUI在2271-2274仍搜索，未发布完整结果。三轮后置连接参考试验v15单点未连接69（原68），但Native已实际通过2304-2306一处同类困难连接并到2432-2434；原MainWindow18868从原输入/全IK/全局Top1重新跑该配置，独立watcher27556尚未验收。现有两项输出均不可当整条无碰撞。固定参考位置的姿态平滑v16共7194提议，7137安全新候选，DP采用2124，初始shape/碰撞区间168降到155；它仍是Native诊断。旧v11前缀Native5796已验证身份后主动停止，记录retired_prefix_native12.json。
200个实际日志停滞状态以当前实际FK和碰撞器独立抽查，碰撞/IK无效0，喷向不合格0；61度与85度门禁均有效，故没有采用放宽喷向限制。瓶颈是连接而非这些状态本身。代码核对发现既有正反向场失败时丢弃已验证前缀。v18在私有APF保留正向prefix和原顺序reverse suffix，只在覆盖重叠/相接、原始turn差<=0.35rad的短连接中按代价选最多16个接缝；每个接缝与拼成的每一条边都重新检查原guide/工艺和完整运动oracle，保留原点数、锚点、原字段全搜索，无wrap、无删碰撞边、无跳过原站点。仅有clearance引导的路径启用；普通APF原流程保持。
修改ApfLocalPlanner.h/.cpp、CdfQpTrajectoryRepair.cpp与现有ApfLocalPlannerTests.cpp四个私有文件，CRLF、事前备份/源SHA已记录。新增前后半场互补的完整规划回归，拒绝坏接缝/无覆盖/NaN/越限/错误turn/被拒运动，验证逐边完整重查。公开API/SDK/依赖未改。隔离v18 bin构建中，不覆盖当前已运行v14；最终仍以真实MainWindow四阶段导出及独立密检/全部2400源站点覆盖和播放通过为发布条件。

v18最终构建核对：新增互补前后场规划回归最初使用vector精确浮点比较而返回157，改为1e-12数值误差检查，保留必须触发stitched回调及逐边oracle的条件后通过；算法无需为此放宽。额外拼接碰撞尝试最终限制为每个新场总计16次（不是每对16次），先按原turn短接缝代价排序，完整拼后逐边检查不受次数预算截断。Release/Debug主程序、Native及受影响测试均构建成功，两配置四项领域回归全部通过，SDK全部DLL与v14冻结基线相同，正常CMake已恢复。证据build_bidirectional_apf18_bounded.log、ctest_bidirectional18_*.log、bidirectional_apf18_final_source_hashes.json与事前备份在v14 job/output。
新不可变job为_rim_reference_endpoints_bidirectional，全部输入/profile/几何同v14，运行库为ryh1-bidirectional-apf-bin。真实MainWindow31200从原ryh1重新全IK/原Top1/生产APF/CDF，Native13940仅诊断，唯一严格验收watcher22760。旧watcher45652、27556已停止且身份/命令留档retired_old_finishers18.json，避免旧对照自动发布；旧GUI/Native暂作比较。尚无本场景完整无碰撞轨迹，ACTIVE仍未改变。

v18真实实场进展：原MainWindow31200在2151-2153区间通过bidirectional stitch（field2，正向9站/反向6站，全边复核），该区间402.363到409.115秒，约6.75秒；v14同区间390.593到686.000约295.41秒。该局部加速不能当整条成功。当前在2271-2274扩大锚点继续搜索。冗余Native13940已验证进程命令后主动停止，留档retired_redundant_native18.json，最终独立验证仍必须执行。
为结合互补进展，新不可变job _g3stitch使用v15三轮后置调姿实际选中的2400源构型作为几何提议，原始ryh1/scene、原全IK全局Top1、FK、限位、喷向及100/150mm范围不变，引用文件哈希和static_input_sha256均重建。该参考曾通过v14困难连接，但不是完整无碰撞路径，未复用证书。v19真实MainWindow37768从原输入重新全流程验证，bin仍为已双配置测试的v18；配置C:/b/rs105-merge/ryh1-cfg19。唯一自动验收watcher42784，旧v18 watcher22760停止但原GUI仍为对照，记录retired_old_finisher19.json。v19负责最终严格独立碰撞/2400站点覆盖/播放；未发布final，ACTIVE未变。

### 2026-10-18 现有自适应瓶颈细化参数对照（v20，未验收）
v19原MainWindow37768仍在2432-2434局部连接搜索，已38处局部修复verified，不代表整条成功。核对现有SprayGuidedRepair：guidance_adaptive_passes=0时不在长连接失败位置新增中间姿态候选，而原输入相邻位置中位距离约91.07mm。新建不可变job _g3stitch_adaptive20，只启用既有4轮自适应细化及12轮连接选择；原输入、全IK/全局Top1、场景、全原始2400站点、100/150mm范围和完整安全门禁均不变，未改C++/SDK/依赖。Native4052只作独立诊断，不能代替真实MainWindow验收，不复用安全证书。第一轮69处瓶颈补点，1个可选中间提议无安全姿态已交回APF，原源站点无裁剪。当前无新最终无碰撞结果；唯一发布watcher42784仍只等v19真实GUI，ACTIVE不变。复现实验脚本在v19/output/launch_adaptive20.py。

### 2026-10-18 APF双向前沿小缺口拼接（v22，已双配置回归，实场未验收）
v19在2432-2434长时间停滞，未取得完整APF/QP。检查现有双向拼接仅接受前沿覆盖重叠/相接，少数中间加密站点缺失时未尝试连接。仅改私有ApfLocalPlanner.cpp/.h和既有ApfLocalPlannerTests.cpp：最多8个缺失站点用原始关节坐标插值作提议，仍限制前沿关节总差<=0.35rad、不wrap、不改点数/两端锚点；每条补边及拼后完整全边重新检查原guide/喷向/位置/运动碰撞oracle，共享每新场16次接缝预算不变。原APF搜索集、场次和安全范围保留；公开API/SDK/依赖未变。增加缺口辅助函数和真实planApfPath缺2站点成功回归，以及碰撞接缝、错误turn、越限、NaN、过大缺口拒绝测试。
首次v21 Release通过但Debug捕获suffix.begin()+resume+1-suffixBegin中间越界迭代器，已停止该测试及首次主窗口试运行，改为suffix.begin()+(resume+1-suffixBegin)，没有接受其结果。v22 Release/Debug主程序、Native及受影响测试均构建通过，各四项领域回归通过（Debug APF约12.46秒），冻结SDK DLL哈希与v18基线一致；CMake已恢复正常注入关闭和Copy_RuntimeFor_RobotQtViewer=ON。三私有源CRLF核对、事前备份、独立diff APF_bounded_gap22_change.patch及源hash均在v19/output。v21隔离bin和失败日志仅归档，不能作为运行发布库。
正式实场新job _g3stitch_gap22，bin=ryh1-gap-frontier-fixed-bin，真实MainWindow21232从原输入全IK/全局Top1重跑；唯一严格验收watcher4480。旧v19 GUI37768已验证身份后主动停止，日志保留，不是自然失败；旧watcher42784和v21 GUI44276/watcher27380均停止。Native4052的既有自适应4轮/12轮参数对照仍为诊断，第一至第六轮未连接69/134/147/156/157/152，不能当改善或最终结果。ACTIVE未改，没有新完整无碰撞final。

v20诊断结论：四轮自适应后2898参考点，全部2400源点保留；第11/12轮均138未连接，原站点最大TCP偏移仍49.291772mm，但最大原结点关节步升至179.99256度，劣于v19/v22的48.595535度。因此未采用此参考，Native4052在guide checkpoint完成后主动停止，retired_unhelpful_adaptive20.json与comparison_decision.json留档，不进入其APF、不发布。当前仅v22真实MainWindow21232和严格watcher4480在运行；v22已21处局部连接verified，未完成整程。

### 2026-10-18 小缺口工艺投影v25与授权大幅调姿v26/v27（实场尚未验收）
v22实际仍停滞2432-2434，不能宣称修复；38处局部verified不是整条安全。相同已调姿TCP的全逆解分支诊断（postguide_branch_probe23）19200候选/2400点，直接[-pi,pi]典型区间结果有177.29度跳变；按实际URDF六joint均continuous的特殊模型做显式turn提升，代价118.46到118.22，最大步48.60到48.66度，没有实质改善，未采用。FK同姿态误差<1e-6m/rad，2400节点无碰撞仅是单点诊断，不是运动证书，也不改变原始输入全IK/Top1图。
v25仅三个APF私有源/头/测试：原始小缺口插值优先，失败时可对缺失内部站点使用既有喷向/源点覆盖投影；固定前后前沿不动。投影失败/NaN/越限/原始角差改变>.35rad直接拒绝，原raw turn保留，每次raw/投影尝试共享原16次预算；补边和整条全边完整验证。旧重叠前沿优先，防止新增缺口预算抢占旧成功接缝。新增投影恢复流形、污染副本/错误turn拒绝、预算耗尽不得调用投影等回归。Release/Debug主程序、Native和相关测试构建成功，各四项领域回归通过，全部冻结SDK DLL hash保留；正常CMake已恢复ON且无注入。隔离bin=ryh1-projected-gap-bin，源hash与备份before_projected_gap25、build_projected25*.log在v19/output。无公开API/SDK/依赖改变。
重新核对用户已授权“允许大幅调整姿态，只要仍能喷涂内表面且位置尽量不变”：原inner_surface的max_surface_target_angle_deg=20还限制相对指定参考落点方向，单独放宽到60做不可变job _g3stitch_wide_aim26；实际命中内表面、原61度入射角、全部2400原站点、100/150mm位置范围、碰撞模型/场景变换不变，相关依赖FNV和静态SHA重建。原69未连接降至14（同49.291772mm参考最大偏移、48.595535度最大关节步），这是参考连接预检查改善，不是最终安全。Native27584仅诊断，原全IK/全局Top1保持不变。
新正式job _g3stitch_wide27结合v25库和60度授权调姿配置，真实MainWindow29556从原ryh1/指定场景重新全流程，唯一严格watcher5080。v22旧GUI21232/watcher4480核对身份后停止，记录retired_for_authorized_wide27.json；不是自然失败，未发布结果。另发现被旧交接误记已停止的v16孤儿Native34028仍运行2小时以上，核对完整命令属于_smooth_reference且仍在2226附近后已停止，retired_orphan_native16_34028.json留档。用户独立运行的RSW GUI29136未操作。当前ACTIVE仍旧验收任务，未生成本次完整无碰撞final。


### 2026-10-18 v27 实场连接进展与现有连接候选诊断 v29（未验收）
v27真实MainWindow29556初检35个碰撞/形状区间，明确12处局部修复verified；现停中段加密索引6187-6204继续完整搜索，节点索引不是原始站点进度。此后尚无QP或整条成功。抽查59个日志停滞状态（日志舍入角度）实际状态均无碰撞/越限，其中1个以自身TCP为参考的工艺检查未通过；该诊断没有正确的原参考对应，不能用作完整连接/工艺证书。证据在v27/output/stall_diagnostic_28。
冗余v26 Native27584实际推进到与原窗口相同区域，核对完整进程命令后主动停止，留档retired_redundant_native26.json；不采用其路径，原窗口、唯一watcher5080及用户窗口29136未操作。
新建不可变v27_connections29诊断，仅guidance_connection_passes由1改3，guidance_adaptive_passes仍0；启用已有连接失败附近的pitch/azimuth/position候选扩展，原全IK/全局Top1与全部2400源点、场景/几何、60度落点方向/61度入射、100/150mm和碰撞门禁均不变。只生成调姿guide checkpoint后主动停止，避免重复APF；不是最终结果，不发布或改变ACTIVE。配置和静态hash经select_explicit_job核对。没有新增C++/公开API/SDK/依赖改动。
v25相对v18的完整三个私有文件补丁已存v19/output/APF_projected_bounded_gap25_complete.patch，源CRLF/hash再次核对。旧v22局部补丁保留，不冒充包含v25。


### 2026-10-18 低余量喷涂APF近距离排斥补充场 v30（构建/验收中）
v27同一中段仍在第二组锚点搜索，12处实际verified，未QP。核对APF原80mm排斥下限与本次0.1mm软余量差异，在狭窄工艺走廊可能令排斥与位置跟踪互相平衡；这是待实场验证的因素，不是已证明根因。
仅改领域私有ApfLocalPlanner.cpp/.h、CdfQpTrajectoryRepair.cpp和既有ApfLocalPlannerTests.cpp：在具有工艺clearance且0<配置余量<=1mm时，新增一组近距离普通双向/切向场，作用半径max(5mm,5*余量)，之后保留全部原普通、几何和大角度场。其余规划原次序/半径不变。只改变势场力的提议，硬碰撞、工艺、原站点、走廊、限位和固定端点门禁不变。日志增加实际势场作用半径，与验收安全距离明确区分。新场纳入既有已验证前沿拼接，拼接仍全边重验。
新增功能回归：圆障碍和其上方5mm窄缝，在0.1mm余量下生成同点数/固定端点/原turn路径，逐段密采无碰撞；oracle拒绝所有运动时不得返回路径。事前四源备份、CRLF和hash在v27/output/before_short_range30。独立Release/Debug bin=ryh1-short-range-bin，保留v25正式运行不覆盖；构建和测试尚未完成，没有新最终路径或证书。无公开API/SDK/依赖变动。


v30后续核对：Release/Debug主程序、Native和受影响测试目标均构建成功，两配置四项领域回归全部通过（Debug APF等总39.08秒）；新窄缝正例、拒绝运动反例通过。冻结SDK DLL哈希两配置与v25全部一致，四源CRLF核对通过，差异存v27/output/APF_short_range30_change.patch。正常CMake恢复流程执行中，独立bin=ryh1-short-range-bin。
v29三轮参数诊断完成，仍14未连接，2400点最大参考偏移49.29mm、最大步48.60度未改善；只有10个站点选择改变（最大39.25度），未采用，guide checkpoint后自动停止，未APF/未发布。证据comparison_decision.json。
v30真实MainWindow10820在Release四项通过后启动，Debug同时完成；唯一严格watcher现6636（原37996的构建报告等待路径错误，已停止更正，未验收或发布任何结果）。新正式job为v27名加_short30；配置ryh1-cfg30，所有输入profile同v27不变。旧v27原窗口29556及watcher5080核对命令后主动停止，retired_for_short30.json留档；并非自然失败或安全结果，用户窗口29136未操作。当前已完成原始全IK/原Top1及2400点Cartesian continuation，初始12330加密点正在全程扫描；未有完整APF/QP结果，ACTIVE仍未变。


v30实际只增加普通方向场的5mm尝试，普通14场仍未通过同一中段，后续几何/大角度场又使用80mm，尚不能检验对长喷枪入口姿态族的假设。v31仅进一步将同一5mm补充范围覆盖全部原方向/几何/大角度场，完整原80mm全场仍在其后保留；所有状态/运动/工艺/源站点/锚点门禁不变。只再改ApfLocalPlanner.cpp一行预算和注释，事前备份ApfLocalPlanner_before_all_short31.cpp，四源完整差异存v27/output/APF_all_short31_change.patch。
v31 Release主程序、Native和受影响测试构建成功，四项领域回归全部通过（2.70秒）；Debug构建与四项待结束。独立bin=ryh1-all-short-bin；新真实MainWindow12100重做原输入/原全IK/全局Top1，正式job为v27名加_allshort31，配置ryh1-cfg31，唯一严格watcher31036同样等待两配置构建标记及完整GUI结果才验收。v30旧窗口10820/watcher6636核对身份后主动停止并留档retired_for_allshort31.json；不是自然失败或安全结果。当前未有最终APF/QP结果、未发布final或更改ACTIVE，用户窗口29136不动。


v31最终构建核对：Release/Debug主程序、Native及相关测试均构建通过，两配置各四项领域回归全部通过（Release2.70秒，Debug46.47秒）。两配置全部冻结SDK DLL与v30基线一致；正常CMake已恢复无CMAKE_PROJECT_INCLUDE且Copy_RuntimeFor_RobotQtViewer=ON。当前唯一正式MainWindow12100与watcher31036继续相同原输入/场景/profile重算，仍在Cartesian continuation；最终碰撞/工艺/覆盖/程序和播放验收尚未发生，不能当已成功路径。


### 2026-10-18 低余量大角度避障先尝试宽锚点窗口 v32（实际验收中）
v31几何场也使用5mm排斥后，窄关节范围的首组锚点仍在中段6187-6204停滞，不能宣称力场半径已解决。检查发现原先60/120/240mm提前锚点分别只开放0.25/0.45/1.75rad连续关节padding，大角度场要等最后一级才真正开放。v32仅在明确>=125mm连接走廊且APF总余量<=1mm的喷涂模式，把原六个窗口的scale顺序由0,1,2,0,1,2改2,0,1,2,0,1；全部原physical/knot窗口保留，所有碰撞/工艺/源站点/走廊/限位门禁不变。仅再改CdfQpTrajectoryRepair.cpp及注释，无新增API/SDK/依赖；事前备份CdfQpTrajectoryRepair_before_anchor32.cpp，四源完整差异APF_anchor_first32_change.patch。
v32 Release主程序、Native与相关测试构建成功，四项领域回归全部通过（2.69秒）；Debug构建测试继续。独立bin=ryh1-anchor-first-bin，真实MainWindow44304从原ryh1/指定场景重算原全IK/全局Top1/CDF；job为v27名加_anchor32，配置ryh1-cfg32，唯一严格watcher39084等待两配置完成及真实GUI全部阶段后才验收。v31旧窗口12100/watcher31036核对身份后主动停止并留档retired_for_anchor32.json；未采用不完整路径。当前无最终无碰撞结果，ACTIVE不变，用户窗口29136未操作。


### 2026-10-18 v32双配置完成与开口内部调姿通道v39（实场未验收）
v32 Release/Debug主程序、Native和受影响测试均已构建成功，两配置四项领域回归全通过（2.69秒/49.01秒），全部冻结SDK DLL哈希不变，正常CMake恢复完成。宽锚点先行仍在6187-6204中段停滞，不能宣称修复；2026-10-18 02:33核对完整进程命令后主动停止原GUI44304/watcher39084，留档retired_for_channel39.json。不是自然失败，不是安全结果。
本轮没有再改C++、SDK、公共API或依赖。外部诊断在同一新场景实际FK/IK/完整RobotObject Exact检测器上进行：保持位置的姿态平滑609提议/520单点安全，相邻最大关节步48.60降33.61度，但抽样仍6条连接碰撞，未采用为最终路径。进一步比较双向倾角1680提议/656安全、缩短喷距1008/507安全，以及8个困难站点的倾角/方位/喷距1200/239安全。均只是状态提议，不是路径证书。
将这些实际单点安全候选作为原Top1之后的几何参考，局部DP按原turn差和小位置偏移代价选取；对所选候选弦仅做0.02rad抽样反馈。该辅助候选图不是原始全IK分层图，不修改原图或碰撞删边。第一轮99个源站点姿态/位置有变，最大相邻关节步24.23度，中部原1210/1214/1234/1238四条直接弦抽样已无碰撞；947/949两条仍需APF（不得把抽样当连续认证）。局部源站点偏移最大95mm，保留全部2400源站点及原起终位姿；原100mm源点/150mm连接、喷线命中内表面/60度参考方向/61度入射、0.1mm软余量等门禁不变。
新不可变job为ryh1_86f5af28c9d6_scene_b0b303aab044_g3stitch_wide27_channel39；新参考输入文件、profile FNV及静态SHA已更新并通过select_explicit_job核对。仍用经过双配置测试的v32隔离运行库ryh1-anchor-first-bin，不复用旧安全证书。真实MainWindow14068从原ryh1与指定ABB4600-burnner场景重新全IK/原全局Top1（523.623345047）/APF/单轮CDF-QP；唯一严格watcher47636等真实四阶段导出及独立完整复验/2400源点覆盖/主窗口播放通过再发布。当前没有完整无碰撞final，ACTIVE未改，用户自己的RSW窗口29136未操作。
诊断/候选选择/启动脚本和所有结果位于v27/output下的barrel_diagnostic33、smooth_diagnostic34、insertion_diagnostic35、inward_diagnostic36、rim_channel37、channel_refinement38及launch_channel39.py。只用于当前输入的安全姿态提议，不把旧ryh结果替代新输入。


v39实际APF阶段进展（2026-10-18 02:46，未最终验收）：真实MainWindow14068全IK/原Top1完成，调姿预检查未连接14降9；最大源点位移95mm、最大关节步24.228793度。Cartesian连续化保留全部2400源构型，2386边连续化、13边交APF、12082规划结点，固定位置调姿50降14次。12193加密点初检30个碰撞/形状区间；328.430秒进入整条APF检查，329.824秒通过门禁并开始安全窗口平滑。源码核对此日志仅在全段碰撞数为0且参考约束通过后出现，因此可确认APF阶段完整门禁已通过，但不能当最终CDF证书。目前第6/14次APF平滑（7种尺度两遍），后续仍单轮QP及最终独立验收。
额外0.0001rad喷向诊断发现原始直接弦1234附近入射角短暂越61度，说明粗采无碰撞不等于喷向合格；v39实际APF已自行处理，未放宽门禁。后续重复候选反馈诊断41已核对身份后主动停止，retired_redundant_diagnostic41.json留档，不采用其未完成候选。当前仅v39主窗口和逻辑唯一watcher47636（Windows venv另有实际Python子进程39404）运行；用户窗口29136未操作。v39/output/live_progress.json由write_live_progress.py生成，便于继续查看，final尚未发布，ACTIVE未变。


### 2026-10-18 v39最终验收与交付完成
实际MainWindow14068原始ryh1/ABB4600-burnner全IK共19200候选，原全局Top1代价523.623345046679，APF/单轮QP/安全平滑/减点完成，主窗口规划3435.110秒。12193加密点减为4221执行点；严格自适应检查发现17段需修补，其中14个平滑脉冲修补覆盖这些段，整路径重新认证。独立实际导出关节角0.0001rad密检2857936状态，碰撞/喷向/限位/离散速度加速度违规全0。最小节点距0.100517989mm，导出舍入扣减后连续间距保守下界0.009889816mm，不代表10mm或实测全程最小值。2400原站点覆盖通过，最大轴向1.996797322mm，站点最大位置99.981077739mm/RMS24.736899146mm，连接最大102.997985730mm，均在授权100/150mm范围。端点位置误差7.595184e-7m；时间参数化时长1027.596019秒。
自动验收首次因watcher默认GBK读取UTF8报告退出，只将该任务watcher改为utf-8-sig后续验。独立验证已成功后，复制GUI配置触发MAX_PATH；没有重算轨迹，任务内resume_verified_channel39.py重新校验输入/引擎/实际GUI导出hash、独立证书和全部站点覆盖，并用C:/b/ryh1-play39短配置继续原窗口录像。原MainWindow播放4221点全部检查，distancePassed/allPointsChecked/finished均true。随后正式发布本job/output/final、runtime.json、completed.json及ACTIVE。cached显式scene/job入口--no-view --no-record复验exit0，未重新计算。
新增Freeform_APF_QP/run_ryh1_burnner.cmd显式查看本次新场景结果，RYH1_BURNNER_RESULT.md说明算法、精确偏差与边界；output/delivery_manifest.json冻结最终文件sha/大小、原输入/场景与当前四私有源hash。当前源hash与v32双配置已构建/各4项领域测试通过时一致，SDK依赖未变；本次仅任务外部验收/启动脚本及文档调整，无新C++/公共API/依赖变化。
限制明确：安全结论仅ABB完整连杆含喷枪对A的关节插补。默认自碰撞器最后帧仍报Link6/Link5重叠，未过滤或声称解决。FANUC LS仅序列化核验，UFRAME2/UTOOL1/MoveL/CNT100未在目标工作站认证，110对点距<2mm、最小0.0273mm仍存在。QP只知执行一轮及五级回退，现有报告无acceptedQpSteps，不把全部平滑改善归因于QP。结果图已实际查看，工件右端仍有局部弯曲，未声称形状完全恢复或全局连续光滑/时间最优。


### 2026-10-19 ryh2 位置优先规划（执行中，未验收）
用户指定桌面ryh2.txt和同ABB4600-burnner场景，轨迹2400点，源SHA32d89774597ded44a7e11d98910550da2189bcedaf339cb7ce1f7d9ba626b50d。原法向姿态与ryh1一致，点位置沿法向约90mm变化，不能复用旧路径/证书。新不可变任务ryh2_32d89774597d_scene_b0b303aab044_pos30：原末端直接全IK19200候选、全局Top1代价510.2817922777992；原图不碰撞删边。后置仅采用旧已验收姿态作为提议，参考位置取真实FK以消除旧位置偏移，所有新位置/姿态重新实际IK及Exact完整喷枪对A检查。提高位置权重到32，源点上限先收紧30mm、连接仍150mm，60度目标方向/61度入射/2mm轴向覆盖/0.1mm软余量保持。
沿用冻结v32已双配置构建及各4项测试通过库，全部运行文件SHA重新校验；无C++/SDK/API/依赖改变。实际MainWindow30604从原ryh2重新全IK/Top1/生产APF单轮QP，唯一watcher33748，独立检验和原窗口播放通过后才发布，ACTIVE仍旧ryh1。新外部脚本在Freeform_APF_QP/ryh2_tools，完整结果尚未产生。验收脚本已提前指定UTF8及短录制配置C:/b/ryh2-play30。

ryh2首次pos30实际MainWindow30604在333.377秒因“原始站点12无安全喷涂姿态”失败，watcher按预期拒绝发布，未覆盖旧final/ACTIVE。原Top1实际节点检查2400点中900节点碰撞；端点各约50.65mm无碰撞。针对第12点891个实际模型IK/完整Exact碰撞/喷向探测中29个单点通过；原位置反向喷向另一内壁可通过，未作为首选；沿横向向内移动40mm并调方位可保持原喷涂一侧。不是整条路径证书，也不证明30mm内不存在可行解。
新不可变pos60任务只将源站点上限从30增60mm（用户已有100mm源点/150mm连接授权），位置权重32、2400源站点和工艺/碰撞硬门禁不变；真实MainWindow24760及唯一watcher20552从原ryh2重新全IK/全局Top1/生产服务。目前仅单点姿态准备，2319/2400旧姿态提议经新位置实际复验通过（663横向修补），尚无完整APF/QP结果。诊断与变体脚本ryh2_tools/probe_station.py、variant.py，未修改C++/SDK/依赖。

2026-10-19 ryh2补充姿态通道：pos60普通候选仍站点12失败，未发布。外部probe_channel.py实际新场景检查31200姿态提议，其中24525单点通过、覆盖2399源站点；station1499补充567提议又获得36个有效状态（包含保持原位置的解）。未采用station12诊断中的azimuth180反向内壁候选。select_channel.py仅对原Top1之后的安全调姿提议按原turn关节差/横向偏移连续性筛选，不改变原全IK图或删其边。新不可变pos60_channel1参考2400点，最大源点偏移50mm、RMS11.0943mm、最大原站点关节步49.5617度；这些仅单点/参考指标。
真实MainWindow42260+唯一watcher32504重新原ryh2全IK/原全局Top1，通道2400/2400复验通过，连接预检9未连接；Cartesian连续化后11266规划点，APF在243.256秒整条门禁通过并开始安全窗口平滑，目前12/14。仍未QP/最终认证/独立密检/播放验收，不发布final/ACTIVE。finish_gui_run.py本任务provenance中的raw ryh1纠正为raw ryh2，仅文字；原运行库/SDK/C++未变。ryh2_tools/deliver.py已准备但必须所有严格验证通过才可运行。

ryh2 pos60_channel1运行继续（MainWindow42260/watcher32504）：原APF整程通过，14次APF安全平滑、单轮QP（五档line search，报告不含accepted步数，不宣称QP本身改善全部形状）、QP后14次平滑、参考形状修整和时间参数化完成。11266规划点经1.5mm/.75deg容差及碰撞检查减到4536点。严格连续认证首遍耗时1717秒，发现53个未通过碰撞/喷向/10微米保守门槛的区间，不能简单称53个实际碰撞；48个安全窗口正弦平方脉冲修补覆盖全部这些区间，10:14第二遍全程重验到1500/4536，尚未最终通过。此处运行明显比旧ryh1慢，不能承诺分钟级结束。实际输出尚无完整final；独立0.0001rad密检、全部2400源站点复验、原窗口播放和导出序列核验仍需自动watcher执行并成功后才发布。
外部8个ryh2_tools脚本语法编译检查通过；本任务没有新C++/SDK/API/依赖修改，旧用户改动保留。deliver.py包含最终证书和原窗口播放硬检查，在所有检查通过前不得运行或创建ryh2_result；run_ryh2_burnner.cmd也由其最后生成，旧run_ryh1_burnner.cmd和旧已验证final不改。新结果目前仍未交付。


### 2026-10-19 ryh2 最终验收与交付完成
任务 ryh2_32d89774597d_scene_b0b303aab044_pos60_channel1 已完成。实际原MainWindow42260从原ryh2的2400个末端站点完成全逆解19200候选，原全连接图全局Top-1代价510.2817922777992；原图不作碰撞删边。后置横向移位与调姿候选、生产APF、单轮CDF/QP、安全平滑与减点完成，11266规划点减至4536执行点。主程序耗时6393.808秒，QP线性求解约8.6秒，主要耗时为安全平滑及连续认证；报告没有acceptedQpSteps，不将全部改善归因于QP。
连续认证首遍53个未通过区间经48次局部正弦平方脉冲修补后，第二遍全程通过。独立实际导出文件密检2736949状态，碰撞/喷向/限位/离散速度与加速度违规全部为0；2400原站点覆盖通过，最大位置偏差59.989840mm、RMS22.270650mm，端点位置/姿态误差2.2032245e-8m/1.8545997e-8rad。节点最小距离0.100157419mm，扣除导出舍入后的连续距离保守下界0.009876940mm。总时间参数化1034.852102秒，最大执行点关节步20.042914度。原MainWindow播放finished/distancePassed/allPointsChecked均true，4536点0碰撞，302可视距离帧无缺失。
完整结果在Freeform_APF_QP/runs/ryh2_32d89774597d_scene_b0b303aab044_pos60_channel1/output/final；便捷交付Freeform_APF_QP/ryh2_result，含关节角TXT、11111格式TCP、FREEFORM.LS、原始/APF/最终分图、距离图及动画。run_ryh2_burnner.cmd显式绑定新输入/场景/任务；缓存入口--no-view --no-record复验exit0，无重新计算。旧ryh1入口及结果保留。
安全结论仅完整ABB4600含长喷枪对A.STL的关节插补；未声明解决原场景Link6/Link5自碰撞重叠。最小余量很小，不代表10mm安全距离。FANUC使用UFRAME2/UTOOL1，序列化已核验，目标控制器编译和直线/CNT插补仍未验收；33对输出点间距低于2mm，最小导出点距0.061327mm。图中仍有局部避障弯曲，不宣称完全贴合、无折角或全局平滑最优。本轮无新C++/SDK/API/依赖修改，沿用既有v32双配置构建及各4项领域回归通过的冻结库；仅外部脚本、配置和文档更新，交付文件SHA核对通过。


### 2026-10-20 默认A.STL场景与删除恢复缺陷（实施中）
默认Qt启动配置切换为ABB4600-Aburnner.sys.json，保留用户已有机器人/工件位姿及轨迹。默认碰撞目标改为现有A对象，RobotObject优先，保留旧检测器ID兼容已有轨迹脚本。发现ensureCollisionSetup在工件缺失时自动push burnner RobotDesc，导致删除另存后在MotionPlanning初始化时复活；在领域服务移除隐式导入，缺失时报错不改变文档。ProjectScene喷涂射线测量扩展为STL对象，沿实际TCP+Z求最近正向三角形命中，应用模型单位和实时对象变换。后续构建/领域回归/原窗口检查及保存重开验证。事前备份C:/b/scene-A-fix-20261020，保留既有工作区修改，不触碰冻结脚本运行库。


### 2026-10-20 默认A.STL场景与删除恢复缺陷（完成验收）
Qt默认启动改为config/projects/ABB4600-Aburnner.sys.json；所给场景的机器人、工件位姿、毫米比例及完整轨迹扩展经JSON逐字段比较保持不变，仅对象sourcePath改为项目内data/Spray420/A.STL并增加ABB4600→A的Exact RobotObject检测器。A.STL从用户桌面同名文件复制，SHA一致。内部检测器ID cdf_abb4600_burnner_detector保留以兼容既有保存/脚本，显示名为CDF ABB4600-A.STL detector。Motion Planning默认目标A，对象优先，播放最近距离使用此独立检测快照。
领域服务ensureCollisionSetup移除缺失工件时自动push burnner RobotDesc的行为；缺失时报cdf_obstacle_missing且不改文档，不再隐式恢复删除的几何。旧场景已存在的URDF目标和显式RobotObject检测器仍兼容，既有参数字段保留，无新增公共API签名或SDK依赖。ProjectScene喷涂测量新增STL对象分支，CPU三角形应用AssetCore单位矩阵及实时对象位姿，沿实际TCP+Z取最近正向命中，原双面法向与带符号入射角规则保留；无命中返回无效，不伪造数值。喷涂导出和图标题更新为A.STL。
CMake配置成功，Release/Debug主程序与受影响领域测试均构建通过；SprayGuidance回归两配置通过（0.48s/2.45s），包含A优先于legacy URDF、删除保存重开、工件全缺失但显式提供旧URDF路径也不导入/不改变文档等检查。测试夹具最初缺名称、后因新增临时文件未清理而失败，均仅修正夹具并最终通过，未放宽业务校验。
两配置均在真实MainWindow默认启动场景中，使用12点调试轨迹完成动态播放、全部12点距离查询、最近距离TXT/折线图及喷涂距离/角度图检查，全部通过；独立读取原A.STL并按实际世界TCP求交，距离误差1.750851e-8m，角度误差1.897615e-5度。Release真实窗口额外执行缺工件场景加载→另存→再打开→再另存，两个保存文件均仅ABB4600，工件为空，无burnner复活。
运行程序C:/b/rs105-merge/Release/bin/RobotQtViewerrx64.exe（Debug同目录配置下RobotQtViewerdx64.exe）。两配置部署场景与源码SHA一致；证据、事前备份、构建/测试日志、真实窗口报告/图与修改文件SHA清单在C:/b/scene-A-fix-20261020。既有用户ToolSetup、PlaybackWindowProfile等修改保留，冻结Freeform_APF_QP脚本运行库未动。Debug链接仍有既有OMPL缺PDB警告，不影响构建运行。本次未重新规划或重新认证此前交付轨迹。


### 2026-10-20 A.STL部署路径缺失黑屏（修复中）
用户实际运行外层build/Release/bin，存在旧data目录但没有新data/Spray420/A.STL；原MainWindow复现Assimp找不到该文件、ok=false。此前C:/b/rs105-merge没有本地data目录，main的源data回退使验证通过，遗漏了真实部署data目录的分支。改为A.STL与ABB4600-Aburnner.sys.json同目录发布，场景使用A.STL相对路径；保留原data/Spray420/A.STL兼容此前保存的场景。CMake将仅POST_BUILD复制配置改为RobotQtViewerRuntimeConfig依赖目标，每次增量构建也同步配置和场景资源，不创建不完整data根、不覆盖显式DATA_ROOT。将检查两种data布局的真实原窗口及重复构建部署。


### 2026-10-20 A.STL资源部署黑屏（完成修复）
实际用户EXE为外层build/Release/bin/RobotQtViewerrx64.exe；原窗口复现日志明确报Assimp failed to load model: data/Spray420/A.STL，场景初始化ok=false。其本地data根存在但缺新增文件，源data回退不会启用；此前C:/b测试data根不存在，故未覆盖该部署分支。本次将A.STL同SHA放入源码config/projects，与默认场景同目录；默认场景sourcePath恢复为A.STL。原data/Spray420/A.STL保留，另给实际build Release/Debug已有data/Spray420补同文件，兼容此前保存的旧路径；不建立不完整的新data根。
RobotQtViewer/CMakeLists.txt将POST_BUILD复制配置改为RobotQtViewerRuntimeConfig目标依赖，每次构建均复制config及场景内资源，增量无重链接也部署。C:/b与实际用户build均CMake配置成功，Release主目标构建成功，实际用户运行中的EXE未覆盖；仅执行用户build运行配置目标。Debug运行配置部署与重复Release增量部署通过。
验证使用实际用户EXE、实际原MainWindow：默认启动及打开源码新场景均ok=true且robots=1/objects=1/detectors=2；此前data/Spray420/A.STL旧路径场景也恢复。C:/b Debug原窗口打开新场景同样通过。三种场景均真实截图检查，非只判断进程返回值。C:/b Release12点播放、最近距离图、喷涂距离/角度图继续通过。配置及A.STL三处部署SHA一致；完整证据/事前备份在C:/b/scene-A-deploy-fix-20261020。只修改配置部署与资源位置，无运动学/碰撞判据/APF/QP算法变化，无新公共API或依赖。


### 2026-10-28 1.0.6 基础能力升级与 GA/APF/CDF 流程修复（实施中）
目标：保留 A 已有曲面、标定、后处理、GPU 膜厚和 FANUC 无初始轨迹场景，合入 12/1.0.6 的 SDK、整段运动校验、模型环境和构建/测试治理。
范围：cmake/包配置、PrebuiltPackages 的 Common/Core/Platform、ViewerCore/Qt 环境适配、ProjectMotionPlanning 及工作台。现有 main 分支有大量已暂存/未暂存/未跟踪业务变更，不重置；原件和补丁在外层 output/upgrade106_20261028/before。
不变量：检测器绑定当前机器人/实际工件且不隐式复活场景对象；GA 采用 RSW 默认参数，安全控制点经 APF 连接后才可选 CDF；失败/取消不得发布为无碰撞成功；模型环境仅为背景。用户 1.txt 只读。
资源：data/Desktop/environments/factory-detailed 与 data/Desktop/MLRobotUBO.*，需同步公共 shader include 并保持现有业务 shader 兼容。
验证：独立短目录 CMake 配置，Release/Debug 主程序及领域测试；新增接口/环境真实 GL 回归、检测器/距离绘图回归；真实 1.txt 的 GA→APF→可选 CDF、结果验证和日志。实际失败须记录，不能借用上一轮结果。


### 2026-10-28 1.0.6 合入与规划流程修复（完成基础验证）
已在本源码合入 1.0.6 SDK/整段保守运动接口、真实 glTF 厂房环境及构建/测试治理；RSW 业务能力和本轮开始时的 FANUC 无初始轨迹 JSON 保留。检测器按当前机器人/实际工件绑定并识别 selection set；最近距离图支持直接查询关节轨迹。
工作台调用新增领域 GaApfCdfPipeline：实际保存 TCP、RSW 原参数 GA 安全点、APF 点间采样与独立回放、可选 CDF；失败/取消不发布半成品。修复 GA 内部候选数组未初始化崩溃、导入后按钮状态，以及加密 CDF 重新计时时的笛卡尔时间映射错误；新增回归确认真正接受 CDF。无现有 API 重命名或新增第三方依赖。
C:/b/rs106-20261028 的 Release/Debug 最终全目标构建通过；Release 71/71 全量回归通过，Debug 13/13 受影响回归通过。Debug 全量在旧大模型 CDF 查询长用例处主动停止，不称为全量通过；同项 Release 通过。并行测试占用 DLL 导致的一次 Debug 部署失败，在退出测试后完整重建消除。
两配置原生及原 MainWindow 的 3 源点短轨迹均接受 GA/APF/CDF，最终 5 点，距离全部有效且无碰撞；Release 关闭 CDF 的流程也通过。模型环境真实 OpenGL 两配置通过，厂房实际截图已检查。SDK 504 个参考文件与 1.0.6 SHA 一致；修改源码 CRLF 检查通过。
用户 1.txt 原生及真实 MainWindow 均完成实际失败测试：13 个源点，GA 单点 180 秒预算耗尽，碰撞/挡板拒绝，未找到全部安全控制点，因此 APF/CDF 未启动、最终导出禁用；没有完整成功轨迹或连续无碰撞认证。原文件 SHA 不变。GA/APF/CDF 采样门禁不等同于新 SDK 保守运动证书；厂房只作显示背景。
详见 docs/upgrade_1_0_6_integration_20261028.md；备份、修改/资源 SHA 清单和全部证据在外层 output/upgrade106_20261028。运行更新程序请用 C:/b/rs106-20261028/Release/bin/RobotQtViewerrx64.exe，原用户 build 旧窗口未替换。


### 2026-10-28 用户指定 GA 表面球冠与渐进变半径（实施中）
本轮按用户要求修正 GA→APF→CDF 工作台：UI 输入原始喷距（默认100mm），球心 S=P+d*原始TCP+Z，半径 d、法向半角80度、均匀面积随机5000候选；第3/4/5轮仍无安全姿态才开放±30/50/80%原始喷距。原球心与姿态参考不可随结果/重新计时漂移；后续阶段保持实际开放的范围。真实碰撞、安装工具和虚拟挡板检查继续生效，失败不能发布成功。现有大量重叠改动保留，事前副本在外层output/ga-surface-20261028/before。所有语义由ProjectMotionPlanning拥有，Qt只收集喷距。计划涉及领域流程/已有搜索/工作台/回归约10文件，不新增第三方依赖。验证球冠均匀分布/映射/分轮范围/安全父代，以及Release/Debug受影响构建测试和真实1.txt；明确区分搜索未完成与无解。


### 2026-10-28 GA球冠搜索实现与RSW差异定位（已实现，验证边界已记录）
A新增原始喷距UI输入，固定S=P+d*n、80度、5000均匀面积初始池及安全父代进化；3/4/5轮无安全时开放±30/50/80%，原始参考与半径范围传过APF/CDF及重新计时。取消工作台单点180秒限时，默认0无限时，评估上限与取消保留。Release受影响主程序/工具/测试最终构建部署通过，7/7领域回归；真实MainWindow以100mm接受3源点GA/APF/CDF，5点距离均有效无碰撞，导出可用。跨工作台4/4通过；Debug构建通过，6/7回归通过，新增不可能安全壳体夹具的ExternalTrajectoryEvaluation达CTest900秒超时，不称全通过。
1.txt原生100mm实际完成5000池+8轮、末点约679秒21976次仍无安全，验证进程主动停止，不是无解证明，未进入APF/CDF。用户转问RSW差异后，单变量对照定位TCP：A默认yaw约0度，RSW成功保存场景约180度；只改测试副本yaw使原始安全点1/13变7/13，与RSW一致。当前A原生程序复核RSW已知50点轨迹，yaw0报spray_target_error、yaw180全部采样通过。另确认A轴转开关默认false而Agent显式true，以及安全点重搜、进化顺序、后续喷距范围等不同。RSW默认JSON也约0度，不能冒认历史成功场景为默认配置。正式场景与1.txt未改。详见docs/ga_surface_search_20261028.md与docs/ga_rsw_comparison_20261028.md；证据/备份/对照在外层output/ga-surface-20261028。


### 2026-10-28 按RSW对齐GA并重新验证1.txt（实施中）
用户明确要求正式TCP yaw=180度、开启轴转、已安全点不重搜、保留原固定半径24后代并额外演化变半径后代、GA后固定选定逐点喷距。领域层恢复RSW搜索调度并保留取消单点超时；原始球心/法向参考不可漂移，实际碰撞/工具/虚拟挡板门禁保留。改动约7个源码/配置文件，无新依赖；源码与场景备份在外层output/ga-rsw-align-20261028/before。验证固定距离传递/重新计时、已安全点跳过与双种群完整轮次，Release/Debug受影响构建与实际100mm、原始1.txt的原生及UI流程；失败不得当作完成轨迹。


### 2026-10-28 RSW GA 对齐与原始1.txt验收完成
正式 FANUC 场景仅工具TCP yaw改为180度；GA启用喷射轴旋转，已安全控制点保留有效原解并跳过5000池重搜。恢复RSW每轮24个固定半径后代及随机序列，第三/四/五轮无安全时独立追加变半径后代，不消耗固定半径名额；单点0无限时、取消与131072评估上限保留。GA最终按实际FK锁定每个原始控制点喷距，APF/CDF/重新计时/独立回放沿用；修复原始球心检查误用选定喷距的缺陷。领域结果新增gaSelectedSprayDistances（米），无API重命名或新增第三方依赖。
原始桌面1.txt在100mm、真实挂载工具及虚拟挡板开启下，原生与真实MainWindow均完成GA→APF→CDF：13源点→2398 APF点→4795 CDF点，CDF实际接受、非回退。原生最终独立回放和4795点距离/工艺核查通过，最小节点距离1.347281mm，最大瞄准误差0.000995mm、喷距误差0.000988mm；13点喷距均锁定100mm。本输入未触发扩半径，扩半径完整轮次由实际模型回归验证。UI最终导出可用、最近距离图4795/4795有效、0碰撞、0无效，最小节点距离1.377186mm；窗口和图已实际检查，厂房显示正常。
Release/Debug受影响主程序、领域库和工具完整构建通过。最终Release领域7/7及跨工作台4/4通过；Debug六项CTest通过，综合测试首轮900秒超时位于不可能间隙夹具，夹具收紧为恰好216次完整进化预算后直接运行完整退出0，生产预算与安全判据未变。一次测试程序部署因运行窗口占用lib_coacd.dll失败，窗口退出后重建成功。保留初始失败记录，不覆盖用户运行窗口。
证据/备份/本轮差异/哈希清单在外层output/ga-rsw-align-20261028；详情docs/ga_rsw_alignment_20261028.md。运行程序C:/b/rs106-20261028/Release/bin/RobotQtViewerrx64.exe。源场景与Release/Debug部署SHA一致，1.txt SHA仍为23d5a3e1dbcb5d43b0e5ec8cade0588ef9a964973983932c4eac907b79cdae45。结论为实际模型采样碰撞/挡板/工艺门禁与独立回放通过，不是保守连续运动证书；未宣称连续加速度或控制器动力学认证。既有工作区改动保留，RSW与原始1.txt未改。


### 2026-10-28 用户VS2019旧build链接错误修复
用户实际打开外层build/RobotSimulator2026.sln，Release/x64报LNK1120。直接读取其RobotQtViewer.log定位LNK2019/LNK2001：validateProjectSceneEnvironment缺失。源码有实现且CMake已列入；dumpbin证实旧ProjectSceneEnvironment.obj（38291字节，2026-10-28 11:09）没有该符号，新构建对象有。合入源文件保留2026-10-26时间戳，旧build增量判断错误而复用旧对象。此前验收C:/b/rs106-20261028新构建未覆盖用户旧缓存。
已在用户原build定向Rebuild RobotViewerCore（Release/x64，不清理整个解决方案），随后cmake --build build --config Release --target RobotQtViewer --parallel 4完整构建通过；未改业务源码、CMake或调试配置。直接运行实际build/Release/bin/RobotQtViewerrx64.exe，从VS默认项目工作目录启动，加载部署场景，ok=true，保存真实视口截图并正常退出0。用户当前Release/x64链接故障已消除；未声称重建其旧build Debug配置。
证据在外层output/vs2019-link-fix-20261028：original-link-error.log、旧对象备份、core/viewer构建日志、vs-build-startup.log/png、diagnosis.json。若后续再次覆盖保留旧时间戳的源码，需对受影响项目“重新生成”以更新目标文件；本次无需重新写函数或取消环境功能。


### 2026-10-28 GA/APF速度与输出点预算（实施中）
目标：QP默认关闭；13源点最终不超过100节点、按原始区间均匀分配；在原有5000池/8轮、碰撞/挡板/工艺容差不变条件下优化计算。领域ProjectMotionPlanning拥有点预算与安全检查，Qt仅切换CDF；优先解耦输出节点与0.001rad安全采样、减少重复runtime FK和挡板全网格变换，随后量化GPU与CPU热点。现有main大量改动保留，事前源码与Git状态在外层output/ga-speed-20261028/before。验证Release/Debug受影响构建回归、原始1.txt100mm原生和真实UI，再部署实际外层build Release。用户后续明确100点为软目标，必要时自动增加节点并均衡区间，不因点数目标报失败；20秒为实测目标，不降低安全判据。无新依赖。


### 2026-10-28 GA/APF 加速与均匀约100点输出（验收完成）
按用户要求把 CDF/QP UI 和设置默认值改为关闭，保留手动勾选；用户随后明确 100 点仅为软目标，领域层不因超过目标点数报失败。将轨迹支持节点与0.001rad安全采样解耦，按原始区间均匀分配，必要时保留额外工艺细分并均衡区间；关闭流程中的盲目二次加密。GA 5000池/8轮/固定与变半径后代、实际工具/实体/挡板/奇异性/喷距/时间门禁均保留。
加速包括经实际模型验证的 POE FK/解析雅可比、CPU逆解回退与精确安全检查的独立场景线程池、精确距离/状态缓存、重复初值IK尝试复用、CPU挡板BVH与光线包含筛选，以及保留完整网格归一化的稀疏GPU评分和较大有界kernel批次。不同阶段仍新建场景独立回放，不跨阶段复用安全结论。领域新增可选preferredOutputWaypoints/worldJacobian，无公共API重命名和新第三方依赖；所有受影响依赖已重编译。
原始1.txt、100mm、正式FANUC挂载及虚拟挡板开启：最终原生24.121秒，用户实际外层build原MainWindow按钮24.235秒；13源点输出100点，12区间分成8或9子段（新增7或8点）。100点距离有效/0碰撞/0无效，最小节点距离0.233444mm；工艺和新的独立回放通过。最终并行/稀疏GPU结果与本轮第一版串行100点结果最大关节差0。显式开启CDF原生95.913秒，CDF实际接受、最终仍100点并通过独立回放；此前完整含CDF基线1134.35秒。约24秒接近20秒目标，不承诺固定20秒，不混淆关闭QP与开启QP的功能差异。
用户实际build Release主程序/原生工具及C:/b独立Release工具/领域测试、Debug主程序/工具均构建通过；Release领域7/7与实际build跨工作台4/4最终通过。Release/Debug GPU数值、解析雅可比验证及512组BVH/逐网格对照通过。Debug原MainWindow短轨迹3→100点、默认QP关闭、距离图及导出通过（152.487秒，测速使用Release）。未重复此前长达11分钟的Debug综合用例，不声称Debug全量通过。
首次新测试编译误用TransformDesc接口后已修正；外层build跨工作台初次因测试EXE未构建为Not Run，补建后发现旧用例假设QP默认开启，已改成默认关闭断言+显式选择QP，最终4/4通过，保留初始记录。源C++保持CRLF；大量既有改动保留，RSW/厂房data/正式场景及桌面1.txt未改，输入SHA仍23d5a3e1dbcb5d43b0e5ec8cade0588ef9a964973983932c4eac907b79cdae45。
本轮为细采样门禁和独立回放通过，不是保守连续运动证书。详见docs/ga_apf_speed_20261028.md；备份、限定本轮差异/哈希、构建/回归、分阶段计时、完整轨迹、真实UI与图证据在外层output/ga-speed-20261028。运行更新后的外层build/Release/bin/RobotQtViewerrx64.exe，VS2019使用Release/x64。

### 2026-10-28 用户 VS2019 MSB8066 配置并发修复
用户原外层 build 的 Release CollisionDetectorConfig.log 证实：多个工作台项目同时执行 --check-stamp-file，因源码/CMake 与 cmake.verify_globs 时间戳变化触发全局重新配置。并发配置争用 pinocchio 的 build/cmake/tmp-cxx-standard.cpp，并在 install_headers 的 REMOVE_RECURSE/复制之间发生竞争，导致 write_file/configure_file 失败，汇总为 MSB8066；错误指向的 CollisionDetectorConfig/CMakeLists.txt 不是语法错误根因。
在顶层 CMakeLists.txt 的最低版本声明之后、依赖准备与 project() 之前加每个 binary tree 独立的 file(LOCK ... GUARD PROCESS TIMEOUT 180)，串行保护本工程的配置期写入。相对本轮备份仅新增此锁块，保持 CRLF、原有用户改动、自动重新生成、Debug/Release 分离；无业务代码/API/依赖变化。
用户实际 build 重新配置、Release CollisionDetectorConfig 与 RobotQtViewer 构建及重复增量构建退出0；Debug CollisionDetectorConfig 构建退出0。刻意并发启动两次真实 CMake 配置，第二次在第一次活动期间没有进入 project() 输出，176次100ms观察均等待，两进程最终退出0。Release 实际主程序从 VS 默认项目工作目录启动，场景/厂房/机器人加载 ok=true，截图已检查，正常退出0。未重建 Debug 全部主程序或重跑轨迹性能测试，本轮修复仅涉及配置生成并发。
证据、事前 CMakeLists/cache/错误日志、两次并发日志、构建日志及启动截图在外层 output/vs2019-msb8066-20261028，摘要 diagnosis.json。VS 已打开旧工程时应接受重新加载修改后的项目，或重新打开外层 build/RobotSimulator2026.sln，再用 Release/x64 启动 RobotQtViewer。

### 2026-10-28 曲面规划子仓库新增功能合入（实施中）
当前main工作区干净；合入算法d241ed2、工作台cb97bf1的过渡点姿态/偏移方向解耦、上下独立法向与喷距及QSettings，算法层统一计算位置与spray_distance。虚拟挡板选择性吸收配准与诊断改动，保留本地几何检查及既有GPU/BVH；不替换依赖或测试管理。预计9个源/配置文件，保持CRLF，备份在外层output/freeform-update-20261028/before。验收使用用户原build的Release/Debug相关模块、主程序与曲面/挡板/工作台回归；无新依赖。


### 2026-10-28 曲面规划新增功能合入（验收完成）
已合入算法d241ed2与工作台cb97bf1的上下过渡点姿态/偏移方向解耦、法向开关、独立喷距及跟随模式、QSettings保存恢复，统一算法层位置与逐点spray_distance。选择性吸收挡板配准、孔口边缘与诊断行为，保留本地自交/无效输入检查和GPU/BVH，维护compat源与材料化实现一致。9个源/配置文件CRLF，无新依赖或API重命名。
用户原build的Release/Debug主程序、曲面模块和依赖均构建通过；同5项曲面/真实控制器UI/跨工作台回归在两配置均通过。UI用临时INI隔离验证100mm跟随、80.5/135mm自定义、关闭保留、取消、恢复跟随及重建后120mm全局喷距。专用C:/b构建VirtualBaffleGeometry通过，含512组BVH/完整网格对照。两配置主程序实际加载FANUC/厂房、视口ok=true、退出0并检查截图。
首次用户build因BuildExternalTrajectoryTests=OFF缺少VirtualBaffleTests目标报MSB1009；保留日志，改用已开启的专用构建验收挡板，用户选项未改。最终仅既有C4819和Debug OMPL缺PDB的LNK4099警告。未重复GA/APF/CDF完整性能测试；原1.txt哈希未变。详情docs/freeform_update_20261028.md，证据/备份在外层output/freeform-update-20261028。


### 2026-10-28 2400点轨迹分段/整条复测后的GA/APF修复（实施中）
基线输入SHA256 a4e3545993eca8891377f8059a927e8174e3b363646708dc84211721f26e95a7；200×12点、100mm、CDF关闭，143段通过，56段被默认±180°窗口排除J3>180°的合法解，6号段几何通过后未接重定时复核；整条原样2332/2400点有IK，总67.422秒，未进入GA/APF。基线证据外层output/freeform200_v2_20261028及freeform_whole_baseline_20261028。
计划：UI默认±360°并与模型物理限位相交；领域层用独立retimingCandidate传递已完成几何检查、尚待时间参数化的APF轨迹，主pipeline重定时后新场景完整复核才接受；GA单点IK使用轻量局部输入，验证球形腕后增加保守几何不可达筛选。5000池/8代/半径进化/随机序列/碰撞挡板工艺门禁不降低。预计7源/测试文件及文档，备份output/freeform_fix_20261028/before；无新依赖。先验证6号与代表性IK缺失段、与旧同种子结果比较，再200段与完整2400点复测、Release/必要Debug和GPU可达性回归。

补充诊断：模型范围消除多数原±180°缺解，但整条仍12点无保留IK；137段第3点无界数值枚举8个分支，前向分支J3=-80.704°低于真实下限-80.5°，另侧亦超限。增加到256初值仍未补齐，不能将原始姿态缺解等同于可变姿态GA不可行。显式GA阶段允许缺解层进入原5000/8代搜索，补齐后才恢复完整分层图资格；普通全IK/验证阶段保持失败关闭。外部测试用完整起始前缀Top-1仅确定初始构型，原始缺层和该范围单独记录，绝不声称存在完整原始Top-1。137段已通过。
6号原±180°构型下APF修复路径的非均匀重定时会改变新增节点表面站位；pending路径改成全局仿射时间伸缩，固定所有站位后独立回放已通过。为搜索排名批量捕获几何姿态时仅更新实际运动学，末尾同步碰撞树；每个安全查询仍正常完整更新。GPU根残差改用已验证实际POE链CPU FK，接近阈值时回退原runtime FK；安全接受仍用原实际FK/碰撞/挡板检查。新增ProjectMotionPlanning.cpp在before有备份，无新依赖。


### 2026-10-28 逐段复测补充：普通轨迹多圈分支连接
V3全部200段199通过；198段GA安全点池精确编码器分支连接失败，未进入APF。领域层等价多圈补全原仅对显式锁定起点启用，V4扩展到未锁定普通轨迹，保留实际限位、FK等价性和完整安全门禁；显式锁定起点的保护不变。198段重跑66.805秒、81节点、APF仿射重定时与独立回放通过。合并200段均有通过结果，但199段V3+1段V4版本混合，revisions.json明确记录；整条V3仍在运行，不能宣称全轨迹通过。平均31.280秒，16/200低于20秒，性能目标尚未普遍达成。V4双配置构建/回归正在继续。


2026-10-29 原始IK缺层范围核对更正：逐个读取完整报告后确认，12个原始缺解点对应第136至147共12段，并非先前概要中所写的6段。偶数段136/138/140/142/144/146首缺局部第10点，完整前缀9点；奇数段137/139/141/143/145/147首缺局部第3点，完整前缀2点。整条首缺原始第1630点，完整起始前缀1629点。数值多初值枚举不是全局不可行性证明；证据output/freeform_fix_20261028/original_ik_gap_scope.json。逐段CSV/report原始数据无误，最终说明按12段报告。


2026-10-29 V6/V7追加验收：V6全200段199通过，仅169在APF固定喷距曲面映射的单初值IK失败后终止。V7保留原快速投影，仅失败时使用相邻端点引导的多初值与约束内姿态插值，喷距继续固定为GA逐点最终值，所有实际FK/限位/工艺/碰撞/挡板及新场景回放门禁保留。169复测49.756秒，GA阶段完整输出与V6逐项一致，APF经投影补救及精确路径重定时，最终独立回放和71点导出审计通过。失败原始证据保存在trials/segment169_v6_failed，回归对照segment169_projection_regression.json。
当前合并200/200有接受轨迹：199段V6、169段V7，版本差异在revisions.json与CSV逐段标明；不是V7统一全量重跑。负载下平均33.588秒、中位32.164秒、P95 49.756秒、最大169.020秒，13段低于20秒，未普遍达到20秒。V7 Release/Debug主程序和各4项相关CTest通过，生产源及程序SHA见v7_build_manifest.json。最后V7整条测试已启动，上一V6整条也保留运行作为对照，二者均尚未接受，不能提前宣称整条通过。全部关闭CDF。


2026-10-29 V8局部回退复测中：V6整条4685.938秒结束，零基1761点131072候选预算内未找到连接前缀的安全姿态；GA未通过、APF未启动。V7 GA代码相同，其整条重复任务在1133.885秒主动停止以释放资源，未动用户GUI。V8在当前点全量连接重搜前，最多回退24个原始点，用有界安全beam修复前缀局部姿态，独立保留整条连接根，保持已授权半径、固定锚点、锁定起点及实际编码器/速度/APF独立回放门禁。只改ExternalTrajectoryEvaluation.cpp，CRLF，无依赖或公共API变更。Release/Debug主程序构建和各4项相关CTest均通过；V8整条及代表段仍在复测，不能宣称整条通过。证据v8_build_manifest.json、v8_validation.json和trials/whole_v8。


2026-10-29 V9统一200段验收完成：200/200均接受GA+APF，CDF关闭。所有导出节点/时间/距离/挡板/工艺与输入哈希审计通过，单一exe SHA4cc1afe166477c8c4b306cae7c8a3d64287ada55367ad55f52c7387371e1b070。并行负载下平均32.243秒、中位30.903秒、P95 50.453秒、最大166.810秒，15/200低于20秒；没有普遍达到20秒。7个代表段V8/V9的GA控制点及最终关节/时间逐项一致；Release/Debug主程序和各5项相关回归通过，含512实际GPU并行/串行/CPU评分对照。交付文件夹200段CSV/ZIP已更新为统一V9。整条V8在1761连接处仍未接通、尚在搜索，不能宣称整条通过；后续修复和隔离测速仍待完成。


2026-10-29 V10长前缀回退验证中：V8整条4460.737秒终止，仍在零基1761点131072预算内无可连接安全姿态，APF未启动，未产生接受整条轨迹。V8的局部回退24点/4096总IK预算可能过早截断不同腕/肘分支；V10沿已有安全候选beam可追溯整个有限前缀，已有前驱可延伸时不重复IK，新增IK总预算16384、单父代最多256提议。保持实际限位、锁定起点、授权半径、图跳变/速度、碰撞/挡板/工艺和最终APF独立回放门禁。原始轨迹Top-1整条V10已另行启动。并行WholePoolProbe仅复用200段GA控制点诊断连接机制，输入名义半径为复用点实测半径，不能冒称原始Top-1整条流水线或最终接受输出；首轮探针误用fixed关闭GA，二轮原名义半径与变距点不符，均保留失败证据，三轮修正后继续诊断。V10构建/回归仍在运行。


2026-10-29 V11统一最终验收已启动（未完成）：修正反向safe候选扫描在首个断点终止，改为从下一安全连通分支恢复扫描、传播前驱，最后仍必须整条图连接及APF/回放通过。V10长前缀回退和V9确定顺序GPU任务准备保留。Release/Debug主程序及各5项CTest通过。V10受影响5段+6代表段共11/11通过；其正式整条约1200秒时为集中V11验收主动停止，未称为通过。完整复用GA点池的两个诊断主动停止；窗口1729..1776诊断几何图连接成立，仅源时间需重定时，不能当作原始Top-1整条GA/APF通过。辅助诊断的输入姿态和名义半径为复用GA实测值，明确区别正式输入。
当前唯一正式长测试为V11整条（trials/whole_v11）和双进程统一200段（output/freeform200_optimized_v11_20261029）。V11整条仍由桌面新版原始输入及完整前缀Top-1初始化，没有导入200段结果或拼接轨迹。源码/程序SHA见v11_build_manifest.json。交付文件夹当前200段为已完成的统一V9结果，待V11完成后更新。原用户GUI PID34592保持打开；用户旧build主程序尚未最终部署。


2026-10-29 V12临时缓存生命周期优化（验证中）：实际V11整条到原始1283点附近，private约1.6GB、working set约0.7GB，系统可用物理内存约1.1GB、压缩内存约1GB，CPU阶段明显变慢。定位到GA长期持有已淘汰搜索根的pointCertificates/pointPenetrations/pointBaffleViolations/gaDistances，且definitelyUnreachable在gpuPostures消费前返回，使不可达预取条目跨全部原始点累积。V12每个完成的searchPoint在完整5000池/8代及transport结束后，仅保留实际候选池相关精确证书，丢弃临时拒绝/淘汰根缓存，并释放该点未使用的GPU预取。以后重提被丢弃根重新计算；随机序列、候选输入、半径轮次、真实碰撞/挡板/工艺/奇异性、图与APF门禁不变，无API/依赖/CMake变化。
V11整条和统一200段继续作为对照保留运行；V12整条从原始输入+原始Top-1重新启动，未复用分段结果。V12两配置构建/回归和精确轨迹对照尚未全部完成，不能宣称缓存清理已验证等价或完整整条通过。源/程序SHA在v12_build_manifest.json。


2026-10-29 V11统一200段完成，V12精确等价验证完成：V11全部200/200接受GA/APF，CDF关闭，输入SHA与导出审计通过；平均32.738秒、中位30.573秒、P95 51.486秒、最大161.289秒，12/200低于20秒。双分段+V11整条并行，后期叠加V12构建和整条，非隔离测速，不普遍达20秒。V12缓存清理Release/Debug主程序及各5项CTest通过；11个代表/回退相关段全部接受，GA控制点和最终关节/时间与V11逐项一致，节点导出审计通过，证据v11_v12_representative_equivalence.json。整条V11/V12仍在运行，暂不能宣称整条通过；截至增量对照177原始点完整进化报告未发现差异。实际进程采样V12处理大量点后private约0.7GB，V11约2.3GB，进度不同不当作严格速度比。


2026-10-29 V13 GA内部全局图探测缓存复用：发现returnCandidates默认false时graph.nodeAdmissible对全池重新执行stateValid，长轨迹多次图探测重复昂贵实体/挡板/奇异性计算。GA块局部gaGraph改为safeAt，即同一不可变请求场景下精确关节与源点的既有证书，半径变化时仍按原逻辑失效；几何图、绕圈搜索使用其副本。最终GA graph未改，APF和新场景全路径回放未改，5000池/8代/半径及安全阈值不变。仅ExternalTrajectoryEvaluation.cpp，CRLF，无API/依赖/CMake变化。Release/Debug主程序及各5项CTest通过；1/6/137/169/198/104六段完整接受，GA控制点和最终关节/时间与统一V11逐项一致，导出审计通过，证据v11_v13_representative_equivalence.json。V11/V12正式原始输入整条继续对照；V11已越过反向分支扫描进入前缀连接补修，尚未完整通过GA/APF。V13当前无完整整条验收结果，不声称已达成20秒。


2026-10-29 V14双向耦合GA补充（验证中）：V11/V12都已越过原1761瓶颈，但到零基1809，V12已超过10万候选仍无能连接前缀的安全姿态；原安全beam在668次IK试验后结束。新增仅在beam无法延伸时，对最多3个前驱站位做完整5000池/8代GA，连接目标为后继safe beam；这些新增可选补救最多4批额外rescue，正常当前点完整预算不减。保留前驱此前已授权半径区间，只有完整请求代数完成后才允许局部无解回退，任何中断保持致命门禁。最终GA图只读本次刚独立检查的候选标记，避免全池重复物理查询；APF及新场景独立路径复核保持原门禁。V11重复对照在同1809卡点主动停止，保留V12完整原始输入对照，未动用户GUI。V14仅修改ExternalTrajectoryEvaluation.cpp，CRLF，无API/依赖/CMake变更。
正式长测试外部harness增加GA候选池和安全控制点检查点：只改输出目录内测试包装，按当前生产pipeline复制，GA阶段returnCandidates用于导出，APF前恢复false；原始输入全IK/Top1/GA/APF未跳过。第1段包装与标准V14等价验证正在运行。APF专用检查点复现harness已用第6段通过且最终关节/时间与V11逐项一致，但它不含GA耗时、不得作为原始整条新运行。V14两配置构建、代表段及后续整条尚未完成，不能声称20秒或整条通过。


2026-10-29 V14验收进度：Release/Debug主程序及各5项CTest通过；1/6/137/169/198/104六段接受并导出审计通过，其中198因新增前驱GA选择了不同安全构型，最终路径也不同，其余5段GA控制点与最终关节/时间均与V11逐项相同。测试包装的第1段与标准V14 GA/最终关节时间逐项一致。正式V14整条（trials/whole_v14，session70509）和单worker统一200段（freeform200_optimized_v14_20261029，session53309）已从原始输入重新运行，未导入分段优化结果作为整条种子。两项都尚未完成，交付文件夹暂保留已完成V11的200段。
V12对照后来在1809点找到1个可连接安全姿态，共111576次评估，595.468秒；因此此前停滞不是无解证明，当前点搜索本身可以成功但很慢。V14前驱耦合搜索旨在减少这种长时间孤立搜索，同时保留原完整当前点回退，不以未找到临时候选代替最终安全门禁。


2026-10-29 V15真实编码器连接修复验证中：V12完成前缀修复后仍未接通整条图，进入昂贵整体姿态场搜索。发现搜索的模2pi距离与最终图真实编码器距离不一致。V15连接/beam/去重统一真实角差，优先真实可达父代；初始逐点结束后提前保留实际限位内FK等价且逐一安全检查的多圈根，保留原安全解。5000初始候选/8代、碰撞/挡板/工艺和最终独立回放门禁不放宽。Release/Debug主程序和各5项CTest通过，代表段复测中。V14整条主动停止，200段仅完成52/52接受；不得称完整200段或整条通过。V11完整200/200结果继续保留，普遍20秒与整条验收尚未达成。源码与测试程序SHA见v15_build_manifest.json。


2026-10-29 V16连接见证保留：V15六代表段全部接受且导出审计通过；104段150.558秒，其中APF125.035秒，不能声称普遍20秒。继续审查发现reachablePrefixes保存关节副本，但后续transport/局部评分可能淘汰其实际候选根，导致前缀声称可达而最终池缺少连接根。V16单独保存已到达前缀的完整候选见证，在最终图前逐一safeAt复核并补回缺失根；真实编码器最终图/APF/独立回放仍必须通过。5000/8代及物理/工艺门禁不变，只改同一CPP，无API/依赖/CMake变化。V15长测试在224.358秒主动停止，未接受GA/APF；统一200段仅部分完成，保留中断证据。V12对照6208.032秒主动停止；用户GUI34592未动。V16构建验证中。


2026-10-29 V16验证：Release/Debug主程序和各5项CTest通过；统一200段优先运行的1/6/137/169/198/104六代表段均接受、导出审计通过，GA控制点及最终关节/时间与V15逐项一致。负载墙钟23.486/21.995/29.262/41.410/28.869/145.158秒，未达普遍20秒。新完整原始整条已从全IK/Top1重新运行，当前逆序逐点GA，未完整接受GA/APF；统一200段继续单worker运行。用户原build的Release运动规划静态库已重建V16（exit0），Debug正在构建；用户旧GUI未关闭、主程序未覆盖。SHA及状态见v16_build_manifest.json。


2026-10-29 V16附加验证：用户原build的Release/Debug运动规划静态库均重建完成exit0，旧GUI未关闭。独立两配置实际GPU回归各13266挡板评分样例通过，CPU/GPU最大差2.22e-16；5000均匀候选与实际IK/FK检查通过。外部原始缺解诊断对12点用1024种子/240迭代、经原运行时验证的POE纯CPU FK/雅可比重算，仍各0根；球形腕必要可达界未排除这些姿态，因此不能声称已证明原始姿态不可达。该诊断不是GA/APF全流程或正式计时，也未修改生产源码。原始全逆解缺层仍如实记录前缀Top-1范围。V16完整整条与统一200段继续运行，当前25/25段接受、整条逆序GA约1858点；无整条接受结论。


2026-10-29 原始12点缺解补充诊断（非生产修改）：保持实际限位时1024种子/240迭代仍0候选；仅外部探针临时将全部6关节放到+/-360度后，每点可保留512数值根（达到候选上限，存在截断），独立原运行时FK残差通过，但最小观察到的最大关节越界仍0.1069..0.4889度。说明实际限位是重要缺解线索，不是APF单点碰撞问题；不能把已截断数值枚举当解析无解证明。生产与正式V16验收未放宽限位、未导入这些越界诊断根。明细original_ik_limit_diagnostic_summary.json和trials/original_gap_limits_diagnostic。当前71/71段接受、整条逆序GA约946点，仍未完整接受。


2026-10-29 V17搜索中同步恢复连接见证（构建中）：V16真实整条在1223/1224/1256/1258多次回溯至约255..559，各消耗16384个IK提议；虽保存见证但仅最终图前补回，当前搜索仍看不到已被淘汰的旧根与完整历史可达集合，可能重复全GA，甚至提前耗尽当前点预算。V17在beam访问站位和前向扩展时恢复独立安全根，并把历史已到达根并入可达集合；旧半径范围仅由可选前驱探针扩展，仍逐一safeAt检查，实际图/APF/新场景复核不放宽。5000/8代、锁定起点、物理限位及CDF关闭不变。只改同一CPP，无API/依赖/CMake变化。V16完整整条与200段继续作为对照运行，未中断；当前约129段接受、整条连接补修约1258，尚无任何版本整条接受结果。V16源码备份before_v17，V17构建会另冻结SHA和程序，不冒充已验收。


2026-10-29 V17冻结验收启动：Release/Debug主程序与各5项CTest通过；1/6/137/169/198/104六代表段全接受并导出审计通过，GA控制点与最终关节/时间均逐项等于V16。负载墙钟28.771/26.071/36.041/47.713/35.832/162.437秒，不能当隔离测速或声称20秒达成。源/程序SHA见v17_build_manifest.json。V17正式整条从原始2400点与原始Top-1条件重新启动（session55798，trials/whole_v17），未导入分段优化结果；统一V17完整200段已用2进程重新测试（session67520，freeform200_optimized_v17_20261029），不混用V16结果。V16单worker200段和整条仍作为对照，约154段已接受，整条约1761连接补修；尚无任何整条通过。当前交付文件夹继续保留已完成V11完整200段。V17完成后再做无其他测试任务的代表段串行测速，使用run_isolated_v17.py与finalize_v17.py。


2026-10-29 V18局部性能实验：V17第104段完整接受，但APF约159.922秒，query统计motion约150.668秒。当前CdfQueryBatch仅缓存有效运动，APF重复测试完全相同的碰撞边仍重做查询。实验增加同一不可变私有场景、完整精确键下的state_in_collision/virtual_baffle_collision/motion_in_collision拒绝缓存，pathValid命中拒绝必须返回false；取消、运行时/查询失败、不确定判定不缓存，最终独立回放不变。增加真实连续关节夹具回归，验证重复碰撞复用且取消优先。尚在Release/Debug构建验证，不宣称速度提升；V16/V17冻结长测试继续，未重启或混用数据。若无实测收益会回退本实验。

2026-10-29 V18拒绝缓存实验已撤回：两配置构建及各5项CTest通过；104段接受，GA控制点及最终关节/时间与V17逐项一致，但APF156.548秒对比原V17159.922秒均处于不同并行负载，不能确立有效性能收益。为控制改动，CdfQueryBatch.cpp及新增测试精确恢复V17备份；当前生产源码仍V17。外部构建目录静态库暂是实验构建，最终部署前必须按恢复源码重建。冻结V16/V17长测试仍不变。

2026-10-29 V17恢复构建与部署：已核对ExternalTrajectoryEvaluation.cpp与V17冻结SHA一致、两个V18实验文件与V17备份逐字节一致。用户原build的Release/Debug ProjectMotionPlanning静态库均exit0；独立C:/b/rs106-20261028的Release/Debug RobotQtViewer均按恢复源码重建exit0。仍保持旧用户GUI PID34592，未覆盖其运行中的主EXE。构建记录v17_restored_deployment_builds.json。V17统一分段60/60接受、整条仍运行，无整条接受或普遍20秒结论。

2026-10-29 V16统一200段完成：200/200接受，全部输入SHA和导出节点/时间审计通过，CDF关闭。平均29.552秒、中位27.215秒、P95 46.336秒、最大145.158秒，29段低于20秒；单分段worker与整条/新版本回归并行，非隔离性能比较。交付目录的200段CSV/ZIP/审计已升级为统一V16，V11旧交付备份delivery_before_v16_batch。V17分段约89接受、两个整条仍运行，无整条或普遍20秒结论。

2026-10-29 V16整条GA通过、APF启动：原始2400点完整搜索前缀在6110.4秒接到末点，恢复1090个见证；6728.14秒真实编码器几何图Top3接通。第一GA阶段6647.476秒因原时间需延长未接受；固定GA选中逐点喷距、精确控制点重定时后17.235秒新校验接受。ga_checkpoint已实际写入ga_attempt_1.json(约112MB)、ga_attempt_2.json、stage_1.json(2400点)及report.json，半径2400项。APF已启动，仍无整条最终接受结论。V17分段127/127接受、整条原始逆序搜索继续。

2026-10-29 V19单边内部采样并行实验：整条V16已通过GA，APF原生以0.00025rad扫描13831节点。CdfQueryBatch原先单条边只能用一个worker；新增场景私有validateSampledMotion统一保留原步数、比例、连续关节wrap、预算和碰撞规则，公开串行入口仍逐点校验，单边批量入口以32个原样采样为一组在既有私有场景线程池并行。保守SDK入口不变，不共享可变场景、不降低精度，结果按原顺序取首个拒绝。新增真实连续关节串/并行判定、碰撞比例、绕圈、取消及预算回归。仅规划模块5文件，无公开API/依赖/CMake变化，待构建与轨迹等价验证；V16/V17冻结长测试继续。


2026-10-29 V19补齐验证：Release/Debug主程序构建、各5项既有CTest、真正包含新增采样夹具的ExternalTrajectoryEvaluation与ProjectMotionPlanningCdfQueries两配置均通过。6个代表段104/1/6/137/169/198全流程接受、导出审计通过，GA控制点、最终关节/时间与正式V17逐项一致；104段APF66.187秒对V17159.922秒，后台负载不同，不视为隔离速度比。V17正式200/200全部接受并已整理交付，平均37.788秒、中位35.839秒、P95 54.825秒、最大199.578秒、1段低于20秒，为双worker与整条并行负载。整条V16全部APF局部修复区间通过，最终全路径碰撞复核仍运行；V17仍GA，V19检查点APF复现另行计时，不冒充新全流程。当前源码另有V20共享CUDA主上下文两文件实验，GPU13266评分及多对象生命周期回归通过，交替轨迹测速未完成，尚未保留或部署。用户旧GUI34592未动。


2026-10-29 V20共享CUDA主上下文实验已撤回：两文件试验的13266 GPU评分、IK与多对象交替/销毁生命周期回归通过；1/137/169/198四段新旧版本交替运行均接受、导出审计通过、GA和最终轨迹与V17逐项相同，但GA耗时改善6.63%/2.20%/-2.20%/-1.32%，未观察到稳定收益。已按before_v20备份逐字节恢复两文件到验证过的V19，实验源码/程序/对照数据保留output中供复查。独立Release/Debug主程序和既有5项回归正在按恢复源码重建，不把V20当最终优化。V19补充两配置新测试此前全部通过。


2026-10-29 V16完整原始整条最终通过：wall10492.5319096秒（约2小时54分53秒），13864点，GA两尝试6647.476/17.235秒，APF几何及碰撞复核3337.398秒后需重定时，新场景独立validate309.962秒通过，最后导出节点/时间/输入SHA审计通过。audit_publish_whole_run.py已把完整TCP/关节/报告/审计发布到交付目录，不是200段拼接。整条GA检查点和V19APF复现范围明确分开。正式V17完整200段和V16完整200段的全部stage_1及最终关节/时间均逐项相同（200/200）。V17新原始整条仍GA，V19整条APF-only复现仍最终碰撞复核，不能冒充它们已完整通过。V19源码两配置主程序/相关5CTest以及新增2CTest全部通过，原build两配置规划静态库均成功，旧GUI34592未关闭。

<!-- freeform-final-verified-v19 -->
2026-10-29 最终验收：统一V17分段200/200接受；V17原始整条10125.820秒、13844点通过GA/APF/独立回放与导出审计。当前V19采样并行六代表段逐项等价，整条GA检查点APF回放逐项等价。六段串行测速及准确范围见外层output/freeform_final_results_20261029/最终验收汇总.md。20秒未普遍达到；Top-1用于初始化而非优化首点硬锁定；原始12缺层由GA补修；CDF关闭。旧用户GUI未关闭。

2026-10-29 原始安全位姿优先与安全降采样（实现中）：实际旧整条1514个原始点至少有一安全IK，其中528点TCP偏移超过1mm、最大70.721mm。迁移是追加候选，但最终图缺少原始位姿代价。新增最终GA图原始安全位姿优先、偏差次优目标，保留所有限位/连接硬约束。规划域新增安全降采样服务和evaluator downsample入口，目标软约束、保留端点/工艺边界、按原精度验证新关节线性连接并复核动态限制；CDF页面新增点数输入默认4000、后台取消与TCP/实际关节导出，原轨迹不变。未更改第三方依赖；新增API而非重命名。当前尚未构建或整条复测，旧V17结果不代表本轮验收。备份和脚本位于外层output/freeform_pose_downsample_20261029。


2026-10-29 V23构建与界面验证：Release六项相关CTest通过；Debug原轮5项通过但ExternalTrajectoryEvaluation栈溢出。独立Windows调试探针定位为nvrtcCompileProgram在Debug规划深调用栈上消耗过多栈（native_debug_probe.log），GpuBaffleSearch.cpp仅将该同步编译调用移到独立线程，源码/编译参数/CUDA上下文所有权不变；随后两配置ExternalTrajectoryEvaluation回归及GPU13266评分对照均通过，最大CPU/GPU差2.22e-16。Debug新版External测试120.35秒、Release10.36秒。此前lambda拆分及中间C4715已修复；不把失败日志当通过。独立两配置主程序和原build两配置MotionPlanningEditor构建成功。真实普通Qt窗口中以合成201点安全静止轨迹输入37，实际TCP/关节导出均37、首尾时间和关节保持（ui_validation.json）；未关闭旧GUI34592。整条新V21仍从原始2400点全IK/Top1/GA/APF重新运行，CDF关闭；与当前生产GA/APF语义一致，后续V22/V23改动为降采样和栈/编译承载，不重启长测试。旧V17降采样探针目标4000实际9246，仍在独立回放，只作为sampler验证，不冒充新修复结果。正式新整条及约4000点验收尚未完成；finish_whole.py在本轮活跃任务中顺序接续诊断、降采样和新场景回放。源码与程序SHA在外层output/freeform_pose_downsample_20261029/v23_manifest.json。


2026-10-29 新整条GA阶段验收：V21完整735次搜索的point_index/connection_repair/attempts/safe_postures与旧V17全部逐项一致，最后prefix witness已接通；最终图原始安全站位1514个。GA完成并经重定时精确重放接受，APF继续运行，尚非整条接受。新GA中原始安全点TCP偏移>1mm从528降至104，均值10.629945降至1.883120mm；1410点TCP偏移<=0.002mm。最大偏移仍70.720662mm，不能宣称全部大偏移已消除。对104点逐个核对保留的原始安全根：保持当前相邻选择不变时，均不能单独恢复原解并满足现有0.5rad单段门限；最大偏移点1423需至少0.726930rad（remaining_original_changes_adjacency.json）。这是相邻固定条件下的约束证据，不是全局不可恢复证明，未静默放宽连接门限。旧完整轨迹的原始站位审计显示APF另使804/805原安全点偏移1.217/1.429mm，故新增外部ControlPoseAudit工具检查最终/降采样轨迹在原始站位的实际关节插值FK，不将GA控制点统计冒充最终导出统计。诊断/对照为外层output/freeform_pose_downsample_20261029/original_pose_comparison.json、incremental_search_equivalence.json，未改搜索预算与门禁。


2026-10-29 V24局部APF搜索扩展（验证中）：V21新整条GA与重定时精确重放通过，但APF在第9处局部区间7985->7990的三层锚点窗口耗尽，整条未接受、未发布新轨迹，finish_whole.py按门禁停止。已保留GA检查点，不把局部检查当整条通过。CdfQpTrajectoryRepair.cpp仅对启用surfaceProject的引导搜索，在原12/40/120节点与60/120/240mm预判窗口之后追加360/1080节点、480/960mm窗口；实体/挡板/限位/固定喷距/工艺/TCP走廊与采样精度不变，失败时不导出。将在两配置构建和现有APF回归后，从新GA检查点接续全APF和独立回放，耗时与原始GA分开记录。此前CDF自定义点数降采样UI已构建与实际导出通过，整条约4000点仍待新整条通过后运行。


2026-10-29 V24构建及接续状态：独立Release/Debug主程序与原build两配置ProjectMotionPlanning库均成功；本轮两配置5项CTest（APF/Periodic/Wrap、GA/APF detector failure gates、ExternalTrajectoryEvaluation）全部通过，Debug490.63秒。初次Release命令猜错额外测试目标名称导致末尾MSB1009，主程序本身已成功；随后使用实际ProjectMotionPlanning-ApfTests等目标重建并CTest通过，未隐藏该失败记录。真实局部400控制点从新GA检查点接续，APF局部区间均已接通，仍在最终运动复核；完整V24检查点接续已启动（原始全逆解/Top1重做，GA不重复，source SHA不变），当前扫描完整运动；无整条新接受结论。CDF功能新程序单独部署build/Release/bin/RobotQtViewer_pose_downsample_v24.exe，原GUI34592不动；源码/程序SHA及配置见v24_manifest.json。continue_v24.py将在整条通过后自动做目标4000降采样、独立回放和控制点位姿审计，publish_verified.py仅允许验收全通过后发布，尚未执行。


2026-10-29 V24局部真实验收：原始第1001..1400共400控制点，对应新GA关节/逐点喷距精确切片，从检查点接续APF最终通过，2902点，857.599713秒；包含实体/挡板/工艺检查、新场景独立validate和导出节点检查。该窗口内此前对应受阻区间已接通，但局部边界和前序修复历史不同，不能把局部通过等同整条或证明追加窗口必然解决全局受阻点。完整原始整条接续仍扫描初始运动。所有局部结果在local_apf_v24，原始输入未改。


2026-10-29 V25降采样实际运动参考修正（验证中）：审查发现非喷涂/UI导出把FK端点直线当原关节线性运动的TCP参考，可能错误拒绝本来安全且完全等价的原曲线。真实六轴URDF新增三节点同一直线关节运动->两节点等价运动回归，在原V24库上稳定仅该项失败（ctest_v25_before.log），证明不是假设。仅SafeDownsamplingStage.inc的非spray参考改为同一时间原verificationTrajectory的关节插值FK；位置/姿态容差保持1mm/0.01rad，实体/挡板/限位/动态及新边采样不放宽。spray分支原始表面与固定逐点喷距完全不变，GA/APF源码不变，正在运行的冻结V24整条无需重启。修复后两配置重建及External回归待完成。备份before_v25。


2026-10-29 V25验证与部署：新增真实六轴曲线回归在修复前只该项失败，修复后Release ExternalTrajectoryEvaluation11.28秒、Debug132.99秒均通过；两配置主程序构建成功。单独部署build/Release/bin/RobotQtViewer_pose_downsample_v25.exe，UI未更改、未关闭用户GUI，SHA与冻结源码见v25_manifest.json。原build两配置规划库正在重建。另真实局部已验收2902点输入目标1000，安全保留2032点，降采样290.829秒、新场景独立回放281.290秒、合计589.812秒，导出节点检查通过（local_downsample_v23）；不是整条目标4000的最终文件。正式完整V24接续仍扫描初始运动，使用冻结V23 sampler的spray分支与V25逐字节逻辑一致；V25修改仅非spray实际运动参考，不重启正式整条。


2026-10-29 V25交付状态核对：原build Release/Debug ProjectMotionPlanning库均已完成exit0；本轮12个源文件与frozen_v25及v25_manifest的SHA逐一相符、全部CRLF，新部署EXE SHA一致。CDF点数输入/软目标/取消/不改原计划/TCP及实际关节双文件导出已完成，实UI37点夹具、真实局部2032点与两配置回归证据具备。完整V24接续仍在最后一档局部APF搜索，无新整条接受文件。一次性finalize_when_verified.py已接续当前运行，只在whole_completion、全部独立回放/导出节点/源SHA/首尾/原点子集/矩阵数量检查均通过后才运行publish_verified.py；不创建定时任务、不向其他会话发送消息。状态在finalization_status.json，若整条不接受则写明未发布，不拿旧结果替代。后续仍应以实际终态为准。用户GUI34592未关闭。


2026-10-29 V26 APF→GA局部反馈（实现与验证中）：V24整条已于13:04结束，APF仍在原始1190→1191控制点之间受阻，未发布新整条，旧“仍运行”记录过时。本轮在ProjectMotionPlanning域增加类型化APF受阻时间区间，按原始控制点时钟映射反馈窗口；从当前点级安全GA关节/姿态出发、围绕不变表面锚点补充完整候选池，仅补搜窗口、冻结其余控制点，最终图排除已失败关节连接的局部邻域并保留原始安全位姿优先。每轮换采样种子，GA重新选择逐点喷距后再次锁定，随后APF及新场景独立回放；不放宽碰撞/挡板/限位/工艺/采样精度，CDF仍可关闭。默认最多8轮反馈（可取消，无单点3分钟限制），失败仍不发布不完整轨迹。修改3个域头与3个CPP、原有真实六轴回归，无新依赖或UI语义变更。Release/Debug构建、真实反馈回归与原始整条复测尚未完成。证据/备份在外层output/apf_ga_feedback_20261029，用户旧GUI34592不关闭。


2026-10-29 V26整条反馈首次试验未接受：复用同一原始全IK/Top1与已核验GA检查点，原始输入/场景哈希保持，原1190→1191失败区间精确映射到零基1187..1192六点；六点均完成5000初始/8代并有安全候选，但最终新构型图未接通，APF未重新启动，465.246秒终止（whole_v26）。关键1189/1190只有1个可用安全姿态；0.04rad失败邻域排除过宽，而且点级安全过早冻结连接补救的半径探索。V26真实六轴新增6项回归与Release基础APF/检测器门禁通过，两配置主程序构建通过，Debug完整回归仍运行，不冒充整条成功。
V27针对该真实反馈继续改进（构建中）：失败对邻域改为1e-4rad，只作搜索排除；5000初始与所有名义固定半径后代保留，额外增加安全父代的小尺度变异，反馈后代不替代原预算；仅已失败边增加中点/四分点实际碰撞搜索探测，用连接候选而非旧点级安全停止半径补救，最终APF细采样与独立回放仍必须通过。局部GA图不通时增加最多两次窗口扩大和新采样序列，冻结窗口外原解，保留已授权半径范围；总APF反馈仍最多8轮。V27无新依赖或额外API变更。整条接续允许复用本轮V26实际全逆解缓存，但每个原始根重新做实际FK/限位校验、Top1图重新计算，且输入/场景哈希一致，缓存枚举时间不计入新运行；完整APF/反馈/最终运动检查均实际执行。代码/检查点/失败证据位于外层output/apf_ga_feedback_20261029。


## 2026-10-29 19:42 接续状态

V27 Release/Debug 主程序及测试构建通过，两配置相关 CTest 均为 6/6（24.96/838.01 秒）；用户原 build 两配置 ProjectMotionPlanning 库也通过。
原 whole_v27 已真实执行两轮反馈：70.516 秒补搜六点、84.237 秒补搜十点，两次全部 5000 初始候选和 8 代。第二轮实际修改七点、其余 2393 个关节解不动，全局喷距上限仍 112.648mm。第二轮完整 APF 的局部区间已修复，最后日志进入 Final full-path collision verification；19:39 查询时进程已不存在，未生成终态报告，不能视为通过，也没有完整最终输出。
whole_v27_resume 于 19:42 从精确的第二轮 GA 检查点接续，恢复两组失败关节对、反馈轮数、搜索序号及窗口访问次数；原始全 IK 缓存逐根重新 FK/限位验证，Top-1 重算、2400 控制点重新做真实碰撞/工艺检查，随后原生完整 APF 和独立回放。CDF 关闭。接续耗时不含历史全 IK、GA 和前两次 APF，不能作为从零总耗时。
测试独立副本仅增加长验证前的 pending_apf_full_validation.json 观察输出，不改任何碰撞查询或结果，正式七个源码及 GUI 未改；该文件 accepted=false，不能当成验收轨迹。测试以隐藏后台进程承载，避免终端会话中断丢失进度。日志为 whole_v27_resume/run.log，完成后 report.json/execution.json。最终整条仍待验收。

2026-10-29 20:47 接续进展：whole_v27_resume 第一遍 APF 的 31 处局部区间与全路径几何碰撞检查均已通过；为满足固定逐点喷距和原始表面对应关系，refineProcess 新增支撑点到 20578，第二遍 APF 仅 2 处区间且均已接通，现正执行第二遍全路径碰撞复核。仍未完成表面/速度验收及独立回放，不能发布。pending_apf_full_validation.json 是未验收观察文件，accepted=false。

2026-10-29 21:08 V27 整条接续验收通过：whole_v27_resume 原始2400点输入、第二轮反馈后的精确GA检查点，完整APF两遍（首遍31区间、表面支撑修复次遍2区间），几何/实体/挡板/固定喷距/原始表面约束通过；精确几何重定时后新场景独立validate 222.329947秒通过，最终20582点逐点导出审计也通过。exit0，wall5119.129536秒（85分19秒），不是从零全流程总耗时；历史全IK枚举、初始GA及早前APF尝试不在该时间内。输入SHA不变，CDF关闭，最小实体节点距离7.456720281478385e-06m；属于0.00025rad采样碰撞通过，不是保守连续运动证明。独立安全降采样已按目标4000启动（whole_v27_downsample，PID21072），仍需新边检查和新场景回放，实际点数遵循安全软目标。当前正式七源码SHA与冻结V27相符。

2026-10-29 21:39 V27 最终交付完成：整条2400输入从第二轮反馈GA检查点接续，20582点完整APF、重定时、独立回放和节点导出审计全部通过；wall5119.130秒（85分19秒），非从零总耗时。目标4000的安全降采样实际10894点，检查31717候选边，降采样953.842秒，新场景0.00025rad独立回放853.280秒，通过；连同导出合计1868.868秒（31分9秒）。首尾关节/时间保持、原点子集、TCP矩阵数/时间、源SHA及交付文件SHA均已核对。验收轨迹和报告在外层output/apf_ga_feedback_20261029/verified_delivery，说明为验收说明.md；新GUI为build/Release/bin/RobotQtViewer_apf_ga_feedback_v27.exe。两配置主程序和CTest各6/6、原build两配置规划库均通过，正式7源码SHA与冻结V27相同。仅仿真采样保证，精简目标未达到4000但遵守现有门禁，不宣称全局最低点数或保守连续证明；生产外部独立回放步长依旧是流程既有值，不把原生CDF日志中的all stages字样误读成所有外部回放均0.00025rad。所有本轮工作已结束，无需继续等待旧进程；早期失败/中断记录保留。

2026-10-30 正常入口复现工作：此前V27整条为检查点接续，当前补齐公共pipeline对原始Cartesian输入的全IK/Top1初始化，私有document设置初始构型，不硬锁首点；优化结果用Core不透明optimizationMetadata保存原表面/逐点喷距/时间映射，UI降采样恢复相同参考并独立回放。新增字段可选、旧项目仍读写；不替换既有工艺元数据。将用直接链接正式pipeline的回归程序从原始2400点启动，禁用所有旧检查点/失败重放和原始IK缓存。碰撞/挡板/工艺门禁保持，CDF关闭。备份外层output/production_repro_20261030/before；尚未构建、不得宣称从零已通过。

2026-10-30 V28阶段验证：正式公共pipeline补齐全IK/Top1初始化及原始表面/选定喷距/时钟映射保存恢复。独立Release/Debug主程序构建、两配置6项CTest分别25.86/824.34秒全部通过；原VS build的两配置主程序构建通过。真实同场景原前两点从零优化、保存重载、目标2实际3点安全降采样、独立回放与导出审计通过，独立运行目录复测也通过。原2400点整条08:12启动，原始全IK/Top1首构型/前缀1629/图代价及1514安全原始站位与历史一致；前77次GA的点序、尝试数、安全候选数和随机种子逐项一致。整条仍在GA，尚未从零验收。原build Release曾因本轮进程15124占用SprayFreeform/CoACD/TBB导致链接或部署失败；仅同目录重命名保存被加载旧DLL并复制独立新文件，测试未中断，随后Release重建exit0。后续启动脚本改用C:/b独立运行目录避免再次占用；旧DLL待测试终止后移入证据目录保存。UI自动化工具返回未获准控制RobotQtViewer，故本轮UI冒烟未完成，不冒充通过。新增Core可选不透明optimizationMetadata字段（schemaVersion1向后兼容），需全量重编相关消费者，无新依赖。

2026-10-30 V28从零整条GA通过：08:12启动的直接生产入口已重新完成原始2400点全IK/Top1及完整GA，735次点搜索的点序/连接补修标记/尝试次数/安全候选数/随机种子与V21逐项一致；最终2400个选中喷距逐double完全相同（最大差0），最终图已连到终点，重定时后2400/2400点级检查通过。日志7107.49秒进入APF，尚非整条运动验收通过。正式源码及原始输入SHA未变，未读旧检查点。比较记录在production_repro_20261030/rolling_ga_equivalence.json及initial_ga_distances_comparison.json。待完成完整APF/必要反馈、独立回放、保存重载降采样与导出审计，再清理保留DLL并最终复核VS构建。

2026-11-02 本轮接续：当前各子仓库为干净的旧提交（ProjectMotionPlanning 759c785），VS2019工程仍引用该旧源码，10月31日修改仅保留在外层output补丁/快照。已备份当前相关文件至output/trajectory_revision_20261102/before，按已检查补丁和最新相关快照恢复并行GA、移除输出降采样、碰撞区间四点支撑、精确关节导出/重导入。后续统一TCP直线/slerp运动和实际编码器分支，修复直接连接与工艺参考不一致，禁止递归工艺加点；失败反馈GA。最终必须检查正式VS两配置、代表段、原始2400点从零入口、独立回放和导出重导入，未完成前不宣称整条通过或性能达标。无新第三方依赖。

2026-10-31 用户明确指定 MoveL：无碰撞控制点之间按 TCP 空间直线运动，中间 IK 与碰撞采样只在内部计算。此前 joint-linear 的稀疏测试不代表本需求，front_12_connection_fitness 已精确停止并标记 superseded。新增 ProjectMotionPlanning 层共用不可变 CartesianMotionSampler，复用已验证实际模型 POE/FK/雅可比（不新增第三方依赖、不修改预编译 Core）。计划统一 GA/APF 连接、独立运动复核、重定时、TCP 文本运动语义与 GUI 播放；只在碰撞区间补 4 个可见支撑点，工艺/IK 失败反馈 GA，不做输出后降采样。导出保留 MoveL 标记及合法关节支路/圈数；旧无标记文件维持兼容。须通过真实前端/后端/整条以及 Release/Debug、用户 VS 两配置与导出重导入验收后才能交付；当前尚未构建新语义，不冒充已通过。界面自动工具明确拒绝控制 VS，使用 VS2019 构建工具及现有 Qt 冒烟测试验证，不把它说成手动 F5 验收。


2026-11-02 最终冻结及长测续核：正式 VS Release 主程序及规划/Qt 回归均已通过，冻结 `output/trajectory_revision_20261102/runtime_release_final` 与 `source_manifest_final.json`；原始 2400 点使用最终冻结程序重新从零运行，目录 `whole_2400_vs_release_final`，当前仍 GA，无整条接受结论。前端 2 点最终版 5.885 秒、2 点；前端 12 点 20 点；后端 12 点经 APF→GA 反馈后 40 点，每区间最多四个新增点，全部原始站位保留、导出重导入与内部 MoveL 帧核对通过。前端最终版与早期前端、后端两次的关节 JSON/CSV/TCP 文本均逐字节相同。

修复基础 IK 通过碰撞场景读限位而缺少检测器的问题，改用已有模型限位服务；统一两处残留 APF 辅助关节直线门禁到统一查询。真实 GUI 帧回归暴露连续腕轴兼容问题，采样器现保留连续轴未折返圈数，有限轴限位不变；新增一整圈以上的真实链回归。Release 实际 GUI 35 帧/28 内部帧、TCP直线/slerp/终点均通过。原 VS Debug 主程序成功重建；连续轴专项 External 回归通过 351.39 秒，原八项回归通过 1293.33 秒。最新 GUI 专项因原 60 秒后台 IK 等待和 2 秒动画截止失败，段内帧几何已通过；仅测试调整为等待终点展示、维持有界超时，并用小工具网格替代工件网格测试道具后复测。正式算法与冻结长测不变。

2026-11-02 21:30 关节 TXT 往返补修：现 GUI 关节导出未保存 MoveL，通用导入也未处理 time_s/degree 表头。由规划领域层统一表格序列化与带版本注释的精确关节/时间/运动规则/约定，严格校验注释和显示行一致；GUI 只保存、调用和边界符号转换。旧无标记表保留兼容。计划验证真实多圈 MoveL 内部帧、损坏文件拒绝与两配置域/Qt回归。两个原始整轨迹冻结长测继续；本 IO 补修版本必须另列源码与证据，不冒称旧冻结源码不变。

2026-11-02 21:39 用户明确授权持续完成至 2026-11-03 08:00（Asia/Shanghai）：继续三个问题全部实现与验收，原 VS 工程同流程一致，最后提供完整无碰撞轨迹 TXT。工作期间不启动重复全搜索，保留两个冻结长测；现补修只涉及关节 TXT IO 和回归/导出审计，不改变既已冻结的 GA/APF 算法。Release 主程序及三项域回归35.10秒、真实GUI回归9.94秒均通过；Debug主程序/回归程序构建exit0，四项测试运行。首次构建用错headless测试名、GUI复制被同步启动测试占用的失败均保留，已纠正并完整部署。当前完整轨迹未完成，不宣称无碰撞或速度达标。

2026-11-02 22:12 关节 TXT 修复验收完成：领域统一序列化/严格解析保存精确q/time/MoveL/约定，旧度表兼容，损坏标记失败；GUI导出及运行时符号导入、CDF应用均使用领域规则和一次边界转换。原VS Release/Debug主程序、相关域回归、真实GUI导入/应用/播放回归全部通过，最新GUI分别12.50/340.44秒；原始前端2点两配置均完整通过，关节JSON逐字节一致、q/time最大差0、无增点。后端40点补充TXT/TCP往返117内部帧通过。源码35项及独立IO运行器分别冻结于source_manifest_joint_io_v2.json/runtime_manifest_joint_io.json，GA/APF核心与正在运行graph冻结相同；原始2400点整条仍未最终接受，尚不发布完整轨迹。正式两配置程序及检查器校验值见deployment_manifest_joint_io.json。


2026-11-02 22:59 整条对照里程碑：补修前冻结版本 whole_2400_vs_release_final 从原始2400点完整通过，exit0，墙钟21589.230秒；输出3396点，2150原始区间不加点、249区间各加4点，独立validate477.005秒、导出节点及TCP关节/时间往返10185内部帧均通过。该对照不是当前graph优化版，且墙钟含并发长测、构建和回归负载，不作为隔离速度比。当前whole_2400_vs_release_graph第二轮88点反馈GA已接受，209次反馈点搜索记录与对照逐项相同，第三次APF候选连接预检完成；仍待完整最终接受，尚不发布当前最终TXT。原VS两配置8个EXE与冻结校验值再次核对一致。审计脚本补齐实际部署EXE及回归日志SHA、当前IO执行来源和逐边内部帧计数门禁，不改规划源码。


2026-11-03 01:10 进一步减少失败路径重复计算：graph原始2400点完整运行exit0，19947.074729秒、3396点；当前IO补充审计和41项总门禁均通过，完整JSON/CSV/TCP与pre-graph对照逐字节一致。已发布并保留到verified_delivery_before_process_preflight，基线审计baseline_final_acceptance_audit.json，原VS八EXE副本deployed_programs_before_process_preflight。发现两轮中间APF路径在完整碰撞复验后才被执行采样的工艺约束拒绝；现仅在CdfQpTrajectoryRepair.cpp增加相同MoveL自适应采样和原时间的工艺预检查，确定失败时直接反馈原区间GA，所有通过预检查的路径仍执行原完整细碰撞及外部独立回放。ExternalTrajectoryTests.cpp新增窄工艺失败采样回归及成功路径仍执行完整碰撞门禁的回归。仅这两个源码变更、无API/依赖变化，当前Release原VS构建中，尚未验收该增量。此前自动接续runner42256及benchmark调度49700已停止，以便冻结并重新从原始输入验证新增量；已启动的旧rear代表段允许独立完成，勿误当新版本测试。其他用户轨迹计算进程未修改。


2026-11-03 01:26 新性能增量冻结与两配置验证：仅 CdfQpTrajectoryRepair.cpp 和 ExternalTrajectoryTests.cpp 相对 joint_io_v2 变化，完整35项源码/删除项及57项运行文件分别冻结于 source_manifest_process_preflight.json、source_snapshot_process_preflight 和 runtime_manifest_process_preflight.json。原VS四目标 Release/Debug 构建均exit0；新增External回归31.20/274.45秒、真实GUI导入/应用/MoveL播放7.86/222.88秒，四项均通过，证据 process_preflight_verification.json 和 deployment_manifest_process_preflight.json。原始2400点新整条 whole_2400_vs_release_process_preflight 于01:17:40从零启动，workers=3、未读检查点，执行器与原VS Release逐字节相同；当前并行GA仍在运行，已完成搜索与基线逐项相同，尚未整条接受。早期冻结脚本遇删除源码及Windows长路径的两次启动失败均保留为not_started目录，没有实际运行重复规划。后续只按该新增量独立审计/发布，不改写可靠基线验收记录。


2026-11-03 04:15 预期纠正：直接读取已接受graph完整report.json，两个optimizer_replay_rejected的原因均是joint jump exceeds configured limit（点1263、3374），不是工艺失败。此前01:10记录及后续接续说明把它们归为工艺失败，属于错误判断。当前工艺预检查仍保留成功路径全部原安全门禁，但第三轮实际已进入完整碰撞扫描；不得再预先声称两次工艺预拒绝或扫描3→1。最终以实际diagnostics、扫描次数及完整输出核对记录；源码和正在运行的冻结程序不变。


2026-11-03T06:40:06 当前性能版最终验收：原始2400点从零完整GA/APF/独立回放及两种TXT精确关节/时间和MoveL内部帧往返全部通过，输出3396点，原始区间补点分布{'0': 2150, '4': 249}，每区间≤4、无优化后降采样。新审计45项门禁全true；411并行与315顺序（含229反馈）搜索记录均与基线逐字段一致，JSON/CSV/TCP TXT逐字节相同，关节TXT与已验证IO相同。两轮中间候选实际因关节跳变超过0.5rad被拒绝，不是工艺失败；工艺预检查未减少该输入的完整碰撞扫描，实际仍3次，不再沿用原3→1错误预期。接受路径仍完成0.00025rad采样碰撞门禁及后续独立回放。保留22处合法编码器跨圈，最大相邻q步长0.499386744069rad；两TXT共核对10185个内部帧，最大FK残差9.96998499487e-11。原VS两配置主程序/检查器构建、新领域回归及真实GUI导入/应用/播放均通过；完整从零长测是Release，不是完整Debug或手动F5验收。完整墙钟16993.160秒（283.22分钟），其他应用/计算负载已记录，不作为整条隔离速度比；本次完整耗时仍大于120分钟，未达到该时间水平。最终两TXT与中文使用说明在外层output/trajectory_revision_20261102/verified_delivery，原VS程序已部署在原build两配置目录，源码/运行器/当前程序/回归日志及发布TXT的SHA均重新从磁盘核对。独立版本证据为process_preflight_acceptance_audit.json、process_preflight_verification.json及对应manifest，可靠基线目录保留。碰撞结论仅对应当前仿真模型及采样精度，不是数学连续碰撞证明。 代表段front_2串行交替中位：对照6.406秒、当前6.199秒（-3.22%），比较导出同字节。 代表段rear_12串行交替中位：对照315.713秒、当前311.899秒（-1.21%），比较导出同字节。 同一后端代表段1/2/3并行初始GA中位52.547/55.255/55.131秒，全流程中位337.807/116.640/311.899秒；各自完整门禁通过，不要求不同调度输出相同。 代表段不是整条隔离测速，测速逐次系统负载快照保留。


2026-11-05 XYZR Basic Planning 兼容工作开始：目标在现有 ProjectMotionPlanning 域增加独立四轴解析逆解，并接入现有控制器、保存和动态播放；原六轴实现保持活动，四轴依据实际 URDF PPP+R 链选择，不按文件路径猜测。当前工作树含此前截面扫描、测试目录与 chaomai 配置的未提交修改，已记录状态并备份受影响文件到外层 output/xyzr_basic_planning_20261105/before。发现旧基础入口只读旋转关节限位、强制六轴且空 initialJoints 无默认名称；四轴内置 tool0 无外置工具，需显式过程 TCP 旋转标定。采用实际运行模型的解析 FK 参数与正解校验，模型限位仍由加载的 URDF 决定；仅新增演示副本放宽限位，不改用户原包。计划验证域逆解/原六轴回归、真实 Qt 四轴逐帧播放、原 VS2019 Release/Debug 主程序构建。无新第三方依赖、不改 Core 预编译库和序列化 schema。


2026-11-05 发那科问题复现：用户明确工程 ABB4600-Aburnner.sys.json 与桌面 freeform_trajectory_paq(3).txt（2400 点）。工程实际 M-710iC/50，六轴不进入四轴分支。旧 Basic 求解 2322 点，首漏点1090；现有多初值能找到8个合法分支。保留旧主路径，在失败时复用已有多初值并按原上下限/FK/邻近种子筛选，当前2388点。剩余12点中1630的近侧肘分支需J3=-80.62844度，低于URDF -80.5度，其他肩肘分支亦超限；不移限位、不改输入TCP以伪造全解。新增真实Fanuc域/Qt回归，待最终两配置测试。另定位Debug动画慢为每帧数千条DebugDraw折线分配，改为现有TrajectoryPass缓存全顶点，只在控制点/高亮变化重建，不降采样。原用户进程28904不关闭，部署冲突DLL保留before-fanuc副本。


2026-11-05 12:00 最终完成：原 VS2019 Release/Debug 主程序及关注回归均已编译成功。Release 八项通过（19.10秒）；Debug 原七项通过，其中 XYZR 8735 点完整真实动画41.34秒、Fanuc 实际普通单解/全逆解/应用/动画46.31秒。领域 Fanuc 随机36+实际8点的早期Debug全枚举超时180秒，最终常规回归聚焦用户实际失败的8点（并保留不可达目标拒绝），两配置补测分别1.51/41.97秒全部通过；完整2400点Release整条、逐点独立零初值及原限位全逆解的验证日志保留，生产算法不因测试调整改变。最终8项关注验证已全部通过，Debug证据为七项原运行+领域专项补测，非单次8/8日志。用户“单点不考虑限位”的要求仅调整普通六轴入口；原TrajectoryInverseKinematics接口/实现已与before备份逐字节核对相同，原URDF/工程/输入未改。源码/演示资产、两配置8个EXE、原输入和最终证据已生成delivery_manifest.json；详细验收在verification_final.json及本次修改与验证.md。没有关闭用户程序，没有实机/碰撞认证或手动F5验收声明。


## 2026-11-11 Motion Planning 碰撞条件通用化（完成）

- main；内层主仓、SMRobotMotionPlanning 和 MotionPlanning 工作台子仓起始干净。
- 当前入口会隐式创建默认 A 工件检测器，GA worker 又枚举全部检测器；喷距接口默认 A。目标为显式选择/创建场景检测器及测量工件，运行前复验，取消无副作用。
- 所有者：ProjectMotionPlanning 负责检测器适配校验/创建及查询场景；工作台 controller 保存临时任务选择并通过 mutateProject 发起创建；viewport adapter 只传递测量目标。保留现有单参数测量接口兼容。
- 无新依赖、无 schema 修改、无公共 API 重命名。验证外层 build 的 VS2019 Release/Debug 主程序及 TrajectoryTransfer / SprayMeasurement 回归；新增真实场景选择、创建、取消和失效检查。

- 最终：外层正式 VS2019 Release/Debug 主程序及两个 Qt 回归目标、GaApfCdfCheck 均构建成功。Release 相关7项先通过，旧喷涂夹具补全前置条件后专项1/1通过，架构1/1通过；Debug最终单轮9/9（45.51秒）。两配置主程序 --smoke-exit-ms 1800 启动退出0。证据 output/motion_planning_collision_20261111/verification.json（外层）。

2026-11-11 mount 工具覆盖补修（进行中）：用户指出新建规划检测器遗漏挂载工具，已确认 RobotObject/RobotRobot 旧生成器仅覆盖本体，上一轮记录“包含挂载工具选择集”仅代表已有选择集可识别，不代表新建已覆盖。保持现有未提交修改；在 ProjectMotionPlanning 领域层按启用 mount attachment 建立 BetweenSets，并用平台 collectBuildPlan 统一验证已有检测器联合覆盖；Qt 只展示领域校验结果。验证包括隐藏但启用工具、本体清空而工具碰撞、关节移动、运动中间碰撞、保存重载、已有检测器拒绝/联合选择和 Release/Debug 构建回归。无新依赖/schema/公共 API 重命名。


2026-11-11 mount 工具补修验收完成：新建BetweenSets覆盖机器人本体和全部启用挂载件，目标机器人也含其挂载件；已有检测器联合覆盖检查进入领域服务/真实对话框。另修复平台工具几何受显示状态限制，仅修改规划私有运行时输入，不改变工程显示。真实仅工具碰撞、中间运动碰撞、随动、隐藏/禁用、多工具、双机器人、保存重载及共享集合保护全部通过。原VS2019 Release/Debug主程序及相关目标构建成功；Release专项1项与相关9项通过，Debug单轮10/10（134.58秒），两配置主程序启动exit0（Debug需22.06秒，首次20秒等待不足已记录）。五个源码/构建文件CRLF/UTF-8、diff whitespace检查通过。无新依赖/API/schema/预编译库修改；详细见最新agent_change_audit和外层output/motion_planning_mounts_20261111/verification.json。此前进行中状态已由本完成记录替代。


## 2026-11-11 9.txt / F-Cburnner GA+APF 诊断（只读算法）

用户补充长时间停留在 APF。实际 60/60 日志于1065.481秒自然结束，GA连接修复在零基点14失败，APF未启动；该点独立搜索曾有25个安全姿态，不能断言物理无解。场景副本独立IK对照：原位姿第6～17点所有枚举根在工具对C检查中碰撞，本体单独检查24点通过。100/100上一轮另报apf_cartesian_seed_stale，已定位原始Cartesian参考与GA调整种子精确匹配校验冲突；喷涂APF还会覆盖UI走廊设置，待修复。此次只交付诊断，不改生产算法，不取消用户程序。证据外层output/f_cburnner_9_diagnosis_20261111/诊断说明.md及diagnosis.json。

## 2026-11-16 当前15点轨迹与MoveL检验（进行中）
目标：F-Cburnner.sys.json / 新建 文本文档.txt，GA/APF连续连接及六轴动态播放MoveL碰撞采样。GA/APF领域层清除旧导入精确目标，保持源表面/喷距约束及独立复验；Qt适配沿用CartesianMotionSampler，六轴均按MoveL并在IK失败时停止。检查器复用已有检测器，支持60mm喷距。保留用户运行进程及全部未提交文件；Release主程序已链接，检测器工具重建/实际轨迹验证进行中。旧EXE已同目录before_movel备份；DLL部署遇lib_coacd.dll占用，待使用相同文件哈希核对处理。无新依赖或schema变更。

2026-11-16补充：实际为内层主仓及运动规划/工作台子仓，相关变更可用各自git diff审计；主仓F-Cburnner.sys.json已有用户变更，未覆盖。最终补充支持点选项与粗/最终角度差分离，最终版本两配置构建和整条验收进行中。

## 2026-11-16 接续：参考 bf1c0ea 的 APF（仍在验收）
用户明确要求仅参考 bf1c0ea（获得平滑无碰撞轨迹），不回退。只读 git show 确认主仓 bf1c0ea77b0e982cc8dd73cff972ca3e9a350f5f 指向规划子仓 d8afb685ecc88d5b47edcbd281a61680a9c211d7；当前 HEAD 仍主仓 e4a54e4 / 规划 2c6a389。该版成功方法包含连续实际模型 IK 种子、密集规划节点、提前绕行、完整碰撞后有序 TCP 形状恢复和窗口平滑；旧验收使用关节插值，本次必须保留 MoveL 和喷涂工艺门禁。
当前增量：GA 允许五个输出子段对应的粗控制跨度，最终仍 0.5rad；完整候选池配对，先选通过稀疏 MoveL 探针的候选链，未找到则保留 APF 绕行种子；直连可行性用于反馈 GA 的适应度和喷距扩张，不再以单点安全阻止扩张。APF 修复扰动场/预测投影失败提前退出、有限差分单侧不可投影时整次退出的问题，使用合法另一侧差分，真实距离查询失败仍拒绝。新增单侧可行场回归，修复前失败、修复后通过。
引用旧方法：稀疏 APF 失败后增加一次密集规划重试（既有 optimizationMaxJointStep=0.04），不降采样；原始控制顺序保留，独立检查器最大128中间点为有界审计。该重试重新从已接受 GA 的真实 FK 生成精确 TCP 目标并尝试连续 IK，避免旧导入目标与 GA 姿态不一致；显式 startJoints 时不改变端点分支。APF-only 恢复原有受碰撞约束的预 QP 平滑/形状恢复，但不执行 QP，最终仍重新检查完整 MoveL。
证据外层 output/movel_cburnner_20261116。Release 旧增量5/5通过；密集/平滑增量 APF+External 2/2通过（20.98秒，含 APF-only 平滑无QP新用例）；最终连续IK增量构建中。Debug旧增量有一个2秒尝试次数测试在负载下只跑1次，已将该尝试上限用例改为30秒，独立极短超时用例保留；尚待最终Debug复验。actual/paired/final_60mm为失败对照；detour/preferred/fields已标 superseded，不能当成功。bf_reference_60mm为初版引用方法实跑，当前尚未通过，最终连续IK版本需单列日志，不能冒称成功或连续碰撞证明。用户输入及场景不覆盖。
## 2026-11-16 F-Cburnner / 参考 bf1c0ea 最终完成

仅只读参考bf1c0ea/d8afb685，没有checkout/reset；主仓HEAD仍e4a54e4、规划子仓2c6a389。除前述连续IK、密集重试、单侧有限差分和平滑修复外，补修TCP辅助走廊为2*(本次选定喷距+1mm)，覆盖已授权表面姿态空间；仍保留1mm瞄准、80度锥、选定喷距锁定、0.5rad输出关节差和完整MoveL验收。

最终原始15点/原F-Cburnner/名义60mm从零运行exit0，1127.274秒，经过4轮GA反馈输出27点，15个原始表面站位全部按序保留，3个原始区间各加4点，没有降采样。前4次密集APF重试均失败；最终GA反馈后的稀疏APF通过，不能称旧版密集APF单独解决。第10点选定74.198792mm、第12点76.500000mm，其余60mm；最大相邻关节差0.429411rad，输出已重定时422.919秒。受约束平滑的路径长度8.61054→4.77345、弯曲指标0.38304→0.103651，不声称C2/加速度认证。完整APF细碰撞（<=0.00025rad）及外部独立MoveL复验（<=0.001rad）通过；本体/挂载工具对C，原检测器及网格保留。

成功证据output/movel_cburnner_20261116/envelope_60mm/report.json及envelope_60mm.log；两种TXT精确关节/时间/MoveL标记往返、78内部帧一致，FK最大残差7.8352e-11。新鲜节点最小净空0.057066mm，余量很小，仅仿真采样无碰撞，不是严格连续碰撞证明/实机认证。accepted_project同目录补齐原gun.STL，重载自身工程的Release审计通过；补修检查器verify-export仍用旧A目标的问题，改用现有检测器，生产算法和已接受路径不变，早期审计失败保留。

原VS2019 Release/Debug主程序及相关目标构建成功。参考主体Release5/5、Debug3/3；最终包络专项Release2/2（26.93秒）、Debug1/1（239.26秒），DebugGUI另已通过265.07秒。最后审计工具一行补修两配置构建通过，最终重载结果及文件SHA见output/movel_cburnner_20261116/verification_final.json和manifest_final.json。原输入/工程/模型SHA未变；用户现有场景修改保留。无新依赖、schema或公共API重命名；新增默认关闭的selectiveSupportMaxJointStep领域选项。Qt普通六轴动态播放采用实际MoveL，并逐段检查内部样本。使用说明及TXT见同输出目录，未声称手动VS F5或实机运行。
## 2026-11-16 六轴 MoveL 播放暂不考虑关节位置限位

用户授权针对 trajectory-remaining-5-intervals.txt 报 MoveL encoder limit exceeded 暂不考虑限位。根因为 MoveL 段端点预检查及中间 IK/碰撞私有场景沿用物理位置边界，而普通六轴单解 IK 已允许超限。ProjectPlanningRequest 新增 enforceJointPositionLimits=true，私有场景与 CartesianMotionSampler 共用策略；Motion Planning 六轴播放显式关闭，保留原始多圈编码器、实际 TCP 直线/姿态 slerp、连续 IK 与中间碰撞检查。GA/APF 等请求继续默认限位，无 URDF/工程 schema/依赖修改。

本轮4个生产文件、2个回归文件；超限两整圈实际 GUI 播放、TCP/FK、端点圈数、默认拒绝/显式放开、真实碰撞与 NaN 拒绝均有覆盖。Release 原 VS2019 主程序和相关目标构建成功；GUI 10.39秒通过，领域夹具修正后27.05秒通过（分次运行）。Debug 最终主程序及目标构建成功，领域231.29秒通过；GUI总耗时1047.01秒，最后300秒播放截止时4帧/2内部帧、TCP直线成立但未到终点，2个播放完成/统计断言失败，不能记为Debug GUI验收通过。早期失败及重试日志均保留于外层 output/unbounded_movel_20261116。

原2311点候选轨迹和 F-Cburnner 场景 SHA 未变；本次不是整条候选轨迹避障验收。既有 bf1c0ea 参考方法及已验收27点结果均保留。未关闭用户程序；旧 Release EXE/DLL 已同目录保存 before_unbounded_movel_20261116 副本，新版部署原启动路径，需重新启动使用。

## 2026-11-16 GA+APF GPU与30秒目标（开始）

用户要求对桌面原始15点与当前 F-Cburnner 场景从零运行GA+APF，使用本机GPU并优化到30秒。当前轨迹SHA F1142B3DD185DBC39AB9FF0901CC87C9D9A282537839D079ED6BF8A361F742B8；用户当前场景已更新为435DE8F58018E2D23A3E69B8A5A302DE9865B8207A4C3E276843763A1A59DA78，不能沿用旧场景的成功结论。硬件RTX5050 Laptop 8151MiB/591.91，i7-14650HX 16核24线程。旧1127秒记录来自runtime_support启动目录，CUDA报NVRTC缺失；正式build/Release/bin/cuda已有12.8运行库，先验证实际启用后再改算法。

计划：1)当前原场景/原轨迹真实GPU基线与分阶段分析；2)领域层批量GPU IK/候选与连接开销、APF失败重试调度优化，保留MoveL、全模型本体和工具碰撞及工艺最终门禁；3)从零计时与独立验收、相关Release/Debug构建回归。尽量不超过15源码文件，无新依赖/公共API重命名/工程schema变化；如30秒内无可接受路径，必须如实报告，不能以超时返回失败充当成功。沿用此前60mm名义喷距及原约束，不复用已算好的轨迹冒充从零。所有现有APF/六轴播放放开限位修改和用户场景保留，证据独立存外层output/gpu_ga_apf_20261116。

## 2026-11-16 GPU 加速阶段交付：30 秒目标未达成

实际 RTX 5050 Laptop GPU 批量 IK 与 MoveL 中间 IK 已接通；结果逐点 CPU FK 核对到 1e-10，失败回退 CPU。NVRTC PTX 仅进程内共享编译代码，各 owner 保持私有模块、流和查询缓冲。当前 C 工件不适配已有 GPU 挡板拟合，真实网格/工具精确碰撞仍在 CPU。没有声称碰撞全部 GPU 化。

快速搜索显式 opt-in：GaSurfaceSearchOptions.latencyOptimized 默认 false；完整搜索继续作为常规 GUI 默认，仅 GPU 批量采样/编译缓存通用启用。新增反馈配额和 APF field budget 默认均为零（保留完整预算）；快搜采用局部反馈、径向探索、物理姿态去重、提前碰撞拒绝和早期两场/最后完整 APF 尝试。修复预热候选导致 ga_schedule_incomplete 的计数错误。没有降低最终碰撞/工艺门禁。检查器新增 --fast-search、--deadline-seconds 与 Windows Unicode 参数入口。

最终从中文原路径/当前原场景从零实跑：完整模式 30.0559922 秒、快速模式 30.0615567 秒，均到达时限失败；快速完整 8 轮诊断 80.9157866 秒仍失败。困难包括原始第 10→11、12→13 区间，未发布新的合格轨迹。不能将快速失败当成成功加速，也未复用旧 1127 秒路径作为初值或本次验收。

原 VS2019 Release/Debug ProjectMotionPlanning、WholeTrajectoryCheck、相关四个专项、GaApfCdfCheck、MotionPlanningEditor、主程序最终构建成功。Release 4/4 专项 12.7165 秒，Debug 4/4 专项 200.5467 秒；含 13266 组 GPU/CPU merit 对照、96 组 IK、257 点 GPU MoveL/CPU FK、取消与多圈编码器。两配置主程序启动冒烟 exit0，分别 16.07/23.52 秒；不代表用户轨迹全程播放或实机验收。

本任务 16 个源码/测试文件任务前备份在外层 output/gpu_ga_apf_20261116/before，保留此前所有 APF/播放/限位与用户工程修改。Release 初次主程序链接因 PID41872 占用失败，原 EXE 可恢复改名为 RobotQtViewerrx64.exe.before_gpu_ga_apf_20261116，重试成功，没有停止用户程序；旧 CoACD/TBB 备份也保留，新版需重启。原输入 SHA 与本节开始时一致，C++ UTF-8 无 BOM/CRLF 及三个仓 diff --check 通过。完整证据、限制与运行方法见同输出目录 verification.json、run_summary.json、本次结果说明.md；无新依赖、schema 或公共 API 重命名。

## 2026-11-16 修复 GPU 加速后规划失败（进行中）
用户要求恢复原始15点/当前F-Cburnner从零求解。保留所有工作区修改，任务前局部备份位于外层output/ga_apf_restore_20261116/before。当前完整GPU模式不限时实跑仍在进行（current_full_no_deadline）。原1127秒CPU成功不能用30秒取消证据否定。
所有者为ProjectMotionPlanning领域：快速尝试耗尽不能冒充完整搜索无解；GPU数值无根/根全部不安全不能阻止CPU多种子补搜。计划局部修改pipeline重试调度与候选补搜，失败时从原始输入执行完整CPU候选搜索，保留GPU MoveL及缓存、完整碰撞和工艺门禁；取消/显式截止及无效输入不重试。以专项回归、Release/Debug构建和真实原输入整条从零MoveL复验验收，不复用旧轨迹。最多4源码文件，无新依赖/schema/公共API重命名；不停止用户GUI。

## 2026-11-16 加速后求解失败修复完成

- 保留全部已有修改，仅本轮4文件：GaApfCdfPipeline.cpp/.h、ExternalTrajectoryEvaluation.cpp、ExternalTrajectoryTests.cpp；任务前逐文件备份在外层output/ga_apf_restore_20261116/before。无新依赖/schema/公共API变更，无整体回退。
- 根因与边界：快搜缩小候选/跳过密集APF/早期缩短势场，且GPU部分数值根不能保证原CPU分支覆盖；前轮30秒完整模式取消不能证明无解。本轮完整默认恢复CPU多种子候选、保留GPU MoveL；快搜耗尽从原始请求完整重试一次；GPU根全被物理门禁拒绝时补CPU。取消/无效输入/已耗尽阶段预算不重试。
- 原15点、当前F-Cburnner、名义60mm从零exit0，1740.1257574秒，4轮反馈输出27点，原15站位全部保留，3区间各4支持点。第10点74.1987919mm，第12点76.4999998mm，其余60mm；最大关节差0.429410543rad，重定时422.918765秒。细碰撞0.00025rad及独立MoveL0.001rad复验通过，工程重载和两TXT精确关节/MoveL往返通过，最小节点净空0.057066mm，FK残差7.83524e-11。未放宽工艺/碰撞门禁，非严格连续碰撞认证。
- Release/Debug领域库、专项和主程序构建通过；ExternalTrajectoryEvaluation Release20.33秒、Debug440.99秒通过，含快搜耗尽只完整重试一次、无效输入/取消不重试；主程序启动Release16.4004秒/Debug27.5384秒exit0。实际w/MotionPlanningWorkbench/Editor为既有静态库，调用领域入口无API变更，主程序已重新链接新领域库。
- 初次检查器链接成功后部署因现有CoACD/TBB DLL占用失败，使用已部署且已验证的运行库、关闭本轮无变化的postbuild复制后构建成功；初次新增测试局部变量重名，改名后两配置通过。未关闭用户GUI。旧检查器及Release EXE同目录before_ga_apf_restore_20261116备份，新版部署原路径。
- 旧完整GPU对照在修复版验收后停止，最后第7轮反馈，不能记为自然失败。实测期间有并行对照/编译/回归，耗时不是独占性能基准；30秒目标仍未达成。原轨迹/场景SHA未变，C++四文件UTF-8无BOM/CRLF，原有场景与各仓未提交修改保留。最终证据外层output/ga_apf_restore_20261116/verification_final.json及修复说明.md。

## 2026-11-16 22时至11-17 08时：2311点连续性与APF速度优化（开始）
用户授权以桌面trajectory-remaining-5-intervals.txt与当前F-Cburnner场景优化到少于3000点，MoveL全程仍无碰撞，并尽可能提速APF，允许持续到北京时间11-17 08:00。该输入是2311个Cartesian矩阵，非此前15点输入，不能沿用27点结果当验收。
计划：先按六轴GUI单解/暂不限制位置限位、实际TCP和原机器人/工具/C检测器建立全程MoveL基线及几何/时间质量；随后做保留路径顺序的碰撞约束平滑与时间优化，每个候选重新完整MoveL验收，保留最佳已验证结果；分析APF剖面并优先等价的实际模型FK/Jacobian、批量/缓存与GPU开销优化，不能删除搜索覆盖充当提速；最后Release/Debug回归、主程序部署、原输入隔离计时及导入/重载复验。
所有者ProjectMotionPlanning领域，UI仅复用领域接口。保留所有工作区变更、输入场景及工具；每次修改先按文件备份到外层output/overnight_continuity_20261116/before，不reset。预计不超过20源码/构建文件，无新第三方依赖或API重命名；有必要的新选项/方法仅服务领域通用规则。完成标准：输出<3000、原端点和扫描顺序保留、定量连续性改善、当前场景/挂载工具独立MoveL细碰撞通过、速度有同输入同预算的单独计时证据。达到期限前停止新增长试验，保留并交付已验证最佳版本；未通过候选明确标记。禁止把30秒失败/降低精度当提速，现有用户程序不关闭。


## 2026-11-17 凌晨接续：2311点方案已通过，最终提速回归中

已完成的真实输入验证：`output/overnight_continuity_20261116/fair_wide_sigma2_1mm`（路径相对外层工作区）从原始2311矩阵单解开始，允许忽略位置限位，保留每站顺序/时间和原始端点编码器；位置偏离约1mm，姿态最多20度。0.00025rad完整MoveL、独立0.001rad新场景复验及两TXT精确关节/MoveL往返通过。弯曲0.689368->0.219396，关节长度1171.630->604.968，最大角速度1.625737->0.848237，最大角加速度2.747999->1.527777（沿用原时间参数）；不声称C2或保守连续碰撞认证。独立节点最小净空0.035195mm，余量小。优化489.469s，含独立复验和IO总计602.325s，仍有并行编译/测试，不是隔离性能基准。

真实FANUC GUI已播放该关节TXT，`gui_2311_movel_release.log`/`gui_2311_result.json`：2311点，0/87506碰撞、0无效状态、实际末端编码器吻合；793次显示提交全部呈现，无覆盖，95百分位28ms，播放19.292s、含加载总31.922s。此测试仅回归入口改为实际机器人/实际TCP及精确元数据，不改生产UI语义。原轨迹在细采样基线有7段中间碰撞（351、399、402、425、520、1960、2278零基），不能把粗播放无红色当细采样证据。

当前算法增量：领域新增CartesianPathRefinement，局部高斯姿态候选+相邻三站点弯曲DP、失败连接反馈、分两级仅扩展切断处姿态/位置候选、粗筛后完整细验；APF引导使用实际模型校准POE FK及批量等分MoveL（大批GPU、小批预备端点后CPU；GPU失败补CPU），最终原搜索覆盖/碰撞/工艺门禁保留。1mm窄候选版本明确失败，5mm两版已通过，不能互相混记。

最后新增困难区间候选对批量筛查以减少1857次全图重搜：CdfQueryBatch::motions与independentMotions共用evaluateEdges，缓存键/取消/样本预算/端点圈数完全保留；稀疏IK失败必须以细分辨率重试后才能剪枝。新增有序独立候选对/取消/预算回归；修复精化后保留旧qd/qdd的问题并增加用例。这个最终增量还在Release编译，尚未实跑验收，不应把旧1mm已接受轨迹宣称为最终批量版的运行结果。后续需要构建两配置、冻结后相关回归、批量版从原输入重新运行、隔离APF引导/完整规划性能及GUI复验，再交付。

主程序精确路径Release/Debug启动均exit0，18.733/54.322s；早期自动通配符误选旧APF应用和旧Smoke EXE的失败记录在app_smoke_results.json，不能当主程序测试。GUI/External Debug旧目标路径链接LNK1104且文件不存在，改用唯一目标名链接成功；未关闭用户程序。首次GUI回归补include误放文件末尾，已移到顶部，Release最终编译成功。已有OMPL缺PDB/PTrajData编码警告保留。

当前长进程与日志应通过CIM和输出目录重新确认：最终bulk Release domain build、旧版Debug External测试（最终bulk改动前启动，不能当最终通过），下一轮最终测试应单列日志。主程序/GUI需最终重链接新静态领域库。无提交/reset、无原场景或输入覆盖，无新增第三方依赖或API重命名；新增公开精化服务/选项，CdfQueryBatch新增方法仅私有实现层使用。


2026-11-17 00:50 补充：bulk版本从原2311矩阵重新求解成功，最终编码器/时间与此前wide成功版完全相同；优化394.893秒、含独立0.001复验和IO总517.547秒（有并行回归，非隔离基准）。131轮有记录搜索、3041候选对批量检查；与旧1852轮/489.469秒对照仅说明重复搜索减少，不冒称整个APF同比。最终交付目录final已经从导出工程+关节TXT另起新场景、无旧缓存完成0.00025rad全MoveL及IO复验exit0，total289.478秒；最终Qt直接启动播放exit0，2311点、0/87506碰撞、0无效、终点正确。之前隐藏启动GUI尝试不完成帧确认已终止本任务测试进程，不影响用户程序，superseded记录保留。检查器首次直接关节TXT复验在物理检查通过后因无TCP控制点导出失败，已在检查器单独从同一FK重建导出表示，两配置构建通过、完整复验通过，初次失败日志保留。生产领域源码未因此改变。主程序最终Release/Debug构建/启动均exit0，25.385/81.278秒（并行细验负载）。

14个本任务C++文件UTF-8无BOM/CRLF、三仓git diff --check通过，原输入和场景SHA未变。Release External最终32.541秒exit0；Debug最终长回归仍在运行，不能提前登记通过。停止新编译，脚本将在最终回归结束后依次单独跑APF引导核、sigma2/sigma3、原15点GA+APF前后完整对照。交付说明目前标进行中，所有最终性能结论需要等待这些新证据。


## 2026-11-17 01:31 接续状态（仍未最终交付）

- bulk最终 External Release 32.541秒、Debug 2473.914秒均exit0，含新增独立候选对/取消/预算/导数清理和实际平滑复验。此完整单测在下面显式16 worker上限修改之前；默认<=8的行为不变。
- 完成无并行编译/回归的测量：APF引导核原始2311/全部2310边，同一0.001均分网格32.3971秒->8.9940秒、判定一致，包含真实GPU启动开销，不是整流程提速。isolated_sigma2_1mm优化304.536秒，总417.483秒，输出与推荐版一致；isolated_sigma3_1mm总385.068秒，成功但bending0.237411、acc1.56101均劣于sigma2的0.219396/1.52778；sigma3长度550.953/速度0.81956/最小净空0.07345mm更好，保留对照，推荐几何仍sigma2。
- 首次原15点完整对照参数用8个GA workers，被既有1..3门禁拒绝，均未进入APF；isolated_before_ga_apf_15和isolated_after_ga_apf_15是无效基准，不能称算法失败或提速成功。后续脚本已改为3。
- 为测试长轨迹精确碰撞并行提速，只把CdfQueryBatch.cpp显式requestedWorkers上限8改为16，默认自动/选项仍8，资源不足的降级保留；备份before/CdfQueryBatch_before_explicit16.cpp。没有改GA workers上限。Release/Debug领域、检查器、主程序、Qt回归全部已重新链接。新检查器名字ProjectMotionPlanning-ContinuityParallel.exe及Debug的ProjectMotionPlanning-ContinuityParallelDebug.exe；旧ContinuityBulk.exe仍是cap8快照。
- 本机Release真实场景16-worker safe32通过、已知碰撞原edge351（2点端点安全）正确以state_in_collision拒绝；query_profile均显示实际16 workers。Debug同样正反检查在执行，safe32从01:24:29开始，初始化很慢，进程PID40248，内存约266MB、CPU约335秒，尚未输出验证进度，不要提前判通过。不要关闭用户进程。
- 当前唯一活动脚本session89992：output/overnight_continuity_20261116/run_parallel_and_valid_comparison.ps1。顺序为Release/Debug各safe32及colliding_edge351；然后隔离raw2311同sigma2参数的workers12/16完整精化；最后旧before_checker和新Parallel检查器各用合法GA workers3跑原15点完整GA+APF。状态parallel_status.json，结果parallel_results.json。旧isolated脚本session18281已完成。
- 最新cap16构建日志build_explicit16_domain_release/debug、build_explicit16_tool_release/debug、build_app_explicit16_release/debug、build_gui_explicit16_release/debug都成功；主程序新重链后还需最终启动，Qt也需在安静条件下再播最终交付TXT。此前cap8交付几何/独立fine/真实GUI验证全部有效，文件已放final；GUI旧hidden启动被终止的本任务进程保留superseded，直接启动通过52.877秒、播放36.58秒、0/87506碰撞、0无效、p95 33ms、终点正确，最大心跳13.5秒受当时负载，最后建议安静复验。
- 后续按12/16真实时间选择是否保留显式16上限；若无收益，仅撤回本任务这一处上限变更，不整体回退。推荐几何sigma2，交付脚本最后使用实测最佳worker与最新Parallel或重新统一构建的检查器名字。最终比较完整APF合法3线程前后结果，必要时修复，不许用无效输入或缩预算冒充提速。更新final说明、最终独立细验/GUI/主程序冒烟、源输入和产物hash、中文审计/快照。原输入/场景不能覆盖，C++必须UTF8无BOM/CRLF，仍禁止主动子代理。允许到08:00，无需耗满，当前01:31。


## 2026-11-17 03:41 接续状态：最终几何冻结，旧/新完整 APF 顺序对照中

- 推荐几何仍 sigma2 / bending1000 / 约1mm和20度走廊，2311点。新增显式碰撞查询上限16已在真实CAD的Release/Debug正反例通过：safe32均成功；原351边端点安全但MoveL中间碰撞，均以state_in_collision正确拒绝。Debug初始化16场景约740秒，safe32全流程2217秒、负例1225秒，不能误认死锁或算法性能。
- 隔离2311完整精化对照：workers8优化304.536s/总417.483s；workers12优化306.171s/总420.407s；workers16优化297.013s/总411.440s。三个版本导出的2311个精确关节角和时间逐值完全一致，物理细验均通过。16仅约1%-3%改善，保留为显式选项、默认自动仍8，尚不宣称统计保证。
- 唯一重负载脚本session89992仍在run_parallel_and_valid_comparison.ps1：当前isolated_before_ga_apf_15_valid3，02:35:59启动，03:40仍在第四反馈附近GA阶段，未结束；不能拿旧1740秒历史跑过结果冒充这次基线。之后自动跑isolated_after_ga_apf_15_valid3。旧/新均原15矩阵/当前场景/GA workers3/60mm/完整预算，尚不能登记任何整流程提速倍数。当前原15文件SHA f1142b3dd185dbc39ab9ff0901cc87c9d9a282537839d079ed6bf8a361f742b8，原文件mtime11-16 15:15未变，快照original15_comparison_input.json记录于03:30。
- 已排队最终验证脚本session29006：run_final_verification.ps1。仅每10秒读parallel_status，等待前后完整对照都结束且成功，期间不制造重负载。之后collect_final_evidence.py核对3个线程数输出/安全正反例/原输入源码UTF8 CRLF及3仓whitespace；选最快设置，然后最终TXT+导出工程重新0.00025rad细验到final_latest_fine、安静Qt生产播放final_quiet_gui、最新Release/Debug主程序精确路径启动，最后finalize_delivery.py生成final中文说明、性能和SHA索引。任何失败会停止，不可提前称最终脚本成功。
- 新增collect_final_evidence.py和finalize_delivery.py仅output内证据脚本，无生产C++新增改动。最终几何及旧完整细验/GUI已通过，final目前说明仍标进行中。最终脚本未执行前请勿用最后版本交付结论。
- 下一步：继续监看顺序完整APF对照，若加速后失败，按同输入同预算诊断；若旧基线本身失败，不能用成功速度倍数描述，应该如实区分。截止08:00，若基线异常长，最晚05:30考虑限制本任务额外基准并优先跑新版及最终交付检查，不停止用户进程。当前未新增cpp、未回退、无第三方依赖/schema/公共API重命名。
- 最后需要审阅自动生成说明，补中文agent_change_audit最终条目、刷新源输入/产物SHA及whitespace，确认自己的测试进程退出后交付。实际APF引导核32.397->8.994秒匹配判定已可靠，不能当整个APF倍数。


2026-11-17 05:17 追加：旧版原15点合法3线程完整对照成功，pipeline6374.6435秒/含导出6377.7472秒，27点、原控制保留、MoveL及IO复验通过；此前历史1740秒不能与本次单跑混用。新版04:22:20启动，当前第三轮密集APF中，前两次密集约714/690秒，仅小幅改善，不能将3.6倍引导核宣传成整流程倍数。仍在运行session89992。为使用剩余夜间窗口进一步改善当前2311点，已停止仅等待状态的本任务helper PID36328（session29006，未启动重负载，superseded记录已存），改为新session4604执行run_continuity_weight_sweep.ps1：先等完整15点前后对照结束，再从原2311矩阵以16线程依次测权重2000/5000/10000，保持sigma2/1mm/20度/内部.00025和导出.001；每次900秒上限、最晚07:15停止额外候选，超时不计成功。select_smoothness_candidate.py仅在完整通过、端点时间精确、速度/加速度/关节长度/节点净空均不差于权重1000时选弯曲最低者，复制到final并生成新图/实际原矩阵偏差，否则保留baseline16。选择完成后同一helper调用run_final_verification.ps1完成fresh .00025、安静真实GUI、两配置主程序和最终说明/SHA。相关collector/finalizer已适配可能的新权重和动态质量/GUI样本数，尚未执行完成，不可提前认通过。没有新生产C++修改。当前约05:17，至08:00约2小时43分。最后补audit、刷新hash/whitespace、检查所有测试退出。

## 2026-11-17 夜间连续性与 APF 加速：最终验收完成（2026-11-17 06:36）

最终可交付目录为外层 output/overnight_continuity_20261116/final；推荐 optimized_joint_angles.txt，2311点，sigma2/weight1000/workers16。额外2000/5000/10000均成功但未满足预设综合不劣条件，因此不替换。新场景0.00025rad独立MoveL、最终真实Qt播放0/87506碰撞/0无效/终点正确、两配置最新主程序启动全部通过，helper session4604已exit0。所有最终证据、SHA与中文说明已生成，文档追加后重新刷新collector/finalizer索引。

质量：弯曲降68.17%、关节长度降48.37%、按原时间戳计算的离散速度/加速度峰值降47.82%/44.40%；原时间/首尾编码器/圈数/站位对应顺序保留，位置/姿态最多约1mm/20°变化，节点最低净空仅0.035195mm。不是C2、连续碰撞或实机认证。独立基线原输入有7个中间碰撞区间，推荐连接已全部复验。

速度：当前2311原始矩阵从零精化297.013秒，含0.001复验/导出411.440秒；最终额外0.00025新场景复验257.908秒。APF引导核32.397→8.994秒，但原15点完整pipeline6374.644→6298.804秒（仅1.19%），累计APF减少3.55%；两者不可混用。精确网格碰撞仍CPU，无缩预算/降精度。默认自动workers仍8，显式最多16。APF加速进入生产，连续性重算入口为领域服务和脚本，未自动串入全部GUI工艺流程。

原文件/场景hash未变，14任务源码UTF8无BOM/CRLF、三仓whitespace通过，所有已有用户修改保留。没有回退/新依赖/schema/API重命名，新增领域精化服务/采样方法。细节见同日最终agent_change_audit条目与final/优化说明.md；后续不得将旧失败/被替代尝试、无效GA8线程基准或历史并发计时当当前结论。

## 2026-11-18 喷枪尽量水平并保持无碰撞（开始）

用户要求修正 overnight_continuity_20261116/final/optimized_tcp_mm.txt（2311点），当前F-Cburnner场景保持无碰撞。暂按实际喷射轴TCP+Z尽量平行世界XY理解，已询问是否其实指枪体/手柄，等待可选澄清；原喷射轴倾角均值49.639度、最大89.076度。场景SHA仍435de8f...，TCP原文件SHA ca31d197...。原轨迹/场景不覆盖，不丢弃当前其他blade-region工作及以往规划修改。

计划在ProjectMotionPlanning领域已有CartesianPathRefinement中增加默认关闭的水平软目标，固定TCP位置/点数/顺序/时间，允许首尾姿态调整，每点保留原安全关节作为候选。优先保证真实本体/挂载工具对C的原检测器、所有MoveL边0.00025rad细检，失败不得导出成功；然后新场景独立复验和实际Qt播放。仅4个相关源/回归文件，备份在外层output/horizontal_gun_20261118/before；不引入新依赖/schema或公共API重命名，新增可选领域字段。若完全水平不可行，交付已完整通过并量化改善的安全折中，不把未验证候选当成功。


## 2026-11-18 法向保持的连续避障（进行中）

main，任务输入为桌面 trajectory-remaining-5-intervals.txt 和 F-Cburnner.sys.json。起始三仓状态干净，既有水平姿态任务源码保留。新增独立 ProjectMotionPlanning 领域服务、检查器和 MotionPlanningEditor 分页，不调用旧 GA/APF，不新增依赖、不改旧方法。基本不变量：输出各结点 TCP 与原路径对应位置、喷射轴保持一致；实际执行为关节线性插值，按几何二阶导界限制弦误差，仅保守碰撞 Clear 接受，独立场景重验所有弦段。输入不覆盖，输出为新轨迹。原始 MoveL 独立基线 2311 点、7 条边内部碰撞，证据外层 output/spray_normal_continuity_20261118/baseline。风险：保守检测覆盖/预算不足必须失败；法向轴旋转自由度可能不足；不得把采样当连续证书；工艺元数据需随新增点同步。构建两配置领域/Qt/主程序、真实场景运行、导出回读及取消/失败门禁。


## 2026-11-18 落点保持连续避障：实现与完整轨迹已通过，最终验证收尾

新增独立 ProjectSprayAxisContinuityService、SpraySurfaceReference 三角网格射线 BVH、检查器及 Motion Planning“落点保持连续避障”分页，不调用旧 GA/APF 修复方法。用户明确允许改变喷射法向；原 +Z 射线未命中 C 的点按用户确认视为非喷涂转移段。有命中时保持原首命中点，必要时围绕该点调整 TCP；本次实际所有输出节点 TCP 近乎未移动。优先在原源边内部使用姿态 bump，保留原始控制点，失败才尝试邻近控制姿态。候选经快速碰撞筛选，独立保守连续审计反馈碰撞站位继续修复。

最终外层 output/spray_normal_continuity_20261118/final：2311 原点，117473 输出点，117472 关节线性弦段全部连续证明通过；953.963 秒。节点 TCP 最大误差9.998e-11m，落点最大误差6.333e-10m，连续 TCP 偏差上界0.5000001mm；姿态最多15度，原控制姿态调整数组全0。88471个原射线命中节点、29002个非喷涂转移节点。原7条问题边351/399/402/425/520/1960/2278均处理。额外净空0，原检测器9对象8有效对（机器人/挂载枪对C），默认不检查模型关节位置限位；不承诺动力学或实机认证。落点约束是逐输出节点成立，不能写成每个连续时刻落点严格一致；连续碰撞证明则覆盖整条执行关节弦段。

连续证书用真实几何距离与保守位移界递归验证，不把 MoveL 定步长采样当连续验收，也不把空配对当安全。SDK general motion query 的 AABB 不能证明本 CAD 紧邻路径，故使用领域内冻结对象、effective pairs、精确距离 Lipschitz 下界、祖先杠杆及二阶余项界；未知/预算不足/取消一律不交付部分结果。最终沿用同一不可变场景中未变化源边的证明。

兼容扩展 V1 轨迹文本的可选 spray_execution/process_metadata 字段，关节/时间/插值和喷涂标记精确回读，损坏数量拒绝；TXT 导入不伪造新场景连续证书，控制点编辑清除旧证书。GUI 用独立 QThread 计算、文档 mutation 保存为新轨迹、保留原轨迹，并提供报告/导出/播放。修正既有六轴播放强制 MoveL 的旁路：明确 joint_linear 时遵守该语义，并按相同关节路径采样碰撞；未声明的旧六轴仍保留原 MoveL 行为。

Release/Debug领域/检查器/GUI/主程序已构建；两配置主程序启动exit0；Release完整导出回读117473行、无检测器/取消/端点安全中间碰撞负例通过，Debug对应负例通过。Release真实GUI从6点原始碰撞输入触发新分页计算、保存新轨迹、原轨迹保留以及77点播放通过；85点测试确认显示中间姿态严格在关节弦段。完整GUI232809碰撞状态均0、无效0、终点正确。全量路径在8ms工作预算下只显示节点，因此不应要求它必然渲染非节点中间姿态；该插值断言由短轨迹测试覆盖。最终完整GUI断言修订后的重跑与Debug正例仍在执行，后续追加最终状态，不能提前视作全部结束。

本次16个相关C++/CMake文件，无新依赖/API重命名，所有既有水平姿态等代码保留，未提交。C++ UTF8无BOM/CRLF与三仓git diff --check通过，最终源哈希需在测试代码定稿后刷新。原输入与场景SHA与11-17审计相同。report的surface_sources含既有UTF8/CP936错码路径，实际现存C.STL可按逆转换唯一恢复，manifest同时记录逻辑字符串和真实路径/SHA；不修改既有资产编码策略。


2026-11-18 最终追加：所有必需检查已完成。整条GUI最终exit0，0/232809碰撞、0无效、全部显示姿态位于关节弦段、终点正确；Debug驻留真实CAD精确距离正例/原碰撞负例/回读、两配置主程序启动与旧MoveL播放回归通过。额外Debug6点慢压力探针主动停止，不计成功。详见同日agent_change_audit最终条目和外层verification_final.json；最终交付final目录。无仍需等待的任务程序。


## 2026-11-19 AAAA通用修复与稀疏MoveL（开始）

用户要求修复AAAA.txt同场景报错并改善通用性，同时输出尽量接近原点数，边连接必须MoveL。当前三仓已有11-18未提交修改，全部保留并逐文件备份到外层output/spray_movel_20261119/before。已复现2200点AAAA在零基区间9搜索耗尽，165条被拒边，不能归因导入。计划在现有领域服务中替换稠密joint_linear输出为稀疏MoveL控制点；先诊断节点碰撞/IK分支，必要时允许修复源节点及相邻连接；表面首落点约束、原站位/时间/源工艺保持。碰撞检测内部细分不导出，优先原点数，必要支持点经删减和独立MoveL验收。UI及报告必须明确验证语义/分辨率，不能把采样等同连续证明；有严格区间界才称连续证书。最终用AAAA与原2311双输入、导出回读、失败/取消、两配置构建和GUI播放验证。


## 2026-11-19 AAAA通用修复与稀疏MoveL：最终完成

用户要求修复AAAA.txt报错并把旧11万点输出改为接近原点数、点间实际MoveL。最终外层output/spray_movel_20261119/aaaa_final14为2200→2367点，original_final14为2311→2318点；482.544/219.970秒（有并发构建和测试，非独占性能对照）。原输入、场景和旧结果保留。两输入每个原站位、时间均保留；原节点位置误差<8.84e-8mm。AAAA新增局部点最大30mm/30°，原2311结果位置近乎不变/最大15°，节点落点误差<6.10e-8mm。最终以quality_final.json、manifest_final.json、verification_final.json和使用说明.md为索引。

根因是AAAA165条MoveL内部碰撞，原2200节点安全；转移段位置锁定与默认15°/10mm过紧。领域ProjectSprayAxisContinuityService改为保留原控制点、必要局部支撑、保持首落点的姿态/喷距搜索、转移点限幅移动和小分层图。内部验证细分不导出，execution motion明确cartesian_linear。连续审计发现原细采样未捕获的零基1945碰撞和1837极窄间隙后，反馈到局部重新搜索，点数仍2367。只在同次不可变场景内按精确端点键复用已通过的独立验证/连续证明，未知不接受。

保守MoveL连续审计使用实际TCP位置直线+姿态slerp、解析chart Hessian/三阶余项的逆函数收缩球、关节杠杆或末端固定链刚性位移包络、网格BVH/SAT投影分离下界；非三角网格保留SDK精确距离退路。修正C碰撞objectID与runtimeID不同导致的静物误判、attachment:gun_attachment标识及ee_link固定后继到J6的刚性识别。未调用旧GA/APF、无新依赖/API重命名；默认倾斜30°、TCP30mm，优先小偏差，最终输出限额30000。场景仍为9对象8有效对，净空0、位置限位默认关闭。喷涂落点仅输出节点严格保持，MoveL中间落点不保证相同；未重定时/动力学认证。

本轮相对任务开始before备份实际改9个源/CMake文件，在前轮16文件集合加私有SprayMoveLBounds.h，共17相关文件。UI替换无效的插值点数容差为MoveL检查步长与输出点数上限；新结果清除旧ik_solver/points语义，四轴XYZR原播放分派保留。导出有process metadata时实际喷距同步更新，未命中转移行清除旧距离。CMake仅对SprayAxisContinuity.cpp追加MSVC /bigobj以修复Debug C1128；Release主程序链接占用通过保留旧exe改名后重建解决，未停止用户PID16476。

两条完整结果独立0.00025rad MoveL回放和全部连续区间审计通过，导出关节/时间/MoveL/喷涂标志/站位精确回读通过，损坏mask拒绝。最终完整真实GUI：AAAA 0/215068碰撞/0无效、原轨迹0/198524/0无效，终点正确；显示TCP位置/姿态符合MoveL和slerp（最大位置8.59e-11m），并通过20次preview clear。真实新分页从6点原输入计算保存7点、保留源并实际播放通过。Release无检测器、取消、禁用全部自由度负例、点数上限拒绝；网格平行/共面/相交与真实模型72项Hessian有限差分（最大8.033e-9）通过。Debug实际CAD静止2点MoveL连续审计、导出及7点真实MoveL播放通过，Release/Debug领域/检查器/工作台/主程序构建与启动通过。早期Debug六点搜索与零自由度压力测试很慢后停止，仅其已过的无检测器/取消作诊断，不计完整通过；完整负例门禁以Release自然exit0为准。旧版本探针和AAAA首次细采样通过但连续审计失败的候选均非最终交付。

最终C++/CMake均UTF-8无BOM/CRLF，三仓git diff --check通过；未覆盖原场景/原始轨迹，未提交或整体回退已有修改。详细源码/输入/结果SHA与验证退出状态在上述证据目录。


## 2026-11-20 Azhaun / F-Aburnner 连续避障（进行中）

用户要求用现有程序跑通2400点Azhaun轨迹。首次运行因场景启用虚拟挡板被motion_baffle_uncertified拒绝，非轨迹导入失败。现有源码与前次修改保留；任务前备份及输入SHA在外层output/spray_movel_azhaun_20261120。领域VirtualBaffleEnvironment补充旋转关节球几何位移包络，SprayAxisContinuity在已验证MoveL逆函数球内同时证明无限挡板/孔口与所有机器人、挂载枪的分离，不关闭挡板或降低验收精度。影响3生产文件及挡板专项回归，新增加法领域方法，无依赖/schema变更。验证：Release/Debug专项构建回归、完整实际输入修复/连续审计、导出回读与GUI播放；不覆盖原输入或场景，不停止用户PID49228。


## 2026-11-20 Azhaun最终状态

用户指定Azhaun.txt及F-Aburnner.sys.json，最终外层output/spray_movel_azhaun_20261120/transfer_offsets：2400→2480点，新增80点，原站位、时间全部保留，实际cartesian_linear MoveL。领域计算3207.628秒（约53.46分钟，非独占性能基准；前置诊断另计）。原轨迹/场景/模型资产SHA未变，用户原主程序PID49228未停止。

实际原输入含198个控制点碰撞。生产领域VirtualBaffleEnvironment新增完整祖先链旋转关节球位移包络；MoveL逆函数球联合证明网格及启用的无限挡板，未关闭挡板、未绕过SDK通用motion_baffle_uncertified守卫。源节点增加确定性细搜；非喷涂支撑继承修复端点三维位移，解决旧两版在零基1930段失败，第1932段3支撑通过。支撑姿态提示只排序、每候选重新IK/碰撞验证。初筛0.001rad，最终独立0.00025rad与完整连续审计保留。独立复验发现441段挂载枪/挡板内部碰撞并反馈修复，全部2479条连续连接最终通过。

本次相对before备份改5个源文件：VirtualBaffleEnvironment.h/.cpp、SprayAxisContinuity.cpp、VirtualBaffleTests.cpp、MotionPlanningEditorWidget.cpp。新增领域包络方法，无新依赖/schema/API重命名；UI仅扩大显式上限，默认仍30度/30mm。运行工程副本修正gun资源相对路径并把gun_attachment加入工件A碰撞选择集；冻结9对象8有效对，另检查全部机器人碰撞几何/挂载工具与无限挡板。原场景未覆盖。显式上限180度绕轴/180度倾斜/150mm TCP、净空0、关节位置限位关闭；不做动力学重定时。

独立Python逐输出点核对原A.STL首落点，最大误差9.224e-8mm；1871喷涂/609转移点。62个原控制点位置变化>0.001mm，约97.4%位置基本不变；原点平均1.253123mm、最大140.052551mm；含支撑最大150mm。喷涂原点最大89.616557mm，全部喷涂输出点最大149.145653mm，喷涂姿态最多60度，转移姿态约179.997156度。严格落点仅输出控制点，中间时刻不承诺与原参考落点相同；结论限于配置静态碰撞范围，非实机认证。

Release/Debug最新检查器、主程序及Release GUI回归构建exit0；挡板512组BVH/完整网格与GPU/CPU、关节球正反例两配置通过，实际场景静止MoveL连续审计及两配置主程序启动通过（后两者在仅搜索排序/转移偏移改动前）。最终精确关节/时间/MoveL/喷涂mask/站位回读、损坏mask拒绝、编辑清证书通过。真实最新GUI完整播放2480点，0/158571碰撞、0无效，实际MoveL/slerp最大位置8.67741e-11m/姿态6.106e-9rad，终点正确，20次preview clear通过。但p95帧616ms超过测试<100ms，最大心跳1156ms，因此该GUI回归exit1，唯一失败断言为帧耗时，必须保留为性能限制，不能称全部回归通过；未修改验收标准。

所有5个C++文件UTF-8无BOM/CRLF，三仓git diff --check通过；source_audit.json、task_source_changes.diff、manifest_final.json、quality_final.json、verification_final.json及使用说明.md保存最终证据。早期30/100mm或未继承转移偏移的失败、停止的500mm诊断不记成功；原输入/旧结果/各仓既有未提交修改保留，未提交。

## 2026-11-23 ROBOGUIDE 速度统计功能

在已有通用 ROBOGUIDE 自动发现、关节/TCP 采集和 WORLD/当前 UT 位姿读取基础上，增加基于真实时间戳的速度统计服务及数字孪生面板。遥测历史最多保留20000帧；用户可输入 elapsed_s 起止区间，面板分别绘制 TCP 线速度/角速度和各关节绝对速度，并显示平均值、最大值与有效样本数。速度只由相邻有效样本的实际 elapsed_ns 差分得到，不使用名义请求周期；WPR 跨 ±180° 时采用最短角差。新增纯遥测测试、区间筛选测试和 Qt UI 统计分页测试。DigitalTwinWorkbench、RobotViewerCore、RobotTelemetryTest、RobotQtViewer-SprayMeasurementSmoke 的 Release/Debug 构建与 RobotTelemetrySession、RobotQtViewerSprayMeasurementSmoke 两配置回归通过。实际工作站采集证据保留在外层 output/roboguide_speed_20261123；本次打开的工作站处于静止状态，152帧统计结果为零速度，因此未把静止采集宣称为运动速度验证。
## 2026-11-23 速度图独立窗口与字体修复

根据反馈，将数字孪生速度分析从单纯内嵌区域改为“实时数据/速度分析”顶层分页，并增加可调整大小的独立速度分析 QDialog。独立窗口包含 TCP 末端速度、机器人关节速度两个分页，打开时恢复最近一次统计结果，避免窗口初始显示为空图。面板与窗口按系统字体优先选择 Microsoft YaHei UI、Microsoft YaHei、Noto Sans CJK SC 或 SimSun，源文件保留 UTF-8 无 BOM/CRLF 兼容 MSVC。TCP/关节曲线增加采样点标记。Release/Debug DigitalTwinWorkbench 编译和 Qt 喷涂/数字孪生回归均通过；新增独立窗口、分页和可见高度断言。截图与清单见外层 output/roboguide_speed_20261123。
## 2026-11-23 速度曲线拆分

进一步将速度图拆分为 8 个独立分页：TCP 线速度、TCP 角速度以及 J1～J6 关节速度。每个分页只显示一条曲线、采样点、对应单位和独立纵轴范围，内嵌页和独立速度窗口保持一致。Release/Debug DigitalTwinWorkbench 编译及 Qt 喷涂回归均通过；回归检查分页数量、标签、曲线可见高度和独立窗口内容。
## 2026-11-23 Motion Planning 轨迹线与派生点显示

Basic Planning 的 Trajectory Control Points 增加默认开启的橙色导入轨迹线开关。新增“生成喷涂轨迹表面点”：使用每个已记录喷涂测量的距离，沿控制点 TCP 局部 Z+ 生成绿色表面点；新增“生成固定偏移距离点”：通过 QInputDialog 输入毫米偏移，沿局部 Z+ 生成蓝色点。表面点和固定偏移点各有默认开启的显示开关，视口叠加层支持独立清空和刷新。新增视口端口与 ProjectScene 派生点接口，保留原轨迹点/姿态显示和橙色轨迹线。新增控件使用主系统 legacy catalog，支持 en-US/zh-CN 动态切换。RobotViewerCore、MotionPlanningEditor Release/Debug 编译及 TrajectoryTransfer receiving Release/Debug 回归通过。
## 2026-11-23 派生点显示尺寸与负偏移

将绿色喷涂表面点和蓝色固定偏移点的显示半径缩小为独立的小球半径，避免遮挡轨迹。固定偏移输入范围扩展为 -100000～100000 mm，正值沿 TCP 局部 Z+，负值沿 TCP 局部 Z-，对应提示和中英文目录同步更新。RobotViewerCore 与 MotionPlanningEditor Release 增量编译通过。
## 2026-11-23 速度分析时间窗口平均方法

数字孪生速度分析新增时间窗口平均方法。用户选择最小计算时间间隔后，算法对窗口内所有相邻有效采样段按实际时间重叠进行加权积分，分别计算关节速度、TCP XYZ 线速度和 WPR 角速度；采样不均匀时使用真实 elapsed_ns 权重，不使用末点减初点除以时间。原相邻采样瞬时差分方法保留，内嵌页和独立窗口均可选择方法与最小窗口。遥测单元测试、Qt UI 回归 Release/Debug 通过。
## 2026-11-23 喷涂表面点方向选择

“生成喷涂轨迹表面点”现在点击后先弹出 TCP Z+ / TCP Z- 方向选择窗口，再使用每个控制点的喷涂距离沿所选局部法向生成绿色表面点。固定偏移点的正负毫米输入保持独立，负值沿局部 Z-。MotionPlanningEditor Release/Debug 编译通过。

## 2026-11-24 数字孪生关节跟随与独立末端轨迹

- 目标：数字孪生增加显式场景跟随与轨迹显示开关。通信和CSV仍归Telemetry Session；DOF匹配及运行关节更新归ProjectScene，Qt面板只发意图，控制器通过注入端口驱动运行场景，MainWindow仅组合注入。不新增模块或第三方依赖，不写外部控制器。
- 按完整可动自由度数唯一匹配，按模型dofIndex映射FANUC度/mm至弧度/m，不截断、归一化多圈关节。无匹配、多匹配或非有限值时不修改机器人，面板显示原因。
- 场景显示按最新有效通信帧更新，同一sequence/接收时间不重复应用；GUI轮询20ms，数值表100ms。原始CSV采样不受影响。独立青色末端轨迹使用实际场景TCP正解；无工具时使用唯一末端连杆。隐藏仍保留/继续采集，停止通信保留曲线，新通信会话和项目替换清空。最多保留20000个去重顶点，避免长时间采集无限占用内存。
- 验证计划：Release/Debug主程序与喷涂/数字孪生烟测；覆盖默认关闭、实时开关、重复帧、隐藏保留、单位转换、无效组原子拒绝及原播放轨迹互不清空。实际运动工站与场景模型映射暂不冒称已验证。

- 验证进度：Release主程序构建及自动启动退出0；Release/Debug喷涂与数字孪生烟测均通过（Spray smoke failures: 0）。新增实测夹具验证DOF唯一匹配、度/mm转弧度/m、非法组不发生部分赋值、重复帧跳过、关闭跟随停止赋值、轨迹隐藏仍收集、独立于规划轨迹及项目替换清空。Debug主程序最终构建及自动启动退出0。Release/Debug验证均完成；未进行ROBOGUIDE运动工作站与具体场景模型的实际联调。

## 2026-11-24 ROBOGUIDE 场景对齐与速度算法修正（完成，保留Debug时序限制）

- main，保留全部原有未提交变更。根因：直接将 FANUC J3 赋给相对串联 URDF J3，缺少 J2+J3 耦合；两个控制器真实姿态均独立验证。修复归 ProjectScene 运行映射，完整 J1～Jn 按轴名对应，特定 m710ic_50 六轴链/方向/旋转约定才启用耦合，任意六轴不通用套用。不修改规划关节语义、通信原值或工程基座/工具。
- 速度检查确认原 WPR 分量差长度不是物理角速度，且统计对样本等权平均、TCP 无效当零。ExternalRobotTelemetry 统一有效段计算，使用四元数相对旋转、真实时间和路程积分；窗口前缀积分，完整窗口/缺失数据规则明确。DigitalTwinTelemetryPanel 显示无效区间断点与无有效数据提示。接口及依赖不变。
- FANUC WORLD 位于此模型 wbase，较 base_link 高565 mm；只在比较中作坐标转换，不平移机器人或工件掩盖错误。新增实际模型回归检查轴定义/XML乱序/多圈/无效组/非FANUC模型与两次独立 Robot Server WORLD TCP 数值。纯遥测回归覆盖非均匀时间、往返、奇异WPR、等价WPR、±180、UF/UT改变、无效值、关节维度及20000帧窗口。
- 验证目录 C:/b/rs103_tests，Release/Debug主程序、喷涂/数字孪生烟测、纯遥测测试和启动。实际只读联调证据外层 output/telemetry_alignment_20261124，工作站自动发现，无控制器写入。首次Qt回归两个失败来自测试夹具复用已初始化场景，改为独立场景和独立文件后复测；真实FANUC两姿态数值比较首次即通过。

- 最终结果：Release/Debug 主程序均构建成功，两配置主程序自动启动退出0；原外层 build/Release/bin/RobotQtViewerrx64.exe 已备份并更新，部署路径启动退出0。Release 最终 CTest 2/2通过（完整喷涂/数字孪生烟测8.71秒、遥测1.63秒），Debug 纯遥测通过，新增真实FANUC轴映射、两个独立WORLD TCP数值和UI跟随检查全部通过。
- 如实保留限制：Debug完整喷涂回归串行复测仍有2项原有播放时序断言失败（300ms回放采样计数、长播放GUI心跳；2001帧全部到达，最大心跳1109ms超过1000ms阈值）。未放宽断言、未改动播放实现或将完整Debug回归标为通过。初次并行验证另有CMake配置锁超时、DLL被测试占用的部署失败，后续串行构建已恢复。
- 实际当前工站自动发现 JHA_A_AZ500_20261120/Robot_1，采集150帧 WORLD/UT1，同一采集区间机器人静止；两种生产速度统计均有效且为零，不能宣称完成运动速度联调。独立URDF/Scipy复验该姿态最大0.000068mm/0.000006deg，另两组场景SDK FK回归最大0.000090mm/0.000008deg。运动、往返、不均匀采样、WPR奇异/等价姿态、多圈和20000帧窗口用数值回归覆盖。
- 证据、程序前版本备份及最终哈希见外层 output/telemetry_alignment_20261124。无新增接口/依赖或控制器写入，6个本次修改C++文件UTF-8/CRLF，git diff --check通过；原有用户修改全部保留。


## 2026-11-25 严格固定TCP与落点的连续避障

用户明确固定原TCP位置及喷涂首落点。两固定点决定喷射轴，改变法向的等距落点旋转必然移动TCP，已说明；严格模式只允许命中点绕喷射轴旋转，转移点原地姿态变化。现有源码未提交改动全保留，修改前备份外层output/spray_fixed_controls_20261125/before。当前F-Aburnner与11-20版本不同（初始关节、检测器及已有轨迹变化），重新冻结输入SHA并重建仅绝对资源路径的副本，未删检测器。零位移基线在253点失败。计划：领域约束策略统一固定TCP/等距落点旋转/兼容原限幅搜索，确定性绕轴细搜及多种子IK、明确预算耗尽诊断；GUI/CLI显式选择，保持连续MoveL审计门禁。验证：几何不变量正反例、当前场景严格实测、Release/Debug主程序/检查器构建及真实运行，无法求解时不得交付旧150mm偏移结果。用户PID18508保持。无新第三方依赖，预算10个相关源/测试/界面文件左右。

用户后续明确：TCP允许围绕原表面落点移动，只要保持原喷距、变化规律且形状接近原轨迹。因此本轮最终采用surface_pivot_fixed_distance（页面/API默认），严格FixedTcp作为明确可选模式保留，不能把TCP严格不动当最终要求。全量原控制点修复后进行4轮交替偏移场平滑，2229次安全更新；70条原MoveL连接需修复，完整运行进行中。固定模式初测第253点失败仅诊断，不是最终选用策略。

## 2026-11-25 独立控制点/连续轨迹喷涂测量（完成）

- main，保留现有未提交变更，相关文件备份外层 output/spray_direct_20261125/before。Basic独立计算按钮，TCP控制点无需逆解/播放；连续按可设时间步采样真实TCP并重新求交，已解关节轨迹按原运动模式，结果原子替换并复用双分页与真实场景选点。测量不驱动主场景机器人。
- 场景ProjectScene统一supplied-world-pose测量入口，原播放复用同一BVH/交点/有符号角度；Qt端口仅透传，控制器编排且使用既有领域插值。预计16源/配置文件，接口仅添加，无依赖/schema更改。验证控制点无逆解、Z正负、连续内部命中非曲线插值、取消与原场景不动、Release/Debug构建和专项UI/几何回归。

- 验证结果：Release/Debug主程序均已构建，两配置隔离运行目录启动退出0；外层build/Release/bin原EXE及两语言目录已备份后更新，部署路径启动退出0。Release完整喷涂/数字孪生回归、碰撞条件回归，以及Release/Debug独立测量UI和真实项目测量回归通过；Debug供给TCP几何专项通过。未重跑与本任务无关的旧Debug完整播放性能回归。
- 实际F-Aburnner.sys.json与桌面AX_transformed.txt经原导入器/原控制器/新按钮，2426个TCP控制点（1781个正向命中）、20ms最大时间步22191个连续采样，Release/Debug一致；原控制点、时间和主场景关节保持，没求IK、没播放。首次夹具Z-期望100.000000的文本断言遇到网格float99.999999mm，改按0.001mm数值容差验证，未改测量算法。Debug几何专项暴露旧夹具多次setProjectDocument后复用已初始化场景的失效引用，测试改用新建场景复测；非生产路径改动。
- 右侧真实场景帧缓冲与截图已检查。测试应用补与主程序一致的AA_ShareOpenGLContexts，消除测试中新OpenGL窗口不共享资源导致的空白，不改产品渲染配置。TCP-only结果隐藏所选机器人/挂载工具，避免无关节姿态时展示错误构型；保留真实工件和测量几何。
- 当前C:/b/rs103_tests/Release/bin依赖被用户两个SprayAxisContinuityCheck进程占用，未终止它们、未替换其DLL。构建使用MSBuild PostBuildEventUseInBuild=false只跳过被锁依赖的部署，编译/链接照常；从已有运行依赖准备隔离目录C:/b/rs103_spray_direct_release与debug用于所有运行验证。一次我方Debug构建因过程中测试CMake注册变化触发再生锁等待，结束我方再生子进程后在源码固定条件下重建成功；没有修改用户计算进程。
- 变更17个相关源码/配置文件（含Qt端口添加的默认兼容方法、测试注册、两语言字典），无第三方依赖、SDK包或项目schema改动；无控制器写入。UTF-8/CRLF与根仓/工作台子仓diff检查通过。备份、输入与输出哈希、日志和实际图像位于外层output/spray_direct_20261125。

- 最终源码对应Release几何专项复测亦通过（Direct geometry failures: 0）；两配置实际输入、独立UI和几何专项、主程序构建/启动全部完成。输入场景与AX文件SHA再次核对一致。


## 2026-11-25 Azhaun / F-Aburnner 等喷距落点保持：完成

用户澄清允许TCP围绕原落点移动，但保留各点原喷距，要求偏移规律并接近原形状。最终外层output/spray_fixed_controls_20261125/pivot150_search，2400→2467点，全部2466条实际MoveL通过独立0.00025rad回放和完整连续区间证明；原198碰撞节点修复，原站位/时间保留。首落点/原喷距独立数值误差均<9.72e-8mm；原控制点平均2.936856mm、p95=17.128613mm、最大140.052551mm，含支撑最大150mm。少数转移区偏移仍大，相邻偏移差最大140.052551mm，未将整体贴合误称每点位置不动。形状叠加图和质量指标已保存。

11个相关源/CMake文件：新增领域SprayPoseConstraint三种模式（默认固定喷距落点旋转，严格TCP模式及显式旧兼容）、私有几何规则和回归；源姿态邻居复用、4轮偏移场平滑（2229次安全更新）、固定模式确定性细角度/多种子及明确预算耗尽；搜索步长恢复配置值，最终独立细步长及连续证明未减，复验分128段显示进度。GUI只映射模式/参数并经领域服务修改文档；未加依赖/顶层schema，无公共API重命名，新增模式选项。保留全部任务前未提交改动，未向用户原PID18508发送停止/关闭指令（最终扫描已不在进程列表，退出原因未核实）。原场景已有新初始关节/检测器，重新冻结当前输入/18资产SHA；仅在运行副本绝对化资源路径，原输入/场景未改。

Release/Debug最新主程序、检查器、GUI回归构建通过；36组任意轴/参考姿态/距离几何回归及Debug实际两点连续证明通过，两配置及部署主程序启动通过。精确导出回读、mask负例/编辑失效通过。真实GUI完整2467点，0/130707碰撞/0无效，MoveL/slerp显示/终点/20次preview clear/模式UI断言通过。GUI帧性能：未达标：p95帧450ms，最大心跳间隔1122ms；仅帧耗时断言失败，GUI回归整体exit1，功能和碰撞断言通过。首次GUI只选不含gun的首检测器导致20ms定时器反复打开条件窗口，正确覆盖门禁未放松；仅停止任务辅助进程49448（非用户程序），修正回归选择完整启用条件后重跑；第二次在调查等待原因时提前停止辅助进程45920；未曝光假设未获证实，最终initially exposed=1且全点完成，移除未执行的恢复分支，保留曝光断言/不抢焦点设置。两次均不记完整成功，生产播放和性能门槛未改。

新版主程序复制到原build/Release/bin路径，原占用exe安全保留为RobotQtViewerrx64.before_surface_pivot_20261125.exe；未覆盖运行DLL/停止用户程序，部署路径smoke0。最终计算约83.78分钟，另有细搜索对照/并发构建验证，非性能基准；两版全部证明通过，选择最新版，未用旧可变喷距结果冒充。结论仅当前启用静态检测配置和无限挡板；落点/喷距逐输出节点严格，MoveL中间喷点不承诺同参考完全一致；净空0/关节位置限位关闭/无动力学重定时，当前6转动轴范围。

源差异/输入资产输出SHA与verification_final.json、使用说明.md为证据索引；C++ UTF8无BOM/CRLF及三仓diff --check通过，未提交。

## 2026-11-25 绘图查看窗口喷枪恢复（完成）

- 根因：独立TCP测量中，为避免展示无关节解的机器人构型，适配器把其挂载喷枪也隐藏了。修复保留完整测量TCP（包括绕Z滚转），小窗保留喷枪，并以TCP到工具安装的标定变换驱动独立视觉预览；不更改主场景机器人、安装标定或碰撞几何。
- 测量快照/端口/绘图选点携带完整TCP；视觉覆盖归ProjectScene及AttachmentVisualSystem，Qt仅传递选中结果；只在无关节姿态的小窗启用，有关节结果继续原正常挂载显示。预计11源码文件/相关文档，新增默认兼容参数，无新依赖/schema。备份外层output/spray_inspection_gun_20261125/before。验证真实F-Aburnner、AX测量的喷枪可见性/TCP与visual偏移/滚转/重新刷新保持、主场景不动，两配置构建/专项与启动。

- 结果：Release/Debug主程序及两个回归程序构建通过；两配置独立UI/工具视觉数学、实际F-Aburnner+AX验证通过，2426离散/22191连续测量结果保留。实际喷枪在小窗可见，离散选点TCP全矩阵误差<1e-8；连续选点按界面6位时间的舍入容差2e-6矩阵比较通过，主场景关节未变；单位夹具验证安装/视觉偏移与绕TCP Z滚转，不移动其他机器人附件。Release完整喷涂回归Spray smoke failures:0，Debug几何专项Direct geometry failures:0；未重跑无关Debug播放性能全回归。
- 实际小窗截图/帧缓冲已目视检查，喷枪模型恢复。Release和部署路径自动启动退出0。原用户程序PID52424保持运行；先备份原EXE，将运行中的旧EXE在同目录改名后写入新EXE，未关闭用户窗口/未丢弃未保存工程；新原路径EXE与验证版哈希一致，旧窗口需用户自行保存重启。源码11文件UTF-8/CRLF，根仓及MotionPlanning工作台子仓diff检查通过；无新依赖/schema，主场景安装及碰撞状态不变。最终证据外层output/spray_inspection_gun_20261125。

- Debug主程序最终启动退出0，两配置构建/专项/实际模型验证与启动均完成。

## 2026-11-25 同步 ZS_Create 的两个工作台

- 本地 main 从 05cfa1c 开始，工作树干净。上游主仓为 55c6aa8，曲面算法和工作台分别为 86c3f07 与 c6b8202。
- 曲面姿态策略由 SlicingTrajPlan 持有，工作台配置并发布现有共享轨迹。机器人运行复用本地项目状态、播放与通信接口，逐项核对上游新增入口。
- 使用 C:/b/rs103 和 C:/b/rs103_tests 中的 VS2019 配置，编译受影响目标并检查轨迹导出及播放回归。

- 机器人运行接入本地导入器、轨迹库、定时播放、参考轨迹、TCP 跟踪与 TXT、FANUC LS、ABB MOD 导出。导入的 free.oringe 候选归档保留几何，已有求解结果不沿用。摆放搜索验证六轴逆解和选定检测器，候选预览支持取消、恢复和应用。优化入口复用本地 GA、APF、CDF 管线。
- Panda 加转台示例沿用上游初始关节，联合逆解复用本地 NVRTC 运行时，保留 CPU 回退与 CPU 姿态核验。圆柱栅格可配置，预览随转台更新。Release 在本机完成 845 个源位姿至 1247 个八轴样本的整圈求解，并在缺少 NVRTC 时通过 CPU 回退复测。该整圈测试使用运动学场景。
- 曲面工作台增加三种法向策略、逐段及整道方向、垂直下边界方向和符号选择。保留原叶片分区与等截面扫描。工作台自适应双栏，UV 默认开启。切到机器人运行会将当前曲面工件摆放到用户坐标系并选中转换后的轨迹，返回曲面工作台恢复原模型姿态。
- Release 主程序启动退出 0，16 项综合回归通过，包含普通及高 DPI 的 Robot Run 联合轨迹装载、叶片分区、等截面扫描、过渡点、姿态导出和候选归档导入。主仓和 SMRobotMotionPlanning 子仓都在 main，本次变更留在本地工作树。
- Debug 主程序构建及启动通过，专项 4/4 通过。关闭 UV 的曲面工作台独立 Release 构建通过。主仓及规划子仓 git diff --check 通过。


## 2026-11-25 固定 -100mm 偏移轮廓连续避障（进行中）

main，保留已有根仓/规划/工作台改动。用户蓝点来自固定Z负向100mm偏移，而旧落点约束为Z正向真实首交点，末端转移点自由平移导致蓝点最大偏离约350mm。新增显式固定偏移轮廓模式，所有点含转移均保持原偏移锚点，新增站位线性插值锚点；规划层约束实际MoveL中间偏移误差并继续独立细回放和保守连续碰撞证明。Qt仅映射signed offset/tolerance。预计9个相关源码，无依赖/顶层schema改动，旧模式语义保留。备份外层output/spray_offset_contour_20261125/before。验证：任意轴正负距离几何、连续误差界正反例、Azhaun/F-Aburnner真实求解和独立投影叠图、Release/Debug构建/专项，原输入和旧结果不覆盖。


## 2026-11-25 固定 -100mm 偏移轮廓连续避障：完成

用户确认蓝点来自固定偏移-100mm，参考第二图是另一轨迹。旧模式保Z正向真实首交点，未约束Z负100mm蓝点，导致蓝点最大偏离约350mm。新增显式FixedOffsetContour，全部原点含转移保留原固定偏移锚点，新增站位沿原蓝色折线线性插值；在实际MoveL线性位置/最短弧姿态上使用二阶导数上界限制连续蓝线偏差，碰撞仍保留全部5个启用检测器/虚拟挡板。Qt新增signed offset和连续轮廓容差，默认选择新模式；旧三模式保留。10个相关源码、无新依赖/接口重命名/顶层schema更改，保留所有原有未提交修改。

真实F-Aburnner+Azhaun：2400→2592点，2591条MoveL全部通过独立0.00025rad细回放与保守连续区间证明。一次1284区间因距离证书不确定返回修复，调整原控制点后两相邻区间重验通过，未放松门禁；全量3036.37秒。独立蓝线复算节点最大1.046e-7mm、连续偏差上界0.999460mm（阈值1mm），TCP平均4.297mm/p95 27.029mm/最大72.292mm；对比图末端散点消除。固定100mm蓝点不等于精确STL首交点：原真实负向喷距94.5–105.6mm，不宣称两种锚点同时严格保持。

Release/Debug构建、启动、36组任意轴/正负轮廓及连续界几何、实际两点连续证明通过；Release页面实际计算/播放通过。Debug页面计算/MoveL/全点/零碰撞断言通过，帧性能p95 158ms、心跳1741ms未达门槛（GUI整体exit1）；未重跑2592点完整GUI性能。全量导出精确回读/损坏mask拒绝/编辑证书失效通过。10源码UTF8/CRLF，三仓diff检查通过。原输入/场景/18资产SHA一致。用户原路径进程48612保留，未覆盖其DLL或关闭窗口；新版程序C:/b/rs103_tests/Release/bin/RobotQtViewerrx64.exe。构建一次因本轮计算占用检查器EXE产生LNK1104，结束后已补建通过；全量exe与最新服务仅差拒绝非有限offset的入口守卫，实际-0.1不受影响。

产物/备份/日志/图/差异/manifest均在外层output/spray_offset_contour_20261125，最终工程及TCP/关节文件在contour150，verification_final.json与使用说明.md为证据索引。未提交。


## 2026-11-26 晋华燃烧器变速优化厚度法（进行中）

main，保留根仓/规划/工作台已有未提交修改。用户指定A_processed(1).stl及Azhaun-houduryh.txt，仅允许速度300～700mm/s，无目标厚度。原轨迹2592点417.5秒，原速度含超界段；必须固定全部位置/姿态/喷涂开关，只变时标。算法归SprayTrajectoryOptimization私有领域实现，复用现有CPU PaperGaussian热历史/遮挡核，缓存几何影响、非线性时间优化及独立密集复核；Qt工作台增独立模式和速度/喷轴选项，沿用异步/取消/输入变更失效/结果图与文件输出。现超迈算法仅适用专用XYZR，不复用其几何改动和坐标硬编码。无新第三方依赖，预计16个源码/构建文件，备份外层output/jinhua_speed_20261126/before。验证几何逐点不变、全部速度在界内、热历史预测一致/梯度正反例、固定同样表面采样的面积加权CV与平均厚度前后对比、独立加密空间/轨迹积分复核、Release/Debug构建及真实UI运行。若均匀性没有改善不能标记成功。


## 2026-11-26 晋华燃烧器变速优化厚度法：完成

用户指定桌面A_processed(1).stl、Azhaun-houduryh.txt，速度300～700mm/s，无目标厚度，仅允许调速。新增轨迹优化工作台第三模式“晋华燃烧器变速优化厚度法”；领域核位于SprayTrajectoryOptimization/algorithms/jinhua_speed，不含Qt。复用既有CPU Gaussian/距离角度效率/遮挡率，将几何率抽成现有预测与稀疏缓存共同函数；热历史时间递推解析伴随梯度，log速度投影线搜索+相邻速度比/变化正则。完整STL面积分层采样，原均值为目标，含零厚度样本不改ROI，双指标改善才接受。Qt仅文件适配/参数快照/异步取消/状态及图，保留超迈两对象隔离，无新增第三方依赖/顶层项目schema/公共API重命名。13个C++/CMake源文件（含5个新增）+行为契约及文档，保留原所有未提交变更。

真实243430三角面、2592个TCP点：12000训练点，36000独立面积验证点、1mm空间/0.01s时间步。完整区域CV7.536079%→3.238458%，相对降57.0273%；均值5.431651→5.422943μm（−0.1603%）；原均值±10%面积87.3194→97.3861%；总时长417.503471→421.068946s。全部16矩阵分量逐点完全相等，2591段速度在300～700mm/s、相邻比≤1.5，源无喷涂字段按全开保持。局部峰值6.827428→8.596761μm，最大相对原均值误差54.12→58.27%，不宣称每处厚度都改善或所有点±10%。仅模型有限采样预测，无实测/动力学或该变换坐标轨迹的新增碰撞认证。

Release/Debug主程序和工作台构建、启动、CTest通过；解析热历史梯度有限差分、速度界/相邻比、源姿态保持和导出读回通过。CPU与现OpenGL GPU有/无历史、有/无遮挡四组核对最大4.14252e-6mm（0.00414252μm）、相对3.88649e-5，通过GPU float/CPU double的0.01μm及0.01%门槛。首次GPU夹具缺少强制三角拓扑与单位未从GPU米换毫米，修正夹具后对齐，未改变生产厚度模型来匹配。首次直接offscreen启动缺平台插件路径造成Qt退出，使用Windows平台及CTest既定插件路径通过。初构建目标因候选测试关闭不存在，build-tree打开Test_IncludeCandidate后可构建；另有测试依赖在构建中变更、下一次重生成后include正常。

完整生产UI实际计算/取消/修改参数失效通过，生成TXT与独立高密运行SHA完全相同；对比按钮服务重新预测并保留训练诊断字段通过。UI一次57.87s，另一次并行构建运行274.27s，非固定性能承诺。图中第二子图QPainter brush残留造成背景错误填色已修复并重新预测导图、目视检查。最终13源UTF8无BOM/CRLF，根仓diff检查通过，原输入SHA不变。原程序PID4048保持，未停止/替换其DLL；新版C:/b/rs103_tests/Release/bin/RobotQtViewerrx64.exe。

证据/源码备份/增量diff/运行记录在外层output/jinhua_speed_20261126，交付final/Azhaun-houduryh-speed-optimized.txt、速度表、36000点厚度CSV、程序对比图和独立统计图，verification_final.json与使用说明.md为索引。未提交。

## 2026-11-27 涂层分析 CV 口径纠正（进行中）

main，保留既有未提交变更。用户要求以涂层分析页面的 CV<5% 验收。实测旧交付在页面730224顶点CV9.1781007%；旧优化器面积采样并强制送粉+X，而页面为-Z/+Y、5ms。修复归晋华领域采样及工作台请求/验收服务：复用AssetManager/PaintingAnalysisMeshAdapter原网格、顶点等权训练；共享参数不覆盖轴；完整GPU预测及原calculateThicknessUniformityStatistics验收，未达阈值不发布成功。UI明确阈值。无新依赖/公共API重命名；约8相关源/测试文件。验证真实输入重现旧页面数值、Release/Debug构建与专项、300–700及位置姿态不变、实际页面复核。备份外层output/jinhua_coating_cv_20261127/before。

## 2026-11-27 涂层分析 CV 口径纠正：代码/复核完成，5%目标未达到

旧输出按原GPU后端及原calculateThicknessUniformityStatistics复现730224顶点CV9.178100728%，与用户截图一致；旧4.299%面积采样/+X送粉结果不作为验收，旧结果说明已加更正。8个相关源文件：原分析顶点及法向等权训练、共享轴/时间不覆盖、直接CV伴随及投影L-BFGS、UI可设严格CV阈值、完整730224顶点GPU原函数验收、缓存高斯常数；无新依赖/公开API改名，全部原位姿/喷涂状态保持。主验收为当前截图的完整模型空间筛选、5ms重采样、-Z/+Y。

实际A_processed(1).stl + A7.65-houduryh.txt，原CV15.8409079%→候选9.0347234%，仍未达到5%，accepted=false；不能记为达标。2058点全部16矩阵值逐点完全一致，仅时间改变；速度300～699.827786mm/s，平均厚度4.280184→4.690760um，时长322.758→359.022s。72000等权训练、180迭代预算结束（不是停滞条件触发），1024原生中间诊断，最终GPU完整730224顶点；CSV独立复算及SHA均通过。最终生产服务运行约712.33s。原50段>700，最高1690.18，限制速度会增加局部沉积；尚未找到仅300～700变速的CV<5解，不作不可达证明。

Release/Debug主程序/专项构建及两配置CTest、CPU/GPU对照通过；异步UI/GPU/比较按钮/编辑失效用独立小平面夹具通过，不冒充实际模型达标。Release启动通过；额外Debug默认场景启动探针在内存压力下主动停止，不计启动通过。几组停滞/内存竞争的诊断运行已停止并留记录。8源码UTF8/CRLF，源差异及任务前备份在外层output/jinhua_coating_cv_20261127；完整字段、验证、颜色图和明确未达标候选见结果说明.md。

新版程序C:/b/rs103_tests/Release/bin/RobotQtViewerrx64.exe。用户原PID44568及原build/Release/bin未替换；核对发现9个无关模块DLL与验证目录不同，保留原运行环境，提供独立完整构建路径。原输入/用户未提交修改保留。下一步若继续，仍需按页面全顶点CV<5验收，不能回到面积口径或切换送粉方向冒充达标。

## 2026-11-27 +X送粉、厚度峰谷差2um（进行中）

用户明确改用+X送粉，原先保持+Y的限制已由用户新指令替代；继续原A_processed(1).stl和A7.65-houduryh.txt，仅改300～700mm/s速度。按完整涂层分析顶点最大厚度-最小厚度<=2um验收，同时保留CV<5门槛。领域增加平滑极值目标/解析伴随、原网格关键极值点、合法时标热启动；Qt服务用完整GPU反例反馈迭代，并复用同一请求原始GPU基线；无新依赖/公开API改名，约3相关源文件，原UI共享+X设置沿用。备份外层output/jinhua_X_spread2_20261127/before。验证新梯度有限差分、原CV回归、GPU全730224顶点真实输入、导出位姿/速度不变。最终未通过峰谷差门槛不可发布达标。

## 2026-11-27 +X送粉、全模型厚度峰谷差2um：完成

用户明确要求+X送粉，本轮改为-Z/+X、5ms时间重采样、完整模型空间筛选。仍只允许300～700mm/s速度变化；全部2058个矩阵逐值完全保持。新增平滑极值损失/精确热历史伴随/合法时标热启动、原网格关键点、完整GPU极值反馈；关键点权重0只约束极值，不改变CV人口权重。Qt页面新增独立±X/±Y送粉及最大厚度峰谷差（默认2um，0回原CV），共享轴仍不覆盖。完整GPU原页面统计函数同时验收峰谷差<=2um和CV<5。7相关源文件，无新依赖/格式/公共API重命名，保留既有改动，备份外层output/jinhua_X_spread2_20261127/before。

真实A_processed(1).stl/A7.65-houduryh.txt：全730224原顶点，原2.1961781～7.4057542um、峰谷差5.2095761um、CV13.6171182%；第二轮输出3.2613091～5.2280682um，峰谷差1.9667591um，CV4.3226247%，两门槛均达标。第一轮训练1.81um但GPU2.70013um被拒，补充极值后第二轮通过。16000分层点+第二轮2957关键点，每轮200迭代，热启动自相同几何旧+X时标，原始基准仍指定原TXT。原GPU基线在轮间复用，候选均新预测；总计算183.14s。本次设备NVIDIA RTX5050，未改动系统GPU设置。

速度314.5701～700mm/s，原/新时长322.758123/323.017249s，位姿/点数/喷涂状态不变。原文件无喷阀字段按全开启。导出回读CSV独立统计与SHA通过；最终编译程序独立重新计算同一导出TXT、完整GPU730224点，再次得到完全相同的峰谷差/CV且accepted=true，含零厚度点、自动完整范围，无ROI/范围裁剪。模型颜色图已目视核对，着色同位置平均仅显示、数值原未平均。

Release/Debug主程序/专项构建与CTest通过；极值/热历史梯度有限差分、关键点统计权重、共享轴不覆盖、独立+X及2um请求转发、正反门禁（CV通过但峰谷差超限拒绝）、UI异步GPU/比较及编辑失效通过。7源码UTF8/CRLF与git diff --check通过；无新增DLL依赖，原用户程序未替换。新版C:/b/rs103_tests/Release/bin/RobotQtViewerrx64.exe。交付delivery/A7.65-houduryh-X-speed-spread-under2um.txt；verification.json、independent_compare_verification.json、结果说明.md与颜色图为证据索引。仅本次项目模型预测；未另做动力学或实喷验证。

## 2026-11-27 固定偏移轮廓速度优化（进行中）

用户要求搜索与验证逻辑及结果不变，A7.65更新版目标600秒内；保持-100mm/1mm、所有原始及转移锚点、0.001rad搜索/0.00025rad独立回放与保守连续证明。领域归ProjectMotionPlanning，保留全仓已有变更。初步热点为重复检测器及不使用的距离、场景同步、网格区间遍历；先分项计时，采用精确缓存与任务调度优化，GPU须保证原CPU双精度结果/门禁一致，否则保留原路径。完成以实际全量时间、2058点全部位姿/关节/时间/站位/喷涂标志逐值对比、独立完整认证、Release/Debug构建及回归为准。不放宽容差、不复用上次输出代替计算、不使用不安全快速数学。预算8个领域源码以内，必要时最小诊断工具；不新增第三方依赖。备份与证据外层output/spray_contour_speed_20261127。


## 2026-11-27 固定偏移轮廓等价速度优化：完成

用户要求任何搜索/数值/验证逻辑与结果不变，A7.65更新版目标10分钟。5个领域源码/测试：BaffleRimIndex新增原谓词的边BVH检索，VirtualBaffleEnvironment保留原裁剪/边界/闭体包含，SprayMoveLBounds复用工作空间，SprayAxisContinuity精确二分采样缓存与完全相同冻结网格检测器证明共享；原GPU采样路径保持。无新依赖/公共API/项目格式变更，保留所有原有未提交变更。

1848点F-Aburnner/-100mm/1mm，同旧搜索0.001rad/细回放0.00025rad及所有5检测器、喷枪和挡板：完整算法2817.5780701→312.758558s，约9.0088倍，进程含导入导出316.7577482s，满足600s。完全重现区间1450碰撞反馈及修复，2058点/2057段认证。两TXT SHA及所有字节相同；完整原报告除seconds相同，工程递归解析嵌入JSON后只差seconds。独立几何/导出回读/证书失效通过。不是复用上次答案，也未放宽搜索/精度/门禁。

Release/Debug主程序、检查器与相关目标构建；各3项CTest、48000组原/索引凹轮廓/孔/微扰/退化比较、512完整网格/包含比较通过；两配置主程序加载真实结果工程正常退出。Release真实模型导数/分离界通过。5源码UTF8/CRLF；未改原场景/轨迹/18资产，原build/bin未替换。新版C:/b/rs103_tests/Release/bin/RobotQtViewerrx64.exe。实测针对本机Release/本例，Debug及其他轨迹不作600s保证。任务增量、原运行时/源码、日志、完整结果和对照见外层output/spray_contour_speed_20261127；优化说明.md与verification_final.json为索引。未提交。


## 2026-11-27 连续避障GUI源逆解精度冲突：修复完成

用户报告203816-954的Source Cartesian controls and solved joints disagree，0.1966s在源数据门禁退出。根因为普通GUI IK容差1e-6、连续源一致性1e-8，已有缓存跳过1e-10源IK；原性能验证仅覆盖Cartesian-only。A7.65原1848点普通IK复现754点超过门槛（max位置9.84828e-7m），错误相同。领域入口仅对普通精度范围的缓存重走原严格源IK；精确缓存保留，真实不匹配仍拒绝并提供点号/位置/角度误差。无接收容差或碰撞/轮廓算法改变。3相关源码/回归文件，保留全部既有修改，无新依赖/API/schema变化。

带缓存全1848点332.565s（进程335.982s）完成2058点/2057段认证，两TXT逐字节及SHA与此前相同；报告仅多precision_refined与754计数及时间。Release/Debug构建和输入准备专项通过（Release前两原点、Debug相邻两点，单线程），实际Qt按钮普通残差夹具的源缓存重建/提交/源轨迹保留/MoveL播放零碰撞通过。较慢Debug多线程试跑主动停止，不记通过。3源UTF8/CRLF，原输入/场景/18资产哈希未变。用户原程序PID50776保留，不覆盖运行中的原build/bin；修复版C:/b/rs103_tests/Release/bin/RobotQtViewerrx64.exe。证据外层output/spray_contour_ui_source_fix_20261127，修复说明.md/verification_final.json索引，未提交。

## 2026-11-30 变换事务与连续喷涂图交互（进行中）

变换基于对话框打开时原计划，确定应用并保持窗口、完成提交、取消/关闭恢复原计划含逆解及元数据；临时应用通过DocumentController PreviewOnly事务通知视图，最终UserEdit，避免取消后dirty及轨迹损失。外部文档更改需保护。连续曲线以固定绘图区映射视窗，支持缩放/平移/重置，原始不可变采样共享；输入1-based连续采样序号提取独立子窗口，保持原时间/源轨迹点映射，不改变原图数据。预计6个工作台源/GUI回归，保留已有修改，无新依赖/schema。验证实际窗口多次Apply非累加、Cancel完整恢复、完成提交，以及缩放轴、节点选择、子图范围/原图不变，Release/Debug构建与测试。证据外层output/motion_transform_plot_20261130。


## 2026-11-30 变换事务与连续喷涂图交互：完成

6个源码/回归文件原位修改，保留全仓既有变更。变换窗口确定立即应用且保持，所有参数相对打开前轨迹、不累加；完成应用最新参数并UserEdit提交，取消/Esc/X恢复完整计划（含逆解、工艺和优化元数据）及原dirty。外部工程事件关闭窗口，只有仍与本次预览完全相同的计划才恢复，保留其他修改。界面回归纠正了初版假设：领域Preview事务不替换文档，最终使用已有DocumentController.restoreProjectSnapshot从当前工程构造临时快照（仅upsert选中计划、保留dirty）与取消恢复；没有修改底层预览语义或直接改session文档。

连续曲线新增按钮/滚轮缩放、横纵/单轴、右/中键平移、双击/Home重置；刻度独立绘制且右端留白，连续有效值自动纵轴适配。二分查可见区并保留两侧邻居，保持原数据/连接/无效点断线、不降采样。采样节点起止（1-based闭区间）打开独立非模态子图，原图数据/视窗不变，子图保留原时间、源轨迹映射与场景工厂，单节点居中原时间。

最终Release/Debug主程序及TrajectoryTransferSmoke均构建成功；各3项CTest(data/workbenches/spray-direct)通过，GUI专项包括20001样本、缩放/平移后正确选点、子图范围/映射/原图不变、单点/反向范围、变换多次非累加、取消完整序列化恢复、局部旋转、完成dirty、外部编辑保护。两配置主程序启动正常退出，截图已目视核对坐标轴及局部曲线。6源UTF8/CRLF和任务增量检查通过。无新依赖/工程格式/核心SDK变更；工作台变换输入API增加应用回调，绘图构造增加默认节点偏移参数，调用方已迁移/兼容。

新版C:/b/rs103_tests/Release/bin/RobotQtViewerrx64.exe。原build/Release/bin与原运行PID15604保持。证据外层output/motion_transform_plot_20261130：使用说明.md、verification_final.json、task_changes.diff、source_manifest.json、before/after、最终两配置构建/CTest/启动日志和截图。图片密集数据为专项测试夹具，不作用户轨迹实测。未提交。


## 2026-11-30 递进变换与子图挂载同步（进行中）

用户修订：每次确定后输入清零，下一次在上次已应用位置继续；取消仍恢复窗口打开前完整计划。工作台controller基线改为lastApplied，widget仅成功后清空数值。子图分离根因：MoveL连续中间TCP未带关节角，整组all_of将主/子图统一降为TCP预览；原adapter仅设置RobotDesc.visible=false，但ProjectScene聚焦可见性又显示机器人，形成旧整机+新枪的错误视图。修复归场景展示层：逐采样优先校验关节/FK、无关节时对单点调用已有实际模型IK；失败则明确工具预览且场景隐藏该机器人的旧模型，切回有效关节恢复。固定工厂robotId快照，防旧图随controller缓存变化绑定错误机器人。预计6源码，无新依赖/schema，保留既有变更。验证两次清零递进/旋转/失败/取消/完成，真实6轴装配夹具主子图前向一致与不可达回退/切换、Release/Debug构建及原回归。证据外层output/motion_transform_inspection_fix_20261130。


## 2026-11-30 递进变换与子图挂载同步：完成

用户新语义替代上轮“参数相对窗口打开前轨迹”：成功确定后全部6个世界变换数值及局部旋转角清零，下一次基于lastApplied继续；零输入不修改计划，失败保留输入，完成保留最新结果，取消/Esc/X仍恢复窗口打开前完整计划及原dirty。窗口提示已同步。

子图分离根因是Cartesian/MoveL点无关节，旧all_of整组降级后仅搬动工具；RobotDesc.visible=false又被场景普通聚焦可见性覆盖。现在逐点验证实际含工具FK，保留已记录关节；缺失/不一致时调用已有领域实际模型单点IK（六转动轴、真实物理限位、128次/种子，私有FK快照），校验成功后更新整机及挂载链。失败明确工具预览，并由ProjectScene的transient inspection状态隐藏错误旧机器人根节点；选回有效关节恢复整机，清理独立TCP工具覆盖。RobotViewport按关节应用成功与否选择工具预览。工厂捕获robotId值，避免旧图跟随清空/更新后的controller测量身份。仅查看姿态，不修改分析曲线或主场景/工程；未改持久robot.visible通用语义。

6源码：MotionPlanningEditorWidget.cpp、MotionPlanningModuleController.cpp、RobotQtViewerViewportServicesAdapter.cpp、ProjectScene.cpp、RobotViewport.cpp和TrajectoryTransferSmokeTest/main.cpp；无新依赖/公开API/schema。Release/Debug主程序及专项构建成功，各3项data/workbenches/spray-direct回归与两配置启动检查通过。GUI验证多次平移/旋转清零递进和取消完整恢复、真实六轴URDF带挂载/TCP平移旋转的“末端链接×标定=绘制TCP”、关节样本/连续无关节样本/错误关节/不可达及恢复、主子图隔离、主场景关节不变，以及上轮20001点缩放/子图回归。截图目视核对；专用夹具非F-Aburnner全轨迹实测。6源UTF8/CRLF、任务增量diff和SHA验证通过；原宏/代码页和OMPL PDB警告仍在。

新版C:/b/rs103_tests/Release/bin/RobotQtViewerrx64.exe。原build/Release/bin用户运行PID58516保留，未替换原运行目录。证据外层output/motion_transform_inspection_fix_20261130：使用说明.md、verification_final.json、source_manifest.json、task_changes.diff、before/after及两配置构建/回归/启动日志、主子图截图。未提交。


## 2026-11-30 喷涂检查小窗中文提示乱码：完成

用户截图小窗第三行乱码。根因是上轮adapter新增原始UTF8中文QStringLiteral，生产RobotQtViewer未启用/utf-8，按CP936读取；专项回归启用/utf-8所以先前截图与测试未覆盖生产编码差异。仅将两条状态提示转为Unicode转义，保持文字与样式及机器人/挂载逻辑。一个源文件两行，无新依赖/API。Release/Debug主程序构建成功，两成品二进制均验证包含正确中文UTF16；Release专项GUI回归Failures:0、启动退出0、截图目视中文正确。6轴测试夹具截图，不冒充用户原场景。源UTF8/CRLF及diff检查通过。新版C:/b/rs103_tests/Release/bin/RobotQtViewerrx64.exe，用户原build/Release/bin运行PID4328保持。证据外层output/spray_inspection_text_fix_20261130/verification.json、两配置构建日志、GUI日志/截图、任务差异。


## 2026-11-30 远端独有功能及GUI并入（进行中）

用户明确要求把已比较的远端独有功能/GUI全部接入，保留本地功能、不冲突并验证，不是整体替换。固定远端659d65e及两个已下载子模块提交；本地cfa527c含上轮字体未提交修复。用户范围授权多模块、大于50文件和必要依赖适配；仍保留现有接口和行为，禁止为编译静默关闭真实GPU/CNT/碰撞功能。基线备份外层output/remote_feature_integration_20261130/before及baseline.json。

分层实现：共享喷涂数据附加CNT元数据/显式运动模式；移入道间距、喷幅重划分、逐道变速及对应涂层GUI；ROBOGUIDE独立采集/CSV/PDF和现有数字孪生并存；模型耦合/原生碰撞后端与本地固定轮廓分开选择；轨迹记录、USER绑定、程序演示/导出、联合逆解与新碰撞工作台按已有文档事件及生命周期接入。所有远端行为在被选择的新功能中保持，旧的默认时序/算法和验收保持。发现远端依赖未随仓库交付的IKGeo适配层，需先查找真实依赖，不能删除相关求解或伪造通过。

验证：先领域及模块构建、远端原有单测/本地回归，再主程序Release/Debug及GUI任务生命周期/中文/新旧切换、旧功能数据和真实输入对照。每项记录“导入/接线/编译/回归/GUI/实景”状态，未测不宣称等价。计划不改预编译Core/Platform、原用户运行目录和原数据。


## 2026-11-30 远端功能整合：服务分层与回归进展（进行中）

Release已构建并运行，新旧工作台17次切换、详情与涂层树隔离、原喷涂主/子图、FANUC、主题/高DPI及新程序面板回归通过。原固定轮廓、MoveL、GA/APF/CDF关键源码SHA与任务起点一致。原生GA选择使用连续base2 Halton引发停滞（2400至24000次误差不降），仅新增后端的标量随机选择改为确定性独立扰动，几何Halton覆盖及验收约束保留；原GA测试阈值未放宽。旧远端mock补当前ik_valid字段，挡板fixture按最近闭边界定位；取消过时的净空分带假设，保留恶化回滚与全域重试断言。

架构检查发现远端QtCore服务放在数值领域，已把8组源/头及两个诊断源迁至SMRobotApps/RobotProgramServices，独立NativeRobotProgramServices静态目标导出于既有Common工作台包；通信桥6源与CMake迁SMRobotApps/RoboguideCapture。未放宽架构检查，实际再次通过。IPC新增分发复用原服务/锁/会话，show/hide均走View通知；原生会话标识沿用传输会话，避免新旧握手冲突。原生Qt控件objectName和工作台ID隔离，新图标绑定已有资源。

通信桥TCP/UDP/CSV/时钟自测通过；本轮真实工作站发现为空，不能声称在线动态采集实测。继续完整Release重建、旧/新领域及GUI回归、实际程序模式/显隐/工作台交接与Debug验证。源码未提交，用户输入与原运行目录保留。


### 整合后实际ROBOGUIDE联调进展（仍在验收）

原用户站未改，复制到C:/b/rg1130_integration（Classic有95字节路径上限），仅启动虚拟控制器并只读采集，没有运行机器人程序。真实发现8.3进程名FRVIRT~1.EXE导致远端漏站，现读取并展开进程完整路径，自动发现已实测成功。默认SDK同步通道依赖远端未随源码提供的QuickPlacement配置，本机未安装；GUI新增并默认选择原有原生controller-rpc读取，保留SDK/R891可选通道，未伪造SDK依赖。实际连续185帧关节/TCP/FAST_CLOCK读取及CSV/PDF导出成功；静止采样也算有效，motion_observed单独报告。新采集只匹配会话开始后更新的PGTrace，防备份载入后计数重复误关联历史任务，并加UTC起点；自测覆盖旧日志隔离。编译负载下后续3秒仅8帧，数据均有限且时间递增，但临时最小20帧检查未通过，最终需空闲时重跑，不能冒称固定125Hz。

应用服务依赖已显式补SprayTrajectoryCore，数值域Qt依赖移除后原规划库已完整编译。当前Release全目标重建在编译原生测试和GUI；Debug此前仅因同时配置锁失败，须在Release完成后顺序执行。新增可选RWS_PROFILE_COMMUNICATION_LIVE GUI实测模式，在独立主程序内选择当前站、读5秒并停止、核对CSV/PDF可导出并复制真实帧记录。状态与待做见外层output/remote_feature_integration_20261130/resume_state.json。未完成最终验收，不宣称全部通过。


## 远端独有功能及GUI整合：完成验收

固定远端659d65e，126项生产/支撑条目与129项数值源映射已更新，7项远端未构建历史UI/脚手架明确排除。NativePlanning与本地原规划并存，Qt服务归RobotProgramServices，通信归RoboguideCapture，架构检查通过。原5项固定轮廓/MoveL/GA关键源码SHA不变。

最终Release全目标与Debug主程序/专项构建成功。Release领域68项+GUI53项=121项通过（分两批），Debug代表性9项通过。实际主程序三插值准备、完整播放/暂停/重启、显隐不影响播放与末端轨迹、非零USER重复交接、删除失效和新旧IPC会话通过。显隐缺陷修复归RobotViewport文档到视图同步；曲面诊断保持本地原默认参数。F-Aburnner原场景加载及17次工作台切换通过，场景SHA不变。

Classic真实静止241帧关节/TCP/FAST_CLOCK与GUI采集/CSV/PDF通过，未运行机器人程序。原站FRW SHA不变，测试副本进程已关闭。默认controller-rpc已实测；QuickPlacement SDK专用通道仍需厂商SDK，不声称运动中125Hz或实机/实喷认证。新显式耦合模型使用原生入口。

程序C:/b/rs103_tests/Release/bin/RobotQtViewerrx64.exe；原运行目录未覆盖。证据外层output/remote_feature_integration_20261130/verification_final.json、功能接入状态.md、source_manifest_final.json与最终构建/CTest/主窗口JSON。源码未提交，无新SDK发行包。
