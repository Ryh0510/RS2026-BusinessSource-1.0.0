# 远端功能整合使用说明

整合基准：RWS-2026 / ZS_Create / 659d65ef9c5b14c1600d05eacfe358516a966ec7。采用逐项接入，保留本地原有工作台和规划入口。

## 功能入口

| 新增入口或扩展 | 用途 |
|---|---|
| Robot Program / CNT | 项目轨迹记录、Linear / CNTv1 / CNTv2、GPU准备、真实模型复核、首点关节入场、程序导出、摆放搜索 |
| 碰撞优化 | 原生单点与区间搜索、候选档案、检查点恢复、暂停/继续、完整路径及CNT复核 |
| 轨迹速度优化 | 逐道/多道表面通量与运动时标优化，保留轨迹几何，导出逐点速度 |
| 涂层分析 | TCP喷口偏移、CNT采样、喷幅网格细化、项目轨迹选择 |
| 曲面规划 | 有符号分层偏移、上下边界独立喷距/过渡设置、道间距建议、现有工件交接 |
| 公共结果面板中的ROBOGUIDE通信 | 独立采集桥、会话与CSV/PDF报告；原数字孪生采集与速度分析继续使用原入口 |
| 工程装配及场景树 | 多TCP、工件/USER绑定、工具来源转换与解绑、轨迹启用与显隐 |

本地原Robot Run、Motion Planning、固定偏移轮廓（含末端转移点）、离散/连续喷距角度图、实景子图、表面/偏移点、数字孪生速度、叶片分区、单侧扫描及超迈/晋华专用优化均保留。

## 新旧后端

新增数值后端使用rws_native_planning命名空间；本地原motion_planning实现不被替换。新程序执行与碰撞优化使用新增后端；原固定轮廓入口继续执行原算法。显式joint-coupling模型请使用新程序/原生规划入口；旧模型不自动增加或猜测耦合定义。

IPC继续使用原来的一个本机TCP服务与会话锁。请求中backend="native"显式选择新增规划，新增job_id以native:开头；后续查询按job_id自动分发。轨迹显隐通过View通知更新，删除/几何修改仍会使旧准备结果失效。

程序准备和碰撞检查必须实际通过。best_available、预算结束、CLI正常退出均不等于无碰撞认证；CNT近似模型不等于控制器实测认证。

## 代码所有权

- SMRobotMotionPlanning/NativePlanning：纯数值规划、模型耦合、GPU、碰撞与路径安全。
- SMRobotApps/RobotProgramServices：QtCore JSON/文件IO、程序准备、标定资源读取和任务服务；以NativeRobotProgramServices目标供各工作台复用，不依赖QtWidgets。
- SMRobotApps/RoboguideCapture：独立通信进程和CSV/PDF适配。
- SimWorkbench：界面、用户交互、任务生命周期与场景端口适配。

新增服务保留远端公开头的NativePlanning路径，以不同include根及独立目标传播，避免复制数值实现。运行时CUDA仍检查真实驱动/NVRTC及架构，不用空实现替代。标定资源部署至exe旁data/cnt并校验哈希。

## 验证记录

详细逐项状态、日志、截图、固定提交及文件对应关系在外层output/remote_feature_integration_20261130。该目录中的进行中日志不能当作最终全部通过，最终结果以verification_final.json和功能接入状态.md为准。


## 远端独有功能及GUI整合：完成验收

固定远端659d65e，126项生产/支撑条目与129项数值源映射已更新，7项远端未构建历史UI/脚手架明确排除。NativePlanning与本地原规划并存，Qt服务归RobotProgramServices，通信归RoboguideCapture，架构检查通过。原5项固定轮廓/MoveL/GA关键源码SHA不变。

最终Release全目标与Debug主程序/专项构建成功。Release领域68项+GUI53项=121项通过（分两批），Debug代表性9项通过。实际主程序三插值准备、完整播放/暂停/重启、显隐不影响播放与末端轨迹、非零USER重复交接、删除失效和新旧IPC会话通过。显隐缺陷修复归RobotViewport文档到视图同步；曲面诊断保持本地原默认参数。F-Aburnner原场景加载及17次工作台切换通过，场景SHA不变。

Classic真实静止241帧关节/TCP/FAST_CLOCK与GUI采集/CSV/PDF通过，未运行机器人程序。原站FRW SHA不变，测试副本进程已关闭。默认controller-rpc已实测；QuickPlacement SDK专用通道仍需厂商SDK，不声称运动中125Hz或实机/实喷认证。新显式耦合模型使用原生入口。

程序C:/b/rs103_tests/Release/bin/RobotQtViewerrx64.exe；原运行目录未覆盖。证据外层output/remote_feature_integration_20261130/verification_final.json、功能接入状态.md、source_manifest_final.json与最终构建/CTest/主窗口JSON。源码未提交，无新SDK发行包。
