# 面向仓储场景的多机器人路径规划优化与仿真

在 libMultiRobotPlanning 上新增可独立开关的优化入口，保留原版 CBS 程序，以实验数据说明哪些场景受益、哪些场景会变慢。当前针对静态栅格地图、同步离散时间、四方向移动与等待、每次动作代价为 1 的 MAPF 问题。

## 快速使用

本机已准备依赖、Release 可执行文件和实验报告。GitHub 仓库不包含本机依赖和编译产物，新机器请先执行下方依赖安装及编译命令。双击项目根目录的 `打开演示.command`，或直接用浏览器打开 `outputs/index.html`；报告无需联网。

在项目根目录执行：

```bash
# 编译原版、优化版及 C++ 检查程序
bash optimization/run.sh build

# 独立正确性验证
bash optimization/run.sh test

# 完整实验：30 场景 × 四配置 × 三次重复；超时为每次 2 秒
bash optimization/run.sh benchmark --repeats 3 --timeout 2

# 从已有数据重新生成报告，不重跑实验
bash optimization/run.sh report
```

首次在新机器使用，需要 Python 3.9+、C++14 编译器、curl、ar。macOS 的编译器可通过 `xcode-select --install` 安装。依赖安装全部位于项目的 `.local/`，源码和下载缓存位于 `work/dependencies/`，均不应提交到 Git：

```bash
python3 optimization/bootstrap.py
bash optimization/run.sh all
```

依赖固定为 Boost 1.86.0、yaml-cpp 0.8.0、CMake 3.31.10、PyYAML 6.0.3。依赖安装脚本对 C++ 源码压缩包校验 SHA-256；下载中断可重新执行。已在本机 macOS Apple Silicon 验证构建和测试，其他系统需重新构建。`bootstrap.py` 的完整全新安装流程尚未在第二台机器验证。

GitHub 版本的 360 份逐次路径记录以 `outputs/raw_runs.zip` 保存。需要查看原始 YAML 时，可在项目根目录执行 `unzip outputs/raw_runs.zip -d outputs`；CSV 和动画报告无需解压即可使用。macOS 下载后如无法双击启动演示，可执行 `chmod +x 打开演示.command`，或直接打开 `outputs/index.html`。

## 四组配置

| 实验名 | A* 启发函数 | 冲突检测 |
|---|---|---|
| baseline | 曼哈顿距离 | 原版逐时间步、两两检查 |
| bfs_only | 反向 BFS 的静态最短距离 | 两两检查 |
| hash_only | 曼哈顿距离 | 位置与有向边哈希索引 |
| combined | 反向 BFS 的静态最短距离 | 位置与有向边哈希索引 |

四组均复用**未修改**的 `include/libMultiRobotPlanning/cbs.hpp` 和 `a_star.hpp`。`build/cbs` 对应保留的原版 `example/cbs.cpp`；`build/cbs_optimized` 是从该示例扩展的实验程序。四组实验共享输入检查、静态可达性检查、统计和预算保护，因此 baseline 是附带这些工程能力的原版算法基线，不等同于无任何保护的原版进程耗时。

单次运行示例：

```bash
build/cbs_optimized -i optimization/scenarios/warehouse_n8_s17.json \
  -o outputs/one_run.yaml --heuristic bfs --conflict hash --timeout 10

# 对同一输入关闭两项优化
build/cbs_optimized -i optimization/scenarios/warehouse_n8_s17.json \
  -o outputs/baseline.yaml --heuristic manhattan --conflict pairwise --timeout 10

# 原版示例；此程序没有新增的内部超时保护
build/cbs -i test/mapf_simple1.yaml -o outputs/upstream_example.yaml
```

## 改动和正确性依据

### 反向 BFS 启发函数

对每个不同的终点，在考虑静态障碍物的地图上反向 BFS，保存任意可达格子到该终点的最短距离。忽略其他机器人及时间约束，因此它不会高估受约束的实际代价，在当前无向、等代价模型中可采纳且一致。重复终点共享距离表。

地图格子数记为 V、不同终点数为 K，预处理时间与空间均为 O(KV)。在开放地图中曼哈顿距离已经准确，预处理可能是净开销；不能只统计搜索阶段来宣传整体加速。原示例中已有被 `#if 0` 关闭的距离预计算思路，本项目重新实现了等代价地图的 BFS 版本，并提供开关和实验，不声称这一启发函数是新算法。

### 保持选择顺序的哈希冲突检测

每个时间步建立位置占用表和有向边表，分别检查同点冲突与反向换位冲突。完整扫描在平均哈希复杂度下从 O(TN²) 降为 O(TN)，额外空间 O(N)。这适用于寻找一个冲突，不是在 O(TN) 内枚举所有冲突。

实现使用可复用的开放寻址哈希表，通过代数标记清空每个时间步的记录，避免反复分配和释放哈希节点。`hash_lookups` 统计逻辑查询/插入次数，不是底层探测槽位的次数。

为保持搜索行为，结果严格遵循：最早时间 → 顶点冲突优先 → 按 `(agent1, agent2)` 字典序选择。即使哈希扫描先发现另一对冲突，也会选择与原版一致的冲突。保持终点占位和 `--disappear-at-goal` 的原版语义。

### 工程能力

- 起终点与障碍物检查、静态连通性检查、重复起点检查；终点永久占位模式下检查重复终点。
- 内部总时间限制（默认 10 秒）、高层扩展上限（100000）、低层扩展上限（5000000）。低层每 256 次扩展检查时间，超时为协作式中止，并非硬实时保证；实验脚本另有进程超时兜底。
- 状态：`success`、`no_solution`、`timeout`、`node_limit`、`invalid_input`；实验兜底还可能出现 `external_timeout`。超时与预算耗尽不等于无解。
- 每次输出到达时间、总代价、最长完成时间、各阶段耗时、搜索扩展量、检测操作数及使用配置。输出失败会返回非零退出码。
- BFS 距离表限制为 25000000 个整数，地图限制 1000000 格。这不是完整内存上限；CBS 在困难问题上仍可能消耗大量内存。

## 验证和实验

`test_optimization.py` 包含：原版五个示例代价对照、两种终点语义、12 个固定种子小地图的联合状态 Dijkstra 最优代价对照、无解与非法输入、超时和节点预算、检查器反例。C++ 检查程序还包含 20000 组随机路径的冲突检测精确对照，以及明确的换位、冲突优先级、终点占位及绕墙距离测试。

成功结果必须经过独立 Python 检查器验证：起终点、每步动作、越界、障碍物、同点冲突、边交换冲突、时间戳及代价。实验还核对同一启发函数下两种检测方式产生相同路径和高层扩展数，成功求解的四种配置具有相同最优总代价。

若环境有 Node，测试还会用轻量 DOM/canvas 替身检查生成报告的初始化、播放/重置/进度条，以及 30 场景 × 四配置切换。该检查不等同于浏览器视觉测试；本次工具限制本地文件页面访问，尚未完成实际界面截图检查。

30 个自建案例来自：绕墙（3 个单机器人案例，单独观察启发函数）、开放地图、货架地图和带开口的狭窄通道；后三类均为 4/8/16 台机器人 × 三个种子。种子固定为 17、42、73。每次重复的四组运行顺序使用固定种子打乱，进程顺序执行。默认每组重复三次，合计 360 次求解。

记录 `steady_clock` 时间，总耗时包含输入解析、可达性检查、BFS 预处理与搜索，不含进程启动及写文件。失败原样保留在 CSV。报告只对基线与组合配置全部重复均成功的同一案例计算中位耗时加速比，避免把不同成功样本直接相除。检测微基准是互不冲突路径上的完整扫描，每种规模 11 次取中位数，不代表整个 CBS 的加速比。

主要文件：

- `outputs/index.html`：离线路径动画、场景与算法切换、耗时与搜索量对照。
- `outputs/实验结果.md`：实验结果及解释。
- `outputs/benchmark.csv`、`outputs/runs/`：逐次原始测量和完整路径。
- `outputs/environment.json`：平台、编译器、参数、二进制 SHA-256。
- `outputs/detector_micro.csv`：冲突检测独立微基准。

当前结果仅适用于本机和这些小型自建案例，尚未评估标准大规模 MAPF 基准、动态障碍、持续任务分配、转向约束或真实机器人执行。

## 项目来源与个人贡献表述

上游：[whoenig/libMultiRobotPlanning](https://github.com/whoenig/libMultiRobotPlanning)，基准提交 `4c75fa20c435c440d8b6bd6dc81668ddc7296ba0`，保留根目录 MIT LICENSE 及上游代码。

可以这样介绍：**基于开源 CBS/A* 路径规划库，完成障碍物距离启发与保持冲突选择顺序的哈希检测优化，构建四组消融实验、独立路径验证器和离线仿真报告，并分析不同场景中的性能收益与开销。**

算法核心 CBS/A*、原有示例、基准和原版可视化属于上游；新增优化入口、预算保护、实验与检查脚本、对比报告属于本项目扩展。不要把已有方法称为原创算法，性能数字以 `outputs/` 的实际测量为准。
