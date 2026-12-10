# free-router 分支：差分对成对布线和等长

分支 `free-router`，从 `v2.6.0` 拉出，推送在 <https://github.com/puppywang/freerouting>（公开 fork，不向上游提 PR，除非另行决定）。目的是让 Freerouting 按差分对布线（P、N 并排）并做等长绕线。free-router（`E:/HomeProject/free-router`）用它做评测和布线。

> 状态（2026-12-09）：拉近、绕线、DSN 差分对、原生 exe 交付已完成，见第 9 节。第 1–8 节是调研和原型的记录。

## 1. 现状

Freerouting 2.6 读得到差分对和长度数据，但自动布线完全不用：

| 数据 | 读取位置 | 存在哪里 | 谁在用 |
|---|---|---|---|
| 差分对 | 按网络名自动识别：`rules/DifferentialPairDetector.detectAndRegister()`（加载板子后调用） | `BoardRules.differentialPairs`（`DifferentialPair`：P、N、`coupledSpacing`、`maxSkew`） | 只有 GUI 的颜色和日志 |
| DSN 的 `diff_pair`、`diff_pair_skew` | `io/specctra/parser/Keyword.java` 里有关键字 | 不读，整段跳过 | 无 |
| `(circuit (length max min))` | `io/specctra/parser/Circuit.java`、`NetClass.java` | `NetClass` / `Net` 的最小、最大长度 | 只有 DRC 的长度违规统计（`drc/NetIncompletes.calcLengthViolation()`）和 GUI |
| 绕线参数 | `Circuit.java` 的 meander 描述、路由设置 `meander_*` | `NetMeanderConstraint`、`RouterSettings.meander*` | 无 |

自动识别只认常见后缀。RC4 / H723 上只认出 `USB_DP/USB_DM`，`PT_FCAND_H/L`、`USB_DP_CON/USB_DM_CON` 认不出。

## 2. 构建和等价性

### 构建

- 要 JDK 25（`build.gradle` 的 toolchain 是 25）。本机只有 JDK 17，所以把 Temurin 25.0.5.1 解压到 `.tools/jdk-25`（已在 `.gitignore`），不装到系统。
- Gradle 9.9.2 由 wrapper 下载。命令：

```sh
export JAVA_HOME=D:/HomeProject/freerouting-fork/.tools/jdk-25
./gradlew --no-daemon -Porg.gradle.java.installations.auto-download=false \
  -Porg.gradle.java.installations.paths=D:/HomeProject/freerouting-fork/.tools/jdk-25 cliJar
```

- 新加的 `cliJar` 任务输出 `build/libs/freerouting-cli.jar`。入口和类路径与原生 `freerouting-cli`（GraalVM native image，`graalvmNative` 配置）相同：`app.freerouting.cli.FreeroutingCli` + `cliRuntimeClasspath`。所以 `java -jar freerouting-cli.jar <同样的参数>` 可以直接替换原生程序。
- 自带的 `executableJar` 入口是带 GUI 的 `app.freerouting.Freerouting`，不用它。
- **原生 exe**：`scripts/build/free-router-native-windows.cmd`，要 Oracle GraalVM for JDK 25（`GRAALVM_HOME`，PGO 只有 Oracle 版有）和 Visual Studio C++ 生成工具。照上游发布流程：先编插桩版，在 `fixtures/Issue508-DAC2020_bm01.dsn` 上跑一次训练，再编 PGO 版。只需要输出的 `freerouting-cli.exe`。不做 PGO 时比上游发布版慢 1.6–2 倍；做了以后和上游差不多。
- 版本号保持 `2.6.0`，不要改（见第 10 节「共用配置文件」）。分支标记在 CLI 启动行：`Freerouting CLI v2.6.0 (build-date: …) free-router fork fr.1`。

### 等价性

free-router 的 bench，30 轮，不开优化器，方向代价 1.25，`automatic_neckdown=false`，rc4 / h723，种子 0 和 1：

| 板 | 种子 | SES | 综合分 |
|---|---|---|---|
| rc4 | 0 | 逐字节相同 | 349.6 |
| rc4 | 1 | 逐字节相同 | 355.2 |
| h723 | 0 | 逐字节相同 | 270.2 |
| h723 | 1 | 逐字节相同 | 283.0 |

- 原生程序是 GraalVM 25.0.4 编译的 v2.6.0；jar 用 Temurin 25.0.5.1 跑。布线算法是确定性的，所以结果相同。
- 加上第 4、6 节的原型代码、新开关都不打开时，四组 SES 仍然逐字节相同（最终 jar 又核对了一次）。
- 耗时：单独跑时 jar 和原生差不多（rc4 27.5 s 对 31.7 s，h723 29.2 s 对 30.5 s）；4 个同时跑时 jar 慢 25–30%（39–50 s 对 31–40 s），JIT 编译线程抢 CPU。
- free-router 里设 `FREEROUTING_CLI=<jar>`、`FREEROUTING_JAVA=<JDK 25 目录>` 即可（`free_router/bench.py` 的 `router_cmd()`）。

## 3. Freerouting 2.6 自动布线的流程

2.x 重构后类名变了，老文档里的名字对应关系：`MazeSearchAlgo` → `autoroute/maze/MazeSearchEngine`，`LocateFoundConnectionAlgo` → `autoroute/path/FoundConnectionLocator`（及 `…45Degree`、`…AnyAngle`），`InsertFoundConnectionAlgo` → `autoroute/path/FoundConnectionInserter`，`PullTightAlgo` → `board/optimize/TraceTightener`（及 `45`、`90`、`AnyAngle`）。

一次布线（CLI）：

1. `autoroute/pipeline/RoutingPipeline.run()`：出线短线（`ExitStubs`）→ `runRoutingStage()` → `runOptimizationStage()`（我们不开）→ 删悬空铜 → 结束。
2. `BatchAutorouter.runBatchLoop()` → `AutorouteBatchLoop`：一轮一轮跑，每轮 `AutoroutePassRunner`。
3. `AutoroutePassRunner`：取本轮要布的项（`getAutorouteItems`），排序（`reorderSingleThreadItems`，种子 `item_order_seed` 在这里打乱；`priorityItemsFirst`），逐个布。
4. `AutorouteConnectionRouter.route()`：给一个连接建 `AutorouteControl`（线宽、过孔代价、方向代价 `traceCosts`、能不能拆别的网络 `netsNotToRip`），起点集、终点集，然后 `AutorouteEngine.autorouteConnection()`。
5. `AutorouteEngine.autorouteConnection()`：
   - `MazeSearchEngine.findConnection()`：在自由空间房间（expansion room）之间按门（door）做 A* 搜索。代价在 `expandToDoorSection()` 里算：上一个门中点到这个门中点的加权距离 × 方向代价，加拐弯代价、拆线代价。排序值 = 代价 + `DestinationDistance.calculate()`（到终点的下界，含最少过孔代价）。换层在 `MazeExpansionEngine.expandToDrill()` / `expandToOtherLayers()`，加过孔代价。
   - `FoundConnectionLocator`：把搜到的门序列变成折线拐点（45 度板用 `FoundConnectionLocator45Degree`）。
   - `FoundConnectionInserter`：按拐点插入走线和过孔，需要时推挤别的线（`TraceShover`）。
6. 回到 `AutorouteConnectionRouter.route()`：`RoutingBoard.optChangedArea()` 对改动区域拉紧（`TraceTightener`）。
7. 一轮结束后，未布通的进入下一轮，可以拆别的线（`ripupCosts` 随轮数加大），`RipupMemory` 记住谁拆了谁。

和差分对有关的要点：

- 每条连接独立搜索。P、N 是两次搜索，中间隔着很多别的网络，所以 N 走到 P 旁边时，那里往往已被别的线占了。
- 搜索的颗粒是"房间和门"，不是几何。即使选对了房间，`FoundConnectionLocator` 也可能把线放在房间的另一侧。实测 RC4 上 N 和 P 同路但相距 30–40 mil，对间距 11.3 mil。
- 拉紧只缩短单条线，不会把 N 拉向 P。
- 优化器（`BatchOptimizer`）会拆线重布、拉紧，会破坏成对和绕线。

## 4. 方案

### (a) 第二条腿跟着第一条走（走廊代价）

做法：

- P 布完以后布 N，N 的搜索里，离开"P 旁边的走廊"的每一步加代价。位置：`MazeSearchEngine.expandToDoorSection()` 算 `expansionValue` 的地方。走廊 = 同层上离 P 中心线不超过 1.5 个对间距（线宽一半 × 2 + P/N 间距）的门。
- 只加不减，`DestinationDistance` 仍是下界，A* 仍成立。
- 换层：N 在 P 没有走线的层上走，自然算在走廊外，所以会跟 P 在差不多的位置换层。更精确的做法是在 `MazeExpansionEngine.expandToDrill()` 里对离 P 过孔远的过孔加代价。
- 光有代价不够，还要两件事：
  1. **排序**：`AutoroutePassRunner` 里把 N 挪到紧跟 P 后面，否则 P 旁边的空间已被别的网络占了。
  2. **几何收紧**：搜索只定拓扑，线在房间里的位置还要后处理。原型里是 `PairCoupler`：找 N 上和 P 平行、同层、重叠、但间距大于对间距的直线段，把重叠部分用两段 45 度折线平移到对间距，端点不动，用 `BasicBoard.checkPolylineTrace()` 查间距，通过才替换。
- N 搜索时把 P 放进 `netsNotToRip`，不许拆 P。

优点：改动小，都在现有代码的接缝上；关掉时和原版完全一样；对多层、过孔都适用；N 的终点、过孔仍由原搜索决定，不会布不通。

缺点：P 先布，P 走的路不考虑 N 的空间，可能把 N 逼到很远（P 贴着障碍走时，N 只能在另一侧）；走廊判断用门，粗；后处理只能平移平行段，斜段、拐角处的间距不管；P、N 在焊盘附近本来就分开，那一段不算耦合。

工作量：原型 1 天（已做）。产品级 1–2 周：过孔配对代价、P/N 谁先布（按焊盘位置选、或两种都试）、拐角处的对称、单元测试和更多板子的回归。

### (b) 一对当成一条宽线

做法：

- 布线前把 P、N 合成一个虚拟网络，线宽 2w + s，起点是两个 P/N 焊盘的中点区域，终点同理。用现有的搜索、插入、推挤布这条宽线。
- 布完把宽线的中心线向两边各偏 (w + s)/2，拆成 P、N 两条线；焊盘附近的"扇出"段单独布（从焊盘到宽线起点）；过孔放成并排一对。
- 拆分后的 P、N 用板子自己的插入和间距检查（`BasicBoard.insertTrace()`、`checkPolylineTrace()`），不合格的段退回单独布。

位置：`AutorouteConnectionRouter.route()` 之前插一个"差分对连接"分支；需要新的 `Item`（或者临时 net + 临时 clearance class）表示宽线；`FoundConnectionInserter` 之后拆分；过孔要新的"双过孔"padstack 或两次插入；`TraceTightener` 要把一对作为整体拉紧。

优点：真正的成对，间距处处相等，拐角对称；P、N 自然同层同过孔数。

缺点：改动大，碰到推挤、拆线、拉紧、房间计算的很多地方；焊盘两端的扇出、两条线交叉（P/N 在两端顺序相反）要专门处理；宽线比单线难布，拥挤板上更容易布不通；45 度拐角偏移后内外两条线长度不同，要再补长。

工作量：3–6 周，风险高。

### (c) 布完后绕线等长

做法：

- 全部布完、优化器之后（`RoutingPipeline.run()` 末尾），算每对 P、N 的走线长度，在短的那条上加蛇形（单边矩形凸起）。
- 选段：优先选不和对方并排的直线段（在并排段上绕会破坏耦合），再按长度从长到短。凸起的高度、宽度、间隔取路由设置的 `meander_min_amplitude_mm`、`meander_max_amplitude_mm`、`meander_spacing_mm`。
- 每个候选折线先 `checkPolylineTrace()`，过了才用 `PolylineTrace.change()` 替换。放不下就降低高度、换另一侧、换下一段。

优点：独立于布线，风险小；间距由板子自己检查，不会产生违规；对单根网络的长度约束（`circuit length`）也能用。

缺点：只能在有空地的直线段上绕；长度差很大时（RC4 USB 12–14 mm，来自布局）放不下；凸起是直角，没有圆角、没有斜 45；绕线位置不考虑"在长度差产生的地方补偿"。

工作量：原型半天（已做）。产品级 1 周：圆角或 45 度凸起、双边绕线、差分对整体绕线（两条一起绕）、按 `(circuit (length …))` 做单网络等长、绕线区域避开焊盘附近。

### 建议

先 (a) + (c)。(b) 等 (a) 证明耦合要求确实需要更高（例如高速 USB、以太网要求 90/100 Ω 全程），再考虑。

## 5. DSN 怎么带数据

dsn_prep.py 已经给每个网络写单独的类，并在 floorplan 的 `diff_pairs` 有 `gap_mil` 时写 `class_class` 间距。要加的：

1. **差分对**（分支专用关键字，放在 `(network …)` 里）：

   ```
   (pair USB (nets USB_DP USB_DM) (gap 6.3) (max_skew 0.1))
   ```

   原版 Freerouting 遇到不认识的作用域整段跳过（`Network.java` 的 `skipScope`），所以 dsn_prep 可以一直写，原版照常能读。分支读到后注册到 `BoardRules.differentialPairs`（`coupledSpacing`、`maxSkew` 已有字段）。
   已实现（`io/specctra/parser/DiffPairScope.java`），见 [fork-notes/dsn-pairs.md](fork-notes/dsn-pairs.md)。`--router.autorouter.pairs=P/N,P/N` 仍可用。

2. **长度**：用标准的 `(circuit (length max min))`，写在每个网络的类里，Freerouting 已经读进 `NetClass`。差分对的长度差写在上面的 `max_skew`，单位和 DSN 分辨率一致（mil）。

3. **间距**：继续用 `class_class`，P、N 之间的 `wire_wire` 间距就是对间距 s，走廊和收紧都按它算。

## 6. 新的路由设置（都默认关闭）

| 设置 | 意思 |
|---|---|
| `autorouter.pairs` | 额外的差分对，`P/N,P/N`。自动识别的也算 |
| `autorouter.pair_corridor_cost` | 走廊外每单位长度加的代价系数，0 或不设 = 关。同时打开"P、N 相邻排序"和"不拆对方" |
| `autorouter.pair_corridor_radius` | 走廊半宽，按对间距的倍数，默认 1.5 |
| `autorouter.pair_couple_pull` | 布完把平行段拉到对间距 |
| `autorouter.pair_skew_target_mm` | 布完绕线，直到长度差不超过这个值；0 或不设 = 关 |
| `autorouter.meander_plain_rectangles` | `false` = 带倒角的凸起放不下时不再用直角矩形兜底；不设 = 开 |
| `autorouter.pair_skew_source_window_mm` | 差分对的凸起只放在离差异来源这么近的地方，放不下就停；0 或不设 = 不限制 |

另外，DSN 里声明了 `gap` 的对自动拉近，声明了 `max_skew` 的对自动等长（`PairRules`），不需要上面的开关。

开了后处理时，日志最后多一行 `Pair post-processing completed: final score … (N unrouted and M violations)`，free-router 读最后一个计数，所以门槛检查的是后处理之后的板子。

## 7. 怎么测

- **等价性**（每次改动都要跑）：新开关全关，rc4 / h723，种子 0、1，SES 和原生 v2.6.0 逐字节相同（第 2 节的方法）。
- **评测**：free-router bench，`FREEROUTING_CLI` 指向 jar，4 个种子：

  ```sh
  export FREEROUTING_CLI=D:/HomeProject/freerouting-fork/.tools/jars/<jar>
  export FREEROUTING_JAVA=D:/HomeProject/freerouting-fork/.tools/jdk-25
  python -m free_router bench sweep --cases E:/HomeProject/free-router/bench/cases.local.json \
    --only rc4 h723 --grid autorouter.item_order_seed=1,2,3,4 \
    --set scoring.default_undesired_direction_trace_cost=1.25 \
    --set "autorouter.pairs=USB_DP/USB_DM,PT_FCAND_H/PT_FCAND_L" \
    --set autorouter.pair_corridor_cost=1 --set autorouter.pair_couple_pull=true --jobs 6
  ```

  `fixtures` 按 cases 文件所在目录解析（`bench/fixtures/<板>`），所以从别的工作树跑也能用。
- 看的指标：耦合比例、长度差、P/N 过孔数（`semantic.diffpair_analysis`）；门槛（0 未布通、0 新违规、无细线）；综合分和布线分（去掉差分对一项）。
- **单元测试**：已有 `PairCorridorTest`（线段距离、设置默认关闭）。`./gradlew test --tests 'app.freerouting.autoroute.*' --tests 'app.freerouting.settings.*'` 共 486 个测试全过。还要加：`PairCoupler.pulled()`、`PairLengthMatcher` 凸起几何的测试；用 `fixtures/` 里的小板子做一个"两焊盘一对"的布线测试，断言耦合比例和长度差。
- **格式**：`./gradlew spotlessJavaCheck` 通过（只格式化了改动的文件）。

## 8. 原型结果（2026-12-08）

### 做法

- free-router bench，rc4 / h723，种子 1–4，30 轮，方向代价 1.25，不开优化器，6 个布线同时跑。
- 差分对：`autorouter.pairs=USB_DP/USB_DM,PT_FCAND_H/PT_FCAND_L`（按高速对处理）。
- 基线用分支 jar、新设置全不开，SES 和原生 v2.6.0 相同，数字和 roadmap「先布关键网络」一节的基线一致。
- 「走廊」= `pair_corridor_cost`；「拉近」= `pair_couple_pull=true`；「绕线」= `pair_skew_target_mm=0.5`。
- 「走廊（豁免）」是加了焊盘附近免收代价之后的版本（第 4 节 (a)），之前的版本没有。
- 格内是 4 个种子的均值；P/N 过孔逐个种子列出。耗时受并行负载影响，只作参考。

### RC4

| 做法 | 门槛 | 综合分 | 布线分 | 差分对一项 | USB 耦合 | USB 长度差 mm | USB P/N 过孔 | PT_FCAND 长度差 mm | 信号过孔 | 总线长 mm | 耗时 s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 基线 | 4/4 | 346.0 | 268.1 | 77.8 | 23% | 12.79 | 2/2 2/2 2/2 2/2 | 1.49 | 93.5 | 2628 | 47 |
| 走廊 1 | 4/4 | 364.6 | 271.0 | 93.6 | 24% | 14.20 | 2/4 2/2 2/4 2/4 | 0.54 | 96.0 | 2626 | 56 |
| 走廊 3 | 4/4 | 383.3 | 276.8 | 106.5 | 34% | 12.98 | 4/2 2/6 2/4 4/0 | 6.21 | 101.8 | 2631 | 49 |
| 拉近 | 4/4 | 343.6 | 268.2 | 75.4 | 38% | 12.58 | 2/2 2/2 2/2 2/2 | 1.49 | 93.5 | 2629 | 55 |
| 走廊 1 + 拉近 | 4/4 | 358.9 | 271.1 | 87.8 | 64% | 13.84 | 2/4 2/2 2/4 2/4 | 0.54 | 96.0 | 2626 | 57 |
| 走廊 1（豁免）+ 拉近 | 4/4 | 360.7 | 276.2 | 84.5 | **84%** | 13.38 | 4/2 2/2 2/4 0/4 | 0.47 | 101.0 | 2631 | 65 |
| 走廊 1（豁免）+ 拉近 + 绕线 | 4/4 | 319.0 | 277.1 | 41.8 | 52% | 3.98 | 4/2 2/2 2/4 0/4 | 0.09 | 101.0 | 2641 | 62 |
| **拉近 + 绕线** | 4/4 | **293.3** | 269.1 | **24.1** | 30% | **1.71** | 2/2 2/2 2/2 2/2 | **0.00** | 93.5 | 2641 | 72 |

### H723

| 做法 | 门槛 | 综合分 | 布线分 | 差分对一项 | USB 耦合 | USB 长度差 mm | USB P/N 过孔 | PT_FCAND 长度差 mm | 信号过孔 | 总线长 mm | 耗时 s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 基线 | 4/4 | 287.1 | 248.9 | 38.2 | 6% | 2.72 | 2/0 2/2 2/0 4/2 | 0.45 | 83.2 | 2292 | 54 |
| 走廊 1 | 4/4 | 295.3 | 254.3 | 41.0 | 7% | 3.76 | 2/4 4/4 2/4 4/4 | 1.32 | 88.0 | 2299 | 65 |
| 走廊 3 | 4/4 | 282.3 | 254.9 | 27.4 | 17% | 1.82 | 4/4 2/4 2/4 4/4 | 0.17 | 88.5 | 2300 | 62 |
| 拉近 | 4/4 | 287.1 | 248.9 | 38.2 | 6% | 2.72 | 和基线相同 | 0.45 | 83.2 | 2292 | 64 |
| 走廊 1 + 拉近 | 4/4 | 295.5 | 254.3 | 41.2 | 13% | 3.91 | 2/4 4/4 2/4 4/4 | 1.32 | 88.0 | 2299 | 66 |
| 走廊 1（豁免）+ 拉近 | 4/4 | 292.0 | 251.3 | 40.7 | 8% | 3.36 | 2/4 2/4 4/4 2/4 | 1.60 | 85.0 | 2297 | 78 |
| 走廊 1（豁免）+ 拉近 + 绕线 | 4/4 | 280.2 | 251.8 | 28.4 | 8% | 0.17 | 2/4 2/4 4/4 2/4 | 0.09 | 85.0 | 2302 | 75 |
| **拉近 + 绕线** | 4/4 | **278.4** | 249.0 | 29.4 | 6% | **0.12** | 和基线相同 | 0.45 | 83.2 | 2294 | 84 |

### 绕线前后的长度差（拉近 + 绕线，USB，逐个种子）

绕线是布完之后做的，所以同一个种子的"拉近"就是绕线前。

| 板 | 种子 1 | 种子 2 | 种子 3 | 种子 4 |
|---|---|---|---|---|
| RC4 | 14.12 → 2.12 | 9.32 → 0.00 | 12.79 → 4.59 | 14.11 → 0.11 |
| H723 | 1.40 → 0.00 | 1.10 → 0.00 | 0.81 → 0.00 | 7.57 → 0.47 |

RC4 有两个种子剩 2–4.6 mm：短的那条（USB_DP）上能放下凸起的直线段用完了。

### 发现

- **绕线 (c) 有效，代价很小**：
  - USB 长度差 RC4 12.79 → 1.71 mm，H723 2.72 → 0.12 mm；PT_FCAND 都到 0。
  - 门槛 16/16 通过，没有新违规（布线器日志最后一行是后处理之后的计数），没有细线。
  - 布线分几乎不变（RC4 +1.0，H723 +0.1），只多了绕线本身的长度（RC4 约 13 mm）。
  - 综合分 RC4 346.0 → 293.3，H723 287.1 → 278.4，几乎全来自差分对一项（长度差超预算每 mm 5 分）。
  - 绕线放在离长度差来源很远的地方（RC4 的长度差来自 R13 的位置），对真正的高速信号不理想，只是把总长对齐了。
- **拉近有用但有限**：RC4 耦合 23% → 38%，其他指标不变；H723 不变，因为 Freerouting 原来就没让两条腿并排走（USB 在连接器端相距 70 mil，两条线从一开始就走不同的路）。
- **走廊 (a) 现在不划算**：
  - 能把两条腿带到同一条路上：RC4 耦合到 64–84%（配合拉近）。
  - 但第二条腿常常多 2 个过孔（P/N 过孔不对称，每个种子 −5 分），信号过孔多 2.5–8 个，布线分差 3–9 分。H723 上耦合基本不涨。
  - 原因：第一条腿布的时候不知道还有第二条，常贴着障碍走，旁边没有一个对间距的空地；第二条腿只能换层绕过去。代价系数加大（3）只会让绕得更远（RC4 一个种子 PT_FCAND 长度差 20 mm，后来加的焊盘豁免把它压下去了）。
  - 要真正成对，第一条腿必须给第二条留位置，也就是 (b) 的思路，或者至少把两条腿放在一次搜索里。
- **耗时**：后处理本身几毫秒；走廊让搜索变慢约 10–20%。

### 结论

- 能先用的是"拉近 + 绕线"：默认关，按需打开；关时和原版逐字节相同。
- 走廊先不推荐。下一步要么做 (b)，要么改成"两条腿同时搜索"（一个搜索状态里同时有 P、N 两个位置），工作量都在几周。

## 9. 产品化结果（2026-12-09）

第 4 节的 (c) 绕线、拉近、第 5 节的 DSN 差分对、交付都做完了。细节见 `docs/fork-notes/` 下的三份笔记：[dsn-pairs.md](fork-notes/dsn-pairs.md)、[pull.md](fork-notes/pull.md)、[meander.md](fork-notes/meander.md)。

### 做了什么

- **DSN 差分对**：`(network …)` 里的 `(pair <名字> (nets "P" "N") (gap g) (max_skew s))` 注册到 `BoardRules.differentialPairs`，声明值优先于名字识别。原版 v2.6.0 跳过这一段，SES 不变。
- **每对的目标**（`PairRules`）：有 `gap` 的对做拉近，有 `max_skew` 的对做等长。全局设置 `pair_couple_pull`、`pair_skew_target_mm` 仍然有效，对所有对生效。
- **拉近**（`PairCoupler`）：整段平移和 45° 折线，斜段、拐角、焊盘出线段都处理。对间距 = 半宽之和 + max(间距规则, gap)。**每次移动都不许增大长度差**（硬约束，容差 0.01 mm）。
- **绕线**（`PairLengthMatcher`）：
  - 凸起是四角 45° 倒角的矩形，一段放一串相同的凸起，补到 0.05 mm 为止。
  - 先找长度差的来源，离来源近的段先用；先用不和对方并排的段。
  - 都放不下时，最后才用不带倒角的矩形，日志里单独计数。
  - `(circuit (length max min))` 的单网络最小长度也补。
- **交付**：
  - `scripts/build/free-router-native-windows.cmd` 按上游发布流程编出 PGO 原生 exe。
  - MCP 用 `pcb-flow/install_router.mjs` 安装本地版本，`dsn_prep.py` 写 `(pair …)`。
  - free-router 的 `rules gen` 只给高速对写 `max_skew_mm`。
- **版本号不改**：程序版本仍是 2.6.0，分支标记 `free-router fork fr.1` 写在 CLI 启动行。版本号不同会让 Freerouting 重写共用的 `%APPDATA%\freerouting\freerouting.json` 并清空 router 段，见第 10 节。

### 结果

rc4 / h723，种子 1–4，门槛全部 4/4，信号过孔和总线长和不做后处理时相同。数字是 USB 长度差（mm），括号里是均值。

| 口径 | 板 | 原版 v2.6.0 | 原型 | 现在 |
|---|---|---|---|---|
| `rules gen` 规则（USB 11 mil、gap 6.3、max_skew 1 mm），只靠 DSN 声明 | RC4 | 13.5–14.5 | 0 / 0 / 6.08 / 1.35（1.86） | 0.23 / 1.19 / 1.54 / 0.23（**0.80**） |
|  | H723 | 0.5–3.0 | 0.13 | 0.13 |
| 默认线宽，全局开关（拉近 + 绕线 0.5 mm） | RC4 | 9.3–14.1 | 2.12 / 0 / 4.59 / 0.11（1.71） | 0.10 / 0 / 0 / 1.95（**0.51**） |
|  | H723 | 0.8–7.6 | 0 / 0 / 0 / 0.47（0.12） | 0 / 0 / 0 / 0（**0**） |

- USB 耦合比例：`rules gen` 口径 12–28%（原版约 8%）；默认线宽口径 11–53%。
- CAN（PT_FCAND）长度差：0–0.85 mm，都在目标以内。
- 等价性：所有开关关闭、DSN 不带 `(pair …)` 时，jar 和 PGO 原生 exe 的 SES 都和原生 v2.6.0 逐字节相同（rc4 / h723，种子 0、1）。
- 单元测试：autoroute、settings、io、rules 几组全过，新增约 40 个。

### 剩下的工作

| 项 | 估计 | 内容 |
|---|---|---|
| 编辑器 DRC 核对 | 半天 | 在立创 EDA 的副本上导入分支布线的结果，跑 DRC |
| ~~直角凸起的开关~~ | 已做 | `meander_plain_rectangles=false`；RC4 长度差均值 0.74 → 2.12 mm（[meander.md](fork-notes/meander.md)「收尾」） |
| ~~在差异处附近补偿~~ | 开关已做 | `pair_skew_source_window_mm`；RC4 在 5 mm 内只能补到 6.3–6.8 mm，要补够得在布局或布线时给短腿留出位置 |
| ~~拉近和绕线的配合~~ | 已做 | 先绕线再拉近试过，更差，没保留；矮凸起不够时改用全高，RC4 种子 3 从 1.54 降到 1.32 mm |
| 两条腿一起搜索 / 宽线 (b) | 2–6 周，结果不确定 | 真正的成对布线，等有高速板子再做 |

## 10. 还没解决的

- **共用配置文件**：每个 Freerouting 版本都读 `%APPDATA%\freerouting\freerouting.json`（优先级低于命令行）。版本号不同的程序启动时会重写它，router 段被清空（例如 `fanout.enabled=false` 丢失），之后本机所有 Freerouting 的结果都会变。2026-12-08 改版本号时发生过一次，已从记录恢复。现在 free-router 的 bench 和 MCP 都用自己的用户数据目录，并显式传 `fanout.enabled=false`、`max_threads=1`。
- 后处理只处理整数坐标、水平 / 竖直 / 45 度的直线段；任意角度的板子用不上。
- 用户固定（protect）的走线不改，所以 `--critical-first` 锁住的差分对不会被拉近和绕线。
- 开优化器时没测过：后处理在优化器之后，顺序上没问题，但优化器会把走廊的效果拆掉。
- 只在两块同家族、不拥挤的 4 层板上测过；没有真正的高速差分对。
- 评测不要和别的 sweep 并行：机器过载时会触发 300 s 超时，结果无效。
