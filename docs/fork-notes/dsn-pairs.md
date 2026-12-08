# DSN 里的差分对定义

分支 `dsn-pairs`（从 `free-router` 拉出）。让差分对的规则跟着设计文件走：不传路由设置，只靠 DSN 就能对某一对打开拉近和绕线等长。

## 格式

写在 `(network …)` 里，和 `net`、`class` 同级：

```
(pair <名> (nets <P> <N>) (gap <v>) (max_skew <v>))
```

| 项 | 意思 | 必须 |
|---|---|---|
| 名 | 对名，作为注册时的 base name；同名的旧对被替换 | 是 |
| `nets` | 正、负两条网络名，可加引号 | 是，必须正好两个 |
| `gap` | P、N 走线边到边的间距 | 否 |
| `max_skew` | 允许的长度差 | 否 |

- 单位：和文件的 `(resolution …)` 一样，即 DSN 单位（立创 EDA 导出的是 mil），读入后换算成板单位。
- 不认识的子段（例如以后加的选项）跳过。
- 网络不存在、只有一个网络、两个网络相同：警告并跳过这一对，不报错。

代码：`io/specctra/parser/DiffPairScope.java`（读和注册），`Network.readScope()` 里读到 `pair` 时调用，在 `insertClassPairs` 之后注册到 `BoardRules.differentialPairs`。

## 注册和优先级

- 声明的对先注册。之后名字识别（`DifferentialPairDetector`）跳过已经在对里的网络，所以同一对以声明为准（声明名 `USB` 或别的名字都一样）。
- `PairRules`（`autoroute/pipeline/PairRules.java`）按对决定后处理：
  - 拉近：`autorouter.pair_couple_pull=true` 时所有对都拉；否则只拉有 `gap` 的对。
  - 绕线：`autorouter.pair_skew_target_mm` 设了就对所有对用这个目标；否则有 `max_skew` 的对绕到它以内。
- 名字识别出的对没有 `gap`、`max_skew`，所以 DSN 不声明、设置全关时什么都不做，和原版逐字节相同。
- 拉近的目标间距目前仍按间距规则算（`PairCoupler`），没用声明的 `gap`；`gap` 只决定这一对开不开拉近。拉近改成用声明值留给拉近的工作包。

## 写出（MCP 的 `dsn_prep.py`）

floorplan `diff_pairs` 里每对写一条，紧挨着 `class_class` 之后、`(network …)` 结束之前：

```
(pair USB (nets "USB_DP" "USB_DM") (gap 6.3) (max_skew 39.37))
```

- `gap` 取 `gap_mil`，`max_skew` 取 `max_skew_mm` 换成 mil（÷0.0254，两位小数），有才写。
- 名字取条目的 `name`，没有就用 `P__N`；非字母数字的字符换成 `_`，重名加序号。
- 只写两条网络都在 DSN 里的对。
- 没有 `diff_pairs` 时输出逐字节不变（rc4、h723、case3 核对过）。

free-router 的 `rules gen --apply` 只给高速对写 `max_skew_mm`（取分析的高速预算 `diff_skew_mm`，默认 1 mm），全速 USB 和慢速总线不写，这样它们不会被绕线。受控阻抗的对写 `gap_mil`，所以会被拉近。

## 兼容性和等价性

- 原版 Freerouting 2.6.0（原生 exe）在 `Network.readScope()` 里把不认识的段整段跳过，不报警告。实测：同一份 DSN 带和不带 6 条 `(pair …)`，rc4 / h723 种子 1–4 的 SES 逐字节相同（下表 B0 和 B0c）。
- 本分支 jar，不带 `(pair …)`、开关全关：rc4 / h723 种子 0、1 的 SES 和原生 v2.6.0 逐字节相同（`.tools/eq.sh`）。

## 结果（2026-12-08）

free-router bench，rc4 / h723，种子 1–4，30 轮，方向代价 1.25。格内是 4 个种子的均值。评测用的 floorplan 是 fixture 的副本，只改了 `diff_pairs`。

### A：只靠 DSN，复现原型

floorplan `diff_pairs` 写 USB、PT_FCAND 两对，`gap_mil` 6.3（等于默认间距，所以 dsn_prep 不写 `class_class`）、`max_skew_mm` 0.5，不写线宽。DSN 和原型评测的只差两条 `(pair …)`。**不传** `autorouter.pairs`、`pair_couple_pull`、`pair_skew_target_mm`。

结果：8 个 SES 和原型「拉近 + 绕线 0.5 mm」（全局设置打开，`runs/fork-proto/p3-PM`）逐字节相同。只靠 DSN 就打开了这两对的拉近和绕线。

### B：rules gen 生成的规则

floorplan 里把 USB_DP/USB_DM、PT_FCAND_H/L 标成 `speed: hs`，跑 `rules gen --apply`，只取它生成的 `diff_pairs`（net_rules 不动）：

- USB：受控 90 Ω，线宽 11 mil、`gap_mil` 6.3、`max_skew_mm` 1.0 → 拉近 + 绕线。
- PT_FCAND（CAN）：不做阻抗控制，只有 `max_skew_mm` 1.0 → 只绕线。
- 其他对（CAN0–2、USB_DP_CON）不是高速，没有 `max_skew_mm`、`gap_mil` → 不处理。

| 板 | 运行 | 门槛 | 综合分 | 布线分 | USB 耦合 | USB 长度差 mm | PT_FCAND 长度差 mm | 信号过孔 | 总线长 mm |
|---|---|---|---|---|---|---|---|---|---|
| RC4 | B0 原生 v2.6.0 | 4/4 | 359.5 | 275.3 | 8% | 14.00 | 0.84 | 99.2 | 2646 |
| RC4 | B1 本分支 | 4/4 | 302.3 | 276.1 | 6% | 1.86 | 0.84 | 99.2 | 2659 |
| H723 | B0 原生 v2.6.0 | 4/4 | 278.3 | 249.1 | 5% | 2.32 | 0.30 | 82.5 | 2306 |
| H723 | B1 本分支 | 4/4 | 271.1 | 249.1 | 5% | 0.13 | 0.17 | 82.5 | 2308 |

- 门槛 16/16 通过，信号过孔不变，布线分 RC4 +0.8、H723 不变；多出的线长就是绕线。
- RC4 的 USB 还剩 1.86 mm（目标 1 mm）：和原型一样，短的那条上能放凸起的直线段用完了。
- RC4 的 PT_FCAND 0.84 mm 已在 1 mm 以内，不绕。
- 耦合没有提高：线宽 11 mil 后两条腿基本不并行，拉近找不到可拉的平行段。
- 综合分里差分对一项按 `speed: hs` 打分（长度差预算 1 mm、计耦合）。

### 和原型对比（同为种子 1–4）

| 板 | 运行 | 门槛 | 布线分 | USB 耦合 | USB 长度差 mm |
|---|---|---|---|---|---|
| RC4 | 原型 p3-PM（全局设置） | 4/4 | 269.1 | 30% | 1.71 |
| RC4 | A1（只靠 DSN） | 4/4 | 269.2 | 30% | 1.71 |
| H723 | 原型 p3-PM | 4/4 | 249.0 | 6% | 0.12 |
| H723 | A1 | 4/4 | 249.0 | 6% | 0.12 |

A1 的综合分（RC4 277.6、H723 259.6）比 p3-PM（293.3、278.4）低，只是打分不同：A 的 floorplan 列了这两对但没标 `speed`，USB 按全速打分（不计耦合，预算取 floorplan 的 0.5 mm）。布线一样。

## 遗留

- 拉近的目标间距还没用声明的 `gap`（见上）。
- 旧 floorplan 里 rules gen 以前给慢速对写过的 `max_skew_mm`（10 mm）还在，会让那些对被绕到 10 mm 以内；新的 rules gen 不再写，旧值要手工删。
- `(pair …)` 读坏的情况（`nets` 后缺右括号等）只警告，后面的 network 段可能错位；正常生成的文件不会出现。
