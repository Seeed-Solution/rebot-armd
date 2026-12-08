# rebot-teleop / rebot-armd 1.6.7 发布说明

[English](release_notes_1.6.7.md)

面向 Seeed reCamera（SG2002）的 `rebot-armd`，随 `rebot-teleop` 软件包发布。继 1.6.6 之后。

2026-12-08 发布。标签 `v1.6.7` 位于添加本说明的 commit；发布二进制由 `7597280c` 构建（该说明 commit 只改动这两个文件）。

硬件结果只来自 SO-ARM101（Feetech）。B601-DM（Damiao）当时不可用，**未在本版本上测试**。除非某行注明“在 SO-ARM101 上实测”，其余结果为主机、mock 或仿真结果。

## 资产

| 文件 | 说明 |
|---|---|
| `rebot-teleop_1.6.7_riscv64.deb` | reCamera 软件包（`armd`、`rebot-vision`、视觉模型、RobStride 与 FashionStar 套件）。用 `opkg install` 或在 reCamera 控制台安装。 |
| `armd-1.6.7-riscv64-musl` | 单独的 `armd` 二进制。 |
| `rebot-vision-1.6.7-riscv64` | 单独的视觉二进制。 |
| `SHA256SUMS` | 以上文件的校验和。 |

SDK：`rebot-companion` `main` 的 `2eae981`，随 deb 安装在 `/usr/share/rebot-teleop/python`（见“SDK”）。

SHA256SUMS：

```
5241cb259decfb7153de32f8b6ab66a76f81576e12483fbe88274e17f89d517c  armd-1.6.7-riscv64-musl
f441b5e090dcd3f7a527f0eb1b84043e88b588c5d37d45de74b1712e9be37027  rebot-teleop_1.6.7_riscv64.deb
ef025654063292c0f6ef3f00ec700966fdfbc3ec6f190fccf5122f2cd5bed343  rebot-vision-1.6.7-riscv64
```

## 新增与修复

### SO-ARM101（Feetech）：SAFE-HOLD 与断扭矩修复

除非某行另有说明，以下改动只针对 Feetech 驱动。

- **SAFE-HOLD 保持舵机实时反馈。** 1.6.6 中，在调度式 release 之后进入的 SAFE-HOLD 不会占用总线调度槽，保持循环既不读反馈也不写保持指令；反馈冻结，操作员 release 一律返回 `stale_feedback`。现在保持循环每个 tick 占用调度槽（节拍为 奇、奇、偶；约每 60 ms 一次保持写入）。SAFE-HOLD 原因以故障码和固定的修复文字写入 observation。
- **在已验证的静止位姿由操作员 release，随后干净退出。** 在已验证静止位姿执行 `safe_hold_release` 会断扭矩，armd 退出且不锁存 E-stop，因此无需舵机断电即可重启服务。该退出路径为通用代码（非 Feetech 专用）。
- **静止位姿下 park 断扭矩被拒绝时返回类型化拒绝。** 静止位姿门限在任何总线写入之前拒绝 park 断扭矩（`TORQUE_OFF_WOULD_DROP`）时，armd 保持 armed，报告否决的轴和量，并重试。1.6.6 中这条路径会升级为 SAFE-HOLD 并使 executor 冻结。该路径为通用代码。
- **启动舵机巡检（survey）。** 巡检的接收有上限，取消同一次巡检内的重试，失败的一轮会重置连续计数。早于 `REPLY_LIFETIME` = 100 ms 的应答被拒绝，且该窗口内禁止复用相同的请求 key。100 ms 取自实测应答时间 13.6 ms（约 7 倍余量）。该假设与残余风险（整个 SoC 停顿超过 100 ms 之后可能出现过期位置样本）记录在 `docs/control_safety_contract.md`。
- **总线恢复后的 SAFE-HOLD release。** `startup_energized` 的 SAFE-HOLD 在所有轴证明为 OFF 且完成两轮完整反馈后，可由操作员 release，因此巡检丢应答后不再需要断电。
- **空闲时写线程停顿。** 空闲且未上扭矩时写线程停顿，armd 用有界只读探测重新证明断扭矩（仅 Feetech；探测等待按 2 ms 分片），不再进入带电 SAFE-HOLD。
- **新增诊断 `torque_unproven`**，用于启动巡检未完成的情况。

### 扭矩 shadow 与 enable 诊断

- 扭矩 shadow（仍不是权威路径）：一致性约定改为仅在本次尝试内有证明时才记为已发送，否则该区间标记为不可验证（PR4a）；延迟可恢复的 shadow 存储，stop 类仅捕获（PR4a-2 第 1、2 步）。
- `ENABLE_FAILED` 可观测性：observation 列出所有已锁存的故障（锁存在 `ENABLE_FAILED` 之下的 `WatchdogTimeout` 现在可见），确认保护性 Off 之后对齐 supervisor 的扭矩标志，enable 超时计数写入 details。
- 诊断：`rt-probe` 测量功能和接口只存在于 probe 构建，不在发布 deb 中。

### 外部工具 I/O（电吸盘）：源码已包含，运行时禁用

- 贡献者 PR #2 与 #3 的 off-RT 工具 I/O 核心和电吸盘套件已合入源码。
- 贡献者 PR #4（驾驶舱双区吸盘面板）、#5（序列 `ToolIo` 步骤）和 #6（吸盘 TCP 枢轴标定与测量能力）也已合入。工具 I/O 禁用时：驾驶舱面板显示 `disabled_in_release`；保存或运行包含 `ToolIo` 步骤的序列会在任何运动之前被拒绝（`UNSUPPORTED`）；不再声明吸盘标定与测量能力。
- **本版本中，已配置的工具适配器不会启动。** armd 正常启动并输出一次警告；工具 I/O 状态接口返回原因 `disabled_in_release`；工具命令以 `disabled_in_release` 被拒绝。工具 capability 与 observation 字段显示为不可用。
- 原因：代码审查在分发路径（权限在等待互斥锁之前检查）发现 6 个阻塞项和若干重要问题。完整启用依赖分发权限（dispatch authority）重新设计，计划在 1.6.8 完成。已做的修复保留在源码中（WS release 逃生口鉴权、按区域的释放状态、链路丢失时的保持状态、静止证据新鲜度、起始速度处理）。

### 其他改动

- reCamera 套件：以 managed station 方式连接 Wi-Fi 时关闭 `wlan0` 省电（power_save），并在关联后复查。
- 舵机辨识：采集完整性审计拒绝过时的接收数据；拟合使用提交前记录的指令时间。
- 工作空间：固定扫掠预算报告的上限与实际允许值一致。
- 仿真：扭矩在折叠位附近关闭时重新保持折叠位。
- 工具：`feetech-bench` 增加读长度与延迟、广播与目标扭矩探测、FIFO 与 EEPROM 时序、sync-read 分块记录子命令（台架工具，armd 运行时不使用）。
- 文档：抓取 `measurement_ref` 及其拒绝码；FashionStar 准入状态。

### 内部

- `model.rs` 拆分为多个模块（根文件 4556 行降到 166 行；仅移动代码）。
- 测试稳定性：servo-identification 每个准入用例使用新快照，启动测试使用 paced mock clock，用确定性的 flush 预算计数取代墙钟 p99 门限。
- 随附的 companion（SDK）改动，来自 `rebot-companion` `main` `2eae981`：RUNNER-LC（policy runner 租约处理）、S2R-4（sim-to-real 真机评测会话）、PORT-D（故障提示、抓取 phase B 字段、operator 鉴权时钟）。

## SDK

`rebot-companion` `main` 的 `2eae981`，随 deb 附带。包含 policy runner 自有会话、sim-to-real 真机评测框架与相机一致性检查，以及上述 PORT-D 改动。本地修改过 `examples/scenes/module_assembly/train_and_export.py` 的检出在 pull 时可能冲突。

## 已测试

### SO-ARM101，真机（最终构建 `1.6.7~dev6.7597280c`）

发布的 `armd` 二进制与 `1.6.7~dev6.7597280c` 中的逐字节相同（sha256 `5241cb25…`），只有包版本号不同。

- 4 轮冒烟（回零、关节运动、夹爪、运动中停止、收臂）：4/4；扭矩 shadow 28581 次比对，0 条无法解释；控制周期 release p99 12.4 ms，最大 17.2 ms，0 次超过 20 ms，0 次迟到。

### SO-ARM101，真机（构建 `1.6.7~dev5.8919ba89`，即合入贡献者 PR #4–#6 之前的同一套安全代码）

- 测试构建 `dev5` 即发布 commit `8919ba89`，与发布构建只有版本字符串不同。
- **冒烟：** 6/6 个循环（回 home、关节运动、夹爪、运动中 stop、park）完成，0 故障。从主机经隧道运行，`obs_hz` 为 2（经广域网使用 `obs_hz` 10 时 armd WebSocket 因 `WRITE_TIMEOUT` 关闭）。
- **控制 release 时序（SG2002，视觉开启）：** p99 12.5 ms，最大 16.5 ms，超过 20 ms 的 release 0 次，late 0 次。
- **扭矩 shadow：** 新增约 49,000 次比较，冒烟运行中新增分歧 0。整个会话中有 4 条未解释记录，来自一次失败的 enable 和一次故障清除（见已知问题）。
- **SAFE-HOLD 注入验收**（带 feature 门控的故障注入构建，不随版本发布）：在静止位姿注入后，armd 锁存 E-stop，`DRIVER_WRITE_FAILED` 可见，SAFE-HOLD 为 `teardown_while_energized`；反馈保持实时（延迟 5 至 12 ms）。第一次 `safe_hold_release` 被 409 `stale_feedback` 拒绝；重试返回 204 “released at verified rest”；armd 干净退出，无需第二次信号；重启后为 Idle、未上扭矩、无故障、`auto_qualified`。
- **重启循环：** 视觉运行时 5/5 次重启均为 Idle、未上扭矩、`auto_qualified`。
- 更早的构建（`dev2` 至 `dev4`）：`dev2` 冒烟 6/6；`dev3` 冒烟在第 5 个循环失败（静止门限之后 park 断扭矩被拒绝，进入 SAFE-HOLD，E-stop），由此做了 park 拒绝与 SAFE-HOLD 调度修复；`dev4` 冒烟 6 个循环中 5 个通过，1 次 home 请求被 `PLAN_STALE` 拒绝（下一个循环正常）。
- 证据：`hw-evidence/shadow-so-dev5-20261208/`。

### B601-DM，真机

- **未在本版本上测试。** 硬件不可用。SAFE-HOLD 调度、release、总线恢复和空闲停顿这几项改动只针对 Feetech。release 之后的干净退出与 park 拒绝路径为通用代码，尚未在 Damiao 驱动上运行。

### 主机与仿真

- 发布 commit `8919ba89` 的门禁：`cargo nextest` 运行 4172，通过 4172；alloc/lock 套件 278；WS replay 8；clippy、riscv64 与 wasm32 构建、源码限制（0 错误）、cockpit node 测试通过。易波动测试在负载下各运行 20 次：20/20 通过。
- Companion `2eae981`：1426 通过，40 跳过。

## 尚未在硬件上验证

- B601-DM 在本版本上的表现，包括通用的干净退出与 park 拒绝。
- 工具 I/O 在任何硬件上（本版本已禁用）。
- RobStride 与 FashionStar（沿用 1.6.6）。
- 沿用 1.6.6：`measurement_ref` 抓取、`Arm.grasp_search`、`rebot-servo-id` 在 B601-DM 上。

## 已知问题

- **高 CPU 负载下 SO-ARM101 enable 可能失败。** `FEETECH_GOAL_MISMATCH`（“Enable proof expired”）导致 `ENABLE_FAILED`，为不可恢复故障，需要在 cockpit 清除。2026-12-08 在设备上运行 Python 冒烟（负载 8.3）时出现，更早的构建上 2026-12-02 至 2026-12-06 也出现过。计划在 1.6.8 处理。
- **SAFE-HOLD release 偶发 `stale_feedback`。** 第一次 release 可能被 409 拒绝，重试成功（dev5 验收中出现 1 次）。计划在 1.6.8 处理。
- **启动应答丢失会进入 `startup_energized` SAFE-HOLD。** 视觉运行时，启动巡检丢应答可能锁存 SAFE-HOLD；恢复方式是总线恢复后的 release。重启时先启动 armd 再启动视觉，计划在 1.6.8 处理。
- **扭矩 shadow 模型缺口**：保护性 disable 与租约丢失意图（dev5 会话中 4 条未解释记录：失败的 enable 之后 3 条 `write_disable_protective`，故障清除之后 1 条 `stop_lease_loss`）。仅用于诊断，shadow 不驱动扭矩。
- 工具 I/O 已禁用（见上）。B601-DM 未测试。
- enable 漂移保护（enable 后 0.5 s 内、0.3 rad）在 SAFE-HOLD 读取运行后，可能在非静止位姿断扭矩。
- 安装腕部相机后，一次 SO-ARM101 运行中 park 之后 J4 超出静止门限（0.399 rad，静止位 0.1365，容差 0.15），之后另一次测得 0.164；profile 的静止位姿未修改。
- Feetech 间歇性应答丢失（一次冒烟中 26 次 `serial_timeout`），出现在底板和线缆改动之后；硬件检查待做。
- 测试时序：部分墙钟测试在主机高负载下间歇失败，单独运行通过（`rt_m_motion` watchdog、旧版锁时长上限）。

## 不在本版本

- 工具 I/O 的完整启用（分发权限重新设计）。
- 扭矩 reducer 作为权威路径。
- SAFE-HOLD 改动的 Damiao 对应实现与 DM 测试。
- Residual RL 与 delta-pose 策略，以及 sim-to-real 第 3 至 5 步。

## 升级说明

- 接口变化：SAFE-HOLD 的 observation 带故障码和修复文字；新增诊断 `torque_unproven`；`obs.faults` 列出所有已锁存故障；工具 I/O 状态返回 `disabled_in_release`。忽略未知字段的客户端不受影响。
- 行为变化：在已验证静止位姿执行 `safe_hold_release` 后 armd 会退出，需要重新启动服务（不会自动重启）。
- 软件包不会在 `/userdata` 下安装任何内容，那里的设置不会被替换。`/usr/share/rebot-teleop/profile` 下的 profile 文件在升级时会被替换。
