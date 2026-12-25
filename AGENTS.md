# AGENTS.md — op13-cvchg

本仓库是 `op13-cvchg` 的**唯一代码真源**（不要再建立平行开发副本）。

## 1. Git 工作流与脱敏红线
- **严禁直接向 `main` 提交或自主执行 `git push`**：所有开发与试错必须在功能分支（`feat/<任务>`）或独立 `git worktree` 中完成并保持原子化提交（仅清理无意义的 WIP/fixup 提交）；确认全部验证通过后，由维护者审阅并通过 `git merge --ff-only`（或 rebase 后快进）保留清晰提交历史合入 `main`，发版时在对应 commit 上打版本 tag 触发 CI 发布。
- **纯构建产出不入库**：`产物/cvchg/bin/cvchg`、`产物/cvchg.ko`、`产物/cvchg/bin/cvchg.ko`、`产物/cvchg/bin/ko/*.ko` 与 `产物/*.zip` 均已加入 `.gitignore`，由 `src/build.sh` 或 GitHub Actions 从源码构建，严禁提交编译二进制入库。
- **本地私有数据边界**：实机 issue 日志、本地研究基线、隐私正则黑名单、`.local/build.env` 与打包产物 `产物/*.zip` 仅保存在 `.local/`、`issue/` 等 `.gitignore` 忽略目录中；严禁将本机用户名路径、设备序列号或个人隐私写入源码、脚本或公开文档。
- **Pre-commit 门禁**：仓库已挂载 `.git/hooks/pre-commit`，提交前自动校验 `noreply` 邮箱、禁止目录及暂存区敏感信息。

## 2. 目录与构建环境
- 核心源码：`src/cvchg.c`、`src/rust/`（零依赖 Rust 统一二进制，替代旧版 Shell+C 主控）、`src/build.sh`、`Cargo.toml`、`.cargo/config.toml`
- 历史归档：`src/legacy-shell/`（`v1.24.5` 旧版 Shell + `charger_wait.c` 控制器留档，不参与构建打包）
- 模块打包目录：`产物/cvchg/`（由 `bin/cvchg` 静态二进制、`bin/cvchg.ko`、薄包装 `.sh` 与 `webroot/` 组成）
- 本机外部内核树与含 `pyelftools` 的 Python 路径通过未入库的 `.local/build.env`（`KB`、`PYTHON_ELF`）自动加载，禁止在 `src/build.sh` 中硬编码本机绝对路径；Rust 交叉编译需安装 `rustup target add aarch64-unknown-linux-musl`（内置 `rust-lld` 静态链接，无需外置交叉 gcc）。
- 本地排障日志与基线文档：`/.local/issue/`、`/.local/报告/`（不入库）。

## 3. 常用验证与构建命令
- 仅编译/测试 Rust 静态主控（含架构门禁 + `cargo test` + `clippy -D warnings`）：`./src/build.sh --rust`
- 编译内核模块并校验 ELF/CRC：`./src/build.sh`
- 仅校验打包门禁与生成 zip：`./src/build.sh --pack-only`
- 构建并打包全量（Rust 静态二进制 + `cvchg.ko` + 全部门禁）：`./src/build.sh --all --pack`

## 4. 核心架构不变量与开发红线
以下约束由 `src/build.sh --rust` 机械门禁与代码审阅共同保障，后续修 Bug 或新增特性必须遵守：
- **纯决策引擎 vs 薄声明式 I/O 外壳**：`src/rust/control/{engine,pid,proto,arbiter,thermal}.rs` 严禁引入 `std::fs`/`std::thread`/`std::process`/`SysEnv`/`now_ms()`/`println!`/`vset`/`cv_set`；外部观测经 `TickObs` 注入，硬件状态经 `DesiredHw` 交由 `control/mod.rs` 的 `HwReconciler` 幂等对账，纯 I/O 日志节流与硬件自愈留在 `HwReconciler`；同拍读取同一 procfs/sysfs 节点须单次读取、同一快照解析。
- **互斥 ADT 状态归属**：顶层相位收敛于 `ChargePhase`；仅在 `Active` 期间存活的状态一律归属 `ActiveSession`（离 `Active` 或切协议自动析构，禁止放入 `SessionMemory` 再多点手工清零）；`SessionMemory` 仅存跨重接管记忆，且涉及多协议的锁存（如 `tr_latched_mask`）须按 `FastProto` 位隔离互不串扰。
- **协议策略收口与纯 Tracker 化**：协议差异统一收口在 `control/proto.rs` 的 `FastProto` 穷举 `match`；时间窗/防抖判定（如软退栈、峰值、验收、满充）收敛为小型纯状态结构体（接收 `&BatteryLog`/强类型样本 + 虚拟 `now_ms`），不在阻塞 I/O 循环中散落状态变量。
- **零参数膨胀与零兼容壳**：生产代码保持 `0` 处 `#[allow(clippy::too_many_arguments)]` 与 `0` 处 `#[allow(dead_code)]`；多参优先封装强类型结构体入参，禁止新增 `*_with_ctx`/`*_with_*` 双签名兼容壳或仅供单测的 `Controller` 后门。
- **闭环验证与提交隔离**：核心控制逻辑变更须配套补齐 `control/sim.rs` 闭环仿真或确定性虚拟时钟单测，并跑通 `./src/build.sh --rust`（含真实 CSV 离线回放与 `clippy -D warnings`）；架构重构、单点修 Bug 与发版准备保持原子独立提交。
