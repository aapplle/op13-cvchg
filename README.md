# 欧加系（一加 / OPPO / 真我）多协议恒压充电控制模块 `cvchg`

适用设备：搭载 `oplus_chg_v2` + `/proc/oplus-votable` 的欧加系高通（骁龙 8 Gen 3 至 8 Elite Extreme Gen 6）与联发科（天玑 9300–9600）机型（ColorOS / OxygenOS / realme UI，KernelSU / APatch / Magisk）。当前版本 **`v2.6.0-beta.1`（`versionCode=158`）**（最新正式版 `v2.5.0` / `versionCode=157`），采用运行时 DT + sysfs 全自动标定，配套云端 5 世代 KMI 自动编译内核模块。

模块不刷分区、不改 `dtbo`、不修改原厂 `oplus_chg_v2.ko` 镜像文件，支持**伪回锁**和**越狱模式临时 ROOT** 设备。模块由 **零外部依赖 Rust 静态主控 `bin/cvchg`** 和 **运行期可逆内核模块 `cvchg.ko`（`ko_abi=10`）** 组成，包含：

- **UFCS（`15`）、SVOOC（`14`，AP 机型 100 mA 步进去阶梯恒压 / 高通 ADSP 机型 `VOOC_CURR` 温控协同）与 PPS（`8`）** 连续恒流恒压加速；PD（`6`）与普通 5V DCP（`4`）默认交还原厂；
- **免刷 DTBO 运行期解锁 55W PPS**（`PPS_55W_UNLOCK`，针对硬件具备 5A+ 电荷泵但原厂锁 33W PPS 的机型，受温控与 3A 线缆保护约束）；
- **内置纯用户态关机截止电压解容（Mode A1）** 及可选「禁止 1% 超级省电」（不依赖 `.ko`、零写芯片，检测到独立 `uvctl`/`uv2800` 自动让渡）；
- **夜间定时控温窗口、4 协议握手详情（`ADV_SIG`）、总览电池指标展示与 `updateJson` 在线更新通道**。

停用、卸载、开启系统旁路充电（PLC）、低温（`<15.0°C`）或达到 `>= 49.5°C` 高温退回上限时释放全部强控并交还原厂（电芯过压 `FAILSAFE` 锁存除外）。

**Bug 反馈**：请在 WebUI「诊断」页**一键导出脱敏诊断包**，优先提交 **GitHub Issues** 并直接附上 **ZIP 诊断包**，写清机型、复现步骤与现象；次选原帖评论区留言或私信联系。

> 模块使用、完整 51 项有效配置说明与历史演进见：[产物/cvchg/README.md](产物/cvchg/README.md)

---

## 目录结构

```text
.
├── .github/workflows/build.yml        云端多 KMI 自动编译、打包、Release 与 Cloudflare Pages updateJson 部署
├── Cargo.toml                         零外部依赖纯 std Rust 工程清单（GPL-2.0-only）
├── .cargo/config.toml                 aarch64-unknown-linux-musl 内置 rust-lld 静态链接配置
├── abi/                               6.1 / 6.18 实机 11 符号 CRC 覆盖表（*.symvers）
├── docs/
│   └── multi-device-refactor-spec.md  v2.2 -> v2.3 多机型架构重构设计归档
├── release-notes/                     发版更新日志正文（release-notes/<TAG>.md，发版前校验必填）
├── tests/
│   └── fixtures/                      4 份脱敏合成回放 CSV（cat_{a,b,e,g}_*.csv，纳入常驻 CI 回放门禁）
├── tools/
│   └── gen_symvers.py                 从 Android GKI abi.stg 自动生成 Module.symvers
├── src/                               源码（构建唯一输入）
│   ├── cvchg.c                        内核辅助模块（full/ladder 0-2/warm/pdo/pps_55w_unlock + SVOOC AP/ADSP + 只读 T_FG，ko_abi=10）
│   ├── cvchg.symvers                  内核导出符号 CRC 表（modpost 强校验）
│   ├── rust/                          Rust 统一主控源码（纯 std 零外部 crate）
│   │   ├── main.rs / units.rs / device.rs / sys.rs / config.rs / power.rs / adv_info.rs / netlink.rs / bundle.rs / service.rs
│   │   ├── control/                   {contract,engine,arbiter,pacer,proto,thresholds,thermal,pid,io,mod,oem_plant,sim,replay}.rs
│   │   ├── uv_unlock/                 {mod,dt,policy}.rs（Mode A1 纯用户态关机电压解容）
│   │   ├── webui/                     {mod,status,csv,conf,ops}.rs（WebUI 后端 CLI 子模块）
│   │   └── tests/                     {mod,control,device,service,uv_unlock,webui}.rs（按领域拆分的测试套件）
│   ├── webui_tests/                   零依赖 node --test WebUI 纯函数与模块冒烟测试
│   ├── legacy-shell/                  v1.24.5 旧版 Shell + charger_wait.c 留档（不参与打包）
│   └── build.sh                       唯一编译、门禁校验、测试与打包入口
├── 产物/
│   └── cvchg/                         KernelSU / APatch / Magisk 模块根目录（编译二进制不入库）
│       ├── module.prop                模块元信息（v2.6.0-beta.1 / versionCode=158 / updateJson）
│       ├── META-INF/                  Magisk / Kitsune Mask 安装引导脚本
│       ├── customize.sh               安装权限设置；覆盖升级保留配置与日志；全新安装自动标定 cvchg.conf
│       ├── service.sh                 薄包装 -> exec bin/cvchg service
│       ├── post-fs-data.sh            薄包装 -> exec bin/cvchg post-fs-data
│       ├── uninstall.sh               薄包装 -> exec bin/cvchg uninstall
│       ├── cvchg.conf                 静态默认配置模板（init-conf 按机型生成全部 51 项有效键）
│       ├── README.md                  模块侧使用与配置文档
│       ├── bin/
│       │   └── webui.sh               命令行兼容薄包装 -> exec bin/cvchg webui（构建期同目录生成 cvchg 与 ko/<kmi>.ko）
│       └── webroot/                   零构建模块化 WebUI（index.html / style.css / 10 个 js/*.js，?v=118）
├── 归档/
│   └── lcffix-legacy/lcffix.c         早期 LCF 修复内核模块历史留档（不参与当前构建）
└── .gitignore                         忽略 build/、target/、编译二进制（bin/cvchg、*.ko）、产物/*.zip 与 .local/ 等
```

---

## 构建与校验

唯一构建与打包入口为 [src/build.sh](src/build.sh)：

```bash
./src/build.sh                   # 仅编译 cvchg.c -> 产物/cvchg.ko & 产物/cvchg/bin/cvchg.ko (0644)
./src/build.sh --rust            # 跑版本/架构/WebUI 门禁 + cargo test + clippy + 静态交叉编译 bin/cvchg (0755)
./src/build.sh --webui-check     # 仅校验 WebUI 模块结构、纯函数约束、?v=N 对齐与 node --test 单测
./src/build.sh --release-check   # 仅校验发版前门禁（版本/ABI/versionCode/release-notes/<TAG>.md）
./src/build.sh --all --pack      # 编译 Rust + cvchg.ko，通过全量门禁后打包 zip
./src/build.sh --pack-only       # 跳过编译，执行打包门禁后生成 产物/cvchg-<version>.zip
```

常用环境变量：

- `KT` / `KB`：编译 `cvchg.ko` 时必填；通过 `KT` 指定内核构建树目录（须含 `Module.symvers`），或通过 `KB` 指定上级目录。
- `LLVM_BIN`：LLVM 工具链目录（默认优先使用 `/usr/lib/llvm-18/bin`）。
- `RUST_TARGET`：Rust 静态目标（默认 `aarch64-unknown-linux-musl`，需先 `rustup target add aarch64-unknown-linux-musl`，内置 `rust-lld` 链接）。
- `PYTHON_ELF`：含 `pyelftools` 的 `python3` 路径（默认 `python3`）。
- `KO_OUT_NAME` / `EXPECTED_TM_SIZE` / `EXPECTED_INIT_OFF` / `EXPECTED_EXIT_OFF`：多 KMI 构建模式变量（由 `.github/workflows/build.yml` 自动注入）。
- `EXTRA_SYMVERS`：额外符号 CRC 表路径（默认自动匹配 `src/cvchg.symvers`）。
- `ZIP_NAME`：自定义 zip 文件名（默认生成 `产物/cvchg-<version>.zip`）。

### 多机型侦察与云端编译

- **新机型自助侦察（只读脱敏）**：在 Root 设备安装后打开诊断页「硬件侦察」或执行 `/data/adb/modules/cvchg/bin/cvchg recon`，一次性采集 `uname -r` / KMI、1S/2S 拓扑、原厂 `fv_mv`、votable 节点、GKI 核心符号 CRC 与 `oplus_chg_v2.ko` kprobe 符号状态。
- **自定义 / 第三方内核的 `.ko` 回退**：`uname -r` 不含 GKI `android<N>-<GEN>` 代际 token 时，守护进程不再直接降级纯用户态，而是按 `bin/ko/*.ko` 自身的 `vermagic` 匹配同主次版本 + 同页大小（`-4k`/`-16k`）的模块加载，精确 release > 同 patch > 仅同主次版本排序，多个候选并列时拒绝猜测并保持纯用户态降级。
- **GitHub Actions 云端多 KMI 矩阵**：[.github/workflows/build.yml](.github/workflows/build.yml) 自动构建 `6.6-android15-8-4k`、`6.12-android16-6-4k`、`6.12-android16-5-4k`（正式）及 `6.1-android14-11-4k`、`6.18-android17-5-4k`（实验性）。打 `v*` tag 发版时自动校验 `release-notes/<TAG>.md`、拼接 KMI 矩阵与 SHA256、发布 GitHub Release（含 `-` 后缀标为 Pre-release），并部署 `update.json` / `changelog.md` / zip 至 Cloudflare Pages（正式版与 prerelease 均推送，用户可在管理器自行选择是否升级）。

门禁强校验项：

1. `Cargo.toml`、`src/rust/sys.rs` 与 `产物/cvchg/module.prop` 版本号一致，且 `src/cvchg.c` `CVCHG_KO_ABI` 与 `src/rust/sys.rs` `EXPECTED_KO_ABI` 一致（当前 `10`）；
2. 纯决策模块零 I/O / 时钟 / `SysEnv` 依赖，生产代码零 `#[allow(clippy::too_many_arguments)]` 与零 `#[allow(dead_code)]`；
3. WebUI 门禁：纯模块 `js/{constants,parsers}.js` 严禁 DOM / `ksu` / Storage / 反向依赖，`index.html` 与 `js/*.js` 1-to-1 对齐且 `?v=N` 统一（当前 `v=118`）；CI 与 `--webui-check` 缺 `node` 时直接失败（fail-closed）；
4. `readelf` 校验 `bin/cvchg` 为 AArch64 纯静态可执行文件（无 `PT_INTERP`）；
5. `pyelftools` 校验全部 `.ko` 的 `__versions` / `__version_ext_crcs` 非空且 CRC 非零，`this_module` 大小匹配对应 GKI 世代（`6.1=0x440`、`6.6=0x600`、`6.12=0x640`、`6.18=0x680`）；
6. 校验全部打包 `.sh` 脚本语法（优先 `mksh -n`，宿主机缺 `mksh` 时回退 `sh -n` 并告警），打包排除 `logs` / `logs/*` / `*.bak` / `*.swp`。

当前验证基线：**156/156 Rust 单元测试通过**（含 **43 组闭环物理仿真**、独立 `oem_plant.rs` 原厂模型与 4 份脱敏合成回放样本）、**12/12 WebUI 测试通过**，`clippy --all-targets -- -D warnings` 0 警告。

---

## 核心架构

### 1. 内核辅助（[src/cvchg.c](src/cvchg.c) → `bin/ko/<kmi>.ko`，`ko_abi=10`）

运行期可逆内核机制（默认加载时全关，仅由用户态按生命周期同步开关）：

- **`vote` kprobe（`full_hook` + `svooc_full_hook`）**：按 `votable->name` 白名单过滤，仅放行 `PPS_DISABLE` / `PPS_NOT_ALLOW` / `UFCS_DISABLE` / `UFCS_NOT_ALLOW`（`svooc_full_hook=1` 时扩展至 `VOOC_DISABLE` / `VOOC_NOT_ALLOW`），拦截 `CHG_FULL_VOTER`（`en=0`）与 `CHG_FULL_COOL_VOTER` / `CHG_FULL_WARM_VOTER`（`en=0, val=0`）；保留其余温度/超时安全票。
- **`puc_strategy_get_data` kprobe（`ladder_hook=0/1/2`）**：经 `puc2_strategy_register` 自动定位函数与偏移，支持单末档（`1`）和 UFCS Power-Ready 全表改写（`2`，`PUC_MAXSAVE=512`，低温 `<20.0°C` 自动退回 `1`），关闭或 `rmmod` 时按原值写回；`puc_entry_ok` / `a64_is_pac_entry` 兼容 `CONFIG_SHADOW_CALL_STACK` 运行期替换生成的 SCS 入口指令 `0xF800865E`（`str x30, [x18], #8`）。
- **WARM 温区运行期改写（`warm_hook` / `svooc_warm_hook`，统一 `44.0 → 49.5°C`）**：跨 C14–C17 扫描滞回指纹并做四重连续字段值域校验，保留原厂 `50.0/51.0°C+` `OVER_HIGH` 保护；统一 `warm_read_lo_temp()` 处理 ColorOS 17 可选子温区 `-EINVAL` 回退，强化 `warm_handle_gated` 热路径对 `nh_addr` 合法温区与滞回范围的校验（邻域异常变动时进入锁内复核或停写熔断）；关闭/高温/拔线/卸载原子恢复 `440`。
- **UFCS PDO 就绪位超时自愈（`pdo_hook`）**：仅在 UFCS 接管期启用，拦截 `oplus_chg_adsp_ufcs_pdo_set` 中 `ufcs_power_ready` 超时竞态并复位就绪位。
- **SVOOC AP/ADSP 钩子组（`svooc_ibus_ma` / `svooc_init_cap_ma` / `svooc_full_hook` / `svooc_warm_hook`）**：AP VOOCPHY 机型支持 100 mA 细步进恒压去阶梯、首帧解锁、满充拦截与双层 WARM 抬升；高通 ADSP 机型仅启用 `svooc_warm_hook` 协同，零侵入电芯阶梯与 `SVOOC_CURR_OCP_VOTER`。
- **免刷 DTBO 55W PPS 解锁（`pps_55w_unlock`，Hook G）**：仅在硬件具备 `>=5A` 电荷泵且 DT 原厂限制为 33W PPS 的机型按配置启用，运行期对齐电芯过流目标，保留 3A 线缆保护与原厂过流保护，停止/拔线/卸载自动写回原值。
- **保护板电量计温度只读探针（`tfg_stat`）**：只读采集 `oplus_mms_gauge_real_temp`（`ok temp01 seq`），不改动原厂 `80.0°C` `TFG_VOTER` 硬断线。
- **并发与金丝雀**：使用内联 `local_irq_save` + acquire/release 自旋锁；`svooc_curr_pre` 与 `warm_handle_gated` 内置运行期值域金丝雀停写熔断（同步导出 `svooc_canary`）。

### 2. Rust 统一静态主控（[src/rust/](src/rust/) → `bin/cvchg`）

纯决策引擎（`control/{contract,engine,pid,proto,arbiter,pacer,thermal,thresholds,oem_plant}.rs`、`uv_unlock/policy.rs`）与薄 I/O 外壳（`control/mod.rs`、`control/io.rs`）彻底解耦，通过 `TickObs` 输入、`DesiredHw` 幂等对账，并配备 RAII `Drop` + `catch_unwind` 退出释放、开机 `.ko_insmod_pending` 防崩溃循环、`insmod` 根因分类、`ko_abi` 热替换与 `/sys/module/cvchg` `0700` 权限收紧：

- **连续物理恒压控制（`VoltageCvVoter`）**：移除旧版 `CV_ONLY` / `IR_DROP_HOLD` / `SoftRatchet` 禁止升流的限制逻辑，改为基于实时电池内阻估算压降和电压预测的连续恒流恒压调节；电压回落后电流自动恢复上升。
- **无条件单级最小值仲裁（`MinArbiter`）**：所有约束只输出电流上限 `BusMa`，统一取最小值，无绕过分支；平局归因顺序固定为 `KernelSafety > Failsafe > CpHeadroom > Cap > TfgProtect > Thermal > OverVoltCut > VoltageCv`。
- **原厂对齐执行节拍（`ActuatorPacer`）**：依据 15 款欧加原厂 `.ko` 驱动与 10 款高通 ADSP/SOCCP 固件行为对齐各协议步进与周期——UFCS 200ms 步进（PR 模式 10mA 精度 / 500mA 下限）、PPS 500ms 周期与 50mA/25mA 细步进、AP-SVOOC 100mA 步进 / 500ms 间隔与临界回滞、ADSP/SOCCP SVOOC 向下对齐合法档位表（避开向上取档与 `7300mA` 空缺档位跳档）并按 2s 初始 / 6s 稳态节奏写入；所有降流和保护指令立即下发。
- **采样新鲜度与安全护栏**：`GaugeTracker` 按 `sample_seq` 统一判断采样更新与冻结帧（去重 `TERM_COUNT`）；过滤异常/矛盾功率占位值并对 `cap_valid` 与 ADSP `vbus` 防抖；对齐 `DUAL_CELLS` 原厂安全白名单；修复低电流 `BUS_DROP` 误判、解除离线 `FailsafeLatch` 恢复阻断、瞬态切协议保留 OVP 状态；`TIMER_RESET` 改用边沿检测（过滤瞬态 `fetch_none`）；统一 `RAMP_COARSE_MA` 慢爬升语义（`0` 关闭深度粗调，并在慢爬跟流时暂停 `TrVerify` 40s 失败倒计时）。
- **闭环温控、夜间定时与 `T_FG` 阶梯防断**：30s 滑窗速度型 PI 温控 + 门控 `shell_back` 壳温注入（UFCS/PPS ≥37°C，SVOOC ≥33°C）+ 夜间定时控温窗口（`NIGHT_THERMAL_*`）+ `T_FG` 只读阶梯保护（`72.0°C` 起降流、`75.0°C` 目标、`77.5°C` 强退、`78.5°C` 底线切断，提前于原厂 `80.0°C`）+ 低温（`<15.0°C` 释放 / `>=17.0°C` 恢复）与高温（`>=49.5°C` 释放 / `<=47.5°C` 恢复）自动交还。
- **内置关机截止电压解容（`uv_unlock/`，Mode A1）**：纯用户态操作 `GAUGE_SHUTDOWN_VOLTAGE` / `TARGET_SHUTDOWN_VOLTAGE`，启动自动解析设备树 `ddrc_strategy`（4/6 温区与 2450mV 硅碳电池、支持父节点回退），低电压下禁止抬高门槛或关闭解容，可选原子改写 `devicepolicy.xml` 禁止 1% 超级省电；检测到 `uvctl` / `uv2800` 自动让渡。

### 3. 零轮询监听、守护与模块化 WebUI

- **零轮询等待（[src/rust/netlink.rs](src/rust/netlink.rs)）**：监听 `AF_NETLINK` / `NETLINK_KOBJECT_UEVENT` 并复核 `usb/online`，未插电时阻塞等待，几乎零 CPU 占用。
- **守护与诊断包（[src/rust/service.rs](src/rust/service.rs)、[src/rust/bundle.rs](src/rust/bundle.rs)）**：`/proc/<pid>/{stat,cmdline}` 校验与 `.service.lock` 防双开、`.ko_insmod_pending` 防崩溃循环、`cvchg.log` 512KB × 3 轮转、CSV 永久保留（含 `stock_tail` 原厂尾段连续记录与静置收敛）、纯 Rust `.zip` 一键导出脱敏诊断包。
- **WebUI（`src/rust/webui/` + `产物/cvchg/webroot/`）**：零构建三页 WebUI（总览 / 调参 / 诊断，`index.html` + `style.css` + 10 个 `js/*.js`，当前 `?v=118`），`window.ksu.spawn` 真异步直调 `bin/cvchg webui`；总览展示生效关机电压、原厂实时档、剩余/真实 FCC、循环/深放次数与实时自动刷新曲线；诊断页展示 4 协议握手详情（`ADV_SIG`）、进程与钩子状态。

---

## 快速安装

1. 从 [GitHub Releases](https://github.com/aapplle/op13-cvchg/releases) 下载通用包 `cvchg-universal-<version>.zip`，或自行运行 `./src/build.sh --all --pack` 生成。
2. 在 KernelSU / APatch / Magisk 管理器中刷入并**完整重启设备**；覆盖升级自动保留 `cvchg.conf` 与 `logs/`（自动兼容迁移旧键 `CAP_MAX -> UFCS_CAP_MAX`，旧版已失效的 `VBAT_CV_ONLY`、`RAMP_COARSE_BELOW_PCT`、`KP`/`KI`/`KD` 会被自动忽略）。
3. 后续可在管理器中通过 `updateJson` 收到正式版与 prerelease 更新提示，自行选择是否升级；详细配置说明见 [产物/cvchg/README.md](产物/cvchg/README.md)。

---

## 许可证

本项目以 **GNU General Public License v2.0（GPL-2.0-only）** 发布，全文见 [LICENSE](LICENSE)。

Copyright (C) 2025-2026 aapplle

- 按 GPL-2.0 授权，可自由运行、研究、修改与再分发，衍生作品须继续以 GPL-2.0 开源并提供对应源码与许可证全文。
- 依据 GPL-2.0 第 15、16 条，本软件按「原样」提供，不附带任何明示或默示担保。模块会加载内核模块 `cvchg.ko`、写入 `/proc/oplus-votable` 并接管充电控制，存在损坏电池、充电 IC 或导致设备异常的风险，使用后果由使用者自行承担。
