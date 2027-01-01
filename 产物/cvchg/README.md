# 恒压充电控制模块 `cvchg`（KernelSU / APatch / Magisk）

- **当前版本**：`v2.6.0-beta.1`（`versionCode=158`）
- **适用环境**：欧加系（一加 / OPPO / 真我）搭载 `oplus_chg_v2` + `/proc/oplus-votable` 的高通与联发科（天玑 9300–9600）设备（ColorOS / OxygenOS / realme UI），采用运行时 DT + sysfs 全自动标定与 5 世代 GKI KMI 内核模块自动路由。
- **工作原理**：零外部依赖 Rust 静态主控（`bin/cvchg`）+ 运行期可逆内核模块（`bin/ko/<kmi>.ko`，`ko_abi=10`），不刷分区、不改 `dtbo`、不修改原厂驱动镜像。

---

## 核心功能与控制逻辑

1. **连续恒流恒压调节与原厂协议对齐**
   - **UFCS（`charge_type=15`）**：默认目标 `SETPOINT=4560 mV`、`FV_TARGET=4560 mV`。电流上限综合 `min(adapter_power, cpa_power)`、`ADAPTER_IMAX_VOTER`、`BASE_MAX_VOTER`（纯 PDO 真值）与 `UFCS_CAP_MAX`（兼容旧键 `CAP_MAX`）；按 200ms 步进控制，兼容 PR 模式 10mA 精度与 500mA 下限。
   - **PPS（`charge_type=8`）**：按机型 DT + sysfs 自动标定目标与无阶梯安全钳位，独立封顶 `PPS_CAP_MAX`（`500..6000 mA`）；对齐原厂 500ms 监控周期和 50mA / 25mA 精细步进。支持可选 `PPS_55W_UNLOCK=1`（仅硬件具备 `>=5A` 电荷泵且原厂锁 33W PPS 的机型有效），免刷 DTBO 运行期解锁 55W PPS，并受 3A 线缆保护与温控约束。
   - **SVOOC（`charge_type=14`）**：随 `VOOC_ENABLE=1` 默认启用，独立封顶 `SVOOC_CAP_MAX`（`500..12700 mA`）。AP VOOCPHY 机型按 100mA 总线档位和 500ms 间隔去阶梯恒压（含临界值回滞保持、高电量首帧解锁、满充拦截与副 CP 故障限流）；高通 ADSP/SOCCP 机型由 `VOOC_CURR` 协同温控，查表向下对齐合法档位（避开原厂向上取档与 `7300mA` 等空缺档位跳档）并按 2s 初始 / 6s 稳态节奏写入。
   - **PD（`6`）/ DCP（`4`）/ 未知功率**：旁路交还原厂，不开启快充钩子或壳温注入。
   - **连续恒压与单级最小值仲裁**：移除旧版禁止升流的 `CV_ONLY` / `IR_DROP_HOLD` / `SoftRatchet` 逻辑，改为按实时内阻估算压降和预测电压的连续恒流恒压调节，电压回落后可自动恢复升流；所有约束（原厂安全投票、过压保护、CP 压差裕量、协议功率上限、`T_FG` 保护、温控、过压回退、恒压调节）统一只输出电流上限，直接取最小值。所有降流与保护指令立即下发。
   - **三协议开关（`UFCS_ENABLE` / `VOOC_ENABLE` / `PPS_ENABLE`）**：切换后需**物理重新拔插充电器**生效；三者禁止同时关闭。
   - **系统旁路充电（ColorOS PLC）让渡**：检测到系统开启旁路（`status=3 enable` / `4 wait`）时立即释放全部强控、关闭钩子并还原壳温；可选 `BYPASS_FORCE_BUCK=1` 强制旁路走 5V Buck 0W 真断充（不影响正常快充）。

2. **温控、夜间定时、壳温注入、`T_FG` 与温度边界**
   - **速度型 PI 闭环温控**：按 30s 滑窗计算温升速率，维持在 `THERMAL_TARGET`（默认 `45.0°C`）附近，最低电流不低于 `DERATE_FLOOR_MA`。
   - **夜间定时控温窗口**：可设 `NIGHT_THERMAL_ENABLE=1`、`NIGHT_THERMAL_START` / `NIGHT_THERMAL_END` 与 `NIGHT_THERMAL_TARGET`（默认 `23:00–07:00` / `38.0°C`），昼夜切换平滑过渡。
   - **门控 `shell_back` 壳温注入（默认开启）**：仅在电池达到门控温度后写入 `SHELL_TEMP_INJECT_VAL`（UFCS/PPS `>=37.0°C` 介入 / `<=35.0°C` 释放，SVOOC `>=33.0°C` 介入 / `<=31.5°C` 释放）；其余状态一律写 `0` 还原。
   - **`T_FG` 保护板电量计温度只读防断**：绝不改动原厂 `80.0°C` `TFG_VOTER` 硬断线；`72.0°C` 起平滑降流、目标 `75.0°C`、`77.5°C` 强退、`78.5°C` 直接压至底线，覆盖 UFCS / PPS / SVOOC。
   - **低温与高温自动交还**：低温 `<15.0°C` 释放强控交还原厂（回温 `>=17.0°C` 恢复）；高温 `>= ENGAGE_MAX_TEMP`（默认 `49.5°C`）释放全部强控、关闭钩子、还原壳温并交还原厂（降温 `<= ENGAGE_RESUME_TEMP`，默认 `47.5°C` 恢复）。

3. **安全保护、防误判与 `TIMER_RESET`**
   - **采样去重与输入防抖**：按电量计 `sample_seq` 判断数据更新（避免慢刷新/静值重复累计 `TERM_COUNT`）；过滤异常功率占位值，为 `cap_valid` 与 ADSP `vbus` 加防抖；补齐 `DUAL_CELLS` 原厂安全投票白名单；修复低电流段 `BUS_DROP` 误判。
   - **过压红线与恢复**：`FAILSAFE` 连续 3 有效拍（极端过压瞬锁）触发 `CHG_DISABLE=1`；解除离线态恢复阻断，瞬态切协议保留过压状态，支持 `calm_ocv` 无流降额恢复与高电量 30s 静置交还原厂；单次会话连续 2 次锁存自动停用交还。
   - **`TIMER_RESET` 伪插拔**：应对原厂充电器周期性降档（UFCS 走 `mmi_chg` 脉冲，AP-SVOOC 走 `VOOC_DISABLE` 软退栈，禁止 PPS）。采用边沿检测并过滤瞬态 `fetch_none`；带 40s 恢复 / 60s 稳态校验防热饱和反复断充；`RAMP_COARSE_MA=0` 关闭深度粗调且慢爬跟流时暂停 40s 失败倒计时。不需要此功能可在 WebUI 关闭「Timer Reset 伪插拔」（`TIMER_RESET_ENABLE=0`）。

4. **内置纯用户态关机截止电压解容（Mode A1）**
   - 纯用户态覆盖 `GAUGE_SHUTDOWN_VOLTAGE` / `TARGET_SHUTDOWN_VOLTAGE` 下调软件欠压关机门槛，免 `.ko`、零写芯片、卸载无残留。
   - 启动时解析设备树 `ddrc_strategy` 策略表（兼容 4/6 温区、父节点回退与 2450mV 硅碳电池）确定安全范围；低电压状态下禁止抬高门槛或关闭解容，防止立即关机。
   - 支持 `UV_NO_SUPER_PS=1` 禁止 1% 超级省电（原子改写 `devicepolicy.xml` 并保留备份，关闭或卸载时恢复）；检测到独立 `uvctl` / `uv2800` 自动让渡。

5. **内核辅助 `cvchg.ko`（`ko_abi=10`）**
   - 包含 `full_hook` / `svooc_full_hook`、`ladder_hook`（`0/1/2`，UFCS PR 全表改写 `PUC_MAXSAVE=512`）、`warm_hook` / `svooc_warm_hook`（统一抬升至 `49.5°C`，含 ColorOS 17 可选子温区 `-EINVAL` 回退与热路径 `nh_addr` 范围检查）、`pdo_hook`（UFCS 就绪位超时自愈）、`svooc_ibus_ma` / `svooc_init_cap_ma`（AP VOOCPHY 专用）、`pps_55w_unlock`（Hook G）与只读 `tfg_stat`。
   - `puc_entry_ok` / `a64_is_pac_entry` 兼容 `CONFIG_SHADOW_CALL_STACK` 替换生成的 `0xF800865E` 入口指令；内置运行期金丝雀停写熔断。

---

## 模块文件结构

```text
cvchg/
├── module.prop         # 模块元信息（v2.6.0-beta.1 / versionCode=158 / updateJson）
├── META-INF/           # Magisk / Kitsune Mask 安装引导（update-binary / updater-script）
├── customize.sh        # 安装权限设置；覆盖升级保留配置与日志；全新安装执行 init-conf 自动标定
├── service.sh          # 薄包装 -> exec bin/cvchg service
├── post-fs-data.sh     # 薄包装 -> exec bin/cvchg post-fs-data
├── uninstall.sh        # 薄包装 -> exec bin/cvchg uninstall
├── cvchg.conf          # 配置文件模板（init-conf 自动写入全部 51 项有效键）
├── README.md           # 本文档
├── bin/
│   ├── cvchg           # 纯静态 AArch64 Rust 统一二进制
│   ├── ko/<kmi>.ko     # 多世代 GKI KMI 内核模块（6.1/6.6/6.12-5/6.12-6/6.18 自动路由；自定义内核名无 androidN 代际时按 vermagic 主次版本+页大小回退匹配）
│   └── webui.sh        # 命令行兼容薄包装 -> exec bin/cvchg webui
└── webroot/            # 零构建模块化 WebUI（index.html / style.css / 10 个 js/*.js，?v=118）
```

---

## 配置说明（`cvchg.conf`，51 项有效键）

通过 WebUI 保存采用**增量写入**，通常 1–2 秒内热重载生效；三协议开关需重新拔插生效。**一般用户只需调整温控、协议开关、解容等常用项，不确定的进阶参数建议保持默认值。**

> 电压单位统一为**单芯 mV**（整包功率按 `CELL_SERIES × 单芯电压 × 电流` 计算）；温度单位统一为 **`0.1°C`**（WebUI 按 `°C` 显示与输入）；下表默认值为一加 13 参考基线，其它机型首启自动按各自安全压限标定。旧版已失效的 `VBAT_CV_ONLY`、`RAMP_COARSE_BELOW_PCT`、`KP`、`KI`、`KD` 会被后端安全忽略；旧键 `CAP_MAX` 自动兼容至 `UFCS_CAP_MAX`。

| 分组 | 键名 | 默认值 | 校验范围与说明 |
|---|---|---:|---|
| 协议开关 | `UFCS_ENABLE` | `1` | `0` / `1`（三协议不可全关，拔插生效） |
| 协议开关 | `VOOC_ENABLE` | `1` | `0` / `1`（`1` 时默认启用 SVOOC 加速） |
| 协议开关 | `PPS_ENABLE` | `1` | `0` / `1`（三协议不可全关） |
| 协议开关 | `SVOOC_CV_ENABLE` | `1` | `0` / `1`（配置文件旁路回退口，`0` 交还原厂） |
| 协议增强 | `PPS_55W_UNLOCK` | `0` | `0` / `1`（仅 33W PPS 且具备 `>=5A` 电荷泵机型免刷 DTBO 解锁 55W） |
| 闭环温控 | `THERMAL_TARGET` | `450` | `300..495`（`0.1°C`，默认 `45.0°C`） |
| 闭环温控 | `DERATE_FLOOR_MA` | `910` | `300..2000`（mA，温控最低电流天花板） |
| 夜间温控 | `NIGHT_THERMAL_ENABLE` | `0` | `0` / `1`（启用定时低目标温控） |
| 夜间温控 | `NIGHT_THERMAL_START` | `2300` | `HHMM`（默认 `23:00`） |
| 夜间温控 | `NIGHT_THERMAL_END` | `700` | `HHMM`（默认 `07:00`，不可与起始相同） |
| 夜间温控 | `NIGHT_THERMAL_TARGET` | `380` | `300..495`（`0.1°C`，默认 `38.0°C`） |
| 壳温注入 | `SHELL_TEMP_INJECT` | `1` | `0` / `1`（门控写入，非快充/低温/高温/拔线写 `0`） |
| 壳温注入 | `SHELL_TEMP_INJECT_VAL` | `360` | `350..450`（`0.1°C`，满足 `\|壳温-电芯温\| <= 14.9°C`） |
| 旁路增强 | `BYPASS_FORCE_BUCK` | `0` | `0` / `1`（仅系统旁路下切 5V Buck 0W 真断充） |
| 高温交还 | `ENGAGE_MAX_TEMP` | `495` | `350..495`（`0.1°C`，达到即交还原厂） |
| 高温交还 | `ENGAGE_RESUME_TEMP` | `475` | `300..< ENGAGE_MAX_TEMP`（滞回恢复） |
| 电流上限 | `UFCS_CAP_MAX` | `9100` | `500..13700`（mA，兼容旧键 `CAP_MAX`） |
| 电流上限 | `PPS_CAP_MAX` | `5000` | `500..6000`（mA，独立控制 PPS） |
| 电流上限 | `SVOOC_CAP_MAX` | `9100` | `500..12700`（mA，100mA 步进） |
| 起始爬升 | `RAMP_COARSE_MA` | `500` | `0..2000`（mA/拍，`0` 关闭深度恒流粗调） |
| 恒压目标 | `SETPOINT` | `4560` | `4300..4585`（mV，UFCS 目标单芯电压） |
| 恒压目标 | `PPS_SETPOINT` | `4550` | `4200..4590`（mV，关 `LADDER_HOOK` 时受机型无阶梯上限约束） |
| 恒压目标 | `FV_TARGET` | `4560` | `4000..4600`（mV，须 `>= SETPOINT`） |
| 电压区间 | `WARN_ZONE` | `4500` | `4200..< STOP_ZONE`（mV） |
| 电压区间 | `STOP_ZONE` | `4530` | `4201..< SETPOINT`（mV） |
| 电压区间 | `VOLT_MAX` | `4565` | `SETPOINT..4600`（mV，超限触发 `EMERG`） |
| 过压红线 | `HARD_RED` | `4570` | `> SETPOINT` 且 `<= 4595`（mV） |
| 过压红线 | `FAILSAFE` | `4575` | `> HARD_RED` 且 `<= 4600`（mV，触发锁存） |
| 过压红线 | `FAILSAFE_HOLD_TICKS` | `3` | `1..10`（连续达标拍数） |
| 过压红线 | `FAILSAFE_RECOVER_MV` | `4200` | `3800..<= WARN_ZONE`（mV） |
| 恒压区 | `SOC_CV_ONLY` | `85` | `0..100`（`%`，状态标注与 30s 尾段交接门限，不阻止升流） |
| 内核钩子 | `FULL_HOOK_ENABLE` | `1` | `0` / `1`（拦截满充投票） |
| 内核钩子 | `FULL_HOOK_MAX_TEMP` | `495` | `300..495`（`0.1°C`） |
| 内核钩子 | `LADDER_HOOK_ENABLE` | `1` | `0` / `1`（改写阶梯末档或 PR 全表） |
| 内核钩子 | `LADDER_MV_MARGIN` | `15` | `0..40`（mV，末档上限 `FAILSAFE-5`） |
| Timer Reset | `TIMER_RESET_ENABLE` | `1` | `0` / `1`（UFCS 与 AP-SVOOC；不想短时断充重置可设 `0`） |
| Timer Reset | `TIMER_RESET_INTERVAL` | `180` | `30..3600`（秒） |
| Timer Reset | `TIMER_RESET_SOC` | `80` | `1..100`（`%`） |
| Timer Reset | `TIMER_RESET_MAX` | `8` | `0..20`（单次会话次数上限） |
| Timer Reset | `TIMER_RESET_PULSE_MS` | `2000` | `1000..5000`（毫秒，仅 UFCS 生效） |
| Timer Reset | `TIMER_RESET_VBAT_MARGIN` | `25` | `0..200`（mV） |
| 重接管 | `MAX_REENGAGE` | `3` | `0..10`（连续掉 5V 熔断上限） |
| 满充终止 | `TERM_CURR` | `1100` | `100..3000`（11V 总线口径 mA） |
| 满充终止 | `TERM_SOC` | `100` | `90..100`（`%`，低于 `TERM_SOC-5` 自动复充） |
| 满充终止 | `TERM_COUNT` | `3` | `1..10`（连续达标拍数） |
| 底层参数 | `GAUGE_RATE` | `1000` | `100..1000`（ms，电量计更新周期） |
| 底层参数 | `VOTABLE_DIV` | `1` | `1..10`（投票除数） |
| 设备拓扑 | `CELL_SERIES` | `0` | `0`（自动）/ `1`（1S）/ `2`（2S） |
| 关机解容 | `UV_UNLOCK_ENABLE` | `0` | `0` / `1`（Mode A1 纯用户态关机截止电压解容） |
| 关机解容 | `UV_TARGET_MV` | `0` | `0`（自动安全下限）或设备树标定安全范围内的单芯 mV |
| 关机解容 | `UV_NO_SUPER_PS` | `1` | `0` / `1`（解容启用时禁止 1% 超级省电） |

---

## 安装、在线更新与日志

1. **安装与升级**：在 KernelSU / APatch / Magisk 中刷入 `cvchg-universal-v2.6.0-beta.1.zip` 并**完整重启设备**。覆盖升级自动保留 `cvchg.conf` 和 `logs/`；新机型可在 Root 终端执行 `/data/adb/modules/cvchg/bin/cvchg recon` 采集脱敏侦察信息。
2. **在线更新**：已接入 `updateJson`（`https://cvchg.star0.dpdns.org/update.json`），正式版与 prerelease 均会推送更新提示，用户可自行选择是否升级。
3. **日志与曲线**：
   - 运行日志：`/data/adb/modules/cvchg/logs/cvchg.log`（512KB 自动轮转，保留 3 份）。
   - 会话曲线：`logs/cvchg-run-<epoch>.csv`（历史会话自动压缩为 `.csv.gz` 并永久保留；进入 `stock_tail` 后继续记录至充满或静置，可在 WebUI 中查看和手动删除）。
4. **安全操作与卸载**：接管运行期「仅清强控节点/MMI」按钮自动灰置防冲突；如需立即恢复原厂请点「停用并释放节点」。卸载时 `uninstall.sh` 自动停服、清钩子、还原壳温与 `devicepolicy.xml`、`rmmod cvchg` 并释放投票节点。

---

## 近期版本演进

- **`v2.6.0-beta.1`（`versionCode=158`，`ko_abi=10`）**：全面重构充电控制算法，移除旧版 `CV_ONLY` / `IR_DROP_HOLD` / `SoftRatchet` 限制逻辑，替换为连续物理 `VoltageCvVoter` + 无条件单级 `MinArbiter` + 对齐 15 款原厂 `.ko` 与 10 款 ADSP/SOCCP 固件的 `ActuatorPacer`；统一 `GaugeTracker sample_seq` 采样新鲜度、异常功率与 ADSP `vbus` 防抖、`DUAL_CELLS` 白名单、低电流 `BUS_DROP` 修复、离线 `FailsafeLatch` 恢复、UFCS/SVOOC `TIMER_RESET` 边沿检测与 `RAMP_COARSE_MA=0` 慢爬不误锁 `TR_LATCH`；`cvchg.c` 兼容 SCS 入口指令 `0xF800865E`、ColorOS 17 子温区 `-EINVAL` 回退与 `warm_handle_gated` 范围校验；清理失效 WebUI 表单项（`?v=118`），补齐低温释放与连续掉 5V 提示；测试拆分并扩展至 `156/156` Rust 单测（含 43 组闭环仿真和 4 份脱敏合成回放样本）与 `12/12` WebUI 测试。
- **`v2.5.0`（`versionCode=157`，`ko_abi=10`）**：内置纯用户态关机截止电压解容（Mode A1）及禁止 1% 超级省电；新增 33W PPS 机型免刷 DTBO 解锁 55W PPS；新增夜间定时控温窗口、4 协议握手详情（`ADV_SIG`）与 `stock_tail` 曲线连续记录；总览页新增生效关机电压、原厂实时档、剩余 / 真实 FCC、循环 / 深放次数；后端 `webui/` 与前端 `webroot/js/*` 模块化重构；接入 `updateJson` 在线更新通道。
- **`v2.4.3`（`versionCode=153`，`ko_abi=9`）**：UFCS Power-Ready 全表阶梯改写（`ladder_hook=2`，`PUC_MAXSAVE=512`）；移除静态机型表切为运行时 DT + sysfs 全自动标定；`cvchg.ko` 运行期金丝雀熔断、`insmod` 失败根因分类与 `/sys/module/cvchg` `0700` 收紧；明确 `waiting_hv` 状态并导出 `BATT_CYCLE`。
- **`v2.4.2`（`versionCode=152`）**：UFCS 封顶纳入 `BASE_MAX_VOTER`；`TIMER_RESET` 40s/60s 验收与单会话熔断推广至 UFCS；修复 AP-SVOOC 软退栈识别与 ColorOS `17.0.2.30x+` PPS `warm_hook` 稳态捕获；`SHELL_INJECT` 日志节流。
- **`v2.4.1`（`versionCode=151`）**：修复 AP-SVOOC `TIMER_RESET` 软退栈、PPS 55W `vbus_min` 触底死锁（`PPS_FLOOR_RELIEF`）与 Magisk 刷入 `META-INF` 门禁。
- **`v2.4.0`（`versionCode=150`）**：SVOOC 默认纳入加速体系（AP 100mA 去阶梯 / ADSP `VOOC_CURR` 温控协同）；新增 `T_FG` 只读防断、11V 电荷泵 VBUS 余量保护、`calm_ocv` 与高电量 30s 静置恢复；`CAP_MAX` 更名 `UFCS_CAP_MAX` 并与 PPS/SVOOC 解耦；壳温注入改为默认开启 + 滞回门控。
- **`v2.3.0`（`versionCode=130`）**：多机型架构重构，引入强类型物理量纲、`PlatformCaps` / `DevicePolicy`、`ChargePhase` ADT、纯 Rust `.zip` 诊断包与闭环仿真回放测试。
- **`v2.0.0–v2.2.0`**：零依赖纯 `std` Rust 单二进制重构（旧 Shell 归档 `src/legacy-shell/`）、多 KMI 云端矩阵构建与全量高通/天玑 DTBO 标定。
