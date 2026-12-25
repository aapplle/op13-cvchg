// SPDX-License-Identifier: GPL-2.0-only
// Unit & integration test suite for cvchg (compiled only under `#[cfg(test)]`).

use crate::config::{
    check_conf_file, conf_update_keys, conf_write_default, conf_write_default_for_policy,
    load_config_and_policy, render_default_conf_for_policy, Config,
};
use crate::control::{
    compute_eff_thresholds, compute_eff_thresholds_full, compute_eff_thresholds_with_ladder,
    compute_failsafe_derate_cap, compute_pps_envelope as compute_pps_env_new, desired_ladder_mode,
    effective_temp_bounds, effective_temp_bounds_for_proto, eval_timer_reset_throttle,
    file_meta_sig, ibat_to_ibus_ma, need_ladder_hook, parse_kernel_safety_votes,
    parse_warm_stat, post_timer_reset_target, should_conservative_engage,
    thermal_anti_windup_margin, timer_reset_floor, timer_reset_peak_drop_req,
    timer_reset_poll_should_break, CandidateKind, ChargePhase, Controller, CvStage, EffThresholds,
    FastProto, FullTermOutcome, FullTermSample, FullTermTracker, GaugeTracker,
    KernelSafetyShadowTracker, LadderMode, PidState, PpsEnvContext, PpsEnvInput, RegInput,
    StageACandidate, StageBVotes, SustainedPeakTracker, ThermalInput, ThermalState, TickObs,
    TrThrottleObs, TrThrottleTracker, TwoStageArbiter, VoteSource, COOL_TEMP_MAX_01C,
    FAILSAFE_MAX_TRIPS, HARD_RED_LOCK_EPISODES, HARD_RED_REPEAT_WINDOW_MS, HIGH_R_COARSE_CAP_MA,
    HIGH_SOC_GENTLE_COARSE_CAP_MA, LOW_TEMP_HOLD_01C, LOW_TEMP_RESUME_01C, PPS_HOLD_MAX_MS,
    PPS_PRE_WARN_HIGH_R_MARGIN_MV, PPS_PRE_WARN_MARGIN_MV, PPS_RAMP_SETTLE_MS,
    PPS_SAFE_CLAMP_NO_LADDER_MV, SHELL_GATE_OFF_01C, SHELL_GATE_ON_01C, SHELL_GATE_SVOOC_OFF_01C,
    SHELL_GATE_SVOOC_ON_01C, SUSTAINED_PEAK_WINDOW_MS, TR_DIP_RECOVERY_GRACE_MS,
    TR_RECOVERY_RISE_MA, UFCS_PR_FULL_TABLE_MIN_TEMP_01C, WIDE_R_MIN_DI_MA, WIDE_R_MOHM_THRESH,
};
use crate::device::{
    check_platform_support, detect_ufcs_pr, dt_node_enabled, find_elf64_defined_symbols,
    parse_kmi_key, parse_ko_modversions, probe_cell_series_from_dt, probe_cell_series_from_ps,
    probe_dt_chg_cal, probe_ufcs_pr_from_dt, probe_voocphy_support_from_dt, run_recon,
    select_ko_for_kernel, test_fixture_policy, DevicePolicy, DtChgCal, KoSelection, PlatformCaps,
    ProtoDisableMode, SocVendor,
};
use crate::netlink::uevent_is_power_supply;
use crate::power::{cap_for_proto_with_imax, cap_from_power};
use crate::service::{
    cgroup_needs_detach, classify_insmod_error, clear_ko_last_err, harden_ko_sysfs_dir,
    ko_guard_signature, plan_ko_load, record_ko_last_err, should_skip_insmod,
    wait_child_interruptible, KoLoadPlan,
};
use crate::sys::{
    classify_module_argv, clear_all_forces, clear_control_forces, find_shell_back_tz,
    get_device_model, has_other_service_in_tree, is_valid_cell_vbat_mv, normalize_dir,
    parse_tz_offset_hhmm, plc_bypass_status, read_battery_log, read_ufcs_cap_voters,
    set_disable_node, sync_protocol_disables, unix_to_civil_with_offset, BatteryLog, SysEnv,
    SysEnvOverrides, CONTROL_VOT_NODES, EXPECTED_KO_ABI, PROTO_DISABLE_NODES, VOT_NODES,
};
use crate::units::{BusMa, CellMa, CellMv, CellSeries, Temp01C};
use crate::webui::{classify_idle_phase, dispatch_webui, read_ht_active_fast, validate_csv_name};
use std::collections::HashMap;
use std::fs;

#[derive(Clone, Copy, Default)]
struct PidStepContext {
    led_on: bool,
    cool_mode: bool,
    kernel_safety: Option<BusMa>,
}

#[derive(Clone, Copy, Debug)]
struct LegacyPidOut {
    adjust: i64,
    should_write: bool,
    target_current: i64,
    win_voter: VoteSource,
}

#[allow(clippy::too_many_arguments)]
fn compute_pps_envelope_with_ctx(
    eff: &EffThresholds,
    gauge: &GaugeTracker,
    chgtype: i64,
    vbat_mv: i64,
    ibat_ibus_ma: i64,
    soc: i64,
    discharging: bool,
    v_high_ok: bool,
    ctx: PpsEnvContext,
) -> i64 {
    let Some(proto) = FastProto::from_chgtype(chgtype) else {
        return 0;
    };
    compute_pps_env_new(PpsEnvInput {
        eff,
        gauge,
        proto,
        series: CellSeries::S2,
        vbat: CellMv(vbat_mv),
        ibat_ibus: BusMa(ibat_ibus_ma),
        soc,
        discharging,
        v_high_ok,
        ctx,
    })
    .map(|v| v.0)
    .unwrap_or(0)
}

#[allow(clippy::too_many_arguments)]
fn compute_pps_envelope(
    eff: &EffThresholds,
    gauge: &GaugeTracker,
    chgtype: i64,
    vbat_mv: i64,
    ibat_ibus_ma: i64,
    soc: i64,
    discharging: bool,
    v_high_ok: bool,
) -> i64 {
    compute_pps_envelope_with_ctx(
        eff,
        gauge,
        chgtype,
        vbat_mv,
        ibat_ibus_ma,
        soc,
        discharging,
        v_high_ok,
        PpsEnvContext::default(),
    )
}

trait GaugeTestExt {
    fn update(&mut self, vbat_mv: i64, ibat_ma: i64, now_t: u64);
    fn resync_baseline(&mut self, vbat_mv: i64, ibat_ma: i64, now_t: u64);
}

impl GaugeTestExt for GaugeTracker {
    fn update(&mut self, vbat_mv: i64, ibat_ma: i64, now_t: u64) {
        self.update_sample(CellMv(vbat_mv), CellMa(ibat_ma), CellSeries::S2, true, now_t);
        self.has_ibus_sample = false;
    }
    fn resync_baseline(&mut self, vbat_mv: i64, ibat_ma: i64, now_t: u64) {
        self.resync_baseline_sample(CellMv(vbat_mv), CellMa(ibat_ma), CellSeries::S2, true, now_t);
        self.has_ibus_sample = false;
    }
}

trait PidTestExt {
    #[allow(clippy::too_many_arguments)]
    fn t_step_ctx_raw(
        &mut self,
        cfg: &Config,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        chgtype: i64,
        cell_series: u8,
        vbat_mv: i64,
        ibat_ibus_ma: i64,
        soc: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        cap_current: i64,
        ceiling: i64,
        dt_ms: i64,
        pps_env: i64,
        target_current: i64,
        last_written_ma: i64,
        ctx: PidStepContext,
    ) -> LegacyPidOut;
    #[allow(clippy::too_many_arguments)]
    fn t_step_ctx(
        &mut self,
        cfg: &Config,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        chgtype: i64,
        cell_series: u8,
        vbat_mv: i64,
        ibat_ibus_ma: i64,
        soc: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        cap_current: i64,
        ceiling: i64,
        dt_ms: i64,
        pps_env: i64,
        target_current: i64,
        last_written_ma: i64,
        ctx: PidStepContext,
    ) -> LegacyPidOut;
    #[allow(clippy::too_many_arguments)]
    fn t_step(
        &mut self,
        cfg: &Config,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        chgtype: i64,
        cell_series: u8,
        vbat_mv: i64,
        ibat_ibus_ma: i64,
        soc: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        cap_current: i64,
        ceiling: i64,
        dt_ms: i64,
        pps_env: i64,
        target_current: i64,
        last_written_ma: i64,
    ) -> LegacyPidOut;
}

impl PidTestExt for PidState {
    #[allow(clippy::too_many_arguments)]
    fn t_step_ctx_raw(
        &mut self,
        cfg: &Config,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        chgtype: i64,
        cell_series: u8,
        vbat_mv: i64,
        ibat_ibus_ma: i64,
        soc: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        cap_current: i64,
        ceiling: i64,
        dt_ms: i64,
        pps_env: i64,
        target_current: i64,
        last_written_ma: i64,
        ctx: PidStepContext,
    ) -> LegacyPidOut {
        let series = CellSeries::from_u8(cell_series).unwrap_or(CellSeries::S2);
        let out = self.step(&RegInput {
            cfg,
            eff,
            gauge,
            proto: FastProto::from_chgtype(chgtype).unwrap_or(FastProto::Ufcs),
            series,
            vbat: CellMv(vbat_mv),
            vbus_mv: if v_high_ok { 9000 } else { 5000 },
            ibat_ibus: BusMa(ibat_ibus_ma),
            soc,
            discharging,
            v_high_ok,
            cv_only,
            cap: BusMa(cap_current),
            tfg_protect: None,
            thermal_ceil: BusMa(ceiling),
            pps_env: (pps_env > 0).then_some(BusMa(pps_env)),
            kernel_safety: ctx.kernel_safety,
            dt_ms,
            target: BusMa(target_current),
            last_written: BusMa(last_written_ma),
            cool_mode: ctx.cool_mode,
        });
        LegacyPidOut {
            adjust: out.adjust,
            should_write: out.should_write,
            target_current: out.target_current.0,
            win_voter: out.win_voter,
        }
    }
    #[allow(clippy::too_many_arguments)]
    fn t_step_ctx(
        &mut self,
        cfg: &Config,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        chgtype: i64,
        cell_series: u8,
        vbat_mv: i64,
        ibat_ibus_ma: i64,
        soc: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        cap_current: i64,
        ceiling: i64,
        dt_ms: i64,
        pps_env: i64,
        target_current: i64,
        last_written_ma: i64,
        ctx: PidStepContext,
    ) -> LegacyPidOut {
        let series = CellSeries::from_u8(cell_series).unwrap_or(CellSeries::S2);
        self.observe_dynamics(eff, gauge, series, CellMv(vbat_mv), v_high_ok, ctx.led_on);
        self.t_step_ctx_raw(
            cfg, eff, gauge, chgtype, cell_series, vbat_mv, ibat_ibus_ma, soc, discharging,
            v_high_ok, cv_only, cap_current, ceiling, dt_ms, pps_env, target_current,
            last_written_ma, ctx,
        )
    }
    #[allow(clippy::too_many_arguments)]
    fn t_step(
        &mut self,
        cfg: &Config,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        chgtype: i64,
        cell_series: u8,
        vbat_mv: i64,
        ibat_ibus_ma: i64,
        soc: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        cap_current: i64,
        ceiling: i64,
        dt_ms: i64,
        pps_env: i64,
        target_current: i64,
        last_written_ma: i64,
    ) -> LegacyPidOut {
        self.t_step_ctx(
            cfg, eff, gauge, chgtype, cell_series, vbat_mv, ibat_ibus_ma, soc, discharging,
            v_high_ok, cv_only, cap_current, ceiling, dt_ms, pps_env, target_current,
            last_written_ma, PidStepContext::default(),
        )
    }
}
use std::os::unix::fs::PermissionsExt;
use std::path::PathBuf;

fn write_fdt_u32_arr(path: &std::path::Path, vals: &[u32]) {
    if let Some(p) = path.parent() {
        fs::create_dir_all(p).unwrap();
    }
    let mut bytes = Vec::with_capacity(vals.len() * 4);
    for &v in vals {
        bytes.extend_from_slice(&v.to_be_bytes());
    }
    fs::write(path, bytes).unwrap();
}

#[derive(Clone, Copy)]
struct MockHwSpec {
    model: &'static str,
    soc: &'static str,
    series: u32,
    ufcs_sw_vbat: u32,
    pps_sw_vbat: u32,
    pps_nh_vbat: Option<u32>,
    ufcs_cap_ma: u32,
    pps_cap_ma: u32,
    vooc_max_w: u32,
    over_high_temp: u32,
}

fn clear_mock_dt_and_caches(env: &SysEnv) {
    let _ = fs::remove_dir_all(&env.dt_root);
    fs::create_dir_all(&env.dt_root).unwrap();
    for f in [
        env.batt_num_cache_file(),
        env.dt_chg_fv_cache_file(),
        env.soc_vendor_cache_file(),
        env.voocphy_support_cache_file(),
        env.ufcs_pr_cache_file(),
    ] {
        let _ = fs::remove_file(f);
    }
    if let Some(common_dir) = env.adp_file.parent() {
        let _ = fs::remove_file(common_dir.join("device_power"));
    }
    if env.vot_dir.join("UFCS_CURR").is_dir() {
        let _ = fs::write(
            env.vot_dir.join("UFCS_CURR/status"),
            "UFCS_CURR: ADAPTER_IMAX_VOTER: en=1, v=9100\nUFCS_CURR: effective=9100\n",
        );
    }
    if env.vot_dir.join("PPS_CURR").is_dir() {
        let _ = fs::write(
            env.vot_dir.join("PPS_CURR/status"),
            "PPS_CURR: effective=0\n",
        );
    }
}

fn configure_mock_hw(env: &SysEnv, spec: MockHwSpec) {
    clear_mock_dt_and_caches(env);
    fs::write(env.device_model_cache_file(), format!("{}\n", spec.model)).unwrap();
    fs::write(env.soc_vendor_cache_file(), format!("{}\n", spec.soc)).unwrap();
    write_fdt_u32_arr(
        &env.dt_root
            .join("soc/qcom,pmic_glink/qcom,battery_charger/oplus,batt_num"),
        &[spec.series],
    );
    write_fdt_u32_arr(
        &env.dt_root
            .join("soc/oplus,ufcs_charge/oplus,ufcs_full_normal_sw_vbat"),
        &[spec.ufcs_sw_vbat],
    );
    write_fdt_u32_arr(
        &env.dt_root.join("soc/oplus,ufcs_charge/oplus,curr_max_ma"),
        &[spec.ufcs_cap_ma],
    );
    write_fdt_u32_arr(
        &env.dt_root
            .join("soc/oplus,ufcs_charge/ufcs_charge_third_strategy/oplus,temp_range"),
        &[0, 50, 120, 160, 210, 350, 440, spec.over_high_temp],
    );
    write_fdt_u32_arr(
        &env.dt_root
            .join("soc/oplus,pps_charge/oplus,pps_full_normal_sw_vbat_third"),
        &[spec.pps_sw_vbat],
    );
    write_fdt_u32_arr(
        &env.dt_root.join("soc/oplus,pps_charge/oplus,curr_max_ma"),
        &[spec.pps_cap_ma],
    );
    if let Some(nh) = spec.pps_nh_vbat {
        write_fdt_u32_arr(
            &env.dt_root.join(
                "soc/oplus,pps_charge/pps_charge_third_strategy/strategy_soc_range_min/strategy_temp_normal_high",
            ),
            &[11000, nh - 20, 5000, 0, 0, 11000, nh, 1000, 1, 0],
        );
    }
    write_fdt_u32_arr(
        &env.dt_root.join("soc/oplus,vooc/oplus,vooc_power_max_w"),
        &[spec.vooc_max_w],
    );
    if let Some(common_dir) = env.adp_file.parent() {
        fs::write(
            common_dir.join("device_power"),
            format!("{}\n", spec.vooc_max_w * 1000),
        )
        .unwrap();
    }
    if env.vot_dir.join("UFCS_CURR").is_dir() {
        fs::write(
            env.vot_dir.join("UFCS_CURR/status"),
            format!(
                "UFCS_CURR: MAX_VOTER: en=1, v={}\nUFCS_CURR: ADAPTER_IMAX_VOTER: en=1, v=9100\nUFCS_CURR: effective={}\n",
                spec.ufcs_cap_ma,
                spec.ufcs_cap_ma.min(9100)
            ),
        )
        .unwrap();
    }
    if env.vot_dir.join("PPS_CURR").is_dir() {
        fs::write(
            env.vot_dir.join("PPS_CURR/status"),
            format!(
                "PPS_CURR: MAX_VOTER: en=1, v={}\nPPS_CURR: effective={}\n",
                spec.pps_cap_ma, spec.pps_cap_ma
            ),
        )
        .unwrap();
    }
}

const OP13_HW: MockHwSpec = MockHwSpec {
    model: "PJZ110",
    soc: "qcom",
    series: 2,
    ufcs_sw_vbat: 4600,
    pps_sw_vbat: 4500,
    pps_nh_vbat: None,
    ufcs_cap_ma: 9100,
    pps_cap_ma: 5000,
    vooc_max_w: 100,
    over_high_temp: 510,
};

const PJD110_HW: MockHwSpec = MockHwSpec {
    model: "PJD110",
    soc: "qcom",
    series: 2,
    ufcs_sw_vbat: 4470,
    pps_sw_vbat: 4470,
    pps_nh_vbat: Some(4470),
    ufcs_cap_ma: 3000,
    pps_cap_ma: 3000,
    vooc_max_w: 100,
    over_high_temp: 510,
};

const PLG110_HW: MockHwSpec = MockHwSpec {
    model: "PLG110",
    soc: "mt6993",
    series: 1,
    ufcs_sw_vbat: 4550,
    pps_sw_vbat: 4500,
    pps_nh_vbat: Some(4480),
    ufcs_cap_ma: 7300,
    pps_cap_ma: 5000,
    vooc_max_w: 80,
    over_high_temp: 500,
};

const PMB110_HW: MockHwSpec = MockHwSpec {
    model: "PMB110",
    soc: "mt6993",
    series: 2,
    ufcs_sw_vbat: 4570,
    pps_sw_vbat: 4570,
    pps_nh_vbat: Some(4570),
    ufcs_cap_ma: 10950,
    pps_cap_ma: 5000,
    vooc_max_w: 120,
    over_high_temp: 500,
};

const PKG110_HW: MockHwSpec = MockHwSpec {
    model: "PKG110",
    soc: "qcom",
    series: 1,
    ufcs_sw_vbat: 4550,
    pps_sw_vbat: 4500,
    pps_nh_vbat: None,
    ufcs_cap_ma: 3000,
    pps_cap_ma: 5000,
    vooc_max_w: 80,
    over_high_temp: 510,
};

const PKX110_HW: MockHwSpec = MockHwSpec {
    model: "PKX110",
    soc: "qcom",
    series: 1,
    ufcs_sw_vbat: 4550,
    pps_sw_vbat: 4500,
    pps_nh_vbat: None,
    ufcs_cap_ma: 7300,
    pps_cap_ma: 5000,
    vooc_max_w: 80,
    over_high_temp: 510,
};

const PKB110_HW: MockHwSpec = MockHwSpec {
    model: "PKB110",
    soc: "mt6991",
    series: 1,
    ufcs_sw_vbat: 4500,
    pps_sw_vbat: 4500,
    pps_nh_vbat: None,
    ufcs_cap_ma: 4000,
    pps_cap_ma: 5000,
    vooc_max_w: 80,
    over_high_temp: 510,
};

fn make_temp_env(name: &str) -> (PathBuf, SysEnv) {
    let base = std::env::temp_dir().join(format!(
        "cvchg_op13_test_{}_{}",
        name,
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&base);
    let mod_dir = base.join("mod");
    let log_dir = mod_dir.join("logs");
    let vot_dir = base.join("vot");
    let batt_dir = base.join("batt");
    let common_dir = base.join("common");
    let param_dir = base.join("params");
    let thermal_dir = base.join("thermal");
    let export_dir = base.join("export");
    let ps_batt_dir = base.join("ps_batt");
    let dt_root = base.join("dt");
    let osrelease_file = base.join("osrelease");
    fs::create_dir_all(&log_dir).unwrap();
    fs::create_dir_all(&batt_dir).unwrap();
    fs::create_dir_all(&common_dir).unwrap();
    fs::create_dir_all(&param_dir).unwrap();
    fs::create_dir_all(thermal_dir.join("thermal_zone42")).unwrap();
    fs::create_dir_all(&export_dir).unwrap();
    fs::create_dir_all(&ps_batt_dir).unwrap();
    fs::create_dir_all(&dt_root).unwrap();
    fs::write(ps_batt_dir.join("voltage_max_design"), "9000000\n").unwrap();
    fs::write(
        &osrelease_file,
        "6.6.118-android15-8-gb1422e39c313-abogki552867473-4k\n",
    )
    .unwrap();
    fs::write(log_dir.join(".device_model"), "PJZ110\n").unwrap();

    for &v in VOT_NODES
        .iter()
        .chain(["PLC_FORCE_BUCK", "WIRED_CHARGING_DISABLE"].iter())
    {
        let vd = vot_dir.join(v);
        fs::create_dir_all(&vd).unwrap();
        fs::write(vd.join("force_active"), "0\n").unwrap();
        fs::write(vd.join("force_val"), "0\n").unwrap();
        fs::write(vd.join("status"), format!("{}: effective=0\n", v)).unwrap();
    }
    fs::write(
        vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: ADAPTER_IMAX_VOTER: en=1, v=9100\nUFCS_CURR: effective=9100\n",
    )
    .unwrap();
    fs::write(batt_dir.join("mmi_charging_enable"), "1\n").unwrap();
    fs::write(
        batt_dir.join("battery_log_head"),
        ",batt_temp,shell_temp,vbat_mv,vbat_min_mv,ibat_ma,batt_soc,ui_soc,wired_online,charge_type,notify_code,wired_ibus_ma,wired_vbus_mv,smooth_soc,led_on,fv_mv,fcc_ma,wired_icl_ma,mmi_chg,batt_soh,batt_rm,batt_fcc\n",
    )
    .unwrap();
    fs::write(
        batt_dir.join("battery_log_content"),
        ",385,372,4420,4418,-6800,62,64,1,15,0,3400,10800,64,1,4560,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    fs::write(common_dir.join("adapter_power"), "100000\n").unwrap();
    fs::write(common_dir.join("cpa_power"), "100000\n").unwrap();
    fs::write(common_dir.join("plc"), "status=2\n").unwrap();
    fs::write(common_dir.join("usb_online"), "1\n").unwrap();
    fs::write(thermal_dir.join("thermal_zone42/type"), "shell_back\n").unwrap();
    fs::write(thermal_dir.join("thermal_zone42/emul_temp"), "0\n").unwrap();
    fs::write(thermal_dir.join("thermal_zone42/temp"), "37200\n").unwrap();
    fs::write(base.join("modules"), "cvchg 45056 0 - Live 0x0\n").unwrap();
    fs::write(param_dir.join("full_hook"), "N\n").unwrap();
    fs::write(param_dir.join("ladder_hook"), "N\n").unwrap();
    fs::write(param_dir.join("warm_hook"), "0\n").unwrap();
    fs::write(param_dir.join("pdo_hook"), "N\n").unwrap();
    fs::write(param_dir.join("puc_stat"), "10 2 1 0 1 888 0 0\n").unwrap();
    fs::write(param_dir.join("full_stat"), "50 3 1\n").unwrap();
    fs::write(param_dir.join("warm_stat"), "1 1 1 440 1 0 0 0 20 2 0\n").unwrap();
    fs::write(param_dir.join("pdo_stat"), "1 456 24 0 10880 1 0 0 0\n").unwrap();
    fs::write(
        mod_dir.join("module.prop"),
        "id=cvchg\nversion=v2.1.0\nversionCode=110\n",
    )
    .unwrap();

    let env = SysEnv {
        conf_path: mod_dir.join("cvchg.conf"),
        mod_dir,
        log_dir,
        vot_dir,
        batt_dir: batt_dir.clone(),
        adp_file: common_dir.join("adapter_power"),
        cpa_file: common_dir.join("cpa_power"),
        mmi_file: batt_dir.join("mmi_charging_enable"),
        head_file: batt_dir.join("battery_log_head"),
        content_file: batt_dir.join("battery_log_content"),
        cvchg_param_dir: param_dir,
        usb_online_file: common_dir.join("usb_online"),
        plc_file: common_dir.join("plc"),
        thermal_root: thermal_dir,
        proc_modules: base.join("modules"),
        export_dir,
        ps_batt_dir,
        dt_root,
        osrelease_file,
        dry_run: false,
        env_overrides: SysEnvOverrides::all(),
    };
    configure_mock_hw(&env, OP13_HW);
    assert!(conf_write_default(&env, false));
    (base, env)
}

#[test]
fn test_local_timezone_parser_and_civil_conversion() {
    assert_eq!(parse_tz_offset_hhmm("+0800"), Some(28800));
    assert_eq!(parse_tz_offset_hhmm("-0530"), Some(-19800));
    assert_eq!(parse_tz_offset_hhmm("+0000"), Some(0));
    assert_eq!(parse_tz_offset_hhmm("UTC"), None);
    assert_eq!(parse_tz_offset_hhmm("+1500"), None);
    assert_eq!(parse_tz_offset_hhmm("+0860"), None);

    // 2026-01-01 00:30:00 UTC -> 2026-01-01 08:30:00 UTC+8
    let ts = 1767227400u64;
    assert_eq!(unix_to_civil_with_offset(ts, 0), (2026, 1, 1, 0, 30, 0));
    assert_eq!(
        unix_to_civil_with_offset(ts, 28800),
        (2026, 1, 1, 8, 30, 0)
    );
    // 2026-01-01 00:30:00 UTC -> 2025-12-31 19:30:00 UTC-5
    assert_eq!(
        unix_to_civil_with_offset(ts, -18000),
        (2025, 12, 31, 19, 30, 0)
    );
}

#[test]
fn test_op13_power_cap_100w_150w_ufcs_and_55w_pps() {
    assert_eq!(cap_from_power(100_000), 9100);
    assert_eq!(cap_from_power(120_000), 10909);
    assert_eq!(cap_from_power(150_000), 13636);
    assert_eq!(cap_from_power(55_000), 5000);

    let ufcs_100 = cap_for_proto_with_imax(15, 100_000, 100_000, 13700, 5000, 9100).unwrap();
    assert_eq!(ufcs_100.cap_ma, 9100);
    // >100W head with stale 9100 DT cap: ignored so 150W isn't pinned at 9100
    let ufcs_150 = cap_for_proto_with_imax(15, 150_000, 150_000, 13700, 5000, 9100).unwrap();
    assert_eq!(ufcs_150.cap_ma, 13636);
    // 55W PPS capped by PPS_CAP_MAX=5000
    let pps = cap_for_proto_with_imax(8, 65_000, 55_000, 13700, 5000, 0).unwrap();
    assert_eq!(pps.cap_ma, 5000);
    // Low-UFCS / high-PPS devices (e.g. PKG110 UFCS_CAP_MAX=3000, Find X8 UFCS_CAP_MAX=4000):
    // PPS_CAP_MAX must NOT be clamped down by UFCS_CAP_MAX
    let pps_pkg = cap_for_proto_with_imax(8, 55_000, 55_000, 3000, 5000, 0).unwrap();
    assert_eq!(pps_pkg.cap_ma, 5000);
    let pps_fx8 = cap_for_proto_with_imax(8, 55_000, 55_000, 4000, 5000, 0).unwrap();
    assert_eq!(pps_fx8.cap_ma, 5000);
    // Explicit PPS_CAP_MAX=3000 still caps PPS; 6000mA decoupled ceiling supports 65W/67W PPS;
    // pps_cap_max<=0 falls back to ufcs_cap_max.min(6000)
    let pps_3k = cap_for_proto_with_imax(8, 55_000, 55_000, 9100, 3000, 0).unwrap();
    assert_eq!(pps_3k.cap_ma, 3000);
    let pps_65w = cap_for_proto_with_imax(8, 65_000, 65_000, 3000, 6000, 0).unwrap();
    assert_eq!(pps_65w.cap_ma, 5909);
    let pps_6k = cap_for_proto_with_imax(8, 100_000, 100_000, 3000, 6000, 0).unwrap();
    assert_eq!(pps_6k.cap_ma, 6000);
    let pps_over = cap_for_proto_with_imax(8, 100_000, 100_000, 9100, 7000, 0).unwrap();
    assert_eq!(pps_over.cap_ma, 6000);
    let pps_fb = cap_for_proto_with_imax(8, 55_000, 55_000, 3000, 0, 0).unwrap();
    assert_eq!(pps_fb.cap_ma, 3000);
}

#[test]
fn test_op13_defaults_and_comment_preserving_update() {
    let (base, env) = make_temp_env("cfg");
    let cfg = Config::parse_file(&env.conf_path);
    assert!(cfg.validate().is_ok());
    // OnePlus 13 defaults: full_hook enabled by default
    assert_eq!(cfg.full_hook_enable, 1);
    assert_eq!(cfg.ladder_hook_enable, 1);

    // All protocols disabled rejected
    let mut bad = cfg.clone();
    bad.ufcs_enable = 0;
    bad.vooc_enable = 0;
    bad.pps_enable = 0;
    assert_eq!(bad.validate().unwrap_err().code, "all_protocols_disabled");
    assert!(!bad.enforce_protocol_safety());
    assert_eq!(bad.pps_enable, 1);

    // PPS setpoint > 4490 without ladder hook rejected; sanitize clamps to 4480mV on OP13
    let mut bad2 = cfg.clone();
    bad2.ladder_hook_enable = 0;
    bad2.pps_setpoint = 4550;
    assert_eq!(bad2.validate().unwrap_err().code, "pps_sp_needs_ladder");
    bad2.sanitize();
    assert_eq!(bad2.pps_setpoint, 4480);

    // Comment-preserving in-place update
    assert!(conf_update_keys(
        &env,
        &[
            "THERMAL_TARGET=435".to_string(),
            "BYPASS_FORCE_BUCK=1".to_string()
        ],
        false
    ));
    let txt = fs::read_to_string(&env.conf_path).unwrap();
    assert!(txt.contains("THERMAL_TARGET=435\n"));
    assert!(txt.contains("BYPASS_FORCE_BUCK=1\n"));
    assert!(txt.contains("# ---- 智能温控"));
    let reparsed = Config::parse_file(&env.conf_path);
    assert_eq!(reparsed.thermal_target, 435);
    assert_eq!(reparsed.bypass_force_buck, 1);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_conf_meta_sig_detects_change() {
    let (base, env) = make_temp_env("meta");
    let sig1 = file_meta_sig(&env.conf_path);
    assert!(sig1.is_some());
    assert!(conf_update_keys(
        &env,
        &["THERMAL_TARGET=430".to_string(), "CAP_MAX=9100".to_string()],
        false
    ));
    let sig2 = file_meta_sig(&env.conf_path);
    assert!(sig2.is_some());
    assert_ne!(sig1, sig2);
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_votable_idempotent_no_blind_write_storm() {
    let (base, env) = make_temp_env("idemp");
    let fa = env.vot_dir.join("UFCS_DISABLE/force_active");
    let fv = env.vot_dir.join("UFCS_DISABLE/force_val");
    // Set read-only 0444; since values are already 0/0, set_disable_node(0) must skip write & chmod
    fs::set_permissions(&fa, fs::Permissions::from_mode(0o444)).unwrap();
    fs::set_permissions(&fv, fs::Permissions::from_mode(0o444)).unwrap();
    assert!(set_disable_node(&env, "UFCS_DISABLE", 0));

    // Transition 0 -> 1 writes and leaves 0444
    assert!(set_disable_node(&env, "UFCS_DISABLE", 1));
    assert_eq!(fs::read_to_string(&fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&fv).unwrap().trim(), "1");
    assert_eq!(fs::metadata(&fa).unwrap().permissions().mode() & 0o777, 0o444);

    // clear_all_forces resets UFCS_DISABLE back to 0/0 while respecting keep_chg_disable
    assert!(set_disable_node(&env, "CHG_DISABLE", 1));
    clear_all_forces(&env, true);
    assert_eq!(fs::read_to_string(&fa).unwrap().trim(), "0");
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("CHG_DISABLE/force_active"))
            .unwrap()
            .trim(),
        "1"
    );
    clear_all_forces(&env, false);
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("CHG_DISABLE/force_active"))
            .unwrap()
            .trim(),
        "0"
    );
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_shell_back_tz_cache_and_invalidation() {
    let (base, env) = make_temp_env("tzcache");
    let tz1 = find_shell_back_tz(&env).unwrap();
    assert!(tz1.ends_with("thermal_zone42"));
    assert!(env.shell_back_cache_file().is_file());

    // Second lookup uses cache and validates type
    let tz2 = find_shell_back_tz(&env).unwrap();
    assert_eq!(tz1, tz2);

    // Invalidate zone42 type and add zone99 -> cache self-heals
    fs::write(tz1.join("type"), "other_zone\n").unwrap();
    let z99 = env.thermal_root.join("thermal_zone99");
    fs::create_dir_all(&z99).unwrap();
    fs::write(z99.join("type"), "shell_back\n").unwrap();
    fs::write(z99.join("emul_temp"), "0\n").unwrap();
    let tz3 = find_shell_back_tz(&env).unwrap();
    assert!(tz3.ends_with("thermal_zone99"));
    assert_eq!(
        fs::read_to_string(env.shell_back_cache_file())
            .unwrap()
            .trim(),
        tz3.to_string_lossy()
    );
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_insmod_crash_loop_guard() {
    let (base, env) = make_temp_env("koguard");
    let ko = env.mod_dir.join("bin/cvchg.ko");
    fs::create_dir_all(ko.parent().unwrap()).unwrap();
    fs::write(&ko, b"fake-ko-v1").unwrap();
    let guard = env.ko_guard_file();

    let sig1 = ko_guard_signature(&ko, "6.6.118-op13");
    assert!(!should_skip_insmod(&guard, &sig1));

    // Simulate panic before insmod returned
    fs::write(&guard, format!("{}\n", sig1)).unwrap();
    assert!(should_skip_insmod(&guard, &sig1));

    // After kernel OTA or module update, signature changes -> retries insmod
    let sig_new_kernel = ko_guard_signature(&ko, "6.6.119-op13");
    assert!(!should_skip_insmod(&guard, &sig_new_kernel));
    fs::write(&ko, b"fake-ko-v2-longer").unwrap();
    let sig_new_ko = ko_guard_signature(&ko, "6.6.118-op13");
    assert!(!should_skip_insmod(&guard, &sig_new_ko));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_plc_bypass_detection_sysfs_and_voter_fallback() {
    let (base, env) = make_temp_env("plc");
    assert_eq!(plc_bypass_status(&env), (false, "2".to_string()));
    fs::write(&env.plc_file, "status=3\n").unwrap();
    assert_eq!(plc_bypass_status(&env), (true, "3".to_string()));
    fs::write(&env.plc_file, "status=4\n").unwrap();
    assert_eq!(plc_bypass_status(&env), (true, "4".to_string()));
    fs::remove_file(&env.plc_file).unwrap();
    fs::write(
        env.vot_dir.join("WIRED_CHARGING_DISABLE/status"),
        "WIRED_CHARGING_DISABLE: PLC_VOTER: en=1, v=1\n",
    )
    .unwrap();
    assert_eq!(plc_bypass_status(&env), (true, "voter".to_string()));
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_thermal_velocity_pi_control() {
    let mut th = ThermalState::default();
    let mk = |temp: i64, now_ms: u64| ThermalInput {
        temp: Temp01C(temp),
        cap: BusMa(9100),
        floor: BusMa(910),
        target: Temp01C(450),
        now_ms,
        cv_only: false,
        discharging: false,
        v_high_ok: true,
        ibat_ibus: BusMa(6000),
        bypass_anti_windup: false,
    };
    let c1 = th.step(mk(380, 10_000));
    assert_eq!(c1, BusMa(9100));
    for step in 1..=5 {
        let ts = 10_000 + step * 5000;
        let temp = 380 + (step as i64) * 17; // 397..465
        th.step(mk(temp, ts));
    }
    assert!(th.ceil < 9100, "thermal ceiling must derate on overheat");
    assert!(th.pred >= 465, "predicted temp must extrapolate upward only");
}

#[test]
fn test_pid_and_pps_envelope_and_thresholds() {
    let cfg = Config::default();
    let eff_pps = compute_eff_thresholds(&cfg, 8);
    assert_eq!(eff_pps.setpoint, 4550);
    assert_eq!(eff_pps.ladder_mv, 4565);

    let eff_ufcs = compute_eff_thresholds(&cfg, 15);
    assert_eq!(eff_ufcs.setpoint, 4560);
    assert_eq!(eff_ufcs.ladder_mv, 4570);

    let mut g = GaugeTracker::default();
    g.update(4535, 3200, 1000);
    g.update(4548, 3200, 2000); // fresh, dv=+13 >= 10, 4548+13 >= 4550 -> pre-brake
    let env_ma = compute_pps_envelope(&eff_pps, &g, 8, 4548, 3200, 80, false, true);
    assert_eq!(env_ma, 2950);

    let mut pid = PidState::default();
    let out = pid.t_step(
        &cfg, &eff_pps, &g, 8, 2, 4548, 3200, 80, false, true, false, 5000, 5000, 1000,
        env_ma, 3500, 3500,
    );
    assert!(out.target_current <= env_ma);
    assert!(out.should_write);
}

#[test]
fn test_netlink_uevent_matcher_and_csv_validator() {
    let pkt = b"change@/devices/platform/usb\0ACTION=change\0SUBSYSTEM=power_supply\0POWER_SUPPLY_ONLINE=1\0";
    assert!(uevent_is_power_supply(pkt));
    let other = b"change@/devices/virtual/thermal\0SUBSYSTEM=thermal\0";
    assert!(!uevent_is_power_supply(other));

    assert!(validate_csv_name("cvchg-run-1700000000.csv"));
    assert!(validate_csv_name("cvchg-run-1700000000.csv.gz"));
    assert!(!validate_csv_name("../cvchg-run-1.csv"));
    assert!(!validate_csv_name("cvchg-run-abc.csv"));
}

#[test]
fn test_webui_end_to_end_all_commands() {
    let (base, env) = make_temp_env("webui");
    let blog = read_battery_log(&env).unwrap();
    assert_eq!(blog.vbat_mv, 4420);
    assert_eq!(blog.ibat_ma, 6800);
    assert!(!blog.discharging);
    assert_eq!(blog.charge_type, 15);
    assert_eq!(blog.batt_fcc, 5900);

    // status
    let (rc, out) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(out.contains("RESULT=ok\n"));
    assert!(out.contains("DYN_CAP=9100\n"));
    assert!(out.contains("PACK_MW=60112\n"));
    assert!(out.contains("CFG_FULL_HOOK_ENABLE=1\n"));
    assert!(out.contains("PDO_STAT=1 456 24 0 10880 1 0 0 0\n"));

    // nodes & diag & logs
    let (rc, nodes) = dispatch_webui(&env, &["nodes".into()]);
    assert_eq!(rc, 0);
    assert!(nodes.contains("MMI=1\n"));
    assert!(nodes.contains("FAV=UFCS_CURR|0|0\n"));

    let (rc, logs) = dispatch_webui(&env, &["logs".into(), "50".into()]);
    assert_eq!(rc, 0);
    assert!(logs.contains("(暂无日志)"));

    // set_conf (protocol + bypass buck atomically synced under conf_lock)
    let (rc, out) = dispatch_webui(
        &env,
        &[
            "set_conf".into(),
            "THERMAL_TARGET=440".into(),
            "PPS_ENABLE=0".into(),
            "BYPASS_FORCE_BUCK=1".into(),
        ],
    );
    assert_eq!(rc, 0);
    assert!(out.contains("RESULT=ok\n"));
    assert!(out.contains("REPLUG_REQUIRED=1\n"));
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("PPS_DISABLE/force_val"))
            .unwrap()
            .trim(),
        "1"
    );
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("PLC_FORCE_BUCK/force_active"))
            .unwrap()
            .trim(),
        "1"
    );

    // set_hook rejects direct enable (=1), allows emergency disable (=0) & reset (=1)
    let (rc, out) = dispatch_webui(&env, &["set_hook".into(), "full".into(), "1".into()]);
    assert_eq!(rc, 1);
    assert!(out.contains("CODE=use_set_conf"));
    let (rc, _) = dispatch_webui(&env, &["set_hook".into(), "full".into(), "0".into()]);
    assert_eq!(rc, 0);

    // Write a 200-row CSV and verify diag, csv_read downsampling, export, csv_delete
    let csv_name = "cvchg-run-1735000000.csv";
    let mut csv_buf =
        String::from("epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n");
    for i in 0..200 {
        let ts = 1735000000 + i * 5;
        let soc = 20 + (i * 60 / 200);
        let vbat = 4200 + i;
        let ibat = 8000 - i * 20;
        let note = if i == 100 {
            "CV_ONLY"
        } else {
            "adj=1 err=20 int=5"
        };
        csv_buf.push_str(&format!(
            "{}.000000000,{},{},{},{},10800,15,{},{}\n",
            ts,
            soc,
            vbat,
            ibat,
            380 + (i / 10),
            ibat,
            note
        ));
    }
    fs::write(env.log_dir.join(csv_name), &csv_buf).unwrap();

    let (rc, diag) = dispatch_webui(&env, &["diag".into()]);
    assert_eq!(rc, 0);
    assert!(diag.contains(&format!("CSV={}|200\n", csv_name)));

    let (rc, out) = dispatch_webui(&env, &["csv_read".into(), csv_name.into()]);
    assert_eq!(rc, 0);
    assert!(out.contains("ROWS=200\n"));
    assert!(out.contains("CV_ONLY_SOC=50\n"));
    let body = out.split("---BEGIN---\n").nth(1).unwrap();
    assert_eq!(body.lines().count(), 160);

    let (rc, exp) = dispatch_webui(&env, &["export".into(), "csv".into(), csv_name.into()]);
    assert_eq!(rc, 0);
    assert!(exp.contains("RESULT=ok\n"));
    assert!(env.export_dir.join(csv_name).is_file());

    let (rc, out) = dispatch_webui(&env, &["csv_delete".into(), csv_name.into()]);
    assert_eq!(rc, 0);
    assert!(out.contains("RESULT=ok\n"));
    assert!(!env.log_dir.join(csv_name).exists());

    // Write a 1-row unengaged CSV and a 3-row valid CSV; csv_prune_empty only deletes the 1-row file
    let empty_csv = "cvchg-run-1735000001.csv";
    let valid_csv = "cvchg-run-1735000002.csv";
    fs::write(
        env.log_dir.join(empty_csv),
        "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n1735000001.0,init,,,,,,,,start\n",
    )
    .unwrap();
    fs::write(
        env.log_dir.join(valid_csv),
        "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n1735000002.0,init,,,,,,,,start\n1735000007.0,50,4200,3000,360,9000,15,3000,\n1735000012.0,50,4205,3000,361,9000,15,3000,\n",
    )
    .unwrap();
    let (rc, out) = dispatch_webui(&env, &["csv_prune_empty".into()]);
    assert_eq!(rc, 0);
    assert!(out.contains("DELETED=1\n"));
    assert!(!env.log_dir.join(empty_csv).exists());
    assert!(env.log_dir.join(valid_csv).is_file());
    let _ = fs::remove_file(env.log_dir.join(valid_csv));

    // reset_conf restores defaults & releases protocol disables
    let (rc, out) = dispatch_webui(&env, &["reset_conf".into()]);
    assert_eq!(rc, 0);
    assert!(out.contains("RESULT=ok\n"));
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("PPS_DISABLE/force_active"))
            .unwrap()
            .trim(),
        "0"
    );

    // clear_forces & unknown_cmd
    let (rc, _) = dispatch_webui(&env, &["clear_forces".into()]);
    assert_eq!(rc, 0);
    let (rc, out) = dispatch_webui(&env, &["nonexistent".into()]);
    assert_eq!(rc, 1);
    assert!(out.contains("CODE=unknown_cmd"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_other_service_excludes_ancestors_and_descendants() {
    let mut ppid = HashMap::new();
    ppid.insert(100, 1);
    ppid.insert(200, 100);
    ppid.insert(300, 200);
    assert!(!has_other_service_in_tree(300, &[200], &ppid));
    ppid.insert(301, 300);
    assert!(!has_other_service_in_tree(300, &[200, 301], &ppid));
    ppid.insert(400, 1);
    assert!(has_other_service_in_tree(300, &[200, 400], &ppid));
}

#[test]
fn test_classify_module_argv_and_trailing_slash() {
    assert_eq!(
        normalize_dir(PathBuf::from("/data/adb/modules/cvchg/")),
        PathBuf::from("/data/adb/modules/cvchg")
    );
    assert_eq!(normalize_dir(PathBuf::from("/")), PathBuf::from("/"));

    let md = "/data/adb/modules/cvchg/";
    assert_eq!(
        classify_module_argv(
            md,
            &[
                "/data/adb/modules/cvchg/bin/cvchg".into(),
                "service".into()
            ]
        ),
        Some("service")
    );
    assert_eq!(
        classify_module_argv(
            md,
            &["/data/adb/modules/cvchg/bin/cvchg".into(), "run".into()]
        ),
        Some("run")
    );
    assert_eq!(
        classify_module_argv(
            md,
            &["/data/adb/modules/cvchg/bin/cvchg".into(), "wait".into()]
        ),
        Some("wait")
    );
    assert_eq!(
        classify_module_argv(
            md,
            &[
                "/data/adb/modules/cvchg/bin/cvchg".into(),
                "service-daemon".into()
            ]
        ),
        None
    );
    assert_eq!(
        classify_module_argv(
            md,
            &[
                "/data/adb/modules/cvchg/bin/cvchg".into(),
                "webui".into(),
                "status".into()
            ]
        ),
        None
    );
    assert_eq!(
        classify_module_argv(
            md,
            &["sh".into(), "/data/adb/modules/cvchg/service.sh".into()]
        ),
        Some("service")
    );
    assert_eq!(
        classify_module_argv(
            md,
            &[
                "sh".into(),
                "-c".into(),
                "ps | grep /data/adb/modules/cvchg/service.sh".into()
            ]
        ),
        None
    );
}

#[test]
fn test_vbat_sanity_guard_and_op13_pps_no_ko_clamp() {
    assert!(is_valid_cell_vbat_mv(4420));
    assert!(!is_valid_cell_vbat_mv(8840));
    assert!(!is_valid_cell_vbat_mv(4420000));
    assert!(!is_valid_cell_vbat_mv(0));

    let cfg = Config::default(); // PPS_SETPOINT=4550
    let with_ko = compute_eff_thresholds_with_ladder(&cfg, 8, true);
    assert_eq!(with_ko.setpoint, 4550);
    let without_ko = compute_eff_thresholds_with_ladder(&cfg, 8, false);
    assert_eq!(without_ko.setpoint, PPS_SAFE_CLAMP_NO_LADDER_MV);
    assert_eq!(without_ko.setpoint, 4480);
    // UFCS stays untouched at 4560mV
    let ufcs_without_ko = compute_eff_thresholds_with_ladder(&cfg, 15, false);
    assert_eq!(ufcs_without_ko.setpoint, 4560);
}

#[test]
fn test_kmi_key_parsing_all_gki_generations() {
    assert_eq!(
        parse_kmi_key("6.6.118-android15-8-gb1422e39c313-abogki552867473-4k").as_deref(),
        Some("6.6-android15-8-4k")
    );
    assert_eq!(
        parse_kmi_key("6.12.69-android16-6-o-gd49c9d7602d2-4k").as_deref(),
        Some("6.12-android16-6-4k")
    );
    assert_eq!(
        parse_kmi_key("6.12.38-android16-5-ga8f88ad96df3-ab13929693-4k").as_deref(),
        Some("6.12-android16-5-4k")
    );
    assert_eq!(
        parse_kmi_key("6.1.141-android14-11-o-g46428f7c0bc7").as_deref(),
        Some("6.1-android14-11-4k")
    );
    assert_eq!(
        parse_kmi_key("6.18.21-android17-5-gf957accaf563-ab15926176-4k").as_deref(),
        Some("6.18-android17-5-4k")
    );
    assert_eq!(
        parse_kmi_key("6.12.69-android16-6-g12345-16k").as_deref(),
        Some("6.12-android16-6-16k")
    );
    assert_eq!(parse_kmi_key("6.6.118-custom-kernel"), None);
}

#[test]
fn test_multi_kmi_ko_routing_and_cross_major_guard() {
    let (base, env) = make_temp_env("ko_routing");
    let ko_dir = env.mod_dir.join("bin/ko");
    fs::create_dir_all(&ko_dir).unwrap();

    let k66 = ko_dir.join("6.6-android15-8-4k.ko");
    let k612 = ko_dir.join("6.12-android16-6-4k.ko");
    fs::write(&k66, b"dummy66").unwrap();
    fs::write(&k612, b"dummy612").unwrap();

    assert_eq!(
        select_ko_for_kernel(&env.mod_dir, "6.6.118-android15-8-gabc-4k"),
        KoSelection::MatchedKmi {
            path: k66,
            kmi: "6.6-android15-8-4k".into()
        }
    );
    assert_eq!(
        select_ko_for_kernel(&env.mod_dir, "6.12.69-android16-6-gdef-4k"),
        KoSelection::MatchedKmi {
            path: k612,
            kmi: "6.12-android16-6-4k".into()
        }
    );
    assert_eq!(
        select_ko_for_kernel(&env.mod_dir, "6.12.38-android16-5-gxyz-4k"),
        KoSelection::NoneAvailable {
            kmi: Some("6.12-android16-5-4k".into())
        }
    );

    // If real built 6.6 cvchg.ko is present in repo, verify cross-major rejection on 6.12
    let repo_ko = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("产物/cvchg/bin/cvchg.ko");
    if repo_ko.is_file() {
        fs::copy(&repo_ko, env.mod_dir.join("bin/cvchg.ko")).unwrap();
        let sel = select_ko_for_kernel(&env.mod_dir, "6.12.69-android16-5-gdef-4k");
        assert!(
            matches!(
                sel,
                KoSelection::MajorMismatch {
                    ref ko_ver,
                    ref kernel_ver,
                    ..
                } if ko_ver == "6.6" && kernel_ver == "6.12"
            ),
            "expected MajorMismatch, got {:?}",
            sel
        );
        let crcs = parse_ko_modversions(&fs::read(&repo_ko).unwrap());
        assert!(
            crcs.iter().any(|(n, c)| n == "module_layout" && *c != 0),
            "expected module_layout CRC from real cvchg.ko"
        );
        assert!(
            crcs.iter().any(|(n, c)| n == "register_kprobe" && *c != 0),
            "expected register_kprobe CRC from real cvchg.ko"
        );
        let syms = find_elf64_defined_symbols(
            &fs::read(&repo_ko).unwrap(),
            &["init_module", "cleanup_module", "nonexistent_symbol_xyz"],
        );
        assert_eq!(
            syms,
            vec![
                ("init_module", true),
                ("cleanup_module", true),
                ("nonexistent_symbol_xyz", false),
            ]
        );
    }
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_device_topology_fv_calibration_and_platform_gate() {
    let (base, env) = make_temp_env("device_topo");

    // 1. Auto-calibrated 2S OnePlus 13 (purely from DT + sysfs, zero built-in table)
    let d_op13 = DevicePolicy::resolve(&env, 0);
    assert_eq!(d_op13.cell_series, CellSeries::S2);
    assert_eq!(d_op13.cell_series_source, "dt");
    assert_eq!(d_op13.soc_vendor, SocVendor::Qcom);
    assert_eq!(d_op13.kmi_key, "6.6-android15-8-4k");
    assert_eq!(d_op13.fv_default, CellMv(4560));
    assert_eq!(d_op13.pps_no_ladder_clamp, CellMv(4480));
    assert_eq!(d_op13.ufcs_cap_max, BusMa(9100));
    assert_eq!(d_op13.pps_cap_max, BusMa(5000));
    assert_eq!(d_op13.vooc_max_w, 100);
    assert_eq!(d_op13.over_high_temp, Temp01C(510));
    assert!(check_platform_support(&env).is_ok());

    // 2. Unknown 2S Oplus device whose power_supply/battery/voltage_max is live single-cell 4466mV,
    //    but Device Tree `oplus,batt_num` is big-endian 2 -> MUST resolve as 2S via DT!
    clear_mock_dt_and_caches(&env);
    fs::write(env.device_model_cache_file(), "UNKNOWN2S\n").unwrap();
    let _ = fs::remove_file(env.ps_batt_dir.join("voltage_max_design"));
    fs::write(env.ps_batt_dir.join("voltage_max"), "4466000\n").unwrap();
    let dt_chg = env
        .dt_root
        .join("soc/qcom,pmic_glink/qcom,battery_charger");
    fs::create_dir_all(&dt_chg).unwrap();
    fs::write(dt_chg.join("oplus,batt_num"), [0u8, 0, 0, 2]).unwrap();
    assert_eq!(probe_cell_series_from_ps(&env.ps_batt_dir), None);
    assert_eq!(probe_cell_series_from_dt(&env).map(|(n, _)| n), Some(2));
    let d_dt2s = DevicePolicy::resolve(&env, 0);
    assert_eq!(d_dt2s.cell_series, CellSeries::S2);
    assert_eq!(d_dt2s.cell_series_source, "dt");

    // 3. Cross-generation DTBO auto-calibration spot checks (Qcom 6.1/6.6/6.12/6.18 & MTK MT6989–MT6995)
    let matrix: &[(MockHwSpec, i64, i64, i64, i64, i64)] = &[
        (MockHwSpec { model: "PJD110", soc: "qcom", series: 2, ufcs_sw_vbat: 4470, pps_sw_vbat: 4470, pps_nh_vbat: Some(4470), ufcs_cap_ma: 3000, pps_cap_ma: 3000, vooc_max_w: 100, over_high_temp: 530 }, 4470, 4450, 3000, 3000, 530),
        (MockHwSpec { model: "PLZ110", soc: "qcom", series: 1, ufcs_sw_vbat: 4550, pps_sw_vbat: 4550, pps_nh_vbat: Some(4550), ufcs_cap_ma: 9100, pps_cap_ma: 5000, vooc_max_w: 100, over_high_temp: 510 }, 4550, 4530, 9100, 5000, 510),
        (MockHwSpec { model: "PLK110", soc: "qcom", series: 2, ufcs_sw_vbat: 4570, pps_sw_vbat: 4530, pps_nh_vbat: Some(4480), ufcs_cap_ma: 10900, pps_cap_ma: 5000, vooc_max_w: 120, over_high_temp: 510 }, 4560, 4480, 10900, 5000, 510),
        (MockHwSpec { model: "PYB110", soc: "art",  series: 2, ufcs_sw_vbat: 4580, pps_sw_vbat: 4580, pps_nh_vbat: Some(4580), ufcs_cap_ma: 9100, pps_cap_ma: 5000, vooc_max_w: 100, over_high_temp: 510 }, 4560, 4550, 9100, 5000, 510),
        (MockHwSpec { model: "PHZ110", soc: "mt6989", series: 2, ufcs_sw_vbat: 4470, pps_sw_vbat: 4470, pps_nh_vbat: Some(4470), ufcs_cap_ma: 3000, pps_cap_ma: 3000, vooc_max_w: 100, over_high_temp: 510 }, 4470, 4450, 3000, 3000, 510),
        (PLG110_HW, 4550, 4480, 7300, 5000, 500),
        (PMB110_HW, 4560, 4550, 10950, 5000, 500),
        (MockHwSpec { model: "PMX110", soc: "mt6995", series: 1, ufcs_sw_vbat: 4550, pps_sw_vbat: 4550, pps_nh_vbat: Some(4550), ufcs_cap_ma: 7300, pps_cap_ma: 5000, vooc_max_w: 80, over_high_temp: 510 }, 4550, 4530, 7300, 5000, 510),
    ];
    for &(spec, want_fv, want_clamp, want_ufcs, want_pps, want_hi) in matrix {
        configure_mock_hw(&env, spec);
        let pol = DevicePolicy::resolve(&env, 0);
        assert!(pol.is_valid_voltage_hierarchy(), "model={}", spec.model);
        assert_eq!(pol.cell_series.as_u8(), spec.series as u8, "model={}", spec.model);
        assert_eq!(pol.fv_default, CellMv(want_fv), "model={}", spec.model);
        assert_eq!(pol.pps_no_ladder_clamp, CellMv(want_clamp), "model={}", spec.model);
        assert_eq!(pol.ufcs_cap_max, BusMa(want_ufcs), "model={}", spec.model);
        assert_eq!(pol.pps_cap_max, BusMa(want_pps), "model={}", spec.model);
        assert_eq!(pol.over_high_temp, Temp01C(want_hi), "model={}", spec.model);
        assert_eq!(pol.warm_target_temp, Temp01C(495), "model={}", spec.model);
        assert!(Config::default_for(&pol).validate_for(&pol).is_ok(), "model={}", spec.model);
    }

    // 4. Bare 1S Si/C device with DT oplus,batt_num=1 and 4480 mV factory FV (no DT charging nodes)
    clear_mock_dt_and_caches(&env);
    fs::write(env.device_model_cache_file(), "UNKNOWN1S\n").unwrap();
    fs::create_dir_all(&dt_chg).unwrap();
    fs::write(dt_chg.join("oplus,batt_num"), [0u8, 0, 0, 1]).unwrap();
    fs::write(
        &env.content_file,
        ",385,372,4420,4418,-6800,62,64,1,15,0,3400,10800,64,1,4480,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let d_1s = DevicePolicy::resolve(&env, 0);
    assert_eq!(d_1s.cell_series, CellSeries::S1);
    assert_eq!(d_1s.cell_series_source, "dt");
    assert_eq!(d_1s.factory_fv, Some(CellMv(4480)));
    assert_eq!(d_1s.fv_default, CellMv(4480));
    assert_eq!(d_1s.pps_no_ladder_clamp, CellMv(4460));

    let conf_1s = render_default_conf_for_policy(&d_1s);
    assert!(conf_1s.contains("SETPOINT=4480\n"));
    assert!(conf_1s.contains("FAILSAFE=4500\n"));

    // Explicit conf override forces 2S
    let d_ov = DevicePolicy::resolve(&env, 2);
    assert_eq!(d_ov.cell_series, CellSeries::S2);
    assert_eq!(d_ov.cell_series_source, "conf");

    // 5. Recon output & WebUI 1S status power calculation
    let (rc, status_out) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(status_out.contains("CELL_SERIES=1\n"));
    // 1S power = 1 * 4420 * 6800 / 1000 = 30056 mW
    assert!(status_out.contains("PACK_MW=30056\n"));

    let recon_out = run_recon(&env);
    assert!(recon_out.contains("[IDENTITY]"));
    assert!(recon_out.contains("cell_series=1 (source=dt)"));
    assert!(recon_out.contains("dt_oplus_batt_num=1"));
    assert!(recon_out.contains("[GKI_SYMBOL_CRCS]"));

    // 6. Fail-closed when core votables missing
    fs::remove_dir_all(env.vot_dir.join("FV_MAX")).unwrap();
    assert!(check_platform_support(&env).is_err());

    // 6. Android app cgroup detach detection
    assert!(!cgroup_needs_detach("4:freezer:/\n0::/\n"));
    assert!(cgroup_needs_detach(
        "4:freezer:/\n0::/uid_10321/pid_19200\n"
    ));
    assert!(cgroup_needs_detach("4:freezer:/apps/uid_10321\n0::/\n"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_ufcs_ramp_suppresses_low_v_kd_and_mid_coarse() {
    let cfg = Config::default();
    assert_eq!(cfg.ramp_coarse_below_pct, 100);
    let eff = compute_eff_thresholds(&cfg, 15);
    assert_eq!(eff.setpoint, 4560);
    assert_eq!(eff.warn, 4500);

    // 100W UFCS: normal IR voltage jump (+43mV at 4065 -> 4108mV) must NOT be killed to adj=0.
    let mut g = GaugeTracker::default();
    g.update(4065, 2059, 1000);
    g.update(4108, 2793, 2006);
    let mut pid = PidState {
        integral: 200,
        last_error: eff.setpoint - 4065,
        ..PidState::default()
    };
    let out = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4108, 2793, 48, false, true, false, 9100, 9100, 1006, 0, 3108,
        3108,
    );
    assert_eq!(out.adjust, 1);
    assert_eq!(out.target_current, 3608);
    assert!(out.should_write);

    // UFCS mid-coarse zone (eff.setpoint - 120 <= vbat < eff.warn): steps by half coarse_ma (+250mA)
    // even when target >= 85% cap (e.g. 8108 -> 8358mA) under normal steady voltage rise (4448 -> 4454mV).
    g.update(4448, 7900, 2500);
    g.update(4454, 8124, 3006);
    pid.last_error = eff.setpoint - 4448;
    let out_mid = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4454, 8124, 49, false, true, false, 9100, 9100, 1000, 0, 8108,
        8108,
    );
    assert_eq!(out_mid.adjust, 1);
    assert_eq!(out_mid.target_current, 8358);
    assert!(out_mid.should_write);

    // Near WARN_ZONE: sharp upward jump whose extrapolation crosses eff.warn (4460 + 45 >= 4500)
    // MUST re-enable full KD braking so overshoot is still prevented.
    g.update(4460, 8400, 4006);
    g.dv_mv = 45;
    pid.last_error = eff.setpoint - 4415;
    let out_brake = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4460, 8400, 50, false, true, false, 9100, 9100, 1000, 0, 8600,
        8600,
    );
    assert_eq!(out_brake.adjust, 0);
    assert_eq!(out_brake.target_current, 8600);

    // 33W UFCS (cap=3000): default 100% coarse threshold lets 2476 -> 2976 -> 3000 in 2 ticks.
    let mut g33 = GaugeTracker::default();
    g33.update(3901, 0, 1000);
    g33.update(4079, 2476, 3000);
    let mut pid33 = PidState::default();
    let o1 = pid33.t_step(
        &cfg, &eff, &g33, 15, 2, 4079, 2476, 47, false, true, false, 3000, 3000, 1000, 0, 2476,
        2476,
    );
    assert_eq!(o1.target_current, 2976);
    let o2 = pid33.t_step(
        &cfg, &eff, &g33, 15, 2, 4082, 2600, 47, false, true, false, 3000, 3000, 1000, 0,
        o1.target_current, o1.target_current,
    );
    assert_eq!(o2.target_current, 3000);
}

#[test]
fn test_pps_low_v_lookahead_hold_and_jitter_immunity() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 8);
    let mut g = GaugeTracker::default();
    g.update(3925, 171, 1000);
    g.update(3978, 1376, 3000);
    let mut pid = PidState::default();

    // Scheme C+ Zone 1 (< pre_warn = 4435mV, room-temp, non-slow): open CC ramp (pps_env == 0)
    // so screen-on load shunt can never pull PPS_CURR back; coarse step raises 1500 -> 2500mA.
    let env1 = compute_pps_envelope(&eff, &g, 8, 3978, 1376, 43, false, true);
    assert_eq!(env1, 0);
    let o1 = pid.t_step(
        &cfg, &eff, &g, 8, 2, 3978, 1376, 43, false, true, false, 5000, 5000, 1000, env1, 1500,
        1500,
    );
    assert_eq!(o1.target_current, 2500);
    assert!(o1.should_write);

    // Next 1s tick (within PPS_RAMP_SETTLE_MS=2000ms) with minor ibat downward jitter:
    // MUST hold 2500mA with no write so the kernel now_curr==target_curr VBUS stepper settles.
    g.update(3978, 1340, 4000);
    let env_jit = compute_pps_envelope(&eff, &g, 8, 3978, 1340, 43, false, true);
    assert_eq!(env_jit, 0);
    let o_jit = pid.t_step(
        &cfg, &eff, &g, 8, 2, 3978, 1340, 43, false, true, false, 5000, 5000, 1000, env_jit,
        2500, 2500,
    );
    assert_eq!(o_jit.target_current, 2500);
    assert!(!o_jit.should_write);

    // After settle window expires (2s elapsed): raises cleanly by +1000mA -> 3500mA even if
    // ibat is still lagging behind target_current (breaks screen-on shunt deadlock).
    g.update(4015, 1850, 5000);
    let env_climb = compute_pps_envelope(&eff, &g, 8, 4015, 1850, 44, false, true);
    assert_eq!(env_climb, 0);
    let o_next = pid.t_step(
        &cfg, &eff, &g, 8, 2, 4015, 1850, 44, false, true, false, 5000, 5000, 1000, env_climb,
        2500, 2500,
    );
    assert_eq!(o_next.target_current, 3500);
    assert!(o_next.should_write);

    // Thermal ceiling drop during settle hold MUST immediately clamp and write (never delayed by hold).
    g.update(4026, 1950, 6000);
    let o_th = pid.t_step(
        &cfg, &eff, &g, 8, 2, 4026, 1950, 44, false, true, false, 5000, 2200, 1000, 0, 3500,
        3500,
    );
    assert_eq!(o_th.target_current, 2200);
    assert!(o_th.should_write);
    assert_eq!(o_th.win_voter, VoteSource::Thermal);
}

#[test]
fn test_pps_high_soc_slow_mode_and_warn_safety_regression() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 8);

    // ENGAGE freshness policy: low-V/low-SOC positive current keeps freshness; high-V/high-SOC/0mA clears.
    assert!(!should_conservative_engage(&eff, 3978, 1376, 43, false));
    assert!(should_conservative_engage(&eff, 4224, 0, 80, false));
    assert!(should_conservative_engage(&eff, 4340, 1500, 50, false));
    assert!(should_conservative_engage(&eff, 4100, 1500, 75, false));
    assert!(should_conservative_engage(&eff, 4100, 1500, 40, true));

    // Entering WARN_ZONE (4495mV): ZERO hysteresis, immediately pulls target down to ibat + 250.
    let mut g = GaugeTracker::default();
    g.update(4490, 2700, 1000);
    g.update(4498, 2700, 2000);
    let env_warn = compute_pps_envelope(&eff, &g, 8, 4498, 2700, 70, false, true);
    assert_eq!(env_warn, 2950);
    let mut pid = PidState::default();
    let o_warn = pid.t_step(
        &cfg, &eff, &g, 8, 2, 4498, 2700, 70, false, true, false, 5000, 5000, 1000, env_warn,
        3050, 3050,
    );
    assert_eq!(o_warn.target_current, 2950);
    assert!(o_warn.should_write);

    // Slow-mode (5s gauge): tight +300mA low-V envelope with zero hysteresis.
    g.slow_mode = true;
    let env_slow = compute_pps_envelope(&eff, &g, 8, 4100, 2000, 45, false, true);
    assert_eq!(env_slow, 2300);
    let o_slow = pid.t_step(
        &cfg, &eff, &g, 8, 2, 4100, 2000, 45, false, true, false, 5000, 5000, 1000, env_slow,
        2400, 2400,
    );
    assert_eq!(o_slow.target_current, 2300);
    assert!(o_slow.should_write);
}

#[test]
fn test_v_high_gate_and_ir_drop_collapse_guard() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500

    // Case 1 (GT7 Pro #1): Steady at 4554mV (>= warn), then transient 5V sag + 0mA drop.
    let mut g = GaugeTracker::default();
    g.update(4554, 2766, 1000);
    g.update(4554, 2780, 2000);
    let mut pid = PidState {
        integral: 200,
        last_error: eff.setpoint - 4554,
        ..PidState::default()
    };
    let o0 = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4554, 2780, 57, false, true, false, 10909, 10909, 200, 0, 2955,
        2955,
    );
    assert!(pid.seen_warn_vbat);
    assert!(!pid.ir_drop_hold);
    assert_eq!(o0.target_current, 2955);

    // VBUS drops to 5173mV (v_high_ok=false), vbat=4242, ibat=0: MUST NOT raise and MUST latch ir_drop_hold.
    g.update(4242, 0, 2200);
    assert_eq!(g.dv_mv, -312);
    assert_eq!(g.di_ma, -2780);
    let o1 = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4242, 0, 57, false, false, false, 10909, 10909, 200, 0, 2955,
        2955,
    );
    assert_eq!(o1.adjust, 0);
    assert_eq!(o1.target_current, 2955);
    assert!(pid.ir_drop_hold);

    // Next tick: VBUS back > 6500mV (v_high_ok=true), vbat=4157, ibat=296: coarse +500mA MUST be paused (only +1%).
    g.update(4157, 296, 3200);
    let o2 = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4157, 296, 57, false, true, false, 10909, 10909, 1000, 0, 2955,
        2955,
    );
    assert_eq!(o2.adjust, 1);
    assert_eq!(o2.target_current, 2984);
    assert!(pid.ir_drop_hold);

    // Recovery rebound: vbat jumps 4157 -> 4285 (+128mV) while ir_drop_hold=true: KD braking MUST hold adj=0.
    g.update(4285, 680, 4200);
    let o3 = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4285, 680, 57, false, true, false, 10909, 10909, 1000, 0,
        o2.target_current, o2.target_current,
    );
    assert_eq!(o3.adjust, 0);
    assert_eq!(o3.target_current, 2984);

    // Once vbat climbs back to >= eff.warn (4528mV), ir_drop_hold MUST clear cleanly.
    g.update(4528, 2550, 5200);
    let _ = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4528, 2550, 57, false, true, false, 10909, 10909, 1000, 0,
        o3.target_current, o3.target_current,
    );
    assert!(!pid.ir_drop_hold);

    // Case 2 (OP13 / GT7 Pro #2): High-VBUS IR collapse without VBUS sag (4544 -> 4395, 2661 -> 1709).
    let mut g2 = GaugeTracker::default();
    g2.update(4544, 2661, 1000);
    g2.update(4544, 2661, 1200);
    let mut pid2 = PidState {
        integral: 200,
        last_error: eff.setpoint - 4544,
        seen_warn_vbat: true,
        ..PidState::default()
    };
    g2.update(4395, 1709, 1400);
    assert_eq!(g2.dv_mv, -149);
    assert_eq!(g2.di_ma, -952);
    let r1 = pid2.t_step(
        &cfg, &eff, &g2, 15, 2, 4395, 1709, 70, false, true, false, 9100, 9100, 200, 0, 2833,
        2833,
    );
    assert!(pid2.ir_drop_hold);
    assert_eq!(r1.target_current, 2861); // +1%, NOT +500mA (3333)
    // Same-frame tick 1s later: still held out of coarse mode.
    g2.update(4395, 1709, 2400);
    let r2 = pid2.t_step(
        &cfg, &eff, &g2, 15, 2, 4395, 1709, 70, false, true, false, 9100, 9100, 1000, 0,
        r1.target_current, r1.target_current,
    );
    assert!(pid2.ir_drop_hold);
    assert_eq!(r2.target_current, 2889); // +1%, NOT +500mA (3833)

    // Case 3 (Cold-plug regression check): Never reached eff.warn yet -> even if vbat dips, coarse stays intact.
    let mut g3 = GaugeTracker::default();
    g3.update(4180, 3500, 1000);
    g3.update(4110, 2800, 2000); // dv=-70, di=-700, but seen_warn_vbat=false!
    let mut pid3 = PidState {
        integral: 200,
        last_error: eff.setpoint - 4180,
        ..PidState::default()
    };
    let c1 = pid3.t_step(
        &cfg, &eff, &g3, 15, 2, 4110, 2800, 45, false, true, false, 9100, 9100, 1000, 0, 3500,
        3500,
    );
    assert!(!pid3.seen_warn_vbat);
    assert!(!pid3.ir_drop_hold);
    assert_eq!(c1.target_current, 4000); // full +500mA coarse ramp preserved
}

#[test]
fn test_timer_reset_clears_ir_drop_and_resyncs_gauge() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500

    // Session already touched eff.warn (4505mV), then throttled to 4450mV/7200mA and ran TIMER_RESET.
    let mut g = GaugeTracker {
        engage_ms: 1000,
        ..GaugeTracker::default()
    };
    g.update(4505, 9000, 10_000);
    g.update(4450, 7200, 11_000);
    assert!(g.seen_fresh);
    assert!(!g.slow_mode);

    let mut pid = PidState {
        integral: 200,
        last_error: eff.setpoint - 4450,
        seen_warn_vbat: true,
        ir_drop_hold: true,
        ..PidState::default()
    };

    // 6s later, TIMER_RESET finishes at vbat=4005mV, ibat=0mA (re-negotiated to 8.16V).
    let now_end = 17_000;
    g.resync_baseline(4005, 0, now_end);
    pid.reset_after_timer_reset(&eff, CellMv(4005), now_end);

    assert!(g.seen_fresh);
    assert!(!g.stale);
    assert!(!g.slow_mode);
    assert!(!pid.seen_warn_vbat);
    assert!(!pid.ir_drop_hold);
    assert_eq!(pid.last_error, eff.setpoint - 4005);

    // Next loop tick (1s later): vbat climbs 4005 -> 4042, ibat 0 -> 1279.
    // Must NOT trigger false slow_mode or false ir_drop_hold, and coarse ramp remains available.
    g.update(4042, 1279, now_end + 1000);
    assert!(!g.slow_mode);
    assert_eq!(g.dv_mv, 37);
    assert_eq!(g.di_ma, 1279);
    let out = pid.t_step(
        &cfg, &eff, &g, 15, 2, 4042, 1279, 54, false, true, false, 9100, 9100, 1000, 0, 6500,
        -1,
    );
    assert!(!pid.ir_drop_hold);
    assert_eq!(out.adjust, 1);
    assert_eq!(out.target_current, 7000); // full +500mA coarse ramp intact
    assert!(out.should_write);
}

#[test]
fn test_1s_ibat_to_ibus_scaling_and_guardrails() {
    // 1S high-V 2:1 CP halves cell current; 1S low-V 5V buck and all 2S keep 1:1.
    assert_eq!(ibat_to_ibus_ma(14600, 1, true), 7300);
    assert_eq!(ibat_to_ibus_ma(2100, 1, false), 2100);
    assert_eq!(ibat_to_ibus_ma(9100, 2, true), 9100);
    assert_eq!(ibat_to_ibus_ma(2100, 2, false), 2100);
    assert_eq!(ibat_to_ibus_ma(-900, 1, true), -450);
    assert_eq!(ibat_to_ibus_ma(-500, 1, true), -250);

    // 1S PPS envelope uses IBUS-scaled current (6000mA cell = 3000mA IBUS -> warn env = 3250mA, not 6250mA).
    let cfg = Config::default();
    let eff_pps = compute_eff_thresholds(&cfg, 8);
    let mut g_pps = GaugeTracker::default();
    g_pps.update(4490, 6000, 1000);
    g_pps.update(4498, 6000, 2000);
    let ibus = ibat_to_ibus_ma(6000, 1, true);
    assert_eq!(ibus, 3000);
    let env_1s = compute_pps_envelope(&eff_pps, &g_pps, 8, 4498, ibus, 70, false, true);
    assert_eq!(env_1s, 3250);

    // 1S UFCS IR-drop threshold scales with 2:1 CP:
    // -500mA cell drop (-250mA IBUS) does NOT latch ir_drop_hold; -900mA cell drop (-450mA IBUS) DOES latch.
    let eff_ufcs = compute_eff_thresholds(&cfg, 15);
    let mut g1 = GaugeTracker::default();
    g1.update(4540, 14000, 1000);
    g1.update(4470, 13500, 2000); // dv=-70, cell di=-500 -> di_ibus=-250 (> -400)
    let mut pid1 = PidState {
        integral: 200,
        last_error: eff_ufcs.setpoint - 4540,
        seen_warn_vbat: true,
        ..PidState::default()
    };
    let _ = pid1.t_step(
        &cfg,
        &eff_ufcs,
        &g1,
        15,
        1,
        4470,
        ibat_to_ibus_ma(13500, 1, true),
        65,
        false,
        true,
        false,
        7300,
        7300,
        1000,
        0,
        7000,
        7000,
    );
    assert!(!pid1.ir_drop_hold);

    g1.update(4540, 14000, 3000);
    g1.update(4450, 13100, 4000); // dv=-90, cell di=-900 -> di_ibus=-450 (<= -400)
    let r_1s = pid1.t_step(
        &cfg,
        &eff_ufcs,
        &g1,
        15,
        1,
        4450,
        ibat_to_ibus_ma(13100, 1, true),
        65,
        false,
        true,
        false,
        7300,
        7300,
        1000,
        0,
        7000,
        7000,
    );
    assert!(pid1.ir_drop_hold);
    assert_eq!(r_1s.target_current, 7070); // +1%, coarse paused
}

#[test]
fn test_units_strong_types_and_cell_series_math() {
    assert_eq!(std::mem::size_of::<CellMv>(), std::mem::size_of::<i64>());
    assert_eq!(std::mem::size_of::<CellMa>(), std::mem::size_of::<i64>());
    assert_eq!(std::mem::size_of::<BusMa>(), std::mem::size_of::<i64>());
    assert_eq!(std::mem::size_of::<Temp01C>(), std::mem::size_of::<i64>());

    assert_eq!(CellSeries::from_u8(1), Some(CellSeries::S1));
    assert_eq!(CellSeries::from_u8(2), Some(CellSeries::S2));
    assert_eq!(CellSeries::from_u8(0), None);
    assert_eq!(CellSeries::S1.as_u8(), 1);
    assert_eq!(CellSeries::S2.as_u8(), 2);
    assert_eq!(CellSeries::S1.as_str(), "1S");
    assert_eq!(CellSeries::S2.as_str(), "2S");

    // 1S high-V 2:1 CP halves cell current; 1S 5V buck and all 2S keep 1:1.
    assert_eq!(
        CellSeries::S1.cell_to_bus(CellMa(14600), true),
        BusMa(7300)
    );
    assert_eq!(
        CellSeries::S1.cell_to_bus(CellMa(2100), false),
        BusMa(2100)
    );
    assert_eq!(
        CellSeries::S2.cell_to_bus(CellMa(9100), true),
        BusMa(9100)
    );
    assert_eq!(
        CellSeries::S1.cell_to_bus(CellMa(-900), true),
        BusMa(-450)
    );

    // Pack power: 2S = 60112 mW, 1S = 30056 mW
    assert_eq!(
        CellSeries::S2.pack_mw(CellMv(4420), CellMa(6800)),
        60112
    );
    assert_eq!(
        CellSeries::S1.pack_mw(CellMv(4420), CellMa(6800)),
        30056
    );
}

#[test]
fn test_platform_caps_and_missing_disable_degradation() {
    let (base, env) = make_temp_env("caps");

    let full = PlatformCaps::probe(&env);
    assert!(full.is_supported());
    assert!(full.has_ufcs_curr && full.has_pps_curr);
    assert!(full.has_ufcs_disable && full.has_vooc_disable && full.has_pps_disable);
    assert!(full.has_fv_max && full.has_cool_down && full.has_gauge_update && full.has_chg_disable);
    assert!(full.has_plc_force_buck && full.has_shell_back_tz);
    assert!(full.supports_proto(15));
    assert!(full.supports_proto(8));
    assert!(!full.supports_proto(14));
    assert_eq!(
        full.disable_mode_for("UFCS_DISABLE"),
        ProtoDisableMode::Controllable
    );
    assert_eq!(
        full.disable_mode_for("VOOC_DISABLE"),
        ProtoDisableMode::Controllable
    );
    assert_eq!(
        full.disable_mode_for("PPS_DISABLE"),
        ProtoDisableMode::Controllable
    );

    // Single-protocol trimmed device: PPS-only, missing UFCS_CURR/UFCS_DISABLE/PLC_FORCE_BUCK/shell_back
    fs::remove_dir_all(env.vot_dir.join("UFCS_CURR")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("UFCS_DISABLE")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("PLC_FORCE_BUCK")).unwrap();
    fs::remove_dir_all(env.thermal_root.join("thermal_zone42")).unwrap();
    let _ = fs::remove_file(env.shell_back_cache_file());
    let trimmed = PlatformCaps::probe(&env);
    assert!(trimmed.is_supported());
    assert!(!trimmed.supports_proto(15));
    assert!(trimmed.supports_proto(8));
    assert_eq!(
        trimmed.disable_mode_for("UFCS_DISABLE"),
        ProtoDisableMode::StockOnlySkip
    );
    assert_eq!(
        trimmed.disable_mode_for("PPS_DISABLE"),
        ProtoDisableMode::Controllable
    );
    assert!(!trimmed.has_plc_force_buck);
    assert!(!trimmed.has_shell_back_tz);

    // Fail-closed: missing CHG_DISABLE must reject platform support (required for FAILSAFE latch).
    fs::remove_dir_all(env.vot_dir.join("CHG_DISABLE")).unwrap();
    let no_chg_dis = PlatformCaps::probe(&env);
    assert!(!no_chg_dis.is_supported());
    assert!(check_platform_support(&env).is_err());

    // Restore CHG_DISABLE, remove PPS_CURR as well -> no supported protocol -> unsupported.
    fs::create_dir_all(env.vot_dir.join("CHG_DISABLE")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("PPS_CURR")).unwrap();
    assert!(!PlatformCaps::probe(&env).is_supported());

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_device_policy_invariants_and_lookup_boundaries() {
    // 1. SoC vendor classification covers Qualcomm (incl. Snapdragon & Art) and MediaTek
    assert_eq!(SocVendor::from_str_loose("Snapdragon"), SocVendor::Qcom);
    assert_eq!(SocVendor::from_str_loose("art"), SocVendor::Qcom);
    assert_eq!(SocVendor::from_str_loose("canoe"), SocVendor::Qcom);
    assert_eq!(SocVendor::from_str_loose("mt6993"), SocVendor::Mtk);
    assert_eq!(SocVendor::from_str_loose("mt6995"), SocVendor::Mtk);
    assert_eq!(SocVendor::from_str_loose(""), SocVendor::Unknown);

    // 2. Voltage & thermal invariants across full DT FV / PPS / OVER_HIGH sweep
    let (base, env) = make_temp_env("pol_sweep");
    for &(ufcs_sw, pps_sw, pps_nh, oh) in &[
        (4250u32, 4250u32, Some(4250u32), 510u32),
        (4470, 4470, Some(4470), 530),
        (4490, 4490, Some(4470), 510),
        (4550, 4500, Some(4480), 500),
        (4570, 4530, Some(4480), 510),
        (4600, 4500, Some(4475), 510),
        (4650, 4650, None, 500),
    ] {
        configure_mock_hw(
            &env,
            MockHwSpec {
                model: "SWEEP_DEV",
                soc: "qcom",
                series: 1,
                ufcs_sw_vbat: ufcs_sw,
                pps_sw_vbat: pps_sw,
                pps_nh_vbat: pps_nh,
                ufcs_cap_ma: 9100,
                pps_cap_ma: 5000,
                vooc_max_w: 100,
                over_high_temp: oh,
            },
        );
        let pol = DevicePolicy::resolve(&env, 0);
        assert!(pol.is_valid_voltage_hierarchy(), "ufcs_sw={} pps_sw={}", ufcs_sw, pps_sw);
        assert_eq!(pol.over_high_temp, Temp01C(oh as i64));
        assert_eq!(pol.warm_target_temp, Temp01C(495));
        assert_eq!(pol.default_engage_max_temp_01c(), Temp01C(495));
        assert_eq!(pol.default_engage_resume_temp_01c(), Temp01C(475));
        assert!(Config::default_for(&pol).validate_for(&pol).is_ok());
    }

    // 3. DT FV priority immunity: fluctuating battery_log.fv_mv (e.g. 4455mV buck SPEC_VOTER)
    //    must NOT downgrade immutable DT fast-charge FV (4560mV); live MAX_VOTER overrides DT curr_max_ma!
    configure_mock_hw(&env, OP13_HW);
    fs::write(
        &env.content_file,
        ",385,372,4420,4418,-4800,62,64,1,14,0,2400,9200,64,1,4455,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    fs::write(
        env.vot_dir.join("PPS_CURR/status"),
        "PPS_CURR: MAX_VOTER: en=1, v=3000\nPPS_CURR: effective=3000\n",
    )
    .unwrap();
    let pol_live = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_live.fv_default, CellMv(4560));
    assert_eq!(pol_live.pps_cap_max, BusMa(3000));
    assert_eq!(pol_live.profile_label, "auto (dt+sysfs)");

    // 4. Bare unknown device without DT/cache/env/factory_fv: returns "UNKNOWN", writes NO dirty cache,
    //    and derives conservative 4450mV policy (never blindly assumes 4560mV).
    clear_mock_dt_and_caches(&env);
    let _ = fs::remove_file(env.device_model_cache_file());
    let _ = fs::remove_file(&env.content_file);
    let _ = fs::remove_file(env.ps_batt_dir.join("voltage_max_design"));
    if std::env::var("CVCHG_DEVICE_MODEL").is_err()
        && !std::path::Path::new("/system/bin/getprop").exists()
    {
        assert_eq!(get_device_model(&env), "UNKNOWN");
        assert!(
            !env.device_model_cache_file().exists(),
            "UNKNOWN fallback must never poison .device_model cache"
        );
    }
    let pol_unk = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_unk.profile_label, "auto (default)");
    assert_eq!(pol_unk.fv_default, CellMv(4450));
    assert_eq!(pol_unk.setpoint, CellMv(4450));
    assert_eq!(pol_unk.pps_setpoint, CellMv(4440));
    assert_eq!(pol_unk.pps_no_ladder_clamp, CellMv(4430));
    assert!(pol_unk.is_valid_voltage_hierarchy());
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_sysenv_reprobe_candidates_respects_overrides() {
    let (base, mut env) = make_temp_env("reprobe");
    let batt0 = base.join("late_batt0");
    let batt1 = base.join("late_batt1");
    let adp0 = base.join("late_adp0");
    let adp1 = base.join("late_adp1");
    let cpa0 = base.join("late_cpa0");
    let cpa1 = base.join("late_cpa1");
    let usb0 = base.join("late_usb0");
    let usb1 = base.join("late_usb1");
    let plc0 = base.join("late_plc0");
    let plc1 = base.join("late_plc1");
    let dt0 = base.join("late_dt0");
    let dt1 = base.join("late_dt1");

    // Simulate early boot: none of the late candidate paths exist yet; fields start at cand0.
    env.batt_dir = batt0.clone();
    env.mmi_file = batt0.join("mmi_charging_enable");
    env.head_file = batt0.join("battery_log_head");
    env.content_file = batt0.join("battery_log_content");
    env.adp_file = adp0.clone();
    env.cpa_file = cpa0.clone();
    env.usb_online_file = usb0.clone();
    env.plc_file = plc0.clone();
    env.dt_root = dt0.clone();

    // Mark ONLY adp_file and mmi_file as explicitly overridden by env vars.
    env.env_overrides = SysEnvOverrides {
        adp_file: true,
        mmi_file: true,
        ..SysEnvOverrides::default()
    };
    let pinned_mmi = base.join("explicit_mmi");
    env.mmi_file = pinned_mmi.clone();

    // Drivers come online on candidate[1] paths.
    fs::create_dir_all(&batt1).unwrap();
    fs::write(&adp1, "100000\n").unwrap();
    fs::write(&cpa1, "100000\n").unwrap();
    fs::write(&usb1, "1\n").unwrap();
    fs::write(&plc1, "status=2\n").unwrap();
    fs::create_dir_all(&dt1).unwrap();

    env.reprobe_candidates_from(
        &[&batt0, &batt1],
        &[&adp0, &adp1],
        &[&cpa0, &cpa1],
        &[&usb0, &usb1],
        &[&plc0, &plc1],
        &[&dt0, &dt1],
    );

    // Non-overridden fields switch to cand1 and cascade batt_dir -> head/content.
    assert_eq!(env.batt_dir, batt1);
    assert_eq!(env.head_file, batt1.join("battery_log_head"));
    assert_eq!(env.content_file, batt1.join("battery_log_content"));
    assert_eq!(env.cpa_file, cpa1);
    assert_eq!(env.usb_online_file, usb1);
    assert_eq!(env.plc_file, plc1);
    assert_eq!(env.dt_root, dt1);

    // Explicitly overridden fields MUST stay pinned.
    assert_eq!(env.adp_file, adp0);
    assert_eq!(env.mmi_file, pinned_mmi);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_op13_pjz110_snapshot_zero_regression() {
    let (base, env) = make_temp_env("op13_snapshot");

    // 1. Policy snapshot for OnePlus 13 (PJZ110)
    let pol = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol.model, "PJZ110");
    assert_eq!(pol.soc_vendor, SocVendor::Qcom);
    assert_eq!(pol.cell_series, CellSeries::S2);
    assert_eq!(pol.cell_series_source, "dt");
    assert_eq!(pol.kmi_key, "6.6-android15-8-4k");
    assert_eq!(pol.profile_label, "auto (dt+sysfs)");
    assert_eq!(pol.fv_default, CellMv(4560));
    assert_eq!(pol.setpoint, CellMv(4560));
    assert_eq!(pol.pps_setpoint, CellMv(4550));
    assert_eq!(pol.pps_no_ladder_clamp, CellMv(4480));
    assert_eq!(pol.ufcs_no_ladder_clamp, CellMv(4480));
    assert_eq!(pol.warn_zone, CellMv(4500));
    assert_eq!(pol.stop_zone, CellMv(4530));
    assert_eq!(pol.volt_max, CellMv(4565));
    assert_eq!(pol.hard_red, CellMv(4570));
    assert_eq!(pol.failsafe, CellMv(4575));
    assert_eq!(pol.failsafe_recover, CellMv(4200));
    assert_eq!(pol.ufcs_cap_max, BusMa(9100));
    assert_eq!(pol.pps_cap_max, BusMa(5000));
    assert_eq!(pol.vooc_max_w, 100);
    assert!(!pol.ufcs_below_svooc());
    assert_eq!(pol.over_high_temp, Temp01C(510));
    assert_eq!(pol.warm_target_temp, Temp01C(495));
    assert_eq!(pol.default_engage_max_temp_01c(), Temp01C(495));
    assert_eq!(pol.default_engage_resume_temp_01c(), Temp01C(475));
    assert!(pol.is_valid_voltage_hierarchy());

    // 2. Config default & validation snapshot for OnePlus 13 (PJZ110)
    let cfg = Config::parse_file(&env.conf_path);
    assert_eq!(cfg, Config::default());
    assert!(cfg.validate().is_ok());
    assert_eq!(
        cfg.emit_cfg_kv(),
        concat!(
            "CFG_THERMAL_TARGET=450\n",
            "CFG_DERATE_FLOOR_MA=910\n",
            "CFG_NIGHT_THERMAL_ENABLE=0\n",
            "CFG_NIGHT_THERMAL_START=2300\n",
            "CFG_NIGHT_THERMAL_END=700\n",
            "CFG_NIGHT_THERMAL_TARGET=380\n",
            "CFG_SHELL_TEMP_INJECT=1\n",
            "CFG_SHELL_TEMP_INJECT_VAL=360\n",
            "CFG_BYPASS_FORCE_BUCK=0\n",
            "CFG_ENGAGE_MAX_TEMP=495\n",
            "CFG_ENGAGE_RESUME_TEMP=475\n",
            "CFG_UFCS_ENABLE=1\n",
            "CFG_VOOC_ENABLE=1\n",
            "CFG_PPS_ENABLE=1\n",
            "CFG_SVOOC_CV_ENABLE=1\n",
            "CFG_FULL_HOOK_ENABLE=1\n",
            "CFG_LADDER_HOOK_ENABLE=1\n",
            "CFG_UFCS_CAP_MAX=9100\n",
            "CFG_PPS_CAP_MAX=5000\n",
            "CFG_PPS_55W_UNLOCK=0\n",
            "CFG_SVOOC_CAP_MAX=9100\n",
            "CFG_SOC_CV_ONLY=85\n",
            "CFG_VBAT_CV_ONLY=4560\n",
            "CFG_SETPOINT=4560\n",
            "CFG_PPS_SETPOINT=4550\n",
            "CFG_VOLT_MAX=4565\n",
            "CFG_WARN_ZONE=4500\n",
            "CFG_STOP_ZONE=4530\n",
            "CFG_HARD_RED=4570\n",
            "CFG_FAILSAFE=4575\n",
            "CFG_FAILSAFE_HOLD_TICKS=3\n",
            "CFG_FAILSAFE_RECOVER_MV=4200\n",
            "CFG_FV_TARGET=4560\n",
            "CFG_TIMER_RESET_ENABLE=1\n",
            "CFG_TIMER_RESET_INTERVAL=180\n",
            "CFG_TIMER_RESET_SOC=80\n",
            "CFG_TIMER_RESET_MAX=8\n",
            "CFG_TIMER_RESET_PULSE_MS=2000\n",
            "CFG_TIMER_RESET_VBAT_MARGIN=25\n",
            "CFG_MAX_REENGAGE=3\n",
            "CFG_KP=2\n",
            "CFG_KI=1\n",
            "CFG_KD=6\n",
            "CFG_TERM_CURR=1100\n",
            "CFG_TERM_SOC=100\n",
            "CFG_TERM_COUNT=3\n",
            "CFG_FULL_HOOK_MAX_TEMP=495\n",
            "CFG_LADDER_MV_MARGIN=15\n",
            "CFG_RAMP_COARSE_MA=500\n",
            "CFG_RAMP_COARSE_BELOW_PCT=100\n",
            "CFG_GAUGE_RATE=1000\n",
            "CFG_VOTABLE_DIV=1\n",
            "CFG_CELL_SERIES=0\n",
        )
    );

    let mut bad_fv = cfg.clone();
    bad_fv.fv_target = 4550;
    assert_eq!(bad_fv.validate().unwrap_err().code, "fv_lt_setpoint");

    let mut bad_temp = cfg.clone();
    bad_temp.engage_resume_temp = 500;
    assert_eq!(bad_temp.validate().unwrap_err().code, "invalid_temp_bounds");

    // 3. Exact `webui status` snapshot for OnePlus 13 (PJZ110)
    let (rc, status) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    let expected_prefix = concat!(
        "RESULT=ok\n",
        "MOD_VERSION=v2.1.0\n",
        "DEVICE_MODEL=PJZ110\n",
        "CELL_SERIES=2\n",
        "SOC_VENDOR=qcom\n",
        "KMI_KEY=6.6-android15-8-4k\n",
        "PROFILE_MATCH=auto (dt+sysfs)\n",
        "BATT_LOG_OK=1\n",
        "MOD_DISABLED=0\n",
        "SVC_PID=0\n",
        "ZW_PID=0\n",
        "CW_PID=0\n",
        "CTL_PHASE=stopped\n",
        "ACTIVE_CSV=\n",
        "ADV_SIG=\n",
        "HT_HOLD=0\n",
        "PLC_BYPASS=0\n",
        "PLC_STATUS=2\n",
        "HOOK_LOADED=1\n",
        "KO_LAST_ERR=\n",
        "FULL_HOOK=0\n",
        "LADDER_HOOK=0\n",
        "WARM_HOOK=0\n",
        "PDO_HOOK=0\n",
        "PPS_UNLOCK_55W=0\n",
        "SVOOC_FULL_HOOK=0\n",
        "SVOOC_WARM_HOOK=0\n",
        "SVOOC_IBUS_MA=0\n",
        "SVOOC_INIT_CAP_MA=0\n",
        "PUC_STAT=10 2 1 0 1 888 0 0\n",
        "FULL_STAT=50 3 1\n",
        "WARM_STAT=1 1 1 440 1 0 0 0 20 2 0\n",
        "PDO_STAT=1 456 24 0 10880 1 0 0 0\n",
        "SVOOC_STAT=\n",
        "TFG_STAT=\n",
        "PPS_UNLOCK_STAT=\n",
        "PUC_PATCHED=2\n",
        "PUC_SKIPPED=0\n",
        "VBAT_MV=4420\n",
        "IBAT_MA=-6800\n",
        "PACK_MW=60112\n",
        "UI_SOC=64\n",
        "BATT_SOC=62\n",
        "BATT_TEMP=385\n",
        "SHELL_TEMP=372\n",
        "WIRED_ONLINE=1\n",
        "CHARGE_TYPE=15\n",
        "VBUS_MV=10800\n",
        "BATT_RM=3800\n",
        "BATT_FCC=5900\n",
        "BATT_SOH=98\n",
        "BATT_CYCLE=\n",
        "ADAPTER_POWER=100000\n",
        "DYN_CAP=9100\n",
        "DYN_CEILING=\n",
        "THERMAL_PRED=\n",
        "NIGHT_ACTIVE=0\n",
        "EFF_THERMAL_TARGET=450\n",
        "UFCS_DIS_ACTIVE=0\n",
        "UFCS_DIS_VAL=0\n",
        "VOOC_DIS_ACTIVE=0\n",
        "VOOC_DIS_VAL=0\n",
        "PPS_DIS_ACTIVE=0\n",
        "PPS_DIS_VAL=0\n",
        "LAST_TARGET_MA=0\n",
        "TIMER_COUNT=0\n",
        "DROP_COUNT=0\n",
        "PROTO_REPLUG_MASK=0\n",
        "SHELL_INJECT_NODE_OK=1\n",
        "SHELL_INJECT_ACTIVE=0\n",
        "SHELL_INJECT_STATE=standby\n",
        "SHELL_INJECT_GATE_TEMP=370\n",
        "PLC_FORCE_BUCK_NODE_OK=1\n",
        "PLC_FORCE_BUCK_ACTIVE=0\n",
    );
    let expected_suffix = concat!(
        "POLICY_FV_DEFAULT=4560\n",
        "POLICY_PPS_CLAMP_MV=4480\n",
        "POLICY_PPS_VALIDATE_MAX_MV=4490\n",
        "POLICY_UFCS_CAP_MAX=9100\n",
        "POLICY_UFCS_MAX_W=100\n",
        "POLICY_SVOOC_MAX_W=100\n",
        "POLICY_UFCS_LT_SVOOC=0\n",
        "POLICY_PPS_CAP_MAX=5000\n",
        "POLICY_PPS_55W_UNLOCKABLE=0\n",
        "POLICY_PPS_CP_MAX_MA=0\n",
        "POLICY_PPS_IBAT_TARGET_MA=6400\n",
        "POLICY_SVOOC_CAP_MAX=9100\n",
        "POLICY_WARM_TARGET=495\n",
        "POLICY_OVER_HIGH=510\n",
        "POLICY_ENGAGE_MAX_TEMP=495\n",
        "POLICY_TERM_CURR_SCOPE=bus_11v\n",
        "CAPS_UFCS=1\n",
        "CAPS_UFCS_PR=0\n",
        "CAPS_PPS=1\n",
        "CAPS_VOOC_CURR=0\n",
        "CAPS_AP_VOOCPHY=0\n",
        "CAPS_ADSP_VOOC_ASSIST=0\n",
        "CAPS_UFCS_DISABLE=1\n",
        "CAPS_VOOC_DISABLE=1\n",
        "CAPS_PPS_DISABLE=1\n",
        "CAPS_SHELL_INJECT=1\n",
        "CAPS_PLC_BUCK=1\n",
    );
    let expected_full = format!("{}{}{}", expected_prefix, cfg.emit_cfg_kv(), expected_suffix);
    assert_eq!(status, expected_full);

    // 4. Unified template & check-conf pass cleanly on OP13
    let raw_conf = fs::read_to_string(&env.conf_path).unwrap();
    assert!(raw_conf.contains("# ---- 智能温控"));
    assert!(raw_conf.contains("FULL_HOOK_ENABLE=1\n"));
    assert!(raw_conf.contains("LADDER_HOOK_ENABLE=1\n"));
    let (chk_rc, chk_out) = check_conf_file(&env);
    assert_eq!(chk_rc, 0, "expected clean OP13 check-conf, got: {}", chk_out);
    assert!(chk_out.contains("check-conf ok: model=PJZ110 series=2S"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase1b_seven_virtual_device_simulation_matrix() {
    // --------------------------------------------------------------------
    // Class 1: OnePlus 13 (PJZ110) — 2S / 4560mV / Qcom / 5A PPS / OVER_HIGH=510
    // --------------------------------------------------------------------
    {
        let (base, env) = make_temp_env("vdev1_pjz110");
        let (cfg, pol) = load_config_and_policy(&env);
        assert_eq!(pol.cell_series, CellSeries::S2);
        assert_eq!(cfg, Config::default());
        assert_eq!(Config::pps_no_ladder_validate_max(&pol), 4490);
        assert!(cfg.validate_for(&pol).is_ok());

        // Validate tolerance (+10mV => 4490) vs strict sanitize clamp (exact 4480)
        let mut tol_ok = cfg.clone();
        tol_ok.ladder_hook_enable = 0;
        tol_ok.pps_setpoint = 4490;
        assert!(tol_ok.validate_for(&pol).is_ok());
        tol_ok.sanitize_for(&pol);
        assert_eq!(tol_ok.pps_setpoint, 4490);

        let mut tol_over = cfg.clone();
        tol_over.ladder_hook_enable = 0;
        tol_over.pps_setpoint = 4491;
        assert_eq!(
            tol_over.validate_for(&pol).unwrap_err().code,
            "pps_sp_needs_ladder"
        );
        tol_over.sanitize_for(&pol);
        assert_eq!(tol_over.pps_setpoint, 4480);

        let (rc, out) = check_conf_file(&env);
        assert_eq!(rc, 0, "{}", out);
        let _ = fs::remove_dir_all(&base);
    }

    // --------------------------------------------------------------------
    // Class 2: OnePlus 12 / Find X7 (PJD110 / PHZ110) — 2S / 4470mV / 3A PPS / pps_clamp=4450
    // --------------------------------------------------------------------
    for (model, soc) in [("PJD110", "qcom"), ("PHZ110", "mt6989")] {
        let (base, env) = make_temp_env(&format!("vdev2_{}", model));
        configure_mock_hw(
            &env,
            MockHwSpec {
                model,
                soc,
                ..PJD110_HW
            },
        );
        let pol = DevicePolicy::resolve(&env, 0);
        assert_eq!(pol.cell_series, CellSeries::S2);
        assert_eq!(pol.fv_default, CellMv(4470));
        assert_eq!(pol.pps_no_ladder_clamp, CellMv(4450));
        assert_eq!(pol.pps_cap_max, BusMa(3000));
        assert_eq!(Config::pps_no_ladder_validate_max(&pol), 4460);

        assert!(conf_write_default_for_policy(&env, &pol, false));
        let rendered = fs::read_to_string(&env.conf_path).unwrap();
        // Unified template: full commented sections + explicit hook switches + calibrated 4470mV
        assert!(rendered.contains("# ---- 智能温控"));
        assert!(rendered.contains("FULL_HOOK_ENABLE=1\n"));
        assert!(rendered.contains("LADDER_HOOK_ENABLE=1\n"));
        assert!(rendered.contains("SETPOINT=4470\n"));
        assert!(rendered.contains("PPS_CAP_MAX=3000\n"));
        assert!(rendered.contains("FAILSAFE=4490\n"));

        let (cfg, _) = load_config_and_policy(&env);
        assert_eq!(cfg.setpoint, 4470);
        assert_eq!(cfg.pps_setpoint, 4460);
        assert_eq!(cfg.pps_cap_max, 3000);
        assert!(cfg.validate_for(&pol).is_ok());
        assert_eq!(check_conf_file(&env).0, 0);

        // PPS_CAP_MAX decoupled from device policy (default stays 3000mA, manual up to 6000mA allowed, >6000 rejected)
        let (rc_cap_ok, out_cap_ok) = dispatch_webui(&env, &["set_conf".into(), "PPS_CAP_MAX=6000".into()]);
        assert_eq!(rc_cap_ok, 0, "manual PPS_CAP_MAX=6000 must be allowed: {}", out_cap_ok);
        let (rc_cap_hi, out_cap_hi) = dispatch_webui(&env, &["set_conf".into(), "PPS_CAP_MAX=6001".into()]);
        assert_eq!(rc_cap_hi, 1);
        assert!(out_cap_hi.contains("DETAIL=PPS_CAP_MAX"));
        let _ = dispatch_webui(&env, &["set_conf".into(), "PPS_CAP_MAX=3000".into()]);

        // Without ladder_hook, out-of-range PPS_SETPOINT rejected & strictly clamped to exact 4450 (not 4460)
        let mut no_lad = cfg.clone();
        no_lad.ladder_hook_enable = 0;
        no_lad.pps_setpoint = 4461;
        assert_eq!(
            no_lad.validate_for(&pol).unwrap_err().code,
            "pps_sp_needs_ladder"
        );
        no_lad.sanitize_for(&pol);
        assert_eq!(no_lad.pps_setpoint, 4450);

        // Migrated OP13 4560mV conf onto 4470mV device MUST trigger CONF_ABOVE_DEVICE_FV & check-conf warn
        let op13_text = render_default_conf_for_policy(&DevicePolicy::op13_baseline());
        fs::write(&env.conf_path, &op13_text).unwrap();
        let (chk_rc, chk_out) = check_conf_file(&env);
        assert_eq!(chk_rc, 1, "expected warn on OP13 conf migrated to {}", model);
        assert!(chk_out.contains("CONF_ABOVE_DEVICE_FV"));

        let _ = fs::remove_dir_all(&base);
    }

    // --------------------------------------------------------------------
    // Class 3: OPPO Find X8s (PKT110) — 1S / 4540mV / MTK MT6991 / OVER_HIGH=510
    // --------------------------------------------------------------------
    {
        let (base, env) = make_temp_env("vdev3_pkt110");
        configure_mock_hw(
            &env,
            MockHwSpec {
                model: "PKT110",
                soc: "mt6991",
                series: 1,
                ufcs_sw_vbat: 4540,
                pps_sw_vbat: 4500,
                pps_nh_vbat: None,
                ufcs_cap_ma: 7300,
                pps_cap_ma: 5000,
                vooc_max_w: 80,
                over_high_temp: 510,
            },
        );
        let pol = DevicePolicy::resolve(&env, 0);
        assert_eq!(pol.soc_vendor, SocVendor::Mtk);
        assert_eq!(pol.cell_series, CellSeries::S1);
        assert_eq!(pol.fv_default, CellMv(4540));
        assert_eq!(pol.pps_no_ladder_clamp, CellMv(4480));
        assert_eq!(pol.over_high_temp, Temp01C(510));
        assert_eq!(pol.default_engage_max_temp_01c(), Temp01C(495));

        assert!(conf_write_default(&env, false));
        let txt = fs::read_to_string(&env.conf_path).unwrap();
        assert!(txt.contains("PKT110 / 1S"));
        assert!(txt.contains("SETPOINT=4540\n"));
        assert!(txt.contains("PPS_SETPOINT=4530\n"));
        let (cfg, _) = load_config_and_policy(&env);
        assert_eq!(cfg.setpoint, 4540);
        assert_eq!(cfg.engage_max_temp, 495);
        assert_eq!(check_conf_file(&env).0, 0);
        assert_eq!(pol.cell_series.cell_to_bus(CellMa(12000), true), BusMa(6000));
        let _ = fs::remove_dir_all(&base);
    }

    // --------------------------------------------------------------------
    // Class 4: OPPO Find X9 Pro (PLG110) — 1S / 4550mV / MTK MT6993 / OVER_HIGH=500
    // --------------------------------------------------------------------
    {
        let (base, env) = make_temp_env("vdev4_plg110");
        configure_mock_hw(&env, PLG110_HW);
        let pol = DevicePolicy::resolve(&env, 0);
        assert_eq!(pol.soc_vendor, SocVendor::Mtk);
        assert_eq!(pol.cell_series, CellSeries::S1);
        assert_eq!(pol.over_high_temp, Temp01C(500));
        assert_eq!(pol.warm_target_temp, Temp01C(495));
        assert_eq!(pol.default_engage_max_temp_01c(), Temp01C(495));

        assert!(conf_write_default(&env, false));
        let (cfg, _) = load_config_and_policy(&env);
        assert_eq!(cfg.setpoint, 4550);
        assert_eq!(cfg.engage_max_temp, 495);
        assert_eq!(cfg.engage_resume_temp, 475);
        assert_eq!(cfg.full_hook_max_temp, 495);
        assert_eq!(check_conf_file(&env).0, 0);

        // Setting ENGAGE_MAX_TEMP=500 on MT6993 OVER_HIGH=500 MUST be rejected to prevent 49.5-50.0C conflict
        let (rc_t, out_t) =
            dispatch_webui(&env, &["set_conf".into(), "ENGAGE_MAX_TEMP=500".into()]);
        assert_eq!(rc_t, 1);
        assert!(out_t.contains("CODE=invalid_temp_bounds"));

        let mut over_t = cfg.clone();
        over_t.engage_max_temp = 500;
        over_t.full_hook_max_temp = 500;
        over_t.sanitize_for(&pol);
        assert_eq!(over_t.engage_max_temp, 495);
        assert_eq!(over_t.full_hook_max_temp, 495);

        let _ = fs::remove_dir_all(&base);
    }

    // --------------------------------------------------------------------
    // Class 5: OnePlus Ace 6 Ultra (PMB110) — 2S / 4560mV / MTK MT6993 / OVER_HIGH=500 / pps_clamp=4550
    // --------------------------------------------------------------------
    {
        let (base, env) = make_temp_env("vdev5_pmb110");
        configure_mock_hw(&env, PMB110_HW);
        let pol = DevicePolicy::resolve(&env, 0);
        assert_eq!(pol.cell_series, CellSeries::S2);
        assert_eq!(pol.over_high_temp, Temp01C(500));
        assert_eq!(pol.pps_no_ladder_clamp, CellMv(4550));
        assert_eq!(Config::pps_no_ladder_validate_max(&pol), 4550);

        assert!(conf_write_default(&env, false));
        // Disabling ladder_hook with PPS_SETPOINT=4550 MUST succeed on PMB110 (not falsely blocked by 4490)
        let (rc_ok, out_ok) = dispatch_webui(
            &env,
            &[
                "set_conf".into(),
                "LADDER_HOOK_ENABLE=0".into(),
                "PPS_SETPOINT=4550".into(),
            ],
        );
        assert_eq!(rc_ok, 0, "PMB110 should allow PPS_SETPOINT=4550 without ladder: {}", out_ok);
        assert_eq!(check_conf_file(&env).0, 0);

        // Above 4550 without ladder MUST still be rejected & clamped to 4550
        let (mut cfg_hi, _) = load_config_and_policy(&env);
        cfg_hi.ladder_hook_enable = 0;
        cfg_hi.pps_setpoint = 4555;
        assert_eq!(
            cfg_hi.validate_for(&pol).unwrap_err().code,
            "pps_sp_needs_ladder"
        );
        cfg_hi.sanitize_for(&pol);
        assert_eq!(cfg_hi.pps_setpoint, 4550);

        let _ = fs::remove_dir_all(&base);
    }

    // --------------------------------------------------------------------
    // Class 6: Trimmed heterogeneous Oplus device (PJX110 / UFCS-only, missing optional nodes)
    // --------------------------------------------------------------------
    {
        let (base, env) = make_temp_env("vdev6_pjx110_trimmed");
        configure_mock_hw(
            &env,
            MockHwSpec {
                model: "PJX110",
                soc: "qcom",
                series: 2,
                ufcs_sw_vbat: 4540,
                pps_sw_vbat: 4470,
                pps_nh_vbat: None,
                ufcs_cap_ma: 3000,
                pps_cap_ma: 3000,
                vooc_max_w: 100,
                over_high_temp: 510,
            },
        );
        fs::remove_dir_all(env.vot_dir.join("PPS_CURR")).unwrap();
        fs::remove_dir_all(env.vot_dir.join("PPS_DISABLE")).unwrap();
        fs::remove_dir_all(env.vot_dir.join("PLC_FORCE_BUCK")).unwrap();
        fs::remove_dir_all(env.thermal_root.join("thermal_zone42")).unwrap();
        let _ = fs::remove_file(env.shell_back_cache_file());

        let caps = PlatformCaps::probe(&env);
        assert!(caps.is_supported());
        assert!(caps.supports_proto(15));
        assert!(!caps.supports_proto(8));
        assert_eq!(caps.disable_mode_for("PPS_DISABLE"), ProtoDisableMode::StockOnlySkip);
        assert!(!caps.has_plc_force_buck);
        assert!(!caps.has_shell_back_tz);

        assert!(conf_write_default(&env, false));
        let (cfg, pol) = load_config_and_policy(&env);
        assert_eq!(pol.fv_default, CellMv(4540));
        assert_eq!(pol.pps_cap_max, BusMa(3000));
        assert_eq!(cfg.setpoint, 4540);
        assert_eq!(cfg.pps_cap_max, 3000);
        assert_eq!(check_conf_file(&env).0, 0);

        let _ = fs::remove_dir_all(&base);
    }

    // --------------------------------------------------------------------
    // Class 7: Unknown userspace-only device (no .ko, DT batt_num=1, factory_fv=4480 + low-FV/missing-FV edges)
    // --------------------------------------------------------------------
    {
        let (base, env) = make_temp_env("vdev7_unknown_userspace");
        clear_mock_dt_and_caches(&env);
        let _ = fs::remove_file(env.device_model_cache_file());
        let _ = fs::remove_file(env.ps_batt_dir.join("voltage_max_design"));
        fs::write(env.ps_batt_dir.join("voltage_max"), "4466000\n").unwrap();
        let dt_chg = env.dt_root.join("soc/oplus_chg");
        fs::create_dir_all(&dt_chg).unwrap();
        fs::write(dt_chg.join("oplus,batt_num"), [0u8, 0, 0, 1]).unwrap();
        fs::write(
            &env.content_file,
            ",385,372,4420,4418,-6800,62,64,1,8,0,3400,10800,64,1,4480,6000,3000,1,98,3800,5900\n",
        )
        .unwrap();
        // No matching KMI .ko -> pure userspace degradation
        assert!(matches!(
            select_ko_for_kernel(&env.mod_dir, "6.12.38-android16-5-gxyz-4k"),
            KoSelection::NoneAvailable { .. }
        ));

        assert!(conf_write_default(&env, false));
        let (cfg, pol) = load_config_and_policy(&env);
        assert_eq!(pol.cell_series, CellSeries::S1);
        assert_eq!(pol.cell_series_source, "dt");
        assert_eq!(pol.fv_default, CellMv(4480));
        assert_eq!(pol.pps_no_ladder_clamp, CellMv(4460));
        assert_eq!(cfg.setpoint, 4480);
        assert_eq!(cfg.fv_target, 4480);
        assert_eq!(cfg.failsafe, 4500);
        assert!(pol.is_valid_voltage_hierarchy());
        assert_eq!(check_conf_file(&env).0, 0);

        // Without .ko ladder_hook, runtime PPS clamp respects policy 4460mV
        let eff_no_ko = compute_eff_thresholds_full(&cfg, 8, false, pol.pps_no_ladder_clamp.0);
        assert_eq!(eff_no_ko.setpoint, 4460);

        // Low factory_fv (4350mV) verifies relaxed lower bound (4300..4480) => pps_clamp=4330 (not clamped up to 4350)
        fs::write(
            &env.content_file,
            ",385,372,4200,4198,-3000,50,50,1,8,0,1500,10800,50,1,4350,4000,2000,1,98,2500,5000\n",
        )
        .unwrap();
        let pol_low = DevicePolicy::resolve(&env, 0);
        assert_eq!(pol_low.fv_default, CellMv(4350));
        assert_eq!(pol_low.pps_setpoint, CellMv(4340));
        assert_eq!(pol_low.pps_no_ladder_clamp, CellMv(4330));
        assert!(pol_low.is_valid_voltage_hierarchy());

        // Missing config file -> check-conf returns exit code 2
        fs::remove_file(&env.conf_path).unwrap();
        assert_eq!(check_conf_file(&env).0, 2);

        let _ = fs::remove_dir_all(&base);
    }
}

#[test]
fn test_phase2_hal_node_groups_no_glitch_and_missing_disable_skip() {
    let (base, env) = make_temp_env("hal_groups");

    // 1. Node group partition covers all 9 VOT_NODES with zero overlap
    assert_eq!(CONTROL_VOT_NODES.len() + PROTO_DISABLE_NODES.len(), VOT_NODES.len());
    for &n in CONTROL_VOT_NODES {
        assert!(VOT_NODES.contains(&n));
        assert!(!PROTO_DISABLE_NODES.contains(&n));
    }
    for &n in PROTO_DISABLE_NODES {
        assert!(VOT_NODES.contains(&n));
        assert!(!CONTROL_VOT_NODES.contains(&n));
    }

    // 2. Routine release (`clear_control_forces`) clears CONTROL_VOT_NODES without glitching PROTO_DISABLE_NODES
    assert!(set_disable_node(&env, "UFCS_CURR", 1));
    assert!(set_disable_node(&env, "COOL_DOWN", 1));
    assert!(set_disable_node(&env, "VOOC_DISABLE", 1));
    assert!(set_disable_node(&env, "PPS_DISABLE", 1));
    assert!(set_disable_node(&env, "CHG_DISABLE", 1));

    // Lock VOOC_DISABLE files as 0444 and record mtime/mode: clear_control_forces + idempotent sync
    // MUST NOT touch VOOC_DISABLE or PPS_DISABLE at all (zero 1 -> 0 -> 1 glitch).
    let vooc_fa = env.vot_dir.join("VOOC_DISABLE/force_active");
    let vooc_fv = env.vot_dir.join("VOOC_DISABLE/force_val");
    let pps_fa = env.vot_dir.join("PPS_DISABLE/force_active");
    let ufcs_fa = env.vot_dir.join("UFCS_CURR/force_active");
    let chg_fa = env.vot_dir.join("CHG_DISABLE/force_active");

    clear_control_forces(&env, true);
    assert_eq!(fs::read_to_string(&ufcs_fa).unwrap().trim(), "0");
    assert_eq!(fs::read_to_string(&chg_fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&vooc_fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&vooc_fv).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "1");

    // Idempotent sync_protocol_disables keeps 1/1 without failing on 0444 files
    assert!(sync_protocol_disables(&env, 1, 0, 0));
    assert_eq!(fs::read_to_string(&vooc_fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "1");

    // Full release (`clear_all_forces`) clears BOTH control and protocol-disable nodes
    clear_all_forces(&env, false);
    assert_eq!(fs::read_to_string(&chg_fa).unwrap().trim(), "0");
    assert_eq!(fs::read_to_string(&vooc_fa).unwrap().trim(), "0");
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "0");

    // 3. Missing *_DISABLE nodes degrade gracefully via PlatformCaps (StockOnlySkip) without error
    fs::remove_dir_all(env.vot_dir.join("UFCS_DISABLE")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("VOOC_DISABLE")).unwrap();
    let caps = PlatformCaps::probe_votables(&env);
    assert_eq!(caps.disable_mode_for("UFCS_DISABLE"), ProtoDisableMode::StockOnlySkip);
    assert_eq!(caps.disable_mode_for("VOOC_DISABLE"), ProtoDisableMode::StockOnlySkip);
    assert_eq!(caps.disable_mode_for("PPS_DISABLE"), ProtoDisableMode::Controllable);

    assert!(
        sync_protocol_disables(&env, 0, 0, 0),
        "missing UFCS_DISABLE/VOOC_DISABLE must be skipped cleanly without returning false"
    );
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "1");
    assert!(sync_protocol_disables(&env, 1, 1, 1));
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "0");

    // 4. `webui nodes` still enumerates all 9 VOT_NODES in original order
    let (rc, nodes_out) = dispatch_webui(&env, &["nodes".into()]);
    assert_eq!(rc, 0);
    assert!(nodes_out.contains("FAV=UFCS_CURR|0|0\n"));
    assert!(nodes_out.contains("FAV=PPS_DISABLE|0|0\n"));
    assert!(nodes_out.contains("FAV=CHG_DISABLE|0|0\n"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase2_service_wait_child_interruptible_sigterm() {
    use std::process::{Command, Stdio};
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;
    use std::time::{Duration, Instant};

    let stop = Arc::new(AtomicBool::new(false));
    let mut child = Command::new("/bin/sleep")
        .arg("30")
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .expect("spawn sleep");

    let stop_bg = Arc::clone(&stop);
    let handle = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(120));
        stop_bg.store(true, Ordering::SeqCst);
    });

    let t0 = Instant::now();
    let rc = wait_child_interruptible(&mut child, &stop);
    let elapsed = t0.elapsed();
    handle.join().unwrap();

    assert!(
        elapsed < Duration::from_secs(3),
        "wait_child_interruptible hung on SIGTERM stop ({:?})",
        elapsed
    );
    // Killed by SIGTERM -> exit code is None -> mapped to -1
    assert_eq!(rc, -1);
}

#[test]
fn test_phase3_two_stage_arbiter_priority_and_op13_differential_replay() {
    // 1. Stage B tie-break priority: KernelSafety > Cap > Thermal > PpsEnv > OverVoltCut > Candidate
    let cand_pid = StageACandidate {
        kind: CandidateKind::PidStep,
        target: BusMa(5000),
        adjust: 1,
        wants_write: true,
        force_write: false,
    };
    let d_ks = TwoStageArbiter::arbitrate(
        cand_pid,
        StageBVotes {
            cap: Some(BusMa(5000)),
            tfg_protect: None,
            thermal: Some(BusMa(5000)),
            pps_env: Some(BusMa(5000)),
            kernel_safety: Some(BusMa(5000)),
        },
        BusMa(4500),
    );
    assert_eq!((d_ks.target, d_ks.win_voter, d_ks.should_write), (BusMa(5000), VoteSource::KernelSafety, true));

    let d_cap = TwoStageArbiter::arbitrate(
        cand_pid,
        StageBVotes {
            cap: Some(BusMa(5000)),
            tfg_protect: None,
            thermal: Some(BusMa(5000)),
            pps_env: Some(BusMa(5000)),
            kernel_safety: None,
        },
        BusMa(4500),
    );
    assert_eq!(d_cap.win_voter, VoteSource::Cap);

    let d_th = TwoStageArbiter::arbitrate(
        cand_pid,
        StageBVotes {
            cap: Some(BusMa(6000)),
            tfg_protect: None,
            thermal: Some(BusMa(5000)),
            pps_env: Some(BusMa(5000)),
            kernel_safety: None,
        },
        BusMa(4500),
    );
    assert_eq!(d_th.win_voter, VoteSource::Thermal);

    let d_env = TwoStageArbiter::arbitrate(
        cand_pid,
        StageBVotes {
            cap: Some(BusMa(6000)),
            tfg_protect: None,
            thermal: Some(BusMa(6000)),
            pps_env: Some(BusMa(5000)),
            kernel_safety: None,
        },
        BusMa(4500),
    );
    assert_eq!(d_env.win_voter, VoteSource::PpsEnv);

    let cand_ov = StageACandidate {
        kind: CandidateKind::OverVoltCut,
        target: BusMa(4200),
        adjust: -1,
        wants_write: true,
        force_write: true,
    };
    let d_ov = TwoStageArbiter::arbitrate(
        cand_ov,
        StageBVotes {
            cap: Some(BusMa(5000)),
            tfg_protect: None,
            thermal: Some(BusMa(5000)),
            pps_env: Some(BusMa(3000)), // ignored for OverVoltCut
            kernel_safety: None,
        },
        BusMa(4500),
    );
    assert_eq!((d_ov.target, d_ov.win_voter), (BusMa(4200), VoteSource::OverVoltCut));

    // PpsHold ignores PpsEnv hysteresis pullback while immediately obeying Thermal drop
    let cand_hold = StageACandidate {
        kind: CandidateKind::PpsHold,
        target: BusMa(2376),
        adjust: 1,
        wants_write: true,
        force_write: false,
    };
    let d_hold_ok = TwoStageArbiter::arbitrate(
        cand_hold,
        StageBVotes {
            cap: Some(BusMa(5000)),
            tfg_protect: None,
            thermal: Some(BusMa(5000)),
            pps_env: Some(BusMa(2340)),
            kernel_safety: None,
        },
        BusMa(2376),
    );
    assert_eq!((d_hold_ok.target, d_hold_ok.should_write), (BusMa(2376), false));
    let d_hold_th = TwoStageArbiter::arbitrate(
        cand_hold,
        StageBVotes {
            cap: Some(BusMa(5000)),
            tfg_protect: None,
            thermal: Some(BusMa(2200)),
            pps_env: Some(BusMa(2340)),
            kernel_safety: None,
        },
        BusMa(2376),
    );
    assert_eq!(
        (d_hold_th.target, d_hold_th.should_write, d_hold_th.win_voter),
        (BusMa(2200), true, VoteSource::Thermal)
    );

    // 2. Differential replay gate: pre-Phase-3 legacy OP13 decision stream vs new Two-Stage Arbiter
    //    across 100W UFCS, 55W PPS, and 33W UFCS sequences (asserting 0 unexpected target deviations).
    #[derive(Clone, Default)]
    struct LegacyPid {
        integral: i64,
        last_error: i64,
        warn_tick: i64,
        seen_warn_vbat: bool,
        ir_drop_hold: bool,
    }
    #[allow(clippy::too_many_arguments)]
    fn legacy_step(
        st: &mut LegacyPid,
        cfg: &Config,
        eff: &EffThresholds,
        g: &GaugeTracker,
        chgtype: i64,
        vbat: i64,
        ibat: i64,
        soc: i64,
        cv_only: bool,
        cap: i64,
        ceil: i64,
        dt_ms: i64,
        pps_env: i64,
        mut tgt: i64,
        last_wr: i64,
    ) -> (i64, bool, i64) {
        let err = eff.setpoint - vbat;
        if vbat >= eff.warn {
            st.seen_warn_vbat = true;
            st.ir_drop_hold = false;
        } else if st.seen_warn_vbat && g.fresh && g.dv_mv <= -60 && g.di_ma <= -400 {
            st.ir_drop_hold = true;
        }
        let pps_db = chgtype == 8
            && g.seen_fresh
            && vbat < eff.stop
            && tgt < ibat + 220
            && (!g.slow_mode || vbat < eff.warn);
        if err > 0 && (!g.stale || pps_db) {
            st.integral += err * dt_ms / 1000;
        } else if err < 0 {
            if st.integral > 0 {
                st.integral /= 4;
            }
            let mut s = err * dt_ms / 1000;
            if s == 0 {
                s = -1;
            }
            st.integral += s;
        } else if err == 0 {
            st.integral = st.integral * 3 / 4;
        }
        st.integral = st.integral.clamp(-200, 200);
        let mut ddt = dt_ms;
        if g.fresh && (g.dt_ms as i64) > ddt {
            ddt = (g.dt_ms as i64).min(10_000);
        }
        let deriv = (err - st.last_error) * 10_000 / ddt;
        st.last_error = err;
        let sup = !st.ir_drop_hold && vbat < eff.warn && vbat + g.dv_mv.max(0) < eff.warn;
        let ed = if sup && deriv < 0 { 0 } else { deriv };
        let p = cfg.kp * err + cfg.ki * st.integral + cfg.kd * ed;
        let mut adj = if p > 0 { 1 } else if p < 0 { -1 } else { 0 };
        if vbat > eff.setpoint && adj > 0 {
            adj = 0;
        }
        if vbat < eff.setpoint
            && adj < 0
            && (vbat < eff.stop || !g.fresh || g.dv_mv < 8 || vbat + g.dv_mv < eff.setpoint)
        {
            adj = 0;
        }
        if adj > 0 {
            if vbat >= eff.stop {
                adj = 0;
            }
            if vbat >= eff.warn {
                st.warn_tick = (st.warn_tick + 1) % 2;
                if st.warn_tick == 1 {
                    adj = 0;
                }
            }
            if g.stale && !pps_db {
                adj = 0;
            }
            if cv_only {
                adj = 0;
            }
        }
        let clamp_t = |mut t: i64| -> i64 {
            t = t.min(ceil).min(cap);
            if pps_env > 0 {
                t = t.min(pps_env);
            }
            t.max(0)
        };
        let low_f = chgtype == 8 && !cv_only && cfg.ramp_coarse_ma > 0 && !g.slow_mode && vbat < eff.setpoint - 220 && soc < 75;
        let mid_h = chgtype == 8 && !cv_only && cfg.ramp_coarse_ma > 0 && !g.slow_mode && !low_f && vbat < eff.warn;
        let hyst = if chgtype == 8 && vbat < eff.warn && !g.slow_mode && !st.ir_drop_hold { 150 } else { 0 };
        let floor = if low_f { ibat + 450 } else if mid_h { ibat + 250 } else { i64::MAX };
        let hold = adj > 0 && pps_env > 0 && tgt <= pps_env + hyst && (((low_f || mid_h) && tgt >= floor) || (hyst > 0 && tgt >= pps_env));
        let mut sw = false;
        if cv_only && tgt < 300 && vbat < eff.setpoint && adj == 0 {
            tgt = clamp_t(300);
            sw = tgt != last_wr;
        } else if hold {
            tgt = tgt.min(ceil).min(cap).max(0);
            sw = last_wr < 0 || tgt != last_wr;
        } else if adj != 0 {
            let mut cok = false;
            let mut cstep = cfg.ramp_coarse_ma;
            if adj > 0 && cstep > 0 && !st.ir_drop_hold && g.seen_fresh && !g.stale && cap > 0 && tgt < cap * cfg.ramp_coarse_below_pct / 100 {
                if chgtype == 8 {
                    if g.slow_mode {
                        if g.fresh && vbat < eff.warn { cstep = cstep.min(150); cok = true; }
                    } else if vbat < eff.setpoint - 220 && soc < 75 {
                        cstep = (cstep * 2).min(1000); cok = true;
                    } else if vbat < eff.warn {
                        cstep = cstep.min(250); cok = true;
                    }
                } else if vbat < eff.setpoint - 120 {
                    cok = true;
                } else if vbat < eff.warn {
                    cstep = (cstep / 2).max(100); cok = true;
                }
            }
            let mut nxt = if cok { tgt + cstep } else { tgt * (100 + adj) / 100 };
            if adj > 0 && nxt <= tgt { nxt = tgt + 1; }
            if adj < 0 && nxt >= tgt && tgt > 0 { nxt = tgt - 1; }
            tgt = nxt;
            if !cv_only && tgt < 500 { tgt = 500; } else if cv_only && tgt < 300 && vbat < eff.setpoint { tgt = 300; }
            tgt = clamp_t(tgt);
            sw = tgt != last_wr;
        } else if pps_env > 0 && tgt > pps_env + hyst {
            tgt = clamp_t(pps_env);
            sw = tgt != last_wr;
        } else if last_wr < 0 {
            tgt = clamp_t(tgt);
            sw = true;
        }
        (adj, sw, tgt)
    }

    let cfg = Config::default();

    // Replay A: 100W UFCS (cap=9100) full ramp -> warn -> stop -> CV -> thermal derate
    let eff15 = compute_eff_thresholds(&cfg, 15);
    let frames_100w: &[(i64, i64, i64, bool, i64)] = &[
        (4060, 2100, 30, false, 9100),
        (4110, 2800, 31, false, 9100),
        (4190, 4200, 33, false, 9100),
        (4310, 6200, 40, false, 9100),
        (4455, 8100, 50, false, 9100),
        (4495, 8600, 55, false, 9100),
        (4510, 8800, 60, false, 9100),
        (4535, 8800, 70, false, 9100),
        (4558, 7200, 82, false, 9100),
        (4562, 6500, 86, true, 9100),
        (4550, 5200, 88, true, 4800),
    ];
    let mut g_l = GaugeTracker::default();
    let mut g_n = GaugeTracker::default();
    let mut leg = LegacyPid::default();
    let mut newp = PidState::default();
    let mut tgt_l = 2100;
    let mut tgt_n = 2100;
    let mut wr_l = 2100;
    let mut wr_n = 2100;
    g_l.update(4020, 1800, 1000);
    g_n.update_sample(CellMv(4020), CellMa(1800), CellSeries::S2, true, 1000);
    for (i, &(vbat, ibat, soc, cv, ceil)) in frames_100w.iter().enumerate() {
        let ts = 2000 + (i as u64) * 1000;
        g_l.update(vbat, ibat, ts);
        g_n.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, ts);
        let (al, swl, tl) = legacy_step(&mut leg, &cfg, &eff15, &g_l, 15, vbat, ibat, soc, cv, 9100, ceil, 1000, 0, tgt_l, wr_l);
        let out = newp.t_step(&cfg, &eff15, &g_n, 15, 2, vbat, ibat, soc, false, true, cv, 9100, ceil, 1000, 0, tgt_n, wr_n);
        // Note: on thermal drop with adj=0 (frame 10), new arbiter also directly clamps to ceiling (4800)
        // whereas old control.rs did `if target > ceiling { target = ceiling; }` right before pid.step.
        let expected_t = tl.min(ceil);
        assert_eq!(out.target_current, expected_t, "100W UFCS mismatch at tick {}", i);
        assert_eq!(out.adjust, al, "100W UFCS adjust mismatch at tick {}", i);
        if tl <= ceil {
            assert_eq!(out.should_write, swl, "100W UFCS write mismatch at tick {}", i);
        }
        tgt_l = expected_t;
        tgt_n = out.target_current;
        if swl || tl > ceil { wr_l = expected_t; }
        if out.should_write { wr_n = out.target_current; }
    }

    // Replay B: 55W PPS (cap=5000) Scheme C+ Zone 1 open-CC + settle hold -> Zone 3 warn -> pre-brake -> thermal drop
    let eff8 = compute_eff_thresholds(&cfg, 8);
    let frames_55w: &[(i64, i64, i64, bool, i64, i64, bool)] = &[
        // (vbat, ibat, soc, cv, ceil, expected_target, expected_write)
        (3978, 1376, 43, false, 5000, 2500, true),  // Zone 1 coarse +1000mA, arms 2s settle hold
        (3978, 1340, 43, false, 5000, 2500, false), // 1s settle hold (immune to ibat jitter)
        (4015, 1850, 44, false, 5000, 3500, true),  // 2s elapsed -> coarse +1000mA
        (4026, 1950, 44, false, 5000, 3500, false), // 1s settle hold
        (4498, 2700, 70, false, 5000, 2950, true),  // Zone 3 eff.warn -> immediate ibat+250 pullback
        (4548, 3200, 80, false, 5000, 2920, true),  // Zone 3 eff.stop pre-brake: adjust=-1 -> 2920 <= env 2950
        (4540, 2900, 82, false, 2400, 2400, true),  // Stage B thermal ceiling immediate clamp
    ];
    let mut g_n = GaugeTracker::default();
    let mut newp = PidState::default();
    let mut tgt_n = 1500;
    let mut wr_n = 1500;
    g_n.update_sample(CellMv(3925), CellMa(171), CellSeries::S2, true, 1000);
    for (i, &(vbat, ibat, soc, cv, ceil, exp_t, exp_w)) in frames_55w.iter().enumerate() {
        let ts = 2000 + (i as u64) * 1000;
        g_n.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, ts);
        let env_n = compute_pps_envelope_with_ctx(
            &eff8,
            &g_n,
            8,
            vbat,
            ibat,
            soc,
            false,
            true,
            PpsEnvContext {
                target_current: tgt_n,
                ..PpsEnvContext::default()
            },
        );
        let out = newp.t_step(
            &cfg, &eff8, &g_n, 8, 2, vbat, ibat, soc, false, true, cv, 5000, ceil, 1000, env_n,
            tgt_n, wr_n,
        );
        assert_eq!(out.target_current, exp_t, "55W PPS Scheme C+ mismatch at tick {}", i);
        assert_eq!(out.should_write, exp_w, "55W PPS Scheme C+ write mismatch at tick {}", i);
        tgt_n = out.target_current;
        if out.should_write {
            wr_n = out.target_current;
        }
    }

    // Replay C: 33W UFCS (cap=3000) 2-tick coarse ramp -> steady cap
    let mut g_l = GaugeTracker::default();
    let mut g_n = GaugeTracker::default();
    let mut leg = LegacyPid::default();
    let mut newp = PidState::default();
    g_l.update(3901, 0, 1000);
    g_n.update_sample(CellMv(3901), CellMa(0), CellSeries::S2, true, 1000);
    let mut tgt_l = 2476;
    let mut tgt_n = 2476;
    let mut wr_l = 2476;
    let mut wr_n = 2476;
    for (i, &(vbat, ibat)) in [(4079, 2476), (4082, 2600), (4120, 2980)].iter().enumerate() {
        let ts = 2000 + (i as u64) * 1000;
        g_l.update(vbat, ibat, ts);
        g_n.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, ts);
        let (al, swl, tl) = legacy_step(&mut leg, &cfg, &eff15, &g_l, 15, vbat, ibat, 47, false, 3000, 3000, 1000, 0, tgt_l, wr_l);
        let out = newp.t_step(&cfg, &eff15, &g_n, 15, 2, vbat, ibat, 47, false, true, false, 3000, 3000, 1000, 0, tgt_n, wr_n);
        assert_eq!((out.adjust, out.should_write, out.target_current), (al, swl, tl), "33W UFCS mismatch at tick {}", i);
        tgt_l = tl;
        tgt_n = out.target_current;
        if swl { wr_l = tl; }
        if out.should_write { wr_n = out.target_current; }
    }
    assert_eq!(tgt_n, 3000);
}

#[test]
fn test_phase3_warm_stat_15col_and_unified_temp_bounds_mt6993() {
    // 1. Parse 15-col extended warm_stat & legacy 11-col warm_stat
    let ws15 = parse_warm_stat("1 1 1 440 1 1 1 440 50 2 0 495 500 495 500").unwrap();
    assert_eq!(ws15.u_tgt, Temp01C(495));
    assert_eq!(ws15.u_hi, Temp01C(500));
    assert_eq!(ws15.p_tgt, Temp01C(495));
    assert_eq!(ws15.p_hi, Temp01C(500));
    assert_eq!(ws15.captured_target_temp(Some(15)), Some(Temp01C(495)));
    assert_eq!(ws15.captured_target_temp(Some(8)), Some(Temp01C(495)));

    let ws11 = parse_warm_stat("1 1 1 440 1 0 0 0 20 2 0").unwrap();
    assert_eq!(ws11.u_tgt, Temp01C(0));
    assert_eq!(ws11.captured_target_temp(Some(15)), None);
    assert!(parse_warm_stat("short 1 2").is_none());

    // 2. MT6993 (PLG110, OVER_HIGH=500) eliminates 49.5-50.0C conflict band even if raw cfg=500
    let (base, env) = make_temp_env("mt6993_temp");
    configure_mock_hw(&env, PLG110_HW);
    let pol_plg = DevicePolicy::resolve(&env, 0);
    let cfg_high = Config {
        engage_max_temp: 500,
        engage_resume_temp: 490,
        full_hook_max_temp: 500,
        ..Config::default()
    };

    let tb_no_ws = effective_temp_bounds(&cfg_high, &pol_plg, None);
    assert_eq!(tb_no_ws.engage_max, Temp01C(495));
    assert_eq!(tb_no_ws.full_hook_max, Temp01C(495));
    assert_eq!(tb_no_ws.engage_resume, Temp01C(485)); // clamped to engage_max - 10

    let tb_15 = effective_temp_bounds_for_proto(&cfg_high, &pol_plg, Some(&ws15), Some(15));
    assert_eq!(tb_15.engage_max, Temp01C(495));
    assert_eq!(tb_15.full_hook_max, Temp01C(495));

    // 3. Unknown device (unified policy default=495) honors kernel-captured warm_stat target=495
    let _ = fs::remove_file(env.device_model_cache_file());
    fs::write(env.device_model_cache_file(), "UNKNOWN_MTK\n").unwrap();
    let pol_unk = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_unk.default_engage_max_temp_01c(), Temp01C(495));
    let tb_unk_from_ko = effective_temp_bounds(&cfg_high, &pol_unk, Some(&ws15));
    assert_eq!(tb_unk_from_ko.engage_max, Temp01C(495));

    // 4. WebUI status uses unified effective_temp_bounds: at batt_temp=495, HT_HOLD=1
    fs::write(
        env.cvchg_param_dir.join("warm_stat"),
        "1 1 1 440 1 1 1 440 50 2 0 495 500 495 500\n",
    )
    .unwrap();
    fs::write(
        &env.content_file,
        ",495,480,4420,4418,-6800,62,64,1,15,0,3400,10800,64,1,4550,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st.contains("HT_HOLD=1\n"), "expected HT_HOLD=1 at 49.5C on warm_stat target=495");

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase3_low_fv_ladder_hook_and_single_proto_caps() {
    let (base, env) = make_temp_env("low_fv_ladder");

    // Low-FV 4470mV device (PJD110): PPS setpoint=4460 > clamp=4450 -> MUST enable ladder_hook!
    configure_mock_hw(&env, PJD110_HW);
    let pol_op12 = DevicePolicy::resolve(&env, 0);
    let cfg_op12 = Config::default_for(&pol_op12);
    let eff_pps = compute_eff_thresholds_full(&cfg_op12, 8, true, pol_op12.pps_no_ladder_clamp.0);
    assert_eq!(eff_pps.setpoint, 4460);
    assert!(need_ladder_hook(eff_pps.setpoint_mv(), &pol_op12, 8));
    let eff_ufcs = compute_eff_thresholds_full(&cfg_op12, 15, true, pol_op12.pps_no_ladder_clamp.0);
    assert_eq!(eff_ufcs.setpoint, 4470);
    assert!(need_ladder_hook(eff_ufcs.setpoint_mv(), &pol_op12, 15));

    // High-clamp device (PMB110, pps_clamp=4550): PPS 4550 needs NO ladder_hook, UFCS 4560 DOES.
    configure_mock_hw(&env, PMB110_HW);
    let pol_pmb = DevicePolicy::resolve(&env, 0);
    assert!(!need_ladder_hook(CellMv(4550), &pol_pmb, 8));
    assert!(need_ladder_hook(CellMv(4560), &pol_pmb, 15));

    // Single-protocol trimmed caps
    fs::remove_dir_all(env.vot_dir.join("PPS_CURR")).unwrap();
    let caps = PlatformCaps::probe(&env);
    assert!(caps.is_supported());
    assert!(caps.supports_proto(15));
    assert!(!caps.supports_proto(8));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase3_timer_reset_relative_thresholds_and_anti_glitch_peak() {
    // 1. Floor & peak-drop scaling
    assert_eq!(timer_reset_floor(BusMa(10909)), BusMa(5800)); // 120W GT7 Pro
    assert_eq!(timer_reset_floor(BusMa(9100)), BusMa(5005));  // 100W
    assert_eq!(timer_reset_floor(BusMa(7300)), BusMa(4500));  // 80W
    assert_eq!(timer_reset_floor(BusMa(3000)), BusMa(4500));  // 33W blocked
    assert_eq!(timer_reset_peak_drop_req(BusMa(9100)), 1092);
    assert_eq!(timer_reset_peak_drop_req(BusMa(10500)), 1200);
    assert_eq!(timer_reset_peak_drop_req(BusMa(7000)), 900);

    // 2. GT7 Pro 120W (cap=10909, peak=9100, target=10909): previously deadlocked by peak >= target - 800!
    assert!(eval_timer_reset_throttle(
        BusMa(10909),
        BusMa(10909),
        BusMa(10909),
        BusMa(9100),
        BusMa(7800), // drop=1300 >= 1092, tgt-cur=3109 >= 1000
    ));
    assert!(!eval_timer_reset_throttle(
        BusMa(10909),
        BusMa(10909),
        BusMa(10909),
        BusMa(9100),
        BusMa(8100), // drop=1000 < 1092 -> no trigger
    ));

    // 3. 80W UFCS triggers cleanly when adapter throttles from 7000 -> 5800
    assert!(eval_timer_reset_throttle(
        BusMa(7300),
        BusMa(7300),
        BusMa(7300),
        BusMa(7000),
        BusMa(5800),
    ));

    // 4. 33W and 44W adapters NEVER trigger Timer Reset
    assert!(!eval_timer_reset_throttle(
        BusMa(3000),
        BusMa(3000),
        BusMa(3000),
        BusMa(3000),
        BusMa(1800),
    ));
    assert!(!eval_timer_reset_throttle(
        BusMa(4000),
        BusMa(4000),
        BusMa(4000),
        BusMa(4000),
        BusMa(2500),
    ));

    // 5. Time-window sustained peak tracker rejects 1-tick spikes and <20s bursts
    let mut pt = SustainedPeakTracker::default();
    assert_eq!(pt.observe(BusMa(7000), 0), BusMa(0));
    assert_eq!(pt.observe(BusMa(12_000), 1000), BusMa(0)); // 1-tick glitch does NOT pollute peak!
    for s in 2..=19u64 {
        assert_eq!(pt.observe(BusMa(7100), s * 1000), BusMa(0));
    }
    assert_eq!(pt.observe(BusMa(7100), SUSTAINED_PEAK_WINDOW_MS), BusMa(7000));
    assert_eq!(pt.observe(BusMa(7100), SUSTAINED_PEAK_WINDOW_MS + 1000), BusMa(7100));
    // 15s burst at 10800mA followed by 8900mA plateau must NOT latch 10800mA!
    let base_t = 30_000u64;
    for s in 0..15u64 {
        pt.observe(BusMa(10_800), base_t + s * 1000);
    }
    for s in 15..=40u64 {
        pt.observe(BusMa(8900), base_t + s * 1000);
    }
    assert_eq!(pt.peak_ibus, BusMa(8900), "15s burst must not pollute sustained peak");
    // Genuine 20s sustained plateau at 9100mA DOES update peak to 9100mA
    let plat_t = 80_000u64;
    for s in 0..=20u64 {
        pt.observe(BusMa(9100), plat_t + s * 1000);
    }
    assert_eq!(pt.peak_ibus, BusMa(9100));

    // 6. Post-TIMER_RESET target re-clamp prevents tick-1 surge back to pre-pulse high current
    assert_eq!(
        post_timer_reset_target(BusMa(9100), BusMa(0), false, 500, BusMa(9100), BusMa(9100)),
        BusMa(2000)
    );
    assert_eq!(
        post_timer_reset_target(BusMa(9100), BusMa(4200), false, 500, BusMa(9100), BusMa(9100)),
        BusMa(4700)
    );
}

#[test]
fn test_phase3_kernel_safety_vote_parser_and_adapter_imax_en1() {
    // Real kernel tab format + summary + DEBUG_FORCE_CLIENT + ADAPTER_IMAX + non-safety voters
    let status_norm = "\
UFCS_CURR: DEBUG_FORCE_CLIENT:\t\t\ten=1 v=9100\n\
UFCS_CURR: ADAPTER_IMAX_VOTER:\t\t\ten=1 v=9100\n\
UFCS_CURR: COOL_DOWN_VOTER:\t\t\ten=1 v=3000\n\
UFCS_CURR: SKIN_VOTER:\t\t\ten=1 v=2500\n\
UFCS_CURR: BTB_TEMP_OVER_VOTER:\t\t\ten=0 v=1000\n\
UFCS_CURR: effective=DEBUG_FORCE_CLIENT type=MIN v=9100\n";
    let r0 = parse_kernel_safety_votes(status_norm);
    assert_eq!(r0.vote, None);
    assert_eq!(r0.malformed_lines, 0);

    // Active OEM hardware safety voters: lowest positive wins; SUB_BTB matched; en=1 v=0 is hard_stop
    let status_active = "\
UFCS_CURR: CABLE_MAX_VOTER:\t\t\ten=1 v=5000\n\
UFCS_CURR: SUB_BTB_TEMP_VOTER: en=1, v=3200\n\
UFCS_CURR: USBTEMP_VOTER:\t\t\ten=0 v=0\n\
UFCS_CURR: effective=SUB_BTB_TEMP_VOTER type=MIN v=3200\n";
    let r1 = parse_kernel_safety_votes(status_active);
    let v1 = r1.vote.as_ref().unwrap();
    assert_eq!(v1.voter, "SUB_BTB_TEMP_VOTER");
    assert_eq!(v1.limit, BusMa(3200));
    assert!(!v1.hard_stop);

    let status_stop = "\
PPS_CURR: VERITY_VOTER:\t\t\ten=1 v=4000\n\
PPS_CURR: BTB_TEMP_OVER_VOTER:\t\t\ten=1 v=0\n";
    let r2 = parse_kernel_safety_votes(status_stop);
    let v2 = r2.vote.as_ref().unwrap();
    assert_eq!(v2.voter, "BTB_TEMP_OVER_VOTER");
    assert_eq!(v2.limit, BusMa(0));
    assert!(v2.hard_stop);

    // Malformed lines fail-open (count malformed, never freeze charging)
    let r_bad = parse_kernel_safety_votes("GARBAGE LINE\nUFCS_CURR: BTB_TEMP_OVER_VOTER: en=2 v=abc\n");
    assert_eq!(r_bad.vote, None);
    assert_eq!(r_bad.malformed_lines, 2);

    // Active tracker deduplicates identical observations & logs KERNEL_SAFETY_ACTIVE
    let mut tracker = KernelSafetyShadowTracker::default();
    let l1 = tracker.observe(15, &r1, BusMa(8000));
    assert_eq!(l1.len(), 1);
    assert!(l1[0].contains("KERNEL_SAFETY_ACTIVE") && l1[0].contains("SUB_BTB_TEMP_VOTER"));
    assert!(tracker.observe(15, &r1, BusMa(7500)).is_empty());
    let l_clr = tracker.observe(15, &r0, BusMa(7500));
    assert_eq!(l_clr.len(), 1);
    assert!(l_clr[0].contains("cleared"));

    // Promoted Stage B integration: active KernelSafety vote caps PID output & enforces hard_stop=0
    let cfg = Config::default();
    let eff15 = compute_eff_thresholds(&cfg, 15);
    let mut g_ks = GaugeTracker::default();
    g_ks.update_sample(CellMv(4000), CellMa(3000), CellSeries::S2, true, 1000);
    g_ks.update_sample(CellMv(4050), CellMa(5000), CellSeries::S2, true, 2000);
    let mut pid_ks = PidState::default();
    let out_cap = pid_ks.t_step_ctx(
        &cfg,
        &eff15,
        &g_ks,
        15,
        2,
        4050,
        5000,
        50,
        false,
        true,
        false,
        9100,
        9100,
        1000,
        0,
        5000,
        5000,
        PidStepContext {
            led_on: false,
            cool_mode: false,
            kernel_safety: Some(BusMa(3200)),
        },
    );
    assert_eq!(out_cap.target_current, 3200);
    assert!(out_cap.should_write);
    assert_eq!(out_cap.win_voter, VoteSource::KernelSafety);

    let out_stop = pid_ks.t_step_ctx(
        &cfg,
        &eff15,
        &g_ks,
        15,
        2,
        4050,
        3200,
        50,
        false,
        true,
        false,
        9100,
        9100,
        1000,
        0,
        3200,
        3200,
        PidStepContext {
            led_on: false,
            cool_mode: false,
            kernel_safety: Some(BusMa(0)),
        },
    );
    assert_eq!(out_stop.target_current, 0);
    assert!(out_stop.should_write);
    assert_eq!(out_stop.win_voter, VoteSource::KernelSafety);

    // Normal high CABLE_MAX_VOTER=12000mA never interferes with 9100mA CAP
    let out_cable = pid_ks.t_step_ctx(
        &cfg,
        &eff15,
        &g_ks,
        15,
        2,
        4050,
        8800,
        50,
        false,
        true,
        false,
        9100,
        9100,
        1000,
        0,
        8800,
        8800,
        PidStepContext {
            led_on: false,
            cool_mode: false,
            kernel_safety: Some(BusMa(12000)),
        },
    );
    assert_eq!(out_cable.target_current, 9100);
    assert_eq!(out_cable.win_voter, VoteSource::Cap);

    // read_ufcs_cap_voters & read_proto_status_votes enforce en=1 && v>0 check in one snapshot read
    let (base, env) = make_temp_env("imax_en1");
    fs::write(
        env.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: ADAPTER_IMAX_VOTER:\t\t\ten=0 v=9100\n\
         UFCS_CURR: BASE_MAX_VOTER:\t\t\ten=0 v=4100\n",
    )
    .unwrap();
    assert_eq!(read_ufcs_cap_voters(&env), (0, 0));
    let v0 = crate::control::read_proto_status_votes(&env, 15);
    assert_eq!((v0.adapter_imax, v0.ufcs_base_max), (0, 0));
    assert!(v0.kernel_safety.vote.is_none());
    fs::write(
        env.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: ADAPTER_IMAX_VOTER:\t\t\ten=1 v=9100\n\
         UFCS_CURR: BASE_MAX_VOTER:\t\t\ten=1 v=4100\n\
         UFCS_CURR: CABLE_MAX_VOTER:\t\t\ten=1 v=10000\n",
    )
    .unwrap();
    assert_eq!(read_ufcs_cap_voters(&env), (9100, 4100));
    let v1 = crate::control::read_proto_status_votes(&env, 15);
    assert_eq!((v1.adapter_imax, v1.ufcs_base_max), (9100, 4100));
    assert_eq!(
        v1.kernel_safety.vote.as_ref().map(|v| (v.voter.as_str(), v.limit)),
        Some(("CABLE_MAX_VOTER", BusMa(10_000)))
    );
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase3_cv_deadband_soft_ratchet_dual_term_and_1s_di_ibus() {
    // 1. CV steady-state deadband [setpoint - 5, setpoint] suppresses +1% raise even if stop_zone is tight
    let cfg = Config {
        stop_zone: 4558, // tight stop_zone to verify explicit CV deadband
        ..Config::default()
    };
    let eff = compute_eff_thresholds(&cfg, 15); // sp=4560, deadband=[4555, 4560]
    let mut g = GaugeTracker::default();
    g.update_sample(CellMv(4550), CellMa(3000), CellSeries::S2, true, 1000);
    g.update_sample(CellMv(4556), CellMa(3000), CellSeries::S2, true, 2000);
    let mut pid = PidState {
        integral: 100,
        last_error: 10,
        ..PidState::default()
    };
    let out_db = pid.t_step(&cfg, &eff, &g, 15, 2, 4556, 3000, 70, false, true, false, 9100, 9100, 1000, 0, 3000, 3000);
    assert_eq!(out_db.adjust, 0);
    assert_eq!(out_db.target_current, 3000);
    assert!(!out_db.should_write);

    // Above setpoint still steps down normally
    g.update_sample(CellMv(4562), CellMa(3000), CellSeries::S2, true, 3000);
    let out_dn = pid.t_step(&cfg, &eff, &g, 15, 2, 4562, 3000, 70, false, true, false, 9100, 9100, 1000, 0, 3000, 3000);
    assert_eq!(out_dn.adjust, -1);
    assert!(out_dn.target_current < 3000);

    // 2. Tiered soft ratchet on low/mid-SOC overvolt: caps raise, then smoothly releases below eff.warn
    let cfg_std = Config::default();
    let eff_std = compute_eff_thresholds(&cfg_std, 15);
    let mut pid_r = PidState::default();
    pid_r.latch_overvolt_soft_cap(BusMa(4500), false);
    assert_eq!(pid_r.ratchet.cap, Some(BusMa(4500)));
    pid_r.freeze_raise = false;
    let mut gr = GaugeTracker::default();
    gr.update_sample(CellMv(4440), CellMa(4200), CellSeries::S2, true, 1000);
    // Frame 1 below warn: soft_cap stays at 4500, coarse ramp paused -> capped <= 4500
    gr.update_sample(CellMv(4450), CellMa(4250), CellSeries::S2, true, 2000);
    let r1 = pid_r.t_step(&cfg_std, &eff_std, &gr, 15, 2, 4450, 4250, 50, false, true, false, 9100, 9100, 1000, 0, 4480, 4480);
    assert!(r1.target_current <= 4500);
    // Frame 2 below warn (2nd fresh stable hit): soft_cap gently lifts by 400mA -> 4900
    gr.update_sample(CellMv(4455), CellMa(4300), CellSeries::S2, true, 3000);
    let _ = pid_r.t_step(&cfg_std, &eff_std, &gr, 15, 2, 4455, 4300, 50, false, true, false, 9100, 9100, 1000, 0, r1.target_current, r1.target_current);
    assert_eq!(pid_r.ratchet.cap, Some(BusMa(4900)));

    // 3. Dual-condition full-charge termination (Scheme A unified ibat_ibus + 30s CV tail fallback)
    let mut ft = FullTermTracker::default();
    // 1S cell 2600mA -> ibat_ibus=1300 > 1100 -> no primary cutoff
    assert_eq!(
        ft.step(&cfg_std, &eff_std, FullTermSample { cv_only: true, ui_soc: 100, discharging: false, vbat: CellMv(4555), ibat_ibus: BusMa(1300), now_ms: 1000 }),
        FullTermOutcome::None
    );
    // 1S cell 2000mA -> ibat_ibus=1000 <= 1100 -> Primary after 3 ticks
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { cv_only: true, ui_soc: 100, discharging: false, vbat: CellMv(4555), ibat_ibus: BusMa(1000), now_ms: 2000 }), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { cv_only: true, ui_soc: 100, discharging: false, vbat: CellMv(4555), ibat_ibus: BusMa(1000), now_ms: 3000 }), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { cv_only: true, ui_soc: 100, discharging: false, vbat: CellMv(4555), ibat_ibus: BusMa(1000), now_ms: 4000 }), FullTermOutcome::Primary);

    // Tail fallback at SOC=98, cv_only=true, vbat >= setpoint - 15, ibat_ibus <= 350 for 30s
    ft = FullTermTracker::default();
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { cv_only: true, ui_soc: 98, discharging: false, vbat: CellMv(4545), ibat_ibus: BusMa(340), now_ms: 10_000 }), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { cv_only: true, ui_soc: 98, discharging: false, vbat: CellMv(4548), ibat_ibus: BusMa(320), now_ms: 39_000 }), FullTermOutcome::None);
    assert_eq!(
        ft.step(&cfg_std, &eff_std, FullTermSample { cv_only: true, ui_soc: 98, discharging: false, vbat: CellMv(4550), ibat_ibus: BusMa(310), now_ms: 40_000 }),
        FullTermOutcome::TailFallback { duration_ms: 30_000 }
    );

    // 4. 1S GaugeTracker cross-regime 5V <-> 11V transition produces exact di_ibus=0
    let mut g1s = GaugeTracker::default();
    g1s.update_sample(CellMv(4100), CellMa(2000), CellSeries::S1, false, 1000); // 5V buck: ibus=2000
    assert_eq!(g1s.last_ibus, BusMa(2000));
    g1s.update_sample(CellMv(4150), CellMa(4000), CellSeries::S1, true, 2000);  // 11V 2:1 CP: ibus=2000
    assert_eq!(g1s.last_ibus, BusMa(2000));
    assert_eq!(g1s.di_ma, 2000);
    assert_eq!(g1s.di_ibus, 0);

    // 5. Relative thermal anti-windup margin
    assert_eq!(thermal_anti_windup_margin(BusMa(9100)), 600);
    assert_eq!(thermal_anti_windup_margin(BusMa(5000)), 600);
    assert_eq!(thermal_anti_windup_margin(BusMa(3000)), 360);
    assert_eq!(thermal_anti_windup_margin(BusMa(2000)), 300);
}

#[test]
fn test_phase3_proto_switch_and_cell_series_hot_reload() {
    let (base, env) = make_temp_env("p3_state_trans");
    let mut ctl = Controller::new(env.clone());
    assert_eq!(ctl.engine.policy.cell_series, CellSeries::S2);

    // Engage UFCS 15 via step_tick first so ActiveSession owns gauge/pid/target cleanly
    let out_eng = ctl.engine.step_tick(&TickObs {
        now_ms: 1000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            vbat_mv: 4300,
            ibat_ma: 6000,
            wired_vbus_mv: 10_000,
            ui_soc: 50,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    ctl.apply_tick_output(out_eng);
    assert_eq!(ctl.engine.active().unwrap().gauge.last_ibus, BusMa(6000));

    // 1. Hot-reload CELL_SERIES=0 -> CELL_SERIES=1 updates policy, eff, resets peak & resyncs gauge
    std::thread::sleep(std::time::Duration::from_millis(15));
    assert!(conf_update_keys(&env, &["CELL_SERIES=1".to_string()], false));
    ctl.reload_conf_if_changed();
    assert_eq!(ctl.engine.policy.cell_series, CellSeries::S1);
    assert_eq!(ctl.engine.policy.cell_series_source, "conf");
    assert_eq!(ctl.engine.active().unwrap().gauge.last_ibus, BusMa(3000));
    assert_eq!(ctl.engine.active().unwrap().gauge.di_ibus, 0);

    // 2. Direct PROTO_SWITCH (UFCS 15 -> PPS 8) clears UFCS_CURR, drops old ActiveSession & re-initializes PPS
    assert!(set_disable_node(&env, "UFCS_CURR", 1));
    {
        let a = ctl.engine.active_mut().unwrap();
        a.pid.integral = 180;
        a.pid.seen_warn_vbat = true;
        a.pid.ir_drop_hold = true;
        a.pid.ratchet.cap = Some(BusMa(4000));
        a.gauge.slow_mode = true;
    }
    let out_sw = ctl.engine.step_tick(&TickObs {
        now_ms: 50_000,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            vbat_mv: 4320,
            ibat_ma: 2400, // 1S high-V => ibat_ibus=1200 => init=(1200+500)=1700
            wired_vbus_mv: 9000,
            ui_soc: 50,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    ctl.apply_tick_output(out_sw);
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("UFCS_CURR/force_active"))
            .unwrap()
            .trim(),
        "0"
    );
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("PPS_CURR/force_active"))
            .unwrap()
            .trim(),
        "1"
    );
    assert_eq!(ctl.engine.eff.setpoint, 4550);
    let a = ctl.engine.active().unwrap();
    assert_eq!(a.proto, FastProto::Pps);
    assert!(!a.pid.seen_warn_vbat);
    assert!(!a.pid.ir_drop_hold);
    assert_eq!(a.pid.ratchet.cap, None);
    assert!(!a.gauge.slow_mode);
    assert!(a.target.0 >= 1700);

    ctl.disarm_cleanup_for_test();
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase4_status_policy_caps_mt6993_3a_and_trimmed() {
    let (base, env) = make_temp_env("p4_policy_caps");

    // 1. MT6993 (PLG110, OVER_HIGH=500, 1S, 4550mV) with 15-col warm_stat
    configure_mock_hw(&env, PLG110_HW);
    fs::write(
        env.cvchg_param_dir.join("warm_stat"),
        "1 1 1 440 1 1 1 440 50 2 0 495 500 495 500\n",
    )
    .unwrap();
    // Lower user ENGAGE_MAX_TEMP to 460 -> POLICY_ENGAGE_MAX_TEMP must still expose device/kernel ceiling 495
    let (rc_set, set_out) = dispatch_webui(
        &env,
        &[
            "set_conf".into(),
            "ENGAGE_MAX_TEMP=460".into(),
            "ENGAGE_RESUME_TEMP=440".into(),
            "FULL_HOOK_MAX_TEMP=460".into(),
        ],
    );
    assert_eq!(rc_set, 0, "{}", set_out);
    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st.contains("POLICY_FV_DEFAULT=4550\n"));
    assert!(st.contains("POLICY_WARM_TARGET=495\n"));
    assert!(st.contains("POLICY_OVER_HIGH=500\n"));
    assert!(st.contains("POLICY_ENGAGE_MAX_TEMP=495\n"));
    assert!(st.contains("POLICY_TERM_CURR_SCOPE=bus_11v\n"));
    assert!(st.contains("CFG_ENGAGE_MAX_TEMP=460\n"));

    // 2. 3A low-FV device (PJD110: 4470mV, PPS clamp=4450, validate_max=4460, pps_cap=3000)
    configure_mock_hw(&env, PJD110_HW);
    let _ = fs::remove_file(&env.conf_path);
    fs::write(
        env.cvchg_param_dir.join("warm_stat"),
        "1 1 1 440 1 0 0 0 20 2 0\n",
    )
    .unwrap();
    let (rc2, st2) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc2, 0);
    assert!(st2.contains("POLICY_FV_DEFAULT=4470\n"));
    assert!(st2.contains("POLICY_PPS_CLAMP_MV=4450\n"));
    assert!(st2.contains("POLICY_PPS_VALIDATE_MAX_MV=4460\n"));
    assert!(st2.contains("POLICY_PPS_CAP_MAX=3000\n"));
    assert!(st2.contains("POLICY_WARM_TARGET=495\n"));
    assert!(st2.contains("POLICY_OVER_HIGH=510\n"));
    assert!(st2.contains("POLICY_ENGAGE_MAX_TEMP=495\n"));

    // 3. Trimmed device missing PPS_CURR, VOOC_DISABLE, shell_back, PLC_FORCE_BUCK
    fs::remove_dir_all(env.vot_dir.join("PPS_CURR")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("VOOC_DISABLE")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("PLC_FORCE_BUCK")).unwrap();
    fs::remove_dir_all(env.thermal_root.join("thermal_zone42")).unwrap();
    let _ = fs::remove_file(env.shell_back_cache_file());
    let (rc3, st3) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc3, 0);
    assert!(st3.contains("CAPS_UFCS=1\n"));
    assert!(st3.contains("CAPS_PPS=0\n"));
    assert!(st3.contains("CAPS_UFCS_DISABLE=1\n"));
    assert!(st3.contains("CAPS_VOOC_DISABLE=0\n"));
    assert!(st3.contains("CAPS_PPS_DISABLE=1\n"));
    assert!(st3.contains("CAPS_SHELL_INJECT=0\n"));
    assert!(st3.contains("CAPS_PLC_BUCK=0\n"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase4_state_ht_fast_path_and_cell_series_webui() {
    let (base, env) = make_temp_env("p4_state_cs");

    // 1. read_ht_active_fast prefers .state over cvchg.log
    fs::write(env.log_file(), "[12:00:00] HIGH_TEMP_HOLD temp=500\n").unwrap();
    fs::write(env.state_file(), "PHASE=engaged\nENGAGED=1\n").unwrap();
    assert!(!read_ht_active_fast(&env, 99999));

    fs::write(env.log_file(), "[12:00:00] ENGAGE type=15\n").unwrap();
    fs::write(env.state_file(), "PHASE=high_temp\nENGAGED=0\n").unwrap();
    assert!(read_ht_active_fast(&env, 99999));
    assert!(!read_ht_active_fast(&env, 0));

    // Missing .state falls back to cvchg.log
    fs::remove_file(env.state_file()).unwrap();
    fs::write(env.log_file(), "[12:00:00] HIGH_TEMP_RELEASE temp=500\n").unwrap();
    assert!(read_ht_active_fast(&env, 99999));

    // 2. CELL_SERIES read/write via webui set_conf
    let (rc_set1, out1) = dispatch_webui(&env, &["set_conf".into(), "CELL_SERIES=1".into()]);
    assert_eq!(rc_set1, 0, "{}", out1);
    let (rc_st1, st1) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc_st1, 0);
    assert!(st1.contains("CELL_SERIES=1\n"));
    assert!(st1.contains("CFG_CELL_SERIES=1\n"));

    let (rc_bad, out_bad) = dispatch_webui(&env, &["set_conf".into(), "CELL_SERIES=3".into()]);
    assert_ne!(rc_bad, 0);
    assert!(out_bad.contains("CODE=invalid_value\n"));

    let (rc_set0, _) = dispatch_webui(&env, &["set_conf".into(), "CELL_SERIES=0".into()]);
    assert_eq!(rc_set0, 0);
    let (rc_st0, st0) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc_st0, 0);
    assert!(st0.contains("CELL_SERIES=2\n"));
    assert!(st0.contains("CFG_CELL_SERIES=0\n"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase4_csv_series_metadata_and_prune_cache_reuse() {
    use std::os::unix::fs::MetadataExt;
    let (base, env) = make_temp_env("p4_csv_meta_cache");

    // Host is PJZ110 (2S). Write a 1S session CSV with `start series=1S` and a legacy CSV without `series=`.
    let csv_1s = "\
epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
1700000000,init,,,,,,,start series=1S\n\
1700000001,50,4000,-5000,350,10000,15,2500,adj=0 err=0 int=0\n\
1700000061,51,4000,-5000,352,10000,15,2500,adj=0 err=0 int=0\n";
    fs::write(env.log_dir.join("cvchg-run-1700000000.csv"), csv_1s).unwrap();

    let csv_legacy = "\
epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
1700001000,init,,,,,,,,start\n\
1700001001,50,4000,-5000,350,10000,15,5000,adj=0 err=0 int=0\n\
1700001061,51,4000,-5000,352,10000,15,5000,adj=0 err=0 int=0\n";
    fs::write(env.log_dir.join("cvchg-run-1700001000.csv"), csv_legacy).unwrap();

    // 1S CSV computes 1S power (4V * 5A = 20.0W, 60s => 0.33Wh) even on a 2S host
    let (rc1, out1) = dispatch_webui(&env, &["csv_read".into(), "cvchg-run-1700000000.csv".into()]);
    assert_eq!(rc1, 0, "{}", out1);
    assert!(out1.contains("CELL_SERIES=1\n"), "{}", out1);
    assert!(out1.contains("PEAK_W=20.0\n"), "{}", out1);
    assert!(out1.contains("CHARGE_WH=0.33\n"), "{}", out1);

    // Legacy CSV without `series=` falls back to host 2S policy (2 * 4V * 5A = 40.0W, 60s => 0.67Wh)
    let (rc2, out2) = dispatch_webui(&env, &["csv_read".into(), "cvchg-run-1700001000.csv".into()]);
    assert_eq!(rc2, 0, "{}", out2);
    assert!(out2.contains("CELL_SERIES=2\n"), "{}", out2);
    assert!(out2.contains("PEAK_W=40.0\n"), "{}", out2);
    assert!(out2.contains("CHARGE_WH=0.67\n"), "{}", out2);

    // cmd_csv_prune_empty reuses .csv_rows.cache for .csv.gz without forking gzip -dc:
    // Create two non-gzip dummy .csv.gz files; if gzip -dc were invoked, count_csv_rows would return 0
    // and delete BOTH. With cache hit (`rows=50` vs `rows=1`), only the cached 1-row file is deleted!
    let gz_keep = env.log_dir.join("cvchg-run-1700002000.csv.gz");
    let gz_drop = env.log_dir.join("cvchg-run-1700003000.csv.gz");
    fs::write(&gz_keep, b"not_valid_gzip_keep").unwrap();
    fs::write(&gz_drop, b"not_valid_gzip_drop").unwrap();
    let m_keep = fs::metadata(&gz_keep).unwrap();
    let m_drop = fs::metadata(&gz_drop).unwrap();
    let cache_body = format!(
        "cvchg-run-1700002000.csv.gz|{}|{}|50\ncvchg-run-1700003000.csv.gz|{}|{}|1\n",
        m_keep.len(),
        m_keep.mtime(),
        m_drop.len(),
        m_drop.mtime()
    );
    fs::write(env.csv_cache_file(), cache_body).unwrap();

    let (rc_pr, out_pr) = dispatch_webui(&env, &["csv_prune_empty".into()]);
    assert_eq!(rc_pr, 0, "{}", out_pr);
    assert!(out_pr.contains("DELETED=1\n"), "{}", out_pr);
    assert!(gz_keep.is_file(), "cached 50-row gz must be kept without gzip -dc");
    assert!(!gz_drop.exists(), "cached 1-row gz must be pruned");
    let updated_cache = fs::read_to_string(env.csv_cache_file()).unwrap();
    assert!(updated_cache.contains("cvchg-run-1700002000.csv.gz|"));
    assert!(!updated_cache.contains("cvchg-run-1700003000.csv.gz|"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_scheme_c_plus_issue2_pps_screen_on_shunt_and_zone2_transitions() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 8); // OP13 PPS: sp=4550, warn=4495, stop=4530, pre_warn=4435

    // 1. Issue #2 replay: OP13 55W PPS screen-on (led_on=true), vbat=4000..4350mV,
    // heavy load shunting ibat down to 49..1200mA + transient discharge spike.
    // Target MUST NOT collapse to 1200-1500mA and MUST climb smoothly to 5000mA.
    let mut g = GaugeTracker::default();
    let mut pid = PidState::default();
    g.update_sample(CellMv(4171), CellMa(3760), CellSeries::S2, true, 1000);
    let mut tgt = 4090;
    let mut wr = 4090;
    let issue2_ticks: &[(i64, i64, i64, bool)] = &[
        (4058, 900, 45, false),
        (4020, 49, 45, false),
        (4000, 0, 45, true), // transient discharging spike
        (4018, 197, 45, false),
        (4045, 650, 46, false),
        (4310, 480, 76, false), // vbat >= 4300 && soc >= 75: previously slammed to 1200mA!
        (4350, 320, 78, false),
    ];
    for (i, &(vbat, ibat, soc, disch)) in issue2_ticks.iter().enumerate() {
        let ts = 2000 + (i as u64) * 1000;
        g.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, ts);
        pid.observe_dynamics(&eff, &g, CellSeries::S2, CellMv(vbat), true, true);
        let env = compute_pps_envelope_with_ctx(
            &eff,
            &g,
            8,
            vbat,
            ibat,
            soc,
            disch,
            true,
            PpsEnvContext {
                led_on: true,
                cool_mode: false,
                high_r_mode: pid.dcir.high_r_mode,
                ir_drop_hold: pid.ir_drop_hold,
                target_current: tgt,
                            ..PpsEnvContext::default()
        },
        );
        assert_eq!(env, 0, "Zone 1 open-CC must not cap by ibat at tick {}", i);
        let out = pid.t_step_ctx_raw(
            &cfg,
            &eff,
            &g,
            8,
            2,
            vbat,
            ibat,
            soc,
            disch,
            true,
            false,
            5000,
            5000,
            1000,
            env,
            tgt,
            wr,
            PidStepContext {
                led_on: true,
                cool_mode: false,
                kernel_safety: None,
            },
        );
        assert!(
            out.target_current >= 4090,
            "Issue #2 regression: target dropped to {} at tick {}",
            out.target_current,
            i
        );
        tgt = out.target_current;
        if out.should_write {
            wr = out.target_current;
        }
    }
    assert_eq!(tgt, 5000, "screen-on 55W PPS must still ramp cleanly to 5000mA cap");

    // 2. Zone 2 (4435 <= vbat < 4495) under screen-on load:
    //    - Small +8mV jitter at 4450mV freezes target at 4500mA (no pullback, no further raise).
    let mut g2 = GaugeTracker::default();
    let mut pid2 = PidState::default();
    g2.update_sample(CellMv(4442), CellMa(1780), CellSeries::S2, true, 1000);
    g2.update_sample(CellMv(4450), CellMa(1800), CellSeries::S2, true, 2000);
    let env_z2 = compute_pps_envelope_with_ctx(
        &eff,
        &g2,
        8,
        4450,
        1800,
        78,
        false,
        true,
        PpsEnvContext {
            led_on: true,
            target_current: 4500,
            ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_z2, 4500, "Zone 2 screen-on must freeze without pulling back to 2300mA");
    let o_z2 = pid2.t_step_ctx(
        &cfg,
        &eff,
        &g2,
        8,
        2,
        4450,
        1800,
        78,
        false,
        true,
        false,
        5000,
        5000,
        1000,
        env_z2,
        4500,
        4500,
        PidStepContext {
            led_on: true,
            cool_mode: false,
            kernel_safety: None,
        },
    );
    assert_eq!(o_z2.target_current, 4500);
    assert!(!o_z2.should_write);

    //    - Sudden screen-off load relief pushing vbat 4450 -> 4480 (+30mV, >= 25mV & projects >= eff.warn):
    //      Zone 2 rising_fast immediately engages base_env = ibat + 500 even before crossing 4495mV.
    g2.update_sample(CellMv(4480), CellMa(3100), CellSeries::S2, true, 3000);
    let env_relief = compute_pps_envelope_with_ctx(
        &eff,
        &g2,
        8,
        4480,
        3100,
        78,
        false,
        true,
        PpsEnvContext {
            led_on: false,
            target_current: 4500,
            ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_relief, 3600);

    //    - Screen-off in tight Zone 2 (4470mV >= eff.warn - 30 = 4465mV) smoothly pulls down to ibat+500.
    g2.update_sample(CellMv(4470), CellMa(2600), CellSeries::S2, true, 4000);
    let env_tight = compute_pps_envelope_with_ctx(
        &eff,
        &g2,
        8,
        4470,
        2600,
        78,
        false,
        true,
        PpsEnvContext {
            led_on: false,
            target_current: 4500,
            ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_tight, 3100);

    //    - Entering Zone 3 (vbat >= 4495mV): hard overvoltage envelope ibat + 250 regardless of led_on.
    g2.update_sample(CellMv(4498), CellMa(3200), CellSeries::S2, true, 5000);
    let env_z3 = compute_pps_envelope_with_ctx(
        &eff,
        &g2,
        8,
        4498,
        3200,
        78,
        false,
        true,
        PpsEnvContext {
            led_on: true,
            target_current: 4500,
            ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_z3, 3450);

    // 3. Bounded envelope-band PpsHold (PPS_HOLD_MAX_MS = 2500ms) releases after 3 ticks under cool_mode
    //    so heavy shunt cannot freeze PpsHold indefinitely.
    let mut g_b = GaugeTracker::default();
    let mut pid_b = PidState::default();
    g_b.update_sample(CellMv(4000), CellMa(1000), CellSeries::S2, true, 1000);
    g_b.update_sample(CellMv(4005), CellMa(1000), CellSeries::S2, true, 2000);
    let mut released = false;
    for step_i in 0..4 {
        let out_b = pid_b.t_step_ctx(
            &cfg,
            &eff,
            &g_b,
            8,
            2,
            4005,
            1000,
            45,
            false,
            true,
            false,
            5000,
            5000,
            1000,
            1700, // pps_env slightly above target_current=1600, target >= ibat+450=1450 -> raw_pps_hold
            1600,
            1600,
            PidStepContext {
                led_on: true,
                cool_mode: true,
                kernel_safety: None,
            },
        );
        if step_i < 3 {
            assert_eq!(out_b.target_current, 1600);
            assert!(!out_b.should_write);
        } else {
            assert_eq!(out_b.target_current, 1700);
            assert!(out_b.should_write);
            released = true;
        }
    }
    assert!(released);
    assert_eq!(PPS_HOLD_MAX_MS, 2500);
    assert_eq!(PPS_RAMP_SETTLE_MS, 2000);
    assert_eq!(PPS_PRE_WARN_MARGIN_MV, 60);
    assert_eq!(PPS_PRE_WARN_HIGH_R_MARGIN_MV, 120);

    // 4. ThermalState anti-windup bypass when screen-on shunt depresses ibat while Thermal is limiting.
    let mut th_norm = ThermalState::default();
    let mut th_byp = ThermalState::default();
    th_norm.init = true;
    th_norm.ith_cur = 3000;
    th_norm.reset_window(450, 1000);
    th_byp.init = true;
    th_byp.ith_cur = 3000;
    th_byp.reset_window(450, 1000);
    // After 20s cooling to 42.0C (err = -30, slope < 0) with low ibat=800 (< 3000-600):
    let c_norm = th_norm.step(ThermalInput {
        temp: Temp01C(420),
        cap: BusMa(5000),
        floor: BusMa(910),
        target: Temp01C(450),
        now_ms: 21_000,
        cv_only: false,
        discharging: false,
        v_high_ok: true,
        ibat_ibus: BusMa(800),
        bypass_anti_windup: false,
    });
    let c_byp = th_byp.step(ThermalInput {
        temp: Temp01C(420),
        cap: BusMa(5000),
        floor: BusMa(910),
        target: Temp01C(450),
        now_ms: 21_000,
        cv_only: false,
        discharging: false,
        v_high_ok: true,
        ibat_ibus: BusMa(800),
        bypass_anti_windup: true,
    });
    assert_eq!(c_norm.0, 3000, "screen-off anti-windup must hold ceiling when ibat << ith_cur");
    assert!(c_byp.0 > 3000, "screen-on Thermal-limited bypass must allow ceiling recovery");

    // 5. BatteryLog led_on parsing + screen-on low-V CV_ONLY protection via real step_tick.
    let (base, env) = make_temp_env("scheme_c_cv_led");
    let blog = read_battery_log(&env).unwrap();
    assert!(blog.led_on, "fixture led_on=1 must parse as true");

    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    // Engage at SOC=84 with target ramped up to 4200, then cross SOC=86 while led_on=true at 4250mV
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 1000,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: 84,
            vbat_mv: 4240,
            ibat_ma: 4200,
            batt_temp: 350,
            led_on: true,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    ctl.engine.active_mut().unwrap().target = BusMa(4200);
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 2000,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: 86,
            vbat_mv: 4250,
            ibat_ma: 900,
            batt_temp: 350,
            led_on: true,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    let a = ctl.engine.active().unwrap();
    assert!(a.cv_stage.is_cv_only());
    assert_eq!(
        a.target.0, 4200,
        "screen-on CV_ONLY at low vbat must freeze raise without slashing target to ibat=900"
    );
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_scheme_c_plus_low_temp_cool_mode_and_online_high_r_replays() {
    assert_eq!(LOW_TEMP_HOLD_01C, 150);
    assert_eq!(LOW_TEMP_RESUME_01C, 170);
    assert_eq!(COOL_TEMP_MAX_01C, 220);
    assert_eq!(HIGH_R_COARSE_CAP_MA, 150);

    let cfg = Config::default();
    let eff15 = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500
    let eff8 = compute_eff_thresholds(&cfg, 8); // sp=4550, warn=4495

    // 1. WebUI phase recognizes `low_temp` state cleanly.
    let (base, env) = make_temp_env("scheme_c_low_temp");
    fs::write(env.state_file(), "PHASE=low_temp\nENGAGED=0\n").unwrap();
    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    // Service/ctl pids are 0 in mock env unless ctl is alive; verify state_file phase mapping doesn't break status
    assert!(st.contains("BATT_TEMP="));
    let _ = fs::remove_dir_all(&base);

    // 2. Community replay A: Realme GT7 Pro 17C cool UFCS high-IR log (cvchg-run-1797560864 rows 240..243)
    //    High resistance (167 mOhm + 102 mOhm at vbat >= 4200mV, |di| >= 500mA within 15s) latches high_r_mode;
    //    cool_mode (<22.0C) caps coarse step to <=150mA and engages slope_brake.
    let mut g_gt = GaugeTracker::default();
    let mut pid_gt = PidState::default();
    g_gt.update_sample(CellMv(4285), CellMa(680), CellSeries::S2, true, 1000);
    g_gt.update_sample(CellMv(4397), CellMa(1348), CellSeries::S2, true, 2000); // dv=+112, di=+668 -> 167 mOhm (hit 1)
    pid_gt.observe_dynamics(&eff15, &g_gt, CellSeries::S2, CellMv(4397), true, false);
    assert!(!pid_gt.dcir.high_r_mode);
    assert_eq!(pid_gt.dcir.hits, 1);

    // Next tick: 4397 -> 4492 (+95mV), 1348 -> 2272 (+924mA) -> 102 mOhm (hit 2 within 15s => high_r_mode latched!)
    // Also 4492 + 95 = 4587 >= eff.warn (4500) => slope_brake pauses coarse AND re-enables full KD braking!
    g_gt.update_sample(CellMv(4492), CellMa(2272), CellSeries::S2, true, 3000);
    let o_gt = pid_gt.t_step_ctx(
        &cfg,
        &eff15,
        &g_gt,
        15,
        2,
        4492,
        2272,
        57,
        false,
        true,
        false,
        10909,
        10909,
        1000,
        0,
        2500,
        2500,
        PidStepContext {
            led_on: false,
            cool_mode: true,
            kernel_safety: None,
        },
    );
    assert!(pid_gt.dcir.high_r_mode, "GT7Pro 17C high-IR must latch high_r_mode");
    assert!(
        o_gt.target_current <= 2525,
        "slope_brake + KD must prevent +500mA jump at 4492mV (+95mV), got {}",
        o_gt.target_current
    );

    // Even at low voltage (4100mV) with steady dv=0, cool_mode / high_r_mode caps UFCS coarse step to 150mA.
    g_gt.update_sample(CellMv(4100), CellMa(1200), CellSeries::S2, true, 4000);
    pid_gt.last_error = eff15.setpoint - 4100;
    let o_cool_step = pid_gt.t_step_ctx(
        &cfg,
        &eff15,
        &g_gt,
        15,
        2,
        4100,
        1200,
        55,
        false,
        true,
        false,
        10909,
        10909,
        1000,
        0,
        2500,
        2500,
        PidStepContext {
            led_on: false,
            cool_mode: true,
            kernel_safety: None,
        },
    );
    assert_eq!(o_cool_step.target_current, 2650, "coarse must be capped at +150mA");

    // 2b. Real-device 33W UFCS false-positive guard (OP13 34.8C low-V load jitter at 3870/3933mV, 23s apart)
    //     plus >15s hit-window decay at high voltage MUST NOT falsely latch high_r_mode.
    let mut g_33 = GaugeTracker::default();
    let mut pid_33 = PidState::default();
    g_33.update_sample(CellMv(3931), CellMa(2907), CellSeries::S2, true, 1000);
    g_33.update_sample(CellMv(3870), CellMa(2376), CellSeries::S2, true, 2000); // vbat < 4200 -> ignored
    pid_33.observe_dynamics(&eff15, &g_33, CellSeries::S2, CellMv(3870), true, false);
    g_33.update_sample(CellMv(3893), CellMa(2225), CellSeries::S2, true, 24_000);
    g_33.update_sample(CellMv(3933), CellMa(2650), CellSeries::S2, true, 25_000); // vbat < 4200, |di|<500, r=94 -> ignored
    pid_33.observe_dynamics(&eff15, &g_33, CellSeries::S2, CellMv(3933), true, false);
    assert!(!pid_33.dcir.high_r_mode);
    assert_eq!(pid_33.dcir.hits, 0);

    // Even at high-V >= 4200mV, two isolated spikes > 15s apart decay hit counter back to 1 (no latch).
    g_33.update_sample(CellMv(4250), CellMa(2000), CellSeries::S2, true, 30_000);
    g_33.update_sample(CellMv(4310), CellMa(2550), CellSeries::S2, true, 31_000); // dv=+60, di=+550 -> 109 mOhm (hit 1)
    pid_33.observe_dynamics(&eff15, &g_33, CellSeries::S2, CellMv(4310), true, false);
    assert_eq!(pid_33.dcir.hits, 1);
    g_33.update_sample(CellMv(4260), CellMa(2000), CellSeries::S2, true, 50_000);
    g_33.update_sample(CellMv(4320), CellMa(2550), CellSeries::S2, true, 51_000); // 20s later (>15s) -> resets to hit 1
    pid_33.observe_dynamics(&eff15, &g_33, CellSeries::S2, CellMv(4320), true, false);
    assert!(!pid_33.dcir.high_r_mode);
    assert_eq!(pid_33.dcir.hits, 1);

    // Timer Reset default vbat margin is 25mV (4560 - 25 = 4535mV covers 100W 180s throttle plateau at 4510..4535mV)
    assert_eq!(cfg.timer_reset_vbat_margin, 25);
    assert!(4511 <= eff15.setpoint - cfg.timer_reset_vbat_margin);
    assert!(4535 <= eff15.setpoint - cfg.timer_reset_vbat_margin);

    // 3. Community replay B: OP13 700-cycle aging battery at 27.7C (cool_mode=false, r ~ 156 mOhm)
    //    Proves online high_r_mode latches at room temp, shifts PPS pre_warn to eff.warn-120 (4375mV),
    //    persists across TIMER_RESET, and clears on PROTO_SWITCH.
    let mut g_age = GaugeTracker::default();
    let mut pid_age = PidState::default();
    g_age.update_sample(CellMv(4544), CellMa(2661), CellSeries::S2, true, 1000);
    g_age.update_sample(CellMv(4395), CellMa(1709), CellSeries::S2, true, 2000); // dv=-149, di=-952 -> 156 mOhm (hit 1)
    pid_age.observe_dynamics(&eff15, &g_age, CellSeries::S2, CellMv(4395), true, false);
    g_age.update_sample(CellMv(4475), CellMa(2220), CellSeries::S2, true, 3000); // dv=+80, di=+511 -> 156 mOhm (hit 2)
    pid_age.observe_dynamics(&eff15, &g_age, CellSeries::S2, CellMv(4475), true, false);
    assert!(pid_age.dcir.high_r_mode);
    assert!(pid_age.dcir.last_r_mohm >= 150);

    // Under high_r_mode, PPS pre_warn shifts to 4495 - 120 = 4375mV, so at 4390mV it returns base_env (not 0).
    let env_hr = compute_pps_envelope_with_ctx(
        &eff8,
        &g_age,
        8,
        4390,
        1800,
        65,
        false,
        true,
        PpsEnvContext {
            led_on: true,
            cool_mode: false,
            high_r_mode: pid_age.dcir.high_r_mode,
            ir_drop_hold: false,
            target_current: 4000,
                        ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_hr, 2300, "high_r_mode must apply early PPS buffer at eff.warn-120mV");

    // Persists across TIMER_RESET, resets on PROTO_SWITCH.
    pid_age.reset_after_timer_reset(&eff15, CellMv(4100), 4000);
    assert!(pid_age.dcir.high_r_mode);
    pid_age.reset_for_proto_switch(5000);
    assert!(!pid_age.dcir.high_r_mode);
    assert_eq!(pid_age.dcir.hits, 0);

    // 4. Healthy room-temp battery (30-50 mOhm, both 2S and 1S) NEVER falsely latches high_r_mode.
    let mut g_ok = GaugeTracker::default();
    let mut pid_ok = PidState::default();
    g_ok.update_sample(CellMv(4000), CellMa(1500), CellSeries::S2, true, 1000);
    g_ok.update_sample(CellMv(4045), CellMa(2500), CellSeries::S2, true, 2000); // 45 mOhm
    pid_ok.observe_dynamics(&eff15, &g_ok, CellSeries::S2, CellMv(4045), true, false);
    g_ok.update_sample(CellMv(4085), CellMa(3500), CellSeries::S2, true, 3000); // 40 mOhm
    pid_ok.observe_dynamics(&eff15, &g_ok, CellSeries::S2, CellMv(4085), true, false);
    assert!(!pid_ok.dcir.high_r_mode);

    let mut g_1s = GaugeTracker::default();
    let mut pid_1s = PidState::default();
    g_1s.update_sample(CellMv(4000), CellMa(4000), CellSeries::S1, true, 1000);
    g_1s.update_sample(CellMv(4060), CellMa(6000), CellSeries::S1, true, 2000); // 60mV / 2000mA cell = 30 mOhm
    pid_1s.observe_dynamics(&eff15, &g_1s, CellSeries::S1, CellMv(4060), true, false);
    g_1s.update_sample(CellMv(4120), CellMa(8000), CellSeries::S1, true, 3000); // 30 mOhm
    pid_1s.observe_dynamics(&eff15, &g_1s, CellSeries::S1, CellMv(4120), true, false);
    assert!(!pid_1s.dcir.high_r_mode);
}

#[test]
fn test_dtbo_ufcs_cap_calibration_platform_gate_svooc_warn_and_idle_target_clear() {
    // 1. Manual UFCS_CAP_MAX=13700 still validates & saves cleanly on auto-calibrated OP13 (default=9100)
    let (base, env) = make_temp_env("dtbo_cap_svooc");
    let pol_op13 = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_op13.ufcs_cap_max, BusMa(9100));
    assert_eq!(pol_op13.vooc_max_w, 100);
    assert!(!pol_op13.ufcs_below_svooc());
    let (rc_oc, out_oc) = dispatch_webui(&env, &["set_conf".into(), "UFCS_CAP_MAX=13700".into()]);
    assert_eq!(rc_oc, 0, "manual 13700mA must still be allowed: {}", out_oc);
    let (rc_too_hi, out_hi) = dispatch_webui(&env, &["set_conf".into(), "UFCS_CAP_MAX=13701".into()]);
    assert_ne!(rc_too_hi, 0);
    assert!(out_hi.contains("DETAIL=UFCS_CAP_MAX"));

    // 2. Low-UFCS device (PJD110: UFCS 33W vs SVOOC 100W) auto-calibrates POLICY_UFCS_LT_SVOOC=1 in webui status
    configure_mock_hw(&env, PJD110_HW);
    let (rc_st, st_op12) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc_st, 0);
    assert!(st_op12.contains("POLICY_UFCS_CAP_MAX=3000\n"), "{}", st_op12);
    assert!(st_op12.contains("POLICY_UFCS_MAX_W=33\n"), "{}", st_op12);
    assert!(st_op12.contains("POLICY_SVOOC_MAX_W=100\n"), "{}", st_op12);
    assert!(st_op12.contains("POLICY_UFCS_LT_SVOOC=1\n"), "{}", st_op12);

    // 3. Unknown Oplus device dynamically derives ufcs_cap_max & vooc_max_w from UFCS_CURR:MAX_VOTER + device_power
    clear_mock_dt_and_caches(&env);
    fs::write(env.device_model_cache_file(), "UNKNOWN_OPLUS_X\n").unwrap();
    fs::write(
        env.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: MAX_VOTER:\t\t\ten=1 v=4000\nUFCS_CURR: effective=MAX_VOTER type=Min v=4000\n",
    )
    .unwrap();
    fs::write(env.adp_file.parent().unwrap().join("device_power"), "80000\n").unwrap();
    let pol_unk = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_unk.ufcs_cap_max, BusMa(4000));
    assert_eq!(pol_unk.vooc_max_w, 80);
    assert_eq!(pol_unk.ufcs_max_w(), 44);
    assert!(pol_unk.ufcs_below_svooc());

    // 4. Non-Oplus device (missing vot_dir) fails check_platform_support cleanly
    let mut non_oplus_env = env.clone();
    non_oplus_env.vot_dir = base.join("nonexistent_vot_dir");
    assert!(check_platform_support(&non_oplus_env).is_err());
    assert!(check_platform_support(&env).is_ok());

    // 5. write_state_file clears TARGET_MA=0 when not engaged (Idle phase automatically drops ActiveSession)
    configure_mock_hw(&env, OP13_HW);
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    ctl.engine.phase = ChargePhase::Idle;
    ctl.write_state_file();
    let state_txt = fs::read_to_string(env.state_file()).unwrap();
    assert!(state_txt.contains("PHASE=idle\n"), "{}", state_txt);
    assert!(
        state_txt.contains("TARGET_MA=0\n"),
        "idle/BUS_DROP state must not leak stale TARGET_MA: {}",
        state_txt
    );

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_v230_real_device_replays_3dmark_ir_drop_high_soc_ramp_and_100w_tr_plateau() {
    let cfg = Config::default();
    let eff8 = compute_eff_thresholds(&cfg, 8); // sp=4550, warn=4495, stop=4530
    let eff15 = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500, stop=4530

    // ---- Replay #1: 3DMark SNL heavy GPU shunt at 83% PPS (cvchg-run-1797779940, 23:25:02..23:25:46) ----
    // Session previously reached 4550mV (`seen_warn_vbat=true`), then GPU load pulls ibat 1923->1138 (-785mA)
    // and vbat 4494->4430 (-64mV) while screen is ON (`led_on=true`).
    let mut g_3d = GaugeTracker::default();
    let mut pid_3d = PidState {
        seen_warn_vbat: true,
        integral: 200,
        last_error: eff8.setpoint - 4494,
        ..PidState::default()
    };
    g_3d.update_sample(CellMv(4494), CellMa(1923), CellSeries::S2, true, 1000);
    g_3d.update_sample(CellMv(4430), CellMa(1138), CellSeries::S2, true, 2000); // dv=-64, di=-785
    pid_3d.observe_dynamics(&eff8, &g_3d, CellSeries::S2, CellMv(4430), true, true);
    assert!(
        !pid_3d.ir_drop_hold,
        "screen-on GPU load shunt at high VBUS must NOT latch ir_drop_hold"
    );

    let mut tgt = 2619;
    let mut wr = 2619;
    let snl_ticks: &[(i64, i64)] = &[
        (4430, 1138),
        (4423, 522),
        (4414, 565),
        (4405, 552),
        (4370, 48),
    ];
    for (idx, &(vbat, ibat)) in snl_ticks.iter().enumerate() {
        g_3d.update_sample(
            CellMv(vbat),
            CellMa(ibat),
            CellSeries::S2,
            true,
            3000 + (idx as u64) * 1000,
        );
        pid_3d.observe_dynamics(&eff8, &g_3d, CellSeries::S2, CellMv(vbat), true, true);
        let env = compute_pps_envelope_with_ctx(
            &eff8,
            &g_3d,
            8,
            vbat,
            ibat,
            83,
            false,
            true,
            PpsEnvContext {
                led_on: true,
                cool_mode: false,
                high_r_mode: pid_3d.dcir.high_r_mode,
                ir_drop_hold: pid_3d.ir_drop_hold,
                target_current: tgt,
                            ..PpsEnvContext::default()
        },
        );
        let out = pid_3d.t_step_ctx_raw(
            &cfg,
            &eff8,
            &g_3d,
            8,
            2,
            vbat,
            ibat,
            83,
            false,
            true,
            false,
            5000,
            4986,
            1000,
            env,
            tgt,
            wr,
            PidStepContext {
                led_on: true,
                cool_mode: false,
                kernel_safety: None,
            },
        );
        assert!(
            out.target_current >= 2619,
            "3DMark SNL heavy load must NOT slash PPS target to 1200mA at tick {}: got {}",
            idx,
            out.target_current
        );
        tgt = out.target_current;
        if out.should_write {
            wr = out.target_current;
        }
    }

    // Even if ir_drop_hold IS latched (e.g. brief bus sag), screen-on non-rebound freezes without slashing,
    // whereas screen-off or fast rebound still enforces tight `base_env`.
    let env_ir_on = compute_pps_envelope_with_ctx(
        &eff8,
        &g_3d,
        8,
        4410,
        520,
        83,
        false,
        true,
        PpsEnvContext {
            led_on: true,
            cool_mode: false,
            high_r_mode: false,
            ir_drop_hold: true,
            target_current: 2619,
                        ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_ir_on, 2619);
    // Low-V falling/steady ir_drop_hold freezes safely even with led_on=false (prevents
    // screen-off background-load 10W deadlock), while tight-zone (>= eff.warn - 30mV) or
    // fast upward rebound immediately clamps back to tight `base_env` (1200mA).
    let env_ir_off_low = compute_pps_envelope_with_ctx(
        &eff8,
        &g_3d,
        8,
        4410,
        520,
        83,
        false,
        true,
        PpsEnvContext {
            led_on: false,
            cool_mode: false,
            high_r_mode: false,
            ir_drop_hold: true,
            target_current: 2619,
            ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_ir_off_low, 2619);
    let env_ir_off_tight = compute_pps_envelope_with_ctx(
        &eff8,
        &g_3d,
        8,
        4470,
        520,
        83,
        false,
        true,
        PpsEnvContext {
            led_on: false,
            cool_mode: false,
            high_r_mode: false,
            ir_drop_hold: true,
            target_current: 2619,
            ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_ir_off_tight, 1200);
    let mut g_reb = GaugeTracker::default();
    g_reb.update_sample(CellMv(4380), CellMa(520), CellSeries::S2, true, 1000);
    g_reb.update_sample(CellMv(4410), CellMa(800), CellSeries::S2, true, 2000); // dv=+30 -> rising_fast!
    let env_ir_rebound = compute_pps_envelope_with_ctx(
        &eff8,
        &g_reb,
        8,
        4410,
        520,
        83,
        false,
        true,
        PpsEnvContext {
            led_on: true,
            cool_mode: false,
            high_r_mode: false,
            ir_drop_hold: true,
            target_current: 2619,
            ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_ir_rebound, 1200);

    // Screen-off genuine IR collapse still latches ir_drop_hold cleanly.
    let mut pid_off = PidState {
        seen_warn_vbat: true,
        ..PidState::default()
    };
    let mut g_off = GaugeTracker::default();
    g_off.update_sample(CellMv(4540), CellMa(2600), CellSeries::S2, true, 1000);
    g_off.update_sample(CellMv(4440), CellMa(1700), CellSeries::S2, true, 2000);
    pid_off.observe_dynamics(&eff8, &g_off, CellSeries::S2, CellMv(4440), true, false);
    assert!(pid_off.ir_drop_hold);

    // ---- Replay #2: 89% high-SOC low-vbat plug-in gentle ramp (via real step_tick) ----
    assert_eq!(HIGH_SOC_GENTLE_COARSE_CAP_MA, 100);
    let (base, env) = make_temp_env("v230_high_soc_ramp");
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 1000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 8953,
            ui_soc: 89,
            vbat_mv: 4482,
            ibat_ma: 1201,
            batt_temp: 431,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert_eq!(ctl.engine.active().unwrap().cv_stage, CvStage::HighSocGentleRamp);
    assert_eq!(ctl.engine.target_ma(), 1213, "initial 1201mA + 1% fine step on conservative engage tick");

    // Next fresh frame below eff.warn (4482mV): coarse step capped at +100mA (1213 -> 1313)
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 2000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 8960,
            ui_soc: 89,
            vbat_mv: 4484,
            ibat_ma: 1205,
            batt_temp: 431,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert_eq!(ctl.engine.target_ma(), 1313, "high-SOC deferred ramp must step gently by +100mA");

    // Reaching eff.stop (4530mV) latches CvOnly and clears HighSocGentleRamp
    ctl.engine.active_mut().unwrap().target = BusMa(2350);
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 3000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9050,
            ui_soc: 89,
            vbat_mv: 4530,
            ibat_ma: 2300,
            batt_temp: 431,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(ctl.engine.active().unwrap().cv_stage.is_cv_only());
    assert!(ctl.engine.target_ma() <= 2300, "CV_ONLY at stop must clamp <= ibat=2300, got {}", ctl.engine.target_ma());

    // Guard A: fresh plug-in at soc=89 with vbat >= eff.stop (4535mV) latches CvOnly immediately
    let mut ctl_hi = Controller::new(env.clone());
    ctl_hi.disarm_cleanup_for_test();
    let _ = ctl_hi.engine.step_tick(&TickObs {
        now_ms: 1000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9050,
            ui_soc: 89,
            vbat_mv: 4535,
            ibat_ma: 1500,
            batt_temp: 380,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(ctl_hi.engine.active().unwrap().cv_stage.is_cv_only());

    // Guard B: already-engaged session crossing soc=85 at low vbat (4482mV) latches CvOnly immediately
    let mut ctl_eng = Controller::new(env.clone());
    ctl_eng.disarm_cleanup_for_test();
    let _ = ctl_eng.engine.step_tick(&TickObs {
        now_ms: 1000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9050,
            ui_soc: 84,
            vbat_mv: 4470,
            ibat_ma: 2600,
            batt_temp: 380,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    let _ = ctl_eng.engine.step_tick(&TickObs {
        now_ms: 2000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9050,
            ui_soc: 85,
            vbat_mv: 4482,
            ibat_ma: 2600,
            batt_temp: 380,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(ctl_eng.engine.active().unwrap().cv_stage.is_cv_only());
    let _ = fs::remove_dir_all(&base);

    // ---- Replay #3: OP13 100W 180s throttle plateau at 4510..4535mV (cvchg-run-1797763407) ----
    // Previously missed all 75s because `vbat < 4560 - 50 (4510)` missed `4510..4535mV` by 1mV.
    let mut pk = SustainedPeakTracker::default();
    for s in 0..=20u64 {
        pk.observe(BusMa(9100), s * 1000);
    }
    assert_eq!(pk.peak_ibus, BusMa(9100));
    let mut tr_hits = 0u32;
    for &vbat in &[4510_i64, 4511, 4521, 4535] {
        let vbat_ok = vbat <= eff15.setpoint - cfg.timer_reset_vbat_margin;
        let throttle_ok = eval_timer_reset_throttle(
            BusMa(9100),
            BusMa(9100),
            BusMa(9100),
            pk.peak_ibus,
            BusMa(7312),
        );
        assert!(vbat_ok && throttle_ok, "must qualify for TIMER_RESET at vbat={}", vbat);
        tr_hits += 1;
    }
    assert!(tr_hits >= 3, "3-tick debounce must trigger on 4510..4535mV plateau");
    // Above 4535mV (close to natural CV setpoint 4560mV), Timer Reset stays suppressed.
    assert!(
        !(4536 <= eff15.setpoint - cfg.timer_reset_vbat_margin),
        "4536mV must remain suppressed to protect CV tail"
    );
}

#[test]
fn test_wide_r_25se_slow_ramp_and_healthy_regressions() {
    assert_eq!(WIDE_R_MIN_DI_MA, 1500);
    assert_eq!(WIDE_R_MOHM_THRESH, 90);

    let cfg = Config::default();
    let eff8 = compute_eff_thresholds(&cfg, 8); // sp=4550, warn=4495

    // 1. Aging OP13 2S + CUKTECH 25SE slow PPS ramp (~250mA/s, 100 mOhm).
    //    Every single-frame |di|=250mA < 500mA, so single-frame DCIR stays at 0 hits,
    //    yet wide-window DCIR latches `high_r_mode` once di>=1500mA, span>=2s, vbat>=4250mV.
    let mut g_25se = GaugeTracker::default();
    let mut pid_25se = PidState::default();
    let ramp_25se: &[(i64, i64, u64)] = &[
        (4075, 750, 500),   // init sample (fresh=false)
        (4100, 1000, 1000), // wide_r anchor
        (4125, 1250, 2000),
        (4150, 1500, 3000),
        (4175, 1750, 4000),
        (4200, 2000, 5000),
        (4225, 2250, 6000),
        (4250, 2500, 7000), // di=1500, dv=150, span=6000ms, vbat=4250 -> 100 mOhm => latch!
    ];
    for &(vbat, ibat, t) in ramp_25se {
        g_25se.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, t);
        pid_25se.observe_dynamics(&eff8, &g_25se, CellSeries::S2, CellMv(vbat), true, false);
    }
    assert_eq!(pid_25se.dcir.hits, 0, "single-frame |di|=250mA must bypass single-frame detector");
    assert!(pid_25se.dcir.high_r_mode, "wide-window DCIR must latch aging 100mOhm slow ramp");
    assert_eq!(pid_25se.dcir.last_r_mohm, 100);

    // Once latched, PPS pre_warn shifts to eff.warn - 120 (4375mV), capping at base_env (not 0).
    let env_early = compute_pps_envelope_with_ctx(
        &eff8,
        &g_25se,
        8,
        4385,
        2500,
        72,
        false,
        true,
        PpsEnvContext {
            led_on: true,
            cool_mode: false,
            high_r_mode: pid_25se.dcir.high_r_mode,
            ir_drop_hold: false,
            target_current: 4200,
                        ..PpsEnvContext::default()
        },
    );
    assert_eq!(env_early, 3000);

    // 2. Boundary guards: below 4250mV, span < 2000ms, !v_high_ok, and non-monotonic dip must NOT latch.
    let mut g_lo = GaugeTracker::default();
    let mut pid_lo = PidState::default();
    g_lo.update_sample(CellMv(3975), CellMa(800), CellSeries::S2, true, 500);
    g_lo.update_sample(CellMv(4000), CellMa(1000), CellSeries::S2, true, 1000);
    pid_lo.observe_dynamics(&eff8, &g_lo, CellSeries::S2, CellMv(4000), true, false);
    g_lo.update_sample(CellMv(4180), CellMa(2600), CellSeries::S2, true, 5000); // vbat=4180 < 4250, di=1600, r=112
    pid_lo.observe_dynamics(&eff8, &g_lo, CellSeries::S2, CellMv(4180), true, false);
    assert!(!pid_lo.dcir.high_r_mode, "vbat < 4250mV must not trigger wide-window latch");

    let mut g_fast = GaugeTracker::default();
    let mut pid_fast = PidState::default();
    g_fast.update_sample(CellMv(4120), CellMa(800), CellSeries::S2, true, 500);
    g_fast.update_sample(CellMv(4150), CellMa(1000), CellSeries::S2, true, 1000);
    pid_fast.observe_dynamics(&eff8, &g_fast, CellSeries::S2, CellMv(4150), true, false);
    g_fast.update_sample(CellMv(4320), CellMa(2600), CellSeries::S2, true, 2500); // span=1500ms < 2000ms
    pid_fast.observe_dynamics(&eff8, &g_fast, CellSeries::S2, CellMv(4320), true, false);
    assert!(!pid_fast.dcir.high_r_mode, "span < 2000ms must not trigger wide-window latch");

    let mut g_dip = GaugeTracker::default();
    let mut pid_dip = PidState::default();
    // Keep single-frame |di| <= 400mA (<500mA) so this strictly verifies wide-window anchor reset.
    let dip_seq: &[(i64, i64, u64)] = &[
        (4080, 800, 500),
        (4100, 1000, 1000), // anchor 1000@4100
        (4140, 1400, 2000),
        (4180, 1800, 3000),
        (4220, 2200, 4000),
        (4200, 2000, 5000), // dip resets anchor to 2000@4200
        (4240, 2400, 6000),
        (4280, 2800, 7000), // di vs new anchor = 800 < 1500 (would be 1800 without reset)
    ];
    for &(v, ib, t) in dip_seq {
        g_dip.update_sample(CellMv(v), CellMa(ib), CellSeries::S2, true, t);
        pid_dip.observe_dynamics(&eff8, &g_dip, CellSeries::S2, CellMv(v), true, false);
    }
    assert_eq!(pid_dip.dcir.hits, 0);
    assert!(!pid_dip.dcir.high_r_mode, "non-monotonic current dip must reset wide-window anchor");

    let mut g_5v = GaugeTracker::default();
    let mut pid_5v = PidState::default();
    g_5v.update_sample(CellMv(4080), CellMa(800), CellSeries::S2, false, 500);
    g_5v.update_sample(CellMv(4100), CellMa(1000), CellSeries::S2, false, 1000);
    pid_5v.observe_dynamics(&eff8, &g_5v, CellSeries::S2, CellMv(4100), false, false);
    g_5v.update_sample(CellMv(4300), CellMa(2600), CellSeries::S2, false, 5000);
    pid_5v.observe_dynamics(&eff8, &g_5v, CellSeries::S2, CellMv(4300), false, false);
    assert!(!pid_5v.dcir.high_r_mode, "5V buck (!v_high_ok) must not trigger wide-window latch");

    // 3. Healthy 2S OP13 slow ramp (~44 mOhm, crossing vbat >= 4250mV) MUST evaluate DCIR and NOT latch.
    let mut g_ok2 = GaugeTracker::default();
    let mut pid_ok2 = PidState::default();
    for i in 0..=8 {
        let v = 4200 + i * 11; // 4200..4288mV, ~44 mOhm
        let ib = 1000 + i * 250; // 1000..3000mA
        let t = 1000 + (i as u64) * 1000;
        g_ok2.update_sample(CellMv(v), CellMa(ib), CellSeries::S2, true, t);
        pid_ok2.observe_dynamics(&eff8, &g_ok2, CellSeries::S2, CellMv(v), true, false);
    }
    assert_eq!(pid_ok2.dcir.last_r_mohm, 44, "healthy 2S wide-window test must actually evaluate DCIR");
    assert!(!pid_ok2.dcir.high_r_mode, "healthy 2S (~44mOhm) must not latch high_r_mode");
}

#[test]
fn test_failsafe_memory_derate_and_two_trip_breaker() {
    assert_eq!(FAILSAFE_MAX_TRIPS, 2);

    // 1. Pure helper edge cases.
    assert_eq!(compute_failsafe_derate_cap(4602, 4500, 910, 5000, None), BusMa(3681));
    assert_eq!(compute_failsafe_derate_cap(0, 3588, 910, 5000, None), BusMa(2870));
    assert_eq!(compute_failsafe_derate_cap(600, 600, 910, 5000, None), BusMa(910));
    assert_eq!(compute_failsafe_derate_cap(600, 600, 910, 700, None), BusMa(700));
    // Monotonic tightening: never rises above prev_ovp_cap.
    assert_eq!(
        compute_failsafe_derate_cap(4800, 4800, 910, 5000, Some(BusMa(3681))),
        BusMa(3681)
    );
    assert_eq!(
        compute_failsafe_derate_cap(3500, 3500, 910, 5000, Some(BusMa(3681))),
        BusMa(2800)
    );

    // 2. Real step_tick lifecycle: 1st FAILSAFE -> derate & conservative PPS survive recover;
    //    2nd FAILSAFE -> session breaker latches `PHASE=failsafe_latched`.
    let (base, env) = make_temp_env("fs_memory_breaker");
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64| TickObs {
        now_ms,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 72,
            vbat_mv,
            ibat_ma,
            batt_temp: 235,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    // Engage normally at 4300mV, then hit instant FAILSAFE (>= 4610mV) at 4602mA
    let _ = ctl.engine.step_tick(&mk_obs(1000, 4300, 4602));
    let _ = ctl.engine.step_tick(&mk_obs(2000, 4610, 4602));
    assert!(ctl.engine.is_failsafe_latched());
    assert_eq!(ctl.engine.session.ovp_cap_ma, Some(BusMa(3681)));
    // Recover below failsafe_recover_mv (4200mV)
    let _ = ctl.engine.step_tick(&mk_obs(4000, 4180, 0));
    assert_eq!(ctl.engine.session.failsafe_trip_count, 1);
    assert!(ctl.engine.session.conservative_cell);
    assert_eq!(ctl.engine.effective_cap_ma(), 3681);

    ctl.write_state_file();
    let st1 = fs::read_to_string(env.state_file()).unwrap();
    assert!(!st1.contains("PHASE=failsafe_latched\n"));

    // Re-engage respects derated cap (<= 3681mA)
    let _ = ctl.engine.step_tick(&mk_obs(6000, 4180, 4200));
    assert!(
        ctl.engine.target_ma() <= 3681,
        "re-engage after 1st FAILSAFE must respect derated cap 3681mA, got {}",
        ctl.engine.target_ma()
    );

    // 2nd FAILSAFE latch -> circuit breaker trips on recovery
    let _ = ctl.engine.step_tick(&mk_obs(7000, 4610, 3500));
    assert!(ctl.engine.is_failsafe_latched());
    let _ = ctl.engine.step_tick(&mk_obs(9000, 4180, 0));
    assert_eq!(ctl.engine.session.failsafe_trip_count, 2);
    assert_eq!(ctl.engine.session.ovp_cap_ma, Some(BusMa(2800)));

    ctl.write_state_file();
    let st2 = fs::read_to_string(env.state_file()).unwrap();
    assert!(
        st2.contains("PHASE=failsafe_latched\n"),
        "2nd FAILSAFE recovery must report PHASE=failsafe_latched, got:\n{}",
        st2
    );

    // WebUI CSV summary counts FAILSAFE_BREAKER under PROTECT_HITS.
    let csv_name = "cvchg-run-1799999999.csv";
    let csv_body = "\
epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
1799999999.0,init,,,,,,,start series=2S\n\
1799999999.5,72,4605,4602,235,9200,8,4000,FAILSAFE\n\
1799999999.9,72,4180,0,235,4930,8,0,FAILSAFE_BREAKER\n";
    fs::create_dir_all(&env.log_dir).unwrap();
    fs::write(env.log_dir.join(csv_name), csv_body).unwrap();
    let (rc, out) = dispatch_webui(&env, &["csv_read".into(), csv_name.into()]);
    assert_eq!(rc, 0, "{}", out);
    assert!(out.contains("PROTECT_HITS=2\n"), "expected PROTECT_HITS=2, got:\n{}", out);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_repeat_hard_red_locks_soft_cap_across_cv_only_and_unlatch() {
    assert_eq!(HARD_RED_LOCK_EPISODES, 2);
    assert_eq!(HARD_RED_REPEAT_WINDOW_MS, 120_000);

    let cfg = Config::default();
    let eff8 = compute_eff_thresholds(&cfg, 8); // sp=4550, warn=4495, stop=4530

    // 1. Mid-SOC (71% < 85%) Episode 1: two consecutive 500ms HARD_RED ticks count as ONE episode.
    let mut pid = PidState::default();
    let mut g = GaugeTracker::default();
    assert!(!pid.latch_hard_red_soft_cap(BusMa(3800), false, 10_000));
    assert!(!pid.latch_hard_red_soft_cap(BusMa(3496), false, 10_500));
    assert_eq!(pid.ratchet.episodes, 1);
    assert!(!pid.ratchet.locked);
    assert_eq!(pid.ratchet.cap, Some(BusMa(3496)));

    // Controller mid-SOC CV_ONLY must preserve soft_cap (via real step_tick).
    let (base, env) = make_temp_env("hr_lock_cv");
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 1000,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9100,
            ui_soc: 71,
            vbat_mv: 4400,
            ibat_ma: 3600,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    ctl.engine.active_mut().unwrap().pid.ratchet.cap = Some(BusMa(3496));
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 2000,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9100,
            ui_soc: 71,
            vbat_mv: 4555,
            ibat_ma: 3600,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(ctl.engine.active().unwrap().cv_stage.is_cv_only());
    assert_eq!(
        ctl.engine.active().unwrap().pid.ratchet.cap,
        Some(BusMa(3496)),
        "mid-SOC CV_ONLY must not wipe soft_cap_ma"
    );
    let _ = fs::remove_dir_all(&base);

    // Drop below eff.warn (4495mV) with fresh frame -> re-arms episode detector.
    g.update_sample(CellMv(4540), CellMa(3500), CellSeries::S2, true, 20_000);
    g.update_sample(CellMv(4440), CellMa(2900), CellSeries::S2, true, 21_000);
    pid.observe_dynamics(&eff8, &g, CellSeries::S2, CellMv(4440), true, false);
    assert!(!pid.ratchet.in_episode);

    // 2. Episode 2 within 120s locks `soft_cap_ma` for the session.
    let locked_now = pid.latch_hard_red_soft_cap(BusMa(3200), false, 45_000);
    assert!(locked_now);
    assert!(pid.ratchet.locked);
    assert_eq!(pid.ratchet.episodes, 2);
    assert_eq!(pid.ratchet.cap, Some(BusMa(3200)));

    // Simulate CV_UNLATCH + 5 consecutive fresh frames below eff.warn: cap stays strictly locked at 3200.
    pid.freeze_raise = false;
    for i in 0..5_u64 {
        let v = 4420 + (i as i64) * 5;
        let ib = 2800 + (i as i64) * 50;
        g.update_sample(CellMv(v), CellMa(ib), CellSeries::S2, true, 50_000 + i * 1000);
        let out = pid.t_step_ctx(
            &cfg,
            &eff8,
            &g,
            8,
            2,
            v,
            ib,
            71,
            false,
            true,
            false,
            5000,
            5000,
            1000,
            0,
            3200,
            3200,
            PidStepContext::default(),
        );
        assert_eq!(pid.ratchet.cap, Some(BusMa(3200)));
        assert!(out.target_current <= 3200);
    }

    // Even under permanent_cv (high SOC), locked cap is preserved and monotonically tightened.
    pid.latch_overvolt_soft_cap(BusMa(2900), true);
    assert_eq!(pid.ratchet.cap, Some(BusMa(2900)));
    pid.reset_after_timer_reset(&eff8, CellMv(4300), 60_000);
    assert_eq!(pid.ratchet.cap, Some(BusMa(2900)));
    assert!(pid.ratchet.locked);

    // Full protocol switch clears the lock cleanly.
    pid.reset_for_proto_switch(61_000);
    assert!(!pid.ratchet.locked);
    assert_eq!(pid.ratchet.episodes, 0);
    assert_eq!(pid.ratchet.cap, None);

    // 3. Window expiry: isolated 2nd episode > 120s later resets counter to 1 without locking.
    let mut pid_exp = PidState::default();
    assert!(!pid_exp.latch_hard_red_soft_cap(BusMa(3800), false, 10_000));
    pid_exp.ratchet.in_episode = false;
    assert!(!pid_exp.latch_hard_red_soft_cap(BusMa(3600), false, 150_000));
    assert_eq!(pid_exp.ratchet.episodes, 1);
    assert!(!pid_exp.ratchet.locked);
}

#[test]
fn test_pkx110_1s_pps_ibus_guard_and_wide_r_zero_fp() {
    let cfg = Config::default();
    let dev = test_fixture_policy("PKX110", "6.6-android15-8-4k").expect("PKX110 fixture");
    assert_eq!(dev.cell_series, CellSeries::S1);

    let mut cfg_pkx = cfg.clone();
    cfg_pkx.setpoint = dev.setpoint.0;
    cfg_pkx.pps_setpoint = dev.pps_setpoint.0;
    cfg_pkx.volt_max = dev.volt_max.0;
    cfg_pkx.hard_red = dev.hard_red.0;
    cfg_pkx.failsafe = dev.failsafe.0;
    let eff_pkx = compute_eff_thresholds(&cfg_pkx, 8); // sp=4540, warn=4485, stop=4520

    // 1. Replay actual PKX110 + Lenovo MC-688 ramp (02:09:20..02:09:58): ~51..68 mOhm -> MUST NOT latch high_r_mode.
    let mut g = GaugeTracker::default();
    let mut pid = PidState::default();
    let pkx_ramp: &[(i64, i64, u64)] = &[
        (4248, 3479, 20_000),
        (4285, 4024, 31_000),
        (4372, 5532, 41_000),
        (4470, 7171, 51_000),
        (4529, 8395, 55_000),
        (4539, 8533, 57_000),
        (4551, 8761, 58_000),
    ];
    for &(vbat, ibat, t) in pkx_ramp {
        g.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S1, true, t);
        pid.observe_dynamics(&eff_pkx, &g, CellSeries::S1, CellMv(vbat), true, false);
    }
    assert!(!pid.dcir.high_r_mode, "healthy PKX110 1S MC-688 ramp must not latch high_r_mode");

    // 2. Verify 1S 2:1 CP scaling restores tight PPS envelope & HARD_RED cutback (fixing v2.2.0 bug).
    let ibus_0958 = CellSeries::S1.cell_to_bus(CellMa(8761), true);
    let ibus_1631 = CellSeries::S1.cell_to_bus(CellMa(6395), true);
    assert_eq!(ibus_0958, BusMa(4380));
    assert_eq!(ibus_1631, BusMa(3197));

    let env_stop = compute_pps_env_new(PpsEnvInput {
        eff: &eff_pkx,
        gauge: &g,
        proto: FastProto::Pps,
        series: CellSeries::S1,
        vbat: CellMv(4551),
        ibat_ibus: ibus_0958,
        soc: 67,
        discharging: false,
        v_high_ok: true,
        ctx: PpsEnvContext::default(),
    })
    .map(|v| v.0)
    .unwrap_or(0);
    assert_eq!(
        env_stop, 4255,
        "1S STOP_ZONE fast-rise must clamp to cell-side -250mA (ibus-125 = 4255mA), not ibus-250 or 8511mA"
    );

    let cut = TwoStageArbiter::build_hard_red_cut(FastProto::Pps, false, ibus_1631, BusMa(4464), BusMa(4464));
    assert!(
        cut.target.0 <= ibus_1631.0 - 250,
        "1S HARD_RED must cut below ibus-250 ({}), got {}",
        ibus_1631.0 - 250,
        cut.target.0
    );
}

#[test]
fn test_diag_bundle_pure_rust_zip_crc32_and_dmesg_whitelist() {
    use crate::bundle::{crc32_ieee, filter_dmesg_charging_lines};

    // 1. Standard IEEE 802.3 CRC-32 test vector
    assert_eq!(crc32_ieee(b"123456789"), 0xcbf4_3926);
    assert_eq!(crc32_ieee(b""), 0);

    // 2. dmesg whitelist strictly keeps charging-driver lines & drops unrelated / cmdline lines
    let sample_dmesg = "\
[    0.000000] Kernel command line: androidboot.serialno=SECRET123 oplus_chg.debug=1\n\
[   10.100000] wlan0: connected to SSID_PRIVATE\n\
[  100.200000] [oplus_chg][INFO]: state_keep_update_cpa_power: cpa_power=55000\n\
[  101.300000] cvchg: warm_hook armed target=500\n\
[  102.400000] binder: 1234:5678 transaction failed\n\
[  103.500000] [oplus_pps]: wired_online=1 chg_type=8\n";
    let (filtered, count) = filter_dmesg_charging_lines(sample_dmesg, 2);
    assert_eq!(count, 2, "must cap at max_lines=2: {}", filtered);
    assert!(!filtered.contains("SECRET123"), "boot cmdline serialno must be excluded");
    assert!(!filtered.contains("SSID_PRIVATE"), "non-charging wlan line must be excluded");
    assert!(!filtered.contains("binder:"), "non-charging binder line must be excluded");
    assert!(filtered.contains("warm_hook armed"));
    assert!(filtered.contains("wired_online=1"));

    // 3. End-to-end WebUI `export bundle` builds valid PKZIP with verified CRC-32 & empty-CSV skip
    let (base, env) = make_temp_env("diag_bundle");
    fs::create_dir_all(&env.log_dir).unwrap();
    fs::write(env.log_file(), "[12:00:00] ENGAGE type=15 soc=50\n").unwrap();
    fs::write(env.state_file(), "PHASE=engaged\nENGAGED=1\n").unwrap();
    // 1-row empty CSV must be skipped; valid 3-row CSV must be included
    fs::write(
        env.log_dir.join("cvchg-run-1700000001.csv"),
        "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n1700000001.0,init,,,,,,,start series=2S\n",
    )
    .unwrap();
    fs::write(
        env.log_dir.join("cvchg-run-1700000002.csv"),
        "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
         1700000002.0,init,,,,,,,start series=2S\n\
         1700000003.0,50,4100,3000,320,8600,15,3000,adj=1 err=460 int=0\n\
         1700000004.0,50,4120,3500,321,8700,15,3500,adj=1 err=440 int=100\n",
    )
    .unwrap();

    let (rc, out) = dispatch_webui(&env, &["export".into(), "bundle".into(), "dmesg=0".into()]);
    assert_eq!(rc, 0, "export bundle failed: {}", out);
    assert!(out.contains("RESULT=ok\n"), "{}", out);
    assert!(out.contains("CSV_COUNT=1\n"), "must skip 1-row empty CSV: {}", out);
    assert!(out.contains("DMESG_LINES=0\n"), "dmesg=0 must skip dmesg: {}", out);

    let zip_path = out
        .lines()
        .find_map(|l| l.strip_prefix("PATH="))
        .expect("PATH line missing");
    let raw = fs::read(zip_path).expect("zip file must exist");
    assert!(raw.len() > 100);
    // Verify PKZIP local header magic & EOCD signature
    assert_eq!(&raw[0..4], b"PK\x03\x04");
    assert_eq!(&raw[raw.len() - 22..raw.len() - 18], b"PK\x05\x06");

    // Walk all local file headers, verifying CRC-32 and collecting archive filenames
    let mut off = 0usize;
    let mut names = Vec::new();
    while off + 30 <= raw.len() && &raw[off..off + 4] == b"PK\x03\x04" {
        let method = u16::from_le_bytes([raw[off + 8], raw[off + 9]]);
        let crc = u32::from_le_bytes([raw[off + 14], raw[off + 15], raw[off + 16], raw[off + 17]]);
        let sz = u32::from_le_bytes([raw[off + 18], raw[off + 19], raw[off + 20], raw[off + 21]]) as usize;
        let nlen = u16::from_le_bytes([raw[off + 26], raw[off + 27]]) as usize;
        let elen = u16::from_le_bytes([raw[off + 28], raw[off + 29]]) as usize;
        assert_eq!(method, 0, "expected STORE method");
        let name = std::str::from_utf8(&raw[off + 30..off + 30 + nlen]).unwrap().to_string();
        let payload_start = off + 30 + nlen + elen;
        let payload = &raw[payload_start..payload_start + sz];
        assert_eq!(crc32_ieee(payload), crc, "CRC-32 mismatch for {}", name);
        names.push(name);
        off = payload_start + sz;
    }
    assert!(names.contains(&"manifest.txt".to_string()));
    assert!(names.contains(&"recon.txt".to_string()));
    assert!(names.contains(&"nodes.txt".to_string()));
    assert!(names.contains(&"cvchg.conf".to_string()));
    assert!(names.contains(&"state.txt".to_string()));
    assert!(names.contains(&"logs/cvchg.log".to_string()));
    assert!(names.contains(&"csv/cvchg-run-1700000002.csv".to_string()));
    assert!(!names.contains(&"csv/cvchg-run-1700000001.csv".to_string()));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_audit_fixes_failsafe_failclosed_last_written_and_single_observe() {
    use crate::control::{ControlOut, PidState, RegInput, TickEvent};

    // 1a. FAILSAFE latch (Option 1A): uses enter_phase(), releases control forces while keeping CHG_DISABLE=1
    {
        let (base, env) = make_temp_env("audit_fs_latch_1a");
        let mut ctl = Controller::new(env.clone());
        ctl.disarm_cleanup_for_test();
        let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64| TickObs {
            now_ms,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            batt: Some(BatteryLog {
                charge_type: 15,
                wired_online: 1,
                wired_vbus_mv: 9200,
                ui_soc: 50,
                vbat_mv,
                ibat_ma,
                batt_temp: 330,
                ..Default::default()
            }),
            ..TickObs::default()
        };
        let out1 = ctl.engine.step_tick(&mk_obs(1000, 4200, 3000));
        ctl.apply_tick_output(out1);
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("UFCS_CURR/force_active")).unwrap().trim(),
            "1"
        );
        assert_eq!(ctl.engine.last_chgtype, 15);
        assert!(!ctl.engine.session.thermal.hist.is_empty());

        // Instant FAILSAFE (>= 4610mV) latches immediately
        let out2 = ctl.engine.step_tick(&mk_obs(2000, 4610, 3000));
        assert!(ctl.engine.is_failsafe_latched());
        assert_eq!(ctl.engine.last_chgtype, 0, "latch must run enter_phase() and clear last_chgtype");
        assert!(ctl.engine.session.thermal.hist.is_empty(), "latch must clear thermal history");
        let logs: Vec<&str> = out2
            .events
            .iter()
            .filter_map(|e| match e {
                TickEvent::Log(s) => Some(s.as_str()),
                _ => None,
            })
            .collect();
        assert!(
            logs.iter().any(|l| l.contains("control forces released, CHG_DISABLE kept")),
            "latch log must match Option 1A behavior: {:?}",
            logs
        );
        assert!(!logs.iter().any(|l| l.contains("(no release)")));

        ctl.apply_tick_output(out2);
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("CHG_DISABLE/force_active")).unwrap().trim(),
            "1"
        );
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("CHG_DISABLE/force_val")).unwrap().trim(),
            "1"
        );
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("UFCS_CURR/force_active")).unwrap().trim(),
            "0"
        );
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("FV_MAX/force_active")).unwrap().trim(),
            "0"
        );
        let _ = fs::remove_dir_all(&base);
    }

    // 1b. FAILSAFE fail-closed: if CHG_DISABLE write fails, must NOT release *_CURR / FV_MAX
    {
        let (base, env) = make_temp_env("audit_fs_failclosed");
        let mut ctl = Controller::new(env.clone());
        ctl.disarm_cleanup_for_test();
        let mk_obs = |now_ms: u64, vbat_mv: i64| TickObs {
            now_ms,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            batt: Some(BatteryLog {
                charge_type: 15,
                wired_online: 1,
                wired_vbus_mv: 9200,
                ui_soc: 50,
                vbat_mv,
                ibat_ma: 3000,
                batt_temp: 330,
                ..Default::default()
            }),
            ..TickObs::default()
        };
        let out1 = ctl.engine.step_tick(&mk_obs(1000, 4200));
        ctl.apply_tick_output(out1);
        for hk in ["full_hook", "warm_hook", "pdo_hook"] {
            assert_eq!(
                fs::read_to_string(env.cvchg_param_dir.join(hk)).unwrap().trim(),
                "1",
                "{} should be active after engage",
                hk
            );
        }
        // Force CHG_DISABLE/force_val write to fail regardless of UID (directory cannot be written as file)
        let fv = env.vot_dir.join("CHG_DISABLE/force_val");
        let _ = fs::remove_file(&fv);
        fs::create_dir(&fv).unwrap();

        let out2 = ctl.engine.step_tick(&mk_obs(2000, 4610));
        ctl.apply_tick_output(out2);
        assert!(ctl.engine.write_fail, "CHG_DISABLE write failure must mark write_fail");
        for hk in ["full_hook", "warm_hook", "pdo_hook"] {
            assert_eq!(
                fs::read_to_string(env.cvchg_param_dir.join(hk)).unwrap().trim(),
                "0",
                "fail-closed: {} must be cleared when CHG_DISABLE failed",
                hk
            );
        }
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("UFCS_CURR/force_active")).unwrap().trim(),
            "1",
            "fail-closed: must NOT release UFCS_CURR when CHG_DISABLE failed"
        );
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("FV_MAX/force_active")).unwrap().trim(),
            "1"
        );
        let _ = fs::remove_dir_all(&base);
    }

    // 2. Pre-latch FAILSAFE syncs a.last_written so next-tick light EMERG steps down a full 50mA UFCS quantum,
    //    and finish_timer_reset(-1) propagates force_write=true through PidOutput into ControlOut::Active.
    {
        let (base, env) = make_temp_env("audit_last_written_sync");
        let mut ctl = Controller::new(env.clone());
        ctl.disarm_cleanup_for_test();
        let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64| TickObs {
            now_ms,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            batt: Some(BatteryLog {
                charge_type: 15,
                wired_online: 1,
                wired_vbus_mv: 9200,
                ui_soc: 50,
                vbat_mv,
                ibat_ma,
                batt_temp: 330,
                ..Default::default()
            }),
            ..TickObs::default()
        };
        // Engage at 4200mV / 4000mA
        let _ = ctl.engine.step_tick(&mk_obs(1000, 4200, 4000));
        let lw_before = ctl.engine.active().unwrap().last_written;
        assert!(lw_before.0 >= 3000, "initial last_written should be synced: {:?}", lw_before);

        // Hit 1/3 FAILSAFE (exactly cfg.failsafe, below fs_instant) -> cuts target to derate_floor_ma (910 -> quantized 900)
        let fs_mv = ctl.engine.cfg.failsafe;
        let out_fs = ctl.engine.step_tick(&mk_obs(2000, fs_mv, 4000));
        assert!(!ctl.engine.is_failsafe_latched());
        assert_eq!(
            out_fs.hw.control,
            ControlOut::Active { proto: FastProto::Ufcs, bus_ma: 900, force_write: true }
        );
        assert_eq!(
            ctl.engine.active().unwrap().last_written,
            BusMa(900),
            "pre-latch FAILSAFE must sync a.last_written to quantized 900mA"
        );

        // Next tick drops slightly to light EMERG (volt_max + 2mV -> step_pct = 1 + 2/3 = 1%,
        // base = min(target=910, ibat_ibus=910) = 910 -> 910 * 99 / 100 = 900; without synced
        // last_written=900 pullback, UFCS stays stuck at target=900 / bus_ma=900!).
        let emerg_mv = ctl.engine.eff.volt_max + 2;
        let out_em = ctl.engine.step_tick(&mk_obs(3000, emerg_mv, 910));
        assert_eq!(
            ctl.engine.active().unwrap().target,
            BusMa(850),
            "UFCS EMERG overvolt_pullback must step target down from synced last_written (900 - 50 = 850)"
        );
        assert_eq!(
            out_em.hw.control,
            ControlOut::Active { proto: FastProto::Ufcs, bus_ma: 850, force_write: true },
            "UFCS EMERG overvolt_pullback must step bus_ma down to 850"
        );
        assert_eq!(ctl.engine.active().unwrap().last_written, BusMa(850));

        // Simulate post-TIMER_RESET where only engine.active.last_written is -1 (without relying on rec.last_hw_ma)
        ctl.engine.active_mut().unwrap().last_written = BusMa(-1);
        let sp_mv = ctl.engine.eff.setpoint;
        let out_fw = ctl.engine.step_tick(&mk_obs(4000, sp_mv, 850));
        match out_fw.hw.control {
            ControlOut::Active { force_write, bus_ma, .. } => {
                assert!(force_write, "PidOutput must propagate force_write=true when last_written < 0");
                assert_eq!(ctl.engine.active().unwrap().last_written, BusMa(bus_ma));
            }
            other => panic!("expected Active control output, got {:?}", other),
        }
        let _ = fs::remove_dir_all(&base);
    }

    // 3. PidState::step() does NOT redundantly call observe_dynamics() internally
    {
        let cfg = Config::default();
        let eff = compute_eff_thresholds(&cfg, 8);
        let mut g = GaugeTracker::default();
        g.update_sample(CellMv(4200), CellMa(1000), CellSeries::S2, true, 1000);
        g.update_sample(CellMv(4380), CellMa(2000), CellSeries::S2, true, 2000); // 180mOhm >= HIGH_R_MIN_VBAT_MV

        let mut pid = PidState::default();
        let _ = pid.step(&RegInput {
            cfg: &cfg,
            eff: &eff,
            gauge: &g,
            proto: FastProto::Pps,
            series: CellSeries::S2,
            vbat: CellMv(4380),
            vbus_mv: 9000,
            ibat_ibus: BusMa(2000),
            soc: 50,
            discharging: false,
            v_high_ok: true,
            cv_only: false,
            cap: BusMa(5000),
            tfg_protect: None,
            thermal_ceil: BusMa(5000),
            pps_env: None,
            kernel_safety: None,
            dt_ms: 1000,
            target: BusMa(2000),
            last_written: BusMa(2000),
            cool_mode: false,
        });
        assert!(
            pid.dcir.last_r_mohm == 0 && pid.dcir.r_est_mohm == 0,
            "PidState::step() must not call observe_dynamics() internally"
        );

        pid.observe_dynamics(&eff, &g, CellSeries::S2, CellMv(4380), true, false);
        assert_eq!(
            pid.dcir.last_r_mohm, 180,
            "explicit observe_dynamics() must compute 180mOhm cell DCIR"
        );
        assert!(pid.dcir.r_est_mohm > 0);
    }
}

#[test]
fn test_svooc_ap_unit_gates_quantization_cap_and_cleanup() {
    use crate::control::{parse_svooc_stat, read_kernel_safety};
    use crate::device::detect_ap_voocphy;
    use crate::power::{cap_for_proto_req, ProtoCapReq};
    use crate::sys::{clear_kernel_hooks, read_trimmed};

    // 1. 13-col svooc_stat parser + cp_fault & warm target extraction
    let st = parse_svooc_stat("1 1 1 42 73 30 120 4 1 1 440 495 500").unwrap();
    assert!(st.hooks_ready());
    assert_eq!(st.ap_seen, 42);
    assert_eq!(st.cp_fault_cap_ma(), Some(BusMa(3000)));
    assert_eq!(st.captured_warm_target(), Some(Temp01C(495)));
    assert!(parse_svooc_stat("1 1 1 short").is_none());

    // 2. FastProto::Svooc 100mA quantization & overvolt pullback
    assert_eq!(FastProto::from_chgtype(14), Some(FastProto::Svooc));
    assert_eq!(FastProto::Svooc.quantize_current(7380, false, 7300), 7300);
    assert_eq!(FastProto::Svooc.quantize_current(4190, false, 7300), 4100);
    assert_eq!(FastProto::Svooc.quantize_current(450, false, 7300), 500);
    assert_eq!(FastProto::Svooc.quantize_current(250, true, 7300), 300);
    assert_eq!(
        FastProto::Svooc.overvolt_pullback(5000, false, BusMa(5000), BusMa(5000), false),
        4900
    );

    // 3. SVOOC cap decoupled from low-UFCS ufcs_cap_max (Find X8: 44W UFCS=4000mA, 80W SVOOC=7300mA)
    let pc = cap_for_proto_req(ProtoCapReq {
        chgtype: 14,
        adp_mw: 80_000,
        cpa_mw: 80_000,
        ufcs_cap_max: 4000,
        pps_cap_max: 5000,
        svooc_cap_max: 7300,
        adapter_imax: 0,
        ufcs_base_max: 0,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(pc.cap_ma, 7300);
    let pc_hi = cap_for_proto_req(ProtoCapReq {
        chgtype: 14,
        adp_mw: 150_000,
        cpa_mw: 150_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 5000,
        svooc_cap_max: 12700,
        adapter_imax: 0,
        ufcs_base_max: 0,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(pc_hi.cap_ma, 12700);

    // 4. DT big-endian oplus,voocphy_support detection (1=ADSP false, 2/3=AP true) + cleanup
    let (base, env) = make_temp_env("svooc_ap_unit");
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();

    // ADSP (1) -> false even if svooc_stat has ap_seen > 0
    fs::write(vooc_dt.join("oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_stat"), "1 1 1 10 0 0 0 0 0 0 0 0 0\n").unwrap();
    assert!(!detect_ap_voocphy(&env));

    // AP dual-CP (3) -> true (clear cache first)
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    assert!(detect_ap_voocphy(&env));

    // VOOC_CURR KernelSafety parser catches BAD_SUBBOARD_VOTER
    let vooc_curr_dir = env.vot_dir.join("VOOC_CURR");
    fs::create_dir_all(&vooc_curr_dir).unwrap();
    fs::write(
        vooc_curr_dir.join("status"),
        "VOOC_CURR: DEF_VOTER:\t\ten=1 v=9500\nVOOC_CURR: BAD_SUBBOARD_VOTER:\t\ten=1 v=2500\nVOOC_CURR: effective=BAD_SUBBOARD_VOTER type=Min v=2500\n",
    )
    .unwrap();
    let ks = read_kernel_safety(&env, 14);
    assert_eq!(ks.vote.as_ref().map(|v| v.voter.as_str()), Some("BAD_SUBBOARD_VOTER"));
    assert_eq!(ks.vote.as_ref().map(|v| v.limit), Some(BusMa(2500)));

    // clear_kernel_hooks resets svooc_ibus_ma / svooc_init_cap_ma / svooc_full_hook / svooc_warm_hook to 0
    fs::write(env.cvchg_param_dir.join("svooc_ibus_ma"), "7300\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_init_cap_ma"), "7300\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_full_hook"), "1\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_warm_hook"), "1\n").unwrap();
    clear_kernel_hooks(&env);
    assert_eq!(read_trimmed(&env.cvchg_param_dir.join("svooc_ibus_ma")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.cvchg_param_dir.join("svooc_init_cap_ma")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.cvchg_param_dir.join("svooc_full_hook")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.cvchg_param_dir.join("svooc_warm_hook")).as_deref(), Some("0"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_svooc_txbuff_stat_19col_and_init_cap_sync() {
    use crate::config::Config;
    use crate::control::parse_svooc_stat;
    use crate::device::test_fixture_policy;
    use crate::service::sync_svooc_init_cap_for;
    use crate::sys::read_trimmed;

    // 1. 18-col ABI=7 svooc_stat parsing + backward compat with legacy 19/16/13-col layouts
    let st18 = parse_svooc_stat("1 1 1 42 73 0 120 0 1 1 440 495 500 0 1 1 25 1").unwrap();
    assert!(st18.txbuff_ok && st18.vphy_warm_act && !st18.pcc_bypass);
    assert_eq!(st18.init_orig, 25);
    assert!(st18.init_sent);
    let st19 = parse_svooc_stat("1 1 1 42 73 0 120 0 1 1 440 495 500 1 0 1 1 25 1").unwrap();
    assert!(st19.txbuff_ok && st19.vphy_warm_act && !st19.pcc_bypass);
    assert_eq!(st19.init_orig, 25);
    assert!(st19.init_sent);
    let st16 = parse_svooc_stat("1 1 1 42 73 0 120 0 1 1 440 495 500 1 0 1").unwrap();
    assert!(!st16.txbuff_ok && st16.init_orig == 0 && !st16.init_sent);
    let st13 = parse_svooc_stat("1 1 1 42 73 0 120 0 1 1 440 495 500").unwrap();
    assert!(!st13.txbuff_ok && st13.init_orig == 0 && !st13.init_sent);

    // 2. sync_svooc_init_cap_for gates: AP vs ADSP, enable/vooc switches, cap fallback & clamp
    let (base, env) = make_temp_env("svooc_init_cap_sync");
    let param = env.cvchg_param_dir.join("svooc_init_cap_ma");
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(&param, "0\n").unwrap();
    let policy = test_fixture_policy("PKG110", "6.1-android14-11-4k").unwrap();
    let mut cfg = Config::default_for(&policy);

    // AP dual-CP (3) + default SVOOC_CV_ENABLE=1 -> pre-arms policy 7300mA automatically
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("7300"));

    // Explicit SVOOC_CV_ENABLE=0 escape hatch -> clears to 0
    cfg.svooc_cv_enable = 0;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("0"));

    // AP dual-CP (3) + SVOOC_CV_ENABLE=1 -> writes configured 6000
    cfg.svooc_cv_enable = 1;
    cfg.vooc_enable = 1;
    cfg.svooc_cap_max = 6000;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("6000"));

    // SVOOC_CAP_MAX=0 falls back to policy.svooc_cap_max() (7300 for PKG110)
    cfg.svooc_cap_max = 0;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("7300"));

    // SVOOC_CAP_MAX > 12700 clamps to 12700; non-100mA step quantizes down cleanly
    cfg.svooc_cap_max = 6050;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("6000"));
    cfg.svooc_cap_max = 15000;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("12700"));

    // VOOC_ENABLE=0 -> clears to 0
    cfg.vooc_enable = 0;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("0"));

    // ADSP (1) -> always 0 even when enabled
    cfg.vooc_enable = 1;
    cfg.svooc_cap_max = 7300;
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    fs::write(vooc_dt.join("oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("0"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_svooc_init_cap_lifecycle_startup_protolost_hold_and_status() {
    use crate::control::thresholds::SvoocStat;
    use crate::control::{StartupObs, TickObs, TickOutput};
    use crate::sys::{read_trimmed, BatteryLog};
    use crate::webui::dispatch_webui;

    let (base, env) = make_temp_env("svooc_init_cap_lifecycle");
    configure_mock_hw(&env, PKG110_HW);
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    fs::write(&env.proc_modules, "cvchg 145808 0 - Live 0x0\n").unwrap();
    fs::write(&env.conf_path, "SVOOC_CV_ENABLE=1\nVOOC_ENABLE=1\nSVOOC_CAP_MAX=7300\n").unwrap();

    let init_param = env.cvchg_param_dir.join("svooc_init_cap_ma");
    let ibus_param = env.cvchg_param_dir.join("svooc_ibus_ma");
    // Distinct whitespace sentinel ("7300 \n") verifies startup reconcile silently syncs shadow
    // without issuing a redundant sysfs write when service.rs already pre-armed 7300.
    fs::write(&init_param, "7300 \n").unwrap();
    fs::write(&ibus_param, "0\n").unwrap();
    fs::write(
        env.cvchg_param_dir.join("svooc_stat"),
        "1 1 1 12 73 0 5 0 1 1 440 495 500 1 0 1 1 25 1\n",
    )
    .unwrap();

    // 1. P1 regression: Controller startup `init_session` + first `reconcile(Released)` MUST NOT
    //    wipe pre-armed `svooc_init_cap_ma` back to 0 when AP VOOCPHY + SVOOC_CV_ENABLE=1,
    //    and MUST silently adopt matching pre-armed value without redundant sysfs write.
    let mut ctl = Controller::new(env.clone());
    let (init_hw, init_ev) = ctl.engine.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(320),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    assert_eq!(init_hw.hooks.svooc_init_cap_ma, 7300);
    ctl.apply_tick_output(TickOutput {
        hw: init_hw,
        events: init_ev,
        sleep_ms: 0,
        exit_code: None,
    });
    assert_eq!(
        fs::read_to_string(&init_param).unwrap(),
        "7300 \n",
        "startup reconcile must silently adopt matching pre-armed svooc_init_cap_ma without redundant write"
    );

    // 1b. Transient FETCH_FAIL x1 before the first valid BatteryLog must keep svooc_init_cap_ma armed
    let out_ff1 = ctl.engine.step_tick(&TickObs {
        now_ms: 1500,
        usb_online: Some(true),
        cvchg_loaded: true,
        batt: None,
        ..Default::default()
    });
    assert_eq!(
        out_ff1.hw.hooks.svooc_init_cap_ma, 7300,
        "transient startup FETCH_FAIL x1 must not zero pre-armed svooc_init_cap_ma"
    );
    ctl.apply_tick_output(out_ff1);
    assert_eq!(fs::read_to_string(&init_param).unwrap(), "7300 \n");

    // 2. WebUI status exposes SVOOC_INIT_CAP_MA for diagnostics
    let (rc, st_out) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(
        st_out.contains("SVOOC_INIT_CAP_MA=7300\n"),
        "status must report SVOOC_INIT_CAP_MA=7300:\n{}",
        st_out
    );

    // 3. Engage AP SVOOC, then drop to PROTO_LOST (usb_online=1, wired_online=0):
    //    svooc_init_cap_ma must remain armed for mid-session SVOOC re-handshake.
    let sv_ok = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 12,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        txbuff_ok: true,
        ..Default::default()
    });
    let out_eng = ctl.engine.step_tick(&TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            vbat_mv: 4200,
            ibat_ma: 4800,
            ui_soc: 60,
            batt_temp: 340,
            wired_online: 1,
            charge_type: 14,
            wired_vbus_mv: 9200,
            ..Default::default()
        }),
        ..Default::default()
    });
    ctl.apply_tick_output(out_eng);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("7300"));

    let out_lost = ctl.engine.step_tick(&TickObs {
        now_ms: 4000,
        usb_online: Some(true),
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            vbat_mv: 4180,
            ibat_ma: 0,
            ui_soc: 60,
            batt_temp: 340,
            wired_online: 0,
            charge_type: 0,
            wired_vbus_mv: 5000,
            ..Default::default()
        }),
        ..Default::default()
    });
    assert_eq!(out_lost.hw.hooks.svooc_init_cap_ma, 7300);
    ctl.apply_tick_output(out_lost);
    assert_eq!(
        read_trimmed(&init_param).as_deref(),
        Some("7300"),
        "PROTO_LOST release must keep svooc_init_cap_ma armed for re-handshake"
    );

    // 4. Hot-config update SVOOC_CAP_MAX=6500 updates live param; HighTemp Hold clears to 0
    let mut cfg2 = ctl.engine.cfg.clone();
    cfg2.svooc_cap_max = 6500;
    let pol2 = ctl.engine.policy.clone();
    let _ = ctl.engine.apply_config_update(cfg2, pol2, 5000, true);
    let out_cfg = ctl.engine.step_tick(&TickObs {
        now_ms: 5500,
        usb_online: Some(true),
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            vbat_mv: 4200,
            ibat_ma: 4800,
            ui_soc: 60,
            batt_temp: 340,
            wired_online: 1,
            charge_type: 14,
            wired_vbus_mv: 9200,
            ..Default::default()
        }),
        ..Default::default()
    });
    assert_eq!(out_cfg.hw.hooks.svooc_init_cap_ma, 6500);
    ctl.apply_tick_output(out_cfg);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("6500"));

    // High-temp handover (>= 495) must clear svooc_init_cap_ma to 0
    let out_ht = ctl.engine.step_tick(&TickObs {
        now_ms: 7000,
        usb_online: Some(true),
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            vbat_mv: 4200,
            ibat_ma: 4800,
            ui_soc: 60,
            batt_temp: 496,
            wired_online: 1,
            charge_type: 14,
            wired_vbus_mv: 9200,
            ..Default::default()
        }),
        ..Default::default()
    });
    assert_eq!(out_ht.hw.hooks.svooc_init_cap_ma, 0);
    assert!(!out_ht.hw.hooks.any_kernel_hook());
    ctl.apply_tick_output(out_ht);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("0"));

    // 5. Controller Drop cleanup clears svooc_init_cap_ma to 0
    fs::write(&init_param, "7300\n").unwrap();
    drop(ctl);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("0"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_svooc_p0_p1_p2_audit_fixes() {
    use crate::control::thresholds::{KernelSafetyParseResult, KernelSafetyVote, SvoocStat};
    use crate::control::{
        parse_svooc_stat, read_effective_temp_bounds, ControlOut, CurrentActuator,
    };
    use crate::device::detect_voocphy_mode;

    // 1. 18-col, legacy 16-col & 13-col svooc_stat parsing (pcc_bypass, vphy_warm_act, warm_hi)
    let st16 = parse_svooc_stat("1 1 1 42 73 30 120 4 1 1 440 495 500 1 1 1").unwrap();
    assert!(st16.hooks_ready() && st16.pcc_bypass && st16.vphy_warm_act);
    assert_eq!(st16.captured_warm_target(), Some(Temp01C(495)));
    assert_eq!(st16.captured_warm_hi(), Some(Temp01C(500)));

    let st13 = parse_svooc_stat("1 1 1 42 73 0 10 0 1 1 440 495 500").unwrap();
    assert!(!st13.pcc_bypass && !st13.vphy_warm_act);
    assert_eq!(st13.captured_warm_hi(), Some(Temp01C(500)));

    // 2. First-class CurrentActuator & min_active_bus_ma decoupling
    assert_eq!(FastProto::Ufcs.current_actuator(), CurrentActuator::Votable("UFCS_CURR"));
    assert_eq!(FastProto::Pps.current_actuator(), CurrentActuator::Votable("PPS_CURR"));
    assert_eq!(
        FastProto::Svooc.current_actuator(),
        CurrentActuator::KernelParam("svooc_ibus_ma")
    );
    assert_eq!(FastProto::Svooc.min_active_bus_ma(), 300);
    assert_eq!(FastProto::Ufcs.min_active_bus_ma(), 0);

    // 3. Config validation: SVOOC acceleration is governed uniformly by VOOC_ENABLE=0 without rejecting config save
    let pol = DevicePolicy::op13_baseline();
    let mut cfg = Config::default_for(&pol);
    assert_eq!(cfg.svooc_cv_enable, 1, "SVOOC acceleration must default to enabled");
    cfg.vooc_enable = 0;
    assert!(
        cfg.validate_for(&pol).is_ok(),
        "toggling VOOC_ENABLE=0 must validate cleanly even with default SVOOC_CV_ENABLE=1"
    );

    // 4. Recursive DT probe skips 0-byte boolean flags (like qcom,battery_charger) & finds nested 4-byte u32
    let (base, env) = make_temp_env("svooc_p0_p1_p2");
    fs::create_dir_all(env.dt_root.join("soc/qcom,battery_charger")).unwrap();
    fs::write(env.dt_root.join("soc/qcom,battery_charger/oplus,voocphy_support"), []).unwrap();
    fs::create_dir_all(env.dt_root.join("vendor_custom/nested_vooc")).unwrap();
    fs::write(
        env.dt_root.join("vendor_custom/nested_vooc/oplus,voocphy_support"),
        2u32.to_be_bytes(),
    )
    .unwrap();
    assert_eq!(detect_voocphy_mode(&env), (true, false));

    // DT=1 (ADSP) explicitly sets known_adsp=true even when svooc_stat reports ap_seen>0
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    let _ = fs::remove_dir_all(env.dt_root.join("vendor_custom"));
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    fs::write(
        env.cvchg_param_dir.join("svooc_stat"),
        "1 1 1 50 0 0 0 0 1 1 440 495 500 1 0 1\n",
    )
    .unwrap();
    assert_eq!(detect_voocphy_mode(&env), (false, true));

    // DT absent + svooc_stat ap_seen>0 -> runtime fallback detects (true, false)
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    let _ = fs::remove_dir_all(env.dt_root.join("soc/oplus,vooc"));
    assert_eq!(detect_voocphy_mode(&env), (true, false));

    // DT absent + ap_seen=0 -> (false, false), leaving runtime ap_seen>0 fallback unblocked in proto_eligible
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    fs::write(
        env.cvchg_param_dir.join("svooc_stat"),
        "1 1 1 0 0 0 0 0 0 0 0 0 0 0 0 0\n",
    )
    .unwrap();
    assert_eq!(detect_voocphy_mode(&env), (false, false));

    // 5. Controller::check_nodes succeeds on AP-VOOCPHY-only device (no UFCS_CURR / PPS_CURR)
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    fs::remove_dir_all(env.vot_dir.join("UFCS_CURR")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("PPS_CURR")).unwrap();
    let mut ctl_ap = Controller::new(env.clone());
    ctl_ap.disarm_cleanup_for_test();
    assert!(
        ctl_ap.check_nodes(),
        "AP-VOOCPHY-only device must pass check_nodes() without UFCS_CURR/PPS_CURR"
    );

    // 6. read_effective_temp_bounds honors svooc_stat 49.5C & WebUI status reports HT_HOLD=1 at 495
    configure_mock_hw(&env, PKB110_HW);
    fs::write(
        env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"),
        2u32.to_be_bytes(),
    )
    .unwrap();
    fs::write(&env.conf_path, "SVOOC_CV_ENABLE=1\nVOOC_ENABLE=1\n").unwrap();
    fs::write(
        env.cvchg_param_dir.join("svooc_stat"),
        "1 1 1 20 73 0 10 0 1 1 440 495 500 1 1 1\n",
    )
    .unwrap();
    let (cfg_pkb, pol_pkb) = load_config_and_policy(&env);
    let tb_sv = read_effective_temp_bounds(&env, &cfg_pkb, &pol_pkb, Some(14));
    assert_eq!(tb_sv.engage_max, Temp01C(495));
    assert_eq!(tb_sv.full_hook_max, Temp01C(495));

    fs::write(
        &env.content_file,
        ",495,480,4350,4348,-8000,55,55,1,14,0,4000,9200,55,1,4500,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (rc, st_out) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st_out.contains("HT_HOLD=1\n"), "SVOOC at 49.5C must report HT_HOLD=1:\n{}", st_out);
    assert!(st_out.contains("POLICY_WARM_TARGET=495\n"), "SVOOC takeover must report 495 warm target:\n{}", st_out);

    // 7. ENGAGE merges cp_fault_cap_ma on tick 1; KernelSafety 0mA / 200mA releases SVOOC; 400mA does NOT round up to 500mA
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let sv_fault = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 10,
        req_lvl: 30,
        cp_fault: 30,
        curr_patched: 1,
        full_blocked: 0,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        pcc_bypass: false,
        vphy_warm_act: true,
        ..Default::default()
    });
    let mk_sv_obs = |now_ms: u64, sv: Option<SvoocStat>, ks: Option<i64>| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        svooc_stat: sv,
        kernel_safety: KernelSafetyParseResult {
            vote: ks.map(|ma| KernelSafetyVote {
                voter: "BTB_TEMP_OVER_VOTER".to_string(),
                limit: BusMa(ma),
                hard_stop: ma == 0,
            }),
            malformed_lines: 0,
            node_missing: false,
        },
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 45,
            vbat_mv: 4150,
            ibat_ma: 9000,
            batt_temp: 330,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // Tick 1 ENGAGE with cp_fault=30 (3000mA) while ibat=9000mA (4500mA bus on 1S) -> initial target must be <= 3000mA!
    let out1 = ctl.engine.step_tick(&mk_sv_obs(1000, sv_fault, None));
    match out1.hw.control {
        ControlOut::Active { proto: FastProto::Svooc, bus_ma, .. } => {
            assert!(
                (300..=3000).contains(&bus_ma),
                "ENGAGE tick 1 must apply cp_fault_cap_ma (<=3000mA), got {}",
                bus_ma
            );
        }
        other => panic!("expected Active SVOOC on ENGAGE, got {:?}", other),
    }

    // KernelSafety = 400mA in CC must write 400mA (NOT round up to 500mA!)
    let out400 = ctl.engine.step_tick(&mk_sv_obs(2000, sv_fault, Some(400)));
    assert_eq!(
        out400.hw.control,
        ControlOut::Active { proto: FastProto::Svooc, bus_ma: 400, force_write: false }
    );

    // KernelSafety = 200mA (< 300mA SVOOC wire min) must release to stock & turn off SVOOC hooks
    let out200 = ctl.engine.step_tick(&mk_sv_obs(3000, sv_fault, Some(200)));
    assert!(
        matches!(out200.hw.control, ControlOut::Released { .. }),
        "SVOOC KernelSafety=200mA must release to stock, got {:?}",
        out200.hw.control
    );
    assert!(!out200.hw.hooks.svooc_full && !out200.hw.hooks.svooc_warm);

    // KernelSafety = 0mA hard stop must also release to stock & turn off SVOOC hooks
    let out0 = ctl.engine.step_tick(&mk_sv_obs(4000, sv_fault, Some(0)));
    assert!(matches!(out0.hw.control, ControlOut::Released { .. }));
    assert!(!out0.hw.hooks.svooc_full && !out0.hw.hooks.svooc_warm);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_tfg_guard_adsp_assist_and_unified_495_temp_bounds() {
    use crate::control::thresholds::{KernelSafetyParseResult, KernelSafetyVote, TfgStat};
    use crate::control::{parse_tfg_stat, ControlOut, TfgGuardState, ADSP_VOOC_RATCHET_SOC};

    // 1. parse_tfg_stat + TfgGuardState smooth derate, hysteresis release & staleness guard
    let st = parse_tfg_stat("1 752 14").unwrap();
    assert!(st.ok && st.temp_01c == Temp01C(752) && st.seq == 14);
    assert!(parse_tfg_stat("1 2000 1").is_none());
    assert!(parse_tfg_stat("1 500 -1").is_none());

    let mut tg = TfgGuardState::default();
    assert_eq!(
        tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(650), seq: 1 }), BusMa(13_600), BusMa(910), 1000),
        None
    );
    let _ = tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(725), seq: 2 }), BusMa(13_600), BusMa(910), 3000);
    assert!(tg.active);
    let c1 = tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(760), seq: 3 }), BusMa(13_600), BusMa(910), 5000).unwrap();
    assert!(c1.0 < 13_600, "T_FG=76.0°C must cut ceiling below 13600mA, got {}", c1.0);
    let c2 = tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(780), seq: 4 }), BusMa(13_600), BusMa(910), 7000).unwrap();
    assert!(c2.0 <= c1.0 - 1000, "T_FG=78.0°C must rapidly pull back, c1={} c2={}", c1.0, c2.0);
    assert_eq!(
        tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(780), seq: 4 }), BusMa(13_600), BusMa(910), 25_000),
        None
    );
    assert!(!tg.active);

    // 2. Unified 49.5°C (495) ceiling across BOTH OP13 (OVER_HIGH=510) and MT6993 (OVER_HIGH=500)
    for model in ["PJZ110", "PLG110"] {
        let pol = test_fixture_policy(model, "6.6-android15-8-4k").unwrap();
        let mut cfg = Config::default_for(&pol);
        assert_eq!(cfg.engage_max_temp, 495);
        assert_eq!(cfg.engage_resume_temp, 475);
        assert_eq!(cfg.full_hook_max_temp, 495);
        cfg.thermal_target = 500;
        assert_eq!(cfg.validate_for(&pol).unwrap_err().detail, "THERMAL_TARGET");
        cfg.thermal_target = 495;
        assert!(cfg.validate_for(&pol).is_ok());
        // Legacy v2.3.0 config migration: 500 auto-clamps cleanly to 495 on sanitize_for
        cfg.thermal_target = 500;
        cfg.engage_max_temp = 500;
        cfg.full_hook_max_temp = 500;
        cfg.sanitize_for(&pol);
        assert_eq!(cfg.thermal_target, 450);
        assert_eq!(cfg.engage_max_temp, 495);
        assert_eq!(cfg.full_hook_max_temp, 495);
    }

    // 3. Unified SVOOC_CV_ENABLE=1 on ADSP PJZ110:
    //    - Enters AdspVoocAssist (VOOC_CURR + COOL_DOWN=0 + svooc_warm=49.5C + shell_back), NEVER touches FV_MAX or svooc_full
    //    - Anti-windup anchors ith_cur near live ibat_ibus when warming toward THERMAL_TARGET
    //    - At SOC >= 76%, ceiling is strictly non-increasing (matching stock pre_ret_info ratchet)
    //    - Releases ALL cleanly at 49.5°C (495) and resumes at <= 47.5°C (475)
    let (base, env) = make_temp_env("adsp_vooc_unified_495");
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    fs::create_dir_all(env.vot_dir.join("VOOC_CURR")).unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_val"), "0\n").unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_active"), "0\n").unwrap();
    fs::write(
        &env.conf_path,
        "THERMAL_TARGET=460\nVOOC_ENABLE=1\nSVOOC_CV_ENABLE=1\nSHELL_TEMP_INJECT=1\nSHELL_TEMP_INJECT_VAL=360\n",
    )
    .unwrap();

    fs::write(env.cvchg_param_dir.join("tfg_stat"), "1 695 8\n").unwrap();
    let (rc, st_txt) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st_txt.contains("CAPS_ADSP_VOOC_ASSIST=1\n"), "{}", st_txt);
    assert!(st_txt.contains("TFG_STAT=1 695 8\n"), "{}", st_txt);
    assert!(st_txt.contains("POLICY_ENGAGE_MAX_TEMP=495\n"), "{}", st_txt);

    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    assert!(ctl.engine.caps.supports_adsp_vooc_assist());

    let mk_obs = |now_ms: u64, soc: i64, temp: i64, ibat: i64, ks: Option<i64>| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        kernel_safety: KernelSafetyParseResult {
            vote: ks.map(|ma| KernelSafetyVote {
                voter: "BAD_SUBBOARD_VOTER".to_string(),
                limit: BusMa(ma),
                hard_stop: ma == 0,
            }),
            malformed_lines: 0,
            node_missing: false,
        },
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: soc,
            vbat_mv: 4200,
            ibat_ma: ibat,
            batt_temp: temp,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // Cold plug-in at 45.5°C while still at 5V (both pre-negotiation DCP type=4 and SVOOC 5V type=14)
    // MUST proactively arm svooc_warm_hook + shell_back BEFORE v_high_ok so OEM 44°C WARM never blocks handshake.
    let mut cold_dcp = mk_obs(500, 50, 455, 0, None);
    cold_dcp.batt.as_mut().unwrap().charge_type = 4;
    cold_dcp.batt.as_mut().unwrap().wired_vbus_mv = 5150;
    let out_cold_dcp = ctl.engine.step_tick(&cold_dcp);
    assert!(!ctl.engine.is_adsp_assist());
    assert!(out_cold_dcp.hw.hooks.svooc_warm, "45.5°C 5V pre-negotiation must pre-arm svooc_warm_hook");
    assert_eq!(out_cold_dcp.hw.hooks.shell_inject_val, Some(360));

    let mut cold_sv5v = mk_obs(750, 50, 455, 0, None);
    cold_sv5v.batt.as_mut().unwrap().wired_vbus_mv = 5170;
    let out_cold_sv5v = ctl.engine.step_tick(&cold_sv5v);
    assert!(!ctl.engine.is_adsp_assist());
    assert!(out_cold_sv5v.hw.hooks.svooc_warm, "45.5°C SVOOC 5V must pre-arm svooc_warm_hook");
    assert_eq!(out_cold_sv5v.hw.hooks.shell_inject_val, Some(360));

    // At 45.0°C on SVOOC(14) (above old 43.8°C cap, below unified 49.5°C): active AdspVoocAssist + svooc_warm + shell_inject + CSV row!
    let out1 = ctl.engine.step_tick(&mk_obs(1000, 50, 450, 6000, None));
    assert!(ctl.engine.is_adsp_assist());
    assert!(out1.hw.hooks.svooc_warm, "ADSP assist must arm svooc_warm_hook (49.5°C)");
    assert!(
        !out1.hw.hooks.svooc_full && !out1.hw.hooks.full && !out1.hw.hooks.ladder.is_active()
    );
    assert_eq!(out1.hw.hooks.shell_inject_val, Some(360));
    let csv_row = out1.events.iter().find_map(|e| match e {
        crate::control::TickEvent::Csv(r) => Some(r),
        _ => None,
    }).expect("AdspVoocAssist must emit CSV curve point each tick");
    assert_eq!(csv_row.chgtype, 14);
    assert!(csv_row.target_ma >= 8000 && csv_row.note.starts_with("adsp_assist"));
    match out1.hw.control {
        ControlOut::AdspAssist { vooc_curr_ma } => assert!(vooc_curr_ma >= 8000),
        other => panic!("expected AdspAssist, got {:?}", other),
    }
    ctl.apply_tick_output(out1);
    assert_eq!(fs::read_to_string(env.vot_dir.join("VOOC_CURR/force_active")).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(env.vot_dir.join("COOL_DOWN/force_active")).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(env.vot_dir.join("FV_MAX/force_active")).unwrap().trim(), "0");

    // Anti-windup anchor: when live ibat drops to 4000mA (ADSP curve) and temp approaches 46.0°C, ith_cur anchors near 4600mA
    let out_aw = ctl.engine.step_tick(&mk_obs(2000, 70, 456, 4000, None));
    match out_aw.hw.control {
        ControlOut::AdspAssist { vooc_curr_ma } => {
            assert!(
                vooc_curr_ma <= 4600,
                "anti-windup must anchor ADSP VOOC_CURR near ibat+600 (<=4600mA), got {}",
                vooc_curr_ma
            );
        }
        other => panic!("expected AdspAssist, got {:?}", other),
    }

    // At SOC >= 76% (ratchet zone), cooling down does NOT raise VOOC_CURR ceiling back up
    let mut prev_ma = match out_aw.hw.control {
        ControlOut::AdspAssist { vooc_curr_ma } => vooc_curr_ma,
        _ => unreachable!(),
    };
    for step in 1..=25u64 {
        let out_r = ctl.engine.step_tick(&mk_obs(2000 + step * 1000, ADSP_VOOC_RATCHET_SOC + 4, 410, prev_ma, None));
        if let ControlOut::AdspAssist { vooc_curr_ma } = out_r.hw.control {
            assert!(
                vooc_curr_ma <= prev_ma,
                "at SOC>=76% ADSP thermal ceiling must never creep up ({} -> {})",
                prev_ma,
                vooc_curr_ma
            );
            prev_ma = vooc_curr_ma;
        }
    }

    // VOOC_CURR KernelSafety=2500mA clamps vooc_curr_ma <= 2500
    let out_ks = ctl.engine.step_tick(&mk_obs(30_000, 60, 430, 4000, Some(2500)));
    assert_eq!(out_ks.hw.control, ControlOut::AdspAssist { vooc_curr_ma: 2500 });

    // At 49.5°C (495): global step_holds releases ALL (VOOC_CURR, COOL_DOWN, svooc_warm, shell_back) to stock ADSP
    let out_ht = ctl.engine.step_tick(&mk_obs(31_000, 60, 495, 4000, None));
    assert!(ctl.engine.is_high_temp_hold());
    assert!(matches!(out_ht.hw.control, ControlOut::Released { .. }));
    assert!(!out_ht.hw.hooks.svooc_warm);
    assert!(out_ht.hw.hooks.shell_inject_val.is_none());
    ctl.apply_tick_output(out_ht);
    assert_eq!(fs::read_to_string(env.vot_dir.join("VOOC_CURR/force_active")).unwrap().trim(), "0");

    // Resumes cleanly once cooled <= 47.5°C (475)
    let out_res = ctl.engine.step_tick(&mk_obs(36_000, 60, 475, 4000, None));
    assert!(ctl.engine.is_adsp_assist());
    assert!(matches!(out_res.hw.control, ControlOut::AdspAssist { .. }));

    // Regression: wired_online=0 while usb_online=true (protocol drop/re-negotiation) MUST release AdspVoocAssist!
    let mut offline_obs = mk_obs(37_000, 60, 460, 0, None);
    offline_obs.batt.as_mut().unwrap().wired_online = 0;
    let out_drop = ctl.engine.step_tick(&offline_obs);
    assert!(
        !ctl.engine.is_adsp_assist(),
        "step_offline must release AdspVoocAssist on wired_online=0 && usb_online=true"
    );
    assert!(matches!(out_drop.hw.control, ControlOut::Released { .. }));
    assert!(!out_drop.hw.hooks.svooc_warm && out_drop.hw.hooks.shell_inject_val.is_none());
    ctl.apply_tick_output(out_drop);
    assert_eq!(fs::read_to_string(env.vot_dir.join("VOOC_CURR/force_active")).unwrap().trim(), "0");
    assert_eq!(fs::read_to_string(env.vot_dir.join("COOL_DOWN/force_active")).unwrap().trim(), "0");

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_shell_temp_default_gate_hysteresis_ufcs_and_svooc() {
    // 1. Default config now enables SHELL_TEMP_INJECT=1 with batt_temp hysteresis gate
    let (base, env) = make_temp_env("shell_gate_hysteresis");
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    fs::create_dir_all(env.vot_dir.join("VOOC_CURR")).unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_val"), "0\n").unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_active"), "0\n").unwrap();
    fs::write(&env.conf_path, "THERMAL_TARGET=450\nSVOOC_CV_ENABLE=1\n").unwrap();

    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    assert_eq!(ctl.engine.cfg.shell_temp_inject, 1);

    let mk = |now_ms: u64, ct: i64, temp: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: ct,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: 30,
            vbat_mv: 4100,
            ibat_ma: 6000,
            batt_temp: temp,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // UFCS: cold 30.0°C -> real skin temp (no inject); 36.9°C -> still off
    let o1 = ctl.engine.step_tick(&mk(1000, 15, 300));
    assert_eq!(o1.hw.hooks.shell_inject_val, None);
    let o2 = ctl.engine.step_tick(&mk(2000, 15, SHELL_GATE_ON_01C - 1));
    assert_eq!(o2.hw.hooks.shell_inject_val, None);
    // UFCS hits 37.0°C -> arms 36.0°C inject; stays armed inside hysteresis band (36.0°C)
    let o3 = ctl.engine.step_tick(&mk(3000, 15, SHELL_GATE_ON_01C));
    assert_eq!(o3.hw.hooks.shell_inject_val, Some(360));
    let o4 = ctl.engine.step_tick(&mk(4000, 15, 360));
    assert_eq!(o4.hw.hooks.shell_inject_val, Some(360));
    // UFCS cools to <=35.0°C -> releases inject
    let o5 = ctl.engine.step_tick(&mk(5000, 15, SHELL_GATE_OFF_01C));
    assert_eq!(o5.hw.hooks.shell_inject_val, None);

    // SVOOC (SVOOC_CV_ENABLE=1): 32.9°C -> off; 33.0°C -> on; 32.0°C -> stays on; 31.5°C -> off
    let s1 = ctl.engine.step_tick(&mk(6000, 14, SHELL_GATE_SVOOC_ON_01C - 1));
    assert_eq!(s1.hw.hooks.shell_inject_val, None);
    let s2 = ctl.engine.step_tick(&mk(7000, 14, SHELL_GATE_SVOOC_ON_01C));
    assert_eq!(s2.hw.hooks.shell_inject_val, Some(360));
    let s3 = ctl.engine.step_tick(&mk(8000, 14, 320));
    assert_eq!(s3.hw.hooks.shell_inject_val, Some(360));
    let s4 = ctl.engine.step_tick(&mk(9000, 14, SHELL_GATE_SVOOC_OFF_01C));
    assert_eq!(s4.hw.hooks.shell_inject_val, None);

    // Explicit SHELL_TEMP_INJECT=0 disables injection even at 43.5°C
    ctl.engine.cfg.shell_temp_inject = 0;
    let off = ctl.engine.step_tick(&mk(10_000, 15, 435));
    assert_eq!(off.hw.hooks.shell_inject_val, None);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_timer_reset_poll_debounce_and_plk110_burst_rejection() {
    // 1. Transient wired_online=0 while usb/online=1 (PLK110 TIMER_RESET #3 vbus=1mV) must NOT break
    let mut hits = 0u32;
    for _ in 0..6 {
        assert!(!timer_reset_poll_should_break(Some(true), 0, &mut hits));
    }
    assert!(hits >= 6);
    // Recovering wired_online=1 clears offline_hits
    assert!(!timer_reset_poll_should_break(Some(true), 1, &mut hits));
    assert_eq!(hits, 0);
    // True unplug (usb_online=Some(false) && wired_online=0) breaks on 2nd consecutive poll
    assert!(!timer_reset_poll_should_break(Some(false), 0, &mut hits));
    assert!(timer_reset_poll_should_break(Some(false), 0, &mut hits));
    // Missing usb_online node breaks conservatively on 3rd consecutive poll
    hits = 0;
    assert!(!timer_reset_poll_should_break(None, 0, &mut hits));
    assert!(!timer_reset_poll_should_break(None, 0, &mut hits));
    assert!(timer_reset_poll_should_break(None, 0, &mut hits));

    // 2. PLK110 120W replay pattern: 15s burst at 10.75A followed by 8.85A plateau must NOT trigger throttle
    let mut pt = SustainedPeakTracker::default();
    for s in 0..15u64 {
        pt.observe(BusMa(10_750), s * 1000);
    }
    for s in 15..=160u64 {
        pt.observe(BusMa(8850), s * 1000);
    }
    assert_eq!(pt.peak_ibus, BusMa(8850));
    assert!(!eval_timer_reset_throttle(
        BusMa(10_900),
        BusMa(10_900),
        BusMa(10_900),
        pt.peak_ibus,
        BusMa(8850),
    ));
}

#[test]
fn test_stale_ko_hot_replace_plan_gates() {
    let (base, env) = make_temp_env("stale_ko_hot_replace");
    let osrel = "6.1.141-android14-11-o-g41d58e50fc53";
    let ko_dir = env.mod_dir.join("bin/ko");
    fs::create_dir_all(&ko_dir).unwrap();
    let ko_path = ko_dir.join("6.1-android14-11-4k.ko");
    fs::write(&ko_path, b"fake-ko-payload").unwrap();

    // 1. Module not loaded -> FreshLoad
    fs::write(&env.proc_modules, "oplus_chg_v2 100000 0 - Live 0x0\n").unwrap();
    assert!(matches!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::FreshLoad(KoSelection::MatchedKmi { .. })
    ));

    // 2. Module loaded with matching ko_abi -> AlreadyCurrent
    fs::write(&env.proc_modules, "cvchg 65536 0 - Live 0x0\n").unwrap();
    fs::write(
        env.cvchg_param_dir.join("ko_abi"),
        format!("{}\n", EXPECTED_KO_ABI),
    )
    .unwrap();
    assert_eq!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::AlreadyCurrent(EXPECTED_KO_ABI)
    );

    // 3. Stale module (missing ko_abi, e.g. v2.2.0 / v2.4.0-beta.1) -> HotReplace
    let _ = fs::remove_file(env.cvchg_param_dir.join("ko_abi"));
    assert!(matches!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::HotReplace {
            loaded_abi: None,
            selection: KoSelection::MatchedKmi { .. }
        }
    ));

    // 4. Stale module with older numeric ko_abi=1 -> HotReplace
    fs::write(env.cvchg_param_dir.join("ko_abi"), "1\n").unwrap();
    assert!(matches!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::HotReplace {
            loaded_abi: Some(1),
            selection: KoSelection::MatchedKmi { .. }
        }
    ));

    // 5. Controller actively running -> KeepStale (never rmmod underneath live controller)
    assert_eq!(
        plan_ko_load(&env, osrel, true),
        KoLoadPlan::KeepStale {
            loaded_abi: Some(1),
            reason: "controller_running",
        }
    );

    // 6. Crash-loop guard blocks replacement candidate -> KeepStale
    let sig = ko_guard_signature(&ko_path, osrel);
    fs::write(env.ko_guard_file(), format!("{}\n", sig)).unwrap();
    assert_eq!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::KeepStale {
            loaded_abi: Some(1),
            reason: "insmod_guard",
        }
    );
    let _ = fs::remove_file(env.ko_guard_file());

    // 7. No matching ko on disk -> KeepStale (never unload working old ko with nothing to load)
    let _ = fs::remove_file(&ko_path);
    assert_eq!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::KeepStale {
            loaded_abi: Some(1),
            reason: "no_replacement_ko",
        }
    );

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_kernel_param_watchdog_compares_committed_last_hw_ma() {
    use crate::control::kernel_param_integrity_ok;

    // Uncommitted / cleared actuator (<=0) never triggers false FORCE_REARM
    assert!(kernel_param_integrity_ok(-1, Some("0")));
    assert!(kernel_param_integrity_ok(0, None));
    // Matches previously committed value even when new tick steps target up/down
    assert!(kernel_param_integrity_ok(3500, Some("3500")));
    // External overwrite / reset / missing sysfs param is caught
    assert!(!kernel_param_integrity_ok(3500, Some("0")));
    assert!(!kernel_param_integrity_ok(3500, Some("2500")));
    assert!(!kernel_param_integrity_ok(3500, None));
}

#[test]
fn test_ufcs_adapter_imax_and_oem_ocp_voters_respected() {
    use crate::control::parse_kernel_safety_votes;
    use crate::power::{cap_for_proto_req, ProtoCapReq};

    // 1. Respect ADAPTER_IMAX_VOTER without bypassing OEM OCP on 100W DTBO models
    let op13_100w = cap_for_proto_req(ProtoCapReq {
        chgtype: 15,
        adp_mw: 100_000,
        cpa_mw: 100_000,
        ufcs_cap_max: 13_700,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        adapter_imax: 9100,
        ufcs_base_max: 9100,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(op13_100w.cap_ma, 9100);

    // Native 120W models reporting higher adapter_imax & power_mw naturally reach 10900mA
    let op15_120w = cap_for_proto_req(ProtoCapReq {
        chgtype: 15,
        adp_mw: 120_000,
        cpa_mw: 120_000,
        ufcs_cap_max: 10_900,
        pps_cap_max: 5000,
        svooc_cap_max: 10_900,
        adapter_imax: 10_900,
        ufcs_base_max: 10_950,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(op15_120w.cap_ma, 10_900);

    // 1b. Power bank over-reporting 100W / ADAPTER_IMAX=10950 while UFCS PDO BASE_MAX_VOTER=4100:
    // UFCS must clamp to BASE_MAX_VOTER (4100mA); PPS/SVOOC paths must remain untouched.
    let pb_ufcs = cap_for_proto_req(ProtoCapReq {
        chgtype: 15,
        adp_mw: 100_000,
        cpa_mw: 100_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        adapter_imax: 10_950,
        ufcs_base_max: 4100,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(pb_ufcs.cap_ma, 4100);
    // Above 100W (>100_000 mW) still respects BASE_MAX_VOTER (pure PDO truth, no DTBO truncation)
    let pb_ufcs_hi = cap_for_proto_req(ProtoCapReq {
        chgtype: 15,
        adp_mw: 150_000,
        cpa_mw: 150_000,
        ufcs_cap_max: 13_700,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        adapter_imax: 9100,
        ufcs_base_max: 10_950,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(pb_ufcs_hi.cap_ma, 10_950);
    // PPS & SVOOC ignore ufcs_base_max
    let pps_untouched = cap_for_proto_req(ProtoCapReq {
        chgtype: 8,
        adp_mw: 55_000,
        cpa_mw: 55_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        adapter_imax: 4100,
        ufcs_base_max: 4100,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(pps_untouched.cap_ma, 5000);
    let svooc_untouched = cap_for_proto_req(ProtoCapReq {
        chgtype: 14,
        adp_mw: 100_000,
        cpa_mw: 100_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        adapter_imax: 4100,
        ufcs_base_max: 4100,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(svooc_untouched.cap_ma, 9100);

    // 2. OEM OCP safety voters (IBUS_OVER_VOTER, IBAT_OVER_VOTER, SVOOC_CURR_OCP_VOTER) are recognized,
    // while BASE_MAX_VOTER & ADAPTER_IMAX_VOTER are handled by power.rs and skipped here.
    let u_base_only = parse_kernel_safety_votes(
        "UFCS_CURR: ADAPTER_IMAX_VOTER:\t\ten=1 v=10950\n\
         UFCS_CURR: BASE_MAX_VOTER:\t\ten=1 v=4100\n",
    );
    assert!(u_base_only.vote.is_none());
    assert_eq!(u_base_only.malformed_lines, 0);

    let u_ocp = parse_kernel_safety_votes(
        "UFCS_CURR: ADAPTER_IMAX_VOTER:\t\ten=1 v=9100\n\
         UFCS_CURR: BASE_MAX_VOTER:\t\ten=1 v=4100\n\
         UFCS_CURR: IBUS_OVER_VOTER:\t\ten=1 v=2000\n",
    );
    assert_eq!(u_ocp.vote.as_ref().map(|v| v.voter.as_str()), Some("IBUS_OVER_VOTER"));
    assert_eq!(u_ocp.vote.as_ref().map(|v| v.limit), Some(BusMa(2000)));

    let u_ibat = parse_kernel_safety_votes("UFCS_CURR: IBAT_OVER_VOTER:\t\ten=1 v=0\n");
    assert_eq!(u_ibat.vote.as_ref().map(|v| v.voter.as_str()), Some("IBAT_OVER_VOTER"));
    assert!(u_ibat.vote.as_ref().is_some_and(|v| v.hard_stop));

    let v_ocp = parse_kernel_safety_votes("VOOC_CURR: SVOOC_CURR_OCP_VOTER:\t\ten=1 v=3000\n");
    assert_eq!(
        v_ocp.vote.as_ref().map(|v| v.voter.as_str()),
        Some("SVOOC_CURR_OCP_VOTER")
    );
    assert_eq!(v_ocp.vote.as_ref().map(|v| v.limit), Some(BusMa(3000)));

    // 3. recon.txt exports both ufcs_adapter_imax_line and ufcs_base_max_line side-by-side
    let (base, env) = make_temp_env("recon_ufcs_base_max");
    fs::write(
        env.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: ADAPTER_IMAX_VOTER:\t\t\ten=1 v=10950\n\
         UFCS_CURR: BASE_MAX_VOTER:\t\t\ten=1 v=4100\n\
         UFCS_CURR: effective=BASE_MAX_VOTER type=Min v=4100\n",
    )
    .unwrap();
    let recon = crate::device::run_recon(&env);
    assert!(
        recon.contains("ufcs_adapter_imax_line=UFCS_CURR: ADAPTER_IMAX_VOTER:\t\t\ten=1 v=10950\n"),
        "recon missing ufcs_adapter_imax_line: {}",
        recon
    );
    assert!(
        recon.contains("ufcs_base_max_line=UFCS_CURR: BASE_MAX_VOTER:\t\t\ten=1 v=4100\n"),
        "recon missing ufcs_base_max_line: {}",
        recon
    );
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_universal_cp_vbus_headroom_and_hw_trip_protection() {
    use crate::control::{
        cp_vbus_headroom_bounds, is_cp_vbus_in_11v_band, ControlOut, HwTripDetector, HwTripObs,
        PidState, RegInput, TickEvent,
    };
    use crate::webui::dispatch_webui;

    // 1. Fixed 11V rail VBUS headroom bounds (9780/9850mV); 20V & 0V/5V/spike are out of band
    assert_eq!(cp_vbus_headroom_bounds(), (9780, 9850));
    assert!(!is_cp_vbus_in_11v_band(0));
    assert!(!is_cp_vbus_in_11v_band(5150));
    assert!(is_cp_vbus_in_11v_band(6500));
    assert!(is_cp_vbus_in_11v_band(9850));
    assert!(!is_cp_vbus_in_11v_band(10_400));
    assert!(!is_cp_vbus_in_11v_band(10_980));
    assert!(!is_cp_vbus_in_11v_band(20_000));

    // 2. HwTripDetector: 11V rail spike + collapse (0V & GT7Pro partial collapse) & zero-FP gates
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 14);
    let mut det = HwTripDetector::default();
    let obs = |vbus_mv, vbat_mv, ibus, v_high_ok, now_ms| HwTripObs {
        vbus_mv,
        vbat_mv,
        ibat_ibus: BusMa(ibus),
        discharging: false,
        v_high_ok,
        saw_high_v: true,
        now_ms,
    };
    // Startup ibat=0 spike must NEVER fire
    assert!(det.observe(obs(8200, 3800, 0, true, 1000)).is_none());
    assert!(det.observe(obs(10_980, 3800, 0, true, 2000)).is_none());
    assert!(det.observe(obs(50, 3800, 0, false, 3000)).is_none());

    // GT8Pro mid-VBUS/mid-VBAT protocol switch drop (8535mV, 4197mV -> 8mV) must NEVER fire
    assert!(det.observe(obs(8535, 4197, 6784, true, 10_000)).is_none());
    assert!(det.observe(obs(8, 4198, 6799, false, 11_000)).is_none());

    // PKG110 11V rail spike (9935 -> 10991 -> 54mV) MUST fire
    assert!(det.observe(obs(9935, 4504, 7229, true, 20_000)).is_none());
    assert!(det.observe(obs(10_991, 4504, 7224, true, 21_000)).is_none());
    assert!(det.is_armed());
    let ev1 = det
        .observe(obs(54, 3889, 0, false, 22_000))
        .expect("11V spike + 0V drop must fire HwTripEvent");
    assert_eq!(ev1.pre_ibus, BusMa(7229));
    assert_eq!(ev1.spike_vbus_mv, 10_991);

    // GT7Pro 2S UFCS partial collapse (9113 -> 10945 -> 6965mV & 45mA) MUST also fire
    assert!(det.observe(obs(9113, 4546, 2646, true, 30_000)).is_none());
    assert!(det.observe(obs(10_945, 4548, 2403, true, 31_000)).is_none());
    let ev2 = det
        .observe(obs(6965, 4249, 45, true, 32_500))
        .expect("11V spike + 7V/45mA collapse must fire HwTripEvent");
    assert_eq!(ev2.pre_ibus, BusMa(2646));

    // Direct 0V drop without prior 11V open-circuit spike (e.g. normal unplug race) must NOT fire
    assert!(det.observe(obs(9620, 4450, 5800, true, 40_000)).is_none());
    assert!(
        det.observe(obs(80, 3920, 0, false, 41_000)).is_none(),
        "direct 0V without 11V open-circuit spike must not false-trigger HW_TRIP"
    );

    // 3. SoftRatchet recovery MUST pause during `ir_drop_hold` and when `vbus >= vbus_warn - 120mV`
    let mut pid = PidState::default();
    pid.latch_overvolt_soft_cap(BusMa(5500), false);
    pid.freeze_raise = false;
    pid.ir_drop_hold = true;
    let mut g = GaugeTracker::default();
    g.update_sample(CellMv(4350), CellMa(4500), CellSeries::S2, true, 1000);
    g.update_sample(CellMv(4360), CellMa(4550), CellSeries::S2, true, 2000);
    let step_at_vbus = |pid: &mut PidState, vbus: i64, gg: &GaugeTracker| {
        pid.step(&RegInput {
            cfg: &cfg,
            eff: &eff,
            gauge: gg,
            proto: FastProto::Svooc,
            series: CellSeries::S2,
            vbat: CellMv(4360),
            vbus_mv: vbus,
            ibat_ibus: BusMa(4550),
            soc: 40,
            discharging: false,
            v_high_ok: true,
            cv_only: false,
            cap: BusMa(7300),
            tfg_protect: None,
            thermal_ceil: BusMa(7300),
            pps_env: None,
            kernel_safety: None,
            dt_ms: 1000,
            target: BusMa(5500),
            last_written: BusMa(5500),
            cool_mode: false,
        })
    };
    let _ = step_at_vbus(&mut pid, 9000, &g);
    g.update_sample(CellMv(4365), CellMa(4560), CellSeries::S2, true, 3000);
    let _ = step_at_vbus(&mut pid, 9000, &g);
    assert_eq!(
        pid.ratchet.cap,
        Some(BusMa(5500)),
        "ir_drop_hold must pause SoftRatchet recovery"
    );

    pid.ir_drop_hold = false;
    // vbus=9790 >= vbus_warn(9780) blocks both upward raise and ratchet recovery
    g.update_sample(CellMv(4370), CellMa(4570), CellSeries::S2, true, 4000);
    let out_warn = step_at_vbus(&mut pid, 9790, &g);
    assert_eq!(out_warn.adjust, 0, "vbus >= vbus_warn must freeze upward raise");
    g.update_sample(CellMv(4375), CellMa(4580), CellSeries::S2, true, 5000);
    let _ = step_at_vbus(&mut pid, 9790, &g);
    assert_eq!(
        pid.ratchet.cap,
        Some(BusMa(5500)),
        "vbus near warn must pause SoftRatchet recovery"
    );

    // reset_after_timer_reset clears HwTripDetector armed state
    let _ = pid.hw_trip.observe(obs(9600, 4450, 4000, true, 6000));
    let _ = pid.hw_trip.observe(obs(10_980, 4450, 4000, true, 7000));
    assert!(pid.hw_trip.is_armed());
    pid.reset_after_timer_reset(&eff, CellMv(4100), 8000);
    assert!(!pid.hw_trip.is_armed());

    // 4. ControlEngine end-to-end: 20V immune, CP_HEADROOM step-down + 500ms fast poll,
    //    and 2x HW_TRIP locks SOFT_CAP_LOCKED & persists ovp_cap_ma across BUS_DROP.
    let (base, env) = make_temp_env("cp_headroom_hw_trip");
    configure_mock_hw(&env, PKG110_HW);
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    fs::write(&env.proc_modules, "cvchg 145808 0 - Live 0x0\n").unwrap();
    fs::write(&env.conf_path, "SVOOC_CV_ENABLE=1\nVOOC_ENABLE=1\nSVOOC_CAP_MAX=7300\n").unwrap();

    let sv_ok = Some(crate::control::thresholds::SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 10,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        txbuff_ok: true,
        ..Default::default()
    });
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64, vbus_mv: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: vbus_mv,
            ui_soc: 30,
            vbat_mv,
            ibat_ma,
            batt_temp: 390,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // Engage and verify 20V rail never triggers CP_HEADROOM
    let _ = ctl.engine.step_tick(&mk_obs(1000, 4050, 8000, 9000));
    let out_20v = ctl.engine.step_tick(&mk_obs(2000, 4100, 12_000, 20_000));
    assert!(
        !out_20v
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Csv(r) if r.note == "CP_HEADROOM" || r.note == "HW_TRIP")),
        "20V rail must not trigger 11V CP_HEADROOM or HW_TRIP"
    );

    // Fast polling (500ms) when vbus >= vbus_warn - 180 (9600mV) even while vbat < warn
    let out_fast = ctl.engine.step_tick(&mk_obs(3000, 4350, 11_000, 9650));
    assert_eq!(out_fast.sleep_ms, 500, "near-warn VBUS must accelerate poll to 500ms");

    // Proactive CP_HEADROOM step-down at vbus=9860 >= 9850mV
    let out_cp = ctl.engine.step_tick(&mk_obs(4000, 4440, 12_000, 9860));
    assert!(
        out_cp
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Csv(r) if r.note == "CP_HEADROOM")),
        "vbus=9860mV must trigger proactive CP_HEADROOM step-down"
    );
    assert!(matches!(out_cp.hw.control, ControlOut::Active { bus_ma, .. } if bus_ma < 6000));

    // Episode 1 & 2 HW_TRIP within 120s -> SOFT_CAP_LOCKED + persisted ovp_cap_ma
    let _ = ctl.engine.step_tick(&mk_obs(6000, 4460, 11_000, 9750));
    let _ = ctl.engine.step_tick(&mk_obs(7000, 4460, 11_000, 10_990));
    let out_t1 = ctl.engine.step_tick(&mk_obs(8000, 3900, 0, 54));
    assert!(out_t1.events.iter().any(|e| matches!(e, TickEvent::Csv(r) if r.note == "HW_TRIP")));
    assert!(ctl.engine.target_ma() <= 4700, "1st HW_TRIP must derate to ~85% of 5500mA, got {}", ctl.engine.target_ma());

    let _ = ctl.engine.step_tick(&mk_obs(15_000, 4420, 9000, 9600));
    let _ = ctl.engine.step_tick(&mk_obs(16_000, 4420, 9000, 10_985));
    let out_t2 = ctl.engine.step_tick(&mk_obs(17_000, 3910, 0, 62));
    assert!(
        out_t2.events.iter().any(|e| matches!(e, TickEvent::Csv(r) if r.note == "SOFT_CAP_LOCK")),
        "2nd HW_TRIP within 120s must lock SOFT_CAP_LOCKED"
    );
    assert!(
        ctl.engine.session.ovp_cap_ma.is_some_and(|c| c.0 <= 3900),
        "2nd HW_TRIP must persist locked cap into SessionMemory.ovp_cap_ma, got {:?}",
        ctl.engine.session.ovp_cap_ma
    );
    assert!(ctl.engine.session.conservative_cell);

    // WebUI csv_read counts HW_TRIP under PROTECT_HITS
    let csv_name = "cvchg-run-1799999998.csv";
    let csv_body = "\
epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
1799999998.0,init,,,,,,,start series=1S\n\
1799999998.5,35,4460,11000,390,9860,14,5600,CP_HEADROOM\n\
1799999999.0,35,3900,0,390,54,14,4700,HW_TRIP\n";
    fs::create_dir_all(&env.log_dir).unwrap();
    fs::write(env.log_dir.join(csv_name), csv_body).unwrap();
    let (rc, wout) = dispatch_webui(&env, &["csv_read".into(), csv_name.into()]);
    assert_eq!(rc, 0, "{}", wout);
    assert!(wout.contains("PROTECT_HITS=1\n"), "HW_TRIP must count in PROTECT_HITS:\n{}", wout);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_high_soc_coarse_lead_guards_and_calm_ocv_failsafe_recover() {
    use crate::control::{ControlOut, PidState, RegInput, TickEvent};

    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500, stop=4530

    let step_pid = |pid: &mut PidState,
                    g: &GaugeTracker,
                    proto: FastProto,
                    series: CellSeries,
                    vbat: i64,
                    ibat_ibus: i64,
                    soc: i64,
                    target: i64| {
        pid.step(&RegInput {
            cfg: &cfg,
            eff: &eff,
            gauge: g,
            proto,
            series,
            vbat: CellMv(vbat),
            vbus_mv: 9200,
            ibat_ibus: BusMa(ibat_ibus),
            soc,
            discharging: false,
            v_high_ok: true,
            cv_only: false,
            cap: BusMa(7300),
            tfg_protect: None,
            thermal_ceil: BusMa(7300),
            pps_env: None,
            kernel_safety: None,
            dt_ms: 1000,
            target: BusMa(target),
            last_written: BusMa(target),
            cool_mode: false,
        })
    };

    // 1. Unchanged gauge frame (`!g.fresh`) near warn / high SOC must NOT take coarse step on UFCS
    let mut g = GaugeTracker::default();
    g.update_sample(CellMv(4440), CellMa(3500), CellSeries::S1, true, 1000);
    g.update_sample(CellMv(4465), CellMa(3600), CellSeries::S1, true, 2000);
    g.update_sample(CellMv(4465), CellMa(3600), CellSeries::S1, true, 3000); // !fresh, !stale
    assert!(!g.fresh && !g.stale && g.seen_fresh);
    let mut pid = PidState::default();
    let out_unfresh = step_pid(&mut pid, &g, FastProto::Ufcs, CellSeries::S1, 4465, 1800, 70, 2000);
    assert_eq!(
        out_unfresh.target_current,
        BusMa(2020),
        "unchanged gauge frame near warn/high SOC must take +1% fine step instead of coarse"
    );

    // 2. Post-warn near-warn dip (`seen_warn_vbat=true`, vbat in `[warn-80, warn)`) must pause coarse
    g.update_sample(CellMv(4473), CellMa(3576), CellSeries::S1, true, 4000); // fresh
    let mut pid_pw = PidState {
        seen_warn_vbat: true,
        integral: 200,
        last_error: eff.setpoint - 4473,
        ..PidState::default()
    };
    let out_pw = step_pid(&mut pid_pw, &g, FastProto::Ufcs, CellSeries::S1, 4473, 1788, 70, 2700);
    assert_eq!(
        out_pw.target_current,
        BusMa(2727),
        "post-warn near-warn dip must step +1% fine rather than +200mA coarse"
    );

    // 3. 1S high-SOC UFCS lead headroom cap (max +350mA bus over ibat_ibus) prevents runaway pre-command
    g.update_sample(CellMv(4390), CellMa(3800), CellSeries::S1, true, 5000);
    let mut pid_lead = PidState {
        integral: 200,
        last_error: eff.setpoint - 4390,
        ..PidState::default()
    };
    // ibat_ibus=1900, target=2100 -> remaining lead = 1900 + 350 - 2100 = 150mA (not +500mA)
    let out_lead = step_pid(&mut pid_lead, &g, FastProto::Ufcs, CellSeries::S1, 4390, 1900, 71, 2100);
    assert_eq!(
        out_lead.target_current,
        BusMa(2250),
        "1S high-SOC UFCS coarse step must respect +350mA bus lead cap"
    );
    // When target already exceeds ibat_ibus + 350mA, coarse is suppressed to +1% fine step
    let out_over = step_pid(&mut pid_lead, &g, FastProto::Ufcs, CellSeries::S1, 4390, 1900, 71, 2500);
    assert_eq!(
        out_over.target_current,
        BusMa(2525),
        "target already ahead of 1S lead cap must fall back to +1% fine step"
    );

    // 4. High-SOC FAILSAFE_HOLD calm-OCV recovery: resting OCV 4235mV (> 4200mV) recovers after 5s zero current
    let (base, env) = make_temp_env("calm_ocv_recover");
    configure_mock_hw(&env, PKX110_HW);
    let _ = fs::remove_file(&env.conf_path);
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64, vbus_mv: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: vbus_mv,
            ui_soc: 72,
            vbat_mv,
            ibat_ma,
            batt_temp: 365,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = ctl.engine.step_tick(&mk_obs(1000, 4350, 4500, 9200));
    let _ = ctl.engine.step_tick(&mk_obs(2000, 4595, 5800, 9450)); // instant failsafe latch
    assert!(ctl.engine.is_failsafe_latched());

    // Active current (ibat=1400 > 50) at 4235mV must NOT start calm timer
    let _ = ctl.engine.step_tick(&mk_obs(3000, 4235, 1400, 5200));
    assert!(ctl.engine.is_failsafe_latched());

    // Zero current at 4450mV (> warn 4490 - 60 = 4430mV) must NOT recover in 5s
    let _ = ctl.engine.step_tick(&mk_obs(4000, 4450, 0, 5000));
    let _ = ctl.engine.step_tick(&mk_obs(10_000, 4450, 0, 5000));
    assert!(ctl.engine.is_failsafe_latched());

    // Zero current at 4380mV (<= 4430mV, realistic ~90% SOC OCV): stays latched at +4s, recovers cleanly at +5s
    let _ = ctl.engine.step_tick(&mk_obs(11_000, 4380, 0, 5000));
    let _ = ctl.engine.step_tick(&mk_obs(15_000, 4380, 0, 5000));
    assert!(ctl.engine.is_failsafe_latched(), "must wait full 5s calm window");
    let out_rec = ctl.engine.step_tick(&mk_obs(16_000, 4380, 0, 5000));
    assert!(!ctl.engine.is_failsafe_latched(), "calm-OCV must recover after 5s zero-current rest");
    assert!(
        out_rec.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("calm_ocv"))),
        "recovery log must report calm_ocv"
    );
    assert!(matches!(out_rec.hw.control, ControlOut::Released { .. }));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_ufcs_cap_max_migration_and_legacy_alias() {
    use crate::config::conf_update_keys;

    let (base, env) = make_temp_env("ufcs_cap_max_migration");

    // 1. Legacy CAP_MAX reads cleanly into ufcs_cap_max
    fs::write(&env.conf_path, "# user comment\nCAP_MAX=7300\nTHERMAL_TARGET=440\n").unwrap();
    let cfg_legacy = Config::parse_file(&env.conf_path);
    assert_eq!(cfg_legacy.ufcs_cap_max, 7300);

    // 2. UFCS_CAP_MAX takes precedence over legacy CAP_MAX regardless of key ordering
    fs::write(&env.conf_path, "UFCS_CAP_MAX=8500\nCAP_MAX=5000\n").unwrap();
    assert_eq!(Config::parse_file(&env.conf_path).ufcs_cap_max, 8500);
    fs::write(&env.conf_path, "CAP_MAX=5000\nUFCS_CAP_MAX=8500\n").unwrap();
    assert_eq!(Config::parse_file(&env.conf_path).ufcs_cap_max, 8500);

    // 3. conf_update_keys migrates CAP_MAX= in-place to UFCS_CAP_MAX= without leaving duplicates
    fs::write(&env.conf_path, "# keep comment\nCAP_MAX=7300\nPPS_CAP_MAX=5000\n").unwrap();
    assert!(conf_update_keys(&env, &["UFCS_CAP_MAX=8000".into()], false));
    let migrated = fs::read_to_string(&env.conf_path).unwrap();
    assert!(migrated.contains("# keep comment\n"));
    assert!(migrated.contains("UFCS_CAP_MAX=8000\n"));
    assert!(!migrated.contains("\nCAP_MAX="));

    // 4. WebUI set_conf / status use UFCS_CAP_MAX and POLICY_UFCS_CAP_MAX
    let (rc, out) = dispatch_webui(&env, &["set_conf".into(), "UFCS_CAP_MAX=8800".into()]);
    assert_eq!(rc, 0, "{}", out);
    let (rc_s, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc_s, 0);
    assert!(st.contains("CFG_UFCS_CAP_MAX=8800\n"), "{}", st);
    assert!(st.contains("POLICY_UFCS_CAP_MAX=9100\n"), "{}", st);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_svooc_default_on_vooc_toggle_and_reset_conf_init_cap_sync() {
    use crate::sys::read_trimmed;

    let (base, env) = make_temp_env("svooc_default_reset_sync");
    configure_mock_hw(&env, PKG110_HW);
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    let init_param = env.cvchg_param_dir.join("svooc_init_cap_ma");
    fs::write(&init_param, "0\n").unwrap();

    // 1. Default config enables SVOOC_CV_ENABLE=1
    let (cfg0, pol0) = load_config_and_policy(&env);
    assert_eq!(cfg0.svooc_cv_enable, 1);
    assert_eq!(pol0.svooc_cap_max(), BusMa(7300));

    // 2. Disabling VOOC_ENABLE=0 succeeds cleanly (no svooc_cv_needs_vooc rejection) & zeroes svooc_init_cap_ma
    let (rc0, out0) = dispatch_webui(&env, &["set_conf".into(), "VOOC_ENABLE=0".into()]);
    assert_eq!(rc0, 0, "VOOC_ENABLE=0 must succeed with default SVOOC_CV_ENABLE=1: {}", out0);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("0"));

    // 3. Re-enabling VOOC_ENABLE=1 restores pre-armed 7300mA
    let (rc1, out1) = dispatch_webui(&env, &["set_conf".into(), "VOOC_ENABLE=1".into()]);
    assert_eq!(rc1, 0, "{}", out1);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("7300"));

    // 4. reset_conf with ctl_pid==0 and !ht_hold must re-sync svooc_init_cap_ma back to policy 7300mA
    fs::write(&init_param, "5000\n").unwrap();
    let (rc_r, out_r) = dispatch_webui(&env, &["reset_conf".into()]);
    assert_eq!(rc_r, 0, "{}", out_r);
    assert_eq!(
        read_trimmed(&init_param).as_deref(),
        Some("7300"),
        "reset_conf must re-arm svooc_init_cap_ma to default policy when not in HT hold"
    );

    // 5. reset_conf during high-temp hold must leave svooc_init_cap_ma cleared at 0
    fs::write(
        &env.content_file,
        ",498,480,4350,4348,-4000,55,55,1,14,0,4000,9200,55,1,4500,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (rc_ht, out_ht) = dispatch_webui(&env, &["reset_conf".into()]);
    assert_eq!(rc_ht, 0, "{}", out_ht);
    assert!(out_ht.contains("DEFERRED_HIGH_TEMP=1\n"), "{}", out_ht);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("0"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_hook_gates_zero_leak_on_5v_dcp_pd_and_post_full_trickle() {
    use crate::control::thresholds::SvoocStat;

    let (base, env) = make_temp_env("hook_gates_zero_leak");
    configure_mock_hw(&env, PKG110_HW);
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    fs::write(&env.conf_path, "VOOC_ENABLE=1\nSHELL_TEMP_INJECT=1\n").unwrap();

    let sv_ok = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 12,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        txbuff_ok: true,
        ..Default::default()
    });
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();

    let mk = |now_ms: u64, ct: i64, vbus: i64, temp: i64, soc: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            charge_type: ct,
            wired_online: 1,
            wired_vbus_mv: vbus,
            ui_soc: soc,
            vbat_mv: 4200,
            ibat_ma: 1500,
            batt_temp: temp,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // 1. Steady 5V DCP (<41°C) must NOT arm warm / svooc_warm / shell_inject
    let o_dcp = ctl.engine.step_tick(&mk(1000, 4, 5150, 385, 50));
    assert!(!o_dcp.hw.hooks.warm && !o_dcp.hw.hooks.svooc_warm);
    assert_eq!(o_dcp.hw.hooks.shell_inject_val, None);

    // 2. 18W PD (type=6) even at 43.0°C must NOT leak warm / svooc_warm / shell_inject
    let o_pd = ctl.engine.step_tick(&mk(2000, 6, 9000, 430, 50));
    assert!(!o_pd.hw.hooks.warm && !o_pd.hw.hooks.svooc_warm);
    assert_eq!(o_pd.hw.hooks.shell_inject_val, None);

    // 3. Post-100% 5V trickle (DCP 5.15V & SVOOC 5.15V) must NOT arm warm / svooc_warm / shell_inject
    let o_full_dcp = ctl.engine.step_tick(&mk(3000, 4, 5150, 440, 100));
    assert!(!o_full_dcp.hw.hooks.warm && !o_full_dcp.hw.hooks.svooc_warm);
    assert_eq!(o_full_dcp.hw.hooks.shell_inject_val, None);

    let o_full_sv = ctl.engine.step_tick(&mk(4000, 14, 5150, 440, 100));
    assert!(!o_full_sv.hw.hooks.warm && !o_full_sv.hw.hooks.svooc_warm);
    assert_eq!(o_full_sv.hw.hooks.shell_inject_val, None);

    // 4. Hot cold-plug SVOOC pre-neg (DCP 5V at 45.5°C, soc=50) DOES pre-arm svooc_warm & shell_inject
    let o_hot = ctl.engine.step_tick(&mk(5000, 4, 5150, 455, 50));
    assert!(o_hot.hw.hooks.svooc_warm);
    assert_eq!(o_hot.hw.hooks.shell_inject_val, Some(360));

    // 5. desired_hw(&self) purity: repeated calls return identical snapshots without mutating state
    let hw_a = ctl.engine.desired_hw(None, sv_ok.as_ref(), None, true, false);
    let hw_b = ctl.engine.desired_hw(None, sv_ok.as_ref(), None, true, false);
    assert_eq!(hw_a, hw_b);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_adsp_vooc_assist_tfg_guard_ocp_and_vooc_curr_nodes() {
    use crate::control::thresholds::{KernelSafetyParseResult, KernelSafetyVote, TfgStat};
    use crate::control::{ControlOut, TickEvent};

    let (base, env) = make_temp_env("adsp_tfg_ocp_nodes");
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    fs::create_dir_all(env.vot_dir.join("VOOC_CURR")).unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_val"), "0\n").unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_active"), "0\n").unwrap();
    fs::write(
        env.vot_dir.join("VOOC_CURR/status"),
        "VOOC_CURR: SVOOC_CURR_OCP_VOTER:\t\ten=1 v=3000\nVOOC_CURR: effective=SVOOC_CURR_OCP_VOTER type=Min v=3000\n",
    )
    .unwrap();
    fs::write(&env.conf_path, "THERMAL_TARGET=480\nVOOC_ENABLE=1\n").unwrap();

    // 1. webui nodes exposes VOOC_CURR when present
    let (rc_n, nodes_out) = dispatch_webui(&env, &["nodes".into()]);
    assert_eq!(rc_n, 0);
    assert!(nodes_out.contains("FAV=VOOC_CURR|0|0\n"), "{}", nodes_out);
    assert!(nodes_out.contains("EFF=VOOC_CURR|"), "{}", nodes_out);

    // 2. AdspVoocAssist enforces TfgGuardState & SVOOC_CURR_OCP_VOTER
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let mk = |now_ms: u64, tfg_t: i64, seq: u32, ks_ma: Option<i64>| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        tfg_stat: Some(TfgStat {
            ok: true,
            temp_01c: Temp01C(tfg_t),
            seq,
        }),
        kernel_safety: KernelSafetyParseResult {
            vote: ks_ma.map(|ma| KernelSafetyVote {
                voter: "SVOOC_CURR_OCP_VOTER".to_string(),
                limit: BusMa(ma),
                hard_stop: ma == 0,
            }),
            malformed_lines: 0,
            node_missing: false,
        },
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 35,
            vbat_mv: 4180,
            ibat_ma: 8500,
            batt_temp: 370,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    let o1 = ctl.engine.step_tick(&mk(1000, 680, 1, None));
    assert_eq!(o1.hw.control, ControlOut::AdspAssist { vooc_curr_ma: 9100 });
    let snap_adsp = ctl.engine.state_snapshot();
    assert_eq!(snap_adsp.phase, "adsp_assist");
    assert_eq!(snap_adsp.target_ma, 9100, "AdspVoocAssist state_snapshot target_ma must match vooc_curr_ma");
    assert_eq!(snap_adsp.ceiling_ma, 9100);

    // recon includes VOOC_CURR and legacy C14/C15 SVOOC fallback symbols
    let recon_txt = crate::device::run_recon(&env);
    assert!(recon_txt.contains("VOOC_CURR=ok"), "recon must report VOOC_CURR:\n{}", recon_txt);
    assert!(crate::device::OPLUS_CHG_V2_SYMS.contains(&"oplus_vooc_query_temp_range"));
    assert!(crate::device::OPLUS_CHG_V2_SYMS.contains(&"oplus_vooc_get_temp_range"));
    assert!(crate::device::OPLUS_CHG_V2_SYMS.contains(&"oplus_vooc_is_allow_fast_chg"));

    // Hot T_FG ramp (74.0°C -> 77.5°C) must engage TFG_PROTECT and pull VOOC_CURR well below 9100mA
    let mut saw_tfg_log = false;
    let mut last_ma = 9100i64;
    for step in 1..=8u64 {
        let out = ctl.engine.step_tick(&mk(1000 + step * 1000, 735 + (step as i64) * 5, 1 + step as u32, None));
        if out.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("TFG_PROTECT on"))) {
            saw_tfg_log = true;
        }
        if let ControlOut::AdspAssist { vooc_curr_ma } = out.hw.control {
            last_ma = vooc_curr_ma;
        }
    }
    assert!(saw_tfg_log, "AdspVoocAssist must engage TfgGuardState when T_FG rises");
    assert!(last_ma < 7500, "T_FG guard must derate ADSP VOOC_CURR below 7500mA, got {}", last_ma);

    // SVOOC_CURR_OCP_VOTER=3000mA must hard-cap ADSP VOOC_CURR <= 3000mA
    let o_ocp = ctl.engine.step_tick(&mk(12_000, 680, 20, Some(3000)));
    assert_eq!(o_ocp.hw.control, ControlOut::AdspAssist { vooc_curr_ma: 3000 });

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_shell_inject_state_matrix_and_failsafe_high_soc_30s_handover() {
    use crate::control::{ControlOut, TickEvent};

    // 1. WebUI SHELL_INJECT_STATE & SHELL_INJECT_GATE_TEMP semantic matrix
    let (base, env) = make_temp_env("shell_state_and_30s_rest");
    // Unplugged (wired_online=0, charge_type=0)
    fs::write(
        &env.content_file,
        ",320,310,4100,4098,100,60,60,0,0,0,0,0,60,0,4500,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (_, s_unplug) = dispatch_webui(&env, &["status".into()]);
    assert!(s_unplug.contains("SHELL_INJECT_STATE=unplugged\n"), "{}", s_unplug);

    // UFCS below 37.0°C -> standby with gate 370
    fs::write(
        &env.content_file,
        ",340,330,4200,4198,-5000,60,60,1,15,0,4000,9500,60,1,4500,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (_, s_ufcs) = dispatch_webui(&env, &["status".into()]);
    assert!(s_ufcs.contains("SHELL_INJECT_STATE=standby\n"), "{}", s_ufcs);
    assert!(s_ufcs.contains("SHELL_INJECT_GATE_TEMP=370\n"), "{}", s_ufcs);

    // SVOOC without AP/ADSP SVOOC capability -> idle_proto; with ADSP VOOC_CURR -> standby with gate 330
    fs::write(
        &env.content_file,
        ",310,300,4200,4198,-5000,60,60,1,14,0,4000,9200,60,1,4500,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (_, s_sv_nocap) = dispatch_webui(&env, &["status".into()]);
    assert!(s_sv_nocap.contains("SHELL_INJECT_STATE=idle_proto\n"), "{}", s_sv_nocap);

    fs::create_dir_all(env.vot_dir.join("VOOC_CURR")).unwrap();
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(
        env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"),
        1u32.to_be_bytes(),
    )
    .unwrap();
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    let (_, s_sv) = dispatch_webui(&env, &["status".into()]);
    assert!(s_sv.contains("SHELL_INJECT_STATE=standby\n"), "{}", s_sv);
    assert!(s_sv.contains("SHELL_INJECT_GATE_TEMP=330\n"), "{}", s_sv);

    // Non-fastchg 5V DCP (type=4, normal temp <41°C) -> idle_proto; hot cold-plug DCP (>=41°C) -> standby
    fs::write(
        &env.content_file,
        ",340,330,4200,4198,-1500,60,60,1,4,0,1500,5100,60,1,4500,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (_, s_dcp) = dispatch_webui(&env, &["status".into()]);
    assert!(s_dcp.contains("SHELL_INJECT_STATE=idle_proto\n"), "{}", s_dcp);

    fs::write(
        &env.content_file,
        ",425,410,4200,4198,-1500,60,60,1,4,0,1500,5100,60,1,4500,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (_, s_hot_dcp) = dispatch_webui(&env, &["status".into()]);
    assert!(s_hot_dcp.contains("SHELL_INJECT_STATE=standby\n"), "{}", s_hot_dcp);

    // Active injection -> active (marker + thermal_zone42/temp match 36000mC)
    let tz42 = env.thermal_root.join("thermal_zone42");
    fs::write(env.shell_inject_file(), "360\n").unwrap();
    fs::write(tz42.join("temp"), "36000\n").unwrap();
    let (_, s_act) = dispatch_webui(&env, &["status".into()]);
    assert!(s_act.contains("SHELL_INJECT_STATE=active\n"), "{}", s_act);
    let _ = fs::remove_file(env.shell_inject_file());
    fs::write(tz42.join("temp"), "33000\n").unwrap();

    // Explicit SHELL_TEMP_INJECT=0 -> off
    fs::write(&env.conf_path, "SHELL_TEMP_INJECT=0\n").unwrap();
    let (_, s_off) = dispatch_webui(&env, &["status".into()]);
    assert!(s_off.contains("SHELL_INJECT_STATE=off\n"), "{}", s_off);

    // 1b. SHELL_INJECT rearm log deduplication (MTK horae 12s overwrite throttling)
    {
        use crate::control::{
            ShellInjectLogAction, ShellInjectTracker, SHELL_INJECT_REARM_LOG_INTERVAL_MS,
        };
        let mut tracker = ShellInjectTracker::default();
        assert_eq!(tracker.record_write(360, 1_000), ShellInjectLogAction::On);
        assert_eq!(tracker.rearm_count, 0);
        // 1st external overwrite -> log immediately as Rearm(1)
        assert_eq!(tracker.record_write(360, 13_000), ShellInjectLogAction::Rearm(1));
        // Subsequent 12s overwrites within 5-minute throttle window -> Silent while counting
        assert_eq!(tracker.record_write(360, 25_000), ShellInjectLogAction::Silent);
        assert_eq!(
            tracker.record_write(360, 13_000 + SHELL_INJECT_REARM_LOG_INTERVAL_MS - 1),
            ShellInjectLogAction::Silent
        );
        assert_eq!(tracker.rearm_count, 3);
        // Once throttle window elapses -> emit periodic summary Rearm(4)
        assert_eq!(
            tracker.record_write(360, 13_000 + SHELL_INJECT_REARM_LOG_INTERVAL_MS),
            ShellInjectLogAction::Rearm(4)
        );
        // Unplug / clear_hooks() returns accumulated count and resets cleanly
        assert_eq!(tracker.clear(), 4);
        assert!(!tracker.is_active());
        assert_eq!(tracker.rearm_count, 0);
        // Re-activate and change target value -> emit On and reset rearm counter
        assert_eq!(tracker.record_write(360, 350_000), ShellInjectLogAction::On);
        assert_eq!(tracker.record_write(360, 362_000), ShellInjectLogAction::Rearm(1));
        assert_eq!(tracker.record_write(380, 400_000), ShellInjectLogAction::On);
        assert_eq!(tracker.rearm_count, 0);
        assert_eq!(tracker.last_rearm_log_ms, 0);
    }

    // 2. High-SOC 30s resting FAILSAFE_HOLD handover (prevents late-CV deadlock when OCV > warn-60mV)
    configure_mock_hw(&env, PKX110_HW);
    let _ = fs::remove_file(&env.conf_path);
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64, vbus_mv: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: vbus_mv,
            ui_soc: 94,
            vbat_mv,
            ibat_ma,
            batt_temp: 360,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = ctl.engine.step_tick(&mk_obs(1000, 4460, 2200, 9200));
    let _ = ctl.engine.step_tick(&mk_obs(2000, 4595, 2200, 9200)); // instant failsafe latch
    assert!(ctl.engine.is_failsafe_latched());

    // PKX110: warn=4490 -> calm_vbat_max=4430, stop=4520 -> rest_vbat_max=4490.
    // Resting OCV=4470mV at 94% SOC stays latched for 29s, then cleanly hands over to stock at 30s!
    let _ = ctl.engine.step_tick(&mk_obs(10_000, 4470, 0, 5000));
    let _ = ctl.engine.step_tick(&mk_obs(39_000, 4470, 0, 5000));
    assert!(ctl.engine.is_failsafe_latched(), "must wait full 30s before high_soc_rest handover");
    let out_ho = ctl.engine.step_tick(&mk_obs(40_000, 4470, 0, 5000));
    assert!(!ctl.engine.is_failsafe_latched(), "30s quiescent rest must unlock CHG_DISABLE");
    assert!(!out_ho.hw.chg_disable);
    assert!(matches!(out_ho.hw.control, ControlOut::Released { .. }));
    assert!(
        out_ho.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("high_soc_rest"))),
        "handover log must report high_soc_rest"
    );

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_timer_reset_strategy_isolation_fault_guards_and_renego_deadlock_fix() {
    use crate::control::thresholds::{
        KernelSafetyParseResult, KernelSafetyVote, SvoocSoftExitTracker, SvoocStat, TrVerify,
        TrVerifyOutcome, SVOOC_EXIT_LOW_VBUS_FALLBACK_MS,
    };
    use crate::control::{eval_timer_reset_poll, TickEvent, TimerResetPoll, TimerResetStrategy};
    use crate::device::PlatformCaps;
    use crate::sys::read_trimmed;

    // 0. FastProto declarative strategy invariants (UFCS=MmiPulse, SVOOC=VoocDisableCycle, PPS=None)
    assert_eq!(FastProto::Ufcs.timer_reset_strategy(), TimerResetStrategy::MmiPulse);
    assert_eq!(FastProto::Svooc.timer_reset_strategy(), TimerResetStrategy::VoocDisableCycle);
    assert_eq!(FastProto::Pps.timer_reset_strategy(), TimerResetStrategy::None);
    assert!(FastProto::Ufcs.supports_timer_reset());
    assert!(FastProto::Svooc.supports_timer_reset());
    assert!(!FastProto::Pps.supports_timer_reset());
    assert_eq!(FastProto::Ufcs.tr_isolate_protos(), &[FastProto::Svooc]);
    assert_eq!(FastProto::Svooc.tr_isolate_protos(), &[FastProto::Ufcs, FastProto::Pps]);
    assert_eq!(FastProto::Pps.tr_isolate_protos(), &[]);
    assert!(FastProto::Ufcs.is_tr_crosstalk(14));
    assert!(!FastProto::Ufcs.is_tr_crosstalk(8));
    assert!(FastProto::Svooc.is_tr_crosstalk(15));
    assert!(FastProto::Svooc.is_tr_crosstalk(8));
    assert!(!FastProto::Svooc.is_tr_crosstalk(14));

    // Pure stateful Stage 2 soft-exit tracker tests (deterministic virtual clock, no sleep):
    let mk_b = |ct: i64, vbus: i64, st: Option<bool>, chg: Option<bool>, keep: Option<bool>| {
        BatteryLog {
            wired_online: 1,
            charge_type: ct,
            wired_vbus_mv: vbus,
            vooc_started: st,
            vooc_charging: chg,
            vooc_online_keep: keep,
            ..Default::default()
        }
    };
    // Classic path: ct != 14 && vbus < 6000
    assert!(SvoocSoftExitTracker::new(None, SVOOC_EXIT_LOW_VBUS_FALLBACK_MS).step(&mk_b(2, 4900, None, None, None), 100));
    assert!(SvoocSoftExitTracker::new(None, SVOOC_EXIT_LOW_VBUS_FALLBACK_MS).step(&mk_b(6, 5100, None, None, None), 100));
    assert!(!SvoocSoftExitTracker::new(None, SVOOC_EXIT_LOW_VBUS_FALLBACK_MS).step(&mk_b(14, 4900, None, None, None), 100));
    assert!(!SvoocSoftExitTracker::new(None, SVOOC_EXIT_LOW_VBUS_FALLBACK_MS).step(&mk_b(2, 6500, None, None, None), 5000));
    // PKJ110 vooc_online_keep soft-exit path: ct stays 14 while vbus < 6V, keep 1 -> 0
    let mut t_keep = SvoocSoftExitTracker::new(Some(true), SVOOC_EXIT_LOW_VBUS_FALLBACK_MS);
    assert!(!t_keep.step(&mk_b(14, 5153, Some(false), Some(false), Some(true)), 1000));
    assert!(!t_keep.step(&mk_b(14, 8600, Some(false), Some(false), Some(false)), 2000));
    assert!(t_keep.step(&mk_b(14, 5153, Some(false), Some(false), Some(false)), 2500));
    // Never observed keep=true -> keep=false alone must wait fallback_ms
    let mut t_nokeep = SvoocSoftExitTracker::new(Some(false), SVOOC_EXIT_LOW_VBUS_FALLBACK_MS);
    assert!(!t_nokeep.step(&mk_b(14, 5153, Some(false), Some(false), Some(false)), 1000));
    assert!(!t_nokeep.step(&mk_b(14, 5153, Some(false), Some(false), Some(false)), 4499));
    assert!(t_nokeep.step(&mk_b(14, 5153, Some(false), Some(false), Some(false)), 4500));
    // Sustained low-VBUS fallback (>=3.5s) when vooc_* columns are missing or keep stays 1
    let mut t_none = SvoocSoftExitTracker::new(None, SVOOC_EXIT_LOW_VBUS_FALLBACK_MS);
    assert!(!t_none.step(&mk_b(14, 5153, None, None, None), 1000));
    assert!(!t_none.step(&mk_b(14, 5153, None, None, None), 4499));
    assert!(t_none.step(&mk_b(14, 5153, None, None, None), 4500));
    // Fallback timer must NOT accumulate while vooc_started or vooc_charging is still true
    let mut t_active = SvoocSoftExitTracker::new(Some(true), SVOOC_EXIT_LOW_VBUS_FALLBACK_MS);
    assert!(!t_active.step(&mk_b(14, 5153, Some(true), Some(false), Some(true)), 1000));
    assert!(!t_active.step(&mk_b(14, 5153, Some(false), Some(true), Some(true)), 5000));
    // Only once both clear at t=6000 does the 3.5s fallback clock start -> ready at t=9500
    assert!(!t_active.step(&mk_b(14, 5153, Some(false), Some(false), Some(true)), 6000));
    assert!(!t_active.step(&mk_b(14, 5153, Some(false), Some(false), Some(true)), 9499));
    assert!(t_active.step(&mk_b(14, 5153, Some(false), Some(false), Some(true)), 9500));

    let caps_all = PlatformCaps {
        has_ufcs_curr: true,
        has_pps_curr: true,
        has_ap_voocphy: true,
        ..Default::default()
    };
    // Symmetric poll evaluator: UFCS vs SVOOC (including ap_seen & PPS/UFCS crosstalk)
    assert_eq!(eval_timer_reset_poll(FastProto::Ufcs, 15, 9200, 0, 0, &caps_all), TimerResetPoll::Renegotiated);
    assert_eq!(eval_timer_reset_poll(FastProto::Ufcs, 15, 5100, 0, 0, &caps_all), TimerResetPoll::Continue);
    assert_eq!(eval_timer_reset_poll(FastProto::Ufcs, 14, 9200, 0, 0, &caps_all), TimerResetPoll::CompetingProto);
    assert_eq!(eval_timer_reset_poll(FastProto::Svooc, 14, 9100, 101, 100, &caps_all), TimerResetPoll::Renegotiated);
    assert_eq!(eval_timer_reset_poll(FastProto::Svooc, 14, 9100, 100, 100, &caps_all), TimerResetPoll::Continue);
    assert_eq!(eval_timer_reset_poll(FastProto::Svooc, 14, 6800, 105, 100, &caps_all), TimerResetPoll::Continue);
    assert_eq!(eval_timer_reset_poll(FastProto::Svooc, 15, 9200, 105, 100, &caps_all), TimerResetPoll::CompetingProto);
    assert_eq!(eval_timer_reset_poll(FastProto::Svooc, 8, 9200, 105, 100, &caps_all), TimerResetPoll::CompetingProto);

    // 1. TrVerify matrix: 40s no-recovery latch, 3-tick relapse debounce, own-limit cancel, 60s pass, 8s startup grace
    let mut v_norec = TrVerify::new(BusMa(9000), 1000);
    assert!(v_norec.in_startup_grace(8_999));
    assert!(!v_norec.in_startup_grace(9_000));
    assert_eq!(v_norec.step(39_000, BusMa(7200), false), TrVerifyOutcome::Pending);
    assert_eq!(v_norec.step(41_000, BusMa(7200), false), TrVerifyOutcome::LatchFailed("no_recovery_40s"));

    let mut v_rel = TrVerify::new(BusMa(9000), 1000);
    assert_eq!(v_rel.step(15_000, BusMa(8500), false), TrVerifyOutcome::Pending);
    assert!(!v_rel.in_startup_grace(15_000));
    assert_eq!(v_rel.step(20_000, BusMa(7200), false), TrVerifyOutcome::Pending);
    assert_eq!(v_rel.step(21_000, BusMa(7200), false), TrVerifyOutcome::Pending);
    assert_eq!(v_rel.step(22_000, BusMa(8500), false), TrVerifyOutcome::Pending); // glitch cleared
    assert_eq!(v_rel.step(30_000, BusMa(7200), false), TrVerifyOutcome::Pending);
    assert_eq!(v_rel.step(31_000, BusMa(7200), false), TrVerifyOutcome::Pending);
    assert_eq!(v_rel.step(32_000, BusMa(7200), false), TrVerifyOutcome::LatchFailed("relapse_under_60s"));

    let mut v_cancel = TrVerify::new(BusMa(9000), 1000);
    assert_eq!(v_cancel.step(10_000, BusMa(6000), true), TrVerifyOutcome::Cancelled);

    let mut v_ok = TrVerify::new(BusMa(9000), 1000);
    assert_eq!(v_ok.step(15_000, BusMa(8100), false), TrVerifyOutcome::Pending);
    assert_eq!(v_ok.step(74_000, BusMa(8900), false), TrVerifyOutcome::Pending);
    assert_eq!(v_ok.step(75_000, BusMa(8900), false), TrVerifyOutcome::Passed);

    let (base, mut env) = make_temp_env("svooc_vooc_disable_tr");
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(vooc_dt.join("oplus,voocphy_support"), 2u32.to_be_bytes()).unwrap();
    fs::write(env.device_model_cache_file(), "PKJ110\n").unwrap();
    fs::write(&env.proc_modules, "cvchg 145808 0 - Live 0x0\n").unwrap();
    fs::write(&env.conf_path, "UFCS_ENABLE=1\nVOOC_ENABLE=1\nPPS_ENABLE=1\nTIMER_RESET_ENABLE=1\n").unwrap();

    // 2. REAL (dry_run=false) multi-node atomic isolation & clean_unplug_exit cleanup recovery
    let mut ctl_io = Controller::new(env.clone());
    ctl_io.disarm_cleanup_for_test();
    ctl_io.isolate_competing_proto_for_tr(FastProto::Svooc);
    assert!(ctl_io.temp_isolate_disable_node("VOOC_DISABLE"));
    assert_eq!(read_trimmed(&env.vot_dir.join("UFCS_DISABLE/force_active")).as_deref(), Some("1"));
    assert_eq!(read_trimmed(&env.vot_dir.join("PPS_DISABLE/force_active")).as_deref(), Some("1"));
    assert_eq!(read_trimmed(&env.vot_dir.join("VOOC_DISABLE/force_active")).as_deref(), Some("1"));
    // Stage 3 single release clears only VOOC_DISABLE while keeping UFCS/PPS isolated
    assert!(ctl_io.release_single_temp_disable("VOOC_DISABLE"));
    assert_eq!(read_trimmed(&env.vot_dir.join("VOOC_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("UFCS_DISABLE/force_active")).as_deref(), Some("1"));
    assert_eq!(read_trimmed(&env.vot_dir.join("PPS_DISABLE/force_active")).as_deref(), Some("1"));
    // Re-hold VOOC_DISABLE and simulate unplug exit mid-Stage-2: restore_temp_proto_disable clears all 3
    assert!(ctl_io.temp_isolate_disable_node("VOOC_DISABLE"));
    ctl_io.engine.clean_unplug_exit = true;
    ctl_io.restore_temp_proto_disable();
    assert_eq!(read_trimmed(&env.vot_dir.join("UFCS_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("PPS_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("VOOC_DISABLE/force_active")).as_deref(), Some("0"));

    // Respect user-disabled protocol (PPS_ENABLE=0 stays disabled after restore)
    fs::write(&env.conf_path, "UFCS_ENABLE=1\nVOOC_ENABLE=1\nPPS_ENABLE=0\nTIMER_RESET_ENABLE=1\n").unwrap();
    let mut ctl_dis = Controller::new(env.clone());
    ctl_dis.disarm_cleanup_for_test();
    assert!(crate::sys::set_disable_node(&env, "PPS_DISABLE", 1));
    ctl_dis.isolate_competing_proto_for_tr(FastProto::Svooc);
    assert!(ctl_dis.temp_isolate_disable_node("VOOC_DISABLE"));
    ctl_dis.restore_temp_proto_disable();
    assert_eq!(read_trimmed(&env.vot_dir.join("UFCS_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("VOOC_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("PPS_DISABLE/force_active")).as_deref(), Some("1"));
    assert!(crate::sys::set_disable_node(&env, "PPS_DISABLE", 0));

    // 3. SVOOC gates: cp_fault>0, vphy_warm_act=0 @ >=43.0°C block TR; healthy 9A->7.2A fires;
    //    renego=0 immediately exits Active -> Idle and latches session.
    fs::write(&env.conf_path, "UFCS_ENABLE=1\nVOOC_ENABLE=1\nPPS_ENABLE=1\nTIMER_RESET_ENABLE=1\n").unwrap();
    env.dry_run = true;
    let sv_base = SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 25,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        vphy_warm_act: true,
        txbuff_ok: true,
        ..Default::default()
    };
    let mut ctl_sv = Controller::new(env.clone());
    ctl_sv.disarm_cleanup_for_test();
    let mk_sv = |now_ms: u64, ibat: i64, temp: i64, st: SvoocStat| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        svooc_stat: Some(st),
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 45,
            vbat_mv: 4420,
            ibat_ma: ibat,
            batt_temp: temp,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    for sec in [1u64, 15, 30, 160, 175] {
        let out = ctl_sv.engine.step_tick(&mk_sv(sec * 1000, 8900, 420, sv_base));
        ctl_sv.apply_tick_output(out);
    }
    let sv_fault = SvoocStat { cp_fault: 35, ..sv_base };
    for sec in 176u64..=179 {
        let out = ctl_sv.engine.step_tick(&mk_sv(sec * 1000, 2400, 420, sv_fault));
        assert!(!out.events.iter().any(|e| matches!(e, TickEvent::TimerReset(_))));
    }
    let sv_no_vphy = SvoocStat { vphy_warm_act: false, ..sv_base };
    if let Some(a) = ctl_sv.engine.active_mut() {
        a.target = BusMa(9100);
    }
    for sec in 180u64..=183 {
        let out = ctl_sv.engine.step_tick(&mk_sv(sec * 1000, 7200, 435, sv_no_vphy));
        assert!(
            !out.events.iter().any(|e| matches!(e, TickEvent::TimerReset(_))),
            "vphy_warm_act=0 at 43.5C must block SVOOC Timer Reset"
        );
    }
    // Re-trigger healthy SVOOC TR at 42.0C (even without vphy_warm_act) and simulate renego=0
    if let Some(a) = ctl_sv.engine.active_mut() {
        a.target = BusMa(9100);
    }
    let mut sv_fired = false;
    for sec in 185u64..=190 {
        let out = ctl_sv.engine.step_tick(&mk_sv(sec * 1000, 7200, 420, sv_no_vphy));
        if out.events.iter().any(|e| matches!(e, TickEvent::TimerReset("adapter_throttle"))) {
            sv_fired = true;
            break;
        }
    }
    assert!(sv_fired, "healthy SVOOC 9A->7.2A drop at 42.0C must trigger VOOC_DISABLE TR");
    let _ = ctl_sv.engine.finish_timer_reset(
        Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 4780,
            ui_soc: 45,
            vbat_mv: 4000,
            ibat_ma: 1000,
            batt_temp: 420,
            ..Default::default()
        }),
        200_000,
        false,
        8000,
        12,
        true,
    );
    assert!(!ctl_sv.engine.is_engaged(), "SVOOC renego=0 must exit Active to Idle immediately");
    assert!(
        ctl_sv.engine.session.is_tr_latched(FastProto::Svooc),
        "SVOOC renego=0 must latch SVOOC session TR off"
    );
    assert!(
        !ctl_sv.engine.session.is_tr_latched(FastProto::Ufcs),
        "SVOOC TR latch must not cross-contaminate UFCS TR"
    );

    // 4. UFCS TR: non-cable OEM safety voter blocks TR; CABLE_MAX_VOTER allows;
    //    renego=0 at 5V exits Active cleanly after 8s grace window (no deadlock).
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let mk_ufcs = |now_ms: u64, vbus: i64, ibat: i64, ks: Option<(&str, i64)>| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        kernel_safety: KernelSafetyParseResult {
            vote: ks.map(|(voter, ma)| KernelSafetyVote {
                voter: voter.to_string(),
                limit: BusMa(ma),
                hard_stop: ma == 0,
            }),
            malformed_lines: 0,
            node_missing: false,
        },
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: vbus,
            ui_soc: 45,
            vbat_mv: 4450,
            ibat_ma: ibat,
            batt_temp: 420,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    for sec in [1u64, 15, 30, 160, 175] {
        let out = ctl.engine.step_tick(&mk_ufcs(sec * 1000, 9200, 8900, None));
        ctl.apply_tick_output(out);
    }
    for sec in 176u64..=179 {
        let out = ctl.engine.step_tick(&mk_ufcs(sec * 1000, 9200, 2400, Some(("BAD_SUBBOARD_VOTER", 3500))));
        assert!(
            !out.events.iter().any(|e| matches!(e, TickEvent::TimerReset(_))),
            "BAD_SUBBOARD_VOTER must block UFCS Timer Reset"
        );
    }
    if let Some(a) = ctl.engine.active_mut() {
        a.target = BusMa(9100);
    }
    let mut fired = false;
    for sec in 185u64..=192 {
        let out = ctl.engine.step_tick(&mk_ufcs(sec * 1000, 9200, 7200, Some(("CABLE_MAX_VOTER", 10_000))));
        if out.events.iter().any(|e| matches!(e, TickEvent::TimerReset("adapter_throttle"))) {
            fired = true;
            break;
        }
    }
    assert!(fired, "UFCS throttle with healthy CABLE_MAX_VOTER must trigger Timer Reset");

    // 4a. UFCS TR finishing on competing SVOOC (ct=14) must not arm 8s grace window
    let _ = ctl.engine.finish_timer_reset(
        Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 45,
            vbat_mv: 4200,
            ibat_ma: 3000,
            batt_temp: 420,
            ..Default::default()
        }),
        210_000,
        false,
        2000,
        2,
        true,
    );
    assert_eq!(ctl.engine.active().unwrap().renegotiate_until_ms, 0);

    // 4b. UFCS renego=0 stuck at 5V (ct=15, saw_high_v=false) must exit Active after 8s grace expires
    let _ = ctl.engine.finish_timer_reset(
        Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 4800,
            ui_soc: 45,
            vbat_mv: 4000,
            ibat_ma: 900,
            batt_temp: 420,
            ..Default::default()
        }),
        220_000,
        false,
        2000,
        12,
        true,
    );
    assert_eq!(ctl.engine.active().unwrap().renegotiate_until_ms, 228_000);
    let out_grace = ctl.engine.step_tick(&mk_ufcs(229_000, 4800, 900, None));
    assert!(!ctl.engine.is_engaged(), "UFCS renego=0 grace expiry at 5V must exit Active to Idle");
    assert!(
        ctl.engine.session.is_tr_latched(FastProto::Ufcs),
        "UFCS grace expiry at 5V must latch UFCS session TR off"
    );
    assert!(
        !ctl.engine.session.is_tr_latched(FastProto::Svooc),
        "UFCS TR latch must not cross-contaminate SVOOC TR"
    );
    assert!(
        out_grace.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("TIMER_RESET_GRACE_EXPIRED"))),
        "must log TIMER_RESET_GRACE_EXPIRED"
    );

    // 4c. UFCS unified TrVerify: 8s startup grace ignores transient discharging=true, then
    //     40s thermal-saturation non-recovery latches TR_LATCH and blocks further resets.
    let mut ctl_u = Controller::new(env.clone());
    ctl_u.disarm_cleanup_for_test();
    for sec in (1u64..=25).step_by(2) {
        let _ = ctl_u.engine.step_tick(&mk_ufcs(sec * 1000, 9100, 8900, None));
    }
    let done_ev = ctl_u.engine.finish_timer_reset(
        Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 7800,
            ui_soc: 45,
            vbat_mv: 4100,
            ibat_ma: 1500,
            batt_temp: 410,
            ..Default::default()
        }),
        200_000,
        true,
        2000,
        3,
        true,
    );
    assert!(
        done_ev.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("TR_VERIFY armed proto=15"))),
        "UFCS renego=1 must arm unified TrVerify"
    );
    assert!(ctl_u.engine.active().unwrap().tr_verify.is_some());
    // Transient discharging=true at +2s (within 8s CP startup grace) must NOT cancel TrVerify
    let mut dis_obs = mk_ufcs(202_000, 8100, 0, None);
    dis_obs.batt.as_mut().unwrap().discharging = true;
    let _ = ctl_u.engine.step_tick(&dis_obs);
    assert!(
        ctl_u.engine.active().unwrap().tr_verify.is_some(),
        "transient discharging during 8s UFCS CP startup grace must not cancel TrVerify"
    );
    // Drive target up to 9100 while adapter stays thermally saturated at 5900mA until +41s -> TR_LATCH
    ctl_u.engine.active_mut().unwrap().target = BusMa(9100);
    let _ = ctl_u.engine.step_tick(&mk_ufcs(215_000, 9100, 5900, None));
    assert!(!ctl_u.engine.session.is_tr_latched(FastProto::Ufcs));
    let out_latch = ctl_u.engine.step_tick(&mk_ufcs(241_000, 9100, 5900, None));
    assert!(
        ctl_u.engine.session.is_tr_latched(FastProto::Ufcs),
        "UFCS 40s non-recovery must latch UFCS session TR"
    );
    assert!(
        !ctl_u.engine.session.is_tr_latched(FastProto::Svooc),
        "UFCS TR latch must remain isolated from SVOOC"
    );
    assert!(ctl_u.engine.active().unwrap().tr_verify.is_none());
    assert!(
        out_latch.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("TR_LATCH proto=15 reason=no_recovery_40s"))),
        "must log TR_LATCH proto=15 reason=no_recovery_40s"
    );

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_svooc_tr_audit_fixes_restore_retry_pre_ap_seen_and_self_limits() {
    use crate::control::thresholds::{SvoocStat, TrVerify};
    use crate::control::TickEvent;
    use crate::sys::{read_trimmed, set_disable_node};

    let (base, mut env) = make_temp_env("svooc_tr_audit_fixes");
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(vooc_dt.join("oplus,voocphy_support"), 2u32.to_be_bytes()).unwrap();
    fs::write(env.device_model_cache_file(), "PKJ110\n").unwrap();
    fs::write(&env.proc_modules, "cvchg 145808 0 - Live 0x0\n").unwrap();
    fs::write(&env.conf_path, "UFCS_ENABLE=1\nVOOC_ENABLE=1\nPPS_ENABLE=1\nTIMER_RESET_ENABLE=1\n").unwrap();
    fs::write(&env.usb_online_file, "1\n").unwrap();
    let head = ",batt_temp,shell_temp,vbat_mv,vbat_min_mv,ibat_ma,batt_soc,ui_soc,wired_online,charge_type,notify_code,wired_ibus_ma,wired_vbus_mv,smooth_soc,led_on,fv_mv,fcc_ma,wired_icl_ma,mmi_chg,batt_soh,batt_rm,batt_fcc\n";
    let sv_param = env.cvchg_param_dir.join("svooc_stat");
    fs::create_dir_all(&env.cvchg_param_dir).unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_ibus_ma"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_full_hook"), "1\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_init_cap_ma"), "9100\n").unwrap();

    // 1. restore_temp_proto_disable() retains nodes on failure & succeeds on retry (normal + HT hold)
    let mut ctl_r = Controller::new(env.clone());
    ctl_r.disarm_cleanup_for_test();
    ctl_r.isolate_competing_proto_for_tr(FastProto::Svooc);
    assert!(ctl_r.temp_isolate_disable_node("VOOC_DISABLE"));
    let ufcs_fa = env.vot_dir.join("UFCS_DISABLE/force_active");
    let ufcs_orig = fs::read_to_string(&ufcs_fa).unwrap();
    fs::remove_file(&ufcs_fa).unwrap();
    fs::create_dir(&ufcs_fa).unwrap(); // triggers instant EISDIR on write -> sync returns false
    assert!(!ctl_r.restore_temp_proto_disable(), "failed sync must return false");
    assert_eq!(ctl_r.temp_disabled_nodes.len(), 3, "all 3 nodes must be retained for retry");
    fs::remove_dir(&ufcs_fa).unwrap();
    fs::write(&ufcs_fa, ufcs_orig).unwrap();
    ctl_r.run_tick_housekeeping();
    assert!(ctl_r.temp_disabled_nodes.is_empty(), "run_loop housekeeping must retry and clear retained nodes");
    assert_eq!(read_trimmed(&env.vot_dir.join("VOOC_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("UFCS_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("PPS_DISABLE/force_active")).as_deref(), Some("0"));

    // 1b. HT-hold restore retains only the node that failed to clear while releasing others
    ctl_r.isolate_competing_proto_for_tr(FastProto::Svooc);
    assert!(ctl_r.temp_isolate_disable_node("VOOC_DISABLE"));
    let pps_fa = env.vot_dir.join("PPS_DISABLE/force_active");
    let pps_orig = fs::read_to_string(&pps_fa).unwrap();
    fs::remove_file(&pps_fa).unwrap();
    fs::create_dir(&pps_fa).unwrap();
    ctl_r.engine.phase = ChargePhase::Hold(crate::control::engine::HoldState::HighTemp);
    assert!(!ctl_r.restore_temp_proto_disable());
    assert_eq!(ctl_r.temp_disabled_nodes, vec!["PPS_DISABLE"]);
    assert_eq!(read_trimmed(&env.vot_dir.join("UFCS_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("VOOC_DISABLE/force_active")).as_deref(), Some("0"));
    fs::remove_dir(&pps_fa).unwrap();
    fs::write(&pps_fa, pps_orig).unwrap();
    ctl_r.run_tick_housekeeping();
    assert!(ctl_r.temp_disabled_nodes.is_empty(), "run_loop housekeeping must also retry HT-hold restores");
    assert_eq!(read_trimmed(&env.vot_dir.join("PPS_DISABLE/force_active")).as_deref(), Some("0"));
    ctl_r.engine.phase = ChargePhase::Idle;

    // 2. Stage 2 transient VOOC_DISABLE=1 write failure keeps Active, does NOT latch or bump count
    let sv_base = SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 100,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        vphy_warm_act: true,
        txbuff_ok: true,
        ..Default::default()
    };
    let mk_sv = |now_ms: u64, vbus: i64, ibat: i64, vbat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        svooc_stat: Some(sv_base),
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: vbus,
            ui_soc: 45,
            vbat_mv: vbat,
            ibat_ma: ibat,
            batt_temp: 400,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    for sec in [1u64, 15, 30] {
        let out = ctl_r.engine.step_tick(&mk_sv(sec * 1000, 9200, 8900, 4400));
        ctl_r.apply_tick_output(out);
    }
    let vooc_fa = env.vot_dir.join("VOOC_DISABLE/force_active");
    let vooc_orig = fs::read_to_string(&vooc_fa).unwrap();
    fs::remove_file(&vooc_fa).unwrap();
    fs::create_dir(&vooc_fa).unwrap();
    ctl_r.run_svooc_disable_timer_reset_io(FastProto::Svooc, "adapter_throttle");
    assert!(ctl_r.engine.is_engaged(), "transient VOOC_DISABLE=1 failure must keep Active");
    assert_eq!(ctl_r.engine.session.timer_reset_count, 0);
    assert!(!ctl_r.engine.session.is_tr_latched(FastProto::Svooc));
    fs::remove_dir(&vooc_fa).unwrap();
    fs::write(&vooc_fa, vooc_orig).unwrap();
    assert!(ctl_r.restore_temp_proto_disable());

    // 3. Stage 2 -> pre_ap_seen -> Stage 3 ordering rejects old-session tail frames
    fs::write(&env.head_file, head).unwrap();
    let write_batt = |ct: i64, vbus: i64| {
        let row = format!(",400,350,4350,4348,-4000,45,45,1,{},0,4000,{},45,0,4560,9100,4000,1,100,2500,5500\n", ct, vbus);
        fs::write(&env.content_file, row).unwrap();
    };
    let write_sv_ap = |ap_seen: i64| {
        fs::write(&sv_param, format!("1 1 1 {} 91 0 10 0 1 1 440 495 500 0 1 1 50 1\n", ap_seen)).unwrap();
    };
    write_sv_ap(100);
    write_batt(14, 9100);
    let content_bg = env.content_file.clone();
    let sv_bg = sv_param.clone();
    let bg = std::thread::spawn(move || {
        // Old session tail frame increments ap_seen 100 -> 105 before exiting to ct=2 / 4800mV
        fs::write(&sv_bg, "1 1 1 105 91 0 10 0 1 1 440 495 500 0 1 1 50 1\n").unwrap();
        std::thread::sleep(std::time::Duration::from_millis(30));
        let row = ",400,350,4100,4098,-1000,45,45,1,2,0,1000,4800,45,0,4560,9100,2000,1,100,2500,5500\n";
        fs::write(&content_bg, row).unwrap();
    });
    let (exit_ok, _) = ctl_r.wait_svooc_soft_exit(500, 15, 20);
    bg.join().unwrap();
    assert!(exit_ok, "Stage 2 must succeed once ct=2 && vbus=4800");
    let pre_ap_seen = crate::control::read_svooc_stat(&env).unwrap().ap_seen;
    assert_eq!(pre_ap_seen, 105, "pre_ap_seen sampled post-exit must capture tail frame count 105");
    write_batt(14, 9100);
    let (stale_ok, _, _) = ctl_r.poll_svooc_renegotiation(FastProto::Svooc, pre_ap_seen, 100, 20);
    assert!(!stale_ok, "ap_seen==pre_ap_seen (105) must not pass as fresh re-handshake");
    write_sv_ap(106);
    let (fresh_ok, _, _) = ctl_r.poll_svooc_renegotiation(FastProto::Svooc, pre_ap_seen, 100, 20);
    assert!(fresh_ok, "fresh ap_seen (106 > 105) at ct=14 && vbus=9100 must succeed");

    // 3b. PKJ110 vooc_online_keep soft-exit sequence: ct stays 14 while vbus drops to 5153mV;
    //     must wait while vooc_online_keep=1 and succeed once check_charger_out_work clears keep -> 0.
    let head_keep = ",batt_temp,shell_temp,vbat_mv,vbat_min_mv,ibat_ma,batt_soc,ui_soc,wired_online,charge_type,notify_code,wired_ibus_ma,wired_vbus_mv,smooth_soc,led_on,fv_mv,fcc_ma,wired_icl_ma,mmi_chg,batt_soh,batt_rm,batt_fcc,vooc_online,vooc_started,vooc_charging,vooc_online_keep\n";
    fs::write(&env.head_file, head_keep).unwrap();
    let write_keep_row = |vbus: i64, started: u8, charging: u8, keep: u8| {
        let row = format!(
            ",366,360,4246,4240,-1077,19,19,1,14,0,1077,{},19,0,4560,9100,2000,1,100,1100,6100,1,{},{},{}\n",
            vbus, started, charging, keep
        );
        fs::write(&env.content_file, row).unwrap();
    };
    write_keep_row(8637, 1, 1, 1);
    let parsed_active = crate::sys::read_battery_log(&env).unwrap();
    assert_eq!(parsed_active.vooc_started, Some(true));
    assert_eq!(parsed_active.vooc_charging, Some(true));
    assert_eq!(parsed_active.vooc_online_keep, Some(true));
    // Stay in ct=14, vbus=5153, started=0, charging=0, keep=1 -> must NOT exit early
    write_keep_row(5153, 0, 0, 1);
    let (early_ok, _) = ctl_r.wait_svooc_soft_exit(80, 15, 10);
    assert!(!early_ok, "must wait while vooc_online_keep=1 before check_charger_out_work finishes");
    // Transition keep: 1 -> 0 in background while ct stays 14 -> must succeed promptly
    let content_bg2 = env.content_file.clone();
    let bg2 = std::thread::spawn(move || {
        std::thread::sleep(std::time::Duration::from_millis(35));
        let row = ",361,360,3890,3888,-1077,19,19,1,14,0,1077,5153,19,0,4560,9100,2000,1,100,1100,6100,1,0,0,0\n";
        fs::write(&content_bg2, row).unwrap();
    });
    let (keep_ok, keep_batt) = ctl_r.wait_svooc_soft_exit(500, 15, 20);
    bg2.join().unwrap();
    assert!(keep_ok, "PKJ110 soft exit (ct=14, vbus=5153, keep 1->0) must succeed");
    assert_eq!(keep_batt.unwrap().vooc_online_keep, Some(false));
    fs::write(&env.head_file, head).unwrap();
    write_batt(14, 8900);
    let (hv_ok, _) = ctl_r.wait_svooc_soft_exit(80, 15, 15);
    assert!(!hv_ok, "high VBUS (>=6000mV) must never satisfy soft-exit");

    // 4. Stage 2 HV exit timeout (renego=0 while still ct=14 && vbus=8900) keeps Active & thermal.ith_cur
    ctl_r.engine.session.thermal.ith_cur = 6500;
    ctl_r.engine.session.thermal.ceil = 6500;
    let _ = ctl_r.engine.finish_timer_reset(
        Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 8900,
            ui_soc: 45,
            vbat_mv: 4350,
            ibat_ma: 7200,
            batt_temp: 420,
            ..Default::default()
        }),
        40_000,
        false,
        8000,
        8,
        true,
    );
    assert!(ctl_r.engine.is_engaged(), "HV ct=14 exit timeout must stay Active");
    assert_eq!(ctl_r.engine.session.thermal.ith_cur, 6500, "thermal.ith_cur must be preserved");
    assert!(ctl_r.engine.active().unwrap().saw_high_v);
    assert!(ctl_r.engine.session.is_tr_latched(FastProto::Svooc));

    // 5. TrVerify self-limit cancellations (ratchet.cap, eff.stop, same-tick CP_HEADROOM cut)
    env.dry_run = true;
    let mut ctl_v = Controller::new(env.clone());
    ctl_v.disarm_cleanup_for_test();
    for sec in [1u64, 15, 30] {
        let out = ctl_v.engine.step_tick(&mk_sv(sec * 1000, 9200, 8900, 4400));
        ctl_v.apply_tick_output(out);
    }
    // 5a: ratchet.cap < req cancels without latching
    ctl_v.engine.active_mut().unwrap().tr_verify = Some(TrVerify::new(BusMa(9000), 30_000));
    ctl_v.engine.active_mut().unwrap().pid.ratchet.cap = Some(BusMa(7000));
    let out_r = ctl_v.engine.step_tick(&mk_sv(31_000, 9200, 6800, 4400));
    assert!(ctl_v.engine.active().unwrap().tr_verify.is_none());
    assert!(!ctl_v.engine.session.is_tr_latched(FastProto::Svooc));
    assert!(out_r.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("TR_VERIFY cancelled"))));

    // 5b: vbat >= eff.stop cancels without latching
    ctl_v.engine.active_mut().unwrap().pid.ratchet.cap = None;
    ctl_v.engine.active_mut().unwrap().tr_verify = Some(TrVerify::new(BusMa(9000), 32_000));
    let stop_mv = ctl_v.engine.eff.stop;
    let _ = ctl_v.engine.step_tick(&mk_sv(33_000, 9200, 7200, stop_mv));
    assert!(ctl_v.engine.active().unwrap().tr_verify.is_none());
    assert!(!ctl_v.engine.session.is_tr_latched(FastProto::Svooc));

    // 5c: same-tick ordering inversion — CP_HEADROOM on the 3rd relapse tick (ibat=7200 < req=8100)
    //     must cancel TrVerify before TrVerify::step() can latch `relapse_under_60s`.
    let mut v_rel2 = TrVerify::new(BusMa(9000), 30_000);
    v_rel2.recovered_at_ms = Some(30_000);
    v_rel2.relapse_hits = 2;
    ctl_v.engine.active_mut().unwrap().tr_verify = Some(v_rel2);
    ctl_v.engine.active_mut().unwrap().target = BusMa(8500);
    ctl_v.engine.active_mut().unwrap().pid.last_vbus_cut_ms = 0;
    let out_cp = ctl_v.engine.step_tick(&mk_sv(35_000, 9900, 7200, 4400));
    assert!(
        out_cp.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("TR_VERIFY cancelled (cut=CP_HEADROOM"))),
        "CP_HEADROOM cut must cancel TrVerify on the same tick even on 3rd relapse hit"
    );
    assert!(ctl_v.engine.active().unwrap().tr_verify.is_none());
    assert!(!ctl_v.engine.session.is_tr_latched(FastProto::Svooc));

    // 5d: PID raise limiters (vbat >= eff.warn, ir_drop_hold, vbus_hold_raise) cancel when target < req
    //     even past the 40s recovery deadline.
    let (vbus_warn, _) = crate::control::cp_vbus_headroom_bounds();
    let warn_mv = ctl_v.engine.eff.warn;
    ctl_v.engine.active_mut().unwrap().tr_verify = Some(TrVerify::new(BusMa(9000), 10_000));
    ctl_v.engine.active_mut().unwrap().target = BusMa(7000);
    let _ = ctl_v.engine.step_tick(&mk_sv(60_000, 9200, 7000, warn_mv));
    assert!(ctl_v.engine.active().unwrap().tr_verify.is_none());
    assert!(
        !ctl_v.engine.session.is_tr_latched(FastProto::Svooc),
        "vbat>=eff.warn must cancel instead of latching"
    );

    ctl_v.engine.active_mut().unwrap().tr_verify = Some(TrVerify::new(BusMa(9000), 10_000));
    ctl_v.engine.active_mut().unwrap().target = BusMa(7000);
    ctl_v.engine.active_mut().unwrap().pid.ir_drop_hold = true;
    let _ = ctl_v.engine.step_tick(&mk_sv(61_000, 9200, 7000, 4400));
    assert!(ctl_v.engine.active().unwrap().tr_verify.is_none());
    assert!(
        !ctl_v.engine.session.is_tr_latched(FastProto::Svooc),
        "ir_drop_hold must cancel instead of latching"
    );

    ctl_v.engine.active_mut().unwrap().pid.ir_drop_hold = false;
    ctl_v.engine.active_mut().unwrap().tr_verify = Some(TrVerify::new(BusMa(9000), 10_000));
    ctl_v.engine.active_mut().unwrap().target = BusMa(7000);
    let _ = ctl_v.engine.step_tick(&mk_sv(62_000, vbus_warn, 7000, 4400));
    assert!(ctl_v.engine.active().unwrap().tr_verify.is_none());
    assert!(
        !ctl_v.engine.session.is_tr_latched(FastProto::Svooc),
        "vbus_hold_raise must cancel instead of latching"
    );

    // 6. PROTO_SWITCH (14 -> 15 -> 14 after >40s) auto-drops old ActiveSession::tr_verify
    ctl_v.engine.active_mut().unwrap().tr_verify = Some(TrVerify::new(BusMa(9000), 62_000));
    let mut ufcs_obs = mk_sv(63_000, 9200, 7000, 4400);
    ufcs_obs.batt.as_mut().unwrap().charge_type = 15;
    let _ = ctl_v.engine.step_tick(&ufcs_obs);
    assert!(
        ctl_v.engine.active().unwrap().tr_verify.is_none(),
        "PROTO_SWITCH 14->15 must auto-drop stale ActiveSession::tr_verify"
    );
    let _ = ctl_v.engine.step_tick(&mk_sv(120_000, 9200, 7000, 4400));
    assert!(
        !ctl_v.engine.session.is_tr_latched(FastProto::Svooc),
        "returning to SVOOC >40s after PROTO_SWITCH must not falsely latch no_recovery_40s"
    );

    let _ = set_disable_node(&env, "VOOC_DISABLE", 0);
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_pps_stop_brake_series_scaling_and_vbus_floor_guard() {
    use crate::control::{
        PpsVbusFloorGuard, PPS_FLOOR_RELIEF_OFFSET_CELL_MA, PPS_KERNEL_DEADBAND_CELL_MA,
        PPS_STOP_BRAKE_CELL_MA, PPS_VBUS_FLOOR_DROP_RESET_MV, PPS_VBUS_FLOOR_HOLD_MS,
        PPS_VBUS_FLOOR_MARGIN_MV,
    };

    let cfg = Config::default();
    let eff_pps = compute_eff_thresholds(&cfg, 8); // setpoint=4550, stop=4530, warn=4495

    // 1. compute_pps_envelope fast-brake scales with CellSeries (cell-side -250mA):
    //    2S 1:1 -> ibus - 250, 1S 2:1 CP -> ibus - 125 (avoids 1S cell -500mA fast-cut trip).
    let mut g = GaugeTracker::default();
    g.update_sample(CellMv(4530), CellMa(2000), CellSeries::S2, true, 1000);
    g.update_sample(CellMv(4542), CellMa(2000), CellSeries::S2, true, 2000); // dv=+12, 4542+12>=4550
    let env_2s = compute_pps_env_new(PpsEnvInput {
        eff: &eff_pps,
        gauge: &g,
        proto: FastProto::Pps,
        series: CellSeries::S2,
        vbat: CellMv(4542),
        ibat_ibus: BusMa(2000),
        soc: 85,
        discharging: false,
        v_high_ok: true,
        ctx: PpsEnvContext::default(),
    });
    assert_eq!(env_2s, Some(BusMa(2000 - PPS_STOP_BRAKE_CELL_MA)));

    let env_1s = compute_pps_env_new(PpsEnvInput {
        eff: &eff_pps,
        gauge: &g,
        proto: FastProto::Pps,
        series: CellSeries::S1,
        vbat: CellMv(4542),
        ibat_ibus: BusMa(2000),
        soc: 85,
        discharging: false,
        v_high_ok: true,
        ctx: PpsEnvContext::default(),
    });
    assert_eq!(env_1s, Some(BusMa(2000 - PPS_STOP_BRAKE_CELL_MA / 2)));

    // 2. PpsVbusFloorGuard 2S & 1S direct unit verification
    let mut g_steady = GaugeTracker::default();
    g_steady.update_sample(CellMv(4447), CellMa(1190), CellSeries::S2, true, 10_000);
    g_steady.update_sample(CellMv(4448), CellMa(1200), CellSeries::S2, true, 11_000); // seen_fresh=true, dv=+1, !stale

    let pjd_cfg = Config {
        setpoint: 4470,
        pps_setpoint: 4460,
        stop_zone: 4440,
        warn_zone: 4410,
        volt_max: 4475,
        hard_red: 4480,
        failsafe: 4490,
        ..Config::default()
    };
    let eff_pjd = compute_eff_thresholds(&pjd_cfg, 8);
    assert_eq!(eff_pjd.setpoint, 4460);

    #[allow(clippy::too_many_arguments)]
    fn mk_reg<'a>(
        cfg: &'a Config,
        eff: &'a EffThresholds,
        gauge: &'a GaugeTracker,
        series: CellSeries,
        vbat: i64,
        vbus: i64,
        ibat_ibus: i64,
        target: i64,
        cv_only: bool,
        thermal: i64,
        ks: Option<BusMa>,
    ) -> RegInput<'a> {
        RegInput {
            cfg,
            eff,
            gauge,
            proto: FastProto::Pps,
            series,
            vbat: CellMv(vbat),
            vbus_mv: vbus,
            ibat_ibus: BusMa(ibat_ibus),
            soc: 93,
            discharging: false,
            v_high_ok: true,
            cv_only,
            cap: BusMa(5000),
            tfg_protect: None,
            thermal_ceil: BusMa(thermal),
            pps_env: Some(BusMa(ibat_ibus + 100)),
            kernel_safety: ks,
            dt_ms: 500,
            target: BusMa(target),
            last_written: BusMa(target),
            cool_mode: false,
        }
    }

    // 2a. 2S: armed at tick 0, accumulates 2000ms (4 x 500ms), aligns to ibat_ibus - 100
    let mut guard = PpsVbusFloorGuard::default();
    let inp_2s = mk_reg(&pjd_cfg, &eff_pjd, &g_steady, CellSeries::S2, 4448, 8896, 1200, 890, true, 5000, None);
    assert_eq!(guard.evaluate(&inp_2s, 500, false, None), None); // arm (elapsed=0)
    assert!(guard.armed);
    assert_eq!(guard.evaluate(&inp_2s, 500, false, None), None); // 500ms
    assert_eq!(guard.evaluate(&inp_2s, 500, false, None), None); // 1000ms
    assert_eq!(guard.evaluate(&inp_2s, 500, false, None), None); // 1500ms
    let r2s = guard.evaluate(&inp_2s, 500, false, None); // 2000ms -> fire!
    assert_eq!(r2s, Some(BusMa(1200 - PPS_FLOOR_RELIEF_OFFSET_CELL_MA)));
    assert!(!guard.armed, "guard must clear after issuing relief");

    // 2b. 1S 2:1 CP: bus deadband is 100mA (>100mA triggers), relief offset is 50mA
    let inp_1s_in_db = mk_reg(
        &pjd_cfg,
        &eff_pjd,
        &g_steady,
        CellSeries::S1,
        4448,
        8896,
        1000,
        1000 - PPS_KERNEL_DEADBAND_CELL_MA / 2, // diff == 100mA (inside deadband, must NOT arm)
        true,
        5000,
        None,
    );
    assert_eq!(guard.evaluate(&inp_1s_in_db, 500, false, None), None);
    assert!(!guard.armed, "1S diff == 100mA bus (200mA cell) is inside deadband");

    let inp_1s_stuck = mk_reg(&pjd_cfg, &eff_pjd, &g_steady, CellSeries::S1, 4448, 8896, 1000, 870, true, 5000, None);
    assert_eq!(guard.evaluate(&inp_1s_stuck, 500, false, None), None); // arm
    assert_eq!(
        guard.evaluate(&inp_1s_stuck, PPS_VBUS_FLOOR_HOLD_MS as i64, false, None),
        Some(BusMa(1000 - PPS_FLOOR_RELIEF_OFFSET_CELL_MA / 2))
    );

    // 2c. VBUS actively dropping >= 30mV resets elapsed timer & re-anchors (not stuck!)
    let inp_hi = mk_reg(&pjd_cfg, &eff_pjd, &g_steady, CellSeries::S2, 4448, 8950, 1200, 890, true, 5000, None);
    assert_eq!(guard.evaluate(&inp_hi, 500, false, None), None); // arm @ 8950
    assert_eq!(guard.evaluate(&inp_hi, 1500, false, None), None); // 1500ms
    let inp_dropped = mk_reg(
        &pjd_cfg,
        &eff_pjd,
        &g_steady,
        CellSeries::S2,
        4448,
        8950 - PPS_VBUS_FLOOR_DROP_RESET_MV,
        1200,
        890,
        true,
        5000,
        None,
    );
    assert_eq!(guard.evaluate(&inp_dropped, 600, false, None), None); // reset!
    assert_eq!(guard.elapsed_ms, 0, "actual VBUS drop >= 30mV must reset floor-stall timer");
    assert_eq!(guard.anchor_vbus_mv, 8920);

    // 2d. Strict gate invariants: !cv_only, vbat > setpoint-5, vbus > 2*vbat+60, rising_to_sp, SoftRatchet
    guard.clear();
    let inp_no_cv = mk_reg(&pjd_cfg, &eff_pjd, &g_steady, CellSeries::S2, 4448, 8896, 1200, 890, false, 5000, None);
    assert_eq!(guard.evaluate(&inp_no_cv, 2500, false, None), None);
    assert!(!guard.armed, "must not arm outside CV_ONLY");

    let inp_near_sp = mk_reg(&pjd_cfg, &eff_pjd, &g_steady, CellSeries::S2, 4456, 8912, 1200, 890, true, 5000, None);
    assert_eq!(guard.evaluate(&inp_near_sp, 2500, false, None), None);
    assert!(!guard.armed, "must not arm inside CV_DEADBAND_MV (4456 > 4455)");

    let inp_vbus_headroom = mk_reg(
        &pjd_cfg,
        &eff_pjd,
        &g_steady,
        CellSeries::S2,
        4448,
        4448 * 2 + PPS_VBUS_FLOOR_MARGIN_MV + 1,
        1200,
        890,
        true,
        5000,
        None,
    );
    assert_eq!(guard.evaluate(&inp_vbus_headroom, 2500, false, None), None);
    assert!(!guard.armed, "must not arm when VBUS has >60mV headroom above 2*vbat");

    let mut g_rise = GaugeTracker::default();
    g_rise.update_sample(CellMv(4440), CellMa(1200), CellSeries::S2, true, 10_000);
    g_rise.update_sample(CellMv(4452), CellMa(1200), CellSeries::S2, true, 11_000); // dv=+12, 4452+12>=4460
    let inp_rise = mk_reg(&pjd_cfg, &eff_pjd, &g_rise, CellSeries::S2, 4452, 8904, 1200, 890, true, 5000, None);
    assert_eq!(guard.evaluate(&inp_rise, 2500, false, None), None);
    assert!(!guard.armed, "must not arm on rising edge toward setpoint");

    // SoftRatchet cap <= target blocks relief
    guard.clear();
    assert_eq!(guard.evaluate(&inp_2s, 500, false, Some(BusMa(890))), None);
    assert_eq!(
        guard.evaluate(&inp_2s, 2500, false, Some(BusMa(890))),
        None,
        "SoftRatchet cap <= target must suppress floor relief"
    );

    // 3. Stage B safety/thermal ceiling strictly dominates PidState::step() floor relief
    let mut pid = PidState::default();
    let inp_th = mk_reg(&pjd_cfg, &eff_pjd, &g_steady, CellSeries::S2, 4448, 8896, 1200, 890, true, 890, None);
    let _ = pid.step(&inp_th); // arm
    let out_th = pid.step(&RegInput { dt_ms: 2500, ..inp_th });
    assert_eq!(out_th.target_current, BusMa(890), "thermal ceiling must still cap relief");
    assert!(!out_th.pps_floor_relief, "suppressed relief must not report pps_floor_relief");
    assert!(!out_th.should_write, "unchanged thermal-capped target must not rewrite");

    let inp_ks = mk_reg(&pjd_cfg, &eff_pjd, &g_steady, CellSeries::S2, 4448, 8896, 1200, 890, true, 5000, Some(BusMa(800)));
    let _ = pid.step(&inp_ks);
    let out_ks = pid.step(&RegInput { dt_ms: 2500, ..inp_ks });
    assert_eq!(out_ks.target_current, BusMa(800), "KernelSafety must strictly win over relief");
    assert!(!out_ks.pps_floor_relief);
}

#[test]
fn test_pjd110_pps_cv_only_vbus_floor_deadlock_relief_end_to_end() {
    use crate::control::{ControlEngine, StartupObs, TickEvent};

    // Reproduces the exact real-device PJD110 (4470mV / pps_sp=4460 / stop=4440) tail sequence
    // from cvchg-diag-PJD110-20261224-063543/csv/cvchg-run-1798065065.csv rows [812..948]:
    // 1) Enters CV_ONLY at vbat=4460mV;
    // 2) Brief load dip -> rebound triggers PPS_ENV fast-brake (1240 -> 899 -> 890mA);
    // 3) VBUS is pinned at 8894..8898mV (vbus_min = 2*vbat) with ibat=1181..1214mA (>890+200mA);
    // 4) After 2.0s stuck at floor, ControlEngine emits PPS_FLOOR_RELIEF aligning target to
    //    ibat - 100 = 1114mA (inside kernel ±200mA deadband, preventing 5x request vbus too low).
    let policy = test_fixture_policy("PJD110", "6.1-android14-11-4k").expect("PJD110 fixture");
    let mut cfg = Config::default_for(&policy);
    cfg.pps_cap_max = 6000;
    let caps = PlatformCaps {
        has_ufcs_curr: true,
        has_pps_curr: true,
        has_vooc_curr: true,
        has_ap_voocphy: false,
        ap_voocphy_known_adsp: true,
        has_ufcs_pr: false,
        has_ufcs_disable: true,
        has_vooc_disable: true,
        has_pps_disable: true,
        has_fv_max: true,
        has_cool_down: true,
        has_gauge_update: true,
        has_chg_disable: true,
        has_plc_force_buck: true,
        has_shell_back_tz: true,
    };
    let (mut engine, _) = ControlEngine::new(cfg, policy, caps, true);
    let _ = engine.init_session(&StartupObs {
        now_ms: 500,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(353),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });

    let mk_obs = |now_ms: u64, soc: i64, vbat: i64, ibat: i64, vbus: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        batt: Some(BatteryLog {
            batt_temp: 353,
            shell_temp: 353,
            vbat_mv: vbat,
            ibat_ma: ibat,
            discharging: false,
            ui_soc: soc,
            wired_online: 1,
            charge_type: 8,
            wired_vbus_mv: vbus,
            led_on: false,
            batt_rm: 3940,
            batt_fcc: 4420,
            batt_soh: 90,
            ..BatteryLog::default()
        }),
        adapter_power: 55_000,
        cpa_power: 55_000,
        cvchg_loaded: true,
        ..TickObs::default()
    };

    // Engage at SOC 92, then touch vbat=4460 to enter CV_ONLY
    let _ = engine.step_tick(&mk_obs(1_000, 92, 4445, 1320, 8910));
    let _ = engine.step_tick(&mk_obs(2_000, 92, 4450, 1327, 8915));
    let _ = engine.step_tick(&mk_obs(3_000, 92, 4460, 1327, 8925));
    assert!(
        engine.active().is_some_and(|a| a.cv_stage.is_cv_only()),
        "must enter CV_ONLY at vbat=4460"
    );

    // Load dip to 4423 / 920mA followed by rebound to 4447 / 1181mA -> PPS_ENV fast-brake cuts target
    let _ = engine.step_tick(&mk_obs(4_000, 92, 4423, 920, 8884));
    let _ = engine.step_tick(&mk_obs(5_000, 93, 4447, 1181, 8894));
    let cut_tgt = engine.active().unwrap().target.0;
    assert!(
        cut_tgt <= 950,
        "rebound fast-brake should cut target into <=950mA (creating >200mA floor stall), got {}",
        cut_tgt
    );

    // Hold 200ms ticks stuck at vbus=8894..8898mV (2*vbat=8894..8898mV) with ibat=1181..1214mA
    let mut saw_relief_log = false;
    let mut relief_at_ms = 0u64;
    for step in 1..=15u64 {
        let t = 5_000 + step * 200;
        let (vbat, ibat, vbus) = if step < 6 {
            (4447, 1181, 8894)
        } else if step < 11 {
            (4448, 1179, 8898)
        } else {
            (4449, 1214, 8896)
        };
        let out = engine.step_tick(&mk_obs(t, 93, vbat, ibat, vbus));
        for ev in &out.events {
            if let TickEvent::Log(msg) = ev {
                if msg.contains("PPS_FLOOR_RELIEF") {
                    saw_relief_log = true;
                    relief_at_ms = t;
                }
            }
        }
        if saw_relief_log {
            break;
        }
    }

    assert!(saw_relief_log, "engine must emit PPS_FLOOR_RELIEF after >=2s stuck at 2*vbat floor");
    assert!(
        (7_000..=7_600).contains(&relief_at_ms),
        "relief should fire right after 2.0s hold (expected 7000..7600ms, got {}ms)",
        relief_at_ms
    );
    let new_tgt = engine.active().unwrap().target.0;
    assert_eq!(
        new_tgt, 1114,
        "relief target must align inside kernel deadband at ibat(1214) - 100 = 1114mA"
    );
    assert!(
        1214 - new_tgt <= 200 && new_tgt < 1214,
        "new_tgt={} must clear >200mA kernel request-vbus-too-low without rising above ibat=1214",
        new_tgt
    );
}

#[test]
fn test_ufcs_pr_dt_probe_ladder_mode_and_reconciler() {
    use crate::control::{StartupObs, TickEvent};

    // 1. LadderMode kernel string parsing & param encoding
    assert_eq!(LadderMode::from_kernel_str("0"), LadderMode::Off);
    assert_eq!(LadderMode::from_kernel_str("N"), LadderMode::Off);
    assert_eq!(LadderMode::from_kernel_str("1"), LadderMode::LastRow);
    assert_eq!(LadderMode::from_kernel_str("Y"), LadderMode::LastRow);
    assert_eq!(LadderMode::from_kernel_str("2\n"), LadderMode::AllRows);
    assert_eq!(LadderMode::from_kernel_str("3"), LadderMode::Off);
    assert_eq!(LadderMode::AllRows.as_param(), "2");
    assert_eq!(LadderMode::AllRows.as_u8(), 2);

    // 2. Fail-closed DT probe for oplus,support_pr (only matches *ufcs* parent node)
    let (base_neg, env_neg) = make_temp_env("ufcs_pr_dt_neg");
    fs::create_dir_all(env_neg.dt_root.join("soc/oplus,display")).unwrap();
    fs::write(env_neg.dt_root.join("soc/oplus,display/oplus,support_pr"), b"").unwrap();
    assert!(!probe_ufcs_pr_from_dt(&env_neg));
    assert!(!detect_ufcs_pr(&env_neg));
    assert_eq!(
        fs::read_to_string(env_neg.ufcs_pr_cache_file()).unwrap().trim(),
        "0"
    );

    let (base_pos, env_pos) = make_temp_env("ufcs_pr_dt_pos");
    fs::create_dir_all(env_pos.dt_root.join("soc/oplus_chg/oplus,ufcs_charge")).unwrap();
    fs::write(
        env_pos.dt_root.join("soc/oplus_chg/oplus,ufcs_charge/oplus,support_pr"),
        b"",
    )
    .unwrap();
    assert!(probe_ufcs_pr_from_dt(&env_pos));
    assert!(detect_ufcs_pr(&env_pos));
    assert_eq!(
        fs::read_to_string(env_pos.ufcs_pr_cache_file()).unwrap().trim(),
        "1"
    );
    let recon_txt = run_recon(&env_pos);
    assert!(recon_txt.contains("ufcs_support_pr=1\n"), "{}", recon_txt);

    // 3. desired_ladder_mode matrix across PMS110 (PR) vs PJZ110 (non-PR) vs PPS vs SVOOC vs cold temp
    let pol_pms = test_fixture_policy("PMS110", "6.12-android16-6-4k").unwrap();
    let pol_op13 = test_fixture_policy("PJZ110", "6.6-android15-8-4k").unwrap();
    assert_eq!(
        desired_ladder_mode(CellMv(4560), &pol_pms, 15, true, UFCS_PR_FULL_TABLE_MIN_TEMP_01C),
        LadderMode::AllRows
    );
    // Even with user-lowered setpoint 4540 <= 4550 clamp, PR UFCS must still use AllRows(2)
    assert_eq!(
        desired_ladder_mode(CellMv(4540), &pol_pms, 15, true, 250),
        LadderMode::AllRows
    );
    // Cold <20.0°C falls back to LastRow(1) on PR UFCS
    assert_eq!(
        desired_ladder_mode(CellMv(4560), &pol_pms, 15, true, UFCS_PR_FULL_TABLE_MIN_TEMP_01C - 1),
        LadderMode::LastRow
    );
    // PPS(8) never uses AllRows(2) even on a PR device
    assert_eq!(
        desired_ladder_mode(CellMv(4560), &pol_pms, 8, true, 280),
        LadderMode::LastRow
    );
    // SVOOC(14) always Off
    assert_eq!(
        desired_ladder_mode(CellMv(4560), &pol_pms, 14, true, 280),
        LadderMode::Off
    );
    // Legacy non-PR PJZ110 UFCS stays strictly LastRow(1)
    assert_eq!(
        desired_ladder_mode(CellMv(4560), &pol_op13, 15, false, 300),
        LadderMode::LastRow
    );

    // 4. End-to-end HwReconciler & WebUI status: PR UFCS writes ladder_hook=2, switches to 1 on PPS, 0 on unplug
    fs::create_dir_all(&env_pos.cvchg_param_dir).unwrap();
    for p in ["full_hook", "ladder_hook", "warm_hook", "pdo_hook"] {
        fs::write(env_pos.cvchg_param_dir.join(p), "0\n").unwrap();
    }
    fs::write(env_pos.cvchg_param_dir.join("ladder_vbat"), "4570\n").unwrap();
    fs::write(env_pos.cvchg_param_dir.join("puc_stat"), "10 4 1 0 1 1096 0 0\n").unwrap();
    fs::write(&env_pos.proc_modules, "cvchg 65536 0 - Live 0x0000000000000000\n").unwrap();
    for node in [
        "UFCS_CURR",
        "PPS_CURR",
        "VOOC_CURR",
        "COOL_DOWN",
        "FV_MAX",
        "GAUGE_UPDATE",
        "UFCS_DISABLE",
        "VOOC_DISABLE",
        "PPS_DISABLE",
        "CHG_DISABLE",
    ] {
        let d = env_pos.vot_dir.join(node);
        fs::create_dir_all(&d).unwrap();
        fs::write(d.join("force_active"), "0\n").unwrap();
        fs::write(d.join("force_val"), "0\n").unwrap();
        fs::write(d.join("status"), "effective=MAX_VOTER type=Min v=9100\n").unwrap();
    }
    fs::write(
        &env_pos.head_file,
        ",batt_temp,shell_temp,vbat_mv,ibat_ma,batt_soc,ui_soc,wired_online,charge_type,wired_vbus_mv,led_on,fv_mv,batt_rm,batt_fcc,batt_soh\n",
    )
    .unwrap();
    fs::write(
        &env_pos.content_file,
        ",250,250,4350,-9000,60,60,1,15,9200,0,4560,5400,9000,100\n",
    )
    .unwrap();

    let caps = PlatformCaps::probe(&env_pos);
    assert!(caps.has_ufcs_pr);
    let mut ctl = Controller::new(env_pos.clone());
    ctl.disarm_cleanup_for_test();
    assert!(ctl.engine.caps.has_ufcs_pr);
    let (init_hw, _) = ctl.engine.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(250),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "2".into(),
        warm_stat: None,
        svooc_stat: None,
    });
    ctl.apply_tick_output(crate::control::TickOutput {
        hw: init_hw,
        events: Vec::new(),
        sleep_ms: 0,
        exit_code: None,
    });

    let mut obs_ufcs = TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        batt: Some(BatteryLog {
            vbat_mv: 4350,
            ibat_ma: 9000,
            ui_soc: 60,
            batt_soc: 60,
            batt_temp: 250,
            shell_temp: 250,
            wired_online: 1,
            charge_type: 15,
            wired_vbus_mv: 9200,
            ..Default::default()
        }),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        ..Default::default()
    };
    let out_ufcs = ctl.engine.step_tick(&obs_ufcs);
    assert_eq!(out_ufcs.hw.hooks.ladder, LadderMode::AllRows);
    ctl.apply_tick_output(out_ufcs);
    assert_eq!(
        fs::read_to_string(env_pos.cvchg_param_dir.join("ladder_hook")).unwrap().trim(),
        "2"
    );
    let (rc_st, st_txt) = dispatch_webui(&env_pos, &["status".into()]);
    assert_eq!(rc_st, 0);
    assert!(st_txt.contains("LADDER_HOOK=2\n"), "{}", st_txt);
    assert!(st_txt.contains("CAPS_UFCS_PR=1\n"), "{}", st_txt);

    // Switch to PPS(8) with setpoint 4560 > 4550 -> reconciler downgrades ladder_hook 2 -> 1
    ctl.engine.cfg.pps_setpoint = 4560;
    obs_ufcs.now_ms = 3000;
    obs_ufcs.batt.as_mut().unwrap().charge_type = 8;
    obs_ufcs.adapter_power = 55_000;
    obs_ufcs.cpa_power = 55_000;
    let out_pps = ctl.engine.step_tick(&obs_ufcs);
    assert_eq!(out_pps.hw.hooks.ladder, LadderMode::LastRow);
    ctl.apply_tick_output(out_pps);
    assert_eq!(
        fs::read_to_string(env_pos.cvchg_param_dir.join("ladder_hook")).unwrap().trim(),
        "1"
    );

    // Unplug -> reconciler resets ladder_hook to 0
    obs_ufcs.now_ms = 4000;
    obs_ufcs.usb_online = Some(false);
    obs_ufcs.batt.as_mut().unwrap().wired_online = 0;
    let out_off = ctl.engine.step_tick(&obs_ufcs);
    assert_eq!(out_off.hw.hooks.ladder, LadderMode::Off);
    assert!(out_off.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("unplugged"))));
    ctl.apply_tick_output(out_off);
    assert_eq!(
        fs::read_to_string(env_pos.cvchg_param_dir.join("ladder_hook")).unwrap().trim(),
        "0"
    );

    let _ = fs::remove_dir_all(base_neg);
    let _ = fs::remove_dir_all(base_pos);
}

#[test]
fn test_tr_throttle_tracker_suppresses_temp_switch_dip_and_rising_ramp() {
    let mk = |now_ms: u64, eligible: bool, v_high: bool, cur_ibus: i64| TrThrottleObs {
        now_ms,
        eligible,
        v_high,
        discharging: false,
        cap: BusMa(9100),
        target: BusMa(9100),
        ceiling: BusMa(9100),
        peak_ibus: BusMa(7900),
        cur_ibus: BusMa(cur_ibus),
    };

    // 1. Reproduce Issue #9 PMS110 11:27:02 (25°C temp-range switch dip -> recovery ramp):
    //    7500 -> 0 -> 1419 -> 3885 -> 3870 -> 4954 -> 6500 -> 7500 must NOT false-trigger TR.
    let mut trk = TrThrottleTracker::default();
    assert!(!trk.step(mk(200_000, true, true, 7500)));
    assert!(!trk.step(mk(201_000, true, true, 0))); // dip arms 15s grace
    assert!(!trk.step(mk(205_000, true, true, 1419))); // still <2000 extends grace to 220_000
    assert!(!trk.step(mk(208_000, true, true, 3885)));
    assert!(!trk.step(mk(209_000, true, true, 3870)));
    assert!(!trk.step(mk(210_000, true, true, 4954)));
    assert_eq!(trk.hits, 0, "post-dip recovery ramp inside 15s grace must not accumulate TR hits");

    // 2. Once 15s grace expires, the upward step 4954 -> 5900 still resets hits (rising);
    //    then 3 settled ticks at the 5900mA throttled plateau trigger TR cleanly.
    assert!(!trk.step(mk(220_000, true, true, 5900)));
    assert_eq!(trk.hits, 0, "rising step 4954 -> 5900 resets throttle hits");
    assert!(!trk.step(mk(221_000, true, true, 5900)));
    assert_eq!(trk.hits, 1);
    assert!(!trk.step(mk(222_000, true, true, 5900)));
    assert_eq!(trk.hits, 2);
    assert!(trk.step(mk(223_000, true, true, 5900)));
    assert_eq!(trk.hits, 3);

    // 3. Outside dip grace, active upward ramp (+150mA/tick) still resets throttle hits.
    trk.reset();
    assert!(!trk.step(mk(300_000, true, true, 7500)));
    assert!(!trk.step(mk(301_000, true, true, 5000)));
    assert_eq!(trk.hits, 1);
    assert!(!trk.step(mk(302_000, true, true, 5000)));
    assert_eq!(trk.hits, 2);
    assert!(!trk.step(mk(303_000, true, true, 5000 + TR_RECOVERY_RISE_MA)));
    assert_eq!(trk.hits, 0, "active upward recovery rise must reset throttle hits");

    // 4. Genuine 3-tick steady adapter throttle without dip triggers immediately (zero added delay).
    trk.reset();
    assert!(!trk.step(mk(400_000, true, true, 7500)));
    assert!(!trk.step(mk(401_000, true, true, 5900)));
    assert!(!trk.step(mk(402_000, true, true, 5900)));
    assert!(trk.step(mk(403_000, true, true, 5900)));

    // 5. Dip observed while eligible=false (just before min_ms) still protects ticks right after min_ms.
    trk.reset();
    assert!(!trk.step(mk(500_000, false, false, 3000))); // !v_high dip
    assert_eq!(trk.dip_until_ms, 500_000 + TR_DIP_RECOVERY_GRACE_MS);
    assert!(!trk.step(mk(505_000, true, true, 4500)));
    assert!(!trk.step(mk(506_000, true, true, 4500)));
    assert!(!trk.step(mk(507_000, true, true, 4500)));
    assert_eq!(trk.hits, 0);
}

#[test]
fn test_batt_cycle_export_and_waiting_hv_phase_label() {
    let (base, env) = make_temp_env("batt_cycle_waiting_hv");

    // 1. battery_log chg_cycle parsing (including 0 cycles vs missing column)
    fs::write(
        &env.head_file,
        ",batt_temp,shell_temp,vbat_mv,ibat_ma,batt_soc,ui_soc,wired_online,charge_type,wired_vbus_mv,chg_cycle,batt_rm,batt_fcc,batt_soh\n",
    )
    .unwrap();
    fs::write(
        &env.content_file,
        ",380,380,4340,300,90,90,0,0,14,685,4390,4830,90\n",
    )
    .unwrap();
    let blog = read_battery_log(&env).expect("battery_log with chg_cycle");
    assert_eq!(blog.chg_cycle, Some(685));
    let (rc1, st1) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc1, 0);
    assert!(st1.contains("BATT_CYCLE=685\n"), "{}", st1);
    let recon1 = run_recon(&env);
    assert!(recon1.contains("blog_cycle=685\n"), "{}", recon1);

    // 2. Fallback to ps_batt_dir/cycle_count when battery_log omits chg_cycle
    fs::write(
        &env.head_file,
        ",batt_temp,shell_temp,vbat_mv,ibat_ma,batt_soc,ui_soc,wired_online,charge_type,wired_vbus_mv,batt_rm,batt_fcc,batt_soh\n",
    )
    .unwrap();
    fs::write(
        &env.content_file,
        ",380,380,4340,300,90,90,0,0,14,4390,4830,90\n",
    )
    .unwrap();
    fs::create_dir_all(&env.ps_batt_dir).unwrap();
    fs::write(env.ps_batt_dir.join("cycle_count"), "412\n").unwrap();
    let blog_no_col = read_battery_log(&env).expect("battery_log without chg_cycle");
    assert_eq!(blog_no_col.chg_cycle, None);
    let (rc2, st2) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc2, 0);
    assert!(st2.contains("BATT_CYCLE=412\n"), "{}", st2);
    let recon2 = run_recon(&env);
    assert!(recon2.contains("ps_battery_cycle_count=412\n"), "{}", recon2);
    assert!(recon2.contains("blog_cycle=NA\n"), "{}", recon2);

    // 3. Issue #10 PLK110 5V UFCS trickle phase classification (waiting_hv vs idle)
    assert_eq!(classify_idle_phase(1, 15, 5189), "waiting_hv");
    assert_eq!(classify_idle_phase(1, 8, 5050), "waiting_hv");
    assert_eq!(classify_idle_phase(1, 14, 5200), "waiting_hv");
    assert_eq!(classify_idle_phase(1, 15, 9200), "idle");
    assert_eq!(classify_idle_phase(1, 8, 8600), "idle");
    assert_eq!(classify_idle_phase(0, 15, 5189), "idle");
    assert_eq!(classify_idle_phase(1, 4, 5189), "idle");

    let _ = fs::remove_dir_all(base);
}

#[test]
fn test_insmod_error_classification_and_ko_sysfs_hardening() {
    use std::os::unix::fs::PermissionsExt;

    let osrel = "6.12.69-android16-6-gdeadbeef-4k";

    // 1. module_layout CRC mismatch (dmesg priority over stderr)
    let (code, reason) = classify_insmod_error(
        "insmod: failed to load cvchg.ko: Invalid argument",
        "[  12.3] cvchg: disagrees about version of symbol module_layout\n",
        osrel,
    );
    assert_eq!(code, "kmi_layout_mismatch");
    assert!(reason.contains("module_layout") && reason.contains(osrel), "{}", reason);

    // 2. Protected symbol & Unknown symbol (including adjacent GKI Protected symbol line)
    let (code, reason) = classify_insmod_error(
        "insmod: failed: Unknown symbol in module",
        "[  14.1] Protected symbol: kmalloc_caches\n[  14.1] cvchg: Unknown symbol kmalloc_caches (err -13)\n[  14.1] cvchg: Unknown symbol foo_missing (err -2)\n",
        osrel,
    );
    assert_eq!(code, "missing_or_protected_symbol");
    assert!(reason.contains("kmalloc_caches"), "{}", reason);
    assert!(reason.contains("foo_missing"), "{}", reason);

    // 3. Protected symbol directly on cvchg line
    let (code, reason) = classify_insmod_error(
        "",
        "[  15.0] cvchg: Protected symbol: register_kretprobe\n",
        osrel,
    );
    assert_eq!(code, "missing_or_protected_symbol");
    assert!(reason.contains("register_kretprobe"), "{}", reason);

    // 4. vermagic mismatch
    let (code, reason) = classify_insmod_error(
        "insmod: Exec format error",
        "[  16.0] cvchg: version magic '6.6.118-android15-8' should be '6.12.69-android16-6'\n",
        osrel,
    );
    assert_eq!(code, "vermagic_mismatch");
    assert!(reason.contains("version magic") && reason.contains(osrel), "{}", reason);

    // 5. non-module_layout symbol CRC mismatch
    let (code, reason) = classify_insmod_error(
        "",
        "[  17.0] cvchg: disagrees about version of symbol register_kprobe\n",
        osrel,
    );
    assert_eq!(code, "symbol_crc_mismatch");
    assert!(reason.contains("register_kprobe"), "{}", reason);

    // 6. Unrelated module dmesg lines & sensitive androidboot lines must be ignored -> stderr fallback
    let (code, reason) = classify_insmod_error(
        "insmod: failed to load cvchg.ko: Exec format error",
        "[   0.0] Kernel command line: androidboot.serialno=SECRET123 cvchg=1\n[  18.0] other_mod: Unknown symbol bar_sym (err -2)\n",
        osrel,
    );
    assert_eq!(code, "invalid_format");
    assert!(!reason.contains("SECRET123") && !reason.contains("bar_sym"), "{}", reason);

    let (code, _) = classify_insmod_error("invalid module format", "", osrel);
    assert_eq!(code, "invalid_format");

    // 7. Permission denied / Required key not available
    let (code, _) = classify_insmod_error("insmod: Permission denied", "", osrel);
    assert_eq!(code, "permission_or_sig");
    let (code, _) = classify_insmod_error("Required key not available", "", osrel);
    assert_eq!(code, "permission_or_sig");

    // 8. File exists
    let (code, _) = classify_insmod_error("insmod: init_module failed: File exists", "", osrel);
    assert_eq!(code, "already_loaded");

    // 9. Unknown & empty stderr
    let (code, reason) = classify_insmod_error("strange error\nline2", "", osrel);
    assert_eq!(code, "unknown");
    assert_eq!(reason, "strange error line2");
    let (code, reason) = classify_insmod_error("", "", osrel);
    assert_eq!(code, "unknown");
    assert!(reason.contains("dmesg"), "{}", reason);

    // 10. harden_ko_sysfs_dir sets 0700 on both /sys/module/cvchg and /sys/module/cvchg/parameters
    let (base, mut env) = make_temp_env("ko_harden_and_err");
    let sys_mod_dir = base.join("sys_module_cvchg");
    let sys_param_dir = sys_mod_dir.join("parameters");
    fs::create_dir_all(&sys_param_dir).unwrap();
    fs::set_permissions(&sys_mod_dir, fs::Permissions::from_mode(0o755)).unwrap();
    fs::set_permissions(&sys_param_dir, fs::Permissions::from_mode(0o755)).unwrap();
    env.cvchg_param_dir = sys_param_dir.clone();

    env.dry_run = true;
    harden_ko_sysfs_dir(&env);
    assert_eq!(fs::metadata(&sys_mod_dir).unwrap().permissions().mode() & 0o777, 0o755);
    assert_eq!(fs::metadata(&sys_param_dir).unwrap().permissions().mode() & 0o777, 0o755);

    env.dry_run = false;
    harden_ko_sysfs_dir(&env);
    assert_eq!(fs::metadata(&sys_mod_dir).unwrap().permissions().mode() & 0o777, 0o700);
    assert_eq!(fs::metadata(&sys_param_dir).unwrap().permissions().mode() & 0o777, 0o700);

    // 11. KO_LAST_ERR persistence, exposure in LIVE_STATUS + recon, and cleanup on success
    record_ko_last_err(&env, "kmi_layout_mismatch", "module_layout CRC mismatch\nsecond");
    let (rc1, st1) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc1, 0);
    assert!(
        st1.contains("KO_LAST_ERR=kmi_layout_mismatch: module_layout CRC mismatch second\n"),
        "{}",
        st1
    );
    let recon1 = run_recon(&env);
    assert!(
        recon1.contains("ko_last_err=kmi_layout_mismatch: module_layout CRC mismatch second\n"),
        "{}",
        recon1
    );

    clear_ko_last_err(&env);
    let (rc2, st2) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc2, 0);
    assert!(st2.contains("KO_LAST_ERR=\n"), "{}", st2);
    let recon2 = run_recon(&env);
    assert!(!recon2.contains("ko_last_err="), "{}", recon2);

    let _ = fs::remove_dir_all(base);
}

#[test]
fn test_dt_status_filter_vbatt_num_fallback_and_auto_dt_calibration() {
    let (base, env) = make_temp_env("dt_status_and_autocal");
    clear_mock_dt_and_caches(&env);

    // 1. dt_node_enabled honors DT NUL-terminated status values
    let d_absent = base.join("st_absent");
    let d_okay = base.join("st_okay");
    let d_ok = base.join("st_ok");
    let d_empty = base.join("st_empty");
    let d_dis = base.join("st_disabled");
    let d_fail = base.join("st_fail");
    for d in [&d_absent, &d_okay, &d_ok, &d_empty, &d_dis, &d_fail] {
        fs::create_dir_all(d).unwrap();
    }
    fs::write(d_okay.join("status"), b"okay\0").unwrap();
    fs::write(d_ok.join("status"), b"ok\0").unwrap();
    fs::write(d_empty.join("status"), b"\0").unwrap();
    fs::write(d_dis.join("status"), b"disabled\0").unwrap();
    fs::write(d_fail.join("status"), b"fail\0").unwrap();
    assert!(dt_node_enabled(&d_absent));
    assert!(dt_node_enabled(&d_okay));
    assert!(dt_node_enabled(&d_ok));
    assert!(dt_node_enabled(&d_empty));
    assert!(!dt_node_enabled(&d_dis));
    assert!(!dt_node_enabled(&d_fail));

    // 2. Disabled overlay nodes are skipped (both fast-path with disabled ancestor & recursive walk)
    //    while enabled nodes and qcom,vbatt_num fallback succeed.
    let dis_glink = env.dt_root.join("soc/qcom,pmic_glink/qcom,battery_charger");
    fs::create_dir_all(&dis_glink).unwrap();
    fs::write(env.dt_root.join("soc/qcom,pmic_glink/status"), b"disabled\0").unwrap();
    fs::write(dis_glink.join("oplus,batt_num"), 2u32.to_be_bytes()).unwrap();

    let dis_vooc = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&dis_vooc).unwrap();
    fs::write(dis_vooc.join("status"), b"disabled\0").unwrap();
    fs::write(dis_vooc.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();

    let dis_ufcs = env.dt_root.join("soc/oplus,ufcs_charge");
    fs::create_dir_all(&dis_ufcs).unwrap();
    fs::write(dis_ufcs.join("status"), b"disabled\0").unwrap();
    fs::write(dis_ufcs.join("oplus,support_pr"), b"").unwrap();
    fs::write(
        dis_ufcs.join("oplus,ufcs_full_normal_sw_vbat"),
        4420u32.to_be_bytes(),
    )
    .unwrap();
    fs::write(dis_ufcs.join("oplus,curr_max_ma"), 3000u32.to_be_bytes()).unwrap();

    // All disabled -> probes must ignore them
    assert_eq!(probe_cell_series_from_dt(&env), None);
    assert_eq!(probe_voocphy_support_from_dt(&env), None);
    assert!(!probe_ufcs_pr_from_dt(&env));
    assert_eq!(probe_dt_chg_cal(&env), DtChgCal::default());

    // Add enabled fallback qcom,vbatt_num=1 and enabled charging nodes
    let en_batt = env.dt_root.join("soc/alt_chg_enabled");
    fs::create_dir_all(&en_batt).unwrap();
    fs::write(en_batt.join("status"), b"okay\0").unwrap();
    fs::write(en_batt.join("qcom,vbatt_num"), 1u32.to_be_bytes()).unwrap();

    let en_ufcs = env.dt_root.join("soc/oplus_chg/oplus,ufcs_charge");
    fs::create_dir_all(&en_ufcs).unwrap();
    fs::write(en_ufcs.join("status"), b"okay\0").unwrap();
    fs::write(en_ufcs.join("oplus,support_pr"), b"").unwrap();
    fs::write(
        en_ufcs.join("oplus,ufcs_full_normal_sw_vbat"),
        4570u32.to_be_bytes(),
    )
    .unwrap();
    fs::write(en_ufcs.join("oplus,curr_max_ma"), 10950u32.to_be_bytes()).unwrap();
    write_fdt_u32_arr(
        &en_ufcs.join("ufcs_charge_third_strategy/oplus,temp_range"),
        &[0, 50, 120, 160, 210, 350, 440, 500],
    );

    // PPS node with curr_max_ma=5000 must NOT shadow UFCS curr_max_ma=10950, and provides pps_curr_max_ma & nh curve
    let en_pps = env.dt_root.join("soc/oplus,pps_charge");
    fs::create_dir_all(&en_pps).unwrap();
    fs::write(en_pps.join("status"), b"okay\0").unwrap();
    fs::write(en_pps.join("oplus,curr_max_ma"), 5000u32.to_be_bytes()).unwrap();
    fs::write(
        en_pps.join("oplus,pps_full_normal_sw_vbat_third"),
        4550u32.to_be_bytes(),
    )
    .unwrap();
    write_fdt_u32_arr(
        &en_pps.join("pps_charge_third_strategy/strategy_soc_range_min/strategy_temp_normal_high"),
        &[11000, 4520, 5000, 0, 0, 11000, 4540, 1000, 1, 0],
    );

    let en_vooc = env.dt_root.join("soc/oplus_chg/oplus,vooc_power_max_w");
    write_fdt_u32_arr(&en_vooc, &[120]);

    let (series, series_path) = probe_cell_series_from_dt(&env).expect("qcom,vbatt_num fallback");
    assert_eq!(series, 1);
    assert!(series_path.ends_with("qcom,vbatt_num"));
    assert!(probe_ufcs_pr_from_dt(&env));
    assert_eq!(
        probe_dt_chg_cal(&env),
        DtChgCal {
            ufcs_sw_vbat: Some(4570),
            pps_sw_vbat: Some(4550),
            pps_third_nh_vbat: Some(4540),
            ufcs_curr_max_ma: Some(10950),
            pps_curr_max_ma: Some(5000),
            pps_cp_max_ma: None,
            vooc_max_w: Some(120),
            over_high_temp: Some(500),
        }
    );

    // 3. Zero-profile SKU with NO battery_log FV & NO ps_batt voltage_max_design auto-calibrates purely from DT
    fs::write(env.device_model_cache_file(), "FUTURE_UNLISTED_1S\n").unwrap();
    let _ = fs::remove_file(env.ps_batt_dir.join("voltage_max_design"));
    let _ = fs::remove_file(env.ps_batt_dir.join("constant_charge_voltage_max"));
    let _ = fs::remove_file(&env.content_file);
    let _ = fs::remove_file(env.batt_num_cache_file());
    let _ = fs::remove_file(env.dt_chg_fv_cache_file());

    let pol = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol.profile_label, "auto (dt)");
    assert_eq!(pol.cell_series, CellSeries::S1);
    assert_eq!(pol.cell_series_source, "dt");
    assert_eq!(pol.factory_fv, None);
    assert_eq!(pol.fv_default, CellMv(4560));
    assert_eq!(pol.setpoint, CellMv(4560));
    assert_eq!(pol.pps_setpoint, CellMv(4550));
    assert_eq!(pol.pps_no_ladder_clamp, CellMv(4530)); // min(nh=4540, psw-20=4530)
    assert_eq!(pol.ufcs_cap_max, BusMa(10950));
    assert_eq!(pol.pps_cap_max, BusMa(5000));
    assert_eq!(pol.vooc_max_w, 120);
    assert_eq!(pol.over_high_temp, Temp01C(500));
    assert_eq!(pol.warm_target_temp, Temp01C(495));
    assert!(pol.is_valid_voltage_hierarchy());
    assert!(Config::default_for(&pol).validate_for(&pol).is_ok());

    // Cache file written and round-trips identically even after DT dir cleared; recon exposes all DT fields
    assert!(env.dt_chg_fv_cache_file().is_file());
    let recon = run_recon(&env);
    assert!(recon.contains("dt_ufcs_sw_vbat=4570\n"), "{}", recon);
    assert!(recon.contains("dt_pps_sw_vbat=4550\n"), "{}", recon);
    assert!(recon.contains("dt_pps_third_nh_vbat=4540\n"), "{}", recon);
    assert!(recon.contains("dt_ufcs_curr_max_ma=10950\n"), "{}", recon);
    assert!(recon.contains("dt_pps_curr_max_ma=5000\n"), "{}", recon);
    assert!(recon.contains("dt_vooc_max_w=120\n"), "{}", recon);
    assert!(recon.contains("dt_over_high_temp=500\n"), "{}", recon);

    // 4. Extreme DT bounds clamp safely while preserving voltage hierarchy & config validation
    let _ = fs::remove_file(env.dt_chg_fv_cache_file());
    fs::write(
        en_ufcs.join("oplus,ufcs_full_normal_sw_vbat"),
        4220u32.to_be_bytes(),
    )
    .unwrap();
    fs::write(en_ufcs.join("oplus,curr_max_ma"), 15000u32.to_be_bytes()).unwrap();
    fs::write(en_pps.join("oplus,curr_max_ma"), 10000u32.to_be_bytes()).unwrap();
    fs::write(
        en_pps.join("oplus,pps_full_normal_sw_vbat_third"),
        4650u32.to_be_bytes(),
    )
    .unwrap();
    let pol_edge = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_edge.profile_label, "auto (dt)");
    assert_eq!(pol_edge.fv_default, CellMv(4350));
    assert_eq!(pol_edge.pps_setpoint, CellMv(4340));
    assert_eq!(pol_edge.pps_no_ladder_clamp, CellMv(4340));
    assert_eq!(pol_edge.ufcs_cap_max, BusMa(13700));
    assert_eq!(pol_edge.pps_cap_max, BusMa(6000));
    assert!(pol_edge.is_valid_voltage_hierarchy());
    assert!(Config::default_for(&pol_edge).validate_for(&pol_edge).is_ok());

    let _ = fs::remove_dir_all(base);
}

#[test]
fn test_ko_abi9_canary_recon_and_stat_compat() {
    let (base, env) = make_temp_env("ko_abi9_canary");
    assert_eq!(EXPECTED_KO_ABI, 10);

    // 1. 9-col puc_stat (with orig_last_vbat) remains 100% compatible with existing 8-col consumers
    fs::write(
        env.cvchg_param_dir.join("puc_stat"),
        "12 3 1 0 1 888 0 0 4480\n",
    )
    .unwrap();
    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st.contains("PUC_STAT=12 3 1 0 1 888 0 0 4480\n"), "{}", st);
    assert!(st.contains("PUC_PATCHED=3\n"), "{}", st);
    assert!(st.contains("PUC_SKIPPED=0\n"), "{}", st);

    // 2. 18-col svooc_stat & 15-col warm_stat unchanged; svooc_canary exported in recon when present
    let sv = crate::control::parse_svooc_stat("1 1 1 500 73 0 480 0 1 1 440 495 500 1 1 1 50 1")
        .expect("18-col svooc_stat");
    assert!(sv.curr_ok && sv.full_ok && sv.warm_ok && sv.pcc_bypass && sv.vphy_warm_act);
    assert!(sv.txbuff_ok && sv.init_orig == 50 && sv.init_sent);

    let ws = parse_warm_stat("1 1 1 440 1 0 0 0 20 2 1 495 510 0 0").expect("15-col warm_stat");
    assert_eq!(ws.skipped, 1);
    assert_eq!(ws.captured_target_temp(Some(15)), Some(Temp01C(495)));
    assert_eq!(ws.captured_over_high_temp(Some(15)), Some(Temp01C(510)));

    let recon_no_canary = run_recon(&env);
    assert!(!recon_no_canary.contains("svooc_canary="));
    fs::write(env.cvchg_param_dir.join("svooc_canary"), "1\n").unwrap();
    let recon_canary = run_recon(&env);
    assert!(recon_canary.contains("svooc_canary=1\n"), "{}", recon_canary);

    let _ = fs::remove_dir_all(base);
}

#[test]
fn test_audit_fixes_stale_ko_ladder_fallback_dt_neg_cache_svooc_canary_and_fs_piecewise() {
    use crate::control::thresholds::SvoocStat;
    use crate::control::{StartupObs, TickObs};
    use crate::service::sync_svooc_init_cap_for;
    use crate::sys::read_trimmed;

    // 1. Piecewise FAILSAFE parity: fv <= 4540 => sp + 20; fv >= 4550 => sp + 15
    let (base, env) = make_temp_env("audit_fixes_all5");
    for &(fv_sw, want_fv, want_fs) in &[
        (4470u32, 4470i64, 4490i64),
        (4485, 4485, 4505),
        (4500, 4500, 4520),
        (4520, 4520, 4540),
        (4540, 4540, 4560),
        (4550, 4550, 4565),
        (4560, 4560, 4575),
        (4600, 4560, 4575),
    ] {
        configure_mock_hw(
            &env,
            MockHwSpec {
                ufcs_sw_vbat: fv_sw,
                ..OP13_HW
            },
        );
        let pol = DevicePolicy::resolve(&env, 0);
        assert_eq!(pol.fv_default, CellMv(want_fv), "fv_sw={}", fv_sw);
        assert_eq!(pol.failsafe, CellMv(want_fs), "fv_sw={}", fv_sw);
        assert!(pol.is_valid_voltage_hierarchy());
    }

    // 2. cached_dt_chg_cal writes negative cache when dt_root exists but contains no charging props
    clear_mock_dt_and_caches(&env);
    assert!(!env.dt_chg_fv_cache_file().exists());
    let _ = DevicePolicy::resolve(&env, 0);
    assert!(
        env.dt_chg_fv_cache_file().is_file(),
        "empty existing dt_root must write negative cache to avoid repeated walks"
    );
    let neg_txt = fs::read_to_string(env.dt_chg_fv_cache_file()).unwrap();
    assert!(neg_txt.contains("ufcs_sw=0") && neg_txt.contains("over_hi=0"), "{}", neg_txt);
    // Subsequent resolve hits negative cache instead of re-walking DT
    write_fdt_u32_arr(
        &env.dt_root
            .join("soc/oplus,ufcs_charge/oplus,ufcs_full_normal_sw_vbat"),
        &[4560],
    );
    let pol_cached_neg = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_cached_neg.fv_default, CellMv(4560)); // from battery_log fallback, NOT DT
    let recon_dt = run_recon(&env); // run_recon probes fresh DT directly
    assert!(recon_dt.contains("dt_ufcs_sw_vbat=4560\n"), "{}", recon_dt);

    // 3. Stale v2.4.2 ko (ko_abi=7): UFCS PR AllRows(2) immediately latches fallback LastRow(1)
    configure_mock_hw(&env, OP13_HW);
    fs::write(
        env.dt_root.join("soc/oplus,ufcs_charge/oplus,support_pr"),
        b"",
    )
    .unwrap();
    let _ = fs::remove_file(env.ufcs_pr_cache_file());
    fs::write(env.cvchg_param_dir.join("ko_abi"), "7\n").unwrap();
    fs::write(env.cvchg_param_dir.join("ladder_hook"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("ladder_vbat"), "4570\n").unwrap();
    fs::write(
        env.cvchg_param_dir.join("puc_stat"),
        "10 2 1 0 1 888 0 0\n",
    )
    .unwrap();
    let mut ctl_stale = Controller::new(env.clone());
    ctl_stale.disarm_cleanup_for_test();
    let (hw0, _) = ctl_stale.engine.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(300),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    ctl_stale.apply_tick_output(crate::control::TickOutput {
        hw: hw0,
        events: Vec::new(),
        sleep_ms: 0,
        exit_code: None,
    });
    let out_pr = ctl_stale.engine.step_tick(&TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 45,
            vbat_mv: 4200,
            ibat_ma: 5000,
            batt_temp: 300,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert_eq!(out_pr.hw.hooks.ladder, LadderMode::AllRows);
    ctl_stale.apply_tick_output(out_pr);
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("ladder_hook")).as_deref(),
        Some("1"),
        "stale KO_ABI=7 must fall back to ladder_hook=1 instead of writing 2"
    );

    // 4. svooc_canary=1 short-circuits sync_svooc_init_cap_for & HwReconciler SVOOC writes cleanly
    configure_mock_hw(&env, PKG110_HW);
    write_fdt_u32_arr(
        &env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"),
        &[3],
    );
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    fs::write(env.cvchg_param_dir.join("svooc_canary"), "1\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_init_cap_ma"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_ibus_ma"), "0\n").unwrap();
    let (cfg_sv, pol_sv) = load_config_and_policy(&env);
    assert!(sync_svooc_init_cap_for(&env, &cfg_sv, &pol_sv));
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("svooc_init_cap_ma")).as_deref(),
        Some("0"),
        "svooc_canary=1 must prevent sync_svooc_init_cap_for from writing non-zero cap"
    );
    let mut ctl_sv = Controller::new(env.clone());
    ctl_sv.disarm_cleanup_for_test();
    let sv_ok = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 12,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        txbuff_ok: true,
        ..Default::default()
    });
    let out_sv = ctl_sv.engine.step_tick(&TickObs {
        now_ms: 1000,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 45,
            vbat_mv: 4200,
            ibat_ma: 8000,
            batt_temp: 330,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    ctl_sv.apply_tick_output(out_sv);
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("svooc_init_cap_ma")).as_deref(),
        Some("0")
    );
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("svooc_ibus_ma")).as_deref(),
        Some("0")
    );

    let _ = fs::remove_dir_all(base);
}

#[test]
fn test_active_csv_exported_in_live_status() {
    let (base, env) = make_temp_env("active_csv_status");
    // No running controller -> ACTIVE_CSV must be empty
    let (rc0, st0) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc0, 0);
    assert!(st0.contains("ACTIVE_CSV=\n"), "{}", st0);

    // Invalid filename in state.txt must be ignored (path traversal guard)
    fs::write(
        env.state_file(),
        "PHASE=engaged\nCSV_FILE=../evil.csv\n",
    )
    .unwrap();
    let (rc1, st1) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc1, 0);
    assert!(st1.contains("ACTIVE_CSV=\n"), "{}", st1);

    let _ = fs::remove_dir_all(base);
}

#[test]
fn test_night_thermal_window_config_and_engine_smooth_switch() {
    use crate::config::{is_night_window, is_valid_hhmm};
    use crate::control::{ControlEngine, StartupObs, TickObs};

    // 1. Pure HHMM validation and cross-midnight / daytime window semantics
    assert!(is_valid_hhmm(0));
    assert!(is_valid_hhmm(700));
    assert!(is_valid_hhmm(2359));
    assert!(!is_valid_hhmm(-1));
    assert!(!is_valid_hhmm(2360));
    assert!(!is_valid_hhmm(2400));

    // Cross-midnight: 23:00 -> 07:00
    assert!(is_night_window(Some(2300), 2300, 700));
    assert!(is_night_window(Some(2359), 2300, 700));
    assert!(is_night_window(Some(0), 2300, 700));
    assert!(is_night_window(Some(659), 2300, 700));
    assert!(!is_night_window(Some(700), 2300, 700));
    assert!(!is_night_window(Some(2259), 2300, 700));
    assert!(!is_night_window(Some(1200), 2300, 700));
    // Same-day: 01:00 -> 05:30
    assert!(is_night_window(Some(100), 100, 530));
    assert!(is_night_window(Some(529), 100, 530));
    assert!(!is_night_window(Some(530), 100, 530));
    assert!(!is_night_window(Some(59), 100, 530));
    // Fail-safe on unlocked timezone or equal/invalid bounds
    assert!(!is_night_window(None, 2300, 700));
    assert!(!is_night_window(Some(2330), 2300, 2300));
    assert!(!is_night_window(Some(2330), 2500, 700));

    // 2. Config round-trip, validation & sanitize
    let pol = DevicePolicy::op13_baseline();
    let mut cfg = Config::default_for(&pol);
    assert_eq!(cfg.night_thermal_enable, 0);
    assert_eq!(cfg.effective_thermal_target(true), 450);
    cfg.set_var("NIGHT_THERMAL_ENABLE", "1").unwrap();
    cfg.set_var("NIGHT_THERMAL_START", "2230").unwrap();
    cfg.set_var("NIGHT_THERMAL_END", "630").unwrap();
    cfg.set_var("NIGHT_THERMAL_TARGET", "380").unwrap();
    assert!(cfg.validate_for(&pol).is_ok());
    assert_eq!(cfg.effective_thermal_target(false), 450);
    assert_eq!(cfg.effective_thermal_target(true), 380);

    let mut bad_win = cfg.clone();
    bad_win.night_thermal_end = 2230;
    assert_eq!(
        bad_win.validate_for(&pol).unwrap_err().detail,
        "NIGHT_THERMAL_WINDOW"
    );
    // Equal start/end window is rejected when enabled or when explicitly updated via cmd_set_conf,
    // while sanitize_for resets both window bounds to 2300/700 to avoid self-deadlock when disabled.
    let mut bad_win_off = bad_win.clone();
    bad_win_off.night_thermal_enable = 0;
    assert!(bad_win_off.validate_for(&pol).is_ok());
    bad_win.sanitize_for(&pol);
    assert_eq!(bad_win.night_thermal_enable, 0);
    assert_eq!(bad_win.night_thermal_start, 2300);
    assert_eq!(bad_win.night_thermal_end, 700);

    let (wbase, wenv) = make_temp_env("night_win_deadlock");
    fs::write(
        &wenv.conf_path,
        "THERMAL_TARGET=450\nNIGHT_THERMAL_ENABLE=0\nNIGHT_THERMAL_START=2200\nNIGHT_THERMAL_END=2200\n",
    )
    .unwrap();
    // Unrelated edits must NOT be deadlocked by pre-existing equal disabled window.
    let (rc_ok, out_ok) = dispatch_webui(&wenv, &["set_conf".into(), "THERMAL_TARGET=440".into()]);
    assert_eq!(rc_ok, 0, "{}", out_ok);
    // Explicitly submitting equal start/end must still be rejected even when switch is off.
    let (rc_bad, out_bad) = dispatch_webui(
        &wenv,
        &[
            "set_conf".into(),
            "NIGHT_THERMAL_START=2100".into(),
            "NIGHT_THERMAL_END=2100".into(),
        ],
    );
    assert_ne!(rc_bad, 0);
    assert!(out_bad.contains("NIGHT_THERMAL_WINDOW"), "{}", out_bad);
    let _ = fs::remove_dir_all(wbase);

    let mut bad_min = cfg.clone();
    bad_min.night_thermal_start = 1299;
    assert_eq!(
        bad_min.validate_for(&pol).unwrap_err().detail,
        "NIGHT_THERMAL_START"
    );

    let mut bad_tgt = cfg.clone();
    bad_tgt.night_thermal_target = 510;
    assert_eq!(
        bad_tgt.validate_for(&pol).unwrap_err().detail,
        "NIGHT_THERMAL_TARGET"
    );

    // 3. ControlEngine switches thermal target smoothly day -> night -> day without dropping ActiveSession
    let (tbase, tenv) = make_temp_env("night_thermal_eng");
    let caps = PlatformCaps::probe(&tenv);
    let (mut eng, _) = ControlEngine::new(cfg, pol, caps, true);
    let _ = eng.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(360),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let mk_batt = |temp: i64| BatteryLog {
        charge_type: 15,
        wired_online: 1,
        wired_vbus_mv: 9200,
        ui_soc: 45,
        vbat_mv: 4200,
        ibat_ma: 8000,
        batt_temp: temp,
        ..Default::default()
    };
    let o_day = eng.step_tick(&TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(390)),
        night_active: false,
        ..TickObs::default()
    });
    assert!(eng.active().is_some());
    assert!(!eng.session.night_active);
    let _ = o_day;

    let o_night = eng.step_tick(&TickObs {
        now_ms: 3000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(405)),
        night_active: true,
        ..TickObs::default()
    });
    assert!(eng.active().is_some(), "night switch must keep ActiveSession alive");
    assert!(eng.session.night_active);
    assert!(
        o_night
            .events
            .iter()
            .any(|e| matches!(e, crate::control::TickEvent::Log(s) if s.contains("NIGHT_THERMAL active=1 eff_tgt=380"))),
        "{:?}",
        o_night.events
    );
    assert!(eng.active().unwrap().target.0 < 9100 || eng.session.thermal.ceil < 9100);

    let o_day2 = eng.step_tick(&TickObs {
        now_ms: 4000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(405)),
        night_active: false,
        ..TickObs::default()
    });
    assert!(eng.active().is_some());
    assert!(!eng.session.night_active);
    assert!(
        o_day2
            .events
            .iter()
            .any(|e| matches!(e, crate::control::TickEvent::Log(s) if s.contains("NIGHT_THERMAL active=0 eff_tgt=450"))),
        "{:?}",
        o_day2.events
    );
    let _ = fs::remove_dir_all(tbase);
}

#[test]
fn test_thermal_drop_anchors_live_current_and_night_to_day_recovers_cv() {
    use crate::control::{ControlEngine, StartupObs, TickEvent, TickObs, VoteSource};
    use crate::units::BusMa;

    let (tbase, tenv) = make_temp_env("thermal_anchor_recover");
    let caps = PlatformCaps::probe(&tenv);
    let pol = DevicePolicy::op13_baseline();
    let mut cfg = Config::default_for(&pol);
    cfg.thermal_target = 495;
    cfg.engage_max_temp = 495;
    cfg.engage_resume_temp = 475;
    cfg.night_thermal_enable = 1;
    cfg.night_thermal_target = 350;
    cfg.soc_cv_only = 85;
    cfg.vbat_cv_only = 4560;

    let (mut eng, _) = ControlEngine::new(cfg, pol, caps, true);
    let _ = eng.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(365),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });

    let mk_batt = |soc: i64, vbat: i64, ibat_ma: i64, temp: i64| BatteryLog {
        charge_type: 15,
        ui_soc: soc,
        batt_soc: soc,
        vbat_mv: vbat,
        ibat_ma,
        ibat_raw: -ibat_ma,
        batt_temp: temp,
        shell_temp: temp,
        wired_online: 1,
        wired_vbus_mv: 9000,
        discharging: false,
        led_on: false,
        ..Default::default()
    };

    // 1. Engage in daytime (`49.5°C`), then hit CV_ONLY at `vbat=4560` with `ibat≈2800mA`
    let _ = eng.step_tick(&TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(84, 4560, 2800, 373)),
        night_active: false,
        ..TickObs::default()
    });
    assert!(eng.active().unwrap().cv_stage.is_cv_only());
    assert_eq!(eng.session.thermal.ith_cur, 9100);

    // 2. Enter night thermal (`35.0°C`) while `temp=37.3°C >= 35.0°C` -> must anchor immediately
    //    to live charging current (`<= 2800mA`), NOT slew down from `9100mA`!
    let o_drop = eng.step_tick(&TickObs {
        now_ms: 3000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(86, 4555, 2700, 373)),
        night_active: true,
        ..TickObs::default()
    });
    assert!(
        o_drop
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Log(s) if s.contains("THERMAL_ANCHOR 9100->"))),
        "{:?}",
        o_drop.events
    );
    assert!(
        eng.session.thermal.ith_cur <= 2700,
        "ith_cur={} should anchor immediately to <=2700mA",
        eng.session.thermal.ith_cur
    );

    // 3. Simulate thermal smoothly pulling charging down to floor (`910mA`) and vbat settling to 4380mV
    let mut now = 4000u64;
    for i in 0..20i64 {
        let v = (4555 - i * 9).max(4380);
        let ib = (2700 - i * 95).max(910);
        let _ = eng.step_tick(&TickObs {
            now_ms: now,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            cvchg_loaded: true,
            batt: Some(mk_batt(87, v, ib, 372)),
            night_active: true,
            ..TickObs::default()
        });
        now += 1000;
    }
    eng.session.thermal.ith_cur = 910;
    eng.active_mut().unwrap().target = BusMa(910);
    eng.active_mut().unwrap().last_win_voter = Some(VoteSource::Thermal);

    // 4. Negative safety check: if overvolt ratchet is locked, night->day MUST NOT unlock CvOnly
    eng.active_mut().unwrap().pid.ratchet.locked = true;
    let o_locked = eng.step_tick(&TickObs {
        now_ms: now,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(87, 4380, 910, 372)),
        night_active: false,
        ..TickObs::default()
    });
    assert!(
        eng.active().unwrap().cv_stage.is_cv_only(),
        "ratchet.locked must block THERMAL_RECOVER"
    );
    assert!(
        !o_locked
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Log(s) if s.contains("THERMAL_RECOVER")))
    );

    // 5. Unlocked night -> day transition (`35.0°C -> 49.5°C`) recovers gently above 910mA!
    // First inject a single `discharging=true` tick right on the night->day edge to verify
    // `ThermalState::step` does NOT swallow `last_target` on a discharging tick.
    eng.active_mut().unwrap().pid.ratchet.locked = false;
    eng.session.thermal.last_target = Some(350);
    now += 1000;
    let mut dis_batt = mk_batt(87, 4380, 0, 372);
    dis_batt.discharging = true;
    let o_dis_edge = eng.step_tick(&TickObs {
        now_ms: now,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(dis_batt),
        night_active: false,
        ..TickObs::default()
    });
    assert!(
        eng.active().unwrap().cv_stage.is_cv_only(),
        "discharging edge tick should defer recovery rather than swallow it: {:?}",
        o_dis_edge.events
    );
    assert_eq!(
        eng.session.thermal.last_target,
        Some(350),
        "discharging tick must preserve prev thermal target for next charging tick"
    );
    now += 1000;
    let o_rec = eng.step_tick(&TickObs {
        now_ms: now,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(87, 4380, 910, 372)),
        night_active: false,
        ..TickObs::default()
    });
    assert!(
        o_rec
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Log(s) if s.contains("THERMAL_RECOVER tgt=350->495"))),
        "{:?}",
        o_rec.events
    );
    assert!(eng.active().unwrap().cv_stage.is_high_soc_ramp());
    for _ in 0..15 {
        now += 1000;
        let _ = eng.step_tick(&TickObs {
            now_ms: now,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            cvchg_loaded: true,
            batt: Some(mk_batt(87, 4390, 950, 372)),
            night_active: false,
            ..TickObs::default()
        });
    }
    assert!(
        eng.session.thermal.ith_cur > 910 && eng.active().unwrap().target.0 > 910,
        "expected recovery >910mA, got ith={} target={}",
        eng.session.thermal.ith_cur,
        eng.active().unwrap().target.0
    );

    // 6. P0-1 regression: steady CV at temp == eff_tgt with screen-off background load dip must NOT
    //    ratchet ith_cur down or emit THERMAL_ANCHOR.
    let (tbase2, tenv2) = make_temp_env("cv_steady_no_ratchet");
    let caps2 = PlatformCaps::probe(&tenv2);
    let pol2 = DevicePolicy::op13_baseline();
    let mut cfg2 = Config::default_for(&pol2);
    cfg2.thermal_target = 400;
    cfg2.night_thermal_enable = 0;
    cfg2.soc_cv_only = 85;
    cfg2.vbat_cv_only = 4560;
    let (mut eng2, _) = ControlEngine::new(cfg2, pol2, caps2, true);
    let _ = eng2.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(400),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let _ = eng2.step_tick(&TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(88, 4560, 2600, 400)),
        night_active: false,
        ..TickObs::default()
    });
    eng2.session.thermal.ith_cur = 2600;
    eng2.active_mut().unwrap().target = BusMa(2600);
    let o_dip = eng2.step_tick(&TickObs {
        now_ms: 3000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        // Screen-off background load pulls net ibat down to 1300mA while temp == target (40.0°C)
        batt: Some(mk_batt(88, 4520, 1300, 400)),
        night_active: false,
        ..TickObs::default()
    });
    assert_eq!(
        eng2.session.thermal.ith_cur, 2600,
        "steady CV screen-off dip must not ratchet ith_cur down"
    );
    assert!(
        !o_dip
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Log(s) if s.contains("THERMAL_ANCHOR"))),
        "{:?}",
        o_dip.events
    );

    // 7. P1-4 regression: multi-tick recovery survives transient vbat >= stop on transition tick,
    //    and rising slope60 > 0 far below target (`err <= -20 && pred <= target - 10`) still climbs.
    let (tbase3, tenv3) = make_temp_env("thermal_multitick_recover");
    let caps3 = PlatformCaps::probe(&tenv3);
    let pol3 = DevicePolicy::op13_baseline();
    let mut cfg3 = Config::default_for(&pol3);
    cfg3.thermal_target = 450;
    cfg3.night_thermal_enable = 1;
    cfg3.night_thermal_target = 350;
    let (mut eng3, _) = ControlEngine::new(cfg3, pol3, caps3, true);
    let _ = eng3.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(360),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let _ = eng3.step_tick(&TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(88, 4560, 910, 360)),
        night_active: true,
        ..TickObs::default()
    });
    eng3.session.thermal.ith_cur = 910;
    eng3.active_mut().unwrap().target = BusMa(910);
    eng3.active_mut().unwrap().last_win_voter = Some(VoteSource::Thermal);
    // Transition tick has vbat == stop (4530mV): arms pending_thermal_recover, stays CvOnly.
    let _ = eng3.step_tick(&TickObs {
        now_ms: 3000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(88, 4530, 910, 360)),
        night_active: false,
        ..TickObs::default()
    });
    assert!(eng3.active().unwrap().cv_stage.is_cv_only());
    // Next tick vbat settles below stop (4420mV): deferred THERMAL_RECOVER fires cleanly.
    let o_rec = eng3.step_tick(&TickObs {
        now_ms: 4000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(88, 4420, 910, 360)),
        night_active: false,
        ..TickObs::default()
    });
    assert!(eng3.active().unwrap().cv_stage.is_high_soc_ramp());
    assert!(o_rec
        .events
        .iter()
        .any(|e| matches!(e, TickEvent::Log(s) if s.contains("THERMAL_RECOVER"))));
    // Feed gently rising temp (36.0 -> 36.4°C over 20s, slope60 > 0) while still >= 8°C below 45.0°C.
    let ith_before = eng3.session.thermal.ith_cur;
    for i in 1..=20u64 {
        let _ = eng3.step_tick(&TickObs {
            now_ms: 4000 + i * 1000,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            cvchg_loaded: true,
            batt: Some(mk_batt(88, 4430, 910, 360 + (i / 5) as i64)),
            night_active: false,
            ..TickObs::default()
        });
    }
    assert!(
        eng3.session.thermal.ith_cur > ith_before + 100,
        "expected recovery even with gentle slope60 > 0 well below target: {} -> {}",
        ith_before,
        eng3.session.thermal.ith_cur
    );

    let _ = fs::remove_dir_all(tbase);
    let _ = fs::remove_dir_all(tbase2);
    let _ = fs::remove_dir_all(tbase3);
}

#[test]
fn test_adv_info_real_4proto_parse_session_isolation_and_webui() {
    use crate::adv_info::{
        parse_dmesg_adv_info, AdvCaptureAction, AdvCaptureTracker, AdvSessionInfo,
    };

    // Real sanitized 4-protocol capture excerpts (100W UFCS -> 33W UFCS -> 55W PPS -> 100W SVOOC)
    let log_4proto = concat!(
        "[   0.0] Kernel command line: androidboot.serialno=SECRET123 OPLUS_CHG=1\n",
        "[10275.045575] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798200964344 ts:1798200964794 stat[battery_type:silicon_p_770 power_mode:wired adapter_t:dcp last_adapter_t:unknow adapter_id:0x0 power:10000 emark_power:0 match_power:0 dock_type: ufcs_emark:oplus=0,id=0x0,adapter_power=0,emark_power=0 pps_adapter_info:]\n",
        "[10275.123902] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_set_adapter_id][665]): set adapter_id=17986\n",
        "[10275.336210] [ERROR]: OPLUS_CHG[UFCS]([oplus_chg_ufcs_get_emark_info][1293]): emark_info=0x2aa07d004b0\n",
        "[10275.336215] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_deal_emark_info][2456]): emark: cable_type=oplus, hw_ver=170, curr_max=12000 mA, vol_max=20000mV,\n",
        "[10275.433895] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_switch_get_pdo_and_powerbank_info][2929]): pdo[0]: voltage[3600-5000mV, step:20mV], current[500-6000mA, step:50mA]\n",
        "[10275.433898] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_switch_get_pdo_and_powerbank_info][2929]): pdo[1]: voltage[5000-11000mV, step:20mV], current[500-9100mA, step:50mA]\n",
        "[10275.434171] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798200964344 ts:1798200965183 stat[battery_type:silicon_p_770 power_mode:wired adapter_t:ufcs_oplus last_adapter_t:unknow adapter_id:0x4642 power:100000 emark_power:132000 match_power:1 dock_type: ufcs_emark:oplus=1,id=0x4642,adapter_power=100000,emark_power=132000 pps_adapter_info:]\n",
        "[10277.041807] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 176, vchg = 8530, vbatt = 4155, batt_num = 2, iin = 1250\n",
        "[10277.630979] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 25, vchg = 8330, vbatt = 4154, batt_num = 2, iin = 850\n",
        "[10278.730311] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 100, vchg = 8620, vbatt = 4216, batt_num = 2, iin = 1880\n",
        "[10280.354009] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 109, vchg = 8690, vbatt = 4240, batt_num = 2, iin = 1920\n",
        "[10281.445363] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 95, vchg = 8690, vbatt = 4254, batt_num = 2, iin = 1910\n",
        // 33W third-party UFCS
        "[10295.125368] [INFO]: OPLUS_CHG[ADSP]([handle_notification][3752]): PD_SOURCECAP_DONE\n",
        "[10295.125739] [INFO]: OPLUS_CHG[ADSP]([oplus_get_max_current_from_fixed_pdo][1522]): SourceCap[0]: 0801912C, FixedSupply PDO V=5000 mV, I=3000 mA,UsbCommCapable=0, USBSuspendSupported:0\n",
        "[10295.600413] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_set_adapter_id][665]): set adapter_id=1\n",
        "[10295.706111] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_switch_get_pdo_and_powerbank_info][2929]): pdo[0]: voltage[5000-11000mV, step:10mV], current[500-3000mA, step:20mA]\n",
        "[10295.706121] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_switch_get_pdo_and_powerbank_info][2929]): pdo[1]: voltage[11000-20000mV, step:10mV], current[500-1650mA, step:20mA]\n",
        "[10295.712693] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798200984944 ts:1798200985461 stat[battery_type:silicon_p_770 power_mode:wired adapter_t:ufcs_vivo last_adapter_t:unknow adapter_id:0x1 power:33000 emark_power:0 match_power:0 dock_type: ufcs_emark:oplus=0,id=0x1,adapter_power=33000,emark_power=0 pps_adapter_info:]\n",
        "[10299.544690] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 132, vchg = 8800, vbatt = 4268, batt_num = 2, iin = 2000\n",
        "[10300.090132] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 136, vchg = 8800, vbatt = 4261, batt_num = 2, iin = 2030\n",
        "[10301.724451] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 137, vchg = 8830, vbatt = 4275, batt_num = 2, iin = 2030\n",
        // 55W third-party PPS
        "[10330.418748] [INFO]: OPLUS_CHG[ADSP]([handle_notification][3752]): PD_SOURCECAP_DONE\n",
        "[10330.419027] [INFO]: OPLUS_CHG[ADSP]([oplus_get_max_current_from_fixed_pdo][1522]): SourceCap[0]: 0801912C, FixedSupply PDO V=5000 mV, I=3000 mA,UsbCommCapable=0, USBSuspendSupported:0\n",
        "[10331.009007] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798201020226 ts:1798201020758 stat[battery_type:silicon_p_770 power_mode:wired adapter_t:pps last_adapter_t:unknow adapter_id:0x0 power:30000 emark_power:0 match_power:0 dock_type: ufcs_emark:oplus=0,id=0x0,adapter_power=0,emark_power=0 pps_adapter_info:]\n",
        "[10331.591875] [ERROR]: OPLUS_CHG[PPS]([oplus_pps_switch_check_work][2158]): pdo[5]: voltage[5000-20000mV,  max current[5000mA]\n",
        // 100W SVOOC (carrying stale pps_adapter_info from previous PPS charger!)
        "[10355.417452] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798201044708 ts:1798201045166 stat[battery_type:silicon_p_770 power_mode:wired adapter_t:dcp last_adapter_t:unknow adapter_id:0x0 power:10000 emark_power:0 match_power:0 dock_type: ufcs_emark:oplus=0,id=0x0,adapter_power=0,emark_power=0 pps_adapter_info:(0 5000mV 3000mA)(0 9000mV 3000mA)(0 12000mV 3000mA)(0 15000mV 3000mA)(0 20000mV 5000mA)(3 5000-20000mV 5000mA)]\n",
        "[10356.959221] [INFO]: OPLUS_CHG[CPA]([oplus_cpa_get_adapter_power][2667]): cur_sid = 0x69006413\n",
        "[10356.960076] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798201044708 ts:1798201046709 stat[battery_type:silicon_p_770 power_mode:wired adapter_t:svooc last_adapter_t:unknow adapter_id:0x69 power:100000 emark_power:0 match_power:1 dock_type: ufcs_emark:oplus=0,id=0x0,adapter_power=0,emark_power=0 pps_adapter_info:(0 5000mV 3000mA)(0 9000mV 3000mA)(0 12000mV 3000mA)(0 15000mV 3000mA)(0 20000mV 5000mA)(3 5000-20000mV 5000mA)]\n",
    );

    // 1. First session (100W UFCS) when bounded before second session
    let s1_raw: String = log_4proto
        .lines()
        .take(13)
        .map(|l| format!("{}\n", l))
        .collect();
    let s1 = parse_dmesg_adv_info(&s1_raw, Some(10275.0));
    assert!(s1.captured);
    assert_eq!(s1.adapter_t, "ufcs_oplus");
    assert_eq!(s1.adapter_id, "0x4642");
    assert_eq!(s1.adapter_power_mw, 100_000);
    assert_eq!(s1.match_power, Some(true));
    assert_eq!(s1.emark_cable_type, "oplus");
    assert_eq!(s1.emark_hw_ver, "170");
    assert_eq!(s1.emark_curr_max_ma, 12_000);
    assert_eq!(s1.emark_vol_max_mv, 20_000);
    assert_eq!(s1.emark_power_mw, 132_000);
    assert_eq!(s1.emark_raw, "0x2aa07d004b0");
    assert_eq!(s1.ufcs_pdos.len(), 2);
    // Low-iin samples (25@850mA, 176@1250mA) filtered out; median of [95, 100, 109] = 100
    assert_eq!(s1.mos_r_mohm, Some(100));
    assert_eq!(s1.mos_r_samples, 3);
    assert!(!s1.serialize_kv().contains("SECRET123"));

    // 2. Second session (33W UFCS): must NOT retain 100W EMark or 100W PDOs
    let s2_raw: String = log_4proto
        .lines()
        .take(22)
        .map(|l| format!("{}\n", l))
        .collect();
    let s2 = parse_dmesg_adv_info(&s2_raw, Some(10295.0));
    assert_eq!(s2.adapter_t, "ufcs_vivo");
    assert_eq!(s2.adapter_id, "0x1");
    assert_eq!(s2.adapter_power_mw, 33_000);
    assert_eq!(s2.match_power, Some(false));
    assert_eq!(s2.emark_cable_type, "");
    assert_eq!(s2.emark_power_mw, 0);
    assert_eq!(s2.ufcs_pdos.len(), 2);
    assert!(s2.ufcs_pdos[1].contains("11000-20000mV"));
    assert_eq!(s2.pd_source_caps.len(), 1);
    assert_eq!(s2.mos_r_mohm, Some(136));

    // 3. Third session (55W PPS): missing `]` after `voltage[...` in OEM dmesg is normalized
    let s3_raw: String = log_4proto
        .lines()
        .take(26)
        .map(|l| format!("{}\n", l))
        .collect();
    let s3 = parse_dmesg_adv_info(&s3_raw, Some(10330.0));
    assert_eq!(s3.adapter_t, "pps");
    assert_eq!(s3.pps_pdo_active, "pdo[5]: voltage[5000-20000mV], max current[5000mA]");
    assert_eq!(s3.mos_r_mohm, None);

    // 4. Fourth session (100W SVOOC): stale pps_adapter_info on dcp/svooc MUST be ignored!
    let s4 = parse_dmesg_adv_info(log_4proto, None);
    assert_eq!(s4.adapter_t, "svooc");
    assert_eq!(s4.adapter_id, "0x69");
    assert_eq!(s4.cur_sid, "0x69006413");
    assert_eq!(s4.adapter_power_mw, 100_000);
    assert_eq!(s4.match_power, Some(true));
    assert!(s4.pps_pdos.is_empty(), "stale pps_adapter_info must not leak into SVOOC");
    assert!(s4.ufcs_pdos.is_empty());
    assert!(s4.emark_cable_type.is_empty());

    // 5. KV round-trip & AdvCaptureTracker lifecycle + WebUI `adv_info`
    let rt = AdvSessionInfo::parse_kv(&s1.serialize_kv());
    assert_eq!(rt, s1);

    let mut tr = AdvCaptureTracker::default();
    assert_eq!(tr.observe(Some(false), 0, 1000, Some(10.0)), AdvCaptureAction::Clear);
    assert_eq!(tr.observe(Some(false), 0, 1200, Some(10.2)), AdvCaptureAction::None);
    assert_eq!(tr.observe(Some(true), 4, 2000, Some(11.0)), AdvCaptureAction::Clear);
    assert_eq!(tr.observe(Some(true), 15, 2500, Some(11.5)), AdvCaptureAction::None);
    assert_eq!(
        tr.observe(Some(true), 15, 5500, Some(14.5)),
        AdvCaptureAction::Capture {
            plug_ktime_s: Some(11.0),
            is_retry: false
        }
    );
    tr.note_capture_result(15, 5500, &AdvSessionInfo::default());
    assert_eq!(
        tr.observe(Some(true), 15, 15_500, Some(24.5)),
        AdvCaptureAction::Capture {
            plug_ktime_s: Some(11.0),
            is_retry: true
        }
    );
    assert_eq!(tr.observe(Some(false), 0, 16_000, Some(25.0)), AdvCaptureAction::Clear);

    let (base, env) = make_temp_env("adv_info_webui");
    fs::write(env.session_adv_file(), s1.serialize_kv()).unwrap();
    fs::write(env.ps_batt_dir.join("resistance"), "85000\n").unwrap();
    fs::write(
        env.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: MAX_VOTER: en=1 v=9100\nUFCS_CURR: BASE_MAX_VOTER: en=1 v=9100\nUFCS_CURR: CABLE_MAX_VOTER: en=1 v=12000\n",
    )
    .unwrap();
    let (rc, out) = dispatch_webui(&env, &["adv_info".into()]);
    assert_eq!(rc, 0);
    assert!(out.contains("RESULT=ok\n"), "{}", out);
    assert!(out.contains("ADAPTER_T=ufcs_oplus\n"), "{}", out);
    assert!(out.contains("EMARK_CURR_MAX_MA=12000\n"), "{}", out);
    assert!(out.contains("BATT_RESISTANCE_RAW=85000\n"), "{}", out);
    assert!(out.contains("CABLE_MAX_VOTER="), "{}", out);
    assert!(out.contains("ADV_REFRESH_MISS=0\n"), "{}", out);
    let _ = fs::remove_dir_all(base);
}

#[test]
fn test_adv_info_audit_regressions_streaming_utf8_boundaries_and_tracker() {
    use crate::adv_info::{
        collect_oplus_dmesg_tail_from_reader, parse_dmesg_adv_info, AdvCaptureAction,
        AdvCaptureTracker, AdvSessionInfo,
    };
    use std::io::Cursor;

    // 1. P0 + P1 #2: >60,000 filler lines + invalid UTF-8 byte sequence must NOT drop latest handshake
    let mut stream: Vec<u8> = Vec::with_capacity(2_500_000);
    for i in 0..65_000u32 {
        stream.extend_from_slice(format!("[{}.0] unrelated kernel log line\n", i).as_bytes());
    }
    stream.extend_from_slice(b"[65001.0] binary garbage \xff\xfe\x80 line\n");
    stream.extend_from_slice(
        b"<6>[65002.100] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_handle_wired_type_info][11963]): battery_type:silicon_p, power_mode:wired, type:ufcs_oplus, adapter_id:0x4642, emark_power:132000, power:100000\n",
    );
    stream.extend_from_slice(
        b"<3>[65002.200] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_deal_emark_info][2456]): emark: cable_type=oplus, hw_ver=170, curr_max=12000 mA, vol_max=20000mv,\n",
    );
    stream.extend_from_slice(
        b"[65003.000] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 99, min_iin = 2500\n",
    );
    stream.extend_from_slice(
        b"[65003.500] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 112, min_iin = 500, iin = 2200\n",
    );
    stream.extend_from_slice(
        b"[65004.000] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_set_adapter_id][665]): set adapter_id=0\n",
    );
    let tail = collect_oplus_dmesg_tail_from_reader(Cursor::new(stream));
    assert!(tail.contains("ufcs_oplus"), "{}", tail);
    assert!(tail.contains("adapter_id=0"), "{}", tail);

    // Strip final reset line to check field boundary & <6> ktime & lowercase mv & missing iin
    let pre_reset: String = tail
        .lines()
        .take(tail.lines().count() - 1)
        .map(|l| format!("{}\n", l))
        .collect();
    let parsed = parse_dmesg_adv_info(&pre_reset, Some(65002.0));
    assert_eq!(parsed.adapter_t, "ufcs_oplus", "must not match battery_type:");
    assert_eq!(parsed.adapter_power_mw, 100_000, "must not match emark_power:");
    assert_eq!(parsed.emark_power_mw, 132_000);
    assert_eq!(parsed.emark_vol_max_mv, 20_000, "lowercase mv must parse");
    // Missing `iin =` sample (r=99, only min_iin=2500) MUST be rejected; only r=112@iin=2200 kept
    assert_eq!(parsed.mos_r_mohm, Some(112));
    assert_eq!(parsed.mos_r_samples, 1);

    // Trailing `set adapter_id=0` clears UFCS sessions (`ufcs_oplus`/`ufcs_vivo`) completely
    let after_reset = parse_dmesg_adv_info(&tail, Some(65002.0));
    assert!(!after_reset.captured);
    assert!(after_reset.session_id.is_empty());
    assert!(after_reset.adapter_t.is_empty());

    // P1-2: Trailing UFCS `adapter_id=0` must NOT wipe an already-parsed PPS or SVOOC session
    let pps_with_ufcs_zero = concat!(
        "[70001.000] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): ",
        "chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798209677243 ts:1798209677778 ",
        "stat[battery_type:silicon_p_770 power_mode:wired adapter_t:pps last_adapter_t:unknow ",
        "adapter_id:0x0 power:30000 emark_power:0 match_power:0 dock_type: ",
        "ufcs_emark:oplus=0,id=0x0,adapter_power=0,emark_power=0 ",
        "pps_adapter_info:(3 5000-20000mV 5000mA)]\n",
        "[70002.000] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_set_adapter_id][665]): set adapter_id=0\n",
    );
    let pps_kept = parse_dmesg_adv_info(pps_with_ufcs_zero, Some(70000.0));
    assert!(pps_kept.captured);
    assert_eq!(pps_kept.adapter_t, "pps");
    assert_eq!(pps_kept.pps_pdos.len(), 1);

    let svooc_with_ufcs_zero = concat!(
        "[70011.000] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): ",
        "chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798209157222 ts:1798209157500 ",
        "stat[battery_type:silicon_p_770 power_mode:wired adapter_t:svooc last_adapter_t:unknow ",
        "adapter_id:0x69 power:100000 emark_power:0 match_power:1 dock_type: ",
        "ufcs_emark:oplus=0,id=0x0,adapter_power=0,emark_power=0 pps_adapter_info:]\n",
        "[70012.000] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_set_adapter_id][665]): set adapter_id=0\n",
    );
    let svooc_kept = parse_dmesg_adv_info(svooc_with_ufcs_zero, Some(70010.0));
    assert!(svooc_kept.captured);
    assert_eq!(svooc_kept.adapter_t, "svooc");
    assert_eq!(svooc_kept.adapter_id, "0x69");

    // 2. P1 #8 + P2 #7 + P2-4 cold-start preserve + P1-1 PD(6)->PPS/UFCS keep plug_ktime_s
    let mut tr = AdvCaptureTracker::default();
    // Cold startup while already online must NOT clear existing `.session_adv`
    assert_eq!(tr.observe(Some(true), 15, 1000, Some(10.0)), AdvCaptureAction::None);
    assert_eq!(
        tr.observe(Some(true), 15, 4500, Some(13.5)),
        AdvCaptureAction::Capture { plug_ktime_s: None, is_retry: false }
    );
    // Transient sysfs glitch `None` -> must return None and preserve online state
    assert_eq!(tr.observe(None, 0, 5000, Some(14.0)), AdvCaptureAction::None);
    assert_eq!(tr.observe(Some(true), 15, 5500, Some(14.5)), AdvCaptureAction::None);
    // Drop to 5V DCP then back to UFCS re-arms capture
    assert_eq!(tr.observe(Some(true), 4, 6000, Some(15.0)), AdvCaptureAction::None);
    assert_eq!(tr.observe(Some(true), 15, 6500, Some(15.5)), AdvCaptureAction::None);
    assert_eq!(
        tr.observe(Some(true), 15, 9600, Some(18.6)),
        AdvCaptureAction::Capture { plug_ktime_s: Some(15.0), is_retry: false }
    );
    // Real unplug -> plug clears cache, and PD(6) -> PPS(8) preserves original plug_ktime_s!
    let mut tr_pd = AdvCaptureTracker::default();
    let _ = tr_pd.observe(Some(false), 0, 100, Some(1.0));
    assert_eq!(tr_pd.observe(Some(true), 6, 1000, Some(20.0)), AdvCaptureAction::Clear);
    assert_eq!(tr_pd.observe(Some(true), 8, 3000, Some(22.0)), AdvCaptureAction::None);
    assert_eq!(
        tr_pd.observe(Some(true), 8, 6100, Some(25.1)),
        AdvCaptureAction::Capture { plug_ktime_s: Some(20.0), is_retry: false }
    );
    // PD(6) -> UFCS(15) likewise preserves original plug_ktime_s
    let mut tr_pd_u = AdvCaptureTracker::default();
    let _ = tr_pd_u.observe(Some(false), 0, 100, Some(1.0));
    assert_eq!(tr_pd_u.observe(Some(true), 6, 1000, Some(30.0)), AdvCaptureAction::Clear);
    assert_eq!(tr_pd_u.observe(Some(true), 15, 3200, Some(32.2)), AdvCaptureAction::None);
    assert_eq!(
        tr_pd_u.observe(Some(true), 15, 6300, Some(35.3)),
        AdvCaptureAction::Capture { plug_ktime_s: Some(30.0), is_retry: false }
    );
    // SVOOC retries once when first capture missed
    let mut tr_sv = AdvCaptureTracker::default();
    let _ = tr_sv.observe(Some(false), 0, 100, Some(1.0));
    let _ = tr_sv.observe(Some(true), 14, 1000, Some(2.0));
    let _ = tr_sv.observe(Some(true), 14, 4100, Some(5.1));
    tr_sv.note_capture_result(14, 4100, &AdvSessionInfo::default());
    assert_eq!(
        tr_sv.observe(Some(true), 14, 14_200, Some(15.2)),
        AdvCaptureAction::Capture { plug_ktime_s: Some(2.0), is_retry: true }
    );

    // Service handoff (`with_initial_plug_ktime`): fresh `cvchg run` clears stale cache on tick 1
    // and anchors `plug_ktime_s` so prior charger dmesg never bleeds into the new session!
    let mut tr_handoff = AdvCaptureTracker::with_initial_plug_ktime(Some(500.0));
    assert_eq!(
        tr_handoff.observe(Some(true), 4, 1000, Some(503.0)),
        AdvCaptureAction::Clear
    );
    assert_eq!(
        tr_handoff.observe(Some(true), 15, 1500, Some(503.5)),
        AdvCaptureAction::None
    );
    assert_eq!(
        tr_handoff.observe(Some(true), 15, 4600, Some(506.6)),
        AdvCaptureAction::Capture {
            plug_ktime_s: Some(500.0),
            is_retry: false
        }
    );
    // TIMER_RESET renegotiation preserves original plug_ktime_s so plug-in EMark/SourceCap survive
    tr_handoff.schedule_renegotiation(10_000, Some(600.0), 15);
    assert_eq!(
        tr_handoff.observe(Some(true), 15, 13_100, Some(603.1)),
        AdvCaptureAction::Capture {
            plug_ktime_s: Some(500.0),
            is_retry: false
        }
    );

    // Same-session merge_missing_from preserves rotated-out EMark/PD caps, refuses cross-session merge
    let prior = AdvSessionInfo {
        captured: true,
        session_id: "s1".to_string(),
        plug_ktime_ms: 500_000,
        adapter_t: "ufcs_oplus".to_string(),
        adapter_id: "0x4642".to_string(),
        emark_cable_type: "oplus".to_string(),
        emark_curr_max_ma: 12_000,
        pd_source_caps: vec!["SourceCap[0]: 5000mV / 3000mA".to_string()],
        ..Default::default()
    };
    let mut post_tr = AdvSessionInfo {
        captured: true,
        plug_ktime_ms: 500_000,
        mos_r_mohm: Some(98),
        mos_r_samples: 3,
        mos_r_last_iin_ma: 2500,
        ..Default::default()
    };
    post_tr.merge_missing_from(&prior);
    assert_eq!(post_tr.adapter_t, "ufcs_oplus");
    assert_eq!(post_tr.emark_cable_type, "oplus");
    assert_eq!(post_tr.pd_source_caps.len(), 1);
    assert_eq!(post_tr.mos_r_mohm, Some(98));

    let mut other_plug = AdvSessionInfo {
        captured: true,
        plug_ktime_ms: 600_000,
        adapter_t: "dcp".to_string(),
        ..Default::default()
    };
    other_plug.merge_missing_from(&prior);
    assert!(other_plug.emark_cable_type.is_empty());
    assert!(other_plug.pd_source_caps.is_empty());

    // Unplugged `webui adv_info` must fail-closed (CAPTURED=0) even if stale `.session_adv` exists
    let (ubase, uenv) = make_temp_env("adv_info_unplugged");
    fs::write(&uenv.usb_online_file, "0\n").unwrap();
    fs::write(uenv.session_adv_file(), prior.serialize_kv()).unwrap();
    let (rc_u, out_u) = dispatch_webui(&uenv, &["adv_info".into()]);
    assert_eq!(rc_u, 0);
    assert!(out_u.contains("ONLINE=0\n"), "{}", out_u);
    assert!(out_u.contains("CAPTURED=0\n"), "{}", out_u);
    assert!(out_u.contains("UFCS_VOTERS=\n"), "{}", out_u);
    assert!(out_u.contains("PPS_VOTERS=\n"), "{}", out_u);
    assert!(!out_u.contains("ufcs_oplus"), "{}", out_u);
    let _ = fs::remove_dir_all(ubase);

    // Real PJZ110 bug regression tests:
    // (a) Non-VOOC (PPS/PD) must NOT leak sticky battery_log `adapter_id=105 (0x69)` or `vooc_sid`,
    //     and must NOT mix stale `UFCS BASE_MAX_VOTER=3000` into PPS/PD/SVOOC voter output!
    // (b) `oplus_chg/usb/{fast_chg_type,typec_cc_orientation}` & `oplus_chg/battery/ppschg_power`
    //     (in integer Watts -> normalized to mW, gated by `ppschg_ing`) must resolve properly.
    let (pbase, penv) = make_temp_env("adv_info_pjz110_nodes");
    let usb_dir = pbase.join("usb");
    fs::create_dir_all(&usb_dir).unwrap();
    fs::write(usb_dir.join("fast_chg_type"), "5\n").unwrap();
    fs::write(usb_dir.join("typec_cc_orientation"), "2\n").unwrap();
    fs::write(penv.batt_dir.join("ppschg_ing"), "1\n").unwrap();
    fs::write(penv.batt_dir.join("ppschg_power"), "55\n").unwrap();
    fs::write(
        penv.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: MAX_VOTER: en=1 v=9100\nUFCS_CURR: BASE_MAX_VOTER: en=1 v=3000\n",
    )
    .unwrap();
    fs::write(
        penv.vot_dir.join("PPS_CURR/status"),
        "PPS_CURR: MAX_VOTER: en=1 v=5000\nPPS_CURR: CABLE_MAX_VOTER: en=1 v=5000\n",
    )
    .unwrap();
    fs::write(
        &penv.head_file,
        ",batt_temp,shell_temp,vbat_mv,vbat_min_mv,ibat_ma,batt_soc,ui_soc,wired_online,charge_type,wired_vbus_mv,vooc_sid,adapter_id\n",
    )
    .unwrap();
    // PPS (charge_type=8) with stale SVOOC vooc_sid=0x69006413 & adapter_id=105 (0x69) in battery_log
    fs::write(
        &penv.content_file,
        ",320,320,4355,4355,-878,84,88,1,8,8777,0x69006413,105\n",
    )
    .unwrap();
    let (rc_pps, out_pps) = dispatch_webui(&penv, &["adv_info".into()]);
    assert_eq!(rc_pps, 0);
    assert!(out_pps.contains("BLOG_ADAPTER_ID=\n"), "PPS must not leak sticky SVOOC 0x69: {}", out_pps);
    assert!(out_pps.contains("BLOG_VOOC_SID=\n"), "PPS must not leak sticky SVOOC sid: {}", out_pps);
    assert!(out_pps.contains("FAST_CHG_TYPE=5\n"), "must read oplus_chg/usb/fast_chg_type: {}", out_pps);
    assert!(out_pps.contains("CC_ORIENTATION=2\n"), "must read oplus_chg/usb/typec_cc_orientation: {}", out_pps);
    assert!(out_pps.contains("LIVE_PPS_POWER_MW=55000\n"), "must normalize battery/ppschg_power W->mW: {}", out_pps);
    assert!(out_pps.contains("UFCS_VOTERS=\n"), "PPS must not emit stale UFCS voters: {}", out_pps);
    assert!(out_pps.contains("PPS_VOTERS=MAX_VOTER=en=1 v=5000|CABLE_MAX_VOTER=en=1 v=5000\n"), "{}", out_pps);

    // SVOOC (charge_type=14): DOES emit BLOG_ADAPTER_ID=0x69 & BLOG_VOOC_SID, hides UFCS/PPS voters & ppschg_power
    fs::write(
        &penv.content_file,
        ",315,315,4450,4450,-2423,83,88,1,14,9056,0x69006413,105\n",
    )
    .unwrap();
    let (rc_sv, out_sv) = dispatch_webui(&penv, &["adv_info".into()]);
    assert_eq!(rc_sv, 0);
    assert!(out_sv.contains("BLOG_ADAPTER_ID=0x69\n"), "{}", out_sv);
    assert!(out_sv.contains("BLOG_VOOC_SID=0x69006413\n"), "{}", out_sv);
    assert!(out_sv.contains("LIVE_PPS_POWER_MW=\n"), "SVOOC must not bleed stale ppschg_power: {}", out_sv);
    assert!(out_sv.contains("UFCS_VOTERS=\n"), "SVOOC must not bleed stale UFCS voters: {}", out_sv);
    assert!(out_sv.contains("PPS_VOTERS=\n"), "SVOOC must not bleed stale PPS voters: {}", out_sv);

    // PD (charge_type=6): hides sticky SVOOC 0x69, hides UFCS/PPS voters & ppschg_power
    fs::write(
        &penv.content_file,
        ",324,324,4309,4309,-451,84,89,1,6,8750,0x69006413,105\n",
    )
    .unwrap();
    let (rc_pd, out_pd) = dispatch_webui(&penv, &["adv_info".into()]);
    assert_eq!(rc_pd, 0);
    assert!(out_pd.contains("BLOG_ADAPTER_ID=\n"), "PD must not leak sticky SVOOC 0x69: {}", out_pd);
    assert!(out_pd.contains("LIVE_PPS_POWER_MW=\n"), "PD must not bleed stale ppschg_power: {}", out_pd);
    assert!(out_pd.contains("UFCS_VOTERS=\n"), "PD must not bleed stale UFCS voters: {}", out_pd);
    assert!(out_pd.contains("PPS_VOTERS=\n"), "PD must not bleed stale PPS voters: {}", out_pd);

    // PPS with ppschg_ing=0: suppresses stale ppschg_power while still emitting PPS_VOTERS
    fs::write(penv.batt_dir.join("ppschg_ing"), "0\n").unwrap();
    fs::write(
        &penv.content_file,
        ",320,320,4355,4355,-878,84,88,1,8,8777,0x69006413,105\n",
    )
    .unwrap();
    let (rc_pps0, out_pps0) = dispatch_webui(&penv, &["adv_info".into()]);
    assert_eq!(rc_pps0, 0);
    assert!(out_pps0.contains("LIVE_PPS_POWER_MW=\n"), "ppschg_ing=0 must suppress ppschg_power: {}", out_pps0);
    assert!(out_pps0.contains("PPS_VOTERS=MAX_VOTER=en=1 v=5000|CABLE_MAX_VOTER=en=1 v=5000\n"), "{}", out_pps0);

    // UFCS (charge_type=15): when ppschg_ing node is absent, must NOT bleed stale PPS ppschg_power;
    // when ppschg_ing=1 explicitly, emits normalized LIVE_PPS_POWER_MW alongside UFCS_VOTERS.
    let _ = fs::remove_file(penv.batt_dir.join("ppschg_ing"));
    fs::write(
        &penv.content_file,
        ",320,320,4355,4355,-2000,84,88,1,15,9000,0x69006413,105\n",
    )
    .unwrap();
    let (rc_u_noing, out_u_noing) = dispatch_webui(&penv, &["adv_info".into()]);
    assert_eq!(rc_u_noing, 0);
    assert!(out_u_noing.contains("LIVE_PPS_POWER_MW=\n"), "UFCS without ppschg_ing must not bleed stale ppschg_power: {}", out_u_noing);
    assert!(out_u_noing.contains("UFCS_VOTERS=MAX_VOTER=en=1 v=9100|BASE_MAX_VOTER=en=1 v=3000\n"), "{}", out_u_noing);
    assert!(out_u_noing.contains("PPS_VOTERS=\n"), "UFCS must not emit PPS voters: {}", out_u_noing);

    fs::write(penv.batt_dir.join("ppschg_ing"), "1\n").unwrap();
    let (rc_u_ing1, out_u_ing1) = dispatch_webui(&penv, &["adv_info".into()]);
    assert_eq!(rc_u_ing1, 0);
    assert!(out_u_ing1.contains("LIVE_PPS_POWER_MW=55000\n"), "UFCS with ppschg_ing=1 may emit active power: {}", out_u_ing1);

    // normalize_pps_power_mw unit coverage (W -> mW, mW pass-through, 0/invalid -> empty)
    assert_eq!(crate::adv_info::normalize_pps_power_mw("55"), "55000");
    assert_eq!(crate::adv_info::normalize_pps_power_mw("100"), "100000");
    assert_eq!(crate::adv_info::normalize_pps_power_mw("55000"), "55000");
    assert_eq!(crate::adv_info::normalize_pps_power_mw("0"), "");
    assert_eq!(crate::adv_info::normalize_pps_power_mw("-1"), "");
    let _ = fs::remove_dir_all(pbase);

    // 3. P2 #9: ACTIVE_CSV rejects any value containing `/` or `\`
    let (base, env) = make_temp_env("active_csv_slash");
    fs::write(&env.proc_modules, "").unwrap();
    fs::write(env.state_file(), "PHASE=engaged\nCSV_FILE=../cvchg-run-123.csv\n").unwrap();
    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st.contains("ACTIVE_CSV=\n"), "{}", st);
    let _ = fs::remove_dir_all(base);

    // 4. Real-device clock check: uptime_secs() reads CLOCK_MONOTONIC (matches dmesg printk),
    // never exceeding /proc/uptime (CLOCK_BOOTTIME) plus a small rounding margin.
    let mono = crate::sys::uptime_secs().expect("CLOCK_MONOTONIC uptime_secs");
    assert!(mono >= 0.0);
    if let Ok(proc_up) = fs::read_to_string("/proc/uptime") {
        if let Some(boottime) = proc_up
            .split_whitespace()
            .next()
            .and_then(|s| s.parse::<f64>().ok())
        {
            assert!(
                mono <= boottime + 1.0,
                "mono={} should not exceed boottime={}",
                mono,
                boottime
            );
        }
    }
}

#[test]
fn test_pps_55w_runtime_unlock_dt_gate_power_reconciler_and_webui() {
    use crate::control::{parse_pps_unlock_stat, Controller, PpsUnlockStat, TickObs};
    use crate::device::{run_recon, DevicePolicy};
    use crate::power::{cap_for_proto_req, ProtoCapReq};
    use crate::sys::{clear_kernel_hooks, read_trimmed, BatteryLog};
    use crate::webui::dispatch_webui;

    let (base, env) = make_temp_env("pps_55w_unlock");

    // 1. PpsUnlockStat 8-col parser & fail-closed readiness gate
    let st_ok = parse_pps_unlock_stat("1 1 1 4400 6400 6400 0 1").unwrap();
    assert!(st_ok.is_ready_for_target(6400));
    assert!(!st_ok.is_ready_for_target(11400));
    let st_native = parse_pps_unlock_stat("1 1 0 6400 6400 0 0 0").unwrap();
    assert!(st_native.is_ready_for_target(6400));
    let st_cur_low = parse_pps_unlock_stat("1 1 0 6400 4400 0 0 0").unwrap();
    assert!(!st_cur_low.is_ready_for_target(6400));
    let st_canary = parse_pps_unlock_stat("1 1 0 4400 4400 6400 1 1").unwrap();
    assert!(!st_canary.is_ready_for_target(6400));
    let st_noscan = parse_pps_unlock_stat("0 0 0 0 0 6400 0 0").unwrap();
    assert!(!st_noscan.is_ready_for_target(6400));
    assert!(parse_pps_unlock_stat("1 1 1").is_none());

    // 2. ProtoCapReq power decoupling & 3A anti-overdrive + 55W envelope clamp
    let unlocked_5a = cap_for_proto_req(ProtoCapReq {
        chgtype: 8,
        adp_mw: 55_000,
        cpa_mw: 33_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        pps_55w_unlock_active: true,
        ..Default::default()
    })
    .unwrap();
    assert_eq!((unlocked_5a.power_mw, unlocked_5a.cap_ma), (55_000, 5000));

    let unlocked_3a_cable = cap_for_proto_req(ProtoCapReq {
        chgtype: 8,
        adp_mw: 33_000,
        cpa_mw: 33_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        pps_55w_unlock_active: true,
        ..Default::default()
    })
    .unwrap();
    assert_eq!((unlocked_3a_cable.power_mw, unlocked_3a_cable.cap_ma), (33_000, 3000));

    let unlocked_65w_clamped = cap_for_proto_req(ProtoCapReq {
        chgtype: 8,
        adp_mw: 65_000,
        cpa_mw: 33_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 6000,
        svooc_cap_max: 9100,
        pps_55w_unlock_active: true,
        ..Default::default()
    })
    .unwrap();
    assert_eq!((unlocked_65w_clamped.power_mw, unlocked_65w_clamped.cap_ma), (55_000, 5000));

    let locked_stock = cap_for_proto_req(ProtoCapReq {
        chgtype: 8,
        adp_mw: 55_000,
        cpa_mw: 33_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        pps_55w_unlock_active: false,
        ..Default::default()
    })
    .unwrap();
    assert_eq!((locked_stock.power_mw, locked_stock.cap_ma), (33_000, 3000));

    // 3. Runtime DT phandle probe for pps_cp_max_ma & pps_55w_unlockable
    // 3a. PKR110-like (2S, PPS=3000mA, virtual_cp=[13700, 0], VOOC=100W) -> unlockable, target=6400
    clear_mock_dt_and_caches(&env);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus_chg/oplus,batt_num"), &[2]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,curr_max_ma"), &[3000]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,cp_ic"), &[0x76]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,ufcs_virtual_cp/phandle"), &[0x76]);
    write_fdt_u32_arr(
        &env.dt_root.join("soc/oplus,ufcs_virtual_cp/oplus,input_curr_max_ma"),
        &[13700, 0],
    );
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,vooc/oplus,vooc_power_max_w"), &[100]);
    fs::write(
        env.vot_dir.join("PPS_CURR/status"),
        "PPS_CURR: MAX_VOTER:\t\ten=1 v=3000\nPPS_CURR: effective=MAX_VOTER type=Min v=3000\n",
    )
    .unwrap();
    let pol_2s = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_2s.pps_cp_max_ma, Some(13700));
    assert!(pol_2s.pps_55w_unlockable);
    assert_eq!(pol_2s.pps_ibat_over_target_ma(), 6400);

    // Legacy cache without `pps_cp_ma=` must auto-invalidate and re-probe DT
    fs::write(
        env.dt_chg_fv_cache_file(),
        "ufcs_sw=4560 pps_sw=4500 pps_nh=4480 ufcs_ma=9100 pps_ma=3000 vooc_w=100 over_hi=510\n",
    )
    .unwrap();
    let pol_reprobed = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_reprobed.pps_cp_max_ma, Some(13700));
    assert!(pol_reprobed.pps_55w_unlockable);
    assert!(
        fs::read_to_string(env.dt_chg_fv_cache_file())
            .unwrap()
            .contains("pps_cp_ma=13700")
    );

    // 3b. Single-3A CP SKU (PHZ110-like: input_curr_max_ma=[3000]) -> NOT unlockable
    clear_mock_dt_and_caches(&env);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus_chg/oplus,batt_num"), &[2]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,curr_max_ma"), &[3000]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,cp_ic"), &[0x05]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,virtual_cp/phandle"), &[0x05]);
    write_fdt_u32_arr(
        &env.dt_root.join("soc/oplus,virtual_cp/oplus,input_curr_max_ma"),
        &[3000],
    );
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,vooc/oplus,vooc_power_max_w"), &[100]);
    fs::write(
        env.vot_dir.join("PPS_CURR/status"),
        "PPS_CURR: MAX_VOTER:\t\ten=1 v=3000\nPPS_CURR: effective=MAX_VOTER type=Min v=3000\n",
    )
    .unwrap();
    let pol_3a = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_3a.pps_cp_max_ma, Some(3000));
    assert!(!pol_3a.pps_55w_unlockable);

    // 3c. Dual-4A CP 1S SKU (PLF110-like: input_curr_max_ma=[4000, 4000]) -> unlockable, target=11400
    clear_mock_dt_and_caches(&env);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus_chg/oplus,batt_num"), &[1]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,curr_max_ma"), &[3000]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,cp_ic"), &[0x81]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,virtual_cp/phandle"), &[0x81]);
    write_fdt_u32_arr(
        &env.dt_root.join("soc/oplus,virtual_cp/oplus,input_curr_max_ma"),
        &[4000, 4000],
    );
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,vooc/oplus,vooc_power_max_w"), &[80]);
    fs::write(
        env.vot_dir.join("PPS_CURR/status"),
        "PPS_CURR: MAX_VOTER:\t\ten=1 v=3000\nPPS_CURR: effective=MAX_VOTER type=Min v=3000\n",
    )
    .unwrap();
    let pol_1s = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_1s.pps_cp_max_ma, Some(8000));
    assert!(pol_1s.pps_55w_unlockable);
    assert_eq!(pol_1s.pps_ibat_over_target_ma(), 11400);

    // 4. End-to-end WebUI set_conf + status + recon + HwReconciler sync & clear on unlockable 2S SKU
    clear_mock_dt_and_caches(&env);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus_chg/oplus,batt_num"), &[2]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,curr_max_ma"), &[3000]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,cp_ic"), &[0x76]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,ufcs_virtual_cp/phandle"), &[0x76]);
    write_fdt_u32_arr(
        &env.dt_root.join("soc/oplus,ufcs_virtual_cp/oplus,input_curr_max_ma"),
        &[13700],
    );
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,vooc/oplus,vooc_power_max_w"), &[100]);
    fs::write(
        env.vot_dir.join("PPS_CURR/status"),
        "PPS_CURR: MAX_VOTER:\t\ten=1 v=3000\nPPS_CURR: effective=MAX_VOTER type=Min v=3000\n",
    )
    .unwrap();
    fs::create_dir_all(&env.cvchg_param_dir).unwrap();
    fs::write(env.cvchg_param_dir.join("ko_abi"), "10\n").unwrap();
    fs::write(env.cvchg_param_dir.join("full_hook"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("ladder_hook"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("ladder_vbat"), "4570\n").unwrap();
    fs::write(env.cvchg_param_dir.join("warm_hook"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("pdo_hook"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("pps_unlock_55w"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("pps_ibat_target_ma"), "0\n").unwrap();
    fs::write(
        env.cvchg_param_dir.join("pps_unlock_stat"),
        "1 1 1 4400 6400 6400 0 1\n",
    )
    .unwrap();
    fs::write(&env.adp_file, "55000\n").unwrap();
    fs::write(&env.cpa_file, "33000\n").unwrap();
    fs::write(
        &env.content_file,
        ",350,350,4050,4045,-3000,45,45,1,8,0,0,8200,0,4560,0,0,0,0,0,0,0,0,0,0,0,0\n",
    )
    .unwrap();

    let (rc_set, out_set) = dispatch_webui(
        &env,
        &[
            "set_conf".into(),
            "PPS_55W_UNLOCK=1".into(),
            "PPS_CAP_MAX=5000".into(),
        ],
    );
    assert_eq!(rc_set, 0, "set_conf PPS_55W_UNLOCK=1 failed: {}", out_set);

    let (rc_st, out_st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc_st, 0);
    assert!(out_st.contains("POLICY_PPS_55W_UNLOCKABLE=1\n"), "{}", out_st);
    assert!(out_st.contains("POLICY_PPS_CP_MAX_MA=13700\n"), "{}", out_st);
    assert!(out_st.contains("POLICY_PPS_IBAT_TARGET_MA=6400\n"), "{}", out_st);
    assert!(out_st.contains("CFG_PPS_55W_UNLOCK=1\n"), "{}", out_st);
    assert!(out_st.contains("DYN_CAP=5000\n"), "{}", out_st);
    assert!(out_st.contains("PPS_UNLOCK_STAT=1 1 1 4400 6400 6400 0 1\n"), "{}", out_st);

    // 3A cable (adp=33000) -> WebUI DYN_CAP drops back to 3000
    fs::write(&env.adp_file, "33000\n").unwrap();
    let (_, out_st_3a) = dispatch_webui(&env, &["status".into()]);
    assert!(out_st_3a.contains("DYN_CAP=3000\n"), "{}", out_st_3a);
    fs::write(&env.adp_file, "55000\n").unwrap();

    let recon = run_recon(&env);
    assert!(recon.contains("dt_pps_cp_max_ma=13700\n"), "{}", recon);
    assert!(recon.contains("pps_55w_unlockable=1\n"), "{}", recon);
    assert!(recon.contains("pps_unlock_stat=1 1 1 4400 6400 6400 0 1\n"), "{}", recon);

    // Controller + HwReconciler writes pps_ibat_target_ma=6400 & pps_unlock_55w=1 on PPS engage, clears on unplug
    let mut ctl = Controller::new(env.clone());
    ctl.disarm_cleanup_for_test();
    let out_eng = ctl.engine.step_tick(&TickObs {
        now_ms: 1000,
        usb_online: Some(true),
        adapter_power: 55_000,
        cpa_power: 33_000,
        cvchg_loaded: true,
        pps_unlock_stat: Some(PpsUnlockStat {
            scan_ok: true,
            captured: true,
            active: true,
            orig_ma: 4400,
            cur_ma: 6400,
            target_ma: 6400,
            canary: false,
            patched: 1,
        }),
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 8200,
            ui_soc: 45,
            vbat_mv: 4050,
            ibat_ma: 3000,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(out_eng.hw.hooks.pps_unlock_55w);
    assert_eq!(out_eng.hw.hooks.pps_ibat_target_ma, 6400);
    assert_eq!(ctl.engine.effective_cap_ma(), 5000);
    ctl.apply_tick_output(out_eng);
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("pps_ibat_target_ma")).as_deref(),
        Some("6400")
    );
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("pps_unlock_55w")).as_deref(),
        Some("1")
    );

    // 5. Kernel canary trip must disarm pps_unlock_55w purely from `obs.pps_unlock_stat`
    //    WITHOUT HwReconciler re-reading `pps_unlock_stat` from sysfs (single-read invariant!).
    let _ = fs::remove_file(env.cvchg_param_dir.join("pps_unlock_stat"));
    let out_canary = ctl.engine.step_tick(&TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        adapter_power: 55_000,
        cpa_power: 33_000,
        cvchg_loaded: true,
        pps_unlock_stat: parse_pps_unlock_stat("1 1 0 4400 4400 6400 1 1"),
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 8200,
            ui_soc: 45,
            vbat_mv: 4050,
            ibat_ma: 3000,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(out_canary.hw.hooks.pps_unlock_canary);
    assert!(!out_canary.hw.hooks.pps_unlock_55w);
    assert_eq!(out_canary.hw.hooks.pps_ibat_target_ma, 0);
    assert_eq!(ctl.engine.effective_cap_ma(), 3000);
    ctl.apply_tick_output(out_canary);
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("pps_unlock_55w")).as_deref(),
        Some("0")
    );
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("pps_ibat_target_ma")).as_deref(),
        Some("0")
    );

    // 6. PPS_ENABLE=0 with PPS_55W_UNLOCK=1 must NOT arm pps_unlock_55w or raise DYN_CAP
    fs::write(
        env.cvchg_param_dir.join("pps_unlock_stat"),
        "1 1 1 4400 6400 6400 0 1\n",
    )
    .unwrap();
    let (rc_dis, out_dis) = dispatch_webui(&env, &["set_conf".into(), "PPS_ENABLE=0".into()]);
    assert_eq!(rc_dis, 0, "set_conf PPS_ENABLE=0 failed: {}", out_dis);
    let (_, out_st_dis) = dispatch_webui(&env, &["status".into()]);
    assert!(out_st_dis.contains("DYN_CAP=3000\n"), "{}", out_st_dis);
    let mut ctl_dis = Controller::new(env.clone());
    ctl_dis.disarm_cleanup_for_test();
    let out_dis_tick = ctl_dis.engine.step_tick(&TickObs {
        now_ms: 1000,
        usb_online: Some(true),
        adapter_power: 55_000,
        cpa_power: 33_000,
        cvchg_loaded: true,
        pps_unlock_stat: parse_pps_unlock_stat("1 1 1 4400 6400 6400 0 1"),
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 8200,
            ui_soc: 45,
            vbat_mv: 4050,
            ibat_ma: 3000,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(
        !out_dis_tick.hw.hooks.pps_unlock_55w,
        "PPS_ENABLE=0 must never arm pps_unlock_55w"
    );
    assert_eq!(out_dis_tick.hw.hooks.pps_ibat_target_ma, 0);

    clear_kernel_hooks(&env);
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("pps_unlock_55w")).as_deref(),
        Some("0")
    );
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("pps_ibat_target_ma")).as_deref(),
        Some("0")
    );

    let _ = fs::remove_dir_all(base);
}
