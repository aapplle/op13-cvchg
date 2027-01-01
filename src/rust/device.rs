// SPDX-License-Identifier: GPL-2.0-only
// Multi-device hardware abstraction: SoC vendor, 1S/2S topology, factory FV guardrail,
// GKI KMI routing, calibrated device profile registry & read-only `cvchg recon` diagnostic tool.

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::Command;

use crate::power::cap_from_power;
use crate::sys::{
    cvchg_loaded, find_cmd, find_shell_back_tz, get_device_model, parse_i64_strict,
    read_battery_log, read_device_power_w, read_full, read_pps_hw_max_ma, read_trimmed,
    read_ufcs_hw_max_ma, write_atomic, SysEnv, PPS_CAP_MAX_LIMIT, SVOOC_CAP_MAX_LIMIT,
    UFCS_CAP_MAX_LIMIT, VOT_NODES,
};
use crate::units::{BusMa, CellMv, CellSeries, Temp01C};

/// Unified safe temperature ceiling across all devices & protocols (UFCS / PPS / AP-SVOOC / ADSP-SVOOC):
/// `495` = 49.5°C — stays below 50.0°C stock `OVER_HIGH` (MT6993 & SVOOC `vooc_high_temp`) and keeps
/// `35.0°C` shell_back injection strictly inside the kernel `|ΔT| <= 14.9°C` check (`49.5 - 35.0 = 14.5`).
pub const MAX_SAFE_TEMP_01C: i64 = 495;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SocVendor {
    Qcom,
    Mtk,
    Unknown,
}

impl SocVendor {
    pub fn as_str(self) -> &'static str {
        match self {
            SocVendor::Qcom => "qcom",
            SocVendor::Mtk => "mtk",
            SocVendor::Unknown => "unknown",
        }
    }

    pub fn from_str_loose(s: &str) -> Self {
        let low = s.trim().to_ascii_lowercase();
        if low.is_empty() {
            return SocVendor::Unknown;
        }
        if low == "mtk"
            || low.starts_with("mt6")
            || low.starts_with("mt8")
            || low.contains("mediatek")
            || low.contains("dimensity")
        {
            return SocVendor::Mtk;
        }
        if low == "qcom"
            || low.starts_with("sm")
            || low.starts_with("sdm")
            || low.starts_with("qcs")
            || low.contains("qualcomm")
            || low.contains("snapdragon")
            || matches!(
                low.as_str(),
                "lahaina"
                    | "taro"
                    | "waipio"
                    | "kalama"
                    | "pineapple"
                    | "sun"
                    | "canoe"
                    | "art"
                    | "volcano"
                    | "cliffs"
                    | "crow"
                    | "niobe"
                    | "tuna"
                    | "kera"
            )
        {
            return SocVendor::Qcom;
        }
        SocVendor::Unknown
    }
}

/// Degradation contract when a protocol's `*_DISABLE` votable node is absent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProtoDisableMode {
    /// `*_DISABLE` votable exists: module can toggle protocol disable state.
    Controllable,
    /// `*_DISABLE` votable is missing: protocol follows stock kernel only; disable writes are skipped.
    StockOnlySkip,
}

/// Runtime-probed hardware/sysfs capabilities (single source of truth for platform gates & optional nodes).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PlatformCaps {
    pub has_ufcs_curr: bool,
    pub has_pps_curr: bool,
    pub has_vooc_curr: bool,
    pub has_ap_voocphy: bool,
    /// True when DT explicitly reports `oplus,voocphy_support == 1` (Qualcomm ADSP); blocks runtime fallback.
    pub ap_voocphy_known_adsp: bool,
    /// True when DT `oplus,ufcs_charge` declares `oplus,support_pr` (OPLUS UFCS Power-Ready engine).
    pub has_ufcs_pr: bool,
    pub has_ufcs_disable: bool,
    pub has_vooc_disable: bool,
    pub has_pps_disable: bool,
    pub has_fv_max: bool,
    pub has_cool_down: bool,
    pub has_gauge_update: bool,
    pub has_chg_disable: bool,
    pub has_plc_force_buck: bool,
    pub has_shell_back_tz: bool,
}

impl PlatformCaps {
    /// Fast votable-only capability probe (avoids `/sys/class/thermal` scans on hot HAL paths).
    pub fn probe_votables(env: &SysEnv) -> Self {
        let vot_exists = |name: &str| env.vot_dir.join(name).is_dir();
        Self {
            has_ufcs_curr: vot_exists("UFCS_CURR"),
            has_pps_curr: vot_exists("PPS_CURR"),
            has_vooc_curr: vot_exists("VOOC_CURR"),
            has_ap_voocphy: false,
            ap_voocphy_known_adsp: false,
            has_ufcs_pr: false,
            has_ufcs_disable: vot_exists("UFCS_DISABLE"),
            has_vooc_disable: vot_exists("VOOC_DISABLE"),
            has_pps_disable: vot_exists("PPS_DISABLE"),
            has_fv_max: vot_exists("FV_MAX"),
            has_cool_down: vot_exists("COOL_DOWN"),
            has_gauge_update: vot_exists("GAUGE_UPDATE"),
            has_chg_disable: vot_exists("CHG_DISABLE"),
            has_plc_force_buck: vot_exists("PLC_FORCE_BUCK"),
            has_shell_back_tz: false,
        }
    }

    pub fn probe(env: &SysEnv) -> Self {
        let mut caps = Self::probe_votables(env);
        caps.has_shell_back_tz = find_shell_back_tz(env).is_some();
        let (is_ap, is_adsp) = detect_voocphy_mode(env);
        caps.has_ap_voocphy = is_ap;
        caps.ap_voocphy_known_adsp = is_adsp;
        caps.has_ufcs_pr = detect_ufcs_pr(env);
        caps
    }

    /// Core Oplus votables required to safely run (fail-closed: CHG_DISABLE is required for FAILSAFE latch).
    pub const fn is_supported(&self) -> bool {
        (self.has_ufcs_curr || self.has_pps_curr || self.has_ap_voocphy)
            && self.has_fv_max
            && self.has_cool_down
            && self.has_chg_disable
    }

    pub const fn supports_proto(&self, chgtype: i64) -> bool {
        match chgtype {
            15 => self.has_ufcs_curr,
            8 => self.has_pps_curr,
            14 => self.has_ap_voocphy,
            _ => false,
        }
    }

    /// True when this device uses Qualcomm ADSP VOOCPHY and exposes `VOOC_CURR` + `COOL_DOWN`,
    /// enabling AP-side `VOOC_CURR` thermal PI, `COOL_DOWN=0`, `T_FG` guard, `svooc_warm_hook` (49.5°C),
    /// and gated `shell_back` assist while preserving ADSP's native voltage curve.
    pub const fn supports_adsp_vooc_assist(&self) -> bool {
        self.ap_voocphy_known_adsp && self.has_vooc_curr && self.has_cool_down
    }

    pub fn disable_mode_for(&self, node: &str) -> ProtoDisableMode {
        let avail = match node {
            "UFCS_DISABLE" => self.has_ufcs_disable,
            "VOOC_DISABLE" => self.has_vooc_disable,
            "PPS_DISABLE" => self.has_pps_disable,
            _ => false,
        };
        if avail {
            ProtoDisableMode::Controllable
        } else {
            ProtoDisableMode::StockOnlySkip
        }
    }

    pub fn check_support(&self, vot_dir: &Path) -> Result<(), String> {
        if !vot_dir.is_dir() {
            return Err(format!("oplus votable dir missing: {}", vot_dir.display()));
        }
        if !self.is_supported() {
            return Err(format!(
                "incomplete oplus votables under {} (proto={} fv={} cool={} chg_dis={})",
                vot_dir.display(),
                self.has_ufcs_curr || self.has_pps_curr || self.has_ap_voocphy,
                self.has_fv_max,
                self.has_cool_down,
                self.has_chg_disable
            ));
        }
        Ok(())
    }
}

/// Single source of truth for per-device voltage, current, topology & thermal policy.
/// Resolved purely at runtime from live sysfs/votables + Device Tree hardware properties
/// (zero static per-SKU lookup tables to maintain; conservative guardrails if nodes are absent).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DevicePolicy {
    pub model: String,
    pub soc_vendor: SocVendor,
    pub cell_series: CellSeries,
    pub cell_series_source: &'static str,
    pub kmi_key: String,
    pub profile_label: String,
    pub factory_fv: Option<CellMv>,
    pub fv_default: CellMv,
    pub setpoint: CellMv,
    pub pps_setpoint: CellMv,
    pub pps_no_ladder_clamp: CellMv,
    pub ufcs_no_ladder_clamp: CellMv,
    pub warn_zone: CellMv,
    pub stop_zone: CellMv,
    pub volt_max: CellMv,
    pub hard_red: CellMv,
    pub failsafe: CellMv,
    pub failsafe_recover: CellMv,
    pub ufcs_cap_max: BusMa,
    pub pps_cap_max: BusMa,
    /// Sum of DT `virtual_cp` `oplus,input_curr_max_ma` referenced by `oplus,pps_charge/oplus,cp_ic`.
    pub pps_cp_max_ma: Option<i64>,
    /// True when this is a stock 33W PPS SKU (`pps_cap_max < 5000`) whose PPS charge-pump path
    /// is DT-rated >= 5000 mA and whose pack is factory-rated >= 67W, allowing safe runtime 55W PPS unlock.
    pub pps_55w_unlockable: bool,
    pub vooc_max_w: i64,
    pub over_high_temp: Temp01C,
    pub ufcs_over_high_temp: Temp01C,
    pub pps_over_high_temp: Temp01C,
    pub warm_target_temp: Temp01C,
    /// Stock wired VBUS OVP threshold (mV) from DT `oplus_spec,vbus_ov_thr_mv` (default `11000`).
    pub vbus_ov_thr_mv: i64,
    /// DT `oplus,vooc/oplus,vooc_curr_table_type` (`2`=svooc_2_0 2S, `3`=cp_curr_table/2 1S).
    pub vooc_curr_table_type: Option<u32>,
    /// True when DT declares `oplus,soccp_support` (QCOM 6.12+ RV32 SOCCP coprocessor).
    pub soccp_support: bool,
    pub uv_policy: Option<crate::uv_unlock::UvPolicy>,
}

impl DevicePolicy {
    /// Resolve active device policy purely from runtime sysfs/votables & Device Tree calibration,
    /// respecting optional `cell_series_override` (1 or 2; 0 = auto).
    ///
    /// Priority chain (verified across 54 Oplus/OnePlus/realme hardware models, Linux 6.1–6.18):
    /// - `cell_series`: `conf` override -> DT `oplus,batt_num`/`qcom,vbatt_num` -> `voltage_max_design` -> default `2`
    /// - `fv_default`: DT `ufcs_full_normal_sw_vbat` (fallback `pps_full_normal_sw_vbat*`, clamped `4350..=4560`,
    ///   immutable across plug/unplug/aging) -> sysfs `factory_fv` -> conservative `4450`
    /// - `pps_clamp`: `min(DT pps_charge_third_strategy normal_high last_vbat, DT pps_sw_vbat - 20, pps_sp)`
    ///   -> fallback `(fv - 20).clamp(4300, 4480).min(pps_sp)`
    /// - `ufcs_cap_max`: live `UFCS_CURR:MAX_VOTER` -> DT `*ufcs*/oplus,curr_max_ma` -> `9100`
    /// - `pps_cap_max`: live `PPS_CURR:MAX_VOTER` -> DT `*pps*/oplus,curr_max_ma` -> `5000`
    /// - `vooc_max_w`: live `common/device_power` -> DT `oplus,vooc_power_max_w` -> `0`
    /// - `over_high`: DT `ufcs_charge_*_strategy/oplus,temp_range` tail -> `510` (`warm_target` unified `<= 495`)
    pub fn resolve(env: &SysEnv, cell_series_override: u8) -> Self {
        let model = get_device_model(env);
        let soc_vendor = detect_soc_vendor(env);
        let osrel = read_trimmed(&env.osrelease_file).unwrap_or_default();
        let kmi_key = parse_kmi_key(&osrel).unwrap_or_else(|| "unknown".to_string());
        let dt_cal = cached_dt_chg_cal(env);
        let factory_fv_mv = probe_factory_fv_mv(env);

        let (series_u8, series_source) =
            if cell_series_override == 1 || cell_series_override == 2 {
                (cell_series_override, "conf")
            } else if let Some(s) = cached_dt_cell_series(env) {
                (s, "dt")
            } else if let Some((s, _)) = probe_cell_series_from_ps(&env.ps_batt_dir) {
                (s, "sysfs")
            } else {
                (2, "default")
            };
        let cell_series = CellSeries::from_u8(series_u8).unwrap_or(CellSeries::S2);

        // Prefer immutable DT hardware fast-charge FV over live `battery_log.fv_mv` (which
        // fluctuates between 0 when unplugged, ~4455mV buck SPEC_VOTER, and our own FV_MAX override).
        let dt_fv_mv = dt_cal
            .ufcs_sw_vbat
            .or(dt_cal.pps_sw_vbat)
            .map(|sw| sw.clamp(4350, 4560));
        let fv = dt_fv_mv
            .or_else(|| factory_fv_mv.map(|v| v.clamp(4350, 4560)))
            .unwrap_or(4450);
        let sp = fv;
        let pps_sp = (sp - 10).max(4300);
        let pps_clamp = match (dt_cal.pps_third_nh_vbat, dt_cal.pps_sw_vbat) {
            (Some(nh), Some(psw)) => nh.min(psw - 20).clamp(4300, 4550).min(pps_sp),
            (Some(nh), None) => nh.clamp(4300, 4550).min(pps_sp),
            (None, Some(psw)) => (psw - 20).clamp(4300, 4550).min(pps_sp),
            (None, None) => (fv - 20).clamp(4300, 4480).min(pps_sp),
        };
        let warn = (sp - 60).max(4200);
        let stop = (sp - 30).max(warn + 1);
        let vmax = (sp + 5).min(4585);
        let hred = (sp + 10).min(4595);
        let fs_delta = if sp <= 4540 { 20 } else { 15 };
        let fs = (sp + fs_delta).min(4600);
        let fs_rec = 4200.min(warn);

        let hw_ufcs = read_ufcs_hw_max_ma(env);
        let has_hw_ufcs = (1500..=UFCS_CAP_MAX_LIMIT).contains(&hw_ufcs);
        let ufcs_cap_max = if has_hw_ufcs {
            hw_ufcs
        } else if let Some(dt_ma) = dt_cal.ufcs_curr_max_ma {
            dt_ma.clamp(1500, UFCS_CAP_MAX_LIMIT)
        } else {
            9100
        };

        let hw_pps = read_pps_hw_max_ma(env);
        let has_hw_pps = (1500..=PPS_CAP_MAX_LIMIT).contains(&hw_pps);
        let pps_cap_max = if has_hw_pps {
            hw_pps
        } else if let Some(dt_ma) = dt_cal.pps_curr_max_ma {
            dt_ma.clamp(1500, PPS_CAP_MAX_LIMIT)
        } else {
            5000
        };

        let live_vooc_w = read_device_power_w(env);
        let vooc_max_w = if live_vooc_w > 0 {
            live_vooc_w
        } else {
            dt_cal.vooc_max_w.unwrap_or(0)
        };

        let over_high = dt_cal.over_high_temp.unwrap_or(510);
        let ufcs_over_high = dt_cal.ufcs_over_high_temp.unwrap_or(over_high);
        let pps_over_high = dt_cal.pps_over_high_temp.unwrap_or(over_high);
        let warm_target = (over_high - 5).min(MAX_SAFE_TEMP_01C);
        let vbus_ov_thr_mv = dt_cal.vbus_ov_thr_mv.unwrap_or(11_000);
        let uv_policy = crate::uv_unlock::probe_uv_policy(env);
        let pps_cp_max_ma = dt_cal.pps_cp_max_ma;
        let pps_55w_unlockable = pps_cap_max < 5000
            && pps_cp_max_ma.is_some_and(|cp| cp >= 5000)
            && (vooc_max_w >= 67 || ufcs_cap_max >= 5000);

        let has_dt = dt_cal.has_any() || series_source == "dt";
        let has_sysfs =
            factory_fv_mv.is_some() || has_hw_ufcs || has_hw_pps || live_vooc_w > 0;
        let profile_label = match (has_dt, has_sysfs) {
            (true, true) => "auto (dt+sysfs)",
            (true, false) => "auto (dt)",
            (false, true) => "auto (sysfs)",
            (false, false) => "auto (default)",
        }
        .to_string();

        Self {
            model,
            soc_vendor,
            cell_series,
            cell_series_source: series_source,
            kmi_key,
            profile_label,
            factory_fv: factory_fv_mv.map(CellMv),
            fv_default: CellMv(fv),
            setpoint: CellMv(sp),
            pps_setpoint: CellMv(pps_sp),
            pps_no_ladder_clamp: CellMv(pps_clamp),
            ufcs_no_ladder_clamp: CellMv(pps_clamp),
            warn_zone: CellMv(warn),
            stop_zone: CellMv(stop),
            volt_max: CellMv(vmax),
            hard_red: CellMv(hred),
            failsafe: CellMv(fs),
            failsafe_recover: CellMv(fs_rec),
            ufcs_cap_max: BusMa(ufcs_cap_max),
            pps_cap_max: BusMa(pps_cap_max),
            pps_cp_max_ma,
            pps_55w_unlockable,
            vooc_max_w,
            over_high_temp: Temp01C(over_high),
            ufcs_over_high_temp: Temp01C(ufcs_over_high),
            pps_over_high_temp: Temp01C(pps_over_high),
            warm_target_temp: Temp01C(warm_target),
            vbus_ov_thr_mv,
            vooc_curr_table_type: dt_cal.vooc_curr_table_type,
            soccp_support: dt_cal.soccp_support,
            uv_policy,
        }
    }

    /// Approximate stock UFCS rated power (W) from 11V-bus `ufcs_cap_max`.
    pub const fn ufcs_max_w(&self) -> i64 {
        (self.ufcs_cap_max.0 * 11 + 500) / 1000
    }

    /// Stock-aligned 55W PPS cell-side OCP target (`pps_ibat_over_third`, mA) for this topology:
    /// 2S 1:1 direct charge -> 6400 mA (matching PJZ110); 1S 2:1 CP -> 11400 mA (matching PLC110/PLG110).
    pub const fn pps_ibat_over_target_ma(&self) -> i64 {
        match self.cell_series {
            CellSeries::S1 => 11400,
            CellSeries::S2 => 6400,
        }
    }

    /// True when the device's stock private UFCS rating is meaningfully lower (>=10W) than its SVOOC rating.
    pub const fn ufcs_below_svooc(&self) -> bool {
        self.vooc_max_w > 0 && self.ufcs_max_w() + 10 <= self.vooc_max_w
    }

    /// Calibrated SVOOC 11V-bus current ceiling (mA, 100mA steps) derived from `vooc_max_w`,
    /// decoupled from `ufcs_cap_max` so low-UFCS / high-SVOOC devices (e.g. 44W UFCS / 80W SVOOC)
    /// unlock full SVOOC power.
    pub fn svooc_cap_max(&self) -> BusMa {
        if self.vooc_max_w > 0 {
            let raw = cap_from_power(self.vooc_max_w * 1000);
            let q = ((raw / 100) * 100).clamp(1500, SVOOC_CAP_MAX_LIMIT);
            BusMa(q)
        } else {
            BusMa(9100)
        }
    }

    /// Default userspace high-temp handover threshold (unified `495` = 49.5°C across all devices/protocols).
    pub const fn default_engage_max_temp_01c(&self) -> Temp01C {
        if self.warm_target_temp.0 < MAX_SAFE_TEMP_01C {
            self.warm_target_temp
        } else {
            Temp01C(MAX_SAFE_TEMP_01C)
        }
    }

    /// Default userspace high-temp resume threshold (2.0°C hysteresis below engage max).
    pub const fn default_engage_resume_temp_01c(&self) -> Temp01C {
        Temp01C(self.default_engage_max_temp_01c().0 - 20)
    }

    pub const fn no_ladder_clamp_for_proto(&self, chgtype: i64) -> CellMv {
        match chgtype {
            15 => self.ufcs_no_ladder_clamp,
            _ => self.pps_no_ladder_clamp,
        }
    }

    /// Per-protocol DT `OVER_HIGH` threshold (0.1°C), falling back to conservative `over_high_temp`.
    pub const fn over_high_temp_for_proto(&self, chgtype: i64) -> Temp01C {
        match chgtype {
            15 => self.ufcs_over_high_temp,
            8 => self.pps_over_high_temp,
            _ => self.over_high_temp,
        }
    }

    /// DT-driven 11V direct-charge CP VBUS headroom bounds `(vbus_warn_mv, vbus_soft_max_mv)`:
    /// `vbus_ov = 11000/13000 -> (9780, 9850)` (preserving fixed ~10.0V CP OVP margin);
    /// `vbus_ov = 10500` (e.g. PKB110[07]/PLF110[03]) -> `(9280, 9350)`.
    pub const fn cp_vbus_headroom_bounds(&self) -> (i64, i64) {
        let raw_cut = if self.vbus_ov_thr_mv >= 9500 {
            self.vbus_ov_thr_mv - 1150
        } else {
            9850
        };
        let cut = if raw_cut > 9850 {
            9850
        } else if raw_cut < 8800 {
            8800
        } else {
            raw_cut
        };
        (cut - 70, cut)
    }

    /// Verify strict cross-device voltage protection hierarchy:
    /// `FAILSAFE_RECOVER <= WARN_ZONE < STOP_ZONE < SETPOINT <= VOLT_MAX < HARD_RED < FAILSAFE`,
    /// `FV_DEFAULT >= SETPOINT`, and `PPS_NO_LADDER_CLAMP <= PPS_SETPOINT <= SETPOINT`.
    #[cfg(test)]
    pub const fn is_valid_voltage_hierarchy(&self) -> bool {
        self.failsafe_recover.0 <= self.warn_zone.0
            && self.warn_zone.0 < self.stop_zone.0
            && self.stop_zone.0 < self.setpoint.0
            && self.setpoint.0 <= self.volt_max.0
            && self.volt_max.0 < self.hard_red.0
            && self.hard_red.0 < self.failsafe.0
            && self.fv_default.0 >= self.setpoint.0
            && self.pps_no_ladder_clamp.0 <= self.pps_setpoint.0
            && self.pps_setpoint.0 <= self.setpoint.0
            && self.ufcs_no_ladder_clamp.0 <= self.setpoint.0
    }
}

/// Normalize a voltage sysfs reading that may be in uV (>20000) or mV (<=20000) into mV.
pub fn normalize_mv(raw: i64) -> Option<i64> {
    if raw <= 0 {
        return None;
    }
    let mv = if raw > 20_000 { raw / 1000 } else { raw };
    if (2350..=15_000).contains(&mv) {
        Some(mv)
    } else {
        None
    }
}

fn parse_fdt_u32_be(path: &Path) -> Option<u32> {
    let bytes = fs::read(path).ok()?;
    if bytes.len() >= 4 {
        Some(u32::from_be_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
    } else {
        None
    }
}

/// Returns `false` when a Device Tree node explicitly declares `status` other than
/// `""`, `"okay"`, or `"ok"` (e.g. `"disabled"`). Missing/unreadable `status` defaults to enabled.
pub(crate) fn dt_node_enabled(dir: &Path) -> bool {
    let st_path = dir.join("status");
    let Ok(bytes) = fs::read(&st_path) else {
        return true;
    };
    let s = String::from_utf8_lossy(&bytes);
    let trimmed = s.trim_matches(|c: char| matches!(c, '\0' | '\r' | '\n' | ' ' | '\t'));
    matches!(trimmed, "" | "okay" | "ok")
}

/// Checks `dt_node_enabled` on the property's parent node and every ancestor up to `dt_root`,
/// so fast-path direct DT lookups also honor disabled overlay subtrees.
pub(crate) fn dt_path_enabled(dt_root: &Path, prop_path: &Path) -> bool {
    let mut cur = prop_path.parent();
    while let Some(dir) = cur {
        if !dt_node_enabled(dir) {
            return false;
        }
        if dir == dt_root || !dir.starts_with(dt_root) {
            break;
        }
        cur = dir.parent();
    }
    true
}

fn find_dt_prop_matching<T, F: Fn(&Path) -> Option<T>>(
    dir: &Path,
    target_name: &str,
    max_depth: usize,
    parse: &F,
) -> Option<T> {
    if !dt_node_enabled(dir) {
        return None;
    }
    let direct = dir.join(target_name);
    if direct.is_file() {
        if let Some(v) = parse(&direct) {
            return Some(v);
        }
    }
    if max_depth == 0 {
        return None;
    }
    let entries = fs::read_dir(dir).ok()?;
    for entry in entries.flatten() {
        // Skip symlinks to prevent loops in sysfs/devicetree
        let ft = match entry.file_type() {
            Ok(t) => t,
            Err(_) => continue,
        };
        if ft.is_dir() {
            if let Some(v) = find_dt_prop_matching(&entry.path(), target_name, max_depth - 1, parse)
            {
                return Some(v);
            }
        }
    }
    None
}

/// Probe DT `oplus,voocphy_support` (1=ADSP, 2=AP_SINGLE_CP, 3=AP_DUAL_CP).
/// Ignores 0-byte boolean flags (e.g. `qcom,battery_charger/oplus,voocphy_support`) and falls back
/// to bounded recursive DT scan for non-standard parent/overlay paths.
pub fn probe_voocphy_support_from_dt(env: &SysEnv) -> Option<u32> {
    let parse_mode = |p: &Path| parse_fdt_u32_be(p).filter(|v| (1..=3).contains(v));
    for rel in [
        "soc/oplus,vooc/oplus,voocphy_support",
        "oplus,vooc/oplus,voocphy_support",
    ] {
        let cand = env.dt_root.join(rel);
        if cand.is_file() && dt_path_enabled(&env.dt_root, &cand) {
            if let Some(v) = parse_mode(&cand) {
                return Some(v);
            }
        }
    }
    if env.dt_root.is_dir() {
        return find_dt_prop_matching(&env.dt_root, "oplus,voocphy_support", 4, &parse_mode);
    }
    None
}

fn cached_dt_voocphy_support(env: &SysEnv) -> Option<u32> {
    let cache = env.voocphy_support_cache_file();
    if let Some(raw) = read_trimmed(&cache) {
        if let Some(v) = parse_i64_strict(&raw) {
            if (1..=3).contains(&v) {
                return Some(v as u32);
            }
        }
    }
    if let Some(v) = probe_voocphy_support_from_dt(env) {
        let _ = write_atomic(&cache, &format!("{}\n", v), 0o644, false);
        return Some(v);
    }
    None
}

/// Classify VOOCPHY architecture as `(is_ap_voocphy, known_adsp)`:
/// - DT `2 | 3` -> `(true, false)`
/// - DT `1`     -> `(false, true)` (fail-closed ADSP; runtime `svooc_stat` cannot override)
/// - DT absent  -> falls back to kernel `svooc_stat` (`curr_ok == 1 && ap_seen > 0`), with `known_adsp = false`.
pub fn detect_voocphy_mode(env: &SysEnv) -> (bool, bool) {
    if let Some(v) = cached_dt_voocphy_support(env) {
        return (v == 2 || v == 3, v == 1);
    }
    if let Some(st) = crate::control::read_svooc_stat(env) {
        if st.curr_ok && st.ap_seen > 0 {
            return (true, false);
        }
    }
    (false, false)
}

#[cfg(test)]
pub fn detect_ap_voocphy(env: &SysEnv) -> bool {
    detect_voocphy_mode(env).0
}

/// Probe DT `oplus,ufcs_charge/oplus,support_pr` boolean property (OPLUS UFCS Power-Ready engine).
/// Fail-closed: only matches an `oplus,support_pr` file directly inside an enabled `*ufcs*` DT node.
pub fn probe_ufcs_pr_from_dt(env: &SysEnv) -> bool {
    for rel in [
        "soc/oplus,ufcs_charge/oplus,support_pr",
        "oplus,ufcs_charge/oplus,support_pr",
        "soc/oplus_chg/oplus,ufcs_charge/oplus,support_pr",
    ] {
        let cand = env.dt_root.join(rel);
        if cand.is_file() && dt_path_enabled(&env.dt_root, &cand) {
            return true;
        }
    }
    if env.dt_root.is_dir() {
        let is_ufcs_pr = |p: &Path| -> Option<bool> {
            let parent = p.parent()?.file_name()?.to_str()?;
            (parent.contains("ufcs") && p.is_file()).then_some(true)
        };
        return find_dt_prop_matching(&env.dt_root, "oplus,support_pr", 5, &is_ufcs_pr)
            .unwrap_or(false);
    }
    false
}

/// Cached DT probe for `oplus,support_pr` (avoids recursive DT scans on hot WebUI polls).
pub fn detect_ufcs_pr(env: &SysEnv) -> bool {
    let cache = env.ufcs_pr_cache_file();
    if let Some(raw) = read_trimmed(&cache) {
        if raw == "1" {
            return true;
        }
        if raw == "0" {
            return false;
        }
    }
    if !env.dt_root.is_dir() {
        return false;
    }
    let present = probe_ufcs_pr_from_dt(env);
    let _ = write_atomic(&cache, if present { "1\n" } else { "0\n" }, 0o644, false);
    present
}

/// Probe authoritative 1S/2S cell series count from Device Tree `oplus,batt_num` (primary)
/// or `qcom,vbatt_num` (fallback), ignoring disabled DT nodes. Cached in `logs/.batt_num`.
pub fn probe_cell_series_from_dt(env: &SysEnv) -> Option<(u8, PathBuf)> {
    let parse_series = |p: &Path| {
        parse_fdt_u32_be(p)
            .filter(|&v| v == 1 || v == 2)
            .map(|v| (v as u8, p.to_path_buf()))
    };
    for rel in [
        "soc/pmic-glink/qcom,battery_charger/oplus,batt_num",
        "soc/qcom,pmic_glink/qcom,battery_charger/oplus,batt_num",
        "soc/oplus_chg/oplus,batt_num",
        "oplus_chg/oplus,batt_num",
    ] {
        let cand = env.dt_root.join(rel);
        if cand.is_file() && dt_path_enabled(&env.dt_root, &cand) {
            if let Some(res) = parse_series(&cand) {
                return Some(res);
            }
        }
    }
    if env.dt_root.is_dir() {
        if let Some(res) = find_dt_prop_matching(&env.dt_root, "oplus,batt_num", 6, &parse_series) {
            return Some(res);
        }
    }
    for rel in [
        "soc/pmic-glink/qcom,battery_charger/qcom,vbatt_num",
        "soc/qcom,pmic_glink/qcom,battery_charger/qcom,vbatt_num",
        "soc/oplus_chg/qcom,vbatt_num",
        "oplus_chg/qcom,vbatt_num",
    ] {
        let cand = env.dt_root.join(rel);
        if cand.is_file() && dt_path_enabled(&env.dt_root, &cand) {
            if let Some(res) = parse_series(&cand) {
                return Some(res);
            }
        }
    }
    if env.dt_root.is_dir() {
        return find_dt_prop_matching(&env.dt_root, "qcom,vbatt_num", 6, &parse_series);
    }
    None
}

/// Read-only DT charging calibration parameters used for zero-profile auto-calibration & `recon`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DtChgCal {
    pub ufcs_sw_vbat: Option<i64>,
    pub pps_sw_vbat: Option<i64>,
    pub pps_third_nh_vbat: Option<i64>,
    pub ufcs_curr_max_ma: Option<i64>,
    pub pps_curr_max_ma: Option<i64>,
    pub pps_cp_max_ma: Option<i64>,
    pub vooc_max_w: Option<i64>,
    pub over_high_temp: Option<i64>,
    pub ufcs_over_high_temp: Option<i64>,
    pub pps_over_high_temp: Option<i64>,
    pub vbus_ov_thr_mv: Option<i64>,
    pub vooc_curr_table_type: Option<u32>,
    pub soccp_support: bool,
}

impl DtChgCal {
    pub const fn has_any(&self) -> bool {
        self.ufcs_sw_vbat.is_some()
            || self.pps_sw_vbat.is_some()
            || self.pps_third_nh_vbat.is_some()
            || self.ufcs_curr_max_ma.is_some()
            || self.pps_curr_max_ma.is_some()
            || self.pps_cp_max_ma.is_some()
            || self.vooc_max_w.is_some()
            || self.over_high_temp.is_some()
            || self.ufcs_over_high_temp.is_some()
            || self.pps_over_high_temp.is_some()
            || self.vbus_ov_thr_mv.is_some()
            || self.vooc_curr_table_type.is_some()
            || self.soccp_support
    }
}

fn read_dt_battery_type(env: &SysEnv) -> Option<String> {
    let raw = read_trimmed(&env.batt_dir.join("battery_type"))?;
    let s = raw.trim();
    if s.is_empty()
        || s == "."
        || s == ".."
        || s.contains('/')
        || s.contains('\\')
        || s.contains('\0')
    {
        return None;
    }
    Some(s.to_string())
}

fn probe_dt_node_prop<T, F: Fn(&Path) -> Option<T>>(
    dt_root: &Path,
    node_rels: &[&str],
    btype: Option<&str>,
    prop_rel: &str,
    parse: &F,
) -> Option<T> {
    if let Some(bt) = btype {
        for node_rel in node_rels {
            let cand = dt_root.join(node_rel).join(bt).join(prop_rel);
            if cand.is_file() && dt_path_enabled(dt_root, &cand) {
                if let Some(v) = parse(&cand) {
                    return Some(v);
                }
            }
        }
    }
    for node_rel in node_rels {
        let cand = dt_root.join(node_rel).join(prop_rel);
        if cand.is_file() && dt_path_enabled(dt_root, &cand) {
            if let Some(v) = parse(&cand) {
                return Some(v);
            }
        }
    }
    None
}

fn parse_fdt_u32_be_vec(path: &Path) -> Option<Vec<u32>> {
    let bytes = fs::read(path).ok()?;
    if bytes.len() < 4 || bytes.len() % 4 != 0 || bytes.len() > 8192 {
        return None;
    }
    let mut out = Vec::with_capacity(bytes.len() / 4);
    for chunk in bytes.chunks_exact(4) {
        out.push(u32::from_be_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]));
    }
    Some(out)
}

struct DtU32Query<'a> {
    node_rels: &'a [&'a str],
    prop_name: &'a str,
    min_val: i64,
    max_val: i64,
    parent_filter: Option<fn(&Path) -> bool>,
}

fn probe_dt_u32_with_btype(env: &SysEnv, btype: Option<&str>, q: &DtU32Query<'_>) -> Option<i64> {
    let parse_in_range = |p: &Path| -> Option<i64> {
        if let Some(f) = q.parent_filter {
            if !f(p) {
                return None;
            }
        }
        let v = parse_fdt_u32_be(p)? as i64;
        (q.min_val..=q.max_val).contains(&v).then_some(v)
    };
    if let Some(v) = probe_dt_node_prop(&env.dt_root, q.node_rels, btype, q.prop_name, &parse_in_range)
    {
        return Some(v);
    }
    if env.dt_root.is_dir() {
        return find_dt_prop_matching(&env.dt_root, q.prop_name, 5, &parse_in_range);
    }
    None
}

fn is_ufcs_dt_prop(p: &Path) -> bool {
    let parent = p
        .parent()
        .and_then(|d| d.file_name())
        .and_then(|n| n.to_str())
        .unwrap_or("");
    if parent.contains("pps") {
        return false;
    }
    if parent.contains("ufcs") {
        return true;
    }
    let grand = p
        .parent()
        .and_then(|d| d.parent())
        .and_then(|d| d.file_name())
        .and_then(|n| n.to_str())
        .unwrap_or("");
    grand.contains("ufcs") && !grand.contains("pps")
}

fn is_pps_dt_prop(p: &Path) -> bool {
    let parent = p
        .parent()
        .and_then(|d| d.file_name())
        .and_then(|n| n.to_str())
        .unwrap_or("");
    if parent.contains("ufcs") {
        return false;
    }
    if parent.contains("pps") {
        return true;
    }
    let grand = p
        .parent()
        .and_then(|d| d.parent())
        .and_then(|d| d.file_name())
        .and_then(|n| n.to_str())
        .unwrap_or("");
    grand.contains("pps") && !grand.contains("ufcs")
}

fn path_has_ancestor_named(p: &Path, target: &str) -> bool {
    p.ancestors()
        .skip(1)
        .take(4)
        .any(|a| a.file_name().and_then(|n| n.to_str()) == Some(target))
}

fn parse_pps_third_nh_last_vbat(p: &Path) -> Option<i64> {
    if !path_has_ancestor_named(p, "pps_charge_third_strategy") {
        return None;
    }
    let arr = parse_fdt_u32_be_vec(p)?;
    if arr.len() < 5 || arr.len() % 5 != 0 {
        return None;
    }
    let last_vbat = arr[arr.len() - 4] as i64;
    (4200..=4650).contains(&last_vbat).then_some(last_vbat)
}

fn parse_temp_range_tail(p: &Path) -> Option<i64> {
    let arr = parse_fdt_u32_be_vec(p)?;
    if arr.len() < 3 {
        return None;
    }
    let hi = *arr.last()? as i64;
    (480..=560).contains(&hi).then_some(hi)
}

fn parse_ufcs_strategy_over_high_temp(p: &Path) -> Option<i64> {
    let parent = p.parent()?.file_name()?.to_str()?;
    if !matches!(
        parent,
        "ufcs_charge_third_strategy" | "ufcs_charge_oplus_strategy"
    ) {
        return None;
    }
    parse_temp_range_tail(p)
}

fn parse_pps_strategy_over_high_temp(p: &Path) -> Option<i64> {
    let parent = p.parent()?.file_name()?.to_str()?;
    if !matches!(
        parent,
        "pps_charge_third_strategy" | "pps_charge_oplus_strategy"
    ) {
        return None;
    }
    parse_temp_range_tail(p)
}

fn parse_vbus_ov_thr_mv(p: &Path) -> Option<i64> {
    parse_fdt_u32_be_vec(p)?
        .into_iter()
        .map(|v| v as i64)
        .filter(|&v| (9500..=22_000).contains(&v))
        .min()
}

fn probe_soccp_support_from_dt(dt_root: &Path) -> bool {
    for rel in [
        "soc/pmic-glink/qcom,battery_charger/oplus,soccp_support",
        "soc/qcom,pmic_glink/qcom,battery_charger/oplus,soccp_support",
        "soc/oplus_chg/oplus,soccp_support",
    ] {
        let cand = dt_root.join(rel);
        if cand.is_file() && dt_path_enabled(dt_root, &cand) {
            return true;
        }
    }
    find_dt_prop_matching(dt_root, "oplus,soccp_support", 5, &|p: &Path| {
        p.is_file().then_some(true)
    })
    .unwrap_or(false)
}

fn collect_cp_input_max_by_phandle(
    dir: &Path,
    targets: &[u32],
    max_depth: usize,
    matched: &mut Vec<u32>,
    sum_ma: &mut i64,
) {
    if !dt_node_enabled(dir) || matched.len() >= targets.len() {
        return;
    }
    let ph = parse_fdt_u32_be(&dir.join("phandle"))
        .or_else(|| parse_fdt_u32_be(&dir.join("linux,phandle")));
    if let Some(ph) = ph {
        if targets.contains(&ph) && !matched.contains(&ph) {
            if let Some(vals) = parse_fdt_u32_be_vec(&dir.join("oplus,input_curr_max_ma")) {
                let node_sum: i64 = vals
                    .into_iter()
                    .map(|v| v as i64)
                    .filter(|&v| (500..=20_000).contains(&v))
                    .sum();
                if node_sum > 0 {
                    *sum_ma = sum_ma.saturating_add(node_sum);
                    matched.push(ph);
                }
            }
        }
    }
    if max_depth == 0 || matched.len() >= targets.len() {
        return;
    }
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        if entry.file_type().is_ok_and(|t| t.is_dir()) {
            collect_cp_input_max_by_phandle(
                &entry.path(),
                targets,
                max_depth - 1,
                matched,
                sum_ma,
            );
            if matched.len() >= targets.len() {
                break;
            }
        }
    }
}

/// Probe total DT `oplus,input_curr_max_ma` (mA) of the `virtual_cp` node(s) referenced by
/// an enabled `oplus,pps_charge/oplus,cp_ic` phandle list.
fn probe_pps_cp_max_ma(dt_root: &Path) -> Option<i64> {
    let parse_cp_phandles = |p: &Path| -> Option<Vec<u32>> {
        if !is_pps_dt_prop(p) {
            return None;
        }
        let mut phs: Vec<u32> = parse_fdt_u32_be_vec(p)?
            .into_iter()
            .filter(|&v| v != 0 && v != u32::MAX)
            .collect();
        phs.sort_unstable();
        phs.dedup();
        (!phs.is_empty()).then_some(phs)
    };
    let mut phandles = None;
    for rel in [
        "soc/oplus,pps_charge/oplus,cp_ic",
        "oplus,pps_charge/oplus,cp_ic",
        "soc/oplus_chg/oplus,pps_charge/oplus,cp_ic",
    ] {
        let cand = dt_root.join(rel);
        if cand.is_file() && dt_path_enabled(dt_root, &cand) {
            if let Some(phs) = parse_cp_phandles(&cand) {
                phandles = Some(phs);
                break;
            }
        }
    }
    if phandles.is_none() {
        phandles = find_dt_prop_matching(dt_root, "oplus,cp_ic", 5, &parse_cp_phandles);
    }
    let targets = phandles?;
    let mut matched = Vec::with_capacity(targets.len());
    let mut sum_ma = 0i64;
    collect_cp_input_max_by_phandle(dt_root, &targets, 5, &mut matched, &mut sum_ma);
    (1000..=30_000).contains(&sum_ma).then_some(sum_ma)
}

/// Probe DT stock charging voltage, current, rated SVOOC power, VBUS OVP, VOOC current table
/// type, SOCCP presence & per-protocol OVER_HIGH thresholds (enabled nodes only, honoring
/// `<battery_type>` child overrides mirroring OEM `oplus_get_node_by_type`).
pub fn probe_dt_chg_cal(env: &SysEnv) -> DtChgCal {
    if !env.dt_root.is_dir() {
        return DtChgCal::default();
    }
    let btype_owned = read_dt_battery_type(env);
    let btype = btype_owned.as_deref();

    const UFCS_NODES: &[&str] = &[
        "soc/oplus,ufcs_charge",
        "oplus,ufcs_charge",
        "soc/oplus_chg/oplus,ufcs_charge",
    ];
    const PPS_NODES: &[&str] = &[
        "soc/oplus,pps_charge",
        "oplus,pps_charge",
        "soc/oplus_chg/oplus,pps_charge",
    ];
    const VOOC_NODES: &[&str] = &[
        "soc/oplus,vooc",
        "oplus,vooc",
        "soc/oplus_chg",
        "soc/oplus,chg_comm",
    ];
    const WIRED_NODES: &[&str] = &[
        "soc/oplus,wired",
        "oplus,wired",
        "soc/oplus_chg/oplus,wired",
    ];

    let ufcs_sw_vbat = probe_dt_u32_with_btype(
        env,
        btype,
        &DtU32Query {
            node_rels: UFCS_NODES,
            prop_name: "oplus,ufcs_full_normal_sw_vbat",
            min_val: 4200,
            max_val: 4650,
            parent_filter: None,
        },
    );
    let pps_sw_vbat = probe_dt_u32_with_btype(
        env,
        btype,
        &DtU32Query {
            node_rels: PPS_NODES,
            prop_name: "oplus,pps_full_normal_sw_vbat_third",
            min_val: 4200,
            max_val: 4650,
            parent_filter: None,
        },
    )
    .or_else(|| {
        probe_dt_u32_with_btype(
            env,
            btype,
            &DtU32Query {
                node_rels: PPS_NODES,
                prop_name: "oplus,pps_full_normal_sw_vbat",
                min_val: 4200,
                max_val: 4650,
                parent_filter: None,
            },
        )
    });

    let pps_third_nh_vbat = probe_dt_node_prop(
        &env.dt_root,
        PPS_NODES,
        btype,
        "pps_charge_third_strategy/strategy_soc_range_min/strategy_temp_normal_high",
        &parse_pps_third_nh_last_vbat,
    )
    .or_else(|| {
        find_dt_prop_matching(
            &env.dt_root,
            "strategy_temp_normal_high",
            6,
            &parse_pps_third_nh_last_vbat,
        )
    });

    let ufcs_curr_max_ma = probe_dt_u32_with_btype(
        env,
        btype,
        &DtU32Query {
            node_rels: UFCS_NODES,
            prop_name: "oplus,curr_max_ma",
            min_val: 2000,
            max_val: 15_000,
            parent_filter: Some(is_ufcs_dt_prop),
        },
    );
    let pps_curr_max_ma = probe_dt_u32_with_btype(
        env,
        btype,
        &DtU32Query {
            node_rels: PPS_NODES,
            prop_name: "oplus,curr_max_ma",
            min_val: 2000,
            max_val: 10_000,
            parent_filter: Some(is_pps_dt_prop),
        },
    );
    let vooc_max_w = probe_dt_u32_with_btype(
        env,
        btype,
        &DtU32Query {
            node_rels: VOOC_NODES,
            prop_name: "oplus,vooc_power_max_w",
            min_val: 15,
            max_val: 300,
            parent_filter: None,
        },
    );
    let vooc_curr_table_type = probe_dt_u32_with_btype(
        env,
        btype,
        &DtU32Query {
            node_rels: &["soc/oplus,vooc", "oplus,vooc", "soc/oplus_chg/oplus,vooc"],
            prop_name: "oplus,vooc_curr_table_type",
            min_val: 1,
            max_val: 4,
            parent_filter: None,
        },
    )
    .map(|v| v as u32);

    let vbus_ov_thr_mv = probe_dt_node_prop(
        &env.dt_root,
        WIRED_NODES,
        btype,
        "oplus_spec,vbus_ov_thr_mv",
        &parse_vbus_ov_thr_mv,
    )
    .or_else(|| {
        find_dt_prop_matching(
            &env.dt_root,
            "oplus_spec,vbus_ov_thr_mv",
            5,
            &parse_vbus_ov_thr_mv,
        )
    });

    // Probe per-protocol OVER_HIGH (`<battery_type>` child beats parent per strategy; take
    // conservative minimum across third/oplus strategies and across UFCS vs PPS for `over_high_temp`).
    let mut ufcs_over_high_temp: Option<i64> = None;
    for strat in [
        "ufcs_charge_third_strategy/oplus,temp_range",
        "ufcs_charge_oplus_strategy/oplus,temp_range",
    ] {
        if let Some(v) = probe_dt_node_prop(
            &env.dt_root,
            UFCS_NODES,
            btype,
            strat,
            &parse_ufcs_strategy_over_high_temp,
        ) {
            ufcs_over_high_temp = Some(ufcs_over_high_temp.map_or(v, |prev| prev.min(v)));
        }
    }
    if ufcs_over_high_temp.is_none() {
        ufcs_over_high_temp = find_dt_prop_matching(
            &env.dt_root,
            "oplus,temp_range",
            6,
            &parse_ufcs_strategy_over_high_temp,
        );
    }

    let mut pps_over_high_temp: Option<i64> = None;
    for strat in [
        "pps_charge_third_strategy/oplus,temp_range",
        "pps_charge_oplus_strategy/oplus,temp_range",
    ] {
        if let Some(v) = probe_dt_node_prop(
            &env.dt_root,
            PPS_NODES,
            btype,
            strat,
            &parse_pps_strategy_over_high_temp,
        ) {
            pps_over_high_temp = Some(pps_over_high_temp.map_or(v, |prev| prev.min(v)));
        }
    }
    if pps_over_high_temp.is_none() {
        pps_over_high_temp = find_dt_prop_matching(
            &env.dt_root,
            "oplus,temp_range",
            6,
            &parse_pps_strategy_over_high_temp,
        );
    }

    let over_high_temp = match (ufcs_over_high_temp, pps_over_high_temp) {
        (Some(u), Some(p)) => Some(u.min(p)),
        (Some(u), None) => Some(u),
        (None, Some(p)) => Some(p),
        (None, None) => None,
    };

    let pps_cp_max_ma = probe_pps_cp_max_ma(&env.dt_root);
    let soccp_support = probe_soccp_support_from_dt(&env.dt_root);

    DtChgCal {
        ufcs_sw_vbat,
        pps_sw_vbat,
        pps_third_nh_vbat,
        ufcs_curr_max_ma,
        pps_curr_max_ma,
        pps_cp_max_ma,
        vooc_max_w,
        over_high_temp,
        ufcs_over_high_temp,
        pps_over_high_temp,
        vbus_ov_thr_mv,
        vooc_curr_table_type,
        soccp_support,
    }
}

fn parse_dt_chg_cal_cache(raw: &str) -> Option<DtChgCal> {
    let mut cal = DtChgCal::default();
    let mut seen_any_key = false;
    let mut seen_pps_cp_key = false;
    let mut seen_vbus_ov_key = false;
    for tok in raw.split_whitespace() {
        let Some((k, v)) = tok.split_once('=') else {
            continue;
        };
        let Some(n) = parse_i64_strict(v) else {
            continue;
        };
        match k {
            "ufcs_sw" => {
                seen_any_key = true;
                if (4200..=4650).contains(&n) {
                    cal.ufcs_sw_vbat = Some(n);
                }
            }
            "pps_sw" => {
                seen_any_key = true;
                if (4200..=4650).contains(&n) {
                    cal.pps_sw_vbat = Some(n);
                }
            }
            "pps_nh" => {
                seen_any_key = true;
                if (4200..=4650).contains(&n) {
                    cal.pps_third_nh_vbat = Some(n);
                }
            }
            "ufcs_ma" => {
                seen_any_key = true;
                if (2000..=15_000).contains(&n) {
                    cal.ufcs_curr_max_ma = Some(n);
                }
            }
            "pps_ma" => {
                seen_any_key = true;
                if (2000..=10_000).contains(&n) {
                    cal.pps_curr_max_ma = Some(n);
                }
            }
            "pps_cp_ma" => {
                seen_any_key = true;
                seen_pps_cp_key = true;
                if (1000..=30_000).contains(&n) {
                    cal.pps_cp_max_ma = Some(n);
                }
            }
            "vooc_w" => {
                seen_any_key = true;
                if (15..=300).contains(&n) {
                    cal.vooc_max_w = Some(n);
                }
            }
            "over_hi" => {
                seen_any_key = true;
                if (480..=560).contains(&n) {
                    cal.over_high_temp = Some(n);
                }
            }
            "ufcs_hi" => {
                seen_any_key = true;
                if (480..=560).contains(&n) {
                    cal.ufcs_over_high_temp = Some(n);
                }
            }
            "pps_hi" => {
                seen_any_key = true;
                if (480..=560).contains(&n) {
                    cal.pps_over_high_temp = Some(n);
                }
            }
            "vbus_ov" => {
                seen_any_key = true;
                seen_vbus_ov_key = true;
                if (9500..=22_000).contains(&n) {
                    cal.vbus_ov_thr_mv = Some(n);
                }
            }
            "vooc_tbl" => {
                seen_any_key = true;
                if (1..=4).contains(&n) {
                    cal.vooc_curr_table_type = Some(n as u32);
                }
            }
            "soccp" => {
                seen_any_key = true;
                cal.soccp_support = n == 1;
            }
            _ => {}
        }
    }
    (seen_any_key && seen_pps_cp_key && seen_vbus_ov_key).then_some(cal)
}

fn cached_dt_chg_cal(env: &SysEnv) -> DtChgCal {
    let cache = env.dt_chg_fv_cache_file();
    if let Some(raw) = read_trimmed(&cache) {
        if let Some(cal) = parse_dt_chg_cal_cache(&raw) {
            return cal;
        }
    }
    if !env.dt_root.is_dir() {
        return DtChgCal::default();
    }
    let cal = probe_dt_chg_cal(env);
    let line = format!(
        "ufcs_sw={} pps_sw={} pps_nh={} ufcs_ma={} pps_ma={} pps_cp_ma={} vooc_w={} over_hi={} ufcs_hi={} pps_hi={} vbus_ov={} vooc_tbl={} soccp={}\n",
        cal.ufcs_sw_vbat.unwrap_or(0),
        cal.pps_sw_vbat.unwrap_or(0),
        cal.pps_third_nh_vbat.unwrap_or(0),
        cal.ufcs_curr_max_ma.unwrap_or(0),
        cal.pps_curr_max_ma.unwrap_or(0),
        cal.pps_cp_max_ma.unwrap_or(0),
        cal.vooc_max_w.unwrap_or(0),
        cal.over_high_temp.unwrap_or(0),
        cal.ufcs_over_high_temp.unwrap_or(0),
        cal.pps_over_high_temp.unwrap_or(0),
        cal.vbus_ov_thr_mv.unwrap_or(0),
        cal.vooc_curr_table_type.unwrap_or(0),
        u8::from(cal.soccp_support)
    );
    let _ = write_atomic(&cache, &line, 0o644, false);
    cal
}

fn cached_dt_cell_series(env: &SysEnv) -> Option<u8> {
    let cache = env.batt_num_cache_file();
    if let Some(s) = read_trimmed(&cache) {
        if s == "1" {
            return Some(1);
        }
        if s == "2" {
            return Some(2);
        }
    }
    if let Some((series, _)) = probe_cell_series_from_dt(env) {
        let _ = write_atomic(&cache, &format!("{}\n", series), 0o644, false);
        return Some(series);
    }
    None
}

/// Infer 2S topology from `power_supply/battery/voltage_max_design` ONLY when explicitly >= 6000mV.
/// Note: on Oplus `oplus_chg_v2` devices, `power_supply/battery/voltage_max` mirrors instantaneous
/// single-cell `vbat_max` (~4.4-4.5V even on 2S packs), so it MUST NOT be used to infer 1S.
pub fn probe_cell_series_from_ps(ps_batt_dir: &Path) -> Option<(u8, i64)> {
    if let Some(s) = read_trimmed(&ps_batt_dir.join("voltage_max_design")) {
        if let Some(raw) = parse_i64_strict(&s) {
            if let Some(mv) = normalize_mv(raw) {
                if mv >= 6000 {
                    return Some((2, mv));
                } else if (3500..=5500).contains(&mv) {
                    return Some((1, mv));
                }
            }
        }
    }
    None
}

/// Read factory single-cell CV voltage (mV) from battery_log `fv_mv` or `constant_charge_voltage_max`.
/// Intentionally skips `voltage_max` because Oplus uses it for live single-cell `vbat_max`.
pub fn probe_factory_fv_mv(env: &SysEnv) -> Option<i64> {
    if let Some(blog) = read_battery_log(env) {
        if (4200..=4700).contains(&blog.fv_mv) {
            return Some(blog.fv_mv);
        }
    }
    for name in &["constant_charge_voltage_max", "voltage_max_design"] {
        if let Some(s) = read_trimmed(&env.ps_batt_dir.join(name)) {
            if let Some(raw) = parse_i64_strict(&s) {
                if let Some(mv) = normalize_mv(raw) {
                    let cell_mv = if mv >= 6000 { mv / 2 } else { mv };
                    if (4200..=4700).contains(&cell_mv) {
                        return Some(cell_mv);
                    }
                }
            }
        }
    }
    None
}

fn read_prop(key: &str) -> String {
    Command::new(find_cmd("getprop"))
        .arg(key)
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .unwrap_or_default()
}

/// Detect SoC vendor (cached in logs/.soc_vendor so hot WebUI polls do 0 forks).
pub fn detect_soc_vendor(env: &SysEnv) -> SocVendor {
    if let Ok(v) = std::env::var("CVCHG_SOC_VENDOR") {
        let parsed = SocVendor::from_str_loose(&v);
        if parsed != SocVendor::Unknown {
            return parsed;
        }
    }
    let cache_file = env.soc_vendor_cache_file();
    if let Some(cached) = read_trimmed(&cache_file) {
        let parsed = SocVendor::from_str_loose(&cached);
        if parsed != SocVendor::Unknown {
            return parsed;
        }
    }
    for prop in &[
        "ro.board.platform",
        "ro.hardware",
        "ro.soc.manufacturer",
        "ro.soc.model",
    ] {
        let val = read_prop(prop);
        let parsed = SocVendor::from_str_loose(&val);
        if parsed != SocVendor::Unknown {
            let _ = write_atomic(&cache_file, &format!("{}\n", parsed.as_str()), 0o644, false);
            return parsed;
        }
    }
    if let Some(fam) = read_trimmed(Path::new("/sys/devices/soc0/family")) {
        let parsed = SocVendor::from_str_loose(&fam);
        if parsed != SocVendor::Unknown {
            let _ = write_atomic(&cache_file, &format!("{}\n", parsed.as_str()), 0o644, false);
            return parsed;
        }
    }
    SocVendor::Unknown
}

/// Parse a canonical GKI KMI key from `/proc/sys/kernel/osrelease` (`uname -r`).
///
/// Examples:
/// - `6.6.118-android15-8-gb1422e39c313-abogki552867473-4k` -> `Some("6.6-android15-8-4k")`
/// - `6.12.69-android16-6-o-gd49c9d7602d2-4k`               -> `Some("6.12-android16-6-4k")`
/// - `6.12.38-android16-5-g...-4k`                          -> `Some("6.12-android16-5-4k")`
/// - `6.1.141-android14-11-o-g...`                          -> `Some("6.1-android14-11-4k")`
/// - `6.18.21-android17-5-gf957accaf563-ab15926176-4k`      -> `Some("6.18-android17-5-4k")`
/// - `6.12.69-android16-6-g...-16k`                         -> `Some("6.12-android16-6-16k")`
pub fn parse_kmi_key(osrelease: &str) -> Option<String> {
    let rel = osrelease.trim();
    if rel.is_empty() {
        return None;
    }
    let parts: Vec<&str> = rel.split('-').collect();
    if parts.is_empty() {
        return None;
    }
    let ver_parts: Vec<&str> = parts[0].split('.').collect();
    if ver_parts.len() < 2 {
        return None;
    }
    let major: u32 = ver_parts[0].parse().ok()?;
    let minor: u32 = ver_parts[1].parse().ok()?;

    let page_suffix = if rel.ends_with("-16k") || rel.contains("-16k-") {
        "16k"
    } else {
        "4k"
    };

    // Find android<N>-<KMI_GEN> tokens
    for i in 1..parts.len() {
        let tok = parts[i];
        if let Some(rest) = tok.strip_prefix("android") {
            if !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()) {
                if let Some(gen_tok) = parts.get(i + 1) {
                    if !gen_tok.is_empty() && gen_tok.bytes().all(|b| b.is_ascii_digit()) {
                        return Some(format!(
                            "{}.{}-{}-{}-{}",
                            major, minor, tok, gen_tok, page_suffix
                        ));
                    }
                }
            }
        }
    }
    None
}

/// Extract major.minor (e.g. (6, 6) or (6, 12)) from a kernel release string or vermagic string.
pub fn parse_kernel_major_minor(s: &str) -> Option<(u32, u32)> {
    let first = s.trim().split([' ', '-']).next()?;
    let mut it = first.split('.');
    let maj: u32 = it.next()?.parse().ok()?;
    let min: u32 = it.next()?.parse().ok()?;
    Some((maj, min))
}

/// Read the `vermagic=...` entry from a `.ko` file's `.modinfo` section (pure Rust ELF64, zero unsafe).
pub fn read_ko_vermagic(ko_path: &Path) -> Option<String> {
    let data = fs::read(ko_path).ok()?;
    let sec = find_elf64_section(&data, ".modinfo")?;
    for entry in sec.split(|&b| b == 0) {
        if let Some(rest) = entry.strip_prefix(b"vermagic=") {
            return Some(String::from_utf8_lossy(rest).into_owned());
        }
    }
    None
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum KoSelection {
    MatchedKmi {
        path: PathBuf,
        kmi: String,
    },
    LegacyFallback {
        path: PathBuf,
    },
    /// Custom/third-party kernel whose `uname -r` carries no GKI `android<N>-<GEN>` token,
    /// matched to `bin/ko/<kmi>.ko` by the module's own `vermagic` (major.minor + page-size
    /// suffix) instead of by the kernel release name.
    VermagicFallback {
        path: PathBuf,
        kmi: String,
    },
    MajorMismatch {
        path: PathBuf,
        ko_ver: String,
        kernel_ver: String,
    },
    NoneAvailable {
        kmi: Option<String>,
    },
}

/// Page-size suffix of a `.ko` filename stem or `uname -r` string (`16k` vs default `4k`).
fn page_size_suffix(s: &str) -> &'static str {
    if s.contains("-16k") {
        "16k"
    } else {
        "4k"
    }
}

/// Full `major.minor.patch` triple of a kernel release / vermagic release token.
fn parse_kernel_triple(s: &str) -> Option<(u32, u32, u32)> {
    let first = s.trim().split([' ', '-']).next()?;
    let mut it = first.split('.');
    let maj: u32 = it.next()?.parse().ok()?;
    let min: u32 = it.next()?.parse().ok()?;
    let patch: u32 = it.next()?.parse().ok()?;
    Some((maj, min, patch))
}

/// Match a custom-kernel `osrelease` (no GKI `android<N>-<GEN>` token) against the bundled
/// `bin/ko/*.ko` modules by their own `vermagic`: the module must be built for the same
/// major.minor **and** page size as the running kernel, then ranked by how closely its
/// release matches (exact release > same major.minor.patch > same major.minor only).
/// Returns `None` when nothing matches (callers keep userspace-only degradation) or when
/// several modules tie at the best rank, so we never guess between ambiguous candidates.
fn select_ko_by_vermagic(mod_dir: &Path, osrelease: &str) -> Option<(PathBuf, String)> {
    let kern_mm = parse_kernel_major_minor(osrelease)?;
    let kern_triple = parse_kernel_triple(osrelease);
    let kern_page = page_size_suffix(osrelease);
    let entries = fs::read_dir(mod_dir.join("bin/ko")).ok()?;
    let mut best: Option<(PathBuf, String)> = None;
    let mut best_score = 0u8;
    let mut tied = false;
    for entry in entries.flatten() {
        let path = entry.path();
        if path.extension().and_then(|s| s.to_str()) != Some("ko") {
            continue;
        }
        let stem = match path.file_stem().and_then(|s| s.to_str()) {
            Some(s) => s.to_string(),
            None => continue,
        };
        // The bundled file name carries the GKI page-size suffix explicitly; fall back to
        // the module's own vermagic when a hand-built file omits it.
        let vm = match read_ko_vermagic(&path) {
            Some(v) => v,
            None => continue,
        };
        let vm_release = vm.split_whitespace().next().unwrap_or("");
        if parse_kernel_major_minor(vm_release) != Some(kern_mm) {
            continue;
        }
        let page = if page_size_suffix(&stem) == "16k" || page_size_suffix(&vm) == "16k" {
            "16k"
        } else {
            "4k"
        };
        if page != kern_page {
            continue;
        }
        let score = if vm_release == osrelease.trim() {
            3
        } else if kern_triple.is_some() && parse_kernel_triple(vm_release) == kern_triple {
            2
        } else {
            1
        };
        if score > best_score {
            best_score = score;
            best = Some((path, stem));
            tied = false;
        } else if score == best_score {
            tied = true;
        }
    }
    if tied {
        return None;
    }
    best
}

/// Select the safest `.ko` to load for `osrelease`:
/// 1. Prefer `bin/ko/<kmi>.ko` when the kernel's GKI KMI matches exactly;
/// 2. For custom kernels without a GKI KMI token, match `bin/ko/*.ko` by `vermagic`
///    (major.minor + page size);
/// 3. Fall back to legacy `bin/cvchg.ko` ONLY if its major.minor matches the running kernel
///    (prevents cross-major insmod such as 6.6 `.ko` on a 6.12 phone).
pub fn select_ko_for_kernel(mod_dir: &Path, osrelease: &str) -> KoSelection {
    let kmi = parse_kmi_key(osrelease);
    if let Some(ref k) = kmi {
        let cand = mod_dir.join("bin/ko").join(format!("{}.ko", k));
        if cand.is_file() {
            return KoSelection::MatchedKmi {
                path: cand,
                kmi: k.clone(),
            };
        }
    } else if let Some((path, matched_kmi)) = select_ko_by_vermagic(mod_dir, osrelease) {
        return KoSelection::VermagicFallback {
            path,
            kmi: matched_kmi,
        };
    }

    let legacy = mod_dir.join("bin/cvchg.ko");
    if legacy.is_file() {
        if let (Some(ko_vm), Some(kern_mm)) = (
            read_ko_vermagic(&legacy),
            parse_kernel_major_minor(osrelease),
        ) {
            if let Some(ko_mm) = parse_kernel_major_minor(&ko_vm) {
                if ko_mm != kern_mm {
                    return KoSelection::MajorMismatch {
                        path: legacy,
                        ko_ver: format!("{}.{}", ko_mm.0, ko_mm.1),
                        kernel_ver: format!("{}.{}", kern_mm.0, kern_mm.1),
                    };
                }
            }
        }
        return KoSelection::LegacyFallback { path: legacy };
    }

    KoSelection::NoneAvailable { kmi }
}

/// Fail-closed platform check: verify core Oplus votables exist before daemon takes over.
pub fn check_platform_support(env: &SysEnv) -> Result<(), String> {
    PlatformCaps::probe(env).check_support(&env.vot_dir)
}

// ============================================================================
// Pure-Rust ELF64 Inspector (zero unsafe, zero external crates) for `cvchg recon`
// ============================================================================

fn read_u16_le(data: &[u8], off: usize) -> Option<u16> {
    let b: [u8; 2] = data.get(off..off + 2)?.try_into().ok()?;
    Some(u16::from_le_bytes(b))
}

fn read_u32_le(data: &[u8], off: usize) -> Option<u32> {
    let b: [u8; 4] = data.get(off..off + 4)?.try_into().ok()?;
    Some(u32::from_le_bytes(b))
}

fn read_u64_le(data: &[u8], off: usize) -> Option<u64> {
    let b: [u8; 8] = data.get(off..off + 8)?.try_into().ok()?;
    Some(u64::from_le_bytes(b))
}

fn cstr_at(blob: &[u8], off: usize) -> Option<&str> {
    let slice = blob.get(off..)?;
    let end = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
    std::str::from_utf8(&slice[..end]).ok()
}

/// Locate a named ELF64 little-endian section slice.
pub fn find_elf64_section<'a>(data: &'a [u8], target: &str) -> Option<&'a [u8]> {
    if data.len() < 64 || &data[0..4] != b"\x7fELF" || data[4] != 2 || data[5] != 1 {
        return None;
    }
    let e_shoff = read_u64_le(data, 0x28)? as usize;
    let e_shentsize = read_u16_le(data, 0x3A)? as usize;
    let e_shnum = read_u16_le(data, 0x3C)? as usize;
    let e_shstrndx = read_u16_le(data, 0x3E)? as usize;
    if e_shentsize < 64 || e_shnum == 0 || e_shstrndx >= e_shnum {
        return None;
    }

    let shstr_hdr = e_shoff.checked_add(e_shstrndx.checked_mul(e_shentsize)?)?;
    let shstr_off = read_u64_le(data, shstr_hdr + 0x18)? as usize;
    let shstr_sz = read_u64_le(data, shstr_hdr + 0x20)? as usize;
    let shstr = data.get(shstr_off..shstr_off.checked_add(shstr_sz)?)?;

    for i in 0..e_shnum {
        let hdr = e_shoff.checked_add(i.checked_mul(e_shentsize)?)?;
        let sh_name = read_u32_le(data, hdr)? as usize;
        if cstr_at(shstr, sh_name) == Some(target) {
            let off = read_u64_le(data, hdr + 0x18)? as usize;
            let sz = read_u64_le(data, hdr + 0x20)? as usize;
            return data.get(off..off.checked_add(sz)?);
        }
    }
    None
}

/// Parse classic `__versions` (64-byte records: u64 crc + 56-byte NUL-terminated name)
/// and Linux 6.12+ `__version_ext_crcs` + `__version_ext_names` from an ELF64 `.ko`.
pub fn parse_ko_modversions(data: &[u8]) -> Vec<(String, u32)> {
    let mut out = Vec::new();
    if let Some(sec) = find_elf64_section(data, "__versions") {
        let mut off = 0usize;
        while off + 64 <= sec.len() {
            if let Some(crc64) = read_u64_le(sec, off) {
                let name_bytes = &sec[off + 8..off + 64];
                let end = name_bytes
                    .iter()
                    .position(|&b| b == 0)
                    .unwrap_or(name_bytes.len());
                if let Ok(name) = std::str::from_utf8(&name_bytes[..end]) {
                    if !name.is_empty() && crc64 != 0 {
                        out.push((name.to_string(), (crc64 & 0xffff_ffff) as u32));
                    }
                }
            }
            off += 64;
        }
    }
    // Extended modversions (CONFIG_EXTENDED_MODVERSIONS on Linux 6.12+)
    if let (Some(crcs), Some(names)) = (
        find_elf64_section(data, "__version_ext_crcs"),
        find_elf64_section(data, "__version_ext_names"),
    ) {
        let mut idx = 0usize;
        for name_bytes in names.split(|&b| b == 0) {
            if name_bytes.is_empty() {
                continue;
            }
            if let Some(crc) = read_u32_le(crcs, idx * 4) {
                if let Ok(name) = std::str::from_utf8(name_bytes) {
                    if crc != 0 {
                        out.push((name.to_string(), crc));
                    }
                }
            }
            idx += 1;
        }
    }
    out
}

/// Required GKI symbols imported by `src/cvchg.c`.
pub const REQUIRED_GKI_SYMS: &[&str] = &[
    "module_layout",
    "_printk",
    "memset",
    "memcpy",
    "register_kprobe",
    "unregister_kprobe",
    "__stack_chk_fail",
    "alt_cb_patch_nops",
    "kstrtoint",
    "param_ops_bool",
    "param_ops_int",
];

/// Kprobe target symbols in `oplus_chg_v2.ko`.
pub const OPLUS_CHG_V2_SYMS: &[&str] = &[
    "vote",
    "puc_strategy_get_data",
    "puc2_strategy_register",
    "oplus_ufcs_monitor_work",
    "oplus_pps_monitor_work",
    "oplus_ufcs_gauge_update_work",
    "oplus_pps_charge_allow_check",
    "oplus_chg_adsp_ufcs_pdo_set",
    "oplus_voocphy_set_fastchg_current",
    "oplus_voocphy_set_txbuff",
    "oplus_voocphy_check_fastchg_real_allow",
    "oplus_vooc_check_temp_range",
    "oplus_vooc_query_temp_range",
    "oplus_vooc_get_temp_range",
    "oplus_vooc_is_allow_fast_chg",
    "oplus_mms_gauge_real_temp",
];

fn scan_vendor_gki_crcs(dirs: &[&Path]) -> (BTreeMap<String, u32>, usize, Option<String>) {
    let mut found: BTreeMap<String, u32> = BTreeMap::new();
    let mut scanned = 0usize;
    let mut sample_vermagic: Option<String> = None;

    for dir in dirs {
        let entries = match fs::read_dir(dir) {
            Ok(e) => e,
            Err(_) => continue,
        };
        for entry in entries.flatten() {
            if found.len() >= REQUIRED_GKI_SYMS.len() || scanned >= 200 {
                break;
            }
            let p = entry.path();
            if p.extension().and_then(|s| s.to_str()) != Some("ko") {
                continue;
            }
            // Cap single-file read at 32 MiB to keep recon fast and memory-safe
            let meta = match fs::metadata(&p) {
                Ok(m) if m.is_file() && m.len() <= 32 * 1024 * 1024 => m,
                _ => continue,
            };
            let _ = meta;
            let data = match fs::read(&p) {
                Ok(d) => d,
                Err(_) => continue,
            };
            scanned += 1;
            if sample_vermagic.is_none() {
                if let Some(sec) = find_elf64_section(&data, ".modinfo") {
                    for ent in sec.split(|&b| b == 0) {
                        if let Some(rest) = ent.strip_prefix(b"vermagic=") {
                            sample_vermagic = Some(String::from_utf8_lossy(rest).into_owned());
                            break;
                        }
                    }
                }
            }
            for (sym, crc) in parse_ko_modversions(&data) {
                if REQUIRED_GKI_SYMS.contains(&sym.as_str()) {
                    found.entry(sym).or_insert(crc);
                }
            }
        }
    }

    (found, scanned, sample_vermagic)
}

struct OplusChgV2Inspect {
    path: PathBuf,
    size: u64,
    syms: Vec<(&'static str, bool)>,
}

/// Check whether each target symbol name is defined (`st_shndx != 0`) in an ELF64 `.symtab`.
/// Uses `.symtab` + `.strtab` offsets rather than raw NUL-delimited scans so LLD tail-merged
/// strings (e.g. `oplus_ufcs_set_fcs_icl_vote\0` serving `vote`) are resolved accurately.
pub fn find_elf64_defined_symbols(data: &[u8], targets: &[&'static str]) -> Vec<(&'static str, bool)> {
    let mut found = vec![false; targets.len()];
    if let (Some(symtab), Some(strtab)) = (
        find_elf64_section(data, ".symtab"),
        find_elf64_section(data, ".strtab"),
    ) {
        let mut off = 0usize;
        while off + 24 <= symtab.len() {
            let st_name = read_u32_le(symtab, off).unwrap_or(0) as usize;
            let st_shndx = read_u16_le(symtab, off + 6).unwrap_or(0);
            if st_shndx != 0 && st_name != 0 {
                if let Some(name) = cstr_at(strtab, st_name) {
                    for (idx, &t) in targets.iter().enumerate() {
                        if !found[idx] && name == t {
                            found[idx] = true;
                        }
                    }
                }
            }
            off += 24;
        }
    }
    targets.iter().copied().zip(found).collect()
}

fn inspect_oplus_chg_v2(dirs: &[&Path]) -> Option<OplusChgV2Inspect> {
    for dir in dirs {
        let cand = dir.join("oplus_chg_v2.ko");
        if !cand.is_file() {
            continue;
        }
        let sz = fs::metadata(&cand).map(|m| m.len()).unwrap_or(0);
        let mut buf = Vec::new();
        if let Ok(mut f) = File::open(&cand) {
            if sz <= 32 * 1024 * 1024 && f.read_to_end(&mut buf).is_ok() {
                let results = find_elf64_defined_symbols(&buf, OPLUS_CHG_V2_SYMS);
                return Some(OplusChgV2Inspect {
                    path: cand,
                    size: sz,
                    syms: results,
                });
            }
        }
    }
    None
}

/// Run read-only hardware & kernel reconnaissance (`cvchg recon`), returning a sanitized report.
pub fn run_recon(env: &SysEnv) -> String {
    let dev = DevicePolicy::resolve(env, 0);
    let osrel = read_trimmed(&env.osrelease_file).unwrap_or_else(|| "unknown".into());
    let brand = read_prop("ro.product.brand");
    let device_code = read_prop("ro.product.device");
    let platform = read_prop("ro.board.platform");
    let hardware = read_prop("ro.hardware");
    let android_rel = read_prop("ro.build.version.release");
    let display_id = read_prop("ro.build.display.id");

    let mut out = String::with_capacity(4096);
    out.push_str("# cvchg recon (read-only, sanitized — safe to attach to GitHub issue)\n\n");

    out.push_str("[IDENTITY]\n");
    out.push_str(&format!("model={}\n", dev.model));
    out.push_str(&format!("device={}\n", device_code));
    out.push_str(&format!("brand={}\n", brand));
    out.push_str(&format!("platform={}\n", platform));
    out.push_str(&format!("hardware={}\n", hardware));
    out.push_str(&format!("soc_vendor={}\n", dev.soc_vendor.as_str()));
    out.push_str(&format!("android_release={}\n", android_rel));
    out.push_str(&format!("display_id={}\n", display_id));
    out.push_str(&format!("osrelease={}\n", osrel));
    out.push_str(&format!("kmi_key={}\n", dev.kmi_key));
    out.push_str(&format!("profile_match={}\n", dev.profile_label));
    out.push_str(&format!(
        "platform_support={}\n\n",
        match check_platform_support(env) {
            Ok(()) => "ok".to_string(),
            Err(e) => format!("unsupported ({})", e),
        }
    ));

    out.push_str("[TOPOLOGY_AND_FV]\n");
    out.push_str(&format!(
        "cell_series={} (source={})\n",
        dev.cell_series.as_u8(),
        dev.cell_series_source
    ));
    match probe_cell_series_from_dt(env) {
        Some((n, p)) => out.push_str(&format!("dt_oplus_batt_num={} ({})\n", n, p.display())),
        None => out.push_str("dt_oplus_batt_num=NA\n"),
    }
    for f in &[
        "voltage_max_design",
        "voltage_max",
        "constant_charge_voltage_max",
        "charge_full_design",
        "cycle_count",
        "voltage_now",
        "current_now",
    ] {
        let val = read_trimmed(&env.ps_batt_dir.join(f)).unwrap_or_else(|| "NA".into());
        out.push_str(&format!("ps_battery_{}={}\n", f, val));
    }
    if let Some(b) = read_battery_log(env) {
        let cyc = b
            .chg_cycle
            .map_or_else(|| "NA".to_string(), |v| v.to_string());
        out.push_str(&format!(
            "blog_fv_mv={} blog_vbat_mv={} blog_ibat_ma={} blog_temp={} blog_soc={} blog_type={} blog_cycle={}\n",
            b.fv_mv, b.vbat_mv, b.ibat_ma, b.batt_temp, b.ui_soc, b.charge_type, cyc
        ));
    } else {
        out.push_str("blog=unavailable\n");
    }
    out.push_str(&format!(
        "detected_factory_fv_mv={}\n",
        dev.factory_fv
            .map(|v| v.0.to_string())
            .unwrap_or_else(|| "NA".into())
    ));
    out.push_str(&format!(
        "pps_no_ladder_clamp_mv={}\n",
        dev.pps_no_ladder_clamp.0
    ));
    let dt_cal = probe_dt_chg_cal(env);
    out.push_str(&format!(
        "dt_ufcs_sw_vbat={}\n",
        dt_cal
            .ufcs_sw_vbat
            .map_or_else(|| "NA".to_string(), |v| v.to_string())
    ));
    out.push_str(&format!(
        "dt_pps_sw_vbat={}\n",
        dt_cal
            .pps_sw_vbat
            .map_or_else(|| "NA".to_string(), |v| v.to_string())
    ));
    if let Some(v) = dt_cal.pps_third_nh_vbat {
        out.push_str(&format!("dt_pps_third_nh_vbat={}\n", v));
    }
    if let Some(ma) = dt_cal.ufcs_curr_max_ma {
        out.push_str(&format!("dt_ufcs_curr_max_ma={}\n", ma));
    }
    if let Some(ma) = dt_cal.pps_curr_max_ma {
        out.push_str(&format!("dt_pps_curr_max_ma={}\n", ma));
    }
    if let Some(ma) = dt_cal.pps_cp_max_ma {
        out.push_str(&format!("dt_pps_cp_max_ma={}\n", ma));
    }
    out.push_str(&format!(
        "pps_55w_unlockable={}\n",
        u8::from(dev.pps_55w_unlockable)
    ));
    if let Some(w) = dt_cal.vooc_max_w {
        out.push_str(&format!("dt_vooc_max_w={}\n", w));
    }
    if let Some(hi) = dt_cal.over_high_temp {
        out.push_str(&format!("dt_over_high_temp={}\n", hi));
    }
    if let Some(hi) = dt_cal.ufcs_over_high_temp {
        out.push_str(&format!("dt_ufcs_over_high_temp={}\n", hi));
    }
    if let Some(hi) = dt_cal.pps_over_high_temp {
        out.push_str(&format!("dt_pps_over_high_temp={}\n", hi));
    }
    if let Some(ov) = dt_cal.vbus_ov_thr_mv {
        out.push_str(&format!("dt_vbus_ov_thr_mv={}\n", ov));
    }
    let (cp_warn, cp_cut) = dev.cp_vbus_headroom_bounds();
    out.push_str(&format!(
        "cp_vbus_headroom_mv={}/{}\n",
        cp_warn, cp_cut
    ));
    if let Some(tbl) = dev.vooc_curr_table_type {
        out.push_str(&format!("dt_vooc_curr_table_type={}\n", tbl));
    }
    out.push_str(&format!("dt_soccp_support={}\n", u8::from(dev.soccp_support)));
    out.push_str(&format!(
        "voocphy_support={}\n",
        probe_voocphy_support_from_dt(env)
            .map_or_else(|| "NA".to_string(), |v| v.to_string())
    ));
    out.push_str(&format!(
        "ufcs_support_pr={}\n",
        u8::from(probe_ufcs_pr_from_dt(env))
    ));
    out.push_str(&format!("svooc_cap_max_ma={}\n\n", dev.svooc_cap_max().0));

    out.push_str("[PATHS]\n");
    out.push_str(&format!("vot_dir={}\n", env.vot_dir.display()));
    out.push_str(&format!("batt_dir={}\n", env.batt_dir.display()));
    out.push_str(&format!("adp_file={} (exists={})\n", env.adp_file.display(), env.adp_file.is_file()));
    out.push_str(&format!("cpa_file={} (exists={})\n", env.cpa_file.display(), env.cpa_file.is_file()));
    out.push_str(&format!("plc_file={} (exists={})\n", env.plc_file.display(), env.plc_file.is_file()));
    out.push_str(&format!(
        "usb_online_file={} (exists={})\n",
        env.usb_online_file.display(),
        env.usb_online_file.is_file()
    ));
    out.push_str(&format!(
        "shell_back_tz={}\n",
        find_shell_back_tz(env)
            .map(|p| p.display().to_string())
            .unwrap_or_else(|| "NA".into())
    ));
    if let Some(head) = read_trimmed(&env.head_file) {
        out.push_str(&format!("battery_log_head={}\n", head));
    }
    out.push('\n');

    out.push_str("[VOTABLES]\n");
    for &v in VOT_NODES
        .iter()
        .chain(["VOOC_CURR", "PLC_FORCE_BUCK", "WIRED_CHARGING_DISABLE"].iter())
    {
        let dir = env.vot_dir.join(v);
        if dir.is_dir() {
            let eff = read_full(&dir.join("status"))
                .and_then(|s| {
                    s.lines()
                        .find_map(|l| l.split("effective=").nth(1).map(|x| x.trim().to_string()))
                })
                .unwrap_or_else(|| "NA".into());
            out.push_str(&format!("{}=ok effective={}\n", v, eff));
        } else {
            out.push_str(&format!("{}=missing\n", v));
        }
    }
    if let Some(st) = read_full(&env.vot_dir.join("UFCS_CURR/status")) {
        for line in st.lines() {
            if line.contains("ADAPTER_IMAX_VOTER") {
                out.push_str(&format!("ufcs_adapter_imax_line={}\n", line.trim()));
            } else if line.contains("BASE_MAX_VOTER") {
                out.push_str(&format!("ufcs_base_max_line={}\n", line.trim()));
            } else if line.contains("PR_ADAPTER_LIMIT_VOTER") {
                out.push_str(&format!("ufcs_pr_adapter_limit_line={}\n", line.trim()));
            }
        }
    }
    out.push('\n');

    out.push_str(&crate::uv_unlock::emit_recon_section(env, dev.cell_series));

    out.push_str("[KERNEL_HOOKS]\n");
    out.push_str(&format!("cvchg_loaded={}\n", u8::from(cvchg_loaded(env))));
    out.push_str(&format!(
        "selected_ko={:?}\n",
        select_ko_for_kernel(&env.mod_dir, &osrel)
    ));
    if let Some(ko_err) = read_trimmed(&env.ko_last_err_file()).filter(|s| !s.is_empty()) {
        out.push_str(&format!("ko_last_err={}\n", ko_err));
    }
    for p in &[
        "puc_stat",
        "full_stat",
        "warm_stat",
        "pdo_stat",
        "svooc_stat",
        "tfg_stat",
        "pps_unlock_stat",
    ] {
        let v = read_trimmed(&env.cvchg_param_dir.join(p)).unwrap_or_else(|| "NA".into());
        out.push_str(&format!("{}={}\n", p, v));
    }
    if let Some(canary) = read_trimmed(&env.cvchg_param_dir.join("svooc_canary")) {
        out.push_str(&format!("svooc_canary={}\n", canary));
    }
    out.push('\n');

    let ko_dirs = [
        Path::new("/vendor_dlkm/lib/modules"),
        Path::new("/vendor/lib/modules"),
    ];
    let (crcs, scanned, sample_vm) = scan_vendor_gki_crcs(&ko_dirs);
    out.push_str("[GKI_SYMBOL_CRCS]\n");
    out.push_str(&format!(
        "vendor_kos_scanned={} matched={}/{}\n",
        scanned,
        crcs.len(),
        REQUIRED_GKI_SYMS.len()
    ));
    if let Some(vm) = sample_vm {
        out.push_str(&format!("sample_vendor_vermagic={}\n", vm));
    }
    for &sym in REQUIRED_GKI_SYMS {
        if let Some(&crc) = crcs.get(sym) {
            out.push_str(&format!("{:#010x}\t{}\tvmlinux\tEXPORT_SYMBOL\n", crc, sym));
        } else {
            out.push_str(&format!("MISSING\t{}\n", sym));
        }
    }
    out.push('\n');

    out.push_str("[OPLUS_CHG_V2_SYMBOLS]\n");
    if let Some(info) = inspect_oplus_chg_v2(&ko_dirs) {
        out.push_str(&format!(
            "path={} size={}\n",
            info.path.display(),
            info.size
        ));
        for (sym, ok) in info.syms {
            out.push_str(&format!("{}={}\n", sym, if ok { "Y" } else { "N" }));
        }
    } else {
        out.push_str("oplus_chg_v2.ko=not_found\n");
    }

    out
}

/// Test-only synthetic hardware fixtures for offline closed-loop simulation (`sim.rs`),
/// real-CSV replay (`replay.rs`), and unit tests (`tests.rs`). Never compiled into production.
#[cfg(test)]
pub(crate) fn test_fixture_policy(model: &str, kmi_key: &str) -> Option<DevicePolicy> {
    let m = model.trim().to_ascii_uppercase();
    // (soc, series, fv, pps_clamp, fs_delta, ufcs_cap, pps_cap, vooc_w, over_high)
    let spec = match m.as_str() {
        "PJZ110" | "CPH2653" | "CPH2655" | "PKJ110" | "PKU110" => {
            (SocVendor::Qcom, 2u8, 4560, 4480, 15, 9100, 5000, 100, 510)
        }
        "PKR110" | "PJX110" | "PYB110" => {
            (SocVendor::Qcom, 2, 4560, 4480, 15, 9100, 3000, 100, 510)
        }
        "PLC110" => (SocVendor::Mtk, 2, 4560, 4480, 15, 9100, 5000, 100, 510),
        "PLF110" => (SocVendor::Mtk, 1, 4550, 4470, 15, 7300, 3000, 80, 510),
        "PLK110" | "RMX5010" | "RMX5200" => (SocVendor::Qcom, 2, 4560, 4480, 15, 10900, 5000, 120, 510),
        "PJD110" | "PHY110" => (SocVendor::Qcom, 2, 4470, 4450, 20, 3000, 3000, 100, 510),
        "PHZ110" => (SocVendor::Mtk, 2, 4470, 4450, 20, 3000, 3000, 100, 510),
        "PKX110" | "RMX8899" => (SocVendor::Qcom, 1, 4550, 4480, 15, 7300, 5000, 80, 510),
        "PKG110" => (SocVendor::Qcom, 1, 4550, 4480, 15, 3000, 5000, 80, 510),
        "PKB110" => (SocVendor::Mtk, 1, 4500, 4480, 20, 4000, 5000, 80, 510),
        "PLG110" | "PMB110" => (SocVendor::Mtk, 1, 4550, 4480, 15, 7300, 5000, 80, 500),
        "PMH110" | "PMX110" => (SocVendor::Mtk, 1, 4550, 4480, 15, 7300, 5000, 80, 510),
        "PMS110" => (SocVendor::Qcom, 1, 4560, 4550, 15, 9100, 5000, 100, 510),
        "RMX6688" => (SocVendor::Mtk, 1, 4550, 4480, 15, 9100, 5000, 100, 510),
        _ => return None,
    };
    let (soc, series, fv, pps_clamp, fs_delta, ufcs_cap, pps_cap, vooc_w, over_high) = spec;
    let pps_cp_max_ma = match m.as_str() {
        "PHZ110" => Some(3000),
        "PLF110" | "PKX110" | "PKG110" | "PKB110" | "PLG110" | "PMS110" | "RMX6688" | "PMB110"
        | "PMH110" | "PMX110" | "RMX8899" => Some(8000),
        _ => Some(13700),
    };
    let pps_55w_unlockable = pps_cap < 5000
        && pps_cp_max_ma.is_some_and(|cp| cp >= 5000)
        && (vooc_w >= 67 || ufcs_cap >= 5000);
    let sp = fv;
    let pps_sp = (sp - 10).max(4300);
    let warn = (sp - 60).max(4200);
    let stop = (sp - 30).max(warn + 1);
    let warm_target = (over_high - 5).min(MAX_SAFE_TEMP_01C);
    let soccp_support = matches!(m.as_str(), "PLK110" | "RMX5200" | "PMS110" | "PYB110");
    Some(DevicePolicy {
        model: m,
        soc_vendor: soc,
        cell_series: CellSeries::from_u8(series).unwrap_or(CellSeries::S2),
        cell_series_source: "dt",
        kmi_key: kmi_key.to_string(),
        profile_label: "auto (dt+sysfs)".to_string(),
        factory_fv: Some(CellMv(fv)),
        fv_default: CellMv(fv),
        setpoint: CellMv(sp),
        pps_setpoint: CellMv(pps_sp),
        pps_no_ladder_clamp: CellMv(pps_clamp),
        ufcs_no_ladder_clamp: CellMv(pps_clamp),
        warn_zone: CellMv(warn),
        stop_zone: CellMv(stop),
        volt_max: CellMv(sp + 5),
        hard_red: CellMv(sp + 10),
        failsafe: CellMv(sp + fs_delta),
        failsafe_recover: CellMv(4200.min(warn)),
        ufcs_cap_max: BusMa(ufcs_cap),
        pps_cap_max: BusMa(pps_cap),
        pps_cp_max_ma,
        pps_55w_unlockable,
        vooc_max_w: vooc_w,
        over_high_temp: Temp01C(over_high),
        ufcs_over_high_temp: Temp01C(over_high),
        pps_over_high_temp: Temp01C(over_high),
        warm_target_temp: Temp01C(warm_target),
        vbus_ov_thr_mv: 11_000,
        vooc_curr_table_type: Some(if series == 2 { 2 } else { 3 }),
        soccp_support,
        uv_policy: None,
    })
}

#[cfg(test)]
impl DevicePolicy {
    /// Reference test fixture for OnePlus 13 (`PJZ110`).
    pub fn op13_baseline() -> Self {
        test_fixture_policy("PJZ110", "6.6-android15-8-4k").unwrap()
    }
}
