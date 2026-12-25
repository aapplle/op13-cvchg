// SPDX-License-Identifier: GPL-2.0-only
// Read-only charging handshake & link parameter collector (pure dmesg parser + session cache).
// Zero `.ko` changes required; never runs inside the 2.5s hot `status` poll loop.

use std::collections::VecDeque;
use std::fs;
use std::io::{BufRead, BufReader};
use std::path::Path;
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;

use crate::sys::{
    find_cmd, parse_i64_strict, parse_u64_strict, parse_votable_status_line, read_battery_log,
    read_full, read_trimmed, write_atomic, SysEnv, VotableStatusLine,
};

const ADV_MAX_DMESG_LINES: usize = 6000;
const ADV_MIN_R_SAMPLE_IIN_MA: i64 = 1800;
const ADV_MAX_R_SAMPLES: usize = 32;
const ADV_FIRST_CAPTURE_DELAY_MS: u64 = 3000;
const ADV_RETRY_CAPTURE_DELAY_MS: u64 = 10_000;

/// Structured handshake information captured from `dmesg` for the current plug-in session.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct AdvSessionInfo {
    pub captured: bool,
    pub session_id: String,
    pub plug_ktime_ms: i64,
    pub adapter_t: String,
    pub adapter_id: String,
    pub cur_sid: String,
    pub adapter_power_mw: i64,
    pub match_power: Option<bool>,
    pub emark_cable_type: String,
    pub emark_hw_ver: String,
    pub emark_curr_max_ma: i64,
    pub emark_vol_max_mv: i64,
    pub emark_power_mw: i64,
    pub emark_raw: String,
    pub ufcs_pdos: Vec<String>,
    pub pps_pdo_active: String,
    pub pps_pdos: Vec<String>,
    pub pd_source_caps: Vec<String>,
    pub mos_r_mohm: Option<i64>,
    pub mos_r_samples: usize,
    pub mos_r_last_iin_ma: i64,
    pub input_r_mohm: Option<i64>,
    pub input_r_samples: usize,
    pub input_r_last_iin_ma: i64,
}

impl AdvSessionInfo {
    pub fn has_any_pdo(&self) -> bool {
        !self.ufcs_pdos.is_empty()
            || !self.pps_pdo_active.is_empty()
            || !self.pps_pdos.is_empty()
            || !self.pd_source_caps.is_empty()
    }

    /// Preserve static plug-in metadata (e.g. `EMark` / `PD_SOURCE_CAPS` / PDOs) from an earlier
    /// snapshot of the SAME plug-in session when a post-`TIMER_RESET` or manual refresh runs after
    /// early plug-in lines rotated out of `dmesg`. Never merges across different plug-in sessions
    /// or protocol/adapter switches.
    pub fn merge_missing_from(&mut self, prior: &AdvSessionInfo) {
        if !self.captured || !prior.captured {
            return;
        }
        if self.plug_ktime_ms <= 0 || prior.plug_ktime_ms != self.plug_ktime_ms {
            return;
        }
        if !self.adapter_t.is_empty()
            && !prior.adapter_t.is_empty()
            && self.adapter_t != prior.adapter_t
        {
            return;
        }
        if self.session_id.is_empty() {
            self.session_id = prior.session_id.clone();
        }
        if self.adapter_t.is_empty() {
            self.adapter_t = prior.adapter_t.clone();
        }
        if self.adapter_id.is_empty() {
            self.adapter_id = prior.adapter_id.clone();
        }
        if self.cur_sid.is_empty() {
            self.cur_sid = prior.cur_sid.clone();
        }
        if self.adapter_power_mw <= 0 {
            self.adapter_power_mw = prior.adapter_power_mw;
        }
        if self.match_power.is_none() {
            self.match_power = prior.match_power;
        }
        if self.emark_cable_type.is_empty() {
            self.emark_cable_type = prior.emark_cable_type.clone();
        }
        if self.emark_hw_ver.is_empty() {
            self.emark_hw_ver = prior.emark_hw_ver.clone();
        }
        if self.emark_curr_max_ma <= 0 {
            self.emark_curr_max_ma = prior.emark_curr_max_ma;
        }
        if self.emark_vol_max_mv <= 0 {
            self.emark_vol_max_mv = prior.emark_vol_max_mv;
        }
        if self.emark_power_mw <= 0 {
            self.emark_power_mw = prior.emark_power_mw;
        }
        if self.emark_raw.is_empty() {
            self.emark_raw = prior.emark_raw.clone();
        }
        if self.ufcs_pdos.is_empty() {
            self.ufcs_pdos = prior.ufcs_pdos.clone();
        }
        if self.pps_pdo_active.is_empty() {
            self.pps_pdo_active = prior.pps_pdo_active.clone();
        }
        if self.pps_pdos.is_empty() {
            self.pps_pdos = prior.pps_pdos.clone();
        }
        if self.pd_source_caps.is_empty() {
            self.pd_source_caps = prior.pd_source_caps.clone();
        }
        if self.mos_r_mohm.is_none() {
            self.mos_r_mohm = prior.mos_r_mohm;
            self.mos_r_samples = prior.mos_r_samples;
            self.mos_r_last_iin_ma = prior.mos_r_last_iin_ma;
        }
        if self.input_r_mohm.is_none() {
            self.input_r_mohm = prior.input_r_mohm;
            self.input_r_samples = prior.input_r_samples;
            self.input_r_last_iin_ma = prior.input_r_last_iin_ma;
        }
    }

    fn reset_charger_fields(&mut self, keep_pd_caps: bool) {
        self.adapter_t.clear();
        self.adapter_id.clear();
        self.cur_sid.clear();
        self.adapter_power_mw = 0;
        self.match_power = None;
        self.emark_cable_type.clear();
        self.emark_hw_ver.clear();
        self.emark_curr_max_ma = 0;
        self.emark_vol_max_mv = 0;
        self.emark_power_mw = 0;
        self.emark_raw.clear();
        self.ufcs_pdos.clear();
        self.pps_pdo_active.clear();
        self.pps_pdos.clear();
        if !keep_pd_caps {
            self.pd_source_caps.clear();
        }
        self.mos_r_mohm = None;
        self.mos_r_samples = 0;
        self.mos_r_last_iin_ma = 0;
        self.input_r_mohm = None;
        self.input_r_samples = 0;
        self.input_r_last_iin_ma = 0;
    }

    pub fn serialize_kv(&self) -> String {
        let enc_list = |v: &[String]| -> String {
            v.iter()
                .map(|s| sanitize_val(s, 140).replace('|', "/"))
                .collect::<Vec<_>>()
                .join("|")
        };
        let mut s = String::with_capacity(512);
        let push = |out: &mut String, k: &str, v: &str| {
            out.push_str(k);
            out.push('=');
            out.push_str(v);
            out.push('\n');
        };
        push(&mut s, "CAPTURED", if self.captured { "1" } else { "0" });
        push(&mut s, "SESSION_ID", &sanitize_val(&self.session_id, 32));
        push(&mut s, "PLUG_KTIME_MS", &self.plug_ktime_ms.to_string());
        push(&mut s, "ADAPTER_T", &sanitize_val(&self.adapter_t, 32));
        push(&mut s, "ADAPTER_ID", &sanitize_val(&self.adapter_id, 32));
        push(&mut s, "CUR_SID", &sanitize_val(&self.cur_sid, 32));
        push(&mut s, "ADAPTER_POWER_MW", &self.adapter_power_mw.to_string());
        push(
            &mut s,
            "MATCH_POWER",
            match self.match_power {
                Some(true) => "1",
                Some(false) => "0",
                None => "",
            },
        );
        push(
            &mut s,
            "EMARK_CABLE_TYPE",
            &sanitize_val(&self.emark_cable_type, 32),
        );
        push(&mut s, "EMARK_HW_VER", &sanitize_val(&self.emark_hw_ver, 32));
        push(
            &mut s,
            "EMARK_CURR_MAX_MA",
            &self.emark_curr_max_ma.to_string(),
        );
        push(
            &mut s,
            "EMARK_VOL_MAX_MV",
            &self.emark_vol_max_mv.to_string(),
        );
        push(&mut s, "EMARK_POWER_MW", &self.emark_power_mw.to_string());
        push(&mut s, "EMARK_RAW", &sanitize_val(&self.emark_raw, 40));
        push(&mut s, "UFCS_PDOS", &enc_list(&self.ufcs_pdos));
        push(
            &mut s,
            "PPS_PDO_ACTIVE",
            &sanitize_val(&self.pps_pdo_active, 140),
        );
        push(&mut s, "PPS_PDOS", &enc_list(&self.pps_pdos));
        push(&mut s, "PD_SOURCE_CAPS", &enc_list(&self.pd_source_caps));
        push(
            &mut s,
            "MOS_R_MOHM",
            &self.mos_r_mohm.map_or_else(String::new, |v| v.to_string()),
        );
        push(&mut s, "MOS_R_SAMPLES", &self.mos_r_samples.to_string());
        push(&mut s, "MOS_R_LAST_IIN", &self.mos_r_last_iin_ma.to_string());
        push(
            &mut s,
            "INPUT_R_MOHM",
            &self.input_r_mohm.map_or_else(String::new, |v| v.to_string()),
        );
        push(&mut s, "INPUT_R_SAMPLES", &self.input_r_samples.to_string());
        push(
            &mut s,
            "INPUT_R_LAST_IIN",
            &self.input_r_last_iin_ma.to_string(),
        );
        s
    }

    pub fn parse_kv(raw: &str) -> Self {
        let mut info = Self::default();
        let dec_list = |v: &str| -> Vec<String> {
            v.split('|')
                .map(|s| s.trim())
                .filter(|s| !s.is_empty())
                .map(|s| s.to_string())
                .collect()
        };
        for line in raw.lines() {
            let Some((k, v)) = line.split_once('=') else {
                continue;
            };
            let v = v.trim();
            match k.trim() {
                "CAPTURED" => info.captured = v == "1",
                "SESSION_ID" => info.session_id = v.to_string(),
                "PLUG_KTIME_MS" => info.plug_ktime_ms = parse_i64_strict(v).unwrap_or(0),
                "ADAPTER_T" => info.adapter_t = v.to_string(),
                "ADAPTER_ID" => info.adapter_id = v.to_string(),
                "CUR_SID" => info.cur_sid = v.to_string(),
                "ADAPTER_POWER_MW" => info.adapter_power_mw = parse_i64_strict(v).unwrap_or(0),
                "MATCH_POWER" => {
                    info.match_power = match v {
                        "1" => Some(true),
                        "0" => Some(false),
                        _ => None,
                    }
                }
                "EMARK_CABLE_TYPE" => info.emark_cable_type = v.to_string(),
                "EMARK_HW_VER" => info.emark_hw_ver = v.to_string(),
                "EMARK_CURR_MAX_MA" => info.emark_curr_max_ma = parse_i64_strict(v).unwrap_or(0),
                "EMARK_VOL_MAX_MV" => info.emark_vol_max_mv = parse_i64_strict(v).unwrap_or(0),
                "EMARK_POWER_MW" => info.emark_power_mw = parse_i64_strict(v).unwrap_or(0),
                "EMARK_RAW" => info.emark_raw = v.to_string(),
                "UFCS_PDOS" => info.ufcs_pdos = dec_list(v),
                "PPS_PDO_ACTIVE" => info.pps_pdo_active = v.to_string(),
                "PPS_PDOS" => info.pps_pdos = dec_list(v),
                "PD_SOURCE_CAPS" => info.pd_source_caps = dec_list(v),
                "MOS_R_MOHM" => info.mos_r_mohm = parse_i64_strict(v),
                "MOS_R_SAMPLES" => info.mos_r_samples = parse_u64_strict(v).unwrap_or(0) as usize,
                "MOS_R_LAST_IIN" => info.mos_r_last_iin_ma = parse_i64_strict(v).unwrap_or(0),
                "INPUT_R_MOHM" => info.input_r_mohm = parse_i64_strict(v),
                "INPUT_R_SAMPLES" => {
                    info.input_r_samples = parse_u64_strict(v).unwrap_or(0) as usize
                }
                "INPUT_R_LAST_IIN" => info.input_r_last_iin_ma = parse_i64_strict(v).unwrap_or(0),
                _ => {}
            }
        }
        info
    }
}

fn sanitize_val(raw: &str, max_chars: usize) -> String {
    let mut out = String::new();
    let mut prev_sp = true;
    for ch in raw.chars() {
        let c = if ch.is_control() { ' ' } else { ch };
        if c == ' ' {
            if !prev_sp {
                out.push(' ');
                prev_sp = true;
            }
        } else {
            out.push(c);
            prev_sp = false;
        }
        if out.chars().count() >= max_chars {
            break;
        }
    }
    out.trim().to_string()
}

fn is_sensitive_kmsg_line(line: &str) -> bool {
    let low = line.to_ascii_lowercase();
    low.contains("command line:")
        || low.contains("serialno=")
        || low.contains("androidboot.")
        || low.contains("imei=")
        || low.contains("battery_sn")
        || low.contains(" sn=")
}

fn contains_subslice(haystack: &[u8], needle: &[u8]) -> bool {
    if needle.is_empty() {
        return true;
    }
    haystack.windows(needle.len()).any(|w| w == needle)
}

fn parse_ktime_prefix(line: &str) -> Option<(f64, &str)> {
    let mut s = line.trim_start();
    // Skip optional syslog priority prefix such as `<6>[123.45] ...`
    if let Some(after_lt) = s.strip_prefix('<') {
        if let Some(gt) = after_lt.find('>') {
            if gt > 0 && after_lt[..gt].bytes().all(|b| b.is_ascii_digit()) {
                s = after_lt[gt + 1..].trim_start();
            }
        }
    }
    let rest = s.strip_prefix('[')?;
    let end = rest.find(']')?;
    let ts_str = rest[..end].trim();
    let ts = ts_str.parse::<f64>().ok()?;
    Some((ts, rest[end + 1..].trim_start()))
}

fn is_kv_boundary_byte(b: u8) -> bool {
    matches!(b, b' ' | b',' | b'[' | b'\t' | b';' | b'(' | b'\n' | b'\r')
}

fn parse_kv_after<'a>(text: &'a str, key: &str) -> Option<&'a str> {
    let bytes = text.as_bytes();
    let mut offset = 0usize;
    while let Some(rel) = text[offset..].find(key) {
        let idx = offset + rel;
        let boundary_ok = idx == 0 || is_kv_boundary_byte(bytes[idx - 1]);
        if boundary_ok {
            let rest = text[idx + key.len()..].trim_start();
            let end = rest
                .find([' ', ',', ']', '\t', '\r', '\n'])
                .unwrap_or(rest.len());
            let val = rest[..end].trim();
            return (!val.is_empty()).then_some(val);
        }
        offset = idx + 1;
    }
    None
}

fn parse_hex_or_dec_u64(raw: &str) -> Option<u64> {
    let s = raw.trim();
    if let Some(h) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u64::from_str_radix(h, 16).ok()
    } else {
        parse_u64_strict(s)
    }
}

fn format_hex_u64(v: u64) -> String {
    format!("0x{:x}", v)
}

fn push_unique_prefix(list: &mut Vec<String>, prefix: &str, entry: String, max_len: usize) {
    if let Some(slot) = list.iter_mut().find(|s| s.starts_with(prefix)) {
        *slot = entry;
        return;
    }
    if list.len() < max_len {
        list.push(entry);
    }
}

fn push_r_sample(buf: &mut VecDeque<(i64, i64)>, r_mohm: i64, iin_ma: Option<i64>) {
    if !(1..=400).contains(&r_mohm) {
        return;
    }
    let Some(iin) = iin_ma.filter(|&v| v >= ADV_MIN_R_SAMPLE_IIN_MA) else {
        return;
    };
    if buf.len() >= ADV_MAX_R_SAMPLES {
        buf.pop_front();
    }
    buf.push_back((r_mohm, iin));
}

fn median_r(buf: &VecDeque<(i64, i64)>) -> (Option<i64>, usize, i64) {
    if buf.is_empty() {
        return (None, 0, 0);
    }
    let mut vals: Vec<i64> = buf.iter().map(|&(r, _)| r).collect();
    vals.sort_unstable();
    let mid = vals.len() / 2;
    let med = if vals.len() % 2 == 1 {
        vals[mid]
    } else {
        (vals[mid - 1] + vals[mid]) / 2
    };
    let last_iin = buf.back().map(|&(_, i)| i).unwrap_or(0);
    (Some(med), vals.len(), last_iin)
}

fn normalize_pps_pdo_active(raw: &str) -> String {
    let mut entry = sanitize_val(raw, 120);
    if entry.contains("voltage[")
        && entry.contains(", max current[")
        && !entry.contains("], max current[")
    {
        entry = entry.replace(", max current[", "], max current[");
    }
    if entry.contains("max current[") && !entry.ends_with(']') {
        entry.push(']');
    }
    entry
}

/// Normalize Oplus `battery/ppschg_power` (which reports integer Watts like `55` or `100`
/// on ColorOS 15-17, while some platforms/tests may report mW) into a mW string.
pub(crate) fn normalize_pps_power_mw(raw: &str) -> String {
    let Some(v) = parse_i64_strict(raw.trim()) else {
        return String::new();
    };
    if (1..=500).contains(&v) {
        (v * 1000).to_string()
    } else if (501..=500_000).contains(&v) {
        v.to_string()
    } else {
        String::new()
    }
}

fn parse_pps_adapter_info_list(stat: &str) -> Vec<String> {
    let Some(idx) = stat.find("pps_adapter_info:") else {
        return Vec::new();
    };
    let mut rest = stat[idx + "pps_adapter_info:".len()..].trim_start();
    if let Some(end_b) = rest.find(']') {
        rest = &rest[..end_b];
    }
    let mut out = Vec::new();
    let mut cur = rest;
    while let Some(open) = cur.find('(') {
        let after = &cur[open + 1..];
        let Some(close) = after.find(')') else {
            break;
        };
        let item = after[..close].trim();
        if !item.is_empty() && out.len() < 12 {
            out.push(sanitize_val(item, 64));
        }
        cur = &after[close + 1..];
    }
    out
}

/// Pure parser extracting the latest single-session handshake parameters from sanitized `dmesg`.
///
/// Key hardware invariants (verified on real `PJZ110` 4-protocol capture):
/// - Filters strictly to `ktime >= plug_ktime_s - 1.5` when `plug_ktime_s` is known.
/// - Resets prior charger data on `PD_SOURCECAP_DONE` or `session:<new_id>` transitions.
/// - Only parses `pps_adapter_info:(...)` when the same `adapter_stat` line reports `adapter_t:pps`,
///   preventing stale previous-charger PPS PDOs from leaking into `dcp`/`svooc` sessions.
/// - Filters `r_mohm` samples to `iin >= 1800 mA` (when `iin` is present) and computes the median.
pub fn parse_dmesg_adv_info(raw_dmesg: &str, plug_ktime_s: Option<f64>) -> AdvSessionInfo {
    let mut info = AdvSessionInfo::default();
    let mut mos_samples: VecDeque<(i64, i64)> = VecDeque::new();
    let mut input_samples: VecDeque<(i64, i64)> = VecDeque::new();
    let mut last_pd_cap_ktime: Option<f64> = None;
    let min_kt = plug_ktime_s.map(|t| (t - 1.5).max(0.0));
    if let Some(t) = plug_ktime_s {
        info.plug_ktime_ms = (t * 1000.0) as i64;
    }

    for line in raw_dmesg.lines() {
        if is_sensitive_kmsg_line(line) || !line.contains("OPLUS_CHG") {
            continue;
        }
        let (kt_opt, body) = match parse_ktime_prefix(line) {
            Some((ts, rest)) => (Some(ts), rest),
            None => (None, line),
        };
        if let (Some(min_t), Some(ts)) = (min_kt, kt_opt) {
            if ts < min_t {
                continue;
            }
        }

        if body.contains("PD_SOURCECAP_DONE") {
            info.reset_charger_fields(false);
            info.session_id.clear();
            mos_samples.clear();
            input_samples.clear();
            last_pd_cap_ktime = kt_opt;
            continue;
        }

        if body.contains("oplus_chg_track_stats_emit_adapter") && body.contains("adapter_stat") {
            let sid = parse_kv_after(body, "session:").unwrap_or("");
            if !sid.is_empty() && !info.session_id.is_empty() && sid != info.session_id {
                let keep_pd = match (last_pd_cap_ktime, kt_opt) {
                    (Some(pt), Some(nt)) => (nt - pt) <= 2.5,
                    _ => false,
                };
                info.reset_charger_fields(keep_pd);
                mos_samples.clear();
                input_samples.clear();
            }
            if !sid.is_empty() {
                info.session_id = sid.to_string();
            }
            let adp_t = parse_kv_after(body, "adapter_t:").unwrap_or("");
            if !adp_t.is_empty() {
                info.adapter_t = adp_t.to_string();
            }
            if let Some(id_s) = parse_kv_after(body, "adapter_id:") {
                if let Some(v) = parse_hex_or_dec_u64(id_s) {
                    if v != 0 {
                        info.adapter_id = format_hex_u64(v);
                    }
                }
            }
            if let Some(pw_s) = parse_kv_after(body, "power:") {
                if let Some(pw) = parse_i64_strict(pw_s) {
                    if pw > 0 {
                        info.adapter_power_mw = pw;
                    }
                }
            }
            if let Some(mp_s) = parse_kv_after(body, "match_power:") {
                if let Some(mp) = parse_i64_strict(mp_s) {
                    info.match_power = Some(mp != 0);
                }
            }
            if let Some(ep_s) = parse_kv_after(body, "emark_power:") {
                if let Some(ep) = parse_i64_strict(ep_s) {
                    if ep > 0 {
                        info.emark_power_mw = ep;
                    }
                }
            }
            // Only accept `pps_adapter_info` when THIS `adapter_stat` line is actually `adapter_t:pps`.
            // Oplus firmware leaves stale `pps_adapter_info` in subsequent `dcp`/`svooc` emits!
            if adp_t == "pps" {
                let pps_list = parse_pps_adapter_info_list(body);
                if !pps_list.is_empty() {
                    info.pps_pdos = pps_list;
                }
            }
            info.captured = true;
            continue;
        }

        if body.contains("oplus_ufcs_set_adapter_id") {
            if let Some(id_s) = parse_kv_after(body, "adapter_id=") {
                if let Some(v) = parse_hex_or_dec_u64(id_s) {
                    if v == 0 {
                        // Only treat UFCS adapter_id=0 as session reset when the parsed session is
                        // empty or UFCS (`ufcs_oplus`/`ufcs_vivo`), never wiping PPS/SVOOC data.
                        let is_ufcs_or_empty = info.adapter_t.is_empty()
                            || info.adapter_t.starts_with("ufcs")
                            || !info.ufcs_pdos.is_empty();
                        if is_ufcs_or_empty {
                            let keep_pd = match (last_pd_cap_ktime, kt_opt) {
                                (Some(pt), Some(nt)) => (nt - pt) <= 2.5,
                                (Some(_), None) => true,
                                _ => false,
                            };
                            info.reset_charger_fields(keep_pd);
                            info.session_id.clear();
                            info.captured = false;
                            if !keep_pd {
                                last_pd_cap_ktime = None;
                            }
                            mos_samples.clear();
                            input_samples.clear();
                        }
                    } else {
                        info.adapter_id = format_hex_u64(v);
                        info.captured = true;
                    }
                }
            }
            continue;
        }

        if body.contains("oplus_cpa_get_adapter_power") {
            if let Some(sid_s) = parse_kv_after(body, "cur_sid =") {
                if let Some(v) = parse_hex_or_dec_u64(sid_s) {
                    if v != 0 {
                        info.cur_sid = format_hex_u64(v);
                        info.captured = true;
                    }
                }
            }
            continue;
        }

        if body.contains("oplus_chg_ufcs_get_emark_info") {
            if let Some(raw_s) = parse_kv_after(body, "emark_info=") {
                if let Some(v) = parse_hex_or_dec_u64(raw_s) {
                    if v != 0 {
                        info.emark_raw = format_hex_u64(v);
                        info.captured = true;
                    }
                }
            }
            continue;
        }

        if body.contains("emark: cable_type=") {
            if let Some(ct) = parse_kv_after(body, "cable_type=") {
                info.emark_cable_type = ct.to_string();
            }
            if let Some(hw) = parse_kv_after(body, "hw_ver=") {
                info.emark_hw_ver = hw.to_string();
            }
            if let Some(cm) = parse_kv_after(body, "curr_max=") {
                if let Some(v) = parse_i64_strict(cm) {
                    info.emark_curr_max_ma = v;
                }
            }
            if let Some(vm) = parse_kv_after(body, "vol_max=") {
                let num_s = vm.trim_end_matches(['m', 'M', 'v', 'V']);
                if let Some(v) = parse_i64_strict(num_s) {
                    info.emark_vol_max_mv = v;
                }
            }
            info.captured = true;
            continue;
        }

        if body.contains("oplus_ufcs_switch_get_pdo_and_powerbank_info") {
            if let Some(idx) = body.find("pdo[") {
                let entry = sanitize_val(&body[idx..], 120);
                if let Some(colon) = entry.find(':') {
                    let prefix = &entry[..colon + 1];
                    push_unique_prefix(&mut info.ufcs_pdos, prefix, entry.clone(), 8);
                    info.captured = true;
                }
            }
            continue;
        }

        if body.contains("oplus_pps_switch_check_work") && body.contains("pdo[") {
            if let Some(idx) = body.find("pdo[") {
                info.pps_pdo_active = normalize_pps_pdo_active(&body[idx..]);
                info.captured = true;
            }
            continue;
        }

        if body.contains("oplus_get_max_current_from_fixed_pdo") && body.contains("SourceCap[") {
            if let Some(idx) = body.find("SourceCap[") {
                let entry = &body[idx..];
                if let Some(colon) = entry.find(':') {
                    let prefix = &entry[..colon + 1];
                    let v = parse_kv_after(entry, "V=").unwrap_or("");
                    let i = parse_kv_after(entry, "I=").unwrap_or("");
                    let short = if !v.is_empty() && !i.is_empty() {
                        format!("{} {}mV / {}mA", prefix, v, i)
                    } else {
                        sanitize_val(entry, 100)
                    };
                    push_unique_prefix(&mut info.pd_source_caps, prefix, short, 8);
                    last_pd_cap_ktime = kt_opt;
                    info.captured = true;
                }
            }
            continue;
        }

        if body.contains("oplus_chg_track_handle_wired_type_info") {
            if let Some(adp_t) = parse_kv_after(body, "type:") {
                if !adp_t.is_empty() {
                    info.adapter_t = adp_t.to_string();
                }
            }
            if let Some(id_s) = parse_kv_after(body, "adapter_id:") {
                if let Some(v) = parse_hex_or_dec_u64(id_s) {
                    if v != 0 {
                        info.adapter_id = format_hex_u64(v);
                    }
                }
            }
            if let Some(pw_s) = parse_kv_after(body, "power:") {
                if let Some(pw) = parse_i64_strict(pw_s) {
                    if pw > 0 {
                        info.adapter_power_mw = pw;
                    }
                }
            }
            if let Some(ep_s) = parse_kv_after(body, "emark_power:") {
                if let Some(ep) = parse_i64_strict(ep_s) {
                    if ep > 0 {
                        info.emark_power_mw = ep;
                    }
                }
            }
            info.captured = true;
            continue;
        }

        if body.contains("r_mohm") {
            let r_opt = parse_kv_after(body, "r_mohm =")
                .or_else(|| parse_kv_after(body, "r_mohm="))
                .and_then(parse_i64_strict);
            if let Some(r_mohm) = r_opt {
                let iin_ma = parse_kv_after(body, "iin =")
                    .or_else(|| parse_kv_after(body, "iin="))
                    .and_then(parse_i64_strict);
                if body.contains("mos_node_impedance") {
                    push_r_sample(&mut mos_samples, r_mohm, iin_ma);
                    if !mos_samples.is_empty() {
                        info.captured = true;
                    }
                } else if body.contains("input_node_impedance")
                    || body.contains("pps_input_node")
                    || body.contains("ufcs_input_node")
                    || body.contains("input_node:")
                {
                    push_r_sample(&mut input_samples, r_mohm, iin_ma);
                    if !input_samples.is_empty() {
                        info.captured = true;
                    }
                }
            }
        }
    }

    let (mos_r, mos_n, mos_iin) = median_r(&mos_samples);
    info.mos_r_mohm = mos_r;
    info.mos_r_samples = mos_n;
    info.mos_r_last_iin_ma = mos_iin;
    let (in_r, in_n, in_iin) = median_r(&input_samples);
    info.input_r_mohm = in_r;
    info.input_r_samples = in_n;
    info.input_r_last_iin_ma = in_iin;
    info
}

/// Pure scheduler triggering a single handshake `dmesg` snapshot after plug-in or protocol switch
/// (plus at most one retry if UFCS/PPS PDOs were not yet emitted at `+3s`).
#[derive(Clone, Debug, Default)]
pub struct AdvCaptureTracker {
    last_online: Option<bool>,
    initial_plug_ktime_s: Option<f64>,
    plug_ktime_s: Option<f64>,
    armed_ct: i64,
    next_ms: u64,
    retries: u8,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AdvCaptureAction {
    None,
    Clear,
    Capture {
        plug_ktime_s: Option<f64>,
        is_retry: bool,
    },
}

impl AdvCaptureTracker {
    /// Construct a tracker optionally seeded with the exact `CLOCK_MONOTONIC` plug-in timestamp
    /// captured by `service.rs` when `cvchg wait` woke up on charger attach.
    pub fn with_initial_plug_ktime(plug_ktime_s: Option<f64>) -> Self {
        Self {
            initial_plug_ktime_s: plug_ktime_s,
            ..Self::default()
        }
    }

    pub fn schedule_renegotiation(&mut self, now_ms: u64, ktime_s: Option<f64>, charge_type: i64) {
        // Keep the original plug-in `ktime` when already known so `TIMER_RESET` renegotiation
        // (which does not detach Type-C CC) never cuts off plug-in `EMark` / `SourceCap` lines.
        if self.plug_ktime_s.is_none() {
            self.plug_ktime_s = ktime_s;
        }
        self.armed_ct = charge_type;
        self.next_ms = now_ms.saturating_add(ADV_FIRST_CAPTURE_DELAY_MS);
        self.retries = 0;
    }

    pub fn observe(
        &mut self,
        online: Option<bool>,
        charge_type: i64,
        now_ms: u64,
        ktime_s: Option<f64>,
    ) -> AdvCaptureAction {
        let Some(is_online) = online else {
            // Preserve last known online state across transient sysfs read glitches.
            return AdvCaptureAction::None;
        };
        let was_online = self.last_online;
        self.last_online = Some(is_online);
        if !is_online {
            let need_clear = was_online != Some(false) || self.next_ms != 0;
            self.initial_plug_ktime_s = None;
            self.plug_ktime_s = None;
            self.armed_ct = 0;
            self.next_ms = 0;
            self.retries = 0;
            return if need_clear {
                AdvCaptureAction::Clear
            } else {
                AdvCaptureAction::None
            };
        }

        let is_fast = matches!(charge_type, 6 | 8 | 14 | 15);
        if was_online != Some(true) {
            // Fresh plug-in (`was_online == Some(false)` or `service.rs` handoff `initial_plug_ktime_s`)
            // clears any leftover `.session_adv` and anchors `plug_ktime_s` to isolate this session.
            // Pure cold startup while already online (`was_online == None && initial_plug_ktime_s == None`)
            // preserves existing `.session_adv` until a fresh capture atomically overwrites it.
            let handed_off = self.initial_plug_ktime_s.take();
            let fresh_plug = was_online == Some(false) || handed_off.is_some();
            self.plug_ktime_s = if was_online == Some(false) {
                ktime_s
            } else {
                handed_off
            };
            self.armed_ct = charge_type;
            self.next_ms = now_ms.saturating_add(ADV_FIRST_CAPTURE_DELAY_MS);
            self.retries = 0;
            return if fresh_plug {
                AdvCaptureAction::Clear
            } else {
                AdvCaptureAction::None
            };
        }
        if is_fast && charge_type != self.armed_ct {
            let is_pd_to_fast = self.armed_ct == 6 && matches!(charge_type, 8 | 14 | 15);
            if self.armed_ct == 0 || !matches!(self.armed_ct, 6 | 8 | 14 | 15) || is_pd_to_fast {
                // Upgrade from DCP/unknown/basic-PD to fast-charge protocol: keep original
                // `plug_ktime_s` so earlier `PD_SOURCECAP_DONE` / `SourceCap` / `EMark` survive.
                self.armed_ct = charge_type;
                self.next_ms = now_ms.saturating_add(ADV_FIRST_CAPTURE_DELAY_MS);
                self.retries = 0;
            } else {
                // Protocol switch mid-session
                self.plug_ktime_s = ktime_s;
                self.armed_ct = charge_type;
                self.next_ms = now_ms.saturating_add(ADV_FIRST_CAPTURE_DELAY_MS);
                self.retries = 0;
            }
            return AdvCaptureAction::None;
        }
        if !is_fast && matches!(self.armed_ct, 6 | 8 | 14 | 15) {
            // Dropped back to 5V/unknown: clear armed_ct so re-entering the same fast proto re-arms.
            self.armed_ct = charge_type;
            if self.plug_ktime_s.is_none() {
                self.plug_ktime_s = ktime_s;
            }
            return AdvCaptureAction::None;
        }
        if self.next_ms != 0 && now_ms >= self.next_ms {
            let is_retry = self.retries > 0;
            self.next_ms = 0;
            return AdvCaptureAction::Capture {
                plug_ktime_s: self.plug_ktime_s,
                is_retry,
            };
        }
        AdvCaptureAction::None
    }

    pub fn note_capture_result(&mut self, charge_type: i64, now_ms: u64, info: &AdvSessionInfo) {
        let need_retry = match charge_type {
            8 | 15 => !info.has_any_pdo(),
            14 => !info.captured || (info.adapter_t.is_empty() && info.cur_sid.is_empty()),
            _ => false,
        };
        if need_retry && self.retries == 0 {
            self.retries = 1;
            self.next_ms = now_ms.saturating_add(ADV_RETRY_CAPTURE_DELAY_MS);
        }
    }
}

/// Stream any byte source (such as `dmesg` stdout) to EOF without truncating newest tail lines,
/// tolerating arbitrary non-UTF-8 kernel bytes and retaining only the last `ADV_MAX_DMESG_LINES`
/// sanitized `OPLUS_CHG` lines.
pub(crate) fn collect_oplus_dmesg_tail_from_reader<R: BufRead>(mut reader: R) -> String {
    let mut ring: VecDeque<String> = VecDeque::with_capacity(1024);
    let mut line_buf: Vec<u8> = Vec::with_capacity(256);
    loop {
        line_buf.clear();
        match reader.read_until(b'\n', &mut line_buf) {
            Ok(0) => break,
            Ok(_) => {
                if !contains_subslice(&line_buf, b"OPLUS_CHG") {
                    continue;
                }
                let lossy = String::from_utf8_lossy(&line_buf);
                let line = lossy.trim_end_matches(['\r', '\n']);
                if is_sensitive_kmsg_line(line) {
                    continue;
                }
                if ring.len() >= ADV_MAX_DMESG_LINES {
                    ring.pop_front();
                }
                ring.push_back(line.to_string());
            }
            Err(_) => break,
        }
    }
    let mut buf = String::new();
    for l in ring {
        buf.push_str(&l);
        buf.push('\n');
    }
    buf
}

fn read_dmesg_oplus_tail() -> String {
    let Ok(mut child) = Command::new(find_cmd("dmesg"))
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
    else {
        return String::new();
    };
    let tail = if let Some(stdout) = child.stdout.take() {
        collect_oplus_dmesg_tail_from_reader(BufReader::new(stdout))
    } else {
        let _ = child.kill();
        String::new()
    };
    let _ = child.wait();
    tail
}

pub fn session_adv_sig(env: &SysEnv) -> String {
    let p = env.session_adv_file();
    match fs::metadata(&p) {
        Ok(m) => {
            let mtime = m
                .modified()
                .ok()
                .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
                .map_or(0, |d| d.as_nanos());
            format!("{}:{}", m.len(), mtime)
        }
        Err(_) => String::new(),
    }
}

pub fn capture_session_adv_info(env: &SysEnv, plug_ktime_s: Option<f64>) -> AdvSessionInfo {
    if env.dry_run {
        return AdvSessionInfo::default();
    }
    let raw = read_dmesg_oplus_tail();
    let mut info = parse_dmesg_adv_info(&raw, plug_ktime_s);
    // Re-check usb online before persisting so an unplug race never resurrects stale cache.
    if info.captured && read_trimmed(&env.usb_online_file).as_deref() == Some("1") {
        if let Some(prev_raw) = read_full(&env.session_adv_file()) {
            let prev = AdvSessionInfo::parse_kv(&prev_raw);
            info.merge_missing_from(&prev);
        }
        let _ = write_atomic(&env.session_adv_file(), &info.serialize_kv(), 0o644, false);
    }
    info
}

pub fn clear_session_adv_info(env: &SysEnv) {
    let _ = fs::remove_file(env.session_adv_file());
}

/// Completed result emitted by `AdvAsyncWorker` for main-loop logging and retry scheduling.
#[derive(Clone, Debug)]
pub struct AdvCaptureOutcome {
    pub generation: u64,
    pub charge_type: i64,
    pub plug_ktime_s: Option<f64>,
    pub is_retry: bool,
    pub info: AdvSessionInfo,
}

struct InFlightGuard(Arc<AtomicBool>);

impl Drop for InFlightGuard {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Release);
    }
}

/// Single-slot background worker keeping `dmesg` subprocess scanning completely off the
/// 200ms PID/FAILSAFE control loop. Generation gating + `persist_lock` prevent an unplug-racing
/// worker from resurrecting a stale `.session_adv`.
#[derive(Clone, Default)]
pub struct AdvAsyncWorker {
    in_flight: Arc<AtomicBool>,
    generation: Arc<AtomicU64>,
    persist_lock: Arc<Mutex<()>>,
    outcome: Arc<Mutex<Option<AdvCaptureOutcome>>>,
}

impl AdvAsyncWorker {
    pub fn cancel_and_clear(&self, env: &SysEnv) {
        if let Ok(_g) = self.persist_lock.lock() {
            self.generation.fetch_add(1, Ordering::AcqRel);
            if let Ok(mut slot) = self.outcome.lock() {
                *slot = None;
            }
            clear_session_adv_info(env);
        }
    }

    pub fn poll_outcome(&self) -> Option<AdvCaptureOutcome> {
        let cur_gen = self.generation.load(Ordering::Acquire);
        let mut slot = self.outcome.try_lock().ok()?;
        let out = slot.take()?;
        (out.generation == cur_gen).then_some(out)
    }

    pub fn is_in_flight(&self) -> bool {
        self.in_flight.load(Ordering::Acquire)
    }

    pub fn spawn_capture(
        &self,
        env: SysEnv,
        charge_type: i64,
        plug_ktime_s: Option<f64>,
        is_retry: bool,
    ) -> bool {
        if env.dry_run {
            return false;
        }
        if self
            .in_flight
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return false;
        }
        let my_gen = self.generation.load(Ordering::Acquire);
        let in_flight = Arc::clone(&self.in_flight);
        let generation = Arc::clone(&self.generation);
        let persist_lock = Arc::clone(&self.persist_lock);
        let outcome = Arc::clone(&self.outcome);
        let spawn_res = thread::Builder::new()
            .name("cvchg-adv".to_string())
            .spawn(move || {
                let _guard = InFlightGuard(in_flight);
                let raw = read_dmesg_oplus_tail();
                let mut info = parse_dmesg_adv_info(&raw, plug_ktime_s);
                let valid = if let Ok(_p) = persist_lock.lock() {
                    if generation.load(Ordering::Acquire) == my_gen
                        && read_trimmed(&env.usb_online_file).as_deref() == Some("1")
                    {
                        if info.captured {
                            if let Some(prev_raw) = read_full(&env.session_adv_file()) {
                                let prev = AdvSessionInfo::parse_kv(&prev_raw);
                                info.merge_missing_from(&prev);
                            }
                            let _ = write_atomic(
                                &env.session_adv_file(),
                                &info.serialize_kv(),
                                0o644,
                                false,
                            );
                        }
                        true
                    } else {
                        false
                    }
                } else {
                    false
                };
                if valid {
                    if let Ok(mut slot) = outcome.lock() {
                        *slot = Some(AdvCaptureOutcome {
                            generation: my_gen,
                            charge_type,
                            plug_ktime_s,
                            is_retry,
                            info,
                        });
                    }
                }
            });
        if spawn_res.is_err() {
            self.in_flight.store(false, Ordering::Release);
            return false;
        }
        true
    }
}

fn read_first_existing_trimmed(candidates: &[&Path]) -> Option<String> {
    for p in candidates {
        if let Some(v) = read_trimmed(p).filter(|s| !s.is_empty()) {
            return Some(v);
        }
    }
    None
}

fn extract_voters_from_status(env: &SysEnv, node: &str, targets: &[&str]) -> Vec<String> {
    let Some(content) = read_full(&env.vot_dir.join(node).join("status")) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for line in content.lines() {
        if let VotableStatusLine::Vote {
            client,
            enabled,
            val,
        } = parse_votable_status_line(line)
        {
            if targets.contains(&client) {
                out.push(format!("{}=en={} v={}", client, u8::from(enabled), val));
            }
        }
    }
    out
}

/// Read-only `webui adv_info [refresh]` response combining `logs/.session_adv` handshake cache
/// with live `battery_log`, `oplus_chg` sysfs attributes, and single-snapshot votable limits.
pub fn cmd_adv_info(env: &SysEnv, refresh: bool) -> String {
    let online = read_trimmed(&env.usb_online_file).as_deref() == Some("1");
    let mut refresh_miss = false;
    let session = if !online {
        // Fail-closed when unplugged: never display stale `.session_adv` left behind by an abnormal exit.
        AdvSessionInfo::default()
    } else if refresh && !env.dry_run {
        let cached = read_full(&env.session_adv_file()).map(|s| AdvSessionInfo::parse_kv(&s));
        let start_kt = cached
            .as_ref()
            .filter(|c| c.plug_ktime_ms > 0)
            .map(|c| c.plug_ktime_ms as f64 / 1000.0);
        let fresh = capture_session_adv_info(env, start_kt);
        if fresh.captured {
            fresh
        } else {
            refresh_miss = true;
            cached.unwrap_or_default()
        }
    } else {
        read_full(&env.session_adv_file())
            .map(|s| AdvSessionInfo::parse_kv(&s))
            .unwrap_or_default()
    };

    let batt = read_battery_log(env);
    let ct = batt.as_ref().map_or(0, |b| b.charge_type);
    let is_ufcs_live = online && (ct == 15 || (ct == 0 && session.adapter_t.starts_with("ufcs")));
    let is_pps_live = online && (ct == 8 || (ct == 0 && session.adapter_t == "pps"));
    let is_vooc_live =
        online && (matches!(ct, 13 | 14) || (ct == 0 && session.adapter_t.contains("vooc")));

    let common_dir = env.adp_file.parent().unwrap_or_else(|| Path::new("/"));
    let oplus_root = common_dir
        .parent()
        .unwrap_or_else(|| Path::new("/sys/devices/virtual/oplus_chg"));
    let usb_dir = oplus_root.join("usb");
    let wired_dir = oplus_root.join("wired");
    let ps_usb_dir = env
        .usb_online_file
        .parent()
        .unwrap_or_else(|| Path::new("/sys/class/power_supply/usb"));
    let usb_real_type = read_first_existing_trimmed(&[
        &usb_dir.join("usb_real_type"),
        &wired_dir.join("usb_real_type"),
        &common_dir.join("real_type"),
    ])
    .unwrap_or_default();
    let proto_type = read_trimmed(&common_dir.join("protocol_type")).unwrap_or_default();
    let fast_chg_type = read_first_existing_trimmed(&[
        &usb_dir.join("fast_chg_type"),
        &ps_usb_dir.join("fast_chg_type"),
        &common_dir.join("fast_chg_type"),
    ])
    .unwrap_or_default();
    let cc_orient = read_first_existing_trimmed(&[
        &usb_dir.join("typec_cc_orientation"),
        &common_dir.join("typec_cc_orientation"),
        &wired_dir.join("typec_cc_orientation"),
    ])
    .unwrap_or_default();
    let typec_compliant = read_first_existing_trimmed(&[
        &usb_dir.join("usb_typec_compliant"),
        &wired_dir.join("usb_typec_compliant"),
        &common_dir.join("usb_typec_compliant"),
    ])
    .unwrap_or_default();
    let adp_pw = read_trimmed(&env.adp_file).unwrap_or_default();
    let cpa_pw = read_trimmed(&env.cpa_file).unwrap_or_default();
    let ppschg_ing = read_first_existing_trimmed(&[
        &env.batt_dir.join("ppschg_ing"),
        &oplus_root.join("battery").join("ppschg_ing"),
    ])
    .and_then(|s| parse_i64_strict(&s));
    let pps_pw_active =
        (is_pps_live && ppschg_ing != Some(0)) || (is_ufcs_live && ppschg_ing == Some(1));
    let pps_pw = if pps_pw_active {
        read_first_existing_trimmed(&[
            &env.batt_dir.join("ppschg_power"),
            &oplus_root.join("battery").join("ppschg_power"),
            &common_dir.join("ppschg_power"),
        ])
        .map(|raw| normalize_pps_power_mw(&raw))
        .unwrap_or_default()
    } else {
        String::new()
    };
    let dev_pw = read_trimmed(&common_dir.join("device_power")).unwrap_or_default();
    let batt_res = read_trimmed(&env.ps_batt_dir.join("resistance")).unwrap_or_default();

    // Only export voters for the currently active fast-charge protocol so stale kernel votes
    // from a prior charger (e.g. UFCS BASE_MAX_VOTER=3000) never pollute PPS/SVOOC/PD sessions.
    let ufcs_votes = if is_ufcs_live {
        extract_voters_from_status(
            env,
            "UFCS_CURR",
            &[
                "MAX_VOTER",
                "BASE_MAX_VOTER",
                "ADAPTER_IMAX_VOTER",
                "CABLE_MAX_VOTER",
            ],
        )
    } else {
        Vec::new()
    };
    let pps_votes = if is_pps_live {
        extract_voters_from_status(
            env,
            "PPS_CURR",
            &["MAX_VOTER", "BASE_MAX_VOTER", "CABLE_MAX_VOTER"],
        )
    } else {
        Vec::new()
    };

    let mut out = String::with_capacity(1024);
    out.push_str("RESULT=ok\n");
    out.push_str(&format!("ONLINE={}\n", u8::from(online)));
    if let Some(ref b) = batt {
        out.push_str(&format!("CHARGE_TYPE={}\n", b.charge_type));
        out.push_str(&format!("VBUS_MV={}\n", b.wired_vbus_mv));
        out.push_str(&format!("IBAT_RAW_MA={}\n", b.ibat_raw));
        // `battery_log` `vooc_sid` / `adapter_id` are VOOC-exclusive columns that retain stale
        // values after switching to PPS/UFCS/PD or unplugging; only emit them on live VOOC/SVOOC.
        let (blog_vooc_sid, blog_adapter_id) = if is_vooc_live {
            (
                b.vooc_sid
                    .map_or_else(String::new, |v| format!("0x{:x}", v)),
                b.adapter_id
                    .map_or_else(String::new, |v| format!("0x{:x}", v)),
            )
        } else {
            (String::new(), String::new())
        };
        out.push_str(&format!("BLOG_VOOC_SID={}\n", blog_vooc_sid));
        out.push_str(&format!("BLOG_ADAPTER_ID={}\n", blog_adapter_id));
    } else {
        out.push_str("CHARGE_TYPE=0\nVBUS_MV=0\nIBAT_RAW_MA=0\nBLOG_VOOC_SID=\nBLOG_ADAPTER_ID=\n");
    }
    out.push_str(&format!("USB_REAL_TYPE={}\n", sanitize_val(&usb_real_type, 32)));
    out.push_str(&format!("PROTOCOL_TYPE={}\n", sanitize_val(&proto_type, 32)));
    out.push_str(&format!("FAST_CHG_TYPE={}\n", sanitize_val(&fast_chg_type, 32)));
    out.push_str(&format!("CC_ORIENTATION={}\n", sanitize_val(&cc_orient, 16)));
    out.push_str(&format!(
        "TYPEC_COMPLIANT={}\n",
        sanitize_val(&typec_compliant, 16)
    ));
    out.push_str(&format!("LIVE_ADAPTER_POWER_MW={}\n", sanitize_val(&adp_pw, 24)));
    out.push_str(&format!("LIVE_CPA_POWER_MW={}\n", sanitize_val(&cpa_pw, 24)));
    out.push_str(&format!("LIVE_PPS_POWER_MW={}\n", sanitize_val(&pps_pw, 24)));
    out.push_str(&format!("LIVE_DEVICE_POWER_MW={}\n", sanitize_val(&dev_pw, 24)));
    out.push_str(&format!("BATT_RESISTANCE_RAW={}\n", sanitize_val(&batt_res, 24)));
    out.push_str(&format!("UFCS_VOTERS={}\n", ufcs_votes.join("|")));
    out.push_str(&format!("PPS_VOTERS={}\n", pps_votes.join("|")));
    out.push_str(&format!("ADV_REFRESH_MISS={}\n", u8::from(refresh_miss)));
    out.push_str(&session.serialize_kv());
    out
}
