//! 部品ごとの線形弾性と定常熱伝導の解析。
//!
//! 部品をvoxel格子にし、材料のcellを8節点の六面体要素として解く。荷重、拘束、発熱、放熱を
//! 掛ける領域は、軸平行のboxか、ネジ固定、keepout、コネクタ開口への参照で指定し、部品の
//! 表面の面へ解決する。Boolean後の面番号は使わない。
//!
//! 応力は要素の8隅で求める。平らな面では表面の応力に当たる。曲面を近似する格子の段の内角は、
//! 格子と相似な応力集中を持ち、細分しても下がらない過大な値を与える。形状の鋭い内角と拘束域の
//! 縁は特異点であり、細分するほど値が増える。格子間隔h、2h、4hで解き、判定に使う量の差が
//! 細分とともに縮まなければ評価しない。収束した量は残りの差を見積もって安全側に外挿し、上限と
//! 比べる。拘束と荷重の近傍の応力は判定せず、未評価として残す。
//!
//! 強度のケースでは、薄い壁を厚さ方向に1要素の六面体 (壁の要素) で表し、要素の面を壁の面に
//! 合わせる。壁でない薄い部材と丸みの周りは、cellを最大3段まで8分割する (`Refinement`)。3つの
//! 格子は同じ段を基準の間隔h、2h、4hに適用したもので、各所の面内の一辺はs、2s、4sとなる。
//! 壁の要素と八分木のcellは揃わないため、互いの面に乗る節点を線形補間の拘束でつなぎ
//! (`boxmesh`)、連立方程式は代数的マルチグリッドを前処理とする共役勾配法で解く (`amg`)。

use crate::amg::{Csr, Hierarchy};
use crate::boxmesh::{Block, BoxMesh, Patch, Rank, face_axes};
use crate::octree::{CORNERS, Cell, Tree};
use crate::voxel::Grid;
use crate::{
    Anchor, COORDINATE_LIMIT_MM, Check, Direction, Location, MAX_LOCATIONS, Material, Model,
    Operation, Part, Rule, Shape, Status, identifier,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeSet, HashMap, HashSet};
use std::ops::Range;

/// 1つのmodelが持てる解析ケースの上限。種類ごとである。
const MAX_CASES: usize = 100;
/// 1つの解析ケースが持てる領域の上限。
const MAX_REGIONS: usize = 100;

/// 荷重、拘束、発熱、放熱を掛ける部品表面の領域。格子の露出した面のうち、面の中心が
/// 領域に入るものを選ぶ。参照による領域は、格子の段を含めるため`2·voxel_mm`だけ広げる。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Region {
    /// 部品の表面すべて。
    Surface,
    /// 軸平行のbox内の表面。単位はmm。
    Box { min: [f64; 3], max: [f64; 3] },
    /// ネジ固定。baseの部品では下穴の壁 (下穴の径の円筒、境目から先端まで)、clampの部品では
    /// 頭の座面 (頭の外径の円板)。
    Fastener { id: String },
    /// keepoutの箱 (clearanceを含めない) に接する表面。
    Keepout { id: String },
    /// コネクタ開口の縁の表面。
    Connector { id: String },
}

/// 領域へ掛ける力。合計の力を領域の表面へ一様に分布させる。単位はN。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Force {
    pub region: Region,
    pub newtons: [f64; 3],
}

/// 部品1つの線形弾性の荷重ケース。表面荷重に加え、自重・加速度荷重や定常温度場による熱膨張・
/// 熱応力の連成を扱える。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StructuralCase {
    pub id: String,
    pub part: String,
    /// 変位を0に拘束する領域。
    pub supports: Vec<Region>,
    #[serde(default)]
    pub forces: Vec<Force>,
    /// 体積力として部品全体へ掛ける加速度 (例えば-Z向き1Gの自重は`[0, 0, -9.80665]`)。単位はm/s²。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub acceleration_m_per_s2: Option<[f64; 3]>,
    /// 熱膨張・熱応力を連成する同じ部品の定常熱伝導ケースのid。`reference_temperature_c`と組で与える。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thermal_case: Option<String>,
    /// 熱ひずみが0となる基準温度。単位は°C。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference_temperature_c: Option<f64>,
    /// 許容応力を割る安全率。1以上。
    pub safety_factor: f64,
    /// 許す最大の変位。省略すると変位を判定しない。単位はmm。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_deflection_mm: Option<f64>,
    /// 解析の格子間隔。省略するとpolicyの`voxel_mm`。2倍と4倍の格子でも解く。単位はmm。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub voxel_mm: Option<f64>,
}

/// 領域へ入る熱量。領域の表面へ一様に分布させる。単位はW。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HeatInput {
    pub region: Region,
    pub watts: f64,
}

/// 領域の温度を固定する。単位は°C。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FixedTemperature {
    pub region: Region,
    pub celsius: f64,
}

/// 領域の表面から周囲の空気への対流。熱伝達係数はW/(m²·K)、周囲温度は°C。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Convection {
    pub region: Region,
    pub h_w_per_m2k: f64,
    pub ambient_c: f64,
}

/// 部品1つの定常熱伝導のケース。筐体内の空気は、利用者が与える周囲温度として扱う。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ThermalCase {
    pub id: String,
    pub part: String,
    #[serde(default)]
    pub heat_inputs: Vec<HeatInput>,
    #[serde(default)]
    pub fixed_temperatures: Vec<FixedTemperature>,
    #[serde(default)]
    pub convection: Vec<Convection>,
    /// 部品のどこでも超えてはならない温度。単位は°C。
    pub max_temperature_c: f64,
    /// 解析の格子間隔。省略するとpolicyの`voxel_mm`。2倍と4倍の格子でも解く。単位はmm。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub voxel_mm: Option<f64>,
}

/// 部品1つの固有振動数 (モーダル) 解析のケース。拘束した部品の第1次固有振動数を求め、
/// 下限`min_frequency_hz`以上であること、および指定した加振周波数帯と共振しないことを確かめる。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ModalCase {
    pub id: String,
    pub part: String,
    /// 変位を0に拘束する領域。
    pub supports: Vec<Region>,
    /// 第1次固有振動数に要求する下限。単位はHz。
    pub min_frequency_hz: f64,
    /// モータ回転数や駆動高調波などの既知の加振周波数一覧。単位はHz。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub excitation_hz: Vec<f64>,
    /// 各加振周波数`f_exc`に対して要求する相対離調余裕 `|f_1 - f_exc| / f_exc >= min_resonance_margin`。
    /// `excitation_hz`を与える場合は必須。範囲は (0, 0.95]。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_resonance_margin: Option<f64>,
    /// 解析の格子間隔。省略するとpolicyの`voxel_mm`。2倍と4倍の格子でも解く。単位はmm。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub voxel_mm: Option<f64>,
}

/// 収納物・搭載物 (工具、基板、ケーブル束など、部品として形状を持たない物) の質量と重心。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Payload {
    pub id: String,
    /// 質量。単位はg。
    pub mass_g: f64,
    /// 組立座標での重心。単位はmm。
    pub center: [f64; 3],
}

fn default_down_direction() -> Direction {
    Direction::MinusZ
}

/// 部品群と収納物を合わせた重心・接地凸包・静的転倒角の解析ケース。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StabilityCase {
    pub id: String,
    /// 一体で静止・転倒する部品のid一覧。
    pub parts: Vec<String>,
    /// 重力の向き。省略すると`minus_z`。
    #[serde(default = "default_down_direction")]
    pub down: Direction,
    /// どの方向へ傾けても転倒しない最小静的転倒角の下限。単位は度。
    pub min_tip_angle_deg: f64,
    /// 収納物・搭載物の質量と重心。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub payloads: Vec<Payload>,
    /// 体積と接地面を測る格子間隔。省略するとpolicyの`voxel_mm`。2倍と4倍の格子とも比べる。単位はmm。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub voxel_mm: Option<f64>,
}

/// modelが持つ解析ケース。
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Analyses {
    #[serde(default)]
    pub structural: Vec<StructuralCase>,
    #[serde(default)]
    pub thermal: Vec<ThermalCase>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub modal: Vec<ModalCase>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub stability: Vec<StabilityCase>,
}

impl Analyses {
    pub fn is_empty(&self) -> bool {
        self.structural.is_empty()
            && self.thermal.is_empty()
            && self.modal.is_empty()
            && self.stability.is_empty()
    }

    /// 参照先、値域、材料定数の有無を確かめる。
    pub(crate) fn validate(&self, model: &Model) -> Result<(), String> {
        if self.structural.len() > MAX_CASES
            || self.thermal.len() > MAX_CASES
            || self.modal.len() > MAX_CASES
            || self.stability.len() > MAX_CASES
        {
            return Err(format!(
                "at most {MAX_CASES} analysis cases of each kind are supported"
            ));
        }
        let temperature = |value: f64| value.is_finite() && (-273.15..=2000.0).contains(&value);
        let mut ids = BTreeSet::new();
        for case in &self.thermal {
            let owner = format!("thermal case {}", case.id);
            if !identifier(&case.id) || !ids.insert(&case.id) {
                return Err(format!(
                    "invalid or duplicate analysis case id: {}",
                    case.id
                ));
            }
            validate_pitch(case.voxel_mm, &owner)?;
            let part = case_part(model, &case.part, &owner)?;
            let regions: Vec<&Region> = case
                .heat_inputs
                .iter()
                .map(|h| &h.region)
                .chain(case.fixed_temperatures.iter().map(|t| &t.region))
                .chain(case.convection.iter().map(|c| &c.region))
                .collect();
            validate_regions(model, part, &regions, &owner)?;
            // 熱の出口が無ければ定常解が定まらない。
            if case.convection.is_empty() && case.fixed_temperatures.is_empty() {
                return Err(format!(
                    "{owner}: at least one convection or fixed temperature is required"
                ));
            }
            for input in &case.heat_inputs {
                if !input.watts.is_finite() || !(0.0..=1e4).contains(&input.watts) {
                    return Err(format!("{owner}: watts must be in [0, 10000]"));
                }
            }
            for fixed in &case.fixed_temperatures {
                if !temperature(fixed.celsius) {
                    return Err(format!("{owner}: celsius must be in [-273.15, 2000]"));
                }
            }
            for convection in &case.convection {
                if !convection.h_w_per_m2k.is_finite()
                    || !(0.0..=1e6).contains(&convection.h_w_per_m2k)
                    || convection.h_w_per_m2k == 0.0
                    || !temperature(convection.ambient_c)
                {
                    return Err(format!(
                        "{owner}: convection needs h_w_per_m2k in (0, 1e6] and ambient_c in [-273.15, 2000]"
                    ));
                }
            }
            if !temperature(case.max_temperature_c) {
                return Err(format!(
                    "{owner}: max_temperature_c must be in [-273.15, 2000]"
                ));
            }
            let material = case_material(model, part, &owner)?;
            if material.thermal_conductivity_w_per_mk.is_none() {
                return Err(format!(
                    "{owner}: material {} needs thermal_conductivity_w_per_mk",
                    material.id
                ));
            }
        }
        for case in &self.structural {
            let owner = format!("structural case {}", case.id);
            if !identifier(&case.id) || !ids.insert(&case.id) {
                return Err(format!(
                    "invalid or duplicate analysis case id: {}",
                    case.id
                ));
            }
            validate_pitch(case.voxel_mm, &owner)?;
            let part = case_part(model, &case.part, &owner)?;
            let regions: Vec<&Region> = case
                .supports
                .iter()
                .chain(case.forces.iter().map(|f| &f.region))
                .collect();
            validate_regions(model, part, &regions, &owner)?;
            let has_load = !case.forces.is_empty()
                || case.acceleration_m_per_s2.is_some()
                || case.thermal_case.is_some();
            if case.supports.is_empty() || !has_load {
                return Err(format!(
                    "{owner}: at least one support and at least one load (force, acceleration_m_per_s2, or thermal_case) are required"
                ));
            }
            for force in &case.forces {
                if force
                    .newtons
                    .iter()
                    .any(|v| !v.is_finite() || v.abs() > 1e7)
                    || force.newtons.iter().all(|v| *v == 0.0)
                {
                    return Err(format!(
                        "{owner}: force must be finite, non-zero and within 1e7 N"
                    ));
                }
            }
            let material = case_material(model, part, &owner)?;
            if let Some(acc) = case.acceleration_m_per_s2 {
                if acc.iter().any(|v| !v.is_finite() || v.abs() > 1e5)
                    || acc.iter().all(|v| *v == 0.0)
                {
                    return Err(format!(
                        "{owner}: acceleration_m_per_s2 must be finite, non-zero and within 1e5 m/s²"
                    ));
                }
                if material.density_kg_per_m3.is_none() {
                    return Err(format!(
                        "{owner}: material {} needs density_kg_per_m3 for acceleration_m_per_s2",
                        material.id
                    ));
                }
            }
            if case.thermal_case.is_some() != case.reference_temperature_c.is_some() {
                return Err(format!(
                    "{owner}: thermal_case and reference_temperature_c must be given together"
                ));
            }
            if let (Some(tc_id), Some(t_ref)) = (&case.thermal_case, case.reference_temperature_c) {
                if !temperature(t_ref) {
                    return Err(format!(
                        "{owner}: reference_temperature_c must be in [-273.15, 2000]"
                    ));
                }
                let thermal = self
                    .thermal
                    .iter()
                    .find(|t| &t.id == tc_id)
                    .ok_or_else(|| format!("{owner}: unknown thermal_case {tc_id}"))?;
                if thermal.part != case.part {
                    return Err(format!(
                        "{owner}: thermal_case {tc_id} is on part {}, not {}",
                        thermal.part, case.part
                    ));
                }
                if material.thermal_expansion_per_k.is_none()
                    || material.thermal_conductivity_w_per_mk.is_none()
                {
                    return Err(format!(
                        "{owner}: material {} needs thermal_expansion_per_k and thermal_conductivity_w_per_mk",
                        material.id
                    ));
                }
            }
            if !case.safety_factor.is_finite() || !(1.0..=100.0).contains(&case.safety_factor) {
                return Err(format!("{owner}: safety_factor must be in [1, 100]"));
            }
            if let Some(limit) = case.max_deflection_mm
                && (!limit.is_finite() || limit <= 0.0 || limit > 1e3)
            {
                return Err(format!("{owner}: max_deflection_mm must be in (0, 1000]"));
            }
            if material.elastic.is_none() || material.allowable_stress_mpa.is_none() {
                return Err(format!(
                    "{owner}: material {} needs elastic and allowable_stress_mpa",
                    material.id
                ));
            }
            let layered = part
                .adopted_plan()
                .is_some_and(|plan| plan.process.layering().is_some());
            if layered && material.interlayer_allowable_stress_mpa.is_none() {
                return Err(format!(
                    "{owner}: material {} needs interlayer_allowable_stress_mpa because part {} is built in layers",
                    material.id, part.id
                ));
            }
        }
        for case in &self.modal {
            let owner = format!("modal case {}", case.id);
            if !identifier(&case.id) || !ids.insert(&case.id) {
                return Err(format!(
                    "invalid or duplicate analysis case id: {}",
                    case.id
                ));
            }
            validate_pitch(case.voxel_mm, &owner)?;
            let part = case_part(model, &case.part, &owner)?;
            let regions: Vec<&Region> = case.supports.iter().collect();
            validate_regions(model, part, &regions, &owner)?;
            if case.supports.is_empty() {
                return Err(format!("{owner}: at least one support is required"));
            }
            if !case.min_frequency_hz.is_finite()
                || case.min_frequency_hz <= 0.0
                || case.min_frequency_hz > 1e6
            {
                return Err(format!("{owner}: min_frequency_hz must be in (0, 1e6]"));
            }
            if case.excitation_hz.len() > MAX_REGIONS {
                return Err(format!(
                    "{owner}: at most {MAX_REGIONS} excitation frequencies are supported"
                ));
            }
            for &freq in &case.excitation_hz {
                if !freq.is_finite() || freq <= 0.0 || freq > 1e6 {
                    return Err(format!(
                        "{owner}: excitation_hz entries must be finite and in (0, 1e6]"
                    ));
                }
            }
            if !case.excitation_hz.is_empty() && case.min_resonance_margin.is_none() {
                return Err(format!(
                    "{owner}: min_resonance_margin is required when excitation_hz is non-empty"
                ));
            }
            if let Some(margin) = case.min_resonance_margin
                && (!margin.is_finite() || margin <= 0.0 || margin > 0.95)
            {
                return Err(format!(
                    "{owner}: min_resonance_margin must be in (0, 0.95]"
                ));
            }
            let material = case_material(model, part, &owner)?;
            if material.elastic.is_none() || material.density_kg_per_m3.is_none() {
                return Err(format!(
                    "{owner}: material {} needs elastic and density_kg_per_m3",
                    material.id
                ));
            }
        }
        for case in &self.stability {
            let owner = format!("stability case {}", case.id);
            if !identifier(&case.id) || !ids.insert(&case.id) {
                return Err(format!(
                    "invalid or duplicate analysis case id: {}",
                    case.id
                ));
            }
            validate_pitch(case.voxel_mm, &owner)?;
            if case.parts.is_empty() {
                return Err(format!("{owner}: at least one part is required"));
            }
            let mut seen_parts = BTreeSet::new();
            for part_id in &case.parts {
                if !seen_parts.insert(part_id) {
                    return Err(format!("{owner}: duplicate part {part_id}"));
                }
                let part = case_part(model, part_id, &owner)?;
                let material = case_material(model, part, &owner)?;
                if material.density_kg_per_m3.is_none() {
                    return Err(format!(
                        "{owner}: material {} needs density_kg_per_m3",
                        material.id
                    ));
                }
            }
            if !case.min_tip_angle_deg.is_finite()
                || !(0.0..=89.0).contains(&case.min_tip_angle_deg)
            {
                return Err(format!("{owner}: min_tip_angle_deg must be in [0, 89]"));
            }
            if case.payloads.len() > MAX_REGIONS {
                return Err(format!(
                    "{owner}: at most {MAX_REGIONS} payloads are supported"
                ));
            }
            let mut payload_ids = BTreeSet::new();
            for payload in &case.payloads {
                if !identifier(&payload.id) || !payload_ids.insert(&payload.id) {
                    return Err(format!(
                        "{owner}: invalid or duplicate payload id {}",
                        payload.id
                    ));
                }
                if !payload.mass_g.is_finite() || payload.mass_g <= 0.0 || payload.mass_g > 1e9 {
                    return Err(format!(
                        "{owner}: payload {} mass_g must be in (0, 1e9]",
                        payload.id
                    ));
                }
                if payload
                    .center
                    .iter()
                    .any(|v| !v.is_finite() || v.abs() > COORDINATE_LIMIT_MM)
                {
                    return Err(format!(
                        "{owner}: payload {} center must be finite and within ±{COORDINATE_LIMIT_MM:.0} mm",
                        payload.id
                    ));
                }
            }
        }
        Ok(())
    }
}

fn validate_pitch(voxel_mm: Option<f64>, owner: &str) -> Result<(), String> {
    match voxel_mm {
        Some(pitch) if !pitch.is_finite() || !(0.01..=10.0).contains(&pitch) => Err(format!(
            "{owner}: voxel_mm must be finite and in [0.01, 10]"
        )),
        _ => Ok(()),
    }
}

fn case_part<'a>(model: &'a Model, id: &str, owner: &str) -> Result<&'a Part, String> {
    model
        .parts
        .iter()
        .find(|p| p.id == id)
        .ok_or_else(|| format!("{owner}: unknown part {id}"))
}

/// 部品の採用した製造案の材料。製造案が材料を持たなければ部品の材料。
fn case_material<'a>(model: &'a Model, part: &Part, owner: &str) -> Result<&'a Material, String> {
    let id = part
        .material_id()
        .ok_or_else(|| format!("{owner}: part {} has no material", part.id))?;
    model
        .materials
        .iter()
        .find(|m| &m.id == id)
        .ok_or_else(|| format!("{owner}: unknown material {id}"))
}

fn validate_regions(
    model: &Model,
    part: &Part,
    regions: &[&Region],
    owner: &str,
) -> Result<(), String> {
    if regions.len() > MAX_REGIONS {
        return Err(format!(
            "{owner}: at most {MAX_REGIONS} regions are supported"
        ));
    }
    for region in regions {
        match region {
            Region::Surface => {}
            Region::Box { min, max } => {
                if (0..3).any(|axis| {
                    !min[axis].is_finite() || !max[axis].is_finite() || min[axis] >= max[axis]
                }) {
                    return Err(format!("{owner}: region box needs finite min < max"));
                }
            }
            Region::Fastener { id } => {
                let fastener = model
                    .fasteners
                    .iter()
                    .find(|f| &f.id == id)
                    .ok_or_else(|| format!("{owner}: unknown fastener {id}"))?;
                if fastener.base != part.id && !fastener.clamp.contains(&part.id) {
                    return Err(format!(
                        "{owner}: fastener {id} does not hold part {}",
                        part.id
                    ));
                }
            }
            Region::Keepout { id } => {
                if !model.keepouts.iter().any(|k| &k.id == id) {
                    return Err(format!("{owner}: unknown keepout {id}"));
                }
            }
            Region::Connector { id } => {
                let connector = model
                    .connectors
                    .iter()
                    .find(|c| &c.id == id)
                    .ok_or_else(|| format!("{owner}: unknown connector {id}"))?;
                if connector.part != part.id {
                    return Err(format!(
                        "{owner}: connector {id} is not on part {}",
                        part.id
                    ));
                }
            }
        }
    }
    Ok(())
}

/// 格子間隔hと2hの解の相対差がこれを超えれば、収束していないとして評価しない。
const CONVERGENCE_TOLERANCE: f64 = 0.2;
/// 相対差の分母の下限。上限値に対する比。上限よりずっと小さい値どうしの差は、
/// 丸め誤差であっても相対差が大きくなるため、この値を下限とする。
const CONVERGENCE_FLOOR: f64 = 1e-3;
/// これ以下の相対差は、細分で縮まなくても収束したものとみなす。丸め誤差と、格子による
/// 形状の小さな違いを許す。
const NEGLIGIBLE_CHANGE: f64 = 0.01;
/// hと2hの差の、2hと4hの差に対する比の上限。収束の次数0.5 (比2^-0.5) に当たる。鋭い内角の
/// 応力は、細分を進めると比が1を超えるが、粗い格子では1に近い値で縮んで見える。
const MAX_SHRINK_RATIO: f64 = 0.7;

/// 一辺1の立方体の要素で、点`xi` (0〜1) での三線形形状関数の値。
fn shape_values(xi: [f64; 3]) -> [f64; 8] {
    std::array::from_fn(|a| {
        let corner = CORNERS[a];
        (0..3)
            .map(|axis| {
                if corner[axis] == 1 {
                    xi[axis]
                } else {
                    1.0 - xi[axis]
                }
            })
            .product()
    })
}

/// 一辺1の立方体の要素で、点`xi` (0〜1) での形状関数の勾配。
fn shape_gradients(xi: [f64; 3]) -> [[f64; 3]; 8] {
    std::array::from_fn(|a| {
        let corner = CORNERS[a];
        let factor = |axis: usize| {
            if corner[axis] == 1 {
                xi[axis]
            } else {
                1.0 - xi[axis]
            }
        };
        let slope = |axis: usize| if corner[axis] == 1 { 1.0 } else { -1.0 };
        [
            slope(0) * factor(1) * factor(2),
            factor(0) * slope(1) * factor(2),
            factor(0) * factor(1) * slope(2),
        ]
    })
}

/// 2×2×2のGauss点。重みはいずれも1/8である。
fn gauss_points() -> [[f64; 3]; 8] {
    let a = 0.5 - 0.5 / 3f64.sqrt();
    let b = 0.5 + 0.5 / 3f64.sqrt();
    std::array::from_fn(|k| {
        [
            if k & 1 == 0 { a } else { b },
            if k & 2 == 0 { a } else { b },
            if k & 4 == 0 { a } else { b },
        ]
    })
}

/// ひずみ (Voigt表記: xx, yy, zz, yz, xz, xy) を節点変位から求める行列。辺の長さ`size`の直方体の
/// 要素の、局所座標`xi` (0〜1) での値。
fn strain_matrix(xi: [f64; 3], size: [f64; 3]) -> [[f64; 24]; 6] {
    let gradients = shape_gradients(xi);
    let mut b = [[0.0; 24]; 6];
    for (a, g) in gradients.iter().enumerate() {
        let g: [f64; 3] = std::array::from_fn(|axis| g[axis] / size[axis]);
        let column = 3 * a;
        b[0][column] = g[0];
        b[1][column + 1] = g[1];
        b[2][column + 2] = g[2];
        b[3][column + 1] = g[2];
        b[3][column + 2] = g[1];
        b[4][column] = g[2];
        b[4][column + 2] = g[0];
        b[5][column] = g[1];
        b[5][column + 1] = g[0];
    }
    b
}

/// ヤング率1の等方性の弾性行列。
fn elasticity(poisson: f64) -> [[f64; 6]; 6] {
    let factor = 1.0 / ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    std::array::from_fn(|i| {
        std::array::from_fn(|j| match (i < 3, j < 3) {
            (true, true) if i == j => factor * (1.0 - poisson),
            (true, true) => factor * poisson,
            (false, false) if i == j => factor * (1.0 - 2.0 * poisson) / 2.0,
            _ => 0.0,
        })
    })
}

/// 非適合モードのひずみの行列。軸kの気泡関数4t(1-t)を変位の3成分に持たせた9自由度で、
/// 列は3k + 成分の順。辺の長さ`size`の直方体の要素。
fn bubble_matrix(xi: [f64; 3], size: [f64; 3]) -> [[f64; 9]; 6] {
    let mut g = [[0.0; 9]; 6];
    for axis in 0..3 {
        let slope = 4.0 * (1.0 - 2.0 * xi[axis]) / size[axis];
        let column = 3 * axis;
        let mut gradient = [0.0; 3];
        gradient[axis] = slope;
        g[0][column] = gradient[0];
        g[1][column + 1] = gradient[1];
        g[2][column + 2] = gradient[2];
        g[3][column + 1] = gradient[2];
        g[3][column + 2] = gradient[1];
        g[4][column] = gradient[2];
        g[4][column + 2] = gradient[0];
        g[5][column] = gradient[1];
        g[5][column + 1] = gradient[0];
    }
    g
}

/// ヤング率1の直方体の要素。ヤング率Eの要素では剛性がE倍となり、`internal`と`k_aa_inv`は変わらない。
struct BoxElement {
    size: [f64; 3],
    /// 非適合モードを静的縮約した剛性行列。
    stiffness: Vec<[f64; 24]>,
    /// 節点変位から非適合モードの振幅を求める行列。
    internal: [[f64; 24]; 9],
    /// 非適合モード同士の剛性行列の逆行列。熱ひずみ勾配の静的縮約に使う。
    k_aa_inv: [[f64; 9]; 9],
}

/// `A^T D C`の2×2×2 Gauss積分。`volume`は要素の体積である。
fn integrate<const M: usize, const N: usize>(
    d: &[[f64; 6]; 6],
    volume: f64,
    left: impl Fn([f64; 3]) -> [[f64; M]; 6],
    right: impl Fn([f64; 3]) -> [[f64; N]; 6],
) -> Vec<[f64; N]> {
    let mut k = vec![[0.0; N]; M];
    for point in gauss_points() {
        let a = left(point);
        let c = right(point);
        let dc: [[f64; N]; 6] = std::array::from_fn(|i| {
            std::array::from_fn(|j| (0..6).map(|m| d[i][m] * c[m][j]).sum())
        });
        for (i, row) in k.iter_mut().enumerate() {
            for (j, value) in row.iter_mut().enumerate() {
                *value += volume * (0..6).map(|m| a[m][i] * dc[m][j]).sum::<f64>() / 8.0;
            }
        }
    }
    k
}

/// 対称正定値の小さな行列の逆行列。Gauss-Jordan法。
fn invert<const N: usize>(matrix: &[[f64; N]]) -> [[f64; N]; N] {
    let mut a: [[f64; N]; N] = std::array::from_fn(|i| matrix[i]);
    let mut inverse: [[f64; N]; N] =
        std::array::from_fn(|i| std::array::from_fn(|j| if i == j { 1.0 } else { 0.0 }));
    for column in 0..N {
        let pivot = a[column][column];
        for j in 0..N {
            a[column][j] /= pivot;
            inverse[column][j] /= pivot;
        }
        for row in 0..N {
            if row != column {
                let factor = a[row][column];
                for j in 0..N {
                    a[row][j] -= factor * a[column][j];
                    inverse[row][j] -= factor * inverse[column][j];
                }
            }
        }
    }
    inverse
}

/// 非適合モード (Wilsonの要素) を加えた8節点六面体要素。完全積分の8節点要素は曲げで
/// 寄生的なせん断ひずみを生じて硬くなり、薄い壁を数要素で表す格子では変位を過小に見積もる。
/// 非適合モードは要素内の2次の変形を表し、直方体の要素では縦横比によらず純曲げを厳密に表す。
/// 厚さ方向の非適合モードはPoisson効果による厚さ方向のひずみの変化を表す。要素内で静的縮約する
/// ため、連立方程式の大きさは変わらない。
fn box_element(poisson: f64, size: [f64; 3]) -> BoxElement {
    let d = elasticity(poisson);
    let volume = size.iter().product();
    let k_uu = integrate(
        &d,
        volume,
        |xi| strain_matrix(xi, size),
        |xi| strain_matrix(xi, size),
    );
    let k_ua = integrate(
        &d,
        volume,
        |xi| strain_matrix(xi, size),
        |xi| bubble_matrix(xi, size),
    );
    let k_aa = integrate(
        &d,
        volume,
        |xi| bubble_matrix(xi, size),
        |xi| bubble_matrix(xi, size),
    );
    let inverse = invert::<9>(&k_aa);
    let internal: [[f64; 24]; 9] = std::array::from_fn(|i| {
        std::array::from_fn(|j| -(0..9).map(|m| inverse[i][m] * k_ua[j][m]).sum::<f64>())
    });
    let mut stiffness = k_uu;
    for (i, row) in stiffness.iter_mut().enumerate() {
        for (j, value) in row.iter_mut().enumerate() {
            *value += (0..9).map(|m| k_ua[i][m] * internal[m][j]).sum::<f64>();
        }
    }
    BoxElement {
        size,
        stiffness,
        internal,
        k_aa_inv: inverse,
    }
}

/// 熱伝導率1の直方体の要素の伝導行列。
fn box_conduction(size: [f64; 3]) -> Vec<f64> {
    let volume: f64 = size.iter().product();
    let mut k = vec![0.0; 64];
    for point in gauss_points() {
        let g = shape_gradients(point);
        for i in 0..8 {
            for j in 0..8 {
                k[i * 8 + j] += volume
                    * (0..3)
                        .map(|axis| g[i][axis] * g[j][axis] / (size[axis] * size[axis]))
                        .sum::<f64>()
                    / 8.0;
            }
        }
    }
    k
}

/// 局所的に細かくする段の上限。最も細かいcellの一辺は格子間隔の1/8。
const MAX_REFINEMENT: u32 = 3;
/// 最も粗い格子 (各所の一辺の4倍) で、部材の厚さが持つcellの数。
const CELLS_ACROSS: f64 = 3.0;
/// 最も粗い格子で、丸みの半径が持つcellの数。
const CELLS_PER_RADIUS: f64 = 1.5;
/// 壁とみなす部材の、面内の2軸の材料の区間の長さの、厚さに対する比の下限。
const PLATE_RATIO: f64 = 2.0;
/// 1つの格子の要素の上限。
const MAX_ELEMENTS: usize = 1_500_000;
/// 分割の途中で数える葉 (空のcellを含む) の上限。
const MAX_LEAVES: usize = 8 * MAX_ELEMENTS;
/// 1つの格子の連立方程式の未知数の上限。疎行列を組み立てるため、記憶は約1 GBとなる。
const MAX_UNKNOWNS: usize = 1_200_000;
/// 壁の面を求める二分探索の反復回数。
const BISECTION_STEPS: usize = 60;
/// 壁の要素の印 (`Refinement::walls`) で、壁でないcell。
const NOT_WALL: u8 = 3;

/// 部品が点を含むか。追加の形状のいずれかに含まれ、除去の形状のいずれにも含まれない点で、
/// 格子化 (`Grid::fill`) と同じ判定である。
pub(crate) fn part_contains(part: &Part, point: [f64; 3]) -> bool {
    let inside = |operation: Operation| {
        part.features
            .iter()
            .filter(|f| f.operation == operation)
            .any(|f| f.contains(point))
    };
    inside(Operation::Add) && !inside(Operation::Cut)
}

/// 薄い壁と、局所的に細かくする段。部品を格子間隔の半分の格子で測る。
///
/// cellごとに、それを通るx、y、zの3軸の材料の区間の長さを測る。最も短い軸aの長さtが、
/// 八分木で細かくする必要のある厚さ (12h未満) で、他の2軸の長さがいずれもtの2倍以上なら、
/// そのcellを軸aの壁とする。壁は厚さ方向に1要素の六面体で表し、要素の面を壁の面に合わせる。
/// 非適合モード付きの直方体の要素は、厚さ方向に1要素で曲げを厳密に表すため、厚さ方向には
/// 細かくしない。面内の一辺sは、最も粗い格子 (4s) で面内の2軸の短い方が`CELLS_ACROSS`個の
/// cellを持つよう、s ≤ 面内の長さ/12とする。
///
/// 壁でないcellは八分木で細かくする。段kの所では要素の一辺sを格子間隔hの1/2^kとし、最も
/// 粗い格子で軸方向の厚さtが`CELLS_ACROSS`個、丸みの半径rが`CELLS_PER_RADIUS`個のcellを
/// 持つよう、s ≤ t/12、s ≤ r/6とする。丸みは、その形状の外接boxを半径だけ広げた範囲の材料に
/// 適用する。
struct Refinement {
    /// 厚さを測った格子。
    grid: Grid,
    /// 八分木の段。壁のcellでは0。
    levels: Vec<u8>,
    /// 壁の軸。壁でないcellでは`NOT_WALL`。
    walls: Vec<u8>,
    /// 軸ごとに、その軸に沿って並ぶcellの列の、壁の面内の段の最大に1を足した値。列に壁が
    /// 無ければ0。面内の2軸の番号の順に並ぶ。
    columns: [Vec<u8>; 3],
    /// 軸ごとの、形状の軸に垂直な平面の座標。二分探索で求めた壁の面をこの値に揃える。
    planes: [Vec<f64>; 3],
}

/// 軸`axis`の列の、面内の2軸の番号の位置。
fn column_index(grid: &Grid, axis: usize, b: usize, c: usize) -> usize {
    let [first, _] = face_axes(axis);
    c * grid.size[first] + b
}

impl Refinement {
    /// 強度のケース用の細分と壁の要素。細かくする所も壁も無ければNone。
    fn new(part: &Part, pitch: f64) -> Result<Option<Self>, Unsolved> {
        Self::build(part, pitch, CELLS_ACROSS, 1, false, true).map(|(r, _)| r)
    }

    /// 熱のケース用の壁の要素と、`4·pitch`未満の壁でない細い部材の有無。薄い板を厚さ方向に1要素の
    /// 六面体で表し、円柱の縁の1 cellの段差 (`r < 2`) を避ける。
    fn thermal_walls(part: &Part, pitch: f64) -> Result<(Option<Self>, bool), Unsolved> {
        Self::build(part, pitch, 1.0, 2, true, false)
    }

    /// 熱のケースで、壁でない細い棒・リブも八分木で細分する。
    fn thermal_full(part: &Part, pitch: f64) -> Result<Option<Self>, Unsolved> {
        Self::build(part, pitch, 2.0, 1, false, false).map(|(r, _)| r)
    }

    /// 固有振動数のケース用の壁の要素と細分。全体の曲げ・ねじり剛性と質量を保ち、局所応力集中の角細分は行わない。
    fn modal(part: &Part, pitch: f64) -> Result<Option<Self>, Unsolved> {
        Self::build(part, pitch, 1.5, 2, false, false).map(|(r, _)| r)
    }

    fn build(
        part: &Part,
        pitch: f64,
        cells_across: f64,
        min_wall_cells: u32,
        only_walls: bool,
        refine_corners: bool,
    ) -> Result<(Option<Self>, bool), Unsolved> {
        let grid = Grid::rasterize_midpoint(part, pitch / 2.0).map_err(|reason| {
            format!(
                "{reason} when measuring thickness at grid {} mm",
                pitch / 2.0
            )
        })?;
        let level = |target: f64| -> u8 {
            (0..=MAX_REFINEMENT)
                .find(|k| pitch / f64::from(1u32 << k) <= target * (1.0 + 1e-9))
                .unwrap_or(MAX_REFINEMENT) as u8
        };
        let [nx, ny, _] = grid.size;
        let count = grid.occupied.len();
        let mut runs: [Vec<u32>; 3] = std::array::from_fn(|_| vec![0; count]);
        for (axis, slots) in runs.iter_mut().enumerate() {
            let stride = [1, nx, nx * ny][axis];
            let length = grid.size[axis];
            for start in (0..count).filter(|i| (i / stride) % length == 0) {
                let mut k = 0;
                while k < length {
                    if !grid.occupied[start + k * stride] {
                        k += 1;
                        continue;
                    }
                    let first = k;
                    while k < length && grid.occupied[start + k * stride] {
                        k += 1;
                    }
                    for j in first..k {
                        slots[start + j * stride] = (k - first) as u32;
                    }
                }
            }
        }
        let limit = 4.0 * cells_across * pitch;
        let mut levels = vec![0u8; count];
        let mut walls = vec![NOT_WALL; count];
        let mut wall_levels = vec![0u8; count];
        let mut sub_coarse_non_wall = false;
        for i in (0..count).filter(|i| grid.occupied[*i]) {
            let raw = [runs[0][i], runs[1][i], runs[2][i]];
            let r = raw.map(f64::from);
            let a = (0..3)
                .min_by(|p, q| r[*p].total_cmp(&r[*q]))
                .expect("three axes");
            let [b, c] = face_axes(a);
            let thin = r[a] * grid.pitch < limit;
            if thin
                && raw[a] >= min_wall_cells
                && r[b] >= PLATE_RATIO * r[a]
                && r[c] >= PLATE_RATIO * r[a]
            {
                walls[i] = a as u8;
                wall_levels[i] = level(r[b].min(r[c]) * grid.pitch / (4.0 * cells_across));
            } else {
                if r[a] * grid.pitch < 4.0 * pitch {
                    sub_coarse_non_wall = true;
                }
                if !only_walls {
                    levels[i] = level(r[a] * grid.pitch / (4.0 * cells_across));
                }
            }
        }
        if refine_corners {
            for feature in &part.features {
                let extent = match feature.shape {
                    Shape::Fillet { radius, .. } => radius,
                    Shape::Chamfer { distances, .. } => distances[0].min(distances[1]),
                    Shape::Box { .. } | Shape::Cylinder { .. } => continue,
                };
                let k = level(extent / (4.0 * CELLS_PER_RADIUS));
                let (low, high) = feature.aabb();
                let ranges = cell_ranges(&grid, low.map(|v| v - extent), high.map(|v| v + extent));
                for z in ranges[2].clone() {
                    for y in ranges[1].clone() {
                        for x in ranges[0].clone() {
                            let index = grid.index(x, y, z);
                            if !grid.occupied[index] {
                                continue;
                            }
                            if walls[index] == NOT_WALL {
                                levels[index] = levels[index].max(k);
                            } else {
                                wall_levels[index] = wall_levels[index].max(k);
                            }
                        }
                    }
                }
            }
        }
        if levels.iter().all(|l| *l == 0) && walls.iter().all(|w| *w == NOT_WALL) {
            return Ok((None, sub_coarse_non_wall));
        }
        let columns = std::array::from_fn(|axis| {
            let [b, c] = face_axes(axis);
            let mut column = vec![0u8; grid.size[b] * grid.size[c]];
            for z in 0..grid.size[2] {
                for y in 0..grid.size[1] {
                    for x in 0..grid.size[0] {
                        let index = grid.index(x, y, z);
                        if usize::from(walls[index]) != axis {
                            continue;
                        }
                        let xyz = [x, y, z];
                        let slot = &mut column[column_index(&grid, axis, xyz[b], xyz[c])];
                        *slot = (*slot).max(wall_levels[index] + 1);
                    }
                }
            }
            column
        });
        let planes = std::array::from_fn(|axis| {
            // 回したfeatureの外接boxの面は形状の面ではないため、面の候補に入れない。
            let mut values: Vec<f64> = part
                .features
                .iter()
                .filter(|f| f.rotation.is_none())
                .flat_map(|f| {
                    let (low, high) = f.shape.aabb();
                    [low[axis], high[axis]]
                })
                .collect();
            values.sort_by(f64::total_cmp);
            values.dedup();
            values
        });
        Ok((
            Some(Self {
                grid,
                levels,
                walls,
                columns,
                planes,
            }),
            sub_coarse_non_wall,
        ))
    }

    /// box (mm) に重なる、厚さを測ったcellの八分木の段の最大。
    fn depth(&self, low: [f64; 3], high: [f64; 3]) -> u32 {
        // 格子の境界に揃った箱が隣のcellを含まないよう、わずかに縮める。
        let margin = 1e-6 * self.grid.pitch;
        let ranges = cell_ranges(
            &self.grid,
            low.map(|v| v + margin),
            high.map(|v| v - margin),
        );
        let mut depth = 0;
        for z in ranges[2].clone() {
            for y in ranges[1].clone() {
                for x in ranges[0].clone() {
                    depth = depth.max(u32::from(self.levels[self.grid.index(x, y, z)]));
                }
            }
        }
        depth
    }

    /// 軸`axis`の壁の、面内のbox (mm、`axis`の座標は問わない) に重なる列の面内の段の最大。
    /// 列に壁が無ければNone。
    fn wall_depth(&self, axis: usize, low: [f64; 3], high: [f64; 3]) -> Option<u32> {
        let margin = 1e-6 * self.grid.pitch;
        let ranges = cell_ranges(
            &self.grid,
            low.map(|v| v + margin),
            high.map(|v| v - margin),
        );
        let [b, c] = face_axes(axis);
        let mut depth: Option<u32> = None;
        for ic in ranges[c].clone() {
            for ib in ranges[b].clone() {
                let value = self.columns[axis][column_index(&self.grid, axis, ib, ic)];
                if value > 0 {
                    depth = Some(depth.unwrap_or(0).max(u32::from(value - 1)));
                }
            }
        }
        depth
    }

    /// 面内の点`point` (mm、`axis`の座標は問わない) を通る軸`axis`の直線上の、軸`axis`の壁の
    /// 区間。区間の端は壁の面で、形状から二分探索で求め、形状の平面の座標に揃える。直線は点を
    /// 含む厚さの格子のcellの中心を通る。
    fn wall_runs(&self, part: &Part, axis: usize, point: [f64; 3]) -> Vec<(f64, f64)> {
        let grid = &self.grid;
        let [b, c] = face_axes(axis);
        let index = |k: usize, value: f64| -> Option<usize> {
            let corner = grid.origin[k] - grid.pitch / 2.0;
            let i = ((value - corner) / grid.pitch).floor();
            (i >= 0.0 && (i as usize) < grid.size[k]).then_some(i as usize)
        };
        let (Some(ib), Some(ic)) = (index(b, point[b]), index(c, point[c])) else {
            return Vec::new();
        };
        let mut line = [0.0; 3];
        line[b] = grid.centre(b, ib);
        line[c] = grid.centre(c, ic);
        let at = |value: f64| {
            let mut p = line;
            p[axis] = value;
            p
        };
        let cell = |k: usize| {
            let mut xyz = [0usize; 3];
            xyz[axis] = k;
            xyz[b] = ib;
            xyz[c] = ic;
            grid.index(xyz[0], xyz[1], xyz[2])
        };
        // 内側の点`inside`と外側の点`outside`の間の面。
        let face = |inside: f64, outside: f64| -> f64 {
            let (mut a, mut z) = (inside, outside);
            for _ in 0..BISECTION_STEPS {
                let middle = (a + z) / 2.0;
                if part_contains(part, at(middle)) {
                    a = middle;
                } else {
                    z = middle;
                }
            }
            let value = (a + z) / 2.0;
            let tolerance = 1e-6 * grid.pitch;
            let planes = &self.planes[axis];
            let k = planes.partition_point(|p| *p < value);
            [k.checked_sub(1), Some(k)]
                .into_iter()
                .flatten()
                .filter_map(|k| planes.get(k))
                .find(|p| (*p - value).abs() <= tolerance)
                .copied()
                .unwrap_or(value)
        };
        let length = grid.size[axis];
        let mut runs = Vec::new();
        let mut k = 0;
        while k < length {
            if !grid.occupied[cell(k)] {
                k += 1;
                continue;
            }
            let first = k;
            while k < length && grid.occupied[cell(k)] {
                k += 1;
            }
            if (first..k).all(|j| usize::from(self.walls[cell(j)]) == axis) {
                let low = face(
                    grid.centre(axis, first),
                    grid.centre(axis, first) - grid.pitch,
                );
                let high = face(
                    grid.centre(axis, k - 1),
                    grid.centre(axis, k - 1) + grid.pitch,
                );
                runs.push((low, high));
            }
        }
        runs
    }
}

/// box (mm) に重なる格子のcellの、各軸の番号の範囲。
fn cell_ranges(grid: &Grid, low: [f64; 3], high: [f64; 3]) -> [Range<usize>; 3] {
    std::array::from_fn(|axis| {
        let corner = grid.origin[axis] - grid.pitch / 2.0;
        let limit = grid.size[axis] as f64;
        let first = ((low[axis] - corner) / grid.pitch)
            .floor()
            .clamp(0.0, limit) as usize;
        let last = ((high[axis] - corner) / grid.pitch)
            .ceil()
            .clamp(0.0, limit) as usize;
        first..last.max(first)
    })
}

/// 解析の格子。八分木のcellと壁の要素からなる。
struct Layout {
    boxes: BoxMesh,
    /// 要素ごとの面内の一辺 (八分木のcellでは一辺)。単位はmm。
    pitch: Vec<f64>,
    /// 壁の要素の数。
    walls: usize,
    /// 八分木の格子座標の原点と単位。単位はmm。
    origin: [f64; 3],
    unit: f64,
}

impl Layout {
    /// 要素の一辺 (面内) の最小と最大。単位はmm。
    fn pitches(&self) -> (f64, f64) {
        self.pitch
            .iter()
            .fold((f64::INFINITY, 0.0), |(lo, hi), s| (lo.min(*s), hi.max(*s)))
    }

    /// 格子間隔の表記。一様な格子では1つの値、細かくした格子では最小から最大まで。
    fn label(&self) -> String {
        range_label(self.pitches(), 1.0)
    }

    fn centre(&self, element: usize) -> [f64; 3] {
        self.boxes.blocks[element].centre()
    }

    /// maskの要素の、面を共有して連結する成分ごとの外接box。大きい成分から`MAX_LOCATIONS`件
    /// までと、成分の総数。
    fn locations(&self, mask: &[bool]) -> (Vec<Location>, usize) {
        let boxes = self.boxes.components(mask);
        let total = boxes.len();
        let mut order: Vec<usize> = (0..total).collect();
        order.sort_by(|a, b| boxes[*b].2.cmp(&boxes[*a].2).then(a.cmp(b)));
        let locations = order
            .into_iter()
            .take(MAX_LOCATIONS)
            .map(|slot| Location {
                min: boxes[slot].0,
                max: boxes[slot].1,
            })
            .collect();
        (locations, total)
    }

    /// 八分木の節点なら、その格子座標。
    fn lattice(&self, point: [f64; 3]) -> Option<[i64; 3]> {
        let lattice: [f64; 3] =
            std::array::from_fn(|axis| (point[axis] - self.origin[axis]) / self.unit);
        lattice
            .iter()
            .all(|v| (v - v.round()).abs() < 1e-6)
            .then(|| lattice.map(|v| v.round() as i64))
    }
}

/// 値の範囲の表記。`(最小, 最大)`に`factor`を掛け、単位mmを付ける。
fn range_label((low, high): (f64, f64), factor: f64) -> String {
    if low == high {
        format!("{} mm", factor * low)
    } else {
        format!("{}–{} mm", factor * low, factor * high)
    }
}

/// 面の4隅の、要素内の隅の番号 (`CORNERS`の位置)。kのビット0とビット1は面内の2軸の側。
fn face_corner(axis: usize, positive: bool, k: usize) -> usize {
    let [a, b] = face_axes(axis);
    let mut offset = [0usize; 3];
    offset[axis] = usize::from(positive);
    offset[a] = k & 1;
    offset[b] = (k >> 1) & 1;
    CORNERS.iter().position(|c| *c == offset).expect("a corner")
}

fn patch_area(patch: &Patch) -> f64 {
    (patch.rect[0][1] - patch.rect[0][0]) * (patch.rect[1][1] - patch.rect[1][0])
}

fn patch_centre(layout: &Layout, patch: &Patch) -> [f64; 3] {
    let block = &layout.boxes.blocks[patch.element];
    let [a, b] = face_axes(patch.axis);
    let mut point = [0.0; 3];
    point[patch.axis] = if patch.positive {
        block.high[patch.axis]
    } else {
        block.low[patch.axis]
    };
    point[a] = (patch.rect[0][0] + patch.rect[0][1]) / 2.0;
    point[b] = (patch.rect[1][0] + patch.rect[1][1]) / 2.0;
    point
}

/// 面の4隅への一様な分布の配分 (合計1) と、隅が面の範囲に含まれるか。隅の番号は要素内の番号。
/// 双一次の形状関数の面の範囲での積分を、範囲の面積で割った値である。
fn patch_shares(layout: &Layout, patch: &Patch) -> [(usize, f64, bool); 4] {
    let block = &layout.boxes.blocks[patch.element];
    let [a, b] = face_axes(patch.axis);
    // 面内の軸ごとの、形状関数 (1-s, s) の範囲での平均。
    let mean = |k: usize, range: [f64; 2]| -> [f64; 2] {
        let length = block.high[k] - block.low[k];
        let s0 = (range[0] - block.low[k]) / length;
        let s1 = (range[1] - block.low[k]) / length;
        let upper = (s0 + s1) / 2.0;
        [1.0 - upper, upper]
    };
    let ma = mean(a, patch.rect[0]);
    let mb = mean(b, patch.rect[1]);
    let tolerance = 1e-9 * (block.high[a] - block.low[a]);
    std::array::from_fn(|k| {
        let corner = face_corner(patch.axis, patch.positive, k);
        let (sa, sb) = (k & 1, (k >> 1) & 1);
        let position = |axis: usize, side: usize| {
            if side == 1 {
                block.high[axis]
            } else {
                block.low[axis]
            }
        };
        let within = |axis: usize, side: usize, range: [f64; 2]| {
            let p = position(axis, side);
            p >= range[0] - tolerance && p <= range[1] + tolerance
        };
        (
            corner,
            ma[sa] * mb[sb],
            within(a, sa, patch.rect[0]) && within(b, sb, patch.rect[1]),
        )
    })
}

/// 格子を作るときに、少なくとも指定の段まで分割する点。点を閉じた範囲に含むcellを分割する。
/// 基準のcellの番号ごとに、格子座標の点と段を持つ。
#[derive(Default)]
struct Pins(HashMap<[i64; 3], Vec<([i64; 3], u32)>>);

impl Pins {
    fn add(&mut self, point: [i64; 3], level: u32) {
        let base = 1i64 << MAX_REFINEMENT;
        // 点が基準のcellの境界に乗る場合は、境界を共有するすべての基準のcellに登録する。
        let candidates = point.map(|v| {
            let index = v.div_euclid(base);
            if v == index * base {
                [index, index - 1]
            } else {
                [index, index]
            }
        });
        for k in 0..8 {
            let index: [i64; 3] = std::array::from_fn(|axis| candidates[axis][(k >> axis) & 1]);
            let list = self.0.entry(index).or_default();
            if !list.contains(&(point, level)) {
                list.push((point, level));
            }
        }
    }

    /// cellが含む点の段の最大。
    fn depth(&self, cell: &Cell) -> u32 {
        let base = 1i64 << MAX_REFINEMENT;
        let index = cell.0.map(|v| v.div_euclid(base));
        self.0.get(&index).map_or(0, |list| {
            list.iter()
                .filter(|(point, _)| {
                    (0..3).all(|axis| {
                        point[axis] >= cell.0[axis] && point[axis] <= cell.0[axis] + cell.1
                    })
                })
                .map(|(_, level)| *level)
                .max()
                .unwrap_or(0)
        })
    }
}

/// 一辺`size` (格子座標) のcellの段。
fn level_of(size: i64) -> u32 {
    ((1i64 << MAX_REFINEMENT) / size.max(1)).trailing_zeros()
}

/// 面内のcell (四分木の葉の最小の隅) ごとの、壁の区間 (厚さの軸の両端、mm)。
type Runs = HashMap<[i64; 3], Vec<(f64, f64)>>;

/// 軸ごとの壁の面内の四分木と、面内のcellごとの壁の区間。
struct Walls {
    trees: [Option<Tree>; 3],
    runs: [Runs; 3],
}

impl Walls {
    /// 格子座標を2倍した点 (`point2`、実座標`value`) を閉じた範囲に含む壁の要素があるか。
    fn contains(&self, point2: [i64; 3], value: [f64; 3]) -> bool {
        (0..3).any(|axis| {
            let Some(tree) = &self.trees[axis] else {
                return false;
            };
            let Some(leaf) = tree.leaf(point2, 2) else {
                return false;
            };
            self.runs[axis].get(&leaf.0).is_some_and(|runs| {
                // 中心が壁の面に乗るcellも、半分が壁と重なるため除く。
                runs.iter()
                    .any(|(low, high)| value[axis] >= low - 1e-9 && value[axis] <= high + 1e-9)
            })
        })
    }

    /// 八分木のcellのうち、壁の区間に一部だけ覆われ、面内でより小さい壁の要素に接するものを
    /// その大きさまで分ける段。`low`と`high`はcellの範囲 (mm)。
    fn depth(&self, cell: &Cell, low: [f64; 3], high: [f64; 3]) -> u32 {
        let mut need = 0;
        for axis in 0..3 {
            let Some(tree) = &self.trees[axis] else {
                continue;
            };
            let [b, c] = face_axes(axis);
            // cellの面内の正方形に含まれる四分木の葉。
            let mut stack = vec![(cell.0, cell.1)];
            let mut leaves: Vec<Cell> = Vec::new();
            while let Some((at, size)) = stack.pop() {
                let mut centre2: [i64; 3] = std::array::from_fn(|k| 2 * at[k] + size);
                centre2[axis] = 0;
                let Some(leaf) = tree.leaf(centre2, 2) else {
                    continue;
                };
                if leaf.1 >= size || size == 1 {
                    leaves.push(leaf);
                    continue;
                }
                let half = size / 2;
                for k in 0..4 {
                    let mut child = at;
                    child[b] += (k & 1) as i64 * half;
                    child[c] += ((k >> 1) & 1) as i64 * half;
                    stack.push((child, half));
                }
            }
            if leaves.iter().all(|leaf| leaf.1 >= cell.1) {
                continue;
            }
            let covered = |leaf: &Cell| {
                self.runs[axis]
                    .get(&leaf.0)
                    .is_some_and(|runs| runs.iter().any(|(l, h)| *l < high[axis] && *h > low[axis]))
            };
            let touched = leaves.iter().filter(|leaf| covered(leaf)).count();
            if touched > 0 && touched < leaves.len() {
                let smallest = leaves.iter().map(|leaf| leaf.1).min().unwrap_or(cell.1);
                need = need.max(level_of(smallest));
            }
        }
        need
    }
}

/// 解析の格子を作る。
///
/// 壁は軸ごとに面内の四分木の葉を面とし、葉の中心を通る直線上の壁の区間を厚さとする要素で
/// 表す。壁でない材料は、基準の格子のcellを`refinement`と`pins`の段まで分割した八分木の葉の
/// うち、中心が部品に含まれ、壁の要素に含まれないものとする。分割しない基準のcellは、従来の
/// 格子と同じく`Grid::rasterize_midpoint`で判定する。壁の区間に一部だけ覆われる八分木のcellは、
/// 面内で隣の壁の要素の大きさまで分け、壁の要素と重ならないようにする。
fn mesh(
    part: &Part,
    pitch: f64,
    refinement: Option<&Refinement>,
    pins: &Pins,
    limit: usize,
) -> Result<Layout, Unsolved> {
    let grid = Grid::rasterize_midpoint(part, pitch)
        .map_err(|reason| format!("{reason} at grid {pitch} mm"))?;
    let base = 1i64 << MAX_REFINEMENT;
    let unit = pitch / base as f64;
    let origin = grid.origin.map(|v| v - pitch / 2.0);
    let coordinate = |axis: usize, lattice: i64| origin[axis] + lattice as f64 * unit;
    let point = |lattice: [i64; 3]| -> [f64; 3] {
        std::array::from_fn(|axis| coordinate(axis, lattice[axis]))
    };
    let too_many =
        |count: usize| format!("local refinement needs more than {count} cells at grid {pitch} mm");
    let mut blocks: Vec<(Block, f64)> = Vec::new();
    // 壁の要素の厚さの軸。`blocks`の先頭の壁の要素と同じ順。
    let mut wall_axes: Vec<usize> = Vec::new();
    let mut walls = Walls {
        trees: [None, None, None],
        runs: std::array::from_fn(|_| HashMap::new()),
    };
    if let Some(refinement) = refinement {
        for axis in 0..3 {
            if refinement.columns[axis].iter().all(|v| *v == 0) {
                continue;
            }
            let mut size = grid.size;
            size[axis] = 1;
            let depth = |cell: &Cell| {
                let mut high = cell.0.map(|v| v + cell.1);
                high[axis] = 0;
                refinement
                    .wall_depth(axis, point(cell.0), point(high))
                    .unwrap_or(0)
            };
            let tree = Tree::planar(size, base, axis, depth, MAX_LEAVES).map_err(too_many)?;
            let [b, c] = face_axes(axis);
            let mut any = false;
            for leaf in tree.all_leaves() {
                let mut high = leaf.0.map(|v| v + leaf.1);
                high[axis] = 0;
                let (low_mm, high_mm) = (point(leaf.0), point(high));
                if refinement.wall_depth(axis, low_mm, high_mm).is_none() {
                    continue;
                }
                let mut centre = [0.0; 3];
                centre[b] = (low_mm[b] + high_mm[b]) / 2.0;
                centre[c] = (low_mm[c] + high_mm[c]) / 2.0;
                let runs = refinement.wall_runs(part, axis, centre);
                if runs.is_empty() {
                    continue;
                }
                let side = leaf.1 as f64 * unit;
                for (f0, f1) in &runs {
                    let mut low = low_mm;
                    let mut top = high_mm;
                    low[axis] = *f0;
                    top[axis] = *f1;
                    blocks.push((
                        Block {
                            low,
                            high: top,
                            rank: Rank(1, f1 - f0, side),
                        },
                        side,
                    ));
                    wall_axes.push(axis);
                }
                walls.runs[axis].insert(leaf.0, runs);
                any = true;
            }
            if any {
                walls.trees[axis] = Some(tree);
            }
        }
    }
    let wall_count = blocks.len();
    let depth = |cell: &Cell| {
        let low = point(cell.0);
        let high = point(cell.0.map(|v| v + cell.1));
        let required = refinement.map_or(0, |r| r.depth(low, high));
        required
            .max(pins.depth(cell))
            .max(walls.depth(cell, low, high))
    };
    let tree = Tree::new(grid.size, base, depth, MAX_LEAVES.max(8 * limit)).map_err(too_many)?;
    for (at, size) in tree.all_leaves() {
        let centre2: [i64; 3] = std::array::from_fn(|axis| 2 * at[axis] + size);
        let centre: [f64; 3] =
            std::array::from_fn(|axis| origin[axis] + centre2[axis] as f64 * unit / 2.0);
        let material = if size == base {
            let index = at.map(|v| (v / base) as usize);
            grid.occupied[grid.index(index[0], index[1], index[2])]
        } else {
            part_contains(part, centre)
        };
        if !material || walls.contains(centre2, centre) {
            continue;
        }
        let side = size as f64 * unit;
        blocks.push((
            Block {
                low: point(at),
                high: point(at.map(|v| v + size)),
                rank: Rank(0, 0.0, side),
            },
            side,
        ));
    }
    let mut blocks = split_at_walls(blocks, &wall_axes, pitch);
    if blocks.len() > limit {
        return Err(format!(
            "local refinement needs {} cells at grid {pitch} mm, above the limit of {limit}",
            blocks.len()
        ));
    }
    if blocks.is_empty() {
        return Err(format!("the part has no material at grid {pitch} mm"));
    }
    // 要素の順は格子の葉の順に依らず、位置で決める。
    blocks.sort_by(|(a, _), (b, _)| {
        (0..3)
            .rev()
            .map(|axis| a.low[axis].total_cmp(&b.low[axis]))
            .chain(
                (0..3)
                    .rev()
                    .map(|axis| a.high[axis].total_cmp(&b.high[axis])),
            )
            .find(|o| o.is_ne())
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let (blocks, pitches): (Vec<Block>, Vec<f64>) = blocks.into_iter().unzip();
    Ok(Layout {
        boxes: BoxMesh::new(blocks, 1e-6 * unit, pitch),
        pitch: pitches,
        walls: wall_count,
        origin,
        unit,
    })
}

/// 壁の要素の側面に接する八分木のcellを、壁の面 (厚さの軸の両端) の平面で分ける。
///
/// 壁の面が格子の線に揃わないと、壁の隅は隣のcellの面の内側に、cellの節点は壁の側面の内側に
/// 乗り、互いに従属する。拘束は節点で場を一致させるが、cellの面を壁の厚さの範囲で1次式に
/// 縛り、粗い格子ほど硬くなる。cellを壁の面で分けると壁の隅はcellの隅となり、つなぎ目の場は
/// 一致する。分けたcellは直方体であり、面内の一辺は元のcellのままとする。cellの一辺の5%に
/// 満たない端は分けない。`blocks`は先頭に壁の要素を`axes`の数だけ持つ。
fn split_at_walls(blocks: Vec<(Block, f64)>, axes: &[usize], bucket: f64) -> Vec<(Block, f64)> {
    let walls = axes.len();
    let tolerance = 1e-9 * bucket;
    let key = |v: f64| (v / bucket).floor() as i64;
    let mut index: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
    for (k, (wall, _)) in blocks[..walls].iter().enumerate() {
        let low = wall.low.map(key);
        let high = wall.high.map(key);
        for z in low[2]..=high[2] {
            for y in low[1]..=high[1] {
                for x in low[0]..=high[0] {
                    index.entry([x, y, z]).or_default().push(k);
                }
            }
        }
    }
    let mut out = blocks[..walls].to_vec();
    let mut nearby: Vec<usize> = Vec::new();
    for (block, side) in &blocks[walls..] {
        nearby.clear();
        let low = block.low.map(|v| key(v - tolerance));
        let high = block.high.map(|v| key(v + tolerance));
        for z in low[2]..=high[2] {
            for y in low[1]..=high[1] {
                for x in low[0]..=high[0] {
                    if let Some(list) = index.get(&[x, y, z]) {
                        nearby.extend(list);
                    }
                }
            }
        }
        nearby.sort_unstable();
        nearby.dedup();
        let mut cuts: [Vec<f64>; 3] = std::array::from_fn(|_| Vec::new());
        for &w in &nearby {
            let (wall, a) = (&blocks[w].0, axes[w]);
            // 厚さの軸以外の軸で面が接し、残りの2軸で正の幅で重なる。
            let touching = (0..3).filter(|q| *q != a).any(|q| {
                let face = (block.high[q] - wall.low[q]).abs() <= tolerance
                    || (block.low[q] - wall.high[q]).abs() <= tolerance;
                face && (0..3).filter(|r| *r != q).all(|r| {
                    block.high[r].min(wall.high[r]) - block.low[r].max(wall.low[r]) > tolerance
                })
            });
            if !touching {
                continue;
            }
            let length = block.high[a] - block.low[a];
            for f in [wall.low[a], wall.high[a]] {
                if f - block.low[a] > 0.05 * length && block.high[a] - f > 0.05 * length {
                    cuts[a].push(f);
                }
            }
        }
        if cuts.iter().all(Vec::is_empty) {
            out.push((*block, *side));
            continue;
        }
        let bounds: [Vec<f64>; 3] = std::array::from_fn(|axis| {
            let mut values = cuts[axis].clone();
            values.sort_by(f64::total_cmp);
            values.dedup_by(|a, b| (*a - *b).abs() <= tolerance);
            let mut edges = vec![block.low[axis]];
            edges.extend(values);
            edges.push(block.high[axis]);
            edges
        });
        for z in bounds[2].windows(2) {
            for y in bounds[1].windows(2) {
                for x in bounds[0].windows(2) {
                    out.push((
                        Block {
                            low: [x[0], y[0], z[0]],
                            high: [x[1], y[1], z[1]],
                            rank: block.rank,
                        },
                        *side,
                    ));
                }
            }
        }
    }
    out
}

/// 節点を共有する要素の連結成分のうち、`anchored`の節点を1つも含まないものがあるか。
/// そのような成分は剛体変位や温度が定まらず、方程式が特異になる。従属する節点は主節点と
/// つながる。
fn floating(layout: &Layout, anchored: impl Fn(usize) -> bool) -> bool {
    let boxes = &layout.boxes;
    let mut parent: Vec<usize> = (0..boxes.positions.len()).collect();
    fn root(parent: &mut [usize], mut node: usize) -> usize {
        while parent[node] != node {
            parent[node] = parent[parent[node]];
            node = parent[node];
        }
        node
    }
    let join = |parent: &mut Vec<usize>, a: usize, b: usize| {
        let (ra, rb) = (root(parent, a), root(parent, b));
        parent[rb] = ra;
    };
    for element in &boxes.elements {
        for node in &element[1..] {
            join(&mut parent, element[0], *node);
        }
    }
    for node in 0..boxes.positions.len() {
        for (master, _) in boxes.constraints.masters(node) {
            join(&mut parent, node, *master);
        }
    }
    let mut held = vec![false; parent.len()];
    for node in (0..parent.len()).filter(|n| !boxes.constraints.is_dependent(*n) && anchored(*n)) {
        let r = root(&mut parent, node);
        held[r] = true;
    }
    boxes.elements.iter().any(|element| {
        let r = root(&mut parent, element[0]);
        !held[r]
    })
}

/// 領域に含まれる露出した面。keepout、コネクタ開口、ネジ固定の領域は`reach`だけ広げる。
/// 格子間隔hと2hの解で同じ領域を使うため、`reach`は格子に依らない値とする。
fn region_patches(
    layout: &Layout,
    model: &Model,
    part: &Part,
    region: &Region,
    patches: &[Patch],
    reach: f64,
) -> Vec<Patch> {
    let within = |point: [f64; 3], low: [f64; 3], high: [f64; 3]| {
        (0..3).all(|axis| point[axis] >= low[axis] - 1e-9 && point[axis] <= high[axis] + 1e-9)
    };
    let grown = |low: [f64; 3], high: [f64; 3]| (low.map(|v| v - reach), high.map(|v| v + reach));
    let predicate: Box<dyn Fn([f64; 3]) -> bool> = match region {
        Region::Surface => Box::new(|_| true),
        Region::Box { min, max } => {
            let (min, max) = (*min, *max);
            Box::new(move |point| within(point, min, max))
        }
        Region::Keepout { id } => {
            let keepout = model
                .keepouts
                .iter()
                .find(|k| &k.id == id)
                .expect("validated");
            let (low, high) = grown(keepout.shape.aabb().0, keepout.shape.aabb().1);
            Box::new(move |point| within(point, low, high))
        }
        Region::Connector { id } => {
            let connector = model
                .connectors
                .iter()
                .find(|c| &c.id == id)
                .expect("validated");
            let opening = part.features.iter().find(|f| f.id == connector.opening);
            match opening {
                Some(feature) => {
                    let (low, high) = feature.aabb();
                    let (low, high) = grown(low, high);
                    Box::new(move |point| within(point, low, high))
                }
                None => Box::new(|_| false),
            }
        }
        Region::Fastener { id } => {
            let fastener = model
                .fasteners
                .iter()
                .find(|f| &f.id == id)
                .expect("validated");
            let axis = fastener.direction.axis();
            let along = axis.index();
            let [first, second] = axis.plane();
            let sign = if fastener.direction.is_positive() {
                1.0
            } else {
                -1.0
            };
            let center = fastener.center;
            let (radius, span) = if fastener.base == part.id {
                // 受け側の部品では、下穴の壁がネジの荷重を受ける。
                let bore = match fastener.anchor {
                    Anchor::SelfTapping { pilot_mm } => pilot_mm,
                    Anchor::Insert { hole_mm, .. } => hole_mm,
                };
                let tip = fastener.seat_mm + sign * fastener.screw.length_mm;
                (
                    bore / 2.0 + reach,
                    (fastener.joint_mm.min(tip), fastener.joint_mm.max(tip)),
                )
            } else {
                // 締め付けられる部品では、頭の座面が荷重を受ける。
                (
                    fastener.screw.head_mm / 2.0 + reach,
                    (fastener.seat_mm - reach, fastener.seat_mm + reach),
                )
            };
            Box::new(move |point| {
                let radial = (point[first] - center[0]).hypot(point[second] - center[1]);
                radial <= radius && point[along] >= span.0 && point[along] <= span.1
            })
        }
    };
    // 面の中心で判定する。cellの中心で判定すると、端のcellの側面まで領域に含まれる。
    patches
        .iter()
        .copied()
        .filter(|patch| predicate(patch_centre(layout, patch)))
        .collect()
}

/// 領域の合計を1とした主節点ごとの割合。面ごとに面積に比例して配り、面の中では双一次の
/// 形状関数の積分で4隅へ配る。一様な表面荷重 (熱流束) を節点へ配ったものに当たり、節点へ
/// 等分するのと違って縁と角の節点へ荷重が集中しない。従属する隅の分は主節点へ配る。
fn surface_shares(layout: &Layout, patches: &[Patch]) -> Vec<(usize, f64)> {
    let boxes = &layout.boxes;
    let total: f64 = patches.iter().map(patch_area).sum();
    let mut out = Vec::new();
    for patch in patches {
        let fraction = patch_area(patch) / total;
        for (corner, share, _) in patch_shares(layout, patch) {
            let node = boxes.elements[patch.element][corner];
            for (master, weight) in boxes.constraints.expand(node) {
                out.push((master, fraction * share * weight));
            }
        }
    }
    out
}

/// 面の範囲に含まれる隅。拘束や固定温度を与える節点である。
fn patch_nodes(layout: &Layout, patch: &Patch) -> Vec<usize> {
    let element = layout.boxes.elements[patch.element];
    patch_shares(layout, patch)
        .into_iter()
        .filter(|(_, _, inside)| *inside)
        .map(|(corner, _, _)| element[corner])
        .collect()
}

/// 拘束と荷重の要素から、各軸に中心の距離が`factor`·(要素の面内の一辺)以内の要素。
fn near_boundary(layout: &Layout, boundary: &[bool], factor: f64) -> Vec<bool> {
    let count = layout.pitch.len();
    let reach: Vec<f64> = layout.pitch.iter().map(|s| factor * s).collect();
    let bucket = reach.iter().copied().fold(0.0, f64::max);
    if bucket <= 0.0 {
        return boundary.to_vec();
    }
    let key = |point: [f64; 3]| point.map(|v| (v / bucket).floor() as i64);
    let mut buckets: HashMap<[i64; 3], Vec<[f64; 3]>> = HashMap::new();
    for e in (0..count).filter(|e| boundary[*e]) {
        let centre = layout.centre(e);
        buckets.entry(key(centre)).or_default().push(centre);
    }
    (0..count)
        .map(|e| {
            let centre = layout.centre(e);
            let limit = reach[e] + 1e-9 * bucket;
            let low = key(centre.map(|v| v - limit));
            let high = key(centre.map(|v| v + limit));
            (low[2]..=high[2]).any(|z| {
                (low[1]..=high[1]).any(|y| {
                    (low[0]..=high[0]).any(|x| {
                        buckets.get(&[x, y, z]).is_some_and(|points| {
                            points
                                .iter()
                                .any(|p| (0..3).all(|axis| (p[axis] - centre[axis]).abs() <= limit))
                        })
                    })
                })
            })
        })
        .collect()
}

/// 要素の行列の表。直方体の辺の長さが同じ要素は行列を共有する。
struct Kinds<T> {
    table: Vec<T>,
    lookup: HashMap<[i64; 3], usize>,
    /// 辺の長さを同じとみなす間隔。単位はmm。
    quantum: f64,
}

impl<T> Kinds<T> {
    fn new(quantum: f64) -> Self {
        Self {
            table: Vec::new(),
            lookup: HashMap::new(),
            quantum,
        }
    }

    fn index(&mut self, size: [f64; 3], make: impl FnOnce([f64; 3]) -> T) -> usize {
        let key = size.map(|v| (v / self.quantum).round() as i64);
        if let Some(index) = self.lookup.get(&key) {
            return *index;
        }
        self.table.push(make(size));
        self.lookup.insert(key, self.table.len() - 1);
        self.table.len() - 1
    }
}

/// 組み立てる連立方程式。値は節点ごとに`dofs`成分を並べる。
struct System<'a> {
    layout: &'a Layout,
    dofs: usize,
    /// 要素ごとの行列 ((8·dofs)²、行優先) の番号と、行列の表。
    kinds: Vec<usize>,
    matrices: Vec<Vec<f64>>,
    /// 値を与える成分 (従属しない節点のみ) と、その値。他の成分の値は初期値とする。
    fixed: Vec<bool>,
    values: Vec<f64>,
    /// 右辺と、対角へ加える値 (対流の膜係数)。いずれも主節点に配ってある。
    rhs: Vec<f64>,
    film: Vec<f64>,
}

/// 疎行列とAMG前処理を組み立てた連立方程式。
struct AssembledSystem {
    count: usize,
    unknown: Vec<usize>,
    rhs: Vec<f64>,
    initial: Vec<f64>,
    hierarchy: Option<Hierarchy>,
}

impl System<'_> {
    fn assemble(&self, pitch: f64) -> Result<AssembledSystem, Unsolved> {
        let boxes = &self.layout.boxes;
        let d = self.dofs;
        let nodes = boxes.positions.len();
        let constraints = &boxes.constraints;
        // 未知数の番号。節点ごとにまとめる。
        let mut unknown = vec![usize::MAX; nodes * d];
        let mut groups = vec![0usize];
        let mut count = 0;
        for node in (0..nodes).filter(|n| !constraints.is_dependent(*n)) {
            for c in 0..d {
                if !self.fixed[node * d + c] {
                    unknown[node * d + c] = count;
                    count += 1;
                }
            }
            if count > *groups.last().expect("non-empty") {
                groups.push(count);
            }
        }
        if count > MAX_UNKNOWNS {
            return Err(format!(
                "the equations have {count} unknowns at grid {pitch} mm, above the limit of {MAX_UNKNOWNS}"
            ));
        }
        if count == 0 {
            return Ok(AssembledSystem {
                count: 0,
                unknown,
                rhs: Vec::new(),
                initial: Vec::new(),
                hierarchy: None,
            });
        }
        // 要素ごとの、隅を展開した (主節点, 重み)。
        let expansions: Vec<[Vec<(usize, f64)>; 8]> = boxes
            .elements
            .iter()
            .map(|element| std::array::from_fn(|a| constraints.expand(element[a])))
            .collect();
        // 主節点の隣接。
        let mut neighbours: Vec<Vec<u32>> = vec![Vec::new(); nodes];
        let mut masters: Vec<usize> = Vec::new();
        for expansion in &expansions {
            masters.clear();
            masters.extend(expansion.iter().flatten().map(|(m, _)| *m));
            masters.sort_unstable();
            masters.dedup();
            for &m in &masters {
                neighbours[m].extend(masters.iter().map(|n| *n as u32));
            }
        }
        for list in &mut neighbours {
            list.sort_unstable();
            list.dedup();
        }
        // 行ごとの列の並び。隣接する節点の順に、その未知数を並べる。
        let fixed = &self.fixed;
        let free = |node: usize| (0..d).filter(|c| !fixed[node * d + c]).count();
        let mut offsets: Vec<Vec<u32>> = Vec::with_capacity(nodes);
        for list in &neighbours {
            let mut total = 0u32;
            offsets.push(
                list.iter()
                    .map(|n| {
                        let at = total;
                        total += free(*n as usize) as u32;
                        at
                    })
                    .collect(),
            );
        }
        let mut start = vec![0usize; count + 1];
        for node in 0..nodes {
            let length: usize = neighbours[node].iter().map(|n| free(*n as usize)).sum();
            for c in 0..d {
                let row = unknown[node * d + c];
                if row != usize::MAX {
                    start[row + 1] = length;
                }
            }
        }
        for k in 0..count {
            start[k + 1] += start[k];
        }
        let mut index = vec![0u32; start[count]];
        for node in 0..nodes {
            for c in 0..d {
                let row = unknown[node * d + c];
                if row == usize::MAX {
                    continue;
                }
                let mut at = start[row];
                for n in &neighbours[node] {
                    for c2 in 0..d {
                        let col = unknown[*n as usize * d + c2];
                        if col != usize::MAX {
                            index[at] = col as u32;
                            at += 1;
                        }
                    }
                }
            }
        }
        // 列の並びは節点の番号の順で、未知数の番号も節点の順なので昇順である。
        let mut value = vec![0.0; index.len()];
        let mut rhs = vec![0.0; count];
        let size = 8 * d;
        for (e, expansion) in expansions.iter().enumerate() {
            let matrix = &self.matrices[self.kinds[e]];
            for i in 0..size {
                let (a, c1) = (i / d, i % d);
                for (m1, w1) in &expansion[a] {
                    let row = unknown[m1 * d + c1];
                    if row == usize::MAX {
                        continue;
                    }
                    for j in 0..size {
                        let k = matrix[i * size + j];
                        if k == 0.0 {
                            continue;
                        }
                        let (b, c2) = (j / d, j % d);
                        for (m2, w2) in &expansion[b] {
                            let v = w1 * w2 * k;
                            let col = unknown[m2 * d + c2];
                            if col == usize::MAX {
                                rhs[row] -= v * self.values[m2 * d + c2];
                                continue;
                            }
                            let slot = neighbours[*m1]
                                .binary_search(&(*m2 as u32))
                                .expect("neighbour");
                            let before = (0..c2).filter(|c| !fixed[m2 * d + c]).count();
                            let position = start[row] + offsets[*m1][slot] as usize + before;
                            value[position] += v;
                        }
                    }
                }
            }
        }
        let mut initial = vec![0.0; count];
        for node in 0..nodes {
            for c in 0..d {
                let row = unknown[node * d + c];
                if row == usize::MAX {
                    continue;
                }
                rhs[row] += self.rhs[node * d + c];
                initial[row] = self.values[node * d + c];
                if let Some(film) = self.film.get(node * d + c)
                    && *film != 0.0
                {
                    let slot = index[start[row]..start[row + 1]]
                        .binary_search(&(row as u32))
                        .expect("diagonal");
                    value[start[row] + slot] += film;
                }
            }
        }
        let matrix = Csr {
            rows: count,
            cols: count,
            start,
            index,
            value,
        };
        // 零空間の基底。熱伝導では定数、弾性では剛体の並進と回転 (位置は重心から測る)。
        let mut nullspace: Vec<Vec<f64>> = Vec::new();
        if d == 1 {
            nullspace.push(vec![1.0; count]);
        } else {
            let mut centre = [0.0; 3];
            let mut weight = 0.0;
            for node in (0..nodes).filter(|n| !constraints.is_dependent(*n)) {
                for (sum, value) in centre.iter_mut().zip(boxes.positions[node]) {
                    *sum += value;
                }
                weight += 1.0;
            }
            centre = centre.map(|v| v / weight);
            for k in 0..6 {
                let mut vector = vec![0.0; count];
                for node in 0..nodes {
                    let p: [f64; 3] =
                        std::array::from_fn(|axis| boxes.positions[node][axis] - centre[axis]);
                    let mode: [f64; 3] = match k {
                        0 => [1.0, 0.0, 0.0],
                        1 => [0.0, 1.0, 0.0],
                        2 => [0.0, 0.0, 1.0],
                        3 => [0.0, -p[2], p[1]],
                        4 => [p[2], 0.0, -p[0]],
                        _ => [-p[1], p[0], 0.0],
                    };
                    for c in 0..3 {
                        let row = unknown[node * 3 + c];
                        if row != usize::MAX {
                            vector[row] = mode[c];
                        }
                    }
                }
                nullspace.push(vector);
            }
        }
        Ok(AssembledSystem {
            count,
            unknown,
            rhs,
            initial,
            hierarchy: Some(Hierarchy::new(matrix, groups, nullspace)),
        })
    }

    /// 解き、節点ごとの値と共役勾配法の反復回数を返す。従属する節点の値は主節点から補間する。
    fn solve(mut self, pitch: f64) -> Result<(Vec<f64>, usize), Unsolved> {
        let boxes = &self.layout.boxes;
        let d = self.dofs;
        let nodes = boxes.positions.len();
        let assembled = self.assemble(pitch)?;
        let Some(hierarchy) = assembled.hierarchy else {
            boxes.constraints.fill(d, &mut self.values);
            return Ok((self.values, 0));
        };
        let mut x = assembled.initial;
        let Some(iterations) = hierarchy.solve(&assembled.rhs, &mut x) else {
            return Err(format!("the solver did not converge at grid {pitch} mm"));
        };
        for node in 0..nodes {
            for c in 0..d {
                let row = assembled.unknown[node * d + c];
                if row != usize::MAX {
                    self.values[node * d + c] = x[row];
                }
            }
        }
        boxes.constraints.fill(d, &mut self.values);
        Ok((self.values, iterations))
    }
}

/// 1つの格子での線形弾性の解。
struct ElasticSolution {
    layout: Layout,
    /// 節点の変位の大きさの最大。単位はmm。
    deflection_mm: f64,
    /// 要素の8隅のvon Mises相当応力の最大と、要素ごとの値。単位はMPa。拘束と荷重の近傍の
    /// 要素を除く。
    stress_mpa: f64,
    stress: Vec<(usize, f64)>,
    /// 要素の8隅の積層方向の垂直応力 (引張) の最大と、要素ごとの値。積層しない製造法では空。
    /// 拘束と荷重の近傍の要素を除く。
    interlayer_mpa: f64,
    interlayer: Vec<(usize, f64)>,
    /// 拘束と荷重の近傍の要素のvon Mises相当応力の最大。近傍が無ければNone。
    boundary_mpa: Option<f64>,
    /// 変位の大きい節点を含む要素。
    displaced: Vec<(usize, f64)>,
    /// 表面の要素の値。分布の表示に使う。
    surface: Vec<SurfaceCell>,
    iterations: usize,
}

/// 表面の1要素の、要素の8隅の応力の最大、層間の引張の最大、8節点の変位の大きさの最大。
struct SurfaceCell {
    element: usize,
    stress: f64,
    interlayer: f64,
    deflection: f64,
    /// 拘束と荷重の近傍で、応力を判定しない。
    excluded: bool,
}

/// 露出した面を持つ要素。
fn surface_mask(length: usize, patches: &[Patch]) -> Vec<bool> {
    let mut mask = vec![false; length];
    for patch in patches {
        mask[patch.element] = true;
    }
    mask
}

/// 解析できない理由。checkのmessageに書く。
type Unsolved = String;

/// 拘束を与えた格子。
struct Supported {
    layout: Layout,
    patches: Vec<Patch>,
    /// 拘束した自由度 (節点あたり3)。
    fixed: Vec<bool>,
    /// 拘束の面を持つ要素。
    boundary: Vec<bool>,
    /// 拘束の面に従属する節点が乗ったため、格子を作り直した回数。
    #[cfg_attr(not(test), allow(dead_code))]
    rounds: usize,
}

/// 拘束の面に乗る従属する節点を除くために格子を作り直す回数の上限。
const MAX_SUPPORT_ROUNDS: usize = 8;

/// 格子を作り、拘束の面の節点を拘束する。
///
/// 拘束の面に従属する節点が乗り、その主節点に拘束しないものがあると、節点は主節点の補間で
/// 動き、面の拘束が辺や点の拘束になる。そのような節点が八分木の節点なら、隣の大きいcellを
/// 分割して格子を作り直す。主節点がすべて拘束された従属する節点は、補間した値も0である。
/// 分割しても従属が残る節点 (壁の要素の側面に乗る八分木の節点など) と八分木の節点でない
/// 節点は、主節点の補間で動くままとする。主節点を拘束すると、拘束が面の外の節点へ広がる。
fn supported_mesh(
    model: &Model,
    part: &Part,
    supports: &[Region],
    pitch: f64,
    refinement: Option<&Refinement>,
    reach: f64,
) -> Result<Supported, Unsolved> {
    let mut pins = Pins::default();
    // 分割を試みた八分木の節点。
    let mut tried: HashSet<[i64; 3]> = HashSet::new();
    let mut rounds = 0;
    loop {
        let layout = mesh(part, pitch, refinement, &pins, MAX_ELEMENTS)?;
        let boxes = &layout.boxes;
        let patches = boxes.exposed();
        let mut fixed = vec![false; 3 * boxes.positions.len()];
        let mut boundary = vec![false; boxes.blocks.len()];
        // 拘束の面に乗る従属する節点と、それを隅とする要素の一辺。
        let mut dependent = Vec::new();
        for region in supports {
            let selected = region_patches(&layout, model, part, region, &patches, reach);
            let mut held = 0;
            for patch in &selected {
                boundary[patch.element] = true;
                for node in patch_nodes(&layout, patch) {
                    if boxes.constraints.is_dependent(node) {
                        dependent.push((node, layout.pitch[patch.element]));
                        continue;
                    }
                    for c in 0..3 {
                        fixed[3 * node + c] = true;
                    }
                    held += 1;
                }
            }
            if held == 0 {
                return Err(format!(
                    "support {region:?} covers no surface at grid {pitch} mm"
                ));
            }
        }
        let mut hanging = 0;
        for (node, side) in dependent {
            let masters = boxes.constraints.masters(node);
            if masters.iter().all(|(m, _)| fixed[3 * m]) {
                continue;
            }
            // 八分木の節点は、一度だけ隣のcellを分割する。分割しても従属が残る節点 (壁の要素の
            // 面に乗る節点など) と八分木の節点でない節点は、主節点の補間で動くままとする。
            if let Some(lattice) = layout.lattice(boxes.positions[node])
                && tried.insert(lattice)
            {
                pins.add(lattice, level_of((side / layout.unit).round() as i64));
                hanging += 1;
            }
        }
        if hanging == 0 {
            return Ok(Supported {
                layout,
                patches,
                fixed,
                boundary,
                rounds,
            });
        }
        rounds += 1;
        if rounds > MAX_SUPPORT_ROUNDS {
            return Err(format!(
                "a support meets a change of cell size that refinement does not remove at grid {pitch} mm"
            ));
        }
    }
}

/// 定常熱伝導の要素温度場を空間索引で引き、構造節点の位置で三線形補間する。
struct ThermalField<'a> {
    layout: &'a Layout,
    nodal_c: &'a [f64],
    bucket: f64,
    index: HashMap<[i64; 3], Vec<usize>>,
}

impl<'a> ThermalField<'a> {
    fn new(layout: &'a Layout, nodal_c: &'a [f64]) -> Self {
        let bucket = layout
            .boxes
            .blocks
            .iter()
            .map(|b| (0..3).map(|a| b.high[a] - b.low[a]).fold(0.0, f64::max))
            .fold(0.0, f64::max)
            .max(1e-6);
        let mut index: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
        for (e, block) in layout.boxes.blocks.iter().enumerate() {
            let low: [i64; 3] = std::array::from_fn(|a| (block.low[a] / bucket).floor() as i64);
            let high: [i64; 3] = std::array::from_fn(|a| (block.high[a] / bucket).floor() as i64);
            for z in low[2]..=high[2] {
                for y in low[1]..=high[1] {
                    for x in low[0]..=high[0] {
                        index.entry([x, y, z]).or_default().push(e);
                    }
                }
            }
        }
        Self {
            layout,
            nodal_c,
            bucket,
            index,
        }
    }

    fn temperature(&self, point: [f64; 3], fallback_c: f64) -> f64 {
        let reach = self.bucket;
        let low: [i64; 3] =
            std::array::from_fn(|a| ((point[a] - reach) / self.bucket).floor() as i64);
        let high: [i64; 3] =
            std::array::from_fn(|a| ((point[a] + reach) / self.bucket).floor() as i64);
        let mut best: Option<(f64, usize)> = None;
        for z in low[2]..=high[2] {
            for y in low[1]..=high[1] {
                for x in low[0]..=high[0] {
                    let Some(list) = self.index.get(&[x, y, z]) else {
                        continue;
                    };
                    for &e in list {
                        let block = &self.layout.boxes.blocks[e];
                        let gap: f64 = (0..3)
                            .map(|a| {
                                (block.low[a] - point[a])
                                    .max(point[a] - block.high[a])
                                    .max(0.0)
                                    .powi(2)
                            })
                            .sum();
                        if best.is_none_or(|(g, _)| gap < g) {
                            best = Some((gap, e));
                            if gap == 0.0 {
                                break;
                            }
                        }
                    }
                }
            }
        }
        let Some((_, e)) = best else {
            return fallback_c;
        };
        let block = &self.layout.boxes.blocks[e];
        let xi: [f64; 3] = std::array::from_fn(|a| {
            let span = (block.high[a] - block.low[a]).max(1e-12);
            ((point[a] - block.low[a]) / span).clamp(0.0, 1.0)
        });
        let weights = shape_values(xi);
        let elem = &self.layout.boxes.elements[e];
        (0..8).map(|a| weights[a] * self.nodal_c[elem[a]]).sum()
    }
}

/// 格子間隔`pitch`の格子で解く。`exclusion`は、拘束と荷重の近傍として応力を判定しない範囲を
/// 要素の面内の一辺に対する倍数で与える。
#[allow(clippy::too_many_arguments)]
fn solve_elastic(
    model: &Model,
    part: &Part,
    case: &StructuralCase,
    material: &Material,
    pitch: f64,
    refinement: Option<&Refinement>,
    reach: f64,
    exclusion: f64,
) -> Result<ElasticSolution, Unsolved> {
    let Supported {
        layout,
        patches,
        fixed,
        mut boundary,
        ..
    } = supported_mesh(model, part, &case.supports, pitch, refinement, reach)?;
    let elastic = material.elastic.as_ref().expect("validated");
    let boxes = &layout.boxes;
    let nodes = boxes.positions.len();
    let dofs = 3 * nodes;
    let count = boxes.blocks.len();
    let mut rhs = vec![0.0; dofs];
    for force in &case.forces {
        let selected = region_patches(&layout, model, part, &force.region, &patches, reach);
        if selected.is_empty() {
            return Err(format!(
                "force region {:?} covers no surface at grid {pitch} mm",
                force.region
            ));
        }
        for patch in &selected {
            boundary[patch.element] = true;
        }
        for (node, share) in surface_shares(&layout, &selected) {
            for c in 0..3 {
                rhs[3 * node + c] += force.newtons[c] * share;
            }
        }
    }
    if let Some(acc) = case.acceleration_m_per_s2 {
        // 密度kg/m³ = 1e-9 kg/mm³。1 kg · 1 m/s² = 1 Nなので要素体積V_e (mm³) の体積力はρ·1e-9·V_e·a (N)。
        let density = material.density_kg_per_m3.expect("validated");
        for (e, block) in boxes.blocks.iter().enumerate() {
            let corner_mass_kg = density * 1e-9 * block.volume() / 8.0;
            for &node in &boxes.elements[e] {
                for (master, weight) in boxes.constraints.expand(node) {
                    for c in 0..3 {
                        rhs[3 * master + c] += corner_mass_kg * acc[c] * weight;
                    }
                }
            }
        }
    }
    if floating(&layout, |node| fixed[3 * node]) {
        return Err(format!(
            "a connected piece of the part touches no support at grid {pitch} mm"
        ));
    }
    let mut kinds: Kinds<BoxElement> = Kinds::new(1e-6 * layout.unit);
    let element_kinds: Vec<usize> = boxes
        .blocks
        .iter()
        .map(|block| {
            kinds.index(block.size(), |size| {
                box_element(elastic.poisson_ratio, size)
            })
        })
        .collect();
    // 熱連成がある場合は同じ格子間隔・細分で温度場を解き、節点ごとの温度上昇ΔTと等価節点熱荷重を作る。
    let thermal_coupling: Option<(Vec<f64>, Vec<[f64; 9]>, f64)> =
        if let (Some(tc_id), Some(t_ref)) = (&case.thermal_case, case.reference_temperature_c) {
            let tc = model
                .analyses
                .thermal
                .iter()
                .find(|t| &t.id == tc_id)
                .expect("validated");
            let thermal = solve_thermal(model, part, tc, material, pitch, refinement, reach)?;
            let field = ThermalField::new(&thermal.layout, &thermal.nodal_c);
            let delta_t: Vec<f64> = boxes
                .positions
                .iter()
                .map(|p| field.temperature(*p, t_ref) - t_ref)
                .collect();
            let alpha_cte = material.thermal_expansion_per_k.expect("validated");
            let bulk_alpha =
                elastic.youngs_modulus_mpa * alpha_cte / (1.0 - 2.0 * elastic.poisson_ratio);
            let gauss = gauss_points();
            let gauss_shapes: [[f64; 8]; 8] = gauss.map(shape_values);
            let mut bubble_forces = Vec::with_capacity(count);
            for (e, elem) in boxes.elements.iter().enumerate() {
                let kind = &kinds.table[element_kinds[e]];
                let volume = boxes.blocks[e].volume();
                let corner_dt: [f64; 8] = std::array::from_fn(|a| delta_t[elem[a]]);
                let mut f_u = [0.0; 24];
                let mut f_alpha = [0.0; 9];
                for (gp, xi) in gauss.iter().enumerate() {
                    let dt: f64 = (0..8).map(|a| gauss_shapes[gp][a] * corner_dt[a]).sum();
                    let pressure = bulk_alpha * dt * (volume / 8.0);
                    let b = strain_matrix(*xi, kind.size);
                    for j in 0..24 {
                        f_u[j] += pressure * (b[0][j] + b[1][j] + b[2][j]);
                    }
                    let g = bubble_matrix(*xi, kind.size);
                    for m in 0..9 {
                        f_alpha[m] += pressure * (g[0][m] + g[1][m] + g[2][m]);
                    }
                }
                for (a, &node) in elem.iter().enumerate() {
                    for c in 0..3 {
                        let j = 3 * a + c;
                        let condensed: f64 = f_u[j]
                            + (0..9)
                                .map(|m| kind.internal[m][j] * f_alpha[m])
                                .sum::<f64>();
                        for (master, weight) in boxes.constraints.expand(node) {
                            rhs[3 * master + c] += condensed * weight;
                        }
                    }
                }
                bubble_forces.push(f_alpha);
            }
            Some((delta_t, bubble_forces, bulk_alpha))
        } else {
            None
        };
    let matrices = kinds
        .table
        .iter()
        .map(|kind| {
            kind.stiffness
                .iter()
                .flatten()
                .map(|k| elastic.youngs_modulus_mpa * k)
                .collect()
        })
        .collect();
    let system = System {
        layout: &layout,
        dofs: 3,
        kinds: element_kinds.clone(),
        matrices,
        fixed,
        values: vec![0.0; dofs],
        rhs,
        film: Vec::new(),
    };
    let (displacement, iterations) = system.solve(pitch)?;

    let deflection = |node: usize| {
        (0..3)
            .map(|c| displacement[3 * node + c].powi(2))
            .sum::<f64>()
            .sqrt()
    };
    let deflection_mm = (0..nodes).map(deflection).fold(0.0, f64::max);
    let d = elasticity(elastic.poisson_ratio);
    let build = part
        .adopted_plan()
        .filter(|plan| plan.process.layering().is_some())
        .map(|plan| plan.orientation.build_vector());
    let near = near_boundary(&layout, &boundary, exclusion);
    let mut boundary_mpa: Option<f64> = None;
    let mut stress = Vec::with_capacity(count);
    let mut interlayer = Vec::new();
    let mut displaced = Vec::with_capacity(count);
    let on_surface = surface_mask(count, &patches);
    let mut surface = Vec::new();
    // 要素の8隅で応力を求める。表面の隅の値は、平らな面の曲げで表面の応力に当たる。
    type CornerMatrices = [([[f64; 24]; 6], [[f64; 9]; 6]); 8];
    let corner_matrices: Vec<CornerMatrices> = kinds
        .table
        .iter()
        .map(|kind| {
            CORNERS.map(|c| {
                let point = c.map(|v| v as f64);
                (
                    strain_matrix(point, kind.size),
                    bubble_matrix(point, kind.size),
                )
            })
        })
        .collect();
    for (e, nodes) in boxes.elements.iter().enumerate() {
        let moved = nodes.iter().map(|n| deflection(*n)).fold(0.0, f64::max);
        displaced.push((e, moved));
        let mut local = [0.0; 24];
        for (a, node) in nodes.iter().enumerate() {
            for c in 0..3 {
                local[3 * a + c] = displacement[3 * node + c];
            }
        }
        let kind = &kinds.table[element_kinds[e]];
        let mut mises_max = 0.0f64;
        let mut normal_max = 0.0f64;
        let mut amplitude: [f64; 9] = std::array::from_fn(|m| {
            kind.internal[m]
                .iter()
                .zip(local.iter())
                .map(|(r, u)| r * u)
                .sum()
        });
        if let Some((_, bubble_forces, _)) = &thermal_coupling {
            let f_alpha = &bubble_forces[e];
            for (m, amp) in amplitude.iter_mut().enumerate() {
                *amp += (0..9)
                    .map(|n| kind.k_aa_inv[m][n] * f_alpha[n])
                    .sum::<f64>()
                    / elastic.youngs_modulus_mpa;
            }
        }
        for (corner_idx, (b, g)) in corner_matrices[element_kinds[e]].iter().enumerate() {
            let strain: [f64; 6] = std::array::from_fn(|i| {
                let nodal: f64 = b[i].iter().zip(local.iter()).map(|(b, u)| b * u).sum();
                let bubble: f64 = g[i].iter().zip(amplitude.iter()).map(|(g, a)| g * a).sum();
                nodal + bubble
            });
            let mut sigma: [f64; 6] = std::array::from_fn(|i| {
                elastic.youngs_modulus_mpa * (0..6).map(|m| d[i][m] * strain[m]).sum::<f64>()
            });
            if let Some((delta_t, _, bulk_alpha)) = &thermal_coupling {
                let thermal_sigma = bulk_alpha * delta_t[nodes[corner_idx]];
                sigma[0] -= thermal_sigma;
                sigma[1] -= thermal_sigma;
                sigma[2] -= thermal_sigma;
            }
            let [sx, sy, sz, tyz, txz, txy] = sigma;
            let mises = (0.5 * ((sx - sy).powi(2) + (sy - sz).powi(2) + (sz - sx).powi(2))
                + 3.0 * (tyz * tyz + txz * txz + txy * txy))
                .sqrt();
            mises_max = mises_max.max(mises);
            if let Some(n) = build {
                let tensor = [[sx, txy, txz], [txy, sy, tyz], [txz, tyz, sz]];
                let normal: f64 = (0..3)
                    .map(|i| (0..3).map(|j| n[i] * tensor[i][j] * n[j]).sum::<f64>())
                    .sum();
                normal_max = normal_max.max(normal);
            }
        }
        if on_surface[e] {
            surface.push(SurfaceCell {
                element: e,
                stress: mises_max,
                interlayer: normal_max,
                deflection: moved,
                excluded: near[e],
            });
        }
        if near[e] {
            boundary_mpa = Some(boundary_mpa.unwrap_or(0.0).max(mises_max));
            continue;
        }
        stress.push((e, mises_max));
        if build.is_some() {
            interlayer.push((e, normal_max));
        }
    }
    let maximum = |values: &[(usize, f64)]| values.iter().map(|(_, v)| *v).fold(0.0, f64::max);
    Ok(ElasticSolution {
        layout,
        deflection_mm,
        stress_mpa: maximum(&stress),
        interlayer_mpa: maximum(&interlayer),
        boundary_mpa,
        stress,
        interlayer,
        displaced,
        surface,
        iterations,
    })
}

/// 1つの格子での定常熱伝導の解。
struct ThermalSolution {
    layout: Layout,
    /// 節点ごとの温度。熱弾性連成の補間にも使う。単位は°C。
    nodal_c: Vec<f64>,
    /// 節点の温度の最大。単位は°C。
    max_c: f64,
    /// 要素の8節点の温度の最大。
    cells: Vec<(usize, f64)>,
    /// 表面の要素の、8節点の温度の最大。分布の表示に使う。
    surface: Vec<(usize, f64)>,
    iterations: usize,
}

fn solve_thermal(
    model: &Model,
    part: &Part,
    case: &ThermalCase,
    material: &Material,
    pitch: f64,
    refinement: Option<&Refinement>,
    reach: f64,
) -> Result<ThermalSolution, Unsolved> {
    let mut pins = Pins::default();
    let mut tried: HashSet<[i64; 3]> = HashSet::new();
    let mut rounds = 0;
    let (layout, patches, fixed, mut temperature) = loop {
        let layout = mesh(part, pitch, refinement, &pins, MAX_ELEMENTS)?;
        let boxes = &layout.boxes;
        let n = boxes.positions.len();
        let patches = boxes.exposed();
        let mut fixed = vec![false; n];
        let mut temperature = vec![0.0; n];
        // 節点に固定した温度。異なる温度の領域が節点を共有すると、記述順で解が変わるため解かない。
        let mut assigned: Vec<Option<f64>> = vec![None; n];
        let mut dependent: Vec<(usize, f64, f64)> = Vec::new();
        for item in &case.fixed_temperatures {
            let selected = region_patches(&layout, model, part, &item.region, &patches, reach);
            let mut held = 0;
            for patch in &selected {
                for node in patch_nodes(&layout, patch) {
                    if boxes.constraints.is_dependent(node) {
                        dependent.push((node, layout.pitch[patch.element], item.celsius));
                        continue;
                    }
                    if let Some(other) = assigned[node]
                        && other != item.celsius
                    {
                        return Err(format!(
                            "fixed temperatures {other} °C and {} °C meet at the same surface at grid {pitch} mm",
                            item.celsius
                        ));
                    }
                    assigned[node] = Some(item.celsius);
                    fixed[node] = true;
                    temperature[node] = item.celsius;
                    held += 1;
                }
            }
            if held == 0 {
                return Err(format!(
                    "fixed temperature region {:?} covers no surface at grid {pitch} mm",
                    item.region
                ));
            }
        }
        let mut hanging = 0;
        for (node, side, celsius) in dependent {
            let masters = boxes.constraints.masters(node);
            for (master, _) in masters {
                if let Some(other) = assigned[*master]
                    && other != celsius
                {
                    return Err(format!(
                        "fixed temperatures {other} °C and {celsius} °C meet at the same surface at grid {pitch} mm"
                    ));
                }
            }
            if masters.iter().all(|(m, _)| assigned[*m] == Some(celsius)) {
                continue;
            }
            if let Some(lattice) = layout.lattice(boxes.positions[node])
                && tried.insert(lattice)
            {
                pins.add(lattice, level_of((side / layout.unit).round() as i64));
                hanging += 1;
            }
        }
        if hanging == 0 {
            break (layout, patches, fixed, temperature);
        }
        rounds += 1;
        if rounds > MAX_SUPPORT_ROUNDS {
            return Err(format!(
                "a fixed temperature meets a change of cell size that refinement does not remove at grid {pitch} mm"
            ));
        }
    };
    let boxes = &layout.boxes;
    // 熱伝導率はW/(m·K)で与えられ、mmの格子ではW/(mm·K)とする。
    let conductivity = material.thermal_conductivity_w_per_mk.expect("validated") / 1000.0;
    let n = boxes.positions.len();
    let count = boxes.blocks.len();
    let mut rhs = vec![0.0; n];
    let mut film = vec![0.0; n];
    // 1つの面は、最初に一致した対流の領域にだけ属する。
    let mut claimed: HashSet<[u64; 6]> = HashSet::new();
    let key = |patch: &Patch| -> [u64; 6] {
        [
            patch.element as u64,
            (2 * patch.axis + usize::from(patch.positive)) as u64,
            patch.rect[0][0].to_bits(),
            patch.rect[0][1].to_bits(),
            patch.rect[1][0].to_bits(),
            patch.rect[1][1].to_bits(),
        ]
    };
    for item in &case.convection {
        let selected = region_patches(&layout, model, part, &item.region, &patches, reach);
        if selected.is_empty() {
            return Err(format!(
                "convection region {:?} covers no surface at grid {pitch} mm",
                item.region
            ));
        }
        for patch in selected {
            if !claimed.insert(key(&patch)) {
                continue;
            }
            // 熱伝達係数はW/(m²·K)で与えられ、mm²の面ではW/(mm²·K)とする。膜の項は4隅へ
            // 集中させる。従属する隅の分は主節点へ配る。
            let conductance = item.h_w_per_m2k * 1e-6 * patch_area(&patch);
            for (corner, share, _) in patch_shares(&layout, &patch) {
                let node = boxes.elements[patch.element][corner];
                for (master, weight) in boxes.constraints.expand(node) {
                    film[master] += conductance * share * weight;
                    rhs[master] += conductance * share * weight * item.ambient_c;
                }
            }
        }
    }
    for input in &case.heat_inputs {
        let selected = region_patches(&layout, model, part, &input.region, &patches, reach);
        if selected.is_empty() {
            return Err(format!(
                "heat input region {:?} covers no surface at grid {pitch} mm",
                input.region
            ));
        }
        for (node, share) in surface_shares(&layout, &selected) {
            rhs[node] += input.watts * share;
        }
    }
    if floating(&layout, |node| fixed[node] || film[node] > 0.0) {
        return Err(format!(
            "a connected piece of the part touches no convection or fixed temperature at grid {pitch} mm"
        ));
    }
    // 対流も固定温度も無い節点の初期値は、周囲温度の平均とする。収束を速めるだけである。
    let start = case
        .convection
        .iter()
        .map(|c| c.ambient_c)
        .chain(case.fixed_temperatures.iter().map(|t| t.celsius))
        .sum::<f64>()
        / (case.convection.len() + case.fixed_temperatures.len()) as f64;
    for node in 0..n {
        if !fixed[node] {
            temperature[node] = start;
        }
    }
    let mut kinds: Kinds<Vec<f64>> = Kinds::new(1e-6 * layout.unit);
    let element_kinds: Vec<usize> = boxes
        .blocks
        .iter()
        .map(|block| kinds.index(block.size(), box_conduction))
        .collect();
    let matrices = kinds
        .table
        .iter()
        .map(|k| k.iter().map(|v| conductivity * v).collect())
        .collect();
    let system = System {
        layout: &layout,
        dofs: 1,
        kinds: element_kinds,
        matrices,
        fixed,
        values: temperature,
        rhs,
        film,
    };
    let (temperature, iterations) = system.solve(pitch)?;
    let cells: Vec<(usize, f64)> = boxes
        .elements
        .iter()
        .enumerate()
        .map(|(e, element)| {
            (
                e,
                element
                    .iter()
                    .map(|node| temperature[*node])
                    .fold(f64::MIN, f64::max),
            )
        })
        .collect();
    let max_c = cells.iter().map(|(_, t)| *t).fold(f64::MIN, f64::max);
    let on_surface = surface_mask(count, &patches);
    let surface = cells
        .iter()
        .copied()
        .filter(|(e, _)| on_surface[*e])
        .collect();
    Ok(ThermalSolution {
        layout,
        nodal_c: temperature,
        max_c,
        cells,
        surface,
        iterations,
    })
}

/// 1つの格子での固有振動数解析の解。
struct ModalSolution {
    layout: Layout,
    /// 第1次固有振動数。単位はHz。
    frequency_hz: f64,
    /// 要素ごとの正規化モード振幅 (0〜1)。下限不足のとき腹の領域を検出箇所にする。
    cells: Vec<(usize, f64)>,
    /// 表面の要素の正規化モード振幅。viewerの分布表示に使う。
    surface: Vec<(usize, f64)>,
    iterations: usize,
}

/// 直方体要素の整合質量行列の重み `∫ N_a N_b dξ` (合計1)。
fn consistent_mass_weights() -> [[f64; 8]; 8] {
    std::array::from_fn(|a| {
        std::array::from_fn(|b| {
            (0..3)
                .map(|axis| {
                    if CORNERS[a][axis] == CORNERS[b][axis] {
                        1.0 / 3.0
                    } else {
                        1.0 / 6.0
                    }
                })
                .product()
        })
    })
}

const MAX_MODAL_STEPS: usize = 24;

fn solve_modal(
    model: &Model,
    part: &Part,
    case: &ModalCase,
    material: &Material,
    pitch: f64,
    refinement: Option<&Refinement>,
    reach: f64,
) -> Result<ModalSolution, Unsolved> {
    let Supported {
        layout,
        patches,
        fixed,
        ..
    } = supported_mesh(model, part, &case.supports, pitch, refinement, reach)?;
    if floating(&layout, |node| fixed[3 * node]) {
        return Err(format!(
            "a connected piece of the part touches no support at grid {pitch} mm"
        ));
    }
    let elastic = material.elastic.as_ref().expect("validated");
    let density = material.density_kg_per_m3.expect("validated");
    let boxes = &layout.boxes;
    let nodes = boxes.positions.len();
    let dofs = 3 * nodes;
    let count_elems = boxes.blocks.len();
    let mut kinds: Kinds<BoxElement> = Kinds::new(1e-6 * layout.unit);
    let element_kinds: Vec<usize> = boxes
        .blocks
        .iter()
        .map(|block| {
            kinds.index(block.size(), |size| {
                box_element(elastic.poisson_ratio, size)
            })
        })
        .collect();
    let matrices = kinds
        .table
        .iter()
        .map(|kind| {
            kind.stiffness
                .iter()
                .flatten()
                .map(|k| elastic.youngs_modulus_mpa * k)
                .collect()
        })
        .collect();
    let system = System {
        layout: &layout,
        dofs: 3,
        kinds: element_kinds,
        matrices,
        fixed,
        values: vec![0.0; dofs],
        rhs: vec![0.0; dofs],
        film: Vec::new(),
    };
    let assembled = system.assemble(pitch)?;
    let (n_free, Some(hierarchy)) = (assembled.count, assembled.hierarchy.as_ref()) else {
        return Err(format!(
            "every node of part {} is fixed by supports at grid {pitch} mm",
            part.id
        ));
    };
    let weights = consistent_mass_weights();
    let volumes: Vec<f64> = boxes.blocks.iter().map(Block::volume).collect();
    let expansions: Vec<[Vec<(usize, f64)>; 8]> = boxes
        .elements
        .iter()
        .map(|elem| std::array::from_fn(|a| boxes.constraints.expand(elem[a])))
        .collect();
    // 密度ρ·1e-12は一様な定数なので、反復中は体積ベースの幾何質量行列M̃ (mm³) を使い、
    // 桁落ちを避けて最後にω² = λ̃ / (ρ·1e-12)へ換算する。
    let apply_mass = |u: &[f64], out: &mut [f64]| {
        let mut full_u = vec![0.0; dofs];
        for node in 0..nodes {
            for c in 0..3 {
                let row = assembled.unknown[3 * node + c];
                if row != usize::MAX {
                    full_u[3 * node + c] = u[row];
                }
            }
        }
        boxes.constraints.fill(3, &mut full_u);
        out.fill(0.0);
        for (e, elem) in boxes.elements.iter().enumerate() {
            let vol = volumes[e];
            let mut local_u = [[0.0; 3]; 8];
            for (b, &nb) in elem.iter().enumerate() {
                local_u[b] = [full_u[3 * nb], full_u[3 * nb + 1], full_u[3 * nb + 2]];
            }
            for a in 0..8 {
                let mut f_a = [0.0; 3];
                for b in 0..8 {
                    let w = vol * weights[a][b];
                    for c in 0..3 {
                        f_a[c] += w * local_u[b][c];
                    }
                }
                for (master, weight) in &expansions[e][a] {
                    for (c, &fc) in f_a.iter().enumerate() {
                        let row = assembled.unknown[3 * master + c];
                        if row != usize::MAX {
                            out[row] += weight * fc;
                        }
                    }
                }
            }
        }
    };
    let dot = |a: &[f64], b: &[f64]| -> f64 { a.iter().zip(b).map(|(p, q)| p * q).sum() };

    // 決定的な2本の初期ベクトル。並進3軸とねじり成分を含め、対称断面でも最低次モードと直交しない。
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    for p in &boxes.positions {
        for a in 0..3 {
            low[a] = low[a].min(p[a]);
            high[a] = high[a].max(p[a]);
        }
    }
    let centre: [f64; 3] = std::array::from_fn(|a| 0.5 * (low[a] + high[a]));
    let span = (0..3).map(|a| high[a] - low[a]).fold(1.0, f64::max);
    let seed_vector = |variant: usize| -> Vec<f64> {
        let mut vec = vec![0.0; n_free];
        let base = if variant == 0 {
            [1.0, 0.713, 0.531]
        } else {
            [-0.419, 0.887, -0.647]
        };
        let sign = if variant == 0 { 1.0 } else { -1.0 };
        for node in 0..nodes {
            let p = boxes.positions[node];
            let rel: [f64; 3] = std::array::from_fn(|a| (p[a] - centre[a]) / span);
            for c in 0..3 {
                let row = assembled.unknown[3 * node + c];
                if row != usize::MAX {
                    let twist = 0.23 * rel[(c + 1) % 3] - 0.17 * rel[(c + 2) % 3];
                    vec[row] = base[c] + sign * twist;
                }
            }
        }
        vec
    };

    let use_two = n_free >= 2;
    let mut u0 = seed_vector(0);
    let mut u1 = if use_two { seed_vector(1) } else { Vec::new() };
    let mut mu0 = vec![0.0; n_free];
    let mut mu1 = vec![0.0; if use_two { n_free } else { 0 }];
    let mut v0 = vec![0.0; n_free];
    let mut v1 = vec![0.0; if use_two { n_free } else { 0 }];
    let mut kv0 = vec![0.0; n_free];
    let mut kv1 = vec![0.0; if use_two { n_free } else { 0 }];
    let mut prev_lambda = 0.0f64;
    let mut lambda = 0.0f64;
    let mut total_cg = 0usize;

    for step in 0..MAX_MODAL_STEPS {
        apply_mass(&u0, &mut mu0);
        let n0 = dot(&u0, &mu0).max(0.0).sqrt();
        if n0 <= 0.0 {
            return Err(format!("zero modal mass at grid {pitch} mm"));
        }
        for i in 0..n_free {
            u0[i] /= n0;
            mu0[i] /= n0;
        }
        if step == 0 {
            v0.fill(0.0);
        } else if lambda > 0.0 {
            for i in 0..n_free {
                v0[i] = u0[i] / lambda;
            }
        }
        let Some(it0) = hierarchy.solve(&mu0, &mut v0) else {
            return Err(format!(
                "modal inverse iteration did not converge at grid {pitch} mm"
            ));
        };
        total_cg += it0;

        if use_two {
            let proj_u = dot(&u1, &mu0);
            for i in 0..n_free {
                u1[i] -= proj_u * u0[i];
            }
            apply_mass(&u1, &mut mu1);
            let mut n1 = dot(&u1, &mu1).max(0.0).sqrt();
            if n1 <= 1e-12 {
                for (i, val) in u1.iter_mut().enumerate() {
                    *val = ((i * 7919 + step * 104_729) % 1009) as f64 / 1009.0 - 0.5;
                }
                let p2 = dot(&u1, &mu0);
                for i in 0..n_free {
                    u1[i] -= p2 * u0[i];
                }
                apply_mass(&u1, &mut mu1);
                n1 = dot(&u1, &mu1).max(f64::MIN_POSITIVE).sqrt();
            }
            for i in 0..n_free {
                u1[i] /= n1;
                mu1[i] /= n1;
            }
            if step == 0 {
                v1.fill(0.0);
            }
            let Some(it1) = hierarchy.solve(&mu1, &mut v1) else {
                return Err(format!(
                    "modal subspace solver did not converge at grid {pitch} mm"
                ));
            };
            total_cg += it1;

            // (v0, v1) をM̃直交正規化して2×2 Rayleigh-Ritz射影 K̂ c = λ̃ c を解く。
            apply_mass(&v0, &mut mu0);
            let vn0 = dot(&v0, &mu0).max(f64::MIN_POSITIVE).sqrt();
            for i in 0..n_free {
                v0[i] /= vn0;
                mu0[i] /= vn0;
            }
            let pv = dot(&v1, &mu0);
            for i in 0..n_free {
                v1[i] -= pv * v0[i];
            }
            apply_mass(&v1, &mut mu1);
            let vn1 = dot(&v1, &mu1).max(0.0).sqrt();
            hierarchy.apply(&v0, &mut kv0);
            let k00 = dot(&v0, &kv0);
            if vn1 > 1e-12 {
                for val in &mut v1 {
                    *val /= vn1;
                }
                hierarchy.apply(&v1, &mut kv1);
                let k11 = dot(&v1, &kv1);
                let k01 = 0.5 * (dot(&v0, &kv1) + dot(&v1, &kv0));
                let avg = 0.5 * (k00 + k11);
                let diff = 0.5 * (k00 - k11);
                let disc = (diff * diff + k01 * k01).sqrt();
                lambda = (avg - disc).max(0.0);
                let theta = 0.5 * (-2.0 * k01).atan2(k11 - k00);
                let (cs, sn) = (theta.cos(), theta.sin());
                for i in 0..n_free {
                    u0[i] = cs * v0[i] + sn * v1[i];
                    u1[i] = -sn * v0[i] + cs * v1[i];
                }
            } else {
                lambda = k00.max(0.0);
                u0.copy_from_slice(&v0);
            }
        } else {
            apply_mass(&v0, &mut mu0);
            let vn0 = dot(&v0, &mu0).max(f64::MIN_POSITIVE).sqrt();
            for val in &mut v0 {
                *val /= vn0;
            }
            hierarchy.apply(&v0, &mut kv0);
            lambda = dot(&v0, &kv0).max(0.0);
            u0.copy_from_slice(&v0);
        }

        if step >= 2 && lambda > 0.0 && (lambda - prev_lambda).abs() <= 1e-7 * lambda {
            break;
        }
        prev_lambda = lambda;
    }

    let omega_sq = lambda / (density * 1e-12);
    let frequency_hz = omega_sq.max(0.0).sqrt() / (2.0 * std::f64::consts::PI);

    let mut mode_full = vec![0.0; dofs];
    for node in 0..nodes {
        for c in 0..3 {
            let row = assembled.unknown[3 * node + c];
            if row != usize::MAX {
                mode_full[3 * node + c] = u0[row];
            }
        }
    }
    boxes.constraints.fill(3, &mut mode_full);
    let amp_node: Vec<f64> = (0..nodes)
        .map(|n| {
            (0..3)
                .map(|c| mode_full[3 * n + c].powi(2))
                .sum::<f64>()
                .sqrt()
        })
        .collect();
    let max_amp = amp_node.iter().copied().fold(0.0, f64::max).max(1e-30);
    let cells: Vec<(usize, f64)> = boxes
        .elements
        .iter()
        .enumerate()
        .map(|(e, elem)| {
            let val = elem
                .iter()
                .map(|&n| amp_node[n] / max_amp)
                .fold(0.0, f64::max);
            (e, val)
        })
        .collect();
    let on_surface = surface_mask(count_elems, &patches);
    let surface = cells
        .iter()
        .copied()
        .filter(|(e, _)| on_surface[*e])
        .collect();
    Ok(ModalSolution {
        layout,
        frequency_hz,
        cells,
        surface,
        iterations: total_cg,
    })
}

/// 2次元点群の反時計回りの凸包 (Andrew's monotone chain)。
fn convex_hull_2d(mut points: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    points.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    points.dedup_by(|a, b| (a[0] - b[0]).abs() <= 1e-9 && (a[1] - b[1]).abs() <= 1e-9);
    if points.len() <= 2 {
        return points;
    }
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| -> f64 {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let mut lower: Vec<[f64; 2]> = Vec::with_capacity(points.len());
    for &p in &points {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper: Vec<[f64; 2]> = Vec::with_capacity(points.len());
    for &p in points.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0.0 {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// 1つの格子での重心・転倒安定性解析の解。
struct StabilitySolution {
    label: String,
    parts_mass_g: f64,
    payload_mass_g: f64,
    total_mass_g: f64,
    center_of_mass: [f64; 3],
    margin_mm: f64,
    tip_angle_deg: f64,
    ground_coord: f64,
    critical_edge: ([f64; 2], [f64; 2]),
}

fn solve_stability(
    model: &Model,
    case: &StabilityCase,
    pitch: f64,
    refinements: &[Option<Refinement>],
) -> Result<StabilitySolution, Unsolved> {
    let down_axis = case.down.axis().index();
    let [u_axis, v_axis] = case.down.axis().plane();
    let down_positive = case.down.is_positive();

    let mut parts_mass_g = 0.0f64;
    let mut moment = [0.0f64; 3];
    let mut min_low = f64::INFINITY;
    let mut max_high = f64::NEG_INFINITY;
    let mut min_pitch = f64::INFINITY;
    let mut max_pitch = 0.0f64;
    let mut part_layouts: Vec<Layout> = Vec::with_capacity(case.parts.len());

    for (idx, part_id) in case.parts.iter().enumerate() {
        let part = case_part(model, part_id, "")?;
        let material = case_material(model, part, "")?;
        let density = material.density_kg_per_m3.expect("validated");
        let layout = mesh(
            part,
            pitch,
            refinements[idx].as_ref(),
            &Pins::default(),
            MAX_ELEMENTS,
        )?;
        if layout.boxes.blocks.is_empty() {
            return Err(format!("part {part_id} has no cells at grid {pitch} mm"));
        }
        let (lo, hi) = layout.pitches();
        min_pitch = min_pitch.min(lo);
        max_pitch = max_pitch.max(hi);
        for block in &layout.boxes.blocks {
            // 密度kg/m³ = 1e-6 g/mm³。
            let m_g = density * 1e-6 * block.volume();
            let c = block.centre();
            parts_mass_g += m_g;
            for a in 0..3 {
                moment[a] += m_g * c[a];
            }
            min_low = min_low.min(block.low[down_axis]);
            max_high = max_high.max(block.high[down_axis]);
        }
        part_layouts.push(layout);
    }

    let mut payload_mass_g = 0.0f64;
    for payload in &case.payloads {
        payload_mass_g += payload.mass_g;
        for (m, &coord) in moment.iter_mut().zip(&payload.center) {
            *m += payload.mass_g * coord;
        }
    }
    let total_mass_g = parts_mass_g + payload_mass_g;
    if total_mass_g <= 0.0 {
        return Err(format!("total mass is zero at grid {pitch} mm"));
    }
    let center_of_mass = moment.map(|m| m / total_mass_g);
    let ground_coord = if down_positive { max_high } else { min_low };
    let com_height = if down_positive {
        (ground_coord - center_of_mass[down_axis]).max(0.0)
    } else {
        (center_of_mass[down_axis] - ground_coord).max(0.0)
    };

    // 最下層 (局所cell間隔の0.75倍以内) に接する要素の底面4隅を集めて接地2次元凸包を作る。
    let mut footprint_points: Vec<[f64; 2]> = Vec::new();
    for layout in &part_layouts {
        for (e, block) in layout.boxes.blocks.iter().enumerate() {
            let gap = if down_positive {
                ground_coord - block.high[down_axis]
            } else {
                block.low[down_axis] - ground_coord
            };
            if gap <= 0.75 * layout.pitch[e] + 1e-9 {
                let (u0, u1) = (block.low[u_axis], block.high[u_axis]);
                let (v0, v1) = (block.low[v_axis], block.high[v_axis]);
                footprint_points.push([u0, v0]);
                footprint_points.push([u1, v0]);
                footprint_points.push([u0, v1]);
                footprint_points.push([u1, v1]);
            }
        }
    }
    let hull = convex_hull_2d(footprint_points);
    if hull.len() < 3 {
        return Err(format!(
            "resting footprint degenerates to fewer than 3 non-collinear points at grid {pitch} mm"
        ));
    }

    let c2 = [center_of_mass[u_axis], center_of_mass[v_axis]];
    let mut margin_mm = f64::INFINITY;
    let mut critical_edge = (hull[0], hull[1]);
    for i in 0..hull.len() {
        let p0 = hull[i];
        let p1 = hull[(i + 1) % hull.len()];
        let du = p1[0] - p0[0];
        let dv = p1[1] - p0[1];
        let len = (du * du + dv * dv).sqrt();
        if len <= 1e-12 {
            continue;
        }
        // CCWの辺p0->p1に対する符号付き内側距離。正なら凸包の内部側にある。
        let signed = (du * (c2[1] - p0[1]) - dv * (c2[0] - p0[0])) / len;
        if signed < margin_mm {
            margin_mm = signed;
            critical_edge = (p0, p1);
        }
    }
    let tip_angle_deg = if com_height <= 1e-12 {
        if margin_mm > 0.0 { 90.0 } else { -90.0 }
    } else {
        margin_mm.atan2(com_height).to_degrees()
    };
    Ok(StabilitySolution {
        label: range_label((min_pitch, max_pitch), 1.0),
        parts_mass_g,
        payload_mass_g,
        total_mass_g,
        center_of_mass,
        margin_mm,
        tip_angle_deg,
        ground_coord,
        critical_edge,
    })
}

/// 格子間隔h、2h、4hの値から求めた収束の判定。
struct Convergence {
    /// hと2hの値の相対差。
    change: f64,
    /// 上限と比べる値。
    judged: f64,
    /// 収束していない理由。
    unconverged: Option<String>,
}

/// 格子間隔h、2h、4hの値`values`の収束を判定し、安全側に外挿する。値は`reference`からの差で
/// 扱う。相対差の分母は3つの値の絶対値の最大とし、`limit`の`CONVERGENCE_FLOOR`倍を下限とする。
///
/// hと2hの相対差が`CONVERGENCE_TOLERANCE`を超えるか、hと2hの差が2hと4hの差の
/// `MAX_SHRINK_RATIO`倍より縮まなければ収束していないとする。ただし相対差が
/// `NEGLIGIBLE_CHANGE`以下なら縮まなくてもよい。特異点の応力は細分するほど増え、差は縮まない。
///
/// 外挿は差が等比で縮むとみなした残りの和`|d1|·r/(1-r)` (rは差の縮小率) とし、1次の収束に
/// 当たる`|d1|`を下限とする。細分で値が減る場合は外挿せず、判定を緩める向きには外挿しない。
fn converge(values: [f64; 3], reference: f64, limit: f64) -> Convergence {
    let [fine, middle, coarse] = values.map(|v| v - reference);
    let base = fine
        .abs()
        .max(middle.abs())
        .max(coarse.abs())
        .max(CONVERGENCE_FLOOR * (limit - reference).abs());
    let (first, second) = (fine - middle, middle - coarse);
    let change = if base == 0.0 { 0.0 } else { first.abs() / base };
    let negligible = change <= NEGLIGIBLE_CHANGE;
    let shrinking = first.abs() <= MAX_SHRINK_RATIO * second.abs();
    let unconverged = if change > CONVERGENCE_TOLERANCE {
        Some(format!(
            "changes by more than {:.0}% between grids h and 2h",
            100.0 * CONVERGENCE_TOLERANCE
        ))
    } else if !negligible && !shrinking {
        Some(format!(
            "the change between grids h and 2h is not below {MAX_SHRINK_RATIO} times the change between 2h and 4h"
        ))
    } else {
        None
    };
    let ratio = if shrinking {
        first.abs() / second.abs()
    } else {
        0.0
    };
    let tail = first.abs() * (ratio / (1.0 - ratio)).max(1.0);
    let judged = reference + fine + if first > 0.0 { tail } else { 0.0 };
    Convergence {
        change,
        judged,
        unconverged,
    }
}

fn analysis_check(rule: Rule, target: String, status: Status, message: String) -> Check {
    Check {
        plan: None,
        adopted: true,
        locations: Vec::new(),
        rule,
        status,
        target,
        message,
    }
}

/// 格子間隔h、2h、4hの値と上限からcheckを作る。判定値が上限を超えた要素を検出箇所とし、
/// 要素の値も判定値と同じ比で外挿する。`labels`は3つの格子の間隔の表記、`layout`は最も
/// 細かい格子である。
#[allow(clippy::too_many_arguments)]
fn limit_check(
    layout: &Layout,
    labels: &[String; 3],
    rule: Rule,
    target: String,
    quantity: &str,
    unit: &str,
    values: [f64; 3],
    reference: f64,
    limit: f64,
    cells: &[(usize, f64)],
    context: &str,
) -> Check {
    let convergence = converge(values, reference, limit);
    let measured = if reference == 0.0 {
        String::new()
    } else {
        format!(" of the rise above {reference} {unit}")
    };
    let [fine, middle, coarse] = values;
    let summary = format!(
        "{quantity} {fine:.4} {unit} (grid {}), {middle:.4} {unit} (grid {}), {coarse:.4} {unit} (grid {}); change{measured} {:.1}%; extrapolated {:.4} {unit}; limit {limit:.4} {unit}; {context}",
        labels[0],
        labels[1],
        labels[2],
        100.0 * convergence.change,
        convergence.judged,
    );
    if let Some(reason) = convergence.unconverged {
        return analysis_check(
            rule,
            target,
            Status::NotEvaluated,
            format!("not evaluated: {quantity} {reason}; {summary}"),
        );
    }
    let passed = convergence.judged <= limit;
    let mut check = analysis_check(
        rule,
        target,
        if passed { Status::Pass } else { Status::Fail },
        summary,
    );
    if !passed {
        let rise = fine - reference;
        let ratio = if rise > 0.0 {
            (convergence.judged - reference) / rise
        } else {
            1.0
        };
        let mut mask = vec![false; layout.pitch.len()];
        for (element, value) in cells {
            if reference + (value - reference) * ratio > limit {
                mask[*element] = true;
            }
        }
        let (locations, total) = layout.locations(&mask);
        check.message.push_str(&format!("; {total} location(s)"));
        check.locations = locations;
    }
    check
}

/// 格子間隔h、2h、4hで解く。`solve`は格子の段 (0、1、2) を受け取る。いずれかが解けなければ
/// その理由を返す。
fn solve_three<T>(mut solve: impl FnMut(u32) -> Result<T, Unsolved>) -> Result<[T; 3], Unsolved> {
    Ok([solve(0)?, solve(1)?, solve(2)?])
}

/// 解析の格子間隔。ケースが与えなければpolicyの値。
fn case_pitch(model: &Model, voxel_mm: Option<f64>) -> f64 {
    voxel_mm.unwrap_or(model.policy.voxel_mm)
}

/// 下限と比較する量 (固有振動数や静的転倒角) の3格子収束判定。細分で値が下がる向きにだけ安全側へ外挿する。
fn converge_lower(values: [f64; 3], minimum: f64) -> Convergence {
    let dual = converge(values.map(|v| -v), 0.0, -minimum);
    Convergence {
        change: dual.change,
        judged: -dual.judged,
        unconverged: dual.unconverged,
    }
}

/// 分布として表示する量。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Quantity {
    /// von Mises相当応力。
    Stress,
    /// 積層方向の垂直応力の引張。
    Interlayer,
    /// 変位の大きさ。
    Deflection,
    Temperature,
    /// 第1次固有振動モードの正規化変位振幅 (0〜1)。
    ModeShape,
}

/// 部品の表面の要素に置いた解析の量。最も細かい格子の解の値 (外挿前) であり、判定には使わない。
/// viewerが部品の表面を色分けするために使う。要素は軸平行の直方体で、壁の要素を含む。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Field {
    pub case: String,
    pub quantity: Quantity,
    pub part: String,
    pub unit: String,
    /// 判定の上限。変位の上限を与えないケースではNone。
    pub limit: Option<f64>,
    /// 値の基準。温度では周囲温度と固定温度の最小、他は0。
    pub reference: f64,
    /// 要素の面内の一辺の最小。単位はmm。
    pub pitch: f64,
    /// 要素の面内の一辺の最大。一様な格子ではNone。単位はmm。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_pitch: Option<f64>,
    /// 表面の要素の最小と最大の隅 (x、y、z、x、y、z)、および値。単位はmm。
    pub cells: Vec<[f64; 6]>,
    pub values: Vec<f32>,
    /// 拘束と荷重の近傍で応力を判定しない要素。`cells`と同じ順。応力以外では空。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub excluded: Vec<bool>,
    /// 判定しない近傍の、拘束と荷重の領域からの距離の最大。応力以外ではNone。単位はmm。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exclusion_mm: Option<f64>,
    /// 判定しない近傍の距離の最小。距離が一様な場合はNone。単位はmm。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_exclusion_mm: Option<f64>,
}

/// 分布の表面の要素を、空間を立方体に分けて引く索引。
struct Sampler<'a> {
    field: &'a Field,
    bucket: f64,
    index: HashMap<[i64; 3], Vec<usize>>,
}

impl<'a> Sampler<'a> {
    fn new(field: &'a Field) -> Self {
        let bucket = field
            .cells
            .iter()
            .map(|c| (0..3).map(|k| c[k + 3] - c[k]).fold(0.0, f64::max))
            .fold(0.0, f64::max)
            .max(1e-9);
        let mut index: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
        for (k, cell) in field.cells.iter().enumerate() {
            let low: [i64; 3] = std::array::from_fn(|a| (cell[a] / bucket).floor() as i64);
            let high: [i64; 3] = std::array::from_fn(|a| (cell[a + 3] / bucket).floor() as i64);
            for z in low[2]..=high[2] {
                for y in low[1]..=high[1] {
                    for x in low[0]..=high[0] {
                        index.entry([x, y, z]).or_default().push(k);
                    }
                }
            }
        }
        Self {
            field,
            bucket,
            index,
        }
    }

    /// 点に最も近い表面の要素の番号 (`cells`の位置)。点と要素の距離が、その要素の最も長い辺の
    /// 1.5倍以内に無ければ候補としない。
    ///
    /// 最も長い辺を使うのは、壁の要素の面内の境界が四分木の葉の単位で決まるためである。厚さの
    /// 面は部品の面に合うが、面内の境界と部品の稜線の間には葉の一辺程度の差が残る。最も短い辺
    /// (厚さ) を基準にすると、格子より十分薄い壁で稜線上の頂点が値を失う。八分木のcellは立方体で
    /// あり、壁の面で分けたcellの最も長い辺は分ける前の一辺に等しい。
    fn nearest(&self, point: [f32; 3]) -> Option<usize> {
        let p: [f64; 3] = point.map(f64::from);
        let reach = 1.5 * self.bucket;
        let low: [i64; 3] = std::array::from_fn(|a| ((p[a] - reach) / self.bucket).floor() as i64);
        let high: [i64; 3] = std::array::from_fn(|a| ((p[a] + reach) / self.bucket).floor() as i64);
        let mut best: Option<(f64, f64, usize)> = None;
        for z in low[2]..=high[2] {
            for y in low[1]..=high[1] {
                for x in low[0]..=high[0] {
                    let Some(list) = self.index.get(&[x, y, z]) else {
                        continue;
                    };
                    for &k in list {
                        let cell = &self.field.cells[k];
                        let gap: f64 = (0..3)
                            .map(|a| (cell[a] - p[a]).max(p[a] - cell[a + 3]).max(0.0).powi(2))
                            .sum::<f64>()
                            .sqrt();
                        let longest = (0..3).map(|a| cell[a + 3] - cell[a]).fold(0.0, f64::max);
                        if gap > 1.5 * longest {
                            continue;
                        }
                        // 距離が等しければ中心の近い要素を選ぶ。
                        let centre: f64 = (0..3)
                            .map(|a| ((cell[a] + cell[a + 3]) / 2.0 - p[a]).powi(2))
                            .sum();
                        let better = best.is_none_or(|(g, c, _)| {
                            gap < g - 1e-12 || ((gap - g).abs() <= 1e-12 && centre < c)
                        });
                        if better {
                            best = Some((gap, centre, k));
                        }
                    }
                }
            }
        }
        best.map(|(_, _, k)| k)
    }

    fn value(&self, point: [f32; 3]) -> f32 {
        self.nearest(point)
            .map_or(f32::NAN, |k| self.field.values[k])
    }
}

/// 点ごとの、最も近い表面の要素の値と、その要素が判定しない近傍にあるか。要素の最も長い辺の
/// 1.5倍以内に表面の要素が無い点の値はNaNとする。点はviewerの部品meshの頂点で、組立座標である。
pub fn sample(field: &Field, points: &[[f32; 3]]) -> (Vec<f32>, Vec<bool>) {
    let sampler = Sampler::new(field);
    points
        .iter()
        .map(|point| match sampler.nearest(*point) {
            Some(k) => (
                field.values[k],
                field.excluded.get(k).copied().unwrap_or(false),
            ),
            None => (f32::NAN, false),
        })
        .unzip()
}

/// 分布を色で描くための三角形。辺が`max_edge`を超え、かついずれかの分布の値を3頂点からの線形
/// 補間で表すと、内側の点で分布の値の範囲の`tolerance`倍を超えて外れる三角形を、最長の辺の中点で
/// 2つに分けることを繰り返す。値が一様な所の三角形は大きいまま残す。内側の点は間隔`max_edge`で
/// 取る。三角形は頂点を共有せず、3頂点ずつ並べて返す。
pub fn refine(
    triangles: &[[[f32; 3]; 3]],
    fields: &[Field],
    max_edge: f64,
    tolerance: f64,
) -> Vec<[[f32; 3]; 3]> {
    let ranges: Vec<f64> = fields
        .iter()
        .map(|field| {
            let (low, high) = field
                .values
                .iter()
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                    (lo.min(f64::from(*v)), hi.max(f64::from(*v)))
                });
            (high - low).max(1e-12)
        })
        .collect();
    let samplers: Vec<Sampler> = fields.iter().map(Sampler::new).collect();
    let values_at = |points: &[[f32; 3]]| -> Vec<Vec<f32>> {
        samplers
            .iter()
            .map(|sampler| points.iter().map(|p| sampler.value(*p)).collect())
            .collect()
    };
    let length = |a: [f32; 3], b: [f32; 3]| -> f64 {
        (0..3)
            .map(|k| f64::from(a[k] - b[k]).powi(2))
            .sum::<f64>()
            .sqrt()
    };
    // 3頂点の重心座標で表した内側の点。間隔max_edgeの格子点 (辺の上を除く)。
    let probes = |triangle: &[[f32; 3]; 3], longest: f64| -> Vec<([f32; 3], [f64; 3])> {
        let n = (longest / max_edge).ceil().max(2.0) as usize;
        let mut out = Vec::new();
        for i in 1..n {
            for j in 1..n - i {
                let (u, v) = (i as f64 / n as f64, j as f64 / n as f64);
                let w = [1.0 - u - v, u, v];
                let point = std::array::from_fn(|k| {
                    (0..3)
                        .map(|c| w[c] * f64::from(triangle[c][k]))
                        .sum::<f64>() as f32
                });
                out.push((point, w));
            }
        }
        // 最長の辺の中点も確かめる。
        for e in 0..3 {
            let mut w = [0.0; 3];
            w[e] = 0.5;
            w[(e + 1) % 3] = 0.5;
            let point = std::array::from_fn(|k| (triangle[e][k] + triangle[(e + 1) % 3][k]) / 2.0);
            out.push((point, w));
        }
        out
    };
    let mut out = Vec::new();
    let mut stack: Vec<[[f32; 3]; 3]> = triangles.to_vec();
    while let Some(triangle) = stack.pop() {
        let lengths = [0, 1, 2].map(|e| length(triangle[e], triangle[(e + 1) % 3]));
        let e = (0..3)
            .max_by(|a, b| lengths[*a].total_cmp(&lengths[*b]))
            .expect("three edges");
        if lengths[e] <= max_edge || fields.is_empty() {
            out.push(triangle);
            continue;
        }
        let corners = values_at(&triangle);
        let inside = probes(&triangle, lengths[e]);
        let points: Vec<[f32; 3]> = inside.iter().map(|(p, _)| *p).collect();
        let sampled = values_at(&points);
        let linear = fields.iter().enumerate().all(|(f, _)| {
            inside.iter().enumerate().all(|(k, (_, w))| {
                let actual = f64::from(sampled[f][k]);
                let corner: Vec<f64> = corners[f].iter().map(|v| f64::from(*v)).collect();
                if actual.is_nan() || corner.iter().any(|v| v.is_nan()) {
                    // 値の無い点は、その周りを細かく描く必要がない。値が混ざる場合は分ける。
                    return actual.is_nan() && corner.iter().all(|v| v.is_nan());
                }
                let interpolated: f64 = (0..3).map(|c| w[c] * corner[c]).sum();
                (actual - interpolated).abs() <= tolerance * ranges[f]
            })
        });
        if linear {
            out.push(triangle);
            continue;
        }
        let (a, b, c) = (triangle[e], triangle[(e + 1) % 3], triangle[(e + 2) % 3]);
        let middle = std::array::from_fn(|k| (a[k] + b[k]) / 2.0);
        stack.push([a, middle, c]);
        stack.push([middle, b, c]);
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn field(
    case: &str,
    quantity: Quantity,
    part: &Part,
    unit: &str,
    limit: Option<f64>,
    reference: f64,
    layout: &Layout,
    cells: impl Iterator<Item = (usize, f64, bool)>,
) -> Field {
    let (low, high) = layout.pitches();
    let mut field = Field {
        case: case.into(),
        quantity,
        part: part.id.clone(),
        unit: unit.into(),
        limit,
        reference,
        pitch: low,
        max_pitch: (high > low).then_some(high),
        cells: Vec::new(),
        values: Vec::new(),
        excluded: Vec::new(),
        exclusion_mm: None,
        min_exclusion_mm: None,
    };
    let mut any_excluded = false;
    for (element, value, excluded) in cells {
        let block = &layout.boxes.blocks[element];
        field.cells.push([
            block.low[0],
            block.low[1],
            block.low[2],
            block.high[0],
            block.high[1],
            block.high[2],
        ]);
        field.values.push(value as f32);
        field.excluded.push(excluded);
        any_excluded |= excluded;
    }
    if !any_excluded {
        field.excluded.clear();
    }
    field
}

/// 応力の分布に、判定しない近傍の距離を記す。
fn with_exclusion(mut field: Field, (low, high): (f64, f64)) -> Field {
    field.exclusion_mm = Some(high);
    field.min_exclusion_mm = (high > low).then_some(low);
    field
}

/// 宣言した解析ケースを解き、`strength`と`thermal`のcheckを返す。
pub fn evaluate(model: &Model) -> Result<Vec<Check>, String> {
    evaluate_with_fields(model).map(|(checks, _)| checks)
}

/// `evaluate`のcheckに加え、3つの格子で解けたケースの分布を返す。
pub fn evaluate_with_fields(model: &Model) -> Result<(Vec<Check>, Vec<Field>), String> {
    model.validate()?;
    let mut checks = Vec::new();
    let mut fields = Vec::new();
    for case in &model.analyses.structural {
        let part = case_part(model, &case.part, "")?;
        let material = case_material(model, part, "")?;
        let pitch = case_pitch(model, case.voxel_mm);
        // 領域は最も粗い格子の段を含む幅だけ広げ、3つの格子で同じ領域を使う。
        let reach = 2.0 * pitch;
        let layered = part
            .adopted_plan()
            .is_some_and(|plan| plan.process.layering().is_some());
        let stress_target = format!("{}/stress", case.id);
        let interlayer_target = format!("{}/interlayer", case.id);
        let deflection_target = format!("{}/deflection", case.id);
        let boundary_target = format!("{}/boundary_stress", case.id);
        // 厚さを測れない場合は細かくせず、一様な格子で解く。収束の判定は変わらない。
        let (refinement, skipped) = match Refinement::new(part, pitch) {
            Ok(refinement) => (refinement, String::new()),
            Err(reason) => (None, format!("; not refined locally: {reason}")),
        };
        // 拘束と荷重の近傍は、各所の最も粗い格子の2 cell分 (最も細かい格子の8 cell分) とする。
        let solved = solve_three(|level| {
            let scale = f64::from(1u32 << level);
            solve_elastic(
                model,
                part,
                case,
                material,
                scale * pitch,
                refinement.as_ref(),
                reach,
                8.0 / scale,
            )
        });
        let [fine, middle, coarse] = match solved {
            Ok(solutions) => solutions,
            Err(reason) => {
                // ケースが判定するはずの項目をすべて未評価として残す。
                let targets = [
                    Some(stress_target),
                    layered.then_some(interlayer_target),
                    case.max_deflection_mm.map(|_| deflection_target),
                    Some(boundary_target),
                ];
                for target in targets.into_iter().flatten() {
                    checks.push(analysis_check(
                        Rule::Strength,
                        target,
                        Status::NotEvaluated,
                        format!("not evaluated: {reason}"),
                    ));
                }
                continue;
            }
        };
        let layout = &fine.layout;
        let pitches = layout.pitches();
        let exclusion = (8.0 * pitches.0, 8.0 * pitches.1);
        let within = if exclusion.0 == exclusion.1 {
            range_label(exclusion, 1.0)
        } else {
            format!(
                "{} (8 cells of the local finest grid)",
                range_label(exclusion, 1.0)
            )
        };
        let labels = [
            fine.layout.label(),
            middle.layout.label(),
            coarse.layout.label(),
        ];
        // 壁の要素の数。厚さ方向に1要素の六面体で表した薄い壁である。
        let walls = if fine.layout.walls > 0 {
            format!(
                "; thin walls as one-element-thick plates in {} of {} elements",
                fine.layout.walls,
                fine.layout.pitch.len()
            )
        } else {
            String::new()
        };
        let allowable = material.allowable_stress_mpa.expect("validated") / case.safety_factor;
        let surface = || fine.surface.iter();
        fields.push(with_exclusion(
            field(
                &case.id,
                Quantity::Stress,
                part,
                "MPa",
                Some(allowable),
                0.0,
                layout,
                surface().map(|s| (s.element, s.stress, s.excluded)),
            ),
            exclusion,
        ));
        if layered {
            let interlayer = material.interlayer_allowable_stress_mpa.expect("validated");
            fields.push(with_exclusion(
                field(
                    &case.id,
                    Quantity::Interlayer,
                    part,
                    "MPa",
                    Some(interlayer / case.safety_factor),
                    0.0,
                    layout,
                    surface().map(|s| (s.element, s.interlayer.max(0.0), s.excluded)),
                ),
                exclusion,
            ));
        }
        fields.push(field(
            &case.id,
            Quantity::Deflection,
            part,
            "mm",
            case.max_deflection_mm,
            0.0,
            layout,
            surface().map(|s| (s.element, s.deflection, false)),
        ));
        let context = format!(
            "part {}; safety factor {}; {} CG iterations; stresses at element corners, excluding cells within {within} of supports and loads{walls}{skipped}",
            part.id, case.safety_factor, fine.iterations
        );
        let solutions = [&fine, &middle, &coarse];
        // 近傍の外にcellが無ければ、応力を判定できない。
        let excluded_everywhere = solutions.iter().any(|s| s.stress.is_empty());
        let everything_near = |target: String| {
            analysis_check(
                Rule::Strength,
                target,
                Status::NotEvaluated,
                format!(
                    "not evaluated: every cell lies within {within} of supports and loads on some grid"
                ),
            )
        };
        checks.push(if excluded_everywhere {
            everything_near(stress_target)
        } else {
            limit_check(
                layout,
                &labels,
                Rule::Strength,
                stress_target,
                "von Mises stress",
                "MPa",
                solutions.map(|s| s.stress_mpa),
                0.0,
                allowable,
                &fine.stress,
                &context,
            )
        });
        if layered {
            let interlayer = material.interlayer_allowable_stress_mpa.expect("validated");
            checks.push(if excluded_everywhere {
                everything_near(interlayer_target)
            } else {
                limit_check(
                    layout,
                    &labels,
                    Rule::Strength,
                    interlayer_target,
                    "tension across layers",
                    "MPa",
                    solutions.map(|s| s.interlayer_mpa),
                    0.0,
                    interlayer / case.safety_factor,
                    &fine.interlayer,
                    &context,
                )
            });
        }
        if let Some(limit) = case.max_deflection_mm {
            checks.push(limit_check(
                layout,
                &labels,
                Rule::Strength,
                deflection_target,
                "deflection",
                "mm",
                solutions.map(|s| s.deflection_mm),
                0.0,
                limit,
                &fine.displaced,
                &context,
            ));
        }
        // 拘束と荷重の近傍は、理想化した境界条件による応力の特異点を含み、判定できない。
        let near = fine
            .boundary_mpa
            .map(|v| {
                format!(
                    "; maximum von Mises stress there {v:.4} MPa at grid {}",
                    labels[0]
                )
            })
            .unwrap_or_default();
        checks.push(analysis_check(
            Rule::Strength,
            boundary_target,
            Status::NotEvaluated,
            format!(
                "not evaluated: stresses within {within} of supports and loads depend on how the boundary conditions idealize contact{near}"
            ),
        ));
    }
    for case in &model.analyses.thermal {
        let part = case_part(model, &case.part, "")?;
        let material = case_material(model, part, "")?;
        let pitch = case_pitch(model, case.voxel_mm);
        let reach = 2.0 * pitch;
        let target = format!("{}/temperature", case.id);
        let reference = case
            .convection
            .iter()
            .map(|c| c.ambient_c)
            .chain(case.fixed_temperatures.iter().map(|t| t.celsius))
            .fold(f64::MAX, f64::min);
        let (wall_refinement, sub_coarse_non_wall, mut skipped) =
            match Refinement::thermal_walls(part, pitch) {
                Ok((refinement, sub)) => (refinement, sub, String::new()),
                Err(reason) => (None, false, format!("; not refined locally: {reason}")),
            };
        let mut solved = solve_three(|level| {
            let h = f64::from(1u32 << level) * pitch;
            solve_thermal(
                model,
                part,
                case,
                material,
                h,
                wall_refinement.as_ref(),
                reach,
            )
        });
        let needs_octree = match &solved {
            Err(_) => true,
            Ok([fine, middle, coarse]) => {
                let values = [fine.max_c, middle.max_c, coarse.max_c];
                let conv = converge(values, reference, case.max_temperature_c);
                let base = values.into_iter().map(|v| (v - reference).abs()).fold(
                    CONVERGENCE_FLOOR * (case.max_temperature_c - reference).abs(),
                    f64::max,
                );
                let coarse_jump = if base == 0.0 {
                    0.0
                } else {
                    (middle.max_c - coarse.max_c).abs() / base
                };
                conv.unconverged.is_some()
                    || (sub_coarse_non_wall && coarse_jump > 2.0 * CONVERGENCE_TOLERANCE)
            }
        };
        // 壁でない細い部材が4hの格子で消えるか断面を保てない場合は、八分木の細分も使って解き直す。
        if needs_octree {
            match Refinement::thermal_full(part, pitch) {
                Ok(Some(full)) => {
                    skipped.clear();
                    solved = solve_three(|level| {
                        let h = f64::from(1u32 << level) * pitch;
                        solve_thermal(model, part, case, material, h, Some(&full), reach)
                    });
                }
                Ok(None) => {}
                Err(reason) => {
                    skipped = format!("; not refined locally: {reason}");
                }
            }
        }
        let [fine, middle, coarse] = match solved {
            Ok(solutions) => solutions,
            Err(reason) => {
                checks.push(analysis_check(
                    Rule::Thermal,
                    target,
                    Status::NotEvaluated,
                    format!("not evaluated: {reason}"),
                ));
                continue;
            }
        };
        let labels = [
            fine.layout.label(),
            middle.layout.label(),
            coarse.layout.label(),
        ];
        let walls = if fine.layout.walls > 0 {
            format!(
                "; thin walls as one-element-thick plates in {} of {} elements",
                fine.layout.walls,
                fine.layout.pitch.len()
            )
        } else {
            String::new()
        };
        fields.push(field(
            &case.id,
            Quantity::Temperature,
            part,
            "°C",
            Some(case.max_temperature_c),
            reference,
            &fine.layout,
            fine.surface
                .iter()
                .map(|(element, value)| (*element, *value, false)),
        ));
        checks.push(limit_check(
            &fine.layout,
            &labels,
            Rule::Thermal,
            target,
            "maximum temperature",
            "°C",
            [fine.max_c, middle.max_c, coarse.max_c],
            reference,
            case.max_temperature_c,
            &fine.cells,
            &format!(
                "part {}; {} CG iterations; air inside is the given ambient{walls}{skipped}",
                part.id, fine.iterations
            ),
        ));
    }
    for case in &model.analyses.modal {
        let part = case_part(model, &case.part, "")?;
        let material = case_material(model, part, "")?;
        let pitch = case_pitch(model, case.voxel_mm);
        let reach = 2.0 * pitch;
        let target = format!("{}/frequency", case.id);
        let (refinement, skipped) = match Refinement::modal(part, pitch) {
            Ok(refinement) => (refinement, String::new()),
            Err(reason) => (None, format!("; not refined locally: {reason}")),
        };
        let solved = solve_three(|level| {
            let h = f64::from(1u32 << level) * pitch;
            solve_modal(model, part, case, material, h, refinement.as_ref(), reach)
        });
        let [fine, middle, coarse] = match solved {
            Ok(solutions) => solutions,
            Err(reason) => {
                checks.push(analysis_check(
                    Rule::Modal,
                    target,
                    Status::NotEvaluated,
                    format!("not evaluated: {reason}"),
                ));
                continue;
            }
        };
        let labels = [
            fine.layout.label(),
            middle.layout.label(),
            coarse.layout.label(),
        ];
        let walls = if fine.layout.walls > 0 {
            format!(
                "; thin walls as one-element-thick plates in {} of {} elements",
                fine.layout.walls,
                fine.layout.pitch.len()
            )
        } else {
            String::new()
        };
        fields.push(field(
            &case.id,
            Quantity::ModeShape,
            part,
            "rel",
            None,
            0.0,
            &fine.layout,
            fine.surface
                .iter()
                .map(|(element, value)| (*element, *value, false)),
        ));
        let values = [fine.frequency_hz, middle.frequency_hz, coarse.frequency_hz];
        let conv = converge_lower(values, case.min_frequency_hz);
        let conv_upper = converge(values, 0.0, case.min_frequency_hz);
        let f_low = conv.judged.min(fine.frequency_hz);
        let f_high = conv_upper.judged.max(fine.frequency_hz);
        let mut resonance_conflicts = Vec::new();
        if let Some(margin) = case.min_resonance_margin {
            for &f_exc in &case.excitation_hz {
                let band_low = f_exc * (1.0 - margin);
                let band_high = f_exc * (1.0 + margin);
                if f_high > band_low && f_low < band_high {
                    let sep = ((fine.frequency_hz - f_exc).abs() / f_exc) * 100.0;
                    resonance_conflicts.push(format!(
                        "resonates near excitation {f_exc:.2} Hz (separation {sep:.1}% < {:.1}% required band [{band_low:.2}, {band_high:.2}] Hz)",
                        margin * 100.0
                    ));
                }
            }
        }
        let excitation_note = if case.excitation_hz.is_empty() {
            String::new()
        } else if resonance_conflicts.is_empty() {
            format!(
                "; avoids {} excitation frequency band(s) by ≥{:.0}%",
                case.excitation_hz.len(),
                case.min_resonance_margin.unwrap_or(0.0) * 100.0
            )
        } else {
            format!("; {}", resonance_conflicts.join("; "))
        };
        let summary = format!(
            "fundamental frequency {:.2} Hz (grid {}), {:.2} Hz (grid {}), {:.2} Hz (grid {}); change {:.1}%; extrapolated {:.2} Hz; minimum {:.2} Hz{excitation_note}; part {}; {} CG iterations{walls}{skipped}",
            values[0],
            labels[0],
            values[1],
            labels[1],
            values[2],
            labels[2],
            100.0 * conv.change,
            conv.judged,
            case.min_frequency_hz,
            part.id,
            fine.iterations,
        );
        if let Some(reason) = conv.unconverged {
            checks.push(analysis_check(
                Rule::Modal,
                target,
                Status::NotEvaluated,
                format!("not evaluated: fundamental frequency {reason}; {summary}"),
            ));
            continue;
        }
        let passed = conv.judged >= case.min_frequency_hz && resonance_conflicts.is_empty();
        let mut check = analysis_check(
            Rule::Modal,
            target,
            if passed { Status::Pass } else { Status::Fail },
            summary,
        );
        if !passed {
            let mut mask = vec![false; fine.layout.pitch.len()];
            for (element, amp) in &fine.cells {
                if *amp >= 0.5 {
                    mask[*element] = true;
                }
            }
            let (locations, total) = fine.layout.locations(&mask);
            check.message.push_str(&format!("; {total} location(s)"));
            check.locations = locations;
        }
        checks.push(check);
    }
    for case in &model.analyses.stability {
        let pitch = case_pitch(model, case.voxel_mm);
        let target = format!("{}/tipping", case.id);
        let mut refinements = Vec::with_capacity(case.parts.len());
        let mut skipped = String::new();
        for part_id in &case.parts {
            let part = case_part(model, part_id, "")?;
            match Refinement::thermal_walls(part, pitch) {
                Ok((r, _)) => refinements.push(r),
                Err(reason) => {
                    if skipped.is_empty() {
                        skipped = format!("; not refined locally: {reason}");
                    }
                    refinements.push(None);
                }
            }
        }
        let solved = solve_three(|level| {
            let h = f64::from(1u32 << level) * pitch;
            solve_stability(model, case, h, &refinements)
        });
        let [fine, middle, coarse] = match solved {
            Ok(solutions) => solutions,
            Err(reason) => {
                checks.push(analysis_check(
                    Rule::Stability,
                    target,
                    Status::NotEvaluated,
                    format!("not evaluated: {reason}"),
                ));
                continue;
            }
        };
        let values = [
            fine.tip_angle_deg,
            middle.tip_angle_deg,
            coarse.tip_angle_deg,
        ];
        let conv = converge_lower(values, case.min_tip_angle_deg);
        let com = fine.center_of_mass;
        let summary = format!(
            "tip angle {:.2} deg (grid {}), {:.2} deg (grid {}), {:.2} deg (grid {}); change {:.1}%; extrapolated {:.2} deg; minimum {:.2} deg; mass {:.2} g ({:.2} g parts + {:.2} g payloads); center of mass [{:.2}, {:.2}, {:.2}] mm; base margin {:.2} mm; down {}{skipped}",
            values[0],
            fine.label,
            values[1],
            middle.label,
            values[2],
            coarse.label,
            100.0 * conv.change,
            conv.judged,
            case.min_tip_angle_deg,
            fine.total_mass_g,
            fine.parts_mass_g,
            fine.payload_mass_g,
            com[0],
            com[1],
            com[2],
            fine.margin_mm,
            case.down,
        );
        if let Some(reason) = conv.unconverged {
            checks.push(analysis_check(
                Rule::Stability,
                target,
                Status::NotEvaluated,
                format!("not evaluated: tip angle {reason}; {summary}"),
            ));
            continue;
        }
        let passed = fine.margin_mm > 0.0 && conv.judged >= case.min_tip_angle_deg;
        let mut check = analysis_check(
            Rule::Stability,
            target,
            if passed { Status::Pass } else { Status::Fail },
            summary,
        );
        if !passed {
            let r = pitch.max(1.0);
            let down_axis = case.down.axis().index();
            let [u_axis, v_axis] = case.down.axis().plane();
            let (p0, p1) = fine.critical_edge;
            let mut edge_min = [0.0; 3];
            let mut edge_max = [0.0; 3];
            edge_min[down_axis] = fine.ground_coord - 0.5 * r;
            edge_max[down_axis] = fine.ground_coord + 0.5 * r;
            edge_min[u_axis] = p0[0].min(p1[0]) - 0.5 * r;
            edge_max[u_axis] = p0[0].max(p1[0]) + 0.5 * r;
            edge_min[v_axis] = p0[1].min(p1[1]) - 0.5 * r;
            edge_max[v_axis] = p0[1].max(p1[1]) + 0.5 * r;
            check.locations = vec![
                Location {
                    min: com.map(|v| v - r),
                    max: com.map(|v| v + r),
                },
                Location {
                    min: edge_min,
                    max: edge_max,
                },
            ];
            check.message.push_str("; 2 location(s)");
        }
        checks.push(check);
    }
    Ok((checks, fields))
}

/// 寸法公差の熱膨張連成のために、指定した定常熱伝導ケースを3格子で解き、収束外挿した最高温度 (°C) を返す。
/// 収束しない場合や解けない場合はErrを返し、呼び出し側で未評価 (`NotEvaluated`) とする。
pub(crate) fn solve_thermal_judged_max_c(model: &Model, case_id: &str) -> Result<f64, String> {
    let case = model
        .analyses
        .thermal
        .iter()
        .find(|c| c.id == case_id)
        .ok_or_else(|| format!("unknown thermal_case {case_id}"))?;
    let part = case_part(model, &case.part, "")?;
    let material = case_material(model, part, "")?;
    let pitch = case_pitch(model, case.voxel_mm);
    let reach = 2.0 * pitch;
    let reference = case
        .convection
        .iter()
        .map(|c| c.ambient_c)
        .chain(case.fixed_temperatures.iter().map(|t| t.celsius))
        .fold(f64::MAX, f64::min);
    let (wall_refinement, sub_coarse_non_wall) = match Refinement::thermal_walls(part, pitch) {
        Ok((refinement, sub)) => (refinement, sub),
        Err(_) => (None, false),
    };
    let mut solved = solve_three(|level| {
        let h = f64::from(1u32 << level) * pitch;
        solve_thermal(
            model,
            part,
            case,
            material,
            h,
            wall_refinement.as_ref(),
            reach,
        )
    });
    let needs_octree = match &solved {
        Err(_) => true,
        Ok([fine, middle, coarse]) => {
            let values = [fine.max_c, middle.max_c, coarse.max_c];
            let conv = converge(values, reference, case.max_temperature_c);
            let base = values.into_iter().map(|v| (v - reference).abs()).fold(
                CONVERGENCE_FLOOR * (case.max_temperature_c - reference).abs(),
                f64::max,
            );
            let coarse_jump = if base == 0.0 {
                0.0
            } else {
                (middle.max_c - coarse.max_c).abs() / base
            };
            conv.unconverged.is_some()
                || (sub_coarse_non_wall && coarse_jump > 2.0 * CONVERGENCE_TOLERANCE)
        }
    };
    if needs_octree && let Ok(Some(full)) = Refinement::thermal_full(part, pitch) {
        solved = solve_three(|level| {
            let h = f64::from(1u32 << level) * pitch;
            solve_thermal(model, part, case, material, h, Some(&full), reach)
        });
    }
    let [fine, middle, coarse] = solved?;
    let conv = converge(
        [fine.max_c, middle.max_c, coarse.max_c],
        reference,
        case.max_temperature_c,
    );
    if let Some(reason) = conv.unconverged {
        return Err(format!(
            "thermal_case {case_id} maximum temperature {reason}"
        ));
    }
    Ok(conv.judged)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Assembly, Direction, Elastic, Feature, ManufacturingPlan, Operation, Orientation, Policy,
        Process, Role, Shape, Units,
    };

    const E_MPA: f64 = 1000.0;

    fn material() -> Material {
        Material {
            id: "resin".into(),
            name: "test resin".into(),
            source: "test".into(),
            elastic: Some(Elastic {
                youngs_modulus_mpa: E_MPA,
                poisson_ratio: 0.0,
            }),
            allowable_stress_mpa: Some(100.0),
            interlayer_allowable_stress_mpa: Some(50.0),
            thermal_conductivity_w_per_mk: Some(1.0),
            ..Material::default()
        }
    }

    fn molding() -> ManufacturingPlan {
        ManufacturingPlan {
            id: "molded".into(),
            material: None,
            process: Process::Molding {
                min_wall_mm: 0.5,
                max_wall_mm: 100.0,
            },
            orientation: Orientation::facing(Direction::PlusZ),
            source: "test".into(),
        }
    }

    fn fdm(up: Direction) -> ManufacturingPlan {
        ManufacturingPlan {
            id: "printed".into(),
            material: None,
            process: Process::Fdm {
                min_wall_mm: 0.5,
                overhang_angle_deg: 45.0,
                bridge_max_mm: 5.0,
                max_support_ratio: None,
                min_support_access_mm: None,
                min_bed_area_mm2: None,
            },
            orientation: Orientation::facing(up),
            source: "test".into(),
        }
    }

    /// 原点から+x方向へ伸びる角棒。
    fn bar(length: f64, width: f64, height: f64, plan: ManufacturingPlan) -> Model {
        Model {
            schema_version: crate::SCHEMA_VERSION,
            units: Units::Mm,
            parts: vec![Part {
                id: "bar".into(),
                features: vec![Feature {
                    id: "body".into(),
                    role: Role::Generic,
                    operation: Operation::Add,
                    shape: Shape::Box {
                        min: [0.0; 3],
                        max: [length, width, height],
                    },
                    rotation: None,
                }],
                material: Some("resin".into()),
                adopted: plan.id.clone(),
                manufacturing: vec![plan],
            }],
            keepouts: vec![],
            sweeps: vec![],
            assembly: Assembly::default(),
            fasteners: vec![],
            materials: vec![material()],
            snap_fits: vec![],
            connectors: vec![],
            joints: vec![],
            strap_holes: vec![],
            tolerances: vec![],
            analyses: Analyses::default(),
            policy: Policy {
                min_feature_mm: 0.001,
                mesh_volume_tolerance: 0.01,
                voxel_mm: 0.5,
                min_neck_mm: 0.5,
                required: vec![],
            },
        }
    }

    /// x = `at`の端面を選ぶbox。
    fn end(at: f64) -> Region {
        Region::Box {
            min: [at - 0.1, -1.0, -1.0],
            max: [at + 0.1, 100.0, 100.0],
        }
    }

    fn cantilever(id: &str, length: f64, newtons: [f64; 3]) -> StructuralCase {
        StructuralCase {
            id: id.into(),
            part: "bar".into(),
            supports: vec![end(0.0)],
            forces: vec![Force {
                region: end(length),
                newtons,
            }],
            acceleration_m_per_s2: None,
            thermal_case: None,
            reference_temperature_c: None,
            safety_factor: 1.0,
            max_deflection_mm: Some(10.0),
            voxel_mm: None,
        }
    }

    fn find<'a>(checks: &'a [Check], target: &str) -> &'a Check {
        checks
            .iter()
            .find(|c| c.target == target)
            .unwrap_or_else(|| panic!("no check {target}: {checks:?}"))
    }

    /// messageから、量の名前に続く最初の数値 (格子間隔hの値) を読む。
    fn value(check: &Check, quantity: &str) -> f64 {
        check
            .message
            .split(&format!("{quantity} "))
            .skip(1)
            .find_map(|rest| rest.split(' ').next()?.parse().ok())
            .unwrap_or_else(|| panic!("no value of {quantity} in {}", check.message))
    }

    #[test]
    fn tension_bar_matches_hookes_law() {
        // 長さ20 mm、断面6×6 mmの棒を360 Nで引く。σ = F/A = 10 MPa、δ = FL/(EA) = 0.2 mm。
        let mut model = bar(20.0, 6.0, 6.0, molding());
        model
            .analyses
            .structural
            .push(cantilever("pull", 20.0, [360.0, 0.0, 0.0]));
        let checks = evaluate(&model).unwrap();
        let stress = find(&checks, "pull/stress");
        assert_eq!(stress.status, Status::Pass, "{}", stress.message);
        let sigma = value(stress, "von Mises stress");
        assert!((sigma - 10.0).abs() < 0.01, "{}", stress.message);
        let deflection = find(&checks, "pull/deflection");
        assert_eq!(deflection.status, Status::Pass, "{}", deflection.message);
        let delta = value(deflection, "deflection");
        assert!((delta - 0.2).abs() < 1e-3, "{}", deflection.message);
        // 積層しない製造法では層間を評価しない。
        assert!(checks.iter().all(|c| c.target != "pull/interlayer"));
    }

    #[test]
    fn cantilever_matches_beam_theory() {
        // 長さ30 mm、断面6×6 mmの片持ち梁の先端に1 Nを掛ける。曲げのたわみFL³/(3EI)に
        // せん断のたわみFL/(κGA) (κ = 5/6、ν = 0でG = E/2) を加えた値と比べる。
        let mut model = bar(30.0, 6.0, 6.0, molding());
        model
            .analyses
            .structural
            .push(cantilever("bend", 30.0, [0.0, 0.0, -1.0]));
        let checks = evaluate(&model).unwrap();
        let deflection = find(&checks, "bend/deflection");
        assert_eq!(deflection.status, Status::Pass, "{}", deflection.message);
        let inertia = 6f64.powi(4) / 12.0;
        let expected =
            30f64.powi(3) / (3.0 * E_MPA * inertia) + 30.0 / (5.0 / 6.0 * E_MPA / 2.0 * 36.0);
        let delta = value(deflection, "deflection");
        assert!(
            (delta - expected).abs() / expected < 0.03,
            "expected {expected}: {}",
            deflection.message
        );
        // 拘束から4 mm (格子0.5 mmの8 cell分) までのcellを除くため、最大の曲げ応力は
        // x = 4.5 mmの断面の上下の面の値F(L - x)c/Iとなる。
        let stress = find(&checks, "bend/stress");
        assert_eq!(stress.status, Status::Pass, "{}", stress.message);
        let sigma = (30.0 - 4.5) * 3.0 / inertia;
        let root = value(stress, "von Mises stress");
        assert!(
            (root - sigma).abs() / sigma < 0.1,
            "expected {sigma}: {}",
            stress.message
        );
    }

    #[test]
    fn stress_over_the_allowable_fails_with_locations() {
        let mut model = bar(20.0, 6.0, 6.0, molding());
        model.materials[0].allowable_stress_mpa = Some(5.0);
        model
            .analyses
            .structural
            .push(cantilever("pull", 20.0, [360.0, 0.0, 0.0]));
        let checks = evaluate(&model).unwrap();
        let stress = find(&checks, "pull/stress");
        assert_eq!(stress.status, Status::Fail, "{}", stress.message);
        assert!(!stress.locations.is_empty());
    }

    #[test]
    fn interlayer_tension_follows_the_build_direction() {
        // 引張の向きに積層すると、層間に軸方向の応力10 MPaが掛かる。
        let mut model = bar(20.0, 6.0, 6.0, fdm(Direction::PlusX));
        model
            .analyses
            .structural
            .push(cantilever("pull", 20.0, [360.0, 0.0, 0.0]));
        let checks = evaluate(&model).unwrap();
        let along = value(find(&checks, "pull/interlayer"), "tension across layers");
        assert!((along - 10.0).abs() < 0.01, "{along}");

        // 引張と直交する向きに積層すると、層間の引張は生じない。
        model.parts[0].manufacturing = vec![fdm(Direction::PlusZ)];
        let checks = evaluate(&model).unwrap();
        let check = find(&checks, "pull/interlayer");
        assert_eq!(check.status, Status::Pass, "{}", check.message);
        let across = value(check, "tension across layers");
        assert!(across < 1e-6, "{across}");
    }

    #[test]
    fn fields_hold_surface_values_and_sample_mesh_vertices() {
        // 引張棒の表面の応力は一様に10 MPa、両端から4 mmの表面は判定しない近傍である。
        let mut model = bar(20.0, 6.0, 6.0, molding());
        model
            .analyses
            .structural
            .push(cantilever("pull", 20.0, [360.0, 0.0, 0.0]));
        let (_, fields) = evaluate_with_fields(&model).unwrap();
        let quantities: Vec<Quantity> = fields.iter().map(|f| f.quantity).collect();
        assert_eq!(quantities, [Quantity::Stress, Quantity::Deflection]);
        let stress = &fields[0];
        assert_eq!(stress.limit, Some(100.0));
        assert_eq!(stress.exclusion_mm, Some(4.0));
        assert_eq!((stress.pitch, stress.max_pitch), (0.5, None));
        assert_eq!(stress.cells.len(), stress.values.len());
        assert_eq!(stress.excluded.len(), stress.cells.len());
        assert!(stress.values.iter().all(|v| (v - 10.0).abs() < 1e-3));

        // 中央、拘束した端面、部品から離れた点。
        let (values, excluded) = sample(
            stress,
            &[[10.0, 0.0, 3.0], [0.0, 3.0, 3.0], [50.0, 3.0, 3.0]],
        );
        assert!((values[0] - 10.0).abs() < 1e-3);
        assert_eq!(excluded[..2], [false, true]);
        assert!(values[2].is_nan());

        // 隅のcellから1軸に1.9 pitch離れた点は値を持ち、3軸に1.9 pitch (約3.3 pitch) 離れた点は持たない。
        let corner = stress
            .cells
            .iter()
            .map(|cell| {
                std::array::from_fn::<f32, 3, _>(|axis| {
                    ((cell[axis] + cell[axis + 3]) / 2.0) as f32
                })
            })
            .max_by(|a, b| a.iter().sum::<f32>().total_cmp(&b.iter().sum::<f32>()))
            .unwrap();
        let away = 1.9 * stress.pitch as f32;
        let (values, _) = sample(
            stress,
            &[
                [corner[0] + away, corner[1], corner[2]],
                corner.map(|v| v + away),
            ],
        );
        assert!(!values[0].is_nan() && values[1].is_nan(), "{values:?}");

        // 変位は拘束端で0、引く端で0.2 mm。
        let (values, _) = sample(&fields[1], &[[0.0, 3.0, 3.0], [20.0, 3.0, 3.0]]);
        assert!(
            values[0] < 0.02 && (values[1] - 0.2).abs() < 0.02,
            "{values:?}"
        );

        // 熱のケースは温度の分布を持ち、基準は固定温度。
        let (_, fields) = evaluate_with_fields(&rod(|case| {
            case.fixed_temperatures.push(FixedTemperature {
                region: end(20.0),
                celsius: 20.0,
            })
        }))
        .unwrap();
        assert_eq!(fields[0].quantity, Quantity::Temperature);
        assert_eq!(fields[0].reference, 20.0);
        assert!(fields[0].excluded.is_empty());
    }

    #[test]
    fn piece_without_support_or_heat_exit_is_not_evaluated() {
        // 棒から離れた箱は拘束も放熱も持たず、剛体変位と温度が定まらない。
        let mut model = bar(20.0, 6.0, 6.0, molding());
        let mut island = model.parts[0].features[0].clone();
        island.id = "island".into();
        island.shape = Shape::Box {
            min: [30.0, 0.0, 0.0],
            max: [36.0, 6.0, 6.0],
        };
        model.parts[0].features.push(island);
        model
            .analyses
            .structural
            .push(cantilever("pull", 20.0, [360.0, 0.0, 0.0]));
        model.analyses.thermal.push(ThermalCase {
            id: "heat".into(),
            part: "bar".into(),
            heat_inputs: vec![],
            fixed_temperatures: vec![FixedTemperature {
                region: end(0.0),
                celsius: 20.0,
            }],
            convection: vec![],
            max_temperature_c: 100.0,
            voxel_mm: None,
        });
        let checks = evaluate(&model).unwrap();
        for (target, reason) in [
            ("pull/stress", "touches no support"),
            ("pull/deflection", "touches no support"),
            (
                "heat/temperature",
                "touches no convection or fixed temperature",
            ),
        ] {
            let check = find(&checks, target);
            assert_eq!(check.status, Status::NotEvaluated, "{}", check.message);
            assert!(check.message.contains(reason), "{}", check.message);
        }
    }

    /// 縦の脚 (4 mm角、高さ20 mm) の上端から腕 (長さ20 mm、厚さ4 mm) が伸びるL字を`scale`倍した
    /// もの。脚の下端を拘束し、腕の先端を押す。`fillet`を与えると腕の付け根の内角を丸める。
    fn bracket(scale: f64, fillet: Option<f64>) -> Model {
        let mut model = bar(4.0 * scale, 6.0 * scale, 20.0 * scale, molding());
        let mut arm = model.parts[0].features[0].clone();
        arm.id = "arm".into();
        arm.shape = Shape::Box {
            min: [0.0, 0.0, 16.0 * scale],
            max: [20.0 * scale, 6.0 * scale, 20.0 * scale],
        };
        model.parts[0].features.push(arm);
        if let Some(radius) = fillet {
            let mut round = model.parts[0].features[0].clone();
            round.id = "corner".into();
            round.shape = Shape::Fillet {
                axis: crate::Axis::Y,
                edge: [4.0 * scale, 16.0 * scale],
                radius,
                span: [0.0, 6.0 * scale],
                toward: [Direction::PlusX, Direction::MinusZ],
            };
            model.parts[0].features.push(round);
        }
        model.analyses.structural.push(StructuralCase {
            id: "bracket".into(),
            part: "bar".into(),
            supports: vec![Region::Box {
                min: [-1.0, -1.0, -0.1],
                max: [4.0 * scale + 1.0, 6.0 * scale + 1.0, 0.1],
            }],
            forces: vec![Force {
                region: end(20.0 * scale),
                newtons: [0.0, 0.0, -1.0],
            }],
            acceleration_m_per_s2: None,
            thermal_case: None,
            reference_temperature_c: None,
            safety_factor: 1.0,
            max_deflection_mm: Some(10.0),
            voxel_mm: None,
        });
        model
    }

    #[test]
    fn sharp_inner_corner_does_not_converge() {
        // L字の腕の付け根の内角は応力の特異点であり、細分するほど応力が増える。変位は収束する。
        let checks = evaluate(&bracket(1.0, None)).unwrap();
        let stress = find(&checks, "bracket/stress");
        assert_eq!(stress.status, Status::NotEvaluated, "{}", stress.message);
        let deflection = find(&checks, "bracket/deflection");
        assert_eq!(deflection.status, Status::Pass, "{}", deflection.message);
    }

    #[test]
    fn small_round_is_refined_locally() {
        // 厚さ12 mmのL字の丸み (半径3 mm) は、格子1 mmでは最も粗い格子 (4 mm) で1 cellに満たない。
        // 丸みの周りだけ0.5 mmに細かくすると、3つの格子で収束する。
        let mut model = bracket(3.0, Some(3.0));
        model.analyses.structural[0].voxel_mm = Some(1.0);
        let (checks, fields) = evaluate_with_fields(&model).unwrap();
        let stress = find(&checks, "bracket/stress");
        assert_eq!(stress.status, Status::Pass, "{}", stress.message);
        assert!(
            stress.message.contains("(grid 0.5–1 mm)") && stress.message.contains("(grid 2–4 mm)"),
            "{}",
            stress.message
        );
        let nominal = 6.0 * 1.0 * (60.0 - 12.0) / (18.0 * 12.0 * 12.0);
        assert!(
            value(stress, "von Mises stress") > nominal,
            "{}",
            stress.message
        );
        // 判定しない近傍の距離は、各所の最も細かい格子の8 cell分である。
        assert!(
            stress.message.contains("within 4–8 mm"),
            "{}",
            stress.message
        );
        assert_eq!((fields[0].pitch, fields[0].max_pitch), (0.5, Some(1.0)));
        assert_eq!(
            (fields[0].min_exclusion_mm, fields[0].exclusion_mm),
            (Some(4.0), Some(8.0))
        );
        // 細かくしたcellも分布の標本化に使う。丸みの面の点は値を持つ。
        let at = 12.0 + 3.0 * (1.0 - 0.5f64.sqrt());
        let (values, _) = sample(
            &fields[0],
            &[[at as f32, 9.0, (48.0 - 3.0 * (1.0 - 0.5f64.sqrt())) as f32]],
        );
        assert!(values[0] > 0.0, "{values:?}");
    }

    #[test]
    fn thin_wall_field_reaches_edges_off_the_in_plane_grid() {
        // 厚さ0.1 mm、面内の一辺1 mmの壁の要素。部品の稜線が面内の境界から0.4 mm外にあっても、
        // 稜線上の頂点は値を持つ。厚さの1.5倍 (0.15 mm) を基準にすると値を失う。
        let field = Field {
            case: "bend".into(),
            quantity: Quantity::Stress,
            part: "plate".into(),
            unit: "MPa".into(),
            limit: None,
            reference: 0.0,
            pitch: 1.0,
            max_pitch: None,
            cells: vec![[0.0, 0.0, 0.0, 1.0, 1.0, 0.1]],
            values: vec![5.0],
            excluded: Vec::new(),
            exclusion_mm: None,
            min_exclusion_mm: None,
        };
        let (values, _) = sample(&field, &[[1.4, 0.5, 0.1], [0.5, 0.5, 1.8]]);
        assert_eq!(values[0], 5.0);
        // 最も長い辺の1.5倍より離れた点は値を持たない。
        assert!(values[1].is_nan(), "{values:?}");
    }

    #[test]
    fn thin_plate_as_walls_matches_beam_theory() {
        // 長さ15 mm、幅3 mm、厚さ1.5 mmの板の片持ち梁。厚さは格子0.5 mmの12倍に満たず、幅は厚さの
        // 2倍あるため、厚さ方向に1要素の壁の要素で表す。面内の一辺は、最も粗い格子で幅が3 cellと
        // なる0.25 mmとする。
        let mut model = bar(15.0, 3.0, 1.5, molding());
        model
            .analyses
            .structural
            .push(cantilever("bend", 15.0, [0.0, 0.0, -0.01]));
        let checks = evaluate(&model).unwrap();
        let deflection = find(&checks, "bend/deflection");
        assert_eq!(deflection.status, Status::Pass, "{}", deflection.message);
        for label in [
            "(grid 0.25 mm)",
            "(grid 1 mm)",
            "plates in 720 of 720 elements",
        ] {
            assert!(
                deflection.message.contains(label),
                "{label}: {}",
                deflection.message
            );
        }
        let inertia = 3.0 * 1.5f64.powi(3) / 12.0;
        let expected = 0.01 * 15f64.powi(3) / (3.0 * E_MPA * inertia)
            + 0.01 * 15.0 / (5.0 / 6.0 * E_MPA / 2.0 * 4.5);
        let delta = value(deflection, "deflection");
        assert!(
            (delta - expected).abs() / expected < 0.03,
            "expected {expected}: {}",
            deflection.message
        );
        // 拘束から2 mm (0.25 mmの8 cell分) の外の要素の隅のうち、拘束に最も近いx = 2.25 mmの
        // 断面の曲げ応力F(L - x)c/I。
        let stress = find(&checks, "bend/stress");
        assert_eq!(stress.status, Status::Pass, "{}", stress.message);
        let sigma = 0.01 * (15.0 - 2.25) * 0.75 / inertia;
        let root = value(stress, "von Mises stress");
        assert!(
            (root - sigma).abs() / sigma < 0.1,
            "expected {sigma}: {}",
            stress.message
        );
    }

    #[test]
    fn clamped_square_plate_matches_plate_theory() {
        // 一辺20 mm、厚さ1 mmの正方形の板の4辺を固定し、上面に合計1 Nの一様な圧力を掛ける。
        // 中央のたわみはw = 0.00126·q·a⁴/D (Timoshenko、固定の辺ではPoisson比に依らない)、
        // D = E·t³/12 (ν = 0)。板は厚さ方向に1要素の壁の要素で表す。
        let mut model = bar(20.0, 20.0, 1.0, molding());
        let side = |axis: usize, at: f64| {
            let mut min = [-1.0, -1.0, -1.0];
            let mut max = [21.0, 21.0, 2.0];
            min[axis] = at - 0.1;
            max[axis] = at + 0.1;
            Region::Box { min, max }
        };
        model.analyses.structural.push(StructuralCase {
            id: "press".into(),
            part: "bar".into(),
            supports: vec![side(0, 0.0), side(0, 20.0), side(1, 0.0), side(1, 20.0)],
            forces: vec![Force {
                region: Region::Box {
                    min: [-1.0, -1.0, 0.9],
                    max: [21.0, 21.0, 1.1],
                },
                newtons: [0.0, 0.0, -1.0],
            }],
            acceleration_m_per_s2: None,
            thermal_case: None,
            reference_temperature_c: None,
            safety_factor: 1.0,
            max_deflection_mm: Some(10.0),
            voxel_mm: None,
        });
        let checks = evaluate(&model).unwrap();
        let deflection = find(&checks, "press/deflection");
        assert_eq!(deflection.status, Status::Pass, "{}", deflection.message);
        assert!(
            deflection
                .message
                .contains("plates in 1600 of 1600 elements"),
            "{}",
            deflection.message
        );
        let rigidity = E_MPA / 12.0;
        let expected = 0.00126 * (1.0 / 400.0) * 20f64.powi(4) / rigidity;
        let w = value(deflection, "deflection");
        assert!(
            (w - expected).abs() / expected < 0.05,
            "expected {expected}: {}",
            deflection.message
        );
    }

    #[test]
    fn plate_attached_to_a_block_matches_beam_theory() {
        // 一辺6 mmの立方体の塊 (八分木のcell) から、長さ30 mm、幅6 mm、厚さ1.5 mmの板 (壁の要素)
        // が伸びる。塊の背面を固定し、板の先端を押す。板の厚さは格子1 mmと2 mmの格子の線に
        // 揃わない。たわみは板の片持ち梁の値に、付け根の局所的な変形の分だけ加わる。
        let mut model = bar(6.0, 6.0, 6.0, molding());
        let mut plate = model.parts[0].features[0].clone();
        plate.id = "plate".into();
        plate.shape = Shape::Box {
            min: [6.0, 0.0, 0.0],
            max: [36.0, 6.0, 1.5],
        };
        model.parts[0].features.push(plate);
        model
            .analyses
            .structural
            .push(cantilever("tip", 36.0, [0.0, 0.0, -0.01]));
        let (checks, fields) = evaluate_with_fields(&model).unwrap();
        let deflection = find(&checks, "tip/deflection");
        assert_eq!(deflection.status, Status::Pass, "{}", deflection.message);
        let inertia = 6.0 * 1.5f64.powi(3) / 12.0;
        let beam = 0.01 * 30f64.powi(3) / (3.0 * E_MPA * inertia)
            + 0.01 * 30.0 / (5.0 / 6.0 * E_MPA / 2.0 * 9.0);
        let delta = value(deflection, "deflection");
        assert!(
            delta > 0.98 * beam && delta < 1.1 * beam,
            "beam {beam}: {}",
            deflection.message
        );
        assert!(
            deflection
                .message
                .contains("thin walls as one-element-thick plates in")
        );
        // 分布は壁の要素と塊のcellの両方に値を持つ。
        let stress = &fields[0];
        assert!(
            stress
                .cells
                .iter()
                .any(|c| (c[5] - c[2] - 1.5).abs() < 1e-9)
        );
        assert!(stress.cells.iter().any(|c| c[0] < 6.0 && c[5] > 2.0));
    }

    #[test]
    fn supports_on_a_change_of_cell_size_hold_the_whole_face() {
        // 脚 (2×3×4 mm) の下端から薄い帯 (厚さ1.4375 mm = 23×0.0625 mm、幅2 mm) が伸びる。帯は
        // 幅が厚さの2倍に満たないため壁とせず、八分木で細かくする。帯の上面を拘束すると、上面の
        // 脚側の縁の節点は脚の大きいcellの辺の中点に乗り、主節点の一方は上面より上にある。脚の
        // cellを分割し、上面のすべての節点を拘束する。
        let mut model = bar(2.0, 3.0, 4.0, molding());
        let mut plate = model.parts[0].features[0].clone();
        plate.id = "plate".into();
        plate.shape = Shape::Box {
            min: [2.0, 0.0, 0.0],
            max: [5.0, 2.0, 1.4375],
        };
        model.parts[0].features.push(plate);
        let mut case = cantilever("hold", 5.0, [0.0, 0.0, -1.0]);
        case.supports = vec![Region::Box {
            min: [2.0, -1.0, 1.43],
            max: [5.0, 4.0, 1.45],
        }];
        let part = &model.parts[0];
        let refinement = Refinement::new(part, 0.5).unwrap();
        let supported =
            supported_mesh(&model, part, &case.supports, 0.5, refinement.as_ref(), 1.0).unwrap();
        assert!(supported.rounds > 0);
        assert_eq!(supported.layout.walls, 0);
        let geometry = &supported.layout.boxes;
        let region = &case.supports[0];
        let selected = region_patches(
            &supported.layout,
            &model,
            part,
            region,
            &supported.patches,
            1.0,
        );
        assert!(!selected.is_empty());
        for patch in &selected {
            for (corner, _, inside) in patch_shares(&supported.layout, patch) {
                let node = geometry.elements[patch.element][corner];
                if !inside {
                    continue;
                }
                let held = if geometry.constraints.is_dependent(node) {
                    geometry
                        .constraints
                        .masters(node)
                        .iter()
                        .all(|(m, _)| supported.fixed[3 * m])
                } else {
                    supported.fixed[3 * node]
                };
                assert!(held, "{:?}", geometry.positions[node]);
            }
        }
    }

    #[test]
    fn refinement_over_the_cell_limit_is_not_solved() {
        let model = bar(15.0, 3.0, 1.5, molding());
        let part = &model.parts[0];
        let refinement = Refinement::new(part, 0.5).unwrap().expect("thin plate");
        // 壁の要素は720、一様な格子は540。
        let Err(reason) = mesh(part, 0.5, Some(&refinement), &Pins::default(), 600) else {
            panic!("the mesh exceeds the limit");
        };
        assert!(reason.contains("above the limit of 600"), "{reason}");
        assert!(mesh(part, 0.5, None, &Pins::default(), 600).is_ok());
    }

    #[test]
    fn rounded_inner_corner_converges() {
        // 部材の厚さ12 mmを格子1 mmで解く。最も粗い格子 (4 mm) でも厚さは3 cellある。鋭い内角の
        // 応力は細分で増え続けるが、半径6 mmで丸めると3つの格子で収束する。
        let at_one_millimetre = |mut model: Model| {
            model.analyses.structural[0].voxel_mm = Some(1.0);
            evaluate(&model).unwrap()
        };
        let sharp = at_one_millimetre(bracket(3.0, None));
        let stress = find(&sharp, "bracket/stress");
        assert_eq!(stress.status, Status::NotEvaluated, "{}", stress.message);

        let rounded = at_one_millimetre(bracket(3.0, Some(6.0)));
        let stress = find(&rounded, "bracket/stress");
        assert_eq!(stress.status, Status::Pass, "{}", stress.message);
        // 付け根の公称の曲げ応力6FL/(bt²)を下回らない。
        let nominal = 6.0 * 1.0 * (60.0 - 12.0) / (18.0 * 12.0 * 12.0);
        assert!(
            value(stress, "von Mises stress") > nominal,
            "{}",
            stress.message
        );
        let deflection = find(&rounded, "bracket/deflection");
        assert_eq!(deflection.status, Status::Pass, "{}", deflection.message);
    }

    #[test]
    fn support_outside_the_part_is_not_evaluated() {
        let mut model = bar(20.0, 6.0, 6.0, molding());
        let mut case = cantilever("pull", 20.0, [360.0, 0.0, 0.0]);
        case.supports = vec![Region::Box {
            min: [100.0; 3],
            max: [101.0; 3],
        }];
        model.analyses.structural.push(case);
        let checks = evaluate(&model).unwrap();
        let stress = find(&checks, "pull/stress");
        assert_eq!(stress.status, Status::NotEvaluated);
        assert!(stress.message.contains("covers no surface"));
    }

    fn rod(exit: impl FnOnce(&mut ThermalCase)) -> Model {
        let mut model = bar(20.0, 4.0, 4.0, molding());
        let mut case = ThermalCase {
            id: "heat".into(),
            part: "bar".into(),
            heat_inputs: vec![HeatInput {
                region: end(0.0),
                watts: 0.1,
            }],
            fixed_temperatures: vec![],
            convection: vec![],
            max_temperature_c: 200.0,
            voxel_mm: None,
        };
        exit(&mut case);
        model.analyses.thermal.push(case);
        model
    }

    #[test]
    fn rod_with_fixed_end_matches_one_dimensional_conduction() {
        // 側面は断熱。温度は長さ方向に線形で、双一次要素で厳密に表せる。T(0) = T(L) + QL/(kA) = 20 + 0.1·20/(1e-3·16) = 145 °C。
        let model = rod(|case| {
            case.fixed_temperatures.push(FixedTemperature {
                region: end(20.0),
                celsius: 20.0,
            })
        });
        let checks = evaluate(&model).unwrap();
        let check = find(&checks, "heat/temperature");
        assert_eq!(check.status, Status::Pass, "{}", check.message);
        let maximum = value(check, "maximum temperature");
        assert!((maximum - 145.0).abs() < 0.01, "{}", check.message);
    }

    #[test]
    fn rod_with_convective_end_adds_film_resistance() {
        // h = 1e4 W/(m²·K)の端面で、膜の抵抗による上昇Q/(hA) = 0.625 Kが加わる。
        let model = rod(|case| {
            case.convection.push(Convection {
                region: end(20.0),
                h_w_per_m2k: 1e4,
                ambient_c: 20.0,
            });
            case.max_temperature_c = 100.0;
        });
        let checks = evaluate(&model).unwrap();
        let check = find(&checks, "heat/temperature");
        assert_eq!(check.status, Status::Fail, "{}", check.message);
        assert!(!check.locations.is_empty());
        let maximum = value(check, "maximum temperature");
        assert!((maximum - 145.625).abs() < 0.01, "{}", check.message);
    }

    #[test]
    fn conflicting_fixed_temperatures_are_not_evaluated() {
        // 両端の領域が中央の断面で重なり、20 °Cと80 °Cが同じ節点に掛かる。順序で解が変わるため解かない。
        for order in [[20.0, 80.0], [80.0, 20.0]] {
            let model = rod(|case| {
                case.fixed_temperatures = vec![
                    FixedTemperature {
                        region: Region::Box {
                            min: [-1.0, -1.0, -1.0],
                            max: [10.0, 100.0, 100.0],
                        },
                        celsius: order[0],
                    },
                    FixedTemperature {
                        region: Region::Box {
                            min: [10.0, -1.0, -1.0],
                            max: [21.0, 100.0, 100.0],
                        },
                        celsius: order[1],
                    },
                ];
            });
            let checks = evaluate(&model).unwrap();
            let check = find(&checks, "heat/temperature");
            assert_eq!(check.status, Status::NotEvaluated, "{}", check.message);
            assert!(
                check.message.contains("meet at the same surface"),
                "{}",
                check.message
            );
        }
    }

    #[test]
    fn validation_requires_material_constants_and_known_references() {
        let base = || {
            let mut model = bar(20.0, 6.0, 6.0, molding());
            model
                .analyses
                .structural
                .push(cantilever("pull", 20.0, [1.0, 0.0, 0.0]));
            model
        };
        assert!(base().validate().is_ok());

        let mut model = base();
        model.materials[0].elastic = None;
        assert!(model.validate().unwrap_err().contains("needs elastic"));

        let mut model = base();
        model.parts[0].manufacturing = vec![fdm(Direction::PlusZ)];
        model.parts[0].adopted = "printed".into();
        model.materials[0].interlayer_allowable_stress_mpa = None;
        assert!(model.validate().unwrap_err().contains("interlayer"));

        let mut model = base();
        model.analyses.structural[0].supports = vec![Region::Fastener { id: "m3".into() }];
        assert!(model.validate().unwrap_err().contains("unknown fastener"));

        let mut model = base();
        model.analyses.structural[0].supports.clear();
        assert!(
            model
                .validate()
                .unwrap_err()
                .contains("at least one support")
        );

        let mut model = base();
        model.analyses.structural[0].part = "lid".into();
        assert!(model.validate().unwrap_err().contains("unknown part"));

        let mut model = base();
        let duplicate = model.analyses.structural[0].clone();
        model.analyses.structural.push(duplicate);
        assert!(model.validate().unwrap_err().contains("duplicate"));

        let mut model = rod(|_| {});
        assert!(
            model
                .validate()
                .unwrap_err()
                .contains("convection or fixed")
        );
        model.analyses.thermal[0].convection.push(Convection {
            region: Region::Surface,
            h_w_per_m2k: 10.0,
            ambient_c: 25.0,
        });
        model.materials[0].thermal_conductivity_w_per_mk = None;
        assert!(
            model
                .validate()
                .unwrap_err()
                .contains("thermal_conductivity")
        );
    }

    #[test]
    fn schema_12_input_cannot_declare_analyses() {
        let mut model = bar(20.0, 6.0, 6.0, molding());
        model.materials[0] = Material {
            id: "resin".into(),
            name: "test resin".into(),
            source: "test".into(),
            ..Material::default()
        };
        let mut value = serde_json::to_value(&model).unwrap();
        value["schema_version"] = 12.into();
        let upgraded = Model::from_json(&value.to_string()).unwrap();
        assert_eq!(upgraded.schema_version, crate::SCHEMA_VERSION);

        let mut with_cases = value.clone();
        with_cases["analyses"] = serde_json::json!({"structural": [], "thermal": []});
        assert!(Model::from_json(&with_cases.to_string()).is_err());

        let mut with_constants = value;
        with_constants["materials"][0]["thermal_conductivity_w_per_mk"] = 1.0.into();
        assert!(Model::from_json(&with_constants.to_string()).is_err());
    }

    #[test]
    fn thin_plate_thermal_conduction_uses_wall_elements() {
        // 厚さ1.2 mmは格子0.5、1、2 mmのいずれにも揃わず、4h = 2 mm未満である。
        // 壁の要素が真の厚さ1.2 mmを保ち、1次元熱伝導 T(0) = 20 + 0.12·20/(1e-3·10·1.2) = 220 °C と一致する。
        let mut model = bar(20.0, 10.0, 1.2, molding());
        model.analyses.thermal.push(ThermalCase {
            id: "thin_plate".into(),
            part: "bar".into(),
            heat_inputs: vec![HeatInput {
                region: end(0.0),
                watts: 0.12,
            }],
            fixed_temperatures: vec![FixedTemperature {
                region: end(20.0),
                celsius: 20.0,
            }],
            convection: vec![],
            max_temperature_c: 250.0,
            voxel_mm: Some(0.5),
        });
        let checks = evaluate(&model).unwrap();
        let check = find(&checks, "thin_plate/temperature");
        assert_eq!(check.status, Status::Pass, "{}", check.message);
        assert!(
            check
                .message
                .contains("thin walls as one-element-thick plates in"),
            "{}",
            check.message
        );
        let maximum = value(check, "maximum temperature");
        assert!((maximum - 220.0).abs() < 0.05, "{}", check.message);
    }

    #[test]
    fn thin_rod_thermal_conduction_refines_when_coarse_grid_distorts_section() {
        // 断面1.5×1.5 mm、長さ4 mmの細い棒。y, zを0.25..1.75に置くと、一様な格子0.5、1、2 mmでは
        // 断面積が2.25、1、4 mm²と歪むが、八分木の細分へ切り替わり、
        // T(0) = 20 + 0.1125·4/(1e-3·2.25) = 220 °C と一致する。
        let mut model = bar(4.0, 1.5, 1.5, molding());
        model.parts[0].features[0].shape = Shape::Box {
            min: [0.0, 0.25, 0.25],
            max: [4.0, 1.75, 1.75],
        };
        let face = |x: f64| Region::Box {
            min: [x - 0.01, -1.0, -1.0],
            max: [x + 0.01, 100.0, 100.0],
        };
        model.analyses.thermal.push(ThermalCase {
            id: "thin_rod".into(),
            part: "bar".into(),
            heat_inputs: vec![HeatInput {
                region: face(0.0),
                watts: 0.1125,
            }],
            fixed_temperatures: vec![FixedTemperature {
                region: face(4.0),
                celsius: 20.0,
            }],
            convection: vec![],
            max_temperature_c: 250.0,
            voxel_mm: Some(0.5),
        });
        let checks = evaluate(&model).unwrap();
        let check = find(&checks, "thin_rod/temperature");
        assert_eq!(check.status, Status::Pass, "{}", check.message);
        let maximum = value(check, "maximum temperature");
        assert!((maximum - 220.0).abs() < 0.05, "{}", check.message);
    }

    #[test]
    fn thin_walled_shell_coupled_to_block_solves_thermal_on_three_grids() {
        // 厚さ1.5 mmの底板と壁に塊の台座が接する薄肉筐体。4h = 2.0 mmより薄いが壁要素と結合で収束する。
        let mut model = bar(24.0, 24.0, 1.5, molding());
        model.parts[0].features.push(Feature {
            id: "wall".into(),
            role: Role::Wall,
            operation: Operation::Add,
            shape: Shape::Box {
                min: [0.0, 0.0, 1.5],
                max: [1.5, 24.0, 12.0],
            },
            rotation: None,
        });
        model.parts[0].features.push(Feature {
            id: "pad".into(),
            role: Role::Mount,
            operation: Operation::Add,
            shape: Shape::Box {
                min: [9.0, 9.0, 1.5],
                max: [15.0, 15.0, 6.0],
            },
            rotation: None,
        });
        model.analyses.thermal.push(ThermalCase {
            id: "shell_heat".into(),
            part: "bar".into(),
            heat_inputs: vec![HeatInput {
                region: Region::Box {
                    min: [8.9, 8.9, 5.9],
                    max: [15.1, 15.1, 6.1],
                },
                watts: 0.05,
            }],
            fixed_temperatures: vec![],
            convection: vec![Convection {
                region: Region::Surface,
                h_w_per_m2k: 10.0,
                ambient_c: 25.0,
            }],
            max_temperature_c: 80.0,
            voxel_mm: Some(0.5),
        });
        let (checks, fields) = evaluate_with_fields(&model).unwrap();
        let check = find(&checks, "shell_heat/temperature");
        assert_eq!(check.status, Status::Pass, "{}", check.message);
        assert_eq!(fields.len(), 1);
        assert_eq!(fields[0].quantity, Quantity::Temperature);
    }

    #[test]
    fn gravity_body_load_matches_uniform_cantilever_theory() {
        // 長さ30 mm、断面6×6 mmの梁に加速度-1000 m/s² (約102 G)、密度2000 kg/m³を掛ける。
        // 単位長さ荷重 w = ρ·1e-9·A·a = 2000·1e-9·36·1000 = 0.072 N/mm。
        // 先端たわみは wL⁴/(8EI) + せん断項 wL²/(2κGA)。
        let mut model = bar(30.0, 6.0, 6.0, molding());
        model.materials[0].density_kg_per_m3 = Some(2000.0);
        model.analyses.structural.push(StructuralCase {
            id: "gravity".into(),
            part: "bar".into(),
            supports: vec![end(0.0)],
            forces: vec![],
            acceleration_m_per_s2: Some([0.0, 0.0, -1000.0]),
            thermal_case: None,
            reference_temperature_c: None,
            safety_factor: 1.0,
            max_deflection_mm: Some(10.0),
            voxel_mm: None,
        });
        let checks = evaluate(&model).unwrap();
        let deflection = find(&checks, "gravity/deflection");
        assert_eq!(deflection.status, Status::Pass, "{}", deflection.message);
        let w = 2000.0 * 1e-9 * 36.0 * 1000.0;
        let inertia = 6f64.powi(4) / 12.0;
        let expected = w * 30f64.powi(4) / (8.0 * E_MPA * inertia)
            + w * 30f64.powi(2) / (2.0 * (5.0 / 6.0) * (E_MPA / 2.0) * 36.0);
        let delta = value(deflection, "deflection");
        assert!(
            (delta - expected).abs() / expected < 0.03,
            "expected {expected}: {}",
            deflection.message
        );
    }

    #[test]
    fn thermo_elastic_coupling_matches_free_expansion_warpage_and_clamped_stress() {
        // 長さ20 mm、断面6×6 mmの棒 (α = 1e-4 /K、E = 1000 MPa、ν = 0) を20 °Cから70 °C (ΔT = 50 K) に温める。
        // 1) 一端固定の自由熱膨張: 先端角の変位 √(0.1² + 0.03² + 0.03²) ≈ 0.1086 mm。
        // 2) 両端固定の拘束熱膨張: 軸圧縮応力 E·α·ΔT = 5.0 MPa。
        // 3) 厚さ方向の温度勾配 (z=0が20 °C、z=6が70 °C): 熱反りたわみ α·ΔT·L²/(2h) = 1e-4·50·400/(12) ≈ 0.1667 mm。
        let mut model = bar(20.0, 6.0, 6.0, molding());
        model.materials[0].thermal_expansion_per_k = Some(1e-4);
        model.analyses.thermal.push(ThermalCase {
            id: "warm".into(),
            part: "bar".into(),
            heat_inputs: vec![],
            fixed_temperatures: vec![FixedTemperature {
                region: end(0.0),
                celsius: 70.0,
            }],
            convection: vec![],
            max_temperature_c: 100.0,
            voxel_mm: None,
        });
        model.analyses.thermal.push(ThermalCase {
            id: "gradient".into(),
            part: "bar".into(),
            heat_inputs: vec![],
            fixed_temperatures: vec![
                FixedTemperature {
                    region: Region::Box {
                        min: [-1.0, -1.0, -0.1],
                        max: [21.0, 7.0, 0.1],
                    },
                    celsius: 20.0,
                },
                FixedTemperature {
                    region: Region::Box {
                        min: [-1.0, -1.0, 5.9],
                        max: [21.0, 7.0, 6.1],
                    },
                    celsius: 70.0,
                },
            ],
            convection: vec![],
            max_temperature_c: 100.0,
            voxel_mm: None,
        });
        model.analyses.structural.push(StructuralCase {
            id: "free_expand".into(),
            part: "bar".into(),
            supports: vec![end(0.0)],
            forces: vec![],
            acceleration_m_per_s2: None,
            thermal_case: Some("warm".into()),
            reference_temperature_c: Some(20.0),
            safety_factor: 1.0,
            max_deflection_mm: Some(1.0),
            voxel_mm: None,
        });
        model.analyses.structural.push(StructuralCase {
            id: "clamped_expand".into(),
            part: "bar".into(),
            supports: vec![end(0.0), end(20.0)],
            forces: vec![],
            acceleration_m_per_s2: None,
            thermal_case: Some("warm".into()),
            reference_temperature_c: Some(20.0),
            safety_factor: 1.0,
            max_deflection_mm: Some(1.0),
            voxel_mm: None,
        });
        model.analyses.structural.push(StructuralCase {
            id: "warpage".into(),
            part: "bar".into(),
            supports: vec![end(0.0)],
            forces: vec![],
            acceleration_m_per_s2: None,
            thermal_case: Some("gradient".into()),
            reference_temperature_c: Some(20.0),
            safety_factor: 1.0,
            max_deflection_mm: Some(1.0),
            voxel_mm: None,
        });
        let checks = evaluate(&model).unwrap();
        let free_def = find(&checks, "free_expand/deflection");
        assert_eq!(free_def.status, Status::Pass, "{}", free_def.message);
        let delta = value(free_def, "deflection");
        let expected_corner = (0.1_f64.powi(2) + 0.03_f64.powi(2) + 0.03_f64.powi(2)).sqrt();
        assert!(
            (delta - expected_corner).abs() < 0.01,
            "expected {expected_corner} mm: {}",
            free_def.message
        );

        let clamped_stress = find(&checks, "clamped_expand/stress");
        assert_eq!(
            clamped_stress.status,
            Status::Pass,
            "{}",
            clamped_stress.message
        );
        let sigma = value(clamped_stress, "von Mises stress");
        // 両端の3方向拘束によりx = 4 mm断面には1次元軸応力5.0 MPaに端面横拘束の寄与が約1割加わる。
        assert!(
            sigma > 4.9 && sigma < 5.7,
            "expected ~5.0..5.6 MPa: {}",
            clamped_stress.message
        );

        let warp_def = find(&checks, "warpage/deflection");
        assert_eq!(warp_def.status, Status::Pass, "{}", warp_def.message);
        let warp = value(warp_def, "deflection");
        assert!(
            warp > 0.14 && warp < 0.22,
            "expected thermal warpage ~0.18 mm: {}",
            warp_def.message
        );
    }

    #[test]
    fn modal_cantilever_matches_analytical_fundamental_frequency() {
        // 長さ48 mm、断面12×12 mmの片持ち梁 (E = 1000 MPa = 1e9 Pa、ν = 0、ρ = 1250 kg/m³、voxel_mm = 1.0)。
        // Euler-Bernoulli理論値 f₁ = (1.875104² / (2π L²)) · √(EI / (ρA)) ≈ 752.5 Hz。
        // 太さ比 h/L = 0.25 の回転慣性・せん断変形により3次元弾性の厳密値は約720〜730 Hzになる。
        let mut model = bar(48.0, 12.0, 12.0, molding());
        model.materials[0].density_kg_per_m3 = Some(1250.0);
        model.analyses.modal.push(ModalCase {
            id: "vibe_pass".into(),
            part: "bar".into(),
            supports: vec![end(0.0)],
            min_frequency_hz: 600.0,
            excitation_hz: vec![200.0, 1200.0],
            min_resonance_margin: Some(0.25),
            voxel_mm: Some(1.0),
        });
        model.analyses.modal.push(ModalCase {
            id: "vibe_fail".into(),
            part: "bar".into(),
            supports: vec![end(0.0)],
            min_frequency_hz: 900.0,
            excitation_hz: vec![],
            min_resonance_margin: None,
            voxel_mm: Some(1.0),
        });
        model.analyses.modal.push(ModalCase {
            id: "motor_resonance_fail".into(),
            part: "bar".into(),
            supports: vec![end(0.0)],
            min_frequency_hz: 300.0,
            excitation_hz: vec![720.0],
            min_resonance_margin: Some(0.20),
            voxel_mm: Some(1.0),
        });
        let (checks, fields) = evaluate_with_fields(&model).unwrap();
        let modal = find(&checks, "vibe_pass/frequency");
        assert_eq!(modal.status, Status::Pass, "{}", modal.message);
        let e_pa = E_MPA * 1e6;
        let l_m = 0.048_f64;
        let b_m = 0.012_f64;
        let i_m4 = b_m.powi(4) / 12.0;
        let a_m2 = b_m * b_m;
        let euler_hz = (1.875_104_07f64.powi(2) / (2.0 * std::f64::consts::PI * l_m * l_m))
            * (e_pa * i_m4 / (1250.0 * a_m2)).sqrt();
        let freq = value(modal, "fundamental frequency");
        assert!(
            freq > 0.90 * euler_hz && freq < 1.02 * euler_hz,
            "euler {euler_hz} Hz vs solved {freq} Hz: {}",
            modal.message
        );
        let failed = find(&checks, "vibe_fail/frequency");
        assert_eq!(failed.status, Status::Fail, "{}", failed.message);
        assert!(!failed.locations.is_empty());

        let resonance = find(&checks, "motor_resonance_fail/frequency");
        assert_eq!(resonance.status, Status::Fail, "{}", resonance.message);
        assert!(
            resonance
                .message
                .contains("resonates near excitation 720.00 Hz"),
            "{}",
            resonance.message
        );
        assert!(!resonance.locations.is_empty());

        assert_eq!(fields.len(), 3);
        assert_eq!(fields[0].quantity, Quantity::ModeShape);
        // 拘束端 (x=0) のモード振幅は0に近く、自由端 (x=48) のモード振幅は1に近い。
        let (amps, _) = sample(&fields[0], &[[0.0, 6.0, 6.0], [48.0, 6.0, 6.0]]);
        assert!(amps[0] < 0.1 && amps[1] > 0.9, "{amps:?}");
    }

    #[test]
    fn stability_evaluates_mass_center_and_tipping_angle() {
        // 底面20×20 mm、高さ40 mmの一様な直方体 (ρ = 1250 kg/m³)。
        // 質量 = 1250·1e-6·16000 = 20.0 g、重心 = [10, 10, 20] mm、底縁までの余裕 = 10 mm、
        // 転倒角 = atan2(10, 20) = 26.565°。
        let mut model = bar(20.0, 20.0, 40.0, molding());
        model.materials[0].density_kg_per_m3 = Some(1250.0);
        model.analyses.stability.push(StabilityCase {
            id: "empty_stand".into(),
            parts: vec!["bar".into()],
            down: Direction::MinusZ,
            min_tip_angle_deg: 20.0,
            payloads: vec![],
            voxel_mm: Some(1.0),
        });
        // 外側 (x = 30 mm, z = 50 mm) に重い工具 (40 g) を載せると重心がx = 23.33 mm (> 20 mm) へ外れ、転倒 (fail) する。
        model.analyses.stability.push(StabilityCase {
            id: "overloaded_stand".into(),
            parts: vec!["bar".into()],
            down: Direction::MinusZ,
            min_tip_angle_deg: 10.0,
            payloads: vec![Payload {
                id: "heavy_pliers".into(),
                mass_g: 40.0,
                center: [30.0, 10.0, 50.0],
            }],
            voxel_mm: Some(1.0),
        });
        let checks = evaluate(&model).unwrap();
        let empty = find(&checks, "empty_stand/tipping");
        assert_eq!(empty.status, Status::Pass, "{}", empty.message);
        let angle = value(empty, "tip angle");
        let expected = 10.0f64.atan2(20.0).to_degrees();
        assert!(
            (angle - expected).abs() < 0.2,
            "expected {expected}°: {}",
            empty.message
        );
        assert!(empty.message.contains("mass 20.00 g"), "{}", empty.message);

        let overloaded = find(&checks, "overloaded_stand/tipping");
        assert_eq!(overloaded.status, Status::Fail, "{}", overloaded.message);
        assert_eq!(overloaded.locations.len(), 2);
    }
}
