//! CADカーネルから独立した意味モデルとpreflight検証。

mod amg;
pub mod analysis;
mod boxmesh;
pub mod mesh;
mod octree;
pub mod voxel;

pub use analysis::{
    Analyses, Convection, FixedTemperature, Force, HeatInput, ModalCase, Payload, Region,
    StabilityCase, StructuralCase, ThermalCase,
};

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::collections::{BTreeMap, BTreeSet};

/// 本buildが生成するschema。読み込みは旧版からの昇格も受理する。
pub const SCHEMA_VERSION: u32 = 17;

/// 座標の絶対値上限。単位はmm。
const COORDINATE_LIMIT_MM: f64 = 1e6;
/// primitiveの最小寸法。単位はmm。
const MINIMUM_EXTENT_MM: f64 = 0.001;
/// 分解stepの上限。部品数の上限と揃える。
const MAX_STEPS: usize = 100;
/// 1 stepの経路区間の上限。
const MAX_SEGMENTS: usize = 16;
/// はめ合い隙間の上限。単位はmm。
const MAX_FIT_CLEARANCE_MM: f64 = 100.0;
/// 掃引の上限。v3のaccessからの昇格で1 keepoutあたり最大6件生じる。
const MAX_SWEEPS: usize = 1000;
/// ネジ固定の上限。
const MAX_FASTENERS: usize = 1000;
/// 材料の上限。
const MAX_MATERIALS: usize = 100;
/// snap fitの上限。
const MAX_SNAP_FITS: usize = 1000;
const MAX_HOOK_FEATURES: usize = 16;
/// 1部品が持てる製造案の数。
const MAX_PLANS: usize = 16;
/// コネクタ開口の上限。
const MAX_CONNECTORS: usize = 1000;
/// 可動機構 (ヒンジ・スライダ) の上限。
const MAX_JOINTS: usize = 1000;
/// ストラップ穴の上限。
const MAX_STRAP_HOLES: usize = 1000;
/// 寸法公差・熱膨張隙間検証の上限。
const MAX_TOLERANCES: usize = 1000;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Axis {
    X,
    Y,
    Z,
}

impl Axis {
    pub fn index(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
            Self::Z => 2,
        }
    }

    /// 軸に垂直な2軸のindex。cylinderのcenterはこの順に並ぶ。
    pub fn plane(self) -> [usize; 2] {
        match self {
            Self::X => [1, 2],
            Self::Y => [0, 2],
            Self::Z => [0, 1],
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Direction {
    MinusX,
    PlusX,
    MinusY,
    PlusY,
    MinusZ,
    PlusZ,
}

impl Direction {
    pub const ALL: [Self; 6] = [
        Self::MinusX,
        Self::PlusX,
        Self::MinusY,
        Self::PlusY,
        Self::MinusZ,
        Self::PlusZ,
    ];

    pub fn axis(self) -> Axis {
        match self {
            Self::MinusX | Self::PlusX => Axis::X,
            Self::MinusY | Self::PlusY => Axis::Y,
            Self::MinusZ | Self::PlusZ => Axis::Z,
        }
    }

    pub fn is_positive(self) -> bool {
        matches!(self, Self::PlusX | Self::PlusY | Self::PlusZ)
    }

    /// 単位ベクトル。
    pub fn vector(self) -> [f64; 3] {
        let mut vector = [0.0; 3];
        vector[self.axis().index()] = if self.is_positive() { 1.0 } else { -1.0 };
        vector
    }
}

impl std::fmt::Display for Direction {
    /// checkのmessageはJSONと同じ綴りで方向を示す。
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(match self {
            Self::MinusX => "minus_x",
            Self::PlusX => "plus_x",
            Self::MinusY => "minus_y",
            Self::PlusY => "plus_y",
            Self::MinusZ => "minus_z",
            Self::PlusZ => "plus_z",
        })
    }
}

/// 軸平行のprimitive。回転は扱わない。
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Shape {
    Box {
        min: [f64; 3],
        max: [f64; 3],
    },
    /// 軸平行の円柱。centerは軸に垂直な平面上の2座標、spanは軸方向の範囲。
    Cylinder {
        axis: Axis,
        center: [f64; 2],
        radius: f64,
        span: [f64; 2],
    },
    /// 軸平行の辺に沿う丸み。軸に垂直な平面上の辺の位置`edge`から`toward`の2方向へ
    /// 一辺`radius`の正方形を取り、その奥の角を中心とする半径`radius`の円を除いた形を、
    /// 軸方向の範囲`span`に伸ばす。addでは凹んだ内角を埋め、cutでは凸の辺を丸める。
    /// `toward`は軸に垂直な2軸の方向を、`edge`と同じ軸順に並べる。OCCTの辺の選択は使わない。
    Fillet {
        axis: Axis,
        edge: [f64; 2],
        radius: f64,
        span: [f64; 2],
        toward: [Direction; 2],
    },
    /// 軸平行の辺に沿う面取り (直角三角柱)。軸に垂直な平面上の辺の位置`edge`から`toward`の
    /// 2方向へそれぞれ`distances[0]`、`distances[1]`離れた2点を結ぶ直角三角形を、軸方向の
    /// 範囲`span`に伸ばす。addでは凹んだ内角を直線勾配で埋め、cutでは凸の辺を面取りする。
    /// `toward`と`distances`は軸に垂直な2軸を`edge`と同じ軸順に並べる。OCCTの辺の選択は使わない。
    Chamfer {
        axis: Axis,
        edge: [f64; 2],
        distances: [f64; 2],
        span: [f64; 2],
        toward: [Direction; 2],
    },
}

fn finite_coordinate(value: f64) -> Result<(), String> {
    if !value.is_finite() || value.abs() > COORDINATE_LIMIT_MM {
        return Err(format!(
            "coordinates must be finite and within ±{COORDINATE_LIMIT_MM:.0} mm"
        ));
    }
    Ok(())
}

impl Shape {
    pub fn validate(&self) -> Result<(), String> {
        match self {
            Self::Box { min, max } => {
                for axis in 0..3 {
                    finite_coordinate(min[axis])?;
                    finite_coordinate(max[axis])?;
                    if max[axis] - min[axis] < MINIMUM_EXTENT_MM {
                        return Err(format!(
                            "box dimensions must be at least {MINIMUM_EXTENT_MM} mm"
                        ));
                    }
                }
            }
            Self::Cylinder {
                center,
                radius,
                span,
                ..
            } => {
                for value in center.iter().chain(span.iter()) {
                    finite_coordinate(*value)?;
                }
                if !radius.is_finite() || *radius <= 0.0 {
                    return Err("cylinder radius must be finite and positive".into());
                }
                if radius * 2.0 < MINIMUM_EXTENT_MM {
                    return Err(format!(
                        "cylinder diameter must be at least {MINIMUM_EXTENT_MM} mm"
                    ));
                }
                if span[1] - span[0] < MINIMUM_EXTENT_MM {
                    return Err(format!(
                        "cylinder span must be at least {MINIMUM_EXTENT_MM} mm"
                    ));
                }
                // 半径を含めた到達範囲も座標上限に収める。
                let (low, high) = self.aabb();
                for axis in 0..3 {
                    finite_coordinate(low[axis])?;
                    finite_coordinate(high[axis])?;
                }
            }
            Self::Fillet {
                axis,
                edge,
                radius,
                span,
                toward,
            } => {
                for value in edge.iter().chain(span.iter()) {
                    finite_coordinate(*value)?;
                }
                if !radius.is_finite() || *radius < MINIMUM_EXTENT_MM {
                    return Err(format!(
                        "fillet radius must be finite and at least {MINIMUM_EXTENT_MM} mm"
                    ));
                }
                if span[1] - span[0] < MINIMUM_EXTENT_MM {
                    return Err(format!(
                        "fillet span must be at least {MINIMUM_EXTENT_MM} mm"
                    ));
                }
                let plane = axis.plane();
                if (0..2).any(|k| toward[k].axis().index() != plane[k]) {
                    return Err(
                        "fillet toward must list the two directions perpendicular to the axis in the order of edge"
                            .into(),
                    );
                }
                let (low, high) = self.aabb();
                for axis in 0..3 {
                    finite_coordinate(low[axis])?;
                    finite_coordinate(high[axis])?;
                }
            }
            Self::Chamfer {
                axis,
                edge,
                distances,
                span,
                toward,
            } => {
                for value in edge.iter().chain(span.iter()) {
                    finite_coordinate(*value)?;
                }
                if distances
                    .iter()
                    .any(|d| !d.is_finite() || *d < MINIMUM_EXTENT_MM)
                {
                    return Err(format!(
                        "chamfer distances must be finite and at least {MINIMUM_EXTENT_MM} mm"
                    ));
                }
                if span[1] - span[0] < MINIMUM_EXTENT_MM {
                    return Err(format!(
                        "chamfer span must be at least {MINIMUM_EXTENT_MM} mm"
                    ));
                }
                let plane = axis.plane();
                if (0..2).any(|k| toward[k].axis().index() != plane[k]) {
                    return Err(
                        "chamfer toward must list the two directions perpendicular to the axis in the order of edge"
                            .into(),
                    );
                }
                let (low, high) = self.aabb();
                for axis in 0..3 {
                    finite_coordinate(low[axis])?;
                    finite_coordinate(high[axis])?;
                }
            }
        }
        Ok(())
    }

    /// 軸平行境界box。keepoutの膨張や掃引はこれを基準にする。
    pub fn aabb(&self) -> ([f64; 3], [f64; 3]) {
        match self {
            Self::Box { min, max } => (*min, *max),
            Self::Cylinder {
                axis,
                center,
                radius,
                span,
            } => {
                let mut low = [0.0; 3];
                let mut high = [0.0; 3];
                low[axis.index()] = span[0];
                high[axis.index()] = span[1];
                for (slot, index) in axis.plane().into_iter().enumerate() {
                    low[index] = center[slot] - radius;
                    high[index] = center[slot] + radius;
                }
                (low, high)
            }
            Self::Fillet {
                axis,
                edge,
                radius,
                span,
                toward,
            } => {
                let mut low = [0.0; 3];
                let mut high = [0.0; 3];
                low[axis.index()] = span[0];
                high[axis.index()] = span[1];
                for (slot, index) in axis.plane().into_iter().enumerate() {
                    let far = edge[slot]
                        + if toward[slot].is_positive() {
                            *radius
                        } else {
                            -radius
                        };
                    low[index] = edge[slot].min(far);
                    high[index] = edge[slot].max(far);
                }
                (low, high)
            }
            Self::Chamfer {
                axis,
                edge,
                distances,
                span,
                toward,
            } => {
                let mut low = [0.0; 3];
                let mut high = [0.0; 3];
                low[axis.index()] = span[0];
                high[axis.index()] = span[1];
                for (slot, index) in axis.plane().into_iter().enumerate() {
                    let far = edge[slot]
                        + if toward[slot].is_positive() {
                            distances[slot]
                        } else {
                            -distances[slot]
                        };
                    low[index] = edge[slot].min(far);
                    high[index] = edge[slot].max(far);
                }
                (low, high)
            }
        }
    }

    /// 最小feature寸法ルールが測る値。cylinderは直径と高さの小さい方とする。filletは
    /// 半径と長さの小さい方、chamferは2方向の面取り幅と長さの最小値とする。先端は厚さが0に
    /// 近づくが、他のfeatureと一体になる部分であり、その薄さは最終形状の肉厚の検査が見る。
    pub fn minimum_dimension(&self) -> f64 {
        match self {
            Self::Box { min, max } => (0..3)
                .map(|i| max[i] - min[i])
                .fold(f64::INFINITY, f64::min),
            Self::Cylinder { radius, span, .. } => (radius * 2.0).min(span[1] - span[0]),
            Self::Fillet { radius, span, .. } => radius.min(span[1] - span[0]),
            Self::Chamfer {
                distances, span, ..
            } => distances[0].min(distances[1]).min(span[1] - span[0]),
        }
    }

    pub fn is_box(&self) -> bool {
        matches!(self, Self::Box { .. })
    }

    /// 点が形状の内部または境界にあるか。rasterizeはvoxel中心をこの判定にかける。
    pub fn contains(&self, point: [f64; 3]) -> bool {
        match self {
            Self::Box { min, max } => (0..3).all(|i| point[i] >= min[i] && point[i] <= max[i]),
            Self::Cylinder {
                axis,
                center,
                radius,
                span,
            } => {
                let along = point[axis.index()];
                if along < span[0] || along > span[1] {
                    return false;
                }
                let [first, second] = axis.plane();
                let du = point[first] - center[0];
                let dv = point[second] - center[1];
                du * du + dv * dv <= radius * radius
            }
            Self::Fillet {
                axis,
                edge,
                radius,
                span,
                toward,
            } => {
                let along = point[axis.index()];
                if along < span[0] || along > span[1] {
                    return false;
                }
                // 辺から`toward`へ測った距離。正方形の内側は0〜radiusとなる。
                let plane = axis.plane();
                let depth: [f64; 2] = std::array::from_fn(|k| {
                    let offset = point[plane[k]] - edge[k];
                    if toward[k].is_positive() {
                        offset
                    } else {
                        -offset
                    }
                });
                if depth.iter().any(|d| *d < 0.0 || *d > *radius) {
                    return false;
                }
                let du = radius - depth[0];
                let dv = radius - depth[1];
                du * du + dv * dv >= radius * radius
            }
            Self::Chamfer {
                axis,
                edge,
                distances,
                span,
                toward,
            } => {
                let along = point[axis.index()];
                if along < span[0] || along > span[1] {
                    return false;
                }
                let plane = axis.plane();
                let depth: [f64; 2] = std::array::from_fn(|k| {
                    let offset = point[plane[k]] - edge[k];
                    if toward[k].is_positive() {
                        offset
                    } else {
                        -offset
                    }
                });
                if depth[0] < 0.0 || depth[1] < 0.0 {
                    return false;
                }
                depth[0] * distances[1] + depth[1] * distances[0]
                    <= distances[0] * distances[1] * (1.0 + 1e-12)
            }
        }
    }
}

/// 面ごとのclearance。指定のない面にはdefaultを適用する。
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Clearance {
    pub default: f64,
    #[serde(flatten)]
    pub faces: BTreeMap<Direction, f64>,
}

impl Clearance {
    pub fn for_face(&self, face: Direction) -> f64 {
        *self.faces.get(&face).unwrap_or(&self.default)
    }

    pub fn validate(&self) -> Result<(), String> {
        for value in std::iter::once(&self.default).chain(self.faces.values()) {
            if !value.is_finite() || !(0.0..=1000.0).contains(value) {
                return Err("clearance_mm must be finite and in [0, 1000]".into());
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Operation {
    Add,
    Cut,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Role {
    Base,
    Wall,
    Mount,
    Rib,
    Generic,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Feature {
    pub id: String,
    pub role: Role,
    pub operation: Operation,
    pub shape: Shape,
    /// 形状を置く回転。省略すると`shape`をそのまま置く。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotation: Option<Rotation>,
}

/// 軸平行な直線まわりの回転。`pivot`を通り`axis`に平行な直線を軸に、右手系で`angle_deg`回す。
/// 回す前の形状は`Shape`の軸平行primitiveのまま記述する。
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rotation {
    pub axis: Axis,
    pub angle_deg: f64,
    /// 回転軸が通る点。`axis`方向の成分は結果に影響しない。単位はmm。
    pub pivot: [f64; 3],
}

impl Rotation {
    pub fn validate(&self) -> Result<(), String> {
        if !self.angle_deg.is_finite() || self.angle_deg.abs() > 360.0 {
            return Err("rotation angle_deg must be finite and within ±360".into());
        }
        for value in self.pivot {
            finite_coordinate(value)?;
        }
        Ok(())
    }

    /// 回す前の座標から回した後の座標への回転行列。
    pub fn matrix(&self) -> Matrix3 {
        let (s, c) = self.angle_deg.to_radians().sin_cos();
        match self.axis {
            Axis::X => [[1., 0., 0.], [0., c, -s], [0., s, c]],
            Axis::Y => [[c, 0., s], [0., 1., 0.], [-s, 0., c]],
            Axis::Z => [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]],
        }
    }

    /// 回す前の点を回した後の点へ移す。
    pub fn forward(&self, point: [f64; 3]) -> [f64; 3] {
        self.about_pivot(&self.matrix(), point)
    }

    /// 回した後の点を回す前の点へ戻す。
    pub fn inverse(&self, point: [f64; 3]) -> [f64; 3] {
        self.about_pivot(&transpose(&self.matrix()), point)
    }

    fn about_pivot(&self, matrix: &Matrix3, point: [f64; 3]) -> [f64; 3] {
        let local = std::array::from_fn(|axis| point[axis] - self.pivot[axis]);
        let moved = apply(matrix, local);
        std::array::from_fn(|axis| moved[axis] + self.pivot[axis])
    }

    /// 回す前のboxの8頂点を回した外接box。
    fn bound(&self, low: [f64; 3], high: [f64; 3]) -> ([f64; 3], [f64; 3]) {
        let matrix = self.matrix();
        let mut out = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for corner in 0..8 {
            let point = std::array::from_fn(|axis| {
                if corner & (1 << axis) == 0 {
                    low[axis]
                } else {
                    high[axis]
                }
            });
            for (axis, value) in self.about_pivot(&matrix, point).into_iter().enumerate() {
                out.0[axis] = out.0[axis].min(value);
                out.1[axis] = out.1[axis].max(value);
            }
        }
        out
    }
}

impl Feature {
    /// 置いた形状の軸平行境界box。回した形状では、回す前のAABBの8頂点を回した外接boxとする。
    pub fn aabb(&self) -> ([f64; 3], [f64; 3]) {
        let (low, high) = self.shape.aabb();
        match &self.rotation {
            None => (low, high),
            Some(rotation) => rotation.bound(low, high),
        }
    }

    /// 置いた形状が点を含むか。回した形状では点を回す前の座標へ戻して判定する。
    pub fn contains(&self, point: [f64; 3]) -> bool {
        match &self.rotation {
            None => self.shape.contains(point),
            Some(rotation) => self.shape.contains(rotation.inverse(point)),
        }
    }

    /// 回していないboxならその範囲。snap fitの梁やコネクタの開口のように、軸平行の面を前提に
    /// 寸法を読む参照先に使う。
    pub fn axis_aligned_box(&self) -> Option<([f64; 3], [f64; 3])> {
        match (&self.shape, &self.rotation) {
            (Shape::Box { min, max }, None) => Some((*min, *max)),
            _ => None,
        }
    }

    fn validate(&self) -> Result<(), String> {
        self.shape.validate()?;
        if let Some(rotation) = &self.rotation {
            rotation.validate()?;
            let (low, high) = self.aabb();
            for axis in 0..3 {
                finite_coordinate(low[axis])?;
                finite_coordinate(high[axis])?;
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Part {
    pub id: String,
    pub features: Vec<Feature>,
    /// `materials`のid。材料に依存する検査 (snap fit) を持つ部品では、これか採用した
    /// 製造案の`material`が必要である。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    /// 製造案。1つ以上を持つ。
    pub manufacturing: Vec<ManufacturingPlan>,
    /// 出力の可否を決める製造案のid。
    pub adopted: String,
}

impl Part {
    /// 採用した製造案。検証済みのモデルでは必ず存在する。
    pub fn adopted_plan(&self) -> Option<&ManufacturingPlan> {
        self.manufacturing
            .iter()
            .find(|plan| plan.id == self.adopted)
    }

    /// 材料に依存する検査で使う材料のid。採用した製造案の材料を部品の材料より優先する。
    pub fn material_id(&self) -> Option<&String> {
        self.adopted_plan()
            .and_then(|plan| plan.material.as_ref())
            .or(self.material.as_ref())
    }

    /// 付加形状を含むAABB。cutは範囲を広げないため対象にしない。
    pub fn bounds(&self) -> Option<([f64; 3], [f64; 3])> {
        let mut result: Option<([f64; 3], [f64; 3])> = None;
        for feature in self
            .features
            .iter()
            .filter(|f| f.operation == Operation::Add)
        {
            let (low, high) = feature.aabb();
            result = Some(match result {
                None => (low, high),
                Some((current_low, current_high)) => {
                    let mut merged = (current_low, current_high);
                    for axis in 0..3 {
                        merged.0[axis] = merged.0[axis].min(low[axis]);
                        merged.1[axis] = merged.1[axis].max(high[axis]);
                    }
                    merged
                }
            });
        }
        result
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Keepout {
    pub id: String,
    pub shape: Shape,
    pub clearance_mm: Clearance,
    /// 取り付けられている部品。分解stepでその部品と一緒に動き、以降の状態から除かれる。
    /// 省略した場合は外部に固定され、最後まで残る。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub attached_to: Option<String>,
}

/// 経路区間の移動量を数値以外で指定する語。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DistanceKeyword {
    /// 残っている部品のAABBの外まで動かす。
    Exit,
}

/// 経路区間の移動量。数値はmm。
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Distance {
    Millimetres(f64),
    Keyword(DistanceKeyword),
}

/// 軸平行の直線区間。
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Move {
    pub direction: Direction,
    pub distance_mm: Distance,
}

/// 分解の1手順。partsを一体として経路に沿って動かし、以降の状態から除く。
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Step {
    pub id: String,
    pub parts: Vec<String>,
    pub path: Vec<Move>,
    /// assemblyの値をこのstepだけ上書きする。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fit_clearance_mm: Option<f64>,
}

/// IRに記述した部品位置を組立完了の状態とし、stepsを順に実行して分解する。
/// 組立順序は分解の逆とする。どのstepにも現れない部品は最後まで残る。
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Assembly {
    /// 移動方向に垂直な向きに要求する隙間。単位はmm。0は硬い干渉だけを見る。
    #[serde(default)]
    pub fit_clearance_mm: f64,
    #[serde(default)]
    pub steps: Vec<Step>,
}

fn fit_clearance(value: f64, owner: &str) -> Result<(), String> {
    if !value.is_finite() || !(0.0..=MAX_FIT_CLEARANCE_MM).contains(&value) {
        return Err(format!(
            "{owner}: fit_clearance_mm must be finite and in [0, {MAX_FIT_CLEARANCE_MM}]"
        ));
    }
    Ok(())
}

impl Assembly {
    fn validate(&self, part_ids: &BTreeSet<&String>) -> Result<(), String> {
        fit_clearance(self.fit_clearance_mm, "assembly")?;
        if self.steps.len() > MAX_STEPS {
            return Err(format!(
                "at most {MAX_STEPS} disassembly steps are supported"
            ));
        }
        let mut step_ids = BTreeSet::new();
        let mut removed = BTreeSet::new();
        for step in &self.steps {
            if !identifier(&step.id) || !step_ids.insert(&step.id) {
                return Err(format!("invalid or duplicate step id: {}", step.id));
            }
            if let Some(value) = step.fit_clearance_mm {
                fit_clearance(value, &step.id)?;
            }
            if step.parts.is_empty() {
                return Err(format!("step {} moves no parts", step.id));
            }
            for part in &step.parts {
                if !part_ids.contains(part) {
                    return Err(format!("step {} refers to unknown part {part}", step.id));
                }
                // 取り除いた部品は以降の状態に無い。同じstep内の重複も同じ扱いとする。
                if !removed.insert(part) {
                    return Err(format!(
                        "step {} moves part {part} that is already removed",
                        step.id
                    ));
                }
            }
            if step.path.is_empty() || step.path.len() > MAX_SEGMENTS {
                return Err(format!(
                    "step {} requires 1..{MAX_SEGMENTS} path segments",
                    step.id
                ));
            }
            let last = step.path.len() - 1;
            for (index, segment) in step.path.iter().enumerate() {
                segment
                    .distance_mm
                    .validate()
                    .map_err(|e| format!("step {} segment {index}: {e}", step.id))?;
                // 外へ出た後に続く区間は意味を持たない。
                if index != last && segment.distance_mm == EXIT {
                    return Err(format!(
                        "step {} segment {index}: exit is allowed only on the last segment",
                        step.id
                    ));
                }
            }
        }
        Ok(())
    }
}

const EXIT: Distance = Distance::Keyword(DistanceKeyword::Exit);

impl Distance {
    fn validate(self) -> Result<(), String> {
        match self {
            Self::Millimetres(value)
                if !value.is_finite() || value <= 0.0 || value > 2.0 * COORDINATE_LIMIT_MM =>
            {
                Err("distance_mm must be positive and finite".into())
            }
            _ => Ok(()),
        }
    }
}

/// 工具・ケーブル・コネクタ、またはkeepoutを取り出す際に通る領域。
///
/// 形状は`shape`で直接与えるか、`keepout`を参照してそのclearance込みのboxを使う。
/// `after_step`を与えるとそのstepを終えた状態で評価し、取り外した部品は障害物に
/// ならない。省略すると組立完了の状態で評価する。形状は工具などの包絡であり、
/// 指の入る余地などの余裕を含める。
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sweep {
    pub id: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shape: Option<Shape>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub keepout: Option<String>,
    pub direction: Direction,
    pub distance_mm: Distance,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub after_step: Option<String>,
}

impl Sweep {
    fn validate(
        &self,
        keepout_ids: &BTreeSet<&String>,
        step_ids: &BTreeSet<&String>,
    ) -> Result<(), String> {
        match (&self.shape, &self.keepout) {
            (Some(Shape::Fillet { .. } | Shape::Chamfer { .. }), None) => {
                return Err(format!(
                    "sweep {}: shape must be a box or a cylinder",
                    self.id
                ));
            }
            (Some(shape), None) => shape
                .validate()
                .map_err(|e| format!("sweep {}: {e}", self.id))?,
            (None, Some(keepout)) => {
                if !keepout_ids.contains(keepout) {
                    return Err(format!(
                        "sweep {} refers to unknown keepout {keepout}",
                        self.id
                    ));
                }
            }
            _ => {
                return Err(format!(
                    "sweep {} requires exactly one of shape and keepout",
                    self.id
                ));
            }
        }
        if let Some(step) = &self.after_step
            && !step_ids.contains(step)
        {
            return Err(format!("sweep {} refers to unknown step {step}", self.id));
        }
        self.distance_mm
            .validate()
            .map_err(|e| format!("sweep {}: {e}", self.id))
    }
}

/// ネジの寸法。値は利用者が与える。
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Screw {
    /// 頭の座面から先端までの長さ。
    pub length_mm: f64,
    /// ねじ部の外径。
    pub major_mm: f64,
    /// 頭の外径。
    pub head_mm: f64,
}

/// 受け側でネジを保持する方式。
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Anchor {
    /// 印刷した下穴へ直接ねじ込む。
    SelfTapping { pilot_mm: f64 },
    /// 熱圧入インサート。受け側の境目と面一に埋まる。
    Insert { hole_mm: f64, length_mm: f64 },
}

/// ネジ固定。clampの部品をbaseの部品へ締める。
///
/// directionは締め込む向き (頭から先端へ)、centerは軸に垂直な面上の座標、
/// seat_mmは頭が当たる面、joint_mmはclampとbaseの境目の軸方向の座標である。
/// clampが空の場合、締める対象は部品として記述されていない (基板など)。
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fastener {
    pub id: String,
    pub base: String,
    pub clamp: Vec<String>,
    pub direction: Direction,
    pub center: [f64; 2],
    pub seat_mm: f64,
    pub joint_mm: f64,
    pub screw: Screw,
    /// clampに開ける貫通穴の径。頭の座面の内径になる。
    pub through_mm: f64,
    pub anchor: Anchor,
    pub min_engagement_mm: f64,
    pub min_boss_wall_mm: f64,
    /// ネジを外す状態。省略するとネジは外さない。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub release: Option<Release>,
    /// ネジで締めているkeepout (基板など部品として記述しない物)。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub clamp_keepouts: Vec<String>,
}

/// ネジを外す状態。`after_step`を終えた状態で外し、省略すると組立完了の状態で外す。
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Release {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub after_step: Option<String>,
}

fn positive_length(value: f64, name: &str, owner: &str) -> Result<(), String> {
    if !value.is_finite() || value <= 0.0 || value > COORDINATE_LIMIT_MM {
        return Err(format!("{owner}: {name} must be positive and finite"));
    }
    Ok(())
}

impl Fastener {
    fn validate(&self, part_ids: &BTreeSet<&String>) -> Result<(), String> {
        if !part_ids.contains(&self.base) {
            return Err(format!(
                "fastener {} refers to unknown base part {}",
                self.id, self.base
            ));
        }
        let mut clamps = BTreeSet::new();
        for part in &self.clamp {
            if !part_ids.contains(part) || part == &self.base || !clamps.insert(part) {
                return Err(format!(
                    "fastener {} has an invalid clamp part {part}",
                    self.id
                ));
            }
        }
        for value in [self.center[0], self.center[1], self.seat_mm, self.joint_mm] {
            finite_coordinate(value).map_err(|e| format!("fastener {}: {e}", self.id))?;
        }
        let screw = &self.screw;
        for (name, value) in [
            ("length_mm", screw.length_mm),
            ("major_mm", screw.major_mm),
            ("head_mm", screw.head_mm),
            ("through_mm", self.through_mm),
            ("min_engagement_mm", self.min_engagement_mm),
            ("min_boss_wall_mm", self.min_boss_wall_mm),
        ] {
            positive_length(value, name, &format!("fastener {}", self.id))?;
        }
        if self.through_mm < screw.major_mm || screw.head_mm <= self.through_mm {
            return Err(format!(
                "fastener {}: requires major_mm <= through_mm < head_mm",
                self.id
            ));
        }
        match self.anchor {
            Anchor::SelfTapping { pilot_mm } => {
                positive_length(pilot_mm, "pilot_mm", &format!("fastener {}", self.id))?;
                if pilot_mm >= screw.major_mm {
                    return Err(format!(
                        "fastener {}: pilot_mm must be below major_mm",
                        self.id
                    ));
                }
            }
            Anchor::Insert { hole_mm, length_mm } => {
                positive_length(hole_mm, "hole_mm", &format!("fastener {}", self.id))?;
                positive_length(length_mm, "length_mm", &format!("fastener {}", self.id))?;
                if hole_mm <= screw.major_mm {
                    return Err(format!(
                        "fastener {}: insert hole_mm must exceed major_mm",
                        self.id
                    ));
                }
            }
        }
        // 締め込む向きに見て、頭の座面が境目より手前にある。clampがあれば厚みは正。
        let sign = if self.direction.is_positive() {
            1.0
        } else {
            -1.0
        };
        let thickness = sign * (self.joint_mm - self.seat_mm);
        if thickness < 0.0 || (!self.clamp.is_empty() && thickness == 0.0) {
            return Err(format!(
                "fastener {}: joint_mm must lie beyond seat_mm along the direction",
                self.id
            ));
        }
        Ok(())
    }
}

/// 材料。値は利用者が与え、sourceに出典を書く。
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Material {
    pub id: String,
    pub name: String,
    pub source: String,
    /// 曲げの許容ひずみ (無次元)。snap fitを持つ部品の材料では必須。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub allowable_strain: Option<f64>,
    /// 等方性の弾性定数。強度の解析では必須。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub elastic: Option<Elastic>,
    /// 層内の許容応力 (von Mises相当応力と比べる)。強度の解析では必須。単位はMPa。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub allowable_stress_mpa: Option<f64>,
    /// 層間の許容応力 (積層方向の垂直応力の引張と比べる)。積層する製造法の部品の強度の
    /// 解析では必須。単位はMPa。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub interlayer_allowable_stress_mpa: Option<f64>,
    /// 熱伝導率。熱の解析では必須。単位はW/(m·K)。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thermal_conductivity_w_per_mk: Option<f64>,
    /// 密度。自重・加速度荷重、固有振動数、重心・転倒安定性の解析では必須。単位はkg/m³。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub density_kg_per_m3: Option<f64>,
    /// 線膨張係数。熱膨張・熱応力の連成解析では必須。単位は1/K (1/°C)。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thermal_expansion_per_k: Option<f64>,
}

/// 等方性の弾性定数。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Elastic {
    /// ヤング率。単位はMPa。
    pub youngs_modulus_mpa: f64,
    /// ポアソン比。
    pub poisson_ratio: f64,
}

impl Material {
    fn validate(&self) -> Result<(), String> {
        for (name, value) in [("name", &self.name), ("source", &self.source)] {
            if value.trim().is_empty() || value.len() > 256 {
                return Err(format!(
                    "material {}: {name} must be 1 to 256 bytes",
                    self.id
                ));
            }
        }
        if let Some(strain) = self.allowable_strain
            && (!strain.is_finite() || strain <= 0.0 || strain >= 1.0)
        {
            return Err(format!(
                "material {}: allowable_strain must be in (0, 1)",
                self.id
            ));
        }
        if let Some(elastic) = &self.elastic {
            if !elastic.youngs_modulus_mpa.is_finite()
                || !(1e-3..=1e7).contains(&elastic.youngs_modulus_mpa)
            {
                return Err(format!(
                    "material {}: youngs_modulus_mpa must be in [0.001, 1e7]",
                    self.id
                ));
            }
            if !elastic.poisson_ratio.is_finite() || !(0.0..0.5).contains(&elastic.poisson_ratio) {
                return Err(format!(
                    "material {}: poisson_ratio must be in [0, 0.5)",
                    self.id
                ));
            }
        }
        for (name, value) in [
            ("allowable_stress_mpa", self.allowable_stress_mpa),
            (
                "interlayer_allowable_stress_mpa",
                self.interlayer_allowable_stress_mpa,
            ),
            (
                "thermal_conductivity_w_per_mk",
                self.thermal_conductivity_w_per_mk,
            ),
            ("density_kg_per_m3", self.density_kg_per_m3),
        ] {
            if let Some(value) = value
                && (!value.is_finite() || value <= 0.0 || value > 1e6)
            {
                return Err(format!(
                    "material {}: {name} must be positive and at most 1e6",
                    self.id
                ));
            }
        }
        if let Some(alpha) = self.thermal_expansion_per_k
            && (!alpha.is_finite() || alpha <= 0.0 || alpha > 0.1)
        {
            return Err(format!(
                "material {}: thermal_expansion_per_k must be in (0, 0.1]",
                self.id
            ));
        }
        Ok(())
    }
}

/// 製造法と、その特性。値は利用者が出典とともに与え、根拠のない既定値を持たない。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Process {
    /// 熱溶解積層。
    Fdm {
        /// 最終形状に要求する最小肉厚。単位はmm。
        min_wall_mm: f64,
        /// 支持なしで許す、積層方向に対する最大傾斜角。単位は度。
        overhang_angle_deg: f64,
        /// 両端が支持された未支持区間の許容長。単位はmm。
        bridge_max_mm: f64,
        /// サポート材の推定体積の、部品体積に対する許容上限比。省略すると上限を課さない。
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_support_ratio: Option<f64>,
        /// サポート材を除去するために外部から到達すべき通路の最小幅。省略すると到達性を課さない。単位はmm。
        #[serde(default, skip_serializing_if = "Option::is_none")]
        min_support_access_mm: Option<f64>,
        /// 造形板に接する最下層に要求する最小密着面積。省略すると下限を課さない。単位はmm²。
        #[serde(default, skip_serializing_if = "Option::is_none")]
        min_bed_area_mm2: Option<f64>,
    },
    /// 光造形 (SLA/MSLA)。層は造形板から積層方向へ積み、各層は槽の底で硬化する。
    Resin {
        min_wall_mm: f64,
        overhang_angle_deg: f64,
        bridge_max_mm: f64,
        /// 未硬化樹脂を排出する通路に要求する最小幅。単位はmm。
        min_drain_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_support_ratio: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        min_support_access_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        min_bed_area_mm2: Option<f64>,
    },
    /// 3軸の切削。工具は平端の円柱とし、製造案の`orientation.up`の側から`-up`へ下ろす。
    Milling {
        min_wall_mm: f64,
        /// 工具の直径。内角に残る丸みの半径と、工具が入れる溝の幅を決める。単位はmm。
        tool_diameter_mm: f64,
        /// 素材の上面から工具の先端まで届く深さ。単位はmm。
        tool_length_mm: f64,
        /// `orientation`に加える段取り。段取りごとに工具を下ろす向きを変える。
        #[serde(default)]
        additional_setups: Vec<Orientation>,
    },
    /// 2枚型の射出成形。型は製造案の`orientation.up`の向きと逆向きに開く。
    Molding {
        min_wall_mm: f64,
        /// 許す最大の肉厚。厚肉部はひけと空洞の原因となる。単位はmm。
        max_wall_mm: f64,
    },
}

/// 1つの切削案が持てる段取りの上限。軸平行の向きは6通りである。
const MAX_SETUPS: usize = 6;
/// snap fitの梁の長さ方向と積層方向の間に要求する角度。これより積層方向に近い梁は、
/// 根元の曲げ応力が層間を引き離す向きに主に掛かる。
const SNAP_LAYER_MIN_ANGLE_DEG: f64 = 45.0;

impl Process {
    pub fn min_wall_mm(&self) -> f64 {
        match self {
            Self::Fdm { min_wall_mm, .. }
            | Self::Resin { min_wall_mm, .. }
            | Self::Milling { min_wall_mm, .. }
            | Self::Molding { min_wall_mm, .. } => *min_wall_mm,
        }
    }

    /// 支持なしで許す傾斜とbridgeの長さ。積層しない製造法ではNone。
    pub fn layering(&self) -> Option<(f64, f64)> {
        match self {
            Self::Fdm {
                overhang_angle_deg,
                bridge_max_mm,
                ..
            }
            | Self::Resin {
                overhang_angle_deg,
                bridge_max_mm,
                ..
            } => Some((*overhang_angle_deg, *bridge_max_mm)),
            Self::Milling { .. } | Self::Molding { .. } => None,
        }
    }

    /// UV樹脂の排出路の最小幅。他の製造法ではNone。
    pub fn min_drain_mm(&self) -> Option<f64> {
        match self {
            Self::Resin { min_drain_mm, .. } => Some(*min_drain_mm),
            _ => None,
        }
    }

    /// 積層造形の実現性制約 `(max_support_ratio, min_support_access_mm, min_bed_area_mm2)`。
    /// いずれも指定されていない場合、または積層造形以外ではNone。
    pub fn print_feasibility(&self) -> Option<(Option<f64>, Option<f64>, Option<f64>)> {
        match self {
            Self::Fdm {
                max_support_ratio,
                min_support_access_mm,
                min_bed_area_mm2,
                ..
            }
            | Self::Resin {
                max_support_ratio,
                min_support_access_mm,
                min_bed_area_mm2,
                ..
            } if max_support_ratio.is_some()
                || min_support_access_mm.is_some()
                || min_bed_area_mm2.is_some() =>
            {
                Some((
                    *max_support_ratio,
                    *min_support_access_mm,
                    *min_bed_area_mm2,
                ))
            }
            _ => None,
        }
    }

    /// 製造法の名前。checkのmessageに使う。
    pub fn name(&self) -> &'static str {
        match self {
            Self::Fdm { .. } => "fdm",
            Self::Resin { .. } => "resin",
            Self::Milling { .. } => "milling",
            Self::Molding { .. } => "molding",
        }
    }

    fn validate(&self, owner: &str) -> Result<(), String> {
        let mut lengths = vec![("min_wall_mm", self.min_wall_mm())];
        match self {
            Self::Resin { min_drain_mm, .. } => lengths.push(("min_drain_mm", *min_drain_mm)),
            Self::Milling {
                tool_diameter_mm,
                tool_length_mm,
                ..
            } => {
                lengths.push(("tool_diameter_mm", *tool_diameter_mm));
                lengths.push(("tool_length_mm", *tool_length_mm));
            }
            Self::Molding { max_wall_mm, .. } => lengths.push(("max_wall_mm", *max_wall_mm)),
            Self::Fdm { .. } => {}
        }
        for (name, value) in lengths {
            if !value.is_finite() || !(0.01..=1000.0).contains(&value) {
                return Err(format!(
                    "{owner}: {name} must be finite and in [0.01, 1000]"
                ));
            }
        }
        if let Some((overhang, bridge)) = self.layering() {
            if !overhang.is_finite() || !(0.0..=89.0).contains(&overhang) {
                return Err(format!(
                    "{owner}: overhang_angle_deg must be finite and in [0, 89]"
                ));
            }
            if !bridge.is_finite() || !(0.0..=1000.0).contains(&bridge) {
                return Err(format!(
                    "{owner}: bridge_max_mm must be finite and in [0, 1000]"
                ));
            }
        }
        if let Some((max_ratio, min_access, min_bed)) = self.print_feasibility() {
            if let Some(ratio) = max_ratio
                && (!ratio.is_finite() || !(0.0..=10.0).contains(&ratio))
            {
                return Err(format!(
                    "{owner}: max_support_ratio must be finite and in [0, 10]"
                ));
            }
            if let Some(access) = min_access
                && (!access.is_finite() || !(0.01..=1000.0).contains(&access))
            {
                return Err(format!(
                    "{owner}: min_support_access_mm must be finite and in [0.01, 1000]"
                ));
            }
            if let Some(bed) = min_bed
                && (!bed.is_finite() || bed <= 0.0 || bed > 1e8)
            {
                return Err(format!(
                    "{owner}: min_bed_area_mm2 must be finite and in (0, 1e8]"
                ));
            }
        }
        if let Self::Molding {
            min_wall_mm,
            max_wall_mm,
        } = self
            && max_wall_mm <= min_wall_mm
        {
            return Err(format!(
                "{owner}: max_wall_mm must be greater than min_wall_mm"
            ));
        }
        Ok(())
    }
}

/// 製造時の姿勢。組立状態の座標から製造機の座標への回転を表す。
///
/// `up`は製造機の+Z (積層方向、工具を下ろす側、型を開く軸) に向ける組立座標の方向、
/// `turn_deg`はそのあと製造機の+Z周りに回す角度 (0以上360未満)、`tilt_deg`はさらに
/// 製造機のX軸周りに傾ける角度 (0〜90) である。`tilt_deg`が0なら製造機の+Zは`up`と一致し、
/// `turn_deg`は検査の結果を変えない。傾けた姿勢では、部品を製造機の座標で格子化し直す。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Orientation {
    pub up: Direction,
    #[serde(default)]
    pub turn_deg: f64,
    #[serde(default)]
    pub tilt_deg: f64,
}

/// 3×3の回転行列。行優先で、`m[i][j]`はi行j列である。
pub type Matrix3 = [[f64; 3]; 3];

fn multiply(a: &Matrix3, b: &Matrix3) -> Matrix3 {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}

/// 行列とベクトルの積。
pub fn apply(m: &Matrix3, v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| (0..3).map(|k| m[i][k] * v[k]).sum())
}

/// 転置。回転行列では逆行列である。
pub fn transpose(m: &Matrix3) -> Matrix3 {
    std::array::from_fn(|i| std::array::from_fn(|j| m[j][i]))
}

impl Orientation {
    /// `up`だけの姿勢。
    pub fn facing(up: Direction) -> Self {
        Self {
            up,
            turn_deg: 0.0,
            tilt_deg: 0.0,
        }
    }

    /// 傾けた姿勢か。傾けた姿勢では製造機の+Zが組立座標の軸と一致しない。
    pub fn is_tilted(&self) -> bool {
        self.tilt_deg != 0.0
    }

    /// 組立座標から製造機の座標への回転。`up`を+Zへ向け、+Z周りに`turn_deg`、X軸周りに
    /// `tilt_deg`回す。
    pub fn rotation(&self) -> Matrix3 {
        // upを+Zへ移す、行列式1の軸の置換。
        let to_up: Matrix3 = match self.up {
            Direction::PlusZ => [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
            Direction::MinusZ => [[1., 0., 0.], [0., -1., 0.], [0., 0., -1.]],
            Direction::PlusX => [[0., 0., -1.], [0., 1., 0.], [1., 0., 0.]],
            Direction::MinusX => [[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]],
            Direction::PlusY => [[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]],
            Direction::MinusY => [[1., 0., 0.], [0., 0., 1.], [0., -1., 0.]],
        };
        let (st, ct) = self.turn_deg.to_radians().sin_cos();
        let turn: Matrix3 = [[ct, -st, 0.], [st, ct, 0.], [0., 0., 1.]];
        let (sa, ca) = self.tilt_deg.to_radians().sin_cos();
        let tilt: Matrix3 = [[1., 0., 0.], [0., ca, -sa], [0., sa, ca]];
        multiply(&tilt, &multiply(&turn, &to_up))
    }

    /// 製造機の+Zに向く組立座標の単位ベクトル。積層方向、工具を下ろす側、型を開く軸である。
    pub fn build_vector(&self) -> [f64; 3] {
        self.rotation()[2]
    }

    fn validate(&self, owner: &str) -> Result<(), String> {
        if !self.turn_deg.is_finite() || !(0.0..360.0).contains(&self.turn_deg) {
            return Err(format!("{owner}: turn_deg must be finite and in [0, 360)"));
        }
        if !self.tilt_deg.is_finite() || !(0.0..=90.0).contains(&self.tilt_deg) {
            return Err(format!("{owner}: tilt_deg must be finite and in [0, 90]"));
        }
        Ok(())
    }
}

impl std::fmt::Display for Orientation {
    /// checkのmessageに書く姿勢。傾けない姿勢は`up`だけを書く。
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.is_tilted() {
            write!(
                formatter,
                "{} turned {}° and tilted {}°",
                self.up, self.turn_deg, self.tilt_deg
            )
        } else {
            write!(formatter, "{}", self.up)
        }
    }
}

/// 1つの製造案。製造法と特性、材料、姿勢の組である。
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ManufacturingPlan {
    pub id: String,
    /// `materials`のid。省略すると部品の`material`を使う。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    pub process: Process,
    pub orientation: Orientation,
    /// 特性の値の出典。
    pub source: String,
}

impl ManufacturingPlan {
    /// 値域を確かめる。IRの検証と外部形状の評価が共有する。
    pub fn validate(&self) -> Result<(), String> {
        let owner = format!("manufacturing plan {}", self.id);
        if !identifier(&self.id) {
            return Err(format!("invalid manufacturing plan id: {}", self.id));
        }
        if self.source.trim().is_empty() || self.source.len() > 256 {
            return Err(format!(
                "{owner}: source must be non-empty and at most 256 bytes"
            ));
        }
        for orientation in self.setups() {
            orientation.validate(&owner)?;
        }
        if let Process::Milling {
            additional_setups, ..
        } = &self.process
        {
            // 斜めの段取り (3+2軸) は扱わない。段取りごとの格子の削り残しを合成する必要がある。
            if self.setups().any(Orientation::is_tilted) {
                return Err(format!(
                    "{owner}: milling setups cannot be tilted; tilt_deg must be 0"
                ));
            }
            if additional_setups.len() >= MAX_SETUPS {
                return Err(format!(
                    "{owner}: at most {} additional setups",
                    MAX_SETUPS - 1
                ));
            }
            // 3軸の工具は軸対称であり、同じ向きの段取りは届く範囲を変えない。
            let mut seen = Vec::new();
            for orientation in self.setups() {
                if seen.contains(&orientation.up) {
                    return Err(format!(
                        "{owner}: setups must face different directions; {} repeats",
                        orientation.up
                    ));
                }
                seen.push(orientation.up);
            }
        }
        self.process.validate(&owner)
    }

    /// 段取りの姿勢。切削は`orientation`と`additional_setups`、他の製造法は`orientation`だけである。
    pub fn setups(&self) -> impl Iterator<Item = &Orientation> {
        let additional: &[Orientation] = match &self.process {
            Process::Milling {
                additional_setups, ..
            } => additional_setups,
            _ => &[],
        };
        std::iter::once(&self.orientation).chain(additional.iter())
    }
}

/// 矩形断面の片持ち梁によるsnap fit。
///
/// `beam`と`hook`は`part`のadd boxのfeatureである。`length_direction`は梁の根元から
/// 先端への向き、`deflection`は外すときにフックが動く向きで、`deflection_mm`だけ
/// たわませると外れる。`step`は`part`か`mate`の一方を動かし、この結合を外す分解stepである。
///
/// `hook_features`は、フックの直方体に接し、フックと一緒にたわむ`part`のadd featureである。
/// 差し込み側の斜面や、造形で下を向く面を45°にする面取りに使う。梁の寸法とひずみは
/// `beam`と`hook`の直方体だけから求める。
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SnapFit {
    pub id: String,
    pub part: String,
    pub beam: String,
    pub hook: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub hook_features: Vec<String>,
    pub length_direction: Direction,
    pub deflection: Direction,
    pub deflection_mm: f64,
    pub mate: String,
    pub step: String,
}

/// 梁の寸法。ひずみの計算に使う。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeamGeometry {
    /// 根元からフックの根元側の端までの長さ。荷重点を最も根元側に置くため保守側になる。
    pub arm_mm: f64,
    /// たわむ向きの厚み。
    pub thickness_mm: f64,
    /// 長さとたわみの両方に垂直な幅。
    pub width_mm: f64,
}

fn box_bounds(part: &Part, feature_id: &str) -> Option<([f64; 3], [f64; 3])> {
    part.features
        .iter()
        .find(|f| f.id == feature_id && f.operation == Operation::Add)
        .and_then(Feature::axis_aligned_box)
}

impl SnapFit {
    /// 梁の寸法。featureが見つからないか、フックが梁の範囲に収まらない場合はNone。
    pub fn geometry(&self, part: &Part) -> Option<BeamGeometry> {
        let (beam_min, beam_max) = box_bounds(part, &self.beam)?;
        let (hook_min, hook_max) = box_bounds(part, &self.hook)?;
        let along = self.length_direction.axis().index();
        let across = self.deflection.axis().index();
        let width = 3 - along - across;
        let (root, hook_edge) = if self.length_direction.is_positive() {
            (beam_min[along], hook_min[along])
        } else {
            (beam_max[along], hook_max[along])
        };
        // フックは梁の長さの範囲にあり、梁に接するか重なる。
        let within = hook_min[along] >= beam_min[along] && hook_max[along] <= beam_max[along];
        let touches = (0..3).all(|i| hook_min[i] <= beam_max[i] && hook_max[i] >= beam_min[i]);
        let arm = (hook_edge - root).abs();
        (within && touches && arm > 0.0).then_some(BeamGeometry {
            arm_mm: arm,
            thickness_mm: beam_max[across] - beam_min[across],
            width_mm: beam_max[width] - beam_min[width],
        })
    }

    /// `hook_features`はフックの直方体に接する、梁とフック以外のadd featureで、重複しない。
    fn validate_hook_features(&self, part: &Part) -> Result<(), String> {
        let id = &self.id;
        if self.hook_features.len() > MAX_HOOK_FEATURES {
            return Err(format!(
                "snap fit {id}: at most {MAX_HOOK_FEATURES} hook features are supported"
            ));
        }
        let Some((hook_min, hook_max)) = box_bounds(part, &self.hook) else {
            return Ok(());
        };
        let mut seen = BTreeSet::new();
        for feature_id in &self.hook_features {
            if feature_id == &self.beam || feature_id == &self.hook || !seen.insert(feature_id) {
                return Err(format!(
                    "snap fit {id}: hook feature {feature_id} repeats the beam, the hook or another hook feature"
                ));
            }
            let feature = part
                .features
                .iter()
                .find(|f| &f.id == feature_id && f.operation == Operation::Add)
                .ok_or_else(|| {
                    format!(
                        "snap fit {id}: hook feature {feature_id} is not an add feature of part {}",
                        self.part
                    )
                })?;
            let (low, high) = feature.aabb();
            let touches =
                (0..3).all(|i| low[i] <= hook_max[i] + 1e-9 && high[i] >= hook_min[i] - 1e-9);
            if !touches {
                return Err(format!(
                    "snap fit {id}: hook feature {feature_id} does not touch the hook"
                ));
            }
        }
        Ok(())
    }

    /// 先端荷重を受ける一様矩形断面の片持ち梁の根元表面ひずみ。
    ///
    /// たわみ δ = F·L³/(3·E·I) と曲げ応力 σ = F·L·(t/2)/I から ε = σ/E = 3·t·δ/(2·L²)。
    pub fn strain(&self, geometry: BeamGeometry) -> f64 {
        1.5 * geometry.thickness_mm * self.deflection_mm / geometry.arm_mm.powi(2)
    }

    fn validate(
        &self,
        parts: &BTreeMap<&String, &Part>,
        materials: &BTreeMap<&String, &Material>,
        steps: &[Step],
    ) -> Result<(), String> {
        let id = &self.id;
        let part = parts
            .get(&self.part)
            .ok_or_else(|| format!("snap fit {id} refers to unknown part {}", self.part))?;
        let strain = part
            .material_id()
            .and_then(|m| materials.get(m))
            .and_then(|m| m.allowable_strain);
        if strain.is_none() {
            return Err(format!(
                "snap fit {id}: part {} needs a material with allowable_strain",
                self.part
            ));
        }
        if self.beam == self.hook
            || box_bounds(part, &self.beam).is_none()
            || box_bounds(part, &self.hook).is_none()
        {
            return Err(format!(
                "snap fit {id}: beam and hook must be distinct unrotated add boxes of part {}",
                self.part
            ));
        }
        if self.length_direction.axis() == self.deflection.axis() {
            return Err(format!(
                "snap fit {id}: deflection must be perpendicular to the length"
            ));
        }
        self.validate_hook_features(part)?;
        positive_length(
            self.deflection_mm,
            "deflection_mm",
            &format!("snap fit {id}"),
        )?;
        if self.geometry(part).is_none() {
            return Err(format!(
                "snap fit {id}: the hook must lie along the beam, away from its root"
            ));
        }
        if !parts.contains_key(&self.mate) || self.mate == self.part {
            return Err(format!("snap fit {id} has an invalid mate {}", self.mate));
        }
        let index = steps
            .iter()
            .position(|s| s.id == self.step)
            .ok_or_else(|| format!("snap fit {id} refers to unknown step {}", self.step))?;
        // 先のstepで取り外した部品は、この結合を外すstepの時点で残っていない。
        for earlier in &steps[..index] {
            for removed in [&self.part, &self.mate] {
                if earlier.parts.contains(removed) {
                    return Err(format!(
                        "snap fit {id}: {removed} is removed by step {} before step {}",
                        earlier.id, self.step
                    ));
                }
            }
        }
        let step = &steps[index];
        let moves_part = step.parts.contains(&self.part);
        let moves_mate = step.parts.contains(&self.mate);
        if moves_part == moves_mate {
            return Err(format!(
                "snap fit {id}: step {} must move exactly one of {} and {}",
                self.step, self.part, self.mate
            ));
        }
        Ok(())
    }
}

/// プラグ外形の値の出典の種別。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SourceKind {
    /// 部品メーカーのdatasheet。referenceに品番と資料名を記す。
    Datasheet,
    /// 実物の測定。referenceに測定対象と方法を記す。
    Measured,
    /// 上記以外。referenceに根拠を記す。
    Other,
}

/// プラグ外形の値の出典。
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlugSource {
    pub kind: SourceKind,
    pub reference: String,
}

/// 筐体の壁に開けるコネクタ開口。
///
/// `opening`は`part`のcut featureで、壁を貫くbox。`sweep`はプラグを抜く掃引で、
/// 嵌合状態のプラグ外形のboxを抜く向きへ動かす。`plug_mm`は抜く向きに垂直な
/// プラグ断面の寸法で、並びは`Axis::plane`の順 (x方向に抜くなら[y, z])。開口は
/// プラグとの間に各辺で`clearance_mm`以上の隙間を持つ。値は利用者が与え、
/// 根拠を`source`に記す。
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Connector {
    pub id: String,
    pub part: String,
    pub opening: String,
    pub sweep: String,
    pub plug_mm: [f64; 2],
    pub clearance_mm: f64,
    pub source: PlugSource,
}

/// 出典の記述の上限。単位は文字。
const MAX_SOURCE_REFERENCE: usize = 500;
/// 寸法の一致とみなす差。単位はmm。
const CONNECTOR_TOLERANCE_MM: f64 = 1e-6;

impl Connector {
    /// 参照先の型と値域を確かめる。寸法の整合は`connector_fit`で判定する。
    fn validate(&self, parts: &BTreeMap<&String, &Part>, sweeps: &[Sweep]) -> Result<(), String> {
        let part = parts
            .get(&self.part)
            .ok_or_else(|| format!("connector {} refers to unknown part {}", self.id, self.part))?;
        let opening = part
            .features
            .iter()
            .find(|f| f.id == self.opening)
            .ok_or_else(|| {
                format!(
                    "connector {} refers to unknown feature {}/{}",
                    self.id, self.part, self.opening
                )
            })?;
        if opening.operation != Operation::Cut || opening.axis_aligned_box().is_none() {
            return Err(format!(
                "connector {}: opening {} must be an unrotated cut box",
                self.id, self.opening
            ));
        }
        let sweep = sweeps.iter().find(|s| s.id == self.sweep).ok_or_else(|| {
            format!(
                "connector {} refers to unknown sweep {}",
                self.id, self.sweep
            )
        })?;
        if !sweep.shape.as_ref().is_some_and(Shape::is_box) {
            return Err(format!(
                "connector {}: sweep {} must have a box shape",
                self.id, self.sweep
            ));
        }
        for value in self.plug_mm {
            if !value.is_finite() || !(MINIMUM_EXTENT_MM..=COORDINATE_LIMIT_MM).contains(&value) {
                return Err(format!(
                    "connector {}: plug_mm must be finite and at least {MINIMUM_EXTENT_MM} mm",
                    self.id
                ));
            }
        }
        if !self.clearance_mm.is_finite() || !(0.0..=1000.0).contains(&self.clearance_mm) {
            return Err(format!(
                "connector {}: clearance_mm must be finite and in [0, 1000]",
                self.id
            ));
        }
        let reference = self.source.reference.trim();
        if reference.is_empty() || reference.chars().count() > MAX_SOURCE_REFERENCE {
            return Err(format!(
                "connector {}: source reference must have 1..{MAX_SOURCE_REFERENCE} characters",
                self.id
            ));
        }
        Ok(())
    }
}

/// 可動関節の種別。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum JointKind {
    /// 軸平行のヒンジ軸周りの回転関節 (蓋、レバー、フラップ、ラッチなど)。
    Revolute {
        axis: Axis,
        /// `axis`に垂直な平面 (`Axis::plane`の順) での回転中心座標。単位はmm。
        pivot: [f64; 2],
        /// 組立姿勢 (0°) からの回転角範囲 `[min_deg, max_deg]`。0°を含む。単位は度。
        range_deg: [f64; 2],
        /// ヒンジ軸受 (ピンとナックル) が噛み合う外径の半径。指定すると両部品の軸受係合を確かめ、
        /// 動作隙間`clearance_mm`の測定から軸受接触域を除く。単位はmm。
        #[serde(default, skip_serializing_if = "Option::is_none")]
        contact_radius_mm: Option<f64>,
    },
    /// 軸平行の並進スライダ関節 (スライド蓋、ボタン、ドロワーなど)。
    Prismatic {
        direction: Direction,
        /// 組立姿勢 (0 mm) からの移動量範囲 `[min_mm, max_mm]`。0 mmを含む。単位はmm。
        range_mm: [f64; 2],
    },
}

/// 部品間の物理的な可動関節。全可動域にわたる干渉・噛み込みと動作隙間を検査する。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Joint {
    pub id: String,
    /// 可動する部品のid。
    pub part: String,
    /// 基準 (固定側) となる相手部品のid。
    pub base: String,
    pub kind: JointKind,
    /// 可動域全体で他部品および固定keepoutとの間に保つ最小動作隙間 (軸受接触域を除く)。単位はmm。
    #[serde(default)]
    pub clearance_mm: f64,
}

impl Joint {
    fn validate(&self, part_ids: &BTreeSet<&String>) -> Result<(), String> {
        let owner = format!("joint {}", self.id);
        if !part_ids.contains(&self.part) {
            return Err(format!("{owner} refers to unknown part {}", self.part));
        }
        if !part_ids.contains(&self.base) {
            return Err(format!("{owner} refers to unknown base part {}", self.base));
        }
        if self.part == self.base {
            return Err(format!("{owner}: part and base must be distinct"));
        }
        if !self.clearance_mm.is_finite()
            || !(0.0..=MAX_FIT_CLEARANCE_MM).contains(&self.clearance_mm)
        {
            return Err(format!(
                "{owner}: clearance_mm must be finite and in [0, {MAX_FIT_CLEARANCE_MM}]"
            ));
        }
        match &self.kind {
            JointKind::Revolute {
                pivot,
                range_deg,
                contact_radius_mm,
                ..
            } => {
                for value in pivot {
                    finite_coordinate(*value).map_err(|e| format!("{owner}: {e}"))?;
                }
                if range_deg.iter().any(|d| !d.is_finite())
                    || range_deg[0] < -360.0
                    || range_deg[1] > 360.0
                    || range_deg[0] >= range_deg[1]
                    || !(range_deg[0] <= 0.0 && 0.0 <= range_deg[1])
                {
                    return Err(format!(
                        "{owner}: range_deg must satisfy -360 <= min_deg < max_deg <= 360 and include 0°"
                    ));
                }
                if let Some(r) = contact_radius_mm {
                    positive_length(*r, "contact_radius_mm", &owner)?;
                }
            }
            JointKind::Prismatic { range_mm, .. } => {
                for value in range_mm {
                    finite_coordinate(*value).map_err(|e| format!("{owner}: {e}"))?;
                }
                if range_mm[0] >= range_mm[1] || !(range_mm[0] <= 0.0 && 0.0 <= range_mm[1]) {
                    return Err(format!(
                        "{owner}: range_mm must satisfy min_mm < max_mm and include 0 mm"
                    ));
                }
            }
        }
        Ok(())
    }
}

/// ストラップ穴・ランヤードラグ。紐の貫通径、引張荷重に対する縁のせん断・曲げ・純引張破断、
/// および積層方向の層間剥離を検査する。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StrapHole {
    pub id: String,
    pub part: String,
    /// 紐を通す穴の中心軸。
    pub axis: Axis,
    /// `axis`に垂直な平面 (`Axis::plane`の順) での穴の中心座標。単位はmm。
    pub center: [f64; 2],
    /// 紐を通す穴の最小要求内径。単位はmm。
    pub bore_mm: f64,
    /// `axis`方向の穴の貫通範囲 `[low, high]`。単位はmm。
    pub span: [f64; 2],
    /// ストラップが引かれる向き (`axis`に垂直)。
    pub pull_direction: Direction,
    /// ストラップに掛かる引張荷重。単位はN。
    pub pull_newtons: f64,
    /// 許容応力に対する安全率。
    pub safety_factor: f64,
}

impl StrapHole {
    fn validate(
        &self,
        parts: &BTreeMap<&String, &Part>,
        materials: &BTreeMap<&String, &Material>,
    ) -> Result<(), String> {
        let owner = format!("strap hole {}", self.id);
        let part = parts
            .get(&self.part)
            .ok_or_else(|| format!("{owner} refers to unknown part {}", self.part))?;
        for value in self.center.iter().chain(self.span.iter()) {
            finite_coordinate(*value).map_err(|e| format!("{owner}: {e}"))?;
        }
        if !self.bore_mm.is_finite() || !(0.5..=1000.0).contains(&self.bore_mm) {
            return Err(format!(
                "{owner}: bore_mm must be finite and in [0.5, 1000]"
            ));
        }
        if self.span[1] - self.span[0] < MINIMUM_EXTENT_MM {
            return Err(format!(
                "{owner}: span must be at least {MINIMUM_EXTENT_MM} mm"
            ));
        }
        if self.pull_direction.axis() == self.axis {
            return Err(format!(
                "{owner}: pull_direction must be perpendicular to hole axis"
            ));
        }
        if !self.pull_newtons.is_finite() || self.pull_newtons <= 0.0 || self.pull_newtons > 1e6 {
            return Err(format!(
                "{owner}: pull_newtons must be finite and in (0, 1e6]"
            ));
        }
        if !self.safety_factor.is_finite() || !(1.0..=100.0).contains(&self.safety_factor) {
            return Err(format!(
                "{owner}: safety_factor must be finite and in [1, 100]"
            ));
        }
        let material = part
            .material_id()
            .and_then(|id| materials.get(id))
            .ok_or_else(|| format!("{owner}: part {} has no material", part.id))?;
        if material.allowable_stress_mpa.is_none() {
            return Err(format!(
                "{owner}: material {} needs allowable_stress_mpa",
                material.id
            ));
        }
        if part
            .manufacturing
            .iter()
            .any(|plan| plan.process.layering().is_some())
            && material.interlayer_allowable_stress_mpa.is_none()
        {
            return Err(format!(
                "{owner}: material {} needs interlayer_allowable_stress_mpa for layered plans",
                material.id
            ));
        }
        Ok(())
    }
}

fn default_part_is_outer() -> bool {
    true
}

/// 製造寸法公差と温度変化 (発熱・低温) を重ね合わせた隙間・はめ合いの検証。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ToleranceFit {
    pub id: String,
    /// 検査対象の部品id。
    pub part: String,
    /// 相手部品のid。省略すると外部部品 (モータのボス、シャフト、軸受など) との嵌合とする。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mate: Option<String>,
    /// `part`が外側 (穴・受け側) か。省略すると`true`。`false`なら`part`が内側 (軸・ボス側)。
    #[serde(default = "default_part_is_outer")]
    pub part_is_outer: bool,
    /// 熱膨張が作用する公称嵌合寸法 (穴径・幅など)。単位はmm。
    pub nominal_dimension_mm: f64,
    /// 基準温度での公称隙間 (外側寸法 - 内側寸法)。単位はmm。
    pub nominal_gap_mm: f64,
    /// `part`の製造寸法公差 (±mm、0以上の値)。
    pub part_tolerance_mm: f64,
    /// 相手部品の製造寸法公差 (±mm、0以上の値)。
    pub mate_tolerance_mm: f64,
    /// 最悪条件 (Worst-Case) で要求する最小隙間 (干渉・焼き付き防止の下限)。単位はmm。
    pub min_gap_mm: f64,
    /// 最悪条件で許容する最大隙間 (ガタ・芯ずれ防止の上限)。省略すると上限を課さない。単位はmm。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_gap_mm: Option<f64>,
    /// 公称隙間を定義した基準温度。熱連成を行う場合は必須。単位は°C。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference_temperature_c: Option<f64>,
    /// 運転時の温度 (直接指定)。`thermal_case`と排他。単位は°C。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub operating_temperature_c: Option<f64>,
    /// 運転時の温度を定常熱伝導FEMから導く`analyses.thermal`のケースid。`operating_temperature_c`と排他。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thermal_case: Option<String>,
    /// `mate`を省略した外部部品の線膨張係数 (例: アルミ 23e-6 /K、鋼 12e-6 /K)。単位は1/K。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mate_thermal_expansion_per_k: Option<f64>,
    /// 公差値と線膨張係数の根拠・出典。
    pub source: String,
}

impl ToleranceFit {
    fn validate(
        &self,
        parts: &BTreeMap<&String, &Part>,
        materials: &BTreeMap<&String, &Material>,
        thermal_cases: &[ThermalCase],
    ) -> Result<(), String> {
        let owner = format!("tolerance {}", self.id);
        let part = parts
            .get(&self.part)
            .ok_or_else(|| format!("{owner} refers to unknown part {}", self.part))?;
        let mate_part = match &self.mate {
            Some(mate_id) => {
                if mate_id == &self.part {
                    return Err(format!("{owner}: part and mate must be distinct"));
                }
                if self.mate_thermal_expansion_per_k.is_some() {
                    return Err(format!(
                        "{owner}: mate_thermal_expansion_per_k is only for external mates without mate part id"
                    ));
                }
                Some(
                    *parts
                        .get(mate_id)
                        .ok_or_else(|| format!("{owner} refers to unknown mate part {mate_id}"))?,
                )
            }
            None => None,
        };
        positive_length(self.nominal_dimension_mm, "nominal_dimension_mm", &owner)?;
        for (name, val) in [
            ("nominal_gap_mm", self.nominal_gap_mm),
            ("min_gap_mm", self.min_gap_mm),
        ] {
            if !val.is_finite() || val.abs() > 1000.0 {
                return Err(format!(
                    "{owner}: {name} must be finite and within ±1000 mm"
                ));
            }
        }
        for (name, val) in [
            ("part_tolerance_mm", self.part_tolerance_mm),
            ("mate_tolerance_mm", self.mate_tolerance_mm),
        ] {
            if !val.is_finite() || !(0.0..=100.0).contains(&val) {
                return Err(format!("{owner}: {name} must be finite and in [0, 100]"));
            }
        }
        if let Some(max_gap) = self.max_gap_mm
            && (!max_gap.is_finite() || max_gap.abs() > 1000.0 || max_gap < self.min_gap_mm)
        {
            return Err(format!(
                "{owner}: max_gap_mm must be finite, within ±1000 mm, and >= min_gap_mm"
            ));
        }
        if self.operating_temperature_c.is_some() && self.thermal_case.is_some() {
            return Err(format!(
                "{owner}: specify at most one of operating_temperature_c and thermal_case"
            ));
        }
        let has_thermal = self.operating_temperature_c.is_some() || self.thermal_case.is_some();
        if has_thermal != self.reference_temperature_c.is_some() {
            return Err(format!(
                "{owner}: reference_temperature_c must be given iff operating_temperature_c or thermal_case is given"
            ));
        }
        let valid_temp = |t: f64| t.is_finite() && (-273.15..=2000.0).contains(&t);
        if let Some(t_ref) = self.reference_temperature_c
            && !valid_temp(t_ref)
        {
            return Err(format!(
                "{owner}: reference_temperature_c must be in [-273.15, 2000]"
            ));
        }
        if let Some(t_op) = self.operating_temperature_c
            && !valid_temp(t_op)
        {
            return Err(format!(
                "{owner}: operating_temperature_c must be in [-273.15, 2000]"
            ));
        }
        if let Some(alpha) = self.mate_thermal_expansion_per_k
            && (!alpha.is_finite() || !(0.0..=0.1).contains(&alpha))
        {
            return Err(format!(
                "{owner}: mate_thermal_expansion_per_k must be finite and in [0, 0.1]"
            ));
        }
        if has_thermal {
            let part_cte = part
                .material_id()
                .and_then(|id| materials.get(id))
                .and_then(|m| m.thermal_expansion_per_k);
            if part_cte.is_none() {
                return Err(format!(
                    "{owner}: part {} needs a material with thermal_expansion_per_k",
                    part.id
                ));
            }
            if let Some(mp) = mate_part {
                let mate_cte = mp
                    .material_id()
                    .and_then(|id| materials.get(id))
                    .and_then(|m| m.thermal_expansion_per_k);
                if mate_cte.is_none() {
                    return Err(format!(
                        "{owner}: mate part {} needs a material with thermal_expansion_per_k",
                        mp.id
                    ));
                }
            } else if self.mate_thermal_expansion_per_k.is_none() {
                return Err(format!(
                    "{owner}: external mate requires mate_thermal_expansion_per_k when thermally coupled"
                ));
            }
            if let Some(tc_id) = &self.thermal_case
                && !thermal_cases.iter().any(|tc| &tc.id == tc_id)
            {
                return Err(format!("{owner}: unknown thermal_case {tc_id}"));
            }
        }
        let src = self.source.trim();
        if src.is_empty() || src.chars().count() > MAX_SOURCE_REFERENCE {
            return Err(format!(
                "{owner}: source must have 1..{MAX_SOURCE_REFERENCE} characters"
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum Units {
    #[serde(rename = "mm")]
    Mm,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    Pass,
    Fail,
    NotEvaluated,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Rule {
    FeatureThickness,
    ValidSolid,
    SingleSolid,
    KeepoutClearance,
    AccessClearance,
    PartInterference,
    MeshManifold,
    MeshVolume,
    FinalWallThickness,
    NeckSection,
    ClosedCavity,
    SupportFree,
    DisassemblyPath,
    DisassemblySeparation,
    FastenerFit,
    SnapFit,
    FastenerRelease,
    ConnectorFit,
    /// UV樹脂: 未硬化樹脂を排出する通路が細すぎる空洞。
    ResinDrain,
    /// UV樹脂: 造形中に造形板の側だけが閉じた椀となり、槽の底との間で吸盤となる空洞。
    ResinSuction,
    /// 切削: どの段取りからも細い工具が届かない空間 (undercut、届かない深さ)。
    MillingReach,
    /// 切削: 細い工具なら届くが、工具の径では削れない空間 (内角の丸み、細い溝)。
    MillingCorner,
    /// 射出成形: 型を開く向きのどちら側へも抜けない空間。
    MoldUndercut,
    /// 射出成形: 最大肉厚を超える厚肉部。
    MoldThickWall,
    /// 射出成形: 抜き勾配。軸平行のprimitiveは勾配を持たないため評価しない。
    MoldDraft,
    Strength,
    Thermal,
    /// 拘束した部品の最低次の固有振動数が下限以上であり、加振周波数帯と共振しないこと。
    Modal,
    /// 部品群と収納物を合わせた重心投影が接地凸包の内にあり、静的転倒角が下限以上であること。
    Stability,
    /// 積層造形: サポート材体積比が上限以下、除去困難な閉塞サポートが無く、造形板密着面積が下限以上であること。
    PrintFeasibility,
    /// 回転・並進の可動関節が全可動域にわたり干渉・噛み込みせず、所定の動作隙間と軸受係合を保つこと。
    MechanismMotion,
    /// ストラップ穴が所要径で貫通し、引張荷重に対して縁破断・層間剥離を起こさないこと。
    StrapStrength,
    /// 製造寸法公差と温度変化による熱膨張差を重ね合わせた最悪隙間が許容範囲に収まること。
    DimensionalTolerance,
}

impl Rule {
    pub const ALL: [Self; 33] = [
        Self::FeatureThickness,
        Self::ValidSolid,
        Self::SingleSolid,
        Self::KeepoutClearance,
        Self::AccessClearance,
        Self::PartInterference,
        Self::MeshManifold,
        Self::MeshVolume,
        Self::FinalWallThickness,
        Self::NeckSection,
        Self::ClosedCavity,
        Self::SupportFree,
        Self::DisassemblyPath,
        Self::DisassemblySeparation,
        Self::FastenerFit,
        Self::SnapFit,
        Self::FastenerRelease,
        Self::ConnectorFit,
        Self::ResinDrain,
        Self::ResinSuction,
        Self::MillingReach,
        Self::MillingCorner,
        Self::MoldUndercut,
        Self::MoldThickWall,
        Self::MoldDraft,
        Self::Strength,
        Self::Thermal,
        Self::Modal,
        Self::Stability,
        Self::PrintFeasibility,
        Self::MechanismMotion,
        Self::StrapStrength,
        Self::DimensionalTolerance,
    ];

    /// voxel化した最終形状から判定するrule。
    pub const VOXEL: [Self; 4] = [
        Self::FinalWallThickness,
        Self::NeckSection,
        Self::ClosedCavity,
        Self::SupportFree,
    ];

    /// UV樹脂の製造案だけに適用する、voxelから判定するrule。
    pub const RESIN: [Self; 2] = [Self::ResinDrain, Self::ResinSuction];
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy {
    pub min_feature_mm: f64,
    /// 出力STLとsolidの体積差の相対許容量。tessellationの弦誤差を吸収する。
    #[serde(default = "default_mesh_volume_tolerance")]
    pub mesh_volume_tolerance: f64,
    /// 最終形状をrasterizeする格子の間隔。単位はmm。細かいほど検査は正確になり、
    /// cell数は3乗で増える。
    #[serde(default = "default_voxel_mm")]
    pub voxel_mm: f64,
    /// 接続部に要求する最小断面。単位はmm。製造法に依らない構造の要求である。
    /// 肉厚、積層方向、overhang、bridgeは製造法に依るため、部品の製造案が持つ。
    #[serde(default = "default_min_neck_mm")]
    pub min_neck_mm: f64,
    pub required: Vec<Rule>,
}

impl Policy {
    /// 値域と必須ruleの重複を確かめる。IRの検証と外部形状の評価が共有する。
    pub fn validate(&self) -> Result<(), String> {
        let thickness = self.min_feature_mm;
        if !thickness.is_finite() || !(0.001..=1000.0).contains(&thickness) {
            return Err("min_feature_mm must be finite and in [0.001, 1000]".into());
        }
        let tolerance = self.mesh_volume_tolerance;
        if !tolerance.is_finite() || !(0.0..=1.0).contains(&tolerance) {
            return Err("mesh_volume_tolerance must be finite and in [0, 1]".into());
        }
        let pitch = self.voxel_mm;
        if !pitch.is_finite() || !(0.01..=10.0).contains(&pitch) {
            return Err("voxel_mm must be finite and in [0.01, 10]".into());
        }
        let neck = self.min_neck_mm;
        if !neck.is_finite() || !(0.01..=1000.0).contains(&neck) {
            return Err("min_neck_mm must be finite and in [0.01, 1000]".into());
        }
        let mut required = BTreeSet::new();
        for rule in &self.required {
            if !required.insert(rule) {
                return Err("duplicate required rule".into());
            }
        }
        Ok(())
    }
}

fn default_mesh_volume_tolerance() -> f64 {
    0.01
}

fn default_voxel_mm() -> f64 {
    0.2
}

fn default_min_neck_mm() -> f64 {
    1.2
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Model {
    pub schema_version: u32,
    pub units: Units,
    pub parts: Vec<Part>,
    pub keepouts: Vec<Keepout>,
    #[serde(default)]
    pub sweeps: Vec<Sweep>,
    #[serde(default)]
    pub assembly: Assembly,
    #[serde(default)]
    pub fasteners: Vec<Fastener>,
    #[serde(default)]
    pub materials: Vec<Material>,
    #[serde(default)]
    pub snap_fits: Vec<SnapFit>,
    #[serde(default)]
    pub connectors: Vec<Connector>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub joints: Vec<Joint>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub strap_holes: Vec<StrapHole>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tolerances: Vec<ToleranceFit>,
    /// 強度、熱、固有振動数、転倒安定性の解析ケース。
    #[serde(default, skip_serializing_if = "Analyses::is_empty")]
    pub analyses: Analyses,
    pub policy: Policy,
}

pub(crate) fn identifier(id: &str) -> bool {
    let reserved = [
        "con", "prn", "aux", "nul", "com1", "com2", "com3", "com4", "com5", "com6", "com7", "com8",
        "com9", "lpt1", "lpt2", "lpt3", "lpt4", "lpt5", "lpt6", "lpt7", "lpt8", "lpt9",
    ];
    !id.is_empty()
        && id.len() <= 64
        && id.as_bytes()[0].is_ascii_lowercase()
        && id
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
        && !reserved.contains(&id)
}

/// v1の`bounds`をv2の`shape`へ移す。v1は軸平行boxだけを表現できる。
fn upgrade_bounds(value: &mut Value) -> Result<(), String> {
    let object = value
        .as_object_mut()
        .ok_or("feature and keepout entries must be JSON objects")?;
    if let Some(mut bounds) = object.remove("bounds") {
        bounds
            .as_object_mut()
            .ok_or("bounds must be a JSON object")?
            .insert("kind".into(), json!("box"));
        object.insert("shape".into(), bounds);
    }
    Ok(())
}

/// schema v1のJSONをv2の構造へ変換する。v1は軸平行box、一様clearance、単一accessだけを
/// 表現できるため、対応は一意に定まる。
fn upgrade_v1(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    root.insert("schema_version".into(), json!(2));
    if let Some(parts) = root.get_mut("parts").and_then(Value::as_array_mut) {
        for part in parts {
            let features = part
                .as_object_mut()
                .ok_or("part entries must be JSON objects")?
                .get_mut("features")
                .and_then(Value::as_array_mut);
            for feature in features.into_iter().flatten() {
                upgrade_bounds(feature)?;
            }
        }
    }
    if let Some(keepouts) = root.get_mut("keepouts").and_then(Value::as_array_mut) {
        for keepout in keepouts {
            upgrade_bounds(keepout)?;
            let object = keepout
                .as_object_mut()
                .ok_or("keepout entries must be JSON objects")?;
            if let Some(uniform) = object.get("clearance_mm").and_then(Value::as_f64) {
                object.insert("clearance_mm".into(), json!({ "default": uniform }));
            }
            let access = match object.get("access") {
                None | Some(Value::Null) => json!([]),
                Some(Value::String(single)) => json!([single]),
                Some(other) => other.clone(),
            };
            object.insert("access".into(), access);
        }
    }
    Ok(())
}

/// schema v2のJSONをv3へ変換する。v2は分解手順を持たないため、空のassemblyを補う。
fn upgrade_v2(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    if root.contains_key("assembly") {
        return Err("schema_version 2 does not define assembly".into());
    }
    root.insert("schema_version".into(), json!(3));
    root.insert("assembly".into(), json!(Assembly::default()));
    Ok(())
}

/// schema v3のJSONをv4へ変換する。keepoutの`access`は、組立完了の状態で外まで
/// 掃引する`sweeps`へ移す。idは`<keepout>_<direction>`とする。
fn upgrade_v3(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    if root.contains_key("sweeps") {
        return Err("schema_version 3 does not define sweeps".into());
    }
    let mut sweeps = Vec::new();
    if let Some(keepouts) = root.get_mut("keepouts").and_then(Value::as_array_mut) {
        for keepout in keepouts {
            let object = keepout
                .as_object_mut()
                .ok_or("keepout entries must be JSON objects")?;
            let id = object
                .get("id")
                .and_then(Value::as_str)
                .ok_or("keepout requires a string id")?
                .to_owned();
            let access = object.remove("access").unwrap_or(json!([]));
            let directions = access
                .as_array()
                .ok_or_else(|| format!("keepout {id}: access must be an array"))?;
            for direction in directions {
                let name = direction
                    .as_str()
                    .ok_or_else(|| format!("keepout {id}: access entries must be strings"))?;
                let sweep_id = format!("{id}_{name}");
                if !identifier(&sweep_id) {
                    return Err(format!(
                        "cannot upgrade access of keepout {id}: sweep id {sweep_id} exceeds the id rules; shorten the keepout id"
                    ));
                }
                sweeps.push(json!({
                    "id": sweep_id, "keepout": id, "direction": name, "distance_mm": "exit",
                }));
            }
        }
    }
    root.insert("schema_version".into(), json!(4));
    root.insert("sweeps".into(), Value::Array(sweeps));
    Ok(())
}

/// schema v4のJSONをv5へ変換する。v4はネジ固定を持たないため、空のfastenersを補う。
fn upgrade_v4(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    if root.contains_key("fasteners") {
        return Err("schema_version 4 does not define fasteners".into());
    }
    root.insert("schema_version".into(), json!(5));
    root.insert("fasteners".into(), json!([]));
    Ok(())
}

/// schema v6のJSONをv7へ変換する。v7はkeepoutの取付先を加え、keepoutを分解の障害物とする。
/// v6のkeepoutは取付先を持たないため、外部に固定されたものとしてそのまま受理する。
fn upgrade_v6(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    if let Some(keepouts) = root.get("keepouts").and_then(Value::as_array)
        && keepouts.iter().any(|k| k.get("attached_to").is_some())
    {
        return Err("schema_version 6 does not define keepout attached_to".into());
    }
    root.insert("schema_version".into(), json!(7));
    Ok(())
}

/// schema v7のJSONをv8へ変換する。v8はネジを外す状態と、ネジで締めるkeepoutを加える。
/// v7のネジはどちらも持たないため、外さないネジとしてそのまま受理する。
fn upgrade_v7(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    if let Some(fasteners) = root.get("fasteners").and_then(Value::as_array)
        && fasteners
            .iter()
            .any(|f| f.get("release").is_some() || f.get("clamp_keepouts").is_some())
    {
        return Err("schema_version 7 does not define fastener release or clamp_keepouts".into());
    }
    root.insert("schema_version".into(), json!(8));
    Ok(())
}

/// schema v8のJSONをv9へ変換する。v9はコネクタ開口を加える。v8はこれを持たないため、
/// 空のconnectorsを補う。
fn upgrade_v8(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    if root.contains_key("connectors") {
        return Err("schema_version 8 does not define connectors".into());
    }
    root.insert("schema_version".into(), json!(9));
    root.insert("connectors".into(), json!([]));
    Ok(())
}

/// schema v9のJSONをv10へ変換する。v10は肉厚、積層方向、overhang、bridgeをPolicyから
/// 部品の製造案へ移す。v9の部品は、v9のPolicyの値 (省略時はv9の既定値) を持つFDMの
/// 製造案を1つ持ち、それを採用するものとして昇格する。
fn upgrade_v9(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    let policy = root
        .get_mut("policy")
        .and_then(Value::as_object_mut)
        .ok_or("model requires a policy object")?;
    let mut take = |key: &str, default: Value| policy.remove(key).unwrap_or(default);
    let min_wall = take("min_wall_mm", json!(1.2));
    let build_direction = take("build_direction", json!("plus_z"));
    let overhang = take("overhang_angle_deg", json!(45.0));
    let bridge = take("bridge_max_mm", json!(5.0));
    let plan = json!({
        "id": "v9_policy",
        "process": {
            "kind": "fdm", "min_wall_mm": min_wall, "overhang_angle_deg": overhang,
            "bridge_max_mm": bridge,
        },
        "orientation": {"up": build_direction},
        "source": "schema v9 policy",
    });
    let parts = root
        .get_mut("parts")
        .and_then(Value::as_array_mut)
        .ok_or("model requires a parts array")?;
    for part in parts {
        let part = part.as_object_mut().ok_or("part must be a JSON object")?;
        for key in ["manufacturing", "adopted"] {
            if part.contains_key(key) {
                return Err(format!("schema_version 9 does not define part {key}"));
            }
        }
        part.insert("manufacturing".into(), json!([plan.clone()]));
        part.insert("adopted".into(), json!("v9_policy"));
    }
    root.insert("schema_version".into(), json!(10));
    Ok(())
}

/// schema v10のJSONをv11へ変換する。v10は切削と射出成形の製造案を持たないため、
/// そのまま受理する。v10の入力にこれらの製造法が現れた場合は拒否する。
fn upgrade_v10(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    let plans = root
        .get("parts")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|part| part.get("manufacturing").and_then(Value::as_array))
        .flatten();
    for plan in plans {
        let kind = plan.pointer("/process/kind").and_then(Value::as_str);
        if let Some(kind @ ("milling" | "molding")) = kind {
            return Err(format!("schema_version 10 does not define process {kind}"));
        }
    }
    root.insert("schema_version".into(), json!(11));
    Ok(())
}

/// schema v11のJSONをv12へ変換する。v11の姿勢は傾きを持たず、`turn_deg`は直角に限られた
/// ため、そのまま受理する。v11の入力に`tilt_deg`が現れた場合は拒否する。
fn upgrade_v11(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    let mut orientations = Vec::new();
    for plan in root
        .get("parts")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|part| part.get("manufacturing").and_then(Value::as_array))
        .flatten()
    {
        orientations.extend(plan.get("orientation"));
        orientations.extend(
            plan.pointer("/process/additional_setups")
                .and_then(Value::as_array)
                .into_iter()
                .flatten(),
        );
    }
    if orientations.iter().any(|o| o.get("tilt_deg").is_some()) {
        return Err("schema_version 11 does not define tilt_deg".into());
    }
    root.insert("schema_version".into(), json!(12));
    Ok(())
}

/// schema v12のJSONをv13へ変換する。v12は解析ケースと材料定数を持たないため、そのまま
/// 受理する。v12の入力にこれらが現れた場合は拒否する。
fn upgrade_v12(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    if root.contains_key("analyses") {
        return Err("schema_version 12 does not define analyses".into());
    }
    const KEYS: [&str; 4] = [
        "elastic",
        "allowable_stress_mpa",
        "interlayer_allowable_stress_mpa",
        "thermal_conductivity_w_per_mk",
    ];
    let materials = root.get("materials").and_then(Value::as_array);
    for material in materials.into_iter().flatten() {
        if let Some(key) = KEYS.iter().find(|key| material.get(**key).is_some()) {
            return Err(format!("schema_version 12 does not define material {key}"));
        }
    }
    root.insert("schema_version".into(), json!(13));
    Ok(())
}

/// schema v13のJSONをv14へ変換する。v13はfilletの形状を持たないため、そのまま受理する。
/// v13の入力に`kind`が`fillet`の形状が現れた場合は拒否する。
fn upgrade_v13(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    if has_shape_kind(root, "fillet") {
        return Err("schema_version 13 does not define the fillet shape".into());
    }
    root.insert("schema_version".into(), json!(14));
    Ok(())
}

/// schema v14のJSONをv15へ変換する。v14はchamferの形状、密度・線膨張係数、体積力・熱連成、
/// 固有振動数・転倒安定性、造形実現性・可動関節・ストラップ穴・寸法公差を持たないため、そのまま受理し、
/// v14の入力にこれらが現れた場合は拒否する。
fn upgrade_v14(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    if has_shape_kind(root, "chamfer") {
        return Err("schema_version 14 does not define the chamfer shape".into());
    }
    for key in ["joints", "strap_holes", "tolerances"] {
        if root.contains_key(key) {
            return Err(format!("schema_version 14 does not define {key}"));
        }
    }
    const PROCESS_KEYS: [&str; 3] = [
        "max_support_ratio",
        "min_support_access_mm",
        "min_bed_area_mm2",
    ];
    for plan in root
        .get("parts")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|part| part.get("manufacturing").and_then(Value::as_array))
        .flatten()
    {
        if let Some(process) = plan.get("process")
            && let Some(key) = PROCESS_KEYS.iter().find(|k| process.get(**k).is_some())
        {
            return Err(format!("schema_version 14 does not define process {key}"));
        }
    }
    const MATERIAL_KEYS: [&str; 2] = ["density_kg_per_m3", "thermal_expansion_per_k"];
    for material in root
        .get("materials")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        if let Some(key) = MATERIAL_KEYS
            .iter()
            .find(|key| material.get(**key).is_some())
        {
            return Err(format!("schema_version 14 does not define material {key}"));
        }
    }
    if let Some(analyses) = root.get("analyses").and_then(Value::as_object) {
        for key in ["modal", "stability"] {
            if analyses.contains_key(key) {
                return Err(format!("schema_version 14 does not define analyses.{key}"));
            }
        }
        const STRUCTURAL_KEYS: [&str; 3] = [
            "acceleration_m_per_s2",
            "thermal_case",
            "reference_temperature_c",
        ];
        for case in analyses
            .get("structural")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
        {
            if let Some(key) = STRUCTURAL_KEYS.iter().find(|key| case.get(**key).is_some()) {
                return Err(format!(
                    "schema_version 14 does not define structural {key}"
                ));
            }
        }
    }
    if let Some(required) = root
        .get("policy")
        .and_then(|p| p.get("required"))
        .and_then(Value::as_array)
    {
        for rule in required.iter().filter_map(Value::as_str) {
            if matches!(
                rule,
                "modal"
                    | "stability"
                    | "print_feasibility"
                    | "mechanism_motion"
                    | "strap_strength"
                    | "dimensional_tolerance"
            ) {
                return Err(format!("schema_version 14 does not define rule {rule}"));
            }
        }
    }
    root.insert("schema_version".into(), json!(15));
    Ok(())
}

/// schema v16のJSONをv17へ変換する。v16はsnap fitの`hook_features`を持たないため、そのまま
/// 受理し、v16の入力に`hook_features`が現れた場合は拒否する。
fn upgrade_v16(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    let extended = root
        .get("snap_fits")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .any(|snap| snap.get("hook_features").is_some());
    if extended {
        return Err("schema_version 16 does not define snap fit hook_features".into());
    }
    root.insert("schema_version".into(), json!(17));
    Ok(())
}

/// schema v15のJSONをv16へ変換する。v15はfeatureの回転を持たないため、そのまま受理し、
/// v15の入力に`rotation`を持つfeatureが現れた場合は拒否する。
fn upgrade_v15(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    let rotated = root
        .get("parts")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|part| part.get("features").and_then(Value::as_array))
        .flatten()
        .any(|feature| feature.get("rotation").is_some());
    if rotated {
        return Err("schema_version 15 does not define feature rotation".into());
    }
    root.insert("schema_version".into(), json!(16));
    Ok(())
}

fn has_shape_kind(root: &serde_json::Map<String, Value>, expected: &str) -> bool {
    let matches_kind = |shape: Option<&Value>| {
        shape
            .and_then(|shape| shape.get("kind"))
            .and_then(Value::as_str)
            == Some(expected)
    };
    let features = root
        .get("parts")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|part| part.get("features").and_then(Value::as_array))
        .flatten();
    let others = ["keepouts", "sweeps"]
        .into_iter()
        .filter_map(|key| root.get(key).and_then(Value::as_array))
        .flatten();
    features
        .chain(others)
        .any(|item| matches_kind(item.get("shape")))
}

/// 1版分の昇格。
type Upgrade = fn(&mut Value) -> Result<(), String>;

/// schema v5のJSONをv6へ変換する。v5は材料とsnap fitを持たないため、空の配列を補う。
/// 部品の`material`は省略可能であり、v5の部品はそのまま受理する。
fn upgrade_v5(value: &mut Value) -> Result<(), String> {
    let root = value.as_object_mut().ok_or("model must be a JSON object")?;
    for key in ["materials", "snap_fits"] {
        if root.contains_key(key) {
            return Err(format!("schema_version 5 does not define {key}"));
        }
    }
    if let Some(parts) = root.get("parts").and_then(Value::as_array)
        && parts.iter().any(|p| p.get("material").is_some())
    {
        return Err("schema_version 5 does not define part material".into());
    }
    root.insert("schema_version".into(), json!(6));
    root.insert("materials".into(), json!([]));
    root.insert("snap_fits".into(), json!([]));
    Ok(())
}

impl Model {
    pub fn from_json(json: &str) -> Result<Self, String> {
        if json.len() > 1_000_000 {
            return Err("model exceeds 1 MB limit".into());
        }
        let mut value: Value = serde_json::from_str(json).map_err(|e| e.to_string())?;
        // 版nのJSONはUPGRADES[n-1..]を順に通してSCHEMA_VERSIONへ昇格する。
        const UPGRADES: [Upgrade; SCHEMA_VERSION as usize - 1] = [
            upgrade_v1,
            upgrade_v2,
            upgrade_v3,
            upgrade_v4,
            upgrade_v5,
            upgrade_v6,
            upgrade_v7,
            upgrade_v8,
            upgrade_v9,
            upgrade_v10,
            upgrade_v11,
            upgrade_v12,
            upgrade_v13,
            upgrade_v14,
            upgrade_v15,
            upgrade_v16,
        ];
        match value.get("schema_version").and_then(Value::as_u64) {
            Some(version) if (1..=u64::from(SCHEMA_VERSION)).contains(&version) => {
                for upgrade in &UPGRADES[version as usize - 1..] {
                    upgrade(&mut value)?;
                }
            }
            _ => {
                return Err(format!(
                    "unsupported schema_version; this build reads 1 to {SCHEMA_VERSION}"
                ));
            }
        }
        let model: Self = serde_json::from_value(value).map_err(|e| e.to_string())?;
        model.validate()?;
        Ok(model)
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.schema_version != SCHEMA_VERSION {
            return Err("unsupported schema_version".into());
        }
        if self.parts.is_empty() || self.parts.len() > 100 {
            return Err("model requires 1..100 parts".into());
        }
        if self.keepouts.len() > 100 {
            return Err("at most 100 keepouts are supported".into());
        }
        self.policy.validate()?;
        let pitch = self.policy.voxel_mm;
        let mut part_ids = BTreeSet::new();
        let mut total = 0;
        for part in &self.parts {
            if !identifier(&part.id) || !part_ids.insert(&part.id) {
                return Err(format!("invalid or duplicate part id: {}", part.id));
            }
            if !part.features.iter().any(|f| f.operation == Operation::Add) {
                return Err(format!("{} requires additive geometry", part.id));
            }
            if part.manufacturing.is_empty() || part.manufacturing.len() > MAX_PLANS {
                return Err(format!(
                    "{} requires 1..{MAX_PLANS} manufacturing plans",
                    part.id
                ));
            }
            let mut plan_ids = BTreeSet::new();
            for plan in &part.manufacturing {
                if !plan_ids.insert(&plan.id) {
                    return Err(format!(
                        "{}: duplicate manufacturing plan id {}",
                        part.id, plan.id
                    ));
                }
                plan.validate().map_err(|e| format!("{}: {e}", part.id))?;
            }
            if part.adopted_plan().is_none() {
                return Err(format!(
                    "{}: adopted plan {} is not among its manufacturing plans",
                    part.id, part.adopted
                ));
            }
            total += part.features.len();
            if total > 1000 {
                return Err("at most 1000 features are supported".into());
            }
            let mut ids = BTreeSet::new();
            for feature in &part.features {
                if !identifier(&feature.id) || !ids.insert(&feature.id) {
                    return Err(format!("invalid or duplicate feature id: {}", feature.id));
                }
                feature
                    .validate()
                    .map_err(|e| format!("{}/{}: {e}", part.id, feature.id))?;
            }
            // rasterizeできない大きさを受理して評価時に失敗させるより、入力の時点で拒否する。
            match voxel::grid_cells(part, pitch) {
                Some(cells) if cells <= voxel::MAX_GRID_CELLS => {}
                _ => {
                    return Err(format!(
                        "{} exceeds the voxel grid limit of {} cells at voxel_mm={pitch}; use a coarser grid or split the part",
                        part.id,
                        voxel::MAX_GRID_CELLS
                    ));
                }
            }
            if let Some(size) = voxel::grid_size(part, pitch) {
                let size = size.map(|count| count as usize);
                for plan in &part.manufacturing {
                    voxel::check_milling_work(size, pitch, plan, &part.id)?;
                }
            }
            // 傾けた姿勢では、製造機の座標で格子化し直す。回した外接boxは大きくなる。
            for plan in part
                .manufacturing
                .iter()
                .filter(|p| p.orientation.is_tilted())
            {
                match voxel::rotated_grid_cells(part, pitch, &plan.orientation.rotation()) {
                    Some(cells) if cells <= voxel::MAX_GRID_CELLS => {}
                    _ => {
                        return Err(format!(
                            "{}: manufacturing plan {} exceeds the voxel grid limit of {} cells when tilted at voxel_mm={pitch}",
                            part.id,
                            plan.id,
                            voxel::MAX_GRID_CELLS
                        ));
                    }
                }
            }
        }
        let mut ids = BTreeSet::new();
        for keepout in &self.keepouts {
            if !identifier(&keepout.id) || !ids.insert(&keepout.id) {
                return Err(format!("invalid or duplicate keepout id: {}", keepout.id));
            }
            keepout.shape.validate()?;
            // 面別clearanceと、それを掃引に使うkeepout参照はboxの面を前提とする。
            // cylinderのkeepoutは対応する面が定まらないため受理しない。
            if !keepout.shape.is_box() {
                return Err(format!("keepout {} must be a box", keepout.id));
            }
            keepout.clearance_mm.validate()?;
            if let Some(part) = &keepout.attached_to
                && !part_ids.contains(part)
            {
                return Err(format!(
                    "keepout {} is attached to unknown part {part}",
                    keepout.id
                ));
            }
        }
        self.assembly.validate(&part_ids)?;
        if self.sweeps.len() > MAX_SWEEPS {
            return Err(format!("at most {MAX_SWEEPS} sweeps are supported"));
        }
        let step_ids: BTreeSet<&String> = self.assembly.steps.iter().map(|s| &s.id).collect();
        let mut sweep_ids = BTreeSet::new();
        for sweep in &self.sweeps {
            if !identifier(&sweep.id) || !sweep_ids.insert(&sweep.id) {
                return Err(format!("invalid or duplicate sweep id: {}", sweep.id));
            }
            sweep.validate(&ids, &step_ids)?;
            self.validate_sweep_state(sweep)?;
        }
        if self.fasteners.len() > MAX_FASTENERS {
            return Err(format!("at most {MAX_FASTENERS} fasteners are supported"));
        }
        let mut fastener_ids = BTreeSet::new();
        for fastener in &self.fasteners {
            if !identifier(&fastener.id) || !fastener_ids.insert(&fastener.id) {
                return Err(format!("invalid or duplicate fastener id: {}", fastener.id));
            }
            fastener.validate(&part_ids)?;
            self.validate_release(fastener)?;
        }
        if self.materials.len() > MAX_MATERIALS {
            return Err(format!("at most {MAX_MATERIALS} materials are supported"));
        }
        let mut materials = BTreeMap::new();
        for material in &self.materials {
            if !identifier(&material.id) || materials.insert(&material.id, material).is_some() {
                return Err(format!("invalid or duplicate material id: {}", material.id));
            }
            material.validate()?;
        }
        for part in &self.parts {
            for material in part.material.iter().chain(
                part.manufacturing
                    .iter()
                    .filter_map(|plan| plan.material.as_ref()),
            ) {
                if !materials.contains_key(material) {
                    return Err(format!(
                        "part {} refers to unknown material {material}",
                        part.id
                    ));
                }
            }
        }
        if self.snap_fits.len() > MAX_SNAP_FITS {
            return Err(format!("at most {MAX_SNAP_FITS} snap fits are supported"));
        }
        let parts: BTreeMap<&String, &Part> = self.parts.iter().map(|p| (&p.id, p)).collect();
        let mut snap_ids = BTreeSet::new();
        let mut moving_features = BTreeSet::new();
        for snap in &self.snap_fits {
            if !identifier(&snap.id) || !snap_ids.insert(&snap.id) {
                return Err(format!("invalid or duplicate snap fit id: {}", snap.id));
            }
            snap.validate(&parts, &materials, &self.assembly.steps)?;
            // フックと一緒にたわむfeatureは、1つのsnap fitにだけ属する。
            for feature_id in snap.hook_features.iter().chain([&snap.hook]) {
                if !moving_features.insert((&snap.part, feature_id)) {
                    return Err(format!(
                        "snap fit {}: feature {feature_id} already moves with another hook",
                        snap.id
                    ));
                }
            }
        }
        if self.connectors.len() > MAX_CONNECTORS {
            return Err(format!("at most {MAX_CONNECTORS} connectors are supported"));
        }
        let mut connector_ids = BTreeSet::new();
        for connector in &self.connectors {
            if !identifier(&connector.id) || !connector_ids.insert(&connector.id) {
                return Err(format!(
                    "invalid or duplicate connector id: {}",
                    connector.id
                ));
            }
            connector.validate(&parts, &self.sweeps)?;
        }
        if self.joints.len() > MAX_JOINTS {
            return Err(format!("at most {MAX_JOINTS} joints are supported"));
        }
        let mut joint_ids = BTreeSet::new();
        for joint in &self.joints {
            if !identifier(&joint.id) || !joint_ids.insert(&joint.id) {
                return Err(format!("invalid or duplicate joint id: {}", joint.id));
            }
            joint.validate(&part_ids)?;
        }
        if self.strap_holes.len() > MAX_STRAP_HOLES {
            return Err(format!(
                "at most {MAX_STRAP_HOLES} strap holes are supported"
            ));
        }
        let mut strap_ids = BTreeSet::new();
        for strap in &self.strap_holes {
            if !identifier(&strap.id) || !strap_ids.insert(&strap.id) {
                return Err(format!("invalid or duplicate strap hole id: {}", strap.id));
            }
            strap.validate(&parts, &materials)?;
        }
        self.analyses.validate(self)?;
        if self.tolerances.len() > MAX_TOLERANCES {
            return Err(format!("at most {MAX_TOLERANCES} tolerances are supported"));
        }
        let mut tolerance_ids = BTreeSet::new();
        for tol in &self.tolerances {
            if !identifier(&tol.id) || !tolerance_ids.insert(&tol.id) {
                return Err(format!("invalid or duplicate tolerance id: {}", tol.id));
            }
            tol.validate(&parts, &materials, &self.analyses.thermal)?;
        }
        Ok(())
    }

    /// コネクタ開口の寸法の整合。IRの寸法だけから決まるためRust coreで判定する。
    ///
    /// 次のいずれかがあればfailとする。
    /// - 掃引の断面がプラグ断面と一致しない。
    /// - 開口の断面が、掃引の断面を各辺`clearance_mm`だけ広げた範囲を内包しない。
    /// - プラグの後端が、開口の内側の面より奥から動き始めて外側の面の外まで抜けない。
    pub fn evaluate_connectors(&self) -> Result<Vec<Check>, String> {
        self.validate()?;
        let mut checks = Vec::new();
        for connector in &self.connectors {
            let box_of = |shape: &Shape| shape.aabb();
            let opening = self
                .parts
                .iter()
                .find(|p| p.id == connector.part)
                .and_then(|p| p.features.iter().find(|f| f.id == connector.opening))
                .ok_or("validated connector opening lost")?;
            let sweep = self
                .sweeps
                .iter()
                .find(|s| s.id == connector.sweep)
                .ok_or("validated connector sweep lost")?;
            let (hole_min, hole_max) = opening
                .axis_aligned_box()
                .ok_or("validated connector opening lost")?;
            let (plug_min, plug_max) =
                box_of(sweep.shape.as_ref().ok_or("validated sweep shape lost")?);
            let axis = sweep.direction.axis().index();
            let plane = sweep.direction.axis().plane();
            let clearance = connector.clearance_mm;
            let mut problems = Vec::new();
            let section = plane.map(|i| plug_max[i] - plug_min[i]);
            if (0..2).any(|k| (section[k] - connector.plug_mm[k]).abs() > CONNECTOR_TOLERANCE_MM) {
                problems.push(format!(
                    "sweep {} section {:.3} x {:.3} mm differs from plug {:.3} x {:.3} mm",
                    sweep.id, section[0], section[1], connector.plug_mm[0], connector.plug_mm[1]
                ));
            }
            for i in plane {
                let low = plug_min[i] - clearance;
                let high = plug_max[i] + clearance;
                if hole_min[i] > low + CONNECTOR_TOLERANCE_MM
                    || hole_max[i] < high - CONNECTOR_TOLERANCE_MM
                {
                    problems.push(format!(
                        "opening {} spans [{:.3}, {:.3}] on {}, plug with clearance needs [{low:.3}, {high:.3}]",
                        opening.id,
                        hole_min[i],
                        hole_max[i],
                        ["x", "y", "z"][i]
                    ));
                }
            }
            let travel = match sweep.distance_mm {
                Distance::Millimetres(value) => value,
                Distance::Keyword(DistanceKeyword::Exit) => f64::INFINITY,
            };
            // プラグの後端が開口の内側の面より奥から動き始め、外側の面の外まで抜けること。
            let passes = if sweep.direction.is_positive() {
                plug_min[axis] <= hole_min[axis] + CONNECTOR_TOLERANCE_MM
                    && plug_min[axis] + travel >= hole_max[axis] - CONNECTOR_TOLERANCE_MM
            } else {
                plug_max[axis] >= hole_max[axis] - CONNECTOR_TOLERANCE_MM
                    && plug_max[axis] - travel <= hole_min[axis] + CONNECTOR_TOLERANCE_MM
            };
            if !passes {
                problems.push(format!(
                    "sweep {} does not travel through opening {} along {}",
                    sweep.id, opening.id, sweep.direction
                ));
            }
            let kind = match connector.source.kind {
                SourceKind::Datasheet => "datasheet",
                SourceKind::Measured => "measured",
                SourceKind::Other => "other",
            };
            // failでは開口とプラグの掃引前の位置を示す。
            let locations = if problems.is_empty() {
                Vec::new()
            } else {
                vec![
                    Location {
                        min: hole_min,
                        max: hole_max,
                    },
                    Location {
                        min: plug_min,
                        max: plug_max,
                    },
                ]
            };
            checks.push(Check {
                plan: None,
                adopted: true,
                locations,
                rule: Rule::ConnectorFit,
                status: if problems.is_empty() {
                    Status::Pass
                } else {
                    Status::Fail
                },
                target: connector.id.clone(),
                message: if problems.is_empty() {
                    format!(
                        "plug {:.3} x {:.3} mm passes opening {} with clearance {clearance} mm (source: {kind}, {})",
                        connector.plug_mm[0],
                        connector.plug_mm[1],
                        opening.id,
                        connector.source.reference.trim()
                    )
                } else {
                    format!(
                        "{} (source: {kind}, {})",
                        problems.join("; "),
                        connector.source.reference.trim()
                    )
                },
            });
        }
        Ok(checks)
    }

    /// ネジを外す状態のstepと、締めるkeepoutが存在することを確かめる。
    fn validate_release(&self, fastener: &Fastener) -> Result<(), String> {
        if let Some(step) = fastener
            .release
            .as_ref()
            .and_then(|r| r.after_step.as_ref())
            && !self.assembly.steps.iter().any(|s| &s.id == step)
        {
            return Err(format!(
                "fastener {} is released after unknown step {step}",
                fastener.id
            ));
        }
        let mut seen = BTreeSet::new();
        for keepout in &fastener.clamp_keepouts {
            if !self.keepouts.iter().any(|k| &k.id == keepout) || !seen.insert(keepout) {
                return Err(format!(
                    "fastener {} has an invalid clamp keepout {keepout}",
                    fastener.id
                ));
            }
        }
        Ok(())
    }

    /// 部品を外すstepの番号。どのstepにも現れない部品はNone。
    fn removal_step(&self, part: &str) -> Option<usize> {
        self.assembly
            .steps
            .iter()
            .position(|s| s.parts.iter().any(|p| p == part))
    }

    /// ネジを外す順序の検査。形状を使わないためRust coreで判定する。
    ///
    /// ネジを外すより前に、base、clampの部品、締めているkeepoutのいずれかを他と別々に
    /// 動かすstepがあればfailとする。keepoutは取付先の部品と一緒に動く。締めている
    /// keepoutを、ネジを外す前の状態で取り出す掃引もfailとする。
    pub fn evaluate_fastener_releases(&self) -> Result<Vec<Check>, String> {
        self.validate()?;
        let steps = &self.assembly.steps;
        // 状態の番号。-1は組立完了、iはsteps[i]を終えた状態。
        let state_of = |step: &Option<String>| -> isize {
            step.as_ref()
                .and_then(|id| steps.iter().position(|s| &s.id == id))
                .map_or(-1, |i| i as isize)
        };
        let mut checks = Vec::new();
        for fastener in &self.fasteners {
            // ネジを外した状態。Noneは外さない。
            let released = fastener.release.as_ref().map(|r| state_of(&r.after_step));
            let mut members: Vec<(String, Option<usize>)> = std::iter::once(&fastener.base)
                .chain(&fastener.clamp)
                .map(|p| (p.clone(), self.removal_step(p)))
                .collect();
            for id in &fastener.clamp_keepouts {
                let keepout = self
                    .keepouts
                    .iter()
                    .find(|k| &k.id == id)
                    .ok_or("validated clamp keepout lost")?;
                let removal = keepout
                    .attached_to
                    .as_deref()
                    .and_then(|p| self.removal_step(p));
                members.push((format!("keepout:{id}"), removal));
            }
            let mut problems = Vec::new();
            for (index, step) in steps.iter().enumerate() {
                // steps[index]はstate index-1から始まる。ネジはその状態で外れていれば効かない。
                if released.is_some_and(|r| r < index as isize) {
                    break;
                }
                let present: Vec<&str> = members
                    .iter()
                    .filter(|(_, removal)| removal.is_none_or(|r| r >= index))
                    .map(|(name, _)| name.as_str())
                    .collect();
                let moving: Vec<&str> = members
                    .iter()
                    .filter(|(_, removal)| *removal == Some(index))
                    .map(|(name, _)| name.as_str())
                    .collect();
                if !moving.is_empty() && moving.len() != present.len() {
                    let staying: Vec<&str> = present
                        .iter()
                        .copied()
                        .filter(|name| !moving.contains(name))
                        .collect();
                    problems.push(format!(
                        "step {} moves {} away from {} while the screw holds them",
                        step.id,
                        moving.join(", "),
                        staying.join(", ")
                    ));
                }
            }
            for sweep in &self.sweeps {
                let Some(keepout) = &sweep.keepout else {
                    continue;
                };
                let state = state_of(&sweep.after_step);
                if fastener.clamp_keepouts.contains(keepout) && released.is_none_or(|r| state < r) {
                    problems.push(format!(
                        "sweep {} takes keepout {keepout} out while the screw holds it",
                        sweep.id
                    ));
                }
            }
            let released_text = match &fastener.release {
                None => "is never removed".to_string(),
                Some(Release { after_step: None }) => "is removed in the assembled state".into(),
                Some(Release {
                    after_step: Some(step),
                }) => format!("is removed after step {step}"),
            };
            checks.push(Check {
                plan: None,
                adopted: true,
                locations: Vec::new(),
                rule: Rule::FastenerRelease,
                status: if problems.is_empty() {
                    Status::Pass
                } else {
                    Status::Fail
                },
                target: format!("{}/release", fastener.id),
                message: if problems.is_empty() {
                    format!("screw {released_text}; nothing it holds is separated before that")
                } else {
                    format!("screw {released_text}; {}", problems.join("; "))
                },
            });
        }
        Ok(checks)
    }

    /// 掃引するkeepoutが、評価する状態でまだ存在することを確かめる。
    /// 取付先の部品をafter_stepまでに外すと、keepoutも一緒に取り除かれている。
    fn validate_sweep_state(&self, sweep: &Sweep) -> Result<(), String> {
        let (Some(keepout_id), Some(after_step)) = (&sweep.keepout, &sweep.after_step) else {
            return Ok(());
        };
        let Some(part) = self
            .keepouts
            .iter()
            .find(|k| &k.id == keepout_id)
            .and_then(|k| k.attached_to.as_ref())
        else {
            return Ok(());
        };
        for step in &self.assembly.steps {
            if step.parts.contains(part) {
                return Err(format!(
                    "sweep {}: keepout {keepout_id} leaves with part {part} in step {}, before the state after {after_step}",
                    sweep.id, step.id
                ));
            }
            if &step.id == after_step {
                break;
            }
        }
        Ok(())
    }

    pub fn preflight(&self) -> Result<Report, String> {
        self.validate()?;
        let mut report = Report {
            checks: Vec::new(),
            required: self.policy.required.clone(),
        };
        for part in &self.parts {
            for feature in &part.features {
                if feature.operation == Operation::Add {
                    let measured = feature.shape.minimum_dimension();
                    report.checks.push(Check {
                        plan: None,
                        adopted: true,
                        locations: Vec::new(),
                        rule: Rule::FeatureThickness,
                        status: if measured >= self.policy.min_feature_mm { Status::Pass } else { Status::Fail },
                        target: format!("{}/{}", part.id, feature.id),
                        message: format!("primitive minimum dimension: {measured} mm; required: {} mm; does not measure post-cut wall thickness", self.policy.min_feature_mm),
                    });
                }
            }
        }
        for rule in Rule::ALL
            .into_iter()
            .filter(|r| *r != Rule::FeatureThickness)
        {
            report.checks.push(Check {
                plan: None,
                adopted: true,
                locations: Vec::new(),
                rule,
                status: Status::NotEvaluated,
                target: "model".into(),
                message: "not evaluated by semantic preflight".into(),
            });
        }
        Ok(report)
    }

    /// snap fitのうち寸法だけで決まる2項目。形状との照合はbackendが行う。
    ///
    /// strain: 梁の根元のひずみが材料の許容ひずみ以下。
    /// layer: 梁の長さ方向が印刷方向と平行でない。平行だと曲げが積層面を引き離す。
    pub fn evaluate_snap_fits(&self) -> Result<Vec<Check>, String> {
        self.validate()?;
        let mut checks = Vec::new();
        for snap in &self.snap_fits {
            let part = self
                .parts
                .iter()
                .find(|p| p.id == snap.part)
                .ok_or("validated snap fit lost its part")?;
            let geometry = snap
                .geometry(part)
                .ok_or("validated snap fit lost its beam")?;
            let allowable = part
                .material_id()
                .and_then(|id| self.materials.iter().find(|m| &m.id == id))
                .and_then(|m| m.allowable_strain)
                .ok_or("validated snap fit lost its material")?;
            let strain = snap.strain(geometry);
            checks.push(Check {
                plan: None,
                adopted: true,
                locations: Vec::new(),
                rule: Rule::SnapFit,
                status: if strain <= allowable { Status::Pass } else { Status::Fail },
                target: format!("{}/strain", snap.id),
                message: format!(
                    "root strain 1.5·t·y/L² = {strain:.6} with t={} mm, y={} mm, L={} mm (root to hook); allowable {allowable}",
                    geometry.thickness_mm, snap.deflection_mm, geometry.arm_mm
                ),
            });
            // 梁の層の向きは、梁を持つ部品の製造案の姿勢で決まる。製造案ごとに判定し、
            // 採用していない案の結果は出力の可否に用いない。
            for plan in &part.manufacturing {
                let adopted = plan.id == part.adopted;
                if plan.process.layering().is_none() {
                    // 積層しない製造法には層間の強度の差が無い。
                    checks.push(Check {
                        plan: Some(plan.id.clone()),
                        adopted,
                        locations: Vec::new(),
                        rule: Rule::SnapFit,
                        status: Status::Pass,
                        target: format!("{}/layer", snap.id),
                        message: format!(
                            "not applicable to {} (plan {} of {}): the part is not built in layers",
                            plan.process.name(),
                            plan.id,
                            part.id
                        ),
                    });
                    continue;
                }
                // 梁が層の面より積層方向に近い (積層方向との角が45°未満) とfailとする。
                let build = plan.orientation.build_vector();
                let along = snap.length_direction.vector();
                let cosine = (0..3)
                    .map(|i| build[i] * along[i])
                    .sum::<f64>()
                    .abs()
                    .min(1.0);
                let angle = cosine.acos().to_degrees();
                checks.push(Check {
                    plan: Some(plan.id.clone()),
                    adopted,
                    locations: Vec::new(),
                    rule: Rule::SnapFit,
                    status: if angle < SNAP_LAYER_MIN_ANGLE_DEG - 1e-9 {
                        Status::Fail
                    } else {
                        Status::Pass
                    },
                    target: format!("{}/layer", snap.id),
                    message: format!(
                        "beam length along {} is {angle:.1}° from the build direction (plan {} of {}, {}); at least {SNAP_LAYER_MIN_ANGLE_DEG}° is required",
                        snap.length_direction, plan.id, part.id, plan.orientation
                    ),
                });
            }
        }
        Ok(checks)
    }

    /// ストラップ穴の紐貫通径と、引張荷重に対する縁破断 (せん断引き抜き・ブリッジ曲げ・両脇純引張) および
    /// 積層方向の層間剥離を検査する。
    pub fn evaluate_strap_holes(&self) -> Result<Vec<Check>, String> {
        self.validate()?;
        let mut checks = Vec::new();
        for strap in &self.strap_holes {
            let part = self
                .parts
                .iter()
                .find(|p| p.id == strap.part)
                .ok_or("validated strap hole lost its part")?;
            let pitch = self.policy.voxel_mm.clamp(0.05, 0.2);
            let along = strap.axis.index();
            let [p0, _] = strap.axis.plane();
            let pull_axis = strap.pull_direction.axis().index();
            let pull_sign = if strap.pull_direction.is_positive() {
                1.0
            } else {
                -1.0
            };
            let trans_axis = 3 - along - pull_axis;
            let (c_pull, c_trans) = if p0 == pull_axis {
                (strap.center[0], strap.center[1])
            } else {
                (strap.center[1], strap.center[0])
            };
            let make_pt = |z_along: f64, u_pull: f64, v_trans: f64| -> [f64; 3] {
                let mut pt = [0.0; 3];
                pt[along] = z_along;
                pt[pull_axis] = u_pull;
                pt[trans_axis] = v_trans;
                pt
            };

            // 1. <id>/passage: 穴の円柱内部に材料が残っていないか。
            let bore_r = strap.bore_mm / 2.0;
            let probe_r = (bore_r - 0.5 * pitch).max(0.05);
            let n_z = (((strap.span[1] - strap.span[0]) / pitch).ceil() as usize).max(1);
            let dz = (strap.span[1] - strap.span[0]) / n_z as f64;
            let n_xy = ((2.0 * probe_r / pitch).ceil() as usize).max(2);
            let mut blocked_cells = 0usize;
            let mut blk_low = [f64::INFINITY; 3];
            let mut blk_high = [f64::NEG_INFINITY; 3];
            for iz in 0..n_z {
                let z = strap.span[0] + (iz as f64 + 0.5) * dz;
                for iu in 0..=n_xy {
                    let du = -probe_r + 2.0 * probe_r * (iu as f64 / n_xy as f64);
                    for iv in 0..=n_xy {
                        let dv = -probe_r + 2.0 * probe_r * (iv as f64 / n_xy as f64);
                        if du * du + dv * dv <= probe_r * probe_r + 1e-12 {
                            let pt = make_pt(z, c_pull + du, c_trans + dv);
                            if analysis::part_contains(part, pt) {
                                blocked_cells += 1;
                                for a in 0..3 {
                                    blk_low[a] = blk_low[a].min(pt[a] - 0.5 * pitch);
                                    blk_high[a] = blk_high[a].max(pt[a] + 0.5 * pitch);
                                }
                            }
                        }
                    }
                }
            }
            checks.push(Check {
                plan: None,
                adopted: true,
                locations: if blocked_cells == 0 {
                    Vec::new()
                } else {
                    vec![Location {
                        min: blk_low,
                        max: blk_high,
                    }]
                },
                rule: Rule::StrapStrength,
                status: if blocked_cells == 0 {
                    Status::Pass
                } else {
                    Status::Fail
                },
                target: format!("{}/passage", strap.id),
                message: if blocked_cells == 0 {
                    format!(
                        "strap bore Ø{:.2} mm is clear across [{:.2}, {:.2}] mm",
                        strap.bore_mm, strap.span[0], strap.span[1]
                    )
                } else {
                    format!(
                        "strap bore Ø{:.2} mm is obstructed ({blocked_cells} sample point(s) blocked across [{:.2}, {:.2}] mm); 1 location(s)",
                        strap.bore_mm, strap.span[0], strap.span[1]
                    )
                },
            });

            // 2. <id>/ligament: 引張方向のリガメント厚さと両脇の耳厚さを積分し、せん断・曲げ・純引張と積層剥離を判定。
            let max_march = (4.0 * strap.bore_mm).max(20.0);
            let march_steps = ((max_march / pitch).ceil() as usize).max(1);
            let march_thickness = |z: f64, dir_u: f64, dir_v: f64| -> f64 {
                let mut started = false;
                let mut width = 0.0;
                for step in 1..=march_steps {
                    let dist = bore_r + (step as f64 - 0.5) * pitch;
                    let pt = make_pt(z, c_pull + dir_u * dist, c_trans + dir_v * dist);
                    if analysis::part_contains(part, pt) {
                        started = true;
                        width += pitch;
                    } else if started || step > 2 {
                        break;
                    }
                }
                width
            };
            let mut area_ahead = 0.0f64;
            let mut area_side_pos = 0.0f64;
            let mut area_side_neg = 0.0f64;
            for iz in 0..n_z {
                let z = strap.span[0] + (iz as f64 + 0.5) * dz;
                area_ahead += march_thickness(z, pull_sign, 0.0) * dz;
                area_side_pos += march_thickness(z, 0.0, 1.0) * dz;
                area_side_neg += march_thickness(z, 0.0, -1.0) * dz;
            }
            let span_len = strap.span[1] - strap.span[0];
            let eff_edge_mm = area_ahead / span_len;
            let area_net = area_side_pos + area_side_neg;
            let lug_loc = {
                let p_a = make_pt(strap.span[0], c_pull - bore_r - 2.0, c_trans - bore_r - 2.0);
                let p_b = make_pt(
                    strap.span[1],
                    c_pull + pull_sign * (bore_r + eff_edge_mm.max(2.0)),
                    c_trans + bore_r + 2.0,
                );
                Location {
                    min: std::array::from_fn(|a| p_a[a].min(p_b[a])),
                    max: std::array::from_fn(|a| p_a[a].max(p_b[a])),
                }
            };

            let open_notch = area_ahead <= 1e-6 || area_side_pos <= 1e-6 || area_side_neg <= 1e-6;
            let (sigma_tear, sigma_bend, sigma_net, governing_mpa) = if open_notch {
                (f64::INFINITY, f64::INFINITY, f64::INFINITY, f64::INFINITY)
            } else {
                // 二面せん断引き抜きのvon Mises相当応力: √3 · F / (2 · A_ahead)
                let tear = 3.0_f64.sqrt() * strap.pull_newtons / (2.0 * area_ahead);
                // 両端拘束ブリッジの中央集中荷重による曲げ応力: (F·d/8) / (B·e²/6) = 3·F·d / (4·B·e²)
                let bend = 0.75 * strap.pull_newtons * strap.bore_mm
                    / (span_len * eff_edge_mm * eff_edge_mm);
                // 両脇リガメントの純引張応力: F / A_net
                let net = strap.pull_newtons / area_net;
                (tear, bend, net, tear.max(bend).max(net))
            };

            for plan in &part.manufacturing {
                let adopted = plan.id == part.adopted;
                let mat_id = plan
                    .material
                    .as_ref()
                    .or(part.material.as_ref())
                    .ok_or("validated strap hole lost its material")?;
                let mat = self
                    .materials
                    .iter()
                    .find(|m| &m.id == mat_id)
                    .ok_or("validated strap hole lost its material entry")?;
                let allow_in_plane = mat
                    .allowable_stress_mpa
                    .ok_or("missing allowable_stress_mpa")?
                    / strap.safety_factor;
                let (allowable_mpa, layer_note) = if plan.process.layering().is_some() {
                    let allow_inter = mat
                        .interlayer_allowable_stress_mpa
                        .ok_or("missing interlayer_allowable_stress_mpa")?
                        / strap.safety_factor;
                    let build = plan.orientation.build_vector();
                    let pull_v = strap.pull_direction.vector();
                    let cos_sq = (0..3)
                        .map(|i| build[i] * pull_v[i])
                        .sum::<f64>()
                        .powi(2)
                        .min(1.0);
                    let inv_sq =
                        ((1.0 - cos_sq) / allow_in_plane).powi(2) + (cos_sq / allow_inter).powi(2);
                    let eff = 1.0 / inv_sq.sqrt();
                    let angle = cos_sq.sqrt().acos().to_degrees();
                    (
                        eff,
                        format!(
                            "pull {} is {angle:.1}° from build direction ({})",
                            strap.pull_direction, plan.orientation
                        ),
                    )
                } else {
                    (
                        allow_in_plane,
                        format!("isotropic {} plan", plan.process.name()),
                    )
                };
                let passed = !open_notch && governing_mpa <= allowable_mpa;
                checks.push(Check {
                    plan: Some(plan.id.clone()),
                    adopted,
                    locations: if passed { Vec::new() } else { vec![lug_loc] },
                    rule: Rule::StrapStrength,
                    status: if passed { Status::Pass } else { Status::Fail },
                    target: format!("{}/ligament", strap.id),
                    message: if open_notch {
                        format!(
                            "strap lug breaks open around bore (front ligament {:.2} mm², side ligaments {:.2}/{:.2} mm²; plan {}); 1 location(s)",
                            area_ahead, area_side_pos, area_side_neg, plan.id
                        )
                    } else {
                        let suffix = if passed { "" } else { "; 1 location(s)" };
                        format!(
                            "governing lug stress {:.2} MPa (tear-out {:.2}, bridge bending {:.2}, net tension {:.2} MPa at {:.1} N, edge {:.2} mm); allowable {:.2} MPa (SF {:.1}; {layer_note}; plan {}){suffix}",
                            governing_mpa,
                            sigma_tear,
                            sigma_bend,
                            sigma_net,
                            strap.pull_newtons,
                            eff_edge_mm,
                            allowable_mpa,
                            strap.safety_factor,
                            plan.id,
                        )
                    },
                });
            }
        }
        Ok(checks)
    }

    /// 製造寸法公差と温度変化 (定常熱伝導FEMまたは運転温度指定) の熱膨張差を重ね合わせ、
    /// 最悪条件 (Worst-Case) と二乗和平方根 (RSS) の隙間を検証する。
    pub fn evaluate_tolerances(&self) -> Result<Vec<Check>, String> {
        self.validate()?;
        let mut checks = Vec::new();
        for tol in &self.tolerances {
            let part = self
                .parts
                .iter()
                .find(|p| p.id == tol.part)
                .ok_or("validated tolerance lost its part")?;
            let wc_band = tol.part_tolerance_mm + tol.mate_tolerance_mm;
            let rss_band = (tol.part_tolerance_mm.powi(2) + tol.mate_tolerance_mm.powi(2)).sqrt();

            let (thermal_shift_mm, temp_note) = if let Some(t_ref) = tol.reference_temperature_c {
                let t_op = if let Some(t) = tol.operating_temperature_c {
                    t
                } else if let Some(tc_id) = &tol.thermal_case {
                    match analysis::solve_thermal_judged_max_c(self, tc_id) {
                        Ok(max_c) => max_c,
                        Err(reason) => {
                            checks.push(Check {
                                plan: None,
                                adopted: true,
                                locations: Vec::new(),
                                rule: Rule::DimensionalTolerance,
                                status: Status::NotEvaluated,
                                target: tol.id.clone(),
                                message: format!(
                                    "not evaluated: coupled thermal_case {tc_id} could not be resolved ({reason})"
                                ),
                            });
                            continue;
                        }
                    }
                } else {
                    t_ref
                };
                let part_cte = part
                    .material_id()
                    .and_then(|id| self.materials.iter().find(|m| &m.id == id))
                    .and_then(|m| m.thermal_expansion_per_k)
                    .ok_or("validated tolerance lost part CTE")?;
                let mate_cte = if let Some(mate_id) = &tol.mate {
                    self.parts
                        .iter()
                        .find(|p| &p.id == mate_id)
                        .and_then(Part::material_id)
                        .and_then(|id| self.materials.iter().find(|m| &m.id == id))
                        .and_then(|m| m.thermal_expansion_per_k)
                        .ok_or("validated tolerance lost mate CTE")?
                } else {
                    tol.mate_thermal_expansion_per_k
                        .ok_or("validated tolerance lost external mate CTE")?
                };
                let (alpha_outer, alpha_inner) = if tol.part_is_outer {
                    (part_cte, mate_cte)
                } else {
                    (mate_cte, part_cte)
                };
                let delta_t = t_op - t_ref;
                let shift = tol.nominal_dimension_mm * (alpha_outer - alpha_inner) * delta_t;
                (
                    shift,
                    format!(
                        "; thermal shift {:+.4} mm from {t_ref:.1} °C to {t_op:.1} °C (Δα {:+.1e} /K)",
                        shift,
                        alpha_outer - alpha_inner
                    ),
                )
            } else {
                (0.0, String::new())
            };

            let cold_gap = tol.nominal_gap_mm;
            let hot_gap = tol.nominal_gap_mm + thermal_shift_mm;
            let min_mean = cold_gap.min(hot_gap);
            let max_mean = cold_gap.max(hot_gap);
            let worst_min = min_mean - wc_band;
            let worst_max = max_mean + wc_band;
            let rss_min = min_mean - rss_band;
            let rss_max = max_mean + rss_band;

            let mut problems = Vec::new();
            if worst_min < tol.min_gap_mm - 1e-9 {
                problems.push(format!(
                    "worst-case min gap {worst_min:.4} mm < required {:.4} mm",
                    tol.min_gap_mm
                ));
            }
            if let Some(limit_max) = tol.max_gap_mm
                && worst_max > limit_max + 1e-9
            {
                problems.push(format!(
                    "worst-case max gap {worst_max:.4} mm > allowed {limit_max:.4} mm"
                ));
            }
            let max_clause = match tol.max_gap_mm {
                Some(limit) => format!(", max ≤ {limit:.4} mm"),
                None => String::new(),
            };
            let summary = format!(
                "worst-case gap [{worst_min:.4}, {worst_max:.4}] mm, RSS [{rss_min:.4}, {rss_max:.4}] mm (nominal {:.4} mm ±{:.4}/±{:.4} mm over {:.2} mm; required min ≥ {:.4} mm{max_clause}{temp_note}; source: {})",
                tol.nominal_gap_mm,
                tol.part_tolerance_mm,
                tol.mate_tolerance_mm,
                tol.nominal_dimension_mm,
                tol.min_gap_mm,
                tol.source.trim(),
            );
            checks.push(Check {
                plan: None,
                adopted: true,
                locations: Vec::new(),
                rule: Rule::DimensionalTolerance,
                status: if problems.is_empty() {
                    Status::Pass
                } else {
                    Status::Fail
                },
                target: tol.id.clone(),
                message: if problems.is_empty() {
                    summary
                } else {
                    format!("{}; {summary}", problems.join("; "))
                },
            });
        }
        Ok(checks)
    }
}

/// 検出箇所の軸平行box。単位はmm。図示と、利用者が修正箇所を特定するために使う。
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Location {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

/// 1つのcheckが持つ検出箇所の上限。大きい順に残し、総数はmessageに書く。
pub const MAX_LOCATIONS: usize = 20;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Check {
    pub rule: Rule,
    pub status: Status,
    pub target: String,
    pub message: String,
    /// 検出箇所。位置を持たないcheckと、passのcheckでは空。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub locations: Vec<Location>,
    /// 製造案に依る検査では、その製造案のid。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plan: Option<String>,
    /// 採用した製造案の検査か、製造案に依らない検査か。偽なら比較のための結果であり、
    /// 出力の可否に用いない。
    #[serde(default = "adopted_default", skip_serializing_if = "is_adopted")]
    pub adopted: bool,
}

fn adopted_default() -> bool {
    true
}

fn is_adopted(adopted: &bool) -> bool {
    *adopted
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Report {
    pub checks: Vec<Check>,
    pub required: Vec<Rule>,
}

impl Report {
    /// 未実施の必須検査を成功扱いしない。幾何学的証拠の真正性はbackendの責務。
    /// 採用していない製造案の検査は比較のための結果であり、可否に用いない。
    pub fn export_allowed(&self) -> bool {
        let adopted: Vec<&Check> = self.checks.iter().filter(|c| c.adopted).collect();
        !adopted.iter().any(|c| c.status == Status::Fail)
            && self.required.iter().all(|rule| {
                let checks: Vec<_> = adopted.iter().filter(|c| c.rule == *rule).collect();
                !checks.is_empty() && checks.iter().all(|c| c.status == Status::Pass)
            })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plate() -> Shape {
        Shape::Box {
            min: [0.; 3],
            max: [10., 10., 2.],
        }
    }

    fn test_plan(id: &str, up: Direction) -> ManufacturingPlan {
        ManufacturingPlan {
            id: id.into(),
            material: None,
            process: Process::Fdm {
                min_wall_mm: 1.2,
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

    /// v10のJSONをv9の形にする。製造案を外し、部品の採用した製造案の値をPolicyへ戻す。
    fn as_v9(value: &mut Value) {
        let mut plan = None;
        for part in value["parts"].as_array_mut().unwrap() {
            let part = part.as_object_mut().unwrap();
            plan = part.remove("manufacturing").map(|plans| plans[0].clone());
            part.remove("adopted");
        }
        let plan = plan.unwrap();
        let policy = value["policy"].as_object_mut().unwrap();
        for key in ["min_wall_mm", "overhang_angle_deg", "bridge_max_mm"] {
            policy.insert(key.into(), plan["process"][key].clone());
        }
        policy.insert("build_direction".into(), plan["orientation"]["up"].clone());
        value["schema_version"] = json!(9);
    }

    #[test]
    fn schema_v9_moves_the_policy_into_a_plan_per_part() {
        let mut value = serde_json::to_value(two_parts()).unwrap();
        as_v9(&mut value);
        value["policy"]["min_wall_mm"] = json!(2.0);
        value["policy"]["build_direction"] = json!("minus_y");
        let model = Model::from_json(&value.to_string()).unwrap();
        assert_eq!(model.schema_version, SCHEMA_VERSION);
        for part in &model.parts {
            assert_eq!(part.adopted, "v9_policy");
            let plan = part.adopted_plan().unwrap();
            assert_eq!(plan.process.min_wall_mm(), 2.0);
            assert_eq!(plan.orientation.up, Direction::MinusY);
        }
        // v9が持たない項目は受理しない。
        let mut invalid = value.clone();
        invalid["parts"][0]["adopted"] = json!("fdm");
        assert!(Model::from_json(&invalid.to_string()).is_err());
        // v9の既定値はv9の既定と同じ値になる。
        let mut defaults = value.clone();
        for key in [
            "min_wall_mm",
            "build_direction",
            "overhang_angle_deg",
            "bridge_max_mm",
        ] {
            defaults["policy"].as_object_mut().unwrap().remove(key);
        }
        let model = Model::from_json(&defaults.to_string()).unwrap();
        let plan = model.parts[0].adopted_plan().unwrap();
        assert_eq!(
            plan.process,
            Process::Fdm {
                min_wall_mm: 1.2,
                overhang_angle_deg: 45.0,
                bridge_max_mm: 5.0,
                max_support_ratio: None,
                min_support_access_mm: None,
                min_bed_area_mm2: None,
            }
        );
        assert_eq!(plan.orientation.up, Direction::PlusZ);
    }

    #[test]
    fn manufacturing_plans_are_validated() {
        type Edit = fn(&mut Model);
        fn milling(setups: &[Direction]) -> Process {
            Process::Milling {
                min_wall_mm: 1.0,
                tool_diameter_mm: 3.0,
                tool_length_mm: 20.0,
                additional_setups: setups.iter().map(|up| Orientation::facing(*up)).collect(),
            }
        }
        let cases: [(&str, Edit); 12] = [
            ("no plan", |m| m.parts[0].manufacturing.clear()),
            ("unknown adopted plan", |m| {
                m.parts[0].adopted = "resin".into()
            }),
            ("duplicate plan id", |m| {
                let plan = m.parts[0].manufacturing[0].clone();
                m.parts[0].manufacturing.push(plan);
            }),
            ("turn out of range", |m| {
                m.parts[0].manufacturing[0].orientation.turn_deg = 360.0
            }),
            ("tilt out of range", |m| {
                m.parts[0].manufacturing[0].orientation.tilt_deg = 91.0
            }),
            ("negative wall", |m| {
                m.parts[0].manufacturing[0].process = Process::Fdm {
                    min_wall_mm: -1.0,
                    overhang_angle_deg: 45.0,
                    bridge_max_mm: 5.0,
                    max_support_ratio: None,
                    min_support_access_mm: None,
                    min_bed_area_mm2: None,
                }
            }),
            ("unknown plan material", |m| {
                m.parts[0].manufacturing[0].material = Some("abs".into())
            }),
            ("setup repeats the first direction", |m| {
                m.parts[0].manufacturing[0].process = milling(&[Direction::PlusZ])
            }),
            ("more setups than directions", |m| {
                m.parts[0].manufacturing[0].process = milling(&[
                    Direction::MinusX,
                    Direction::PlusX,
                    Direction::MinusY,
                    Direction::PlusY,
                    Direction::MinusZ,
                    Direction::MinusZ,
                ])
            }),
            ("tilted milling setup", |m| {
                let mut process = milling(&[Direction::MinusZ]);
                if let Process::Milling {
                    additional_setups, ..
                } = &mut process
                {
                    additional_setups[0].tilt_deg = 30.0;
                }
                m.parts[0].manufacturing[0].process = process;
            }),
            ("zero tool", |m| {
                m.parts[0].manufacturing[0].process = Process::Milling {
                    min_wall_mm: 1.0,
                    tool_diameter_mm: 0.0,
                    tool_length_mm: 20.0,
                    additional_setups: vec![],
                }
            }),
            ("max wall below min wall", |m| {
                m.parts[0].manufacturing[0].process = Process::Molding {
                    min_wall_mm: 2.0,
                    max_wall_mm: 1.5,
                }
            }),
        ];
        let mut valid = model();
        valid.parts[0].manufacturing[0].process = milling(&[Direction::MinusZ, Direction::PlusX]);
        valid.validate().unwrap();
        for (name, mutate) in cases {
            let mut m = model();
            mutate(&mut m);
            assert!(m.validate().is_err(), "{name}");
        }
    }

    #[test]
    fn schema_v10_has_no_milling_or_molding() {
        let mut value = serde_json::to_value(two_parts()).unwrap();
        value["schema_version"] = json!(10);
        without_tilt(&mut value);
        let model = Model::from_json(&value.to_string()).unwrap();
        assert_eq!(model.schema_version, SCHEMA_VERSION);
        value["parts"][0]["manufacturing"][0]["process"] = json!({
            "kind": "molding", "min_wall_mm": 1.0, "max_wall_mm": 3.0,
        });
        let error = Model::from_json(&value.to_string()).unwrap_err();
        assert!(error.contains("does not define process molding"), "{error}");
    }

    /// v11以前の姿勢は`tilt_deg`を持たない。
    fn without_tilt(value: &mut Value) {
        for part in value["parts"].as_array_mut().unwrap() {
            for plan in part["manufacturing"].as_array_mut().unwrap() {
                plan["orientation"]
                    .as_object_mut()
                    .unwrap()
                    .remove("tilt_deg");
            }
        }
    }

    #[test]
    fn schema_v11_has_no_tilt() {
        let mut value = serde_json::to_value(two_parts()).unwrap();
        value["schema_version"] = json!(11);
        without_tilt(&mut value);
        let model = Model::from_json(&value.to_string()).unwrap();
        assert_eq!(model.schema_version, SCHEMA_VERSION);
        value["parts"][0]["manufacturing"][0]["orientation"]["tilt_deg"] = json!(30.0);
        let error = Model::from_json(&value.to_string()).unwrap_err();
        assert!(error.contains("does not define tilt_deg"), "{error}");
    }

    #[test]
    fn orientation_rotates_up_to_the_machine_z() {
        for up in Direction::ALL {
            let orientation = Orientation::facing(up);
            let build = orientation.build_vector();
            assert_eq!(build, up.vector(), "{up}");
            // 行列式は1である (鏡映を含まない)。
            let m = orientation.rotation();
            let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
            assert!((det - 1.0).abs() < 1e-12, "{up}: {det}");
        }
        // +Zから、+Z周りに90°回してからX軸周りに30°傾ける。積層方向は組立座標の
        // (sin30°, 0, cos30°) となる。
        let tilted = Orientation {
            up: Direction::PlusZ,
            turn_deg: 90.0,
            tilt_deg: 30.0,
        };
        let build = tilted.build_vector();
        let expected = [0.5, 0.0, 3f64.sqrt() / 2.0];
        for axis in 0..3 {
            assert!((build[axis] - expected[axis]).abs() < 1e-12, "{build:?}");
        }
    }

    #[test]
    fn checks_of_other_plans_do_not_block_export() {
        let check = |adopted: bool, status: Status| Check {
            plan: Some(if adopted { "fdm" } else { "resin" }.into()),
            adopted,
            locations: Vec::new(),
            rule: Rule::SupportFree,
            status,
            target: "base".into(),
            message: String::new(),
        };
        let report = Report {
            required: vec![Rule::SupportFree],
            checks: vec![check(true, Status::Pass), check(false, Status::Fail)],
        };
        assert!(report.export_allowed());
        let blocked = Report {
            required: vec![Rule::SupportFree],
            checks: vec![check(false, Status::Pass)],
        };
        // 採用した製造案の結果が無ければ、必須のruleは評価されていない。
        assert!(!blocked.export_allowed());
    }

    #[test]
    fn snap_layer_follows_the_plan_of_the_part() {
        let mut m = with_snap();
        let layer = |m: &Model| {
            m.evaluate_snap_fits()
                .unwrap()
                .into_iter()
                .find(|c| c.target.ends_with("/layer"))
                .unwrap()
                .status
        };
        // 梁は+zから-zへ伸びる。部品の製造案を横向きにすれば積層面に沿う。
        m.parts[1].manufacturing[0].orientation.up = Direction::PlusZ;
        assert_eq!(layer(&m), Status::Fail);
        m.parts[1].manufacturing[0].orientation.up = Direction::PlusX;
        assert_eq!(layer(&m), Status::Pass);
        // 他の部品の製造案は関係しない。
        m.parts[0].manufacturing[0].orientation.up = Direction::PlusY;
        m.parts[1].manufacturing[0].orientation.up = Direction::MinusZ;
        assert_eq!(layer(&m), Status::Fail);
        // 傾けた姿勢では、積層方向との角が45°以上なら通る。
        m.parts[1].manufacturing[0].orientation.tilt_deg = 50.0;
        assert_eq!(layer(&m), Status::Pass);
        m.parts[1].manufacturing[0].orientation.tilt_deg = 30.0;
        assert_eq!(layer(&m), Status::Fail);
    }

    fn model() -> Model {
        Model {
            schema_version: SCHEMA_VERSION,
            units: Units::Mm,
            parts: vec![Part {
                id: "base".into(),
                features: vec![Feature {
                    id: "plate".into(),
                    role: Role::Base,
                    operation: Operation::Add,
                    shape: plate(),
                    rotation: None,
                }],
                material: None,
                manufacturing: vec![test_plan("fdm", Direction::PlusZ)],
                adopted: "fdm".into(),
            }],
            keepouts: vec![],
            sweeps: vec![],
            assembly: Assembly::default(),
            fasteners: vec![],
            materials: vec![],
            snap_fits: vec![],
            connectors: vec![],
            joints: vec![],
            strap_holes: vec![],
            tolerances: vec![],
            analyses: Analyses::default(),
            policy: Policy {
                min_feature_mm: 1.2,
                mesh_volume_tolerance: 0.01,
                voxel_mm: 0.2,
                min_neck_mm: 1.2,
                required: vec![Rule::SingleSolid],
            },
        }
    }

    fn set_max(model: &mut Model, axis: usize, value: f64) {
        if let Shape::Box { max, .. } = &mut model.parts[0].features[0].shape {
            max[axis] = value;
        }
    }

    #[test]
    fn json_round_trip() {
        let json = serde_json::to_string(&model()).unwrap();
        assert!(Model::from_json(&json).is_ok());
    }

    #[test]
    fn preflight_is_not_geometry_approval() {
        assert!(!model().preflight().unwrap().export_allowed());
    }

    #[test]
    fn thin_feature_fails() {
        let mut m = model();
        set_max(&mut m, 2, 0.4);
        assert_eq!(m.preflight().unwrap().checks[0].status, Status::Fail);
    }

    #[test]
    fn boundary_thickness_passes() {
        let mut m = model();
        set_max(&mut m, 2, 1.2);
        assert_eq!(m.preflight().unwrap().checks[0].status, Status::Pass);
    }

    #[test]
    fn invalid_numbers_rejected() {
        for n in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1., 0., 1e7] {
            let mut m = model();
            set_max(&mut m, 0, n);
            assert!(m.validate().is_err());
        }
    }

    #[test]
    fn invalid_policy_rejected() {
        for n in [f64::NAN, f64::INFINITY, -1., 0.] {
            let mut m = model();
            m.policy.min_feature_mm = n;
            assert!(m.validate().is_err());
        }
        for n in [f64::NAN, f64::INFINITY, -1., 1.5] {
            let mut m = model();
            m.policy.mesh_volume_tolerance = n;
            assert!(m.validate().is_err());
        }
    }

    #[test]
    fn mesh_volume_tolerance_defaults_when_absent() {
        let mut value = serde_json::to_value(model()).unwrap();
        as_v9(&mut value);
        value["policy"]
            .as_object_mut()
            .unwrap()
            .remove("mesh_volume_tolerance");
        let restored = Model::from_json(&value.to_string()).unwrap();
        assert_eq!(restored.policy.mesh_volume_tolerance, 0.01);
    }

    #[test]
    fn duplicate_ids_rejected() {
        let mut m = model();
        m.parts.push(m.parts[0].clone());
        assert!(m.validate().is_err());
    }

    #[test]
    fn empty_or_cut_only_part_rejected() {
        let mut m = model();
        m.parts[0].features[0].operation = Operation::Cut;
        assert!(m.validate().is_err());
        m.parts.clear();
        assert!(m.validate().is_err());
    }

    #[test]
    fn unsafe_names_rejected() {
        for id in ["../escape", "a/b", "", "CON", "con", "lpt1", "a.b", "a\\b"] {
            assert!(!identifier(id));
        }
        assert!(identifier("board_tray"));
    }

    #[test]
    fn unknown_fields_and_version_rejected() {
        let mut m = model();
        m.schema_version = SCHEMA_VERSION + 1;
        assert!(m.validate().is_err());
        assert!(
            serde_json::from_str::<Shape>(r#"{"kind":"box","min":[0,0,0],"max":[1,1,1],"typo":1}"#)
                .is_err()
        );
        assert!(serde_json::from_str::<Shape>(r#"{"min":[0,0,0],"max":[1,1,1]}"#).is_err());
    }

    #[test]
    fn cylinder_measures_diameter_and_height() {
        let shape = Shape::Cylinder {
            axis: Axis::Z,
            center: [5., 5.],
            radius: 1.6,
            span: [0., 10.],
        };
        assert_eq!(shape.minimum_dimension(), 3.2);
        let (low, high) = shape.aabb();
        assert_eq!(low, [3.4, 3.4, 0.]);
        assert_eq!(high, [6.6, 6.6, 10.]);
        assert!(shape.validate().is_ok());
    }

    #[test]
    fn cylinder_axes_place_the_centre_on_the_perpendicular_plane() {
        for (axis, expected_low, expected_high) in [
            (Axis::X, [0., 1., 3.], [10., 3., 5.]),
            (Axis::Y, [1., 0., 3.], [3., 10., 5.]),
            (Axis::Z, [1., 3., 0.], [3., 5., 10.]),
        ] {
            let shape = Shape::Cylinder {
                axis,
                center: [2., 4.],
                radius: 1.,
                span: [0., 10.],
            };
            let (low, high) = shape.aabb();
            assert_eq!((low, high), (expected_low, expected_high), "{axis:?}");
        }
    }

    #[test]
    fn invalid_cylinders_rejected() {
        let base = |radius: f64, span: [f64; 2]| Shape::Cylinder {
            axis: Axis::Z,
            center: [0., 0.],
            radius,
            span,
        };
        for shape in [
            base(0., [0., 10.]),
            base(-1., [0., 10.]),
            base(f64::NAN, [0., 10.]),
            base(0.0004, [0., 10.]),
            base(1., [0., 0.0005]),
            base(1., [10., 0.]),
            // 半径を足すと座標上限を超える。
            base(2., [0., 10.]).shifted(1e6),
        ] {
            assert!(shape.validate().is_err(), "{shape:?}");
        }
    }

    impl Shape {
        /// testで境界条件を作るため、垂直平面上の中心を移動する。
        fn shifted(self, offset: f64) -> Self {
            match self {
                Self::Cylinder {
                    axis,
                    center,
                    radius,
                    span,
                } => Self::Cylinder {
                    axis,
                    center: [center[0] + offset, center[1] + offset],
                    radius,
                    span,
                },
                other => other,
            }
        }
    }

    /// 床 (z < 2) と壁 (x < 2) の内角を埋める半径2 mmの丸み。
    fn corner_fillet() -> Shape {
        Shape::Fillet {
            axis: Axis::Y,
            edge: [2.0, 2.0],
            radius: 2.0,
            span: [0.0, 10.0],
            toward: [Direction::PlusX, Direction::PlusZ],
        }
    }

    #[test]
    fn fillet_fills_the_corner_outside_the_arc() {
        let fillet = corner_fillet();
        // 辺の近くは埋まり、円の中心 (4, 4) の近くは空く。
        assert!(fillet.contains([2.1, 5.0, 2.1]));
        assert!(!fillet.contains([3.9, 5.0, 3.9]));
        // 円弧の外側で正方形の内側。
        assert!(fillet.contains([2.1, 5.0, 3.0]));
        // 正方形の外と、軸方向の範囲の外。
        assert!(!fillet.contains([1.9, 5.0, 2.1]));
        assert!(!fillet.contains([2.1, 10.5, 2.1]));
        let (low, high) = fillet.aabb();
        assert_eq!((low, high), ([2.0, 0.0, 2.0], [4.0, 10.0, 4.0]));
        assert_eq!(fillet.minimum_dimension(), 2.0);

        // 凸の辺を丸めるcutは、角から内側へ向ける。
        let rounding = Shape::Fillet {
            axis: Axis::Z,
            edge: [10.0, 10.0],
            radius: 3.0,
            span: [0.0, 5.0],
            toward: [Direction::MinusX, Direction::MinusY],
        };
        assert!(rounding.contains([9.9, 9.9, 1.0]));
        assert!(!rounding.contains([7.5, 7.5, 1.0]));
        assert_eq!(rounding.aabb(), ([7.0, 7.0, 0.0], [10.0, 10.0, 5.0]));
    }

    #[test]
    fn fillet_directions_follow_the_plane_order() {
        let invalid = |shape: Shape| {
            let mut m = model();
            m.parts[0].features.push(Feature {
                id: "round".into(),
                role: Role::Generic,
                operation: Operation::Add,
                shape,
                rotation: None,
            });
            m.validate()
        };
        let Shape::Fillet {
            axis, edge, span, ..
        } = corner_fillet()
        else {
            unreachable!()
        };
        // 軸Yの面はx、zの順。
        let swapped = Shape::Fillet {
            axis,
            edge,
            radius: 2.0,
            span,
            toward: [Direction::PlusZ, Direction::PlusX],
        };
        assert!(invalid(swapped).unwrap_err().contains("toward"));
        let along = Shape::Fillet {
            axis,
            edge,
            radius: 2.0,
            span,
            toward: [Direction::PlusX, Direction::PlusY],
        };
        assert!(invalid(along).is_err());
        let tiny = Shape::Fillet {
            axis,
            edge,
            radius: 0.0001,
            span,
            toward: [Direction::PlusX, Direction::PlusZ],
        };
        assert!(invalid(tiny).unwrap_err().contains("radius"));
        assert!(invalid(corner_fillet()).is_ok());
    }

    #[test]
    fn fillet_is_not_a_sweep_shape() {
        let mut m = model();
        m.sweeps.push(Sweep {
            id: "tool".into(),
            shape: Some(corner_fillet()),
            keepout: None,
            direction: Direction::PlusZ,
            distance_mm: Distance::Keyword(DistanceKeyword::Exit),
            after_step: None,
        });
        assert!(m.validate().unwrap_err().contains("box or a cylinder"));
    }

    #[test]
    fn schema_13_cannot_contain_fillets() {
        let mut m = model();
        let mut value = serde_json::to_value(&m).unwrap();
        value["schema_version"] = 13.into();
        assert_eq!(
            Model::from_json(&value.to_string()).unwrap().schema_version,
            SCHEMA_VERSION
        );
        m.parts[0].features.push(Feature {
            id: "round".into(),
            role: Role::Generic,
            operation: Operation::Add,
            shape: corner_fillet(),
            rotation: None,
        });
        let mut value = serde_json::to_value(&m).unwrap();
        value["schema_version"] = 13.into();
        assert!(
            Model::from_json(&value.to_string())
                .unwrap_err()
                .contains("fillet")
        );
    }

    fn corner_chamfer() -> Shape {
        Shape::Chamfer {
            axis: Axis::Y,
            edge: [2.0, 2.0],
            distances: [2.0, 4.0],
            span: [0.0, 10.0],
            toward: [Direction::PlusX, Direction::PlusZ],
        }
    }

    #[test]
    fn chamfer_fills_triangle_with_asymmetric_distances() {
        let chamfer = corner_chamfer();
        // 直線 (x - 2)/2 + (z - 2)/4 <= 1 の内側と境界は含まれ、外側は除かれる。
        assert!(chamfer.contains([2.1, 5.0, 2.1]));
        assert!(chamfer.contains([3.0, 5.0, 4.0]));
        assert!(!chamfer.contains([3.1, 5.0, 4.1]));
        assert!(!chamfer.contains([1.9, 5.0, 2.1]));
        assert!(!chamfer.contains([2.1, 10.5, 2.1]));
        assert_eq!(chamfer.aabb(), ([2.0, 0.0, 2.0], [4.0, 10.0, 6.0]));
        assert_eq!(chamfer.minimum_dimension(), 2.0);

        let bevel = Shape::Chamfer {
            axis: Axis::Z,
            edge: [10.0, 10.0],
            distances: [3.0, 3.0],
            span: [0.0, 1.5],
            toward: [Direction::MinusX, Direction::MinusY],
        };
        assert!(bevel.contains([8.5, 8.5, 1.0]));
        assert!(!bevel.contains([8.4, 8.4, 1.0]));
        assert_eq!(bevel.aabb(), ([7.0, 7.0, 0.0], [10.0, 10.0, 1.5]));
        assert_eq!(bevel.minimum_dimension(), 1.5);
    }

    #[test]
    fn chamfer_validates_directions_and_distances() {
        let invalid = |shape: Shape| {
            let mut m = model();
            m.parts[0].features.push(Feature {
                id: "bevel".into(),
                role: Role::Generic,
                operation: Operation::Add,
                shape,
                rotation: None,
            });
            m.validate()
        };
        for bad in [
            Shape::Chamfer {
                axis: Axis::Y,
                edge: [2.0, 2.0],
                distances: [2.0, 2.0],
                span: [0.0, 10.0],
                toward: [Direction::PlusZ, Direction::PlusX],
            },
            Shape::Chamfer {
                axis: Axis::Y,
                edge: [2.0, 2.0],
                distances: [2.0, 2.0],
                span: [0.0, 10.0],
                toward: [Direction::PlusX, Direction::PlusY],
            },
            Shape::Chamfer {
                axis: Axis::Y,
                edge: [2.0, 2.0],
                distances: [0.0001, 2.0],
                span: [0.0, 10.0],
                toward: [Direction::PlusX, Direction::PlusZ],
            },
            Shape::Chamfer {
                axis: Axis::Y,
                edge: [2.0, 2.0],
                distances: [2.0, -1.0],
                span: [0.0, 10.0],
                toward: [Direction::PlusX, Direction::PlusZ],
            },
            Shape::Chamfer {
                axis: Axis::Y,
                edge: [2.0, 2.0],
                distances: [2.0, 2.0],
                span: [5.0, 5.0],
                toward: [Direction::PlusX, Direction::PlusZ],
            },
            Shape::Chamfer {
                axis: Axis::Y,
                edge: [1e6, 2.0],
                distances: [2.0, 2.0],
                span: [0.0, 10.0],
                toward: [Direction::PlusX, Direction::PlusZ],
            },
        ] {
            assert!(invalid(bad).is_err());
        }
        assert!(invalid(corner_chamfer()).is_ok());
    }

    #[test]
    fn chamfer_is_not_a_sweep_or_keepout_shape() {
        let mut with_sweep = model();
        with_sweep.sweeps.push(Sweep {
            id: "tool".into(),
            shape: Some(corner_chamfer()),
            keepout: None,
            direction: Direction::PlusZ,
            distance_mm: Distance::Keyword(DistanceKeyword::Exit),
            after_step: None,
        });
        assert!(
            with_sweep
                .validate()
                .unwrap_err()
                .contains("box or a cylinder")
        );

        let mut with_keepout = model();
        with_keepout.keepouts.push(Keepout {
            id: "zone".into(),
            shape: corner_chamfer(),
            clearance_mm: Clearance {
                default: 0.0,
                faces: BTreeMap::new(),
            },
            attached_to: None,
        });
        assert!(with_keepout.validate().unwrap_err().contains("box"));
    }

    #[test]
    fn schema_14_cannot_contain_chamfers_but_accepts_fillets() {
        let mut m = model();
        m.parts[0].features.push(Feature {
            id: "round".into(),
            role: Role::Generic,
            operation: Operation::Add,
            shape: corner_fillet(),
            rotation: None,
        });
        let mut v14_with_fillet = serde_json::to_value(&m).unwrap();
        v14_with_fillet["schema_version"] = 14.into();
        assert_eq!(
            Model::from_json(&v14_with_fillet.to_string())
                .unwrap()
                .schema_version,
            SCHEMA_VERSION
        );

        m.parts[0].features.push(Feature {
            id: "bevel".into(),
            role: Role::Generic,
            operation: Operation::Add,
            shape: corner_chamfer(),
            rotation: None,
        });
        let mut v14_with_chamfer = serde_json::to_value(&m).unwrap();
        v14_with_chamfer["schema_version"] = 14.into();
        assert!(
            Model::from_json(&v14_with_chamfer.to_string())
                .unwrap_err()
                .contains("chamfer")
        );
    }

    #[test]
    fn chamfer_gusset_and_bottom_bevel_pass_support_free() {
        let support_status = |features: Vec<Feature>| {
            let mut m = model();
            m.policy.voxel_mm = 0.2;
            m.parts[0].features = features;
            let checks = voxel::evaluate(&m).unwrap();
            checks
                .into_iter()
                .find(|c| c.rule == Rule::SupportFree)
                .unwrap()
                .status
        };
        let wall = Feature {
            id: "wall".into(),
            role: Role::Wall,
            operation: Operation::Add,
            shape: Shape::Box {
                min: [0.0, 0.0, 0.0],
                max: [2.0, 8.0, 10.0],
            },
            rotation: None,
        };
        let shelf = Feature {
            id: "shelf".into(),
            role: Role::Mount,
            operation: Operation::Add,
            shape: Shape::Box {
                min: [2.0, 0.0, 8.0],
                max: [6.0, 8.0, 10.0],
            },
            rotation: None,
        };
        assert_eq!(
            support_status(vec![wall.clone(), shelf.clone()]),
            Status::Fail
        );
        let gusset = Feature {
            id: "gusset".into(),
            role: Role::Rib,
            operation: Operation::Add,
            shape: Shape::Chamfer {
                axis: Axis::Y,
                edge: [2.0, 8.0],
                distances: [4.0, 4.0],
                span: [0.0, 8.0],
                toward: [Direction::PlusX, Direction::MinusZ],
            },
            rotation: None,
        };
        assert_eq!(support_status(vec![wall, shelf, gusset]), Status::Pass);

        // 格子から0.3 mmずれた位置でも、底辺の45°面取りはsupport_freeを通過し、丸めは失敗する。
        let block = Feature {
            id: "block".into(),
            role: Role::Base,
            operation: Operation::Add,
            shape: Shape::Box {
                min: [0.3, 0.0, 0.0],
                max: [10.3, 8.0, 10.0],
            },
            rotation: None,
        };
        let bottom_fillet = Feature {
            id: "bottom_fillet".into(),
            role: Role::Generic,
            operation: Operation::Cut,
            shape: Shape::Fillet {
                axis: Axis::Y,
                edge: [0.3, 0.0],
                radius: 2.0,
                span: [-1.0, 9.0],
                toward: [Direction::PlusX, Direction::PlusZ],
            },
            rotation: None,
        };
        let bottom_chamfer = Feature {
            id: "bottom_chamfer".into(),
            role: Role::Generic,
            operation: Operation::Cut,
            shape: Shape::Chamfer {
                axis: Axis::Y,
                edge: [0.3, 0.0],
                distances: [2.0, 2.0],
                span: [-1.0, 9.0],
                toward: [Direction::PlusX, Direction::PlusZ],
            },
            rotation: None,
        };
        assert_eq!(
            support_status(vec![block.clone(), bottom_fillet]),
            Status::Fail
        );
        assert_eq!(support_status(vec![block, bottom_chamfer]), Status::Pass);
    }

    #[test]
    fn keepout_must_be_a_box() {
        let mut m = model();
        m.keepouts.push(Keepout {
            id: "pcb".into(),
            shape: Shape::Cylinder {
                axis: Axis::Z,
                center: [0., 0.],
                radius: 1.,
                span: [0., 1.],
            },
            clearance_mm: Clearance {
                default: 0.5,
                faces: BTreeMap::new(),
            },
            attached_to: None,
        });
        assert!(m.validate().is_err());
    }

    #[test]
    fn clearance_falls_back_to_the_default() {
        let clearance = Clearance {
            default: 0.5,
            faces: BTreeMap::from([(Direction::MinusZ, 0.0)]),
        };
        assert_eq!(clearance.for_face(Direction::MinusZ), 0.0);
        assert_eq!(clearance.for_face(Direction::PlusZ), 0.5);
        assert!(clearance.validate().is_ok());
    }

    #[test]
    fn clearance_reads_faces_beside_the_default() {
        let clearance: Clearance =
            serde_json::from_str(r#"{"default":0.5,"minus_z":0.0}"#).unwrap();
        assert_eq!(clearance.for_face(Direction::MinusZ), 0.0);
        assert_eq!(clearance.for_face(Direction::PlusX), 0.5);
        // 面の名前として解釈できないkeyは受理しない。
        assert!(serde_json::from_str::<Clearance>(r#"{"default":0.5,"typo":0.0}"#).is_err());
    }

    fn with_keepout() -> Model {
        let mut m = model();
        m.keepouts.push(Keepout {
            id: "pcb".into(),
            shape: plate(),
            clearance_mm: Clearance {
                default: 0.5,
                faces: BTreeMap::new(),
            },
            attached_to: None,
        });
        m
    }

    fn sweep(id: &str) -> Sweep {
        Sweep {
            id: id.into(),
            shape: None,
            keepout: Some("pcb".into()),
            direction: Direction::PlusZ,
            distance_mm: EXIT,
            after_step: None,
        }
    }

    #[test]
    fn sweeps_are_validated() {
        let driver = Shape::Cylinder {
            axis: Axis::Z,
            center: [5., 5.],
            radius: 1.,
            span: [2., 6.],
        };
        let cases: Vec<(&str, Sweep)> = vec![
            ("duplicate id", sweep("a")),
            (
                "unknown keepout",
                Sweep {
                    keepout: Some("ghost".into()),
                    ..sweep("b")
                },
            ),
            (
                "both shape and keepout",
                Sweep {
                    shape: Some(driver.clone()),
                    ..sweep("b")
                },
            ),
            (
                "neither shape nor keepout",
                Sweep {
                    keepout: None,
                    ..sweep("b")
                },
            ),
            (
                "unknown step",
                Sweep {
                    after_step: Some("open_lid".into()),
                    ..sweep("b")
                },
            ),
            (
                "zero distance",
                Sweep {
                    distance_mm: Distance::Millimetres(0.0),
                    ..sweep("b")
                },
            ),
            ("invalid id", sweep("../b")),
            (
                "invalid shape",
                Sweep {
                    shape: Some(Shape::Box {
                        min: [0.; 3],
                        max: [0.; 3],
                    }),
                    keepout: None,
                    ..sweep("b")
                },
            ),
        ];
        for (name, bad) in cases {
            let mut m = with_keepout();
            m.sweeps = vec![sweep("a"), bad];
            assert!(m.validate().is_err(), "{name}");
        }
        let mut m = with_keepout();
        m.sweeps = vec![
            sweep("a"),
            Sweep {
                shape: Some(driver),
                keepout: None,
                distance_mm: Distance::Millimetres(10.0),
                ..sweep("driver")
            },
        ];
        assert!(m.validate().is_ok());
    }

    #[test]
    fn sweep_after_a_step_refers_to_it() {
        let mut m = two_parts();
        m.keepouts = with_keepout().keepouts;
        m.assembly.steps = vec![step(
            "open_lid",
            &["lid"],
            vec![segment(Direction::PlusZ, EXIT)],
        )];
        m.sweeps = vec![Sweep {
            after_step: Some("open_lid".into()),
            ..sweep("pcb_out")
        }];
        assert!(m.validate().is_ok());
        let json = serde_json::to_string(&m).unwrap();
        assert!(json.contains(r#""after_step":"open_lid""#), "{json}");
        assert!(!json.contains(r#""shape":null"#), "{json}");
    }

    #[test]
    fn schema_v3_access_becomes_sweeps() {
        let v3 = r#"{
            "schema_version": 3,
            "units": "mm",
            "parts": [{"id":"base","features":[
                {"id":"plate","role":"base","operation":"add",
                 "shape":{"kind":"box","min":[0,0,0],"max":[10,10,2]}}
            ]}],
            "keepouts": [{"id":"pcb","shape":{"kind":"box","min":[1,1,1],"max":[2,2,2]},
                          "clearance_mm":{"default":0.5},"access":["plus_z","minus_x"]},
                         {"id":"cable","shape":{"kind":"box","min":[3,3,3],"max":[4,4,4]},
                          "clearance_mm":{"default":0.5},"access":[]}],
            "assembly": {"fit_clearance_mm":0.0,"steps":[]},
            "policy": {"min_feature_mm":1.2,"required":["single_solid"]}
        }"#;
        let model = Model::from_json(v3).unwrap();
        assert_eq!(model.schema_version, SCHEMA_VERSION);
        let ids: Vec<&str> = model.sweeps.iter().map(|s| s.id.as_str()).collect();
        assert_eq!(ids, ["pcb_plus_z", "pcb_minus_x"]);
        for sweep in &model.sweeps {
            assert_eq!(sweep.keepout.as_deref(), Some("pcb"));
            assert_eq!(sweep.distance_mm, EXIT);
            assert!(sweep.after_step.is_none());
        }
        // 重複した方向は同じidの掃引となり、検証で拒否される。
        let duplicated = v3.replace(r#"["plus_z","minus_x"]"#, r#"["plus_z","plus_z"]"#);
        assert!(Model::from_json(&duplicated).is_err());
        // v3はsweepsを定義していない。昇格前の入力に現れたら拒否する。
        let with_sweeps = v3.replace(r#""assembly""#, r#""sweeps": [], "assembly""#);
        assert!(Model::from_json(&with_sweeps).is_err());
    }

    #[test]
    fn upgrade_rejects_an_access_id_that_would_be_too_long() {
        let long = "k".repeat(60);
        let v3 = format!(
            r#"{{"schema_version":3,"units":"mm",
                "parts":[{{"id":"base","features":[{{"id":"plate","role":"base","operation":"add",
                  "shape":{{"kind":"box","min":[0,0,0],"max":[10,10,2]}}}}]}}],
                "keepouts":[{{"id":"{long}","shape":{{"kind":"box","min":[1,1,1],"max":[2,2,2]}},
                  "clearance_mm":{{"default":0.5}},"access":["plus_z"]}}],
                "policy":{{"min_feature_mm":1.2,"required":[]}}}}"#
        );
        let error = Model::from_json(&v3).unwrap_err();
        assert!(error.contains("shorten the keepout id"), "{error}");
    }

    #[test]
    fn schema_v1_is_upgraded() {
        let v1 = r#"{
            "schema_version": 1,
            "units": "mm",
            "parts": [{"id":"base","features":[
                {"id":"plate","role":"base","operation":"add",
                 "bounds":{"min":[0,0,0],"max":[10,10,2]}}
            ]}],
            "keepouts": [{"id":"pcb","bounds":{"min":[1,1,1],"max":[2,2,2]},
                          "clearance_mm":0.25,"access":"plus_z"}],
            "policy": {"min_feature_mm":1.2,"required":["single_solid"]}
        }"#;
        let model = Model::from_json(v1).unwrap();
        assert_eq!(model.schema_version, SCHEMA_VERSION);
        assert!(model.parts[0].features[0].shape.is_box());
        let keepout = &model.keepouts[0];
        assert_eq!(keepout.clearance_mm.for_face(Direction::PlusX), 0.25);
        let ids: Vec<&str> = model.sweeps.iter().map(|s| s.id.as_str()).collect();
        assert_eq!(ids, ["pcb_plus_z"]);
    }

    #[test]
    fn schema_v1_without_access_upgrades_to_no_directions() {
        let v1 = r#"{
            "schema_version": 1,
            "units": "mm",
            "parts": [{"id":"base","features":[
                {"id":"plate","role":"base","operation":"add",
                 "bounds":{"min":[0,0,0],"max":[10,10,2]}}
            ]}],
            "keepouts": [{"id":"pcb","bounds":{"min":[1,1,1],"max":[2,2,2]},
                          "clearance_mm":0.5,"access":null}],
            "policy": {"min_feature_mm":1.2,"required":["single_solid"]}
        }"#;
        assert!(Model::from_json(v1).unwrap().sweeps.is_empty());
    }

    #[test]
    fn unknown_schema_version_rejected() {
        for version in ["0", "9", "\"2\""] {
            let json = format!(
                r#"{{"schema_version":{version},"units":"mm","parts":[],"keepouts":[],
                     "policy":{{"min_feature_mm":1.2,"required":[]}}}}"#
            );
            assert!(Model::from_json(&json).is_err(), "{version}");
        }
    }

    fn two_parts() -> Model {
        let mut m = model();
        m.parts.push(Part {
            id: "lid".into(),
            features: vec![Feature {
                id: "panel".into(),
                role: Role::Generic,
                operation: Operation::Add,
                shape: Shape::Box {
                    min: [0., 0., 2.],
                    max: [10., 10., 4.],
                },
                rotation: None,
            }],
            material: None,
            manufacturing: vec![test_plan("fdm", Direction::PlusZ)],
            adopted: "fdm".into(),
        });
        m
    }

    fn step(id: &str, parts: &[&str], path: Vec<Move>) -> Step {
        Step {
            id: id.into(),
            parts: parts.iter().map(|p| (*p).into()).collect(),
            path,
            fit_clearance_mm: None,
        }
    }

    fn segment(direction: Direction, distance: Distance) -> Move {
        Move {
            direction,
            distance_mm: distance,
        }
    }

    #[test]
    fn schema_v2_is_upgraded_with_an_empty_assembly() {
        let v2 = r#"{
            "schema_version": 2,
            "units": "mm",
            "parts": [{"id":"base","features":[
                {"id":"plate","role":"base","operation":"add",
                 "shape":{"kind":"box","min":[0,0,0],"max":[10,10,2]}}
            ]}],
            "keepouts": [],
            "policy": {"min_feature_mm":1.2,"required":["single_solid"]}
        }"#;
        let model = Model::from_json(v2).unwrap();
        assert_eq!(model.schema_version, SCHEMA_VERSION);
        assert!(model.assembly.steps.is_empty());
        assert_eq!(model.assembly.fit_clearance_mm, 0.0);
        // v2はassemblyを定義していない。昇格前の入力に現れたら拒否する。
        let with_assembly = v2.replace(r#""keepouts": [],"#, r#""keepouts": [], "assembly": {},"#);
        assert!(Model::from_json(&with_assembly).is_err());
    }

    #[test]
    fn assembly_round_trips_numbers_and_exit() {
        let mut m = two_parts();
        m.assembly.fit_clearance_mm = 0.2;
        m.assembly.steps.push(Step {
            fit_clearance_mm: Some(0.3),
            ..step(
                "open_lid",
                &["lid"],
                vec![
                    segment(Direction::PlusX, Distance::Millimetres(5.0)),
                    segment(Direction::PlusZ, EXIT),
                ],
            )
        });
        let json = serde_json::to_string(&m).unwrap();
        assert!(json.contains(r#""distance_mm":5.0"#), "{json}");
        assert!(json.contains(r#""distance_mm":"exit""#), "{json}");
        let back = Model::from_json(&json).unwrap();
        assert_eq!(back.assembly.steps[0].path[1].distance_mm, EXIT);
        assert_eq!(back.assembly.steps[0].fit_clearance_mm, Some(0.3));
    }

    #[test]
    fn assembly_without_steps_omits_nothing_and_validates() {
        let m = model();
        let json = serde_json::to_string(&m).unwrap();
        assert!(
            json.contains(r#""assembly":{"fit_clearance_mm":0.0,"steps":[]}"#),
            "{json}"
        );
        assert!(m.validate().is_ok());
    }

    #[test]
    fn invalid_steps_are_rejected() {
        let lift = || vec![segment(Direction::PlusZ, EXIT)];
        let cases: Vec<(&str, Vec<Step>, f64)> = vec![
            ("unknown part", vec![step("a", &["ghost"], lift())], 0.0),
            ("empty parts", vec![step("a", &[], lift())], 0.0),
            ("empty path", vec![step("a", &["lid"], vec![])], 0.0),
            (
                "duplicate step id",
                vec![step("a", &["lid"], lift()), step("a", &["base"], lift())],
                0.0,
            ),
            (
                "removed twice",
                vec![step("a", &["lid"], lift()), step("b", &["lid"], lift())],
                0.0,
            ),
            (
                "duplicate within a step",
                vec![step("a", &["lid", "lid"], lift())],
                0.0,
            ),
            ("invalid step id", vec![step("../a", &["lid"], lift())], 0.0),
            (
                "exit before the last segment",
                vec![step(
                    "a",
                    &["lid"],
                    vec![
                        segment(Direction::PlusZ, EXIT),
                        segment(Direction::PlusX, Distance::Millimetres(1.0)),
                    ],
                )],
                0.0,
            ),
            (
                "zero distance",
                vec![step(
                    "a",
                    &["lid"],
                    vec![segment(Direction::PlusZ, Distance::Millimetres(0.0))],
                )],
                0.0,
            ),
            (
                "negative distance",
                vec![step(
                    "a",
                    &["lid"],
                    vec![segment(Direction::PlusZ, Distance::Millimetres(-1.0))],
                )],
                0.0,
            ),
            (
                "non-finite distance",
                vec![step(
                    "a",
                    &["lid"],
                    vec![segment(
                        Direction::PlusZ,
                        Distance::Millimetres(f64::INFINITY),
                    )],
                )],
                0.0,
            ),
            (
                "too many segments",
                vec![step(
                    "a",
                    &["lid"],
                    vec![segment(Direction::PlusZ, Distance::Millimetres(1.0)); MAX_SEGMENTS + 1],
                )],
                0.0,
            ),
            (
                "negative clearance",
                vec![step("a", &["lid"], lift())],
                -0.1,
            ),
            (
                "non-finite clearance",
                vec![step("a", &["lid"], lift())],
                f64::NAN,
            ),
        ];
        for (name, steps, clearance) in cases {
            let mut m = two_parts();
            m.assembly.steps = steps;
            m.assembly.fit_clearance_mm = clearance;
            assert!(m.validate().is_err(), "{name}");
        }
        let mut m = two_parts();
        m.assembly.steps = vec![Step {
            fit_clearance_mm: Some(-1.0),
            ..step("a", &["lid"], lift())
        }];
        assert!(m.validate().is_err(), "negative step clearance");
    }

    #[test]
    fn every_part_may_be_removed() {
        let mut m = two_parts();
        m.assembly.steps = vec![
            step("a", &["lid"], vec![segment(Direction::PlusZ, EXIT)]),
            step(
                "b",
                &["base"],
                vec![segment(Direction::MinusZ, Distance::Millimetres(3.0))],
            ),
        ];
        assert!(m.validate().is_ok());
    }

    #[test]
    fn unknown_distance_keyword_is_rejected() {
        let json = serde_json::to_string(&two_parts())
            .unwrap()
            .replace(
                r#""steps":[]"#,
                r#""steps":[{"id":"a","parts":["lid"],"path":[{"direction":"plus_z","distance_mm":"far"}]}]"#,
            );
        assert!(Model::from_json(&json).is_err());
    }

    fn fastener(id: &str) -> Fastener {
        Fastener {
            id: id.into(),
            base: "base".into(),
            clamp: vec!["lid".into()],
            direction: Direction::MinusZ,
            center: [5., 5.],
            seat_mm: 4.0,
            joint_mm: 2.0,
            screw: Screw {
                length_mm: 6.0,
                major_mm: 2.0,
                head_mm: 3.8,
            },
            through_mm: 2.4,
            anchor: Anchor::SelfTapping { pilot_mm: 1.6 },
            min_engagement_mm: 3.0,
            min_boss_wall_mm: 1.2,
            release: None,
            clamp_keepouts: vec![],
        }
    }

    #[test]
    fn fasteners_round_trip_both_anchors() {
        let mut m = two_parts();
        m.fasteners = vec![
            fastener("a"),
            Fastener {
                anchor: Anchor::Insert {
                    hole_mm: 3.2,
                    length_mm: 4.0,
                },
                ..fastener("b")
            },
        ];
        assert!(m.validate().is_ok());
        let json = serde_json::to_string(&m).unwrap();
        assert!(
            json.contains(r#""anchor":{"kind":"self_tapping","pilot_mm":1.6}"#),
            "{json}"
        );
        assert!(
            json.contains(r#""anchor":{"kind":"insert","hole_mm":3.2,"length_mm":4.0}"#),
            "{json}"
        );
        let back = Model::from_json(&json).unwrap();
        assert_eq!(back.fasteners.len(), 2);
    }

    #[test]
    fn invalid_fasteners_are_rejected() {
        let screw = |length_mm, major_mm, head_mm| Screw {
            length_mm,
            major_mm,
            head_mm,
        };
        let cases: Vec<(&str, Fastener)> = vec![
            ("duplicate id", fastener("a")),
            ("invalid id", fastener("../b")),
            (
                "unknown base",
                Fastener {
                    base: "ghost".into(),
                    ..fastener("b")
                },
            ),
            (
                "unknown clamp",
                Fastener {
                    clamp: vec!["ghost".into()],
                    ..fastener("b")
                },
            ),
            (
                "clamp equals base",
                Fastener {
                    clamp: vec!["base".into()],
                    ..fastener("b")
                },
            ),
            (
                "duplicate clamp",
                Fastener {
                    clamp: vec!["lid".into(), "lid".into()],
                    ..fastener("b")
                },
            ),
            (
                "non-finite seat",
                Fastener {
                    seat_mm: f64::NAN,
                    ..fastener("b")
                },
            ),
            (
                "zero length",
                Fastener {
                    screw: screw(0.0, 2.0, 3.8),
                    ..fastener("b")
                },
            ),
            (
                "through below major",
                Fastener {
                    through_mm: 1.9,
                    ..fastener("b")
                },
            ),
            (
                "head not above through",
                Fastener {
                    screw: screw(6.0, 2.0, 2.4),
                    ..fastener("b")
                },
            ),
            (
                "pilot not below major",
                Fastener {
                    anchor: Anchor::SelfTapping { pilot_mm: 2.0 },
                    ..fastener("b")
                },
            ),
            (
                "insert hole not above major",
                Fastener {
                    anchor: Anchor::Insert {
                        hole_mm: 2.0,
                        length_mm: 4.0,
                    },
                    ..fastener("b")
                },
            ),
            (
                "zero insert length",
                Fastener {
                    anchor: Anchor::Insert {
                        hole_mm: 3.2,
                        length_mm: 0.0,
                    },
                    ..fastener("b")
                },
            ),
            (
                "joint behind the seat",
                Fastener {
                    joint_mm: 5.0,
                    ..fastener("b")
                },
            ),
            (
                "zero clamp thickness",
                Fastener {
                    joint_mm: 4.0,
                    ..fastener("b")
                },
            ),
            (
                "negative wall",
                Fastener {
                    min_boss_wall_mm: -1.0,
                    ..fastener("b")
                },
            ),
        ];
        for (name, bad) in cases {
            let mut m = two_parts();
            m.fasteners = vec![fastener("a"), bad];
            assert!(m.validate().is_err(), "{name}");
        }
    }

    #[test]
    fn fastener_without_clamp_may_seat_on_the_joint() {
        // 基板など部品として記述しない対象を締める場合、頭は境目に当たってよい。
        let mut m = two_parts();
        m.fasteners = vec![Fastener {
            clamp: vec![],
            seat_mm: 2.0,
            ..fastener("a")
        }];
        assert!(m.validate().is_ok());
    }

    #[test]
    fn schema_v4_is_upgraded_with_no_fasteners() {
        let mut value = serde_json::to_value(model()).unwrap();
        as_v9(&mut value);
        let root = value.as_object_mut().unwrap();
        for key in ["fasteners", "materials", "snap_fits", "connectors"] {
            root.remove(key);
        }
        root.insert("schema_version".into(), json!(4));
        let v4 = value.to_string();
        let model = Model::from_json(&v4).unwrap();
        assert_eq!(model.schema_version, SCHEMA_VERSION);
        assert!(model.fasteners.is_empty());
        // v4はfastenersを定義していない。昇格前の入力に現れたら拒否する。
        value
            .as_object_mut()
            .unwrap()
            .insert("fasteners".into(), json!([]));
        assert!(Model::from_json(&value.to_string()).is_err());
    }

    fn add_box(id: &str, min: [f64; 3], max: [f64; 3]) -> Feature {
        Feature {
            id: id.into(),
            role: Role::Generic,
            operation: Operation::Add,
            shape: Shape::Box { min, max },
            rotation: None,
        }
    }

    /// 蓋の上面から+Zへ立つ梁 (t=1.5 mm)。先端の-X側に1 mm張り出すフックを持つ。
    fn with_snap() -> Model {
        let mut m = two_parts();
        m.materials = vec![Material {
            id: "pla".into(),
            name: "test PLA".into(),
            source: "test fixture".into(),
            allowable_strain: Some(0.04),
            ..Material::default()
        }];
        let lid = &mut m.parts[1];
        lid.material = Some("pla".into());
        lid.features
            .push(add_box("beam", [10., 4., 4.], [11.5, 6., 14.]));
        lid.features
            .push(add_box("hook", [9., 4., 12.], [10., 6., 14.]));
        m.assembly.steps = vec![step(
            "open_lid",
            &["lid"],
            vec![segment(Direction::PlusZ, EXIT)],
        )];
        m.snap_fits = vec![SnapFit {
            id: "clip".into(),
            part: "lid".into(),
            beam: "beam".into(),
            hook: "hook".into(),
            hook_features: Vec::new(),
            length_direction: Direction::PlusZ,
            deflection: Direction::PlusX,
            deflection_mm: 1.0,
            mate: "base".into(),
            step: "open_lid".into(),
        }];
        m
    }

    #[test]
    fn snap_fit_strain_follows_beam_theory() {
        let mut m = with_snap();
        m.parts[1].manufacturing[0].orientation.up = Direction::PlusX;
        let checks = m.evaluate_snap_fits().unwrap();
        // L=12-4=8 mm、t=1.5 mm、y=1 mm: ε = 1.5·1.5·1/64。
        let geometry = m.snap_fits[0].geometry(&m.parts[1]).unwrap();
        assert_eq!(
            geometry,
            BeamGeometry {
                arm_mm: 8.0,
                thickness_mm: 1.5,
                width_mm: 2.0,
            }
        );
        assert_eq!(m.snap_fits[0].strain(geometry), 0.03515625);
        let statuses: Vec<(&str, Status)> = checks
            .iter()
            .map(|c| (c.target.as_str(), c.status))
            .collect();
        assert_eq!(
            statuses,
            [("clip/strain", Status::Pass), ("clip/layer", Status::Pass)]
        );
        m.snap_fits[0].deflection_mm = 1.2;
        assert_eq!(m.evaluate_snap_fits().unwrap()[0].status, Status::Fail);
    }

    #[test]
    fn snap_fit_along_the_build_direction_fails_the_layer_check() {
        let checks = with_snap().evaluate_snap_fits().unwrap();
        assert_eq!(checks[1].target, "clip/layer");
        assert_eq!(checks[1].status, Status::Fail);
    }

    #[test]
    fn snap_fit_round_trips_with_materials() {
        let json = serde_json::to_string(&with_snap()).unwrap();
        assert!(json.contains(r#""material":"pla""#), "{json}");
        assert!(json.contains(r#""allowable_strain":0.04"#), "{json}");
        let back = Model::from_json(&json).unwrap();
        assert_eq!(back.snap_fits.len(), 1);
        // materialを持たない部品はfieldを出力しない。
        let base = serde_json::to_value(&back.parts[0]).unwrap();
        assert!(base.get("material").is_none(), "{base}");
    }

    #[test]
    fn invalid_snap_fits_are_rejected() {
        type Edit = fn(&mut Model);
        let cases: Vec<(&str, Edit)> = vec![
            ("no material", |m| m.parts[1].material = None),
            ("material without strain", |m| {
                m.materials[0].allowable_strain = None
            }),
            ("strain out of range", |m| {
                m.materials[0].allowable_strain = Some(1.5)
            }),
            ("unknown material", |m| {
                m.parts[1].material = Some("abs".into())
            }),
            ("duplicate material", |m| {
                m.materials.push(m.materials[0].clone())
            }),
            ("empty material source", |m| {
                m.materials[0].source = " ".into()
            }),
            ("beam is the hook", |m| m.snap_fits[0].hook = "beam".into()),
            ("hook is not a feature", |m| {
                m.snap_fits[0].hook = "ghost".into()
            }),
            ("hook is a cut", |m| {
                m.parts[1].features[2].operation = Operation::Cut
            }),
            ("hook apart from the beam", |m| {
                m.parts[1].features[2] = add_box("hook", [8., 4., 12.], [9., 6., 14.])
            }),
            ("hook at the root", |m| {
                m.parts[1].features[2] = add_box("hook", [9., 4., 4.], [10., 6., 6.])
            }),
            ("hook beyond the tip", |m| {
                m.parts[1].features[2] = add_box("hook", [9., 4., 13.], [10., 6., 15.])
            }),
            ("deflection along the length", |m| {
                m.snap_fits[0].deflection = Direction::MinusZ
            }),
            ("zero deflection", |m| m.snap_fits[0].deflection_mm = 0.0),
            ("unknown mate", |m| m.snap_fits[0].mate = "ghost".into()),
            ("mate is the part", |m| m.snap_fits[0].mate = "lid".into()),
            ("unknown step", |m| m.snap_fits[0].step = "ghost".into()),
            ("step moves both", |m| {
                m.assembly.steps[0].parts.push("base".into())
            }),
            ("duplicate id", |m| m.snap_fits.push(m.snap_fits[0].clone())),
            ("mate removed by an earlier step", |m| {
                m.assembly.steps.insert(
                    0,
                    step(
                        "take_base",
                        &["base"],
                        vec![segment(Direction::MinusZ, EXIT)],
                    ),
                )
            }),
            ("part removed by an earlier step", |m| {
                m.assembly.steps[0].id = "lift_lid".into();
                m.assembly.steps.push(step(
                    "open_lid",
                    &["base"],
                    vec![segment(Direction::MinusZ, EXIT)],
                ))
            }),
        ];
        assert!(with_snap().validate().is_ok());
        for (name, edit) in cases {
            let mut m = with_snap();
            edit(&mut m);
            assert!(m.validate().is_err(), "{name}");
        }
    }

    #[test]
    fn schema_v5_is_upgraded_with_no_materials_or_snap_fits() {
        let mut value = serde_json::to_value(model()).unwrap();
        as_v9(&mut value);
        let root = value.as_object_mut().unwrap();
        root.remove("materials");
        root.remove("snap_fits");
        root.remove("connectors");
        root.insert("schema_version".into(), json!(5));
        let model = Model::from_json(&value.to_string()).unwrap();
        assert_eq!(model.schema_version, SCHEMA_VERSION);
        assert!(model.materials.is_empty() && model.snap_fits.is_empty());
        for (key, entry) in [("materials", json!([])), ("snap_fits", json!([]))] {
            let mut bad = value.clone();
            bad.as_object_mut().unwrap().insert(key.into(), entry);
            assert!(Model::from_json(&bad.to_string()).is_err(), "{key}");
        }
        let mut bad = value.clone();
        bad["parts"][0]["material"] = json!("pla");
        assert!(Model::from_json(&bad.to_string()).is_err());
    }

    #[test]
    fn keepout_attachment_is_validated() {
        let mut m = two_parts();
        m.keepouts = with_keepout().keepouts;
        m.keepouts[0].attached_to = Some("lid".into());
        assert!(m.validate().is_ok());
        let json = serde_json::to_string(&m).unwrap();
        assert!(json.contains(r#""attached_to":"lid""#), "{json}");
        m.keepouts[0].attached_to = Some("ghost".into());
        assert!(m.validate().is_err());
    }

    #[test]
    fn sweep_of_a_keepout_that_left_with_its_part_is_rejected() {
        let mut m = two_parts();
        m.keepouts = with_keepout().keepouts;
        m.keepouts[0].attached_to = Some("lid".into());
        m.assembly.steps = vec![
            step("open_lid", &["lid"], vec![segment(Direction::PlusZ, EXIT)]),
            step(
                "lift_base",
                &["base"],
                vec![segment(Direction::PlusZ, EXIT)],
            ),
        ];
        let after = |step_id: &str| Sweep {
            after_step: Some(step_id.into()),
            ..sweep("pcb_out")
        };
        m.sweeps = vec![after("open_lid")];
        assert!(m.validate().is_err(), "removed in the same step");
        m.sweeps = vec![after("lift_base")];
        assert!(m.validate().is_err(), "removed in an earlier step");
        // 組立完了の状態では、取付先と一緒にまだ残っている。
        m.sweeps = vec![sweep("pcb_out")];
        assert!(m.validate().is_ok());
        // 取付先が残る状態なら、他の部品を外した後でも掃引できる。
        m.keepouts[0].attached_to = Some("base".into());
        m.sweeps = vec![after("open_lid")];
        assert!(m.validate().is_ok());
    }

    #[test]
    fn schema_v6_is_upgraded_with_fixed_keepouts() {
        let mut value = serde_json::to_value(with_keepout()).unwrap();
        as_v9(&mut value);
        value.as_object_mut().unwrap().remove("connectors");
        value["schema_version"] = json!(6);
        let model = Model::from_json(&value.to_string()).unwrap();
        assert_eq!(model.schema_version, SCHEMA_VERSION);
        assert!(model.keepouts[0].attached_to.is_none());
        value["keepouts"][0]["attached_to"] = json!("base");
        assert!(Model::from_json(&value.to_string()).is_err());
    }

    /// 蓋 (lid) を基板 (base) にネジで留め、蓋を上へ外してから基板を下へ抜く。
    fn with_screwed_lid(release: Option<Release>) -> Model {
        let mut m = two_parts();
        m.keepouts = with_keepout().keepouts;
        m.assembly.steps = vec![
            step("open_lid", &["lid"], vec![segment(Direction::PlusZ, EXIT)]),
            step(
                "drop_base",
                &["base"],
                vec![segment(Direction::MinusZ, EXIT)],
            ),
        ];
        m.fasteners = vec![Fastener {
            release,
            ..fastener("corner")
        }];
        m
    }

    fn release_after(step: Option<&str>) -> Option<Release> {
        Some(Release {
            after_step: step.map(String::from),
        })
    }

    fn release_check(m: &Model) -> Check {
        let mut checks = m.evaluate_fastener_releases().unwrap();
        assert_eq!(checks.len(), 1);
        checks.remove(0)
    }

    #[test]
    fn screw_must_be_removed_before_its_parts_separate() {
        // 組立完了の状態で外せば、蓋を外すstepは妨げない。
        let passed = release_check(&with_screwed_lid(release_after(None)));
        assert_eq!(passed.status, Status::Pass, "{}", passed.message);
        // 外さないネジ、蓋を外した後で外すネジは、蓋を外すstepで効いている。
        for release in [None, release_after(Some("open_lid"))] {
            let failed = release_check(&with_screwed_lid(release));
            assert_eq!(failed.status, Status::Fail);
            assert!(
                failed
                    .message
                    .contains("step open_lid moves lid away from base"),
                "{}",
                failed.message
            );
        }
    }

    #[test]
    fn parts_removed_together_stay_held() {
        let mut m = with_screwed_lid(None);
        m.assembly.steps = vec![step(
            "lift_all",
            &["lid", "base"],
            vec![segment(Direction::PlusZ, EXIT)],
        )];
        assert_eq!(release_check(&m).status, Status::Pass);
    }

    #[test]
    fn clamped_keepout_needs_the_screw_removed_before_it_leaves() {
        // 基板 (keepout pcb) を蓋ではなくbaseへ締め、蓋を外した後に上へ抜く。
        let mut m = with_screwed_lid(release_after(None));
        m.fasteners[0].clamp = vec![];
        m.fasteners[0].seat_mm = 2.0;
        m.fasteners[0].clamp_keepouts = vec!["pcb".into()];
        m.sweeps = vec![Sweep {
            after_step: Some("open_lid".into()),
            ..sweep("pcb_out")
        }];
        m.fasteners[0].release = release_after(Some("open_lid"));
        assert_eq!(release_check(&m).status, Status::Pass);
        m.fasteners[0].release = None;
        let failed = release_check(&m);
        assert_eq!(failed.status, Status::Fail);
        assert!(
            failed.message.contains("sweep pcb_out"),
            "{}",
            failed.message
        );
        // keepoutが固定されたままbaseを下へ抜くstepも、ネジが効いていればfail。
        m.sweeps.clear();
        let failed = release_check(&m);
        assert!(
            failed
                .message
                .contains("step drop_base moves base away from keepout:pcb"),
            "{}",
            failed.message
        );
        // keepoutがbaseに取り付けられていれば、一緒に動くため引き離されない。
        m.keepouts[0].attached_to = Some("base".into());
        assert_eq!(release_check(&m).status, Status::Pass);
    }

    #[test]
    fn release_references_are_validated() {
        let mut m = with_screwed_lid(release_after(Some("ghost")));
        assert!(m.validate().is_err());
        m.fasteners[0].release = None;
        m.fasteners[0].clamp_keepouts = vec!["ghost".into()];
        assert!(m.validate().is_err());
        m.fasteners[0].clamp_keepouts = vec!["pcb".into(), "pcb".into()];
        assert!(m.validate().is_err());
    }

    #[test]
    fn release_serializes_after_step_only_when_given() {
        let mut m = with_screwed_lid(release_after(None));
        m.fasteners[0].clamp_keepouts = vec!["pcb".into()];
        let json = serde_json::to_string(&m).unwrap();
        assert!(json.contains(r#""release":{}"#), "{json}");
        assert!(json.contains(r#""clamp_keepouts":["pcb"]"#), "{json}");
        let back = Model::from_json(&json).unwrap();
        assert_eq!(back.fasteners[0].release, Some(Release::default()));
    }

    #[test]
    fn schema_v7_is_upgraded_with_screws_that_stay() {
        let mut value = serde_json::to_value(with_screwed_lid(None)).unwrap();
        as_v9(&mut value);
        value.as_object_mut().unwrap().remove("connectors");
        value["schema_version"] = json!(7);
        let model = Model::from_json(&value.to_string()).unwrap();
        assert_eq!(model.schema_version, SCHEMA_VERSION);
        assert!(model.fasteners[0].release.is_none());
        value["fasteners"][0]["release"] = json!({});
        assert!(Model::from_json(&value.to_string()).is_err());
    }

    /// x=0..2の壁にUSB程度の開口を持つ筐体。プラグは内側から-xへ抜く。
    fn with_connector() -> Model {
        let mut m = model();
        m.parts[0].features = vec![
            Feature {
                id: "wall".into(),
                role: Role::Wall,
                operation: Operation::Add,
                shape: Shape::Box {
                    min: [0., 0., 0.],
                    max: [2., 20., 10.],
                },
                rotation: None,
            },
            Feature {
                id: "port".into(),
                role: Role::Generic,
                operation: Operation::Cut,
                shape: Shape::Box {
                    min: [-1., 5., 3.],
                    max: [3., 15., 7.],
                },
                rotation: None,
            },
        ];
        m.sweeps = vec![Sweep {
            id: "plug".into(),
            shape: Some(Shape::Box {
                min: [1., 6., 4.],
                max: [10., 14., 6.],
            }),
            keepout: None,
            direction: Direction::MinusX,
            distance_mm: Distance::Keyword(DistanceKeyword::Exit),
            after_step: None,
        }];
        m.connectors = vec![Connector {
            id: "usb".into(),
            part: "base".into(),
            opening: "port".into(),
            sweep: "plug".into(),
            plug_mm: [8., 2.],
            clearance_mm: 0.5,
            source: PlugSource {
                kind: SourceKind::Measured,
                reference: "cable A, caliper".into(),
            },
        }];
        m
    }

    fn connector_check(m: &Model) -> Check {
        let mut checks = m.evaluate_connectors().unwrap();
        assert_eq!(checks.len(), 1);
        checks.remove(0)
    }

    #[test]
    fn connector_opening_with_clearance_passes() {
        let check = connector_check(&with_connector());
        assert_eq!(check.rule, Rule::ConnectorFit);
        assert_eq!(check.target, "usb");
        assert_eq!(check.status, Status::Pass, "{}", check.message);
        assert!(
            check.message.contains("measured, cable A, caliper"),
            "{}",
            check.message
        );
    }

    #[test]
    fn connector_fit_detects_each_inconsistency() {
        type Edit = fn(&mut Model);
        let cases: [(&str, Edit); 4] = [
            ("differs from plug", |m| m.connectors[0].plug_mm = [8., 2.5]),
            ("spans [3.000, 7.000] on z", |m| {
                m.connectors[0].clearance_mm = 1.5
            }),
            ("does not travel through", |m| {
                m.sweeps[0].direction = Direction::PlusX
            }),
            ("does not travel through", |m| {
                m.sweeps[0].distance_mm = Distance::Millimetres(2.0)
            }),
        ];
        for (expected, mutate) in cases {
            let mut m = with_connector();
            mutate(&mut m);
            let check = connector_check(&m);
            assert_eq!(check.status, Status::Fail, "{expected}");
            assert!(check.message.contains(expected), "{}", check.message);
        }
    }

    #[test]
    fn exact_travel_through_the_opening_passes() {
        let mut m = with_connector();
        // プラグの後端x=10から開口の外端x=-1まで、ちょうど11 mm動かす。
        m.sweeps[0].distance_mm = Distance::Millimetres(2.0 + 9.0);
        assert_eq!(connector_check(&m).status, Status::Pass);
    }

    #[test]
    fn invalid_connectors_are_rejected() {
        type Edit = fn(&mut Model);
        let cases: [(&str, Edit); 10] = [
            ("unknown part", |m| m.connectors[0].part = "ghost".into()),
            ("unknown feature", |m| {
                m.connectors[0].opening = "ghost".into()
            }),
            ("opening is additive", |m| {
                m.connectors[0].opening = "wall".into()
            }),
            ("opening is a cylinder", |m| {
                m.parts[0].features[1].shape = Shape::Cylinder {
                    axis: Axis::X,
                    center: [10., 5.],
                    radius: 2.,
                    span: [-1., 3.],
                }
            }),
            ("unknown sweep", |m| m.connectors[0].sweep = "ghost".into()),
            ("sweep uses a keepout", |m| {
                m.keepouts.push(Keepout {
                    id: "pcb".into(),
                    shape: Shape::Box {
                        min: [3., 3., 3.],
                        max: [9., 9., 5.],
                    },
                    clearance_mm: Clearance {
                        default: 0.,
                        faces: BTreeMap::new(),
                    },
                    attached_to: None,
                });
                m.sweeps[0].shape = None;
                m.sweeps[0].keepout = Some("pcb".into());
            }),
            ("zero plug", |m| m.connectors[0].plug_mm = [0., 2.]),
            ("negative clearance", |m| {
                m.connectors[0].clearance_mm = -0.1
            }),
            ("blank source", |m| {
                m.connectors[0].source.reference = "  ".into()
            }),
            ("duplicate id", |m| {
                m.connectors.push(m.connectors[0].clone())
            }),
        ];
        for (name, mutate) in cases {
            let mut m = with_connector();
            mutate(&mut m);
            assert!(m.validate().is_err(), "{name}");
        }
    }

    #[test]
    fn connector_round_trips_through_json() {
        let json = serde_json::to_string(&with_connector()).unwrap();
        assert!(json.contains(r#""kind":"measured""#), "{json}");
        let back = Model::from_json(&json).unwrap();
        assert_eq!(back.connectors.len(), 1);
        assert_eq!(back.connectors[0].plug_mm, [8., 2.]);
    }

    #[test]
    fn schema_v8_is_upgraded_with_no_connectors() {
        let mut value = serde_json::to_value(with_connector()).unwrap();
        as_v9(&mut value);
        value["schema_version"] = json!(8);
        assert!(Model::from_json(&value.to_string()).is_err());
        value.as_object_mut().unwrap().remove("connectors");
        let model = Model::from_json(&value.to_string()).unwrap();
        assert_eq!(model.schema_version, SCHEMA_VERSION);
        assert!(model.connectors.is_empty());
    }

    #[test]
    fn missing_required_and_any_failure_block_export() {
        let mut r = Report {
            required: vec![Rule::SingleSolid],
            checks: vec![],
        };
        assert!(!r.export_allowed());
        r.checks.push(Check {
            plan: None,
            adopted: true,
            locations: Vec::new(),
            rule: Rule::SingleSolid,
            status: Status::Pass,
            target: "x".into(),
            message: "one solid".into(),
        });
        assert!(r.export_allowed());
        r.checks.push(Check {
            plan: None,
            adopted: true,
            locations: Vec::new(),
            rule: Rule::Thermal,
            status: Status::Fail,
            target: "x".into(),
            message: "too hot".into(),
        });
        assert!(!r.export_allowed());
    }

    #[test]
    fn strap_hole_detects_blocked_bore_thin_ligament_and_layer_delamination() {
        let mut m = model();
        m.materials = vec![Material {
            id: "pla".into(),
            name: "PLA".into(),
            source: "datasheet".into(),
            allowable_stress_mpa: Some(30.0),
            interlayer_allowable_stress_mpa: Some(10.0),
            ..Material::default()
        }];
        m.parts[0].material = Some("pla".into());
        // 16×16×4 mmの耳に中心(8, 12.5)、内径4 mm (r=2 mm) の穴を開ける。+Y側の縁までの肉厚は16 - 14.5 = 1.5 mm -> 3.0 mm (center_y = 11.0)。
        m.parts[0].features = vec![
            add_box("lug", [0.0, 0.0, 0.0], [16.0, 16.0, 4.0]),
            Feature {
                id: "hole".into(),
                role: Role::Generic,
                operation: Operation::Cut,
                shape: Shape::Cylinder {
                    axis: Axis::Z,
                    center: [8.0, 11.0],
                    radius: 2.0,
                    span: [-1.0, 5.0],
                },
                rotation: None,
            },
        ];
        m.strap_holes = vec![StrapHole {
            id: "lanyard".into(),
            part: "base".into(),
            axis: Axis::Z,
            center: [8.0, 11.0],
            bore_mm: 4.0,
            span: [0.0, 4.0],
            pull_direction: Direction::PlusY,
            pull_newtons: 70.0,
            safety_factor: 2.0,
        }];
        // +Z積層では+Y引張は層内方向 (許容15 MPa) で合格する。
        let checks = m.evaluate_strap_holes().unwrap();
        assert!(
            checks.iter().all(|c| c.status == Status::Pass),
            "{checks:?}"
        );

        // +Y積層に変えると+Y引張が層間剥離方向 (許容5 MPa) となり不合格になる。
        m.parts[0].manufacturing[0].orientation = Orientation::facing(Direction::PlusY);
        let delam = m.evaluate_strap_holes().unwrap();
        let lig = delam
            .iter()
            .find(|c| c.target == "lanyard/ligament")
            .unwrap();
        assert_eq!(lig.status, Status::Fail, "{}", lig.message);

        // 穴を塞ぐとpassageが不合格になる。
        m.parts[0].manufacturing[0].orientation = Orientation::facing(Direction::PlusZ);
        m.parts[0].features.pop();
        let blocked = m.evaluate_strap_holes().unwrap();
        let pass_chk = blocked
            .iter()
            .find(|c| c.target == "lanyard/passage")
            .unwrap();
        assert_eq!(pass_chk.status, Status::Fail, "{}", pass_chk.message);
    }

    #[test]
    fn tolerance_fit_couples_manufacturing_stackup_with_thermal_expansion() {
        let mut m = model();
        m.materials = vec![Material {
            id: "pla".into(),
            name: "PLA".into(),
            source: "datasheet".into(),
            thermal_conductivity_w_per_mk: Some(0.18),
            thermal_expansion_per_k: Some(68e-6),
            ..Material::default()
        }];
        m.parts[0].material = Some("pla".into());
        m.analyses.thermal.push(ThermalCase {
            id: "motor_warm".into(),
            part: "base".into(),
            heat_inputs: vec![HeatInput {
                region: Region::Box {
                    min: [-0.1, -0.1, 1.9],
                    max: [10.1, 10.1, 2.1],
                },
                watts: 0.4,
            }],
            fixed_temperatures: vec![FixedTemperature {
                region: Region::Box {
                    min: [-0.1, -0.1, -0.1],
                    max: [10.1, 10.1, 0.1],
                },
                celsius: 65.0,
            }],
            convection: vec![],
            max_temperature_c: 100.0,
            voxel_mm: Some(1.0),
        });
        // アルミシャフト (23e-6 /K) の中をPLAランナ (part_is_outer = false, 68e-6 /K) が摺動する場合、
        // 昇温によりPLAがアルミより大きく膨張して隙間が縮まり、焼き付き (worst_min < min_gap_mm) を検出する。
        m.tolerances = vec![
            ToleranceFit {
                id: "safe_pilot".into(),
                part: "base".into(),
                mate: None,
                part_is_outer: true,
                nominal_dimension_mm: 22.0,
                nominal_gap_mm: 0.25,
                part_tolerance_mm: 0.12,
                mate_tolerance_mm: 0.03,
                min_gap_mm: 0.05,
                max_gap_mm: Some(0.55),
                reference_temperature_c: Some(20.0),
                operating_temperature_c: None,
                thermal_case: Some("motor_warm".into()),
                mate_thermal_expansion_per_k: Some(23e-6),
                source: "FDM ±0.12 mm + CNC boss ±0.03 mm".into(),
            },
            ToleranceFit {
                id: "seizing_runner".into(),
                part: "base".into(),
                mate: None,
                part_is_outer: false,
                nominal_dimension_mm: 30.0,
                nominal_gap_mm: 0.18,
                part_tolerance_mm: 0.10,
                mate_tolerance_mm: 0.03,
                min_gap_mm: 0.03,
                max_gap_mm: None,
                reference_temperature_c: Some(20.0),
                operating_temperature_c: None,
                thermal_case: Some("motor_warm".into()),
                mate_thermal_expansion_per_k: Some(23e-6),
                source: "FDM runner inside Al guide".into(),
            },
        ];
        let checks = m.evaluate_tolerances().unwrap();
        assert_eq!(checks[0].status, Status::Pass, "{}", checks[0].message);
        assert_eq!(checks[1].status, Status::Fail, "{}", checks[1].message);
        assert!(
            checks[1].message.contains("worst-case min gap"),
            "{}",
            checks[1].message
        );
    }

    fn tilted(axis: Axis, angle_deg: f64, pivot: [f64; 3]) -> Option<Rotation> {
        Some(Rotation {
            axis,
            angle_deg,
            pivot,
        })
    }

    #[test]
    fn rotation_moves_points_about_the_pivot_line() {
        let rotation = Rotation {
            axis: Axis::Z,
            angle_deg: 90.0,
            pivot: [1.0, 0.0, 5.0],
        };
        let moved = rotation.forward([2.0, 0.0, 3.0]);
        for (value, expected) in moved.into_iter().zip([1.0, 1.0, 3.0]) {
            assert!((value - expected).abs() < 1e-12, "{moved:?}");
        }
        let back = rotation.inverse(moved);
        for (value, expected) in back.into_iter().zip([2.0, 0.0, 3.0]) {
            assert!((value - expected).abs() < 1e-12, "{back:?}");
        }
    }

    #[test]
    fn rotated_box_contains_and_bounds_its_turned_corners() {
        // 原点を中心とする20×2×4 mmの板をx軸まわりに30°起こす。
        let feature = Feature {
            id: "plank".into(),
            role: Role::Generic,
            operation: Operation::Add,
            shape: Shape::Box {
                min: [-10., -1., -2.],
                max: [10., 1., 2.],
            },
            rotation: tilted(Axis::X, 30.0, [0., 0., 0.]),
        };
        let (s, c) = 30f64.to_radians().sin_cos();
        // 局所の(0, 0, 1.9)は、回すと(0, -s·1.9, c·1.9)へ移る。
        assert!(feature.contains([0., -s * 1.9, c * 1.9]));
        assert!(!feature.contains([0., 0., 1.9 / c + 0.05]));
        assert!(!feature.contains([11., 0., 0.]));
        let (low, high) = feature.aabb();
        let reach_y = c * 1.0 + s * 2.0;
        let reach_z = s * 1.0 + c * 2.0;
        for (value, expected) in low.into_iter().zip([-10., -reach_y, -reach_z]) {
            assert!((value - expected).abs() < 1e-12, "{low:?}");
        }
        for (value, expected) in high.into_iter().zip([10., reach_y, reach_z]) {
            assert!((value - expected).abs() < 1e-12, "{high:?}");
        }
    }

    #[test]
    fn rotation_round_trips_and_widens_the_part_bounds() {
        let mut m = model();
        m.parts[0].features[0].rotation = tilted(Axis::Y, 45.0, [5., 0., 1.]);
        let json = serde_json::to_string(&m).unwrap();
        assert!(
            json.contains(r#""rotation":{"axis":"y","angle_deg":45.0"#),
            "{json}"
        );
        let back = Model::from_json(&json).unwrap();
        assert_eq!(
            back.parts[0].features[0].rotation,
            m.parts[0].features[0].rotation
        );
        // 10×2 mmの断面を45°回すと、xとzの半幅はどちらも(5+1)/√2となる。
        let (low, high) = back.parts[0].bounds().unwrap();
        let half = 6.0 / 2f64.sqrt();
        for (value, expected) in low.into_iter().zip([5. - half, 0., 1. - half]) {
            assert!((value - expected).abs() < 1e-12, "{low:?}");
        }
        for (value, expected) in high.into_iter().zip([5. + half, 10., 1. + half]) {
            assert!((value - expected).abs() < 1e-12, "{high:?}");
        }
        // 回転を省いたfeatureは`rotation`を出力しない。
        let plain = serde_json::to_value(&model().parts[0].features[0]).unwrap();
        assert!(plain.get("rotation").is_none(), "{plain}");
    }

    #[test]
    fn invalid_rotations_are_rejected() {
        for angle in [f64::NAN, 361.0, -400.0] {
            let mut m = model();
            m.parts[0].features[0].rotation = tilted(Axis::X, angle, [0., 0., 0.]);
            let json = serde_json::to_value(&m).unwrap().to_string();
            assert!(Model::from_json(&json).is_err(), "{angle}");
            assert!(m.validate().unwrap_err().contains("angle_deg"), "{angle}");
        }
        let mut m = model();
        m.parts[0].features[0].rotation = tilted(Axis::X, 10.0, [2e6, 0., 0.]);
        assert!(m.validate().unwrap_err().contains("coordinates"));
        let mut value = serde_json::to_value(model()).unwrap();
        value["parts"][0]["features"][0]["rotation"] =
            json!({"axis": "x", "angle_deg": 10.0, "pivot": [0, 0, 0], "about": "x"});
        assert!(Model::from_json(&value.to_string()).is_err());
    }

    #[test]
    fn schema_15_cannot_contain_rotations() {
        let mut v15 = serde_json::to_value(model()).unwrap();
        v15["schema_version"] = 15.into();
        assert_eq!(
            Model::from_json(&v15.to_string()).unwrap().schema_version,
            SCHEMA_VERSION
        );
        let mut m = model();
        m.parts[0].features[0].rotation = tilted(Axis::Z, 15.0, [0., 0., 0.]);
        let mut v15_rotated = serde_json::to_value(&m).unwrap();
        v15_rotated["schema_version"] = 15.into();
        assert!(
            Model::from_json(&v15_rotated.to_string())
                .unwrap_err()
                .contains("rotation")
        );
    }

    #[test]
    fn schema_16_cannot_contain_hook_features() {
        let mut v16 = serde_json::to_value(with_snap()).unwrap();
        v16["schema_version"] = 16.into();
        assert_eq!(
            Model::from_json(&v16.to_string()).unwrap().schema_version,
            SCHEMA_VERSION
        );
        v16["snap_fits"][0]["hook_features"] = json!(["ramp"]);
        assert!(
            Model::from_json(&v16.to_string())
                .unwrap_err()
                .contains("hook_features")
        );
    }

    fn with_hook_ramp() -> Model {
        let mut m = with_snap();
        // フックの上端に接し、フックと一緒にたわむ面取り。回した形状も使える。
        let mut ramp = add_box("ramp", [9.2, 4., 13.2], [9.8, 6., 13.8]);
        ramp.rotation = tilted(Axis::Y, 45.0, [9.5, 5., 14.]);
        m.parts[1].features.push(ramp);
        m.snap_fits[0].hook_features = vec!["ramp".into()];
        m
    }

    #[test]
    fn hook_features_are_validated() {
        assert!(with_hook_ramp().validate().is_ok());
        type Edit = fn(&mut Model);
        let cases: Vec<(&str, Edit)> = vec![
            ("unknown feature", |m| {
                m.snap_fits[0].hook_features = vec!["ghost".into()]
            }),
            ("cut feature", |m| {
                m.parts[1].features[3].operation = Operation::Cut
            }),
            ("the beam", |m| {
                m.snap_fits[0].hook_features = vec!["beam".into()]
            }),
            ("the hook", |m| {
                m.snap_fits[0].hook_features = vec!["hook".into()]
            }),
            ("repeated", |m| {
                m.snap_fits[0].hook_features = vec!["ramp".into(), "ramp".into()]
            }),
            ("apart from the hook", |m| {
                m.parts[1].features[3] = add_box("ramp", [5., 4., 12.], [6., 6., 14.])
            }),
            ("too many", |m| {
                m.snap_fits[0].hook_features = (0..=MAX_HOOK_FEATURES)
                    .map(|i| format!("ramp{i}"))
                    .collect()
            }),
            ("shared by two snap fits", |m| {
                let mut other = m.snap_fits[0].clone();
                other.id = "clip2".into();
                other.hook = "ramp".into();
                other.hook_features = Vec::new();
                m.snap_fits.push(other)
            }),
        ];
        for (name, edit) in cases {
            let mut m = with_hook_ramp();
            edit(&mut m);
            assert!(m.validate().is_err(), "{name}");
        }
    }

    #[test]
    fn hook_features_leave_the_beam_geometry() {
        let plain = with_snap();
        let ramped = with_hook_ramp();
        let a = plain.snap_fits[0].geometry(&plain.parts[1]).unwrap();
        let b = ramped.snap_fits[0].geometry(&ramped.parts[1]).unwrap();
        assert_eq!(a.arm_mm, b.arm_mm);
        assert_eq!(a.thickness_mm, b.thickness_mm);
        let json = serde_json::to_value(&plain).unwrap();
        assert!(json["snap_fits"][0].get("hook_features").is_none());
    }

    #[test]
    fn snap_fit_and_connector_need_unrotated_boxes() {
        let mut m = with_snap();
        let beam = m.parts[1]
            .features
            .iter_mut()
            .find(|f| f.id == "beam")
            .unwrap();
        beam.rotation = tilted(Axis::Z, 5.0, [10.75, 5., 9.]);
        assert!(m.validate().unwrap_err().contains("unrotated"));

        let mut m = with_connector();
        let port = m.parts[0]
            .features
            .iter_mut()
            .find(|f| f.id == "port")
            .unwrap();
        port.rotation = tilted(Axis::X, 5.0, [1., 10., 5.]);
        assert!(m.validate().unwrap_err().contains("unrotated"));
    }
}
