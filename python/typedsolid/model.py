"""Python側はモデルの組み立てを担当し、検証はRustに委譲する。"""

from dataclasses import asdict, dataclass, field
import json
from typing import Any, Literal

from . import _native

Vec2 = tuple[float, float]
Vec3 = tuple[float, float, float]
Axis = Literal["x", "y", "z"]
Direction = Literal["minus_x", "plus_x", "minus_y", "plus_y", "minus_z", "plus_z"]
Role = Literal["base", "wall", "mount", "rib", "generic"]
Operation = Literal["add", "cut"]
Rule = Literal[
    "feature_thickness", "valid_solid", "single_solid", "keepout_clearance",
    "access_clearance", "part_interference", "mesh_manifold", "mesh_volume",
    "final_wall_thickness", "neck_section", "closed_cavity",
    "support_free", "disassembly_path", "disassembly_separation", "fastener_fit", "snap_fit",
    "fastener_release", "connector_fit", "resin_drain", "resin_suction", "milling_reach", "milling_corner",
    "mold_undercut", "mold_thick_wall", "mold_draft", "strength", "thermal", "modal", "stability",
    "print_feasibility", "mechanism_motion", "strap_strength", "dimensional_tolerance",
]
SourceKind = Literal["datasheet", "measured", "other"]


@dataclass(frozen=True)
class Box:
    min: Vec3
    max: Vec3
    kind: Literal["box"] = "box"


@dataclass(frozen=True)
class Cylinder:
    """軸平行の円柱。centerは軸に垂直な平面上の2座標、spanは軸方向の範囲。"""

    axis: Axis
    center: Vec2
    radius: float
    span: Vec2
    kind: Literal["cylinder"] = "cylinder"


@dataclass(frozen=True)
class Fillet:
    """軸平行の辺に沿う丸み。辺の位置edge (軸に垂直な平面上の2座標、Cylinderのcenterと同じ軸順)
    からtowardの2方向へ一辺radiusの正方形を取り、その奥の角を中心とする半径radiusの円を
    除いた形を、軸方向の範囲spanに伸ばす。addでは凹んだ内角を埋め、cutでは凸の辺を丸める。
    通常はinner_filletとround_edgeで作る。"""

    axis: Axis
    edge: Vec2
    radius: float
    span: Vec2
    toward: tuple[Direction, Direction]
    kind: Literal["fillet"] = "fillet"


@dataclass(frozen=True)
class Chamfer:
    """軸平行の辺に沿う面取り (直角三角柱)。辺の位置edge (軸に垂直な平面上の2座標) から
    towardの2方向へdistances離れた2点を結ぶ直角三角形を、軸方向の範囲spanに伸ばす。
    addでは凹んだ内角を直線勾配で埋め、cutでは凸の辺を面取りする。通常はinner_chamferとbevel_edgeで作る。"""

    axis: Axis
    edge: Vec2
    distances: Vec2
    span: Vec2
    toward: tuple[Direction, Direction]
    kind: Literal["chamfer"] = "chamfer"


Shape = Box | Cylinder | Fillet | Chamfer


@dataclass(frozen=True)
class Rotation:
    """軸平行な直線まわりの回転。pivotを通りaxisに平行な直線を軸に、右手系でangle_deg回す。
    回す前の形状はShapeの軸平行primitiveのまま記述する。通常はtransform.tilt_featureで付ける。"""

    axis: Axis
    angle_deg: float
    pivot: Vec3 = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Feature:
    id: str
    shape: Shape
    role: Role = "generic"
    operation: Operation = "add"
    # 省略するとshapeをそのまま置く。
    rotation: Rotation | None = None


def hole(id: str, axis: Axis, center: Vec2, diameter: float, span: Vec2, role: Role = "mount") -> Feature:
    """軸平行の穴。全Addを結合した後に差し引く。"""
    return Feature(id, Cylinder(axis, center, diameter / 2.0, span), role, "cut")


def boss(id: str, axis: Axis, center: Vec2, diameter: float, span: Vec2, role: Role = "mount") -> Feature:
    """軸平行の円柱台座。ネジ穴を設ける場合はholeと組み合わせる。"""
    return Feature(id, Cylinder(axis, center, diameter / 2.0, span), role, "add")


def inner_fillet(
    id: str, axis: Axis, edge: Vec2, radius: float, span: Vec2, toward: tuple[Direction, Direction],
    role: Role = "generic",
) -> Feature:
    """凹んだ内角を埋める丸み。edgeは2つの面が交わる辺、towardは辺から空間へ向かう2方向
    (軸に垂直な2軸の順)。鋭い内角は応力の特異点となるため、荷重を受ける接合部の解析に使う。"""
    return Feature(id, Fillet(axis, edge, radius, span, toward), role, "add")


def round_edge(
    id: str, axis: Axis, edge: Vec2, radius: float, span: Vec2, toward: tuple[Direction, Direction],
    role: Role = "generic",
) -> Feature:
    """凸の辺を丸める。edgeは丸める辺、towardは辺から材料の内側へ向かう2方向 (軸に垂直な2軸の順)。"""
    return Feature(id, Fillet(axis, edge, radius, span, toward), role, "cut")


def _chamfer_distances(distance: float | Vec2) -> Vec2:
    if isinstance(distance, (int, float)) and not isinstance(distance, bool):
        value = float(distance)
        return (value, value)
    if isinstance(distance, tuple) and len(distance) == 2:
        return (float(distance[0]), float(distance[1]))
    raise ValueError("chamfer distance must be a float or a (d0, d1) pair")


def inner_chamfer(
    id: str, axis: Axis, edge: Vec2, distance: float | Vec2, span: Vec2,
    toward: tuple[Direction, Direction], role: Role = "generic",
) -> Feature:
    """凹んだ内角を直線勾配で埋める (gusset / 45°支持面)。distanceは単一値 (等脚) または軸順の2値の組。"""
    return Feature(id, Chamfer(axis, edge, _chamfer_distances(distance), span, toward), role, "add")


def bevel_edge(
    id: str, axis: Axis, edge: Vec2, distance: float | Vec2, span: Vec2,
    toward: tuple[Direction, Direction], role: Role = "generic",
) -> Feature:
    """凸の辺を直線で面取りする。towardは辺から材料の内側へ向かう2方向 (軸に垂直な2軸の順)。"""
    return Feature(id, Chamfer(axis, edge, _chamfer_distances(distance), span, toward), role, "cut")


@dataclass(frozen=True)
class Fdm:
    """熱溶解積層の特性。既定値は旧版のPolicyの既定値と同じであり、特定の機種の値ではない。"""

    # 最終形状に要求する最小肉厚。primitive寸法 (Policy.min_feature_mm) とは別に指定する。
    min_wall_mm: float = 1.2
    # 支持なしで許す、積層方向に対する最大傾斜角。単位は度。
    overhang_angle_deg: float = 45.0
    # 両端が支持された未支持区間の許容長。
    bridge_max_mm: float = 5.0
    # サポート材体積の部品体積に対する許容上限比。
    max_support_ratio: float | None = None
    # サポート材除去のために外部から到達すべき通路の最小幅 (mm)。
    min_support_access_mm: float | None = None
    # 造形板に接する最下層に要求する最小密着面積 (mm²)。
    min_bed_area_mm2: float | None = None
    kind: Literal["fdm"] = "fdm"


@dataclass(frozen=True)
class Resin:
    """光造形 (SLA/MSLA) の特性。値は機種と樹脂に依るため既定値を持たない。

    min_drain_mmは未硬化樹脂を排出する通路に要求する最小幅である。
    """

    min_wall_mm: float
    overhang_angle_deg: float
    bridge_max_mm: float
    min_drain_mm: float
    max_support_ratio: float | None = None
    min_support_access_mm: float | None = None
    min_bed_area_mm2: float | None = None
    kind: Literal["resin"] = "resin"


@dataclass(frozen=True)
class Orientation:
    """製造時の姿勢。upは製造機の+Z (積層方向、工具を下ろす側、型を開く軸) に向ける組立座標の
    方向、turn_degはそのあと製造機の+Z周りに回す角度 (0以上360未満)、tilt_degはさらに
    製造機のX軸周りに傾ける角度 (0〜90)。tilt_degが0ならturn_degは検査の結果を変えない。"""

    up: Direction = "plus_z"
    turn_deg: float = 0.0
    tilt_deg: float = 0.0


@dataclass(frozen=True)
class Milling:
    """3軸の切削。工具は平端の円柱とし、製造案の姿勢のupの側から下ろす。値は既定値を持たない。

    tool_diameter_mmは工具の直径、tool_length_mmは素材の上面から工具の先端が届く深さである。
    additional_setupsは製造案の姿勢に加える段取りで、段取りごとに工具を下ろす側を変える。
    """

    min_wall_mm: float
    tool_diameter_mm: float
    tool_length_mm: float
    additional_setups: tuple[Orientation, ...] = ()
    kind: Literal["milling"] = "milling"


@dataclass(frozen=True)
class Molding:
    """2枚型の射出成形。型は製造案の姿勢のupの軸に沿って開く。値は既定値を持たない。

    max_wall_mmは許す最大の肉厚で、厚肉部はひけと空洞の原因となる。抜き勾配は評価しない。
    """

    min_wall_mm: float
    max_wall_mm: float
    kind: Literal["molding"] = "molding"


Process = Fdm | Resin | Milling | Molding


@dataclass(frozen=True)
class ManufacturingPlan:
    """製造案。製造法と特性、材料、姿勢の組。sourceは特性の値の出典。

    materialはModel.materialsのidで、省略すると部品のmaterialを使う。
    """

    id: str
    process: Process
    source: str
    orientation: Orientation = field(default_factory=Orientation)
    material: str | None = None


# 製造案を持たない部品に補う製造案。旧版のPolicyの既定値と同じ値を持つ。
DEFAULT_PLAN = ManufacturingPlan("fdm", Fdm(), "typedsolid default (same as the former Policy defaults)")


@dataclass(frozen=True)
class Part:
    id: str
    features: tuple[Feature, ...]
    # Model.materialsのid。snap fitを持つ部品では、これか採用した製造案のmaterialが必要。
    material: str | None = None
    # 製造案。空ならModel.default_manufacturingを1つ持つものとする。
    manufacturing: tuple[ManufacturingPlan, ...] = ()
    # 出力の可否を決める製造案のid。製造案が1つなら省略できる。
    adopted: str | None = None


@dataclass(frozen=True)
class Elastic:
    """等方性の弾性定数。youngs_modulus_mpaはヤング率 (MPa)、poisson_ratioはポアソン比。"""

    youngs_modulus_mpa: float
    poisson_ratio: float


@dataclass(frozen=True)
class Material:
    """材料。値は利用者が与え、sourceに出典 (データシートの版、試験記録など) を書く。

    allowable_strainは曲げの許容ひずみ (無次元) で、snap fitを持つ部品の材料では必須。
    elasticとallowable_stress_mpa (von Mises相当応力と比べる許容応力、MPa) は強度の解析で
    必須。interlayer_allowable_stress_mpaは積層方向の引張と比べる層間の許容応力 (MPa) で、
    積層する製造法の部品の強度の解析で必須。thermal_conductivity_w_per_mkは熱伝導率
    (W/(m·K)) で、熱の解析で必須。
    """

    id: str
    name: str
    source: str
    allowable_strain: float | None = None
    elastic: Elastic | None = None
    allowable_stress_mpa: float | None = None
    interlayer_allowable_stress_mpa: float | None = None
    thermal_conductivity_w_per_mk: float | None = None
    density_kg_per_m3: float | None = None
    thermal_expansion_per_k: float | None = None


@dataclass(frozen=True)
class Clearance:
    """面ごとのclearance。指定のない面にはdefaultを適用する。"""

    default: float = 0.5
    minus_x: float | None = None
    plus_x: float | None = None
    minus_y: float | None = None
    plus_y: float | None = None
    minus_z: float | None = None
    plus_z: float | None = None


@dataclass(frozen=True)
class Keepout:
    """確保領域。accessは組立完了の状態で外まで抜く掃引の省略形である。

    to_jsonはaccessの各方向を、idが`<keepout>_<direction>`のSweepへ展開する。
    分解stepの後で抜く場合や距離を限る場合は、Sweepを直接書く。

    keepoutは分解経路の障害物になる。attached_toを与えると、その部品と一緒に
    分解stepで動き、以降の状態から除かれる。省くと外部に固定され、最後まで残る。
    """

    id: str
    shape: Shape
    clearance_mm: Clearance = field(default_factory=Clearance)
    access: tuple[Direction, ...] = ()
    attached_to: str | None = None


@dataclass(frozen=True)
class Sweep:
    """工具・ケーブル・コネクタ、またはkeepoutを取り出す際に通る領域。

    形状はshapeで直接与えるか、keepoutのidを与えてそのclearance込みのboxを使う。
    形状は包絡であり、指の入る余地などの余裕を含める。after_stepを与えると
    そのstepを終えた状態で評価し、取り外した部品は障害物にならない。
    """

    id: str
    direction: Direction
    shape: Shape | None = None
    keepout: str | None = None
    distance_mm: float | Literal["exit"] = "exit"
    after_step: str | None = None


@dataclass(frozen=True)
class Move:
    """軸平行の直線区間。"exit"は残っている部品のAABBの外まで動かす。最後の区間に限る。"""

    direction: Direction
    distance_mm: float | Literal["exit"] = "exit"


@dataclass(frozen=True)
class Step:
    """分解の1手順。partsを一体として経路に沿って動かし、以降の状態から除く。"""

    id: str
    parts: tuple[str, ...]
    path: tuple[Move, ...]
    # Noneならassemblyの値を使う。
    fit_clearance_mm: float | None = None


@dataclass(frozen=True)
class Assembly:
    """記述した部品位置を組立完了の状態とし、stepsを順に実行して分解する。

    組立順序は分解の逆とする。どのstepにも現れない部品は最後まで残る。
    fit_clearance_mmは移動方向に垂直な向きに要求する隙間で、0は硬い干渉だけを見る。
    """

    steps: tuple[Step, ...] = ()
    fit_clearance_mm: float = 0.0


@dataclass(frozen=True)
class Screw:
    """ネジの寸法。lengthは頭の座面から先端まで、majorはねじ部の外径、headは頭の外径。"""

    length_mm: float
    major_mm: float
    head_mm: float


@dataclass(frozen=True)
class SelfTapping:
    """印刷した下穴へ直接ねじ込む。"""

    pilot_mm: float
    kind: Literal["self_tapping"] = "self_tapping"


@dataclass(frozen=True)
class Insert:
    """熱圧入インサート。baseの境目と面一に埋まる。holeは圧入前の下穴の径。"""

    hole_mm: float
    length_mm: float
    kind: Literal["insert"] = "insert"


@dataclass(frozen=True)
class Release:
    """ネジを外す状態。after_stepを終えた状態で外し、Noneなら組立完了の状態で外す。"""

    after_step: str | None = None


@dataclass(frozen=True)
class Fastener:
    """ネジ固定。clampの部品をbaseの部品へ締める。寸法は組立完了の状態で評価する。

    directionは締め込む向き (頭から先端へ)、centerは軸に垂直な面上の座標で
    Cylinderと同じ順に並ぶ。seat_mmは頭が当たる面、joint_mmはclampとbaseの境目の
    軸方向の座標である。clampが空の場合、締める対象は部品として記述されていない。
    through_mmはclampに開ける貫通穴の径で、頭の座面の内径になる。

    releaseはネジを外す状態で、省略するとネジは外さない。clamp_keepoutsはネジで
    締めているkeepout (基板など) のid。ネジを外すまで、baseとこれらは一体として扱う。
    """

    id: str
    base: str
    clamp: tuple[str, ...]
    direction: Direction
    center: Vec2
    seat_mm: float
    joint_mm: float
    screw: Screw
    through_mm: float
    anchor: SelfTapping | Insert
    min_engagement_mm: float
    min_boss_wall_mm: float
    release: Release | None = None
    clamp_keepouts: tuple[str, ...] = ()


@dataclass(frozen=True)
class SnapFit:
    """矩形断面の片持ち梁によるsnap fit。

    beamとhookはpartのadd boxのfeature id。length_directionは梁の根元から先端への向き、
    deflectionは外すときにフックが動く向きで、deflection_mmだけたわませると外れる。
    stepはpartかmateの一方を動かし、この結合を外す分解stepである。
    hook_featuresはフックの直方体に接し、フックと一緒にたわむpartのadd featureのidで、
    差し込み側の斜面や造形で下を向く面の面取りに使う。梁の寸法は梁とフックの直方体から求める。
    """

    id: str
    part: str
    beam: str
    hook: str
    length_direction: Direction
    deflection: Direction
    deflection_mm: float
    mate: str
    step: str
    hook_features: tuple[str, ...] = ()


@dataclass(frozen=True)
class PlugSource:
    """プラグ外形の値の出典。kindがdatasheetならreferenceに品番と資料名、measuredなら
    測定対象と方法を記す。"""

    kind: SourceKind
    reference: str


@dataclass(frozen=True)
class Connector:
    """筐体の壁に開けるコネクタ開口。

    openingはpartのcut boxのfeature id、sweepはプラグを抜く掃引のid。plug_mmは抜く向きに
    垂直なプラグ断面で、並びはcylinderのcenterと同じ軸順 (x方向に抜くなら(y, z))。
    開口はプラグとの間に各辺でclearance_mm以上の隙間を持つ。
    """

    id: str
    part: str
    opening: str
    sweep: str
    plug_mm: Vec2
    clearance_mm: float
    source: PlugSource


@dataclass(frozen=True)
class RevoluteJoint:
    """軸平行のヒンジ軸周りの回転関節。range_degは組立姿勢 (0°) を含む角度範囲 (度)。"""

    axis: Axis
    pivot: Vec2
    range_deg: Vec2
    contact_radius_mm: float | None = None
    kind: Literal["revolute"] = "revolute"


@dataclass(frozen=True)
class PrismaticJoint:
    """軸平行の並進スライダ関節。range_mmは組立姿勢 (0 mm) を含む移動量範囲 (mm)。"""

    direction: Direction
    range_mm: Vec2
    kind: Literal["prismatic"] = "prismatic"


JointKind = RevoluteJoint | PrismaticJoint


@dataclass(frozen=True)
class Joint:
    """部品間の物理的な可動関節。全可動域にわたる干渉・噛み込みと動作隙間を検査する。"""

    id: str
    part: str
    base: str
    kind: JointKind
    clearance_mm: float = 0.0


@dataclass(frozen=True)
class StrapHole:
    """ストラップ穴・ランヤードラグ。貫通径、引張荷重に対する縁破断、および層間剥離を検査する。"""

    id: str
    part: str
    axis: Axis
    center: Vec2
    bore_mm: float
    span: Vec2
    pull_direction: Direction
    pull_newtons: float
    safety_factor: float = 2.0


@dataclass(frozen=True)
class ToleranceFit:
    """製造寸法公差と温度変化 (定常熱伝導FEMまたは運転温度指定) の熱膨張差を重ね合わせた隙間検証。"""

    id: str
    part: str
    nominal_dimension_mm: float
    nominal_gap_mm: float
    part_tolerance_mm: float
    mate_tolerance_mm: float
    min_gap_mm: float
    source: str
    mate: str | None = None
    part_is_outer: bool = True
    max_gap_mm: float | None = None
    reference_temperature_c: float | None = None
    operating_temperature_c: float | None = None
    thermal_case: str | None = None
    mate_thermal_expansion_per_k: float | None = None


@dataclass(frozen=True)
class Surface:
    """部品の表面すべて。"""

    kind: Literal["surface"] = "surface"


@dataclass(frozen=True)
class AtFastener:
    """ネジ固定の荷重を受ける面。baseの部品では下穴の壁、clampの部品では頭の座面。"""

    id: str
    kind: Literal["fastener"] = "fastener"


@dataclass(frozen=True)
class AtKeepout:
    """keepoutの箱 (clearanceを含めない) に接する表面。基板の発熱などに使う。"""

    id: str
    kind: Literal["keepout"] = "keepout"


@dataclass(frozen=True)
class AtConnector:
    """コネクタ開口の縁の表面。プラグの挿抜の力などに使う。"""

    id: str
    kind: Literal["connector"] = "connector"


# 荷重、拘束、発熱、放熱を掛ける部品表面の領域。Boxは軸平行のbox内の表面を表す。
# 解析の格子の露出した面のうち、面の中心が領域に入るものを選ぶ。
Region = Surface | Box | AtFastener | AtKeepout | AtConnector


@dataclass(frozen=True)
class Force:
    """領域へ掛ける合計の力 (N)。領域の表面へ一様に分布させる。"""

    region: Region
    newtons: Vec3


@dataclass(frozen=True)
class StructuralCase:
    """部品1つの線形弾性の荷重ケース。supportsの表面の変位を0に拘束する。

    許容応力をsafety_factor (1以上) で割った値と比べる。max_deflection_mmを与えると
    最大の変位 (mm) も判定する。voxel_mmは解析の格子間隔で、省略するとPolicy.voxel_mmを使う。
    格子間隔の2倍と4倍でも解いて収束を確かめるため、4倍の格子で消える細い形状を含む部品は
    評価できない。拘束と荷重の領域から8·voxel_mm以内の応力は判定せず、`<id>/boundary_stress`
    として未評価で残す。
    """

    id: str
    part: str
    supports: tuple[Region, ...]
    forces: tuple[Force, ...] = ()
    safety_factor: float = 1.0
    max_deflection_mm: float | None = None
    voxel_mm: float | None = None
    acceleration_m_per_s2: Vec3 | None = None
    thermal_case: str | None = None
    reference_temperature_c: float | None = None


@dataclass(frozen=True)
class HeatInput:
    """領域へ入る熱量 (W)。領域の表面へ一様に分布させる。"""

    region: Region
    watts: float


@dataclass(frozen=True)
class FixedTemperature:
    """領域の温度 (°C) を固定する。"""

    region: Region
    celsius: float


@dataclass(frozen=True)
class Convection:
    """領域の表面から周囲の空気への対流。h_w_per_m2kは熱伝達係数 (W/(m²·K))、ambient_cは
    周囲温度 (°C)。1つの面は、先に書いた対流にだけ属する。"""

    region: Region
    h_w_per_m2k: float
    ambient_c: float


@dataclass(frozen=True)
class ThermalCase:
    """部品1つの定常熱伝導のケース。部品のどこもmax_temperature_c (°C) を超えないことを判定する。

    筐体内の空気は、利用者が与える周囲温度として扱う。熱の出口として、対流か固定温度が1つ以上
    必要である。接触熱抵抗と放射は扱わない。voxel_mmはStructuralCaseと同じ意味である。
    """

    id: str
    part: str
    max_temperature_c: float
    heat_inputs: tuple[HeatInput, ...] = ()
    fixed_temperatures: tuple[FixedTemperature, ...] = ()
    convection: tuple[Convection, ...] = ()
    voxel_mm: float | None = None


@dataclass(frozen=True)
class ModalCase:
    """部品1つの固有振動数 (モーダル) 解析ケース。第1次固有振動数の下限と加振周波数帯との離調を判定する。"""

    id: str
    part: str
    supports: tuple[Region, ...]
    min_frequency_hz: float
    excitation_hz: tuple[float, ...] = ()
    min_resonance_margin: float | None = None
    voxel_mm: float | None = None


@dataclass(frozen=True)
class Payload:
    """収納物・搭載物 (工具、基板など部品として形状を持たない物) の質量 (g) と重心 (mm)。"""

    id: str
    mass_g: float
    center: Vec3


@dataclass(frozen=True)
class StabilityCase:
    """部品群と収納物を合わせた重心・接地凸包・静的転倒角の解析ケース。"""

    id: str
    parts: tuple[str, ...]
    min_tip_angle_deg: float
    down: Direction = "minus_z"
    payloads: tuple[Payload, ...] = ()
    voxel_mm: float | None = None


@dataclass(frozen=True)
class Analyses:
    """強度・熱・固有振動数・転倒安定性の解析ケース。宣言しない種類のruleは未評価として残る。"""

    structural: tuple[StructuralCase, ...] = ()
    thermal: tuple[ThermalCase, ...] = ()
    modal: tuple[ModalCase, ...] = ()
    stability: tuple[StabilityCase, ...] = ()


@dataclass(frozen=True)
class Policy:
    min_feature_mm: float = 1.2
    # tessellationの弦誤差を吸収する、出力STLとsolidの体積差の相対許容量。
    mesh_volume_tolerance: float = 0.01
    # 最終形状をrasterizeする格子の間隔。細かいほど正確になり、cell数は3乗で増える。
    voxel_mm: float = 0.2
    # 接続部に要求する最小断面。製造法に依らない構造の要求である。肉厚、積層方向、
    # overhang、bridgeは製造法に依るため、部品の製造案 (ManufacturingPlan) が持つ。
    min_neck_mm: float = 1.2
    required: tuple[Rule, ...] = (
        "feature_thickness", "valid_solid", "single_solid", "keepout_clearance",
        "access_clearance", "part_interference",
        "final_wall_thickness", "neck_section", "closed_cavity", "support_free",
        "disassembly_path", "disassembly_separation", "fastener_fit", "snap_fit",
        "fastener_release", "connector_fit",
    )


def _without_unset(value: Any) -> Any:
    """未指定の値をJSONから除く。対象は面別clearance、stepのfit_clearance_mm、Sweepの省略可能な値、
    部品のmaterial、featureのrotation、材料の省略可能な定数、keepoutのattached_to、解析ケースのmax_deflection_mmとvoxel_mmである。

    asdictはtupleをtupleのまま返すため、listと同じに扱わないと入れ子を降りられない。
    """
    if isinstance(value, dict):
        return {key: _without_unset(item) for key, item in value.items() if item is not None}
    if isinstance(value, (list, tuple)):
        return [_without_unset(item) for item in value]
    return value


def _expand_access(data: dict) -> dict:
    """keepoutのaccessをSweepへ展開する。Rust側がv3のaccessを昇格する規則と同じ順とする。"""
    derived = []
    for keepout in data["keepouts"]:
        for direction in keepout.pop("access"):
            derived.append({
                "id": f"{keepout['id']}_{direction}", "keepout": keepout["id"],
                "direction": direction, "distance_mm": "exit",
            })
    return {**data, "sweeps": derived + list(data["sweeps"])}


def _shape_from_dict(data: dict) -> Shape:
    kind = data["kind"]
    if kind == "box":
        return Box(tuple(data["min"]), tuple(data["max"]))
    if kind == "cylinder":
        return Cylinder(data["axis"], tuple(data["center"]), data["radius"], tuple(data["span"]))
    if kind == "fillet":
        return Fillet(
            data["axis"], tuple(data["edge"]), data["radius"],
            tuple(data["span"]), tuple(data["toward"]),
        )
    if kind == "chamfer":
        return Chamfer(
            data["axis"], tuple(data["edge"]), tuple(data["distances"]),
            tuple(data["span"]), tuple(data["toward"]),
        )
    raise ValueError(f"unsupported shape kind: {kind}")


def _rotation_from_dict(data: dict) -> Rotation:
    return Rotation(data["axis"], data["angle_deg"], tuple(data["pivot"]))


def _process_from_dict(data: dict) -> Process:
    kind = data["kind"]
    if kind == "fdm":
        return Fdm(
            data["min_wall_mm"],
            data["overhang_angle_deg"],
            data["bridge_max_mm"],
            max_support_ratio=data.get("max_support_ratio"),
            min_support_access_mm=data.get("min_support_access_mm"),
            min_bed_area_mm2=data.get("min_bed_area_mm2"),
        )
    if kind == "resin":
        return Resin(
            data["min_wall_mm"],
            data["overhang_angle_deg"],
            data["bridge_max_mm"],
            data["min_drain_mm"],
            max_support_ratio=data.get("max_support_ratio"),
            min_support_access_mm=data.get("min_support_access_mm"),
            min_bed_area_mm2=data.get("min_bed_area_mm2"),
        )
    if kind == "milling":
        setups = tuple(Orientation(**setup) for setup in data.get("additional_setups", ()))
        return Milling(
            data["min_wall_mm"], data["tool_diameter_mm"], data["tool_length_mm"],
            additional_setups=setups,
        )
    if kind == "molding":
        return Molding(data["min_wall_mm"], data["max_wall_mm"])
    raise ValueError(f"unsupported process kind: {kind}")


def _region_from_dict(data: dict) -> Region:
    kind = data["kind"]
    if kind == "surface":
        return Surface()
    if kind == "box":
        return Box(tuple(data["min"]), tuple(data["max"]))
    if kind == "fastener":
        return AtFastener(data["id"])
    if kind == "keepout":
        return AtKeepout(data["id"])
    if kind == "connector":
        return AtConnector(data["id"])
    raise ValueError(f"unsupported region kind: {kind}")


@dataclass(frozen=True)
class Model:
    parts: tuple[Part, ...]
    keepouts: tuple[Keepout, ...] = ()
    policy: Policy = field(default_factory=Policy)
    schema_version: int = 17
    units: Literal["mm"] = "mm"
    # 後から加えたfieldは末尾に置き、既存の位置引数 (parts, keepouts, policy) を保つ。
    assembly: Assembly = field(default_factory=Assembly)
    sweeps: tuple[Sweep, ...] = ()
    fasteners: tuple[Fastener, ...] = ()
    materials: tuple[Material, ...] = ()
    snap_fits: tuple[SnapFit, ...] = ()
    connectors: tuple[Connector, ...] = ()
    # 製造案を持たない部品に補う製造案。
    default_manufacturing: ManufacturingPlan = DEFAULT_PLAN
    analyses: Analyses = field(default_factory=Analyses)
    joints: tuple[Joint, ...] = ()
    strap_holes: tuple[StrapHole, ...] = ()
    tolerances: tuple[ToleranceFit, ...] = ()

    @classmethod
    def from_json(cls, raw: str) -> "Model":
        """JSON文字列からモデルを復元する。旧版のschemaはRust側で現行版へ昇格・検証する。"""
        data = json.loads(_native.normalize_model(raw))
        parts = tuple(
            Part(
                id=part["id"],
                features=tuple(
                    Feature(
                        id=feat["id"],
                        shape=_shape_from_dict(feat["shape"]),
                        role=feat["role"],
                        operation=feat["operation"],
                        rotation=_rotation_from_dict(feat["rotation"]) if "rotation" in feat else None,
                    )
                    for feat in part["features"]
                ),
                material=part.get("material"),
                manufacturing=tuple(
                    ManufacturingPlan(
                        id=plan["id"],
                        process=_process_from_dict(plan["process"]),
                        source=plan["source"],
                        orientation=Orientation(**plan.get("orientation", {})),
                        material=plan.get("material"),
                    )
                    for plan in part["manufacturing"]
                ),
                adopted=part["adopted"],
            )
            for part in data["parts"]
        )
        keepouts = tuple(
            Keepout(
                id=item["id"],
                shape=_shape_from_dict(item["shape"]),
                clearance_mm=Clearance(**item["clearance_mm"]),
                attached_to=item.get("attached_to"),
            )
            for item in data["keepouts"]
        )
        sweeps = tuple(
            Sweep(
                id=item["id"],
                direction=item["direction"],
                shape=_shape_from_dict(item["shape"]) if "shape" in item else None,
                keepout=item.get("keepout"),
                distance_mm=item["distance_mm"],
                after_step=item.get("after_step"),
            )
            for item in data.get("sweeps", ())
        )
        assembly_raw = data.get("assembly", {})
        assembly = Assembly(
            steps=tuple(
                Step(
                    id=step["id"],
                    parts=tuple(step["parts"]),
                    path=tuple(Move(seg["direction"], seg["distance_mm"]) for seg in step["path"]),
                    fit_clearance_mm=step.get("fit_clearance_mm"),
                )
                for step in assembly_raw.get("steps", ())
            ),
            fit_clearance_mm=assembly_raw.get("fit_clearance_mm", 0.0),
        )
        fasteners = tuple(
            Fastener(
                id=item["id"],
                base=item["base"],
                clamp=tuple(item["clamp"]),
                direction=item["direction"],
                center=tuple(item["center"]),
                seat_mm=item["seat_mm"],
                joint_mm=item["joint_mm"],
                screw=Screw(**item["screw"]),
                through_mm=item["through_mm"],
                anchor=(
                    SelfTapping(item["anchor"]["pilot_mm"])
                    if item["anchor"]["kind"] == "self_tapping"
                    else Insert(item["anchor"]["hole_mm"], item["anchor"]["length_mm"])
                ),
                min_engagement_mm=item["min_engagement_mm"],
                min_boss_wall_mm=item["min_boss_wall_mm"],
                release=Release(item["release"].get("after_step")) if "release" in item else None,
                clamp_keepouts=tuple(item.get("clamp_keepouts", ())),
            )
            for item in data.get("fasteners", ())
        )
        materials = tuple(
            Material(
                id=item["id"],
                name=item["name"],
                source=item["source"],
                allowable_strain=item.get("allowable_strain"),
                elastic=Elastic(**item["elastic"]) if "elastic" in item else None,
                allowable_stress_mpa=item.get("allowable_stress_mpa"),
                interlayer_allowable_stress_mpa=item.get("interlayer_allowable_stress_mpa"),
                thermal_conductivity_w_per_mk=item.get("thermal_conductivity_w_per_mk"),
                density_kg_per_m3=item.get("density_kg_per_m3"),
                thermal_expansion_per_k=item.get("thermal_expansion_per_k"),
            )
            for item in data.get("materials", ())
        )
        snap_fits = tuple(
            SnapFit(**{**item, "hook_features": tuple(item.get("hook_features", ()))})
            for item in data.get("snap_fits", ())
        )
        connectors = tuple(
            Connector(
                id=item["id"],
                part=item["part"],
                opening=item["opening"],
                sweep=item["sweep"],
                plug_mm=tuple(item["plug_mm"]),
                clearance_mm=item["clearance_mm"],
                source=PlugSource(**item["source"]),
            )
            for item in data.get("connectors", ())
        )
        joints = tuple(
            Joint(
                id=item["id"],
                part=item["part"],
                base=item["base"],
                kind=(
                    RevoluteJoint(
                        axis=item["kind"]["axis"],
                        pivot=tuple(item["kind"]["pivot"]),
                        range_deg=tuple(item["kind"]["range_deg"]),
                        contact_radius_mm=item["kind"].get("contact_radius_mm"),
                    )
                    if item["kind"]["kind"] == "revolute"
                    else PrismaticJoint(
                        direction=item["kind"]["direction"],
                        range_mm=tuple(item["kind"]["range_mm"]),
                    )
                ),
                clearance_mm=item.get("clearance_mm", 0.0),
            )
            for item in data.get("joints", ())
        )
        strap_holes = tuple(
            StrapHole(
                id=item["id"],
                part=item["part"],
                axis=item["axis"],
                center=tuple(item["center"]),
                bore_mm=item["bore_mm"],
                span=tuple(item["span"]),
                pull_direction=item["pull_direction"],
                pull_newtons=item["pull_newtons"],
                safety_factor=item["safety_factor"],
            )
            for item in data.get("strap_holes", ())
        )
        tolerances = tuple(
            ToleranceFit(
                id=item["id"],
                part=item["part"],
                mate=item.get("mate"),
                part_is_outer=item.get("part_is_outer", True),
                nominal_dimension_mm=item["nominal_dimension_mm"],
                nominal_gap_mm=item["nominal_gap_mm"],
                part_tolerance_mm=item["part_tolerance_mm"],
                mate_tolerance_mm=item["mate_tolerance_mm"],
                min_gap_mm=item["min_gap_mm"],
                max_gap_mm=item.get("max_gap_mm"),
                reference_temperature_c=item.get("reference_temperature_c"),
                operating_temperature_c=item.get("operating_temperature_c"),
                thermal_case=item.get("thermal_case"),
                mate_thermal_expansion_per_k=item.get("mate_thermal_expansion_per_k"),
                source=item["source"],
            )
            for item in data.get("tolerances", ())
        )
        analyses_raw = data.get("analyses", {})
        analyses = Analyses(
            structural=tuple(
                StructuralCase(
                    id=case["id"],
                    part=case["part"],
                    supports=tuple(_region_from_dict(r) for r in case["supports"]),
                    forces=tuple(
                        Force(_region_from_dict(f["region"]), tuple(f["newtons"]))
                        for f in case.get("forces", ())
                    ),
                    safety_factor=case["safety_factor"],
                    max_deflection_mm=case.get("max_deflection_mm"),
                    voxel_mm=case.get("voxel_mm"),
                    acceleration_m_per_s2=(
                        tuple(case["acceleration_m_per_s2"]) if "acceleration_m_per_s2" in case else None
                    ),
                    thermal_case=case.get("thermal_case"),
                    reference_temperature_c=case.get("reference_temperature_c"),
                )
                for case in analyses_raw.get("structural", ())
            ),
            thermal=tuple(
                ThermalCase(
                    id=case["id"],
                    part=case["part"],
                    max_temperature_c=case["max_temperature_c"],
                    heat_inputs=tuple(
                        HeatInput(_region_from_dict(h["region"]), h["watts"])
                        for h in case.get("heat_inputs", ())
                    ),
                    fixed_temperatures=tuple(
                        FixedTemperature(_region_from_dict(t["region"]), t["celsius"])
                        for t in case.get("fixed_temperatures", ())
                    ),
                    convection=tuple(
                        Convection(_region_from_dict(c["region"]), c["h_w_per_m2k"], c["ambient_c"])
                        for c in case.get("convection", ())
                    ),
                    voxel_mm=case.get("voxel_mm"),
                )
                for case in analyses_raw.get("thermal", ())
            ),
            modal=tuple(
                ModalCase(
                    id=case["id"],
                    part=case["part"],
                    supports=tuple(_region_from_dict(r) for r in case["supports"]),
                    min_frequency_hz=case["min_frequency_hz"],
                    excitation_hz=tuple(case.get("excitation_hz", ())),
                    min_resonance_margin=case.get("min_resonance_margin"),
                    voxel_mm=case.get("voxel_mm"),
                )
                for case in analyses_raw.get("modal", ())
            ),
            stability=tuple(
                StabilityCase(
                    id=case["id"],
                    parts=tuple(case["parts"]),
                    min_tip_angle_deg=case["min_tip_angle_deg"],
                    down=case.get("down", "minus_z"),
                    payloads=tuple(
                        Payload(p["id"], p["mass_g"], tuple(p["center"]))
                        for p in case.get("payloads", ())
                    ),
                    voxel_mm=case.get("voxel_mm"),
                )
                for case in analyses_raw.get("stability", ())
            ),
        )
        policy_raw = data["policy"]
        policy = Policy(
            min_feature_mm=policy_raw["min_feature_mm"],
            mesh_volume_tolerance=policy_raw["mesh_volume_tolerance"],
            voxel_mm=policy_raw["voxel_mm"],
            min_neck_mm=policy_raw["min_neck_mm"],
            required=tuple(policy_raw["required"]),
        )
        return cls(
            parts=parts,
            keepouts=keepouts,
            policy=policy,
            schema_version=data["schema_version"],
            units=data["units"],
            assembly=assembly,
            sweeps=sweeps,
            fasteners=fasteners,
            materials=materials,
            snap_fits=snap_fits,
            connectors=connectors,
            analyses=analyses,
            joints=joints,
            strap_holes=strap_holes,
            tolerances=tolerances,
        )

    def to_json(self) -> str:
        data = _expand_access(_without_unset(asdict(self)))
        default = data.pop("default_manufacturing")
        for part in data["parts"]:
            if not part["manufacturing"]:
                part["manufacturing"] = [default]
            if "adopted" not in part:
                if len(part["manufacturing"]) != 1:
                    raise ValueError(f"part {part['id']}: adopted is required with several manufacturing plans")
                part["adopted"] = part["manufacturing"][0]["id"]
        return _native.normalize_model(json.dumps(data, allow_nan=False))

    def preflight(self) -> dict:
        return json.loads(_native.preflight(self.to_json()))
