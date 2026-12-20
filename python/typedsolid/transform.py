"""24通りの軸平行剛体変換、鏡映反転、等間隔配列複製。

IRのprimitiveはすべて軸平行であるため、許容する回転は立方体の回転群 SO(3, Z) の24要素に限る。
三角関数を使わず整数行列 {-1, 0, 1} だけで計算するため、丸め誤差による軸からのずれが生じない。
"""

from collections.abc import Sequence
from dataclasses import dataclass, replace
from typing import Literal

from .model import (
    AtConnector, AtFastener, AtKeepout, Axis, Box, Chamfer, Clearance, Cylinder, Direction, Fastener, Feature, Fillet,
    Keepout, Region, Shape, Surface, Sweep, Vec3,
)

__all__ = [
    "Placement", "RightAngle", "linear_pattern", "mirror_feature", "mirror_features", "mirror_shape",
    "rotate_feature", "rotate_shape", "translate_feature", "translate_features", "translate_shape",
]

RightAngle = Literal[0, 90, 180, 270]
Matrix3 = tuple[tuple[int, int, int], tuple[int, int, int], tuple[int, int, int]]

_AXES: tuple[Axis, Axis, Axis] = ("x", "y", "z")
_DIRS_BY_AXIS: tuple[tuple[Direction, Direction], ...] = (
    ("minus_x", "plus_x"),
    ("minus_y", "plus_y"),
    ("minus_z", "plus_z"),
)
_DIR_VECTOR: dict[Direction, tuple[int, int, int]] = {
    "minus_x": (-1, 0, 0),
    "plus_x": (1, 0, 0),
    "minus_y": (0, -1, 0),
    "plus_y": (0, 1, 0),
    "minus_z": (0, 0, -1),
    "plus_z": (0, 0, 1),
}
_VECTOR_DIR: dict[tuple[int, int, int], Direction] = {vec: name for name, vec in _DIR_VECTOR.items()}

# local +Z を指定の方向へ写す右手系 (det = +1) の基底行列。各行は世界座標成分、各列は local X, Y, Z。
_BASE_MATRIX: dict[Direction, Matrix3] = {
    "plus_z": ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    "minus_z": ((1, 0, 0), (0, -1, 0), (0, 0, -1)),
    "plus_x": ((0, 0, 1), (0, 1, 0), (-1, 0, 0)),
    "minus_x": ((0, 0, -1), (0, 1, 0), (1, 0, 0)),
    "plus_y": ((1, 0, 0), (0, 0, 1), (0, -1, 0)),
    "minus_y": ((1, 0, 0), (0, 0, -1), (0, 1, 0)),
}

# local +Z 周りの右手系回転 (0, 90, 180, 270°)。
_TURN_MATRIX: dict[int, Matrix3] = {
    0: ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    90: ((0, -1, 0), (1, 0, 0), (0, 0, 1)),
    180: ((-1, 0, 0), (0, -1, 0), (0, 0, 1)),
    270: ((0, 1, 0), (-1, 0, 0), (0, 0, 1)),
}


def _matmul(a: Matrix3, b: Matrix3) -> Matrix3:
    return tuple(  # type: ignore[return-value]
        tuple(sum(a[row][k] * b[k][col] for k in range(3)) for col in range(3))
        for row in range(3)
    )


def _plane_indices(axis_index: int) -> tuple[int, int]:
    if axis_index == 0:
        return (1, 2)
    if axis_index == 1:
        return (0, 2)
    return (0, 1)


def _apply_point(matrix: Matrix3, origin: Vec3, point: Vec3) -> Vec3:
    return (
        origin[0] + matrix[0][0] * point[0] + matrix[0][1] * point[1] + matrix[0][2] * point[2],
        origin[1] + matrix[1][0] * point[0] + matrix[1][1] * point[1] + matrix[1][2] * point[2],
        origin[2] + matrix[2][0] * point[0] + matrix[2][1] * point[1] + matrix[2][2] * point[2],
    )


def _apply_direction(matrix: Matrix3, direction: Direction) -> Direction:
    vec = _DIR_VECTOR[direction]
    out = (
        matrix[0][0] * vec[0] + matrix[0][1] * vec[1] + matrix[0][2] * vec[2],
        matrix[1][0] * vec[0] + matrix[1][1] * vec[1] + matrix[1][2] * vec[2],
        matrix[2][0] * vec[0] + matrix[2][1] * vec[1] + matrix[2][2] * vec[2],
    )
    return _VECTOR_DIR[out]


def _apply_axis(matrix: Matrix3, axis: Axis) -> Axis:
    direction: Direction = f"plus_{axis}"  # type: ignore[assignment]
    return _apply_direction(matrix, direction)[-1]  # type: ignore[return-value]


def _apply_shape(matrix: Matrix3, origin: Vec3, shape: Shape) -> Shape:
    if isinstance(shape, Box):
        c0 = _apply_point(matrix, origin, shape.min)
        c1 = _apply_point(matrix, origin, shape.max)
        return Box(
            (min(c0[0], c1[0]), min(c0[1], c1[1]), min(c0[2], c1[2])),
            (max(c0[0], c1[0]), max(c0[1], c1[1]), max(c0[2], c1[2])),
        )
    old_a = _AXES.index(shape.axis)
    u0, u1 = _plane_indices(old_a)
    new_axis = _apply_axis(matrix, shape.axis)
    new_a = _AXES.index(new_axis)
    w0, w1 = _plane_indices(new_a)

    if isinstance(shape, Cylinder):
        p0 = [0.0, 0.0, 0.0]
        p1 = [0.0, 0.0, 0.0]
        p0[old_a], p1[old_a] = shape.span
        p0[u0] = p1[u0] = shape.center[0]
        p0[u1] = p1[u1] = shape.center[1]
        q0 = _apply_point(matrix, origin, (p0[0], p0[1], p0[2]))
        q1 = _apply_point(matrix, origin, (p1[0], p1[1], p1[2]))
        return Cylinder(
            axis=new_axis,
            center=(q0[w0], q0[w1]),
            radius=shape.radius,
            span=(min(q0[new_a], q1[new_a]), max(q0[new_a], q1[new_a])),
        )

    p0 = [0.0, 0.0, 0.0]
    p1 = [0.0, 0.0, 0.0]
    p0[old_a], p1[old_a] = shape.span
    p0[u0] = p1[u0] = shape.edge[0]
    p0[u1] = p1[u1] = shape.edge[1]
    q0 = _apply_point(matrix, origin, (p0[0], p0[1], p0[2]))
    q1 = _apply_point(matrix, origin, (p1[0], p1[1], p1[2]))
    new_span = (min(q0[new_a], q1[new_a]), max(q0[new_a], q1[new_a]))
    new_edge = (q0[w0], q0[w1])

    if isinstance(shape, Fillet):
        dirs = {
            _apply_direction(matrix, d)[-1]: _apply_direction(matrix, d)
            for d in shape.toward
        }
        return Fillet(
            axis=new_axis,
            edge=new_edge,
            radius=shape.radius,
            span=new_span,
            toward=(dirs[_AXES[w0]], dirs[_AXES[w1]]),
        )

    if isinstance(shape, Chamfer):
        mapped = {
            _apply_direction(matrix, shape.toward[k])[-1]: (
                _apply_direction(matrix, shape.toward[k]),
                shape.distances[k],
            )
            for k in range(2)
        }
        d0, dist0 = mapped[_AXES[w0]]
        d1, dist1 = mapped[_AXES[w1]]
        return Chamfer(
            axis=new_axis,
            edge=new_edge,
            distances=(dist0, dist1),
            span=new_span,
            toward=(d0, d1),
        )
    raise TypeError(f"unsupported shape: {shape!r}")


def _prefixed(id: str, prefix: str) -> str:
    return f"{prefix}{id}" if prefix else id


@dataclass(frozen=True)
class Placement:
    """局所座標系からmodel座標系への軸平行剛体変換 (SO(3, Z) の24姿勢 + 並進)。

    先に局所 +Z 周りに turn_deg (0, 90, 180, 270°) 回し、次に局所 +Z を z_dir へ写してから
    origin だけ並進する。
    """

    origin: Vec3 = (0.0, 0.0, 0.0)
    z_dir: Direction = "plus_z"
    turn_deg: RightAngle = 0

    def __post_init__(self) -> None:
        if self.z_dir not in _BASE_MATRIX:
            raise ValueError(f"invalid z_dir: {self.z_dir!r}")
        if isinstance(self.turn_deg, bool) or self.turn_deg not in _TURN_MATRIX:
            raise ValueError(f"turn_deg must be one of 0, 90, 180, 270; got {self.turn_deg!r}")

    def matrix(self) -> Matrix3:
        """3×3の整数回転行列 (det = +1)。"""
        return _matmul(_BASE_MATRIX[self.z_dir], _TURN_MATRIX[self.turn_deg])

    def point(self, point: Vec3) -> Vec3:
        return _apply_point(self.matrix(), self.origin, point)

    def direction(self, direction: Direction) -> Direction:
        return _apply_direction(self.matrix(), direction)

    def axis(self, axis: Axis) -> Axis:
        return _apply_axis(self.matrix(), axis)

    def shape(self, shape: Shape) -> Shape:
        return _apply_shape(self.matrix(), self.origin, shape)

    def clearance(self, clearance: Clearance) -> Clearance:
        matrix = self.matrix()
        faces: dict[str, float | None] = {}
        for local_face in _DIR_VECTOR:
            value = getattr(clearance, local_face)
            if value is not None:
                faces[_apply_direction(matrix, local_face)] = value
        return Clearance(default=clearance.default, **faces)

    def feature(self, feature: Feature, *, prefix: str = "") -> Feature:
        return replace(feature, id=_prefixed(feature.id, prefix), shape=self.shape(feature.shape))

    def features(self, features: Sequence[Feature], *, prefix: str = "") -> tuple[Feature, ...]:
        return tuple(self.feature(item, prefix=prefix) for item in features)

    def keepout(self, keepout: Keepout, *, prefix: str = "") -> Keepout:
        return replace(
            keepout,
            id=_prefixed(keepout.id, prefix),
            shape=self.shape(keepout.shape),
            clearance_mm=self.clearance(keepout.clearance_mm),
            access=tuple(self.direction(d) for d in keepout.access),
        )

    def sweep(self, sweep: Sweep, *, prefix: str = "") -> Sweep:
        return replace(
            sweep,
            id=_prefixed(sweep.id, prefix),
            direction=self.direction(sweep.direction),
            shape=None if sweep.shape is None else self.shape(sweep.shape),
        )

    def region(self, region: Region) -> Region:
        if isinstance(region, Box):
            transformed = self.shape(region)
            assert isinstance(transformed, Box)
            return transformed
        if isinstance(region, (Surface, AtFastener, AtKeepout, AtConnector)):
            return region
        raise TypeError(f"unsupported region: {region!r}")

    def fastener(self, fastener: Fastener, *, prefix: str = "") -> Fastener:
        old_a = _AXES.index(fastener.direction[-1])  # type: ignore[arg-type]
        u0, u1 = _plane_indices(old_a)
        p_seat = [0.0, 0.0, 0.0]
        p_joint = [0.0, 0.0, 0.0]
        p_seat[old_a], p_joint[old_a] = fastener.seat_mm, fastener.joint_mm
        p_seat[u0] = p_joint[u0] = fastener.center[0]
        p_seat[u1] = p_joint[u1] = fastener.center[1]
        q_seat = self.point((p_seat[0], p_seat[1], p_seat[2]))
        q_joint = self.point((p_joint[0], p_joint[1], p_joint[2]))
        new_dir = self.direction(fastener.direction)
        new_a = _AXES.index(new_dir[-1])  # type: ignore[arg-type]
        w0, w1 = _plane_indices(new_a)
        return replace(
            fastener,
            id=_prefixed(fastener.id, prefix),
            direction=new_dir,
            center=(q_seat[w0], q_seat[w1]),
            seat_mm=q_seat[new_a],
            joint_mm=q_joint[new_a],
        )


def translate_shape(shape: Shape, offset: Vec3) -> Shape:
    """形状を offset だけ平行移動する。"""
    return Placement(origin=offset).shape(shape)


def translate_feature(feature: Feature, offset: Vec3, *, new_id: str | None = None) -> Feature:
    """Feature を offset だけ平行移動する。"""
    return replace(feature, id=feature.id if new_id is None else new_id, shape=translate_shape(feature.shape, offset))


def translate_features(features: Sequence[Feature], offset: Vec3, *, prefix: str = "") -> tuple[Feature, ...]:
    """複数の Feature を offset だけ平行移動する。"""
    return Placement(origin=offset).features(features, prefix=prefix)


def rotate_shape(
    shape: Shape, axis: Axis, turn_deg: RightAngle, *, center: Vec3 = (0.0, 0.0, 0.0),
) -> Shape:
    """center を通る axis (+X, +Y, +Z) 周りに右手系で turn_deg (0, 90, 180, 270°) 回転する。"""
    if axis not in _AXES:
        raise ValueError(f"invalid axis: {axis!r}")
    if isinstance(turn_deg, bool) or turn_deg not in _TURN_MATRIX:
        raise ValueError(f"turn_deg must be one of 0, 90, 180, 270; got {turn_deg!r}")
    c, s = _TURN_MATRIX[turn_deg][0][0], _TURN_MATRIX[turn_deg][1][0]
    if axis == "z":
        matrix: Matrix3 = ((c, -s, 0), (s, c, 0), (0, 0, 1))
    elif axis == "x":
        matrix = ((1, 0, 0), (0, c, -s), (0, s, c))
    else:
        matrix = ((c, 0, s), (0, 1, 0), (-s, 0, c))
    rc = _apply_point(matrix, (0.0, 0.0, 0.0), center)
    shift = (center[0] - rc[0], center[1] - rc[1], center[2] - rc[2])
    return _apply_shape(matrix, shift, shape)


def rotate_feature(
    feature: Feature, axis: Axis, turn_deg: RightAngle, *,
    center: Vec3 = (0.0, 0.0, 0.0), new_id: str | None = None,
) -> Feature:
    """Feature を指定軸周りに直角回転する。"""
    return replace(
        feature,
        id=feature.id if new_id is None else new_id,
        shape=rotate_shape(feature.shape, axis, turn_deg, center=center),
    )


def mirror_shape(shape: Shape, axis: Axis, coordinate_mm: float = 0.0) -> Shape:
    """平面 x_axis = coordinate_mm に関して形状を鏡映反転する。"""
    if axis not in _AXES:
        raise ValueError(f"invalid axis: {axis!r}")
    idx = _AXES.index(axis)
    rows = [[1 if r == c else 0 for c in range(3)] for r in range(3)]
    rows[idx][idx] = -1
    matrix: Matrix3 = tuple(tuple(row) for row in rows)  # type: ignore[assignment]
    shift_list = [0.0, 0.0, 0.0]
    shift_list[idx] = 2.0 * coordinate_mm
    return _apply_shape(matrix, (shift_list[0], shift_list[1], shift_list[2]), shape)


def mirror_feature(
    feature: Feature, axis: Axis, coordinate_mm: float = 0.0, *, new_id: str | None = None,
) -> Feature:
    """Feature を平面 x_axis = coordinate_mm に関して鏡映反転する。"""
    return replace(
        feature,
        id=new_id if new_id is not None else f"{feature.id}_mirrored",
        shape=mirror_shape(feature.shape, axis, coordinate_mm),
    )


def mirror_features(
    features: Sequence[Feature], axis: Axis, coordinate_mm: float = 0.0, *, prefix: str = "mirror_",
) -> tuple[Feature, ...]:
    """複数の Feature を平面 x_axis = coordinate_mm に関して鏡映反転した複製を返す。"""
    if not prefix:
        raise ValueError("mirror_features requires a non-empty prefix to avoid duplicate feature ids")
    return tuple(
        mirror_feature(item, axis, coordinate_mm, new_id=f"{prefix}{item.id}")
        for item in features
    )


def linear_pattern(
    features: Sequence[Feature], axis: Axis, count: int, pitch_mm: float, *, prefix: str = "",
) -> tuple[Feature, ...]:
    """Feature 列を axis 方向に pitch_mm 間隔で count 個並べたタプルを返す。"""
    if axis not in _AXES:
        raise ValueError(f"invalid axis: {axis!r}")
    if isinstance(count, bool) or count < 1:
        raise ValueError("count must be at least 1")
    idx = _AXES.index(axis)
    out: list[Feature] = []
    for step in range(count):
        delta = [0.0, 0.0, 0.0]
        delta[idx] = step * pitch_mm
        offset = (delta[0], delta[1], delta[2])
        for item in features:
            base_id = f"{prefix}{item.id}" if prefix else item.id
            item_id = f"{base_id}_{step}" if count > 1 or prefix else base_id
            out.append(translate_feature(item, offset, new_id=item_id))
    return tuple(out)
