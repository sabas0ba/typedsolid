//! 軸平行の直方体の要素からなる格子。八分木のcellと壁の要素が混在し、要素の面は揃わない。
//!
//! 節点は要素の8隅で、座標が一致する隅を1つの節点とする。ある要素の隅が、別の要素の面や辺の
//! 内側に乗る節点 (hanging node) は、その要素の8隅の値の三重線形補間で決まるものとし、未知数から
//! 除く。変位と温度は節点で連続となる。乗る先の要素が複数あれば、順位 (`Rank`) の最も高い要素を
//! 選ぶ。
//!
//! 壁の要素の隅は八分木のcellの面に、八分木の節点は壁の要素の面に乗り得るため、従属は循環する。
//! 従属の関係を節点のグラフとし、強連結成分ごとに小さな連立方程式を解いて、従属しない節点の
//! 線形結合として表す。方程式が特異な成分では、成分の節点を1つずつ従属しない節点に戻す。
//!
//! 露出した面は、要素の面から、同じ平面で接する他の要素の面を矩形として引いた残りである。

use crate::octree::CORNERS;
use std::collections::HashMap;

/// 要素の順位。従属する節点の補間先を選ぶ。壁の要素 (1) を八分木のcell (0) より上とし、
/// 同じ種類では厚さ、次に面内の一辺の大きい方を上とする。
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Rank(pub(crate) u8, pub(crate) f64, pub(crate) f64);

impl Rank {
    fn above(&self, other: &Rank) -> bool {
        (self.0, self.1, self.2) > (other.0, other.1, other.2)
    }
}

/// 軸平行の直方体の要素。単位はmm。
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Block {
    pub(crate) low: [f64; 3],
    pub(crate) high: [f64; 3],
    pub(crate) rank: Rank,
}

impl Block {
    pub(crate) fn size(&self) -> [f64; 3] {
        std::array::from_fn(|axis| self.high[axis] - self.low[axis])
    }

    pub(crate) fn volume(&self) -> f64 {
        self.size().into_iter().product()
    }

    pub(crate) fn centre(&self) -> [f64; 3] {
        std::array::from_fn(|axis| (self.low[axis] + self.high[axis]) / 2.0)
    }

    /// 隅aの座標。隅の順は`CORNERS`である。
    pub(crate) fn corner(&self, a: usize) -> [f64; 3] {
        std::array::from_fn(|axis| {
            if CORNERS[a][axis] == 1 {
                self.high[axis]
            } else {
                self.low[axis]
            }
        })
    }
}

/// 従属する節点と、その値を決める主節点と重み。
pub(crate) struct Constraints {
    /// 節点ごとの`masters`の範囲の始まり。節点の数より1多い。
    start: Vec<usize>,
    masters: Vec<(usize, f64)>,
}

impl Constraints {
    /// 節点の値を決める主節点と重み。従属しない節点では空。
    pub(crate) fn masters(&self, node: usize) -> &[(usize, f64)] {
        &self.masters[self.start[node]..self.start[node + 1]]
    }

    pub(crate) fn is_dependent(&self, node: usize) -> bool {
        self.start[node + 1] > self.start[node]
    }

    /// 節点の、従属を展開した (主節点, 重み)。従属しない節点は自身を重み1で返す。
    pub(crate) fn expand(&self, node: usize) -> Vec<(usize, f64)> {
        if self.is_dependent(node) {
            self.masters(node).to_vec()
        } else {
            vec![(node, 1.0)]
        }
    }

    /// 節点ごとの値`x` (節点あたり`dofs`成分) の、従属する節点の値を主節点から補間する。
    pub(crate) fn fill(&self, dofs: usize, x: &mut [f64]) {
        for node in (0..self.start.len() - 1).filter(|n| self.is_dependent(*n)) {
            for c in 0..dofs {
                x[dofs * node + c] = self
                    .masters(node)
                    .iter()
                    .map(|(m, w)| w * x[dofs * m + c])
                    .sum();
            }
        }
    }
}

/// 露出した面の矩形。`axis`は面の法線の軸、`rect`は面内の2軸 (`face_axes`の順) の範囲である。
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Patch {
    pub(crate) element: usize,
    pub(crate) axis: usize,
    pub(crate) positive: bool,
    pub(crate) rect: [[f64; 2]; 2],
}

/// 面の法線の軸に対する面内の2軸。
pub(crate) fn face_axes(axis: usize) -> [usize; 2] {
    match axis {
        0 => [1, 2],
        1 => [0, 2],
        _ => [0, 1],
    }
}

/// 矩形`a`から矩形`b`を引いた残りを、重ならない矩形の列として`out`へ加える。
fn subtract(a: [[f64; 2]; 2], b: [[f64; 2]; 2], tolerance: f64, out: &mut Vec<[[f64; 2]; 2]>) {
    let overlap = |k: usize| (a[k][0].max(b[k][0]), a[k][1].min(b[k][1]));
    let (u0, u1) = overlap(0);
    let (v0, v1) = overlap(1);
    if u1 - u0 <= tolerance || v1 - v0 <= tolerance {
        out.push(a);
        return;
    }
    // 第1軸の両側の帯と、重なりの範囲の第2軸の両側。
    if u0 - a[0][0] > tolerance {
        out.push([[a[0][0], u0], a[1]]);
    }
    if a[0][1] - u1 > tolerance {
        out.push([[u1, a[0][1]], a[1]]);
    }
    if v0 - a[1][0] > tolerance {
        out.push([[u0, u1], [a[1][0], v0]]);
    }
    if a[1][1] - v1 > tolerance {
        out.push([[u0, u1], [v1, a[1][1]]]);
    }
}

/// 要素の格子。
pub(crate) struct BoxMesh {
    pub(crate) blocks: Vec<Block>,
    pub(crate) positions: Vec<[f64; 3]>,
    /// 要素ごとの8隅の節点の番号。
    pub(crate) elements: Vec<[usize; 8]>,
    pub(crate) constraints: Constraints,
    /// 座標の比較の許容差。単位はmm。
    tolerance: f64,
    /// 空間を一辺`bucket`の立方体に分けた索引。
    bucket: f64,
    index: HashMap<[i64; 3], Vec<usize>>,
}

impl BoxMesh {
    /// 要素の列から格子を作る。`quantum`は節点の座標を同じとみなす間隔、`bucket`は索引の立方体の
    /// 一辺で、要素の面内の一辺程度とする。
    pub(crate) fn new(blocks: Vec<Block>, quantum: f64, bucket: f64) -> Self {
        let key = |p: [f64; 3]| p.map(|v| (v / quantum).round() as i64);
        let mut lookup: HashMap<[i64; 3], usize> = HashMap::new();
        let mut positions = Vec::new();
        let elements: Vec<[usize; 8]> = blocks
            .iter()
            .map(|block| {
                std::array::from_fn(|a| {
                    let point = block.corner(a);
                    *lookup.entry(key(point)).or_insert_with(|| {
                        positions.push(point);
                        positions.len() - 1
                    })
                })
            })
            .collect();
        let mut index: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
        for (e, block) in blocks.iter().enumerate() {
            let low = block.low.map(|v| (v / bucket).floor() as i64);
            let high = block.high.map(|v| (v / bucket).floor() as i64);
            for z in low[2]..=high[2] {
                for y in low[1]..=high[1] {
                    for x in low[0]..=high[0] {
                        index.entry([x, y, z]).or_default().push(e);
                    }
                }
            }
        }
        let mut mesh = Self {
            blocks,
            positions,
            elements,
            constraints: Constraints {
                start: Vec::new(),
                masters: Vec::new(),
            },
            tolerance: quantum,
            bucket,
            index,
        };
        mesh.constraints = mesh.solve_constraints();
        mesh
    }

    /// 点を閉じた範囲に含む要素。
    pub(crate) fn containing(&self, point: [f64; 3], out: &mut Vec<usize>) {
        out.clear();
        let t = self.tolerance;
        let low = point.map(|v| ((v - t) / self.bucket).floor() as i64);
        let high = point.map(|v| ((v + t) / self.bucket).floor() as i64);
        for z in low[2]..=high[2] {
            for y in low[1]..=high[1] {
                for x in low[0]..=high[0] {
                    let Some(list) = self.index.get(&[x, y, z]) else {
                        continue;
                    };
                    for &e in list {
                        let block = &self.blocks[e];
                        let inside = (0..3).all(|axis| {
                            point[axis] >= block.low[axis] - t
                                && point[axis] <= block.high[axis] + t
                        });
                        if inside && !out.contains(&e) {
                            out.push(e);
                        }
                    }
                }
            }
        }
    }

    /// 要素の範囲 (`tolerance`だけ広げる) に重なる要素の候補。
    pub(crate) fn near(&self, low: [f64; 3], high: [f64; 3], out: &mut Vec<usize>) {
        out.clear();
        let t = self.tolerance;
        let low = low.map(|v| ((v - t) / self.bucket).floor() as i64);
        let high = high.map(|v| ((v + t) / self.bucket).floor() as i64);
        for z in low[2]..=high[2] {
            for y in low[1]..=high[1] {
                for x in low[0]..=high[0] {
                    if let Some(list) = self.index.get(&[x, y, z]) {
                        out.extend(list);
                    }
                }
            }
        }
        out.sort_unstable();
        out.dedup();
    }

    /// 点が要素の隅でなければ、その要素の隅の三重線形補間の重み。
    fn interpolation(&self, element: usize, point: [f64; 3]) -> Option<[f64; 8]> {
        let block = &self.blocks[element];
        let t = self.tolerance;
        let on_corner = (0..3).all(|axis| {
            (point[axis] - block.low[axis]).abs() <= t
                || (point[axis] - block.high[axis]).abs() <= t
        });
        if on_corner {
            return None;
        }
        let size = block.size();
        let s: [f64; 3] = std::array::from_fn(|axis| {
            ((point[axis] - block.low[axis]) / size[axis]).clamp(0.0, 1.0)
        });
        Some(std::array::from_fn(|a| {
            (0..3)
                .map(|axis| {
                    if CORNERS[a][axis] == 1 {
                        s[axis]
                    } else {
                        1.0 - s[axis]
                    }
                })
                .product()
        }))
    }

    /// 従属する節点を求め、従属しない節点の線形結合として表す。
    fn solve_constraints(&self) -> Constraints {
        let count = self.positions.len();
        let mut direct: Vec<Option<Vec<(usize, f64)>>> = vec![None; count];
        let mut found = Vec::new();
        for (node, point) in self.positions.iter().enumerate() {
            self.containing(*point, &mut found);
            let host = found
                .iter()
                .filter_map(|&e| self.interpolation(e, *point).map(|w| (e, w)))
                .reduce(|best, next| {
                    if self.blocks[next.0].rank.above(&self.blocks[best.0].rank) {
                        next
                    } else {
                        best
                    }
                });
            if let Some((e, weights)) = host {
                direct[node] = Some(
                    weights
                        .iter()
                        .enumerate()
                        .filter(|(_, w)| **w > 1e-12)
                        .map(|(a, w)| (self.elements[e][a], *w))
                        .collect(),
                );
            }
        }
        loop {
            match resolve(&direct) {
                Ok(constraints) => return constraints,
                Err(node) => direct[node] = None,
            }
        }
    }

    /// 露出した面。
    pub(crate) fn exposed(&self) -> Vec<Patch> {
        let t = self.tolerance;
        let mut patches = Vec::new();
        let mut nearby = Vec::new();
        for (e, block) in self.blocks.iter().enumerate() {
            self.near(block.low, block.high, &mut nearby);
            for axis in 0..3 {
                let [b, c] = face_axes(axis);
                for positive in [false, true] {
                    let plane = if positive {
                        block.high[axis]
                    } else {
                        block.low[axis]
                    };
                    let mut open =
                        vec![[[block.low[b], block.high[b]], [block.low[c], block.high[c]]]];
                    for &other in &nearby {
                        if other == e {
                            continue;
                        }
                        let neighbour = &self.blocks[other];
                        let touching = if positive {
                            (neighbour.low[axis] - plane).abs() <= t
                        } else {
                            (neighbour.high[axis] - plane).abs() <= t
                        };
                        if !touching {
                            continue;
                        }
                        let cover = [
                            [neighbour.low[b], neighbour.high[b]],
                            [neighbour.low[c], neighbour.high[c]],
                        ];
                        let mut next = Vec::with_capacity(open.len());
                        for rect in open {
                            subtract(rect, cover, t, &mut next);
                        }
                        open = next;
                        if open.is_empty() {
                            break;
                        }
                    }
                    patches.extend(open.into_iter().map(|rect| Patch {
                        element: e,
                        axis,
                        positive,
                        rect,
                    }));
                }
            }
        }
        patches
    }

    /// maskの要素の、面を共有して連結する成分ごとの外接boxと要素の数。成分は最初の要素の順に並ぶ。
    pub(crate) fn components(&self, mask: &[bool]) -> Vec<([f64; 3], [f64; 3], usize)> {
        let t = self.tolerance;
        let mut parent: Vec<usize> = (0..self.blocks.len()).collect();
        fn root(parent: &mut [usize], mut node: usize) -> usize {
            while parent[node] != node {
                parent[node] = parent[parent[node]];
                node = parent[node];
            }
            node
        }
        let mut nearby = Vec::new();
        for (e, block) in self.blocks.iter().enumerate() {
            if !mask[e] {
                continue;
            }
            self.near(block.low, block.high, &mut nearby);
            for &other in &nearby {
                if other <= e || !mask[other] {
                    continue;
                }
                let neighbour = &self.blocks[other];
                // 1つの軸で接し、他の2軸で正の幅で重なる。
                let gaps: [f64; 3] = std::array::from_fn(|axis| {
                    block.high[axis].min(neighbour.high[axis])
                        - block.low[axis].max(neighbour.low[axis])
                });
                let touching = gaps.iter().filter(|g| g.abs() <= t).count() == 1
                    && gaps.iter().filter(|g| **g > t).count() == 2;
                if touching {
                    let (a, b) = (root(&mut parent, e), root(&mut parent, other));
                    parent[a.max(b)] = a.min(b);
                }
            }
        }
        let mut slots: HashMap<usize, usize> = HashMap::new();
        let mut boxes: Vec<([f64; 3], [f64; 3], usize)> = Vec::new();
        for (e, block) in self.blocks.iter().enumerate() {
            if !mask[e] {
                continue;
            }
            let r = root(&mut parent, e);
            let next = boxes.len();
            let slot = *slots.entry(r).or_insert(next);
            if slot == next {
                boxes.push(([f64::INFINITY; 3], [f64::NEG_INFINITY; 3], 0));
            }
            let entry = &mut boxes[slot];
            for axis in 0..3 {
                entry.0[axis] = entry.0[axis].min(block.low[axis]);
                entry.1[axis] = entry.1[axis].max(block.high[axis]);
            }
            entry.2 += 1;
        }
        boxes
    }
}

/// 直接の従属`direct`を展開し、従属しない節点の線形結合とする。強連結成分の方程式が特異なら、
/// 従属しない節点に戻す節点を返す。
fn resolve(direct: &[Option<Vec<(usize, f64)>>]) -> Result<Constraints, usize> {
    let count = direct.len();
    let dependent = |n: usize| direct[n].is_some();
    // Tarjanの方法による強連結成分。成分は、従属する先の成分の後に並ぶ。
    let mut order = vec![usize::MAX; count];
    let mut low = vec![0usize; count];
    let mut on_stack = vec![false; count];
    let mut stack: Vec<usize> = Vec::new();
    let mut components: Vec<Vec<usize>> = Vec::new();
    let mut counter = 0;
    for start in (0..count).filter(|n| dependent(*n)) {
        if order[start] != usize::MAX {
            continue;
        }
        // (節点, 次に調べる従属先の位置)
        let mut work: Vec<(usize, usize)> = vec![(start, 0)];
        order[start] = counter;
        low[start] = counter;
        counter += 1;
        stack.push(start);
        on_stack[start] = true;
        while let Some(&mut (node, ref mut next)) = work.last_mut() {
            let edges = direct[node].as_ref().expect("dependent");
            if *next < edges.len() {
                let target = edges[*next].0;
                *next += 1;
                if !dependent(target) {
                    continue;
                }
                if order[target] == usize::MAX {
                    order[target] = counter;
                    low[target] = counter;
                    counter += 1;
                    stack.push(target);
                    on_stack[target] = true;
                    work.push((target, 0));
                } else if on_stack[target] {
                    low[node] = low[node].min(order[target]);
                }
                continue;
            }
            work.pop();
            if let Some(&(parent, _)) = work.last() {
                low[parent] = low[parent].min(low[node]);
            }
            if low[node] == order[node] {
                let mut component = Vec::new();
                while let Some(member) = stack.pop() {
                    on_stack[member] = false;
                    component.push(member);
                    if member == node {
                        break;
                    }
                }
                components.push(component);
            }
        }
    }
    let mut expanded: Vec<Option<Vec<(usize, f64)>>> = vec![None; count];
    let add = |out: &mut Vec<(usize, f64)>, node: usize, weight: f64| match out
        .iter_mut()
        .find(|(m, _)| *m == node)
    {
        Some(entry) => entry.1 += weight,
        None => out.push((node, weight)),
    };
    for component in components {
        let m = component.len();
        let position: HashMap<usize, usize> =
            component.iter().enumerate().map(|(k, n)| (*n, k)).collect();
        // 成分の外の値で表した右辺 (従属しない節点の重み) と、成分の中の係数C_SS。
        let mut rhs: Vec<Vec<(usize, f64)>> = vec![Vec::new(); m];
        let mut inner = vec![0.0; m * m];
        for (k, node) in component.iter().enumerate() {
            for (target, weight) in direct[*node].as_ref().expect("dependent") {
                if let Some(&j) = position.get(target) {
                    inner[k * m + j] += weight;
                } else if let Some(masters) = &expanded[*target] {
                    for (master, w) in masters {
                        add(&mut rhs[k], *master, weight * w);
                    }
                } else {
                    add(&mut rhs[k], *target, *weight);
                }
            }
        }
        // (I - C_SS) x_S = rhsをGauss-Jordan法で解く。
        let mut matrix: Vec<f64> = (0..m * m)
            .map(|i| f64::from(u8::from(i / m == i % m)) - inner[i])
            .collect();
        for column in 0..m {
            let pivot_row = (column..m)
                .max_by(|a, b| {
                    matrix[a * m + column]
                        .abs()
                        .total_cmp(&matrix[b * m + column].abs())
                })
                .expect("rows");
            if matrix[pivot_row * m + column].abs() < 1e-9 {
                return Err(component[column.min(m - 1)]);
            }
            if pivot_row != column {
                for j in 0..m {
                    matrix.swap(column * m + j, pivot_row * m + j);
                }
                rhs.swap(column, pivot_row);
            }
            let pivot = matrix[column * m + column];
            for j in 0..m {
                matrix[column * m + j] /= pivot;
            }
            for entry in rhs[column].iter_mut() {
                entry.1 /= pivot;
            }
            for row in 0..m {
                if row == column {
                    continue;
                }
                let factor = matrix[row * m + column];
                if factor == 0.0 {
                    continue;
                }
                for j in 0..m {
                    matrix[row * m + j] -= factor * matrix[column * m + j];
                }
                let source = rhs[column].clone();
                for (master, w) in source {
                    add(&mut rhs[row], master, -factor * w);
                }
            }
        }
        for (k, node) in component.iter().enumerate() {
            let masters: Vec<(usize, f64)> = std::mem::take(&mut rhs[k])
                .into_iter()
                .filter(|(_, w)| w.abs() > 1e-12)
                .collect();
            expanded[*node] = Some(masters);
        }
    }
    let mut start = Vec::with_capacity(count + 1);
    let mut masters = Vec::new();
    for entry in &expanded {
        start.push(masters.len());
        if let Some(list) = entry {
            masters.extend(list);
        }
    }
    start.push(masters.len());
    Ok(Constraints { start, masters })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube(low: [f64; 3], size: f64) -> Block {
        Block {
            low,
            high: low.map(|v| v + size),
            rank: Rank(0, 0.0, size),
        }
    }

    #[test]
    fn hanging_nodes_interpolate_the_larger_cell() {
        // 一辺2のcellの+x側に一辺1のcellを4つ並べる。大きいcellの面の中心と辺の中点は従属する。
        let mut blocks = vec![cube([0.0; 3], 2.0)];
        for k in 0..4 {
            blocks.push(cube([2.0, (k & 1) as f64, (k >> 1) as f64], 1.0));
        }
        let mesh = BoxMesh::new(blocks, 1e-9, 1.0);
        let node = |p: [f64; 3]| mesh.positions.iter().position(|q| *q == p).unwrap();
        let centre = mesh.constraints.masters(node([2.0, 1.0, 1.0]));
        assert_eq!(centre.len(), 4);
        assert!(centre.iter().all(|(_, w)| (*w - 0.25).abs() < 1e-12));
        assert_eq!(mesh.constraints.masters(node([2.0, 1.0, 0.0])).len(), 2);
        assert!(!mesh.constraints.is_dependent(node([2.0, 0.0, 0.0])));
        assert!(!mesh.constraints.is_dependent(node([3.0, 1.0, 1.0])));
        // 小さいcellどうしが接する面は露出しない。大きいcellの+x面は覆われる。
        let patches = mesh.exposed();
        assert!(
            !patches
                .iter()
                .any(|p| p.element == 0 && p.axis == 0 && p.positive)
        );
        let area: f64 = patches
            .iter()
            .map(|p| (p.rect[0][1] - p.rect[0][0]) * (p.rect[1][1] - p.rect[1][0]))
            .sum();
        // 3×2×2の直方体の表面積。
        assert!((area - 32.0).abs() < 1e-9, "{area}");
    }

    #[test]
    fn mutual_constraints_are_solved_together() {
        // 厚さ1.5の壁 (z 0.5〜2.0、順位が上) が、一辺1のcell (z 0〜1、1〜2、2〜3) の+x側に接する。
        // cellの節点z = 1は壁の面に、壁の隅z = 0.5はcellの面に乗り、互いに従属する。
        let mut blocks: Vec<Block> = (0..3).map(|k| cube([0.0, 0.0, k as f64], 1.0)).collect();
        blocks.push(Block {
            low: [1.0, 0.0, 0.5],
            high: [2.0, 1.0, 2.0],
            rank: Rank(1, 1.5, 1.0),
        });
        let mesh = BoxMesh::new(blocks, 1e-9, 1.0);
        let node = |p: [f64; 3]| mesh.positions.iter().position(|q| *q == p).unwrap();
        // 線形の場u = zは、従属を解いた後も各節点で再現される。
        let mut u: Vec<f64> = mesh.positions.iter().map(|p| p[2]).collect();
        let original = u.clone();
        mesh.constraints.fill(1, &mut u);
        for (a, b) in u.iter().zip(&original) {
            assert!((a - b).abs() < 1e-12, "{a} {b}");
        }
        let lower = node([1.0, 0.0, 0.5]);
        let middle = node([1.0, 0.0, 1.0]);
        assert!(mesh.constraints.is_dependent(lower) && mesh.constraints.is_dependent(middle));
        // 主節点はいずれも従属しない。
        for n in [lower, middle] {
            assert!(
                mesh.constraints
                    .masters(n)
                    .iter()
                    .all(|(m, _)| !mesh.constraints.is_dependent(*m))
            );
        }
    }

    #[test]
    fn components_join_blocks_sharing_faces() {
        let blocks = vec![
            cube([0.0; 3], 1.0),
            cube([1.0, 0.0, 0.0], 1.0),
            cube([3.0, 0.0, 0.0], 1.0),
        ];
        let mesh = BoxMesh::new(blocks, 1e-9, 1.0);
        let parts = mesh.components(&[true, true, true]);
        assert_eq!(parts.len(), 2);
        assert_eq!(parts[0], ([0.0; 3], [2.0, 1.0, 1.0], 2));
    }
}
