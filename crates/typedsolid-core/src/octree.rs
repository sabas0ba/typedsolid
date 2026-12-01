//! 解析の格子を局所的に細かくする八分木と四分木。
//!
//! 格子は大きさの異なる立方体のcellからなる。cellの位置は、最も細かいcellの一辺を単位とする
//! 整数の格子座標で表す。cellの一辺は2の冪で、最小の隅はその一辺の倍数に揃う。基準の格子の
//! cellを必要な段まで分割し、隣り合う (面、辺、頂点を共有する) cellの一辺の比を2以下に
//! 揃える (2:1 balance)。
//!
//! 壁の要素の面内の格子には、1つの軸を分割しない四分木を使う。その軸の格子座標は常に0とする。

use std::collections::{HashMap, HashSet};

/// 8節点六面体要素の節点の、要素内の位置 (0か1)。
pub(crate) const CORNERS: [[usize; 3]; 8] = [
    [0, 0, 0],
    [1, 0, 0],
    [1, 1, 0],
    [0, 1, 0],
    [0, 0, 1],
    [1, 0, 1],
    [1, 1, 1],
    [0, 1, 1],
];

/// cellの最小の隅の格子座標と一辺。
pub(crate) type Cell = ([i64; 3], i64);

/// 基準の格子のcellを分割した木。分割しない基準のcellは`leaves`に持たず、`split`に無いことで表す。
pub(crate) struct Tree {
    /// 基準のcellの一辺。
    pub(crate) base: i64,
    /// 基準の格子の各軸のcell数。
    pub(crate) size: [usize; 3],
    /// 分割しない軸。四分木ではSome。
    flat: Option<usize>,
    /// 分割した基準のcellの番号 (各軸の位置)。
    split: HashSet<[i64; 3]>,
    /// 分割で生じた葉。最小の隅から一辺。
    leaves: HashMap<[i64; 3], i64>,
}

impl Tree {
    /// 基準のcellを、`depth`が返す段まで分割する八分木。葉の数が`limit`を超えれば、その時点の数を
    /// 返す。
    pub(crate) fn new(
        size: [usize; 3],
        base: i64,
        depth: impl Fn(&Cell) -> u32,
        limit: usize,
    ) -> Result<Self, usize> {
        Self::build(size, base, None, depth, limit)
    }

    /// 軸`flat`を分割しない四分木。`size[flat]`は1とする。
    pub(crate) fn planar(
        size: [usize; 3],
        base: i64,
        flat: usize,
        depth: impl Fn(&Cell) -> u32,
        limit: usize,
    ) -> Result<Self, usize> {
        Self::build(size, base, Some(flat), depth, limit)
    }

    fn build(
        size: [usize; 3],
        base: i64,
        flat: Option<usize>,
        depth: impl Fn(&Cell) -> u32,
        limit: usize,
    ) -> Result<Self, usize> {
        let mut tree = Self {
            base,
            size,
            flat,
            split: HashSet::new(),
            leaves: HashMap::new(),
        };
        let mut stack = Vec::new();
        for z in 0..size[2] as i64 {
            for y in 0..size[1] as i64 {
                for x in 0..size[0] as i64 {
                    let mut at = [x * base, y * base, z * base];
                    if let Some(axis) = flat {
                        at[axis] = 0;
                    }
                    let cell = (at, base);
                    if depth(&cell) == 0 {
                        continue;
                    }
                    tree.split.insert([x, y, z]);
                    stack.push((cell, 0u32));
                    while let Some((cell, level)) = stack.pop() {
                        if level < depth(&cell) && cell.1 > 1 {
                            stack.extend(tree.children(&cell).map(|child| (child, level + 1)));
                        } else if level > 0 {
                            tree.leaves.insert(cell.0, cell.1);
                        }
                    }
                    if tree.count() > limit {
                        return Err(tree.count());
                    }
                }
            }
        }
        tree.balance(limit)?;
        Ok(tree)
    }

    /// cellの子。四分木では分割しない軸の位置を保つ。
    fn children(&self, cell: &Cell) -> impl Iterator<Item = Cell> + use<> {
        let half = cell.1 / 2;
        let (at, flat) = (cell.0, self.flat);
        (0..8usize)
            .filter(move |k| flat.is_none_or(|axis| (k >> axis) & 1 == 0))
            .map(move |k| {
                (
                    std::array::from_fn(|axis| at[axis] + ((k >> axis) & 1) as i64 * half),
                    half,
                )
            })
    }

    /// 葉の数。
    pub(crate) fn count(&self) -> usize {
        self.size.iter().product::<usize>() - self.split.len() + self.leaves.len()
    }

    /// 格子座標を`scale`倍した座標の点を半開区間で含む葉。四分木では分割しない軸の座標を問わない。
    pub(crate) fn leaf(&self, mut point: [i64; 3], scale: i64) -> Option<Cell> {
        if let Some(axis) = self.flat {
            point[axis] = 0;
        }
        let index = point.map(|v| v.div_euclid(scale * self.base));
        if (0..3).any(|axis| index[axis] < 0 || index[axis] >= self.size[axis] as i64) {
            return None;
        }
        if !self.split.contains(&index) {
            let mut at = index.map(|v| v * self.base);
            if let Some(axis) = self.flat {
                at[axis] = 0;
            }
            return Some((at, self.base));
        }
        let mut size = self.base / 2;
        while size >= 1 {
            let mut at = point.map(|v| v.div_euclid(scale * size) * size);
            if let Some(axis) = self.flat {
                at[axis] = 0;
            }
            if self.leaves.get(&at) == Some(&size) {
                return Some((at, size));
            }
            size /= 2;
        }
        None
    }

    /// 隣り合う葉の一辺の比を2以下にする。
    fn balance(&mut self, limit: usize) -> Result<(), usize> {
        loop {
            let mut coarse: HashSet<Cell> = HashSet::new();
            for (&at, &size) in &self.leaves {
                if 4 * size > self.base {
                    continue;
                }
                for k in 0..27 {
                    let offset = [k % 3, (k / 3) % 3, k / 9];
                    if offset == [1, 1, 1] || self.flat.is_some_and(|axis| offset[axis] != 1) {
                        continue;
                    }
                    // 2倍の座標で、隣のcellの内側の点。
                    let probe: [i64; 3] = std::array::from_fn(|axis| match offset[axis] {
                        0 => 2 * at[axis] - 1,
                        1 => 2 * at[axis] + size,
                        _ => 2 * (at[axis] + size) + 1,
                    });
                    if let Some(neighbour) = self.leaf(probe, 2)
                        && neighbour.1 > 2 * size
                    {
                        coarse.insert(neighbour);
                    }
                }
            }
            if coarse.is_empty() {
                return Ok(());
            }
            for cell in coarse {
                if cell.1 == self.base {
                    let mut index = cell.0.map(|v| v / self.base);
                    if let Some(axis) = self.flat {
                        index[axis] = 0;
                    }
                    self.split.insert(index);
                } else {
                    self.leaves.remove(&cell.0);
                }
                let children: Vec<Cell> = self.children(&cell).collect();
                for child in children {
                    self.leaves.insert(child.0, child.1);
                }
            }
            if self.count() > limit {
                return Err(self.count());
            }
        }
    }

    /// すべての葉。
    pub(crate) fn all_leaves(&self) -> Vec<Cell> {
        let mut cells: Vec<Cell> = self.leaves.iter().map(|(at, size)| (*at, *size)).collect();
        for z in 0..self.size[2] as i64 {
            for y in 0..self.size[1] as i64 {
                for x in 0..self.size[0] as i64 {
                    let index = [x, y, z];
                    if self.split.contains(&index) {
                        continue;
                    }
                    let mut at = index.map(|v| v * self.base);
                    if let Some(axis) = self.flat {
                        at[axis] = 0;
                    }
                    cells.push((at, self.base));
                }
            }
        }
        cells
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 隣り合う葉の一辺の比が2以下であることを確かめる。`axes`は隣を調べる軸。
    fn assert_balanced(tree: &Tree, axes: &[usize]) {
        for cell in tree.all_leaves() {
            for &axis in axes {
                for positive in [false, true] {
                    let mut probe: [i64; 3] = std::array::from_fn(|k| 2 * cell.0[k] + cell.1);
                    probe[axis] = if positive {
                        2 * (cell.0[axis] + cell.1) + 1
                    } else {
                        2 * cell.0[axis] - 1
                    };
                    if let Some(next) = tree.leaf(probe, 2) {
                        assert!(
                            next.1 <= 2 * cell.1 && cell.1 <= 2 * next.1,
                            "{cell:?} {next:?}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn balance_limits_neighbour_ratio_to_two() {
        // 4×1×1の基準の格子 (一辺8) の端の1 cellだけを3段分割すると、隣の基準のcellも分割される。
        let tree = Tree::new([4, 1, 1], 8, |cell| if cell.0[0] < 8 { 3 } else { 0 }, 1000).unwrap();
        assert_balanced(&tree, &[0, 1, 2]);
        let cells = tree.all_leaves();
        // 細かい葉 (一辺1) は端の基準のcellの中だけにある。
        assert!(cells.iter().filter(|c| c.1 == 1).all(|c| c.0[0] < 8));
        assert!(cells.iter().any(|c| c.0[0] >= 8 && c.0[0] < 16 && c.1 < 8));
        assert!(cells.contains(&([24, 0, 0], 8)));
    }

    #[test]
    fn planar_tree_splits_only_in_plane() {
        // z軸を分割しない四分木。葉はzの位置0で、面内に4分割される。
        let tree = Tree::planar(
            [4, 4, 1],
            8,
            2,
            |cell| u32::from(cell.0[0] < 8 && cell.0[1] < 8) * 2,
            1000,
        )
        .unwrap();
        let cells = tree.all_leaves();
        assert!(cells.iter().all(|c| c.0[2] == 0));
        assert_eq!(cells.iter().filter(|c| c.1 == 2).count(), 16);
        let area: i64 = cells.iter().map(|c| c.1 * c.1).sum();
        assert_eq!(area, 32 * 32);
        assert_balanced(&tree, &[0, 1]);
        assert_eq!(tree.leaf([3, 3, 99], 1), Some(([2, 2, 0], 2)));
    }
}
