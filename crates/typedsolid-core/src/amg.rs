//! 対称正定値の疎行列の連立方程式を、smoothed aggregationによる代数的マルチグリッドを前処理と
//! する共役勾配法で解く。
//!
//! 粗い空間は行列の成分だけから作る。要素の配置 (八分木、壁の要素、拘束でつないだ境目) に
//! 依らない。手順はVaněk、Mandel、Brezinaによるsmoothed aggregationである。
//!
//! - 自由度を節点ごとの組にまとめ、組の間の結合の強さを行列の小行列のFrobeniusノルムで測る。
//!   ‖A_ij‖ ≥ θ·√(‖A_ii‖‖A_jj‖)の結合を強いとする。θは最も細かい格子で0.08とし、段ごとに半分にする。
//! - 強い結合で隣り合う組を集約 (aggregate) にまとめる。各集約の自由度で零空間の基底 (熱伝導では
//!   定数、弾性では剛体の並進と回転) を直交化し、仮の補間 (tentative prolongator) とする。
//!   直交化で残った係数が粗い格子の零空間の基底となる。
//! - 仮の補間を減衰Jacobi法で1回平滑化する。P = (I − ω D⁻¹A) P₀、ω = 4/(3ρ(D⁻¹A))。
//! - 粗い格子の行列はGalerkin近似P^T A Pである。
//!
//! 平滑化はD⁻¹AのChebyshev多項式で、前後に同じ次数で行い、V-cycleを対称にする。最も粗い格子は
//! 密行列のCholesky分解で解く。行列とベクトルの積、行列どうしの積は行の区間に分けて並列に計算する。

use std::ops::Range;

/// 解の相対残差の目標。
const TOLERANCE: f64 = 1e-8;
/// 共役勾配法の反復の上限。
const MAX_ITERATIONS: usize = 2_000;
/// 平滑化のChebyshev多項式の次数。前後それぞれ。
const SMOOTHING: usize = 3;
/// 平滑化で減衰させる固有値の区間の下端。最大固有値に対する比。
const SMOOTHING_RANGE: f64 = 1.0 / 30.0;
/// 冪乗法の見積もりに掛ける余裕。冪乗法は最大固有値を下から近似する。
const EIGENVALUE_MARGIN: f64 = 1.1;
/// 最大固有値を見積もる冪乗法の反復回数。
const POWER_ITERATIONS: usize = 15;
/// 最も粗い格子を密行列で解く自由度の上限。
const DENSE_LIMIT: usize = 1_500;
/// 密行列で解けない最も粗い格子で、代わりに行う平滑化の次数。
const COARSEST_SMOOTHING: usize = 30;
/// 最も細かい格子での強い結合の閾値。
const STRENGTH: f64 = 0.08;
/// 粗くしても自由度がこの比より減らなければ、粗くするのをやめる。
const MIN_REDUCTION: f64 = 0.8;
/// 格子の段の上限。
const MAX_LEVELS: usize = 20;
/// 並列に処理する区間の数の上限。
const MAX_THREADS: usize = 8;
/// 並列に処理する区間あたりの非零成分の数の下限。少なければ並列化の費用が上回る。
const MIN_ENTRIES_PER_THREAD: usize = 100_000;

/// 行圧縮形式 (CSR) の疎行列。各行の列番号は昇順に並ぶ。
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Csr {
    pub(crate) rows: usize,
    pub(crate) cols: usize,
    /// 行ごとの`index`と`value`の範囲の始まり。行の数より1多い。
    pub(crate) start: Vec<usize>,
    pub(crate) index: Vec<u32>,
    pub(crate) value: Vec<f64>,
}

/// 区間ごとに並列に処理する行の範囲。非零成分の数がおよそ等しくなるように分ける。
fn row_chunks(start: &[usize]) -> Vec<Range<usize>> {
    let rows = start.len() - 1;
    let entries = start[rows];
    let threads = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1)
        .min(MAX_THREADS)
        .min(entries / MIN_ENTRIES_PER_THREAD)
        .max(1);
    if threads == 1 {
        return std::iter::once(0..rows).collect();
    }
    let mut chunks = Vec::with_capacity(threads);
    let mut first = 0;
    for k in 1..=threads {
        let target = entries * k / threads;
        let last = if k == threads {
            rows
        } else {
            start.partition_point(|s| *s < target).clamp(first, rows)
        };
        if last > first {
            chunks.push(first..last);
            first = last;
        }
    }
    chunks
}

impl Csr {
    /// 行ごとの (列, 値) から作る。各行の列は昇順で重複しない。
    pub(crate) fn from_rows(cols: usize, rows: Vec<Vec<(u32, f64)>>) -> Self {
        let mut start = Vec::with_capacity(rows.len() + 1);
        let mut index = Vec::new();
        let mut value = Vec::new();
        start.push(0);
        for row in &rows {
            for (c, v) in row {
                index.push(*c);
                value.push(*v);
            }
            start.push(index.len());
        }
        Self {
            rows: rows.len(),
            cols,
            start,
            index,
            value,
        }
    }

    fn row(&self, i: usize) -> (&[u32], &[f64]) {
        let range = self.start[i]..self.start[i + 1];
        (&self.index[range.clone()], &self.value[range])
    }

    /// `y = A x`。
    pub(crate) fn apply(&self, x: &[f64], y: &mut [f64]) {
        let chunks = row_chunks(&self.start);
        let product = |rows: Range<usize>, out: &mut [f64]| {
            for (slot, i) in out.iter_mut().zip(rows) {
                let (index, value) = self.row(i);
                *slot = index
                    .iter()
                    .zip(value)
                    .map(|(c, v)| v * x[*c as usize])
                    .sum();
            }
        };
        if chunks.len() == 1 {
            product(0..self.rows, y);
            return;
        }
        std::thread::scope(|scope| {
            let mut rest: &mut [f64] = y;
            for rows in chunks {
                let (chunk, tail) = std::mem::take(&mut rest).split_at_mut(rows.len());
                rest = tail;
                scope.spawn(move || product(rows, chunk));
            }
        });
    }

    pub(crate) fn diagonal(&self) -> Vec<f64> {
        (0..self.rows)
            .map(|i| {
                let (index, value) = self.row(i);
                index.binary_search(&(i as u32)).map_or(0.0, |k| value[k])
            })
            .collect()
    }

    pub(crate) fn transpose(&self) -> Csr {
        let mut count = vec![0usize; self.cols + 1];
        for c in &self.index {
            count[*c as usize + 1] += 1;
        }
        for k in 0..self.cols {
            count[k + 1] += count[k];
        }
        let start = count.clone();
        let mut next = count;
        let mut index = vec![0u32; self.index.len()];
        let mut value = vec![0.0; self.value.len()];
        for i in 0..self.rows {
            let (row_index, row_value) = self.row(i);
            for (c, v) in row_index.iter().zip(row_value) {
                let slot = &mut next[*c as usize];
                index[*slot] = i as u32;
                value[*slot] = *v;
                *slot += 1;
            }
        }
        Csr {
            rows: self.cols,
            cols: self.rows,
            start,
            index,
            value,
        }
    }

    /// 行列の積`A B`。行ごとに密な作業配列で積を集める (Gustavsonの方法)。
    pub(crate) fn multiply(&self, other: &Csr) -> Csr {
        assert_eq!(self.cols, other.rows);
        let chunks = row_chunks(&self.start);
        let rows_of = |rows: Range<usize>| -> (Vec<usize>, Vec<u32>, Vec<f64>) {
            let mut accumulator = vec![0.0; other.cols];
            let mut seen = vec![usize::MAX; other.cols];
            let mut touched: Vec<u32> = Vec::new();
            let mut lengths = Vec::with_capacity(rows.len());
            let mut index = Vec::new();
            let mut value = Vec::new();
            for i in rows {
                touched.clear();
                let (row_index, row_value) = self.row(i);
                for (k, a) in row_index.iter().zip(row_value) {
                    let (other_index, other_value) = other.row(*k as usize);
                    for (c, b) in other_index.iter().zip(other_value) {
                        let c = *c as usize;
                        if seen[c] != i {
                            seen[c] = i;
                            accumulator[c] = 0.0;
                            touched.push(c as u32);
                        }
                        accumulator[c] += a * b;
                    }
                }
                touched.sort_unstable();
                for c in &touched {
                    index.push(*c);
                    value.push(accumulator[*c as usize]);
                }
                lengths.push(touched.len());
            }
            (lengths, index, value)
        };
        let parts: Vec<(Vec<usize>, Vec<u32>, Vec<f64>)> = if chunks.len() == 1 {
            vec![rows_of(0..self.rows)]
        } else {
            std::thread::scope(|scope| {
                let handles: Vec<_> = chunks
                    .into_iter()
                    .map(|rows| scope.spawn(move || rows_of(rows)))
                    .collect();
                handles
                    .into_iter()
                    .map(|h| h.join().expect("row products"))
                    .collect()
            })
        };
        let mut start = Vec::with_capacity(self.rows + 1);
        start.push(0);
        let mut index = Vec::new();
        let mut value = Vec::new();
        for (lengths, part_index, part_value) in parts {
            for length in lengths {
                start.push(start.last().expect("non-empty") + length);
            }
            index.extend(part_index);
            value.extend(part_value);
        }
        Csr {
            rows: self.rows,
            cols: other.cols,
            start,
            index,
            value,
        }
    }

    /// `A − factor·diag(scale)·B`。行の数と列の数は等しい。
    fn subtract_scaled(&self, other: &Csr, scale: &[f64], factor: f64) -> Csr {
        let mut start = Vec::with_capacity(self.rows + 1);
        start.push(0);
        let mut index = Vec::with_capacity(self.index.len() + other.index.len());
        let mut value = Vec::with_capacity(self.index.len() + other.index.len());
        for (i, row_scale) in scale.iter().enumerate().take(self.rows) {
            let (ai, av) = self.row(i);
            let (bi, bv) = other.row(i);
            let s = factor * row_scale;
            let (mut p, mut q) = (0, 0);
            while p < ai.len() || q < bi.len() {
                let take_a = q >= bi.len() || (p < ai.len() && ai[p] < bi[q]);
                let take_b = p >= ai.len() || (q < bi.len() && bi[q] < ai[p]);
                if take_a {
                    index.push(ai[p]);
                    value.push(av[p]);
                    p += 1;
                } else if take_b {
                    index.push(bi[q]);
                    value.push(-s * bv[q]);
                    q += 1;
                } else {
                    index.push(ai[p]);
                    value.push(av[p] - s * bv[q]);
                    p += 1;
                    q += 1;
                }
            }
            start.push(index.len());
        }
        Csr {
            rows: self.rows,
            cols: self.cols,
            start,
            index,
            value,
        }
    }
}

/// 1つの格子の行列と平滑化の量。
struct Level {
    matrix: Csr,
    diagonal: Vec<f64>,
    /// D⁻¹Aの最大固有値の見積もり。
    largest: f64,
    /// 1つ粗い格子からの補間Pと、その転置。
    prolongation: Option<(Csr, Csr)>,
}

/// D⁻¹Aの最大固有値を冪乗法で見積もる。初期ベクトルは決定的に作る。
fn largest_eigenvalue(matrix: &Csr, diagonal: &[f64]) -> f64 {
    let n = matrix.rows;
    let mut v: Vec<f64> = (0..n)
        .map(|i| 1.0 + ((i * 7919) % 1009) as f64 / 1009.0)
        .collect();
    let mut w = vec![0.0; n];
    let mut largest = 0.0;
    for _ in 0..POWER_ITERATIONS {
        let norm = v.iter().map(|x| x * x).sum::<f64>().sqrt();
        if norm == 0.0 {
            break;
        }
        for value in v.iter_mut() {
            *value /= norm;
        }
        matrix.apply(&v, &mut w);
        for (value, d) in w.iter_mut().zip(diagonal) {
            *value = if *d > 0.0 { *value / d } else { 0.0 };
        }
        largest = w.iter().map(|x| x * x).sum::<f64>().sqrt();
        std::mem::swap(&mut v, &mut w);
    }
    largest
}

impl Level {
    fn new(matrix: Csr) -> Self {
        let diagonal = matrix.diagonal();
        let largest = EIGENVALUE_MARGIN * largest_eigenvalue(&matrix, &diagonal);
        Self {
            matrix,
            diagonal,
            largest,
            prolongation: None,
        }
    }

    /// `D⁻¹ (rhs - A x)`を`out`へ書く。
    fn scaled_residual(&self, rhs: &[f64], x: &[f64], scratch: &mut [f64], out: &mut [f64]) {
        self.matrix.apply(x, scratch);
        for i in 0..x.len() {
            out[i] = if self.diagonal[i] > 0.0 {
                (rhs[i] - scratch[i]) / self.diagonal[i]
            } else {
                0.0
            };
        }
    }

    /// D⁻¹AのChebyshev多項式による平滑化。区間[λ/30, λ]の固有値の誤差を減衰させる。
    fn smooth(&self, rhs: &[f64], x: &mut [f64], scratch: &mut [f64], degree: usize) {
        if self.largest <= 0.0 {
            return;
        }
        let n = x.len();
        let upper = self.largest;
        let lower = upper * SMOOTHING_RANGE;
        let theta = (upper + lower) / 2.0;
        let delta = (upper - lower) / 2.0;
        let sigma = theta / delta;
        let mut rho = 1.0 / sigma;
        let mut residual = vec![0.0; n];
        self.scaled_residual(rhs, x, scratch, &mut residual);
        let mut step: Vec<f64> = residual.iter().map(|r| r / theta).collect();
        for _ in 1..degree {
            for i in 0..n {
                x[i] += step[i];
            }
            self.scaled_residual(rhs, x, scratch, &mut residual);
            let next = 1.0 / (2.0 * sigma - rho);
            for i in 0..n {
                step[i] = next * rho * step[i] + 2.0 * next / delta * residual[i];
            }
            rho = next;
        }
        for i in 0..n {
            x[i] += step[i];
        }
    }
}

/// 自由度の組 (節点) の間の強い結合。組ごとに、強く結合する組と結合の強さ。
fn strength(matrix: &Csr, groups: &[usize], theta: f64) -> Vec<Vec<(usize, f64)>> {
    let count = groups.len() - 1;
    let mut group_of = vec![0usize; matrix.rows];
    for g in 0..count {
        for slot in &mut group_of[groups[g]..groups[g + 1]] {
            *slot = g;
        }
    }
    // 組ごとの、他の組との小行列のFrobeniusノルムの2乗。
    let mut blocks: Vec<Vec<(usize, f64)>> = Vec::with_capacity(count);
    let mut own = vec![0.0; count];
    let mut accumulator: Vec<f64> = vec![0.0; count];
    let mut touched: Vec<usize> = Vec::new();
    for g in 0..count {
        touched.clear();
        for i in groups[g]..groups[g + 1] {
            let (index, value) = matrix.row(i);
            for (c, v) in index.iter().zip(value) {
                let h = group_of[*c as usize];
                if accumulator[h] == 0.0 {
                    touched.push(h);
                }
                accumulator[h] += v * v;
            }
        }
        let mut row = Vec::with_capacity(touched.len());
        for h in &touched {
            if *h == g {
                own[g] = accumulator[*h];
            } else if accumulator[*h] > 0.0 {
                row.push((*h, accumulator[*h]));
            }
            accumulator[*h] = 0.0;
        }
        blocks.push(row);
    }
    blocks
        .into_iter()
        .enumerate()
        .map(|(g, row)| {
            row.into_iter()
                .filter(|(h, squared)| *squared >= theta * theta * (own[g] * own[*h]).sqrt())
                .map(|(h, squared)| (h, squared.sqrt()))
                .collect()
        })
        .collect()
}

/// 強い結合による集約。組ごとの集約の番号と、集約の数。
fn aggregate(graph: &[Vec<(usize, f64)>]) -> (Vec<usize>, usize) {
    let count = graph.len();
    let mut owner = vec![usize::MAX; count];
    let mut aggregates = 0;
    // 1: 強く結合する組がすべて未集約なら、その組と隣をまとめる。
    for g in 0..count {
        if owner[g] != usize::MAX || graph[g].iter().any(|(h, _)| owner[*h] != usize::MAX) {
            continue;
        }
        owner[g] = aggregates;
        for (h, _) in &graph[g] {
            owner[*h] = aggregates;
        }
        aggregates += 1;
    }
    // 2: 残った組を、最も強く結合する1の集約へ加える。
    let first = owner.clone();
    for g in 0..count {
        if owner[g] != usize::MAX {
            continue;
        }
        let best = graph[g]
            .iter()
            .filter(|(h, _)| first[*h] != usize::MAX)
            .max_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((h, _)) = best {
            owner[g] = first[*h];
        }
    }
    // 3: なお残った組は、未集約の隣とまとめる。
    for g in 0..count {
        if owner[g] != usize::MAX {
            continue;
        }
        owner[g] = aggregates;
        for (h, _) in &graph[g] {
            if owner[*h] == usize::MAX {
                owner[*h] = aggregates;
            }
        }
        aggregates += 1;
    }
    (owner, aggregates)
}

/// 集約ごとに零空間の基底を直交化した仮の補間。粗い格子の自由度の組 (集約ごとの範囲) と、
/// 粗い格子の零空間の基底も返す。
fn tentative(
    groups: &[usize],
    owner: &[usize],
    aggregates: usize,
    nullspace: &[Vec<f64>],
) -> (Csr, Vec<usize>, Vec<Vec<f64>>) {
    let rows = *groups.last().expect("groups");
    let k = nullspace.len();
    let mut members: Vec<Vec<usize>> = vec![Vec::new(); aggregates];
    for (g, a) in owner.iter().enumerate() {
        members[*a].extend(groups[g]..groups[g + 1]);
    }
    let mut entries: Vec<Vec<(u32, f64)>> = vec![Vec::new(); rows];
    let mut coarse_groups = vec![0usize];
    let mut coarse_nullspace: Vec<Vec<f64>> = vec![Vec::new(); k];
    for dofs in &members {
        let first = *coarse_groups.last().expect("non-empty");
        // 修正Gram-Schmidt法。他の基底に従属する列は除く。
        let mut basis: Vec<Vec<f64>> = Vec::with_capacity(k);
        for column in nullspace {
            let original: Vec<f64> = dofs.iter().map(|d| column[*d]).collect();
            let scale = original.iter().map(|v| v * v).sum::<f64>().sqrt();
            let mut v = original;
            for q in &basis {
                let dot: f64 = q.iter().zip(&v).map(|(a, b)| a * b).sum();
                for (x, y) in v.iter_mut().zip(q) {
                    *x -= dot * y;
                }
            }
            let norm = v.iter().map(|x| x * x).sum::<f64>().sqrt();
            if scale > 0.0 && norm > 1e-10 * scale {
                for x in v.iter_mut() {
                    *x /= norm;
                }
                basis.push(v);
            }
        }
        for (r, dof) in dofs.iter().enumerate() {
            for (c, q) in basis.iter().enumerate() {
                if q[r] != 0.0 {
                    entries[*dof].push(((first + c) as u32, q[r]));
                }
            }
        }
        // 粗い格子の零空間の基底は、各列を直交化した基底で表した係数R = Q^T B。
        for (j, column) in nullspace.iter().enumerate() {
            for q in &basis {
                let r: f64 = dofs.iter().zip(q).map(|(d, x)| column[*d] * x).sum();
                coarse_nullspace[j].push(r);
            }
        }
        coarse_groups.push(first + basis.len());
    }
    let cols = *coarse_groups.last().expect("non-empty");
    for row in &mut entries {
        row.sort_unstable_by_key(|(c, _)| *c);
    }
    (
        Csr::from_rows(cols, entries),
        coarse_groups,
        coarse_nullspace,
    )
}

/// 最も粗い格子の密行列のCholesky分解。
struct Dense {
    size: usize,
    /// 下三角の分解L (行優先)。
    factor: Vec<f64>,
    /// 分解で消えた (ピボットが正でない) 自由度。前処理では0とする。
    dropped: Vec<bool>,
}

impl Dense {
    fn new(matrix: &Csr) -> Self {
        let m = matrix.rows;
        let mut a = vec![0.0; m * m];
        for i in 0..m {
            let (index, value) = matrix.row(i);
            for (c, v) in index.iter().zip(value) {
                a[i * m + *c as usize] += v;
            }
        }
        let original: Vec<f64> = (0..m).map(|k| a[k * m + k]).collect();
        let mut dropped = vec![false; m];
        for j in 0..m {
            let mut pivot = a[j * m + j];
            for k in 0..j {
                pivot -= a[j * m + k] * a[j * m + k];
            }
            if pivot <= 1e-12 * original[j] || pivot <= 0.0 {
                dropped[j] = true;
                for k in 0..j {
                    a[j * m + k] = 0.0;
                }
                a[j * m + j] = 1.0;
                for i in j + 1..m {
                    a[i * m + j] = 0.0;
                }
                continue;
            }
            let pivot = pivot.sqrt();
            a[j * m + j] = pivot;
            for i in j + 1..m {
                let mut value = a[i * m + j];
                for k in 0..j {
                    value -= a[i * m + k] * a[j * m + k];
                }
                a[i * m + j] = value / pivot;
            }
        }
        Self {
            size: m,
            factor: a,
            dropped,
        }
    }

    fn solve(&self, rhs: &[f64], x: &mut [f64]) {
        let m = self.size;
        let mut y: Vec<f64> = rhs
            .iter()
            .zip(&self.dropped)
            .map(|(r, d)| if *d { 0.0 } else { *r })
            .collect();
        // L z = y、L^T x = zの順に解く。
        for i in 0..m {
            let row = &self.factor[i * m..i * m + i];
            let value = y[i] - row.iter().zip(&y[..i]).map(|(l, z)| l * z).sum::<f64>();
            y[i] = value / self.factor[i * m + i];
        }
        for i in (0..m).rev() {
            let value = y[i]
                - (i + 1..m)
                    .map(|k| self.factor[k * m + i] * y[k])
                    .sum::<f64>();
            y[i] = value / self.factor[i * m + i];
        }
        for (k, slot) in x.iter_mut().enumerate() {
            *slot = if self.dropped[k] { 0.0 } else { y[k] };
        }
    }
}

/// 格子の階層と、最も粗い格子の解法。
pub(crate) struct Hierarchy {
    levels: Vec<Level>,
    dense: Option<Dense>,
}

impl Hierarchy {
    /// `matrix`の自由度は`groups`の範囲ごとに節点へまとまる。`nullspace`は零空間の基底 (剛体変位
    /// など) で、各ベクトルの長さは自由度の数である。
    pub(crate) fn new(matrix: Csr, groups: Vec<usize>, nullspace: Vec<Vec<f64>>) -> Self {
        Self::with_dense_limit(matrix, groups, nullspace, DENSE_LIMIT)
    }

    fn with_dense_limit(
        matrix: Csr,
        mut groups: Vec<usize>,
        mut nullspace: Vec<Vec<f64>>,
        limit: usize,
    ) -> Self {
        let mut levels = vec![Level::new(matrix)];
        let mut theta = STRENGTH;
        while levels.len() < MAX_LEVELS {
            let level = levels.last_mut().expect("non-empty");
            let n = level.matrix.rows;
            if n <= limit {
                break;
            }
            let graph = strength(&level.matrix, &groups, theta);
            let (owner, aggregates) = aggregate(&graph);
            let (rough, coarse_groups, coarse_nullspace) =
                tentative(&groups, &owner, aggregates, &nullspace);
            if rough.cols as f64 > MIN_REDUCTION * n as f64 {
                break;
            }
            // 減衰Jacobi法で補間を平滑化する。ρ(D⁻¹A)は見積もりの余裕を除いた値を使う。
            let rho = level.largest / EIGENVALUE_MARGIN;
            let omega = if rho > 0.0 { 4.0 / (3.0 * rho) } else { 0.0 };
            let inverse: Vec<f64> = level
                .diagonal
                .iter()
                .map(|d| if *d > 0.0 { 1.0 / d } else { 0.0 })
                .collect();
            let product = level.matrix.multiply(&rough);
            let prolongation = rough.subtract_scaled(&product, &inverse, omega);
            let restriction = prolongation.transpose();
            let coarse = restriction.multiply(&level.matrix.multiply(&prolongation));
            level.prolongation = Some((prolongation, restriction));
            levels.push(Level::new(coarse));
            groups = coarse_groups;
            nullspace = coarse_nullspace;
            theta /= 2.0;
        }
        let last = levels.last().expect("non-empty");
        let dense = (last.matrix.rows <= limit).then(|| Dense::new(&last.matrix));
        Self { levels, dense }
    }

    /// 格子の段の数。
    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) fn depth(&self) -> usize {
        self.levels.len()
    }

    /// V-cycleを1回行い、`rhs`に対する近似解を`x`へ書く。
    fn cycle(&self, depth: usize, rhs: &[f64], x: &mut [f64]) {
        let level = &self.levels[depth];
        x.fill(0.0);
        let Some((prolongation, restriction)) = &level.prolongation else {
            match &self.dense {
                Some(dense) => dense.solve(rhs, x),
                None => {
                    let mut scratch = vec![0.0; x.len()];
                    level.smooth(rhs, x, &mut scratch, COARSEST_SMOOTHING);
                    level.smooth(rhs, x, &mut scratch, COARSEST_SMOOTHING);
                }
            }
            return;
        };
        let mut scratch = vec![0.0; x.len()];
        level.smooth(rhs, x, &mut scratch, SMOOTHING);
        level.matrix.apply(x, &mut scratch);
        let residual: Vec<f64> = (0..x.len()).map(|i| rhs[i] - scratch[i]).collect();
        let mut coarse_rhs = vec![0.0; restriction.rows];
        restriction.apply(&residual, &mut coarse_rhs);
        let mut correction = vec![0.0; restriction.rows];
        self.cycle(depth + 1, &coarse_rhs, &mut correction);
        prolongation.apply(&correction, &mut scratch);
        for (value, add) in x.iter_mut().zip(&scratch) {
            *value += add;
        }
        level.smooth(rhs, x, &mut scratch, SMOOTHING);
    }

    /// 最細格子の行列積`A x`を`out`へ書く。
    pub(crate) fn apply(&self, x: &[f64], out: &mut [f64]) {
        self.levels[0].matrix.apply(x, out);
    }

    /// `A x = rhs`を解く。`x`の初期値から始め、収束すれば反復回数を返す。
    pub(crate) fn solve(&self, rhs: &[f64], x: &mut [f64]) -> Option<usize> {
        let matrix = &self.levels[0].matrix;
        let n = rhs.len();
        let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(p, q)| p * q).sum::<f64>();
        let scale = dot(rhs, rhs).sqrt().max(f64::MIN_POSITIVE);
        let mut product = vec![0.0; n];
        matrix.apply(x, &mut product);
        let mut residual: Vec<f64> = (0..n).map(|i| rhs[i] - product[i]).collect();
        let mut z = vec![0.0; n];
        self.cycle(0, &residual, &mut z);
        let mut direction = z.clone();
        let mut rz = dot(&residual, &z);
        for iteration in 0..MAX_ITERATIONS {
            if dot(&residual, &residual).sqrt() <= TOLERANCE * scale {
                return Some(iteration);
            }
            matrix.apply(&direction, &mut product);
            let curvature = dot(&direction, &product);
            if curvature <= 0.0 || !curvature.is_finite() {
                return None;
            }
            let alpha = rz / curvature;
            for i in 0..n {
                x[i] += alpha * direction[i];
                residual[i] -= alpha * product[i];
            }
            self.cycle(0, &residual, &mut z);
            let next = dot(&residual, &z);
            let beta = next / rz;
            rz = next;
            for i in 0..n {
                direction[i] = z[i] + beta * direction[i];
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 一辺の節点数`n`の正方格子の2次元Laplace作用素 (Dirichlet境界)。
    fn laplacian(n: usize) -> Csr {
        let index = |x: usize, y: usize| y * n + x;
        let rows = (0..n * n)
            .map(|i| {
                let (x, y) = (i % n, i / n);
                let mut row = vec![(i as u32, 4.0)];
                if x > 0 {
                    row.push((index(x - 1, y) as u32, -1.0));
                }
                if x + 1 < n {
                    row.push((index(x + 1, y) as u32, -1.0));
                }
                if y > 0 {
                    row.push((index(x, y - 1) as u32, -1.0));
                }
                if y + 1 < n {
                    row.push((index(x, y + 1) as u32, -1.0));
                }
                row.sort_unstable_by_key(|(c, _)| *c);
                row
            })
            .collect();
        Csr::from_rows(n * n, rows)
    }

    #[test]
    fn products_and_transpose_match_dense_arithmetic() {
        let a = Csr::from_rows(3, vec![vec![(0, 1.0), (2, 2.0)], vec![(1, 3.0)]]);
        let b = Csr::from_rows(
            2,
            vec![vec![(1, 4.0)], vec![(0, 5.0)], vec![(0, 6.0), (1, 7.0)]],
        );
        let product = a.multiply(&b);
        assert_eq!(
            product,
            Csr::from_rows(2, vec![vec![(0, 12.0), (1, 18.0)], vec![(0, 15.0)]])
        );
        let t = a.transpose();
        assert_eq!(
            t,
            Csr::from_rows(2, vec![vec![(0, 1.0)], vec![(1, 3.0)], vec![(0, 2.0)]])
        );
        let mut y = vec![0.0; 2];
        a.apply(&[1.0, 2.0, 3.0], &mut y);
        assert_eq!(y, [7.0, 6.0]);
    }

    #[test]
    fn aggregation_solves_the_laplacian_in_few_iterations() {
        let n = 60;
        let matrix = laplacian(n);
        let groups: Vec<usize> = (0..=n * n).collect();
        let hierarchy =
            Hierarchy::with_dense_limit(matrix.clone(), groups, vec![vec![1.0; n * n]], 50);
        assert!(hierarchy.depth() >= 3, "{}", hierarchy.depth());
        let expected: Vec<f64> = (0..n * n)
            .map(|i| ((i * 37) % 101) as f64 / 101.0)
            .collect();
        let mut rhs = vec![0.0; n * n];
        matrix.apply(&expected, &mut rhs);
        let mut x = vec![0.0; n * n];
        let iterations = hierarchy.solve(&rhs, &mut x).unwrap();
        assert!(iterations < 25, "{iterations}");
        let error = x
            .iter()
            .zip(&expected)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        assert!(error < 1e-6, "{error}");
    }
}
