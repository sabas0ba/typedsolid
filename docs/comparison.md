# 既存ケースとの比較

既存の第三者筐体 STL に最終形状ルールを適用した比較結果をまとめる。第三者のファイルはリポジトリに含めない。下記の取得元・コミット・SHA-256 を用いて手元で同じ評価を再現できる。評価方式と制約は [設計（外部形状への適用）](design.md#外部形状への適用) を参照する。

## 対象モデル

| 対象 | 取得元（リポジトリ / パス） | コミット | ライセンス |
| --- | --- | --- | --- |
| Tang Nano 9K 部品ホルダー | [phoenix367/tang_nano_9K_ov7670](https://github.com/phoenix367/tang_nano_9K_ov7670) / `physical/parts_holder.stl` | `0d7e26b9bbfda6bbbd7ebc545d7240f6fd8c20bd` | MIT |
| MiSTeryNano 筐体（Tang Nano 20K、USB-C Breakout 版） | [prcoder-1/MiSTeryNano-Case](https://github.com/prcoder-1/MiSTeryNano-Case) / `USB-C Breakout-Case.stl` | `a62928fba7ee366d20267b0604388340116c6a91` | 記載なし（再配布不可） |
| MiSTeryNano 蓋（同上） | 同上 / `USB-C Breakout-Cover.stl` | 同上 | 記載なし（再配布不可） |
| Framework Expansion Card 筐体 | [FrameworkComputer/ExpansionCards](https://github.com/FrameworkComputer/ExpansionCards) / `Mechanical/Printable/3D/ExpansionCard_SelfTapping.stl` | `2904a95d60d4ba771c5c3c56d6fdba7078243fe8` | CC BY 4.0 |

| ファイル | SHA-256 |
| --- | --- |
| `parts_holder.stl` | `a4cb636c4c4278be513417ccde249ea38b7ae6a341ea707c92c9b70bab869f24` |
| `USB-C Breakout-Case.stl` | `a4848d4330e7d254beea963b7acb67046b6dea70e21662342d5bd12fd15bc1b2` |
| `USB-C Breakout-Cover.stl` | `68fdee343f78fd4051ac406a1f1270cefb4f2ab431a91c1f7e5748406537d3f7` |
| `ExpansionCard_SelfTapping.stl` | `1c1f709830333e8fe5b1a889fc184a88fd4a51452d4caaccc8f4b450f7105d8d` |

Tang Nano 9K 用の閉じた筐体で取得経路とライセンスが明確なものが見つからなかったため、Tang Nano 20K 用の MiSTeryNano 筐体を含めている。

## 再現手順

対象ファイルは `.work/` など Git 管理外のディレクトリへ取得する。

```bash
mkdir -p .work/external
curl -fsSL -o .work/external/parts_holder.stl \
  https://raw.githubusercontent.com/phoenix367/tang_nano_9K_ov7670/0d7e26b9bbfda6bbbd7ebc545d7240f6fd8c20bd/physical/parts_holder.stl
sha256sum .work/external/parts_holder.stl
.venv/bin/typedsolid external .work/external/parts_holder.stl
```

評価条件は標準ポリシー（格子 0.2 mm、`min_wall_mm = 1.2`、`min_neck_mm = 1.2`、積層方向 `plus_z`、オーバーハング 45°、ブリッジ 5 mm）とした。印刷姿勢は各作者の想定と異なる場合がある。

## 評価結果

以下は IR v11 時点（軸方向連続長による肉厚・単層傾斜による支持判定）の測定結果である。IR v12 以降の法線方向肉厚・複数層傾斜判定での再測定は未実施。

| 対象 | `final_wall_thickness` | `neck_section` | `closed_cavity` | `support_free` |
| --- | --- | --- | --- | --- |
| Tang Nano 9K 部品ホルダー | `pass` | `pass` | `pass` | `pass` |
| MiSTeryNano 筐体 | 評価不能 | 評価不能 | 評価不能 | 評価不能 |
| MiSTeryNano 蓋 | `pass` | `pass` | `pass` | `fail`（0.128 mm³） |
| Framework Expansion Card 筐体 | `fail`（7 領域、最大 132.2 mm³） | `pass` | `pass` | `fail`（2.816 mm³、ブリッジ 0.576 mm³） |

- **Tang Nano 9K 部品ホルダー**: 体積 126,124 mm³（格子上）。4 ルールすべてに合格した。
- **MiSTeryNano 筐体**: 対にならない有向辺が 8 本あり、非閉鎖または向き不整合なメッシュとして評価を拒否した（T 字接続か実際の隙間かは区別しない）。
- **MiSTeryNano 蓋**: 0.128 mm³（0.2 mm 格子で 16 セル、0.1 mm 格子で 0.076 mm³）の局所的な未支持を検出した。実際の印刷でサポートが必要かはスライサーで確認する。
- **Framework Expansion Card 筐体**: 標準ポリシーの 1.2 mm より薄い領域を 7 箇所検出した（`min_wall_mm` を 1.0 mm にしても 9 領域・最大 34.4 mm³、0.8 mm でも 12 領域・最大 19.6 mm³ が残る）。なお、同リポジトリの `ExpansionCard_SelfTapping.stp` は 4 ソリッドの組立体であるため比較対象外とした。

## 解釈

- 既知欠陥フィクスチャ（`tests/test_enclosure_fixtures.py`）を STL/STEP へ出力した場合に、IR 経路と同一ルールが不合格となることは `tests/test_external.py` で検証している。
- 第三者モデルにおける `fail` は欠陥の断定ではなく、標準ポリシーとの差分を示す。`--min-wall-mm` や `--build-direction` を設計前提に合わせて指定すると内訳を確認できる。
- 閉じていないメッシュは内外判定の前提が成り立たないため評価しない。
