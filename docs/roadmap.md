# 開発ロードマップ

TypedSolid のマイルストーンごとの実装状況と未対応範囲をまとめる。

## M0: 意味モデルから検査付き出力まで（完了）

- Rust コア、Python API、IR v1、CadQuery バックエンド
- 軸平行直方体の `union - cuts` モデリング
- 最終ソリッド数、形状妥当性、キープアウト、`+Z` アクセス、部品間干渉の検査
- 作例、単体・統合テスト、CI、再現手順

## M1: 実用筐体の構造と寸法（完了）

- 円柱・穴・ボス、軸平行の丸み（`Fillet`）・面取り（`Chamfer`、IR v15）、24 通りの軸平行剛体変換（`Placement`）、鏡映反転、配列複製、軸平行な直線まわりの任意角の回転（`tilt_feature`、IR v16）、筐体構築ヘルパー
- 公式データシートに基づく部品カタログ（13 基板、直角回転・裏返し配置対応）、支持面接触指定、コネクタ位置と開口整合（`connector_fit`）
- ボクセル格子上の最終肉厚（`final_wall_thickness`）、接続部断面（`neck_section`）、閉空洞（`closed_cavity`）、オーバーハング・ブリッジ（`support_free`）検査
- 出力 STL メッシュの多様体性・連結成分・退化三角形・体積検査（`mesh_manifold`、`mesh_volume`）
- 外部 STL/STEP 検査経路（`typedsolid external`）と第三者モデルへの適用比較（[既存ケースとの比較](comparison.md)）

既知欠陥フィクスチャ（`tests/test_enclosure_fixtures.py`）では、36×26×14 mm の基準筐体に欠陥を 1 つずつ入れ、不合格ルールの集合が宣言と一致することを検証している。

| フィクスチャ | 欠陥 | 不合格となるルール |
| --- | --- | --- |
| `baseline` | なし | なし |
| `thin_wall` | 右壁の内側を削り残り 1 mm | `final_wall_thickness` |
| `narrow_neck` | 幅 1.6 mm の桟だけで左右を接続 | `neck_section` |
| `severed_corner` | 桟を残さずスリットで分断 | `single_solid`, `neck_section` |
| `cantilever` | 壁から 6 mm 張り出す棚 | `support_free` |
| `sealed_void` | 内部に外へ通じない空洞 | `closed_cavity` |

## M2: 組立・保守アクセス・締結・機構（完了）

- サブプロセス隔離によるタイムアウト制御と部品単位キャッシュ
- 分解手順（`Assembly` / `Step`）と着脱経路・分離検査（`disassembly_path`、`disassembly_separation`）
- 任意方向の工具・ケーブル・キープアウト掃引（`Sweep`）と `after_step` による状態別評価
- ネジ固定（セルフタップ、熱圧入インサート、座ぐり穴、`fastener_fit`、`fastener_release`）と設計プロファイル（`Profile`）
- 矩形断面片持ち梁のスナップフィット（`snap_fit`）。フックと一緒にたわむ斜面・面取り（`hook_features`、IR v17）
- 物理可動機構の動作域干渉検査（`mechanism_motion`）、ストラップ穴強度（`strap_strength`）、熱連成寸法公差（`dimensional_tolerance`）

## 製造案とマルチプロセス対応（完了）

- **FDM / 光造形（IR v10）**: 部品ごとの複数製造案と比較表示、光造形の排出路（`resin_drain`）と吸盤（`resin_suction`）
- **3 軸切削 / 2 枚型射出成形（IR v11）**: 複数段取りの工具到達（`milling_reach`）、工具径の削り残し（`milling_corner`）、アンダーカット（`mold_undercut`）、厚肉（`mold_thick_wall`）、未評価の抜き勾配（`mold_draft`）
- **任意姿勢（IR v12）**: `turn_deg`・`tilt_deg` による傾斜造形の再ボクセル化評価、法線方向肉厚、複数層傾斜による支持判定
- **造形実現性と姿勢最適化**: サポート体積比・閉塞サポート・初層密着面積（`print_feasibility`）および候補姿勢比較（`typedsolid orient`）

## M3: 物理解析・収納・開発体験（完了）

- **内蔵ボクセル FEM（IR v13〜v15）**: 線形弾性（表面荷重・自重・G 荷重・熱弾性連成）、定常熱伝導、固有振動数と共振回避（`ModalCase`）、重心・凸包による静的転倒角（`StabilityCase`）を 3 段格子収束判定付きで実装
- **薄肉壁要素と八分木局所細分**: 軸平行薄板の 1 要素表現（`BoxMesh`）、非壁薄肉部と丸み・面取り周辺の八分木細分、smoothed aggregation 代数的マルチグリッド（AMG）ソルバ
- **可視化**: 断面図 SVG、隠線処理済み投影図 SVG、単体 HTML の WebGL 3D ビューア（断面スライス、解析分布の OKLab 色分け、未判定近傍の斜線表示）
- **整理・収納ヘルパー**: `grid_bin`、`grid_baseplate`、`tool_slots`、`cable_comb` と作例 `examples/desk_organizer.py`
- **CLI・Linter・公開**: 統合 CLI（`typedsolid`）、静的 CAD Linter（`TS000`〜`TS013`）、IR v17 JSON Schema、ライブ監視付きローカル 3D ビューア、および GitHub Actions によるドキュメントサイト・オンライン 3D デモの GitHub Pages 公開

## 未対応・今後の検討事項

- **解析の制約**: 丸み・面取りのない鋭い内角の応力特異点、軸に傾いた壁要素、形状適合要素、接触、ネジ締結力、放射、空気流動
- **加工の制約**: 切削の治具・斜め段取り（3+2 軸 / 5 軸）、射出成形の抜き勾配・側方スライド・流動解析
- **配布・対応環境**: 現在は Linux x86_64 / CPython 3.12 を検証対象とする。Windows / macOS 向け wheel や公開パッケージレジストリへの publish は需要と CI 費用を見て判断する
