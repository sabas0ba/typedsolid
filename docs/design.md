# TypedSolid 設計と検査仕様

## 目的

TypedSolid は、設計意図と製造ルールをモデルに組み込み、形状生成と検証を一貫して行うプログラマブルなソリッドモデリング基盤である。主な対象は 3D プリント向けの筐体や支持具であり、形状の生成だけでなく、部品の独立性、強度上の弱点、基板やコネクタの確保空間、組立・保守時のアクセスを検証対象とする。

新規の B-Rep カーネルは開発しない。意味付き中間表現（IR）とルール判定を Rust コアに置き、Python API から利用する。初期バックエンドは CadQuery/OCCT とし、将来バックエンドを差し替えても公開モデル全体に影響しない境界を設ける。

## 要求と対応範囲

| 要求 | 対応方針 | 実装状況 |
| --- | --- | --- |
| 孤立パーツを防ぐ | 最終 Boolean 結果のソリッド数を検査 | 対応済み |
| 1 STL = 1 部品 | 検査済みの `Part` ごとに STL/STEP を出力 | 対応済み |
| 閉じた立体として出力する | 書き出したメッシュの多様体性、法線の向き、連結成分、体積を検査 | 対応済み |
| 細く折れやすい箇所を減らす | プリミティブ寸法、最終肉厚、接続部断面、荷重・積層方向を段階的に評価 | プリミティブ寸法、最終肉厚、接続部断面に対応 |
| 閉じた空洞を防ぐ | 最終形状の空領域が外部へ通じているかを検査 | 対応済み |
| 基板などの空間を確保する | クリアランスで拡張した確保領域と最終形状の交差体積を評価 | 軸平行直方体、面別クリアランスに対応 |
| 組立・保守アクセスを確保する | 部品・工具の移動領域と形状の干渉を検査 | 全部品に対する 6 方向の直線経路に対応 |
| ネジ固定の整合を保つ | ネジ・インサートの寸法と実形状を照合 | 貫通穴、座面、かかり長さ、先端の逃げ、ボス肉厚に対応 |
| スナップフィットを検証する | 梁のひずみ、積層方向、たわむ空間、保持、外れる経路を検査 | 矩形断面の片持ち梁に対応 |
| サポート不要化・造形性を検証する | 印刷方向、オーバーハング、ブリッジ、サポート体積比、閉塞サポート、密着面積を評価 | 幾何近似による評価に対応 |
| 応力・熱・振動・転倒を評価する | 材料・境界条件・解析格子・収束条件を明示して評価 | 内蔵ボクセル FEM（3 段格子収束判定付き）に対応 |

「中空を減らす」という要求に対して内部を一律に埋める規則は採らない。基板空間、軽量化、放熱と競合するため、閉じた空洞や支持のない天井を制約し、必要な開放空間は保持する。インフィル率はスライサー設定であり、CAD 上の空洞と区別する。

## 層の境界と責務

| 層 | 責務 | 持たない責務 |
| --- | --- | --- |
| Python API / CLI | 型付き dataclass によるモデル構築、軸平行座標変換、構築ヘルパー、JSON 入出力、部品カタログ、統合 CLI（`typedsolid`） | 検証ロジックの独自再実装 |
| Rust コア | スキーマ、単位、ID、ロール、入力検証、preflight、ボクセル DFM、FEM 解析、出力可否判定 | OCCT オブジェクトの保持 |
| PyO3 バインディング | JSON 境界で Rust コアを呼び出す | CAD 処理 |
| CadQuery バックエンド | IR から形状を生成し、最終ソリッド・干渉・締結・可動域を検査。STL/STEP・投影図・ビューアを出力 | 未対応ルールの合格判定 |

JSON を FFI および保存境界とし、Python スクリプトの文字列評価は行わない。CLI の `lint`、`orient`、`inspect`、`preflight`、`catalog`、`schema`、`cache` および STL に対する `external` は CadQuery を読み込まずに動作し、`check`、`view`、`serve`、`export` のみがバックエンドを遅延読み込みする。

部品カタログは IR を組み立てるための寸法データであり、検証には関与しない。カタログが返す `Keepout` や `Feature` は手書きのものと区別されず、同じ Rust コアで検証される。登録値は公式資料が寸法線として与える数値に限り、記載のない項目は `None` として利用者に指定を求める。詳細は [部品カタログ](catalog.md) を参照する。

## IR v17

### 座標系と基本構造

- 長さの単位は mm。座標は右手系で全 `Part` 共通とし、`+Z` を上方とする。
- IR は単一の組立座標系で表す。Python API の `Placement`（立方体回転群 $SO(3, \mathbb{Z})$ の 24 姿勢 + 並進）、鏡映反転、配列複製が整数行列演算により丸め誤差なく IR 座標へ展開する。プリミティブ自体は軸平行に限り、任意角の配置は `Feature` の `rotation` で表す。
- `Model` は `schema_version=17` のほか、`parts`、`keepouts`、`sweeps`、`assembly`、`fasteners`、`materials`、`snap_fits`、`connectors`、`joints`、`strap_holes`、`tolerances`、`analyses`、`policy` を持つ。`analyses` などの任意項目は空であれば出力を省略する。Python 側では `Model.from_json` で旧版を含む JSON から正規化済みの `Model` を復元できる。
- `Part` は単独の製造部品を表す。`Feature` の ID は `Part` 内で一意とし、`Part` ID と `Keepout` ID は各名前空間内で一意とする。
- `Part` は製造案 `manufacturing`（1〜16 件）と、採用する案の ID `adopted` を持つ。IR の座標は組立状態の姿勢であり、製造時の姿勢は製造案側で持つ。
- `Feature` は `shape`、`role`、`operation` と任意の `rotation` を持つ。`role` は `base` / `wall` / `mount` / `rib` / `generic` のいずれかだが、ロールだけで強度を保証しない。
- `rotation` は `pivot` を通り `axis` に平行な直線まわりに、右手系で `angle_deg`（-360〜360）回す回転である。`shape` を軸平行に記述したうえで全体を回す。点の包含は逆回転した点を `shape` で判定し、部品の外接直方体は回した 8 頂点から求める。Python API の `tilt_feature` は同じ軸の回転を 1 つに合成し、異なる軸の回転は 1 つの軸平行な直線まわりの回転にならないため拒否する。`Placement`、直角回転、鏡映は `rotation` の軸・角度・pivot も同じ行列で移す。
- `rotation` を持つフィーチャは、スナップフィットの `beam`・`hook` とコネクタの `opening` には使えない（`hook_features` には使える）。これらは直方体の面を前提とするためである。確保領域と掃引の形状は回転を持たない。
- Boolean 演算の意味は「すべての `add` の和集合から、すべての `cut` の和集合を引く」であり、記述順依存の逐次 CSG ではない。`cut` は生成用であり、最小プリミティブ寸法ルールの対象外とする。
- ID は小文字 ASCII 英字で始まり、小文字英数字とアンダースコアのみ、64 文字以内とする。パストラバーサル文字列と Windows 予約名は拒否する。

### プリミティブ形状

`shape` は `kind` で分岐し、すべて軸平行に記述する（傾けるときは `rotation` を使う）。OCCT の辺番号やトポロジ探索を使うフィレット・面取り演算は用いない。

| `kind` | パラメータ | 説明と用途 |
| --- | --- | --- |
| `box` | `min`, `max` | 軸平行の直方体。最小寸法は 3 辺の最小値。 |
| `cylinder` | `axis`, `center`, `radius`, `span` | 軸平行の円柱。`add` でボス、`cut` で穴を表す。最小寸法は直径と高さの小さい方。 |
| `fillet` | `axis`, `edge`, `radius`, `span`, `toward` | 軸平行の辺に沿う丸み。一辺 `radius` の角柱から奥の角を軸とする半径 `radius` の円柱を引いた形状を Boolean で生成する。`add` は内角を埋め、`cut` は凸辺を丸める。最小寸法は半径と長さの小さい方。掃引・確保領域には使用不可。 |
| `chamfer` | `axis`, `edge`, `distances` (`[d0, d1]`), `span`, `toward` | 軸平行の辺に沿う面取り（直角三角柱）。`edge` から `toward` の 2 方向へ `d0`・`d1` 離れた 2 点を結ぶ直角三角形を `span` へ押し出す。`add`（`inner_chamfer`）は 45° 支持面やリブ、`cut`（`bevel_edge`）は凸辺の面取りに使う。FDM 底面外辺は `fillet` だと接線が水平になり `support_free` に落ちるが、45° `chamfer` なら支持なしで造形できる。最小寸法は `d0`、`d1`、長さの最小値。掃引・確保領域には使用不可。 |

`fillet` や `chamfer` の先端は厚みが 0 に近づくが、他フィーチャと一体化した後の薄肉性は最終形状の肉厚検査で評価する。

### 確保領域・掃引・分解手順

- **`Keepout`**: 確保領域（軸平行 `box` に限る）と面ごとのクリアランス `clearance_mm`（`default` と `minus_x` などの面上書き）を持つ。支持面に接触させる面だけを 0 にし、他の面の余裕を残せる。`attached_to` に部品 ID を指定すると、分解時にその部品と一緒に動き、以降の状態から除かれる。省略すると外部固定とみなす。
- **`Sweep`**: 工具・ケーブル・コネクタ、または `Keepout` を取り出す経路を表す。形状は `shape`（`box` または軸平行 `cylinder`）の直接指定か、`keepout` 参照（クリアランス込みの直方体）のいずれか一方とする。`direction` と `distance_mm`（正の数値または `"exit"`）を持ち、包絡として指の余裕なども含めて宣言する。`after_step` を指定すると、その手順を終えた状態で評価する（省略時は組立完了状態）。
- **`Assembly`**: IR に記述した位置を組立完了状態とし、`steps` を順に実行して分解する。組立順序はその逆となる。各 `Step` は `parts` を一体として軸平行の直線区間列 `path` に沿って動かし、以降の状態から除く。`distance_mm` の `"exit"` は残存部品の AABB 外へ 2 mm の余裕をもって出る距離を表し、最後の区間に限る。`fit_clearance_mm` は移動方向に垂直な向きに要求する隙間で、既定 0 では共通体積を持つ干渉のみを検出する。

### 締結・材料・スナップフィット・コネクタ・ポリシー

- **`Fastener`**: ネジ 1 本の固定を表す。`clamp` 部品を `base` 部品へ `direction`（頭から先端）向きに締める。`center`、`seat_mm`（頭の座面）、`joint_mm`（clamp と base の境目）、`screw`（長さ・外径・頭径）、`through_mm`（貫通穴径）、`anchor`（`self_tapping` の下穴径 `pilot_mm`、または境目と面一に埋める `insert` の `hole_mm`・`length_mm`）、要求値 `min_engagement_mm`・`min_boss_wall_mm` を持つ。既定値はなく利用者が規格表や実測から与える。Rust コアは「外径 ≤ 貫通穴径 < 頭径」「下穴径 < 外径（セルフタップ）」「インサート下穴径 > 外径」「座面から境目が締め込み方向にあること」を検証する。`clamp` が空の場合は基板などモデル外の部材を締めることを表し、座面と境目は一致してよい。
- **`Material`**: `id`、`name`、`source`（出典）と、曲げ許容ひずみ `allowable_strain`（0〜1）、および任意の解析用定数（等方性弾性 `elastic`、`allowable_stress_mpa`、`interlayer_allowable_stress_mpa`、`thermal_conductivity_w_per_mk`、`density_kg_per_m3`、`thermal_expansion_per_k`）を持つ。既定値はなく、解析ケースが参照する材料にのみ該当定数が必須となる。印刷機や設計値（Python の `Printer` / `Profile`）は IR に含めず、`Policy` や製造案・隙間を生成する入力にとどめる。
- **`SnapFit`**: 矩形断面の片持ち梁によるスナップフィットを表す。`part` 内の 2 つの `add` 直方体（`beam` と `hook`）、フックと一緒にたわむ `add` フィーチャ `hook_features`（任意、16 件まで）、`length_direction`、`deflection`、`deflection_mm`、相手部品 `mate`、外す分解手順 `step` を持つ。梁寸法は直方体から求める。Rust コアは、材料に `allowable_strain` があること、`beam` と `hook` が異なる `add` 直方体であること、たわみ方向が長さ方向に垂直であること、フックが梁に接し根元から離れていること、`hook_features` が梁・フック以外の `add` フィーチャでフックの直方体に接し、他のスナップフィットと共有されないこと、`step` が `part` と `mate` の一方だけを動かし両者が未分解であることを検証する。
- **`Connector`**: 筐体壁のコネクタ開口を表す。`part` の `cut` 直方体 `opening`、プラグを抜く `sweep`（直方体）、プラグ断面 `plug_mm`、各辺の `clearance_mm`、出典 `source`（`kind`: `datasheet` / `measured` / `other`、`reference`: 1〜500 文字）を持つ。プラグ寸法に既定値はない。
- **`Policy`**: `min_feature_mm`、`mesh_volume_tolerance`、`required` のほか、最終形状検査の `voxel_mm` と `min_neck_mm` を持つ。いずれも製造法に依存しない値である。肉厚・積層方向・オーバーハング・ブリッジは製造案側で指定する。

### 実装上の上限

以下の上限は計算資源の制限であり、プリンタ能力の保証値ではない。

- 座標: ±1,000,000 mm / プリミティブ最小寸法: 0.001 mm 以上
- 件数: 100 部品、100 キープアウト、1,000 掃引、1,000 ネジ固定、100 材料、1,000 スナップフィット、1,000 コネクタ開口、合計 1,000 フィーチャ、100 分解手順、1 手順あたり 16 区間
- JSON サイズ: 1 MB 以内
- ボクセル数: 1 部品あたり 2 億セル以内
- 切削工具走査: 段取りあたり工具半径分を広げた平面が 2 億点以内、かつ平面点数 × 工具円板行数が 20 億以内

### 旧版からの昇格

`schema_version` が 1〜16 の JSON は、読み込み時に順に昇格して v17 へ変換する。出力は常に v17 である。各版に存在しないフィールドが旧版 JSON に現れた場合は入力を拒否する。

| 昇格 | 変換内容 |
| --- | --- |
| v1 → v2 | `bounds` を `shape.kind=box` へ、数値 `clearance_mm` を `{"default": n}` へ、単一 `access` を配列へ変換 |
| v2 → v3 | 空の `assembly` を補完 |
| v3 → v4 | キープアウトの `access` を組立完了状態で外まで抜く `Sweep`（ID: `<keepout>_<direction>`）へ変換 |
| v4 → v5 | 空の `fasteners` を補完 |
| v5 → v6 | 空の `materials` と `snap_fits` を補完 |
| v6 → v7 | `attached_to` なしのキープアウトを外部固定として受理（v7 から分解障害物になるため判定が厳しくなる場合がある） |
| v7 → v8 | `release`・`clamp_keepouts` なしのネジを外さないネジとして受理（留めた部品を引き離す分解手順があると `fastener_release` で不合格） |
| v8 → v9 | 空の `connectors` を補完 |
| v9 → v10 | `policy` の `min_wall_mm`・`build_direction`・`overhang_angle_deg`・`bridge_max_mm` を各部品の FDM 製造案 `v9_policy` へ移して採用 |
| v10 → v11 | 切削・射出成形の製造案なしとしてそのまま受理 |
| v11 → v12 | 傾きなし（`tilt_deg = 0`）の姿勢としてそのまま受理 |
| v12 → v13 | 解析ケース・解析用材料定数なしとしてそのまま受理 |
| v13 → v14 | `fillet` なしとしてそのまま受理 |
| v14 → v15 | `chamfer` なしとしてそのまま受理 |
| v15 → v16 | `rotation` なしとしてそのまま受理 |
| v16 → v17 | `hook_features` なしとしてそのまま受理 |

Python API の `Keepout(access=...)` は、`to_json` 時に `Sweep` へ展開する省略形として維持している。

## 検査と出力の原則

検査結果は `pass` / `fail` / `not_evaluated` の 3 状態とし、ルール ID・対象 ID・理由を保持する。1 件でも `fail` がある場合、または `Policy.required` に含まれるルールが全件 `pass` でない場合、出力を拒否する。`preflight` のみでは標準ポリシーの出力条件を満たさない。

標準ポリシーの必須ルールは次の 16 項目である。

- `feature_thickness`, `valid_solid`, `single_solid`
- `keepout_clearance`, `access_clearance`, `part_interference`
- `final_wall_thickness`, `neck_section`, `closed_cavity`, `support_free`
- `disassembly_path`, `disassembly_separation`
- `fastener_fit`, `fastener_release`, `snap_fit`, `connector_fit`

`mesh_manifold` と `mesh_volume` は `export` 時に評価し、`fail` があれば出力を拒否する。適用対象が宣言されていないルール（キープアウト、掃引、部品間干渉、分解、ネジ固定、スナップフィット、コネクタ開口）は「宣言された対象なし」と明示した `pass` になる。未宣言の基板や工具が存在しないことは保証しない。

`strength` や `thermal` などの解析ルールは、解析ケースを宣言した場合に [解析](#解析) で判定し、未宣言なら `not_evaluated` として残す。拘束・荷重近傍の応力は常に `not_evaluated` となるため、`strength` を `required` に含めると出力が拒否される。なお、`analyses` 内で `fail` が 1 件でも出れば、`required` に含めていなくても出力は拒否される。

### 数値許容差

- **交差体積**: 1e-7 mm³ を許容差とし、面接触を許容する。印刷公差やはめ合いクリアランスとは区別する。
- **空形状判定（`valid_solid`）**: 1e-12 mm³ を下限とする。最小直方体（0.001 mm 立方、体積 1e-9 mm³）を誤って無効としないため、接触許容差を流用しない。

## 製造案

`ManufacturingPlan` は 1 つの製造案を表し、`id`（部品内で一意）、`process`、`orientation`、`source`（出典、1〜256 バイト）、任意の `material`（省略時は部品の `material`）を持つ。同じ部品に製造法・材料・姿勢の異なる複数の案を並べて比較できる。

### 製造法別の特性

値は機種と材料に依存するため IR は既定値を持たない（Python API の `Fdm()` のみ既定値を持つ）。

- **`fdm`（熱溶解積層）**: `min_wall_mm`、`overhang_angle_deg`、`bridge_max_mm`（任意で `print_feasibility` 用の `max_support_ratio`、`min_support_access_mm`、`min_bed_area_mm2`）。
- **`resin`（光造形 SLA/MSLA）**: `fdm` の 3 項目に加え、未硬化樹脂の排出路最小幅 `min_drain_mm`。
- **`milling`（3 軸切削）**: `min_wall_mm`、工具径 `tool_diameter_mm`、工具の届く深さ `tool_length_mm`、追加段取り `additional_setups`（0〜5 件、互いに異なる `up` を持ち `tilt_deg = 0`）。平端円柱工具を各段取りの `up` 側から `-up` へ下ろす。斜めの段取り（3+2 軸）は扱わない。
- **`molding`（2 枚型射出成形）**: `min_wall_mm` と最大肉厚 `max_wall_mm`（`min_wall_mm` より大きい値）。型は `up` 軸に沿って開く。

値域は、長さ系（`min_wall_mm` 等）が 0.01〜1000 mm、`overhang_angle_deg` が 0〜89°、`bridge_max_mm` が 0〜1000 mm、`turn_deg` が 0° 以上 360° 未満、`tilt_deg` が 0〜90° とする。

### 製造姿勢と傾けた姿勢

`orientation` は組立座標から製造機座標への回転を表す。`up` は製造機の `+Z`（積層方向、工具軸、型開き軸）に向ける組立座標の方向、`turn_deg` は製造機 `+Z` 周りの回転、`tilt_deg` は製造機 X 軸周りの傾斜角であり、`tilt · turn · up` の順に合成する。`tilt_deg = 0` の場合、`turn_deg` は検査結果を変えない。

`tilt_deg` が 0 でない案では、部品を製造機座標へ回転させ、その軸に沿った格子で再ボクセル化して `up = plus_z` として評価する。IR の部品はセル中心を組立座標へ戻して内外判定し、外部メッシュは頂点を回転してからボクセル化する。検出箇所は、検出セル中心を組立座標へ戻して囲み、セル対角の半分だけ広げた直方体で返す。断面図は組立座標の格子で切り、肉厚と支持のビットを製造機座標の最近傍セルから写す。製造法に依存しない `neck_section` と `closed_cavity` は組立座標の格子で判定する。

### 製造法別のルールと採用方針

| 製造法 | 製造法に依存するルール |
| --- | --- |
| `fdm` | `final_wall_thickness`, `support_free`（任意で `print_feasibility`） |
| `resin` | `final_wall_thickness`, `support_free`, `resin_drain`, `resin_suction`（任意で `print_feasibility`） |
| `milling` | `final_wall_thickness`, `milling_reach`, `milling_corner` |
| `molding` | `final_wall_thickness`, `mold_undercut`, `mold_thick_wall`, `mold_draft` |

切削と射出成形は積層しないため、標準ポリシーの必須ルールである `support_free` は「積層しない」と明示した `pass` として報告する。`mold_draft` は常に `not_evaluated` とし、標準ポリシーの必須には含めない（`required` に加えると出力を拒否する）。

製造法に依存する検査は部品の全製造案について実行し、結果に `plan` を付与する。未採用の案には `adopted: false` が付き、出力可否の判定には使わない。出力可否は採用案のチェックと製造案非依存のチェックのみで決める。スナップフィットの `layer` やストラップ穴の `ligament` は製造案ごとの積層方向と照合する。

**扱わない範囲**: 切削の治具・バイスによる固定、工具ホルダ形状、斜め段取り・5 軸加工、射出成形の抜き勾配、スライドコアなどの側方型、ゲート・流動・冷却。

## 検出箇所と図

`fail` となったチェックは、検出箇所を軸平行直方体（`locations`、単位 mm）として保持する。1 チェックあたり体積の大きい順に最大 20 件を格納し、総数をメッセージ末尾に `N location(s)` と記す。

| ルール | 検出箇所の定義 |
| --- | --- |
| `final_wall_thickness` | 薄肉と判定した領域の連結成分ごとの外接直方体 |
| `neck_section` | 収縮（erosion）で残った成分から内部を幅優先展開し、異なる成分の前線が出会うセルの連結成分（断面幅の半分だけ拡張）。分断された場合は最大成分以外、材料が残らない場合は部品全体 |
| `closed_cavity` | 外部へ通じない空セルの連結成分ごとの外接直方体 |
| `support_free` | 支持もブリッジも得られないセルの連結成分ごとの外接直方体 |
| `print_feasibility` | 過大サポート、閉塞サポート、または初層密着不足の領域外接直方体 |
| `resin_drain` | 排出路より奥にある空間の連結成分ごとの外接直方体（球半径分を拡張） |
| `resin_suction` | 造形中に造形板側が閉じる空間の連結成分ごとの外接直方体 |
| `milling_reach` | どの段取りからも工具が届かない空間の連結成分ごとの外接直方体 |
| `milling_corner` | 工具径で削り残す空間の連結成分ごとの外接直方体 |
| `mold_undercut` | 型開き軸のどちら側へも抜けない空間の連結成分ごとの外接直方体 |
| `mold_thick_wall` | 厚肉と判定した芯の連結成分ごとの外接直方体（`max_wall_mm / 2` 拡張） |
| `connector_fit` | 開口と掃引前プラグの直方体 |
| `single_solid` | 各ソリッドの外接直方体（最大が本体） |
| `part_interference` | 2 部品の共通部分ソリッドごとの外接直方体 |
| `keepout_clearance` | 部品とクリアランス拡張済みキープアウトの共通部分 |
| `access_clearance` | 掃引領域と部品の共通部分 |
| `disassembly_path` | 移動部品の掃引領域と障害物の共通部分（障害物の組立位置） |
| `disassembly_separation` | 最終区間の延長を塞ぐ障害物との共通部分 |
| `fastener_fit` | `through`・`clear_tip` は経路上の材料、`bearing`・`boss_wall` は輪帯の欠損部、`engagement` は要求かかり範囲のネジ |
| `snap_fit` | `beam` は梁・フックの欠損部、`deflection_space` はたわみ空間の干渉部、`retention` は保持しないフック |
| `mechanism_motion` | 動作軌道上の干渉部、軸受係合不足部、または動作隙間不足箇所 |
| `strap_strength` | 貫通穴内の障害物または強度不足のラグ領域 |

OCCT で判定するルールの検出箇所は、Boolean 結果ソリッドごとの外接直方体（座標は小数点以下 6 桁丸め）である。`valid_solid` や寸法のみで判定する `snap_fit`（`strain`・`layer`）、`fastener_release`、`dimensional_tolerance` などは位置を持たない。

### 断面図

`figures/` に部品ごとの概観と、不合格チェックの検出箇所（各チェック最大 3 件）を通る X・Y・Z の 3 断面を SVG で出力する。判定に用いたボクセル格子とマスクから直接描くため、格子より細かい形状は現れない。

- **凡例**: 赤 = 薄肉、紫 = 細い接続部、青 = 未支持、橙 = 閉空洞、灰 = 材料、破線 = 検出箇所の直方体。
- **未採用案**: ファイル名に `--<案>` を付け、タイトルに `plan <案> (not adopted)` と記す。
- **依存**: SVG 生成は Python 標準ライブラリのみで行い、CadQuery に依存しない。光造形・切削・射出成形のルールは検出箇所の破線直方体のみを描く。

| 欠陥 | 断面図 |
| --- | --- |
| 薄肉（`thin_wall`） | ![thin wall](assets/figures/thin_wall/enclosure--final_wall_thickness--1.svg) |
| 細い接続部（`narrow_neck`） | ![narrow neck](assets/figures/narrow_neck/enclosure--neck_section--1.svg) |
| 切り離された部分（`severed_corner`） | ![severed corner](assets/figures/severed_corner/enclosure--neck_section--1.svg) |
| 支持のない張り出し（`cantilever`） | ![cantilever](assets/figures/cantilever/enclosure--support_free--1.svg) |
| 閉空洞（`sealed_void`） | ![sealed void](assets/figures/sealed_void/enclosure--closed_cavity--1.svg) |

再生成コマンド: `scripts/render-figures.py --output docs/assets/figures --defects-only`

### 投影図

`figures/projection/` に組立状態の概観（`overview.svg`）と、検出箇所を持つ不合格チェックごとの図を出力する。平面図・等角図・正面図・右側面図を同縮尺で 2×2 に並べる。

部品の輪郭線は OCCT の隠線処理（HLR）で求め、可視線を実線、隠線を破線で描く。検出箇所（赤）とキープアウト（緑、クリアランス除く）は内部にあることが多いため隠線処理を行わず重ねる。ボクセル格子を経由しないため細かい形状も現れる。材料が残らない部品やバックエンド例外時は投影図を省く。

| 欠陥 | 投影図 |
| --- | --- |
| 蓋が壁に食い込む（`lid_overlap`） | ![lid overlap](assets/projections/lid_overlap/part_interference--tray_lid.svg) |
| ケーブル経路を壁が塞ぐ（`blocked_cable`） | ![blocked cable](assets/projections/blocked_cable/access_clearance--usb_cable_tray.svg) |
| 柱が基板確保領域に入る（`post_in_keepout`） | ![post in keepout](assets/projections/post_in_keepout/keepout_clearance--pcb_tray.svg) |
| 引き抜く板を壁が塞ぐ（`sliding_lid`） | ![sliding lid](assets/projections/sliding_lid/disassembly_path--slide_out_inner_lid_0_tray.svg) |

フィクスチャは `examples/assembly_defects.py` にあり、`tests/test_projection.py` が検証する。再生成は `scripts/render-projections.py --output docs/assets/projections` で行い、CI の integration ジョブが差分を照合する。

### 出力拒否時の扱い

`export` は検査で出力を拒否した場合、指定した出力先を作成せず、レポートと図のみを隣の `<出力先>.rejected/` に書き出して例外の `__notes__` にその場所を記す（STL/STEP は書かない）。`<出力先>.rejected/` が既に存在する場合は上書きしない。`export(..., figures=False)` で図の生成を省ける。

第三者の筐体の図は派生画像となるためリポジトリに置かず、手元で `typedsolid external --figures` を用いて確認する。

### 3D ビューア

`export` は `figures/viewer.html` に、部品メッシュ、キープアウト、全チェック、検出箇所、解析分布を埋め込んだ単体 HTML を出力する。外部リソースを読まず `file://` のまま開ける。描画は自作の WebGL 1 で実装しており、JavaScript パッケージに依存しない。メッシュ分割の許容誤差は全体外接直方体の対角長の 0.1% とする。

- **チェック一覧**: 状態、ルール、製造案、文字列で絞り込み、状態・ルール・対象・検出数で並べ替える。選択すると詳細と該当の検出箇所のみを赤く表示する。3D 画面上の赤い箱をクリックしても選択できる。
- **製造案の切り替え**: 既定では採用案と製造案非依存のチェックを表示する。複数案がある場合は全案表示や個別案表示に切り替えられる。
- **注視（`focus`）**: 選択した検出箇所を中心に視点を寄せ、半透明の赤で塗る。
- **部品表示と断面**: 部品ごとに表示・半透明を切り替えられる。X/Y/Z 平面での断面スライスに対応し、切り口はステンシルバッファの偶奇判定で斜線塗りする（閉じたメッシュが前提）。
- **操作**: ドラッグで回転、右ドラッグまたは Shift+ドラッグで平行移動、ホイール・ピンチで拡大縮小。
- **解析分布**: 応力、層間引張、変位、温度、第 1 次固有振動モード振幅（`mode_shape`）を表面色分けで表示する。値は格子間隔 `h` の解（外挿前）であり判定値とは区別する。拘束・荷重近傍の未判定域には 45° 斜線を重ねる。

表示状態は URL フラグメントに保存され、URL 共有で同じ表示を再現できる（例: `viewer.html#check=12&loc=0&clip=z:8&ghost=tray&plan=*&field=0&map=diverging&scale=data`）。平行移動は記録しない。

DOM・WebGL 非依存の処理は `viewer_core.js` に分離して `tests/js/` の `node:test` でテストし、描画結果は `scripts/check-viewer.py` が固定版 Chromium で撮影して画素を検証する。

| 表示例 | スクリーンショット |
| --- | --- |
| チェック選択と部品の半透明（`post_in_keepout`） | ![selected check](assets/viewer/post_in_keepout--selected.png) |
| Z 方向の断面（`lid_overlap`） | ![section](assets/viewer/lid_overlap--section.png) |
| 複数欠陥を持つ 2 部品筐体の概観（`pi4_enclosure_defects`） | ![pi4 enclosure defects](assets/viewer/pi4_enclosure_defects--overview.png) |
| 底面の温度分布（`pi4_enclosure_defects`、蓋非表示） | ![temperature field](assets/viewer/pi4_enclosure_defects--field.png) |
| L 字金具の応力分布（`bracket`、近傍に斜線） | ![stress field](assets/viewer/bracket--field.png) |

#### Raspberry Pi 4 筐体の検証例

`examples/pi4_enclosure.py` は部品カタログの Raspberry Pi 4 Model B 寸法に基づく 2 部品（底・蓋）の筐体であり、正常版（`pi4_enclosure`）と 5 欠陥入りの欠陥版（`pi4_enclosure_defects`）を持つ。

- **蓋の製造案**: 裏返して 50° 傾けた FDM 案（`fdm_tilted`、`up=minus_z`、`turn_deg=180`、`tilt_deg=50`）を採用する。背面スナップフィットの梁が積層方向から 50° 離れて `layer` に合格し、縦面も許容張り出し 55° に収まる。比較用の `fdm_upside_down` は `layer` とフック下面の `support_free` で不合格、`fdm_upright` はさらに天板の `support_free` で不合格となる。
- **底の製造案**: FDM 案を採用し、比較用として光造形（上向き造形で `resin_suction` 不合格）、3 軸切削（φ3 mm 工具で内角と φ2.1 mm 下穴が `milling_corner` 不合格）、射出成形（側面開口が `mold_undercut`、四隅のネジ柱が `mold_thick_wall` 不合格、抜き勾配は `not_evaluated`）を併記している。
- **検証**: `tests/test_pi4_enclosure.py` が採用案・未採用案それぞれの不合格項目集合を照合する。

## 着脱と掃引の検査

分解手順ごとに、移動部品の最終形状を区間ごとに掃引し、残存部品との共通体積を OCCT の Boolean で求める。はめ合い隙間（0.2〜0.3 mm 程度）はボクセル格子と同桁であり、量子化誤差で正当な設計が不合格になるのを避けるため B-Rep で判定する。

| ルール | 内容 |
| --- | --- |
| `disassembly_path` | 各区間の掃引体積が、残存部品・残存キープアウトと共通体積を持たない |
| `disassembly_separation` | 最終区間の方向へ外まで動かし続けても干渉しない（経路終端で部品が外れていること） |

### キープアウト・はめ合い隙間・掃引体積

- **キープアウト**: 移動障害物には箱本体（クリアランス除く）を使う。静止状態の余裕（`keepout_clearance`）と移動中の隙間（`fit_clearance_mm`）の二重計上を防ぐためである。`attached_to` で部品に取り付けたキープアウトは部品と一緒に動き、対象 ID は `keepout:<id>` と表す。
- **分離判定**: L 字の切り欠きから横へ抜く場合など、外れても AABB 内に残る形状があるため、AABB 分離ではなく延長掃引で判定する。
- **はめ合い隙間**: 最短距離だと載置面の接触も距離 0 で不合格になるため、移動方向に垂直な 2 軸へ `fit_clearance_mm` 広げた形状（正方形との Minkowski 和）を掃引して共通体積を見る。載置面を滑る区間では、その手順の `fit_clearance_mm` を 0 とする。
- **掃引体積の構成**: 元の形状、終点の形状、および移動方向と平行でない各面のプリズムの和として作る。閉じた円筒面は移動方向に垂直な平面で半面に分割してから押し出し、自己交差を防ぐ。穴あき形状の最終 B-Rep をそのまま掃引する。

### 掃引（アクセス）の検査

`access_clearance` は各 `Sweep` の領域が、指定状態（`after_step` または組立完了状態）で残っている部品と共通体積を持たないことを検査する。USB プラグのように基板キープアウトへ差し込む経路があるため、キープアウト自体は障害物としない。キープアウトを参照する掃引は、評価時点でそのキープアウトが残存していることを要求する。

## ネジ固定の検査

`fastener_fit` は組立完了状態で、ネジ 1 本ごとに以下の 5 項目を `<fastener>/<項目>` として OCCT の Boolean で判定する。

| 項目 | 内容 |
| --- | --- |
| `through` | 座面から境目までの貫通穴径円柱に `clamp` の材料がないこと。座ぐり（座面が `clamp` 外表面より奥にある場合）では、外表面から座面までの頭径（`screw.head_mm`）ポケットにも材料がないこと |
| `bearing` | 貫通穴径から頭径までの輪帯が、座面から 0.5 mm（`clamp` が薄ければその厚み）の間 `clamp` の材料で埋まっていること |
| `engagement` | セルフタップは下穴径〜外径の輪帯と `base` の共通体積を輪帯断面積で割った長さ、インサートは境目を越えたネジ長さとインサート長の小さい方が、`min_engagement_mm` 以上であること |
| `clear_tip` | 下穴（インサートの場合はインサート穴とその先のネジ外径経路）に `base` の材料がないこと |
| `boss_wall` | 下穴径またはインサート穴径の周囲 `min_boss_wall_mm` の輪帯が、ねじ山のかかる範囲（インサートはインサート長）で `base` の材料で埋まっていること |

「材料で埋まっている」とは、不足体積が `max(1e-7 mm³, 期待体積 × 1e-6)` 以下であることとする。`clamp` が空の場合、`through` と `bearing` は対象外として `pass` にする。ネジが境目を越えない場合、`boss_wall` は評価不能のため `not_evaluated` とし出力を拒否する。

### ネジを外す順序

`Fastener.release` はネジを外す状態（`{"after_step": "..."}` または組立完了状態 `{}`）を表す。省略時は外さないネジとみなす。`Fastener.clamp_keepouts` で締めているキープアウトを指定できる。

`fastener_release` は Rust コアが以下を判定する。

- ネジを外す前の手順で、`base`、`clamp` 部品、締めているキープアウトの一部だけを他と切り離して動かさないこと（全員を同一手順で動かすのは許容）。
- 締めているキープアウトを取り出す `Sweep` を、ネジを外す前の状態で評価しないこと。

なお、検査対象は宣言寸法と実形状の整合であり、締結力やねじ山強度、インサート引き抜き強度は評価しない。

## スナップフィットの検査

`snap_fit` はスナップフィットごとに以下の 5 項目を `<snap_fit>/<項目>` として報告する。`strain` と `layer` は Rust コアが、他は OCCT バックエンドが判定する。

| 項目 | 内容 |
| --- | --- |
| `strain` | 片持ち梁の根元ひずみ $\varepsilon = \frac{3 t y}{2 L^2}$ が材料の `allowable_strain` 以下であること（$t$: たわみ方向の厚み、$y$: `deflection_mm`、$L$: 根元からフック根元側端までの長さ） |
| `layer` | 梁の長さ方向と採用製造案の積層方向のなす角が 45° 以上であること（非積層製造法は対象外 `pass`） |
| `beam` | 梁とフックの直方体が部品の最終形状の材料で埋まっていること（`hook_features` は対象外） |
| `deflection_space` | 外す手順の直前状態で、梁とフックを `deflection_mm` たわませた掃引が、自部品の他部位・他部品・残存キープアウトに干渉しないこと |
| `retention` | たわませないフックと `mate` の相対運動が外す手順の経路上で干渉すること（保持が成立していること） |

ひずみは先端荷重の一様矩形断面片持ち梁の式から求め、荷重点をフック根元側に置いて保守側に評価する。根元の応力集中、テーパ梁、大変形は扱わない。

`hook_features` はフックの直方体と合わせてフックとして扱い、`deflection_space`、`retention`、取り外し経路の検査でフックと一緒に動かす。差し込み側の斜面や、造形で下を向く面を 45° にする面取りに使う。$L$ と $t$ は `beam` と `hook` の直方体だけから求める。

取り外し経路の検査（`disassembly_path` / `disassembly_separation`）では、外す手順の間だけフックを `deflection_mm` 平行移動し、梁を同量掃引した包絡を部品に加えて干渉を評価する。分解手順に `fit_clearance_mm` を設定する場合、フック張り出しにクリアランス分を加えた `deflection_mm` を与えるか、その手順の `fit_clearance_mm` を 0 にする。

## コネクタ開口の検査

`connector_fit` は Rust コアがコネクタ開口ごとに以下を検証し、不整合があれば出典を添えて `fail` とする。

- 掃引の断面が `plug_mm` と一致すること。
- 開口断面が、掃引断面を各辺 `clearance_mm` 広げた範囲を内包すること。
- プラグ後端が開口の内側面より奥から始まり、外側面の外まで抜けること。

開口周辺の他部品との干渉は `access_clearance` で評価する。縦壁の開口上縁はブリッジとなるため、幅が `bridge_max_mm` を超えると `support_free` で不合格となる。

USB や HDMI などの規格書は利用許諾や転載制限のためカタログにプラグ寸法を組み込まない。利用者が実測値や部品データシート値を出典とともに与える。

## 可動機構・ストラップ穴・寸法公差の検査

- **`mechanism_motion`（`Model.joints`）**: 組立姿勢では干渉しなくても動作途中で噛み込む設計ミスを防ぐため、OCCT 形状上で可動域全体を検査する。
  - `Revolute`（軸平行回転ヒンジ）: 可動域を最大 5° 刻みで標本化して剛体回転（`gp_Trsf`）させ、固定部品・外部キープアウトとの干渉がないこと（`<id>/motion`）、軸受領域で係合していること（`<id>/bearing`）、軸受接触域を除いた最短距離が `clearance_mm` 以上であること（`<id>/clearance`）を判定する。
  - `Prismatic`（並進スライダ）: 横方向に `clearance_mm` 膨張させた掃引包絡で全ストロークの干渉と隙間不足（`<id>/motion`）を判定する。
- **`strap_strength`（`Model.strap_holes`）**: Rust コアが穴近傍を細格子サンプリングし、所要内径 `bore_mm` の円柱内に障害物がないこと（`<id>/passage`）と、引張荷重に対する二面せん断・ブリッジ曲げ・両脇純引張の最大応力が安全率込みの許容応力以下であること（`<id>/ligament`）を製造案ごとに判定する。積層造形では引張方向と積層方向のなす角から層内・層間の許容応力を補間し、層間剥離リスクを検出する。
- **`dimensional_tolerance`（`Model.tolerances` / `ToleranceFit`）**: 公称寸法と公称隙間に対し、部品・相手側の製造公差（`±part_tolerance_mm`、`±mate_tolerance_mm`）および熱膨張差 $\Delta g_{\text{th}} = L (\alpha_{\text{outer}} - \alpha_{\text{inner}})(T_{\text{op}} - T_{\text{ref}})$ を重ね合わせる。運転温度は直接指定のほか `analyses.thermal` の収束最高温度から自動連成できる（熱ケース未収束時は `not_evaluated`）。常温・高温の両端で最悪条件（Worst-Case）と二乗和平方根（RSS）の隙間を算出し、最小隙間（焼き付き防止）および任意の最大隙間（ガタ防止）を判定する。

## 最終形状の検査

`final_wall_thickness`、`neck_section`、`closed_cavity`、`support_free` などの最終形状ルールは、IR から直接ラスタライズしたボクセル格子上で判定する。OCCT の面・辺トポロジに依存しない。

格子間隔は `policy.voxel_mm`（既定 0.2 mm）、上限は 1 部品あたり 2 億セルである。セル中心で内外を判定するため形状は最大半セル膨らむが、要求値に 1 セル分を加えて量子化誤差を失敗側へ倒す。

### ボクセル検査ルール

- **`final_wall_thickness`**: 符号付き距離場を 5 セルの二項係数で平滑化し、中心差分を表面セルの内向き法線とする。法線方向へ 1/4 セル刻みで進み空セルに出るまでの長さ（表面までの半セル込み）が `min_wall_mm + voxel_mm` 未満なら薄肉とする。凸稜線では法線が対角を向くため稜線を薄肉と誤認せず、傾いた壁や円柱外周も法線方向の厚さで測れる。
- **`neck_section`**: 半径 `min_neck_mm / 2` で収縮（Felzenszwalb-Huttenlocher の厳密ユークリッド距離変換）し、6 連結成分が 1 つに保たれるかを見る。分かれる箇所に細い接続部がある。
- **`closed_cavity`**: 格子外周から空セルを 6 連結でフラッドフィルし、到達できない空領域を閉空洞とする。
- **`support_free`**: `orientation.up` 軸の層ごとに、1〜8 層下の材料からの水平距離と `tan(overhang_angle_deg)` による複数層傾斜判定で支持の有無を評価する（傾いた面の量子化揺らぎを均すため）。最初の材料層は造形板接地として支持済みとみなす。未支持セルは、同一層内の 16 方向で両端が支持材料に挟まれ距離が `bridge_max_mm` 以内ならブリッジとして許容する。幾何のみに基づく保守的近似であり、ノズル径・冷却・材料は含まない。
- **`print_feasibility`**: FDM/光造形で `max_support_ratio`・`min_support_access_mm`・`min_bed_area_mm2` のいずれかを指定した場合、または `policy.required` に含めた場合に評価する。未支持セルから直下へ垂らしたサポート柱体積、外部から幅 `min_support_access_mm` で到達できない閉塞サポート体積、および最下層の造形板密着面積を判定する。あわせて `typedsolid orient` は 6 軸と 45° 傾斜の候補姿勢を比較し、推奨姿勢と修正指針を提示する。
- **`resin_drain`（光造形）**: 材料から `(min_drain_mm + voxel_mm) / 2` 以上離れた空セルを外周から 6 連結で辿り、到達不能な奥の空間（閉空洞除く）を排出不能として検出する。
- **`resin_suction`（光造形）**: 造形板側から順に層を積み上げた際、格子側面に触れずに閉じる空領域（椀状空間、幅 `min_drain_mm` 未満は除く）を吸盤として検出する。
- **`milling_reach` / `milling_corner`（切削）**: 素材（外接直方体）内の空セルについて、各段取りの `up` 方向から工具先端が下りられる範囲を求める。径 0 でも届かない空間を `milling_reach`、径 0 なら届くが工具径で削り残す内角・細溝を `milling_corner` とする（工具軸垂直層で 2 セル以下の量子化差は除外）。
- **`mold_undercut` / `mold_thick_wall` / `mold_draft`（射出成形）**: `up` 軸の各列で最初と最後の材料の間にある空セルを `mold_undercut` とする。内接球直径の見積もり（`2d` セル）が `max_wall_mm` を超える芯を `mold_thick_wall` とする。`mold_draft` は常に `not_evaluated` とする。

### 外部形状への適用

IR を介さず、既存の STL（バイナリ/ASCII）や STEP にも同じ最終形状ルールと製造法別ルールを適用できる（`typedsolid external`）。STEP は CadQuery で弦誤差 `voxel_mm / 4` に三角形分割してから同じ経路で評価する。座標単位は mm とみなす。

- **内外判定**: 各 `(x, y)` セル中心から `+Z` 方向の半直線とメッシュの交点から巻き数（winding number）を求め、正の区間を内部とする。共有辺上の点は辺の向きで片方の三角形にのみ割り当て、二重カウントを防ぐ。
- **格子位置**: メッシュ外接直方体から半セルずらし、軸平行面がセル中心に乗らないようにする。
- **拒否する入力**: 対にならない有向辺を持つメッシュ（閉じていない・T 字接続・向き不整合）や、巻き数が負または非ゼロ終端になるメッシュは評価せず拒否する。
- **図と 3D ビューア**: `--figures DIR` で断面図と `viewer.html` を出力する。STL の場合は CadQuery を読み込まず Rust コアのパーサで三角形をそのまま埋め込む（目安: 100 万三角形で約 50 MB）。

## 出力メッシュの検査

`mesh_manifold` と `mesh_volume` は `export` が書き出したバイナリ STL を対象とする（`build` 時点では `not_evaluated`）。標準ポリシーの `required` には含めないが、`fail` があれば出力を拒否する。

- **`mesh_manifold`**: 各有向辺と逆向き辺が 1 回ずつ現れること（閉じた向き整合）、退化三角形がないこと、連結成分が 1 つであることを検査する。頂点は `f32` のビットパターンで同一視する（`-0.0` は `+0.0` に正規化）。
- **`mesh_volume`**: 発散定理による符号付き体積とソリッド体積の相対差が `policy.mesh_volume_tolerance`（既定 0.01）以内であることを検査する。

`export(model, directory)` は常にモデルを再ビルドして検査し、既存の出力ディレクトリは上書きしない。合格後に新規ディレクトリへ STL/STEP、`model.json`、SHA-256 ダイジェスト付きの `report.json`（および図・ビューア）を配置する。

## CadQuery/OCCT 依存への対策

- **永続 ID**: 意味 ID は IR の `Part` / `Feature` に置き、OCCT の面番号・辺順序は使わない。Boolean 後の面とフィーチャの対応も推測しない。
- **サブプロセス隔離**: カーネルのクラッシュやハングを隔離するため、`export` は既定で子プロセス（`python -m typedsolid._worker_entry`）を起動して実行し、`timeout_s`（既定 600 秒）で打ち切る。OCCT のスレッド状態を壊す `fork` や呼び出し元を再読み込みする `multiprocessing` の `spawn` は使わず、専用パイプで通信する（POSIX 向け）。
- **キャッシュ**: `cache_dir` 指定時は部品ごとの binary BREP とボクセル評価結果を保存する。キーには部品 IR・ポリシー・バックエンドソース・ネイティブモジュール・CAD カーネル版を含めるため、実装変更時は自動で無効化される。読み出し時も再検査を通す。

## 解析

線形弾性・定常熱伝導・固有振動数・転倒安定性の各ケースを、Rust コアに実装したボクセル有限要素法（FEM）で解く。外部ソルバやメッシャは使わない（四面体メッシャの多くがコピーレフトであるため、ボクセル格子を直接要素とする方式を採った）。

### 解析ケース

| ケース | 主な入力 | 必須材料定数 | 判定対象（`target`） |
| --- | --- | --- | --- |
| `StructuralCase` | `supports`、荷重源（`forces` / `acceleration_m_per_s2` / `thermal_case` + `reference_temperature_c` のうち 1 つ以上）、`safety_factor`（1〜100）、任意の `max_deflection_mm` | `elastic`, `allowable_stress_mpa`（積層時は `interlayer_allowable_stress_mpa`、加速度時は `density_kg_per_m3`、熱連成時は `thermal_expansion_per_k`・`thermal_conductivity_w_per_mk`） | `<case>/stress`, `<case>/interlayer`, `<case>/deflection`, `<case>/boundary_stress` |
| `ThermalCase` | `heat_inputs`、熱の出口（`fixed_temperatures` / `convection` のうち 1 つ以上）、`max_temperature_c` | `thermal_conductivity_w_per_mk` | `<case>/temperature` |
| `ModalCase` | `supports`、`min_frequency_hz`、任意の `excitation_hz` と `min_resonance_margin`（0〜0.95） | `elastic`, `density_kg_per_m3` | `<case>/frequency` |
| `StabilityCase` | `parts`、`down`（既定 `minus_z`）、`min_tip_angle_deg`、`payloads`（質量・重心） | 各部品の `density_kg_per_m3` | `<case>/tipping` |

- **境界条件の領域**: `surface`（全表面）、`box`（軸平行直方体内の露出面）、`fastener`（下穴壁または座面）、`keepout`（キープアウト接触面）、`connector`（開口縁）で指定する。力と熱量は領域表面へ面積比で一様配分する。参照による領域は最粗格子を含めるため `2·voxel_mm` 広げる。異なる固定温度が節点を共有する場合は `not_evaluated` とする。
- **固有振動数（`ModalCase`）**: 三線形整合質量行列と 2 次元部分空間逆反復法（Rayleigh-Ritz 射影）で最低次固有振動数を求め、下限以上かつ加振周波数の禁止帯域 `[f_exc·(1 - margin), f_exc·(1 + margin)]` と重ならないことを判定する。
- **転倒安定性（`StabilityCase`）**: 部品群と `payloads` の合成重心、および最下層接地要素の 2 次元凸包（Andrew's monotone chain）から最小内側余裕距離 `d_min` と重心高さ `h_cm` を求め、静的転倒角 `atan2(d_min, h_cm)` を判定する。

### 離散化・壁要素・局所細分

- **要素**: 材料セルを 8 節点六面体要素とし、弾性要素には Wilson の非適合モードを要素内静的縮約で組み込んで純曲げのせん断ロッキングを防ぐ。応力は要素の 8 隅で評価する。
- **壁の要素（`BoxMesh`）**: 格子間隔 `h/2` で 3 軸の材料区間長を測り、最短軸厚さ `t < 12h` かつ他の 2 軸が `2t` 以上の軸平行薄板を「壁」とみなす。厚さ方向を 1 要素とし、要素面を真の壁面座標へ揃える。面内は四分木（最粗格子で短辺 3 セル以上、最大 3 段）とし、八分木セルとは三重線形補間拘束（循環従属は強連結成分ごとに連立解法）で接合する。壁側面に接する八分木セルは壁面平面で分割して拘束の過剛性を防ぐ。強度・熱・固有振動数・転倒安定性のすべてで薄肉壁に適用する。
- **局所細分（八分木）**: 壁以外の薄い部材や `fillet` / `chamfer` の周辺を最大 3 段（`h/8`）まで細分し、隣接セル比を 2 以下に揃える。最粗格子（`4s`）で部材厚 3 セル以上、丸み半径 1.5 セル以上を目安とする。Hanging node は主節点の三重線形補間で消去する。熱解析ではまず壁要素のみで解き、細い非壁部材で断面が保てない場合のみ自動で八分木細分へ切り替える。
- **連立一次方程式の解法**: Smoothed aggregation による代数的マルチグリッド（AMG、Chebyshev 平滑化、1,500 自由度以下は密行列 Cholesky 分解）を前処理とした共役勾配法で解く。未知数上限は 120 万（要素上限 150 万）、拘束・放熱に接しない連結成分がある場合とあわせ、上限超過時は解かずに `not_evaluated` とする。

### 収束判定と外挿

格子間隔 `h`、`2h`、`4h` の 3 段で解き、判定量（応力・層間引張・変位・温度上昇・固有振動数・転倒角）について以下を満たす場合に収束とみなす。

1. `h` と `2h` の相対差が 20% 以下、かつ `h` と `2h` の差が `2h` と `4h` の差の 0.7 倍以下（収束次数 0.5 以上）。
2. 相対差が 1% 以下であれば差の縮みは問わない。

未収束の場合は `not_evaluated` とする。判定値は `h` の値に等比収束の残余和を加えた外挿値（細分で減る場合は外挿しない）を用いる。拘束・荷重面を持つセルから各軸 `8s` 以内のセルは境界条件の特異点となるため応力判定から除き、`<case>/boundary_stress` として常に `not_evaluated` で残す。

### 解析解との検証結果

| 問題 | 解析解 | 結果 |
| --- | --- | --- |
| 引張棒（20×6×6 mm、360 N） | $\sigma = 10$ MPa、$\delta = 0.2$ mm | 表示桁の範囲で一致 |
| 片持ち梁（30×6×6 mm、先端 1 N、$\nu = 0$） | たわみ 0.0853 mm / 断面曲げ応力 0.708 MPa | たわみ 0.0863 mm（+1.2%）、応力 0.701 MPa（判定値 0.722 MPa） |
| 加速度を受ける片持ち梁（$\rho = 2000$ kg/m³、$a = -1000$ m/s²） | 等分布荷重たわみ | 3% 以内で一致 |
| 1 次元熱伝導（固定温度 / 対流、薄肉 1.2 mm 板・1.5 mm 細棒含む） | $T = T_0 + QL/(kA)$（対流時は膜抵抗加算） | 一致（壁要素・八分木細分） |
| 熱弾性連成（20×6×6 mm、$\alpha = 10^{-4}$ /K、$\Delta T = 50$ K） | 自由膨張 0.1086 mm、両端拘束 5.0 MPa、熱反り $\alpha\Delta T L^2/(2h)$ | 3 格子で収束し解析解と整合 |
| 片持ち梁の第 1 次固有振動数（48×12×12 mm） | Timoshenko 補正理論値 約 725 Hz | 3 格子で収束し一致 |
| 直方体スタンドの転倒角（20×20×40 mm + 偏心荷重） | 空荷 26.57°、偏心過荷重で転倒 | 0.2° 以内で一致、過荷重で `fail` |
| 片持ち板（15×3×1.5 mm、壁要素） | たわみ 0.0134 mm、応力 0.1133 MPa | たわみ 0.0134 mm、応力 0.1123 MPa（判定値 0.1156 MPa） |
| 4 辺固定正方形板（20×20×1 mm、圧力 1 N、壁要素） | 中央たわみ 0.00605 mm（Timoshenko） | 0.0062 mm（+2.5%、せん断変形含む） |
| L 字の鋭い内角（厚さ 4 mm / 12 mm） | 応力特異点 | 細分で単調増加し `not_evaluated` |
| 同、内角を丸めた形状（R2 mm / R3 mm / R6 mm） | 公称曲げ応力 1.00〜1.11 MPa | 局所細分により 3 格子で収束 |

### 表面分布の表示と制約

3 格子で解けたケースは、最細格子の表面要素値を 3D ビューアへ渡す。CAD メッシュの大きな三角形は、分布の線形補間誤差が値範囲の 5% を超える場合のみ最長辺の中点で細分し、ファイルサイズ肥大を抑えつつ色分け精度を保つ。色は OKLab 空間で補間する（連続: 青系、発散: 青–灰–赤）。

**解析の制約**:

- 鋭い内角（丸み・面取りのないスリット端やリップ付け根など）の応力は特異点となり、壁要素や局所細分を用いても収束しない。荷重を受ける接合部には `fillet` または `chamfer` を設ける必要がある。
- 軸に傾いた壁、形状適合要素、接触、ネジ締結力、異方性（層間以外）、大変形、座屈、放射、空気流動は扱わない。印刷用 STL は解析メッシュとして使わない。
