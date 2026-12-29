# AgentによるCAD定義生成フローと言語エコシステム

TypedSolidは、人間だけでなくcoding agentや自動設計パイプラインが**推測やトポロジ番号依存を排除した閉ループ**で3Dソリッドモデルを生成・検証・修正できるように設計されている。本書では、Agentが仕様確認からモデル記述、高速静的Lint、3D幾何・DFM・FEM検証、Web Viewer GUI確認、最終STL/STEP出力までを進める標準手順と診断体系を定義する。

## 全体フロー

Agentは最初から重いSTL書き出し (`export`) を実行せず、ミリ秒単位で完了する静的検査 (`lint`、`inspect`、`preflight`) を通してから、部品単位cache付きの全検査 (`check`) を回し、最後に成果物を出力する。

```mermaid
flowchart TD
    A["1. 仕様・出典の確認 (typedsolid catalog --json)"] --> B["2. モデル定義の生成 (Python DSL または IR v16 JSON)"]
    B --> C["3. 静的Lint・製造姿勢シミュレーション (typedsolid lint / orient / preflight --json)"]
    C -- "TS000-TS013 検出 または 姿勢変更推奨" --> B
    C -- "0 errors" --> D["4. 3D幾何・可動機構・製造法別DFM・FEM検査 (typedsolid check --cache-dir .work/cache --json)"]
    D -- "fail / 必須ruleのnot_evaluated (locations座標を参照)" --> B
    D -- "export_allowed = true" --> E["5. Web Viewer確認・成果物出力 (typedsolid view / serve / export)"]
```

## 段階別の実行手順

### 1. 仕様と出典の確定 (推測値の禁止)

TypedSolidは根拠のない既定値 (ネジ規格寸法、コネクタのプラグ外形、材料定数、光造形・切削・射出成形の加工条件) を組み込まない。Agentは次の順序で入力値を確定する。

1. 基板が登録済みか確認する。

```bash
typedsolid catalog --json
typedsolid catalog arduino_uno_r4_wifi --json
```

2. `overall_height_mm`、`pcb_thickness_mm`、取付穴径、コネクタ位置のいずれかが `null` (資料に寸法線なし) の場合は、勝手に数値を捏造せず、利用者に実測値・datasheet値を求めるか、説明用の仮値である旨を `source` / `PlugSource` に明記する。
3. ネジ (`ScrewSpec`、`InsertSpec`)、材料 (`Material`)、製造案 (`ManufacturingPlan`) の `source` 欄には `"TODO"` や `"TBD"` を残さない (`TS008` が警告する)。

### 2. モデル記述の原則 (Python DSL と IR v16 JSON)

Agentは以下の2経路のいずれかでモデルを生成できる。

- **Python DSL (推奨)**: 型情報 (`py.typed` 同梱) と高水準構築helper (筐体用の `box_shell`・`mating_lip`・`vent_slits`・`standoff_gussets`、整理・収納用の `grid_bin`・`grid_baseplate`・`tool_slots`・`cable_comb`、機構・ストラップ・モータ実装用の `hinge_joint`・`slider_joint`・`strap_hole`・`motor_mount`、製造姿勢自動最適化の `recommend_part_orientations`・`apply_recommended_orientations`、および `Placement`・`screw_fixing`・`connector_opening`・`snap_fit`) を使い、少ない記述量で整合したfeature群と検査宣言を同時に組み立てる。
- **IR v16 JSON直接生成**: 言語非依存でJSONを出力する場合は、まず `typedsolid schema -o .work/ir-v16.schema.json` で Draft 2020-12 JSON Schema を取得し、それに準拠したJSONを生成する。生成した `model.json` はそのまま `typedsolid lint / check / view / export` に渡せる。

モデル記述時に必ず守る不変条件は次の4点である。

1. **集合演算の意味**: 各 `Part` の形状は **「全 `add` feature の和集合」から「全 `cut` feature の和集合」を一度に差し引いた立体** である。記述順に依存する逐次CSGではない。したがって、箱の空洞を大きな `cut` box で彫ると、内部に追加した `boss` や `inner_fillet` も削り取られる。筐体シェルは `box_shell` (床 + 4壁の `add` で構成) を使う。
2. **トポロジ番号・辺選択の禁止**: CadQuery/OCCTの `.edges().fillet()` や `.faces().chamfer()` はBoolean演算後に番号が変化するため使用を禁止する (`TS012` error)。丸めと面取りは必ず明示座標の `inner_fillet`、`round_edge`、`inner_chamfer`、`bevel_edge` を使う。
3. **貫通cutの突き抜け余裕**: 貫通穴や外周面取りの `cut` 端面を外表面と一致させると、OCCTの浮動小数点誤差で厚さ0の膜が残りうる (`TS003` warning)。貫通側は外表面より `0.5 mm` 程度外側へ延ばす (`screw_fixing` や `box_shell` は自動で余裕を付与する)。
4. **副作用のないモジュール構成**: `.py` ファイルのトップレベルで `export()` を直接呼ばない (`TS011` warning)。CLIが安全に読み込めるよう、`def <ファイル名>() -> Model:` のファクトリ関数を公開する。

### 3. 高速静的Lintと構造確認 (CadQuery不要・数十ミリ秒)

モデルを書いたら、3Dカーネルを起動する前に静的検査を実行する。

```bash
typedsolid lint path/to/model.py --strict --json
typedsolid orient path/to/model.py --json
typedsolid inspect path/to/model.py --json
typedsolid preflight path/to/model.py --json
```

`typedsolid lint` が返す診断コードとAgentの修正方針は次のとおりである。

| コード | 重大度 | 検出内容 | Agentの修正アクション |
| --- | --- | --- | --- |
| `TS000` | `error` | Python構文エラー | 行番号 (`line`) の構文を修正する |
| `TS001` | `error` | Rust coreのIR検証失敗 (ID規則、負の寸法、未定義ID参照、材料定数不足) | `message` が指すフィールドの値域または参照先IDを修正する |
| `TS002` | `error` | `feature_thickness` 不合格 (`Policy.min_feature_mm` 未満の付加primitive) | 該当featureの最小寸法を増やすか、`Policy.min_feature_mm` を製造条件に合わせる |
| `TS003` | `warning` | 円柱 `cut` の貫通端面が付加形状の外表面と同一平面にある | 貫通側の `span` を外表面から `0.5 mm` 外側へ広げる |
| `TS004` | `warning` | `cut` feature の外接boxが同部品のどの `add` とも重ならない (空振りcut) | 座標系・回転後の軸・対象 `Part` への割り当てミスを修正する |
| `TS005` | `warning` | `add` feature 群の外接box連結グラフが分断されている | 浮いているfeatureの座標を修正して本体と接続する (`single_solid` 失敗の事前防止) |
| `TS006` | `warning` | 同一部品内で `operation` と `shape` が完全一致する重複feature | コピー&ペーストによる重複定義を削除または座標修正する |
| `TS007` | `warning` | 採用製造案の `min_wall_mm` が `2 * policy.voxel_mm` 未満 | 格子量子化による偽陽性を防ぐため、`voxel_mm` を `min_wall_mm / 3` 以下に細かくする |
| `TS008` | `warning` | `source` / `reference` に `TODO`・`TBD`・`FIXME` 等の仮文字列が残っている | 実際の出典または明示的な仮定説明へ書き換える |
| `TS009` | `warning` | `policy.required` に `strength`・`mold_draft`・未宣言の `thermal` / `modal` / `stability` が含まれる | `boundary_stress` と `mold_draft` は仕様上 `not_evaluated` で残るため `required` から外す (`analyses` の `fail` は `required` 外でも自動で出力を拒否する) |
| `TS010` | `warning` | FDM/光造形の造形板に接する底面外辺に `cut` の `Fillet` (`round_edge`) がある | 接線が水平になり `support_free` に落ちるため、45°面取りの `bevel_edge` (`Chamfer`) に置き換える |
| `TS011` | `warning` | Pythonモジュールのトップレベルに `export(...)` 呼び出しがある | `if __name__ == "__main__":` 内に移すか CLI (`typedsolid export`) を使う |
| `TS012` | `error` | OCCTのトポロジ選択 (`.edges().fillet()` 等) を呼んでいる | 明示座標の `Fillet` / `Chamfer` helper に書き換える |
| `TS013` | `warning` | `StrapHole` の引張方向が積層造形の積層軸と一致している | `typedsolid orient` で繊維方向へ姿勢変更するか、ラグ縁の肉厚を増やす |

### 4. 3D幾何・製造法別DFM・Voxel FEM検査と座標フィードバック

静的Lintを通過したら、部品単位cacheを有効にして全検査を実行する。

```bash
typedsolid check path/to/model.py --cache-dir .work/cache --json
```

JSON出力の `export_allowed` が `false` の場合、`report.checks` のうち `adopted` が `true` (または省略) で `status == "fail"` の項目を確認する。各項目は問題箇所の3次元外接box `locations` (`[{"min": [x0, y0, z0], "max": [x1, y1, z1]}, ...]`, 単位mm, 体積降順) を持つ。

- `final_wall_thickness`: `locations` の座標にある薄肉部の壁厚を `min_wall_mm + voxel_mm` 以上に増やす。円筒bossの下穴周りも半径方向の肉厚が `min_wall_mm + voxel_mm` 以上になる外径を取る。
- `support_free` / `print_feasibility`: `typedsolid orient <target> --json` (または Python の `apply_recommended_orientations(model)`) を実行して閉塞サポート・過大サポート・密着面積不足を解消する最適姿勢へ切り替えるか、`locations` の未支持overhangに対して45°の `inner_chamfer` / ボールト天井や工具アクセス開口拡幅を行う。
- `mechanism_motion`: `locations` と失敗メッセージの噛み込み角度 (`deg`) またはストローク範囲を参照し、回転軌道上の壁逃げ (`hinge_shelf`) やスライダ溝のストローク余裕と動作隙間 `clearance_mm` を広げる。
- `strap_strength`: `<id>/passage` 失敗時は貫通穴の削り残しを、`<id>/ligament` 失敗時はラグ縁の肉厚 (`edge_wall_mm`)・板厚を増やすか積層方向を引張方向と直交させる。
- `dimensional_tolerance`: 熱膨張シフト (`thermal shift`) と最悪公差範囲を確認し、高温焼き付き時は `nominal_gap_mm` を広げ、ガタ超過時はインロー公差・放熱設計 (`ThermalCase`) を見直す。
- `fastener_fit`: `target` の末尾 (`through` / `bearing` / `engagement` / `clear_tip` / `boss_wall`) に従い、座ぐり径 (`counterbore_mm >= head_mm`)、座面深さ、ネジ長さ、下穴深さ、boss外径を修正する。
- `keepout_clearance` / `access_clearance` / `disassembly_path`: `locations` は干渉体積そのものの外接boxである。該当領域に入る壁・柱・lipを移動するか `mating_lip(..., cutouts=...)` で切り欠く。
- `strength` / `thermal` / `modal` / `stability`: 鋭い内角で応力が収束しない場合は `inner_fillet` または `inner_chamfer` で内角を緩和する。温度超過時は放熱面積・壁厚・通気経路を、固有振動数不足 (`modal`) 時は検出された腹 (`locations`) に対するリブ追加や壁厚増加を、転倒角不足 (`stability`) 時は検出された重心と転倒稜線 (`locations`) に対してベースプレート拡張や重い工具スロットの中央寄せを行う。

### 5. Web Viewer GUIでの視覚確認と成果物出力

設計途中や欠陥調査の段階でも、`typedsolid view` またはローカルLive-Watchサーバ `typedsolid serve --watch` で3D形状・断面・FEM表面分布・Lint結果をブラウザ上で確認できる。

```bash
# 検査の合否にかかわらず単体HTMLを出力する (file:// でそのまま開ける)
typedsolid view path/to/model.py -o .work/preview.html --cache-dir .work/cache

# ローカルGUIサーバを起動し、ファイル保存のたびに自動再build・ブラウザ自動更新する
typedsolid serve path/to/model.py --port 8765 --watch --cache-dir .work/cache
```

`typedsolid serve` 実行中は次のローカルエンドポイントが利用できる。

- `http://127.0.0.1:8765/`: 3D Web Viewer GUI (URL fragment `#check=0&loc=0&clip=z:10&ghost=lid&field=0` でカメラ角度・断面・半透明・選択check・FEM分布を保持したまま自動リロードする)
- `http://127.0.0.1:8765/__typedsolid_status`: `{"revision": N, "building": bool, "error": str | null}`
- `http://127.0.0.1:8765/api/report.json`: 最新の全検査レポートJSON
- `http://127.0.0.1:8765/api/lint.json`: 最新の静的Lint結果JSON

全検査が合格 (`export_allowed: true`) したら、新規ディレクトリへ最終成果物一式を出力する。

```bash
typedsolid export path/to/model.py -o .work/release-v1 --cache-dir .work/cache --json
```

出力ディレクトリには部品ごとの `<part>.stl`・`<part>.step`、正規化済み `model.json`、SHA-256ダイジェスト付きの `report.json`、3面断面図 `figures/*.svg`、隠線処理済み投影図 `figures/projection/*.svg`、単体3D viewer `figures/viewer.html` が揃う。`mesh_manifold` と `mesh_volume` まで通過した場合にのみディレクトリが作成される。
