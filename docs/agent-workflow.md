# エージェント向けモデル生成・検証フロー

コーディングエージェントや自動スクリプトから TypedSolid のモデルを作成・検証・修正する際の標準手順と、静的 Linter の診断コード一覧をまとめる。

## 全体手順

最初から重い `export` を実行せず、CadQuery を読み込まない静的検査（`lint`、`orient`、`preflight`）を通過してから、キャッシュ付きの全検査（`check`）と最終出力（`export`）へ進む。

```mermaid
flowchart TD
    A["1. 仕様・出典の確認 (typedsolid catalog --json)"] --> B["2. モデル記述 (Python API または IR v17 JSON)"]
    B --> C["3. 静的 Lint・姿勢確認 (typedsolid lint / orient / preflight --json)"]
    C -- "TS000〜TS013 検出・姿勢見直し" --> B
    C -- "エラーなし" --> D["4. 全検査 (typedsolid check --cache-dir .work/cache --json)"]
    D -- "fail または必須ルールの not_evaluated" --> B
    D -- "export_allowed = true" --> E["5. ビューア確認・出力 (typedsolid view / serve / export)"]
```

## 1. 仕様と出典の確定

TypedSolid はネジ規格寸法、コネクタのプラグ外形、材料定数、光造形・切削・射出成形の加工条件に既定値を持たない。

1. 対象基板が登録済みか確認する。

```bash
typedsolid catalog --json
typedsolid catalog arduino_uno_r4_wifi --json
```

2. `overall_height_mm`、`pcb_thickness_mm`、取付穴径、コネクタ位置が `null` の場合は数値を推測せず、利用者に実測値やデータシート値を求めるか、仮値である旨を `source` / `PlugSource` に明記する。
3. ネジ（`ScrewSpec`、`InsertSpec`）、材料（`Material`）、製造案（`ManufacturingPlan`）の `source` 欄に `"TODO"` や `"TBD"` を残さない（`TS008` で警告される）。

## 2. モデル記述の原則

モデルは Python API または IR v17 JSON のいずれかで生成する。

- **Python API**: 型注釈（`py.typed` 同梱）とヘルパー（`box_shell`、`mating_lip`、`vent_slits`、`standoff_gussets`、`grid_bin`、`grid_baseplate`、`tool_slots`、`cable_comb`、`hinge_joint`、`slider_joint`、`strap_hole`、`motor_mount`、`Placement`、`tilt_feature`、`screw_fixing`、`connector_opening`、`snap_fit`）を用いて、形状と検査宣言を同時に組み立てる。
- **IR v17 JSON**: `typedsolid schema -o .work/ir-v17.schema.json` で JSON Schema（Draft 2020-12）を取得し、準拠する JSON を生成する。生成した `model.json` はそのまま各サブコマンドへ渡せる。

記述時に守るべき条件:

1. **Boolean の評価順**: 各 `Part` は「全 `add` の和集合」から「全 `cut` の和集合」を一度に引く。逐次 CSG ではないため、箱内部を大きな `cut` で彫ると内部に置いたボスや内角フィレットも消える。筐体の外殻は床と 4 壁の `add` で作る `box_shell` を使う。
2. **トポロジ選択の禁止**: `.edges().fillet()` や `.faces().chamfer()` など OCCT のトポロジ番号に依存する操作は使わない（`TS012` エラー）。丸み・面取りは明示座標の `inner_fillet`、`round_edge`、`inner_chamfer`、`bevel_edge` を使う。
3. **貫通 `cut` の余裕**: 貫通穴や外周面取りの端面を外表面と一致させると浮動小数点誤差で薄い膜が残りうる（`TS003` 警告）。貫通側は外表面より 0.5 mm 程度外側へ延ばす。
4. **副作用のないモジュール**: `.py` ファイルのトップレベルで `export()` を呼ばない（`TS011` 警告）。CLI から読み込めるよう `def <ファイル名>() -> Model:` のファクトリ関数を公開する。

## 3. 静的 Lint と診断コード

3D カーネルを起動する前に静的検査を実行する。

```bash
typedsolid lint path/to/model.py --strict --json
typedsolid orient path/to/model.py --json
typedsolid inspect path/to/model.py --json
typedsolid preflight path/to/model.py --json
```

| コード | 重大度 | 検出内容 | 修正方針 |
| --- | --- | --- | --- |
| `TS000` | `error` | Python 構文エラー | 指定行の構文を修正する |
| `TS001` | `error` | IR 検証エラー（ID 規則、負の寸法、未定義参照、材料定数不足など） | メッセージが示すフィールドの値域や参照 ID を修正する |
| `TS002` | `error` | `feature_thickness` 不合格（`Policy.min_feature_mm` 未満の `add`） | 最小寸法を広げるか、`Policy.min_feature_mm` を製造条件に合わせる |
| `TS003` | `warning` | 円柱 `cut` の端面が `add` の外表面と同一平面 | 貫通側の `span` を外表面から 0.5 mm 外側へ広げる |
| `TS004` | `warning` | `cut` の外接直方体が同部品のどの `add` とも重ならない | 座標・回転後の軸・割当先 `Part` の誤りを修正する |
| `TS005` | `warning` | `add` 群の外接直方体が分断されている | 浮いているフィーチャの座標を修正して本体と接続する |
| `TS006` | `warning` | 同一部品内で `operation` と `shape` が完全一致する重複 | 重複定義を削除または座標修正する |
| `TS007` | `warning` | 採用製造案の `min_wall_mm` が `2 * policy.voxel_mm` 未満 | `voxel_mm` を `min_wall_mm / 3` 以下に細かくする |
| `TS008` | `warning` | `source` / `reference` に `TODO`・`TBD`・`FIXME` 等が残っている | 実際の出典または仮定の説明へ書き換える |
| `TS009` | `warning` | `policy.required` に `strength`・`mold_draft`・未宣言の解析ルールがある | 仕様上 `not_evaluated` が残るルールを `required` から外す（解析の `fail` は `required` 外でも出力を拒否する） |
| `TS010` | `warning` | FDM/光造形の底面外辺に `cut` の `Fillet`（`round_edge`）がある | 接線が水平になり `support_free` に落ちるため、45° 面取りの `bevel_edge` に替える |
| `TS011` | `warning` | トップレベルに `export(...)` 呼び出しがある | `if __name__ == "__main__":` 内へ移すか CLI を使う |
| `TS012` | `error` | OCCT のトポロジ選択（`.edges().fillet()` 等）を呼んでいる | 明示座標の `Fillet` / `Chamfer` ヘルパーへ書き換える |
| `TS013` | `warning` | `StrapHole` の引張方向が積層軸と一致している | `typedsolid orient` で姿勢を変えるか、ラグ縁の肉厚を増やす |

## 4. 全検査と不合格時の修正指針

```bash
typedsolid check path/to/model.py --cache-dir .work/cache --json
```

`export_allowed` が `false` の場合、`report.checks` のうち採用案（`adopted` が `true` または省略）で `status == "fail"` の項目を確認する。各項目は問題領域の 3 次元外接直方体 `locations`（単位 mm、体積降順）を持つ。

| ルール | 修正指針 |
| --- | --- |
| `final_wall_thickness` | `locations` 付近の壁厚やボス半径方向肉厚を `min_wall_mm + voxel_mm` 以上に増やす |
| `support_free` / `print_feasibility` | `typedsolid orient`（または `apply_recommended_orientations`）で姿勢を見直すか、45° の `inner_chamfer` や開口幅の調整を行う |
| `mechanism_motion` | 失敗メッセージの噛み込み角度・ストロークと `locations` を確認し、壁の逃げや動作隙間 `clearance_mm` を広げる |
| `strap_strength` | `<id>/passage` は貫通穴の干渉を除去し、`<id>/ligament` はラグ縁肉厚・板厚を増やすか積層方向を引張方向と直交させる |
| `dimensional_tolerance` | 熱膨張シフトと公差幅を確認し、焼き付き時は `nominal_gap_mm` を広げ、ガタ超過時は公差や放熱設計を見直す |
| `fastener_fit` | 末尾（`through` / `bearing` / `engagement` / `clear_tip` / `boss_wall`）に応じて座ぐり径、座面深さ、ネジ長、下穴深さ、ボス外径を修正する |
| `keepout_clearance` / `access_clearance` / `disassembly_path` | `locations` の干渉領域から壁・柱・リップを退避するか、`mating_lip(..., cutouts=...)` で切り欠く |
| `strength` / `thermal` / `modal` / `stability` | 鋭い内角の応力未収束は `inner_fillet` / `inner_chamfer` で緩和する。温度超過は放熱面・壁厚・通気を見直し、固有振動数不足は腹（`locations`）へリブを追加し、転倒角不足は底面拡張や重量物の中央寄せを行う |

## 5. ビューア確認と最終出力

```bash
# 単体 HTML の 3D ビューア出力（検査落ちモデルでも可）
typedsolid view path/to/model.py -o .work/preview.html --cache-dir .work/cache

# ローカルライブ監視サーバ起動（保存時に自動再ビルド・ブラウザ更新）
typedsolid serve path/to/model.py --port 8765 --watch --cache-dir .work/cache
```

`typedsolid serve` 実行中のエンドポイント:

- `http://127.0.0.1:8765/`: 3D ビューア（URL フラグメントでカメラ・断面・選択状態を保持したままリロード）
- `http://127.0.0.1:8765/__typedsolid_status`: `{"revision": N, "building": bool, "error": str | null}`
- `http://127.0.0.1:8765/api/report.json`: 最新の検査レポート JSON
- `http://127.0.0.1:8765/api/lint.json`: 最新の静的 Lint 結果 JSON

`export_allowed: true` を確認したら最終成果物を書き出す。

```bash
typedsolid export path/to/model.py -o .work/release-v1 --cache-dir .work/cache --json
```

出力先には部品ごとの `<part>.stl` / `<part>.step`、`model.json`、SHA-256 付き `report.json`、断面図 `figures/*.svg`、投影図 `figures/projection/*.svg`、3D ビューア `figures/viewer.html` が生成される。
