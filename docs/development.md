# 開発・実行ガイド

## 対象環境

検証対象は **Linux x86_64 / CPython 3.12 / Rust 1.97.1** である。Rust ツールチェーンと Python パッケージはプロジェクト専用ディレクトリ（`.work/`、`.venv/`）に配置し、システム環境を変更しない。Nix の利用は必須ではなく、以下のどちらの経路でも同じ `make check` を実行できる。

## セットアップ

### Nix を使う場合

`nix develop` は `rust-toolchain.toml` に合わせた Rust ツールチェーン、Python 3.12、uv、C コンパイラ、poppler-utils、Node.js（3D ビューアのテスト用）を提供する。`.envrc` があるため direnv からも利用できる。

```bash
nix develop
uv venv --python python3.12 .venv
uv pip sync --python .venv/bin/python --require-hashes --only-binary :all: requirements-dev.lock
make check
```

注意点:

- 対応システムは `x86_64-linux` のみ。
- 開発シェル内で `scripts/bootstrap-rust.sh` を実行しない。`.work/toolchain` が残っていると `Makefile` がそちらを優先するため、不要なら削除する。
- `.venv` は作成時の Python インタプリタを参照する。Nix シェルと通常環境を切り替える場合は `.venv` を削除して作り直す。

### Nix を使わない場合

Python 3.12、uv、C コンパイラ、make、curl、tar、xz を用意する。Rust や Node.js（22 以上）が未導入の場合は、公式アーカイブの SHA-256 を検証して `.work/` 以下にのみ導入するスクリプトを使う。

```bash
bash scripts/bootstrap-rust.sh
bash scripts/bootstrap-node.sh
uv venv --python python3.12 .venv
uv pip sync --python .venv/bin/python --require-hashes --only-binary :all: requirements-dev.lock
make check
```

既存の rustup（`rust-toolchain.toml` の版）や Node.js 22 以上を使う場合は各 bootstrap スクリプトを省略できる。ネイティブモジュールなしの Python 代替実装や自動フォールバックは用意しない。

## テストとコマンド一覧

### `make` ターゲット

```bash
make rust-check    # cargo fmt / clippy / Rust 単体テスト
make js-test       # 3D ビューア JavaScript のテスト (node:test)
make python-test   # ネイティブモジュールビルド + Python 統合テスト
make lint          # Rust clippy + Python 構文検査 + 全作例の静的 CAD Lint
make check         # 上記 4 項目を一括実行
make viewer-check  # コンテナ内 Chromium で 3D ビューアを撮影・画素検査 (要 Docker)
make example       # examples/board_tray.py を .work/board-tray へ出力 (既存時は拒否)
make site          # ドキュメントサイトとオンライン 3D デモを .work/site へ生成
make clean-cache   # .work/cache 内の生成キャッシュを削除
```

Rust 単体テストは `typedsolid-core` を対象とし、PyO3 バインディングは Python からの統合テストで検証する。

### 統合 CLI (`typedsolid`)

ビルド後は `.venv/bin/typedsolid`（または `.venv/bin/python -m typedsolid`）から検証・Lint・スキーマ出力・3D ビューア・STL/STEP 書き出しを行える。

`<target>` には以下のいずれかを指定する。

- `path/to/model.py`（ファイル名と同名の関数、`model()`、または `-> Model` 注釈の単一関数を自動検出）
- `path/to/model.py:factory` / `module:factory`
- 正規化済みの `model.json`

```bash
# CadQuery を読み込まない高速コマンド
.venv/bin/typedsolid lint examples/uno_r4_enclosure.py --strict
.venv/bin/typedsolid orient examples/smart_actuator_case.py
.venv/bin/typedsolid inspect examples/uno_r4_enclosure.py
.venv/bin/typedsolid preflight examples/uno_r4_enclosure.py
.venv/bin/typedsolid catalog arduino_uno_r4_wifi
.venv/bin/typedsolid schema -o .work/ir-v17.schema.json
.venv/bin/typedsolid cache clear .work/cache

# 全検査・3D ビューア・成果物出力
.venv/bin/typedsolid check examples/uno_r4_enclosure.py --cache-dir .work/cache
.venv/bin/typedsolid view examples/uno_r4_enclosure.py -o .work/uno-viewer.html --cache-dir .work/cache
.venv/bin/typedsolid serve examples/uno_r4_enclosure.py --port 8765 --watch --cache-dir .work/cache
.venv/bin/typedsolid export examples/uno_r4_enclosure.py -o .work/uno-r4 --cache-dir .work/cache
.venv/bin/typedsolid external .work/uno-r4/base.stl --json
```

`serve` と `schema` 以外のすべてのサブコマンドは `--json` で機械可読な JSON を出力する。Python パッケージは PEP 561 の `py.typed` と `_native.pyi` を同梱している。静的 Lint の診断コード（`TS000`〜`TS013`）とエージェント向け手順は [エージェント生成フロー](agent-workflow.md) を参照する。

## 作例

### 基板トレイ（`examples/board_tray.py`）

60×40×20 mm（底・壁厚 2 mm）のトレイに、[部品カタログ](catalog.md) の Raspberry Pi Pico 2 を収める最小作例である。取付穴位置に φ5 mm の支持パッドと φ1.6 mm の下穴を設け、基板の確保領域（上面クリアランス 0.5 mm、下面 0 mm）と `+Z` 取り出し経路を検査する。

```bash
.venv/bin/python examples/board_tray.py --output .work/board-tray-v2
.venv/bin/python scripts/render-example.py --output docs/assets/board-tray.svg
```

![最終形状と基板確保領域](assets/board-tray.svg)

濃色の線がモデル本体、緑色が基板確保領域（STL には含まれない）を表す。出力は `board_tray.stl`、`board_tray.step`、`model.json`、`report.json` の 4 点である。

### 開放筐体の作例

`examples/electronics_enclosure.py` は 80×55×24 mm（床・壁厚 2 mm）の上面開放筐体を生成する。φ8 mm ボス 4 本（φ3 mm 貫通穴）、前面の幅 20 mm 切り欠き、背面の通気スリット 5 本を持ち、基板確保領域と `+Z` アクセスを検査する。前面開口は既定の `bridge_max_mm`（5 mm）を超えないよう上端まで開けた切り欠きとしている。

```bash
.venv/bin/python examples/electronics_enclosure.py --output .work/electronics-enclosure
.venv/bin/python scripts/render-example.py --example electronics_enclosure --output docs/assets/electronics-enclosure.svg
```

![開放筐体の最終形状と基板確保領域](assets/electronics-enclosure.svg)

`tests/test_e2e.py` はこの作例を子プロセスで実行し、出力 4 ファイルとダイジェスト一致、必須ルール全件合格、STEP 再読込の寸法・体積一致、開口・スリット位置の空間確認、既存ディレクトリへの上書き拒否を検証する。

### その他の実用作例

| ファイル | 内容 |
| --- | --- |
| `examples/pi4_enclosure.py` | Raspberry Pi 4 用の 2 部品筐体（正常版・5 欠陥版）。50° 傾斜 FDM、光造形・切削・射出成形の比較案、背面スナップフィット、定常熱解析 |
| `examples/uno_r4_enclosure.py` | 90° 回転した Arduino UNO R4 WiFi 用の 1.8 mm 薄肉筐体。M3 熱圧入インサート、座ぐりネジ、底面 45° 面取り、壁要素による熱解析 |
| `examples/bracket_analysis.py` | 内角を丸めた L 字金具の線形弾性解析（八分木局所細分） |
| `examples/desk_organizer.py` | 42 mm ピッチ 2×1 ベースプレート、小物ビン、工具スタンド。転倒安定性、固有振動数、5G 加速度荷重の検証 |
| `examples/smart_actuator_case.py` | サービスハッチの回転ヒンジ可動域、ストラップ穴強度、モータ発熱・共振回避・熱連成公差、造形実現性の統合検証 |

## Python API の使い方

### 基本形状・丸み・面取り・配置ヘルパー

全座標は mm である。`Feature(operation="cut")` はすべての `add` を結合した後に差し引く。

```python
from typedsolid import Box, Feature, Model, Part, hole
from typedsolid.cadquery import export

model = Model(parts=(Part("plate", (
    Feature("base", Box((0, 0, 0), (40, 30, 2)), role="base"),
    hole("bore", "z", (20, 15), 3.0, (-1, 3)),
)),))
print(model.preflight())
export(model, ".work/plate")
```

主な構築ヘルパー:

- **基本要素**: `hole`（`cut` 円柱）、`boss`（`add` 円柱）、`inner_fillet` / `round_edge`（`Fillet`）、`inner_chamfer` / `bevel_edge`（`Chamfer`）。`toward` は内角では辺から空間へ、凸辺では辺から材料内側へ向かう 2 方向を軸順で指定する。
- **変換・配列**: `Placement`（24 通りの軸平行剛体変換）、`mirror_features`、`linear_pattern`。
- **筐体・収納・機構**: `box_shell`、`mating_lip`、`vent_slits`、`standoff_gussets`、`grid_bin`、`grid_baseplate`、`tool_slots`、`cable_comb`、`hinge_joint`、`slider_joint`、`strap_hole`、`motor_mount`。

### 分解手順・掃引・キープアウト

分解手順は組立完了状態から順に `Assembly` へ記述する。`Move("plus_z")` は残存部品の外まで、数値指定はその距離だけ移動する。

```python
from typedsolid import Assembly, Box, Clearance, Cylinder, Keepout, Model, Move, Step, Sweep

pcb = Keepout("pcb", Box((8, 8, 4), (32, 32, 10)), Clearance(default=0.5, minus_z=0.0), attached_to="tray")
assembly = Assembly(
    steps=(Step("open_lid", ("lid",), (Move("minus_x", 4.0), Move("plus_z"))),),
    fit_clearance_mm=0.2,
)
sweeps = (
    Sweep("usb_plug", "minus_x", shape=Box((42, 11, 6), (55, 19, 9)), distance_mm=10.0),
    Sweep("driver", "plus_z", shape=Cylinder("z", (10, 15), 1.5, (8, 12)), after_step="open_lid"),
    Sweep("pcb_out", "plus_z", keepout="pcb", after_step="open_lid"),
)
```

`Keepout` は分解の障害物となり、`attached_to` を指定するとその部品と一緒に動く。`Keepout(access=("plus_z",))` は組立完了状態で外まで抜く `Sweep` の省略形である。

### ネジ固定・プロファイル・スナップフィット・コネクタ開口

ネジ固定は `screw_fixing` で構築する。寸法と出典は利用者が与える。

```python
from typedsolid import Box, Feature, Model, Part, Release, ScrewSpec, screw_fixing

m2 = ScrewSpec("m2x8_tapping", "手持ちのネジの実測", length_mm=8.0, major_mm=2.0,
               head_mm=3.8, through_mm=2.4, driver_mm=3.0, pilot_mm=1.6)
corner = screw_fixing(
    "corner_a", m2, base="tray", clamp=("lid",), direction="minus_z", center=(6.0, 6.0),
    seat_mm=12.0, joint_mm=10.0, boss_diameter_mm=6.0, boss_from_mm=0.0,
    tip_clearance_mm=1.0, min_engagement_mm=4.0, min_boss_wall_mm=1.5,
    release=Release(),
)
tray = Part("tray", (Feature("floor", Box((0, 0, 0), (40, 30, 2))),) + corner.base_features)
lid = Part("lid", (Feature("panel", Box((0, 0, 10), (40, 30, 12))),) + corner.clamp_features)
model = Model(parts=(tray, lid), sweeps=(corner.sweep,), fasteners=(corner.fastener,))
```

- 熱圧入インサートは `insert=InsertSpec(name, source, hole_mm, length_mm)` を渡す。
- 座ぐり穴は `seat_mm` を座ぐり底面とし、`counterbore_mm`（`>= screw.head_mm`）と `counterbore_from_mm`（外表面座標）を指定する。
- 基板をネジで締める場合は `clamp_keepouts=("pcb",)` を指定する。仕様詳細は [設計（ネジ固定の検査）](design.md#ネジ固定の検査) を参照する。

材料・印刷機・設計値をまとめる場合は `Profile` を使う。

```python
from typedsolid import Material, Printer, Profile

profile = Profile(
    material=Material("pla_a", "PLA lot A", "社内の曲げ試験記録", allowable_strain=0.02),
    printer=Printer("printer_a", nozzle_mm=0.4, layer_mm=0.2, fit_clearance_mm=0.2),
    min_wall_mm=1.6, min_neck_mm=2.0, min_feature_mm=0.8,
    overhang_angle_deg=45.0, bridge_max_mm=5.0, build_direction="plus_z",
)
```

スナップフィットは `snap_fit`、コネクタ開口は `connector_opening`、基板寸法は `board` を使う。詳細は [設計（スナップフィットの検査）](design.md#スナップフィットの検査)、[設計（コネクタ開口の検査）](design.md#コネクタ開口の検査)、[部品カタログ](catalog.md) を参照する。

```python
from typedsolid import Chamfer, Feature, PlugSource, board, connector_opening, snap_fit

clip = snap_fit(
    "clip_right", part="lid", mate="tray", step="open_lid", root=(35.25, 10.0, 30.0),
    length_direction="minus_z", deflection="minus_x", length_mm=20.0, thickness_mm=1.5,
    width_mm=10.0, hook_mm=1.0, hook_length_mm=2.0,
    # フック下面の差し込み側の斜面。フックと一緒にたわむ。
    hook_features=(Feature("clip_right_ramp", Chamfer("y", (36.0, 10.0), (1.0, 1.0), (5.0, 15.0), ("plus_x", "minus_z"))),),
)

pi = board("raspberry_pi_4_model_b")
origin = (3.0, 4.0, 5.0)
front = pi.edge_position("minus_y", origin)
power = connector_opening(
    "power", part="case", direction="minus_y",
    center=pi.connector_center("usb_c_power", origin, z_mm=8.2),
    plug_mm=(12.4, 6.6), plug_span=(front - 3.0, front + 6.0),
    wall_span=(front - 4.5, front - 1.5), clearance_mm=0.4,
    source=PlugSource("measured", "USB-C cable in use, caliper, overmold max"),
)
```

### 製造案（FDM・光造形・切削・射出成形）

部品ごとに複数の `ManufacturingPlan` を並べて比較でき、採用案を `adopted` で指定する。出力可否は採用案のみで決まる。仕様詳細は [設計（製造案）](design.md#製造案) を参照する。

```python
from typedsolid import Fdm, ManufacturingPlan, Milling, Molding, Orientation, Part, Resin

fdm = ManufacturingPlan("fdm_tilted", Fdm(bridge_max_mm=15.0), "実機検証値",
                        orientation=Orientation("minus_z", turn_deg=180.0, tilt_deg=50.0))
resin = ManufacturingPlan("resin", Resin(min_wall_mm=1.2, overhang_angle_deg=30.0,
                                         bridge_max_mm=15.0, min_drain_mm=3.0), "樹脂推奨値")
milling = ManufacturingPlan("milling", Milling(min_wall_mm=1.2, tool_diameter_mm=3.0, tool_length_mm=30.0,
                                               additional_setups=(Orientation("minus_y"), Orientation("plus_x"))),
                            "使用工具寸法")
molding = ManufacturingPlan("molding", Molding(min_wall_mm=1.2, max_wall_mm=3.0), "成形指針")
part = Part("case", features, manufacturing=(fdm, resin, milling, molding), adopted="fdm_tilted")
```

### 物理解析ケース

`Model.analyses` に `StructuralCase`、`ThermalCase`、`ModalCase`、`StabilityCase` を宣言し、参照する材料に必要な定数を与える。格子間隔は `voxel_mm`（省略時は `Policy.voxel_mm`）で、2 倍・4 倍格子との 3 段収束で判定する。詳細は [設計（解析）](design.md#解析) を参照する。

```python
from typedsolid import (
    Analyses, Box, Convection, Elastic, Force, HeatInput, Material, StructuralCase, Surface, ThermalCase,
)

material = Material(
    "pla", "example PLA", "datasheet rev. and test record",
    elastic=Elastic(youngs_modulus_mpa=3500.0, poisson_ratio=0.35),
    allowable_stress_mpa=40.0, interlayer_allowable_stress_mpa=15.0, thermal_conductivity_w_per_mk=0.13,
)
analyses = Analyses(
    structural=(StructuralCase(
        "bracket_load", "bracket", supports=(Box((-1, -1, -1), (0.1, 31, 11)),),
        forces=(Force(Box((59.9, -1, -1), (61, 31, 11)), (0.0, 0.0, -20.0)),),
        safety_factor=2.0, max_deflection_mm=0.5,
    ),),
    thermal=(ThermalCase(
        "regulator", "bracket", max_temperature_c=60.0,
        heat_inputs=(HeatInput(Box((20, -1, 9.9), (30, 31, 11)), 0.5),),
        convection=(Convection(Surface(), 10.0, 30.0),),
    ),),
)
```

## 外部形状（STL / STEP）の検査

IR で記述していない既存の STL や STEP にも最終形状ルールを適用できる。閉じていないメッシュは評価せず拒否する。

```bash
.venv/bin/typedsolid external path/to/case.stl
.venv/bin/typedsolid external path/to/case.step --min-wall-mm 1.0 --build-direction plus_y --json
.venv/bin/typedsolid external path/to/case.stl --process resin --min-wall-mm 1.2 \
    --overhang-angle-deg 30 --bridge-max-mm 5 --min-drain-mm 3.0
.venv/bin/typedsolid external path/to/case.stl --process milling --min-wall-mm 1.2 \
    --tool-diameter-mm 3 --tool-length-mm 30 --setup minus_y --setup plus_x
.venv/bin/typedsolid external path/to/case.stl --process molding --min-wall-mm 1.2 --max-wall-mm 3
```

| `--process` | オプション |
| --- | --- |
| `fdm` | `--min-wall-mm`, `--overhang-angle-deg`, `--bridge-max-mm`（省略時は `Fdm()` 既定値） |
| `resin` | `--min-wall-mm`, `--overhang-angle-deg`, `--bridge-max-mm`, `--min-drain-mm`（すべて必須） |
| `milling` | `--min-wall-mm`, `--tool-diameter-mm`, `--tool-length-mm`（必須）、`--setup`（任意） |
| `molding` | `--min-wall-mm`, `--max-wall-mm`（すべて必須） |

終了コードは全件合格が 0、不合格ありが 1、不合格なしで `not_evaluated` のみ（射出成形の抜き勾配など）が 3 である。`--figures DIR` を付けると断面図と `viewer.html` を出力する。詳細は [設計（外部形状への適用）](design.md#外部形状への適用) と [既存ケースとの比較](comparison.md) を参照する。

## 図と 3D ビューア

### 断面図と投影図

`export` は `figures/` に断面図 SVG、`figures/projection/` に投影図 SVG を出力する。出力が拒否された場合は指定ディレクトリを作成せず、`<出力先>.rejected/` にレポートと図のみを残す。

```bash
.venv/bin/python scripts/render-figures.py --output .work/figures
.venv/bin/python scripts/render-projections.py --output .work/projections
```

### 3D ビューアとライブ監視サーバ

- 単体 HTML 出力: `typedsolid view <target> -o .work/viewer.html`（検査落ちモデルでも出力可能）
- ライブ監視 GUI: `typedsolid serve <target> --port 8765 --watch`（保存時に自動再ビルドし、カメラ姿勢・断面位置を保持してリロード）
- キーボード操作: `1`〜`4`（視点プリセット）、`x`/`y`/`z`（断面切替）、`r`（視点リセット）、`/`（チェック検索）

描画検証は Docker 上の固定版 Chromium（`--network none`）で行う。

```bash
make viewer-check
.venv/bin/python scripts/check-viewer.py --chromium /path/to/chromium
```

## ドキュメントサイトとオンラインデモの生成

`scripts/build-site.py` は追加の外部パッケージを使わず（Python 標準ライブラリと本リポジトリの `typedsolid` のみ）、ドキュメントの静的 HTML と作例のインタラクティブ 3D ビューアを一括生成する。

```bash
make site
# または出力先を指定して実行
.venv/bin/python scripts/build-site.py --output .work/site --cache-dir .work/cache
# 3D デモ生成を省略してドキュメント HTML だけ確認する場合
.venv/bin/python scripts/build-site.py --output .work/site --skip-demos
```

生成物（`.work/site/`）の構成:

- `index.html`: トップページ（概要・オンライン 3D デモ一覧・ドキュメント一覧）
- `docs/*.html` および `docs/assets/**`: 各 Markdown ドキュメントの HTML 版と図表
- `demos/<name>.html`: 各作例の単体 WebGL 3D ビューア

GitHub Actions ワークフロー（`.github/workflows/pages.yml`）は `main` への push および手動実行（`workflow_dispatch`）で同じスクリプトを実行し、GitHub Pages へデプロイする。初回利用時はリポジトリ設定の **Settings → Pages → Source** で **GitHub Actions** を選択しておく必要がある。

## 打ち切り・キャッシュ・スライサー突合

`export` は既定で子プロセスにバックエンドを隔離し、`timeout_s`（既定 600 秒）超過で `WorkerTimeout` を送出する。`cache_dir` を指定すると部品ごとの形状とボクセル評価を再利用でき、コードやカーネル版が変わるとキャッシュキーが自動で更新される。

```python
import sys
from typedsolid.cadquery import export

export(model, ".work/out", timeout_s=120, cache_dir=".work/cache",
       progress=lambda stage: print(stage, file=sys.stderr))
```

デバッガやモックテストで同一プロセス実行したい場合は `export(..., isolated=False)` を使う。

`support_free` は幾何近似であるため、実機印刷前には出力 STL をスライサーへ読み込み、採用製造案の `up` を `+Z` に合わせた姿勢でサポート生成結果を突合する。

## 依存更新と CI 方針

依存更新時は [依存調査](dependencies.md) を実施し、承認後に公開から 7 日以上経過した日付を cutoff として lock を更新する。

```bash
uv pip compile --no-config --exclude-newer <YYYY-MM-DD> --generate-hashes --only-binary :all: requirements-dev.in -o requirements-dev.lock
make audit
make check
```

CI（`.github/workflows/ci.yml`）の構成:

- **PR（`core` ジョブ）**: Rust の fmt・clippy・単体テスト、3D ビューア JS テスト（`node:test`）、断面図の再生成差分照合（CadQuery 不要）。
- **`main` 反映・手動実行（`integration` ジョブ）**: CadQuery を含む全統合テスト、投影図の再生成差分照合、Docker 内 Chromium による 3D ビューア撮影検査。
- **公開（`.github/workflows/pages.yml`）**: `main` 反映・手動実行時にドキュメントサイトとオンライン 3D デモをビルドして GitHub Pages へ公開。

`.work/`、`.venv/`、`target/` は Git 管理外である。
