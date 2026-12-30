# 部品カタログ

筐体設計で必要となる基板の外形、取付穴、部品高さについて、公式資料が寸法線として明示している値だけを登録し、すべての項目に出典を添えている。実測の都度入力や非公式モデルからの転記による根拠欠落を防ぐことが目的である。

## 座標系と姿勢配置

基板座標系は PCB 外形の左下角を原点とし、長辺を `+X`、短辺を `+Y`、PCB 下面を `z = 0`、部品面を `+Z` とする。モデルへの配置時は直角回転（`turn_deg = 0, 90, 180, 270`）と裏返し（`upside_down = True`）を指定でき、形状と開口を軸平行のまま維持する。

- XY 平面では、回転・裏返し後の基板外接直方体の最小隅 `(xmin, ymin)` が `(origin[0], origin[1])` に揃う。回転後の外形寸法は `board.size_xy(turn_deg)` で取得できる。
- Z 方向では、PCB 基準面（`z_local = 0`）が `origin[2]` に揃う。`upside_down=False` では `[z0, z0 + height]`、`upside_down=True`（天板裏への吊り下げ等）では `[z0 - height, z0]` を占める。
- `mount_centers`、`bosses`、`pilot_holes`、`envelope`、`keepout`、`edge_position`、`connector_center` に同じ `turn_deg` / `upside_down` を渡すと座標が一貫して変換される。回転後のコネクタ抜き出し方向は `board.connector_direction(id, turn_deg=..., upside_down=...)` で得られる。
- CLI からは `typedsolid catalog` で登録基板一覧、`typedsolid catalog <id> [--json]` で寸法・穴座標・コネクタ位置・出典を確認できる。

## 登録済みの基板

| id | 基板 | 外形 [mm] | PCB 板厚 [mm] | 取付穴 | 全高 [mm] |
| --- | --- | --- | --- | --- | --- |
| `raspberry_pi_pico` | Raspberry Pi Pico | 51 × 21 | 1.0 | φ2.1 × 4（47 × 11.4 ピッチ） | 記載なし |
| `raspberry_pi_pico_w` | Raspberry Pi Pico W | 51 × 21 | 1.0 | φ2.1 × 4（47 × 11.4 ピッチ） | 記載なし |
| `raspberry_pi_pico_2` | Raspberry Pi Pico 2 | 51 × 21 | 1.0 | φ2.1 × 4（47 × 11.4 ピッチ） | 記載なし |
| `raspberry_pi_pico_2_w` | Raspberry Pi Pico 2 W | 51 × 21 | 1.0 | φ2.1 × 4（47 × 11.4 ピッチ） | 記載なし |
| `raspberry_pi_zero_2_w` | Raspberry Pi Zero 2 W | 65 × 30 | 記載なし | 径記載なし × 4（58 × 23 ピッチ） | 記載なし |
| `raspberry_pi_3_model_b_plus` | Raspberry Pi 3 Model B+ | 85 × 56 | 記載なし | φ2.75 × 4（58 × 49 ピッチ） | 記載なし |
| `raspberry_pi_4_model_b` | Raspberry Pi 4 Model B | 85 × 56 | 記載なし | φ2.7 × 4（58 × 49 ピッチ） | 記載なし |
| `raspberry_pi_5` | Raspberry Pi 5 | 85 × 56 | 記載なし | φ2.7 × 4（58 × 49 ピッチ） | 記載なし |
| `arduino_uno_r4_minima` | Arduino UNO R4 Minima | 68.58 × 53.34 | 1.0 | φ3.2 × 4（非対称） | 8.5 |
| `arduino_uno_r4_wifi` | Arduino UNO R4 WiFi | 68.58 × 53.34 | 1.0 | φ3.2 × 4（非対称） | 8.5 |
| `arduino_nano_every` | Arduino Nano Every | 43.18 × 17.78 | 記載なし | φ1.65 × 4（40.64 × 15.24 ピッチ） | 記載なし |
| `arduino_nano_33_iot` | Arduino Nano 33 IoT | 43.16 × 17.77 | 記載なし | φ1.66 × 4（40.64 × 15.24 ピッチ） | 記載なし |
| `arduino_mkr_wan_1310` | Arduino MKR WAN 1310 | 67.7 × 25 | 記載なし | 径記載なし × 4（57 × 20.5 ピッチ） | 記載なし |

全高は PCB 下面から最も高い部品頂点までを指す。

### 取付穴中心座標

Pico 系は外形中心に対して対称、Raspberry Pi 3B+/4/5 は短辺方向のみ対称、UNO R4 は両方向とも非対称である。Nano Every、Nano 33 IoT、MKR WAN 1310 は 1 穴の端からの距離と穴間ピッチから座標が定まる。

| id | 取付穴中心 (x, y) [mm] |
| --- | --- |
| `raspberry_pi_pico`, `raspberry_pi_pico_w`, `raspberry_pi_pico_2`, `raspberry_pi_pico_2_w` | (2.0, 4.8), (2.0, 16.2), (49.0, 4.8), (49.0, 16.2) |
| `raspberry_pi_zero_2_w` | (3.5, 3.5), (3.5, 26.5), (61.5, 3.5), (61.5, 26.5) |
| `raspberry_pi_3_model_b_plus`, `raspberry_pi_4_model_b`, `raspberry_pi_5` | (3.5, 3.5), (3.5, 52.5), (61.5, 3.5), (61.5, 52.5) |
| `arduino_uno_r4_minima`, `arduino_uno_r4_wifi` | (13.97, 2.54), (15.24, 50.8), (66.04, 7.62), (66.04, 35.56) |
| `arduino_nano_every` | (1.27, 1.27), (1.27, 16.51), (41.91, 1.27), (41.91, 16.51) |
| `arduino_nano_33_iot` | (1.26, 1.27), (1.26, 16.51), (41.9, 1.27), (41.9, 16.51) |
| `arduino_mkr_wan_1310` | (2.25, 2.25), (2.25, 22.75), (59.25, 2.25), (59.25, 22.75) |

## 出典

| id | 資料 | 版 | 参照箇所 |
| --- | --- | --- | --- |
| `raspberry_pi_pico` | [Raspberry Pi Pico Datasheet](https://datasheets.raspberrypi.com/pico/pico-datasheet.pdf) | Release 21 (build date 03/07/2026) | 2. Mechanical specification / Figure 3 |
| `raspberry_pi_pico_w` | [Raspberry Pi Pico W Datasheet](https://datasheets.raspberrypi.com/picow/pico-w-datasheet.pdf) | Release 7 (build date 03/07/2026) | 2. Mechanical specification / Figure 3 |
| `raspberry_pi_pico_2` | [Raspberry Pi Pico 2 Datasheet](https://datasheets.raspberrypi.com/pico/pico-2-datasheet.pdf) | Release 5 (build date 03/07/2026) | 3. Mechanical specification / Figure 3 |
| `raspberry_pi_pico_2_w` | [Raspberry Pi Pico 2 W Datasheet](https://datasheets.raspberrypi.com/picow/pico-2-w-datasheet.pdf) | Release 2 (build date 03/07/2026) | 3. Mechanical specification / Figure 3 |
| `raspberry_pi_zero_2_w` | [Raspberry Pi Zero 2 W mechanical drawing](https://datasheets.raspberrypi.com/rpizero2/raspberry-pi-zero-2-w-mechanical-drawing.pdf) | RP-008358-DS-1 (2026-09-28 取得) | 平面図 |
| `raspberry_pi_3_model_b_plus` | [Raspberry Pi 3 Model B+ mechanical drawing](https://datasheets.raspberrypi.com/rpi3/raspberry-pi-3-b-plus-mechanical-drawing.pdf) | RP-008337-DS-2 (2026-09-28 取得) | 平面図 |
| `raspberry_pi_4_model_b` | [Raspberry Pi 4 Model B mechanical drawing](https://datasheets.raspberrypi.com/rpi4/raspberry-pi-4-mechanical-drawing.pdf) | RP-008343-DS-1 (2026-09-28 取得) | 平面図 |
| `raspberry_pi_5` | [Raspberry Pi 5 mechanical drawing](https://datasheets.raspberrypi.com/rpi5/raspberry-pi-5-mechanical-drawing.pdf) | 版の記載なし (2026-09-18 取得) | 平面図 (Scale 1:1 @A4) |
| `arduino_uno_r4_minima` | [Arduino UNO R4 Minima Datasheet](https://docs.arduino.cc/resources/datasheets/ABX00080-datasheet.pdf) | Modified 15/09/2026 | 11 Mounting Holes And Board Outline |
| `arduino_uno_r4_wifi` | [Arduino UNO R4 WiFi Datasheet](https://docs.arduino.cc/resources/datasheets/ABX00087-datasheet.pdf) | Modified 22/09/2026 | 13 Mounting Holes And Board Outline |
| `arduino_nano_every` | [Arduino Nano Every Datasheet](https://docs.arduino.cc/resources/datasheets/ABX00028-datasheet.pdf) | Modified 22/09/2026 | 7.1 Board Outline and Mounting Holes |
| `arduino_nano_33_iot` | [Arduino Nano 33 IoT Datasheet](https://docs.arduino.cc/resources/datasheets/ABX00027-datasheet.pdf) | Modified 22/09/2026 | 6.1 Board Outline and Mounting Holes |
| `arduino_mkr_wan_1310` | [Arduino MKR WAN 1310 Datasheet](https://docs.arduino.cc/resources/datasheets/ABX00029-datasheet.pdf) | Modified 22/09/2026 | 4.1 Board Outline / 4.2 Mounting Holes |

資料ごとの注意点:

- **Raspberry Pi 機械図**: 版記載がないため、転送先の文書番号（`RP-008343-DS-1` 等）と取得日を記している。Pi 5 の図は「寸法は参考値であり製造データに使用しない」と明記しているため、筐体側のクリアランスは利用者が決定する。
- **UNO R4 WiFi**: 外形図は UNO R4 Minima の資料と同一画像であり、全高 8.5 mm もこの図による。
- **Nano 33 IoT**: 6.1 節は `R0.83mm`、6.2 節は `4x Ø1.65mm` と不一致があるため、取付穴の節である 6.1 節の値を採用している。
- **Raspberry Pi 3B+/4**: 部品ごとの `Z=` / `Z-Height=` は基準面が明示されないため全高として採用していない。

## 未登録の基板

資料を確認したうえで登録条件を満たさなかった基板は以下のとおり。

| 基板 | 未登録の理由 |
| --- | --- |
| Arduino UNO R3 | 外形図が外形寸法と左下穴の X 座標を寸法化していない |
| Arduino Nano | 穴間ピッチのみで端からの距離がなく、図もラスタ画像のためベクタ照合できない |
| Arduino Nano R4 | 左下 1 穴のみ寸法化されており、本文と仕様表の外形も一致しない |
| Arduino Nano 33 BLE Rev2 | 外形端から穴までの距離が記載されていない |
| Arduino MKR WiFi 1010 | 右上 1 穴のみ寸法化されており、図上で左右対称とみなせない |
| Arduino Nano ESP32 | 寸法図の文字がすべて輪郭化 SVG で開発環境のツールから読み取れない |
| Espressif DevKit / Sipeed Tang Nano | 配布元（`dl.espressif.com`, `dl.sipeed.com`）へ検証環境のネットワーク制限で到達できない |
| Seeed XIAO | 公式寸法資料が DXF の形状データのみで寸法線がない |

## 記載のない値の扱い

資料に寸法線がない値は `None` とし、推定で埋めない。`height()` と `envelope()` は全高が `None` の基板では呼び出し側に値の指定を求める。

```python
board("raspberry_pi_5").height()          # ValueError: 出典が全高を与えていない
board("raspberry_pi_5").height(20.0)      # 20.0
```

取付穴径が `None` の基板（Zero 2 W、MKR WAN 1310）でも、`bosses` と `pilot_holes` は径を呼び出し側が指定するためそのまま利用できる。

## コネクタ位置

資料がコネクタ中心の辺上位置を寸法線で与え、対応が一意に読める項目のみ `Board.connectors` に登録している。`edge` は辺の外向き法線、`offset_mm` は辺に沿った中心座標（`edge` が Y 方向なら X、X 方向なら Y）を表す。

| id | コネクタ | edge | offset_mm |
| --- | --- | --- | --- |
| `raspberry_pi_4_model_b` | `usb_c_power`, `micro_hdmi_0`, `micro_hdmi_1` | `minus_y` | 11.2, 26.0, 39.5 |
| `raspberry_pi_4_model_b` | `usb_a_0`, `usb_a_1`, `ethernet` | `plus_x` | 9.0, 27.0, 45.75 |
| `raspberry_pi_3_model_b_plus` | `micro_usb_power`, `hdmi`, `audio` | `minus_y` | 10.6, 32.0, 53.5 |
| `raspberry_pi_3_model_b_plus` | `usb_a_0`, `usb_a_1` | `plus_x` | 29.0, 47.0 |
| `raspberry_pi_zero_2_w` | `mini_hdmi`, `micro_usb_data`, `micro_usb_power` | `minus_y` | 12.4, 41.4, 54.0 |

未登録のコネクタ:

- **Pi 4 の音声端子**: 下辺の 7.5 と 11.5 の寸法がいずれの部品を指すか一意に読めない。
- **Pi 3B+ の Ethernet**: 右辺の 10.25 と 11.5 が近接しており中心を判別できない。
- **Pi 5 / Arduino 各基板**: コネクタ位置は未登録。

高さ方向の中心は資料に記載がないため `connector_center` で呼び出し側が指定する。また、プラグ外形寸法は規格書の利用許諾上の理由からカタログに含めず、`connector_opening` へ出典とともに渡す（[設計（コネクタ開口の検査）](design.md#コネクタ開口の検査)）。

## 使用例

```python
from typedsolid import Box, Clearance, Feature, Model, Part, board
from typedsolid.cadquery import export

shell = (Feature("floor", Box((0, 0, 0), (60, 40, 2)), "base"),)

pico = board("raspberry_pi_pico_2")
origin = (4.5, 9.5, 4.0)

pads = pico.bosses((0.0, 4.0), 5.0, origin)
screws = pico.pilot_holes((-1.0, 4.0), 1.6, origin)
keepout = pico.keepout(
    "pcb", origin,
    height_mm=5.0,
    clearance=Clearance(default=0.5, minus_z=0.0),
    access=("plus_z",),
)

model = Model(parts=(Part("tray", shell + pads + screws),), keepouts=(keepout,))
export(model, ".work/tray")
```

同一基板を複数配置する場合は `bosses` と `pilot_holes` に異なる `prefix` を指定する。

## カタログへの追加手順

1. 公式資料を取得し、外形・PCB 板厚・取付穴径と座標・全高を寸法線から読み取る。
2. 目視に依存する場合は `pdftocairo -svg` で変換したベクタ座標を `scripts/drawing-circles.py` で抽出し、既知の基準寸法（2.54 mm ピンピッチ等）から縮尺を求めて照合する。ラスタ画像のみの資料では、全穴位置が寸法線から一意に定まる基板のみ登録する。

```bash
nix develop -c pdftocairo -svg -f 7 -l 7 pico-w-datasheet.pdf .work/pico-w.svg
python scripts/drawing-circles.py .work/pico-w.svg --mm-per-unit 0.20594 \
    --min-diameter 1.5 --max-diameter 3
```

3. `python/typedsolid/catalog.py` にエントリを追加し、`Source` に資料名・URL・版（なければ取得日）・参照箇所を記す。
4. `tests/test_catalog.py` に外形・穴座標の検証テストを追加する。
5. 資料に記載のない値は `None` のままとし、本ドキュメントの表に「記載なし」と記す。
