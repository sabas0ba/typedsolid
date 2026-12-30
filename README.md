# TypedSolid

設計意図と製造ルールをモデルに含めて検証できる、プログラマブルなソリッドモデリング基盤です。  
Rust コアが意味付き中間表現（IR v17）と検証・解析を担い、Python API と CadQuery/OCCT バックエンドから B-Rep・STL/STEP・検査図・3D ビューアを出力します。

## 主な特徴

- **トポロジ番号に依存しないモデリング**  
  軸平行の直方体・円柱・丸み（`Fillet`）・面取り（`Chamfer`）を明示座標で組み立てます。OCCT の面番号・辺番号に依存せず、24 通りの軸平行剛体変換、軸平行な直線まわりの任意角の回転（`tilt_feature`）、鏡映、配列複製や筐体・収納・機構向けのヘルパーを備えます。
- **設計・組立・製造ルールの自動検証**  
  最終ソリッド数、基板や工具の確保領域（キープアウト）、掃引アクセス、部品間干渉、分解経路、ネジ固定、スナップフィット、コネクタ開口、可動機構の動作干渉、ストラップ穴強度、熱膨張を含む寸法公差を検査します。
- **製造法別の造形性検査と姿勢最適化**  
  IR から直接生成したボクセル格子上で、FDM・光造形（SLA/MSLA）・3 軸切削・2 枚型射出成形ごとの肉厚、接続部断面、閉空洞、サポート要否、閉塞サポート、初層密着面積、工具到達、アンダーカットなどを検査します。`typedsolid orient` で候補姿勢の比較と推奨姿勢の選択も行えます。
- **内蔵ボクセル FEM による物理解析**  
  外部ソルバやメッシャを使わず、線形弾性（表面荷重・自重・G 荷重・熱弾性連成）、定常熱伝導、固有振動数・共振回避、静的転倒角を 3 段の格子収束判定付きで評価します。未収束の量や拘束・荷重近傍の応力は合格にせず未評価として残します。
- **CLI・静的 Linter・3D ビューア**  
  統合 CLI（`typedsolid`）、CAD 向けの静的 Linter（`TS000`〜`TS013`）、IR v17 JSON Schema、および外部依存なしでブラウザ表示できる単体 HTML の 3D ビューア（ライブ再ビルド対応）を備えます。

## オンラインデモとドキュメント

`main` ブランチへの反映時に、GitHub Actions でドキュメントサイトと作例のインタラクティブ 3D ビューア（WebGL）を GitHub Pages に公開します。

- オンラインドキュメント・3D デモ: <https://sabas0ba.github.io/typedsolid/>
- 公開ワークフロー: [`.github/workflows/pages.yml`](.github/workflows/pages.yml)

ローカルでドキュメントサイトと 3D デモを生成する手順は [開発・実行ガイド](docs/development.md#ドキュメントサイトとオンラインデモの生成) を参照してください。

## クイックスタート

```bash
# 静的 Lint とモデル確認（CadQuery 不要・高速）
.venv/bin/typedsolid lint examples/uno_r4_enclosure.py --strict
.venv/bin/typedsolid preflight examples/uno_r4_enclosure.py

# 全検査・単体 3D ビューア出力・STL/STEP 書き出し
.venv/bin/typedsolid check examples/uno_r4_enclosure.py --cache-dir .work/cache
.venv/bin/typedsolid view examples/uno_r4_enclosure.py -o .work/uno-viewer.html --cache-dir .work/cache
.venv/bin/typedsolid export examples/uno_r4_enclosure.py -o .work/uno-r4 --cache-dir .work/cache
```

環境構築の詳細は [開発・実行ガイド](docs/development.md) を参照してください。

## ドキュメント

| ドキュメント | 内容 |
| --- | --- |
| [設計と検査仕様](docs/design.md) | 責務境界、IR v17、製造案、各検査ルール、3D ビューア、FEM 解析の仕様 |
| [開発・実行ガイド](docs/development.md) | セットアップ、CLI、`make` コマンド、作例、Python API、サイト生成、CI 方針 |
| [エージェント生成フロー](docs/agent-workflow.md) | コーディングエージェント向けの生成・検証手順と静的 Lint 診断コード（`TS000`〜`TS013`） |
| [部品カタログ](docs/catalog.md) | 公式データシートに基づく登録基板 13 種の寸法・座標系・出典 |
| [既存ケースとの比較](docs/comparison.md) | 第三者の既存 STL モデルへ外部形状検査を適用した手順と結果 |
| [開発ロードマップ](docs/roadmap.md) | マイルストーン別の実装状況と未対応範囲 |
| [依存調査と固定方針](docs/dependencies.md) | 依存パッケージ・ツールチェーンの固定版とセキュリティ照合記録 |

## 対象環境と注意事項

- 検証対象は **Linux x86_64 / CPython 3.12** です。
- 評価結果は宣言したルールに対する検査記録であり、実機での印刷可能性や構造安全を認証するものではありません。
- ライセンス: [Apache-2.0](LICENSE)
