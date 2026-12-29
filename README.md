# TypedSolid

意味情報と設計・製造ルールを持つプログラマブルなソリッドモデリング基盤です。Rust coreが意味付き中間表現 (IR v16) とルール・解析の判定を担い、Python APIとCadQuery/OCCT backendからB-Rep・STL/STEP・検査図表・3D viewerを生成します。

軸平行のbox、円柱、辺の丸み (`Fillet`)、辺の面取り (`Chamfer`: 45°支持面やgusset、外辺面取り) をOCCTの面番号・辺選択に依存せず組み立て、24通りの軸平行剛体変換 (`Placement`)・鏡映反転・配列複製、軸平行な直線まわりの任意角の回転 (`tilt_feature`)、高水準の筐体構築helper (`box_shell`、`mating_lip`、`vent_slits`、`standoff_gussets`)、整理・収納モジュールhelper (`grid_bin`、`grid_baseplate`、`tool_slots`、`cable_comb`)、および可動機構・ストラップ・モータ実装helper (`hinge_joint`、`slider_joint`、`strap_hole`、`motor_mount`) を利用できます。最終solid数、基板・工具用keepout、掃引アクセス、部品間干渉、分解経路に加え、回転ヒンジ・並進スライダの全可動域にわたる途中噛み込み・動作隙間・軸受係合 (`mechanism_motion`) と、ストラップ穴の貫通径・引きちぎれ・層間剥離 (`strap_strength`) を検証します。IRから直接rasterizeしたvoxel上では製造法別 (FDM、光造形、3軸切削、2枚型射出成形) の最終肉厚・接続部断面・閉空洞・サポート要否・過大サポート体積比・除去不能な閉塞サポート・初層密着面積 (`print_feasibility`)・排出路・工具到達・undercut等を検査し、`typedsolid orient` (`recommend_part_orientations` / `apply_recommended_orientations`) により造形シミュレーションに基づく最適製造姿勢の選択と形状修正提案を行えます。ネジ固定 (セルフタップ、熱圧入インサート、座ぐり穴を含む頭ポケット干渉) とsnap fit (矩形断面の片持ち梁)、コネクタ開口の整合も実形状と照合します。公式datasheetの寸法線に基づく13基板の部品catalogは直角回転と裏返し配置に対応します。物理シミュレーションとして、線形弾性 (表面荷重に加え自重・加速度G荷重と定常温度場からの熱膨張・熱応力・熱反りの連成に対応)、定常熱伝導、固有振動数とモータ加振高調波の共振離調 (`ModalCase`: 整合質量行列と逆反復法による最低次固有振動数、加振周波数帯回避、3Dモード形状分布)、製造寸法公差と定常熱伝導FEM昇温による熱膨張差の重ね合わせ検証 (`ToleranceFit` / `dimensional_tolerance`: 最悪条件およびRSS隙間)、ならびに収納物の質量を含む重心・接地凸包・静的転倒角 (`StabilityCase`) を、薄肉壁要素 (`BoxMesh`)・八分木細分・代数的マルチグリッドを組み合わせた自作voxel解析器で3段の格子収束を確認して判定します。収束しない量と拘束・荷重近傍の応力は合格に変えず未評価として残します。統合CLI (`typedsolid lint / inspect / orient / schema / preflight / check / view / serve / export / catalog / cache / external`)、CAD固有の高速静的Linter (`TS000`〜`TS013`)、IR v16 JSON Schema、およびファイル監視付きのローカル3D Web Viewer GUIを備えています。

- [設計と検査範囲](docs/design.md)
- [Agent生成フローと言語エコシステム](docs/agent-workflow.md)
- [部品catalog](docs/catalog.md)
- [既存ケースとの比較](docs/comparison.md)
- [セットアップ・CLI・作例・テスト](docs/development.md)
- [開放筐体の作例とE2E test](docs/development.md#開放筐体の作例)
- [ロードマップ](docs/roadmap.md)
- [依存調査と固定方針](docs/dependencies.md)

Linux x86_64 / CPython 3.12を検証対象とします。評価結果は宣言したルールの検査記録であり、印刷可能性や構造安全の認証ではありません。Apache-2.0 license。
