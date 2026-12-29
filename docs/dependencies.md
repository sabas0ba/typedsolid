# 依存調査と固定方針

## 初期調査（2026-09-05）

プロジェクト専用環境に導入したロック対象は Rust 21 パッケージ、Python 45 ディストリビューションの計 66 件である。OSV API による版指定照合で該当アドバイザリは 0 件、全版の公開日時は cutoff（2026-08-29）以前であることを確認した。これは未知の脆弱性や配布物の完全な安全性を保証するものではない。

### 直接依存とツールチェーン

| 対象 | 固定版 | 目的・保守・配布の確認 |
| --- | --- | --- |
| Rust | 1.97.1 | Rust 公式リリース（2026-07-16）。公式マニフェストの SHA-256 で各コンポーネントを固定 |
| PyO3 | 0.29.2 | Python ネイティブバインディング（2026-08-05）。複数コントリビュータによる継続開発 |
| serde | 1.0.228 | 型付き IR のシリアライズ（2025-09-27）。保守集中リスクに備え境界を JSON スキーマに限定 |
| serde_json | 1.0.149 | JSON 入出力（2026-01-06）。serde 系と保守体制を共有 |
| maturin | 1.15.0 | Python 拡張ビルド（2026-08-24）。Trusted Publishing と provenance を確認 |
| CadQuery | 2.8.0 | ジオメトリバックエンド（2026-06-21）。Trusted Publishing 未使用のためコアから分離した任意バックエンドとして採用 |
| `actions/checkout` | `v7.0.1` / `3d3c42e5aac5ba805825da76410c181273ba90b1` | GitHub 公式（2026-07-20）。リリースとコミットを照合し `persist-credentials: false` で使用 |
| nixpkgs | `597283ad8aa0b331c788e97c4c262d58877074ef`（nixos-26.05） | NixOS 公式。`flake.lock` に revision と narHash で固定 |
| fenix | `9efa138447c5773995d98d9aafa9eba4982aceab`（2026-09-08） | 開発シェルの Rust ツールチェーン構成（nix-community） |

Python ロック 45 件のうち `maturin` 以外は CadQuery 側の推移依存（OCCT/VTK、数値計算、trame 系など）である。コアのみの利用時に CadQuery をインポートしないテストを設けている。FEM 解析・静的サイト生成・3D ビューアは自作実装とし、外部ソルバや Web フレームワークの依存は追加していない。

Rust の直接外部依存は 3 件（推移含め 21 件）である。

### セキュリティ照合

- PyO3 の [RUSTSEC-2026-0176](https://rustsec.org/advisories/RUSTSEC-2026-0176.html) / [RUSTSEC-2026-0177](https://rustsec.org/advisories/RUSTSEC-2026-0177.html) は 0.29.0 で修正済み、[CVE-2024-9979](https://nvd.nist.gov/vuln/detail/CVE-2024-9979) / [GHSA-6jgw-rgmm-7cv6](https://github.com/advisories/GHSA-6jgw-rgmm-7cv6) は旧版対象であり、採用版には非該当。
- [CadQuery security](https://github.com/CadQuery/cadquery/security) および [maturin security](https://github.com/PyO3/maturin/security) に該当する公開アドバイザリなし（maturin v1.15.0 の `ring` は 0.17.14）。
- 全ロック対象を [OSV API](https://google.github.io/osv.dev/api/) で照合し、照合失敗時は audit コマンドを失敗させる。
- 確認した範囲で直接依存に悪意ある publish やメンテナ侵害の報告は確認されていない（全推移依存のメンテナ権限・2FA 状態まで独立検証したものではない）。

出典: [Rust 1.97.1](https://blog.rust-lang.org/2026/07/16/Rust-1.97.1/)、[PyO3 contributing](https://pyo3.rs/v0.29.2/contributing.html)、[serde](https://github.com/serde-rs/serde)、[maturin](https://pypi.org/project/maturin/1.15.0/)、[CadQuery](https://pypi.org/project/cadquery/2.8.0/)、[actions/checkout v7.0.1](https://github.com/actions/checkout/releases/tag/v7.0.1)。

### 固定と運用方針

- Python は完全版指定・配布ハッシュ付きロックと wheel 限定インストール（`--only-binary :all:`）を用い、sdist のビルドフック実行を防ぐ。
- Rust は `Cargo.lock` のチェックサムで固定する。
- 依存更新は事前承認のうえ手動で行い、公開後 7 日未満の版は採用しない。自動更新は有効化しない。

## M1 開発時の再照合（2026-09-13）

既存の Rust 21 / Python 45 パッケージを変更せず `scripts/audit-dependencies.py` で再照合し、該当アドバイザリ 0 件および cutoff（2026-08-29）適合を確認した。CI の断面図再生成用に `maturin 1.15.0` のみを含む `requirements-figures.lock` を同一条件で作成しており、新規依存は追加していない。

## 3D ビューア検査用の追加（2026-10-07）

3D ビューア本体は JavaScript パッケージを使わず自作 WebGL 1 で実装している。検査用に以下を導入した（npm パッケージは未使用、cutoff: 2026-09-30）。

| 対象 | 固定版 | 目的・確認 |
| --- | --- | --- |
| Node.js | v24.21.0（LTS、2026-09-08 公開） | `node:test` でビューアの純粋関数をテスト。公式 tarball の SHA-256（`fd8e59d5a511510f6a298afb548f18c7d2b1be404d8b4a27d94fbe49f56cb2d6`）とリリース鍵署名を照合 |
| Node.js（Nix） | nixpkgs `nodejs_24` 24.18.0 | 既存 nixpkgs revision のまま開発シェルへ追加（ローカル `node --test` 用途のみ） |
| `debian:trixie-slim` | `trixie-20260918-slim`（`sha256:a99cfc517144bc59b1978475ec53b46ecabec7e43635402ee5b77cc54cd1b20a`） | 撮影用コンテナイメージの基礎（Docker 公式、2026-09-19 公開） |
| `chromium`（Debian） | `154.0.8037.57-1~deb13u1`（snapshot.debian.org `20260929T215738Z`） | 撮影用イメージ内の描画検証。`docker run --network none` でローカル HTML のみを開く前提で固定 |

撮影用イメージは約 1.1 GB であり、CI では `main` 更新時の `integration` ジョブのみでビルドする。

出典: [Node.js releases](https://nodejs.org/dist/index.json)、[v24.21.0 SHASUMS256.txt](https://nodejs.org/dist/v24.21.0/SHASUMS256.txt)、[debian tags](https://hub.docker.com/_/debian/tags)、[snapshot.debian.org chromium](https://snapshot.debian.org/package/chromium/)。

## GitHub Pages 公開ワークフローの追加（2026-12-28）

ドキュメントサイトとオンライン 3D デモの公開（`.github/workflows/pages.yml`）にあたり、静的サイト生成は Python 標準ライブラリのみで実装してパッケージ依存を増やさず、デプロイ用の GitHub 公式アクション 3 件のみを追加した（cutoff: 2026-12-21、すべて公開後 7 日以上経過、コミット SHA で完全固定）。

| 対象 | 固定版 / コミット SHA | 公開日 | 目的 |
| --- | --- | --- | --- |
| `actions/configure-pages` | `v6.0.0` / `45bfe0192ca1faeb007ade9deae92b16b8254a0d` | 2026-03-25 | GitHub Pages ビルド環境の設定 |
| `actions/upload-pages-artifact` | `v5.0.1` / `184611a949513b20f61dfa428290541c8711cfdf` | 2026-12-17 | 生成した静的サイト（`.work/site`）のアーティファクト化 |
| `actions/deploy-pages` | `v5.0.1` / `368f82528645a54fb793d4d04e342629a3f51346` | 2026-09-01 | GitHub Pages へのデプロイ |
