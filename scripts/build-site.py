"""TypedSolid のドキュメントサイトとオンライン 3D デモを生成するスクリプト。

外部の静的サイトジェネレータに依存せず、Python 標準ライブラリだけで
README.md と docs/*.md を静的 HTML に変換し、作例の単体 WebGL 3D ビューアを
demos/ 以下へ出力する。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import html
import os
from pathlib import Path
import re
import shutil
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
REPO_URL = "https://github.com/sabas0ba/typedsolid"


@dataclass(frozen=True)
class DocPage:
    source: Path
    output_rel: str
    nav_title: str


@dataclass(frozen=True)
class DemoSpec:
    slug: str
    target: str
    title: str
    summary: str
    tags: tuple[str, ...]
    initial_fragment: str = ""


DOC_PAGES: tuple[DocPage, ...] = (
    DocPage(ROOT / "docs/design.md", "docs/design.html", "設計と検査仕様"),
    DocPage(ROOT / "docs/development.md", "docs/development.html", "開発・実行ガイド"),
    DocPage(ROOT / "docs/agent-workflow.md", "docs/agent-workflow.html", "エージェント生成フロー"),
    DocPage(ROOT / "docs/catalog.md", "docs/catalog.html", "部品カタログ"),
    DocPage(ROOT / "docs/comparison.md", "docs/comparison.html", "既存ケースとの比較"),
    DocPage(ROOT / "docs/roadmap.md", "docs/roadmap.html", "開発ロードマップ"),
    DocPage(ROOT / "docs/dependencies.md", "docs/dependencies.html", "依存調査と固定方針"),
)

DEMOS: tuple[DemoSpec, ...] = (
    DemoSpec(
        slug="board-tray",
        target="examples/board_tray.py",
        title="Raspberry Pi Pico 2 トレイ",
        summary="部品カタログの寸法に基づく最小作例。支持パッド・下穴・基板確保領域・+Z アクセスを検査する。",
        tags=("最小作例", "部品カタログ", "DFM"),
    ),
    DemoSpec(
        slug="pi4-enclosure",
        target="examples/pi4_enclosure.py:pi4_enclosure",
        title="Raspberry Pi 4 筐体（正常版）",
        summary="50° 傾斜 FDM 造形・背面スナップフィット・コネクタ開口・複数製造案比較・定常熱解析を備えた 2 部品筐体。",
        tags=("2部品筐体", "傾斜FDM", "熱解析"),
    ),
    DemoSpec(
        slug="pi4-enclosure-defects",
        target="examples/pi4_enclosure.py:pi4_enclosure_defects",
        title="Raspberry Pi 4 筐体（欠陥版・温度分布）",
        summary="5 種類の欠陥を同時に入れた検証用モデル。検出箇所のハイライトと底面の温度分布を確認できる。",
        tags=("欠陥可視化", "温度分布", "多製造案"),
        initial_fragment="#field=0",
    ),
    DemoSpec(
        slug="uno-r4-enclosure",
        target="examples/uno_r4_enclosure.py",
        title="Arduino UNO R4 WiFi 筐体",
        summary="90° 回転配置・1.8 mm 薄肉シェル・M3 熱圧入インサート・座ぐりネジ・45° 面取り・壁要素熱解析。",
        tags=("薄肉1.8mm", "座ぐり", "壁要素FEM"),
    ),
    DemoSpec(
        slug="bracket-analysis",
        target="examples/bracket_analysis.py",
        title="L 字ブラケット（応力分布）",
        summary="内角フィレット周辺を八分木で局所細分した線形弾性解析。拘束・荷重近傍の未判定域は斜線で示す。",
        tags=("線形弾性", "八分木細分", "応力分布"),
        initial_fragment="#field=0",
    ),
    DemoSpec(
        slug="desk-organizer",
        target="examples/desk_organizer.py",
        title="デスク・工具オーガナイザ",
        summary="42 mm ピッチのベースプレート、小物ビン、工具スタンド。転倒安定性・固有振動数・5G 加速度荷重を検証。",
        tags=("収納モジュール", "固有振動数", "転倒安定性"),
    ),
    DemoSpec(
        slug="smart-actuator-case",
        target="examples/smart_actuator_case.py",
        title="スマートアクチュエータ筐体",
        summary="回転ヒンジ可動域干渉、ストラップ穴強度、モータ発熱・共振回避、熱連成寸法公差の統合検証。",
        tags=("可動ヒンジ", "共振回避", "熱連成公差"),
    ),
)

SITE_CSS = """
:root {
  --bg: #ffffff;
  --bg-subtle: #f6f8fa;
  --fg: #1f2328;
  --fg-muted: #59636e;
  --border: #d0d7de;
  --accent: #0969da;
  --accent-bg: #ddf4ff;
  --ok-fg: #1a7f37;
  --ok-bg: #dafbe1;
  --fail-fg: #cf222e;
  --fail-bg: #ffebe9;
  --code-bg: #f6f8fa;
  --radius: 8px;
}
@media (prefers-color-scheme: dark) {
  :root {
    --bg: #0d1117;
    --bg-subtle: #161b22;
    --fg: #e6edf3;
    --fg-muted: #8b949e;
    --border: #30363d;
    --accent: #58a6ff;
    --accent-bg: #1f334d;
    --ok-fg: #3fb950;
    --ok-bg: #12261e;
    --fail-fg: #f85149;
    --fail-bg: #321619;
    --code-bg: #161b22;
  }
}
* { box-sizing: border-box; }
body {
  margin: 0;
  font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "Hiragino Sans", "Noto Sans JP", sans-serif;
  line-height: 1.7;
  color: var(--fg);
  background: var(--bg);
}
a { color: var(--accent); text-decoration: none; }
a:hover { text-decoration: underline; }
.topbar {
  position: sticky;
  top: 0;
  z-index: 10;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 1rem;
  padding: 0.75rem 1.5rem;
  border-bottom: 1px solid var(--border);
  background: var(--bg);
}
.brand {
  font-weight: 700;
  font-size: 1.05rem;
  color: var(--fg);
}
.topnav {
  display: flex;
  flex-wrap: wrap;
  gap: 1rem;
  font-size: 0.92rem;
}
.layout {
  display: grid;
  grid-template-columns: 240px minmax(0, 1fr);
  max-width: 1240px;
  margin: 0 auto;
}
.sidebar {
  padding: 1.5rem 1.25rem;
  border-right: 1px solid var(--border);
  font-size: 0.92rem;
}
.sidebar h2 {
  font-size: 0.78rem;
  text-transform: uppercase;
  letter-spacing: 0.06em;
  color: var(--fg-muted);
  margin: 1.25rem 0 0.5rem;
}
.sidebar h2:first-child { margin-top: 0; }
.sidebar ul { list-style: none; padding: 0; margin: 0; }
.sidebar li { margin: 0.25rem 0; }
.sidebar a.active { font-weight: 600; color: var(--fg); }
main {
  padding: 2rem 2.5rem 4rem;
  min-width: 0;
}
h1, h2, h3, h4 {
  line-height: 1.3;
  margin-top: 1.8rem;
  margin-bottom: 0.75rem;
}
h1 { margin-top: 0; font-size: 1.9rem; border-bottom: 1px solid var(--border); padding-bottom: 0.4rem; }
h2 { font-size: 1.35rem; border-bottom: 1px solid var(--border); padding-bottom: 0.25rem; }
h3 { font-size: 1.1rem; }
p { margin: 0.75rem 0; }
ul, ol { padding-left: 1.5rem; margin: 0.6rem 0; }
li { margin: 0.25rem 0; }
code {
  font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
  font-size: 0.88em;
  background: var(--code-bg);
  padding: 0.15em 0.35em;
  border-radius: 4px;
}
pre {
  background: var(--code-bg);
  border: 1px solid var(--border);
  border-radius: var(--radius);
  padding: 0.9rem 1rem;
  overflow-x: auto;
  line-height: 1.5;
}
pre code { background: none; padding: 0; font-size: 0.86rem; }
table {
  width: 100%;
  border-collapse: collapse;
  margin: 1rem 0;
  font-size: 0.92rem;
  display: block;
  overflow-x: auto;
}
th, td {
  border: 1px solid var(--border);
  padding: 0.5rem 0.75rem;
  text-align: left;
  vertical-align: top;
}
th { background: var(--bg-subtle); font-weight: 600; }
img {
  max-width: 100%;
  height: auto;
  border: 1px solid var(--border);
  border-radius: var(--radius);
  background: #ffffff;
}
.hero {
  background: var(--bg-subtle);
  border: 1px solid var(--border);
  border-radius: var(--radius);
  padding: 1.5rem 1.75rem;
  margin-bottom: 2rem;
}
.hero p { margin: 0.5rem 0 0; color: var(--fg-muted); }
.demo-grid {
  display: grid;
  grid-template-columns: repeat(auto-fill, minmax(290px, 1fr));
  gap: 1rem;
  margin: 1rem 0 2rem;
}
.demo-card {
  display: flex;
  flex-direction: column;
  justify-content: space-between;
  border: 1px solid var(--border);
  border-radius: var(--radius);
  padding: 1rem 1.15rem;
  background: var(--bg-subtle);
}
.demo-card h3 { margin: 0 0 0.4rem; font-size: 1.05rem; }
.demo-card p { margin: 0 0 0.75rem; font-size: 0.9rem; color: var(--fg-muted); }
.tags { display: flex; flex-wrap: wrap; gap: 0.35rem; margin-bottom: 0.75rem; }
.tag {
  font-size: 0.75rem;
  padding: 0.12rem 0.5rem;
  border-radius: 999px;
  background: var(--accent-bg);
  color: var(--accent);
}
.badge {
  display: inline-block;
  font-size: 0.78rem;
  font-weight: 600;
  padding: 0.12rem 0.5rem;
  border-radius: 999px;
  margin-right: 0.35rem;
}
.badge-ok { background: var(--ok-bg); color: var(--ok-fg); }
.badge-fail { background: var(--fail-bg); color: var(--fail-fg); }
.demo-actions {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 0.5rem;
  margin-top: 0.5rem;
  padding-top: 0.65rem;
  border-top: 1px solid var(--border);
  font-size: 0.88rem;
}
.btn {
  display: inline-block;
  padding: 0.38rem 0.85rem;
  border-radius: 6px;
  background: var(--accent);
  color: #ffffff;
  font-weight: 600;
  font-size: 0.86rem;
}
.btn:hover { text-decoration: none; opacity: 0.92; }
.muted { color: var(--fg-muted); font-size: 0.85rem; }
@media (max-width: 860px) {
  .layout { grid-template-columns: 1fr; }
  .sidebar { border-right: none; border-bottom: 1px solid var(--border); }
  main { padding: 1.25rem; }
}
""".strip()


def slugify_heading(text: str) -> str:
    """GitHub 互換の Markdown 見出しアンカー ID を生成する。"""
    plain = re.sub(r"`([^`]*)`", r"\1", text)
    plain = re.sub(r"\[([^\]]+)\]\([^)]+\)", r"\1", plain)
    plain = plain.strip().lower()
    out: list[str] = []
    for ch in plain:
        if ch.isalnum() or ch in ("-", "_"):
            out.append(ch)
        elif ch.isspace():
            out.append("-")
    return "".join(out)


def rewrite_href(href: str, current_rel: str) -> str:
    """Markdown の相対リンクを静的サイトの HTML パスへ変換する。"""
    if href.startswith(("http://", "https://", "mailto:", "#")):
        return href
    path_part, sep, frag = href.partition("#")
    if path_part.endswith(".md"):
        if path_part == "LICENSE":
            return f"{REPO_URL}/blob/main/LICENSE"
        target_html = path_part[:-3] + ".html"
        return f"{target_html}{sep}{frag}"
    if path_part in ("LICENSE", ".github/workflows/pages.yml"):
        return f"{REPO_URL}/blob/main/{path_part}"
    return href


def render_inline(text: str, current_rel: str) -> str:
    """インライン Markdown（コード、画像、リンク、強調）を HTML へ変換する。"""
    placeholders: list[str] = []

    def stash(fragment: str) -> str:
        idx = len(placeholders)
        placeholders.append(fragment)
        return f"\x00PH{idx}\x00"

    # インラインコード
    def repl_code(match: re.Match[str]) -> str:
        return stash(f"<code>{html.escape(match.group(1))}</code>")

    text = re.sub(r"`([^`]+)`", repl_code, text)

    # 画像 ![alt](src)
    def repl_img(match: re.Match[str]) -> str:
        alt = html.escape(match.group(1))
        src = html.escape(match.group(2), quote=True)
        return stash(f'<img src="{src}" alt="{alt}" loading="lazy">')

    text = re.sub(r"!\[([^\]]*)\]\(([^)]+)\)", repl_img, text)

    # リンク [label](href)
    def repl_link(match: re.Match[str]) -> str:
        label = render_inline(match.group(1), current_rel)
        href = html.escape(rewrite_href(match.group(2), current_rel), quote=True)
        return stash(f'<a href="{href}">{label}</a>')

    text = re.sub(r"\[([^\]]+)\]\(([^)]+)\)", repl_link, text)

    # 自動リンク <https://...>
    def repl_autolink(match: re.Match[str]) -> str:
        url = html.escape(match.group(1), quote=True)
        return stash(f'<a href="{url}">{url}</a>')

    text = re.sub(r"<(https?://[^>]+)>", repl_autolink, text)

    escaped = html.escape(text)
    # 太字 **...**
    escaped = re.sub(r"\*\*([^*]+)\*\*", r"<strong>\1</strong>", escaped)

    for idx, fragment in enumerate(placeholders):
        escaped = escaped.replace(f"\x00PH{idx}\x00", fragment)
    return escaped


def _split_table_row(line: str) -> list[str]:
    stripped = line.strip()
    if stripped.startswith("|"):
        stripped = stripped[1:]
    if stripped.endswith("|"):
        stripped = stripped[:-1]
    return [cell.strip() for cell in stripped.split("|")]


def _is_table_separator(line: str) -> bool:
    cells = _split_table_row(line)
    return bool(cells) and all(re.fullmatch(r":?-{3,}:?", c) for c in cells)


def markdown_to_html(md_text: str, current_rel: str) -> tuple[str, str]:
    """Markdown テキストを HTML に変換し、(ページタイトル, HTML 本文) を返す。"""
    lines = md_text.splitlines()
    out: list[str] = []
    title = "TypedSolid"
    seen_slugs: dict[str, int] = {}
    i = 0
    n = len(lines)

    while i < n:
        line = lines[i]

        # 空行
        if not line.strip():
            i += 1
            continue

        # フェンス付きコードブロック
        fence = re.match(r"^```([A-Za-z0-9_+-]*)\s*$", line)
        if fence:
            lang = fence.group(1)
            code_lines: list[str] = []
            i += 1
            while i < n and not lines[i].startswith("```"):
                code_lines.append(lines[i])
                i += 1
            if i < n:
                i += 1
            cls = f' class="language-{html.escape(lang)}"' if lang else ""
            out.append(f"<pre><code{cls}>{html.escape(chr(10).join(code_lines))}</code></pre>")
            continue

        # 見出し
        heading = re.match(r"^(#{1,6})\s+(.*)$", line)
        if heading:
            level = len(heading.group(1))
            raw_heading = heading.group(2).strip()
            if level == 1 and title == "TypedSolid":
                title = re.sub(r"`([^`]*)`", r"\1", raw_heading)
            base_slug = slugify_heading(raw_heading)
            count = seen_slugs.get(base_slug, 0)
            seen_slugs[base_slug] = count + 1
            slug = base_slug if count == 0 else f"{base_slug}-{count}"
            out.append(f'<h{level} id="{html.escape(slug, quote=True)}">{render_inline(raw_heading, current_rel)}</h{level}>')
            i += 1
            continue

        # テーブル
        if "|" in line and i + 1 < n and _is_table_separator(lines[i + 1]):
            headers = _split_table_row(line)
            i += 2
            rows: list[list[str]] = []
            while i < n and lines[i].strip() and "|" in lines[i]:
                rows.append(_split_table_row(lines[i]))
                i += 1
            thead = "".join(f"<th>{render_inline(c, current_rel)}</th>" for c in headers)
            tbody_rows = []
            for row in rows:
                tds = "".join(f"<td>{render_inline(c, current_rel)}</td>" for c in row)
                tbody_rows.append(f"<tr>{tds}</tr>")
            out.append(f"<table><thead><tr>{thead}</tr></thead><tbody>{''.join(tbody_rows)}</tbody></table>")
            continue

        # 箇条書きリスト
        if re.match(r"^\s*[-*]\s+", line):
            items: list[str] = []
            while i < n and re.match(r"^\s*[-*]\s+", lines[i]):
                item_text = re.sub(r"^\s*[-*]\s+", "", lines[i])
                i += 1
                while i < n and lines[i].startswith("  ") and not re.match(r"^\s*[-*]\s+", lines[i]):
                    item_text += " " + lines[i].strip()
                    i += 1
                items.append(f"<li>{render_inline(item_text, current_rel)}</li>")
            out.append(f"<ul>{''.join(items)}</ul>")
            continue

        # 番号付きリスト
        if re.match(r"^\s*\d+\.\s+", line):
            items = []
            while i < n and re.match(r"^\s*\d+\.\s+", lines[i]):
                item_text = re.sub(r"^\s*\d+\.\s+", "", lines[i])
                i += 1
                while i < n and lines[i].startswith("  ") and not re.match(r"^\s*\d+\.\s+", lines[i]):
                    item_text += " " + lines[i].strip()
                    i += 1
                items.append(f"<li>{render_inline(item_text, current_rel)}</li>")
            out.append(f"<ol>{''.join(items)}</ol>")
            continue

        # 通常段落
        para_lines = [line.strip()]
        i += 1
        while (
            i < n
            and lines[i].strip()
            and not lines[i].startswith(("#", "```"))
            and not re.match(r"^\s*[-*]\s+", lines[i])
            and not re.match(r"^\s*\d+\.\s+", lines[i])
            and not ("|" in lines[i] and i + 1 < n and _is_table_separator(lines[i + 1]))
        ):
            para_lines.append(lines[i].strip())
            i += 1
        joined = "<br>\n".join(
            render_inline(p[:-2], current_rel) if p.endswith("  ") else render_inline(p, current_rel)
            for p in para_lines
        )
        out.append(f"<p>{joined}</p>")

    return title, "\n".join(out)


def rel_prefix(output_rel: str) -> str:
    depth = len(Path(output_rel).parts) - 1
    return "../" * depth


def render_page(title: str, body_html: str, output_rel: str) -> str:
    prefix = rel_prefix(output_rel)

    def nav_link(href_rel: str, label: str) -> str:
        active = ' class="active"' if href_rel == output_rel else ""
        return f'<li><a href="{prefix}{href_rel}"{active}>{html.escape(label)}</a></li>'

    doc_links = "\n".join(nav_link(p.output_rel, p.nav_title) for p in DOC_PAGES)
    demo_links = "\n".join(
        f'<li><a href="{prefix}demos/{d.slug}.html{d.initial_fragment}">{html.escape(d.title)}</a></li>'
        for d in DEMOS
    )

    return f"""<!DOCTYPE html>
<html lang="ja">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{html.escape(title)} — TypedSolid</title>
<style>{SITE_CSS}</style>
</head>
<body>
<header class="topbar">
  <a class="brand" href="{prefix}index.html">TypedSolid</a>
  <nav class="topnav">
    <a href="{prefix}index.html">トップ</a>
    <a href="{prefix}demos/index.html">オンライン 3D デモ</a>
    <a href="{prefix}docs/design.html">設計仕様</a>
    <a href="{prefix}docs/development.html">開発ガイド</a>
    <a href="{REPO_URL}">GitHub</a>
  </nav>
</header>
<div class="layout">
  <aside class="sidebar">
    <h2>はじめに</h2>
    <ul>
      {nav_link("index.html", "概要")}
      {nav_link("demos/index.html", "オンライン 3D デモ一覧")}
    </ul>
    <h2>ドキュメント</h2>
    <ul>
      {doc_links}
    </ul>
    <h2>3D デモ</h2>
    <ul>
      {demo_links}
    </ul>
  </aside>
  <main>
    {body_html}
  </main>
</div>
</body>
</html>
"""


def build_demos(output_dir: Path, cache_dir: Path | None) -> dict[str, dict[str, object]]:
    """各作例の単体 WebGL 3D ビューア HTML を demos/ 以下に生成する。"""
    sys.path.insert(0, str(ROOT / "python"))
    from typedsolid.server import build_viewer_snapshot

    demos_dir = output_dir / "demos"
    demos_dir.mkdir(parents=True, exist_ok=True)
    stats: dict[str, dict[str, object]] = {}

    for spec in DEMOS:
        start = time.monotonic()
        print(f"[site] building demo: {spec.slug} ({spec.target})", file=sys.stderr)
        snap = build_viewer_snapshot(spec.target, cache_dir=cache_dir, title=spec.title)
        out_path = demos_dir / f"{spec.slug}.html"
        out_path.write_text(snap.html, encoding="utf-8")
        elapsed = time.monotonic() - start
        adopted_checks = [c for c in snap.report["checks"] if c.get("adopted", True)]
        passed = sum(1 for c in adopted_checks if c["status"] == "pass")
        failed = sum(1 for c in adopted_checks if c["status"] == "fail")
        size_kb = out_path.stat().st_size / 1024.0
        stats[spec.slug] = {
            "passed": passed,
            "failed": failed,
            "size_kb": round(size_kb, 1),
            "elapsed_s": round(elapsed, 1),
            "built": True,
        }
        print(
            f"[site]   wrote {out_path} ({size_kb:.1f} KB, pass={passed}, fail={failed}, {elapsed:.1f}s)",
            file=sys.stderr,
        )
    return stats


def render_demo_cards(stats: dict[str, dict[str, object]], href_prefix: str) -> str:
    cards: list[str] = []
    for spec in DEMOS:
        tags_html = "".join(f'<span class="tag">{html.escape(t)}</span>' for t in spec.tags)
        info = stats.get(spec.slug)
        if info and info.get("built"):
            passed = info["passed"]
            failed = info["failed"]
            badge = (
                f'<span class="badge badge-fail">fail {failed}</span>'
                if failed
                else f'<span class="badge badge-ok">pass {passed}</span>'
            )
            meta = f'{badge}<span class="muted">{info["size_kb"]} KB</span>'
            action = f'<a class="btn" href="{href_prefix}{spec.slug}.html{spec.initial_fragment}">3D ビューアを開く</a>'
        else:
            meta = '<span class="muted">ローカル未生成（--skip-demos）</span>'
            action = '<span class="muted">build-site.py で生成</span>'
        cards.append(
            f"""<article class="demo-card">
  <div>
    <h3>{html.escape(spec.title)}</h3>
    <div class="tags">{tags_html}</div>
    <p>{html.escape(spec.summary)}</p>
  </div>
  <div class="demo-actions">
    <div>{meta}</div>
    {action}
  </div>
</article>"""
        )
    return f'<div class="demo-grid">{"".join(cards)}</div>'


def build_site(output_dir: Path, cache_dir: Path | None, skip_demos: bool) -> None:
    if output_dir.exists():
        shutil.rmtree(output_dir)
    (output_dir / "docs").mkdir(parents=True, exist_ok=True)
    (output_dir / "demos").mkdir(parents=True, exist_ok=True)
    (output_dir / ".nojekyll").write_text("", encoding="utf-8")

    # docs/assets を複製
    assets_src = ROOT / "docs/assets"
    if assets_src.is_dir():
        shutil.copytree(assets_src, output_dir / "docs/assets")

    # 3D デモ生成
    demo_stats: dict[str, dict[str, object]] = {}
    if not skip_demos:
        demo_stats = build_demos(output_dir, cache_dir)

    # 各ドキュメント変換
    for page in DOC_PAGES:
        md_text = page.source.read_text(encoding="utf-8")
        title, body_html = markdown_to_html(md_text, page.output_rel)
        out_path = output_dir / page.output_rel
        out_path.write_text(render_page(title, body_html, page.output_rel), encoding="utf-8")

    # demos/index.html
    demos_body = "\n".join([
        "<h1>オンライン 3D デモ</h1>",
        "<p>ブラウザ上の WebGL 1 ビューアで各作例の 3D 形状、検査結果の検出箇所、断面スライス、FEM 解析分布を直接操作できます。外部 JavaScript パッケージを使わない単体 HTML として生成しています。</p>",
        "<p class=\"muted\">操作: ドラッグで回転 / 右ドラッグまたは Shift+ドラッグで平行移動 / ホイールで拡大縮小 / <code>1</code>〜<code>4</code> で視点切替 / <code>x</code>・<code>y</code>・<code>z</code> で断面切替</p>",
        render_demo_cards(demo_stats, ""),
    ])
    (output_dir / "demos/index.html").write_text(
        render_page("オンライン 3D デモ", demos_body, "demos/index.html"),
        encoding="utf-8",
    )

    # index.html (README + オンラインデモ導線)
    readme_text = (ROOT / "README.md").read_text(encoding="utf-8")
    _, readme_html = markdown_to_html(readme_text, "index.html")
    index_body = "\n".join([
        '<section class="hero">'
        '<strong>TypedSolid オンラインドキュメント &amp; 3D デモ</strong>'
        "<p>ブラウザだけで動作する WebGL 3D ビューアで、筐体・収納・可動機構・FEM 解析の作例と検査結果を確認できます。</p>"
        "</section>",
        "<h2>オンライン 3D デモ</h2>",
        render_demo_cards(demo_stats, "demos/"),
        readme_html,
    ])
    (output_dir / "index.html").write_text(
        render_page("TypedSolid", index_body, "index.html"),
        encoding="utf-8",
    )
    print(f"[site] generated static site at {output_dir}", file=sys.stderr)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Build TypedSolid documentation site and online 3D demos.")
    parser.add_argument("--output", type=Path, default=Path(".work/site"), help="Output directory")
    parser.add_argument("--cache-dir", type=Path, default=None, help="Optional build cache directory")
    parser.add_argument("--skip-demos", action="store_true", help="Build documentation HTML only without 3D demos")
    args = parser.parse_args(argv)
    os.chdir(ROOT)
    build_site(args.output.resolve(), args.cache_dir.resolve() if args.cache_dir else None, args.skip_demos)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
