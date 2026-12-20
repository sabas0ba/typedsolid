"""Web Viewerの単体生成とローカルLive-Watch GUIサーバ。

`typedsolid view` は検査の合否にかかわらずモデルや外部STL/STEPの3D viewer HTMLを生成し、
設計途中や欠陥修正中の視覚確認に使う。`typedsolid serve` はローカルHTTPサーバ (既定 127.0.0.1)
で3D viewerを配信し、`--watch` 指定時は対象ファイルの更新を検知して自動再build・自動更新する。
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time
from typing import Any

from .cli import load_model
from .lint import LintReport, lint_model, lint_python_source
from .viewer import render_viewer

__all__ = ["ViewerSnapshot", "ViewerWatchServer", "build_viewer_snapshot", "serve_viewer"]


@dataclass(frozen=True)
class ViewerSnapshot:
    html: str
    report: dict
    lint: dict
    revision: int
    error: str | None = None


def _watched_paths(target: str) -> list[Path]:
    module_part = target.partition(":")[0]
    path = Path(module_part)
    if not path.exists():
        return []
    if path.suffix.lower() == ".py":
        return sorted(p for p in path.parent.glob("*.py") if p.is_file())
    return [path]


def _mtime_signature(paths: list[Path]) -> tuple[tuple[str, int], ...]:
    sig: list[tuple[str, int]] = []
    for item in paths:
        try:
            sig.append((str(item), item.stat().st_mtime_ns))
        except OSError:
            continue
    return tuple(sig)


def lint_target(target: str) -> LintReport:
    """対象spec (`file.py[:attr]`、`model.json`) にPython AST検査とIR意味検査を適用する。"""
    issues = []
    module_part = target.partition(":")[0]
    py_path = Path(module_part)
    if py_path.is_file() and py_path.suffix.lower() == ".py":
        issues.extend(lint_python_source(py_path.read_text(encoding="utf-8"), str(py_path)))
        if any(i.code == "TS000" for i in issues):
            return LintReport(target, tuple(issues))
    model = load_model(target)
    issues.extend(lint_model(model))
    return LintReport(target, tuple(issues))


def build_viewer_snapshot(
    target: str,
    *,
    cache_dir: str | Path | None = None,
    title: str | None = None,
    live_reload: bool = False,
    revision: int = 1,
    progress: Callable[[str], None] | None = None,
) -> ViewerSnapshot:
    """モデルspecまたは外部STL/STEPファイルから3D viewerと検査・lint結果を組み立てる。"""
    raw_path = Path(target)
    if ":" not in target and raw_path.is_file() and raw_path.suffix.lower() in (".stl", ".step", ".stp"):
        from .external import _inspect
        from .model import DEFAULT_PLAN, Policy

        policy = Policy()
        checks, mesh_part = _inspect(raw_path, policy, DEFAULT_PLAN, raw_path.stem, None)
        from .external import _stl_bytes
        from .viewer import stl_part

        part = mesh_part or stl_part(raw_path.stem, _stl_bytes(raw_path, policy.voxel_mm))
        page_title = title or f"TypedSolid: {raw_path.name}"
        html = render_viewer([part], checks, title=page_title, live_reload=live_reload, revision=revision)
        report = {"required": list(policy.required), "checks": checks}
        empty_lint = LintReport(target, ()).to_dict()
        return ViewerSnapshot(html=html, report=report, lint=empty_lint, revision=revision)

    lint_rep = lint_target(target)
    model = load_model(target)
    from .cadquery import build, render_viewer_figure

    result = build(model, cache_dir=cache_dir, progress=progress)
    lint_dicts = [issue.to_dict() for issue in lint_rep.issues]
    html = render_viewer_figure(
        result,
        title=title,
        lint=lint_dicts,
        live_reload=live_reload,
        revision=revision,
    )
    return ViewerSnapshot(
        html=html,
        report=result.report,
        lint=lint_rep.to_dict(),
        revision=revision,
    )


class ViewerWatchServer:
    """ローカルループバック上で3D Web ViewerとJSON APIを配信するHTTPサーバ。"""

    def __init__(
        self,
        target: str,
        *,
        host: str = "127.0.0.1",
        port: int = 8765,
        cache_dir: str | Path | None = None,
        watch: bool = False,
        poll_interval_s: float = 0.5,
        on_log: Callable[[str], None] | None = None,
    ) -> None:
        self.target = target
        self.cache_dir = cache_dir
        self.watch = watch
        self.poll_interval_s = poll_interval_s
        self._log = on_log or (lambda _msg: None)
        self._lock = threading.Lock()
        self._building = False
        self._stop_event = threading.Event()
        self._watch_thread: threading.Thread | None = None
        self._snapshot = build_viewer_snapshot(
            target,
            cache_dir=cache_dir,
            live_reload=True,
            revision=1,
        )
        self._httpd = ThreadingHTTPServer((host, port), self._make_handler())

    @property
    def port(self) -> int:
        return int(self._httpd.server_address[1])

    @property
    def url(self) -> str:
        host = str(self._httpd.server_address[0])
        return f"http://{host}:{self.port}/"

    def rebuild(self) -> ViewerSnapshot:
        with self._lock:
            self._building = True
            next_rev = self._snapshot.revision + 1
        try:
            snap = build_viewer_snapshot(
                self.target,
                cache_dir=self.cache_dir,
                live_reload=True,
                revision=next_rev,
            )
            with self._lock:
                self._snapshot = snap
                self._building = False
            self._log(f"rebuilt revision {next_rev}")
            return snap
        except Exception as err:
            err_text = f"{type(err).__name__}: {err}"
            with self._lock:
                self._snapshot = ViewerSnapshot(
                    html=self._snapshot.html,
                    report=self._snapshot.report,
                    lint=self._snapshot.lint,
                    revision=self._snapshot.revision,
                    error=err_text,
                )
                self._building = False
            self._log(f"rebuild failed: {err_text}")
            return self._snapshot

    def _watch_loop(self) -> None:
        paths = _watched_paths(self.target)
        last_sig = _mtime_signature(paths)
        while not self._stop_event.wait(self.poll_interval_s):
            paths = _watched_paths(self.target)
            cur_sig = _mtime_signature(paths)
            if cur_sig != last_sig:
                last_sig = cur_sig
                self.rebuild()

    def _make_handler(self) -> type[BaseHTTPRequestHandler]:
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: Any) -> None:
                return

            def _send_bytes(self, status: HTTPStatus, content_type: str, body: bytes) -> None:
                self.send_response(status)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self) -> None:
                route = self.path.split("?", 1)[0]
                with owner._lock:
                    snap = owner._snapshot
                    building = owner._building
                if route in ("/", "/index.html", "/viewer.html"):
                    self._send_bytes(HTTPStatus.OK, "text/html; charset=utf-8", snap.html.encode("utf-8"))
                    return
                if route == "/__typedsolid_status":
                    payload = {
                        "revision": snap.revision,
                        "building": building,
                        "error": snap.error,
                    }
                    self._send_bytes(
                        HTTPStatus.OK,
                        "application/json; charset=utf-8",
                        json.dumps(payload, ensure_ascii=False).encode("utf-8"),
                    )
                    return
                if route == "/api/report.json":
                    self._send_bytes(
                        HTTPStatus.OK,
                        "application/json; charset=utf-8",
                        json.dumps(snap.report, indent=2, ensure_ascii=False).encode("utf-8"),
                    )
                    return
                if route == "/api/lint.json":
                    self._send_bytes(
                        HTTPStatus.OK,
                        "application/json; charset=utf-8",
                        json.dumps(snap.lint, indent=2, ensure_ascii=False).encode("utf-8"),
                    )
                    return
                self._send_bytes(HTTPStatus.NOT_FOUND, "text/plain; charset=utf-8", b"not found\n")

        return Handler

    def start_background(self) -> None:
        if self.watch and self._watch_thread is None:
            self._watch_thread = threading.Thread(target=self._watch_loop, daemon=True)
            self._watch_thread.start()
        self._server_thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)
        self._server_thread.start()

    def serve_forever(self) -> None:
        if self.watch and self._watch_thread is None:
            self._watch_thread = threading.Thread(target=self._watch_loop, daemon=True)
            self._watch_thread.start()
        self._httpd.serve_forever()

    def close(self) -> None:
        self._stop_event.set()
        self._httpd.shutdown()
        self._httpd.server_close()

    def __enter__(self) -> "ViewerWatchServer":
        self.start_background()
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()


def serve_viewer(
    target: str,
    *,
    host: str = "127.0.0.1",
    port: int = 8765,
    cache_dir: str | Path | None = None,
    watch: bool = False,
    on_log: Callable[[str], None] | None = None,
) -> None:
    """ローカルWeb Viewerサーバを起動し、Ctrl+Cまで待機する。"""
    server = ViewerWatchServer(
        target,
        host=host,
        port=port,
        cache_dir=cache_dir,
        watch=watch,
        on_log=on_log,
    )
    try:
        if on_log is not None:
            on_log(f"serving {target} at {server.url} (watch={'on' if watch else 'off'})")
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.close()
