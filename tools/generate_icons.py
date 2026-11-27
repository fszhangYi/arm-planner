"""Generate unified arm-planner UI icons with pycairo."""

from __future__ import annotations

from pathlib import Path

import cairo

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "src" / "arm_planner" / "web" / "static" / "icons"

# Design tokens (match app.css / lab console)
BG = (0.043, 0.063, 0.094, 0.0)  # transparent
ACCENT = (0.239, 0.839, 0.776)  # #3dd6c6
SPARK = (0.941, 0.706, 0.161)  # #f0b429
TEXT = (0.906, 0.925, 0.953)  # #e7ecf3
MUTED = (0.545, 0.608, 0.706)  # #8b9bb4
DANGER = (0.973, 0.443, 0.443)  # #f87171
OK = (0.290, 0.871, 0.502)  # #4ade80
WARN = (0.984, 0.749, 0.141)  # #fbbf24
PANEL = (0.071, 0.102, 0.149)  # #121a26


def _surface(size: int) -> tuple[cairo.ImageSurface, cairo.Context]:
    surf = cairo.ImageSurface(cairo.FORMAT_ARGB32, size, size)
    ctx = cairo.Context(surf)
    ctx.set_operator(cairo.OPERATOR_CLEAR)
    ctx.paint()
    ctx.set_operator(cairo.OPERATOR_OVER)
    ctx.set_line_cap(cairo.LINE_CAP_ROUND)
    ctx.set_line_join(cairo.LINE_JOIN_ROUND)
    return surf, ctx


def _stroke(ctx: cairo.Context, rgb, width: float) -> None:
    ctx.set_source_rgb(*rgb)
    ctx.set_line_width(width)
    ctx.stroke()


def _fill(ctx: cairo.Context, rgb, a: float = 1.0) -> None:
    ctx.set_source_rgba(*rgb, a)
    ctx.fill()


def icon_brand(size: int = 128) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    # base disk
    ctx.arc(32 * s, 34 * s, 22 * s, 0, 6.283)
    ctx.set_source_rgba(*PANEL, 0.95)
    ctx.fill_preserve()
    _stroke(ctx, ACCENT, 2.2 * s)
    # arm links
    pts = [(18, 42), (28, 28), (40, 22), (48, 16)]
    ctx.move_to(pts[0][0] * s, pts[0][1] * s)
    for x, y in pts[1:]:
        ctx.line_to(x * s, y * s)
    _stroke(ctx, TEXT, 3.2 * s)
    for x, y in pts:
        ctx.arc(x * s, y * s, 2.4 * s, 0, 6.283)
        _fill(ctx, SPARK if (x, y) == pts[-1] else ACCENT)
    return surf


def icon_model(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.move_to(18 * s, 44 * s)
    ctx.line_to(18 * s, 28 * s)
    ctx.line_to(32 * s, 18 * s)
    ctx.line_to(46 * s, 28 * s)
    ctx.line_to(46 * s, 44 * s)
    ctx.close_path()
    ctx.set_source_rgba(*ACCENT, 0.18)
    ctx.fill_preserve()
    _stroke(ctx, ACCENT, 2.4 * s)
    ctx.move_to(18 * s, 28 * s)
    ctx.line_to(46 * s, 28 * s)
    ctx.move_to(32 * s, 18 * s)
    ctx.line_to(32 * s, 44 * s)
    _stroke(ctx, MUTED, 1.6 * s)
    return surf


def icon_scene(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.rectangle(14 * s, 36 * s, 36 * s, 10 * s)
    ctx.set_source_rgba(*MUTED, 0.35)
    ctx.fill_preserve()
    _stroke(ctx, MUTED, 1.8 * s)
    ctx.rectangle(22 * s, 24 * s, 12 * s, 12 * s)
    ctx.set_source_rgba(*SPARK, 0.25)
    ctx.fill_preserve()
    _stroke(ctx, SPARK, 2.0 * s)
    ctx.arc(42 * s, 28 * s, 6 * s, 0, 6.283)
    ctx.set_source_rgba(*ACCENT, 0.25)
    ctx.fill_preserve()
    _stroke(ctx, ACCENT, 2.0 * s)
    return surf


def icon_plan(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.move_to(16 * s, 40 * s)
    ctx.curve_to(24 * s, 20 * s, 40 * s, 44 * s, 48 * s, 22 * s)
    _stroke(ctx, ACCENT, 2.6 * s)
    ctx.arc(16 * s, 40 * s, 3.2 * s, 0, 6.283)
    _fill(ctx, OK)
    ctx.arc(48 * s, 22 * s, 3.2 * s, 0, 6.283)
    _fill(ctx, SPARK)
    return surf


def icon_run(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.move_to(22 * s, 16 * s)
    ctx.line_to(48 * s, 32 * s)
    ctx.line_to(22 * s, 48 * s)
    ctx.close_path()
    ctx.set_source_rgba(*ACCENT, 0.9)
    ctx.fill_preserve()
    _stroke(ctx, TEXT, 1.4 * s)
    return surf


def icon_cancel(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.arc(32 * s, 32 * s, 16 * s, 0, 6.283)
    _stroke(ctx, MUTED, 2.2 * s)
    ctx.move_to(24 * s, 24 * s)
    ctx.line_to(40 * s, 40 * s)
    ctx.move_to(40 * s, 24 * s)
    ctx.line_to(24 * s, 40 * s)
    _stroke(ctx, DANGER, 2.6 * s)
    return surf


def icon_compare(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.move_to(14 * s, 48 * s)
    ctx.line_to(50 * s, 48 * s)
    _stroke(ctx, MUTED, 1.8 * s)
    for i, (h, c) in enumerate([(26, ACCENT), (34, SPARK), (20, OK)]):
        x = (18 + i * 12) * s
        ctx.rectangle(x, (46 - h) * s, 8 * s, h * s)
        ctx.set_source_rgba(*c, 0.9)
        ctx.fill_preserve()
        _stroke(ctx, TEXT, 1.0 * s)
    return surf


def icon_export(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.rectangle(18 * s, 22 * s, 28 * s, 24 * s)
    _stroke(ctx, MUTED, 2.0 * s)
    ctx.move_to(32 * s, 14 * s)
    ctx.line_to(32 * s, 36 * s)
    ctx.move_to(24 * s, 28 * s)
    ctx.line_to(32 * s, 36 * s)
    ctx.line_to(40 * s, 28 * s)
    _stroke(ctx, ACCENT, 2.4 * s)
    return surf


def icon_metrics(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.move_to(14 * s, 44 * s)
    ctx.line_to(14 * s, 18 * s)
    ctx.line_to(50 * s, 18 * s)
    _stroke(ctx, MUTED, 1.8 * s)
    ctx.move_to(18 * s, 40 * s)
    ctx.line_to(28 * s, 28 * s)
    ctx.line_to(36 * s, 34 * s)
    ctx.line_to(48 * s, 20 * s)
    _stroke(ctx, ACCENT, 2.4 * s)
    return surf


def icon_path(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    pts = [(14, 40), (24, 24), (34, 36), (44, 18), (52, 28)]
    ctx.move_to(pts[0][0] * s, pts[0][1] * s)
    for x, y in pts[1:]:
        ctx.line_to(x * s, y * s)
    _stroke(ctx, ACCENT, 2.4 * s)
    for x, y in pts:
        ctx.arc(x * s, y * s, 2.0 * s, 0, 6.283)
        _fill(ctx, TEXT)
    return surf


def icon_viz(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    # isometric cube
    ctx.move_to(32 * s, 14 * s)
    ctx.line_to(48 * s, 24 * s)
    ctx.line_to(32 * s, 34 * s)
    ctx.line_to(16 * s, 24 * s)
    ctx.close_path()
    ctx.set_source_rgba(*ACCENT, 0.25)
    ctx.fill_preserve()
    _stroke(ctx, ACCENT, 2.0 * s)
    ctx.move_to(16 * s, 24 * s)
    ctx.line_to(16 * s, 40 * s)
    ctx.line_to(32 * s, 50 * s)
    ctx.line_to(32 * s, 34 * s)
    ctx.close_path()
    ctx.set_source_rgba(*MUTED, 0.25)
    ctx.fill_preserve()
    _stroke(ctx, MUTED, 1.8 * s)
    ctx.move_to(32 * s, 34 * s)
    ctx.line_to(32 * s, 50 * s)
    ctx.line_to(48 * s, 40 * s)
    ctx.line_to(48 * s, 24 * s)
    ctx.close_path()
    ctx.set_source_rgba(*SPARK, 0.2)
    ctx.fill_preserve()
    _stroke(ctx, SPARK, 1.8 * s)
    return surf


def icon_load(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.move_to(20 * s, 28 * s)
    ctx.line_to(32 * s, 16 * s)
    ctx.line_to(44 * s, 28 * s)
    ctx.move_to(32 * s, 16 * s)
    ctx.line_to(32 * s, 42 * s)
    _stroke(ctx, ACCENT, 2.6 * s)
    ctx.move_to(18 * s, 46 * s)
    ctx.line_to(46 * s, 46 * s)
    _stroke(ctx, MUTED, 2.2 * s)
    return surf


def icon_exit(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.arc(30 * s, 32 * s, 14 * s, -1.0, 1.0)
    _stroke(ctx, MUTED, 2.2 * s)
    ctx.move_to(28 * s, 32 * s)
    ctx.line_to(48 * s, 32 * s)
    ctx.move_to(40 * s, 24 * s)
    ctx.line_to(48 * s, 32 * s)
    ctx.line_to(40 * s, 40 * s)
    _stroke(ctx, DANGER, 2.6 * s)
    return surf


def icon_login(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.arc(32 * s, 22 * s, 8 * s, 0, 6.283)
    _stroke(ctx, ACCENT, 2.2 * s)
    ctx.move_to(18 * s, 48 * s)
    ctx.curve_to(18 * s, 36 * s, 46 * s, 36 * s, 46 * s, 48 * s)
    _stroke(ctx, MUTED, 2.2 * s)
    return surf


def icon_health_ok(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.arc(32 * s, 32 * s, 14 * s, 0, 6.283)
    ctx.set_source_rgba(*OK, 0.2)
    ctx.fill_preserve()
    _stroke(ctx, OK, 2.4 * s)
    ctx.move_to(24 * s, 33 * s)
    ctx.line_to(30 * s, 39 * s)
    ctx.line_to(42 * s, 25 * s)
    _stroke(ctx, OK, 2.8 * s)
    return surf


def icon_health_warn(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.move_to(32 * s, 14 * s)
    ctx.line_to(50 * s, 46 * s)
    ctx.line_to(14 * s, 46 * s)
    ctx.close_path()
    ctx.set_source_rgba(*WARN, 0.2)
    ctx.fill_preserve()
    _stroke(ctx, WARN, 2.2 * s)
    ctx.move_to(32 * s, 24 * s)
    ctx.line_to(32 * s, 36 * s)
    _stroke(ctx, WARN, 2.6 * s)
    ctx.arc(32 * s, 41 * s, 1.8 * s, 0, 6.283)
    _fill(ctx, WARN)
    return surf


def icon_traj(size: int = 64) -> cairo.ImageSurface:
    """Timed trajectory: path + clock tick marks."""
    surf, ctx = _surface(size)
    s = size / 64.0
    pts = [(14, 42), (24, 28), (36, 34), (48, 18)]
    ctx.move_to(pts[0][0] * s, pts[0][1] * s)
    for x, y in pts[1:]:
        ctx.line_to(x * s, y * s)
    _stroke(ctx, ACCENT, 2.4 * s)
    for i, (x, y) in enumerate(pts):
        ctx.arc(x * s, y * s, 2.2 * s, 0, 6.283)
        _fill(ctx, SPARK if i == len(pts) - 1 else TEXT)
    # small clock at corner
    ctx.arc(48 * s, 46 * s, 8 * s, 0, 6.283)
    ctx.set_source_rgba(*PANEL, 0.9)
    ctx.fill_preserve()
    _stroke(ctx, MUTED, 1.6 * s)
    ctx.move_to(48 * s, 46 * s)
    ctx.line_to(48 * s, 41 * s)
    ctx.move_to(48 * s, 46 * s)
    ctx.line_to(52 * s, 48 * s)
    _stroke(ctx, SPARK, 1.8 * s)
    return surf


def icon_exec(size: int = 64) -> cairo.ImageSurface:
    """Send / execute to controller: arrow into socket."""
    surf, ctx = _surface(size)
    s = size / 64.0
    # socket box
    ctx.rectangle(36 * s, 18 * s, 14 * s, 28 * s)
    ctx.set_source_rgba(*MUTED, 0.25)
    ctx.fill_preserve()
    _stroke(ctx, MUTED, 1.8 * s)
    ctx.move_to(40 * s, 26 * s)
    ctx.line_to(46 * s, 26 * s)
    ctx.move_to(40 * s, 32 * s)
    ctx.line_to(46 * s, 32 * s)
    ctx.move_to(40 * s, 38 * s)
    ctx.line_to(46 * s, 38 * s)
    _stroke(ctx, ACCENT, 1.8 * s)
    # arrow
    ctx.move_to(14 * s, 32 * s)
    ctx.line_to(34 * s, 32 * s)
    ctx.move_to(26 * s, 24 * s)
    ctx.line_to(34 * s, 32 * s)
    ctx.line_to(26 * s, 40 * s)
    _stroke(ctx, SPARK, 2.4 * s)
    return surf


def icon_verify(size: int = 64) -> cairo.ImageSurface:
    """Collision verify: shield + check."""
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.move_to(32 * s, 12 * s)
    ctx.line_to(48 * s, 18 * s)
    ctx.line_to(48 * s, 34 * s)
    ctx.curve_to(48 * s, 44 * s, 38 * s, 50 * s, 32 * s, 52 * s)
    ctx.curve_to(26 * s, 50 * s, 16 * s, 44 * s, 16 * s, 34 * s)
    ctx.line_to(16 * s, 18 * s)
    ctx.close_path()
    ctx.set_source_rgba(*ACCENT, 0.18)
    ctx.fill_preserve()
    _stroke(ctx, ACCENT, 2.2 * s)
    ctx.move_to(24 * s, 33 * s)
    ctx.line_to(30 * s, 39 * s)
    ctx.line_to(42 * s, 25 * s)
    _stroke(ctx, OK, 2.6 * s)
    return surf


def icon_adapter(size: int = 64) -> cairo.ImageSurface:
    """Adapter translate: two chips with transform arrow."""
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.rectangle(12 * s, 20 * s, 16 * s, 24 * s)
    ctx.set_source_rgba(*ACCENT, 0.2)
    ctx.fill_preserve()
    _stroke(ctx, ACCENT, 1.8 * s)
    ctx.rectangle(36 * s, 20 * s, 16 * s, 24 * s)
    ctx.set_source_rgba(*SPARK, 0.2)
    ctx.fill_preserve()
    _stroke(ctx, SPARK, 1.8 * s)
    ctx.move_to(28 * s, 32 * s)
    ctx.line_to(36 * s, 32 * s)
    ctx.move_to(32 * s, 26 * s)
    ctx.line_to(36 * s, 32 * s)
    ctx.line_to(32 * s, 38 * s)
    _stroke(ctx, TEXT, 2.0 * s)
    return surf


def icon_refresh(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.arc(32 * s, 32 * s, 14 * s, 0.4, 5.2)
    _stroke(ctx, ACCENT, 2.4 * s)
    ctx.move_to(42 * s, 14 * s)
    ctx.line_to(48 * s, 22 * s)
    ctx.line_to(38 * s, 24 * s)
    ctx.close_path()
    ctx.set_source_rgba(*ACCENT, 0.95)
    ctx.fill_preserve()
    _stroke(ctx, TEXT, 1.0 * s)
    return surf


def icon_stop(size: int = 64) -> cairo.ImageSurface:
    """E-stop / halt: filled stop square in danger ring."""
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.arc(32 * s, 32 * s, 18 * s, 0, 6.283)
    ctx.set_source_rgba(*DANGER, 0.18)
    ctx.fill_preserve()
    _stroke(ctx, DANGER, 2.4 * s)
    ctx.rectangle(22 * s, 22 * s, 20 * s, 20 * s)
    ctx.set_source_rgba(*DANGER, 0.95)
    ctx.fill_preserve()
    _stroke(ctx, TEXT, 1.2 * s)
    return surf


def icon_pause(size: int = 64) -> cairo.ImageSurface:
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.rectangle(20 * s, 16 * s, 8 * s, 32 * s)
    ctx.set_source_rgba(*MUTED, 0.95)
    ctx.fill_preserve()
    _stroke(ctx, TEXT, 1.0 * s)
    ctx.rectangle(36 * s, 16 * s, 8 * s, 32 * s)
    ctx.set_source_rgba(*MUTED, 0.95)
    ctx.fill_preserve()
    _stroke(ctx, TEXT, 1.0 * s)
    return surf


def icon_monitor(size: int = 64) -> cairo.ImageSurface:
    """Tracking monitor: waveform in scope."""
    surf, ctx = _surface(size)
    s = size / 64.0
    ctx.rectangle(12 * s, 16 * s, 40 * s, 32 * s)
    ctx.set_source_rgba(*PANEL, 0.9)
    ctx.fill_preserve()
    _stroke(ctx, MUTED, 1.8 * s)
    ctx.move_to(16 * s, 36 * s)
    ctx.line_to(24 * s, 28 * s)
    ctx.line_to(30 * s, 34 * s)
    ctx.line_to(38 * s, 22 * s)
    ctx.line_to(48 * s, 26 * s)
    _stroke(ctx, ACCENT, 2.2 * s)
    ctx.arc(38 * s, 22 * s, 2.4 * s, 0, 6.283)
    _fill(ctx, SPARK)
    return surf


ICONS = {
    "brand": (icon_brand, 128),
    "favicon": (icon_brand, 64),
    "model": (icon_model, 64),
    "scene": (icon_scene, 64),
    "plan": (icon_plan, 64),
    "run": (icon_run, 64),
    "cancel": (icon_cancel, 64),
    "compare": (icon_compare, 64),
    "export": (icon_export, 64),
    "metrics": (icon_metrics, 64),
    "path": (icon_path, 64),
    "traj": (icon_traj, 64),
    "viz": (icon_viz, 64),
    "exec": (icon_exec, 64),
    "verify": (icon_verify, 64),
    "adapter": (icon_adapter, 64),
    "refresh": (icon_refresh, 64),
    "stop": (icon_stop, 64),
    "pause": (icon_pause, 64),
    "monitor": (icon_monitor, 64),
    "load": (icon_load, 64),
    "exit": (icon_exit, 64),
    "login": (icon_login, 64),
    "health-ok": (icon_health_ok, 64),
    "health-warn": (icon_health_warn, 64),
}


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    for name, (fn, size) in ICONS.items():
        surf = fn(size)
        path = OUT / f"{name}.png"
        surf.write_to_png(str(path))
        print("wrote", path.relative_to(ROOT))


if __name__ == "__main__":
    main()
