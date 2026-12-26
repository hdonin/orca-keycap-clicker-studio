# Changelog — Orca Keycap & Clicker Studio

## [1.2.1] - 2026-12-26
### Fixed & Improved
- **Optional Custom Export Folder:** Added the **Export Destination** selector (localized across all 7 languages) — defaults to **Instant Download** with zero pop-ups, or saves `.3MF`/`.STL` exports directly into a user-specified folder with automatic fallback.
- **Printer-Preserving `.3MF` Export:** Removed `Metadata/project_settings.config` from exported `.3MF` files so your active printer, filament, and process settings stay untouched.
- **Windows 11 / OrcaSlicer 2.5.4 Activation Reliability:** Replaced the legacy `rectpack` sdist-only dependency with a built-in pure-Python **MaxRects-BSSF** 2D plate nesting engine (zero sdist build step during `uv` activation).
- **Wheel-Only Dependencies:** Pinned `manifold3d<4` and `fonttools>=4.69.1`.

## v1.2.0 (2026-12-22)
- **Adaptive Auto Light & Dark Theme:** Replaced hardcoded dark overrides with full CSS-variable Light & Dark themes that follow OrcaSlicer automatically, plus a manual theme toggle button (`Auto / Light / Dark`).
- **Zero-Popup Runtime:** Preloaded stdlib modules and verified 0 `open()` calls and 0 permission popups on `.3MF` / `.STL` exports.
- **Hardened `.3MF` Export:** Added explicit build item transform matrix, safe XML escaping, and guaranteed component ID alignment.

## v1.1.0 (2026-12-12)
- **C++ Vector & Plate Engine (`contourpy`, `shapely`, `rectpack`, `fonttools`):** Upgraded Character Clicker contour extraction to C++ Marching Squares (`contourpy`), added GEOS polygon validation & Polylabel safe MX stem centering (`shapely`), deterministic multi-part plate nesting (`rectpack`), and in-memory `fonttools` support.
- **1-Click Visual Recipe Presets:** Added 4 instant recipe cards (*WASD Gamer Kit*, *Kawaii Cat Clicker*, *2×2 NFC Fidget*, *1×1 Printed Switch*).
- **Simple/Advanced Accordion, Undo (`Ctrl+Z`), Local Presets & Live Estimator:** Tucked MX Stem/Switch tolerances into collapsible Advanced settings, added drag undo history, `localStorage` Save/Load for calibrated tolerances & colors, and a live PLA weight + `0-Error` estimate bar.
- **Ultrawide, Dark-Mode & OrcaSlicer 2.5 Pages Compatibility:** Centered `max-width: 1120px` layout, hardened dark-mode CSS, cleaned Windows-tofu emoji in `<select>`, and exposed both `get_ui()` + `get_html()`.

## v1.0.0 (2026-12-08)
- Initial release with Cherry/OEM/DSA/XDA keycaps, textured MX clickers, smooth `manifold3d` Character Clickers, 2 optional 3D-printable MX switches, and 1.5g MX Stem Fit Tester.
