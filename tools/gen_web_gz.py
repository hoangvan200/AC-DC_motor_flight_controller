#!/usr/bin/env python3
"""Generate gzip-compressed src/web_ui_gz.h from editable src/web_ui.h."""

import gzip
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "src" / "web_ui.h"
DST = ROOT / "src" / "web_ui_gz.h"


def extract_html(header_text: str) -> bytes:
    parts = re.findall(r'^"(.*)";?$', header_text, re.M)
    if not parts:
        raise RuntimeError(f"No HTML string literals found in {SRC}")
    raw = "".join(parts)
    html = raw.replace(r'\"', '"').replace(r"\\", "\\")
    if not html.endswith("</html>"):
        raise RuntimeError(f"Extracted HTML from {SRC} does not end with </html>")
    return html.encode("utf-8")


def main() -> None:
    html_bytes = extract_html(SRC.read_text(encoding="utf-8"))
    gz_bytes = gzip.compress(html_bytes, compresslevel=9, mtime=0)

    lines = [
        "/**",
        " * @file web_ui_gz.h",
        " * @brief Auto-generated gzip payload of src/web_ui.h (do not edit manually).",
        " * @details Regenerate with: python tools/gen_web_gz.py",
        " */",
        "",
        "#pragma once",
        "",
        "#include <stddef.h>",
        "#include <stdint.h>",
        "",
        f"/* Raw HTML: {len(html_bytes)} B -> Gzip: {len(gz_bytes)} B ({len(gz_bytes) * 100.0 / len(html_bytes):.1f}%) */",
        "static const uint8_t HTML_INDEX_GZ[] = {",
    ]

    for i in range(0, len(gz_bytes), 16):
        chunk = ", ".join(f"0x{b:02x}" for b in gz_bytes[i : i + 16])
        lines.append(f"    {chunk},")

    lines.extend([
        "};",
        "",
        f"static const size_t HTML_INDEX_GZ_LEN = sizeof(HTML_INDEX_GZ);",
        "",
    ])

    DST.write_text("\n".join(lines), encoding="utf-8")
    print(f"Generated {DST.name}: {len(html_bytes)} B -> {len(gz_bytes)} B (saved {len(html_bytes) - len(gz_bytes)} B)")


if __name__ == "__main__":
    main()
