#!/usr/bin/env python3
"""Turn the single-file HTML console into a flash-resident C header.

The F407 build uses ARM Compiler 5.06.  The generated artefact is a header
(not a .c) so the shared Keil project file needs no new source entry: web_srv.c
includes it once and the static const chunks land in .rodata (flash).

The page is emitted as 2 KB chunks so no single string literal is long.
web_srv.c streams those chunks through the W5500 2 KB socket TX buffer, which
also keeps the whole page out of RAM.

Usage (out_c is legacy and is removed if present; keep the third argument to
stay compatible with old command lines):
    python gen_page.py page.html ../../firmware/F407/Drivers/User/Src/web_page.c ../../firmware/F407/Drivers/User/Inc/web_page.h
"""
import json
import os
import re
import sys

CHUNK = 2000
PARTS_MAX = 40


def minify_page(html: str) -> str:
    """Strip whitespace and optional attribute quotes.

    The page is served as one dense line: the 40 KB budget is hard and the
    MCU spends nothing on formatting.  There are no // comments and no
    meaningful multiple spaces in the page, so a global whitespace collapse
    is safe; it is re-validated in a browser against the mock API.

    Attribute unquoting must only touch HTML, never the <script> body:
    a JS expression such as className="banner" also matches the pattern
    and would turn into className=banner.
    """
    pieces = re.split(r"(<script>.*?</script>|<style>.*?</style>)", html,
                      flags=re.S)
    out = []
    for p in pieces:
        p = re.sub(r"\s+", " ", p)
        if not (p.startswith("<script>") or p.startswith("<style>")):
            p = re.sub(r">\s+<", "><", p)
            p = re.sub(r"=\s*\"([A-Za-z0-9_#.:;/%-]+)\"", r"=\1", p)
        out.append(p)
    return "".join(out)


def main() -> int:
    if len(sys.argv) != 4:
        print("usage: gen_page.py <page.html> <web_page.c> <web_page.h>")
        return 2

    src, out_c, out_h = sys.argv[1], sys.argv[2], sys.argv[3]

    with open(src, "rb") as f:
        raw = f.read()
    try:
        html = raw.decode("ascii")
    except UnicodeDecodeError as exc:
        print("ERROR: page must be pure ASCII: %s" % exc)
        return 1

    html = minify_page(html)

    with open(os.path.join(os.path.dirname(src), "page.min.html"), "w",
              encoding="ascii", newline="\n") as f:
        f.write(html)

    if len(html) >= 60000:
        print("ERROR: page too large for uint16 offsets: %d" % len(html))
        return 1

    parts = [html[i:i + CHUNK] for i in range(0, len(html), CHUNK)]
    if len(parts) > PARTS_MAX:
        print("ERROR: %d parts, raise PARTS_MAX" % len(parts))
        return 1

    lines = [
        "#ifndef __WEB_PAGE_H",
        "#define __WEB_PAGE_H",
        "",
        "/*",
        " * web_page.h - flash-resident HTML console (generated)",
        " *",
        " * GENERATED FILE. Do not edit by hand.",
        " * Source template: tools/web_page/page.html",
        " * Generator:      tools/web_page/gen_page.py",
        " *",
        " * Included by web_srv.c only.  The chunks are static const, so they land",
        " * in .rodata (flash) with no RAM copy and no extra translation unit in",
        " * the Keil project.  web_srv.c walks the table and pushes at most 1 KB",
        " * per poll into the W5500 2 KB socket TX buffer.",
        " */",
        "",
        "#include <stdint.h>",
        "",
        "#define WEB_PAGE_PARTS    %uu" % len(parts),
        "#define WEB_PAGE_LEN      %uu" % len(html),
        "",
    ]

    for i, part in enumerate(parts):
        literal = json.dumps(part, ensure_ascii=True)
        lines.append("static const char s_p%02u[] = %s;" % (i, literal))
        lines.append("")

    refs = ", ".join("s_p%02u" % i for i in range(len(parts)))
    sizes = ", ".join("(uint16_t)(sizeof(s_p%02u) - 1u)" % i for i in range(len(parts)))
    lines += [
        "static const char *const g_web_page_part[WEB_PAGE_PARTS] =",
        "{",
        "    " + refs,
        "};",
        "",
        "static const uint16_t g_web_page_plen[WEB_PAGE_PARTS] =",
        "{",
        "    " + sizes,
        "};",
        "",
        "static const uint32_t g_web_page_total = %uu;" % len(html),
        "",
        "#endif /* __WEB_PAGE_H */",
        "",
    ]

    with open(out_h, "w", encoding="ascii", newline="\n") as f:
        f.write("\n".join(lines))

    # The header is the only build input.  Remove a stale .c from older runs so
    # nobody re-adds it to the shared Keil project by mistake.
    if os.path.exists(out_c):
        os.remove(out_c)

    print("page %d bytes, %d chunk(s), header-only (no extra .c in project)"
          % (len(html), len(parts)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
