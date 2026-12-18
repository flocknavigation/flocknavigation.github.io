"""Cut Noto Sans JP down to the characters the page uses. Run again after changing any Japanese text.

Usage: python3 tools/font_ja.py <NotoSansJP.ttf>   (needs fonttools and brotli)
"""
import pathlib, subprocess, sys
web = pathlib.Path(__file__).resolve().parent.parent
text = "".join((web / f).read_text() for f in ("index.html", "js/site.js"))
chars = "".join(sorted({c for c in text if ord(c) >= 0x3000}))
subprocess.run(["pyftsubset", sys.argv[1], f"--text={chars}", "--flavor=woff2", "--layout-features=*", f"--output-file={web / 'media/notosansjp.woff2'}"], check=True)
print(len(chars), "characters,", (web / "media/notosansjp.woff2").stat().st_size, "bytes")
