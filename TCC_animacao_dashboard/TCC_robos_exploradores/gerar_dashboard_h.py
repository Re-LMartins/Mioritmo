# Gera dashboard_html.h (página compactada em gzip) a partir de dashboard.html.
# Uso: python3 gerar_dashboard_h.py   (rode dentro da pasta do sketch após editar o HTML)
import gzip, pathlib
pasta = pathlib.Path(__file__).parent
html = (pasta / "dashboard.html").read_bytes()
gz = gzip.compress(html, compresslevel=9, mtime=0)
linhas = [", ".join(f"0x{b:02x}" for b in gz[i:i + 20]) for i in range(0, len(gz), 20)]
saida = (
    "// Gerado automaticamente por gerar_dashboard_h.py a partir de dashboard.html\n"
    f"// HTML original: {len(html)} bytes | compactado: {len(gz)} bytes\n"
    "#pragma once\n"
    f"const size_t DASHBOARD_HTML_GZ_LEN = {len(gz)};\n"
    "const uint8_t DASHBOARD_HTML_GZ[] PROGMEM = {\n  " + ",\n  ".join(linhas) + "\n};\n"
)
(pasta / "dashboard_html.h").write_text(saida)
print(f"dashboard_html.h gerado: {len(html)} -> {len(gz)} bytes")
