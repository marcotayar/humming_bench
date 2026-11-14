"""Monta ../bancada_3d.html: visualizador autonomo (three.js + malhas embutidos, abre offline com duplo clique)."""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
rd = lambda *p: open(os.path.join(HERE, *p), encoding="utf-8").read()
html = rd("viewer_template.html")
html = html.replace("/*THREE*/", rd("..", "vendor", "three.min.js"))
html = html.replace("/*ORBIT*/", rd("..", "vendor", "OrbitControls.js"))
html = html.replace("/*MODEL*/", rd("..", "out", "modelo.json"))
out = os.path.join(HERE, "..", "bancada_3d.html")
open(out, "w", encoding="utf-8").write(html)
print(f"{os.path.normpath(out)}: {os.path.getsize(out)/1e6:.1f} MB")
