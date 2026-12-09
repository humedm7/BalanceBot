"""Build the shared dashboard assets and the private Site Worker."""
from base64 import b64encode
import gzip
import json
from pathlib import Path
from shutil import copy2, rmtree

site = Path(__file__).resolve().parent
assets = site.parent
sim = assets.parent / "04 - Simulation" / "site" / "dist"
dist = site / "dist"
web = dist / "client"
if dist.exists():
    rmtree(dist)
web.mkdir(parents=True)
for filename in ("theme.css", "style.css", "app.js", "remote.css", "remote.mjs",
                 "remote_protocol.mjs", "recording.mjs", "site-transport.mjs"):
    copy2(assets / filename, web / filename)
for filename in ("index.html", "remote.html"):
    html = (assets / filename).read_text()
    (web / filename).write_text(html.replace("<head>", '<head>\n<meta name="balancebot-hosted" content="true">', 1))
sim_dist = web / "simulator"
sim_dist.mkdir()
for filename in ("model.html", "index.html", "app.js", "worker.js", "style.css", "engine.zip",
                 "robot.json.gz", "qualification.json", "small-angle-startup.json", "floor-launch-retests.json"):
    if filename.endswith(".html"):
        page = (sim / filename).read_text()
        page = page.replace("</head>", '<link rel="stylesheet" href="./dashboard-theme.css"></head>')
        (sim_dist / filename).write_text(page.replace("<body>", '<body class="dashboard-embedded">'))
    else:
        copy2(sim / filename, sim_dist / filename)
copy2(assets / "simulator-theme.css", sim_dist / "dashboard-theme.css")

# Sites Worker deployments need one self-contained server entry and its modules.
content_types = {".html": "text/html; charset=utf-8", ".css": "text/css; charset=utf-8",
                 ".js": "text/javascript; charset=utf-8", ".mjs": "text/javascript; charset=utf-8",
                 ".json": "application/json", ".zip": "application/zip"}
embedded = {
    f"/{path.relative_to(web).as_posix()}":
      [content_types.get(path.suffix, "application/octet-stream"),
       b64encode(gzip.compress(path.read_bytes(), mtime=0)).decode()]
    for path in sorted(web.rglob("*")) if path.is_file()
}
server = dist / "server"
server.mkdir()
worker = (site / "worker" / "index.mjs").read_text()
(server / "index.js").write_text(worker + "\nconst assets = " + json.dumps(embedded, separators=(",", ":")) + ";\n")
for filename in ("recording.mjs", "remote_protocol.mjs"):
    copy2(assets / filename, server / filename)
# The Worker already embeds the web assets. Keep only the deployable copy.
rmtree(web)
