"""Bundle the static site and the same Python source used for qualification."""
from hashlib import sha256
import json
import re
from pathlib import Path
import shutil
import subprocess
import sys
from zipfile import ZIP_DEFLATED, ZipFile


ROOT = Path(__file__).resolve().parents[1]
SITE = ROOT / "site"
DIST = SITE / "dist"
ENGINE = ROOT / "engine"


def build_initial_conditions():
    sys.path.insert(0, str(ENGINE))
    from balancebot.config import BATTERIES, Config
    from balancebot.controllers.feedback import lqr_design, lqr_parameters
    from balancebot.dynamics.frame_contact import resting_pitch
    from balancebot.live import LiveSession

    gains, rest = {}, {}
    for battery in BATTERIES:
        config = Config(battery=battery)
        args = lqr_parameters(config)
        gains[battery] = {"parameters": args, "gain": lqr_design(battery, *args)[-1].tolist()}
        rest[battery] = {"radius": config.radius,
                         "pitch": {side: resting_pitch(config, side) for side in (-1, 1)}}
    return json.dumps({"lqr": gains, "rest": rest}, separators=(",", ":")), LiveSession({}).initial_json()


def validation_page(data, profile_id):
    from balancebot.config import Config, geometry

    cad_mass = geometry()["positions"]["mid"]["assembly_mass_kg"]
    extra = Config().extra_mass_g
    rows = []
    for mode in ("PD", "LQR"):
        for group in ("matrix", "variation", "timestep", "stress"):
            runs = [r for r in data["runs"] if r["config"]["controller"] == mode and r["group"] == group]
            clean = sum(r["phase_loss_events"] == 0 and r["slip_duration_s"] == 0 for r in runs)
            label = {"matrix": "Baseline matrix", "variation": "Varied hardware",
                     "timestep": "Timestep study", "stress": "Larger disturbances"}[group]
            rows.append(f"<tr><td>{mode}</td><td>{label}</td><td>{sum(r['recovered'] for r in runs)}/{len(runs)}</td><td>{clean}/{len(runs)}</td></tr>")
    floor = data['floor']
    floor_captures = sum(r["handoff_s"] is not None for r in floor)
    design = "\n".join(
        f"<tr><td>{x['battery'].title()}</td><td>{x['mass_kg']:.3f}</td>"
        f"<td>{1000*x['body_com_xz_m'][1]:.1f}</td><td>{x['body_axle_inertia_kg_m2']:.6f}</td>"
        f"<td>{x['pd_largest_nontranslation_pole']:.5f}</td><td>{x['lqr_spectral_radius']:.5f}</td></tr>"
        for x in data["linear_checks"])
    return f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Model and validation | BalanceBot</title><link rel="stylesheet" href="./style.css"></head>
<body><header class="header"><div class="header-inner"><span class="brand">BalanceBot <span>MINI P5</span></span></div></header>
<main><div class="introduction"><div><h1>Model and validation</h1><p>90 mm MINI P5 assembly · Rev C drive</p></div>
<a class="notes-link" href="./">Simulator</a></div>
<article class="panel">
<h2>Plant and mass</h2>
<p>The time-domain model solves coupled axle and body dynamics with two wheels, motor reaction torque, contact, quantized STEP/DIR, winding current and supply sag. The sensor model uses the assembled MPU-6050 range, recorded stationary noise and measured bias with an estimated transport delay. The Mid model uses the assembled +2° balance trim. The 3D view uses the assembly with the HW-123 in the middle-right vertical slot.</p>
<p>The CAD and component ledger give {cad_mass:.3f} kg before loose hardware, including a provisional 1.6 g for the HW-123. The {extra:g} g allowance brings the default build to {cad_mass + extra/1000:.3f} kg. The battery shifts 12 mm per mount setting.</p>
<div class="table-scroll"><table><thead><tr><th>Mount</th><th>Mass (kg)</th><th>Body CoM above axle (mm)</th><th>Axle inertia (kg m²)</th><th>PD pole¹</th><th>LQR pole</th></tr></thead>
<tbody>{design}</tbody></table></div>
<p>¹ Largest modulus after removing PD's neutral translation mode. Both results use the 200 Hz nominal sampled model.</p>
<h2>Controller design</h2>
<p>The default Mid mount and +2° trim match the assembled LQR configuration. The browser uses the same generated gains and command bounds as firmware profile <code>{profile_id}</code>. The MPU-6050 uses ±4 g and the filter uses gyro integration on clipped accelerometer samples.</p>
<p>PD uses proportional pitch error and gyro rate to command relative shaft acceleration. LQR solves the discrete Riccati equation for an actuator-aware model, penalizes acceleration changes, and feeds back pitch, rate, and STEP-count odometry. Position truth is used for scoring and animation.</p>
<h2>Simulation qualification</h2>
<p>The tables summarize archived fixed-controller batch runs from the earlier ±2 g sensor model. Live runs use the current firmware sensor range and support interactive forces and controller changes.</p>
<div class="table-scroll"><table><thead><tr><th>Controller</th><th>Case group</th><th>Objective met</th><th>No slip or phase loss</th></tr></thead><tbody>{"".join(rows)}</tbody></table></div>
<p>Both objectives require a trailing 0.5 s within 2° of physical trim, pitch-rate RMS at or below 10°/s and instantaneous rate below 30°/s. LQR additionally requires position within 5 cm and 100 ms mean speed at or below 3 cm/s. The paired cases cover three mounts, 0–35 g of installation hardware, tilts, pushes and supported starts.</p>
<h2>Startup</h2>
<p>Supported startup holds the chassis before releasing it into balance. The physical robot arms after the flat hold and manual lift. The experimental floor self-right mode models wheel and frame contacts. {floor_captures} of {len(floor)} floor trials reached the estimated pitch capture gate. The additional startup datasets cover ±2° supported release and extended floor runs at several friction values.</p>
<p><a href="./qualification.json">330-case qualification data</a> · <a href="./small-angle-startup.json">Small-angle startup data</a> · <a href="./floor-launch-retests.json">Floor retest data</a></p>
</article></main></body></html>
"""


def main():
    firmware = ROOT.parent / "05 - Firmware"
    subprocess.run([sys.executable, str(firmware / "export_lqr.py"), "--check"], check=True)
    header = (firmware / "MiniP5Lqr" / "profiles.h").read_text()
    profile_id = re.search(r'kControllerProfileId\[\] = "([a-f0-9]+)"', header)[1]
    DIST.mkdir(exist_ok=True)
    for name in ("style.css", "worker.js", "robot.json.gz"):
        shutil.copy2(SITE / name, DIST / name)
    esbuild = SITE / "node_modules/.bin/esbuild"
    subprocess.run([str(esbuild), "app.js", "--bundle", "--format=esm", "--minify", "--outfile=dist/app.js"],
                   cwd=SITE, check=True)
    presets, initial = build_initial_conditions()
    with ZipFile(DIST / "engine.zip", "w", compression=ZIP_DEFLATED, compresslevel=9) as archive:
        for tree in ("balancebot", "data"):
            for file in sorted((ENGINE/tree).rglob("*")):
                if file.is_file() and "__pycache__" not in file.parts:
                    archive.write(file, file.relative_to(ENGINE))
        archive.writestr("data/live_presets.json", presets)
    assets = ("app.js", "worker.js", "style.css", "engine.zip")
    fingerprint = sha256(b"".join((DIST/name).read_bytes() for name in assets)).hexdigest()[:12]
    html = (SITE/"index.html").read_text()
    for name in ("app.js", "style.css"):
        html = html.replace(f"./{name}", f"./{name}?v={fingerprint}")
    (DIST/"index.html").write_text(html.replace("{{INITIAL_STATE}}", initial).replace("{{PROFILE_ID}}", profile_id))
    (DIST/"example.json").unlink(missing_ok=True)
    results = ROOT/"results"/"qualification.json"
    if results.exists():
        summary = json.loads(results.read_text())
        (DIST/"model.html").write_text(validation_page(summary, profile_id))
        for name in ("qualification.json", "small-angle-startup.json", "floor-launch-retests.json"):
            data = results.with_name(name)
            if data.exists():
                shutil.copy2(data,DIST/name)
    else:
        print("Validation report will be included after qualification completes.")


if __name__ == "__main__":
    main()
