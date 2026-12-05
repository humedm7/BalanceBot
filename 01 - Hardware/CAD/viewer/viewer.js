import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const $ = (id) => document.getElementById(id);
const sectionNames = {
  Chassis: "Printed chassis", Drive: "Motors and wheels", Boards: "Electronics",
  Pack: "Battery and leads", Switch: "Switch harness", Holders: "Revised holders",
  Fasteners: "Holder screws and inserts",
};
const viewDirections = { iso: [1, 0.75, 1.25], front: [1, .001, 0],
  side: [0, .001, 1], top: [.001, 1, .001] };

async function run() {
  const bytes = Uint8Array.from(atob($("meshes").textContent.trim()), (c) => c.charCodeAt(0));
  const unpacked = new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
  const parts = await new Response(unpacked).json();
  const stage = $("stage");
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  stage.prepend(renderer.domElement);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color("#dce6e1");
  scene.add(new THREE.HemisphereLight("#ffffff", "#567568", 2.2));
  for (const [color, strength, xyz] of [
    ["#fff4df", 3.0, [180, 300, 130]], ["#d5e7ff", 1.4, [-190, 80, -150]],
  ]) {
    const lamp = new THREE.DirectionalLight(color, strength);
    lamp.position.set(...xyz);
    scene.add(lamp);
  }
  const camera = new THREE.PerspectiveCamera(35, 1, 1, 2500);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.minDistance = 28;
  controls.maxDistance = 1800;
  const grid = new THREE.GridHelper(620, 31, "#91a99f", "#bdcbc4");
  grid.position.y = -49;
  scene.add(grid);
  const sectionChecks = {};
  for (const [section, label] of Object.entries(sectionNames)) {
    const item = document.createElement("label");
    const input = document.createElement("input");
    input.type = "checkbox";
    input.checked = true;
    input.onchange = () => { isolated = false; apply(); };
    sectionChecks[section] = input;
    item.append(input, " ", label);
    $("sections").append(item);
  }
  const meshes = parts.map((part) => {
    const geom = new THREE.BufferGeometry();
    geom.setAttribute("position", new THREE.Float32BufferAttribute(part.v, 3));
    geom.setIndex(part.f);
    geom.computeVertexNormals();
    const material = new THREE.MeshStandardMaterial({ color: part.color, roughness: .67,
      metalness: part.section === "Fasteners" ? .35 : 0 });
    const mesh = new THREE.Mesh(geom, material);
    mesh.userData.part = part;
    scene.add(mesh);
    return mesh;
  });
  let selected = "";
  let isolated = false;
  let view = "iso";
  function available(part) {
    const variant = Number($("height").value) === 24 ? "high" : "lowmid";
    return part.variant === null || part.variant === variant;
  }
  function fillParts() {
    const select = $("part");
    select.replaceChildren(new Option("Select a part", ""));
    for (const [section, label] of Object.entries(sectionNames)) {
      const opts = document.createElement("optgroup");
      opts.label = label;
      const items = parts.filter((item) => item.section === section && available(item));
      for (const item of items) {
        const name = section === "Fasteners" ? `${item.label} · ${item.id.split("-").at(-1) * 1 + 1}` : item.label;
        opts.append(new Option(name, item.id));
      }
      select.append(opts);
    }
    if (!parts.some((p) => p.id === selected && available(p))) selected = "";
    select.value = selected;
  }
  function apply() {
    const spread = Number($("explode").value) / 100;
    const height = Number($("height").value);
    $("amount").value = `${Math.round(100 * spread)}%`;
    for (const mesh of meshes) {
      const part = mesh.userData.part;
      const [x, y, z] = part.center;
      mesh.visible = available(part) && (isolated ? part.id === selected : sectionChecks[part.section].checked);
      mesh.position.set(x, y + (part.moving ? height : 0), z);
      const sx = Math.sign(x) || 1;
      const sz = Math.sign(z) || 1;
      const isUpper = y > 85;
      const offsets = {
        Chassis: [x * .58, (y - 76) * .18, sz * (Math.abs(z) > 40 ? 50 : 16)],
        Drive: [0, -15, sz * 88],
        Boards: [sx * 52, 5, z * .35],
        Pack: [-11, 61, 0],
        Switch: [sx * 18, 92, z * .35],
        Holders: [sx * 25, isUpper ? 45 : -34, 0],
        Fasteners: [sx * 25, isUpper ? 45 : -34, sz * (part.label.includes("screw") ? 91 : 43)],
      };
      mesh.position.addScaledVector(new THREE.Vector3(...offsets[part.section]), spread);
      mesh.material.emissive.setHex(part.id === selected ? 0x1a7c70 : 0);
      mesh.material.emissiveIntensity = .38;
    }
    const chosen = parts.find((p) => p.id === selected);
    $("isolate").disabled = !chosen;
    $("status").textContent = chosen ? chosen.label : "Select a part in the model or list.";
  }
  function fit(newView = view) {
    view = newView;
    const visible = meshes.filter((mesh) => mesh.visible);
    if (!visible.length) return;
    scene.updateMatrixWorld(true);
    const box = new THREE.Box3();
    for (const mesh of visible) box.expandByObject(mesh);
    const sphere = box.getBoundingSphere(new THREE.Sphere());
    const ratio = Math.min(camera.aspect, 1);
    const distance = sphere.radius / Math.sin(THREE.MathUtils.degToRad(camera.fov / 2) * ratio) * 1.12;
    controls.target.copy(sphere.center);
    camera.position.copy(sphere.center).addScaledVector(new THREE.Vector3(...viewDirections[view]).normalize(), distance);
    controls.update();
  }
  function resize() {
    const width = stage.clientWidth;
    const height = stage.clientHeight;
    camera.aspect = width / Math.max(1, height);
    camera.updateProjectionMatrix();
    renderer.setSize(width, height, false);
  }
  $("part").onchange = () => { selected = $("part").value; isolated = false; apply(); };
  $("explode").oninput = () => { apply(); fit(); };
  $("height").onchange = () => { fillParts(); isolated = false; apply(); };
  $("isolate").onclick = () => { isolated = true; apply(); fit(); };
  $("show").onclick = () => {
    isolated = false;
    selected = "";
    $("part").value = "";
    for (const input of Object.values(sectionChecks)) input.checked = true;
    apply(); fit();
  };
  for (const button of document.querySelectorAll("[data-view]")) {
    button.onclick = () => fit(button.dataset.view);
  }
  let down;
  renderer.domElement.addEventListener("pointerdown", (event) => { down = [event.clientX, event.clientY]; });
  renderer.domElement.addEventListener("pointerup", (event) => {
    if (!down || Math.hypot(event.clientX - down[0], event.clientY - down[1]) > 5) return;
    const bounds = renderer.domElement.getBoundingClientRect();
    const cursor = new THREE.Vector2(2 * (event.clientX - bounds.left) / bounds.width - 1,
      1 - 2 * (event.clientY - bounds.top) / bounds.height);
    const ray = new THREE.Raycaster();
    ray.setFromCamera(cursor, camera);
    const [hit] = ray.intersectObjects(meshes.filter((mesh) => mesh.visible));
    if (hit) {
      selected = hit.object.userData.part.id;
      $("part").value = selected;
      apply();
    }
  });
  new ResizeObserver(resize).observe(stage);
  fillParts(); resize(); apply(); fit();
  renderer.setAnimationLoop(() => { controls.update(); renderer.render(scene, camera); });
}

run().catch((error) => { $("status").textContent = `Viewer could not open the assembly. ${error.message}`; });
