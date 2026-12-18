/**
 * Ceros Zero-Backend Browser CAD Studio (`docs/playground/app.js`).
 * Executes bilingual Rhino Python & JavaScript `rs.*` scripts directly inside `ceros_wasm.wasm`,
 * rendering interactive 3D PBR `.glb` (via Three.js with offline fallback), zero-GPU 2x SSAA Studio PNG,
 * 4-view hidden-line engineering SVG blueprints, and ISO 10303-21 STEP AP214 B-Rep previews.
 */

import { CerosSession } from "./ceros_client.js";

const PRESETS = [
  {
    id: "l_bracket",
    label: "Aluminum L-Bracket [@param] [Py]",
    slug: "machined_l_bracket",
    lang: "py",
    code: `"""Machined aluminum L-bracket: extruded polyline with automatic CreaseSplitting, concave fillet, and bolt bore."""
import rhinoscriptsyntax as rs

LEG_X = 45.0 # @param min=26 max=80 step=1
LEG_Z = 40.0 # @param min=24 max=80 step=1
WIDTH = 30.0 # @param min=18 max=60 step=2
FILLET_R = 4.0 # @param min=1.5 max=8.0 step=0.5

pts = [[0, 0, 0], [LEG_X, 0, 0], [LEG_X, 0, 8], [8, 0, 8], [8, 0, LEG_Z], [0, 0, LEG_Z], [0, 0, 0]]
profile = rs.AddPolyline(pts)
bracket = rs.ExtrudeCurveStraight(profile, [0, 0, 0], [0, WIDTH, 0])
rs.DeleteObject(profile)

rs.CapPlanarHoles(bracket)
rs.FilletEdges(bracket, "concave", FILLET_R)

hole = rs.AddCylinder([LEG_X - 15.0, WIDTH * 0.5, -2], 14, 4.5)
bracket = rs.BooleanDifference(bracket, hole)[0]

rs.ObjectName(bracket, "machined_l_bracket")
rs.ObjectColor(bracket, "aluminum")
rs.ObjectMaterial(bracket, metallic=0.82, roughness=0.26)`,
  },
  {
    id: "gridfinity_maker",
    label: "3D-Print Gridfinity & Snap-Fit [@param] [Py]",
    slug: "gridfinity_snap_organizer",
    lang: "py",
    code: `"""Pure-Rust 3D-printing kit: Gridfinity stepped magnet base + FDM heat-set boss + 45° cantilever snap-fits."""
import rhinoscriptsyntax as rs

UX = 2 # @param min=1 max=3 step=1
WALL_H = 18.0 # @param min=12 max=36 step=2
SNAP_H = 11.0 # @param min=8 max=18 step=1

rs.PrintProfile(process="fdm", nozzle=0.4, layer=0.2)
base = rs.AddMount("gridfinity", ux=UX, uy=1, magnet_holes=True)

# Add central M3 Voron brass heat-set insert standoff boss
rs.AddBoss(base, "top", diameter=10.0, height=WALL_H, at=[0, 0])
rs.AddHole(base, "top", at=[0, 0], spec="M3", kind="heat_set", depth=10.0)

# Dual opposing 45° self-supporting cantilever snap-fit latches
span = UX * 21.0 - 5.5
rs.AddSnapFit(base, "top", at=[-span, 0], width=8.0, height=SNAP_H, overhang=1.2, dir=[-1, 0])
rs.AddSnapFit(base, "top", at=[span, 0], width=8.0, height=SNAP_H, overhang=1.2, dir=[1, 0])`,
  },
  {
    id: "flange",
    label: "Machined Steel Flange [JS]",
    slug: "machined_flange",
    lang: "js",
    code: `// Precision mechanical flange: B-Rep booleans + semantic rolling-ball edge fillets
const base = rs.addCylinder([0, 0, 0], 10, 42);
const hub = rs.addCylinder([0, 0, 8], 22, 20);
let body = rs.booleanUnion([base, hub])[0];

// Center bore
const bore = rs.addCylinder([0, 0, -2], 36, 11);
body = rs.booleanDifference(body, bore)[0];

// 6 bolt holes on PCD = 62 mm (radius 31 mm)
const bolts = [];
for (let i = 0; i < 6; i++) {
  const a = (i * Math.PI * 2) / 6;
  bolts.push(rs.addCylinder([31 * Math.cos(a), 31 * Math.sin(a), -2], 14, 4.2));
}
body = rs.booleanDifference(body, bolts)[0];

// Fillet the top hub rim semantically
rs.filletEdges(body, "top_rim", 1.8);
rs.objectName(body, "machined_flange");
rs.objectColor(body, "steel");
rs.objectMaterial(body, 0.78, 0.28);

return { part: body, volume_mm3: Math.round(rs.surfaceVolume(body)[0]) };`,
  },
  {
    id: "mug_assembly",
    label: "Mug & Copper Coaster Assembly [Py]",
    slug: "mug_assembly",
    lang: "py",
    code: `"""Multi-part studio mug + coaster assembly exercising booleans, sweep/pipe handle, and CONTACT lint."""
import rhinoscriptsyntax as rs

# Coaster base
coaster = rs.AddCylinder([0, 0, 0], 4.0, 44.0)
rs.FilletEdges(coaster, "top_rim", 1.2)
rs.ObjectName(coaster, "coaster")
rs.ObjectColor(coaster, "copper")
rs.ObjectMaterial(coaster, metallic=0.72, roughness=0.32)

# Mug body hollowed by boolean difference, then placed flush onto coaster top
outer = rs.AddCylinder([0, 0, 0], 76.0, 36.0)
inner = rs.AddCylinder([0, 0, 6.0], 74.0, 31.5)
mug = rs.BooleanDifference(outer, inner)[0]

# Swept ergonomic handle fused onto mug
arch = rs.AddInterpCurve([
    [33.0, 0.0, 58.0],
    [54.0, 0.0, 52.0],
    [56.0, 0.0, 30.0],
    [33.0, 0.0, 20.0],
])
handle = rs.AddPipe(arch, [0.0, 1.0], [4.8, 4.8], cap=1)[0]
rs.DeleteObject(arch)

mug = rs.BooleanUnion([mug, handle])[0]
rs.PlaceOn(mug, coaster, "top")
rs.ObjectName(mug, "ceramic_mug")
rs.ObjectColor(mug, "#E8E4DC")
rs.ObjectMaterial(mug, metallic=0.05, roughness=0.30)`,
  },
  {
    id: "twisted_bottle",
    label: "Twisted 4-Lobed Perfume Bottle [Py]",
    slug: "twisted_bottle",
    lang: "py",
    code: `"""Freeform twisted 4-lobed NURBS bottle: multi-section cubic loft + boolean neck & hollow bore."""
import math
import rhinoscriptsyntax as rs

rings = []
for z, r, twist_deg, lobe in [
    (0.0, 22.0, 0.0, 0.22),
    (22.0, 26.0, 18.0, 0.18),
    (52.0, 17.0, 38.0, 0.12),
    (74.0, 10.5, 55.0, 0.04),
]:
    pts = []
    n = 16
    for i in range(n):
        a = 2.0 * math.pi * i / n
        rad = r * (1.0 + lobe * math.cos(4.0 * a))
        ang = a + math.radians(twist_deg)
        pts.append([rad * math.cos(ang), rad * math.sin(ang), z])
    pts.append(pts[0])
    rings.append(rs.AddInterpCurve(pts))

bottle = rs.AddLoftSrf(rings)[0]
rs.DeleteObjects(rings)
rs.CapPlanarHoles(bottle)

neck = rs.AddCylinder([0, 0, 72], 14, 8.5)
bottle = rs.BooleanUnion([bottle, neck])[0]

bore = rs.AddCylinder([0, 0, 10], 80, 6.2)
bottle = rs.BooleanDifference(bottle, bore)[0]

rs.ObjectName(bottle, "twisted_bottle")
rs.ObjectColor(bottle, "#2E86AB")
rs.ObjectMaterial(bottle, metallic=0.15, roughness=0.22)`,
  },
  {
    id: "vase",
    label: "Thickened Ceramic Vase [Py]",
    slug: "ceramic_vase",
    lang: "py",
    code: `"""Freeform ribbed ceramic vase: NURBS interpolation, revolve, and thickened solid shell."""
import rhinoscriptsyntax as rs

profile = rs.AddInterpCurve([
    [16.0, 0.0, 0.0],
    [26.0, 0.0, 18.0],
    [15.0, 0.0, 46.0],
    [20.0, 0.0, 68.0],
])

outer = rs.AddRevSrf(profile, [[0, 0, 0], [0, 0, 1]])
vase = rs.OffsetSurface(outer, -2.2, create_solid=True)

# Add a flush base disk seated cleanly via relational PlaceOn
foot = rs.AddCylinder([0, 0, 0], 3.5, 15.0)
rs.PlaceOn(vase, foot, "top")
rs.ObjectName(vase, "vase_body")
rs.ObjectColor(vase, "#4E7FA8")
rs.ObjectMaterial(vase, metallic=0.08, roughness=0.28)

rs.ObjectName(foot, "vase_foot")
rs.ObjectColor(foot, "#2F3640")
rs.ObjectMaterial(foot, metallic=0.15, roughness=0.55)

rs.DeleteObject(profile)
rs.DeleteObject(outer)`,
  },
  {
    id: "shelled_enclosure",
    label: "Shelled & Chamfered Enclosure [Py]",
    slug: "instrument_enclosure",
    lang: "py",
    code: `"""Multi-face shelled aluminum instrument enclosure with semantic vertical edge chamfers."""
import rhinoscriptsyntax as rs

box = rs.AddBox([0, 0, 0], 50, 36, 22)
rs.ChamferEdges(box, "vertical", 3.5)
rs.Shell(box, "top", 2.5)

rs.ObjectName(box, "instrument_enclosure")
rs.ObjectColor(box, "steel")
rs.ObjectMaterial(box, metallic=0.80, roughness=0.26)`,
  },
  {
    id: "threaded_stud",
    label: "ISO Metric M12 Threaded Stud [Py]",
    slug: "iso_metric_stud",
    lang: "py",
    code: `"""Watertight closed solid ISO-metric 60° helical V-thread stud on a hex base."""
import math
import rhinoscriptsyntax as rs

hex_pts = [[11 * math.cos(i * math.pi / 3), 11 * math.sin(i * math.pi / 3), 0] for i in range(6)]
hex_pts.append(hex_pts[0])
hc = rs.AddPolyline(hex_pts)
head = rs.ExtrudeCurveStraight(hc, [0, 0, 0], [0, 0, 7])
rs.DeleteObject(hc)
rs.CapPlanarHoles(head)

thread = rs.AddThread([0, 0, 7], 6.0, 1.75, 16.0)

rs.ObjectName(head, "hex_head")
rs.ObjectColor(head, "steel")
rs.ObjectMaterial(head, metallic=0.82, roughness=0.25)

rs.ObjectName(thread, "m12_thread")
rs.ObjectColor(thread, "brass")
rs.ObjectMaterial(thread, metallic=0.85, roughness=0.22)`,
  },
];

// DOM Elements
const presetSelect = /** @type {HTMLSelectElement} */ (document.getElementById("preset-select"));
const runBtn = /** @type {HTMLButtonElement} */ (document.getElementById("run-btn"));
const undoBtn = /** @type {HTMLButtonElement} */ (document.getElementById("undo-btn"));
const specBtn = /** @type {HTMLButtonElement} */ (document.getElementById("spec-btn"));
const resetOnRunInput = /** @type {HTMLInputElement} */ (document.getElementById("reset-on-run"));
const codeEditor = /** @type {HTMLTextAreaElement} */ (document.getElementById("code-editor"));
const lineGutter = /** @type {HTMLElement} */ (document.getElementById("line-gutter"));
const langPill = /** @type {HTMLElement} */ (document.getElementById("lang-pill"));
const paramSlidersPanel = /** @type {HTMLElement} */ (document.getElementById("param-sliders-panel"));
const paramCountBadge = /** @type {HTMLElement} */ (document.getElementById("param-count-badge"));
const paramSlidersList = /** @type {HTMLElement} */ (document.getElementById("param-sliders-list"));
const engineStatus = /** @type {HTMLElement} */ (document.getElementById("engine-status"));
const errorBanner = /** @type {HTMLElement} */ (document.getElementById("error-banner"));
const consoleOutput = /** @type {HTMLElement} */ (document.getElementById("console-output"));
const partsTbody = /** @type {HTMLElement} */ (document.getElementById("parts-tbody"));

const metricTime = /** @type {HTMLElement} */ (document.getElementById("metric-time"));
const metricParts = /** @type {HTMLElement} */ (document.getElementById("metric-parts"));
const metricVolume = /** @type {HTMLElement} */ (document.getElementById("metric-volume"));
const metricArea = /** @type {HTMLElement} */ (document.getElementById("metric-area"));
const lintPill = /** @type {HTMLElement} */ (document.getElementById("lint-pill"));
const bgToggleBtn = /** @type {HTMLButtonElement} */ (document.getElementById("bg-toggle-btn"));
const bgToggleLabel = /** @type {HTMLElement} */ (document.getElementById("bg-toggle-label"));

const studioPngImg = /** @type {HTMLImageElement} */ (document.getElementById("studio-png-img"));
const blueprintSvgWrap = /** @type {HTMLElement} */ (document.getElementById("blueprint-svg-wrap"));
const stepMeta = /** @type {HTMLElement} */ (document.getElementById("step-meta"));
const stepCodePre = /** @type {HTMLElement} */ (document.getElementById("step-code-pre"));
const copyStepBtn = /** @type {HTMLButtonElement} */ (document.getElementById("copy-step-btn"));

const threeContainer = /** @type {HTMLElement} */ (document.getElementById("three-container"));
const threeFallbackNote = /** @type {HTMLElement} */ (document.getElementById("three-fallback-note"));
const fitCameraBtn = /** @type {HTMLButtonElement} */ (document.getElementById("fit-camera-btn"));
const wireframeBtn = /** @type {HTMLButtonElement} */ (document.getElementById("wireframe-btn"));
const autorotateBtn = /** @type {HTMLButtonElement} */ (document.getElementById("autorotate-btn"));

const specDialog = /** @type {HTMLDialogElement} */ (document.getElementById("spec-dialog"));
const specContent = /** @type {HTMLElement} */ (document.getElementById("spec-content"));
const closeSpecBtn = /** @type {HTMLButtonElement} */ (document.getElementById("close-spec-btn"));

// Studio State
/** @type {CerosSession | null} */
let session = null;
let currentSlug = PRESETS[0].slug;
let activeTab = "3d";
let activePngView = "quad";
let activePngStyle = "studio";
let pngObjectUrl = null;
let sceneGeneration = 0;

/** Per-generation lazy viewport cache so tab switches are instant */
let viewCache = {
  gen: -1,
  glbRendered: false,
  pngViews: new Map(),
  svgMarkup: null,
  stepText: null,
};

// Three.js Viewer State (lazy-loaded with graceful offline fallback)
let threeCtx = null;
let threeFailed = false;
let wireframeEnabled = false;

function formatNum(n, digits = 1) {
  if (n == null || !Number.isFinite(n)) return "—";
  return Number(n).toLocaleString("en-US", {
    minimumFractionDigits: digits,
    maximumFractionDigits: digits,
  });
}

function detectLanguage(src) {
  if (/\b(import\s+rhinoscriptsyntax|def\s+\w+|elif\b|"""|for\s+\w+\s+in\s+range)/.test(src) || /^\s*#/m.test(src)) {
    return "Rhino Python · rs.*";
  }
  return "JavaScript · rs.*";
}

function updateEditorGutter() {
  const lines = codeEditor.value.split("\n").length;
  let out = "";
  for (let i = 1; i <= lines; i++) {
    out += i + (i < lines ? "\n" : "");
  }
  lineGutter.textContent = out;
  langPill.textContent = detectLanguage(codeEditor.value);
}

// ============================================================================
// Automatic `# @param min=... max=... step=...` Live Parameter Sliders
// ============================================================================

const PARAM_LINE_RE =
  /^(\s*(?:(?:const|let|var)\s+)?([A-Za-z_][A-Za-z0-9_]*)\s*=\s*)(-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)(\s*;?\s*(?:#|\/\/)\s*@param\b(.*)$)/;

function countStepDecimals(stepStr) {
  if (!stepStr) return 0;
  const dotIdx = stepStr.indexOf(".");
  return dotIdx === -1 ? 0 : Math.min(6, stepStr.length - dotIdx - 1);
}

function parseParamAnnotations(src) {
  const lines = src.split("\n");
  const out = [];
  for (let i = 0; i < lines.length; i++) {
    const m = PARAM_LINE_RE.exec(lines[i]);
    if (!m) continue;
    const [, prefix, varName, numLiteral, suffix, metaStr] = m;
    const value = Number(numLiteral);
    if (!Number.isFinite(value)) continue;

    const kv = {};
    const attrRe = /([A-Za-z_]\w*)\s*[=:]\s*(?:"([^"]*)"|'([^']*)'|([^\s,;]+))/g;
    let am;
    while ((am = attrRe.exec(metaStr)) !== null) {
      kv[am[1].toLowerCase()] = am[2] ?? am[3] ?? am[4];
    }

    const hasDotInLiteral = numLiteral.includes(".");
    const min = kv.min != null && Number.isFinite(Number(kv.min))
      ? Number(kv.min)
      : (value >= 0 ? 0 : value * 2);
    const max = kv.max != null && Number.isFinite(Number(kv.max))
      ? Number(kv.max)
      : (value === 0 ? 10 : Math.max(min + 1, Math.abs(value) * 2));
    const stepRaw = kv.step ?? (hasDotInLiteral ? "1" : "1");
    const stepNum = Number(stepRaw);
    const step = Number.isFinite(stepNum) && stepNum > 0 ? stepNum : (hasDotInLiteral ? 0.5 : 1);
    const decimals = Math.max(
      countStepDecimals(kv.step ?? ""),
      !kv.step && hasDotInLiteral ? countStepDecimals(numLiteral) : 0
    );

    out.push({
      lineIndex: i,
      name: varName,
      label: kv.label || varName,
      value,
      preserveTrailingZero: hasDotInLiteral && decimals === 0,
      prefix,
      suffix,
      min: Math.min(min, value),
      max: Math.max(max, value),
      step,
      decimals,
    });
  }
  return out;
}

function formatParamLiteral(num, decimals, preserveTrailingZero) {
  if (decimals > 0) {
    return Number(num.toFixed(decimals)).toFixed(decimals);
  }
  const rounded = Math.round(num);
  return preserveTrailingZero ? `${rounded}.0` : String(rounded);
}

let renderedParamSig = "";
let liveParamTimer = null;

function scheduleLiveParamEval() {
  if (liveParamTimer) clearTimeout(liveParamTimer);
  liveParamTimer = setTimeout(() => {
    liveParamTimer = null;
    executeCurrentScript({ fromSlider: true });
  }, 32);
}

function syncParamSlidersFromCode(forceRebuild = false) {
  if (!paramSlidersPanel || !paramSlidersList) return;
  const params = parseParamAnnotations(codeEditor.value);
  if (params.length === 0) {
    paramSlidersPanel.hidden = true;
    renderedParamSig = "";
    paramSlidersList.innerHTML = "";
    return;
  }

  paramSlidersPanel.hidden = false;
  if (paramCountBadge) {
    paramCountBadge.textContent = String(params.length);
  }

  const sig = params
    .map((p) => `${p.lineIndex}:${p.name}:${p.min}:${p.max}:${p.step}:${p.label}:${p.decimals}:${p.preserveTrailingZero}`)
    .join("|");

  if (!forceRebuild && sig === renderedParamSig) {
    const rows = paramSlidersList.querySelectorAll(".param-row");
    params.forEach((p, idx) => {
      const row = rows[idx];
      if (!row) return;
      const input = /** @type {HTMLInputElement | null} */ (row.querySelector(".param-range"));
      const badge = row.querySelector(".param-val");
      const formatted = formatParamLiteral(p.value, p.decimals, p.preserveTrailingZero);
      if (input && document.activeElement !== input) {
        input.value = String(p.value);
      }
      if (badge) badge.textContent = formatted;
    });
    return;
  }

  renderedParamSig = sig;
  paramSlidersList.innerHTML = "";

  for (const p of params) {
    const row = document.createElement("div");
    row.className = "param-row";

    const nameEl = document.createElement("span");
    nameEl.className = "param-name";
    nameEl.textContent = p.label;
    nameEl.title = `${p.name} (min=${p.min}, max=${p.max}, step=${p.step})`;

    const slider = document.createElement("input");
    slider.type = "range";
    slider.className = "param-range";
    slider.min = String(p.min);
    slider.max = String(p.max);
    slider.step = String(p.step);
    slider.value = String(p.value);
    slider.setAttribute("aria-label", p.label);

    const valEl = document.createElement("span");
    valEl.className = "param-val";
    valEl.textContent = formatParamLiteral(p.value, p.decimals, p.preserveTrailingZero);

    slider.addEventListener("input", () => {
      const nextNum = Number(slider.value);
      if (!Number.isFinite(nextNum)) return;
      const formatted = formatParamLiteral(nextNum, p.decimals, p.preserveTrailingZero);
      valEl.textContent = formatted;

      const lines = codeEditor.value.split("\n");
      const curMatch = PARAM_LINE_RE.exec(lines[p.lineIndex] ?? "");
      if (curMatch) {
        lines[p.lineIndex] = `${curMatch[1]}${formatted}${curMatch[4]}`;
      } else {
        lines[p.lineIndex] = `${p.prefix}${formatted}${p.suffix}`;
      }
      codeEditor.value = lines.join("\n");
      scheduleLiveParamEval();
    });

    row.append(nameEl, slider, valEl);
    paramSlidersList.appendChild(row);
  }
}

// ============================================================================
// Three.js Interactive PBR GLB Viewer (with Offline Fallback)
// ============================================================================

async function ensureThreeViewer() {
  if (threeCtx) return threeCtx;
  if (threeFailed) return null;

  try {
    const [THREE, { OrbitControls }, { GLTFLoader }, { RoomEnvironment }] = await Promise.all([
      import("three"),
      import("three/addons/controls/OrbitControls.js"),
      import("three/addons/loaders/GLTFLoader.js"),
      import("three/addons/environments/RoomEnvironment.js"),
    ]);

    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.08;
    threeContainer.innerHTML = "";
    threeContainer.appendChild(renderer.domElement);

    const scene = new THREE.Scene();
    const pmrem = new THREE.PMREMGenerator(renderer);
    scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    pmrem.dispose();

    const camera = new THREE.PerspectiveCamera(38, 1, 0.0005, 500);
    camera.position.set(0.14, 0.11, 0.16);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.07;
    controls.autoRotate = false;
    controls.autoRotateSpeed = 1.6;

    const keyLight = new THREE.DirectionalLight(0xffffff, 1.35);
    keyLight.position.set(3, 5, 4);
    scene.add(keyLight);

    const rimLight = new THREE.DirectionalLight(0xdbeafe, 0.65);
    rimLight.position.set(-4, 2, -3);
    scene.add(rimLight);

    const gridGroup = new THREE.Group();
    scene.add(gridGroup);

    const modelGroup = new THREE.Group();
    scene.add(modelGroup);

    const applyTheme = () => {
      const isDark = document.body.dataset.viewportTheme === "dark";
      scene.background = new THREE.Color(isDark ? 0x14181f : 0xf4f3ef);
      gridGroup.clear();
      const grid = new THREE.GridHelper(
        0.4,
        20,
        isDark ? 0x3b475c : 0xb9b5aa,
        isDark ? 0x222a36 : 0xdad7ce
      );
      gridGroup.add(grid);
    };
    applyTheme();

    const resize = () => {
      const rect = threeContainer.getBoundingClientRect();
      const w = Math.max(1, Math.floor(rect.width));
      const h = Math.max(1, Math.floor(rect.height));
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h, false);
    };
    new ResizeObserver(resize).observe(threeContainer);
    resize();

    const fitCamera = () => {
      const box = new THREE.Box3().setFromObject(modelGroup);
      if (box.isEmpty()) return;
      const center = box.getCenter(new THREE.Vector3());
      const size = box.getSize(new THREE.Vector3());
      const maxDim = Math.max(size.x, size.y, size.z, 1e-4);
      const dist = (maxDim / (2 * Math.tan((camera.fov * Math.PI) / 360))) * 1.65;

      camera.near = Math.max(1e-5, dist / 200);
      camera.far = Math.max(10, dist * 50);
      camera.position.set(center.x + dist * 0.72, center.y + dist * 0.56, center.z + dist * 0.78);
      camera.updateProjectionMatrix();

      controls.target.copy(center);
      controls.update();

      // Seat subtle studio grid cleanly at bottom of model bounding box
      gridGroup.position.y = box.min.y - maxDim * 0.002;
      gridGroup.scale.setScalar(Math.max(0.25, (maxDim * 3.2) / 0.4));
    };

    const setWireframe = (enabled) => {
      modelGroup.traverse((child) => {
        if (child.isMesh && child.material) {
          const mats = Array.isArray(child.material) ? child.material : [child.material];
          for (const m of mats) {
            m.wireframe = enabled;
          }
        }
      });
    };

    const animate = () => {
      requestAnimationFrame(animate);
      if (activeTab === "3d") {
        controls.update();
        renderer.render(scene, camera);
      }
    };
    animate();

    threeCtx = {
      THREE,
      gltfLoader: new GLTFLoader(),
      modelGroup,
      controls,
      applyTheme,
      resize,
      fitCamera,
      setWireframe,
    };
    return threeCtx;
  } catch (err) {
    threeFailed = true;
    threeFallbackNote.hidden = false;
    threeFallbackNote.textContent =
      "3D WebGL / CDN offline — switched to zero-GPU 4-View Studio PNG renderer.";
    console.warn("Three.js viewer unavailable, falling back to zero-GPU Studio PNG:", err);
    return null;
  }
}

async function render3dViewport() {
  if (!session) return;
  if (viewCache.gen === sceneGeneration && viewCache.glbRendered) {
    threeCtx?.resize();
    return;
  }
  const ctx = await ensureThreeViewer();
  if (!ctx) {
    switchTab("png");
    return;
  }

  const { THREE, gltfLoader, modelGroup, fitCamera, setWireframe } = ctx;
  modelGroup.clear();

  if (session.listObjects().length === 0) {
    viewCache.glbRendered = true;
    return;
  }

  const glbBytes = session.exportBytes("glb", { unit: "mm" });
  const gltf = await new Promise((resolve, reject) => {
    gltfLoader.parse(
      glbBytes.buffer.slice(glbBytes.byteOffset, glbBytes.byteOffset + glbBytes.byteLength),
      "",
      resolve,
      reject
    );
  });

  // Add subtle CAD feature-edge lines for crisp industrial clarity
  const edgeMat = new THREE.LineBasicMaterial({
    color: 0x1e2530,
    transparent: true,
    opacity: 0.34,
  });
  const meshes = [];
  gltf.scene.traverse((node) => {
    if (node.isMesh && node.geometry) {
      if (node.material) {
        node.material.side = THREE.DoubleSide;
      }
      meshes.push(node);
    }
  });
  for (const mesh of meshes) {
    const edgesGeom = new THREE.EdgesGeometry(mesh.geometry, 28);
    const lines = new THREE.LineSegments(edgesGeom, edgeMat);
    mesh.add(lines);
  }

  modelGroup.add(gltf.scene);
  setWireframe(wireframeEnabled);
  ctx.resize();
  fitCamera();
  viewCache.glbRendered = true;
}

// ============================================================================
// Zero-GPU PNG, Blueprint SVG, and STEP AP214 Tabs
// ============================================================================

function renderPngViewport() {
  if (!session) return;
  const cacheKey = `${activePngStyle}:${activePngView}`;
  let url = viewCache.pngViews.get(cacheKey);
  if (!url) {
    const [w, h] = activePngStyle === "diag" ? [1600, 1200] : [1120, 840];
    const pngBytes = session.renderPng(activePngView, w, h, undefined, activePngStyle);
    const blob = new Blob([pngBytes], { type: "image/png" });
    url = URL.createObjectURL(blob);
    viewCache.pngViews.set(cacheKey, url);
  }
  studioPngImg.src = url;
}

function renderSvgViewport() {
  if (!session) return;
  if (!viewCache.svgMarkup) {
    viewCache.svgMarkup = session.drawSvg(currentSlug);
  }
  blueprintSvgWrap.innerHTML = viewCache.svgMarkup;
}

function renderStepViewport() {
  if (!session) return;
  if (viewCache.stepText == null) {
    const stepBytes = session.exportBytes("step", { unit: "mm", title: currentSlug });
    viewCache.stepText = new TextDecoder("utf-8").decode(stepBytes);
  }
  const entityCount = (viewCache.stepText.match(/^#\d+=/gm) || []).length;
  const kb = (new Blob([viewCache.stepText]).size / 1024).toFixed(1);
  stepMeta.textContent = `ISO 10303-21 AP214 · ${entityCount.toLocaleString()} entities · ${kb} KB`;
  stepCodePre.textContent = viewCache.stepText;
}

function clearViewCache() {
  for (const url of viewCache.pngViews.values()) {
    URL.revokeObjectURL(url);
  }
  if (pngObjectUrl) {
    URL.revokeObjectURL(pngObjectUrl);
    pngObjectUrl = null;
  }
  viewCache = {
    gen: sceneGeneration,
    glbRendered: false,
    pngViews: new Map(),
    svgMarkup: null,
    stepText: null,
  };
}

async function refreshActiveViewport() {
  if (!session) return;
  if (activeTab === "3d") {
    await render3dViewport();
  } else if (activeTab === "png") {
    renderPngViewport();
  } else if (activeTab === "svg") {
    renderSvgViewport();
  } else if (activeTab === "step") {
    renderStepViewport();
  }
}

function switchTab(tabName) {
  activeTab = tabName;
  for (const btn of document.querySelectorAll(".tab-btn")) {
    const isMatch = btn.getAttribute("data-tab") === tabName;
    btn.classList.toggle("active", isMatch);
    btn.setAttribute("aria-selected", String(isMatch));
  }
  for (const panelId of ["3d", "png", "svg", "step"]) {
    const el = document.getElementById(`panel-${panelId}`);
    if (el) {
      el.hidden = panelId !== tabName;
      el.classList.toggle("active", panelId === tabName);
    }
  }
  refreshActiveViewport();
}

// ============================================================================
// Telemetry, Craftsmanship Lint Pill, & Parts Table
// ============================================================================

function updateTelemetryAndParts(elapsedMs, objects, lint) {
  metricTime.textContent = `${elapsedMs.toFixed(1)} ms`;

  const totalFaces = (lint?.objects ?? []).reduce((acc, o) => acc + (o.faces || 0), 0);
  metricParts.textContent =
    totalFaces > 0 ? `${objects.length} · ${totalFaces}f` : String(objects.length);

  let totalVol = 0;
  let hasVol = false;
  let totalArea = 0;
  let hasArea = false;

  for (const o of lint?.objects ?? []) {
    if (typeof o.volume === "number" && Number.isFinite(o.volume)) {
      totalVol += o.volume;
      hasVol = true;
    }
    if (typeof o.area === "number" && Number.isFinite(o.area)) {
      totalArea += o.area;
      hasArea = true;
    }
  }

  metricVolume.textContent = hasVol ? `${formatNum(totalVol, 1)} mm³` : "— mm³";
  metricArea.textContent = hasArea ? `${formatNum(totalArea, 1)} mm²` : "— mm²";

  // Build concise craftsmanship + contact lint badge
  if (!lint || objects.length === 0) {
    lintPill.className = "lint-pill lint-neutral";
    lintPill.textContent = "EMPTY SCENE";
  } else {
    const statuses = [...new Set(lint.objects.map((o) => o.status))];
    const relations = [...new Set((lint.relations ?? []).map((r) => r.relation.toUpperCase()))];
    const relSuffix = relations.length > 0 ? ` · ${relations.join("/")}` : "";

    if (!lint.ok || lint.error_count > 0) {
      lintPill.className = "lint-pill lint-fail";
      lintPill.textContent = `FAIL · ${statuses.join("/")}${relSuffix}`;
    } else if (lint.warning_count > 0) {
      lintPill.className = "lint-pill lint-warn";
      lintPill.textContent = `WARN · ${statuses.join("/")}${relSuffix}`;
    } else {
      lintPill.className = "lint-pill lint-pass";
      lintPill.textContent = `PASS · ${statuses.join("/")}${relSuffix}`;
    }
    lintPill.title = lint.summary;
  }

  // Populate Parts Table
  if (objects.length === 0) {
    partsTbody.innerHTML = `<tr><td colspan="6" class="empty-cell">No active objects in document.</td></tr>`;
    return;
  }

  const lintById = new Map((lint?.objects ?? []).map((o) => [o.id, o]));
  partsTbody.innerHTML = objects
    .map((obj) => {
      const l = lintById.get(obj.id);
      const rgb = Array.isArray(obj.color) ? `rgb(${obj.color[0]}, ${obj.color[1]}, ${obj.color[2]})` : "#8c9eb2";
      const label = escapeHtml(obj.name || obj.id);
      const faces = l?.faces ?? obj.faces ?? (obj.type === "surface" ? 1 : "—");
      const status = escapeHtml(l?.status ?? "—");
      const vol = l?.volume != null ? formatNum(l.volume, 1) : "—";
      const area = l?.area != null ? formatNum(l.area, 1) : "—";
      return `<tr>
        <td><span class="part-swatch" style="background:${rgb}"></span>${label}</td>
        <td>${escapeHtml(obj.type)}</td>
        <td>${faces}</td>
        <td>${status}</td>
        <td>${vol}</td>
        <td>${area}</td>
      </tr>`;
    })
    .join("");
}

function escapeHtml(s) {
  return String(s)
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;");
}

// ============================================================================
// Script Execution & 1-Click CAD Downloads
// ============================================================================

let isEvaluatingScript = false;
let pendingQueuedEval = false;

async function executeCurrentScript(opts = {}) {
  if (!session) return;
  if (isEvaluatingScript) {
    pendingQueuedEval = true;
    return;
  }
  isEvaluatingScript = true;
  if (!opts.fromSlider) {
    runBtn.disabled = true;
  }
  engineStatus.textContent = "Evaluating NURBS & B-Rep…";
  errorBanner.hidden = true;
  consoleOutput.hidden = true;

  if (!opts.fromSlider) {
    // Yield a micro-frame so button feedback renders cleanly before heavy boolean ops
    await new Promise((r) => setTimeout(r, 12));
  }

  const code = codeEditor.value;
  const reset = opts.fromSlider ? true : resetOnRunInput.checked;

  const t0 = performance.now();
  try {
    const result = session.runScript(code, { reset, lint: true });
    const elapsed = performance.now() - t0;
    const { run, objects, lint } = result;

    if (!run.ok) {
      const err = run.error;
      const loc = err?.line ? ` (line ${err.line}${err.col ? `:${err.col}` : ""})` : "";
      const hintLine = err?.hint ? `\nHint: ${err.hint}` : "";
      errorBanner.hidden = false;
      errorBanner.textContent = `AUTO-ROLLED BACK · [${err?.code ?? "ERROR"}]${loc}: ${err?.message ?? "Script failed."}${hintLine}`;
      engineStatus.textContent = `Rolled back in ${elapsed.toFixed(1)} ms`;
      return;
    }

    const lines = [...(run.logs ?? [])];
    if (run.value !== undefined && run.value !== null) {
      lines.push(`=> ${JSON.stringify(run.value)}`);
    }
    if (lines.length > 0) {
      consoleOutput.hidden = false;
      consoleOutput.textContent = lines.join("\n");
    }

    sceneGeneration += 1;
    clearViewCache();
    updateTelemetryAndParts(elapsed, objects, lint);
    engineStatus.textContent = `Ready · ${elapsed.toFixed(1)} ms`;
    await refreshActiveViewport();
  } catch (err) {
    errorBanner.hidden = false;
    errorBanner.textContent = err instanceof Error ? err.message : String(err);
    engineStatus.textContent = "Execution error";
  } finally {
    runBtn.disabled = false;
    isEvaluatingScript = false;
    if (pendingQueuedEval) {
      pendingQueuedEval = false;
      executeCurrentScript({ fromSlider: true });
    }
  }
}

function downloadBlob(bytes, filename, mimeType) {
  const blob = new Blob([bytes], { type: mimeType });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1500);
}

function handleExportClick(format) {
  if (!session) return;
  try {
    const base = currentSlug || "ceros_model";
    const metaByFormat = {
      step: { ext: "step", mime: "application/step" },
      "3dm": { ext: "3dm", mime: "application/octet-stream" },
      "3mf": { ext: "3mf", mime: "model/3mf" },
      glb: { ext: "glb", mime: "model/gltf-binary" },
      stl: { ext: "stl", mime: "model/stl" },
      obj: { ext: "obj", mime: "text/plain;charset=utf-8" },
      svg: { ext: "svg", mime: "image/svg+xml;charset=utf-8" },
      png: { ext: "png", mime: "image/png" },
    };
    const info = metaByFormat[format];
    if (!info) return;

    const bytes = session.exportBytes(format, {
      unit: "mm",
      view: activePngView,
      width: 1400,
      height: 1050,
      title: base,
    });
    downloadBlob(bytes, `${base}.${info.ext}`, info.mime);
  } catch (err) {
    errorBanner.hidden = false;
    errorBanner.textContent = `Export failed: ${err instanceof Error ? err.message : String(err)}`;
  }
}

// ============================================================================
// Event Wiring & Boot
// ============================================================================

for (const preset of PRESETS) {
  const opt = document.createElement("option");
  opt.value = preset.id;
  opt.textContent = preset.label;
  presetSelect.appendChild(opt);
}

presetSelect.addEventListener("change", () => {
  const found = PRESETS.find((p) => p.id === presetSelect.value);
  if (!found) return;
  currentSlug = found.slug;
  codeEditor.value = found.code;
  updateEditorGutter();
  syncParamSlidersFromCode(true);
  executeCurrentScript();
});

codeEditor.addEventListener("input", () => {
  updateEditorGutter();
  syncParamSlidersFromCode(false);
});
codeEditor.addEventListener("scroll", () => {
  lineGutter.scrollTop = codeEditor.scrollTop;
});

codeEditor.addEventListener("keydown", (e) => {
  if ((e.metaKey || e.ctrlKey) && e.key === "Enter") {
    e.preventDefault();
    executeCurrentScript();
    return;
  }
  if (e.key === "Tab") {
    e.preventDefault();
    const start = codeEditor.selectionStart;
    const end = codeEditor.selectionEnd;
    codeEditor.setRangeText("  ", start, end, "end");
    updateEditorGutter();
  }
});

window.addEventListener("keydown", (e) => {
  if ((e.metaKey || e.ctrlKey) && e.key === "Enter" && document.activeElement !== codeEditor) {
    e.preventDefault();
    executeCurrentScript();
  }
});

runBtn.addEventListener("click", () => executeCurrentScript());

undoBtn.addEventListener("click", async () => {
  if (!session) return;
  if (session.undo()) {
    sceneGeneration += 1;
    clearViewCache();
    const objects = session.listObjects();
    const lint = session.lint();
    updateTelemetryAndParts(0, objects, lint);
    engineStatus.textContent = "Undid last turn";
    await refreshActiveViewport();
  } else {
    engineStatus.textContent = "Nothing to undo";
  }
});

bgToggleBtn.addEventListener("click", () => {
  const next = document.body.dataset.viewportTheme === "light" ? "dark" : "light";
  document.body.dataset.viewportTheme = next;
  bgToggleLabel.textContent = next === "light" ? "#F4F3EF" : "#14181F";
  threeCtx?.applyTheme();
});

for (const tabBtn of document.querySelectorAll(".tab-btn")) {
  tabBtn.addEventListener("click", () => {
    const tab = tabBtn.getAttribute("data-tab");
    if (tab) switchTab(tab);
  });
}

for (const subBtn of document.querySelectorAll("[data-png-view]")) {
  subBtn.addEventListener("click", () => {
    const view = subBtn.getAttribute("data-png-view");
    if (!view) return;
    activePngView = view;
    for (const b of document.querySelectorAll("[data-png-view]")) {
      b.classList.toggle("active", b === subBtn);
    }
    renderPngViewport();
  });
}

for (const styleBtn of document.querySelectorAll("[data-png-style]")) {
  styleBtn.addEventListener("click", () => {
    const st = styleBtn.getAttribute("data-png-style");
    if (!st) return;
    activePngStyle = st;
    for (const b of document.querySelectorAll("[data-png-style]")) {
      b.classList.toggle("active", b === styleBtn);
    }
    renderPngViewport();
  });
}

for (const expBtn of document.querySelectorAll("[data-export]")) {
  expBtn.addEventListener("click", () => {
    const fmt = expBtn.getAttribute("data-export");
    if (fmt) handleExportClick(fmt);
  });
}

fitCameraBtn.addEventListener("click", () => threeCtx?.fitCamera());

wireframeBtn.addEventListener("click", () => {
  wireframeEnabled = !wireframeEnabled;
  wireframeBtn.textContent = `Wireframe: ${wireframeEnabled ? "On" : "Off"}`;
  threeCtx?.setWireframe(wireframeEnabled);
});

autorotateBtn.addEventListener("click", () => {
  if (!threeCtx) return;
  threeCtx.controls.autoRotate = !threeCtx.controls.autoRotate;
  autorotateBtn.textContent = `Turntable: ${threeCtx.controls.autoRotate ? "On" : "Off"}`;
});

copyStepBtn.addEventListener("click", async () => {
  if (!viewCache.stepText) return;
  await navigator.clipboard.writeText(viewCache.stepText);
  copyStepBtn.textContent = "Copied!";
  setTimeout(() => {
    copyStepBtn.textContent = "Copy STEP";
  }, 1400);
});

specBtn.addEventListener("click", () => {
  if (session && !specContent.textContent) {
    specContent.textContent = session.spec();
  }
  specDialog.showModal();
});

closeSpecBtn.addEventListener("click", () => specDialog.close());
specDialog.addEventListener("click", (e) => {
  if (e.target === specDialog) specDialog.close();
});

// Initialize Editor & Boot WebAssembly Session
codeEditor.value = PRESETS[0].code;
updateEditorGutter();
syncParamSlidersFromCode(true);

(async function boot() {
  try {
    const t0 = performance.now();
    session = await CerosSession.create("./ceros_wasm.wasm");
    const bootMs = (performance.now() - t0).toFixed(0);
    specContent.textContent = session.spec();
    engineStatus.textContent = `WASM kernel loaded (${bootMs} ms)`;
    await executeCurrentScript();
  } catch (err) {
    engineStatus.textContent = "WASM load failed";
    errorBanner.hidden = false;
    errorBanner.textContent =
      `Failed to load ./ceros_wasm.wasm: ${err instanceof Error ? err.message : String(err)}\n` +
      `Run \`node npm/scripts/build.mjs --stage-playground\` before serving docs/playground locally.`;
  }
})();
