import * as THREE from 'three';
import { framingBox } from './framing.js';
import { isRecording, joinedMapFor } from './joined-map.js';
import { OrbitControls } from './vendor/OrbitControls.js';

// Wire layouts (pcv-voxelstore/src/formats.rs). The overlay receives xyzi_q4_v2 (7 B)
// or xyz_rgb_i_v1 (18 B); the base layer requests q8_chunk_v3 (11 B, chunk-relative + first_spin)
// and falls back to q8_chunk_v2 (7 B) or v1.
const STRIDE = 18;
const Q4_STRIDE = 7;
const Q4_METERS = 0.004;
const Q8_STRIDE = 7;
const Q8_V3_STRIDE = 11;
const BASE_FORMAT_V2 = 'q8_chunk_v2';
const BASE_FORMAT = 'q8_chunk_v3';

// Live-overlay ring capacity. The overlay holds the newest chunk_update points at low
// latency; the accumulated, LOD'd world lives in the per-chunk base layer instead, so
// this only needs to cover what arrives between base refreshes. Oldest points wrap.
const CAPACITY = 1_000_000;

// ---------------------------------------------------------------- three setup
const app = document.getElementById('app');
const renderer = new THREE.WebGLRenderer({ antialias: false });
// Cap pixel ratio: point clouds are fill-rate bound, and rendering at full HiDPI
// (2x+) multiplies overdraw for little visual gain.
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
renderer.setSize(window.innerWidth, window.innerHeight);
app.appendChild(renderer.domElement);

// Points and helpers live in separate scenes: with EDL on, points render into an
// offscreen target whose alpha carries depth, and helpers are drawn afterwards against
// the depth the EDL pass restores. No scene.background — it would fill that alpha.
const BACKGROUND = new THREE.Color(0x0b0e13);
const scene = new THREE.Scene();
const helperScene = new THREE.Scene();

const camera = new THREE.PerspectiveCamera(60, window.innerWidth / window.innerHeight, 0.05, 5000);
camera.up.set(0, 0, 1); // lidar data is Z-up
camera.position.set(6, -6, 4);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;

// Reference grid on the XY plane + world axes.
const grid = new THREE.GridHelper(40, 40, 0x2a3550, 0x18202f);
grid.rotation.x = Math.PI / 2;
helperScene.add(grid);
helperScene.add(new THREE.AxesHelper(1));

// ------------------------------------------------------------ splat material
// Round splats sized in world units from the served LOD spacing: a chunk at level L
// carries points on a spacing_m grid, so a disc of ~1.4 × spacing (the cell diagonal)
// closes the surface at any distance without over-painting. The server already picks
// the level so that spacing projects to a few pixels; min/max px clamp the extremes.
// spacing 0 means "no known spacing" (the raw live overlay) → a fixed pixel size.
// Colour is written as-is (the u8 values are already display sRGB) and alpha carries
// log2 view depth for the EDL pass; 0 alpha means "no point here".
const MAX_GPU_LABELS = 16;
const defaultLabelPalette = Array.from({ length: MAX_GPU_LABELS }, () => new THREE.Vector3(0.4, 0.45, 0.55));
const splatUniforms = {
  uProjScale: { value: 1 }, // drawing-buffer px per metre at 1 m depth
  uScale: { value: 1.4 },
  uMinPx: { value: 1.5 },
  uMaxPx: { value: 48 },
  uFixedPx: { value: 2 },
  uMinSpin: { value: -1.0 },
  uMaxSpin: { value: 1e12 },
  uLabelMode: { value: 0.0 },
  uLabelPalette: { value: defaultLabelPalette },
  uLabelVisible: { value: new Array(MAX_GPU_LABELS).fill(1.0) },
};
const SPLAT_VERTEX = /* glsl */ `
  uniform float uProjScale, uScale, uMinPx, uMaxPx, uFixedPx, uSpacing, uMinSpin, uMaxSpin, uLabelMode;
  uniform vec3 uLabelPalette[16];
  uniform float uLabelVisible[16];
  attribute vec3 color;
  attribute float aFirstSpin;
  attribute float aLabel;
  varying vec3 vColor;
  varying float vLogDepth;
  void main() {
    if (aFirstSpin < uMinSpin || aFirstSpin > uMaxSpin) {
      gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
      gl_PointSize = 0.0;
      return;
    }
    int rawLid = int(floor(aLabel + 0.5));
    int lid = rawLid <= 0 ? 0 : (1 + int(mod(float(rawLid - 1), 15.0)));
    if (uLabelMode > 0.5 && uLabelVisible[lid] < 0.5) {
      gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
      gl_PointSize = 0.0;
      return;
    }
    vec4 mv = modelViewMatrix * vec4(position, 1.0);
    gl_Position = projectionMatrix * mv;
    float depth = max(-mv.z, 1e-4);
    gl_PointSize = uSpacing > 0.0
      ? clamp(uScale * uSpacing * uProjScale / depth, uMinPx, uMaxPx)
      : uFixedPx;
    vColor = uLabelMode > 0.5 ? uLabelPalette[lid] : color;
    vLogDepth = log2(depth) + 16.0; // > 0 for any depth past 15 µm
  }
`;
const SPLAT_FRAGMENT = /* glsl */ `
  varying vec3 vColor;
  varying float vLogDepth;
  void main() {
    vec2 c = gl_PointCoord * 2.0 - 1.0;
    if (dot(c, c) > 1.0) discard;
    gl_FragColor = vec4(vColor, vLogDepth);
  }
`;
const splatMaterials = new Map(); // spacing_m -> material; uniforms shared by reference
function splatMaterial(spacing) {
  let material = splatMaterials.get(spacing);
  if (!material) {
    material = new THREE.ShaderMaterial({
      uniforms: { ...splatUniforms, uSpacing: { value: spacing } },
      vertexShader: SPLAT_VERTEX,
      fragmentShader: SPLAT_FRAGMENT,
    });
    splatMaterials.set(spacing, material);
  }
  return material;
}

function updateProjScale() {
  const heightPx = renderer.getDrawingBufferSize(new THREE.Vector2()).y;
  splatUniforms.uProjScale.value = heightPx / (2 * Math.tan((camera.fov * Math.PI) / 360));
}
updateProjScale();

// ------------------------------------------------------- eye-dome lighting
// Potree's EDL: shade each pixel by how much nearer it is than its neighbours in log
// depth, which outlines silhouettes and brings out surface relief without normals.
// Points render into a float target (colour + log depth in alpha, plus a depth
// texture); a full-screen pass shades and composites it, writing the stored depth
// back so helpers drawn afterwards are occluded correctly.
const edl = {
  enabled: false,
  target: null,
  material: new THREE.ShaderMaterial({
    uniforms: {
      tColor: { value: null },
      tDepth: { value: null },
      uTexel: { value: new THREE.Vector2() },
      uRadius: { value: 1.4 },
      uStrength: { value: 1.0 },
      uBackground: { value: BACKGROUND },
    },
    vertexShader: /* glsl */ `
      varying vec2 vUv;
      void main() { vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }
    `,
    fragmentShader: /* glsl */ `
      uniform sampler2D tColor, tDepth;
      uniform vec2 uTexel;
      uniform float uRadius, uStrength;
      uniform vec3 uBackground;
      varying vec2 vUv;
      const vec2 NEIGHBOURS[8] = vec2[8](
        vec2(1.0, 0.0), vec2(0.7071, 0.7071), vec2(0.0, 1.0), vec2(-0.7071, 0.7071),
        vec2(-1.0, 0.0), vec2(-0.7071, -0.7071), vec2(0.0, -1.0), vec2(0.7071, -0.7071));
      void main() {
        vec4 centre = texture2D(tColor, vUv);
        float sum = 0.0;
        for (int i = 0; i < 8; i++) {
          float d = texture2D(tColor, vUv + NEIGHBOURS[i] * uRadius * uTexel).a;
          if (d > 0.0) sum += centre.a > 0.0 ? max(0.0, centre.a - d) : 100.0;
        }
        float shade = exp(-(sum / 8.0) * 300.0 * uStrength);
        if (centre.a > 0.0) {
          gl_FragColor = vec4(centre.rgb * shade, 1.0);
          gl_FragDepth = texture2D(tDepth, vUv).r;
        } else {
          if (sum == 0.0) discard; // open background: leave the clear colour
          gl_FragColor = vec4(uBackground * shade, 1.0); // silhouette halo
          gl_FragDepth = 1.0;
        }
      }
    `,
    depthTest: true,
    depthWrite: true,
    depthFunc: THREE.AlwaysDepth,
  }),
};
const edlQuad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), edl.material);
edlQuad.frustumCulled = false;
const edlScene = new THREE.Scene();
edlScene.add(edlQuad);
const edlCamera = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
// Float colour targets need EXT_color_buffer_float (near-universal on desktop WebGL2);
// without it EDL stays off and points render straight to the canvas.
const edlSupported = renderer.extensions.has('EXT_color_buffer_float');

function resizeEdlTarget(width, height) {
  if (!edl.target) return;
  const size =
    width === undefined ? renderer.getDrawingBufferSize(new THREE.Vector2()) : new THREE.Vector2(width, height);
  edl.target.setSize(size.x, size.y);
  edl.material.uniforms.uTexel.value.set(1 / size.x, 1 / size.y);
}

function setEdl(enabled) {
  edl.enabled = enabled && edlSupported;
  if (edl.enabled && !edl.target) {
    const size = renderer.getDrawingBufferSize(new THREE.Vector2());
    edl.target = new THREE.WebGLRenderTarget(size.x, size.y, {
      type: THREE.FloatType,
      format: THREE.RGBAFormat,
      minFilter: THREE.NearestFilter,
      magFilter: THREE.NearestFilter,
      depthTexture: new THREE.DepthTexture(size.x, size.y),
    });
    edl.material.uniforms.tColor.value = edl.target.texture;
    edl.material.uniforms.tDepth.value = edl.target.depthTexture;
    resizeEdlTarget();
  }
}

// ------------------------------------------------------------------- view modes
// accumulated: base layer + overlay ring (the original view). live: only the newest
// frame. split: both at once as scissored halves sharing one camera, so the comparison
// is apples-to-apples — accumulated on the left, live frame on the right.
let mode = 'accumulated';
let timelineActive = false;

const timelineTrajGeometry = new THREE.BufferGeometry();
const timelineTrajLine = new THREE.Line(
  timelineTrajGeometry,
  new THREE.LineBasicMaterial({ color: 0x57c77a }),
);
timelineTrajLine.frustumCulled = false;
timelineTrajLine.visible = false;
helperScene.add(timelineTrajLine);

const timelineSensorAxes = new THREE.AxesHelper(0.5);
timelineSensorAxes.visible = false;
helperScene.add(timelineSensorAxes);

let timelinePoses = [];
let timelineTrajPositions = new Float32Array(0);
let timelineIndex = 0;
let timelinePlaying = false;
let timelineLastStepMs = 0;

function applyVisibility(showFrame) {
  if (timelineActive) {
    frame.visible = false;
    overlay.visible = false;
    if (timelinePoses.length > 0) {
      const curSpin = timelinePoses[Math.min(timelineIndex, timelinePoses.length - 1)].spinSeq;
      if (showFrame) {
        baseMaterial.uniforms.uMinSpin.value = curSpin;
        baseMaterial.uniforms.uMaxSpin.value = curSpin;
      } else {
        baseMaterial.uniforms.uMinSpin.value = trimStartSeq ?? 0;
        baseMaterial.uniforms.uMaxSpin.value = curSpin;
      }
    }
    for (const entry of baseChunks.values()) entry.points.visible = true;
    return;
  }
  frame.visible = showFrame;
  overlay.visible = !showFrame && els.overlay.checked;
  for (const entry of baseChunks.values()) entry.points.visible = !showFrame;
}

function updateCameraAspect() {
  const width = mode === 'split' ? window.innerWidth / 2 : window.innerWidth;
  camera.aspect = width / window.innerHeight;
  camera.updateProjectionMatrix();
}

// Render one scissored region with one content mask. The scissor confines clears and
// draws to the region; the EDL target is sized per region (the quad covers the
// viewport, so uTexel must match it).
function renderRegion(x, width, showFrame) {
  const height = window.innerHeight;
  applyVisibility(showFrame);
  renderer.setViewport(x, 0, width, height);
  renderer.setScissor(x, 0, width, height);
  renderer.setClearColor(BACKGROUND, 1);
  renderer.clear();
  if (edl.enabled) {
    resizeEdlTarget(width, height);
    renderer.setRenderTarget(edl.target);
    renderer.setClearColor(0x000000, 0);
    renderer.clear();
    renderer.render(scene, camera);
    renderer.setRenderTarget(null);
    renderer.render(edlScene, edlCamera);
  } else {
    renderer.render(scene, camera);
  }
  renderer.render(helperScene, camera);
}

function renderSplit() {
  renderer.setScissorTest(true);
  const half = Math.floor(window.innerWidth / 2);
  renderRegion(0, half, false);
  renderRegion(half, window.innerWidth - half, true);
  renderer.setScissorTest(false);
  renderer.setViewport(0, 0, window.innerWidth, window.innerHeight);
}

function render() {
  renderer.autoClear = false;
  if (mode === 'split') {
    renderSplit();
    return;
  }
  applyVisibility(mode === 'live');
  if (edl.enabled) {
    renderer.setRenderTarget(edl.target);
    renderer.setClearColor(0x000000, 0);
    renderer.clear();
    renderer.render(scene, camera);
    renderer.setRenderTarget(null);
    renderer.setClearColor(BACKGROUND, 1);
    renderer.clear();
    renderer.render(edlScene, edlCamera);
  } else {
    renderer.setClearColor(BACKGROUND, 1);
    renderer.clear();
    renderer.render(scene, camera);
  }
  renderer.render(helperScene, camera);
}

const bounds = new THREE.Box3().makeEmpty();
// chunk_key -> { count, min, max } for every chunk seen this session. Kept when the server
// drops a chunk that left the view, so recenter still knows where the whole map is.
const chunkExtents = new Map();

// ------------------------------------------------------- live overlay (ring buffer)
const overlayPositions = new Float32Array(CAPACITY * 3);
const overlayColors = new Uint8Array(CAPACITY * 3);
const overlayGeometry = new THREE.BufferGeometry();
const overlayPosAttr = new THREE.BufferAttribute(overlayPositions, 3);
const overlayColAttr = new THREE.BufferAttribute(overlayColors, 3, true); // normalized u8 -> 0..1
overlayPosAttr.setUsage(THREE.DynamicDrawUsage);
overlayColAttr.setUsage(THREE.DynamicDrawUsage);
overlayGeometry.setAttribute('position', overlayPosAttr);
overlayGeometry.setAttribute('color', overlayColAttr);
overlayGeometry.setDrawRange(0, 0);
const overlay = new THREE.Points(overlayGeometry, splatMaterial(0));
overlay.frustumCulled = false; // spans the whole world; culled manually
scene.add(overlay);

let overlayHead = 0; // next write slot (points)
let overlayFilled = 0; // valid points, min(written, CAPACITY)
let overlayDirty = false;

// ------------------------------------------------------------- live frame (recent batches)
// The newest chunk_updates within a time window (~one spin at 600 rpm ≈ 100 ms), kept
// as decoded world-frame batches and recomposed into one Points object: the "what the
// sensor is seeing right now" view. A single batch is only a ~48° wedge (the client
// batches 10 packets), so a window shows the full sweep.
let frameWindowMs = 120;
let framePointCount = 0;
const frameRetained = []; // oldest first: { tMs, positions, colors }
let frameCapacity = 1 << 16;
let framePositions = new Float32Array(frameCapacity * 3);
let frameColors = new Uint8Array(frameCapacity * 3);
const frameGeometry = new THREE.BufferGeometry();
function attachFrameBuffers() {
  const posAttr = new THREE.BufferAttribute(framePositions, 3);
  const colAttr = new THREE.BufferAttribute(frameColors, 3, true); // normalized u8
  posAttr.setUsage(THREE.DynamicDrawUsage);
  colAttr.setUsage(THREE.DynamicDrawUsage);
  frameGeometry.setAttribute('position', posAttr);
  frameGeometry.setAttribute('color', colAttr);
}
attachFrameBuffers();
frameGeometry.setDrawRange(0, 0);
const frame = new THREE.Points(frameGeometry, splatMaterial(0));
frame.frustumCulled = false;
frame.visible = false; // the accumulated view is the default
scene.add(frame);

function pruneFrame() {
  if (frameRetained.length === 0) return;
  const newest = frameRetained[frameRetained.length - 1].tMs;
  while (frameRetained.length > 1 && newest - frameRetained[0].tMs > frameWindowMs) {
    frameRetained.shift();
  }
}

function rebuildFrame() {
  let count = 0;
  for (const b of frameRetained) count += b.positions.length / 3;
  if (count > frameCapacity) {
    while (frameCapacity < count) frameCapacity *= 2;
    framePositions = new Float32Array(frameCapacity * 3);
    frameColors = new Uint8Array(frameCapacity * 3);
    attachFrameBuffers();
  }
  let offset = 0;
  for (const b of frameRetained) {
    framePositions.set(b.positions, offset);
    frameColors.set(b.colors, offset);
    offset += b.positions.length;
  }
  frameGeometry.setDrawRange(0, count);
  frameGeometry.getAttribute('position').needsUpdate = true;
  frameGeometry.getAttribute('color').needsUpdate = true;
  framePointCount = count;
}

// Reused scratch to avoid per-point allocation.
const m = new THREE.Matrix4();
const q = new THREE.Quaternion();
const t = new THREE.Vector3();
const s = new THREE.Vector3(1, 1, 1);

// chunk_update carries local-frame points + a pose; chunk_bootstrap is world-frame
// (identity). Both feed the overlay ring.
function ingestOverlay(header, buffer) {
  const view = new DataView(buffer);
  const count = header.point_count;
  if (header.pose) {
    q.set(...header.pose.rotation_xyzw);
    t.set(...header.pose.translation_m);
    m.compose(t, q, s);
  } else {
    m.identity();
  }
  const e = m.elements;
  const startSlot = overlayHead;
  let wrapped = false;
  const q4 = header.point_format === 'xyzi_q4_v2';
  // Live-frame retention: chunk_update only (chunk_bootstrap is a world-frame dump of
  // the whole session, not a fresh batch). The ring may wrap mid-batch, so capture
  // during the same pass instead of slicing out of it.
  const captureFrame = header.type === 'chunk_update';
  const frameBatchPos = captureFrame ? new Float32Array(count * 3) : null;
  const frameBatchCol = captureFrame ? new Uint8Array(count * 3) : null;
  let fi = 0;

  for (let i = 0; i < count; i++) {
    let lx, ly, lz, r, g, b;
    if (q4) {
      const o = i * Q4_STRIDE;
      lx = view.getInt16(o, true) * Q4_METERS;
      ly = view.getInt16(o + 2, true) * Q4_METERS;
      lz = view.getInt16(o + 4, true) * Q4_METERS;
      r = g = b = view.getUint8(o + 6);
    } else {
      const o = i * STRIDE;
      lx = view.getFloat32(o, true);
      ly = view.getFloat32(o + 4, true);
      lz = view.getFloat32(o + 8, true);
      r = view.getUint8(o + 12);
      g = view.getUint8(o + 13);
      b = view.getUint8(o + 14);
    }
    const wx = e[0] * lx + e[4] * ly + e[8] * lz + e[12];
    const wy = e[1] * lx + e[5] * ly + e[9] * lz + e[13];
    const wz = e[2] * lx + e[6] * ly + e[10] * lz + e[14];

    const p = overlayHead * 3;
    overlayPositions[p] = wx;
    overlayPositions[p + 1] = wy;
    overlayPositions[p + 2] = wz;
    overlayColors[p] = r;
    overlayColors[p + 1] = g;
    overlayColors[p + 2] = b;

    if (captureFrame) {
      frameBatchPos[fi * 3] = wx;
      frameBatchPos[fi * 3 + 1] = wy;
      frameBatchPos[fi * 3 + 2] = wz;
      frameBatchCol[fi * 3] = r;
      frameBatchCol[fi * 3 + 1] = g;
      frameBatchCol[fi * 3 + 2] = b;
      fi++;
    }

    bounds.expandByPoint(t.set(wx, wy, wz));

    overlayHead = (overlayHead + 1) % CAPACITY;
    if (overlayHead === 0) wrapped = true;
    if (overlayFilled < CAPACITY) overlayFilled += 1;
  }

  if (wrapped) {
    overlayPosAttr.addUpdateRange(0, CAPACITY * 3);
    overlayColAttr.addUpdateRange(0, CAPACITY * 3);
  } else {
    overlayPosAttr.addUpdateRange(startSlot * 3, count * 3);
    overlayColAttr.addUpdateRange(startSlot * 3, count * 3);
  }
  overlayPosAttr.needsUpdate = true;
  overlayColAttr.needsUpdate = true;
  overlayGeometry.setDrawRange(0, overlayFilled);
  overlayDirty = true;

  if (header.type === 'chunk_update') {
    stats.batches += 1;
    stats.lastSeq = header.sequence;
  }
  stats.windowPoints += count;

  if (captureFrame) {
    const parsed = Date.parse(header.timestamp);
    const tMs = Number.isFinite(parsed) ? parsed : Date.now();
    frameRetained.push({ tMs, positions: frameBatchPos, colors: frameBatchCol });
    pruneFrame();
    rebuildFrame();
  }
}

// ------------------------------------------------------------- LOD base layer
// One THREE.Points per chunk_key with a growable buffer: chunk_lod replaces it (a
// keyframe), chunk_delta appends the voxels added since, chunk_drop disposes it.
// Frustum-culled per object (draw-cost win) since each spans one chunk.
const baseChunks = new Map(); // chunk_key -> { points, positions, colors, firstSpins, count, capacity, box }
let basePointCount = 0;

function decodePoints(buffer, count, positions, colors, firstSpins, offset, header) {
  const view = new DataView(buffer);
  if (header.point_format === BASE_FORMAT) {
    const [ox, oy, oz] = header.origin;
    const q = header.quantum;
    for (let i = 0; i < count; i++) {
      const o = i * Q8_V3_STRIDE;
      const p = (offset + i) * 3;
      positions[p] = ox + (view.getUint8(o) + 0.5) * q;
      positions[p + 1] = oy + (view.getUint8(o + 1) + 0.5) * q;
      positions[p + 2] = oz + (view.getUint8(o + 2) + 0.5) * q;
      colors[p] = view.getUint8(o + 3);
      colors[p + 1] = view.getUint8(o + 4);
      colors[p + 2] = view.getUint8(o + 5);
      firstSpins[offset + i] = view.getUint32(o + 7, true);
    }
    return;
  }
  if (header.point_format === BASE_FORMAT_V2) {
    const [ox, oy, oz] = header.origin;
    const q = header.quantum;
    for (let i = 0; i < count; i++) {
      const o = i * Q8_STRIDE;
      const p = (offset + i) * 3;
      positions[p] = ox + (view.getUint8(o) + 0.5) * q; // cell centre, world-frame
      positions[p + 1] = oy + (view.getUint8(o + 1) + 0.5) * q;
      positions[p + 2] = oz + (view.getUint8(o + 2) + 0.5) * q;
      colors[p] = view.getUint8(o + 3);
      colors[p + 1] = view.getUint8(o + 4);
      colors[p + 2] = view.getUint8(o + 5);
      firstSpins[offset + i] = 0;
    }
    return;
  }
  for (let i = 0; i < count; i++) {
    const o = i * STRIDE;
    const p = (offset + i) * 3;
    positions[p] = view.getFloat32(o, true); // already world-frame
    positions[p + 1] = view.getFloat32(o + 4, true);
    positions[p + 2] = view.getFloat32(o + 8, true);
    colors[p] = view.getUint8(o + 12);
    colors[p + 1] = view.getUint8(o + 13);
    colors[p + 2] = view.getUint8(o + 14);
    firstSpins[offset + i] = 0;
  }
}

function extendBox(box, positions, from, to) {
  for (let i = from; i < to; i++) {
    box.expandByPoint(t.set(positions[i * 3], positions[i * 3 + 1], positions[i * 3 + 2]));
  }
}

function attachBuffers(entry) {
  const geometry = entry.points.geometry;
  const posAttr = new THREE.BufferAttribute(entry.positions, 3);
  const colAttr = new THREE.BufferAttribute(entry.colors, 3, true);
  const spinAttr = new THREE.BufferAttribute(entry.firstSpins, 1);
  const labelAttr = new THREE.BufferAttribute(entry.labels, 1);
  posAttr.setUsage(THREE.DynamicDrawUsage);
  colAttr.setUsage(THREE.DynamicDrawUsage);
  spinAttr.setUsage(THREE.DynamicDrawUsage);
  labelAttr.setUsage(THREE.DynamicDrawUsage);
  geometry.setAttribute('position', posAttr);
  geometry.setAttribute('color', colAttr);
  geometry.setAttribute('aFirstSpin', spinAttr);
  geometry.setAttribute('aLabel', labelAttr);
}

function updateBounds(chunkKey, entry) {
  const geometry = entry.points.geometry;
  geometry.setDrawRange(0, entry.count);
  // Bounds from the used range only: the spare capacity is zeros at the origin and
  // would otherwise inflate the bounding sphere used for culling.
  geometry.boundingBox = entry.box.clone();
  geometry.boundingSphere = entry.box.getBoundingSphere(new THREE.Sphere());
  bounds.union(entry.box);
  chunkExtents.set(chunkKey, { count: entry.count, min: entry.box.min.toArray(), max: entry.box.max.toArray() });
}

function ingestBaseChunk(header, buffer) {
  const count = header.point_count;
  disposeBaseChunk(header.chunk_key);
  const capacity = Math.max(64, Math.ceil(count * 1.5));
  const entry = {
    points: new THREE.Points(new THREE.BufferGeometry(), splatMaterial(header.spacing_m ?? 0)),
    positions: new Float32Array(capacity * 3),
    colors: new Uint8Array(capacity * 3),
    firstSpins: new Float32Array(capacity),
    labels: new Float32Array(capacity),
    version: header.version ?? 0,
    count,
    capacity,
    box: new THREE.Box3().makeEmpty(),
  };
  decodePoints(buffer, count, entry.positions, entry.colors, entry.firstSpins, 0, header);
  extendBox(entry.box, entry.positions, 0, count);
  attachBuffers(entry);
  updateBounds(header.chunk_key, entry);
  baseChunks.set(header.chunk_key, entry);
  scene.add(entry.points);
  autoFrameChunkAt = performance.now();
  basePointCount += count;
  stats.keyframeBytes += buffer.byteLength;
}

function appendBaseChunk(header, buffer) {
  const entry = baseChunks.get(header.chunk_key);
  if (!entry) {
    ingestBaseChunk(header, buffer); // never saw the keyframe: treat as one
    return;
  }
  const added = header.point_count;
  const needed = entry.count + added;
  if (needed > entry.capacity) {
    const capacity = Math.max(needed, entry.capacity * 2);
    const positions = new Float32Array(capacity * 3);
    const colors = new Uint8Array(capacity * 3);
    const firstSpins = new Float32Array(capacity);
    const labels = new Float32Array(capacity);
    positions.set(entry.positions.subarray(0, entry.count * 3));
    colors.set(entry.colors.subarray(0, entry.count * 3));
    firstSpins.set(entry.firstSpins.subarray(0, entry.count));
    labels.set(entry.labels.subarray(0, entry.count));
    entry.positions = positions;
    entry.colors = colors;
    entry.firstSpins = firstSpins;
    entry.labels = labels;
    entry.capacity = capacity;
    attachBuffers(entry);
  }
  decodePoints(buffer, added, entry.positions, entry.colors, entry.firstSpins, entry.count, header);
  entry.version = header.version ?? entry.version;
  extendBox(entry.box, entry.positions, entry.count, needed);
  const geometry = entry.points.geometry;
  geometry.getAttribute('position').needsUpdate = true;
  geometry.getAttribute('color').needsUpdate = true;
  geometry.getAttribute('aFirstSpin').needsUpdate = true;
  geometry.getAttribute('aLabel').needsUpdate = true;
  entry.count = needed;
  updateBounds(header.chunk_key, entry);
  basePointCount += added;
  stats.deltaBytes += buffer.byteLength;
}

function ingestChunkLabels(header, buffer) {
  const entry = baseChunks.get(header.chunk_key);
  if (!entry || header.point_count !== entry.count) return;
  const src = new Uint16Array(buffer, 0, header.point_count);
  for (let i = 0; i < header.point_count; i++) {
    entry.labels[i] = src[i];
  }
  const attr = entry.points.geometry.getAttribute('aLabel');
  if (attr) attr.needsUpdate = true;
  markDirty();
}

function disposeBaseChunk(chunkKey) {
  const existing = baseChunks.get(chunkKey);
  if (!existing) return;
  scene.remove(existing.points);
  existing.points.geometry.dispose();
  basePointCount -= existing.count;
  baseChunks.delete(chunkKey);
}

// ------------------------------------------------------------------- recenter
function recenter() {
  if (bounds.isEmpty()) return;
  const framed = framingBox(chunkExtents.values());
  const box = framed
    ? new THREE.Box3(new THREE.Vector3(...framed.min), new THREE.Vector3(...framed.max))
    : bounds; // overlay points only: no base chunks yet
  const center = box.getCenter(new THREE.Vector3());
  const size = box.getSize(new THREE.Vector3()).length() || 1;
  controls.target.copy(center);
  camera.position.copy(center).add(new THREE.Vector3(size * 0.4, -size * 0.4, size * 0.3));
  markDirty();
  controls.update();
}

// Opening a session: the first frame lands after only a few chunks, which may be stray
// points nowhere near the map, and the server sends only what that first camera sees.
// So aim again each time the arriving chunks pause, until the user moves the camera or
// the time is up (a live map never stops growing).
const AUTO_FRAME_MS = 10_000;
const AUTO_FRAME_PAUSE_MS = 400;
let autoFrameUntil = 0;
let autoFrameChunkAt = 0; // last chunk that arrived since the camera was last aimed
function startAutoFrame() {
  autoFrameUntil = performance.now() + AUTO_FRAME_MS;
}
function stopAutoFrame() {
  autoFrameUntil = 0;
}
function autoFrame(nowMs) {
  if (nowMs > autoFrameUntil || autoFrameChunkAt === 0) return;
  if (nowMs - autoFrameChunkAt < AUTO_FRAME_PAUSE_MS) return;
  autoFrameChunkAt = 0;
  recenter();
}
controls.addEventListener('start', stopAutoFrame); // drag, wheel or touch

// ------------------------------------------------------------------ websocket
let ws = null;
let pendingHeader = null;
let currentSession = null;
let currentMapRunId = null;
let expandedSessionId = null;
let lastSessions = [];

function mapQuery() {
  return currentMapRunId ? `?map_run_id=${encodeURIComponent(currentMapRunId)}` : '';
}

function updateSessionHudLabel() {
  if (!currentSession) {
    els.session.textContent = '—';
  } else if (currentMapRunId) {
    els.session.textContent = `${currentSession} / ${currentMapRunId}`;
  } else {
    els.session.textContent = currentSession;
  }
}

function connect(sessionId, mapRunId = null, maskId = null) {
  if (ws) {
    ws.onclose = null;
    ws.close();
  }
  resetCloud();
  currentSession = sessionId;
  currentMapRunId = mapRunId || null;
  expandedSessionId = sessionId;
  activeMaskId = maskId || null;
  rayCleanOn = Boolean(activeMaskId);
  const proto = location.protocol === 'https:' ? 'wss' : 'ws';
  const mapParam = currentMapRunId ? `&map_run_id=${encodeURIComponent(currentMapRunId)}` : '';
  // lod=1 → view-driven base layer (chunk_lod/chunk_drop) instead of a full bootstrap.
  ws = new WebSocket(`${proto}://${location.host}/ws/view?session_id=${encodeURIComponent(sessionId)}${mapParam}&lod=1&fmt=${BASE_FORMAT}`);
  ws.binaryType = 'arraybuffer';
  setStatus('connecting', false);
  updateSessionHudLabel();
  heldCorrections = null; // the held corrections belong to the previous session
  void refreshTrimBadge();
  if (railOpen) void refreshRail();

  ws.onopen = () => {
    setStatus('connected', true);
    sendView(); // ask for the base layer around the current camera right away
  };
  ws.onclose = () => setStatus('disconnected', false);
  ws.onerror = () => setStatus('error', false);
  ws.onmessage = (ev) => {
    markDirty(); // new chunk/batch content: the next frame must show it
    if (typeof ev.data === 'string') {
      const msg = JSON.parse(ev.data);
      if (
        msg.type === 'chunk_update' ||
        msg.type === 'chunk_bootstrap' ||
        msg.type === 'chunk_lod' ||
        msg.type === 'chunk_delta' ||
        msg.type === 'chunk_labels'
      ) {
        pendingHeader = msg; // binary payload follows next
      } else if (msg.type === 'chunk_drop') {
        disposeBaseChunk(msg.chunk_key);
      } else if (msg.type === 'session_rebuilt') {
        // Mask or trim changed: clear held chunks and re-fetch from the current camera.
        resetCloud();
        viewDirty = true;
        setStatus(`rebuilt (${msg.batches ?? ''} batches)`, true);
        void refreshSessions();
        if (railOpen) void refreshRail();
      } else if (msg.type === 'map_run_updated') {
        void refreshSessions();
      } else if (msg.type === 'viewer_session_state') {
        stats.lastSeq = msg.last_sequence ?? '—';
        if (msg.map_run_id && !currentMapRunId) {
          currentMapRunId = msg.map_run_id;
          updateSessionHudLabel();
          if (lastSessions.length) renderSessions(lastSessions, Date.now());
          if (railOpen) void refreshRail();
        }
      } else if (msg.type === 'trajectory_point') {
        if (timelineActive && msg.pose) {
          appendLiveTrajectoryPoint(msg);
        }
      } else if (msg.type === 'error') {
        setStatus(`error: ${msg.message}`, false);
      }
      return;
    }
    const header = pendingHeader;
    pendingHeader = null;
    if (!header) return;
    if (header.type === 'chunk_lod') {
      ingestBaseChunk(header, ev.data);
    } else if (header.type === 'chunk_delta') {
      appendBaseChunk(header, ev.data);
    } else if (header.type === 'chunk_labels') {
      ingestChunkLabels(header, ev.data);
    } else {
      ingestOverlay(header, ev.data); // chunk_update or chunk_bootstrap
    }
  };
}

let activeLabelRunId = null;
const labelBarEl = document.getElementById('label-bar');

function setActiveLabelRun(run) {
  if (!run || !run.label_file) {
    activeLabelRunId = null;
    splatUniforms.uLabelMode.value = 0.0;
    if (labelBarEl) {
      labelBarEl.classList.remove('open');
      labelBarEl.innerHTML = '';
    }
    markDirty();
    return;
  }
  activeLabelRunId = run.id;
  const classes = (run.summary && Array.isArray(run.summary.classes) && run.summary.classes) || [
    { id: 0, name: 'Unlabeled', color: [100, 116, 139] },
    { id: 1, name: 'Floor', color: [34, 197, 94] },
    { id: 2, name: 'Wall', color: [59, 130, 246] },
    { id: 3, name: 'Ceiling', color: [245, 158, 11] },
    { id: 4, name: 'Plane', color: [168, 85, 247] },
  ];
  for (let i = 0; i < MAX_GPU_LABELS; i++) {
    splatUniforms.uLabelVisible.value[i] = 1.0;
  }
  for (const c of classes) {
    if (c.id >= 0 && c.id < MAX_GPU_LABELS && Array.isArray(c.color)) {
      splatUniforms.uLabelPalette.value[c.id].set(c.color[0] / 255, c.color[1] / 255, c.color[2] / 255);
    }
  }
  splatUniforms.uLabelMode.value = 1.0;
  if (labelBarEl) {
    labelBarEl.innerHTML = '';
    if (run.stage === 'clusters' || classes.length > 6) {
      const bg = classes[0] || { id: 0, name: 'Background', color: [71, 85, 105] };
      const bgChip = document.createElement('button');
      bgChip.type = 'button';
      bgChip.className = 'label-chip';
      const bgSw = document.createElement('span');
      bgSw.className = 'label-swatch';
      bgSw.style.background = `rgb(${bg.color[0]},${bg.color[1]},${bg.color[2]})`;
      bgChip.append(bgSw, document.createTextNode(bg.name));
      bgChip.addEventListener('click', () => {
        const next = splatUniforms.uLabelVisible.value[0] > 0.5 ? 0.0 : 1.0;
        splatUniforms.uLabelVisible.value[0] = next;
        bgChip.classList.toggle('off', next < 0.5);
        markDirty();
      });
      labelBarEl.append(bgChip);

      const objCount = run.summary && run.summary.clusters_found != null ? run.summary.clusters_found : '';
      const objChip = document.createElement('button');
      objChip.type = 'button';
      objChip.className = 'label-chip';
      const objSw = document.createElement('span');
      objSw.className = 'label-swatch';
      objSw.style.background = 'linear-gradient(135deg,#ef4444,#22c55e,#3b82f6,#f59e0b)';
      objChip.append(objSw, document.createTextNode(objCount !== '' ? `Objects (${objCount})` : 'Objects'));
      objChip.addEventListener('click', () => {
        const next = splatUniforms.uLabelVisible.value[1] > 0.5 ? 0.0 : 1.0;
        for (let i = 1; i < MAX_GPU_LABELS; i++) splatUniforms.uLabelVisible.value[i] = next;
        objChip.classList.toggle('off', next < 0.5);
        markDirty();
      });
      labelBarEl.append(objChip);
    } else {
      for (const c of classes) {
        const chip = document.createElement('button');
        chip.type = 'button';
        chip.className = 'label-chip';
        const sw = document.createElement('span');
        sw.className = 'label-swatch';
        sw.style.background = `rgb(${c.color[0]},${c.color[1]},${c.color[2]})`;
        chip.append(sw, document.createTextNode(c.name));
        chip.addEventListener('click', () => {
          const next = splatUniforms.uLabelVisible.value[c.id] > 0.5 ? 0.0 : 1.0;
          splatUniforms.uLabelVisible.value[c.id] = next;
          chip.classList.toggle('off', next < 0.5);
          markDirty();
        });
        labelBarEl.append(chip);
      }
    }
    const clearBtn = document.createElement('button');
    clearBtn.type = 'button';
    clearBtn.className = 'label-chip';
    clearBtn.textContent = '×';
    clearBtn.title = 'Exit label view';
    clearBtn.addEventListener('click', () => {
      setActiveLabelRun(null);
      sendView();
      if (lastSessions.length) renderSessions(lastSessions, Date.now());
    });
    labelBarEl.append(clearBtn);
    labelBarEl.classList.add('open');
  }
  markDirty();
}

function resolveAncestorMaskId(runs, run) {
  let cursor = run ? run.parent_run_id : null;
  for (let depth = 0; depth < 8 && cursor; depth++) {
    const parent = runs.find((x) => x.id === cursor);
    if (!parent) return cursor;
    if (parent.mask_file || parent.stage === 'clean' || parent.stage === 'floater' || parent.stage === 'occlude') {
      return parent.id;
    }
    cursor = parent.parent_run_id;
  }
  return null;
}

function switchDerivation(sessionId, mapRunId, maskId = null, labelRun = null) {
  if (sessionId !== currentSession) {
    firstData = true; // recenter onto the new session's bounds
    sessionInput.value = sessionId;
    setActiveLabelRun(labelRun);
    connect(sessionId, mapRunId, maskId);
    if (lastSessions.length) renderSessions(lastSessions, Date.now());
    return;
  }
  const mapChanged = mapRunId && mapRunId !== currentMapRunId;
  if (mapChanged) {
    // Instant A/B map switch on the same WebSocket without moving the camera!
    resetCloud();
    currentMapRunId = mapRunId;
    updateSessionHudLabel();
    void refreshTrimBadge();
  }
  activeMaskId = maskId || null;
  rayCleanOn = Boolean(activeMaskId);
  setActiveLabelRun(labelRun);
  viewDirty = true;
  sendView();
  if (lastSessions.length) renderSessions(lastSessions, Date.now());
  if (railOpen) void refreshRail();
}

function resetCloud() {
  overlayHead = 0;
  overlayFilled = 0;
  overlayGeometry.setDrawRange(0, 0);
  overlayPosAttr.needsUpdate = true;
  frameRetained.length = 0;
  frameGeometry.setDrawRange(0, 0);
  framePointCount = 0;
  for (const chunkKey of [...baseChunks.keys()]) disposeBaseChunk(chunkKey);
  bounds.makeEmpty();
  chunkExtents.clear();
  stats.batches = 0;
  stats.windowPoints = 0;
  stats.lastSeq = '—';
  stats.keyframeBytes = 0;
  stats.deltaBytes = 0;
  clearTimelineData();
}

// -------------------------------------------------------------- view reporting
const viewDir = new THREE.Vector3();
let viewDirty = true;

function sendView() {
  if (!ws || ws.readyState !== WebSocket.OPEN || !currentSession) return;
  camera.getWorldDirection(viewDir);
  ws.send(
    JSON.stringify({
      type: 'viewer_view',
      session_id: currentSession,
      map_run_id: currentMapRunId || undefined,
      position: [camera.position.x, camera.position.y, camera.position.z],
      forward: [viewDir.x, viewDir.y, viewDir.z],
      up: [camera.up.x, camera.up.y, camera.up.z],
      fov_y_rad: (camera.fov * Math.PI) / 180,
      viewport_px: [window.innerWidth, window.innerHeight],
      near_m: camera.near,
      far_m: camera.far,
      // Observation filter for the base layer (docs/observation-filter.md). The live
      // overlay is never filtered: it shows the raw batches as they arrive.
      filter: {
        min_hits: Math.max(1, Number.parseInt(els.minHits.value, 10) || 1),
        min_ratio: Math.min(1, Math.max(0, Number.parseFloat(els.minRatio.value) || 0)),
        ray_clean: rayCleanOn,
        mask_id: activeMaskId,
      },
      label_run_id: activeLabelRunId || undefined,
      // Live overlay: the server culls each batch to this view; the cap thins it further
      // for slow links (0 = uncapped). The live-frame modes need whole batches, so they
      // force the overlay on and skip the cull; the accumulated view honours the checkbox.
      overlay: mode === 'accumulated' ? els.overlay.checked : true,
      overlay_max_points: Math.max(0, Number.parseInt(els.overlayMax.value, 10) || 0),
      overlay_unculled: mode !== 'accumulated',
    }),
  );
  viewDirty = false;
}

controls.addEventListener('change', () => {
  viewDirty = true;
  markDirty();
});
// Throttle view updates to ~5 Hz: the base layer only needs to track the camera as it
// settles, not every damped frame.
setInterval(() => {
  if (viewDirty) sendView();
}, 200);

// ------------------------------------------------------------------------ HUD
const els = {
  overlay: document.getElementById('overlay'),
  overlayMax: document.getElementById('overlay-max'),
  minHits: document.getElementById('min-hits'),
  minRatio: document.getElementById('min-ratio'),
  status: document.getElementById('status'),
  dot: document.getElementById('dot'),
  session: document.getElementById('s-session'),
  points: document.getElementById('s-points'),
  batches: document.getElementById('s-batches'),
  rate: document.getElementById('s-rate'),
  seq: document.getElementById('s-seq'),
  base: document.getElementById('s-base'),
  frame: document.getElementById('s-frame'),
};
const stats = { batches: 0, lastSeq: '—', windowPoints: 0, keyframeBytes: 0, deltaBytes: 0 };
let firstData = true;

function setStatus(text, on) {
  els.status.textContent = text;
  els.dot.classList.toggle('on', on);
}

setInterval(() => {
  els.rate.textContent = `${stats.windowPoints.toLocaleString()} pts/s`;
  stats.windowPoints = 0;
}, 1000);

// --------------------------------------------------------------- render + wiring
// Render on demand: a static scene must not burn the main thread at 60 fps —
// with hundreds of chunk draw calls (×2 passes under EDL) that starves the
// WebSocket ingest pump, which is why switching between big sessions used to
// "take forever to load": each chunk message competed with a full-frame render
// between arrivals. `renderDirty` is set by everything that can change what a
// frame would show (camera motion via controls events, chunk ingest, HUD
// knobs, resize); the loop still ticks every rAF so OrbitControls damping
// settles, but skips the GPU work when nothing changed.
let renderDirty = true;
function markDirty() {
  renderDirty = true;
}

// ------------------------------------------------------------ WASD / walk nav
let walkMode = false;
const keysDown = new Set();
const navFwd = new THREE.Vector3();
const navRight = new THREE.Vector3();
const navMove = new THREE.Vector3();
let lastFrameMs = performance.now();

function isTypingTarget(target) {
  return target instanceof HTMLElement && (target.tagName === 'INPUT' || target.tagName === 'SELECT' || target.tagName === 'TEXTAREA');
}

window.addEventListener('keydown', (ev) => {
  if (isTypingTarget(ev.target)) return;
  if (['KeyW', 'KeyA', 'KeyS', 'KeyD', 'KeyQ', 'KeyE', 'KeyC', 'Space', 'ShiftLeft', 'ShiftRight'].includes(ev.code)) {
    if (ev.code === 'Space') ev.preventDefault();
    stopAutoFrame();
    keysDown.add(ev.code);
  }
});
window.addEventListener('keyup', (ev) => {
  keysDown.delete(ev.code);
});
window.addEventListener('blur', () => keysDown.clear());

function applyWalkMovement(dtSec) {
  if (keysDown.size === 0) return;
  const fwd = (keysDown.has('KeyW') ? 1 : 0) - (keysDown.has('KeyS') ? 1 : 0);
  const strafe = (keysDown.has('KeyD') ? 1 : 0) - (keysDown.has('KeyA') ? 1 : 0);
  const vert =
    (keysDown.has('KeyE') || keysDown.has('Space') ? 1 : 0) -
    (keysDown.has('KeyQ') || keysDown.has('KeyC') ? 1 : 0);
  if (fwd === 0 && strafe === 0 && vert === 0) return;

  camera.getWorldDirection(navFwd);
  if (!walkMode) {
    navFwd.z = 0;
  }
  if (navFwd.lengthSq() < 1e-6) navFwd.set(0, 1, 0);
  navFwd.normalize();
  navRight.crossVectors(navFwd, camera.up).normalize();

  const speed = (keysDown.has('ShiftLeft') || keysDown.has('ShiftRight') ? 8.0 : 2.5) * dtSec;
  navMove.set(0, 0, 0);
  navMove.addScaledVector(navFwd, fwd * speed);
  navMove.addScaledVector(navRight, strafe * speed);
  navMove.z += vert * speed;

  camera.position.add(navMove);
  controls.target.add(navMove);
  viewDirty = true;
  markDirty();
}

function animate() {
  requestAnimationFrame(animate);
  const nowMs = performance.now();
  const dtSec = Math.min(0.1, Math.max(0.001, (nowMs - lastFrameMs) / 1000));
  lastFrameMs = nowMs;
  applyWalkMovement(dtSec);
  if (timelineActive && timelinePlaying && timelinePoses.length > 0) {
    const now = performance.now();
    if (now - timelineLastStepMs >= 100) {
      timelineLastStepMs = now;
      const next = timelineIndex + 1;
      if (next >= timelinePoses.length) {
        setTimelinePlaying(false);
      } else {
        setTimelineIndex(next);
      }
    }
  }
  const total = basePointCount + (timelineActive ? 0 : overlayFilled);
  if (firstData && total > 0) {
    firstData = false;
    recenter();
    startAutoFrame();
  }
  if (!timelineActive) autoFrame(nowMs);
  controls.update();
  if (!renderDirty && !overlayDirty) {
    return; // nothing changed since the last frame: no render, no DOM writes
  }
  render();
  if (overlayDirty) {
    overlayPosAttr.clearUpdateRanges();
    overlayColAttr.clearUpdateRanges();
    overlayDirty = false;
  }
  renderDirty = false;
  els.points.textContent = total.toLocaleString();
  els.batches.textContent = String(baseChunks.size);
  els.seq.textContent = String(stats.lastSeq);
  els.base.textContent = `${(stats.keyframeBytes / 1e6).toFixed(1)} MB key + ${(stats.deltaBytes / 1e6).toFixed(1)} MB delta`;
  els.frame.textContent = framePointCount.toLocaleString();
}
animate();

// Any render-affecting control: blanket delegation over the control panel is
// cheap (one flag set) and future-proof — a knob that forgets to mark dirty
// would freeze the view instead of silently costing a frame.
const controlsPanel = document.getElementById('controls');
controlsPanel?.addEventListener('input', markDirty);
controlsPanel?.addEventListener('click', markDirty);

window.addEventListener('resize', () => {
  updateCameraAspect();
  renderer.setSize(window.innerWidth, window.innerHeight);
  updateProjScale();
  resizeEdlTarget();
  viewDirty = true;
  markDirty();
});

const sessionInput = document.getElementById('session');
const urlSession = new URLSearchParams(location.search).get('session_id');
sessionInput.value = urlSession ?? 'synthetic-demo';
document.getElementById('connect').addEventListener('click', () => {
  firstData = true;
  connect(sessionInput.value.trim());
});
document.getElementById('recenter').addEventListener('click', recenter);
const navModeBtn = document.getElementById('nav-mode');
navModeBtn.addEventListener('click', () => {
  walkMode = !walkMode;
  navModeBtn.textContent = walkMode ? 'walk' : 'orbit';
  navModeBtn.classList.toggle('active', walkMode);
  camera.getWorldDirection(navFwd);
  if (walkMode) {
    // Place orbit target 0.25 m ahead so left-drag looks around in-place.
    controls.target.copy(camera.position).addScaledVector(navFwd, 0.25);
    controls.rotateSpeed = -0.45;
  } else {
    controls.target.copy(camera.position).addScaledVector(navFwd, 4.0);
    controls.rotateSpeed = 1.0;
  }
  controls.update();
  viewDirty = true;
  markDirty();
});
const splatScaleInput = document.getElementById('splat-scale');
const edlInput = document.getElementById('edl');
const edlStrengthInput = document.getElementById('edl-strength');
function applyRenderControls() {
  splatUniforms.uScale.value = Math.max(0.1, Number.parseFloat(splatScaleInput.value) || 1.4);
  edl.material.uniforms.uStrength.value = Math.max(0, Number.parseFloat(edlStrengthInput.value) || 0);
  setEdl(edlInput.checked);
  if (edlInput.checked && !edlSupported) {
    edlInput.checked = false;
    edlInput.disabled = true;
    edlInput.title = 'EDL needs float render targets (EXT_color_buffer_float)';
  }
}
for (const input of [splatScaleInput, edlInput, edlStrengthInput]) {
  input.addEventListener('input', applyRenderControls);
}
applyRenderControls();

for (const input of [els.minHits, els.minRatio, els.overlayMax]) {
  input.addEventListener('change', () => {
    viewDirty = true; // next view update carries the new filter; the server re-sends
  });
}

// ------------------------------------------------------------- session sidebar
// Sessions from GET /sessions, polled while the sidebar is open. A session counts as
// live when it is not closed and was seen within LIVE_GRACE_MS — the closed flag
// alone stays false forever after a publisher that died without a clean close, while
// lastSeenAt freezes at its last accepted batch.
const LIVE_GRACE_MS = 15_000;
const sidebar = document.getElementById('sidebar');
const sidebarToggle = document.getElementById('sidebar-toggle');
const sessionList = document.getElementById('session-list');
let sidebarOpen = sidebar.classList.contains('open');
const compactPts = new Intl.NumberFormat('en', { notation: 'compact' }).format;

function formatMapLabel(m) {
  const id = m.mapRunId || m.map_run_id || 'default';
  const vs = m.voxelSize != null ? `${Number(m.voxelSize).toFixed(2)}m` : null;
  const src = m.source || (id === 'live' ? 'live' : id === 'default' ? 'legacy' : 'map');
  if (vs) return `${vs} (${src})`;
  return id;
}

function renderSessions(sessions, nowMs) {
  lastSessions = sessions;
  const isLive = (s) => !s.closed && nowMs - Date.parse(s.lastSeenAt) < LIVE_GRACE_MS;
  const bySeen = (a, b) => Date.parse(b.lastSeenAt) - Date.parse(a.lastSeenAt);
  const live = sessions.filter(isLive).sort(bySeen);
  const rest = sessions.filter((s) => !isLive(s)).sort(bySeen);

  sessionList.replaceChildren(
    ...[...live, ...rest].map((s) => {
      const sid = s.sessionId || s.session_id;
      const group = document.createElement('div');
      group.className = 'session-group';
      const isExpanded = expandedSessionId === sid;

      const item = document.createElement('div');
      item.className = 'session-item' + (sid === currentSession ? ' current' : '');
      item.style.cursor = 'pointer';

      const caret = document.createElement('span');
      caret.className = 'caret';
      caret.textContent = isExpanded ? '▾' : '▸';

      const name = document.createElement('span');
      name.className = 'name';
      name.textContent = sid;
      name.title = `${sid} (${(s.maps || []).length} map runs)`;

      const meta = document.createElement('span');
      meta.className = 'meta';
      if (isLive(s)) {
        const liveTag = document.createElement('span');
        liveTag.className = 'live';
        liveTag.textContent = 'live';
        meta.append(liveTag, '·');
      }
      meta.append(`${compactPts(s.totalPoints || 0)} pts`);
      item.append(caret, name, meta);

      if (isLive(s)) {
        const finalize = document.createElement('button');
        finalize.className = 'finalize';
        finalize.textContent = 'finalize';
        finalize.title = 'mark this session closed (finalize the capture)';
        finalize.addEventListener('click', (ev) => {
          ev.stopPropagation();
          if (!confirm(`Finalize ${sid}? It is marked closed; its data is untouched.`)) return;
          fetch(`/sessions/${encodeURIComponent(sid)}/finalize`, { method: 'POST' })
            .then((r) => { if (!r.ok) throw new Error(`HTTP ${r.status}`); return r.json(); })
            .then(() => refreshSessions())
            .catch((err) => alert(`finalize failed: ${err.message}`));
        });
        item.append(finalize);
      }

      item.addEventListener('click', () => {
        // Selecting a session expands it (collapsing any previous session) and
        // immediately displays its latest successful derivation.
        if (sid !== currentSession) {
          expandedSessionId = sid;
          const targetMap = s.defaultMapRunId || s.default_map_run_id || null;
          const targetRunId = s.defaultRunId || s.default_run_id || null;
          const mapObj = (s.maps || []).find((m) => (m.mapRunId || m.map_run_id) === targetMap);
          const mapRuns = (mapObj && mapObj.runs) || [];
          const runObj = targetRunId ? mapRuns.find((r) => r.id === targetRunId) : null;
          const isLabelRun = Boolean(
            runObj && (runObj.label_file || runObj.stage === 'planes' || runObj.stage === 'clusters'),
          );
          if (isLabelRun) {
            const ancestorMask = resolveAncestorMaskId(mapRuns, runObj);
            switchDerivation(sid, targetMap, ancestorMask, runObj);
          } else {
            switchDerivation(sid, targetMap, targetRunId, null);
          }
        } else {
          expandedSessionId = isExpanded ? null : sid;
          renderSessions(lastSessions, Date.now());
        }
      });

      group.append(item);

      if (isExpanded) {
        const tree = document.createElement('div');
        tree.className = 'session-tree';

        if (s.hasArchive || s.has_archive) {
          const actions = document.createElement('div');
          actions.className = 'tree-actions';
          const refineBtn = document.createElement('button');
          refineBtn.className = 'refine-btn';
          refineBtn.textContent = '+ Refine 0.10 m';
          refineBtn.title = 'Run offline RKO-LIO SLAM at 0.10 m voxel size from rig.pbseq';
          refineBtn.addEventListener('click', async (ev) => {
            ev.stopPropagation();
            refineBtn.disabled = true;
            refineBtn.textContent = 'Starting…';
            try {
              const res = await fetch(`/sessions/${encodeURIComponent(sid)}/maps`, {
                method: 'POST',
                headers: { 'content-type': 'application/json' },
                body: JSON.stringify({ voxel_size: 0.10, rko_threads: 2 }),
              });
              const body = await res.json().catch(() => ({}));
              if (!res.ok) throw new Error(body.error || `HTTP ${res.status}`);
              await refreshSessions();
            } catch (err) {
              alert(`Refine failed: ${err.message}`);
              refineBtn.disabled = false;
              refineBtn.textContent = '+ Refine 0.10 m';
            }
          });
          actions.append(refineBtn);
          tree.append(actions);
        }

        const maps = s.maps || [];
        for (const m of maps) {
          const mid = m.mapRunId || m.map_run_id || 'default';
          const mStatus = m.status || 'done';
          const mapNode = document.createElement('div');
          const isMapActive = sid === currentSession && mid === currentMapRunId && !activeMaskId;
          mapNode.className = 'tree-node map-node' + (isMapActive ? ' active' : '');
          mapNode.title = `map_run_id: ${mid}${m.error ? ` — ${m.error}` : ''}`;

          const lbl = document.createElement('span');
          lbl.textContent = formatMapLabel(m);
          const badge = document.createElement('span');
          badge.className = `badge ${mStatus}`;
          badge.textContent = mStatus;
          const mMeta = document.createElement('span');
          mMeta.className = 'node-meta';
          mMeta.textContent = `${compactPts(m.totalPoints || 0)}`;

          mapNode.append(lbl, badge, mMeta);

          if (mStatus !== 'running' && maps.length > 1) {
            const delBtn = document.createElement('button');
            delBtn.className = 'del-btn';
            delBtn.textContent = '×';
            delBtn.title = `Delete map run ${mid}`;
            delBtn.addEventListener('click', async (ev) => {
              ev.stopPropagation();
              if (!confirm(`Delete map run ${mid} and all its stage runs?`)) return;
              try {
                const res = await fetch(
                  `/sessions/${encodeURIComponent(sid)}/maps/${encodeURIComponent(mid)}`,
                  { method: 'DELETE' },
                );
                if (!res.ok) {
                  const b = await res.json().catch(() => ({}));
                  throw new Error(b.error || `HTTP ${res.status}`);
                }
                await refreshSessions();
              } catch (err) {
                alert(`Delete failed: ${err.message}`);
              }
            });
            mapNode.append(delBtn);
          }

          mapNode.addEventListener('click', (ev) => {
            ev.stopPropagation();
            if (mStatus === 'failed') return;
            switchDerivation(sid, mid, null);
          });
          tree.append(mapNode);

          const runs = m.runs || [];
          for (const r of runs) {
            const rNode = document.createElement('div');
            const isMaskRun = Boolean(r.mask_file);
            const isLabelRun = Boolean(r.label_file);
            const isRunActive =
              sid === currentSession &&
              mid === currentMapRunId &&
              ((isLabelRun && activeLabelRunId === r.id) ||
                (isMaskRun && !activeLabelRunId && activeMaskId === r.id));
            rNode.className = 'tree-node stage-node' + (isRunActive ? ' active' : '');
            rNode.title = `run_id: ${r.id}${r.parent_run_id ? ` ← ${r.parent_run_id}` : ''}`;

            const rLbl = document.createElement('span');
            rLbl.textContent = `${r.parent_run_id ? '↳ ' : '· '}${r.stage}`;
            const rBadge = document.createElement('span');
            rBadge.className = `badge ${r.status}`;
            rBadge.textContent = r.status;
            const rMeta = document.createElement('span');
            rMeta.className = 'node-meta';
            if (r.summary && r.summary.kept_voxels != null) {
              rMeta.textContent = compactPts(r.summary.kept_voxels);
            } else if (r.summary && r.summary.planes_found != null) {
              rMeta.textContent = `${r.summary.planes_found} planes`;
            } else if (r.summary && r.summary.clusters_found != null) {
              rMeta.textContent = `${r.summary.clusters_found} objs`;
            } else if (r.summary && r.summary.file) {
              const a = document.createElement('a');
              a.href = `/exports/${encodeURIComponent(r.summary.file)}`;
              a.textContent = 'ply';
              a.className = 'download';
              a.addEventListener('click', (ev) => ev.stopPropagation());
              rMeta.append(a);
            }

            rNode.append(rLbl, rBadge, rMeta);
            rNode.addEventListener('click', (ev) => {
              ev.stopPropagation();
              if (r.status !== 'done') return;
              if (isLabelRun) {
                switchDerivation(sid, mid, resolveAncestorMaskId(runs, r), r);
              } else if (isMaskRun) {
                switchDerivation(sid, mid, r.id, null);
              }
            });
            tree.append(rNode);
          }
        }

        group.append(tree);
      }

      return group;
    }),
  );
}

async function refreshSessions() {
  try {
    const res = await fetch('/sessions');
    if (!res.ok) return;
    renderSessions(await res.json(), Date.now());
  } catch {
    // server unreachable: keep the last rendered list
  }
}

// A walk's recordings may have no map of their own, only one that both lidars share
// (src/live-join.ts). The link on the phone names a recording, so go to that map from here,
// as soon as there is one, and on to the next when the walk gets another: a live join that had
// to start again begins a new map.
let followed = null; // { recording, map }: the map we went to, and for which recording
setInterval(async () => {
  const shown = currentSession;
  const recording = followed?.map === shown ? followed.recording : shown;
  if (!isRecording(recording) || (recording === shown && chunkExtents.size > 0)) return;
  try {
    const res = await fetch('/sessions');
    const map = res.ok ? joinedMapFor(recording, await res.json()) : null;
    if (!map || map === shown || currentSession !== shown) return;
    followed = { recording, map };
    firstData = true;
    sessionInput.value = map;
    connect(map);
  } catch {
    // server unreachable: try again next time
  }
}, 2000);

// --------------------------------------------------------------- timeline mode
const tlBar = document.getElementById('timeline-bar');
const tlToggle = document.getElementById('timeline-toggle');
const tlPlay = document.getElementById('tl-play');
const tlPrev = document.getElementById('tl-prev');
const tlNext = document.getElementById('tl-next');
const tlSlider = document.getElementById('tl-slider');
const tlInfo = document.getElementById('tl-info');
const tlExit = document.getElementById('tl-exit');
const tlSetStart = document.getElementById('tl-set-start');
const tlSetEnd = document.getElementById('tl-set-end');
const tlTrimInfo = document.getElementById('tl-trim-info');
const tlApplyTrim = document.getElementById('tl-apply-trim');
const tlClearTrim = document.getElementById('tl-clear-trim');
let trimStartSeq = undefined;
let trimEndSeq = undefined;

const tlTrimRegion = document.getElementById('tl-trim-region');

function updateTrimInfo() {
  if (trimStartSeq === undefined && trimEndSeq === undefined) {
    tlTrimInfo.textContent = '';
    tlTrimRegion.style.display = 'none';
    return;
  }
  tlTrimInfo.textContent = `trim ${trimStartSeq ?? 'start'}..${trimEndSeq ?? 'end'}`;
  const n = timelinePoses.length;
  if (n > 1) {
    const fracOf = (seq) => {
      if (seq === undefined) return null;
      let lo = 0, hi = n - 1;
      while (lo < hi) {
        const mid = (lo + hi) >> 1;
        if (timelinePoses[mid].sequence < seq) lo = mid + 1; else hi = mid;
      }
      return lo / (n - 1);
    };
    const startFrac = fracOf(trimStartSeq) ?? 0;
    const endFrac = fracOf(trimEndSeq) ?? 1;
    tlTrimRegion.style.display = 'block';
    tlTrimRegion.style.left = `${100 * Math.min(startFrac, endFrac)}%`;
    tlTrimRegion.style.width = `${100 * Math.abs(endFrac - startFrac)}%`;
  } else {
    tlTrimRegion.style.display = 'none';
  }
}

function setTimelinePlaying(playing) {
  timelinePlaying = playing;
  tlPlay.textContent = playing ? 'pause' : 'play';
  timelineLastStepMs = performance.now();
}

function clearTimelineData() {
  setTimelinePlaying(false);
  timelineActive = false;
  timelinePoses = [];
  timelineTrajPositions = new Float32Array(0);
  timelineIndex = 0;
  splatUniforms.uMinSpin.value = -1.0;
  splatUniforms.uMaxSpin.value = 1e12;
  timelineTrajGeometry.setDrawRange(0, 0);
  timelineTrajGeometry.deleteAttribute('position');
  timelineTrajLine.visible = false;
  timelineSensorAxes.visible = false;
  tlBar.classList.remove('open');
  tlSlider.max = '0';
  tlSlider.value = '0';
  tlInfo.textContent = '0 / 0';
  markDirty();
}

function setTimelineIndex(index) {
  if (timelinePoses.length === 0) return;
  timelineIndex = Math.max(0, Math.min(timelinePoses.length - 1, index));
  tlSlider.value = String(timelineIndex);
  const p = timelinePoses[timelineIndex];
  splatUniforms.uMinSpin.value = -1.0;
  splatUniforms.uMaxSpin.value = p.sequence;
  timelineTrajGeometry.setDrawRange(0, timelineIndex + 1);
  timelineSensorAxes.position.set(p.tx, p.ty, p.tz);
  timelineSensorAxes.quaternion.set(p.qx, p.qy, p.qz, p.qw);
  const tSec = ((p.timestampUs - timelinePoses[0].timestampUs) / 1e6).toFixed(1);
  tlInfo.textContent = `${timelineIndex + 1} / ${timelinePoses.length} · ${tSec}s · seq ${p.sequence}`;
  markDirty();
}

function appendLiveTrajectoryPoint(msg) {
  const wasAtTip = timelinePoses.length === 0 || timelineIndex >= timelinePoses.length - 1;
  const [tx, ty, tz] = msg.pose.translation_m;
  const [qx, qy, qz, qw] = msg.pose.rotation_xyzw;
  const idx = timelinePoses.length;
  timelinePoses.push({
    sequence: msg.spin_seq,
    timestampUs: msg.timestamp_us ?? 0,
    tx,
    ty,
    tz,
    qx,
    qy,
    qz,
    qw,
  });
  if ((idx + 1) * 3 > timelineTrajPositions.length) {
    const newCap = Math.max(256, (idx + 1) * 2);
    const grown = new Float32Array(newCap * 3);
    grown.set(timelineTrajPositions);
    timelineTrajPositions = grown;
    timelineTrajGeometry.setAttribute('position', new THREE.BufferAttribute(timelineTrajPositions, 3));
  }
  timelineTrajPositions[idx * 3] = tx;
  timelineTrajPositions[idx * 3 + 1] = ty;
  timelineTrajPositions[idx * 3 + 2] = tz;
  const posAttr = timelineTrajGeometry.getAttribute('position');
  if (posAttr) posAttr.needsUpdate = true;
  tlSlider.max = String(timelinePoses.length - 1);
  if (wasAtTip && !timelinePlaying) {
    setTimelineIndex(timelinePoses.length - 1);
  } else {
    updateTrimInfo();
    markDirty();
  }
}

async function loadTimeline() {
  if (!currentSession) return;
  setTimelinePlaying(false);
  tlBar.classList.add('open');
  tlInfo.textContent = 'loading…';
  try {
    const res = await fetch(`/sessions/${encodeURIComponent(currentSession)}/trajectory${mapQuery()}`);
    if (!res.ok) {
      tlInfo.textContent = `error ${res.status}`;
      return;
    }
    const buf = await res.arrayBuffer();
    const view = new DataView(buf);
    // Magic "PCVT" = 0x54564350 LE, version = 1, count = u32, then count * 40 B poses.
    if (buf.byteLength < 12 || view.getUint32(0, true) !== 0x54564350) {
      tlInfo.textContent = 'invalid trajectory';
      return;
    }
    const count = view.getUint32(8, true);
    if (count === 0) {
      tlInfo.textContent = 'no trajectory recorded (re-fuse session to enable)';
      return;
    }
    const poses = new Array(count);
    const trajCap = Math.max(count, 256);
    const trajPositions = new Float32Array(trajCap * 3);
    for (let i = 0; i < count; i++) {
      const o = 12 + i * 40;
      const sequence = view.getUint32(o, true);
      const timestampUs = Number(view.getBigUint64(o + 4, true));
      const tx = view.getFloat32(o + 12, true);
      const ty = view.getFloat32(o + 16, true);
      const tz = view.getFloat32(o + 20, true);
      const qx = view.getFloat32(o + 24, true);
      const qy = view.getFloat32(o + 28, true);
      const qz = view.getFloat32(o + 32, true);
      const qw = view.getFloat32(o + 36, true);
      poses[i] = { sequence, timestampUs, tx, ty, tz, qx, qy, qz, qw };
      trajPositions[i * 3] = tx;
      trajPositions[i * 3 + 1] = ty;
      trajPositions[i * 3 + 2] = tz;
    }
    timelinePoses = poses;
    timelineTrajPositions = trajPositions;
    timelineTrajGeometry.setAttribute('position', new THREE.BufferAttribute(timelineTrajPositions, 3));
    timelineActive = true;
    timelineTrajLine.visible = true;
    timelineSensorAxes.visible = true;
    tlSlider.min = '0';
    tlSlider.max = String(poses.length - 1);
    trimStartSeq = undefined;
    trimEndSeq = undefined;
    try {
      const trimRes = await fetch(`/sessions/${encodeURIComponent(currentSession)}/trim${mapQuery()}`);
      if (trimRes.ok) {
        const trimData = await trimRes.json();
        trimStartSeq = trimData.min_sequence;
        trimEndSeq = trimData.max_sequence;
      }
    } catch {
      // ignore trim fetch error
    }
    updateTrimInfo();
    setTimelineIndex(poses.length - 1);
  } catch (err) {
    tlInfo.textContent = `error: ${err.message}`;
  }
}

tlToggle.addEventListener('click', () => {
  if (timelineActive) {
    clearTimelineData();
  } else {
    void loadTimeline();
  }
});
tlExit.addEventListener('click', clearTimelineData);
tlSlider.addEventListener('input', () => {
  setTimelinePlaying(false);
  setTimelineIndex(Number.parseInt(tlSlider.value, 10) || 0);
});
tlPlay.addEventListener('click', () => setTimelinePlaying(!timelinePlaying));
tlPrev.addEventListener('click', () => {
  setTimelinePlaying(false);
  setTimelineIndex(timelineIndex - 1);
});
tlNext.addEventListener('click', () => {
  setTimelinePlaying(false);
  setTimelineIndex(timelineIndex + 1);
});
tlSetStart.addEventListener('click', () => {
  if (timelinePoses.length === 0) return;
  trimStartSeq = timelinePoses[timelineIndex].sequence;
  if (trimEndSeq !== undefined && trimStartSeq > trimEndSeq) trimEndSeq = trimStartSeq;
  updateTrimInfo();
});
tlSetEnd.addEventListener('click', () => {
  if (timelinePoses.length === 0) return;
  trimEndSeq = timelinePoses[timelineIndex].sequence;
  if (trimStartSeq !== undefined && trimEndSeq < trimStartSeq) trimStartSeq = trimEndSeq;
  updateTrimInfo();
});
tlApplyTrim.addEventListener('click', async () => {
  if (!currentSession) return;
  if (
    !confirm(
      `Apply trim ${trimStartSeq ?? 'start'}..${trimEndSeq ?? 'end'}? The fused chunks rebuild ` +
        `for this range; the lossless log is never modified.`,
    )
  )
    return;
  tlInfo.textContent = 'trimming…';
  try {
    const res = await fetch(`/sessions/${encodeURIComponent(currentSession)}/trim${mapQuery()}`, {
      method: 'PUT',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify({
        ...(currentMapRunId ? { map_run_id: currentMapRunId } : {}),
        ...(trimStartSeq !== undefined ? { min_sequence: trimStartSeq } : {}),
        ...(trimEndSeq !== undefined ? { max_sequence: trimEndSeq } : {}),
      }),
    });
    if (!res.ok) {
      tlInfo.textContent = `trim error ${res.status}`;
      return;
    }
    clearTimelineData();
    void refreshTrimBadge();
  } catch (err) {
    tlInfo.textContent = `trim error: ${err.message}`;
  }
});
tlClearTrim.addEventListener('click', async () => {
  if (!currentSession) return;
  if (!confirm('Clear the trim and rebuild the full session?')) return;
  tlInfo.textContent = 'clearing trim…';
  try {
    const res = await fetch(`/sessions/${encodeURIComponent(currentSession)}/trim${mapQuery()}`, { method: 'DELETE' });
    if (!res.ok) {
      tlInfo.textContent = `clear error ${res.status}`;
      return;
    }
    trimStartSeq = undefined;
    trimEndSeq = undefined;
    updateTrimInfo();
    clearTimelineData();
  } catch (err) {
    tlInfo.textContent = `clear error: ${err.message}`;
  }
});

sidebarToggle.addEventListener('click', () => {
  sidebarOpen = !sidebarOpen;
  sidebar.classList.toggle('open', sidebarOpen);
  if (sidebarOpen) refreshSessions();
});
setInterval(() => {
  if (sidebarOpen) refreshSessions();
}, 2000);
refreshSessions();

// -------------------------------------------------------------- mode + frame controls
function applyMode() {
  for (const btn of document.querySelectorAll('#controls button.mode')) {
    btn.classList.toggle('active', btn.dataset.mode === mode);
  }
  const labels = document.getElementById('split-labels');
  if (labels) labels.style.display = mode === 'split' ? 'flex' : 'none';
  updateCameraAspect();
  viewDirty = true; // the next view update carries the new overlay flags
}
for (const btn of document.querySelectorAll('#controls button.mode')) {
  btn.addEventListener('click', () => {
    mode = btn.dataset.mode;
    applyMode();
  });
}
const frameWindowInput = document.getElementById('frame-window');
frameWindowInput.addEventListener('change', () => {
  const parsed = Number.parseInt(frameWindowInput.value, 10);
  frameWindowMs = Number.isFinite(parsed) && parsed >= 20 ? parsed : 120;
  frameWindowInput.value = String(frameWindowMs);
  pruneFrame();
  rebuildFrame();
});
// The overlay checkbox governs the accumulated view's ring visibility and, in
// accumulated mode, whether the server streams batches at all.
els.overlay.addEventListener('change', () => {
  applyVisibility(mode === 'live');
  viewDirty = true;
});


// ------------------------------------------------------------- pipeline rail
// The processing stage rail (docs/pipeline-studio-ui-design.md): TRIM / ALIGN
// status from the existing artifacts (listed as virtual runs by the server),
// and the CLEAN stage as a real run-and-tune loop — status, params, run /
// re-run, layer toggle (the honest replacement for the old ray-clean checkbox:
// disabled until a mask exists), the run's kept/removed bars, and run history.
// The ray mask applies at serve time; a completed run broadcasts
// session_rebuilt, which the WS handler above already turns into a re-fetch.
let rayCleanOn = false; // the serve-time mask layer toggle
let activeMaskId = null; // specific run_id mask being viewed (null = raw or server default when rayCleanOn)
const railEl = document.getElementById('pipeline-rail');
const railToggle = document.getElementById('pipeline-toggle');
const railCards = document.getElementById('pipeline-cards');
let railOpen = false;
let stagesRegistry = null;
let railRuns = [];
let railPollTimer = null;

async function railJSON(url, options) {
  const response = await fetch(url, options);
  const body = await response.json().catch(() => ({}));
  if (!response.ok) throw new Error(body.error || `HTTP ${response.status}`);
  return body;
}

function setRailOpen(open) {
  railOpen = open;
  railEl.classList.toggle('open', open);
  if (open) refreshRail();
}

railToggle.addEventListener('click', () => setRailOpen(!railOpen));

// Dock left of the sessions sidebar when both are open.
function syncRailSidebar() {
  railEl.classList.toggle('with-sidebar', sidebar.classList.contains('open'));
}
sidebarToggle.addEventListener('click', () => setTimeout(syncRailSidebar, 0));
syncRailSidebar();

async function refreshRail() {
  if (!railOpen) return;
  if (!stagesRegistry) {
    try {
      stagesRegistry = (await railJSON('/pipeline/stages')).stages;
    } catch (error) {
      railCards.innerHTML = `<div class="hint">stage registry unavailable: ${escapeHtml(error.message)}</div>`;
      return;
    }
  }
  if (!currentSession) {
    railCards.innerHTML = '<div class="hint">open a session to see its pipeline</div>';
    return;
  }
  let runs;
  try {
    runs = (await railJSON(`/sessions/${encodeURIComponent(currentSession)}/runs${mapQuery()}`)).runs;
  } catch (error) {
    railCards.innerHTML = `<div class="hint">runs unavailable: ${escapeHtml(error.message)}</div>`;
    return;
  }
  await fetchInstalledCorrections();
  const unchanged = JSON.stringify(runs) === JSON.stringify(railRuns);
  railRuns = runs;
  if (unchanged && railCards.querySelector('.stage-card')) return; // never steal input focus
  renderRail();
}

function escapeHtml(text) {
  return String(text).replace(/[&<>"']/g, (c) => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
}

function renderRail() {
  const cards = [];
  for (const stage of stagesRegistry) {
    if (stage.id === 'trim') cards.push(renderTrimCard(stage));
    else if (stage.id === 'align') cards.push(renderAlignCard(stage));
    else if (stage.kind === 'mask' || stage.id === 'clean') cards.push(renderMaskStageCard(stage));
    else if (stage.kind === 'labels') cards.push(renderLabelStageCard(stage));
    else if (stage.kind === 'job' || stage.kind === 'geometry') cards.push(renderJobCard(stage));
  }
  railCards.innerHTML = cards.join('');
  wireStageCards();
}

// HUD trim badge (P1-4): the trim state visible outside timeline mode. The
// rail's virtual trim-current run is fetched on session switch and after every
// trim change; the HUD row and the timeline region both read it.
const trimBadge = document.getElementById('s-trim');
let sessionTrim = null;
async function refreshTrimBadge() {
  if (!currentSession) {
    trimBadge.textContent = '—';
    return;
  }
  try {
    const res = await fetch(`/sessions/${encodeURIComponent(currentSession)}/trim${mapQuery()}`);
    const data = res.ok ? await res.json() : null;
    sessionTrim =
      data && (data.min_sequence != null || data.max_sequence != null) ? data : null;
  } catch {
    sessionTrim = null;
  }
  trimBadge.textContent = sessionTrim
    ? `seq ${sessionTrim.min_sequence ?? 'start'}..${sessionTrim.max_sequence ?? 'end'} ✕`
    : '—';
  trimBadge.style.color = sessionTrim ? '#8fb7ff' : '';
  trimBadge.style.cursor = sessionTrim ? 'pointer' : '';
  trimBadge.title = sessionTrim ? 'clear the trim and rebuild the full session' : '';
}

// One-click undo (P1-4): the badge itself clears the trim — no timeline trip.
trimBadge.addEventListener('click', async () => {
  if (!currentSession || !sessionTrim) return;
  if (!confirm('Clear the trim and rebuild the full session?')) return;
  try {
    const res = await fetch(`/sessions/${encodeURIComponent(currentSession)}/trim${mapQuery()}`, { method: 'DELETE' });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    await refreshTrimBadge();
  } catch (err) {
    alert(`clear trim failed: ${err.message}`);
  }
});

function runsFor(stageId) {
  return railRuns.filter((r) => r.stage === stageId);
}

function ribbonHtml(run) {
  if (!run) return '<span class="ribbon">never run</span>';
  if (run.status === 'running') return '<span class="ribbon running">running…</span>';
  if (run.status === 'failed') return '<span class="ribbon failed">failed</span>';
  return '<span class="ribbon done">done</span>';
}

function renderTrimCard(stage) {
  const run = runsFor('trim')[0];
  const body = run
    ? `trimmed seq ${run.params.min_sequence}..${run.params.max_sequence}`
    : '<span class="empty">no trim — full session</span>';
  return `<div class="stage-card" id="card-trim">
    <div class="card-head"><span class="num-badge">${stage.order}</span>
      <span class="card-title">${stage.label}</span>${ribbonHtml(run)}</div>
    <div class="body">${body}</div>
    <div class="body"><button id="trim-open-timeline">open timeline</button></div>
  </div>`;
}

// The alignment sidecar's corrections JSON, held client-side after install so
// "view raw" (uninstall, confirm) can restore them without a re-upload.
let heldCorrections = null;

function renderAlignCard(stage) {
  const run = runsFor('align')[0];
  const installed = Boolean(run) || heldCorrections !== null;
  const statusLine = run
    ? `${escapeHtml(String(run.summary?.note ?? 'corrections installed'))}`
    : '<span class="empty">no corrections — raw poses</span>';
  const correctionsMeta = heldCorrections
    ? `${heldCorrections.poses.length} poses · ${escapeHtml(heldCorrections.generated_at ?? '?')}`
    : '';
  const actions = heldCorrections
    ? `<div class="param-row">
        <button id="align-restore" class="primary" title="re-install the held corrections JSON and rebuild">restore</button>
        <button id="align-remove" title="uninstall corrections and rebuild from raw poses">view raw</button>
      </div>`
    : `<div class="param-row">
        <label class="corrections-file" for="align-file" title="install the alignment sidecar's corrections JSON (PUT /pose-corrections)">install corrections JSON…</label>
        <input type="file" id="align-file" accept="application/json,.json" style="width:170px" />
      </div>`;
  return `<div class="stage-card" id="card-align">
    <div class="card-head"><span class="num-badge">${stage.order}</span>
      <span class="card-title">${stage.label}</span>${ribbonHtml(run)}</div>
    <div class="body">${statusLine}
      ${correctionsMeta ? `<div class="body">${correctionsMeta}</div>` : ''}
      ${actions}
      <div class="err" id="align-err" style="display:none"></div>
    </div>
  </div>`;
}

function completedMaskRuns() {
  const maskStageIds = new Set(stagesRegistry.filter((s) => s.kind === 'mask' || s.id === 'clean').map((s) => s.id));
  return railRuns
    .filter((r) => r.status === 'done' && (r.mask_file || maskStageIds.has(r.stage)))
    .sort((a, b) => Date.parse(b.started_at || 0) - Date.parse(a.started_at || 0));
}

function completedLabelRuns() {
  const labelStageIds = new Set(stagesRegistry.filter((s) => s.kind === 'labels').map((s) => s.id));
  return railRuns
    .filter((r) => r.status === 'done' && (r.label_file || labelStageIds.has(r.stage)))
    .sort((a, b) => Date.parse(b.started_at || 0) - Date.parse(a.started_at || 0));
}

function renderParentSelect(stageOrId) {
  const stage = typeof stageOrId === 'string'
    ? stagesRegistry.find((s) => s.id === stageOrId) || { id: stageOrId, input_kinds: ['map', 'mask'] }
    : stageOrId;
  const stageId = stage.id;
  const acceptsLabels = Array.isArray(stage.input_kinds) && stage.input_kinds.includes('labels');
  const labelRuns = acceptsLabels ? completedLabelRuns().filter((r) => r.stage !== stageId) : [];
  const maskRuns = completedMaskRuns();
  const candidates = [...labelRuns, ...maskRuns];
  let defaultParent = '';
  if (acceptsLabels && activeLabelRunId && labelRuns.some((r) => r.id === activeLabelRunId)) {
    defaultParent = activeLabelRunId;
  } else if (acceptsLabels && labelRuns.length) {
    defaultParent = labelRuns[0].id;
  } else if (activeMaskId && maskRuns.some((r) => r.id === activeMaskId)) {
    defaultParent = activeMaskId;
  } else {
    defaultParent = maskRuns.find((r) => r.stage !== stageId)?.id || '';
  }
  const opts = [`<option value="" ${defaultParent === '' ? 'selected' : ''}>raw cloud</option>`];
  for (const r of candidates) {
    const tag = r.summary && r.summary.removed_pct !== undefined
      ? ` (-${r.summary.removed_pct}%)`
      : r.summary && r.summary.planes_found != null
        ? ` (${r.summary.planes_found}p)`
        : '';
    const sel = r.id === defaultParent ? 'selected' : '';
    opts.push(`<option value="${escapeHtml(r.id)}" ${sel}>${escapeHtml(r.stage)}: ${escapeHtml(r.id)}${tag}</option>`);
  }
  return `<div class="param-row"><label title="Chain this stage on top of an earlier run, or start from raw">input</label>
    <select id="${stageId}-parent" style="max-width:170px">${opts.join('')}</select></div>`;
}

function renderMaskStageCard(stage) {
  const runs = runsFor(stage.id);
  const activeRun = runs.find((r) => r.status === 'running' || r.status === 'queued');
  const doneRuns = runs.filter((r) => r.status === 'done');
  const failedRun = runs.find((r) => r.status === 'failed');
  const last = doneRuns[0] || failedRun || null;
  const latestDone = doneRuns[0] || null;
  const isViewingThisStage = Boolean(latestDone && activeMaskId && doneRuns.some((r) => r.id === activeMaskId));
  const paramInputs = (stage.params || [])
    .map(
      (p) => `<div class="param-row"><label title="${escapeHtml(p.doc)}">${p.name}</label>
        <input type="number" id="${stage.id}-param-${p.name}" min="${p.min ?? 0}" step="${p.step ?? 1}"
          value="${last && last.params && Number.isFinite(last.params[p.name]) ? last.params[p.name] : p.default}" /></div>`,
    )
    .join('');
  const bars = last && last.summary && last.summary.total_voxels
    ? renderCleanBars(last.summary)
    : '';
  const history = runs
    .slice(0, 5)
    .map((r) => {
      const viewing = r.status === 'done' && activeMaskId === r.id;
      const parentTag = r.parent_run_id ? ` ← ${r.parent_run_id.split('-')[0]}` : '';
      return `<div class="run-item"><span class="meta">${escapeHtml(r.id)}${escapeHtml(parentTag)} · ${escapeHtml(r.status)}${
        r.duration_ms ? ` · ${(r.duration_ms / 1000).toFixed(1)}s` : ''
      }${r.summary && r.summary.removed_pct !== undefined ? ` · -${r.summary.removed_pct}%` : ''}</span>${
        r.status === 'done'
          ? `<button data-mask-use="${r.id}" class="${viewing ? 'on' : ''}" title="toggle viewing this mask layer">${viewing ? 'viewing' : 'view'}</button><button data-run-view="${r.id}" title="delete this run record">✕</button>`
          : ''
      }</div>`;
    })
    .join('');
  const err = failedRun && failedRun.error ? `<div class="err">${escapeHtml(failedRun.error)}</div>` : '';
  const layerTitle = latestDone
    ? 'toggle viewing this stage\'s latest mask layer (serve-time)'
    : `no mask yet — run ${stage.label} first`;
  return `<div class="stage-card" id="card-${stage.id}">
    <div class="card-head"><span class="num-badge">${stage.order}</span>
      <span class="card-title">${stage.label}</span>${ribbonHtml(activeRun || last)}</div>
    <div class="body">${renderParentSelect(stage.id)}${paramInputs}
      <div class="param-row">
        <button id="${stage.id}-run" data-mask-stage="${stage.id}" class="primary">${activeRun ? 'running…' : doneRuns.length ? 're-run' : 'run'}</button>
        <button id="${stage.id}-layer" data-stage-layer="${latestDone ? latestDone.id : ''}" class="${isViewingThisStage ? 'on' : ''}" ${latestDone ? '' : 'disabled'} title="${layerTitle}">layer ${isViewingThisStage ? 'on' : 'off'}</button>
      </div>
      ${bars}
      ${activeRun ? '' : history ? `<div class="run-list">${history}</div>` : ''}
      ${err}
      ${!runs.length ? '<div class="empty">never run — defaults suggested</div>' : ''}
    </div>
  </div>`;
}

function renderCleanBars(summary) {
  const kept = Number(summary.kept_voxels) || 0;
  const removedA = Number(summary.removed_min_hits ?? summary.removed_parent) || 0;
  const removedB = Number(summary.removed_shot_through ?? summary.removed_occluded ?? summary.removed_floaters) || 0;
  const labelA = summary.removed_min_hits !== undefined ? '&lt; min hits' : 'parent mask';
  const labelB = summary.removed_shot_through !== undefined
    ? 'shot-through'
    : summary.removed_occluded !== undefined
      ? 'occluded'
      : 'floaters';
  const max = Math.max(kept, removedA, removedB, 1);
  const bar = (value, cls) =>
    `<div class="bar ${cls}" style="height:${Math.max(3, (44 * value) / max)}px"><span>${compactPts(value)}</span></div>`;
  return `<div class="bars">
      ${bar(kept, 'kept')}${bar(removedA, 'hit')}${bar(removedB, 'shot')}
    </div>
    <div class="bar-labels"><div>kept</div><div>${labelA}</div><div>${labelB}</div></div>
    <div class="body">removed ${summary.removed_pct}% of ${compactPts(Number(summary.total_voxels) || 0)} voxels</div>`;
}

function renderLabelStageCard(stage) {
  const runs = runsFor(stage.id);
  const activeRun = runs.find((r) => r.status === 'running' || r.status === 'queued');
  const doneRuns = runs.filter((r) => r.status === 'done');
  const failedRun = runs.find((r) => r.status === 'failed');
  const last = doneRuns[0] || failedRun || null;
  const latestDone = doneRuns[0] || null;
  const isViewingThisStage = Boolean(latestDone && activeLabelRunId && doneRuns.some((r) => r.id === activeLabelRunId));
  const paramInputs = (stage.params || [])
    .map(
      (p) => `<div class="param-row"><label title="${escapeHtml(p.doc)}">${p.name}</label>
        <input type="number" id="${stage.id}-param-${p.name}" min="${p.min ?? 0}" step="${p.step ?? 1}"
          value="${last && last.params && Number.isFinite(last.params[p.name]) ? last.params[p.name] : p.default}" /></div>`,
    )
    .join('');
  const summaryHtml = last && last.summary && last.summary.planes_found != null
    ? `<div class="body">${last.summary.planes_found} planes · floor ${compactPts(last.summary.floor_voxels || 0)} · wall ${compactPts(last.summary.wall_voxels || 0)} · ceil ${compactPts(last.summary.ceiling_voxels || 0)}</div>`
    : last && last.summary && last.summary.clusters_found != null
      ? `<div class="body">${last.summary.clusters_found} objects · ${compactPts(last.summary.clustered_voxels || 0)} pts · ${compactPts(last.summary.structural_excluded || 0)} struct excl</div>`
      : '';
  const history = runs
    .slice(0, 5)
    .map((r) => {
      const viewing = r.status === 'done' && activeLabelRunId === r.id;
      const parentTag = r.parent_run_id ? ` ← ${r.parent_run_id.split('-')[0]}` : '';
      const countTag = r.summary && r.summary.planes_found != null
        ? ` · ${r.summary.planes_found}p`
        : r.summary && r.summary.clusters_found != null
          ? ` · ${r.summary.clusters_found}obj`
          : '';
      return `<div class="run-item"><span class="meta">${escapeHtml(r.id)}${escapeHtml(parentTag)} · ${escapeHtml(r.status)}${
        r.duration_ms ? ` · ${(r.duration_ms / 1000).toFixed(1)}s` : ''
      }${countTag}</span>${
        r.status === 'done'
          ? `<button data-label-use="${r.id}" class="${viewing ? 'on' : ''}" title="toggle GPU label colors">${viewing ? 'viewing' : 'view'}</button><button data-run-view="${r.id}" title="delete this run record">✕</button>`
          : ''
      }</div>`;
    })
    .join('');
  const err = failedRun && failedRun.error ? `<div class="err">${escapeHtml(failedRun.error)}</div>` : '';
  return `<div class="stage-card" id="card-${stage.id}">
    <div class="card-head"><span class="num-badge">${stage.order}</span>
      <span class="card-title">${stage.label}</span>${ribbonHtml(activeRun || last)}</div>
    <div class="body">${renderParentSelect(stage.id)}${paramInputs}
      <div class="param-row">
        <button id="${stage.id}-run" class="primary">${activeRun ? 'running…' : doneRuns.length ? 're-run' : 'run'}</button>
        <button id="${stage.id}-layer" data-label-layer="${latestDone ? latestDone.id : ''}" class="${isViewingThisStage ? 'on' : ''}" ${latestDone ? '' : 'disabled'}>labels ${isViewingThisStage ? 'on' : 'off'}</button>
      </div>
      ${summaryHtml}
      ${activeRun ? '' : history ? `<div class="run-list">${history}</div>` : ''}
      ${err}
      ${!runs.length ? '<div class="empty">never run — defaults suggested</div>' : ''}
    </div>
  </div>`;
}

function renderJobCard(stage) {
  const runs = runsFor(stage.id);
  const activeRun = runs.find((r) => r.status === 'running' || r.status === 'queued');
  const last = runs.find((r) => r.status === 'done') || runs.find((r) => r.status === 'failed') || null;
  const failedRun = runs.find((r) => r.status === 'failed');
  const artifacts = runs
    .filter((r) => r.status === 'done' && r.summary && r.summary.file)
    .map(
      (r) => `<div class="run-item"><span class="meta">${compactPts(Number(r.summary.bytes) || 0)} B${
        r.summary.vertices ? ` · ${compactPts(Number(r.summary.vertices))} vertices` : ''
      }</span><a class="download" href="/exports/${encodeURIComponent(r.summary.file)}" download>download PLY</a>
        <button data-run-view="${r.id}" title="delete this run and its file">✕</button></div>`,
    )
    .join('');
  const err = failedRun && failedRun.error ? `<div class="err">${escapeHtml(failedRun.error)}</div>` : '';
  return `<div class="stage-card" id="card-${stage.id}">
    <div class="card-head"><span class="num-badge">${stage.order}</span>
      <span class="card-title">${stage.label}</span>${ribbonHtml(activeRun || last)}</div>
    <div class="body">
      ${renderParentSelect(stage.id)}
      <div class="param-row"><button id="${stage.id}-run" class="primary">${activeRun ? 'exporting…' : 'export PLY'}</button></div>
      ${artifacts ? `<div class="run-list">${artifacts}</div>` : ''}
      ${!runs.length ? `<div class="empty">nothing exported yet</div>` : ''}
      ${err}
    </div>
  </div>`;
}

function wireStageCards() {
  const trimBtn = document.getElementById('trim-open-timeline');
  if (trimBtn) trimBtn.addEventListener('click', () => document.getElementById('timeline-toggle').click());
  // ALIGN (P1-3): install / view raw / restore.
  const alignFile = document.getElementById('align-file');
  if (alignFile) {
    alignFile.addEventListener('change', () => void installCorrections(alignFile.files?.[0]));
  }
  const alignRestore = document.getElementById('align-restore');
  if (alignRestore) alignRestore.addEventListener('click', () => void putCorrections(heldCorrections));
  const alignRemove = document.getElementById('align-remove');
  if (alignRemove) {
    alignRemove.addEventListener('click', () => {
      if (!confirm('View raw? The corrections are uninstalled and the session rebuilds; restore puts them back.')) return;
      void deleteCorrections();
    });
  }
  // Wire all stage run buttons (mask stages + job/export stages) with parent chaining.
  for (const btn of railCards.querySelectorAll('button[id$="-run"]')) {
    const stageId = btn.id.replace('-run', '');
    btn.addEventListener('click', () => {
      const params = readStageParams(stageId);
      const parentSel = document.getElementById(`${stageId}-parent`);
      const parentRunId = parentSel && parentSel.value ? parentSel.value : null;
      void startStageRun(stageId, params, parentRunId);
    });
  }
  for (const btn of railCards.querySelectorAll('[data-stage-layer]')) {
    btn.addEventListener('click', () => {
      const runId = btn.dataset.stageLayer;
      if (!runId) return;
      if (activeMaskId === runId) {
        activeMaskId = null;
        rayCleanOn = false;
      } else {
        activeMaskId = runId;
        rayCleanOn = true;
      }
      viewDirty = true;
      renderRail();
    });
  }
  for (const btn of railCards.querySelectorAll('[data-mask-use]')) {
    btn.addEventListener('click', () => {
      const runId = btn.dataset.maskUse;
      if (activeMaskId === runId) {
        activeMaskId = null;
        rayCleanOn = false;
      } else {
        activeMaskId = runId;
        rayCleanOn = true;
      }
      viewDirty = true;
      renderRail();
    });
  }
  for (const btn of railCards.querySelectorAll('[data-label-layer], [data-label-use]')) {
    btn.addEventListener('click', () => {
      const runId = btn.dataset.labelLayer || btn.dataset.labelUse;
      if (!runId) return;
      if (activeLabelRunId === runId) {
        setActiveLabelRun(null);
        sendView();
        renderRail();
        if (lastSessions.length) renderSessions(lastSessions, Date.now());
      } else {
        const run = railRuns.find((r) => r.id === runId);
        if (run) {
          switchDerivation(currentSession, currentMapRunId, resolveAncestorMaskId(railRuns, run), run);
        }
      }
    });
  }
  for (const btn of railCards.querySelectorAll('[data-run-view]')) {
    btn.addEventListener('click', () => {
      const runId = btn.dataset.runView;
      if (!confirm(`Delete run ${runId}? Its record is removed; the session chunks are never touched.`)) return;
      if (activeMaskId === runId) {
        activeMaskId = null;
        rayCleanOn = false;
        viewDirty = true;
      }
      if (activeLabelRunId === runId) {
        setActiveLabelRun(null);
        viewDirty = true;
      }
      void railJSON(`/sessions/${encodeURIComponent(currentSession)}/runs/${runId}${mapQuery()}`, { method: 'DELETE' })
        .then(() => {
          refreshRail();
          void refreshSessions();
        })
        .catch((error) => alert(`delete failed: ${error.message}`));
    });
  }
}

function readStageParams(stageId) {
  const params = {};
  const prefix = `${stageId}-param-`;
  for (const input of railCards.querySelectorAll(`input[id^="${prefix}"]`)) {
    params[input.id.slice(prefix.length)] = Number(input.value);
  }
  return params;
}

async function startStageRun(stage, params, parentRunId = null) {
  if (!currentSession) return;
  if (!currentMapRunId) {
    alert('Select a finished map run first before starting a pipeline stage.');
    return;
  }
  const runBtn = document.getElementById(`${stage}-run`);
  if (runBtn) runBtn.disabled = true;
  try {
    const body = { map_run_id: currentMapRunId, stage, params };
    if (parentRunId) body.parent_run_id = parentRunId;
    const run = await railJSON(`/sessions/${encodeURIComponent(currentSession)}/runs`, {
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify(body),
    });
    void refreshSessions();
    pollRun(run.id);
  } catch (error) {
    alert(`run failed to start: ${error.message}`);
    refreshRail();
  }
}

// ALIGN helpers (P1-3). Errors land inline on the card, not in an alert — the
// server's validation messages are the useful part.
function alignError(message) {
  const el = document.getElementById('align-err');
  if (el) {
    el.style.display = 'block';
    el.textContent = message;
  }
}

async function putCorrections(corrections) {
  if (!currentSession || !corrections) return;
  try {
    await railJSON(`/sessions/${encodeURIComponent(currentSession)}/pose-corrections`, {
      method: 'PUT',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify(corrections),
    });
    await fetchInstalledCorrections();
    refreshRail();
  } catch (error) {
    alignError(error.message);
  }
}

async function deleteCorrections() {
  if (!currentSession) return;
  try {
    await railJSON(`/sessions/${encodeURIComponent(currentSession)}/pose-corrections`, {
      method: 'DELETE',
    });
    refreshRail();
  } catch (error) {
    alignError(error.message);
  }
}

async function installCorrections(file) {
  if (!file || !currentSession) return;
  try {
    const corrections = JSON.parse(await file.text());
    await putCorrections(corrections);
  } catch (error) {
    alignError(`not valid JSON: ${error.message}`);
  }
}

async function fetchInstalledCorrections() {
  if (!currentSession) return;
  try {
    const res = await fetch(`/sessions/${encodeURIComponent(currentSession)}/pose-corrections`);
    // Only overwrite the held copy on a successful read: after "view raw" the
    // GET 404s, and clobbering the held JSON here would defeat restore (found
    // by the P1 browser verification — restore never reappeared).
    if (res.ok) heldCorrections = await res.json();
  } catch {
    // keep whatever is held
  }
}

function pollRun(runId) {
  if (railPollTimer) clearTimeout(railPollTimer);
  const tick = async () => {
    let finishedRun = null;
    try {
      const run = await railJSON(`/sessions/${encodeURIComponent(currentSession)}/runs/${runId}${mapQuery()}`);
      if (run.status === 'running') {
        railPollTimer = setTimeout(tick, 1500);
        return;
      }
      finishedRun = run;
    } catch (error) {
      // run vanished (deleted) or server gone: stop polling quietly
    }
    railPollTimer = null;
    refreshRail();
    void refreshSessions();
    if (finishedRun && finishedRun.status === 'done' && finishedRun.label_file) {
      switchDerivation(currentSession, currentMapRunId, resolveAncestorMaskId(railRuns, finishedRun), finishedRun);
    }
  };
  railPollTimer = setTimeout(tick, 1200);
  refreshRail();
}

// A run completing broadcasts session_rebuilt (the WS handler above re-fetches
// the cloud). The rail re-polls its run list on a slow interval so status and
// session switches surface without a manual reload; the render is skipped
// when nothing changed so open parameter inputs never lose focus.
setInterval(() => {
  if (railOpen && currentSession && !railPollTimer) void refreshRail();
}, 4000);
setInterval(() => {
  if (currentSession) void refreshTrimBadge();
}, 8000);


const advancedToggle = document.getElementById('advanced-toggle');
const advancedConnect = document.getElementById('advanced-connect');
advancedToggle.addEventListener('click', () => {
  const showing = advancedConnect.style.display !== 'none';
  advancedConnect.style.display = showing ? 'none' : 'inline';
  advancedToggle.classList.toggle('active', !showing);
});

connect(sessionInput.value.trim());
