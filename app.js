// Survey drone explorer: orbit, guided tour, exploded view, cutaway / x-ray skins and capped section cuts.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { DRACOLoader } from 'three/addons/loaders/DRACOLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

const MODEL = window.DRONE_MODEL_URL || './drone.glb';
const DRACO_PATH = 'https://cdn.jsdelivr.net/npm/three@0.170.0/examples/jsm/libs/draco/gltf/';
const $ = (s) => document.querySelector(s);
const clamp = THREE.MathUtils.clamp;
const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };
const easeIO = (t) => (t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2);
const approach = (cur, target, rate, dt) => cur + (target - cur) * (1 - Math.exp(-rate * dt));

// ------------------------------------------------------------------ renderer / scene
const stage = $('#stage');
const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, stencil: true, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(innerWidth, innerHeight);
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 0.95;
renderer.localClippingEnabled = true;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.autoClear = false;            // the environment and the airframe are drawn as two layers (see renderFrame)
stage.appendChild(renderer.domElement);

const scene = new THREE.Scene();
const pmrem = new THREE.PMREMGenerator(renderer);
scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
scene.environmentIntensity = 0.6;

// a hidden tab / pane can report a 0 x 0 window: keep the aspect finite or the camera turns NaN
const viewAspect = () => (innerWidth > 0 && innerHeight > 0 ? innerWidth / innerHeight : 1.6);
const camera = new THREE.PerspectiveCamera(32, viewAspect(), 0.02, 16000);
camera.position.set(-3.4, 1.9, 3.6);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.minDistance = 0.2;
controls.maxDistance = 10;
controls.autoRotateSpeed = 0.1;     // one turn in ten minutes
controls.target.set(0, 0, 0);

scene.add(new THREE.HemisphereLight(0xf2f6ff, 0x3b4656, 0.55));
const key = new THREE.DirectionalLight(0xffffff, 1.7);
key.position.set(2.5, 6, -3);
key.castShadow = true;
key.shadow.mapSize.set(2048, 2048);
Object.assign(key.shadow.camera, { left: -2.4, right: 2.4, top: 2.4, bottom: -2.4, near: 1, far: 16 });
key.shadow.bias = -0.0004;
key.shadow.normalBias = 0.02;
key.shadow.radius = 4;
scene.add(key);
const fill = new THREE.DirectionalLight(0xdfe8ff, 0.6);
fill.position.set(-4, 2, 4);
scene.add(fill);

// The environment (ground, sky) lives in its own scene: it is drawn first, and in the exploded view it is
// drawn into a small render target and blurred, so the parts stand out against it.
const envScene = new THREE.Scene();

// ground 100 m below the drone: aerial photographs of glaciers and ridges in Heer Land, Svalbard (Norwegian Polar
// Institute, 2008-2012), shown as if from 800 m up: one scene metre stands for 8 m of terrain. Three nested
// squares, each 4096 px, keep it sharp from straight below the drone out to the rim, where it eases out by viewing
// angle to nothing (in metres it would pile up into a thin line at the horizon) and takes on a little aerial haze.
const GROUND_Y = -100, GROUND_R = 2700, GROUND_FADE = 420;
const GROUND_SIZE = [360, 1150, 5400];          // side of each square, scene metres (see scripts/sat_tool.html)
const GROUND_URLS = window.DRONE_GROUND || ['./ground_0.webp', './ground_1.webp', './ground_2.webp'];
const groundReady = [0, 0, 0];                  // each level fades in once its image has arrived
function groundTexture(url, i) {
  const t = new THREE.TextureLoader().load(url, (tex) => {
    // phones: half size is as sharp as their screens can show, at a quarter of the memory
    const im = tex.image, lim = Math.min(renderer.capabilities.maxTextureSize, Math.min(screen.width, screen.height) < 600 ? 2048 : 4096);
    if (im.width > lim) {
      const c = document.createElement('canvas');
      c.width = c.height = lim;
      const g = c.getContext('2d');
      g.imageSmoothingQuality = 'high';
      g.drawImage(im, 0, 0, lim, lim);
      tex.image = c;
    }
    groundReady[i] = 1;
  });
  t.colorSpace = THREE.SRGBColorSpace;
  t.flipY = false;
  t.anisotropy = renderer.capabilities.getMaxAnisotropy();
  return t;
}
const ground = new THREE.Mesh(new THREE.PlaneGeometry(GROUND_R * 2, GROUND_R * 2), new THREE.ShaderMaterial({
  transparent: true, depthWrite: false,
  uniforms: {
    uColor: { value: new THREE.Color() }, uHaze: { value: new THREE.Color() }, uOpacity: { value: 1 },
    uFade: { value: new THREE.Vector2(Math.atan(-GROUND_Y / GROUND_FADE), Math.atan(-GROUND_Y / GROUND_R)) }, uHeight: { value: -GROUND_Y },
    uMap0: { value: groundTexture(GROUND_URLS[0], 0) }, uMap1: { value: groundTexture(GROUND_URLS[1], 1) }, uMap2: { value: groundTexture(GROUND_URLS[2], 2) },
    uReady: { value: new THREE.Vector3() },
  },
  vertexShader: `
    varying vec2 vP;
    void main() {
      vec4 w = modelMatrix * vec4(position, 1.0);
      vP = w.xz;
      gl_Position = projectionMatrix * viewMatrix * w;
    }`,
  fragmentShader: `
    uniform sampler2D uMap0, uMap1, uMap2;
    uniform vec3 uColor, uHaze, uReady;
    uniform float uOpacity, uHeight;
    uniform vec2 uFade;
    varying vec2 vP;
    const float SOFT = 1.0;      // reads one mip coarser than the screen needs: slightly out of focus behind the drone
    // 1 inside the square of side s, easing to 0 over its outer tenth
    float inside(float s) { vec2 e = 0.5 - abs(vP / s); return smoothstep(0.0, 0.1, min(e.x, e.y)); }
    void main() {
      vec3 col = texture2D(uMap2, vP / ${GROUND_SIZE[2].toFixed(1)} + 0.5, SOFT).rgb;
      col = mix(col, texture2D(uMap1, vP / ${GROUND_SIZE[1].toFixed(1)} + 0.5, SOFT).rgb, inside(${GROUND_SIZE[1].toFixed(1)}) * uReady.y);
      col = mix(col, texture2D(uMap0, vP / ${GROUND_SIZE[0].toFixed(1)} + 0.5, SOFT).rgb, inside(${GROUND_SIZE[0].toFixed(1)}) * uReady.x);
      float dist = length(vP);
      col = mix(col * uColor, uHaze, 0.45 * (1.0 - exp(-dist / 2000.0)));
      float angle = atan(uHeight, dist);
      gl_FragColor = vec4(col, smoothstep(uFade.y, uFade.x, angle) * uOpacity * uReady.z);
      gl_FragColor = sRGBTransferOETF(gl_FragColor);   // display values in both the canvas and the blur target
    }`,
}));
ground.rotation.x = -Math.PI / 2;
ground.position.y = GROUND_Y;
ground.renderOrder = -2;
envScene.add(ground);

function radialTexture(size, stops) {
  const c = document.createElement('canvas');
  c.width = c.height = size;
  const g = c.getContext('2d'), r = size / 2, grad = g.createRadialGradient(r, r, 0, r, r, r);
  for (const [at, alpha] of stops) grad.addColorStop(at, `rgba(255,255,255,${alpha})`);
  g.fillStyle = grad;
  g.fillRect(0, 0, size, size);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

// night sky: stars on the upper hemisphere, fading out towards the horizon. Seeded, so it is the same on every visit.
const SKY_R = 7000;
const sky = new THREE.Group();
{
  let seed = 20261104;
  const rnd = () => { seed = (seed + 0x6D2B79F5) | 0; let t = Math.imul(seed ^ (seed >>> 15), 1 | seed); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  const dot = radialTexture(32, [[0, 1], [0.4, 0.8], [1, 0]]);
  for (const [count, size, tint] of [[3200, 2, 0.8], [1000, 3, 1], [240, 4.6, 1.3]]) {
    const pos = new Float32Array(count * 3), col = new Float32Array(count * 3);
    for (let i = 0; i < count; i++) {
      const y = rnd(), a = rnd() * Math.PI * 2, r = Math.sqrt(1 - y * y);
      pos.set([r * Math.cos(a) * SKY_R, y * SKY_R, r * Math.sin(a) * SKY_R], i * 3);
      const warm = rnd(), b = tint * (0.6 + 0.4 * rnd()) * smooth(0, 0.1, y);      // a few warm stars among the blue-white
      col.set(warm < 0.15 ? [b, b * 0.86, b * 0.7] : [b * 0.86, b * 0.92, b], i * 3);
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
    const pts = new THREE.Points(geo, new THREE.PointsMaterial({
      size: size * Math.min(window.devicePixelRatio, 2), sizeAttenuation: false, map: dot, vertexColors: true,
      transparent: true, depthWrite: false, toneMapped: false, blending: THREE.AdditiveBlending,
    }));
    pts.renderOrder = -4;
    pts.frustumCulled = false;
    sky.add(pts);
  }
}
// aurora borealis: curtains around the sky with sharp lower edges and vertical rays that fade upward, green low
// and violet high. Noise runs on the unit circle of the azimuth, so there is no seam; it drifts very slowly.
// Ribbons in a flat projection of the sky carry it overhead, crossing the zenith at different angles.
const aurora = new THREE.Mesh(new THREE.SphereGeometry(SKY_R * 1.05, 48, 24, 0, Math.PI * 2, 0, Math.PI / 2), new THREE.ShaderMaterial({
  side: THREE.BackSide, transparent: true, depthWrite: false, toneMapped: false,
  blending: THREE.CustomBlending, blendEquation: THREE.AddEquation, blendSrc: THREE.OneFactor, blendDst: THREE.OneFactor,
  uniforms: { uTime: { value: 0 } },
  vertexShader: `
    varying vec3 vD;
    void main() { vD = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }`,
  fragmentShader: `
    uniform float uTime;
    varying vec3 vD;
    float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
    float noise(vec2 p) {
      vec2 i = floor(p), f = fract(p);
      f = f * f * (3.0 - 2.0 * f);
      return mix(mix(hash(i), hash(i + vec2(1, 0)), f.x), mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), f.x), f.y);
    }
    vec3 curtain(vec2 c, float alt, float s) {
      float t = uTime;
      float base = 0.018 + 0.11 * noise(c * 1.1 + s + t * 0.012) + 0.016 * noise(c * 6.0 + s * 3.0 - t * 0.03);
      float h = alt - base;
      float reach = 0.16 + 0.3 * noise(c * 2.2 + s + 9.0);
      float body = smoothstep(-0.008, 0.012, h) * exp(-max(h, 0.0) / reach * 2.4);
      float rays = 0.4 + 0.9 * pow(noise(c * 42.0 + vec2(s, t * 0.05)), 2.0) + 0.35 * noise(c * 15.0 - vec2(t * 0.03, s));
      // separate arcs with wide dark gaps between them, so the curtains never close into a ring
      float region = smoothstep(0.5, 0.7, noise(c * 1.2 + s * 1.7 + t * 0.008)) * smoothstep(0.45, 0.6, noise(c * 2.7 + s * 4.1));
      vec3 col = mix(vec3(0.10, 1.0, 0.48), vec3(0.08, 0.72, 0.78), smoothstep(0.02, 0.14, h));
      col = mix(col, vec3(0.58, 0.20, 0.92), smoothstep(0.1, 0.34, h));
      return col * body * rays * region;
    }
    vec3 ribbon(vec2 p, float turn, float off, float s) {
      float t = uTime;
      p = mat2(cos(turn), -sin(turn), sin(turn), cos(turn)) * p;
      float h = p.y - off + 0.4 * sin(p.x * 0.9 + s + t * 0.01) + 0.5 * (noise(p * 1.1 + s + t * 0.01) - 0.5);
      float body = smoothstep(-0.03, 0.02, h) * exp(-max(h, 0.0) / (0.28 + 0.3 * noise(vec2(p.x * 0.8, s))) * 2.4);
      float rays = 0.4 + 0.9 * pow(noise(vec2(p.x * 16.0 + t * 0.03, s)), 2.0) + 0.35 * noise(vec2(p.x * 6.0 - t * 0.02, s + 5.0));
      float region = smoothstep(0.25, 0.6, noise(p * 0.8 + s * 1.7 + t * 0.008));
      vec3 col = mix(vec3(0.10, 1.0, 0.48), vec3(0.08, 0.72, 0.78), smoothstep(0.03, 0.22, h));
      col = mix(col, vec3(0.58, 0.20, 0.92), smoothstep(0.16, 0.55, h));
      return col * body * rays * region;
    }
    void main() {
      vec3 d = normalize(vD);
      vec2 c = d.xz / max(length(d.xz), 1e-4);
      vec3 col = curtain(c, d.y, 3.1) + 0.8 * curtain(c, d.y, 11.7) + 0.6 * curtain(c, d.y, 23.3);
      col *= smoothstep(0.0, 0.03, d.y) * (1.0 - smoothstep(0.55, 0.9, d.y));
      vec2 p = d.xz / (d.y + 0.3);
      col += (ribbon(p, 0.5, -0.5, 4.3) + 0.8 * ribbon(p, 2.1, 0.1, 13.9) + 0.7 * ribbon(p, 3.9, 0.6, 29.1)) * smoothstep(0.12, 0.4, d.y);
      col *= 0.12;
      gl_FragColor = vec4(col, max(col.r, max(col.g, col.b)));
    }`,
}));
aurora.renderOrder = -3;
aurora.frustumCulled = false;
sky.add(aurora);
envScene.add(sky);

// The environment goes through a half-size target and a few separable gaussian passes; the result (display values,
// premultiplied) is laid down before the airframe. Strength follows the explode amount.
const blur = (() => {
  const mk = () => new THREE.WebGLRenderTarget(2, 2, { depthBuffer: false });
  const a = mk(), b = mk();
  const cam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
  const tri = new THREE.BufferGeometry();
  tri.setAttribute('position', new THREE.Float32BufferAttribute([-1, -1, 0, 3, -1, 0, -1, 3, 0], 3));
  const vs = 'varying vec2 vUv; void main() { vUv = position.xy * 0.5 + 0.5; gl_Position = vec4(position.xy, 0.0, 1.0); }';
  const pass = new THREE.Mesh(tri, new THREE.ShaderMaterial({
    depthTest: false, depthWrite: false,
    uniforms: { uTex: { value: null }, uStep: { value: new THREE.Vector2() } },
    vertexShader: vs,
    fragmentShader: `
      uniform sampler2D uTex;
      uniform vec2 uStep;
      varying vec2 vUv;
      void main() {
        vec4 c = texture2D(uTex, vUv) * 0.2270270;
        c += (texture2D(uTex, vUv + uStep * 1.3846154) + texture2D(uTex, vUv - uStep * 1.3846154)) * 0.3162162;
        c += (texture2D(uTex, vUv + uStep * 3.2307692) + texture2D(uTex, vUv - uStep * 3.2307692)) * 0.0702703;
        gl_FragColor = c;
      }`,
  }));
  const show = new THREE.Mesh(tri, new THREE.ShaderMaterial({
    depthTest: false, depthWrite: false, transparent: true, premultipliedAlpha: true,
    uniforms: { uTex: { value: a.texture } },
    vertexShader: vs,
    fragmentShader: 'uniform sampler2D uTex; varying vec2 vUv; void main() { gl_FragColor = texture2D(uTex, vUv); }',
  }));
  pass.frustumCulled = show.frustumCulled = false;
  const one = new THREE.Scene(), two = new THREE.Scene();
  one.add(pass); two.add(show);
  return {
    amount: 0,
    render() {
      const r = renderer.getDrawingBufferSize(new THREE.Vector2()).multiplyScalar(0.5).floor();
      if (a.width !== r.x || a.height !== r.y) { a.setSize(r.x, r.y); b.setSize(r.x, r.y); }
      const keep = renderer.getClearAlpha();
      renderer.setClearAlpha(0);
      renderer.setRenderTarget(a);
      renderer.clear();
      renderer.render(envScene, camera);
      const k = this.amount * 3.2;
      for (let i = 0; i < 3; i++) {
        for (const [src, dst, x, y] of [[a, b, 1, 0], [b, a, 0, 1]]) {
          pass.material.uniforms.uTex.value = src.texture;
          pass.material.uniforms.uStep.value.set(x * k * (i + 1) / src.width, y * k * (i + 1) / src.height);
          renderer.setRenderTarget(dst);
          renderer.render(one, cam);
        }
      }
      renderer.setRenderTarget(null);
      renderer.setClearAlpha(keep);
      renderer.render(two, cam);
    },
  };
})();

// ------------------------------------------------------------------ state
const S = {
  explode: 0, explodeT: 0, ctrl: 0, ctrlT: 0,
  shell: 'cutaway', skinOp: 1, cut: 0,
  section: 'off', secPos: 0.5, secPosT: 0.5, flip: false, caps: true, sweep: null,
  labels: innerWidth > 700, rotate: true, spin: false, spinRate: 0, wire: false, ground: true,
  hovered: null, selected: null, isolate: null, focus: null,
  hidden: new Set(),
};
const clipPlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
const parts = [];
const byName = {};
let bounds = new THREE.Box3();
let totalTris = 0;
let glbBytes = 0;
let interiorFill = 0;   // share of the fuselage interior occupied by parts (measured in Blender, glTF extras)

// ------------------------------------------------------------------ loading
// Two levels of detail exported from the same Blender build: phones and low-memory devices start on Lite.
const LOD_URLS = window.DRONE_LODS || { hd: MODEL, lite: MODEL.replace(/drone\.glb$/, 'drone_lite.glb') };
const weakDevice = matchMedia('(max-width: 700px)').matches || (navigator.deviceMemory && navigator.deviceMemory < 4);
let lod = new URLSearchParams(location.search).get('lod') || (weakDevice ? 'lite' : 'hd');
let modelRoot = null, firstLoad = true;
const draco = new DRACOLoader().setDecoderPath(DRACO_PATH);
const loader = new GLTFLoader().setDRACOLoader(draco);

function loadModel(level) {
  lod = level;
  $('#tHD').classList.toggle('on', lod === 'hd');
  const embed = window.DRONE_EMBED;   // self-contained build: base64 GLBs inlined in the page
  if (embed && embed[lod]) {
    const bin = atob(embed[lod]);
    const buf = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) buf[i] = bin.charCodeAt(i);
    glbBytes = buf.byteLength;
    loader.parse(buf.buffer, '', onLoad, (err) => { $('#loadTxt').textContent = 'Failed to read model: ' + err.message; });
    return;
  }
  loader.load(LOD_URLS[lod], onLoad, (e) => {
    if (!firstLoad) return;
    if (e.total) $('#loadBar').style.width = (100 * e.loaded / e.total).toFixed(0) + '%';
    $('#loadTxt').textContent = Math.round(e.loaded / 1024) + ' KB';
  }, (err) => { $('#loadTxt').textContent = 'Failed to load model: ' + err.message; });
  fetch(LOD_URLS[lod], { method: 'HEAD' }).then((r) => (glbBytes = +r.headers.get('content-length') || glbBytes)).catch(() => {});
}

function disposeModel() {
  if (!modelRoot) return;
  scene.remove(modelRoot);
  modelRoot.traverse((o) => { if (o.isMesh) { o.geometry.dispose(); [].concat(o.material).forEach((m) => m.dispose()); } });
  capsGroup.children.slice().forEach((c) => { c.material.dispose(); capsGroup.remove(c); });
  parts.length = 0;
  for (const k in byName) delete byName[k];
  labelEls.length = 0;
  $('#labels').innerHTML = '';
  $('#leaders').innerHTML = '';
  $('#partList').innerHTML = '';
  totalTris = 0;
}

function onLoad(gltf) {
  const keep = { sel: S.selected && S.selected.name, iso: S.isolate && S.isolate.name, focus: S.focus && S.focus.name };
  disposeModel();
  const root = (modelRoot = gltf.scene);
  scene.add(root);
  root.updateMatrixWorld(true);
  root.traverse((o) => { if (o.userData && o.userData.label) collectPart(o); });
  const rootNode = root.getObjectByName('SurveyDrone');
  interiorFill = (rootNode && rootNode.userData.fill) || 0;
  parts.sort((a, b) => a.order - b.order);
  parts.forEach((p, i) => { p.index = i; p.delay = (i / parts.length) * 0.45; });
  bounds = new THREE.Box3().setFromObject(root);
  buildCaps();
  splitShell();
  buildPartList();
  buildLabels();
  layoutRing();
  for (const n of S.hidden) byName[n] && byName[n].row.classList.add('hidden');
  S.selected = byName[keep.sel] || null;
  S.isolate = byName[keep.iso] || null;
  S.focus = byName[keep.focus] || null;
  if (firstLoad) {
    firstLoad = false;
    setShell('solid', true);
    setSection('off');
    $('#loader').style.opacity = 0;
    setTimeout(() => $('#loader').remove(), 600);
    if (matchMedia('(prefers-reduced-motion: reduce)').matches) {
      // no fly-in, orbit or autoplay: show the tour's first view and wait for the viewer
      S.rotate = false;
      $('#tRotate').classList.remove('on');
      startTour(0);
      stopTour();
      const s = TOUR[0];
      controls.target.set(...s.tgt);
      camera.position.set(...s.cam);
    } else {
      S.explode = 1.15;            // parts fly in and assemble on first load
      camera.position.set(-5.7, 1.3, 6.1);
      startTour(0);
    }
  } else {
    setSection(S.section);
  }
}

function ownMeshes(o) {
  if (o.isMesh) return [o];
  return o.children.filter((c) => c.isMesh && !(c.userData && c.userData.label));
}

// ------------------------------------------------------------------ materials
// Every palette colour from the Blender build becomes a near-black physical material: what tells them apart is how
// they take light (matte carbon weave, bead-blasted and brushed metal, dull plastics, rubber, glass and coated
// lenses that refract). A little object-space noise varies roughness and tone so no surface reads as flat CG.
// kind: 0 plain, 1 carbon twill, 2 brushed metal, 3 fine grain (paint / plastic), 4 fabric
const MAT_SPECS = {
  skin:   { c: [0.010, 0.011, 0.012], m: 0.0, r: 0.66, cc: 0.22, ccr: 0.52, kind: 1, amp: 0.25 },
  blue:   { c: [0.010, 0.011, 0.013], m: 0.0, r: 0.66, cc: 0.22, ccr: 0.52, kind: 1, amp: 0.25 },
  carbon: { c: [0.012, 0.012, 0.013], m: 0.0, r: 0.69, cc: 0.18, ccr: 0.54, kind: 1, amp: 0.35 },
  white:  { c: [0.030, 0.031, 0.033], m: 0.0, r: 0.71, cc: 0.07, ccr: 0.65, kind: 3, amp: 0.2 },
  grey:   { c: [0.022, 0.023, 0.025], m: 0.3, r: 0.73, kind: 3, amp: 0.25 },
  dark:   { c: [0.012, 0.012, 0.013], m: 0.1, r: 0.75, kind: 3, amp: 0.25 },
  alu:    { c: [0.055, 0.057, 0.062], m: 1.0, r: 0.56, kind: 2, amp: 0.45 },
  silver: { c: [0.060, 0.062, 0.066], m: 1.0, r: 0.52, kind: 2, amp: 0.4 },
  gold:   { c: [0.110, 0.075, 0.030], m: 1.0, r: 0.54, kind: 3, amp: 0.2 },
  copper: { c: [0.095, 0.045, 0.025], m: 1.0, r: 0.57, kind: 2, amp: 0.3 },
  pcb:    { c: [0.008, 0.022, 0.012], m: 0.0, r: 0.70, cc: 0.11, ccr: 0.60, kind: 3, amp: 0.2 },
  chip:   { c: [0.008, 0.008, 0.009], m: 0.0, r: 0.67, kind: 3, amp: 0.15 },
  red:    { c: [0.045, 0.006, 0.005], m: 0.0, r: 0.73, cc: 0.05, ccr: 0.65, kind: 3, amp: 0.2 },
  orange: { c: [0.045, 0.016, 0.004], m: 0.0, r: 0.73, cc: 0.05, ccr: 0.65, kind: 3, amp: 0.2 },
  yellow: { c: [0.045, 0.032, 0.004], m: 0.0, r: 0.73, cc: 0.05, ccr: 0.65, kind: 3, amp: 0.2 },
  green:  { c: [0.004, 0.035, 0.010], m: 0.0, r: 0.70, cc: 0.05, ccr: 0.65, kind: 3, amp: 0.2 },
  wblue:  { c: [0.004, 0.012, 0.045], m: 0.0, r: 0.73, cc: 0.05, ccr: 0.65, kind: 3, amp: 0.2 },
  cell:   { c: [0.006, 0.012, 0.035], m: 0.0, r: 0.65, cc: 0.13, ccr: 0.56, kind: 3, amp: 0.15 },
  beige:  { c: [0.040, 0.037, 0.031], m: 0.0, r: 0.93, sheen: 0.6, kind: 4, amp: 0.3 },
  foam:   { c: [0.016, 0.017, 0.019], m: 0.0, r: 0.97, kind: 4, amp: 0.35 },
  rubber: { c: [0.008, 0.008, 0.008], m: 0.0, r: 0.91, kind: 3, amp: 0.3 },
  glass:  { c: [0.55, 0.62, 0.64], m: 0.0, r: 0.1, transmission: 1, ior: 1.5, thickness: 0.006, att: [0.06, 0.09, 0.1], kind: 0, amp: 0.1 },
  lens:   { c: [0.5, 0.48, 0.58], m: 0.0, r: 0.1, transmission: 1, ior: 1.62, thickness: 0.02, att: [0.05, 0.03, 0.09], irid: 1, kind: 0, amp: 0.05 },
};
const MAT_NOISE = `
  varying vec3 vObjP, vObjN;
  float mhash(vec3 p) { p = fract(p * 0.3183099 + 0.1); p *= 17.0; return fract(p.x * p.y * p.z * (p.x + p.y + p.z)); }
  float mnoise(vec3 x) {
    vec3 i = floor(x), f = fract(x);
    f = f * f * (3.0 - 2.0 * f);
    return mix(mix(mix(mhash(i), mhash(i + vec3(1, 0, 0)), f.x), mix(mhash(i + vec3(0, 1, 0)), mhash(i + vec3(1, 1, 0)), f.x), f.y),
               mix(mix(mhash(i + vec3(0, 0, 1)), mhash(i + vec3(1, 0, 1)), f.x), mix(mhash(i + vec3(0, 1, 1)), mhash(i + vec3(1, 1, 1)), f.x), f.y), f.z);
  }
  // 2/2 twill: tows 6 mm wide; each cell's fibres run along u or v, with a soft crown across the tow
  float twill(vec2 q) {
    vec2 c = floor(q / 0.006), l = fract(q / 0.006);
    bool alongU = mod(c.x + c.y, 4.0) < 2.0;
    float across = alongU ? l.y : l.x;
    return (alongU ? 1.0 : 0.62) * (0.75 + 0.25 * sin(3.14159 * across));
  }
  float surfaceVar(int kind) {
    vec3 n = abs(normalize(vObjN)), p = vObjP;
    float w = fwidth(length(p)) * 400.0;                       // fade fine patterns out before they alias
    float v = 0.6 * mnoise(p * 9.0) + 0.4 * mnoise(p * 41.0);   // blotches and fine grain everywhere
    if (kind == 1) {
      vec2 q = n.x > n.y && n.x > n.z ? p.yz : (n.y > n.z ? p.xz : p.xy);
      v = mix(twill(q), v, smoothstep(0.6, 1.5, w)) * 0.7 + 0.3 * v;
    } else if (kind == 2) {
      v = mix(mnoise(vec3(p.x * 1800.0, p.y * 14.0, p.z * 14.0)), v, smoothstep(0.6, 1.5, w)) * 0.6 + 0.4 * v;
    } else if (kind == 4) {
      v = mix(mnoise(p * 900.0), v, smoothstep(0.6, 1.5, w)) * 0.5 + 0.5 * v;
    }
    return v;
  }`;
const _matCache = {};
// overall trim of the airframe: how much light its surfaces give back, and how much of the sky they mirror
const MAT_LIGHT = 0.7, MAT_MIRROR = 0.1;
function makeMaterial(src) {
  const key = (src.name.match(/^D_([a-z]+)/) || [])[1];
  const spec = MAT_SPECS[key];
  if (!spec) return src.clone();
  const m = new THREE.MeshPhysicalMaterial({
    name: src.name, color: new THREE.Color(...spec.c), metalness: spec.m, roughness: spec.r * (1 - MAT_MIRROR),
    clearcoat: Math.min(1, (spec.cc || 0) + (spec.transmission ? 0 : MAT_MIRROR)), clearcoatRoughness: spec.ccr || 0.4,
    sheen: spec.sheen || 0, sheenRoughness: 0.8, sheenColor: new THREE.Color(0.25, 0.25, 0.27),
    transmission: spec.transmission || 0, ior: spec.ior || 1.5, thickness: spec.thickness || 0,
    attenuationColor: spec.att ? new THREE.Color(...spec.att) : new THREE.Color(1, 1, 1), attenuationDistance: spec.att ? 0.02 : Infinity,
    iridescence: spec.irid || 0, iridescenceIOR: 1.8, iridescenceThicknessRange: [250, 420],
    envMap: scene.environment, envMapIntensity: (spec.m > 0.5 ? 0.8 : 0.5) * (1 + MAT_MIRROR) / MAT_LIGHT,
    side: src.side,
  });
  m.userData.hue = src.color.clone();
  m.userData.src = src;
  m.customProgramCacheKey = () => 'drone-' + spec.kind;
  m.onBeforeCompile = (sh) => {
    sh.vertexShader = sh.vertexShader
      .replace('#include <common>', '#include <common>\nvarying vec3 vObjP, vObjN;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvObjP = position; vObjN = normal;');
    sh.uniforms.uAmp = { value: spec.amp };
    sh.fragmentShader = sh.fragmentShader
      .replace('#include <common>', '#include <common>\nuniform float uAmp;\n' + MAT_NOISE)
      .replace('#include <roughnessmap_fragment>', `#include <roughnessmap_fragment>
        float sv = surfaceVar(${spec.kind});
        roughnessFactor = clamp(roughnessFactor * (1.0 + uAmp * (sv - 0.5) * 1.6), 0.02, 1.0);`)
      .replace('#include <color_fragment>', `#include <color_fragment>
        diffuseColor.rgb *= 1.0 + uAmp * (surfaceVar(${spec.kind}) - 0.5) * 1.2;`)
      .replace('#include <opaque_fragment>', `outgoingLight = mix(totalEmissiveRadiance, outgoingLight, ${MAT_LIGHT.toFixed(2)});
        #include <opaque_fragment>`);
  };
  return m;
}

function collectPart(o) {
  const u = o.userData;
  const meshes = ownMeshes(o);
  let best = null, bestN = -1, tris = 0;
  const mats = [];
  for (const m of meshes) {
    m.material = makeMaterial(m.material);
    m.material.userData.base = { color: m.material.color.clone(), metalness: m.material.metalness, roughness: m.material.roughness };
    m.castShadow = true;
    m.receiveShadow = !!u.skin;   // interior stays lit like a cutaway illustration
    m.renderOrder = 1000;
    m.userData.part = null;
    const n = m.geometry.index ? m.geometry.index.count / 3 : m.geometry.attributes.position.count / 3;
    tris += n;
    if (n > bestN) { bestN = n; best = m; }
    mats.push(m.material);
  }
  const e = u.explode || [0, 0, 0];
  const p = {
    node: o, name: o.name, label: u.label, group: u.group, desc: u.desc || '', order: u.order || 0,
    skin: !!u.skin, closed: u.closed !== false, tris: u.tris || tris, meshes, mats,
    base: o.position.clone(), explode: new THREE.Vector3(e[0], e[2], -e[1]),
    color: best ? best.material.color.clone() : new THREE.Color(0x888888),
    hue: best && best.material.userData.hue ? best.material.userData.hue.clone() : new THREE.Color(0x888888),
    opacity: 1, centerLocal: new THREE.Vector3(), size: 0.1,
  };
  for (const m of meshes) m.userData.part = p;
  if (/^(Aileron|Flap|Elevator|Rudder)/.test(p.name)) p.hinge = findHinge(p);
  const box = new THREE.Box3();
  meshes.forEach((m) => box.expandByObject(m));
  if (!box.isEmpty()) {
    const c = box.getCenter(new THREE.Vector3());
    p.centerLocal.copy(o.worldToLocal(c));
    p.size = box.getSize(new THREE.Vector3()).length();
  }
  totalTris += p.tris;
  parts.push(p);
  byName[p.name] = p;
}

function partCenter(p, out = new THREE.Vector3()) { return p.node.localToWorld(out.copy(p.centerLocal)); }

// ------------------------------------------------------------------ section caps (stencil)
const capsGroup = new THREE.Group();
scene.add(capsGroup);
const capGeom = new THREE.PlaneGeometry(1, 1);

function stencilMat(side, op) {
  return new THREE.MeshBasicMaterial({
    side, clippingPlanes: [clipPlane], colorWrite: false, depthWrite: false, depthTest: false,
    stencilWrite: true, stencilFunc: THREE.AlwaysStencilFunc, stencilFail: op, stencilZFail: op, stencilZPass: op,
  });
}

function buildCaps() {
  const back = stencilMat(THREE.BackSide, THREE.IncrementWrapStencilOp);
  const front = stencilMat(THREE.FrontSide, THREE.DecrementWrapStencilOp);
  parts.forEach((p, i) => {
    p.stencil = [];
    if (!p.closed) return;
    const ro = 1 + i * 2;
    for (const m of p.meshes) {
      for (const mat of [back, front]) {
        const s = new THREE.Mesh(m.geometry, mat);
        s.renderOrder = ro;
        s.raycast = () => {};
        s.visible = false;
        s.matrixAutoUpdate = false;
        m.add(s);
        p.stencil.push(s);
      }
    }
    const col = p.hue.clone().multiplyScalar(0.3).addScalar(0.03);
    const capMat = new THREE.MeshStandardMaterial({
      color: col, metalness: 0.05, roughness: 0.8, side: THREE.DoubleSide,
      emissive: col.clone().multiplyScalar(0.18),
      stencilWrite: true, stencilRef: 0, stencilFunc: THREE.NotEqualStencilFunc,
      stencilFail: THREE.ReplaceStencilOp, stencilZFail: THREE.ReplaceStencilOp, stencilZPass: THREE.ReplaceStencilOp,
    });
    const cap = new THREE.Mesh(capGeom, capMat);
    cap.renderOrder = ro + 0.5;
    cap.onAfterRender = (r) => r.clearStencil();
    cap.raycast = () => {};
    cap.visible = false;
    capsGroup.add(cap);
    p.cap = cap;
  });
}

// section plane outline
const secFrame = new THREE.LineSegments(
  new THREE.EdgesGeometry(new THREE.PlaneGeometry(1, 1)),
  new THREE.LineBasicMaterial({ color: 0xe0362b, transparent: true, opacity: 0.7, depthTest: true }));
secFrame.visible = false;
scene.add(secFrame);
const secFill = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({
  color: 0xe0362b, transparent: true, opacity: 0.05, side: THREE.DoubleSide, depthWrite: false }));
secFill.raycast = () => {};
secFrame.add(secFill);

const AXES = {
  z: { n: new THREE.Vector3(0, 0, -1), i: 'z', name: 'Side (buttock line)' },
  x: { n: new THREE.Vector3(1, 0, 0), i: 'x', name: 'Station' },
  y: { n: new THREE.Vector3(0, -1, 0), i: 'y', name: 'Plan (waterline)' },
};

function setSection(axis) {
  S.section = axis;
  const on = axis !== 'off';
  for (const p of parts) for (const m of p.mats) {
    const half = m.userData.halfPlane;
    m.clippingPlanes = [...(half ? [half] : []), ...(on ? [clipPlane] : [])];
    m.side = half || (on && !p.closed) ? THREE.DoubleSide : THREE.FrontSide;
    m.needsUpdate = true;
  }
  document.querySelectorAll('#secSeg button').forEach((b) => b.classList.toggle('on', b.dataset.v === axis));
  if (on && !S.sweep) {
    const start = { z: 0.0, x: -0.3, y: -0.02 }[axis];
    S.secPos = S.secPosT = sectionNorm(axis, start);
  }
}

function sectionNorm(axis, metres) {
  const i = AXES[axis].i;
  return (metres - bounds.min[i]) / (bounds.max[i] - bounds.min[i]);
}

function sectionValue(t) {
  const a = AXES[S.section];
  if (!a) return 0;
  const lo = bounds.min[a.i], hi = bounds.max[a.i];
  return lo + (hi - lo) * t;
}

function updateSection() {
  const on = S.section !== 'off';
  secFrame.visible = on;
  const showCaps = on && S.caps;
  if (!on) {
    for (const p of parts) { if (p.cap) p.cap.visible = false; p.stencil && p.stencil.forEach((s) => (s.visible = false)); }
    $('#secOut').textContent = '—';
    return;
  }
  const a = AXES[S.section];
  if (!Number.isFinite(S.secPos)) S.secPos = S.secPosT = 0.5;   // computed before bounds existed
  const v = sectionValue(S.secPos);
  if (!Number.isFinite(v)) return;        // bounds not ready (model swap in progress): keep the last plane
  const n = a.n.clone().multiplyScalar(S.flip ? -1 : 1);
  // keep n·p + c >= 0  → points beyond the plane along n stay
  clipPlane.normal.copy(n);
  clipPlane.constant = -(n.x * (a.i === 'x' ? v : 0) + n.y * (a.i === 'y' ? v : 0) + n.z * (a.i === 'z' ? v : 0));
  const c = bounds.getCenter(new THREE.Vector3());
  const sz = bounds.getSize(new THREE.Vector3());
  const pt = c.clone();
  pt[a.i] = v;
  secFrame.position.copy(pt);
  secFrame.lookAt(pt.clone().add(a.n));
  const dims = a.i === 'x' ? [sz.z, sz.y] : a.i === 'y' ? [sz.x, sz.z] : [sz.x, sz.y];
  secFrame.scale.set(dims[0] * 1.08 + 0.1, dims[1] * 1.08 + 0.1, 1);
  if (a.i === 'z') secFrame.scale.set(sz.x * 1.08 + 0.1, sz.y * 1.08 + 0.1, 1);
  for (const p of parts) {
    const vis = p.node.visible && partVisible(p) && p.opacity > 0.6;
    if (p.cap) {
      p.cap.visible = showCaps && vis;
      p.cap.position.copy(pt);
      p.cap.lookAt(pt.clone().add(a.n));
      p.cap.scale.set(8, 8, 1);
    }
    if (p.stencil) for (const s of p.stencil) s.visible = showCaps && vis;
  }
  $('#secOut').textContent = (v >= 0 ? '+' : '') + v.toFixed(3) + ' m';
}

// ------------------------------------------------------------------ skins, explode, highlight
function setShell(mode, instant) {
  S.shell = mode;
  document.querySelectorAll('#shellSeg button').forEach((b) => b.classList.toggle('on', b.dataset.v === mode));
  if (instant) { S.skinOp = skinTarget(); S.cut = mode === 'solid' ? 0 : 1; }
}
const skinTarget = () => ({ solid: 1, cutaway: 1, ghost: 0.13, hidden: 0 })[S.shell];
const isPanel = (p) => p.name === 'Access_Panel_L' || p.name === 'Access_Panel_R';
const partVisible = (p) => !S.hidden.has(p.name);
const HL = new THREE.Color();
const ACCENT = new THREE.Color(0x2f73ff);

// ------------------------------------------------------------------ control surfaces
const _pv = new THREE.Vector3(), _pv2 = new THREE.Vector3();
const D2R = Math.PI / 180;
function findHinge(p) {
  // hinge line = leading edge of the surface: the most-forward point at each span end
  const pts = [];
  for (const m of p.meshes) {
    const pos = m.geometry.attributes.position;
    const mat = m === p.node ? null : m.matrix;
    for (let i = 0; i < pos.count; i++) {
      const v = new THREE.Vector3().fromBufferAttribute(pos, i);
      if (mat) v.applyMatrix4(mat);
      pts.push(v);
    }
  }
  if (!pts.length) return null;
  const box = new THREE.Box3().setFromPoints(pts);
  const size = box.getSize(new THREE.Vector3());
  const L = size.y > size.z ? 'y' : 'z';
  const lo = box.min[L], hi = box.max[L], band = (hi - lo) * 0.06;
  const fwd = (sel) => pts.filter(sel).reduce((a, b) => (b.x < a.x ? b : a));
  const a = fwd((v) => v[L] < lo + band), b = fwd((v) => v[L] > hi - band);
  const axis = b.clone().sub(a).normalize();
  if (L === 'z' && axis.z > 0) axis.negate();     // +angle = trailing edge down
  if (L === 'y' && axis.y < 0) axis.negate();
  return { pivot: a, axis };
}
function deflection(p, t) {
  const n = p.name;
  if (n.startsWith('Aileron')) return (n.endsWith('_L') ? 1 : -1) * 20 * D2R * Math.sin(t * 2.0);
  if (n.startsWith('Flap')) return 24 * D2R * (0.5 - 0.5 * Math.cos(t * 0.9));
  if (n.startsWith('Elevator')) return 16 * D2R * Math.sin(t * 1.4 + 1);
  if (n === 'Rudder') return 22 * D2R * Math.sin(t * 1.1 + 2);
  return 0;
}

// position along a waypoint route at fraction k of its length
function along(route, k, out) {
  out.set(0, 0, 0);
  let total = 0;
  for (let i = 1; i < route.length; i++) total += route[i].distanceTo(route[i - 1]);
  let d = k * total;
  for (let i = 1; i < route.length; i++) {
    const L = route[i].distanceTo(route[i - 1]);
    if (d <= L || i === route.length - 1) return out.lerpVectors(route[i - 1], route[i], L > 0 ? Math.min(1, d / L) : 1);
    d -= L;
  }
  return out;
}
// collision-free exploded view, planned on the HD model by scripts/plan_explode.js (rerun it after the model changes)
// { part: [slot, ...waypoints relative to its start] }: parts leave in waves (slots), along their route
const EXPLODE_PLAN = {"Access_Panel_L":[0,[0,0.02,0.4]],"Access_Panel_R":[0,[0,0.02,-0.4]],"Aux_Electronics":[4,[-0.135,0.405,0]],"Battery_Management":[1,[0,0.02,0],[0,0.02,0.28],[0,0.62,0.28],[0,0.62,0]],"Battery_Pack":[4,[0.05,0.4,0]],"Belly_Battery":[1,[0,-0.3,0]],"Data_Processing_Unit":[2,[0,0,0.268],[0,0.756,0.268],[0,0.756,0]],"Datalink_Radio":[3,[0,0,0.244],[0,0.3,0.244],[0,0.3,0]],"Electric_Motor":[1,[0.28,0,0]],"ESC":[4,[0,0.26,0]],"Flight_Controller":[5,[0,0.02,0],[0,0.02,-0.256],[0,0.44,-0.256],[0,0.44,0]],"GNSS_Receiver":[5,[0,-0.02,0],[0,-0.02,0.268],[0,0.405,0.268],[0,0.405,0]],"Elevator_L":[4,[0.1,0,0]],"H_Stabilizer_L":[3,[0.1,0,0.28]],"Elevator_R":[3,[0.1,0,0]],"H_Stabilizer_R":[2,[0.1,0,-0.28]],"IMU":[4,[0,0,0.256],[-0.05,0.36,0.256],[-0.05,0.36,0]],"LiDAR_Control_Unit":[3,[-0.1,0.42,0]],"LiDAR_Sensor":[1,[0,0,0.292],[-0.1,-0.32,0.292],[-0.1,-0.32,0]],"Mapping_Camera":[0,[0,-0.42,0]],"Motor_Mount":[2,[0.12,0,0]],"Nose_Bumper":[3,[-0.3,0,0.22]],"Parachute_System":[0,[0,0.02,0],[0,0.02,0.292],[0,0.95,0.292],[0,0.95,0]],"Payload_Battery":[3,[0.1,0.62,0]],"Payload_Computer":[6,[0,0.72,0.45]],"Power_Distribution":[5,[0,0.3,0]],"Propeller":[0,[0.5,0,0]],"Remote_ID_ADSB":[3,[0.06,0.4,0]],"Satcom_Modem":[3,[-0.06,0.95,0.45]],"Storage_Array":[6,[0,0.82,0.45]],"Tail_Equipment":[4,[0,0,0.22],[0,0.3,0.22],[0.2,0.3,0.22]],"Tail_Servos":[4,[0,0.24,0]],"Comm_Antenna":[1,[0,0.24,0]],"GNSS_Antenna":[1,[0,0.16,0]],"Top_Hatch":[0,[0,0.42,0]],"Ventilation_Fan":[3,[0,0,0.22],[0,0.7,0.22]],"Ventral_Fin":[0,[0.12,-0.24,0]],"Rudder":[1,[0.1,0,0]],"Vertical_Fin":[0,[0,0.02,0],[0,0.02,0.232],[0.12,0.3,0.232],[0.12,0.3,0]],"Aileron_L":[1,[0.12,-0.05,0]],"Flap_L":[1,[0.1,-0.06,0]],"Pitot_Probe":[1,[-0.16,-0.08,0]],"Wing_Structure_L":[2,[0,-0.16,0]],"Wing_L":[0,[0,0.05,0.62]],"Aileron_R":[1,[0.12,-0.05,0]],"Flap_R":[1,[0.1,-0.06,0]],"Wing_Structure_R":[1,[0,-0.16,0]],"Wing_R":[0,[0,0.05,-0.62]],"Shell_Half_L":[2,[0,0,0.3]],"Shell_Half_R":[1,[0,0,-0.3]]};
const PLAN = {};
let planSlots = 1;
function loadPlan() {
  planSlots = 1;
  for (const k in PLAN) delete PLAN[k];
  for (const [name, [slot, ...pts]] of Object.entries(EXPLODE_PLAN)) {
    PLAN[name] = { slot, route: [new THREE.Vector3(), ...pts.map((q) => new THREE.Vector3(...q))] };
    planSlots = Math.max(planSlots, slot + 1);
  }
}
const _route = new THREE.Vector3(), _offL = new THREE.Vector3(), _offR = new THREE.Vector3();
loadPlan();
function updateParts(dt, time) {
  // at an even pace, so the waves of parts each get their moment
  const pace = dt / Math.max(1.6, 0.4 * planSlots);
  S.explode += clamp(S.explodeT - S.explode, -pace, pace);
  const tl = clamp(S.explode, 0, 1) * planSlots;
  const wave = (pl) => easeIO(clamp(tl - pl.slot, 0, 1));
  for (const [side, off] of [[1, _offL], [-1, _offR]]) {
    const pl = PLAN[SHELL_HALF[side]];
    if (pl) along(pl.route, wave(pl), off); else off.set(0, 0, side * SPLIT_OPEN * clamp(tl, 0, 1));
  }
  S.ctrl = approach(S.ctrl, S.ctrlT, 2.5, dt);
  S.skinOp = approach(S.skinOp, skinTarget(), 5, dt);
  S.cut = approach(S.cut, S.shell === 'solid' ? 0 : 1, 3.5, dt);
  const xe = S.explode;
  for (const p of parts) {
    const pl = PLAN[p.name];
    if (pl) p.node.position.copy(p.base).add(along(pl.route, wave(pl), _route));
    else p.node.position.copy(p.base).addScaledVector(p.explode, easeIO(clamp((xe * 1.45 - p.delay) / 1.0, 0, 1)));
    let op = 1;
    if (p.skin) op *= S.skinOp;
    if (isPanel(p)) {
      const c = easeIO(S.cut);
      p.node.position.addScaledVector(p.explode, c * 0.9);
      op *= 1 - smooth(0.15, 0.9, c);
    }
    if (p.hinge) {
      // rotate about the hinge line (pivot/axis in the node's parent-aligned frame)
      const ang = S.ctrl * deflection(p, time);
      p.node.quaternion.setFromAxisAngle(p.hinge.axis, ang);
      const piv = _pv.copy(p.node.position).add(p.hinge.pivot);
      p.node.position.copy(piv).sub(_pv2.copy(p.hinge.pivot).applyQuaternion(p.node.quaternion));
    }
    if (p.name === 'Wiring_Harness') op *= 1 - smooth(0.04, 0.3, xe);
    if (S.isolate && S.isolate !== p) op *= 0.07;
    p.opacity = op;
    const vis = partVisible(p) && op > 0.004;
    for (const m of p.meshes) m.visible = vis;
    const transparent = op < 0.995;
    const hot = p === S.selected || p === S.focus ? 0.55 + 0.25 * Math.sin(time * 4) : p === S.hovered ? 0.35 : 0;
    for (const mat of p.mats) {
      if (mat.transparent !== transparent) { mat.transparent = transparent; mat.needsUpdate = true; }
      mat.opacity = op;
      mat.depthWrite = op > 0.5;
      mat.wireframe = S.wire;
      HL.copy(ACCENT).multiplyScalar(hot * 0.1);
      mat.emissive.copy(HL);
    }
    for (const m of p.meshes) m.castShadow = op > 0.5;
  }
  updateHalves(_offL, _offR);
  const prop = byName.Propeller;
  if (prop) {
    S.spinRate = approach(S.spinRate, S.spin ? 38 : 0, 1.6, dt);
    prop.node.rotation.x += S.spinRate * dt;
  }
}

// ------------------------------------------------------------------ opening shell
// For the exploded view the fuselage shell and the wing and tail root fairings open like a clam: each mesh is drawn
// twice, clipped at the centreline, and the two halves slide apart sideways, leaving the interior free to lift out.
const SPLIT = ['Fuselage_Shell', 'Wing_Fairings', 'Tail_Fairings', 'Airframe_Structure'];
const SHELL_HALF = { 1: 'Shell_Half_L', '-1': 'Shell_Half_R' };
const SPLIT_OPEN = 0.3;
function splitShell() {
  for (const name of SPLIT) {
    const p = byName[name];
    if (!p) continue;
    for (const m of p.meshes.slice()) {
      const twin = new THREE.Mesh(m.geometry, makeMaterial(m.material.userData.src || m.material));
      twin.position.copy(m.position); twin.quaternion.copy(m.quaternion); twin.scale.copy(m.scale);
      twin.castShadow = m.castShadow; twin.receiveShadow = m.receiveShadow; twin.renderOrder = m.renderOrder;
      twin.userData.part = p;
      (m === p.node ? p.node : m.parent).add(twin);
      if (m === p.node) twin.position.set(0, 0, 0), twin.quaternion.identity(), twin.scale.set(1, 1, 1);
      for (const [mesh, side] of [[m, 1], [twin, -1]]) {
        mesh.userData.half = side;
        mesh.userData.home = mesh.position.clone();
        mesh.material.userData.halfPlane = new THREE.Plane(new THREE.Vector3(0, 0, side), 0);
        mesh.material.side = THREE.DoubleSide;           // the cut edge shows the inside of the skin
        mesh.material.clippingPlanes = [mesh.material.userData.halfPlane];
      }
      p.meshes.push(twin);
      p.mats.push(twin.material);
    }
  }
}
// slide the halves apart and keep each half's clipping plane on its own cut (the centreline, z = 0, moved with it).
// A mesh that is the part node itself moves through the node; its twin, a child of the node, is held back.
function updateHalves(offL, offR) {
  for (const name of SPLIT) {
    const p = byName[name];
    if (!p) continue;
    const nodeHalf = p.meshes.includes(p.node) ? p.node.userData.half : 0;
    const shift = nodeHalf > 0 ? offL : nodeHalf < 0 ? offR : null;
    if (shift) p.node.position.add(shift);
    for (const m of p.meshes) {
      const side = m.userData.half;
      if (!side) continue;
      const off = side > 0 ? offL : offR;
      if (m !== p.node) { m.position.copy(m.userData.home).add(off); if (shift && m.parent === p.node) m.position.sub(shift); }
      m.material.userData.halfPlane.constant = -side * off.z;
    }
  }
}

// ------------------------------------------------------------------ labels
const LABELS = [
  ['LiDAR_Sensor'], ['Mapping_Camera'], ['Flight_Controller'], ['Data_Processing_Unit', 'Data Processor'], ['Battery_Pack'],
  ['IMU', 'Avionics Bay'], ['GNSS_Antenna'], ['Comm_Antenna', 'Comms Antenna'], ['Electric_Motor'],
  ['Wing_L', 'Left Wing'], ['Wing_R', 'Right Wing'], ['Vertical_Fin', 'Tail Assembly'], ['Propeller'],
  ['Payload_Computer'], ['Satcom_Modem', 'Satcom / LTE'], ['Parachute_System', 'Parachute'],
  ['Belly_Battery', 'Belly Batteries'],
];
const labelEls = [];
function buildLabels() {
  const host = $('#labels');
  for (const [name, text] of LABELS) {
    const p = byName[name];
    if (!p) continue;
    const el = document.createElement('div');
    el.className = 'lbl';
    el.textContent = text || p.label;
    el.addEventListener('click', (ev) => { ev.stopPropagation(); select(p, true); });
    host.appendChild(el);
    const line = document.createElementNS('http://www.w3.org/2000/svg', 'line');
    line.setAttribute('stroke-width', '1.3');
    const dot = document.createElementNS('http://www.w3.org/2000/svg', 'circle');
    dot.setAttribute('r', '3');
    $('#leaders').append(line, dot);
    labelEls.push({ p, el, line, dot, w: 0, h: 0 });
  }
}

const _v = new THREE.Vector3();
let areaCache = null;
function freeArea() {
  // screen rectangle labels and the description card may use: below the title, above the dock. Room for the tour
  // caption (above the dock on small screens) is always set aside, so labels don't shift when the tour starts or stops.
  if (areaCache) return areaCache;
  const W = innerWidth, H = innerHeight;
  const dock = $('#dock').getBoundingClientRect();
  areaCache = { l: 12, r: W - 12, t: $('header.title').getBoundingClientRect().bottom + 6, dock: dock.top - 10, b: dock.top - (W >= 700 ? 10 : 92) };
  areaCache.cy = H < 560 ? H / 2 : (areaCache.t + areaCache.b) / 2;      // the orbit point is drawn in the middle of it
  return areaCache;
}
const dockSize = () => { document.documentElement.style.setProperty('--dock-h', $('#dock').offsetHeight + 'px'); areaCache = null; };
addEventListener('resize', dockSize);
dockSize();

// ------------------------------------------------------------------ dock menus
// One dock for every screen size. Its tabs open one sheet at a time, right above the dock: a tap (or click) opens
// and closes it and a tap elsewhere puts it away; with a mouse, resting on a tab previews its sheet.
const TABS = [...document.querySelectorAll('#dock [data-sheet]')];
let openTab = null, pinnedTab = false, hideTimer = 0;
function openSheet(tab, pin = false) {
  clearTimeout(hideTimer);
  openTab = tab;
  pinnedTab = !!tab && pin;
  for (const t of TABS) {
    t.classList.toggle('open', t === tab);
    t.setAttribute('aria-expanded', t === tab);
    $('#' + t.dataset.sheet).classList.toggle('open', t === tab);
  }
  document.body.classList.toggle('sheetOpen', !!tab);
  card.settle = true;                             // the description card makes room for the sheet, or takes it back
}
const leaveSoon = () => { clearTimeout(hideTimer); hideTimer = setTimeout(() => { if (!pinnedTab) openSheet(null); }, 500); };
for (const t of TABS) {
  const sheet = $('#' + t.dataset.sheet);
  t.addEventListener('click', () => (openTab === t && pinnedTab ? openSheet(null) : openSheet(t, true)));
  t.addEventListener('pointerenter', (e) => { if (e.pointerType === 'mouse' && !pinnedTab) openSheet(t); });
  t.addEventListener('pointerleave', (e) => { if (e.pointerType === 'mouse') leaveSoon(); });
  sheet.addEventListener('pointerenter', () => clearTimeout(hideTimer));
  sheet.addEventListener('pointerleave', (e) => { if (e.pointerType === 'mouse' && !e.buttons) leaveSoon(); });
  sheet.addEventListener('pointerdown', () => (pinnedTab = true));
}
$('#stage').addEventListener('pointerdown', () => openSheet(null));

// ------------------------------------------------------------------ label placement
// Labels sit on a fixed ring around the drone. Every label owns a slot, in the order its part lies around the
// airframe in the opening 3/4 view. The ring is centred on the orbit point and sized from the drone's span, so
// orbiting leaves the text exactly where it is: only the leader lines move.
const RING_GAP = 14, RING_STAGGER = 26;   // alternate slots step out near the top and bottom, where text runs along the circle
const RING_VIEW = Math.atan2(-5.2, 5.6);  // azimuth of the opening view

function layoutRing() {
  const c = bounds.getCenter(new THREE.Vector3());
  const list = labelEls.map((L) => { const q = partCenter(L.p); return { L, az: Math.atan2(q.z - c.z, q.x - c.x) }; }).sort((a, b) => a.az - b.az);
  const step = 2 * Math.PI / (list.length + list.length % 2);   // even slot count, so the stagger alternates all the way round
  let sx = 0, sy = 0;
  list.forEach(({ az }, k) => { sx += Math.cos(az - k * step); sy += Math.sin(az - k * step); });
  const a0 = Math.atan2(sy, sx);    // best fit of the even slots onto the parts' real directions
  list.forEach(({ L }, k) => { L.slot = a0 + k * step + RING_VIEW; L.level = k % 2; });
}
function labelRing(W, H, box) {
  const size = bounds.getSize(_v);
  const half = Math.max(size.x, size.y, size.z) / 2 * (1 + 0.4 * S.explode);
  const dist = camera.position.distanceTo(controls.target);
  const cx = W / 2, cy = box.cy;
  const fit = dist > half * 1.02 ? (H / 2) * half / (Math.sqrt(dist * dist - half * half) * Math.tan(camera.fov * Math.PI / 360)) : Infinity;
  // zoomed in, the drone outgrows the window: the ring stops at the largest one the window holds
  const rMax = Math.max(60, Math.min(Math.min(cy - box.t, box.b - cy) - 30 - RING_STAGGER, W / 2 - 90));
  return { cx, cy, R: Math.min(fit + RING_GAP, rMax) };
}

// text colour: each label and the title sample the rendered frame behind them and take bright or dark ink. The two
// thresholds keep text on a mid-tone from flickering. Must run right after render, while the drawing buffer is valid.
const INK_DARK_ABOVE = 0.54, INK_BRIGHT_BELOW = 0.46, INK_EVERY = 0.2;
const titleText = [$('header.title h1'), $('header.title p')];
let inkPixels = new Uint8Array(0), inkClock = INK_EVERY;
function backdropLuma(el) {
  const gl = renderer.getContext(), pr = renderer.getPixelRatio(), r = el.getBoundingClientRect();
  const bw = gl.drawingBufferWidth, bh = gl.drawingBufferHeight;
  const x = Math.max(0, Math.floor(r.left * pr)), y = Math.max(0, Math.floor(bh - r.bottom * pr));
  const w = Math.min(bw - x, Math.ceil(r.width * pr)), h = Math.min(bh - y, Math.ceil(r.height * pr));
  if (w <= 0 || h <= 0) return null;
  if (inkPixels.length < w * h * 4) inkPixels = new Uint8Array(w * h * 4);
  gl.readPixels(x, y, w, h, gl.RGBA, gl.UNSIGNED_BYTE, inkPixels);
  const page = isDark() ? 0.06 : 0.92;      // the canvas is transparent where nothing is drawn, showing the page
  let sum = 0;
  for (let i = 0; i < w * h * 4; i += 4) {
    sum += (0.2126 * inkPixels[i] + 0.7152 * inkPixels[i + 1] + 0.0722 * inkPixels[i + 2]) / 255 + (1 - inkPixels[i + 3] / 255) * page;
  }
  return sum / (w * h);
}
function setInk(el) {
  const luma = backdropLuma(el);
  if (luma === null) return;
  const dark = luma > INK_DARK_ABOVE || (luma >= INK_BRIGHT_BELOW && el.classList.contains('ink-dark'));
  el.classList.toggle('ink-dark', dark);
  el.classList.toggle('ink-bright', !dark);
}
function updateInk() {
  for (const el of titleText) setInk(el);
  for (const L of labelEls) {
    if (L.el.style.opacity !== '1') continue;
    setInk(L.el);
    const dark = L.el.classList.contains('ink-dark');     // the arrow changes together with its label
    for (const el of [L.line, L.dot]) {
      el.classList.toggle('ink-dark', dark);
      el.classList.toggle('ink-bright', !dark);
    }
  }
}

function updateLabels() {
  const W = innerWidth, H = innerHeight;
  const cs = getComputedStyle(document.documentElement);
  const lead = cs.getPropertyValue('--leader');
  const box = freeArea();
  const fc = S.focus ? partCenter(S.focus) : null;
  const ring = labelRing(W, H, box);
  for (const L of labelEls) {
    const p = L.p;
    partCenter(p, _v);
    let show = ((S.labels && H >= 450) || p === S.focus || p === S.selected) && partVisible(p) && (p.opacity > 0.08 || (p.skin && S.shell !== 'hidden'));
    if (fc && _v.distanceTo(fc) > 0.42 && p !== S.focus) show = false;
    if (S.section !== 'off' && clipPlane.distanceToPoint(_v) < -0.02) show = false;
    if (p === S.selected) show = false;              // the card names it
    _v.project(camera);
    if (!show || _v.z > 1) { L.el.style.opacity = 0; L.el.style.pointerEvents = 'none'; L.line.style.opacity = 0; L.dot.style.opacity = 0; continue; }
    const ax = (_v.x * 0.5 + 0.5) * W, ay = (-_v.y * 0.5 + 0.5) * H;
    if (!L.w) { L.w = L.el.offsetWidth; L.h = L.el.offsetHeight; }
    // the circle touches the text's inner edge: text grows outward at every angle, with no left / right switch
    const c = Math.cos(L.slot), s = Math.sin(L.slot);
    const tall = H > W * 1.3 ? 1.4 : 1;   // portrait: spread the ring into the free height so labels don't collide
    const r = ring.R + L.level * RING_STAGGER * (tall > 1 ? 1.8 : 1) * Math.abs(s);
    const x = clamp(ring.cx + c * r + (c - 1) * L.w / 2, box.l, box.r - L.w);
    const y = clamp(ring.cy + s * r * tall + (s - 1) * L.h / 2, box.t, box.b - L.h);
    if (S.selected && x < card.x + card.w + 4 && x + L.w > card.x - 4 && y < card.y + card.h + 4 && y + L.h > card.y - 4) {
      L.el.style.opacity = L.line.style.opacity = L.dot.style.opacity = 0; L.el.style.pointerEvents = 'none';
      continue;                                     // under the description card
    }
    L.el.style.transform = `translate(${x.toFixed(1)}px, ${y.toFixed(1)}px)`;
    L.el.style.opacity = 1;
    L.el.style.pointerEvents = 'auto';
    L.el.classList.toggle('sel', L.p === S.selected || L.p === S.focus);
    const ex = clamp(ax, x - 3, x + L.w + 3), ey = clamp(ay, y + 3, y + L.h - 3);
    L.line.setAttribute('x1', ax); L.line.setAttribute('y1', ay);
    L.line.setAttribute('x2', ex); L.line.setAttribute('y2', ey);
    L.line.setAttribute('stroke', lead);
    L.line.style.opacity = 1;
    L.dot.setAttribute('cx', ax); L.dot.setAttribute('cy', ay);
    L.dot.setAttribute('fill', lead);
    L.dot.style.opacity = 1;
  }
}

// ------------------------------------------------------------------ parts list / info
function hex(c) { return '#' + c.clone().convertLinearToSRGB().getHexString(); }
function buildPartList() {
  const list = $('#partList');
  const groups = {};
  for (const p of parts) (groups[p.group] = groups[p.group] || []).push(p);
  const order = ['Airframe', 'Wings', 'Tail Assembly', 'Payload', 'Avionics', 'Power', 'Propulsion'];
  for (const g of [...order, ...Object.keys(groups).filter((g) => !order.includes(g))]) {
    if (!groups[g]) continue;
    const h = document.createElement('div');
    h.className = 'grp';
    h.textContent = g;
    list.appendChild(h);
    for (const p of groups[g]) {
      const row = document.createElement('div');
      row.className = 'part';
      row.innerHTML = `<span class="sw" style="background:${hex(p.color)}"></span><span class="nm"></span><button class="eye" title="Show / hide">👁</button>`;
      row.querySelector('.nm').textContent = p.label;
      row.addEventListener('click', () => { select(p, true); if (innerWidth < 700) openSheet(null); });
      row.querySelector('.eye').addEventListener('click', (e) => { e.stopPropagation(); toggleHidden(p); });
      p.row = row;
      list.appendChild(row);
    }
  }
  $('#partCount').textContent = `${parts.length} · ${(totalTris / 1000).toFixed(1)}k tris`;
}

function toggleHidden(p) {
  if (S.hidden.has(p.name)) S.hidden.delete(p.name); else S.hidden.add(p.name);
  p.row.classList.toggle('hidden', S.hidden.has(p.name));
  $('#infoHide').textContent = S.hidden.has(p.name) ? 'Show' : 'Hide';
}

function select(p, focus) {
  stopTour();
  S.selected = p;
  parts.forEach((q) => q.row && q.row.classList.toggle('sel', q === p));
  $('#info').classList.toggle('show', !!p);
  document.body.classList.toggle('cardOpen', !!p);
  if (!p) { S.isolate = null; return; }
  $('#infoTitle').textContent = p.label;
  $('#infoMeta').textContent = p.group;
  $('#infoDesc').textContent = p.desc;
  $('#infoHide').textContent = S.hidden.has(p.name) ? 'Show' : 'Hide';
  $('#infoIso').classList.toggle('on', S.isolate === p);
  if (p.row) p.row.scrollIntoView({ block: 'nearest' });
  if (focus) focusPart(p);
  card.fresh = true;
}

// ------------------------------------------------------------------ description card
// The card sits as close to the selected part as it can without covering it, and off the rest of the airframe where
// there is room. The test uses points on the part's real surface, not its box. Once placed it stays still, and moves
// only when the view has turned so far that it would cover the part or has drifted away from it.
const CARD_GAP = 22;
const card = { x: 0, y: 0, w: 0, h: 0, fresh: false, clock: 0, lift: null, near: 0 };
function surfacePoints(p, n) {
  if (!p.samples) {
    p.samples = [];
    const total = p.meshes.reduce((a, m) => a + m.geometry.attributes.position.count, 0);
    for (const m of p.meshes) {
      const pos = m.geometry.attributes.position, step = Math.max(1, Math.floor(total / 240));
      for (let i = 0; i < pos.count; i += step) p.samples.push([m, new THREE.Vector3().fromBufferAttribute(pos, i)]);
    }
  }
  const out = [], step = Math.max(1, Math.floor(p.samples.length / n));
  for (let i = 0; i < p.samples.length; i += step) {
    const [m, v] = p.samples[i];
    _v.copy(v).applyMatrix4(m.matrixWorld).project(camera);
    if (_v.z < 1) out.push((_v.x * 0.5 + 0.5) * innerWidth, (-_v.y * 0.5 + 0.5) * innerHeight);
  }
  return out;
}
// [share of the points inside the rectangle, distance from it to the nearest point]
function coverage(pts, x, y, w, h) {
  let inside = 0, near = 1e9;
  for (let i = 0; i < pts.length; i += 2) {
    const dx = Math.max(x - pts[i], 0, pts[i] - x - w), dy = Math.max(y - pts[i + 1], 0, pts[i + 1] - y - h);
    const d = Math.hypot(dx, dy);
    if (d < 1) inside++;
    if (d < near) near = d;
  }
  return [pts.length ? inside / (pts.length / 2) : 0, near];
}
function placeCard(p) {
  const el = $('#info'), box = freeArea();
  card.w = el.offsetWidth; card.h = el.offsetHeight;
  const own = surfacePoints(p, 240), rest = [];
  for (const q of parts) if (q !== p && partVisible(q) && q.opacity > 0.3) rest.push(...surfacePoints(q, 24));
  const x1 = Math.max(box.l, box.r - card.w), y1 = Math.max(box.t, box.dock - card.h);
  const sheet = openTab && innerWidth >= 700 ? $('#' + openTab.dataset.sheet).getBoundingClientRect() : null;
  let best = Infinity;
  for (let i = 0; i <= 24; i++) for (let j = 0; j <= 18; j++) {
    const x = box.l + (x1 - box.l) * i / 24, y = box.t + (y1 - box.t) * j / 18;
    if (sheet && x < sheet.right + 8 && x + card.w > sheet.left - 8 && y + card.h > sheet.top - 8) continue;
    const [cov, near] = coverage(own, x, y, card.w, card.h);
    const score = cov * 6000 + (cov > 0 ? 1500 : 0) + Math.abs(near - CARD_GAP) * (near < CARD_GAP ? 6 : 1) + coverage(rest, x, y, card.w, card.h)[0] * 450;
    if (score < best) { best = score; card.x = x; card.y = y; card.near = near; }
  }
  el.style.transform = `translate(${card.x.toFixed(0)}px, ${card.y.toFixed(0)}px)`;
}
function updateCard(dt) {
  const p = S.selected, line = $('#cardLine'), dot = $('#cardDot');
  // the picture is shifted so the drone sits mid-way between title and dock; on phones a little higher still while
  // a part is selected, so the part and the card both fit
  const narrow = innerWidth < 700 && innerHeight > innerWidth;
  const centre = innerHeight / 2 - freeArea().cy;
  const lift = centre + (p && narrow ? Math.min($('#info').offsetHeight * 0.25, innerHeight * 0.08) : 0);
  card.lift = card.lift === null ? lift : approach(card.lift, lift, 5, dt);
  if (Math.abs(card.lift) > 0.5) camera.setViewOffset(innerWidth, innerHeight, 0, card.lift, innerWidth, innerHeight);
  else if (camera.view && camera.view.enabled) camera.clearViewOffset();
  line.style.opacity = dot.style.opacity = p && partVisible(p) && !(openTab && innerWidth < 700) ? 1 : 0;
  if (!p) return;
  card.clock += dt;
  const moving = !!flight || Math.abs(card.lift - lift) > 2 || Math.abs(S.explode - S.explodeT) > 0.01;
  if (card.fresh) {                              // straight to its place, without sliding in from the last one
    $('#info').style.transition = 'none';
    placeCard(p);
    $('#info').offsetWidth;
    $('#info').style.transition = '';
    card.fresh = false; card.settle = true;
  } else if (card.settle && !moving) { placeCard(p); card.settle = false; } else if (card.clock > 0.25) {
    card.clock = 0;
    if (moving) card.settle = true;
    const [cov, near] = coverage(surfacePoints(p, 120), card.x, card.y, card.w, card.h);
    if (cov > 0.005 || near < 6 || near > card.near + 90 || card.h !== $('#info').offsetHeight) placeCard(p);
  }
  partCenter(p, _v).project(camera);
  const ax = (_v.x * 0.5 + 0.5) * innerWidth, ay = (-_v.y * 0.5 + 0.5) * innerHeight;
  const b = $('#info').getBoundingClientRect();
  line.setAttribute('x1', ax); line.setAttribute('y1', ay);
  line.setAttribute('x2', clamp(ax, b.left + 14, b.right - 14)); line.setAttribute('y2', clamp(ay, b.top + 14, b.bottom - 14));
  dot.setAttribute('cx', ax); dot.setAttribute('cy', ay);
}

function focusPart(p, dur = 1.1) {
  const c = partCenter(p);
  const dir = camera.position.clone().sub(controls.target).normalize();
  const dist = clamp(p.size * 2.6, 0.45, 4);
  flyTo(c.clone().addScaledVector(dir, dist), c, dur);
}

// ------------------------------------------------------------------ camera flights
let flight = null;
// preset camera offsets were framed for a ~16:10 window: pull back on narrow / portrait screens
const fitScale = () => Math.max(1, Math.pow(1.6 / camera.aspect, 0.62));
function flyTo(pos, tgt, dur = 1.4) {
  const p1 = tgt.clone().add(pos.clone().sub(tgt).multiplyScalar(fitScale()));
  flight = { p0: camera.position.clone(), t0: controls.target.clone(), p1, t1: tgt.clone(), t: 0, dur };
}
function updateFlight(dt) {
  if (!flight) return;
  flight.t += dt / flight.dur;
  const k = easeIO(clamp(flight.t, 0, 1));
  // fly along an arc around the target to avoid passing through the model
  const a = flight.p0.clone().sub(flight.t0), b = flight.p1.clone().sub(flight.t1);
  const la = a.length(), lb = b.length();
  const dirv = a.normalize().lerp(b.normalize(), k).normalize();
  const tg = flight.t0.clone().lerp(flight.t1, k);
  controls.target.copy(tg);
  camera.position.copy(tg).addScaledVector(dirv, la + (lb - la) * k);
  if (flight.t >= 1) flight = null;
}
const VIEWS = {
  iso: [[-3.8, 0.85, 4.0], [0, 0, 0]], side: [[0.05, 0.12, 4.4], [0.05, 0.02, 0]], top: [[0.0, 5.2, 0.01], [0.05, 0, 0]],
  front: [[-4.6, 0.5, 0.0], [0, 0.05, 0]], under: [[-1.4, -3.4, 1.8], [0, 0, 0]],
};

// ------------------------------------------------------------------ guided tour
const TOUR = [
  { t: 'Aerial mapping & survey drone', x: 'Fixed-wing LiDAR and photogrammetry UAV, 3.1 m span, electric pusher. Drag anywhere to take control.',
    cam: [-3.8, 0.85, 4.0], tgt: [0, 0, 0], shell: 'solid', ex: 0, orbit: 0.8, d: 7 },
  { t: 'Cutaway', x: 'The side access panels come off to expose the avionics bay running from the nose to the wing.',
    cam: [-0.9, 0.55, 2.3], tgt: [-0.2, -0.04, 0], shell: 'cutaway', ex: 0, orbit: 0.3, d: 6 },
  { t: 'LiDAR sensor', x: 'Chin-mounted 360° multi-beam laser scanner. Its cooling rings sit inside the nose bay.',
    cam: [-1.45, -0.18, 0.95], tgt: [-0.72, -0.14, 0], shell: 'cutaway', ex: 0, focus: 'LiDAR_Sensor', orbit: 0.5, d: 6 },
  { t: 'Mapping camera', x: 'Full-frame camera on a 2-axis gimbal, hung from rubber dampers through a belly cut-out.',
    cam: [-1.05, -0.38, 0.85], tgt: [-0.52, -0.2, 0], shell: 'cutaway', ex: 0, focus: 'Mapping_Camera', orbit: 0.5, d: 6 },
  { t: 'Flight controller & IMU', x: 'Autopilot stack on vibration grommets, next to the gold tactical-grade INS that georeferences every laser return.',
    cam: [-0.62, 0.22, 0.72], tgt: [-0.44, -0.05, 0], shell: 'cutaway', ex: 0, focus: 'Flight_Controller', orbit: 0.4, d: 6 },
  { t: 'Data processing unit', x: 'Finned aluminium computer that time-syncs LiDAR, camera and INS data and logs it to SSD.',
    cam: [-0.3, 0.24, 0.68], tgt: [-0.17, -0.04, 0], shell: 'cutaway', ex: 0, focus: 'Data_Processing_Unit', orbit: 0.4, d: 6 },
  { t: 'Battery pack', x: 'Two hull-conforming 6S Li-ion packs fill the centre bay on the centre of gravity, under the wing carry-through.',
    cam: [0.02, 0.28, 0.72], tgt: [0.09, -0.04, 0], shell: 'cutaway', ex: 0, focus: 'Battery_Pack', orbit: 0.4, d: 6 },
  { t: 'Mission systems', x: 'Stacked above the avionics deck: edge-AI payload computer, mirrored SSD storage and a satcom / LTE modem for beyond-line-of-sight links.',
    cam: [-1.0, 0.48, 0.98], tgt: [-0.40, 0.02, 0], shell: 'ghost', ex: 0, focus: 'Payload_Computer', orbit: 0.4, d: 6 },
  { t: 'Range & recovery', x: 'Belly battery modules under the floor extend endurance; a ballistic parachute sits on the centre of gravity, between the wing roots.',
    cam: [0.38, 0.6, 1.02], tgt: [0.06, -0.01, 0], shell: 'ghost', ex: 0, focus: 'Parachute_System', orbit: 0.4, d: 6 },
  { t: 'GNSS & datalink', x: 'Survey-grade GNSS antenna and the datalink whip ride on the quick-release top hatch.',
    cam: [-0.95, 0.6, 0.95], tgt: [-0.3, 0.12, 0], shell: 'solid', ex: 0, focus: 'GNSS_Antenna', orbit: 0.5, d: 6 },
  { t: 'Electric pusher', x: 'Brushless outrunner and 2-blade propeller behind the cruciform tail; the ESC sits on the aft tray.',
    cam: [1.75, 0.4, 0.95], tgt: [0.9, 0.04, 0], shell: 'solid', ex: 0, focus: 'Electric_Motor', spin: true, orbit: 0.6, d: 7 },
  { t: 'Flight controls', x: 'Ailerons, flaps, elevators and rudder swing on their hinge lines, each driven by its own servo and pushrod.',
    cam: [-1.9, 1.25, 2.6], tgt: [0.15, 0.0, 0.2], shell: 'solid', ex: 0, ctrl: true, spin: true, orbit: 0.9, d: 8 },
  { t: 'Longitudinal section', x: 'A capped cut along the centreline: about 60 % of the fuselage volume is taken up by equipment, batteries and wiring.',
    cam: [0.05, 0.15, 3.3], tgt: [0.05, 0, 0], shell: 'solid', ex: 0, sec: { a: 'z', from: 0.16, to: 0.0 }, orbit: 0, d: 8 },
  { t: 'Station cuts', x: 'Sweeping a transverse plane from nose to tail through skins, bulkheads and payload.',
    cam: [-2.1, 0.75, 1.5], tgt: [0, 0, 0], shell: 'solid', ex: 0, sec: { a: 'x', from: -0.8, to: 0.6 }, orbit: 0.2, d: 9 },
  { t: 'Exploded view', x: 'Every sub-assembly pulled apart along its service direction.',
    cam: [-3.9, 2.6, 4.1], tgt: [0, 0.1, 0], shell: 'solid', ex: 1, orbit: 1.0, d: 9 },
  { t: 'Wing structure', x: 'Ribs, carbon spars, servos and pushrods drop out from under the wing skin.',
    cam: [-0.6, 0.35, 2.5], tgt: [0.05, -0.05, 1.1], shell: 'solid', ex: 1, focus: 'Wing_Structure_L', orbit: 0.3, d: 7 },
  { t: 'Re-assembled', x: 'Tap any part to read about it, or open Inside to cut through the airframe.',
    cam: [-3.2, 1.5, 3.4], tgt: [0, 0, 0], shell: 'cutaway', ex: 0, orbit: 0.8, d: 7 },
];
const tour = { on: false, i: 0, t: 0 };

function buildSteps() {
  const host = $('#tourSteps');
  host.innerHTML = '';
  TOUR.forEach((s, i) => {
    const el = document.createElement('i');
    el.title = s.t;
    el.innerHTML = '<b></b>';
    el.addEventListener('click', () => startTour(i));
    host.appendChild(el);
  });
}
buildSteps();

function applyStep(i) {
  const s = TOUR[i];
  tour.i = i;
  tour.t = 0;
  $('#tourTitle').textContent = s.t;
  $('#tourText').textContent = s.x;
  setShell(s.shell);
  S.explodeT = s.ex;
  $('#explode').value = s.ex;
  S.focus = s.focus ? byName[s.focus] : null;
  S.spin = !!s.spin;
  $('#tSpin').classList.toggle('on', S.spin);
  S.ctrlT = s.ctrl ? 1 : 0;
  $('#tCtrl').classList.toggle('on', !!s.ctrl);
  S.isolate = null;
  if (s.sec) {
    S.sweep = s.sec;
    setSection(s.sec.a);
    S.secPos = S.secPosT = sectionNorm(s.sec.a, s.sec.from);
  } else if (S.section !== 'off') { S.sweep = null; setSection('off'); }
  flyTo(new THREE.Vector3(...s.cam), new THREE.Vector3(...s.tgt), 1.8);
  controls.autoRotate = false;
}

// the tour always plays with labels on; stopping it puts back the viewer's own setting
function setLabels(on) { S.labels = on; $('#tLabels').classList.toggle('on', on); }
function startTour(i = 0) {
  if (!tour.on) { tour.labels = S.labels; setLabels(true); }
  tour.on = true;
  $('#tourPlay').textContent = '❚❚';
  document.body.classList.add('touring');
  S.selected = null;
  $('#info').classList.remove('show');
  document.body.classList.remove('cardOpen');
  applyStep(i);
}
function stopTour() {
  if (!tour.on) return;
  tour.on = false;
  setLabels(tour.labels);
  S.sweep = null;
  S.focus = null;
  flight = null;
  $('#tourPlay').textContent = '▶';
  document.body.classList.remove('touring');
  controls.autoRotate = S.rotate;
}
function updateTour(dt) {
  const bars = $('#tourSteps').children;
  for (let k = 0; k < bars.length; k++) bars[k].firstChild.style.width = (k < tour.i ? 100 : k > tour.i ? 0 : clamp(tour.t / TOUR[tour.i].d, 0, 1) * 100) + '%';
  if (!tour.on) return;
  const s = TOUR[tour.i];
  tour.t += dt;
  if (!flight && s.orbit) {
    const off = camera.position.clone().sub(controls.target);
    off.applyAxisAngle(new THREE.Vector3(0, 1, 0), THREE.MathUtils.degToRad(s.orbit) * dt);
    camera.position.copy(controls.target).add(off);
  }
  if (s.sec) {
    const k = smooth(0.15, 0.95, tour.t / s.d);
    S.secPosT = sectionNorm(s.sec.a, s.sec.from + (s.sec.to - s.sec.from) * k);
  }
  if (tour.t >= s.d) applyStep((tour.i + 1) % TOUR.length);
}

// ------------------------------------------------------------------ picking
const ray = new THREE.Raycaster();
const ptr = new THREE.Vector2();
let ptrDirty = false, downAt = null;
const tip = $('#tip');
function pickables() {
  const out = [];
  for (const p of parts) if (partVisible(p) && p.opacity > 0.3) out.push(...p.meshes);
  return out;
}
function pick(clientX, clientY) {
  ptr.set((clientX / innerWidth) * 2 - 1, -(clientY / innerHeight) * 2 + 1);
  ray.setFromCamera(ptr, camera);
  const hits = ray.intersectObjects(pickables(), false);
  for (const h of hits) {
    if (S.section !== 'off' && clipPlane.distanceToPoint(h.point) < 0) continue;
    return h.object.userData.part;
  }
  return null;
}
renderer.domElement.addEventListener('pointermove', (e) => {
  ptr.cx = e.clientX; ptr.cy = e.clientY; ptrDirty = true;
});
renderer.domElement.addEventListener('pointerleave', () => { S.hovered = null; tip.style.opacity = 0; });
renderer.domElement.addEventListener('pointerdown', (e) => { downAt = [e.clientX, e.clientY]; stopTour(); });
renderer.domElement.addEventListener('wheel', () => stopTour(), { passive: true });
renderer.domElement.addEventListener('pointerup', (e) => {
  if (!downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 5) return;
  const p = pick(e.clientX, e.clientY);
  select(p, false);
});
renderer.domElement.addEventListener('dblclick', (e) => { const p = pick(e.clientX, e.clientY); if (p) select(p, true); });
function updateHover() {
  if (!ptrDirty || matchMedia('(hover: none)').matches) return;
  ptrDirty = false;
  const p = pick(ptr.cx, ptr.cy);
  S.hovered = p;
  renderer.domElement.style.cursor = p ? 'pointer' : 'grab';
  if (p) {
    tip.textContent = p.label;
    tip.style.left = ptr.cx + 14 + 'px';
    tip.style.top = ptr.cy + 12 + 'px';
    tip.style.opacity = 1;
  } else tip.style.opacity = 0;
}

// ------------------------------------------------------------------ UI wiring
function segHandler(sel, fn) {
  document.querySelectorAll(sel + ' button').forEach((b) => b.addEventListener('click', () => { stopTour(); fn(b.dataset.v); }));
}
segHandler('#shellSeg', (v) => setShell(v));
segHandler('#secSeg', (v) => { S.sweep = null; setSection(v); });
segHandler('.viewSeg', (v) => { const [p, t] = VIEWS[v]; flyTo(new THREE.Vector3(...p), new THREE.Vector3(...t), 1.2); });
$('#explode').addEventListener('input', (e) => { stopTour(); S.explodeT = +e.target.value; });
$('#secPos').addEventListener('input', (e) => {
  stopTour();
  if (S.section === 'off') setSection('z');
  S.sweep = null;
  S.secPosT = +e.target.value;
});
$('#secFlip').addEventListener('click', () => { S.flip = !S.flip; $('#secFlip').classList.toggle('on', S.flip); });
$('#secCaps').addEventListener('click', () => { S.caps = !S.caps; $('#secCaps').classList.toggle('on', S.caps); });
let manualSweep = null;
$('#secSweep').addEventListener('click', () => {
  stopTour();
  if (S.section === 'off') setSection('x');
  manualSweep = { t: 0 };
});
function toggle(id, key, after) {
  $(id).addEventListener('click', () => { S[key] = !S[key]; $(id).classList.toggle('on', S[key]); after && after(); });
}
toggle('#tRotate', 'rotate', () => { stopTour(); controls.autoRotate = S.rotate; });
toggle('#tLabels', 'labels', () => { tour.labels = S.labels; });
$('#tLabels').classList.toggle('on', S.labels);
toggle('#tSpin', 'spin');
$('#tCtrl').addEventListener('click', () => { S.ctrlT = S.ctrlT ? 0 : 1; $('#tCtrl').classList.toggle('on', !!S.ctrlT); });
toggle('#tWire', 'wire');
toggle('#tGround', 'ground', () => { ground.visible = S.ground; });
$('#tTheme').addEventListener('click', () => {
  const dark = !isDark();
  document.documentElement.dataset.theme = dark ? 'dark' : 'light';
  applyTheme();
});
function isDark() {
  const t = document.documentElement.dataset.theme;
  return t ? t === 'dark' : matchMedia('(prefers-color-scheme: dark)').matches;
}
function applyTheme() {
  const dark = isDark();
  $('#tTheme').classList.toggle('on', dark);
  const gu = ground.material.uniforms;
  gu.uColor.value.set(dark ? 0x313949 : 0xa7a8a9);              // moonlit in the dark theme
  gu.uHaze.value.set(dark ? 0x121824 : 0x9fa9b6);
  renderer.toneMappingExposure = dark ? 0.6 : 0.95;             // less light on the airframe at night
  sky.visible = dark;         // no stars or aurora in a daylight sky
  secFrame.material.color.set(dark ? 0xff5a4e : 0xe0362b);
}
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', applyTheme);
applyTheme();
$('#tourPlay').addEventListener('click', () => (tour.on ? stopTour() : startTour((tour.i + 1) % TOUR.length)));
$('#tourNext').addEventListener('click', () => startTour((tour.i + 1) % TOUR.length));
$('#tourPrev').addEventListener('click', () => startTour((tour.i - 1 + TOUR.length) % TOUR.length));
$('#infoClose').addEventListener('click', () => select(null));
$('#infoFocus').addEventListener('click', () => S.selected && focusPart(S.selected));
$('#infoIso').addEventListener('click', () => {
  if (!S.selected) return;
  S.isolate = S.isolate === S.selected ? null : S.selected;
  $('#infoIso').classList.toggle('on', !!S.isolate);
});
$('#infoHide').addEventListener('click', () => S.selected && toggleHidden(S.selected));
addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT') return;
  if (e.key === ' ') { e.preventDefault(); tour.on ? stopTour() : startTour(tour.i); }
  if (e.key === 'e') { stopTour(); S.explodeT = S.explodeT > 0.5 ? 0 : 1; $('#explode').value = S.explodeT; }
  if (e.key === 'Escape') { if (openTab) openSheet(null); else select(null); }
});
addEventListener('resize', () => {
  camera.aspect = viewAspect();
  camera.updateProjectionMatrix();
  renderer.setSize(innerWidth, innerHeight);
  labelEls.forEach((L) => (L.w = 0));
});

// ------------------------------------------------------------------ loop
const clock = new THREE.Clock();
let fpsAcc = 0, fpsN = 0, fps = 0, statT = 0, simTime = 0;
function frame() {
  tick(Math.min(clock.getDelta(), 0.05));
  requestAnimationFrame(frame);
}
// debug / testing hook: advance the simulation without requestAnimationFrame (hidden tabs)
window.__drone = {
  THREE, scene, envScene, camera, controls, renderer, S, tour, parts, byName, ground, blur, get flight() { return flight; },
  advance(sec, fps = 30) { for (let t = 0; t < sec; t += 1 / fps) tick(1 / fps); },
  startTour, stopTour, setSection, setShell, select,
};
function renderFrame(dt) {
  blur.amount = approach(blur.amount, smooth(0.02, 0.6, Math.max(S.explode, S.explodeT)), 3, dt);
  renderer.setRenderTarget(null);
  renderer.clear();
  if (blur.amount > 0.01) blur.render(); else renderer.render(envScene, camera);
  renderer.render(scene, camera);
}
function tick(dt) {
  simTime += dt;
  const time = simTime;
  aurora.material.uniforms.uTime.value = time;
  const ready = ground.material.uniforms.uReady.value;
  groundReady.forEach((r, i) => ready.setComponent(i, approach(ready.getComponent(i), r, 4, dt)));
  updateTour(dt);
  updateFlight(dt);
  if (manualSweep) {
    manualSweep.t += dt / 6;
    S.secPosT = 0.04 + 0.92 * smooth(0, 1, manualSweep.t);
    if (manualSweep.t >= 1) manualSweep = null;
  }
  S.secPos = approach(S.secPos, S.secPosT, 6, dt);
  $('#secPos').value = S.secPos;
  $('#secMore').hidden = S.section === 'off';
  $('#explodeOut').textContent = Math.round(S.explode * 100) + '%';
  if (!tour.on) $('#explode').value = S.explodeT;
  if (parts.length) {
    updateParts(dt, time);
    updateSection();
  }
  controls.update();
  updateHover();
  renderFrame(dt);
  if (parts.length) {
    updateCard(dt);
    updateLabels();
    inkClock += dt;
    if (inkClock >= INK_EVERY) { inkClock = 0; updateInk(); }
  }
  fpsAcc += dt; fpsN++;
  statT += dt;
  if (fpsAcc > 0.5) { fps = fpsN / fpsAcc; fpsAcc = 0; fpsN = 0; }
  if (statT > 0.5 && parts.length) {
    statT = 0;
    const i = renderer.info.render;
    $('#stats').innerHTML = `${(totalTris / 1000).toFixed(1)}k tris · ${parts.length} parts<br>${interiorFill ? `interior ${Math.round(interiorFill * 100)} % filled<br>` : ''}${i.calls} draw calls · ${fps.toFixed(0)} fps<br>${lod === "hd" ? "HD" : "Lite"} model · ${(glbBytes / 1024).toFixed(0)} KB ${window.DRONE_EMBED ? "embedded" : "Draco"}`;
  }
}
$('#tHD').addEventListener('click', () => loadModel(lod === 'hd' ? 'lite' : 'hd'));
loadModel(lod);
requestAnimationFrame(frame);
