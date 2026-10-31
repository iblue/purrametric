// The instruments of the documentation of the kernel: the 3D view, the parameter plane, the plot and the stepper of a
// walkthrough, on data the build of the documentation writes. Everything is drawn from recordings of the kernel.
"use strict";

/** What each step is, as its doc comment would say. */
const DOC = window.PM_BUNDLE.steps;

/** Roles: what a value is, how it is drawn and in which colour. */
const ROLE = {
  "surface.a": { c: "#6f8fb5", tri: 0.3 },
  "surface.b": { c: "#aab5c0", tri: 1 },
  world: { c: "#a9b4bf", tri: 1 },
  "blend-surface": { c: "#3f83e8", tri: 0.72 },
  extended: { c: "#3f83e8", tri: 0.45 },
  piece: { c: "#3f83e8", tri: 0.45 },
  leaf: { c: "#17a673" },
  split: { c: "#e08a00" },
  suspicious: { c: "#e23b4e" },
  away: { c: "#8a96a3" },
  root: { c: "#e23b4e", pt: 6 },
  start: { c: "#e08a00", pt: 12 },
  seed: { c: "#e23b4e", pt: 11 },
  skipped: { c: "#8a96a3", pt: 7 },
  rim: { c: "#e08a00", tube: 1.3 },
  tangent: { c: "#0e9f8e" },
  "guide.node": { c: "#1b5fc1", pt: 6 },
  branch: { c: "#1b5fc1", tube: 1.3 },
  result: { c: "#1b5fc1", tube: 1.5 },
  "result.point": { c: "#e23b4e", pt: 13 },
  singular: { c: "#e23b4e", pt: 13 },
  zone: { c: "#e23b4e", tube: 0.8 },
  "half-direction": { c: "#7c3aed", tube: 1 },
  "blended-edge": { c: "#e23b4e", tube: 1.4 },
  contact: { c: "#0e9f8e", tube: 1.2 },
  ball: { c: "#d97706", tube: 0.7 },
  centre: { c: "#d97706", pt: 8 },
  "centre.path": { c: "#d97706", tube: 1 },
  "centre.grown": { c: "#7c3aed", pt: 7 },
  "contact.point": { c: "#0e9f8e", pt: 9 },
  "section.support": { c: "#1b5fc1", tube: 1.1 },
  "section.offset": { c: "#7c3aed", tube: 0.7 },
  "section.candidate": { c: "#8a96a3", pt: 7 },
  shoulder: { c: "#d97706", tube: 0.8 },
  normal: { c: "#e23b4e", tube: 1 },
  crossing: { c: "#e23b4e", pt: 11 },
  "sheet.contact": { c: "#0e9f8e", tube: 1.2 },
  "sheet.cross": { c: "#7c3aed", tube: 1 },
  "sheet.on-edge": { c: "#b45309", tube: 1 },
  "sheet.extension": { c: "#b45309", tube: 1 },
  "sheet.free": { c: "#8a96a3", tube: 0.8 },
  "sheet.off": { c: "#db2777", tube: 1.1 },
  "sheet.end": { c: "#7c3aed", tube: 1 },
  corner: { c: "#e23b4e", pt: 10 },
  cut: { c: "#db2777", tube: 1.3 },
  event: { c: "#e08a00", pt: 9 },
  group: { c: "#7c3aed", pt: 11 },
  "region.kept": { c: "#17a673", tube: 1.1 },
  "region.dropped": { c: "#8a96a3", tube: 0.7 },
  strip: { c: "#e08a00", tint: 1 },
  lost: { c: "#e23b4e", tint: 1 },
  rerouted: { c: "#17a673", tint: 1 },
  "failed.edge": { c: "#e23b4e", tube: 2 },
  "failed.point": { c: "#e23b4e", pt: 15 },
  "failed.face": { c: "#e23b4e", tint: 1 },
  "uv.field": { c: "#e08a00" },
  "uv.range": { c: "#8a96a3" },
  "uv.away": { c: "#8a96a3" },
  "uv.split": { c: "#e08a00" },
  "uv.leaf": { c: "#17a673" },
  "uv.suspicious": { c: "#e23b4e" },
  "uv.rim": { c: "#17a673" },
  "uv.root": { c: "#e23b4e" },
  "uv.seed": { c: "#e23b4e" },
  "uv.branch": { c: "#1b5fc1" },
  "uv.active": { c: "#e08a00" },
  "uv.guide": { c: "#1b5fc1" },
  "plot.f": { c: "#1b5fc1" },
  "plot.excluded": { c: "#8a96a3" },
  "plot.halved": { c: "#e08a00" },
  "plot.leaf": { c: "#17a673" },
  "plot.root": { c: "#e23b4e" },
  "plot.iterate": { c: "#7c3aed" },
  "plot.run": { c: "#17a673" },
  "plot.residual": { c: "#7c3aed" },
};

/** A world is drawn as glass while one of these shows: they lie inside the body or on its faces. */
const SEE_THROUGH = new Set([
  "blend-surface",
  "extended",
  "piece",
  "ball",
  "contact",
  "contact.point",
  "centre.path",
  "section.support",
  "section.offset",
  "normal",
  "cut",
  "group",
  "event",
  "corner",
  "region.kept",
  "result",
  "branch",
  "seed",
  "root",
  "leaf",
  "split",
  "rim",
  "guide.node",
]);

/** What stays visible from the steps before, per step, and which roles count only with their latest occurrence. */
const RIM_SCENE = ["uv.range", "uv.leaf", "uv.active", "rim", "plot.f"];
const SEED_SCENE = ["uv.range", "uv.root", "root", "branch", "uv.branch"];
const KEEP = {
  "ssi.subdivide": [
    "uv.range",
    "uv.away",
    "uv.leaf",
    "leaf",
    "uv.suspicious",
    "suspicious",
  ],
  "ssi.rims": ["uv.range", "uv.leaf"],
  "ssi.rim": ["uv.range", "uv.leaf"],
  "ssi.rim-general": ["uv.range", "uv.leaf"],
  "ssi.roots": ["uv.range", "uv.leaf"],
  "num.isolate": RIM_SCENE,
  "num.places": RIM_SCENE,
  "num.find-in": [...RIM_SCENE, "plot.root"],
  "ssi.touch": RIM_SCENE,
  "ssi.joined": RIM_SCENE,
  "ssi.rim-done": [...RIM_SCENE, "plot.root"],
  "ssi.clean": ["uv.range", "uv.leaf", "uv.root"],
  "ssi.seed": SEED_SCENE,
  "num.newton": SEED_SCENE,
  "ssi.guide": ["uv.range", "branch", "uv.branch", "uv.seed", "seed"],
  "ssi.branch": ["uv.range", "branch", "uv.branch"],
  "ssi.skip": ["uv.range", "branch", "uv.branch"],
  "ssi.classify": ["uv.range", "branch", "uv.branch"],
  "ssi.singular": ["uv.range", "branch", "uv.branch"],
  "ssi.assemble": ["uv.range", "uv.branch"],
  "ssi.failed": ["uv.range", "uv.leaf", "uv.suspicious"],
};
const LATEST = new Set([
  "uv.field",
  "uv.active",
  "rim",
  "plot.f",
  "uv.seed",
  "seed",
  "uv.range",
]);
const BLEND_KEEP = {
  "fold.declined": ["world"],
  "fold.symmetry": ["world"],
  "fold.section": ["world", "blended-edge"],
  "fold.surface": ["world", "blended-edge"],
  "fold.facing": ["world", "blended-edge", "ball", "contact"],
  "procedural.first": ["world", "blended-edge"],
  "procedural.march": ["world", "blended-edge"],
  "procedural.fit": ["world", "blended-edge"],
  "blend.B1": ["world", "blended-edge"],
  "blend.B2": ["world", "blend-surface"],
  "blend.B4": ["world"],
  "blend.sheet": ["world"],
  "blend.C1": ["piece"],
  "ssi.call": ["world", "piece"],
  "blend.C2": ["world", "piece"],
  "blend.C3": ["world", "cut"],
  "blend.C6": ["world", "piece"],
};

/** A colour of the page as the renderer needs it. */
function linear(c) {
  return new THREE.Color(c);
}

function element(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text !== undefined) e.textContent = text;
  return e;
}

/** A case is a script of its own, so that the pages also work from the disk, where nothing can be fetched. */
const CASES = new Map();
window.PM_CASE = (id, b64) => CASES.set(id, b64);

/**
 * The recording of a case as far as a page of one function shows it: only the steps whose key starts with one of
 * `prefixes`. The first step that stays takes over the world, as the steps that drew it are gone.
 */
function focused(data, prefixes) {
  for (const run of data.runs) {
    let world = null;
    let shown = false;
    const pick = (steps) =>
      steps.flatMap((s) => {
        world = s.values.find((v) => v.role === "world") ?? world;
        if (!prefixes.some((p) => s.key.startsWith(p))) return pick(s.kids);
        if (!shown && world) s.values.unshift(world);
        shown = true;
        return [s];
      });
    run.steps = pick(run.steps);
  }
  return data;
}

async function loadCase(kind, id) {
  const key = `${kind}/${id}`;
  if (!CASES.has(key)) {
    await new Promise((done, failed) => {
      const script = document.createElement("script");
      script.src = `../data/${kind}-${id}.js`;
      script.onload = done;
      script.onerror = failed;
      document.head.append(script);
    });
  }
  return unpack(CASES.get(key));
}

async function unpack(b64) {
  const bytes = Uint8Array.from(atob(b64.trim()), (c) => c.charCodeAt(0));
  const stream = new Blob([bytes])
    .stream()
    .pipeThrough(new DecompressionStream("gzip"));
  return JSON.parse(await new Response(stream).text());
}

function sizeCanvas(canvas) {
  const r = canvas.getBoundingClientRect();
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = Math.max(1, Math.round(r.width * dpr)),
    h = Math.max(1, Math.round(r.height * dpr));
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }
  return { w, h, dpr };
}

function css(name) {
  return getComputedStyle(document.documentElement)
    .getPropertyValue(name)
    .trim();
}

/** The strength of the light from all around, physical since three.js counts lights in candela: 0.75 · π. */
const HEMISPHERE_LIGHT = 2.36;

/** The strength of the light from the camera, 0.5 · π. */
const DIRECTIONAL_LIGHT = 1.57;

/** A small orbit viewer with z up. Geometry is cached per shape of the case. */
class View3D {
  constructor(host) {
    this.host = host;
    this.shapes = [];
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    host.prepend(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(32, 1.45, 0.1, 5000);
    this.camera.up.set(0, 0, 1);
    this.scene.add(
      new THREE.HemisphereLight(0xffffff, 0x8892a0, HEMISPHERE_LIGHT),
    );
    this.light = new THREE.DirectionalLight(0xffffff, DIRECTIONAL_LIGHT);
    this.scene.add(this.light);
    this.group = new THREE.Group();
    this.scene.add(this.group);
    this.geometry = new Map();
    this.target = new THREE.Vector3();
    this.orbit = { az: -0.95, el: 0.5, r: 100 };
    this.size = 50;
    this.input();
    new ResizeObserver(() => this.resize()).observe(host);
    this.resize();
  }

  use(shapes) {
    for (const g of this.geometry.values()) g.dispose();
    this.geometry.clear();
    this.shapes = shapes;
  }

  input() {
    const el = this.host;
    let last = null;
    el.addEventListener("pointerdown", (e) => {
      last = [e.clientX, e.clientY];
      el.setPointerCapture(e.pointerId);
    });
    el.addEventListener("pointerup", () => {
      last = null;
    });
    el.addEventListener("pointermove", (e) => {
      if (!last) return;
      this.orbit.az -= (e.clientX - last[0]) * 0.008;
      this.orbit.el = Math.max(
        -1.5,
        Math.min(1.5, this.orbit.el + (e.clientY - last[1]) * 0.008),
      );
      last = [e.clientX, e.clientY];
      this.draw();
    });
    el.addEventListener(
      "wheel",
      (e) => {
        e.preventDefault();
        this.orbit.r *= Math.exp(e.deltaY * 0.001);
        this.draw();
      },
      { passive: false },
    );
  }

  resize() {
    const r = this.host.getBoundingClientRect();
    if (r.width < 2 || r.height < 2) return;
    this.renderer.setSize(r.width, r.height, false);
    this.camera.aspect = r.width / r.height;
    this.camera.updateProjectionMatrix();
    this.draw();
  }

  draw() {
    const { az, el, r } = this.orbit;
    const d = new THREE.Vector3(
      Math.cos(el) * Math.cos(az),
      Math.cos(el) * Math.sin(az),
      Math.sin(el),
    );
    this.camera.position.copy(this.target).addScaledVector(d, r);
    this.camera.lookAt(this.target);
    this.camera.near = Math.max(r * 0.01, 1e-4);
    this.camera.far = r * 8 + this.size * 8;
    this.camera.updateProjectionMatrix();
    this.light.position
      .copy(this.camera.position)
      .add(new THREE.Vector3(this.size, this.size, this.size * 2));
    this.renderer.render(this.scene, this.camera);
  }

  fit(box, az, el) {
    box.getCenter(this.target);
    this.size = box.getSize(new THREE.Vector3()).length() || 1;
    this.orbit.r = this.size * 1.75;
    this.orbit.az = az;
    this.orbit.el = el;
  }

  triGeometry(i) {
    if (this.geometry.has(i)) return this.geometry.get(i);
    const s = this.shapes[i];
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(s.xyz, 3));
    g.setAttribute("normal", new THREE.Float32BufferAttribute(s.nrm, 3));
    g.setIndex(s.idx);
    this.geometry.set(i, g);
    return g;
  }

  lineGeometry(i) {
    if (this.geometry.has(i)) return this.geometry.get(i);
    const g = new THREE.BufferGeometry();
    g.setAttribute(
      "position",
      new THREE.Float32BufferAttribute(this.shapes[i].xyz, 3),
    );
    this.geometry.set(i, g);
    return g;
  }

  /** Cylinders along a polyline: a line of WebGL is one pixel wide everywhere. */
  tube(xyz, radius, color, pairs) {
    const n = pairs ? xyz.length / 6 : xyz.length / 3 - 1;
    if (n < 1) return null;
    const unit = new THREE.CylinderGeometry(1, 1, 1, 7, 1, true);
    const mesh = new THREE.InstancedMesh(
      unit,
      new THREE.MeshBasicMaterial({ color: linear(color) }),
      n,
    );
    const up = new THREE.Vector3(0, 1, 0),
      a = new THREE.Vector3(),
      b = new THREE.Vector3(),
      d = new THREE.Vector3(),
      q = new THREE.Quaternion(),
      m = new THREE.Matrix4(),
      s = new THREE.Vector3();
    for (let k = 0; k < n; k++) {
      const i = pairs ? k * 6 : k * 3;
      a.fromArray(xyz, i);
      b.fromArray(xyz, i + 3);
      d.subVectors(b, a);
      const len = d.length();
      if (len === 0) {
        m.makeScale(0, 0, 0);
        mesh.setMatrixAt(k, m);
        continue;
      }
      q.setFromUnitVectors(up, d.clone().divideScalar(len));
      s.set(radius, len, radius);
      m.compose(a.clone().addScaledVector(d, 0.5), q, s);
      mesh.setMatrixAt(k, m);
    }
    mesh.instanceMatrix.needsUpdate = true;
    return mesh;
  }

  dots(xyz, px, color) {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(xyz, 3));
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const mat = new THREE.PointsMaterial({
      color: linear(color),
      size: px * dpr,
      sizeAttenuation: false,
      depthTest: false,
      transparent: true,
      map: View3D.disc(),
    });
    mat.alphaTest = 0.4;
    const p = new THREE.Points(g, mat);
    p.renderOrder = 10;
    return p;
  }

  static disc() {
    if (View3D.discTexture) return View3D.discTexture;
    const c = document.createElement("canvas");
    c.width = c.height = 32;
    const x = c.getContext("2d");
    x.fillStyle = "#fff";
    x.beginPath();
    x.arc(16, 16, 15, 0, Math.PI * 2);
    x.fill();
    View3D.discTexture = new THREE.CanvasTexture(c);
    return View3D.discTexture;
  }

  /** Shows the values: `tints` maps a face to a colour. */
  show(values, tints) {
    while (this.group.children.length) {
      const c = this.group.children.pop();
      if (c.isInstancedMesh) {
        c.geometry.dispose();
        c.dispose();
      }
      if (c.isPoints) c.geometry.dispose();
      if (c.material && c.material.dispose) c.material.dispose();
      c.parent = null;
    }
    const unit = this.size * 0.0028;
    for (const v of values) {
      const style = ROLE[v.role] || { c: "#888888" };
      if (!v.shapes) continue;
      for (const i of v.shapes) {
        const s = this.shapes[i];
        if (!s) continue;
        if (s.k === "tri") {
          const tint = s.o && tints.get(s.o);
          const glass =
            v.role === "world" && values.some((o) => SEE_THROUGH.has(o.role));
          const opacity = tint ? 1 : glass ? 0.26 : (style.tri ?? 0.8);
          const mat = new THREE.MeshStandardMaterial({
            color: linear(tint || style.c),
            roughness: 0.62,
            metalness: 0.05,
            side: THREE.DoubleSide,
            transparent: opacity < 1,
            opacity,
            depthWrite: opacity >= 1,
            polygonOffset: true,
            polygonOffsetFactor: 1,
            polygonOffsetUnits: 2,
          });
          this.group.add(new THREE.Mesh(this.triGeometry(i), mat));
        } else if (s.k === "pts") {
          if (v.role === "world" || s.xyz.length === 0) continue;
          if (v.role.startsWith("surface.")) continue;
          this.group.add(this.dots(s.xyz, style.pt ?? 8, style.c));
        } else if (style.tube) {
          const t = this.tube(s.xyz, unit * style.tube, style.c, s.k === "seg");
          if (t) this.group.add(t);
        } else {
          const color =
            v.role === "world" || v.role.startsWith("surface.")
              ? css("--fg")
              : style.c;
          const mat = new THREE.LineBasicMaterial({
            color: linear(color),
            transparent: true,
            opacity: v.role === "world" ? 0.75 : 0.95,
          });
          const obj =
            s.k === "seg"
              ? new THREE.LineSegments(this.lineGeometry(i), mat)
              : new THREE.Line(this.lineGeometry(i), mat);
          this.group.add(obj);
        }
      }
    }
    this.draw();
  }
}

/** The parameter plane of the subdivided surface. */
class UvPanel {
  constructor(host) {
    this.host = host;
    this.shapes = [];
    this.canvas = element("canvas");
    host.append(this.canvas);
    this.values = [];
    this.field = null;
    new ResizeObserver(() => this.draw()).observe(host);
  }

  show(shapes, values) {
    this.shapes = shapes;
    this.values = values;
    const field = values.find((v) => v.role === "uv.field");
    this.field = field ? field.field : null;
    this.draw();
  }

  range() {
    if (this.field) return this.field.range;
    for (const v of this.values) {
      if (v.role === "uv.range" && v.shapes.length) {
        const xyz = this.shapes[v.shapes[0]].xyz;
        const xs = xyz.filter((_, i) => i % 3 === 0),
          ys = xyz.filter((_, i) => i % 3 === 1);
        return [
          Math.min(...xs),
          Math.min(...ys),
          Math.max(...xs),
          Math.max(...ys),
        ];
      }
    }
    return this.field ? this.field.range : [0, 0, 1, 1];
  }

  draw() {
    const { w, h, dpr } = sizeCanvas(this.canvas);
    const x = this.canvas.getContext("2d");
    x.clearRect(0, 0, w, h);
    const pad = 26 * dpr;
    const [u0, v0, u1, v1] = this.range();
    const px = (u) => pad + ((u - u0) / (u1 - u0)) * (w - pad - 8 * dpr);
    const py = (v) => h - pad - ((v - v0) / (v1 - v0)) * (h - pad - 8 * dpr);
    if (this.field) {
      const [a, b, c, d] = this.field.range;
      this.heat(x, px(a), py(d), px(c) - px(a), py(b) - py(d));
    }
    x.strokeStyle = css("--muted");
    x.lineWidth = dpr;
    x.strokeRect(px(u0), py(v1), px(u1) - px(u0), py(v0) - py(v1));
    x.fillStyle = css("--muted");
    x.font = `${11 * dpr}px ${css("--mono")}`;
    x.fillText(`u ${u0.toFixed(2)} … ${u1.toFixed(2)}`, pad, h - 8 * dpr);
    if (this.field) {
      x.textAlign = "right";
      x.fillText(
        this.field.by === "foot"
          ? "colour: side of b at its foot"
          : "colour: sign of f",
        w - 8 * dpr,
        h - 8 * dpr,
      );
      x.textAlign = "left";
    }
    x.save();
    x.translate(13 * dpr, h - pad);
    x.rotate(-Math.PI / 2);
    x.fillText(`v ${v0.toFixed(2)} … ${v1.toFixed(2)}`, 0, 0);
    x.restore();
    const order = [
      "uv.away",
      "uv.leaf",
      "uv.split",
      "uv.suspicious",
      "uv.rim",
      "uv.branch",
      "uv.active",
      "uv.root",
      "uv.guide",
      "uv.seed",
    ];
    for (const role of order) {
      for (const v of this.values) {
        if (v.role !== role) continue;
        const style = ROLE[role];
        for (const i of v.shapes) {
          const s = this.shapes[i];
          if (s.k === "pts") {
            x.fillStyle = style.c;
            const r =
              (role === "uv.seed" ? 5 : role === "uv.guide" ? 2.2 : 3) * dpr;
            for (let k = 0; k < s.xyz.length; k += 3) {
              x.beginPath();
              x.arc(px(s.xyz[k]), py(s.xyz[k + 1]), r, 0, Math.PI * 2);
              x.fill();
            }
          } else {
            x.strokeStyle = style.c;
            x.lineWidth =
              (role === "uv.branch"
                ? 2.4
                : role === "uv.active"
                  ? 3.5
                  : role === "uv.rim"
                    ? 1.2
                    : 1) * dpr;
            x.globalAlpha = role === "uv.away" ? 0.45 : 1;
            x.beginPath();
            for (let k = 0; k < s.xyz.length; k += 6) {
              x.moveTo(px(s.xyz[k]), py(s.xyz[k + 1]));
              x.lineTo(px(s.xyz[k + 3]), py(s.xyz[k + 4]));
            }
            x.stroke();
            x.globalAlpha = 1;
          }
        }
      }
    }
  }

  /** The sign of f = d ∘ S over the parameter plane: where it changes is where the surfaces meet. */
  heat(x, left, top, width, height) {
    const { values, size } = this.field;
    const [nu, nv] = size;
    const off = document.createElement("canvas");
    off.width = nu;
    off.height = nv;
    const c = off.getContext("2d");
    const img = c.createImageData(nu, nv);
    const scale =
      values.reduce((m, v) => Math.max(m, Math.abs(v ?? 0)), 0) || 1;
    for (let j = 0; j < nv; j++) {
      for (let i = 0; i < nu; i++) {
        if (values[j * nu + i] === null) continue;
        const f = values[j * nu + i] / scale;
        const a = (nv - 1 - j) * nu * 4 + i * 4;
        const warm = f > 0;
        img.data[a] = warm ? 224 : 60;
        img.data[a + 1] = warm ? 138 : 130;
        img.data[a + 2] = warm ? 40 : 225;
        img.data[a + 3] = Math.round(30 + Math.min(1, Math.abs(f) * 1.5) * 90);
      }
    }
    c.putImageData(img, 0, 0);
    x.imageSmoothingEnabled = true;
    x.drawImage(off, left, top, width, height);
  }
}

/** A one-dimensional question: f along a rim with the bow ties of the isolation, or the residual of Newton. */
class PlotPanel {
  constructor(host) {
    this.canvas = element("canvas");
    host.append(this.canvas);
    this.shapes = [];
    this.values = [];
    this.lipschitz = 0;
    new ResizeObserver(() => this.draw()).observe(host);
  }

  show(shapes, values) {
    this.shapes = shapes;
    this.values = values;
    this.draw();
  }

  points(role) {
    const out = [];
    for (const v of this.values)
      if (v.role === role)
        for (const i of v.shapes) out.push({ s: this.shapes[i], old: v.old });
    return out;
  }

  draw() {
    const { w, h, dpr } = sizeCanvas(this.canvas);
    const x = this.canvas.getContext("2d");
    x.clearRect(0, 0, w, h);
    const residual = this.points("plot.residual");
    if (residual.length) {
      this.drawResidual(x, residual[0].s.xyz, w, h, dpr);
      return;
    }
    const f = this.points("plot.f");
    if (!f.length) return;
    const xyz = f[0].s.xyz;
    let t0 = Infinity,
      t1 = -Infinity,
      top = 0;
    for (let i = 0; i < xyz.length; i += 3) {
      t0 = Math.min(t0, xyz[i]);
      t1 = Math.max(t1, xyz[i]);
      top = Math.max(top, Math.abs(xyz[i + 1]));
    }
    top = top * 1.15 || 1;
    // The plot follows the parts of the current depth, which would otherwise shrink to nothing.
    const parts = ["plot.excluded", "plot.halved", "plot.leaf"]
      .flatMap((r) => this.points(r))
      .filter((p) => !p.old);
    let zoomed = false;
    if (parts.length) {
      let a = Infinity,
        b = -Infinity,
        reach = 0;
      for (const { s } of parts) {
        for (let k = 0; k < s.xyz.length; k += 3) {
          const [m, v, half] = [s.xyz[k], s.xyz[k + 1], s.xyz[k + 2]];
          a = Math.min(a, m - half);
          b = Math.max(b, m + half);
          reach = Math.max(reach, Math.abs(v) + this.lipschitz * half);
        }
      }
      if (b > a && b - a < 0.8 * (t1 - t0)) {
        const margin = (b - a) * 0.08;
        [t0, t1] = [a - margin, b + margin];
        top = reach * 1.2 || top;
        zoomed = true;
      }
    }
    const pad = 8 * dpr,
      bottom = 22 * dpr;
    const X = (t) => pad + ((t - t0) / (t1 - t0 || 1)) * (w - 2 * pad);
    const Y = (v) =>
      pad +
      (1 - (Math.max(-top, Math.min(top, v)) + top) / (2 * top)) *
        (h - pad - bottom);
    x.strokeStyle = css("--muted");
    x.lineWidth = dpr;
    x.beginPath();
    x.moveTo(pad, Y(0));
    x.lineTo(w - pad, Y(0));
    x.stroke();
    x.fillStyle = css("--muted");
    x.font = `${11 * dpr}px ${css("--mono")}`;
    const digits = t1 - t0 < 0.01 ? 6 : 3;
    x.fillText(
      `t ${t0.toFixed(digits)} … ${t1.toFixed(digits)}   ${zoomed ? "detail, " : ""}f = d(C(t)), ` +
        `height ±${top.toFixed(top < 0.01 ? 5 : 3)}`,
      pad,
      h - 7 * dpr,
    );
    x.save();
    x.beginPath();
    x.rect(pad, 0, w - 2 * pad, h - bottom);
    x.clip();
    for (const role of ["plot.excluded", "plot.halved", "plot.leaf"]) {
      for (const { s, old } of this.points(role))
        this.drawParts(x, s.xyz, role, old, this.lipschitz, X, Y, dpr);
    }
    x.strokeStyle = ROLE["plot.f"].c;
    x.lineWidth = 2 * dpr;
    x.beginPath();
    for (let i = 0; i < xyz.length; i += 3)
      x[i ? "lineTo" : "moveTo"](X(xyz[i]), Y(xyz[i + 1]));
    x.stroke();
    for (const { s } of this.points("plot.run")) {
      x.strokeStyle = ROLE["plot.run"].c;
      x.lineWidth = 5 * dpr;
      x.globalAlpha = 0.5;
      x.beginPath();
      for (let k = 0; k < s.xyz.length; k += 6) {
        x.moveTo(X(s.xyz[k]), Y(0));
        x.lineTo(X(s.xyz[k + 3]), Y(0));
      }
      x.stroke();
      x.globalAlpha = 1;
    }
    for (const { s } of this.points("plot.iterate")) {
      x.fillStyle = ROLE["plot.iterate"].c;
      for (let k = 0; k < s.xyz.length; k += 3) {
        x.beginPath();
        x.arc(X(s.xyz[k]), Y(s.xyz[k + 1]), 3 * dpr, 0, Math.PI * 2);
        x.fill();
        x.fillText(
          String(k / 3),
          X(s.xyz[k]) + 4 * dpr,
          Y(s.xyz[k + 1]) - 4 * dpr,
        );
      }
    }
    for (const { s } of this.points("plot.root")) {
      x.fillStyle = ROLE["plot.root"].c;
      for (let k = 0; k < s.xyz.length; k += 3) {
        x.beginPath();
        x.arc(X(s.xyz[k]), Y(0), 4.5 * dpr, 0, Math.PI * 2);
        x.fill();
      }
    }
    x.restore();
  }

  /** A part as its bow tie: the graph of f over the part lies between the two lines of slope ±L through (m, f(m)). */
  drawParts(x, xyz, role, old, L, X, Y, dpr) {
    const color = ROLE[role].c;
    for (let k = 0; k < xyz.length; k += 3) {
      const [m, f, h] = [xyz[k], xyz[k + 1], xyz[k + 2]];
      if (old) {
        x.fillStyle = color;
        x.globalAlpha = 0.28;
        x.fillRect(X(m - h), Y(0) - 3 * dpr, X(m + h) - X(m - h), 6 * dpr);
        x.globalAlpha = 1;
        continue;
      }
      x.fillStyle = color;
      x.strokeStyle = color;
      x.globalAlpha = 0.2;
      x.beginPath();
      x.moveTo(X(m), Y(f));
      x.lineTo(X(m - h), Y(f - L * h));
      x.lineTo(X(m - h), Y(f + L * h));
      x.closePath();
      x.moveTo(X(m), Y(f));
      x.lineTo(X(m + h), Y(f - L * h));
      x.lineTo(X(m + h), Y(f + L * h));
      x.closePath();
      x.fill();
      x.globalAlpha = 0.9;
      x.lineWidth = dpr;
      x.stroke();
      x.globalAlpha = 1;
      x.beginPath();
      x.arc(X(m), Y(f), 2.2 * dpr, 0, Math.PI * 2);
      x.fill();
    }
  }

  drawResidual(x, xyz, w, h, dpr) {
    const pad = 34 * dpr,
      bottom = 22 * dpr;
    // A residual of exact zero has no logarithm: it is drawn at the rounding of a double.
    const floor = -17;
    const level = (v) => Math.max(v, floor);
    let lo = Infinity,
      hi = -Infinity,
      last = 0;
    for (let i = 0; i < xyz.length; i += 3) {
      lo = Math.min(lo, level(xyz[i + 1]));
      hi = Math.max(hi, level(xyz[i + 1]));
      last = Math.max(last, xyz[i]);
    }
    lo = Math.floor(lo);
    hi = Math.ceil(hi) + (Math.ceil(hi) === Math.floor(lo) ? 1 : 0);
    const X = (k) => pad + (last ? k / last : 0.5) * (w - pad - 12 * dpr);
    const Y = (v) =>
      8 * dpr + (1 - (v - lo) / (hi - lo || 1)) * (h - bottom - 8 * dpr);
    x.fillStyle = css("--muted");
    x.strokeStyle = css("--line");
    x.font = `${11 * dpr}px ${css("--mono")}`;
    for (let v = lo; v <= hi; v += Math.max(1, Math.ceil((hi - lo) / 5))) {
      x.beginPath();
      x.moveTo(pad, Y(v));
      x.lineTo(w - 8 * dpr, Y(v));
      x.stroke();
      x.fillText(`1e${v}`, 2 * dpr, Y(v) + 4 * dpr);
    }
    x.fillText("|r| per iteration", pad, h - 7 * dpr);
    x.strokeStyle = ROLE["plot.residual"].c;
    x.lineWidth = 2 * dpr;
    x.beginPath();
    for (let i = 0; i < xyz.length; i += 3)
      x[i ? "lineTo" : "moveTo"](X(xyz[i]), Y(level(xyz[i + 1])));
    x.stroke();
    x.fillStyle = ROLE["plot.residual"].c;
    for (let i = 0; i < xyz.length; i += 3) {
      x.beginPath();
      x.arc(X(xyz[i]), Y(level(xyz[i + 1])), 3.5 * dpr, 0, Math.PI * 2);
      x.fill();
    }
  }
}

const GROUPS = [
  ["ladder", "Simple to complex"],
  ["error", "Errors"],
  ["bug", "Bugs from the scan"],
];

/** One instrument: the catalog of a function as a ladder, and a case with its stops, views, steps and source. */
class Walk {
  constructor(root, config) {
    this.root = root;
    this.cfg = config;
    this.hidden = new Set();
    this.opened = new Set();
    this.cache = new Map();
    this.build();
  }

  build() {
    this.picker = element("div", "picker");
    this.chips = new Map();
    let number = 0;
    for (const [group, label] of GROUPS) {
      const cases = this.cfg.index.cases.filter(
        (c) =>
          c.group === group && (!this.cfg.only || this.cfg.only.includes(c.id)),
      );
      if (!cases.length) continue;
      const row = element("div", "pick-row");
      row.append(element("div", "pick-label", label));
      const list = element("div", "pick-list");
      for (const c of cases) {
        const b = element("button", `pick ${group}`);
        b.type = "button";
        b.id = `${this.root.id}-case-${c.id}`;
        b.dataset.id = c.id;
        if (group === "ladder") {
          number += 1;
          b.append(element("span", "pick-n", String(number)));
        }
        b.append(document.createTextNode(c.title));
        b.addEventListener("click", () => this.open(c.id));
        this.chips.set(c.id, b);
        list.append(b);
      }
      row.append(list);
      this.picker.append(row);
    }
    this.head = element("div", "case-head");
    const bar = element("div", "inst-bar");
    bar.append(element("span", "bar-label", this.cfg.label));
    this.stops = element("div", "stops");
    bar.append(this.stops);
    const views = element("div", "views");
    this.host3d = element("div", "view3d");
    this.host3d.append(
      element("div", "hint", "Drag to rotate, scroll to zoom"),
    );
    const side = element("div", "side");
    this.uvHost = element("div", "uv");
    this.plotHost = element("div", "plot-side");
    this.spans = element("div", "spans");
    this.legend = element("div", "legend");
    side.append(this.uvHost, this.plotHost, this.spans, this.legend);
    views.append(this.host3d, side);
    const lower = element("div", "lower");
    const steps = element("div", "steps");
    const nav = element("div", "steps-nav");
    this.prev = element("button", "nav", "← Step");
    this.next = element("button", "nav", "Step →");
    this.prev.type = this.next.type = "button";
    this.prev.id = `${this.root.id}-prev`;
    this.next.id = `${this.root.id}-next`;
    this.prev.addEventListener("click", () => this.move(-1));
    this.next.addEventListener("click", () => this.move(1));
    this.pos = element("span", "pos");
    nav.append(this.prev, this.next, this.pos);
    this.list = element("div", "list");
    this.list.tabIndex = 0;
    this.list.addEventListener("keydown", (e) => {
      if (e.key === "ArrowDown" || e.key === "ArrowRight") {
        e.preventDefault();
        this.move(1);
      }
      if (e.key === "ArrowUp" || e.key === "ArrowLeft") {
        e.preventDefault();
        this.move(-1);
      }
    });
    steps.append(nav, this.list);
    this.detail = element("div", "detail");
    lower.append(steps, this.detail);
    this.counters = element("div", "counters");
    const inst = element("div", "inst");
    inst.append(this.head, bar, views, lower, this.counters);
    this.root.append(this.picker, inst);
    this.view = new View3D(this.host3d);
    this.uv = new UvPanel(this.uvHost);
    this.plot = new PlotPanel(this.plotHost);
  }

  async open(id, stop, key) {
    const c = this.cfg.index.cases.find((x) => x.id === id);
    if (!this.cache.has(id)) {
      const data = await loadCase(this.cfg.kind, id);
      const steps = this.cfg.steps;
      this.cache.set(id, steps ? focused(data, steps) : data);
    }
    this.case = c;
    this.data = this.cache.get(id);
    this.current = null;
    for (const [k, b] of this.chips)
      b.setAttribute("aria-pressed", String(k === id));
    this.view.use(this.data.shapes);
    this.fillHead();
    this.fillStops();
    const preferred =
      stop ?? (this.cfg.startStop ? this.cfg.startStop(c, this.data) : 0);
    this.selectRun(Math.min(preferred, this.data.runs.length - 1), key, true);
  }

  fillHead() {
    const c = this.case;
    this.head.replaceChildren();
    this.head.append(element("h3", "", c.title), element("p", "", c.why));
    const from = c.part
      ? `part test ${c.part}`
      : c.test
        ? `intersection test ${c.test}`
        : `model ${c.model}`;
    this.head.append(element("div", "path", from));
  }

  fillStops() {
    this.stops.replaceChildren();
    this.data.runs.forEach((r, i) => {
      // A stop that does not give what its catalog expects is marked besides its outcome.
      const b = element(
        "button",
        `stop ${this.classOf(r)}${r.ok ? "" : " is-mismatch"}`,
      );
      b.type = "button";
      b.id = `${this.root.id}-stop-${i}`;
      b.append(
        element("span", "", this.cfg.stopLabel(r, this.case)),
        element("small", "", this.short(r.actual)),
      );
      b.addEventListener("click", () =>
        this.selectRun(i, this.current ? this.current.key : undefined),
      );
      this.stops.append(b);
    });
  }

  classOf(r) {
    if (r.actual.startsWith("Internal")) return "is-bug";
    return r.actual === "Built" || r.actual.includes("branches")
      ? ""
      : "is-failure";
  }

  short(actual) {
    return actual
      .replace("Operation.Blend.", "")
      .replace("Unsupported.", "Unsupp. ")
      .replace(" branches", " br.")
      .replace("Internal.", "Bug ");
  }

  /** Every step in the order of the recording, with its parent; a group without values of its own is skipped. */
  ordered() {
    const out = [];
    const walk = (steps, parent) => {
      for (const s of steps) {
        s.parent = parent;
        const pure =
          s.kids.length > 0 && s.values.length === 0 && s.key !== "ssi.call";
        if (!pure) out.push(s);
        walk(s.kids, s);
      }
    };
    walk(this.runs()[this.run].steps, null);
    return out;
  }

  runs() {
    return this.data.runs;
  }

  /** A group shows its children while the current step lies in it, or when it was opened. */
  rows() {
    const onPath = new Set();
    for (let s = this.current; s; s = s.parent) onPath.add(s);
    const out = [];
    const walk = (steps, depth) => {
      for (const s of steps) {
        out.push({ s, depth });
        if (s.kids.length && (onPath.has(s) || this.opened.has(s)))
          walk(s.kids, depth + 1);
      }
    };
    walk(this.runs()[this.run].steps, 0);
    return out;
  }

  selectRun(i, key, refit) {
    const before = this.current
      ? /(level|depth) (\d+)/.exec(this.current.text)
      : null;
    this.run = i;
    this.opened.clear();
    [...this.stops.children].forEach((b, k) =>
      b.setAttribute("aria-pressed", String(k === i)),
    );
    this.order = this.ordered();
    if (refit) this.frame();
    const start = this.cfg.startKey
      ? this.cfg.startKey(this.case, this.runs()[i])
      : undefined;
    const wanted = key ?? start;
    let step =
      this.order.find((s) => s.key === wanted) ||
      this.order[this.cfg.steps ? 0 : this.order.length - 1];
    if (wanted === "ssi.subdivide" && step.parent) {
      const kids = step.parent.kids;
      step =
        kids[
          Math.min(
            kids.length - 1,
            before ? Number(before[2]) : Math.min(7, kids.length - 1),
          )
        ];
    }
    if (wanted === "num.isolate" && !before) {
      const rim = this.order.find(
        (s) =>
          s.key === "ssi.rim" && s.kids.some((k) => k.key === "num.find-in"),
      );
      if (rim) {
        const kids = rim.kids.filter((k) => k.key === "num.isolate");
        step = kids[Math.min(kids.length - 1, 3)];
      }
    }
    this.select(step);
    this.fillCounters();
  }

  frame() {
    const box = new THREE.Box3();
    const add = (i) => {
      const s = this.data.shapes[i];
      if (!s || s.k !== "tri") return;
      for (let k = 0; k < s.xyz.length; k += 3)
        box.expandByPoint(
          new THREE.Vector3(s.xyz[k], s.xyz[k + 1], s.xyz[k + 2]),
        );
    };
    const run = this.runs()[this.run];
    if (run.surfaces)
      run.surfaces.forEach((v) => {
        if (v.role === "surface.b") v.shapes.forEach(add);
      });
    if (box.isEmpty()) {
      const worlds = [];
      const walk = (steps) => {
        for (const s of steps) {
          for (const v of s.values) if (v.role === "world") worlds.push(v);
          walk(s.kids);
        }
      };
      walk(run.steps);
      if (worlds.length) worlds[0].shapes.forEach(add);
    }
    if (box.isEmpty()) return;
    this.view.fit(box, this.cfg.view[0], this.cfg.view[1]);
  }

  move(delta) {
    const at = this.order.indexOf(this.current);
    const next =
      this.order[Math.max(0, Math.min(this.order.length - 1, at + delta))];
    if (next) this.select(next);
  }

  /** What the scene shows at a step: the step's values and what its key keeps from before. */
  sceneOf(step) {
    const at = this.order.indexOf(step);
    const run = this.runs()[this.run];
    const before = this.order.slice(0, Math.max(0, at));
    let call = step;
    while (call && call.key !== "ssi.call") call = call.parent;
    const out = [];
    if (
      (step.key.startsWith("ssi.") && step.key !== "ssi.call") ||
      step.key.startsWith("num.")
    ) {
      const inner = call ? before.slice(before.indexOf(call)) : before;
      const keep = KEEP[step.key] || [];
      const seen = new Set();
      for (let i = inner.length - 1; i >= 0; i--) {
        for (const v of inner[i].values) {
          if (v.role !== "uv.field" && !keep.includes(v.role)) continue;
          if (LATEST.has(v.role)) {
            if (seen.has(v.role)) continue;
            seen.add(v.role);
          }
          out.unshift(v);
        }
      }
      if (step.key === "num.isolate") {
        for (const s of step.parent.kids) {
          if (s === step) break;
          for (const v of s.values)
            if (v.role === "plot.excluded") out.push({ ...v, old: true });
        }
      }
      if (run.surfaces) out.unshift(...run.surfaces);
      else
        out.unshift(
          ...this.latest(before, ["world"]),
          ...this.latest(before, ["piece"]),
        );
    } else {
      const keep = BLEND_KEEP[step.key] || [];
      out.push(
        ...this.latest(
          before.filter(
            (s) => !s.key.startsWith("ssi.") || s.key === "ssi.call",
          ),
          keep,
        ),
      );
    }
    out.push(...step.values);
    return out;
  }

  latest(before, roles) {
    const out = [];
    for (const role of roles) {
      for (let i = before.length - 1; i >= 0; i--) {
        const hit = before[i].values.filter((v) => v.role === role);
        if (hit.length) {
          out.push(...hit);
          break;
        }
      }
    }
    return out;
  }

  select(step) {
    if (this.zoomed) {
      this.zoomed = false;
      this.frame();
    }
    // A page of one function follows what the step draws: a cross section is small against the whole body.
    if (this.cfg.steps) {
      const own = step.values.filter((v) => v.role !== "world");
      this.fitTo(own.flatMap((v) => v.shapes));
    }
    this.current = step;
    this.renderScene();
    this.renderList();
    this.renderDetail();
  }

  renderScene() {
    const all = this.sceneOf(this.current);
    const values = all.filter((v) => !this.hidden.has(v.role));
    const tints = new Map();
    for (const v of values)
      if (v.faces) for (const f of v.faces) tints.set(f, ROLE[v.role].c);
    const flat = (v) => v.role.startsWith("uv.") || v.role.startsWith("plot.");
    this.view.show(
      values.filter((v) => !flat(v)),
      tints,
    );
    const run = this.runs()[this.run];
    const uvValues = values.filter((v) => v.role.startsWith("uv."));
    const plotValues = values.filter((v) => v.role.startsWith("plot."));
    const hasUv = all.some((v) => v.role.startsWith("uv."));
    const hasPlot = all.some((v) => v.role.startsWith("plot."));
    this.uvHost.hidden = !hasUv;
    this.plotHost.hidden = !hasPlot;
    this.spans.hidden = hasUv || hasPlot || !run.spans;
    if (!this.spans.hidden) this.fillSpans();
    if (hasUv) this.uv.show(this.data.shapes, uvValues);
    if (hasPlot) {
      let rim = this.current;
      while (rim && rim.key !== "ssi.rim") rim = rim.parent;
      const m = rim ? /L = ([\d.]+)/.exec(rim.text) : null;
      this.plot.lipschitz = m ? Number(m[1]) : 0;
      this.plot.show(this.data.shapes, plotValues);
    }
    this.fillLegend(all);
  }

  fillSpans() {
    this.spans.replaceChildren();
    this.spans.append(
      element("div", "c", "Spans of this run, timed at level Full"),
    );
    for (const s of this.runs()[this.run].spans) {
      const row = element("div");
      const name = element("span", "", `${"  ".repeat(s.depth)}${s.span}`);
      name.style.whiteSpace = "pre";
      row.append(name, element("span", "", `${s.ms.toFixed(3)} ms`));
      this.spans.append(row);
    }
  }

  fillLegend(values) {
    const roles = [...new Set(values.map((v) => v.role))].filter(
      (r) => ROLE[r] && r !== "uv.range" && r !== "plot.f",
    );
    this.legend.replaceChildren();
    for (const role of roles) {
      const b = element("button", "chip");
      b.type = "button";
      b.setAttribute("aria-pressed", String(!this.hidden.has(role)));
      const swatch = element("i");
      swatch.style.background = ROLE[role].c;
      b.append(swatch, document.createTextNode(role));
      b.addEventListener("click", () => {
        if (this.hidden.has(role)) this.hidden.delete(role);
        else this.hidden.add(role);
        this.renderScene();
      });
      this.legend.append(b);
    }
  }

  renderList() {
    this.list.replaceChildren();
    const at = this.order.indexOf(this.current);
    this.pos.textContent = `${at + 1} / ${this.order.length}`;
    this.prev.disabled = at <= 0;
    this.next.disabled = at >= this.order.length - 1;
    let active = null;
    for (const r of this.rows()) {
      const row = element("div", "row");
      row.dataset.depth = Math.min(r.depth, 3);
      const s = r.s;
      const mark = s.kids.length ? (this.isShown(s) ? "▾ " : "▸ ") : "";
      row.append(
        element("span", "", mark + this.rowName(s)),
        element("span", "n", this.rowNote(s)),
      );
      row.append(this.rowTime(s));
      if (s === this.current) {
        row.setAttribute("aria-current", "true");
        active = row;
      }
      if (
        s.key === "ssi.failed" ||
        s.key === "blend.failed" ||
        s.key === "run.failed"
      )
        row.classList.add("row-failed");
      row.addEventListener("click", () => {
        if (s.kids.length && s === this.current) {
          if (this.opened.has(s)) this.opened.delete(s);
          else this.opened.add(s);
          this.renderList();
        } else if (s.kids.length && !this.order.includes(s)) {
          this.select(this.firstOrdered(s));
        } else {
          this.select(s);
        }
      });
      this.list.append(row);
    }
    if (active)
      requestAnimationFrame(() => {
        this.list.scrollTop = Math.max(
          0,
          active.offsetTop - this.list.offsetTop - 70,
        );
      });
  }

  /** When a step was recorded and how long after the step before it; the bar is its share of the whole run. */
  rowTime(s) {
    const run = this.runs()[this.run];
    const t = element(
      "span",
      "t",
      `${s.ms.toFixed(3)} ms · ${s.d < 0 ? "parallel" : `Δ ${s.d.toFixed(3)} ms`}`,
    );
    const bar = element("i");
    bar.style.width = `${run.total > 0 ? Math.max(0, Math.min(100, (s.d / run.total) * 100)) : 0}%`;
    t.append(bar);
    return t;
  }

  firstOrdered(s) {
    let x = s;
    while (x.kids.length && !this.order.includes(x)) x = x.kids[0];
    return x;
  }

  isShown(s) {
    for (let c = this.current; c; c = c.parent) if (c === s) return true;
    return this.opened.has(s);
  }

  rowName(s) {
    if (
      (s.key === "ssi.subdivide" && s.kids.length === 0) ||
      s.key === "num.isolate"
    )
      return s.text.split(":")[0];
    if (s.key === "ssi.rim") {
      const m =
        /along (\w) over \[([-\d.]+), ([-\d.]+)\] at (\w) = ([-\d.]+), f = d ∘ C by ([\w ]+)/.exec(
          s.text,
        );
      return m ? `${m[4]} = ${m[5]}: ${m[6]}` : "rim";
    }
    if (s.key === "ssi.call")
      return (/^(.*?):/.exec(s.text) || [0, "Surface::intersect"])[1];
    return (DOC[s.key] || [s.key])[0];
  }

  rowNote(s) {
    if (s.key === "ssi.subdivide" || s.key === "ssi.rims") {
      if (s.kids.length) return s.text;
      const leaf = /(\d+) leaf/.exec(s.text);
      const split = /(\d+) split/.exec(s.text);
      return `${split ? split[1] : 0} split · ${leaf ? leaf[1] : 0} leaf`;
    }
    if (s.key === "num.isolate") {
      const m = /(\d+) excluded, (\d+) halved, (\d+) leaves/.exec(s.text);
      return m ? `${m[1]} out · ${m[2]} halved · ${m[3]} leaf` : "";
    }
    if (s.key === "ssi.rim") {
      const k = s.kids.find((x) => x.key === "ssi.rim-done");
      const z = (k ? k.text : s.text).match(/zeros at t = \[(.*?)\]/);
      const n = z && z[1] ? z[1].split(",").length : 0;
      return `${n} zeros`;
    }
    if (s.key === "ssi.branch") {
      const m = /closed: (\w+)/.exec(s.text);
      return m && m[1] === "true" ? "closed" : "open";
    }
    if (s.key === "ssi.guide") {
      const m = /^(\w+): (\d+) nodes/.exec(s.text);
      return m ? `${m[1]}, ${m[2]} nodes` : "";
    }
    if (s.key === "ssi.classify") {
      const m = /: (\w[\w ]*), /.exec(s.text.split("gap")[1] || "");
      return m ? m[1] : "";
    }
    if (s.key === "ssi.skip") return `${s.n}`;
    if (s.key === "ssi.call") return `${s.kids.length} steps`;
    return "";
  }

  renderDetail() {
    const step = this.current;
    const key = step.key;
    const general = key === "ssi.subdivide" && this.isGeneral(step);
    const doc = general ? DOC["ssi.subdivide.general"] : DOC[key] || [key, ""];
    this.detail.replaceChildren();
    const head = element("div");
    head.append(element("h3", "", doc[0]), element("div", "detail-key", key));
    head.append(
      element(
        "div",
        "detail-time",
        `${step.ms.toFixed(3)} ms since the start · ` +
          (step.d < 0
            ? "in a parallel slot"
            : `Δ ${step.d.toFixed(3)} ms since the step before`),
      ),
    );
    this.detail.append(head, element("p", "", doc[1]));
    if (
      key === "blend.failed" ||
      key === "ssi.failed" ||
      key === "run.failed"
    ) {
      const code = this.runs()[this.run].actual;
      const errorDoc =
        BUNDLE.errorDocs[code] || BUNDLE.errorDocs[code.split(".").pop()];
      const quote = element("div", "error-doc");
      quote.append(element("b", "", code));
      if (errorDoc) quote.append(document.createTextNode(` ${errorDoc}`));
      this.detail.append(quote);
    }
    if (step.text) this.detail.append(element("div", "kernel", step.text));
    if (key === "ssi.classify") {
      const zone = step.values.find((v) => v.role === "zone");
      if (zone) {
        const b = element(
          "button",
          "nav",
          this.zoomed ? "Whole model" : "Zoom to the touch zone",
        );
        b.type = "button";
        b.id = `${this.root.id}-zone`;
        b.addEventListener("click", () => this.toggleZone(zone));
        this.detail.append(b);
      }
    }
    const snippet = BUNDLE.snippets[general ? "ssi.subdivide.general" : key];
    if (snippet) {
      const where = element("div", "path");
      where.innerHTML = snippet.where;
      this.detail.append(where, codeBlock(snippet));
    }
  }

  /** Whether the search of a step subdivides pairs: it has no signed distance. */
  isGeneral(step) {
    for (let i = this.order.indexOf(step); i >= 0; i--)
      if (this.order[i].key === "ssi.region")
        return this.order[i].text.includes("way: general");
    return false;
  }

  /** The zone of touch is far smaller than the model: the camera goes there and back. */
  toggleZone(zone) {
    this.zoomed = !this.zoomed;
    if (this.zoomed) {
      this.fitTo(zone.shapes);
    } else {
      this.frame();
    }
    this.renderScene();
    this.renderDetail();
  }

  /** Brings the given shapes to fill the view. */
  fitTo(shapes) {
    const box = new THREE.Box3();
    for (const i of shapes) {
      const xyz = this.data.shapes[i].xyz;
      for (let k = 0; k < xyz.length; k += 3)
        box.expandByPoint(new THREE.Vector3(xyz[k], xyz[k + 1], xyz[k + 2]));
    }
    if (!box.isEmpty()) this.view.fit(box, this.cfg.view[0], this.cfg.view[1]);
  }

  fillCounters() {
    const r = this.runs()[this.run];
    this.counters.replaceChildren();
    const failing = this.classOf(r);
    this.counters.append(
      element(
        "span",
        failing ? "state-bad" : "state-ok",
        `${r.ok ? "✓" : "✗"} ${r.expect ? `expect ${r.expect}` : r.actual}`,
      ),
    );
    this.counters.append(
      element("span", "", `total ${(r.total || 0).toFixed(3)} ms`),
    );
    for (const [name, n] of (r.counters || []).slice(0, 9)) {
      const c = element("span");
      c.append(
        document.createTextNode(`${name} `),
        element("b", "", String(n)),
      );
      this.counters.append(c);
    }
  }
}

function codeBlock(snippet) {
  const pre = element("pre", "code");
  snippet.code.split("\n").forEach((line, i) => {
    const row = element("div", i === snippet.hit ? "hit" : "");
    const code = element("span");
    code.innerHTML = snippet.html[i];
    row.append(element("span", "ln", String(snippet.first + i)), code);
    pre.append(row);
  });
  return pre;
}

/** Example of a live call. */
function buildSample(root, data) {
  let chord = 3,
    angle = 0;
  const bar = element("div", "inst-bar");
  bar.append(element("span", "bar-label", "chord"));
  const stops = element("div", "stops");
  data.chords.forEach((c, i) => {
    const b = element("button", "stop");
    b.type = "button";
    b.id = `sample-chord-${i}`;
    b.append(element("span", "", String(c)), element("small", "", ""));
    b.addEventListener("click", () => {
      chord = i;
      draw();
    });
    stops.append(b);
  });
  bar.append(stops, element("span", "bar-label", "angle"));
  const stopsAngle = element("div", "stops");
  data.angles.forEach((a, i) => {
    const b = element("button", "stop");
    b.type = "button";
    b.id = `sample-angle-${i}`;
    b.append(
      element("span", "", a === null ? "None" : String(a)),
      element("small", "", ""),
    );
    b.addEventListener("click", () => {
      angle = i;
      draw();
    });
    stopsAngle.append(b);
  });
  bar.append(stopsAngle);
  const views = element("div", "sample-views");
  const plot = element("div", "plot");
  const canvas = element("canvas");
  plot.append(canvas);
  const ticks = element("div", "ticks");
  const tickCanvas = element("canvas");
  ticks.append(tickCanvas);
  views.append(plot, ticks);
  root.append(bar, views);

  function draw() {
    [...stops.children].forEach((b, i) => {
      b.setAttribute("aria-pressed", String(i === chord));
      b.querySelector("small").textContent =
        `${data.runs[angle * data.chords.length + i].n} pts`;
    });
    [...stopsAngle.children].forEach((b, i) =>
      b.setAttribute("aria-pressed", String(i === angle)),
    );
    const run = data.runs[angle * data.chords.length + chord];
    const { w, h, dpr } = sizeCanvas(canvas);
    const x = canvas.getContext("2d");
    x.clearRect(0, 0, w, h);
    const t = data.truth;
    let lo = [Infinity, Infinity],
      hi = [-Infinity, -Infinity];
    for (let i = 0; i < t.length; i += 3) {
      lo = [Math.min(lo[0], t[i]), Math.min(lo[1], t[i + 1])];
      hi = [Math.max(hi[0], t[i]), Math.max(hi[1], t[i + 1])];
    }
    const k = Math.min(
      (w - 40 * dpr) / (hi[0] - lo[0]),
      (h - 40 * dpr) / (hi[1] - lo[1]),
    );
    const X = (v) => w / 2 + (v - (lo[0] + hi[0]) / 2) * k,
      Y = (v) => h / 2 - (v - (lo[1] + hi[1]) / 2) * k;
    x.strokeStyle = css("--muted");
    x.globalAlpha = 0.55;
    x.lineWidth = 4 * dpr;
    x.beginPath();
    for (let i = 0; i < t.length; i += 3)
      x[i ? "lineTo" : "moveTo"](X(t[i]), Y(t[i + 1]));
    x.stroke();
    x.globalAlpha = 1;
    x.strokeStyle = css("--accent");
    x.lineWidth = 1.5 * dpr;
    x.beginPath();
    for (let i = 0; i < run.xyz.length; i += 3)
      x[i ? "lineTo" : "moveTo"](X(run.xyz[i]), Y(run.xyz[i + 1]));
    x.stroke();
    x.fillStyle = css("--accent");
    for (let i = 0; i < run.xyz.length; i += 3) {
      x.beginPath();
      x.arc(X(run.xyz[i]), Y(run.xyz[i + 1]), 3 * dpr, 0, Math.PI * 2);
      x.fill();
    }
    const tk = sizeCanvas(tickCanvas);
    const y = tickCanvas.getContext("2d");
    y.clearRect(0, 0, tk.w, tk.h);
    const span = (v) => 14 * dpr + (v / 4) * (tk.w - 28 * dpr);
    y.fillStyle = css("--muted");
    y.font = `${11 * dpr}px ${css("--mono")}`;
    for (let i = 0; i <= 4; i++) {
      y.fillRect(span(i), 8 * dpr, dpr, 26 * dpr);
      y.fillText(
        `t=${i}`,
        Math.min(span(i) + 3 * dpr, tk.w - 28 * dpr),
        46 * dpr,
      );
    }
    y.fillStyle = css("--accent");
    for (const v of run.ts)
      y.fillRect(span(v) - 0.5 * dpr, 12 * dpr, 1.5 * dpr, 18 * dpr);
  }
  new ResizeObserver(draw).observe(plot);
  draw();
}

/** Every error of a function with its example, or why it has none. */
function buildCoverage(host, walk, coverage, cases, section) {
  const table = element("table");
  const head = element("tr");
  ["Error", "From the doc comment", "Example"].forEach((t) =>
    head.append(element("th", "", t)),
  );
  const thead = element("thead");
  thead.append(head);
  const body = element("tbody");
  for (const code of coverage.codes) {
    const tr = element("tr");
    const name = element("td");
    name.append(element("code", "", code.replace("Operation.Blend.", "")));
    tr.append(name, element("td", "", BUNDLE.errorDocs[code] || ""));
    const cell = element("td");
    const id = coverage.reached[code];
    const reason = coverage.uncovered.find((u) => u.error === code);
    if (id) {
      const stop = cases.find((c) => c.id === id);
      const b = element("button", "linkish", stop ? stop.title : id);
      b.type = "button";
      b.addEventListener("click", () => {
        walk.open(id);
        document.getElementById(section).scrollIntoView({ behavior: "smooth" });
      });
      cell.append(b);
    } else if (reason) {
      cell.append(
        element("span", "tag", "no example"),
        element("div", "reason", reason.reason),
      );
    }
    tr.append(cell);
    body.append(tr);
  }
  table.append(thead, body);
  const scroll = element("div", "scroll");
  scroll.append(table);
  host.append(scroll);
}

let BUNDLE = null;

const KINDS = {
  blend: {
    label: "Radius",
    stopLabel: (r) => (r.param === null ? "as in the test" : `r=${r.param}`),
    view: [-1.2, 0.52],
  },
  surface_intersect: {
    label: "Run",
    stopLabel: (r, c) => {
      if (r.param === null) return "as in the test";
      if (c.id === "plane-torus")
        return r.param < 0 ? "α=0° d=3" : `d=${r.param}`;
      if (c.id === "cylinder-torus") return `x=${14 + r.param}`;
      if (c.id === "coincident" || c.id === "tangential")
        return `half width ${r.param}`;
      return `${r.param}°`;
    },
    view: [-1.05, 0.62],
  },
};

function firstFailure(c, data) {
  const i = data.runs.findIndex(
    (r) => r.actual !== "Built" && !r.actual.includes("branches"),
  );
  return i >= 0 ? i : Math.floor((data.runs.length - 1) / 2);
}

/** A hash such as #ssi-seed names a step: it opens the first case that shows it. */
function hashedStep(kind) {
  const m = /^#(ssi|num|blend)-(.+)$/.exec(location.hash);
  if (!m) return null;
  const key = `${m[1]}.${m[2]}`;
  return BUNDLE.homes[kind] && BUNDLE.homes[kind][key]
    ? { key, home: BUNDLE.homes[kind][key] }
    : null;
}

function boot() {
  const config = JSON.parse(document.getElementById("page-config").textContent);
  BUNDLE = window.PM_BUNDLE;
  if (config.sample) {
    buildSample(document.getElementById("sample"), BUNDLE.sample);
    document
      .getElementById("sample-code")
      .append(codeBlock(BUNDLE.snippets.sample));
  }
  if (!config.walk) return;
  const { kind, only, steps, start, startKey } = config.walk;
  const walk = new Walk(document.getElementById("walk"), {
    ...KINDS[kind],
    kind,
    only,
    steps,
    index: BUNDLE.index[kind],
    startStop: firstFailure,
    startKey: (c, r) =>
      startKey ||
      (kind === "blend" && !steps && r.actual === "Built"
        ? "blend.B1"
        : undefined),
  });
  if (config.walk.coverage)
    buildCoverage(
      document.getElementById("coverage"),
      walk,
      BUNDLE.coverage[kind],
      BUNDLE.index[kind].cases,
      "walk",
    );
  const linked = hashedStep(kind);
  if (linked) walk.open(linked.home[0], linked.home[1], linked.key);
  else walk.open(start[0], start[1], start[2]);
}

if (document.readyState === "loading")
  window.addEventListener("DOMContentLoaded", boot);
else boot();
