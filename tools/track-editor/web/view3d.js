// A 3D view of the built track (APE-412): its render mesh (track surface
// and terrain, `/api/track/{id}/mesh`, as the sim draws them) over the
// map, WebGL2 and no libraries, with an orbit camera, to check elevation
// and banking at a glance. Drag orbits, right-drag (or Shift+drag) pans,
// the wheel zooms, + and - stretch the heights; it opens on the map's
// centre and closes with Esc or the 3D button.

/** Column-major 4x4 matrices (WebGL's order). */
export function perspective(fovy, aspect, near, far) {
  const f = 1 / Math.tan(fovy / 2), nf = 1 / (near - far);
  return [f / aspect, 0, 0, 0, 0, f, 0, 0, 0, 0, (far + near) * nf, -1, 0, 0, 2 * far * near * nf, 0];
}

export function lookAt(eye, target, up) {
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const norm = (v) => { const l = Math.hypot(...v) || 1; return v.map((x) => x / l); };
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const z = norm(sub(eye, target)), x = norm(cross(up, z)), y = cross(z, x);
  return [x[0], y[0], z[0], 0, x[1], y[1], z[1], 0, x[2], y[2], z[2], 0, -dot(x, eye), -dot(y, eye), -dot(z, eye), 1];
}

export function multiply(a, b) {
  const o = new Array(16).fill(0);
  for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) for (let k = 0; k < 4; k++) o[c * 4 + r] += a[k * 4 + r] * b[c * 4 + k];
  return o;
}

/** The eye of an orbit camera: yaw from +x towards +y, pitch up, at a distance. */
export function orbitEye(target, yaw, pitch, dist) {
  return [target[0] + dist * Math.cos(pitch) * Math.cos(yaw), target[1] + dist * Math.cos(pitch) * Math.sin(yaw), target[2] + dist * Math.sin(pitch)];
}

/** The mesh's bytes (see src/mesh.rs) as typed arrays. */
export function parseMesh(buf) {
  const head = new Uint32Array(buf, 0, 2);
  const v = head[0], i = head[1];
  const f = new Float32Array(buf, 8, 9 * v);
  return { count: v, positions: f.subarray(0, 3 * v), normals: f.subarray(3 * v, 6 * v), colours: f.subarray(6 * v, 9 * v), indices: new Uint32Array(buf, 8 + 36 * v, i) };
}

const VS = `#version 300 es
in vec3 p; in vec3 n; in vec3 c;
uniform mat4 mvp; uniform float ex;
out vec3 vn; out vec3 vc;
void main() {
  gl_Position = mvp * vec4(p.xy, p.z * ex, 1.0);
  vn = normalize(vec3(n.xy, n.z / ex));
  vc = c;
}`;
const FS = `#version 300 es
precision highp float;
in vec3 vn; in vec3 vc; out vec4 o;
void main() {
  vec3 sun = normalize(vec3(-0.5, 0.6, 0.62));
  float light = 0.38 + 0.72 * max(dot(normalize(vn), sun), 0.0);
  o = vec4(pow(vc * light, vec3(1.0 / 2.2)), 1.0);
}`;

export class View3D {
  constructor(app) {
    this.app = app;
    this.canvas = document.getElementById('view3d');
    this.help = document.getElementById('view3d-help');
    this.on = false;
    this.mesh = null; // { key, count, vao, n }
    this.ex = 3;
    this.yaw = -Math.PI / 2; this.pitch = 0.45; this.dist = 150; this.target = [0, 0, 0];
    this.pending = false;
    this.bind();
  }

  toggle(force) {
    this.on = force ?? !this.on;
    this.canvas.hidden = !this.on;
    this.help.hidden = !this.on;
    document.getElementById('btn-3d').classList.toggle('on', this.on);
    if (!this.on) return;
    if (!this.gl) this.init();
    this.centreOnMap();
    this.load();
    this.resize();
    // Its keys (+ and - stretch the heights, Esc closes) are the canvas's:
    // opened from the button, focus stayed there and Esc did nothing while
    // + and - zoomed the hidden map (APE-427).
    this.canvas.focus();
  }

  init() {
    const gl = this.canvas.getContext('webgl2', { antialias: true });
    if (!gl) { this.help.textContent = 'WebGL2 is not available in this browser.'; return; }
    this.gl = gl;
    const sh = (type, src) => { const s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s); if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s)); return s; };
    const prog = gl.createProgram();
    gl.attachShader(prog, sh(gl.VERTEX_SHADER, VS));
    gl.attachShader(prog, sh(gl.FRAGMENT_SHADER, FS));
    gl.linkProgram(prog);
    this.prog = prog;
    this.loc = { p: gl.getAttribLocation(prog, 'p'), n: gl.getAttribLocation(prog, 'n'), c: gl.getAttribLocation(prog, 'c'), mvp: gl.getUniformLocation(prog, 'mvp'), ex: gl.getUniformLocation(prog, 'ex') };
    new ResizeObserver(() => this.resize()).observe(this.canvas);
  }

  /** The camera's target on the map's centre (at the nearest station's height). */
  centreOnMap() {
    const t = this.app.primary, m = this.app.map;
    if (!t) return;
    let best = 0, bd = Infinity;
    for (let i = 0; i < t.n; i++) { const d = (t.x[i] - m.cx) ** 2 + (t.y[i] - m.cy) ** 2; if (d < bd) { bd = d; best = i; } }
    const i = this.app.pinned != null && this.app.pinned < t.n ? this.app.pinned : best;
    this.target = [m.cx, m.cy, t.z[i]];
    if (this.app.pinned != null && this.app.pinned < t.n) this.target = [t.x[i], t.y[i], t.z[i]];
    this.dist = Math.max(20, Math.min(3000, 0.6 * m.w / m.scale));
    // Look along the lap there (from behind the station).
    this.yaw = Math.atan2(-t.left_x[i], t.left_y[i]) + Math.PI;
  }

  async load() {
    const app = this.app;
    if (!this.gl || !app.track) return;
    const key = `${app.track.id}:${app.build}:${app.stamp[app.build]}`;
    if (this.mesh && this.mesh.key === key) { this.requestRender(); return; }
    this.help.textContent = 'Loading the mesh…';
    try {
      const res = await fetch(`/api/track/${encodeURIComponent(app.track.id)}/mesh?build=${app.build}`);
      if (!res.ok) throw new Error(`${res.status} ${res.statusText}`);
      const m = parseMesh(await res.arrayBuffer());
      const gl = this.gl;
      const vao = gl.createVertexArray();
      gl.bindVertexArray(vao);
      for (const [name, data] of [['p', m.positions], ['n', m.normals], ['c', m.colours]]) {
        const b = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, b);
        gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
        gl.enableVertexAttribArray(this.loc[name]);
        gl.vertexAttribPointer(this.loc[name], 3, gl.FLOAT, false, 0, 0);
      }
      const ib = gl.createBuffer();
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ib);
      gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, m.indices, gl.STATIC_DRAW);
      gl.bindVertexArray(null);
      this.mesh = { key, vao, n: m.indices.length, vertices: m.count };
      this.helpText();
    } catch (e) {
      this.help.textContent = `No 3D mesh: ${e.message}`;
    }
    this.requestRender();
  }

  helpText() {
    this.help.textContent = `${this.mesh ? `${(this.mesh.vertices / 1000).toFixed(0)}k vertices · ` : ''}heights ×${this.ex} (+ / −) · drag orbits · right-drag pans · wheel zooms · Esc closes`;
  }

  resize() {
    if (!this.on) return;
    const r = this.canvas.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
    this.canvas.width = Math.max(1, Math.round(r.width * dpr));
    this.canvas.height = Math.max(1, Math.round(r.height * dpr));
    this.requestRender();
  }

  requestRender() {
    if (this.pending || !this.on) return;
    this.pending = true;
    requestAnimationFrame(() => { this.pending = false; this.draw(); });
  }

  draw() {
    const gl = this.gl;
    if (!gl) return;
    gl.viewport(0, 0, this.canvas.width, this.canvas.height);
    gl.clearColor(0.55, 0.62, 0.70, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    if (!this.mesh) return;
    gl.enable(gl.DEPTH_TEST);
    gl.useProgram(this.prog);
    const tgt = [this.target[0], this.target[1], this.target[2] * this.ex];
    const eye = orbitEye(tgt, this.yaw, this.pitch, this.dist);
    const proj = perspective(Math.PI / 4, this.canvas.width / this.canvas.height, Math.max(0.1, this.dist * 0.01), this.dist * 50 + 6000);
    gl.uniformMatrix4fv(this.loc.mvp, false, new Float32Array(multiply(proj, lookAt(eye, tgt, [0, 0, 1]))));
    gl.uniform1f(this.loc.ex, this.ex);
    gl.bindVertexArray(this.mesh.vao);
    gl.drawElements(gl.TRIANGLES, this.mesh.n, gl.UNSIGNED_INT, 0);
    gl.bindVertexArray(null);
  }

  bind() {
    const c = this.canvas;
    let drag = null;
    c.addEventListener('contextmenu', (ev) => ev.preventDefault());
    c.addEventListener('pointerdown', (ev) => { drag = { x: ev.clientX, y: ev.clientY, pan: ev.button === 2 || ev.shiftKey }; c.setPointerCapture(ev.pointerId); c.focus(); });
    c.addEventListener('pointermove', (ev) => {
      if (!drag) return;
      const dx = ev.clientX - drag.x, dy = ev.clientY - drag.y;
      drag.x = ev.clientX; drag.y = ev.clientY;
      if (drag.pan) {
        const k = this.dist / 800;
        const fx = -Math.cos(this.yaw), fy = -Math.sin(this.yaw); // forward on the ground
        const rx = Math.sin(this.yaw), ry = -Math.cos(this.yaw); // right
        this.target[0] += (-dx * rx + dy * fx) * k;
        this.target[1] += (-dx * ry + dy * fy) * k;
      } else {
        this.yaw -= dx * 0.006;
        this.pitch = Math.max(0.03, Math.min(1.5, this.pitch + dy * 0.005));
      }
      this.requestRender();
    });
    c.addEventListener('pointerup', () => { drag = null; });
    c.addEventListener('wheel', (ev) => { ev.preventDefault(); this.dist = Math.max(5, Math.min(6000, this.dist * Math.exp(ev.deltaY * 0.0012))); this.requestRender(); }, { passive: false });
    c.addEventListener('keydown', (ev) => {
      if (ev.key === '+' || ev.key === '=') this.ex = Math.min(10, this.ex + 1);
      else if (ev.key === '-' || ev.key === '_') this.ex = Math.max(1, this.ex - 1);
      else if (ev.key === 'Escape') this.toggle(false);
      else return;
      ev.preventDefault(); ev.stopPropagation();
      this.helpText();
      this.requestRender();
    });
    this.app.on('geometry', () => { if (this.on) this.load(); });
  }
}
