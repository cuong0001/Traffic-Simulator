// Daylight, dusk, night and rain: one place sets every light in the scene.
import * as THREE from '../vendor/three/three.module.js';
import { ground } from './surfaces.js';
import { glow } from './props.js';
import { uniforms as fleetUniforms } from './vehicles.js';

const c = (hex) => new THREE.Color(hex);
// sun: direction towards it. night: how strongly lamps are lit.
const TIMES = {
  day: { sun: [0.45, 0.72, 0.36], sunColor: c(0xfff0da), sunPower: 3.1, top: c(0x5a8bbb), low: c(0xd5dee3), far: c(0xd5dee3), bounce: c(0xc4c4bd), ground: c(0x9a9284), ambient: 0.62, fill: 0.75, exposure: 0.92, night: 0, haze: c(0xcbd6dc), density: 0.00115 },
  sunset: { sun: [-0.86, 0.17, 0.30], sunColor: c(0xffb27a), sunPower: 3.5, top: c(0x3d5480), low: c(0xf5b487), far: c(0x9b93ad), bounce: c(0x9a9fbd), ground: c(0x6d6262), ambient: 0.6, fill: 0.95, exposure: 1.08, night: 0.5, haze: c(0xb9a3a6), density: 0.0014 },
  night: { sun: [0.3, 0.75, -0.45], sunColor: c(0xa9bbe0), sunPower: 0.5, top: c(0x070a12), low: c(0x232b3e), far: c(0x232b3e), bounce: c(0x6d7894), ground: c(0x2a2723), ambient: 0.7, fill: 0.55, exposure: 1.2, night: 1, haze: c(0x181e2b), density: 0.0015 },
};
export const TIME_NAMES = Object.keys(TIMES);

const SKY = /* glsl */`
  uniform vec3 uTop, uLow, uFar, uGround, uHaze, uSun, uSunColor; uniform float uStars, uCover, uTime, uGlow; varying vec3 vDir;
  float h(vec2 p) { p = fract(p * vec2(123.34, 456.21)); p += dot(p, p + 45.32); return fract(p.x * p.y); }
  float n(vec2 p) { vec2 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f); return mix(mix(h(i), h(i + vec2(1, 0)), f.x), mix(h(i + vec2(0, 1)), h(i + vec2(1, 1)), f.x), f.y); }
  void main() {
    vec3 d = normalize(vDir); float up = max(d.y, 0.0), s = max(dot(d, uSun), 0.0);
    // Dusk is warm on the side of the sun only.
    vec3 low = mix(uFar, uLow, smoothstep(-0.5, 0.95, dot(normalize(d.xz + 1e-5), normalize(uSun.xz))));
    vec3 col = mix(low, uTop, pow(up, 0.5));
    col += uSunColor * uGlow * (pow(s, 6.0) * 0.22 + pow(s, 60.0) * 0.5);
    col += uSunColor * smoothstep(0.99955, 0.9998, dot(d, uSun)) * 12.0 * (1.0 - uCover);
    if (d.y > 0.02) {
      vec2 p = d.xz / (d.y + 0.12) * 1.4 + uTime * 0.004;
      float f = n(p) * 0.5 + n(p * 2.1) * 0.28 + n(p * 4.7) * 0.15 + n(p * 9.0) * 0.07;
      float cloud = smoothstep(0.52 - 0.45 * uCover, 0.86 - 0.35 * uCover, f) * smoothstep(0.02, 0.2, d.y);
      vec3 lit = mix(low * 1.05, vec3(dot(low, vec3(0.33))) + uSunColor * 0.35 * uGlow, 0.5);
      col = mix(col, lit * (1.0 - 0.3 * f), cloud * (0.72 + 0.28 * uCover));
      vec2 q = floor(d.xz / (d.y + 0.35) * 210.0); float star = h(q);
      col += vec3(0.8, 0.88, 1.0) * step(0.9965, star) * uStars * (1.0 - cloud) * (0.35 + 0.65 * h(q + 3.0));
    }
    // Beyond the last of the land there is haze; paintwork reflects ground instead.
    #ifdef STUDIO
      if (d.y < 0.0) col = mix(low, uGround, smoothstep(0.0, -0.12, d.y));
    #else
      col = mix(uHaze, col, smoothstep(-0.012, 0.03, d.y));
    #endif
    gl_FragColor = vec4(col, 1.0);
    #include <tonemapping_fragment>
    #include <colorspace_fragment>
  }`;

export class Sky {
  constructor(scene, renderer) {
    this.scene = scene;
    this.renderer = renderer;
    this.time = 'day';
    this.rain = false;
    this.blend = 1;
    const u = this.u = {
      uTop: { value: c(0) }, uLow: { value: c(0) }, uFar: { value: c(0) }, uGround: { value: c(0) }, uHaze: { value: c(0) }, uSun: { value: new THREE.Vector3() }, uSunColor: { value: c(0) },
      uStars: { value: 0 }, uCover: { value: 0 }, uTime: { value: 0 }, uGlow: { value: 1 },
    };
    const material = new THREE.ShaderMaterial({
      uniforms: u, side: THREE.BackSide, depthWrite: false, fog: false, fragmentShader: SKY,
      vertexShader: 'varying vec3 vDir; void main() { vDir = position; vec4 p = projectionMatrix * mat4(mat3(modelViewMatrix)) * vec4(position, 1.0); gl_Position = p.xyww; }',
    });
    const dome = this.dome = new THREE.Mesh(new THREE.SphereGeometry(1, 48, 32), material);
    dome.frustumCulled = false;
    dome.renderOrder = -10;
    scene.add(dome);
    // The same sky lights the paintwork.
    this.studio = new THREE.Scene();
    this.studio.add(new THREE.Mesh(new THREE.SphereGeometry(40, 32, 20), new THREE.ShaderMaterial({
      uniforms: u, side: THREE.BackSide, toneMapped: false, defines: { STUDIO: 1 }, vertexShader: 'varying vec3 vDir; void main() { vDir = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }', fragmentShader: SKY,
    })));
    this.pmrem = new THREE.PMREMGenerator(renderer);

    this.sun = new THREE.DirectionalLight(0xffffff, 3);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    this.sun.shadow.bias = -0.0004;
    this.sun.shadow.normalBias = 0.06;
    this.sun.shadow.radius = 2.2;
    this.fill = new THREE.HemisphereLight(0xffffff, 0x777777, 0.5);
    scene.add(this.sun, this.sun.target, this.fill);
    scene.fog = new THREE.FogExp2(0xffffff, 0.001);
    this.rainMesh = rainMesh();
    scene.add(this.rainMesh);
    this.now = this.target();
    this.apply(this.now);
    this.reflect();
  }

  // What the current choice of time and weather looks like.
  target() {
    const t = TIMES[this.time], wet = this.rain ? 1 : 0;
    const grey = (a, k) => a.clone().lerp(c(0xffffff).multiplyScalar(a.r * 0.3 + a.g * 0.5 + a.b * 0.2), k * wet);
    return {
      sun: new THREE.Vector3(...t.sun).normalize(), sunColor: grey(t.sunColor, 0.6), sunPower: t.sunPower * (1 - 0.78 * wet),
      top: grey(t.top, 0.75).lerp(t.low, 0.35 * wet).multiplyScalar(1 - 0.25 * wet), low: grey(t.low, 0.75).multiplyScalar(1 - 0.3 * wet), far: grey(t.far, 0.75).multiplyScalar(1 - 0.3 * wet), bounce: grey(t.bounce, 0.5), ground: t.ground.clone().multiplyScalar(1 - 0.3 * wet),
      ambient: t.ambient, fill: t.fill, exposure: t.exposure, night: Math.max(t.night, 0.3 * wet), haze: grey(t.haze, 0.8).multiplyScalar(1 - 0.28 * wet), density: t.density * (1 + 1.6 * wet), wet, cover: wet ? 0.95 : 0.22, stars: t.night === 1 && !wet ? 1 : 0,
    };
  }
  set(time, rain) {
    if (time === this.time && rain === this.rain) return;
    this.time = time;
    this.rain = rain;
    this.from = this.now;
    this.to = this.target();
    this.blend = 0;
  }
  get night() { return this.now.night; }

  apply(s) {
    const { u } = this;
    u.uTop.value.copy(s.top); u.uLow.value.copy(s.low); u.uFar.value.copy(s.far); u.uGround.value.copy(s.ground); u.uHaze.value.copy(s.haze); u.uSun.value.copy(s.sun); u.uSunColor.value.copy(s.sunColor);
    u.uStars.value = s.stars; u.uCover.value = s.cover; u.uGlow.value = 1 - 0.85 * s.wet;
    this.sun.color.copy(s.sunColor);
    this.sun.intensity = s.sunPower;
    // Bounced light: less blue than the sky it comes from.
    this.fill.color.copy(s.bounce); this.fill.groundColor.copy(s.ground); this.fill.intensity = s.fill;
    this.scene.fog.color.copy(s.haze);
    this.scene.fog.density = s.density;
    this.scene.environmentIntensity = s.ambient;
    this.renderer.toneMappingExposure = s.exposure;
    glow.uNight.value = fleetUniforms.uNight.value = s.night;
    ground.uWet.value = s.wet;
    this.rainMesh.visible = s.wet > 0.05;
    this.rainMesh.material.uniforms.uAmount.value = s.wet;
    this.rainMesh.material.uniforms.uTint.value = 0.35 + 0.5 * (1 - s.night);
  }
  reflect() {
    const old = this.env;
    this.env = this.pmrem.fromScene(this.studio, 0.02, 0.1, 100);
    this.scene.environment = this.env.texture;
    old?.dispose();
  }

  // `focus`: the point on the ground the player is looking at; `reach`: metres of shadow round it.
  update(dt, clock, camera, focus, reach) {
    this.u.uTime.value = clock;
    if (this.blend < 1) {
      this.blend = Math.min(1, this.blend + dt / 1.4);
      const k = this.blend * this.blend * (3 - 2 * this.blend), a = this.from, b = this.to, out = {};
      for (const key in b) out[key] = typeof b[key] === 'number' ? a[key] + (b[key] - a[key]) * k : a[key].clone().lerp(b[key], k);
      out.sun.normalize();
      this.now = out;
      this.apply(out);
      if ((this.tick = (this.tick ?? 0) + 1) % 12 === 0 || this.blend === 1) this.reflect();
    }
    const cam = this.sun.shadow.camera;
    reach = Math.round(reach / 20) * 20;
    if (cam.right !== reach) {
      cam.left = cam.bottom = -reach; cam.right = cam.top = reach; cam.near = 1; cam.far = 700;
      cam.updateProjectionMatrix();
      this.sun.shadow.normalBias = 0.03 + reach * 0.0005;
    }
    // Move in whole texels, or shadow edges crawl when the camera does.
    const texel = (2 * reach) / this.sun.shadow.mapSize.x, dir = this.now.sun;
    const side = new THREE.Vector3(0, 1, 0).cross(dir).normalize(), up = dir.clone().cross(side);
    const a = Math.round(focus.dot(side) / texel) * texel, b = Math.round(focus.dot(up) / texel) * texel, d = focus.dot(dir);
    this.sun.target.position.copy(side.multiplyScalar(a)).addScaledVector(up, b).addScaledVector(dir, d);
    this.sun.position.copy(this.sun.target.position).addScaledVector(dir, 330);
    if (this.rainMesh.visible) {
      const r = this.rainMesh.material.uniforms;
      r.uClock.value = clock;
      r.uEye.value.copy(camera.position);
    }
  }
}

// Falling streaks in a box that travels with the camera. All motion is in the shader.
function rainMesh(n = 9000) {
  const pos = new Float32Array(n * 6), end = new Float32Array(n * 2);
  for (let i = 0; i < n; i++) {
    const x = Math.random(), y = Math.random(), z = Math.random();
    pos.set([x, y, z, x, y, z], i * 6);
    end[i * 2 + 1] = 1;
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  g.setAttribute('aEnd', new THREE.BufferAttribute(end, 1));
  const m = new THREE.ShaderMaterial({
    transparent: true, depthWrite: false, uniforms: { uClock: { value: 0 }, uEye: { value: new THREE.Vector3() }, uAmount: { value: 0 }, uTint: { value: 0.8 } },
    vertexShader: /* glsl */`
      attribute float aEnd; uniform float uClock, uAmount; uniform vec3 uEye; varying float vA;
      const vec3 BOX = vec3(56.0, 30.0, 56.0);
      void main() {
        vec3 fall = vec3(1.6, -21.0, 0.7) * (0.85 + 0.3 * fract(position.x * 37.0));
        vec3 p = mod(position * BOX + fall * uClock - uEye, BOX) - BOX * 0.5 + uEye;
        p -= normalize(fall) * aEnd * 0.62;
        float d = distance(p, uEye);
        vA = (1.0 - aEnd * 0.9) * smoothstep(28.0, 12.0, d) * smoothstep(0.4, 2.0, d) * uAmount * step(0.0, p.y);
        gl_Position = projectionMatrix * viewMatrix * vec4(p, 1.0);
      }`,
    fragmentShader: 'uniform float uTint; varying float vA; void main() { gl_FragColor = vec4(vec3(0.72, 0.8, 0.9) * uTint, vA * 0.4); }',
  });
  const mesh = new THREE.LineSegments(g, m);
  mesh.frustumCulled = false;
  mesh.renderOrder = 6;
  return mesh;
}
