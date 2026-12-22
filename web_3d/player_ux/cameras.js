// Four ways to look at the city: free flight, tactical orbit, chase and driver.
// Three.js axes: x east, y up, z south. Yaw is the simulation's, counter-clockwise from east.
import * as THREE from '../vendor/three/three.module.js';

const RAD = Math.PI / 180;
export const EYE = 1.5;                       // m, the lowest the camera goes
export const SPEED = { min: 3, max: 80, turbo: 3 };
const PITCH = { fly: [-89 * RAD, 89 * RAD], orbit: [15 * RAD, 89 * RAD] };
// Where the driver's eyes are: metres ahead of the middle of the vehicle, and up.
const SEAT = [[-0.1, 1.62], [0.35, 1.28], [1.25, 1.62], [4.9, 2.1], [4.0, 2.45], [1.3, 1.75], [0.35, 1.28]];

const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const wrap = (a) => a - 2 * Math.PI * Math.round(a / (2 * Math.PI));
const ease = (t) => t * t * (3 - 2 * t);
export const direction = (yaw, pitch) => new THREE.Vector3(Math.cos(yaw) * Math.cos(pitch), Math.sin(pitch), -Math.sin(yaw) * Math.cos(pitch));

export class Rig {
  constructor(camera, groundAt = () => 0) {
    this.camera = camera;
    this.groundAt = groundAt;                 // height of the road or land under (x, z)
    this.mode = 'fly';
    this.speed = 14;
    this.pos = new THREE.Vector3(0, 30, 60);
    this.vel = new THREE.Vector3();
    this.yaw = Math.PI / 2;
    this.pitch = -0.4;
    this.orbit = { at: new THREE.Vector3(), to: new THREE.Vector3(), dist: 120, distTo: 120, yaw: 0, pitch: 45 * RAD, yawTo: 0, pitchTo: 45 * RAD };
    this.follow = { yaw: 0, turn: 0, tilt: 0.24, zoom: 1, zoomTo: 1, fresh: true };
    this.tween = null;
  }

  // Slide from what is on screen now to whatever the mode wants next.
  glide(seconds) {
    this.tween = { p: this.camera.position.clone(), q: this.camera.quaternion.clone(), t: 0, seconds };
  }

  // Free flight carries on from exactly what is on screen.
  detach() {
    const d = new THREE.Vector3();
    this.camera.getWorldDirection(d);
    this.pos.copy(this.camera.position);
    this.yaw = Math.atan2(-d.z, d.x);
    this.pitch = Math.asin(clamp(d.y, -1, 1));
    this.vel.set(0, 0, 0);
    this.tween = null;
    this.mode = 'fly';
  }

  setMode(mode) {
    if (mode === this.mode) return;
    if (mode === 'fly') { this.detach(); return; }
    if (mode === 'orbit') {
      this.detach();
      const o = this.orbit, d = direction(this.yaw, this.pitch), floor = this.groundAt(this.pos.x, this.pos.z);
      const reach = d.y < -0.05 ? Math.min(420, (this.pos.y - floor) / -d.y) : 140;
      o.at.copy(this.pos).addScaledVector(d, reach);
      o.at.y = this.groundAt(o.at.x, o.at.z);
      o.yaw = o.yawTo = Math.atan2(-(this.pos.z - o.at.z), this.pos.x - o.at.x);
      o.pitch = o.pitchTo = clamp(-this.pitch, ...PITCH.orbit);
      o.dist = o.distTo = clamp(this.pos.distanceTo(o.at), 10, 700);
      o.to.copy(o.at);
    }
    if (mode === 'chase' || mode === 'pov') Object.assign(this.follow, { turn: 0, tilt: mode === 'chase' ? 0.24 : 0, zoom: 1, zoomTo: 1, fresh: true });
    this.glide(0.45);
    this.mode = mode;
  }

  // Half a second to a stored view: {eye, target} in three.js axes.
  goTo(eye, target, seconds = 0.5) {
    this.glide(seconds);
    const d = target.clone().sub(eye).normalize();
    this.mode = 'fly';
    this.pos.copy(eye);
    this.vel.set(0, 0, 0);
    this.yaw = Math.atan2(-d.z, d.x);
    this.pitch = Math.asin(clamp(d.y, -1, 1));
    if (!seconds) { this.tween = null; this.camera.position.copy(eye); this.camera.lookAt(target); }
  }

  look(dx, dy) {                              // pixels
    const k = 0.0028;
    if (this.mode === 'fly') {
      this.yaw = wrap(this.yaw - dx * k);
      this.pitch = clamp(this.pitch - dy * k, ...PITCH.fly);
    } else if (this.mode === 'orbit') {
      this.orbit.yawTo -= dx * k * 1.6;
      this.orbit.pitchTo = clamp(this.orbit.pitchTo + dy * k * 1.3, ...PITCH.orbit);
    } else {
      this.follow.turn = wrap(this.follow.turn - dx * k);
      this.follow.tilt = clamp(this.follow.tilt + (this.mode === 'chase' ? dy : -dy) * k, this.mode === 'chase' ? 0.03 : -0.9, this.mode === 'chase' ? 1.4 : 0.9);
    }
  }

  // Orbit: the point of the ground plane at a place on the screen (-1 to 1 both
  // ways), as seen from where the camera is heading for, not from where it is now.
  under(point) {
    const o = this.orbit, back = direction(o.yawTo, o.pitchTo), right = new THREE.Vector3(-Math.sin(o.yawTo), 0, -Math.cos(o.yawTo));
    const up = back.clone().cross(right), k = Math.tan(this.camera.fov * RAD / 2);
    const ray = back.clone().negate().addScaledVector(right, point.x * k * this.camera.aspect).addScaledVector(up, point.y * k);
    if (ray.y > -0.03 * ray.length()) return null;                           // at or near the horizon
    const eye = o.to.clone().addScaledVector(back, o.distTo);
    return eye.addScaledVector(ray, (eye.y - o.to.y) / -ray.y);
  }
  // Orbit only: the ground follows the cursor from one place on the screen to another.
  pan(from, to) {
    const a = this.under(from), b = this.under(to);
    if (a && b) this.orbit.to.add(a.sub(b).setY(0));
  }

  // steps > 0 is towards the screen. `point`: where on the screen the cursor is.
  wheel(steps, point) {
    if (this.mode === 'fly') this.speed = clamp(this.speed * 1.16 ** steps, SPEED.min, SPEED.max);
    else if (this.mode === 'orbit') {
      const o = this.orbit, before = o.distTo, at = point && this.under(point);
      o.distTo = clamp(before * 0.86 ** steps, 8, 700);
      // Keep the thing under the cursor under the cursor.
      if (at) o.to.lerp(at.setY(o.to.y), 1 - o.distTo / before);
    } else this.follow.zoomTo = clamp(this.follow.zoomTo * 0.88 ** steps, 0.45, 5);
  }

  // `held`: names of held keys. `ride`: {x, y, z, yaw, cls, length, height, roll, pitch} of the followed vehicle.
  // Returns false when there was nothing to follow and the camera let go.
  update(dt, held, ride) {
    const fast = held.has('turbo') ? SPEED.turbo : 1, axis = (a, b) => (held.has(a) ? 1 : 0) - (held.has(b) ? 1 : 0);
    const go = axis('forward', 'back'), side = axis('right', 'left'), lift = axis('up', 'down');
    let kept = true;
    if (this.mode === 'chase' || this.mode === 'pov') {
      if (!ride) { this.detach(); kept = false; } else if (go || side || lift) this.detach();
    }
    const cam = this.camera;
    const want = { p: new THREE.Vector3(), q: new THREE.Quaternion() };
    const aim = (p, d) => want.q.setFromRotationMatrix(new THREE.Matrix4().lookAt(p, p.clone().add(d), new THREE.Vector3(0, 1, 0)));

    if (this.mode === 'fly') {
      const d = direction(this.yaw, this.pitch), right = new THREE.Vector3(Math.sin(this.yaw), 0, Math.cos(this.yaw));
      const push = d.clone().multiplyScalar(go).addScaledVector(right, side).add(new THREE.Vector3(0, lift, 0));
      if (push.lengthSq() > 1) push.normalize();
      push.multiplyScalar(this.speed * fast);
      // Exact solution of a first-order lag, so the feel does not depend on the frame rate.
      const k = push.lengthSq() ? 7 : 9, f = Math.exp(-k * dt);
      this.pos.addScaledVector(push, dt).addScaledVector(this.vel.clone().sub(push), (1 - f) / k);
      this.vel.sub(push).multiplyScalar(f).add(push);
      const low = this.groundAt(this.pos.x, this.pos.z) + EYE;
      if (this.pos.y < low) { this.pos.y = low; this.vel.y = Math.max(0, this.vel.y); }
      this.pos.x = clamp(this.pos.x, -2000, 2000); this.pos.z = clamp(this.pos.z, -2000, 2000); this.pos.y = Math.min(this.pos.y, 900);
      want.p.copy(this.pos);
      aim(want.p, d);
    } else if (this.mode === 'orbit') {
      const o = this.orbit, f = 1 - Math.exp(-11 * dt), rate = o.dist * 0.75 * fast * dt, c = Math.cos(o.yaw), s = Math.sin(o.yaw);
      o.to.x += (-c * go - s * side) * rate;
      o.to.z += (s * go - c * side) * rate;
      if (lift) o.distTo = clamp(o.distTo * (1 + lift * 1.2 * dt * fast), 8, 700);
      o.to.y = this.groundAt(o.to.x, o.to.z);
      o.at.lerp(o.to, f);
      o.dist += (o.distTo - o.dist) * f;
      o.yaw += (o.yawTo - o.yaw) * f;
      o.pitch += (o.pitchTo - o.pitch) * f;
      const back = direction(o.yaw, o.pitch);
      want.p.copy(o.at).addScaledVector(back, o.dist);
      want.p.y = Math.max(want.p.y, this.groundAt(want.p.x, want.p.z) + EYE);
      aim(want.p, o.at.clone().sub(want.p).normalize());
    } else {
      const g = this.follow, base = new THREE.Vector3(ride.x, ride.z, -ride.y);
      if (g.fresh) { g.yaw = ride.yaw; g.fresh = false; }
      g.zoom += (g.zoomTo - g.zoom) * (1 - Math.exp(-10 * dt));
      if (this.mode === 'chase') {
        g.yaw += wrap(ride.yaw - g.yaw) * (1 - Math.exp(-3.2 * dt));
        const look = base.clone().add(new THREE.Vector3(0, ride.height * 0.8, 0)), back = direction(g.yaw + g.turn + Math.PI, g.tilt);
        want.p.copy(look).addScaledVector(back, (4.5 + ride.length * 1.15) * g.zoom);
        want.p.y = Math.max(want.p.y, this.groundAt(want.p.x, want.p.z) + EYE);
        aim(want.p, look.sub(want.p).normalize());
      } else {
        const [fwd, up] = SEAT[ride.cls], lean = ride.cls === 0 ? ride.roll : 0;
        want.p.copy(base).add(new THREE.Vector3(Math.cos(ride.yaw) * fwd + Math.sin(ride.yaw) * Math.sin(lean) * up, up * Math.cos(lean), -Math.sin(ride.yaw) * fwd + Math.cos(ride.yaw) * Math.sin(lean) * up));
        want.p.y = Math.max(want.p.y, this.groundAt(want.p.x, want.p.z) + 1.2);
        aim(want.p, direction(ride.yaw + g.turn, ride.pitch * 0.6 + g.tilt));
        if (lean) want.q.multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), -lean * 0.6));
      }
    }
    if (this.tween) {
      const t = this.tween;
      t.t = Math.min(1, t.t + dt / t.seconds);
      const k = ease(t.t);
      cam.position.lerpVectors(t.p, want.p, k);
      cam.quaternion.slerpQuaternions(t.q, want.q, k);
      if (t.t >= 1) this.tween = null;
    } else {
      cam.position.copy(want.p);
      cam.quaternion.copy(want.q);
    }
    cam.updateMatrixWorld();
    return kept;
  }

  // Middle of the interesting ground and how much of it to light with shadows.
  focus() {
    const cam = this.camera, d = new THREE.Vector3();
    cam.getWorldDirection(d);
    const h = cam.position.y - this.groundAt(cam.position.x, cam.position.z);
    const far = clamp(d.y < -0.05 ? h / -d.y : 90, 20, 45 + h * 2.2);
    const at = cam.position.clone().addScaledVector(d, far * 0.85);
    at.y = 0;
    return { at, reach: clamp(38 + h * 1.35, 50, 330) };
  }
}
