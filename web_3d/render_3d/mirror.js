// Wet roads: the scene drawn once more as seen from below the ground, at half
// size, for the asphalt to look up. Costs nothing while it is dry.
import * as THREE from '../vendor/three/three.module.js';
import { ground } from './surfaces.js';

export class Mirror {
  constructor() {
    this.target = new THREE.WebGLRenderTarget(4, 4, { type: THREE.HalfFloatType });
    this.camera = new THREE.PerspectiveCamera();
    this.camera.matrixAutoUpdate = false;
  }

  // `hidden`: objects that must not show up in puddles.
  render(renderer, scene, camera, height, hidden) {
    const size = renderer.getDrawingBufferSize(new THREE.Vector2()), { target, camera: c } = this;
    ground.uScreen.value.copy(size);
    const w = Math.max(4, Math.round(size.x * 0.5)), h = Math.max(4, Math.round(size.y * 0.5));
    if (target.width !== w || target.height !== h) target.setSize(w, h);
    // Reflect the camera in the ground, then flip it left to right so it stays a
    // proper rotation. The asphalt undoes the flip when it looks the picture up.
    const flip = new THREE.Matrix4().makeScale(1, -1, 1).setPosition(0, 2 * height, 0);
    c.matrix.copy(flip).multiply(camera.matrixWorld).multiply(new THREE.Matrix4().makeScale(-1, 1, 1));
    c.matrixWorldNeedsUpdate = true;
    c.updateMatrixWorld(true);
    c.projectionMatrix.copy(camera.projectionMatrix);
    c.projectionMatrixInverse.copy(camera.projectionMatrixInverse);
    const shown = hidden.map((o) => o.visible), auto = renderer.shadowMap.autoUpdate;
    hidden.forEach((o) => { o.visible = false; });
    renderer.shadowMap.autoUpdate = false;
    ground.uMirrorOn.value = 0;
    ground.uMirror.value = null;
    renderer.setRenderTarget(target);
    renderer.clear();
    renderer.render(scene, c);
    renderer.setRenderTarget(null);
    renderer.shadowMap.autoUpdate = auto;
    hidden.forEach((o, i) => { o.visible = shown[i]; });
    ground.uMirror.value = target.texture;
    ground.uMirrorOn.value = 1;
  }
  off() { ground.uMirrorOn.value = 0; }
}
