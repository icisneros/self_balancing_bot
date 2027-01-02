import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";

const deck = new THREE.Vector3(0, 0, .077);
const axle = new THREE.Vector3(0, 1, 0);
const up = new THREE.Vector3(0, 0, 1);
const views = {
  orbit: [.40, -.47, .29],
  front: [.56, 0, .14],
  side: [0, -.56, .14],
};

export function createScene(container, message) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
  renderer.setClearColor(0x141d2a);
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.17;
  container.append(renderer.domElement);

  const stage = new THREE.Scene();
  stage.fog = new THREE.Fog(0x141d2a, .75, 1.45);
  const camera = new THREE.PerspectiveCamera(34, 1, .01, 4);
  camera.up.copy(up);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.minDistance = .22;
  controls.maxDistance = 1.35;
  controls.enableDamping = true;
  controls.enablePan = false;
  controls.target.copy(deck);

  function view(name) {
    camera.position.set(...views[name]);
    controls.target.copy(deck);
    controls.update();
  }
  view("orbit");
  const resize = new ResizeObserver(() => {
    const { clientWidth, clientHeight } = container;
    if (!clientWidth || !clientHeight) return;
    renderer.setSize(clientWidth, clientHeight, false);
    camera.aspect = clientWidth / clientHeight;
    camera.updateProjectionMatrix();
  });
  resize.observe(container);

  stage.add(new THREE.HemisphereLight(0xe6f3ff, 0x829bb8, 2.0));
  const key = new THREE.DirectionalLight(0xfff2d8, 2.6);
  key.position.set(.3, -.35, .6);
  stage.add(key);
  const rim = new THREE.DirectionalLight(0xa0ccff, 1.7);
  rim.position.set(-.3, .45, .36);
  stage.add(rim);
  const grid = new THREE.GridHelper(1.1, 44, 0x455b70, 0x263748);
  grid.rotation.x = Math.PI / 2;
  grid.position.z = -.036;
  stage.add(grid);

  const circle = new THREE.Mesh(new THREE.CircleGeometry(.135, 80),
    new THREE.MeshBasicMaterial({ color: 0x1c2b3b, transparent: true, opacity: .7 }));
  circle.position.z = -.0365;
  stage.add(circle);
  const ring = new THREE.Mesh(new THREE.RingGeometry(.1345, .135, 100),
    new THREE.MeshBasicMaterial({ color: 0x577083 }));
  ring.position.z = -.0359;
  stage.add(ring);

  const rig = new THREE.Group();
  stage.add(rig);
  const axes = new THREE.Group();
  for (const [direction, color] of [
    [[1, 0, 0], 0xff8d81], [[0, 1, 0], 0xd2e88b], [[0, 0, 1], 0x92c4ff],
  ]) {
    const arrow = new THREE.ArrowHelper(new THREE.Vector3(...direction), new THREE.Vector3(0, 0, .012),
      direction[2] ? .23 : .135, color, .012, .008);
    axes.add(arrow);
  }
  rig.add(axes);
  axes.visible = false;

  const wheelMaterial = new THREE.MeshBasicMaterial({ color: 0xe7f2a7 });
  const destination = new THREE.Quaternion();
  let wheels = [];
  let loaded = false;
  const angles = [0, 0];
  const targets = [0, 0];
  new GLTFLoader().load("/assembly.glb", ({ scene }) => {
    const chassis = scene.getObjectByName("Chassis");
    wheels = ["Left", "Right"].map(side => scene.getObjectByName(side + "WheelPivot"));
    if (!chassis || wheels.some(wheel => !wheel)) {
      message.textContent = "CAD export is missing wheel pivots. Regenerate the assembly.";
      return;
    }
    scene.traverse(obj => {
      if (obj.isMesh && !obj.geometry.hasAttribute("normal")) obj.geometry.computeVertexNormals();
    });
    for (const wheel of wheels) {
      // A virtual paint mark on the outer side makes rotation visible even at low speeds.
      const marker = new THREE.Mesh(new THREE.BoxGeometry(.009, .0007, .002), wheelMaterial);
      const bounds = new THREE.Box3().setFromObject(wheel);
      const outside = wheel.position.y > 0 ? bounds.max.y : bounds.min.y;
      marker.position.set(.027, outside - wheel.position.y + Math.sign(wheel.position.y)*.0006, .001);
      wheel.add(marker);
    }
    rig.add(scene);
    loaded = true;
    axes.visible = document.getElementById("axes").getAttribute("aria-pressed") === "true";
    message.hidden = true;
  }, undefined, () => {
    message.textContent = "Could not load the CAD export. Run export_cad.sh and reload.";
  });

  let clock = performance.now();
  renderer.setAnimationLoop(now => {
    const smoothing = 1 - Math.exp(-Math.min((now - clock) / 1000, .1) * 30);
    clock = now;
    controls.update();
    rig.quaternion.slerp(destination, smoothing);
    for (let i = 0; i < wheels.length && loaded; i++) {
      angles[i] += (targets[i] - angles[i])*smoothing;
      wheels[i].quaternion.setFromAxisAngle(axle, angles[i] % (2*Math.PI));
    }
    renderer.render(stage, camera);
  });

  return {
    view,
    axes(visible) { axes.visible = visible && loaded; },
    pose(q) { destination.fromArray(q).normalize(); },
    wheels(turns, snap = false) {
      for (let i = 0; i < 2; i++) {
        targets[i] = turns[i] * 2*Math.PI;
        if (snap) angles[i] = targets[i];
      }
    },
  };
}
