// Renders the round that autoware_soak_scene prints: a picture of each camera for each beat, sent to render.py as a JPEG.
import * as THREE from 'three';
import {bus, car, cyclist, person, truck} from './actors.js';
import {hash} from './kit.js';
import {ground, houses, pole, sky, trees} from './town.js';

const OVERSAMPLING = 2;  // the pixels rendered for one of a picture, in each direction
const every = Number(new URLSearchParams(location.search).get('every') ?? 1);
const city = await (await fetch('/scene.json')).json();
const {cameras: [{width, height, focal, k1, k2}]} = city;  // alike in all cameras, but for the mount

const renderer = new THREE.WebGLRenderer({preserveDrawingBuffer: true, powerPreference: 'high-performance'});
renderer.setPixelRatio(1);
renderer.setSize(width, height, false);
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.12;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;

// The light

const scene = new THREE.Scene();
scene.fog = new THREE.Fog(0xc6d2dd, 70, 420);
const sun = new THREE.Vector3(0.55, -0.42, 0.72).normalize();
const dome = sky(sun);
const around = new THREE.Scene();
around.add(sky(sun));
scene.environment = new THREE.PMREMGenerator(renderer).fromScene(around, 0.01, 1, 2000).texture;
scene.environmentIntensity = 0.75;
const light = new THREE.DirectionalLight(0xfff0da, 3.1);
light.castShadow = true;
light.shadow.mapSize.set(8192, 8192);
Object.assign(light.shadow.camera, {left: -62, right: 62, top: 62, bottom: -62, near: 1, far: 260});
Object.assign(light.shadow, {bias: -0.0002, normalBias: 0.03, radius: 2.5});
scene.add(dome, light, light.target);

// The city. The number of a thing is the seed of its looks.

const things = city.things.map((thing, seed) => ({...thing, seed}));
const fixtures = things.filter(({kind}) => kind === 'fixture');
const isHouse = ({length, width, height}) => height > 5 && Math.min(length, width) > 3.5;
const floor = ground(city);

/// Houses behind the houses, so that no gap shows an empty horizon.
function backdrop() {
  const {x, y, width: wide, height: deep} = floor.area;
  const made = [];
  for (let i = 0; i < 900; ++i) {
    const at = [x + wide * hash(i + 11), y + deep * hash(i + 5011), 0, Math.PI / 2 * Math.floor(4 * hash(i + 31))];
    if (floor.toRoad(...at) > 40 && floor.toStreet(...at) > 24 && made.every(other => Math.hypot(other.at[0] - at[0], other.at[1] - at[1]) > 24)) {
      made.push({length: 12 + 8 * hash(i + 71), width: 11, height: 8 + 12 * hash(i + 91), at, seed: things.length + i});
    }
  }
  return made;
}

scene.add(floor.object, houses([...fixtures.filter(isHouse), ...backdrop()]), trees(things.filter(({kind}) => kind === 'tree')),
          ...fixtures.filter(thing => !isHouse(thing)).map(pole));

// a soft shadow where a thing meets the ground
const blot = new THREE.DataTexture(Uint8Array.from({length: 64 * 64 * 4}, (_, i) => {
  const x = Math.abs((i >> 2) % 64 - 31.5) / 31.5;
  const y = Math.abs((i >> 8) - 31.5) / 31.5;
  return i % 4 < 3 ? 0 : 255 * Math.max(0, 1 - Math.pow(x ** 4 + y ** 4, 0.25)) ** 0.8;
}), 64, 64);
blot.magFilter = THREE.LinearFilter;
blot.needsUpdate = true;
const shade = new THREE.MeshBasicMaterial({map: blot, transparent: true, opacity: 0.8, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -6, polygonOffsetUnits: -6});

const MAKERS = {
  car: ({length, width: wide, height: high, seed}) => car(length, wide, high, seed),
  truck: ({length, width: wide, height: high, seed}) => truck(length, wide, high, seed),
  bus: ({length, width: wide, height: high}) => bus(length, wide, high),
  bicycle: ({length, height: high, seed}) => cyclist(length, high, seed),
  person: ({height: high, seed}) => person(high, seed),
};
for (const thing of things) {
  if (MAKERS[thing.kind]) {
    const under = new THREE.Mesh(new THREE.PlaneGeometry(1.12 * thing.length, 1.25 * thing.width), shade);
    under.position.z = 0.025;
    thing.body = MAKERS[thing.kind](thing);
    thing.object = new THREE.Group();
    thing.object.add(thing.body, under);
    if (thing.at) {
      thing.object.position.set(...thing.at);
      thing.object.rotation.z = thing.at[3];
    }
    scene.add(thing.object);
  }
}

// The cameras: a wider pinhole picture is rendered first, and the second pass takes from it what the lens shows at each pixel

const corner = Math.hypot(width, height) / 2 / focal;
let straight = corner;  // where the ray of a corner is without the distortion
for (let i = 0; i < 50; ++i) {
  straight = corner / (1 + straight ** 2 * (k1 + k2 * straight ** 2));
}
const wider = 1.01 * Math.max(1, straight / corner);
const eye = new THREE.PerspectiveCamera(2 * Math.atan(wider * height / 2 / focal) * 180 / Math.PI, width / height, 0.1, 1200);
const target = new THREE.WebGLRenderTarget(Math.round(OVERSAMPLING * wider * width), Math.round(OVERSAMPLING * wider * height), {type: THREE.HalfFloatType, samples: 4});
const lens = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), new THREE.ShaderMaterial({
  uniforms: {picture: {value: target.texture}, size: {value: new THREE.Vector2(width, height)}, focal: {value: focal}, k: {value: new THREE.Vector2(k1, k2)}, wider: {value: wider}},
  vertexShader: 'void main() { gl_Position = vec4(position.xy, 0.0, 1.0); }',
  fragmentShader: `
    uniform sampler2D picture;
    uniform vec2 size, k;
    uniform float focal, wider;
    vec3 seen(vec2 pixel) {
      vec2 bent = (pixel - size / 2.0) / focal;
      vec2 ray = bent;
      for (int i = 0; i < 12; ++i) {
        float squared = dot(ray, ray);
        ray = bent / (1.0 + squared * (k.x + squared * k.y));
      }
      return toneMapping(texture2D(picture, ray * focal / (wider * size) + 0.5).rgb);
    }
    void main() {
      vec2 at = gl_FragCoord.xy;
      vec3 sum = seen(at + vec2(-0.25, -0.25)) + seen(at + vec2(0.25, -0.25)) + seen(at + vec2(-0.25, 0.25)) + seen(at + vec2(0.25, 0.25));
      gl_FragColor = vec4(sum / 4.0, 1.0);
      #include <colorspace_fragment>
    }`,
}));
lens.frustumCulled = false;
const FORWARD = new THREE.Matrix4().makeBasis(new THREE.Vector3(0, -1, 0), new THREE.Vector3(0, 0, 1), new THREE.Vector3(-1, 0, 0));  // it looks along x
const mounts = city.cameras.map(({at, yaw}) => new THREE.Matrix4().makeRotationZ(yaw).setPosition(...at).multiply(FORWARD));
const vehicle = new THREE.Matrix4();

function show({time, ego: [x, y, z, heading, pitch, roll], moving}) {
  for (const {at, object} of things) {
    if (object && !at) object.visible = false;
  }
  for (const [i, at_x, at_y, at_z, towards, speed] of moving) {
    const {kind, object, body, seed} = things[i];
    const phase = 2 * Math.PI * hash(seed) + 4.4 * speed * time;
    object.visible = true;
    object.position.set(at_x, at_y, at_z);
    object.rotation.z = towards;
    if (kind === 'person') body.userData.walk(phase, speed > 0.2);
    if (kind === 'bicycle') body.userData.ride(phase);
  }
  vehicle.makeRotationFromEuler(new THREE.Euler(roll, pitch, heading, 'ZYX')).setPosition(x, y, z);
  light.target.position.set(x + 22 * Math.cos(heading), y + 22 * Math.sin(heading), z);
  light.position.copy(light.target.position).addScaledVector(sun, 130);
  dome.position.set(x, y, 0);
}

function take(mount) {
  new THREE.Matrix4().multiplyMatrices(vehicle, mount).decompose(eye.position, eye.quaternion, eye.scale);
  renderer.setRenderTarget(target);
  renderer.render(scene, eye);
  renderer.setRenderTarget(null);
  renderer.render(lens, eye);
  return new Promise(done => renderer.domElement.toBlob(done, 'image/jpeg', city.jpeg_quality / 100));
}

async function send(path, body) {
  const answer = await fetch(path, {method: 'POST', body});
  if (!answer.ok) {
    throw new Error(`${path}: ${answer.status}`);
  }
}

for (let beat = 0; beat < city.beats.length; beat += every) {
  show(city.beats[beat]);
  const pictures = mounts.map(take);  // all are rendered when this returns, and are encoded side by side
  await Promise.all(pictures.map(async (picture, i) => send(`/picture/${city.cameras[i].name}_${String(beat).padStart(5, '0')}.jpg`, await picture)));
}
await send('/done', '');
