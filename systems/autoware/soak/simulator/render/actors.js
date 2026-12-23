// What moves in the city: cars, buses, trucks, people and cyclists. Each is a group that stands on z = 0 round its middle and looks along x, with the
// size that the scene gives it.
import * as THREE from 'three';
import {ball, bar, body, box, dice, drawn, matt, mesh, pick, ramp, ring, smooth} from './kit.js';

const paint = (color, metalness = 0.35) => new THREE.MeshPhysicalMaterial({color, metalness, roughness: 0.38, clearcoat: 1, clearcoatRoughness: 0.04});
const glass = new THREE.MeshPhysicalMaterial({color: 0x0c1216, roughness: 0.04, metalness: 0.1, clearcoat: 1, envMapIntensity: 1.2});
const headlight = new THREE.MeshPhysicalMaterial({color: 0xf4f8ff, roughness: 0.08, clearcoat: 1, emissive: 0xdfe8ff, emissiveIntensity: 0.35});
const taillight = new THREE.MeshPhysicalMaterial({color: 0xb00c0c, roughness: 0.15, clearcoat: 1, emissive: 0xc01010, emissiveIntensity: 0.45});
const black = matt(0x111214, 0.6);
const rubber = matt(0x17181a, 0.92);
const rim = matt(0xb9bdc2, 0.3, {metalness: 0.85});
const chrome = matt(0xdfe3e6, 0.15, {metalness: 1});
const steel = matt(0x6f757a, 0.5, {metalness: 0.5});
const plate = matt(0xf2f2ee, 0.5);

const COATS = [0x9c1c1c, 0x1f4f8f, 0xe6e7e8, 0x1b1c1f, 0x9a9da1, 0x5b6066, 0x2f4a38, 0xc8cacc, 0x24344d, 0x7b2230];
const VAN_COATS = [0xf0f0ee, 0xe9eaec, 0x35537a, 0xb9bcc0];
const TRUCK_COATS = [0xd98a1e, 0x20508c, 0xe8e8e6, 0x2f6e45];
const LOADS = [0xf1f1ee, 0xdfe5ea, 0xe9e2d2];

function wheel(radius, width) {
  const group = new THREE.Group();
  group.add(mesh(new THREE.CylinderGeometry(radius, radius, width, 40), rubber));
  for (const side of [-1, 1]) {
    const y = side * width / 2;
    group.add(mesh(new THREE.CylinderGeometry(0.66 * radius, 0.66 * radius, 0.01, 32), black, 0, y, 0), ring(0.64 * radius, 0.05 * radius, rim, 0, y, 0),
              mesh(new THREE.CylinderGeometry(0.14 * radius, 0.14 * radius, 0.03, 16), rim, 0, y, 0));
    for (let i = 0; i < 5; ++i) {
      const spoke = box(0.62 * radius, 0.02, 0.15 * radius, rim, 0, y + side * 0.01, 0);
      spoke.geometry.translate(0.31 * radius, 0, 0);
      spoke.rotation.y = i * 0.4 * Math.PI;
      group.add(spoke);
    }
  }
  return group;
}

/// Wheels at both sides of the places `along`, of which the outer faces are at +-half.
function addWheels(group, along, radius, half, width = 0.21) {
  for (const x of along) {
    for (const side of [-1, 1]) {
      const one = wheel(radius, width);
      one.position.set(x, side * (half - width / 2), radius);
      group.add(one);
    }
  }
}

/// True in the arch of one of the wheels.
const inArch = (along, radius, x, z, gap) => along.some(at => Math.hypot(x - at, z - radius) < radius + gap);

/// A car, or a van when it is higher than 2 m.
export function car(length, width, height, seed) {
  const random = dice(seed);
  const van = height > 2;
  const suv = !van && height > 1.6;
  const saloon = !van && !suv && random() < 0.5;
  const coat = paint(pick(van ? VAN_COATS : COATS, random()));
  const half = width / 2 - 0.02;
  const belt = (van ? 0.5 : 0.62) * height;   // the lower edge of the windows
  const bonnet = (van ? 0.44 : 0.5) * height;  // its front edge
  const floor = suv ? 0.27 : 0.2;
  const radius = van ? 0.34 : suv ? 0.35 : 0.315;
  const axles = [0.3 * length, -0.29 * length];
  // the windows, from the front and from the back, at the belt and at the roof: parts of half the length
  const [front, front_top] = van ? [0.78, 0.46] : [0.44, 0.1];
  const [back, back_top] = saloon ? [-0.76, -0.42] : [-0.97, van ? -0.95 : -0.72];
  const group = new THREE.Group();

  group.add(body({
    length, corner: 5, end: 9, materials: [coat, black, headlight, taillight],
    shape: u => ({
      half: half * (1 - 0.1 * smooth(ramp(0.55, 1, Math.abs(u)))),
      low: floor + 0.1 * smooth(ramp(0.8, 1, Math.abs(u))),
      high: u > front ? belt + (bonnet - belt) * smooth(ramp(front, 1, u)) : u < back ? belt - 0.05 * height * ramp(-back, 1, -u) : belt,
    }),
    look: (x, y, z, u) => {
      const side = Math.abs(y) / half;
      if (side > 0.75 && inArch(axles, radius, x, z, 0.055)) return 1;
      if (u > 0.86 && side > 0.5 && z > bonnet - 0.24 && z < bonnet - 0.08) return 2;
      if (u > 0.94 && side < 0.46 && z > bonnet - 0.27 && z < bonnet - 0.1) return 1;  // the grille
      if (u < -0.9 && side > 0.58 && z > belt - 0.3 && z < belt - 0.1) return 3;
      return z < floor + 0.1 || (u > 0.93 && side < 0.7 && z < floor + 0.2) ? 1 : 0;
    },
  }));

  const middle = (front + back) / 2;
  const lean = van ? 0.08 : 0.2;  // the sides lean in towards the roof
  const inwards = z => 1 - lean * Math.max(0, (z - belt) / (height - belt));
  const cabin = body({
    length: (front - back) * length / 2, corner: 7, end: 60, materials: [coat, glass, black], narrow: inwards,
    shape: v => {
      const u = middle + v * (front - back) / 2;
      return {half: 0.95 * half, low: belt - 0.2, high: Math.max(belt - 0.1, belt - 0.05 + (height - belt + 0.05) * Math.min(ramp(0, front - front_top, front - u), ramp(0, back_top - back, u - back)))};
    },
    look: (x, y, z) => {
      const u = middle + 2 * x / length;
      const up = (z - belt) / (height - belt);
      const edge = 0.95 * half * inwards(z);
      if (z < belt + 0.02 || (z > height - 0.06 && u < front_top + 0.02 && u > back_top - 0.02)) return 0;
      if (Math.abs(y) > edge - 0.035) {  // a side: the pillars, the roof, and no windows in the load of a van
        const pillar = front - up * (front - front_top) - u < 0.06 || u - back - up * (back_top - back) < (saloon ? 0.08 : 0.12);
        return pillar || up > 0.9 || (van && u < 0.22) ? 0 : Math.abs(u + 0.13) < 0.022 ? 2 : 1;
      }
      return Math.abs(y) > edge - 0.09 ? 0 : 1;
    },
  });
  cabin.position.x = middle * length / 2;
  group.add(cabin);

  addWheels(group, axles, radius, width / 2 - 0.01);
  for (const side of [-1, 1]) {
    group.add(ball(0.09, 0.1, 0.07, coat, front * length / 2 - (van ? 0.25 : 0.41), side * (width / 2 + 0.03), belt + 0.1));  // the mirrors
    for (const x of van ? [0.225 * length] : [0.02 * length, -0.2 * length]) {
      group.add(box(0.17, 0.03, 0.025, chrome, x, side * half, belt - 0.13));
    }
    for (const x of van ? [0.11 * length, 0.36 * length] : [0.2 * length, -0.065 * length, -0.28 * length]) {
      group.add(box(0.012, 0.01, belt - floor - 0.22, black, x, side * half, (belt + floor) / 2 + 0.02));  // the gaps of the doors
    }
  }
  group.add(box(0.02, 0.5, 0.11, plate, length / 2 - 0.004, 0, 0.42), box(0.02, 0.5, 0.11, plate, -length / 2 + 0.004, 0, 0.56));
  return group;
}

export function bus(length, width, height) {
  const coat = paint(0xc0301c, 0.05);
  const white = paint(0xf0efe9, 0);
  const half = width / 2 - 0.03;
  const radius = 0.48;
  const axles = [0.3 * length, -0.26 * length];
  const group = new THREE.Group();
  group.add(body({
    length, corner: 11, end: 34, steps: 260, around: 120, materials: [coat, glass, black, headlight, taillight, white],
    shape: () => ({half, low: 0.28, high: height - 0.08}),
    look: (x, y, z, u) => {
      const side = Math.abs(y) / half;
      const up = z / height;
      if (side > 0.8 && inArch(axles, radius, x, z, 0.07)) return 2;
      if (u > 0.985) {
        if (up > 0.84 && up < 0.93 && side < 0.75) return 2;  // behind the sign
        if (up > 0.36 && up < 0.82 && side < 0.93) return 1;
        return up > 0.2 && up < 0.27 && side > 0.62 ? 3 : up < 0.15 ? 2 : 0;
      }
      if (u < -0.985) {
        if (up > 0.5 && up < 0.8 && side < 0.8) return 1;
        return up > 0.22 && up < 0.36 && side > 0.78 ? 4 : up < 0.15 ? 2 : 0;
      }
      if (side > 0.97) {
        const door = [0.42 * length, 0.02 * length].find(at => y < 0 && Math.abs(x - at) < 0.62);
        if (door !== undefined && up > 0.13 && up < 0.84) return Math.abs(x - door) < 0.03 ? 2 : 1;
        if (up > 0.44 && up < 0.84) return ((x + length) / 1.42) % 1 < 0.055 ? 2 : 1;
        if (up > 0.37 && up < 0.4) return 5;
      }
      return up < 0.13 ? 2 : up > 0.9 ? 5 : 0;
    },
  }));
  addWheels(group, axles, radius, width / 2 - 0.02, 0.28);
  const text = drawn(512, 96, (pen, w, h) => {
    pen.fillStyle = '#0a0a0a';
    pen.fillRect(0, 0, w, h);
    pen.fillStyle = '#ffb020';
    pen.font = 'bold 64px sans-serif';
    pen.fillText('17  Centrum', 40, 70);
  });
  const sign = mesh(new THREE.PlaneGeometry(1.7, 0.26), new THREE.MeshBasicMaterial({map: text}), length / 2 + 0.004, 0, 0.885 * height);
  sign.rotation.set(Math.PI / 2, Math.PI / 2, 0);
  group.add(sign, box(3, 1.6, 0.16, white, -0.1 * length, 0, height - 0.04), box(0.02, 0.5, 0.12, plate, -length / 2 - 0.004, 0, 0.62));
  for (const side of [-1, 1]) {
    group.add(box(0.1, 0.18, 0.32, black, length / 2 + 0.12, side * (half + 0.05), 0.7 * height));
  }
  return group;
}

/// The cab in the front quarter, and the load behind it.
export function truck(length, width, height, seed) {
  const random = dice(seed);
  const coat = paint(pick(TRUCK_COATS, random()), 0.1);
  const load = matt(pick(LOADS, random()), 0.55);
  const half = width / 2 - 0.04;
  const top = 0.85 * height;
  const radius = 0.46;
  const bed = 0.98;
  const group = new THREE.Group();
  const cab = body({
    length: 0.25 * length, corner: 8, end: 14, materials: [coat, glass, black, headlight],
    shape: () => ({half, low: 0.4, high: top}),
    narrow: z => 1 - 0.06 * ramp(1.3, top, z),
    look: (x, y, z, u) => {
      const side = Math.abs(y) / half;
      const up = z / top;
      if (side > 0.8 && inArch([0], radius, x, z, 0.09)) return 2;
      if (u > 0.9) {
        if (up > 0.52 && up < 0.88 && side < 0.9) return 1;
        if (up > 0.22 && up < 0.31 && side > 0.6) return 3;
        return (up > 0.24 && up < 0.45 && side < 0.6) || up < 0.2 ? 2 : 0;
      }
      return side > 0.9 && up > 0.52 && up < 0.84 && u > -0.35 ? 1 : up < 0.22 ? 2 : 0;
    },
  });
  cab.position.x = 0.375 * length;
  const x = -0.15 * length;  // the middle of the load
  group.add(cab, box(0.7 * length, width - 0.04, height - bed, load, x, 0, (height + bed) / 2), box(0.94 * length, 0.9, 0.22, black, -0.03 * length, 0, 0.8));
  for (const side of [-1, 1]) {
    const y = side * (width / 2 - 0.01);
    group.add(box(0.7 * length, 0.03, 0.07, steel, x, y, 1.01), box(0.7 * length, 0.03, 0.05, steel, x, y, height - 0.03), box(0.55 * length, 0.012, 0.3, coat, x, y, 0.55 * height),
              box(0.06, 0.4, 0.13, taillight, -length / 2 + 0.03, side * 0.8, 0.82), box(0.12, 0.2, 0.45, black, 0.47 * length, side * (width / 2 + 0.12), 0.62 * top + 0.35),
              box(0.012, 0.02, height - 1.1, steel, -length / 2 - 0.004, side * 0.02, (height + bed) / 2));
  }
  group.add(box(0.02, 0.5, 0.12, plate, -length / 2 - 0.01, 0, 0.7), box(0.02, 0.5, 0.12, plate, length / 2 + 0.004, 0, 0.62));
  addWheels(group, [0.375 * length, -0.27 * length], radius, width / 2 - 0.02, 0.3);
  return group;
}

const SKINS = [0xe0b08c, 0xc98e68, 0x8d5a3b, 0xf0c8a8, 0x5e3a26];
const HAIR = [0x2a1c12, 0x4a3018, 0x15110e, 0x8a6a3a, 0x6b6b6b];
const TOPS = [0x2c4a7a, 0x8c2626, 0x34383d, 0x4f7042, 0xc99a2e, 0xd8d6cf, 0x6b4a80, 0x1d2430, 0xb5562c];
const TROUSERS = [0x27324a, 0x1c1d20, 0x5a5348, 0x3c4a63, 0x8a7d66];
const SHOES = [0x1a1a1a, 0xe8e8e8, 0x5a3a24];
const BAGS = [0x222831, 0x7a2f2f, 0x3b5a4a];
const HIPS = 0.92;  // [m] above the ground, of a person of 1.76 m

/// A person with joints. walk(phase, moving) puts them into a stride, ride(phase) onto a bicycle.
export function person(height, seed, rider = false) {
  const random = dice(seed);
  const skin = matt(pick(SKINS, random()), 0.65);
  const hair = matt(pick(HAIR, random()), 0.85);
  const top = matt(pick(TOPS, random()), 0.9);
  const trousers = matt(pick(TROUSERS, random()), 0.92);
  const shoes = matt(pick(SHOES, random()), 0.7);
  const group = new THREE.Group();
  const scaled = new THREE.Group();
  scaled.scale.setScalar(height / 1.76);
  group.add(scaled);
  const joint = (parent, x, y, z) => {
    const made = new THREE.Group();
    made.position.set(x, y, z);
    parent.add(made);
    return made;
  };

  const trunk = joint(scaled, 0, 0, HIPS);
  const chest = body({
    length: 0.62, corner: 2.6, end: 5, steps: 30, around: 28, materials: [top], look: () => 0,
    shape: u => ({half: 0.165 + (u < 0 ? 0.02 * u : 0.055 * Math.sin(2.1 * u)), low: -0.115, high: 0.125}),
  });
  chest.rotation.y = -Math.PI / 2;  // its length is up
  chest.position.z = 0.27;
  const cap = mesh(new THREE.SphereGeometry(1, 24, 14, 0, 2 * Math.PI, 0, 1.75), hair, 0.004, 0, 0.735);
  cap.scale.set(0.108, 0.124, 0.09);
  cap.rotation.set(Math.PI / 2, -0.45, 0, 'YXZ');
  trunk.add(chest, cap, ball(0.125, 0.165, 0.13, trousers, 0, 0, 0), bar([0, 0, 0.52], [0.012, 0, 0.62], 0.052, skin), ball(0.1, 0.08, 0.122, skin, 0.02, 0, 0.72),
            ball(0.022, 0.014, 0.02, skin, 0.118, 0, 0.71));
  if (random() < 0.4) {
    trunk.add(ball(0.06, 0.085, 0.16, hair, -0.065, 0, 0.62));
  }
  if (!rider && random() < 0.35) {
    trunk.add(ball(0.1, 0.145, 0.22, matt(pick(BAGS, random()), 0.85), -0.18, 0, 0.3));
  }
  const limbs = [0, Math.PI].map((behind, i) => {
    const side = 2 * i - 1;
    const hip = joint(trunk, 0, side * 0.088, -0.02);
    hip.add(bar([0, 0, 0], [0, 0, -0.42], 0.075, trousers));
    const knee = joint(hip, 0, 0, -0.43);
    knee.add(bar([0, 0, 0], [0, 0, -0.36], 0.054, trousers), ball(0.125, 0.045, 0.045, shoes, 0.05, 0, -0.425));
    const shoulder = joint(trunk, 0, side * 0.215, 0.49);
    shoulder.add(bar([0, 0, -0.01], [0, side * 0.03, -0.27], 0.05, top));
    const elbow = joint(shoulder, 0, side * 0.03, -0.28);
    elbow.add(bar([0, 0, 0], [0, 0, -0.22], 0.04, top), ball(0.035, 0.026, 0.05, skin, 0, 0, -0.29));
    return {behind, hip, knee, shoulder, elbow};
  });

  // A positive angle about y swings what hangs down to the back.
  group.userData.walk = (phase, moving) => {
    const stride = moving ? 1 : 0;
    trunk.position.z = HIPS - 0.03 * stride * Math.sin(phase) ** 2;
    trunk.rotation.y = 0.05 * stride;
    for (const {behind, hip, knee, shoulder, elbow} of limbs) {
      const at = phase + behind;
      hip.rotation.y = -0.03 - 0.46 * stride * Math.sin(at);
      knee.rotation.y = stride * (0.12 + 0.75 * Math.max(0, Math.cos(at)) ** 2);
      shoulder.rotation.y = 0.42 * stride * Math.sin(at) - 0.05 * (1 - stride);
      elbow.rotation.y = -0.3 - 0.25 * stride;
    }
  };
  group.userData.ride = phase => {
    trunk.position.set(-0.22, 0, 1.0);
    trunk.rotation.y = 0.5;
    for (const {behind, hip, knee, shoulder, elbow} of limbs) {
      hip.rotation.y = -1.45 + 0.35 * Math.sin(phase + behind);
      knee.rotation.y = 1.15 + 0.4 * Math.cos(phase + behind);
      shoulder.rotation.y = -1.45;
      elbow.rotation.y = -0.15;
    }
  };
  return group;
}

const FRAMES = [0xb01818, 0x1c5fae, 0x20242a, 0xe0e0dc];

/// A bicycle and its rider, who has ride(phase).
export function cyclist(length, height, seed) {
  const group = new THREE.Group();
  const frame = paint(pick(FRAMES, dice(seed + 5)()), 0.3);
  const radius = 0.34;
  const axle = length / 2 - radius;
  for (const x of [-axle, axle]) {
    group.add(ring(radius - 0.02, 0.02, rubber, x, 0, radius), ring(radius - 0.045, 0.008, rim, x, 0, radius));
    for (let i = 0; i < 9; ++i) {
      const along = (radius - 0.04) * Math.cos(i * Math.PI / 9);
      const up = (radius - 0.04) * Math.sin(i * Math.PI / 9);
      group.add(bar([x - along, 0, radius - up], [x + along, 0, radius + up], 0.0025, rim, 0.0025));
    }
  }
  const [seat, crank, head] = [[-0.2, 0, 0.9], [-0.05, 0, 0.3], [0.36, 0, 0.85]];
  for (const [a, b] of [[seat, crank], [seat, head], [crank, head], [crank, [-axle, 0, radius]], [seat, [-axle, 0, radius]], [head, [axle, 0, radius]]]) {
    group.add(bar(a, b, 0.018, frame));
  }
  group.add(bar(head, [0.35, 0, 1.0], 0.014, chrome), bar([0.35, -0.27, 1.02], [0.35, 0.27, 1.02], 0.013, black), ball(0.13, 0.07, 0.035, black, -0.22, 0, 0.96),
            bar([-0.05, -0.1, 0.3], [-0.05, 0.1, 0.3], 0.05, black));
  const rider = person(1.76, seed, true);
  group.add(rider);
  group.scale.setScalar(height / 1.82);
  group.userData.ride = rider.userData.ride;
  return group;
}
