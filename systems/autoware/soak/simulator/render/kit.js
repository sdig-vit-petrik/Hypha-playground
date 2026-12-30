// What the other files build with: random numbers, textures and shapes. Lengths are in metres, z is up, and x is ahead of a thing.
import * as THREE from 'three';

/// A number from 0 to 1 that belongs to the whole number n, the same in every run.
export function hash(n) {
  let x = Math.imul(n ^ 0x9e3779b9, 0x85ebca6b);
  x ^= x >>> 13;
  x = Math.imul(x, 0xc2b2ae35);
  x ^= x >>> 16;
  return (x >>> 0) / 4294967296;
}

/// Random numbers from 0 to 1, one after the other.
export function dice(seed) {
  let n = seed * 7919 + 13;
  return () => hash(n++);
}

export const pick = (list, random) => list[Math.floor(random * list.length)];
export const ramp = (from, to, x) => Math.min(1, Math.max(0, (x - from) / (to - from)));
export const smooth = t => t * t * (3 - 2 * t);

// Textures

/// Noise from 0 to 1 on size x size places, of which the edges fit each other.
export function noise(size, cells, octaves, seed) {
  const out = new Float32Array(size * size);
  let total = 0;
  for (let octave = 0, weight = 1; octave < octaves; ++octave, weight /= 2) {
    const n = cells << octave;
    const grid = Float32Array.from({length: n * n}, (_, i) => hash(i + seed * 1013 + octave * 77773));
    total += weight;
    for (let y = 0; y < size; ++y) {
      const row = Math.floor(y * n / size);
      const down = smooth(y * n / size - row);
      const above = row * n;
      const below = ((row + 1) % n) * n;
      for (let x = 0; x < size; ++x) {
        const column = Math.floor(x * n / size);
        const next = (column + 1) % n;
        const across = smooth(x * n / size - column);
        const high = grid[above + column] + across * (grid[above + next] - grid[above + column]);
        const low = grid[below + column] + across * (grid[below + next] - grid[below + column]);
        out[y * size + x] += weight * (high + down * (low - high));
      }
    }
  }
  return out.map(value => value / total);
}

export const NOISE_SIZE = 1024;
export const COARSE = noise(NOISE_SIZE, 8, 6, 1);
export const FINE = noise(NOISE_SIZE, 32, 4, 2);

/// Makes the pixels of a canvas lighter and darker: by a noise, and each for itself.
export function grain(pen, pattern, amount, speckle = 0) {
  const {width, height} = pen.canvas;
  const image = pen.getImageData(0, 0, width, height);
  for (let y = 0, i = 0; y < height; ++y) {
    for (let x = 0; x < width; ++x, i += 4) {
      const factor = 1 + 2 * amount * (pattern[(y % NOISE_SIZE) * NOISE_SIZE + x % NOISE_SIZE] - 0.5) + speckle * (hash(i) - 0.5);
      for (let c = 0; c < 3; ++c) {
        image.data[i + c] *= factor;
      }
    }
  }
  pen.putImageData(image, 0, 0);
}

/// A texture that draw(pen, width, height) makes. One that does not hold colours is taken as it is.
export function drawn(width, height, draw, colours = true) {
  const canvas = document.createElement('canvas');
  canvas.width = width;
  canvas.height = height;
  draw(canvas.getContext('2d', {willReadFrequently: true}), width, height);
  const texture = new THREE.CanvasTexture(canvas);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.anisotropy = 16;
  texture.colorSpace = colours ? THREE.SRGBColorSpace : THREE.NoColorSpace;
  return texture;
}

export const matt = (color, roughness = 0.8, more = {}) => new THREE.MeshStandardMaterial({color, roughness, ...more});

// Shapes

export function mesh(geometry, material, x = 0, y = 0, z = 0) {
  const made = new THREE.Mesh(geometry, material);
  made.position.set(x, y, z);
  made.castShadow = made.receiveShadow = true;
  return made;
}

export const box = (length, width, height, material, x, y, z) => mesh(new THREE.BoxGeometry(length, width, height), material, x, y, z);

export function ball(rx, ry, rz, material, x, y, z) {
  const made = mesh(new THREE.SphereGeometry(1, 24, 16), material, x, y, z);
  made.scale.set(rx, ry, rz);
  return made;
}

/// A round bar from one place to another. With `end`, its other end has that radius, and both ends are flat.
export function bar(from, to, radius, material, end = null) {
  const a = new THREE.Vector3(...from);
  const b = new THREE.Vector3(...to);
  const way = b.clone().sub(a);
  const length = way.length();
  const made = mesh(end === null ? new THREE.CapsuleGeometry(radius, length, 6, 14) : new THREE.CylinderGeometry(end, radius, length, 14), material);
  made.position.copy(a.add(b).multiplyScalar(0.5));
  made.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), way.normalize());
  return made;
}

/// A ring round the y axis, like a tyre.
export function ring(radius, thickness, material, x, y, z) {
  const made = mesh(new THREE.TorusGeometry(radius, thickness, 10, 44), material, x, y, z);
  made.rotation.x = Math.PI / 2;
  return made;
}

/// A body along x of which each cross-section is a rounded rectangle.
///   shape(u)       {half, low, high} at u, from -1 at the back to 1 at the front: half the width, and the z of the bottom and the top
///   look(x, y, z, u)  the number of the material there, of `materials`
///   corner, end    how square the cross-sections and the two ends are: 2 is round, 10 nearly a box
///   narrow(z)      a factor of the width at a height
export function body({length, shape, look, materials, corner = 5, end = 10, narrow = () => 1, steps = 120, around = 72}) {
  const places = [];
  for (let i = 0; i <= steps; ++i) {
    const t = -1 + 2 * i / steps;
    const u = Math.sign(t) * (1 - Math.pow(1 - Math.abs(t), 1.7));  // closer to each other at the ends
    const closing = Math.pow(1 - Math.pow(Math.abs(u), end), 1 / end);
    const {half, low, high} = shape(u);
    for (let j = 0; j < around; ++j) {
      const angle = 2 * Math.PI * j / around;
      const across = Math.sign(Math.cos(angle)) * Math.pow(Math.abs(Math.cos(angle)), 2 / corner);
      const up = Math.sign(Math.sin(angle)) * Math.pow(Math.abs(Math.sin(angle)), 2 / corner);
      const z = (low + high) / 2 + closing * up * (high - low) / 2;
      places.push(u * length / 2, closing * across * half * narrow(z), z);
    }
  }
  const faces = materials.map(() => []);
  for (let i = 0; i < steps; ++i) {
    for (let j = 0; j < around; ++j) {
      const corners = [i * around + j, i * around + (j + 1) % around, (i + 1) * around + j, (i + 1) * around + (j + 1) % around];
      const middle = axis => corners.reduce((sum, corner) => sum + places[3 * corner + axis], 0) / 4;
      const [a, b, c, d] = corners;
      faces[look(middle(0), middle(1), middle(2), 2 * middle(0) / length)].push(a, b, c, b, d, c);
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(places, 3));
  let begin = 0;
  faces.forEach((list, material) => {
    geometry.addGroup(begin, list.length, material);
    begin += list.length;
  });
  geometry.setIndex(faces.flat());
  geometry.computeVertexNormals();
  return mesh(geometry, materials);
}
