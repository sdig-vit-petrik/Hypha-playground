// What stands still in the city: the sky, the ground with its road, houses, trees and posts.
import * as THREE from 'three';
import {COARSE, FINE, box, dice, drawn, grain, hash, matt, mesh, pick, ramp} from './kit.js';

export function sky(sun) {
  const material = new THREE.ShaderMaterial({
    side: THREE.BackSide, depthWrite: false, fog: false, uniforms: {sun: {value: sun}},
    vertexShader: 'varying vec3 way; void main() { way = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
    fragmentShader: `
      varying vec3 way;
      uniform vec3 sun;
      float dot2(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
      float noise(vec2 p) {
        vec2 i = floor(p), f = fract(p);
        f = f * f * (3.0 - 2.0 * f);
        return mix(mix(dot2(i), dot2(i + vec2(1, 0)), f.x), mix(dot2(i + vec2(0, 1)), dot2(i + vec2(1, 1)), f.x), f.y);
      }
      float clouds(vec2 p) {
        float weight = 0.5, sum = 0.0;
        for (int i = 0; i < 6; ++i, p = p * 2.03 + 7.0, weight *= 0.5) sum += weight * noise(p);
        return sum;
      }
      void main() {
        vec3 v = normalize(way);
        float near = max(dot(v, sun), 0.0);
        vec3 colour = mix(vec3(0.72, 0.80, 0.88), vec3(0.17, 0.36, 0.70), pow(max(v.z, 0.0), 0.55));
        colour += vec3(1.0, 0.9, 0.7) * (0.25 * pow(near, 12.0) + 6.0 * pow(near, 1800.0));
        if (v.z > 0.02) {
          vec2 p = v.xy / (v.z + 0.12) * 1.6;
          float cover = 0.85 * smoothstep(0.48, 0.78, clouds(p)) * smoothstep(0.02, 0.2, v.z);
          colour = mix(colour, vec3(1.05) * (0.78 + 0.3 * clouds(p * 2.0 + 3.0)), cover);
        }
        if (v.z < 0.0) colour = mix(vec3(0.72, 0.80, 0.88), vec3(0.30, 0.29, 0.27), smoothstep(0.0, -0.12, v.z));
        gl_FragColor = vec4(colour, 1.0);
      }`,
  });
  return new THREE.Mesh(new THREE.SphereGeometry(900, 48, 32), material);
}

// The ground

const asphalt = () => drawn(1024, 1024, (pen, w, h) => {
  pen.fillStyle = '#62635f';
  pen.fillRect(0, 0, w, h);
  grain(pen, COARSE, 0.22);
  grain(pen, FINE, 0.2, 0.34);
  pen.strokeStyle = 'rgba(25, 25, 25, 0.55)';
  pen.lineWidth = 1.6;
  for (let crack = 0; crack < 7; ++crack) {
    let x = hash(crack + 50) * w;
    let y = hash(crack + 90) * h;
    pen.beginPath();
    pen.moveTo(x, y);
    for (let i = 0; i < 24; ++i) {
      x += 42 * (hash(crack * 40 + i) - 0.5);
      y += 16;
      pen.lineTo(x, y);
    }
    pen.stroke();
  }
});

const slabs = () => drawn(1024, 1024, (pen, w, h) => {
  const size = 128;
  pen.fillStyle = '#a9a49a';
  pen.fillRect(0, 0, w, h);
  pen.strokeStyle = 'rgba(60, 56, 50, 0.75)';
  pen.lineWidth = 3;
  for (let i = 0; i < 64; ++i) {
    pen.fillStyle = `rgba(${hash(i) < 0.5 ? '0, 0, 0' : '255, 250, 240'}, ${0.1 * hash(i * 9)})`;
    pen.fillRect((i % 8) * size, Math.floor(i / 8) * size, size, size);
    pen.strokeRect((i % 8) * size, Math.floor(i / 8) * size, size, size);
  }
  grain(pen, COARSE, 0.14);
  grain(pen, FINE, 0.1, 0.14);
});

const CELL = 0.5;    // [m], of the shape of the ground
const TEXEL = 0.125;  // [m], of the picture that tells the road from the pavement
const KERB = 1.4;    // [m], over which that picture goes from 0 on the road to 1 on the pavement: the edge of the kerb is in the middle

/// The cross streets: a place in the middle and a direction of each, from the vehicles that go along them on the right-hand side.
function streetsOf(scene) {
  const streets = [];
  for (const {kind, way} of scene.things) {
    if (way && kind !== 'person') {
      const [x, y, to_x, to_y] = way;
      const length = Math.hypot(to_x - x, to_y - y);
      const ahead = [(to_x - x) / length, (to_y - y) / length];
      if (!streets.some(other => Math.abs(other.ahead[0] * ahead[0] + other.ahead[1] * ahead[1]) > 0.7)) {
        streets.push({ahead, middle: [x - scene.street.lane * ahead[1], y + scene.street.lane * ahead[0]]});
      }
    }
  }
  return streets;
}

/// The crossings for people: the middle of the way of all who cross at one, and its direction.
function crossingsOf(scene) {
  const crossings = [];
  for (const {kind, way} of scene.things) {
    if (way && kind === 'person') {
      const [x, y, to_x, to_y] = way;
      const middle = [(x + to_x) / 2, (y + to_y) / 2];
      const length = Math.hypot(to_x - x, to_y - y);
      const same = crossings.find(other => Math.hypot(other.middle[0] - middle[0], other.middle[1] - middle[1]) < 4);
      if (same) {
        same.middle = [(same.middle[0] + middle[0]) / 2, (same.middle[1] + middle[1]) / 2];
      } else {
        crossings.push({middle, across: [(to_x - x) / length, (to_y - y) / length]});
      }
    }
  }
  return crossings;
}

/// The ground of the scene: {object, toRoad(x, y), toStreet(x, y)}, the last two the distances from the line of the road and the middle of a street.
export function ground(scene) {
  const {road, hills, kerbs, street} = scene;
  const reach = 60;
  const x_min = Math.min(...road.map(([x]) => x)) - reach;
  const y_min = Math.min(...road.map(([, y]) => y)) - reach;
  const width = Math.max(...road.map(([x]) => x)) + reach - x_min;
  const height = Math.max(...road.map(([, y]) => y)) + reach - y_min;
  const streets = streetsOf(scene);
  const crossings = crossingsOf(scene);
  const toStreet = (x, y) => Math.min(...streets.map(({ahead, middle}) => Math.abs(ahead[0] * (y - middle[1]) - ahead[1] * (x - middle[0]))));
  const toRoad = (x, y) => Math.min(...road.map(([at_x, at_y]) => Math.hypot(at_x - x, at_y - y)));
  const hill = at => hills.height / 2 * Math.sin(2 * Math.PI * at / hills.length);
  const beside = ([x, y, heading], offset) => [x - offset * Math.sin(heading), y + offset * Math.cos(heading)];

  // the picture that tells the road from the pavement
  const columns = Math.ceil(width / TEXEL);
  const rows = Math.ceil(height / TEXEL);
  const paved = new Uint8Array(columns * rows).fill(255);
  const lower = (texel, distance) => {  // the distance from a kerb, which is negative on the road
    paved[texel] = Math.min(paved[texel], 255 * ramp(-KERB / 2, KERB / 2, distance));
  };
  road.forEach((from, i) => {
    const to = road[(i + 1) % road.length];
    const parts = Math.ceil(Math.hypot(to[0] - from[0], to[1] - from[1]) * 1.6 / TEXEL);  // the outer side of a bend is longer
    for (let part = 0; part < parts; ++part) {
      const t = part / parts;
      const turn = Math.atan2(Math.sin(to[2] - from[2]), Math.cos(to[2] - from[2]));
      const at = [from[0] + t * (to[0] - from[0]), from[1] + t * (to[1] - from[1]), from[2] + t * turn];
      for (let offset = kerbs[0] - KERB; offset <= kerbs[1] + KERB; offset += TEXEL / 2) {
        const [x, y] = beside(at, offset);
        const column = Math.floor((x - x_min) / TEXEL);
        const row = Math.floor((y - y_min) / TEXEL);
        const own = offset - (x_min + (column + 0.5) * TEXEL - x) * Math.sin(at[2]) + (y_min + (row + 0.5) * TEXEL - y) * Math.cos(at[2]);  // of the middle of the texel
        lower(row * columns + column, Math.max(kerbs[0] - own, own - kerbs[1]));
      }
    }
  });
  for (let row = 0; row < rows; ++row) {
    for (let column = 0; column < columns; ++column) {
      lower(row * columns + column, toStreet(x_min + (column + 0.5) * TEXEL, y_min + (row + 0.5) * TEXEL) - street.kerb);
    }
  }
  const mask = new THREE.DataTexture(paved, columns, rows, THREE.RedFormat);
  Object.assign(mask, {magFilter: THREE.LinearFilter, minFilter: THREE.LinearMipmapLinearFilter, generateMipmaps: true, anisotropy: 16, unpackAlignment: 1, needsUpdate: true});

  // the shape
  const across = Math.floor(width / CELL);
  const along = Math.floor(height / CELL);
  const shape = new THREE.PlaneGeometry(across * CELL, along * CELL, across, along);
  shape.translate(x_min + across * CELL / 2, y_min + along * CELL / 2, 0);
  const places = shape.attributes.position;
  for (let i = 0; i < places.count; ++i) {
    const x = places.getX(i);
    const y = places.getY(i);
    const texel = Math.min(rows - 1, Math.floor((y - y_min) / TEXEL)) * columns + Math.min(columns - 1, Math.floor((x - x_min) / TEXEL));
    places.setZ(i, hill(x) + hill(y) + hills.kerb * ramp(0.45, 1, paved[texel] / 255));  // over more than a cell, or its edge is ragged
  }
  shape.computeVertexNormals();
  const material = matt(0xffffff, 0.93, {map: asphalt(), envMapIntensity: 0.7});
  material.onBeforeCompile = shader => {
    Object.assign(shader.uniforms, {paved: {value: mask}, slabs: {value: slabs()}, area: {value: new THREE.Vector4(x_min, y_min, columns * TEXEL, rows * TEXEL)}});
    shader.vertexShader = shader.vertexShader.replace('#include <common>', '#include <common>\nvarying vec2 place;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nplace = position.xy;');
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', '#include <common>\nvarying vec2 place;\nuniform sampler2D paved, slabs;\nuniform vec4 area;')
      .replace('#include <map_fragment>', `
        float side = texture2D(paved, (place - area.xy) / area.zw).r;
        float pavement = smoothstep(0.485, 0.515, side);
        float kerb = pavement * (1.0 - smoothstep(0.60, 0.62, side));
        float gutter = smoothstep(0.32, 0.47, side) * (1.0 - pavement);
        vec3 road = texture2D(map, place / 8.0).rgb * (0.62 + 1.8 * texture2D(map, place / 71.0).g);
        vec3 walk = texture2D(slabs, place / 4.0).rgb * (0.7 + 1.28 * texture2D(map, place / 53.0).g);
        diffuseColor.rgb *= mix(road * (1.0 - 0.38 * gutter), mix(walk, vec3(0.50, 0.49, 0.46), kerb), pavement);`);
  };
  const object = new THREE.Group();
  object.add(mesh(shape, material));
  object.add(mesh(new THREE.PlaneGeometry(3000, 3000), matt(0x6f7a52, 1), x_min + width / 2, y_min + height / 2, -hills.height - 0.2));  // far away

  // the paint on the road
  const corners = [];
  const paint = (...four) => {
    const [a, b, c, d] = four.map(([x, y]) => [x, y, hill(x) + hill(y) + 0.012]);
    const left = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) > 0;
    corners.push(...(left ? [a, b, c, a, c, d] : [a, c, b, a, d, c]).flat());
  };
  const onCrossing = ([x, y]) => crossings.some(({middle, across: [e, f]}) =>
    Math.abs(e * (y - middle[1]) - f * (x - middle[0])) < 2.6 && Math.abs(e * (x - middle[0]) + f * (y - middle[1])) < 9);
  const line = (offset, wide, painted, period) => {
    let distance = 0;
    road.forEach((from, i) => {
      const to = road[(i + 1) % road.length];
      const place = beside(from, offset);
      if (distance % period < painted && toStreet(...place) > street.kerb + 0.7 && !onCrossing(place)) {
        paint(beside(from, offset - wide / 2), beside(to, offset - wide / 2), beside(to, offset + wide / 2), beside(from, offset + wide / 2));
      }
      distance += Math.hypot(to[0] - from[0], to[1] - from[1]);
    });
  };
  line((kerbs[0] + kerbs[1]) / 2, 0.13, 3, 7.5);  // the middle
  line(kerbs[0] + 2.25, 0.1, 1, 1);              // the places at the kerbs
  line(kerbs[1] - 2.25, 0.1, 1, 1);
  for (const {middle, across: [e, f]} of crossings) {
    const at = (a, b) => [middle[0] + a * e - b * f, middle[1] + a * f + b * e];
    for (let bar = -7; bar < 7; ++bar) {
      paint(at(bar, -1.5), at(bar + 0.5, -1.5), at(bar + 0.5, 1.5), at(bar, 1.5));
    }
  }
  const markings = new THREE.BufferGeometry();
  markings.setAttribute('position', new THREE.Float32BufferAttribute(corners, 3));
  markings.setAttribute('uv', new THREE.Float32BufferAttribute(corners.filter((_, i) => i % 3 < 2).map(value => value / 2), 2));
  markings.computeVertexNormals();
  const worn = drawn(256, 256, (pen, w, h) => {
    pen.fillStyle = '#e9e8e2';
    pen.fillRect(0, 0, w, h);
    grain(pen, FINE, 0.25, 0.12);
  });
  const painted = mesh(markings, matt(0xffffff, 0.7, {map: worn, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4}));
  object.add(painted);
  object.children.forEach(child => { child.castShadow = false; });
  return {object, toRoad, toStreet, area: {x: x_min, y: y_min, width, height}};
}

// The houses

const WALLS = ['#d8c7a4', '#c9a27e', '#b9b6ae', '#a4583f', '#e3dccb', '#9aa79b', '#8d4a38', '#cdb28a'];
const BRICK = [3, 6];  // of these
const BAYS = 4;        // of a picture of a front, 3 m each
const FLOORS = 3;
const SHOPS = 3;       // of a picture of a ground floor, 4 m each
const SHOP_HEIGHT = 3.6;
const NAMES = ['KAVARNA', 'LEKARNA', 'BAKERY', 'BOOKS', 'POTRAVINY', 'HOTEL', 'BANK', 'FLOWERS', 'BIKES', 'PIZZERIA'];

function bricks(pen, w, h) {
  const rows = 120;
  const columns = 50;
  pen.strokeStyle = 'rgba(215, 205, 190, 0.4)';
  pen.lineWidth = 1.5;
  for (let row = 0; row < rows; ++row) {
    for (let column = -1; column <= columns; ++column) {
      const place = [(column + (row % 2) / 2) * w / columns, row * h / rows, w / columns, h / rows];
      pen.fillStyle = `rgba(${hash(column + row * 61) < 0.5 ? '30, 8, 4' : '255, 210, 180'}, ${0.22 * hash(column * 3 + row * 17)})`;
      pen.fillRect(...place);
      pen.strokeRect(...place);
    }
  }
}

function shaded(pen, x, y, to_x, to_y, colours) {
  const gradient = pen.createLinearGradient(x, y, to_x, to_y);
  colours.forEach(([at, colour]) => gradient.addColorStop(at, colour));
  return gradient;
}

/// The front of a house above its ground floor: its colours, and its roughness, because the windows shine.
function front(style) {
  const random = dice(style + 300);
  const brick = BRICK.includes(style);
  const [w, h] = [2048, 1536];
  const m = w / (3 * BAYS);  // a metre
  const wide = (style % 3 === 1 ? 1.7 : 1.15) * m;
  const high = (style % 2 ? 1.75 : 1.55) * m;
  const windows = Array.from({length: BAYS * FLOORS}, (_, i) => [(3 * (i % BAYS) + 1.5) * m - wide / 2, (3 * Math.floor(i / BAYS) + 0.6) * m]);
  const map = drawn(w, h, pen => {
    const fill = (colour, ...place) => {
      pen.fillStyle = colour;
      pen.fillRect(...place);
    };
    fill(WALLS[style], 0, 0, w, h);
    if (brick) bricks(pen, w, h);
    grain(pen, COARSE, 0.13, 0.05);
    for (let floor = 1; floor <= FLOORS; ++floor) {  // a ledge below each
      fill('rgba(255, 255, 255, 0.22)', 0, (3 * floor - 0.16) * m, w, 0.14 * m);
      fill('rgba(0, 0, 0, 0.3)', 0, (3 * floor - 0.02) * m, w, 0.05 * m);
    }
    for (const [x, y] of windows) {
      fill('rgba(0, 0, 0, 0.28)', x - 0.02 * m, y, wide + 0.2 * m, high + 0.16 * m);
      fill(brick ? '#e9e4d8' : '#f4f2ec', x - 0.12 * m, y - 0.14 * m, wide + 0.24 * m, high + 0.24 * m);
      fill(shaded(pen, x, y, x + 0.6 * wide, y + high, [[0, '#1b242c'], [0.45, '#4e6474'], [0.55, '#26323b'], [1, '#10161b']]), x, y, wide, high);
      if (random() < 0.6) {  // curtains
        const curtain = `rgba(${pick(['235, 230, 215', '205, 190, 160', '190, 205, 215'], random())}, 0.62)`;
        const drawnTo = (0.18 + 0.2 * random()) * wide;
        fill(curtain, x, y, drawnTo, high);
        fill(curtain, x + wide - drawnTo, y, drawnTo, high);
      }
      fill('rgba(0, 0, 0, 0.45)', x, y, wide, 0.1 * m);  // the shadow of the wall
      fill('rgba(0, 0, 0, 0.45)', x, y, 0.06 * m, high);
      fill('#f1efe9', x + wide / 2 - 0.03 * m, y, 0.06 * m, high);  // the bars
      fill('#f1efe9', x, y + 0.36 * high, wide, 0.05 * m);
      fill('#cfcabd', x - 0.18 * m, y + high + 0.06 * m, wide + 0.36 * m, 0.1 * m);  // the sill
      fill('rgba(0, 0, 0, 0.35)', x - 0.18 * m, y + high + 0.16 * m, wide + 0.36 * m, 0.05 * m);
    }
  });
  const roughnessMap = drawn(w / 2, h / 2, pen => {  // in the green channel
    pen.fillStyle = '#00e600';
    pen.fillRect(0, 0, w / 2, h / 2);
    pen.fillStyle = '#001400';
    windows.forEach(([x, y]) => pen.fillRect(x / 2, y / 2, wide / 2, high / 2));
  }, false);
  return {map, roughnessMap};
}

/// A ground floor with shops.
function shopFronts(style) {
  const random = dice(style + 800);
  const w = 2048;
  const m = w / (4 * SHOPS);
  return drawn(w, SHOP_HEIGHT * m, (pen, _, h) => {
    const fill = (colour, ...place) => {
      pen.fillStyle = colour;
      pen.fillRect(...place);
    };
    fill(pick(['#6b6862', '#8c8274', '#4c4f55', '#a79c88'], random()), 0, 0, w, h);
    grain(pen, COARSE, 0.15, 0.05);
    pen.font = `bold ${0.42 * m}px Georgia, serif`;
    pen.textAlign = 'center';
    for (let shop = 0; shop < SHOPS; ++shop) {
      const [x, y, wide, high] = [(4 * shop + 0.25) * m, 0.95 * m, 3.5 * m, 2.35 * m];
      fill('#1d1f22', x - 0.08 * m, y - 0.08 * m, wide + 0.16 * m, high + 0.3 * m);
      fill(shaded(pen, x, y, x + wide, y + high, [[0, '#52616b'], [0.4, '#2b343a'], [0.7, '#6d6250'], [1, '#22282c']]), x, y, wide, high);
      for (let i = 0; i < 9; ++i) {  // what it sells
        const [across, up] = [(0.12 + 0.3 * random()) * m, (0.2 + 0.7 * random()) * m];
        fill(`hsla(${360 * random()}, 45%, ${35 + 30 * random()}%, 0.55)`, x + random() * (wide - across), y + high - up, across, up);
      }
      fill('#d9d6cd', x + 0.3 * wide, y, 0.05 * m, high);  // the door
      fill('#d9d6cd', x + 0.62 * wide, y, 0.05 * m, high);
      fill(pick(['#7a1f1f', '#1f3f6b', '#24523a', '#2b2b2b', '#a8741a'], random()), x - 0.08 * m, 0.16 * m, wide + 0.16 * m, 0.62 * m);
      pen.fillStyle = '#f7f1e2';
      pen.fillText(pick(NAMES, random()), x + wide / 2, 0.62 * m);
    }
  });
}

/// Houses at `at`, of the size that each says. @param list {length, width, height, at, seed}
export function houses(list) {
  const fronts = WALLS.map((_, style) => front(style));
  const shops = [0, 1, 2, 3].map(style => matt(0xffffff, 0.55, {map: shopFronts(style)}));
  const stones = [0xd9d3c4, 0xb8b2a5, 0x8f8b84].map(colour => matt(colour, 0.85));
  const roof = matt(0x5b5450, 0.95);
  const wall = (wide, high, material, repeat_x, repeat_y) => {
    const shape = new THREE.PlaneGeometry(wide, high);
    const uv = shape.attributes.uv;
    for (let i = 0; i < uv.count; ++i) {
      uv.setXY(i, uv.getX(i) * repeat_x, uv.getY(i) * repeat_y);
    }
    const made = mesh(shape, material);
    made.rotation.x = Math.PI / 2;
    return made;
  };
  const all = new THREE.Group();
  for (const {length, width, height, at: [x, y, z, heading], seed} of list) {
    const random = dice(seed + 40);
    const tint = new THREE.Color().setHSL(0, 0, 0.82 + 0.18 * random());
    const material = matt(tint, 1, {...pick(fronts, random()), envMapIntensity: 0.9});
    const shop = pick(shops, random());
    const stone = pick(stones, random());
    const upper = height - SHOP_HEIGHT - 0.5;
    const floors = Math.max(1, Math.round(upper / 3.05));
    const house = new THREE.Group();
    house.position.set(x, y, z);
    house.rotation.z = heading;
    for (const [wide, deep, turn] of [[length, width, 0], [width, length, 0.5], [length, width, 1], [width, length, 1.5]]) {
      const side = new THREE.Group();
      side.rotation.z = turn * Math.PI;
      const above = wall(wide, upper, material, Math.max(1, Math.round(wide / 3)) / BAYS, floors / FLOORS);
      const below = wall(wide, SHOP_HEIGHT, shop, Math.max(1, Math.round(wide / 4)) / SHOPS, 1);
      above.position.set(0, -deep / 2, SHOP_HEIGHT + upper / 2);
      below.position.set(0, -deep / 2, SHOP_HEIGHT / 2);
      side.add(above, below);
      house.add(side);
    }
    house.add(box(length, width, 0.5, stone, 0, 0, height - 0.25), box(length + 0.5, width + 0.5, 0.2, stone, 0, 0, height - 0.42),
              box(length + 0.24, width + 0.24, 0.22, stone, 0, 0, SHOP_HEIGHT), box(length + 0.1, width + 0.1, 0.5, stone, 0, 0, 0), box(length - 0.6, width - 0.6, 0.1, roof, 0, 0, height));
    all.add(house);
  }
  return all;
}

// The rest

const leaves = () => drawn(256, 256, pen => {
  for (let i = 0; i < 46; ++i) {
    const angle = 2 * Math.PI * hash(i + 7);
    const away = 100 * Math.sqrt(hash(i + 70));
    pen.save();
    pen.translate(128 + away * Math.cos(angle), 128 + away * Math.sin(angle));
    pen.rotate(2 * Math.PI * hash(i + 500));
    pen.fillStyle = `hsl(${74 + 26 * hash(i + 900)}, ${34 + 16 * hash(i + 910)}%, ${32 + 22 * hash(i + 920)}%)`;
    pen.beginPath();
    pen.ellipse(0, 0, 21, 10, 0, 0, 2 * Math.PI);
    pen.fill();
    pen.restore();
  }
});

/// Trees, with the crowns all in one mesh. @param list as houses()
export function trees(list) {
  const EACH = 620;  // twigs
  const CROWN = 2.3;  // [m], where it begins
  const bark = matt(0x5b4a3b, 0.95);
  const material = matt(0xffffff, 0.75, {map: leaves(), alphaTest: 0.5, side: THREE.DoubleSide});
  const crowns = new THREE.InstancedMesh(new THREE.PlaneGeometry(0.62, 0.62), material, EACH * list.length);
  crowns.castShadow = crowns.receiveShadow = true;
  crowns.frustumCulled = false;
  const twig = new THREE.Object3D();
  const all = new THREE.Group();
  all.add(crowns);
  list.forEach(({length, width, height, at: [x, y, z], seed}, tree) => {
    const random = dice(seed + 90);
    const half = (height - CROWN) / 2;
    const trunk = mesh(new THREE.CylinderGeometry(0.08, 0.15, CROWN + half, 12), bark, x, y, z + (CROWN + half) / 2);
    trunk.rotation.x = Math.PI / 2;
    all.add(trunk);
    const tint = new THREE.Color().setHSL(0.24 + 0.06 * random(), 0.25, 0.72 + 0.16 * random());
    for (let i = 0; i < EACH; ++i) {
      const up = 2 * random() - 1;  // from the bottom of the crown to its top
      const out = Math.sqrt(1 - up * up);
      const angle = 2 * Math.PI * random();
      const lump = 0.52 * (0.55 + 0.45 * Math.cbrt(random())) * (0.86 + 0.2 * Math.sin(3 * angle + seed) * out + 0.1 * Math.sin(5 * up + seed));
      twig.position.set(x + length * lump * out * Math.cos(angle), y + width * lump * out * Math.sin(angle), z + CROWN + half + 2 * half * lump * up);
      twig.rotation.set(2 * Math.PI * random(), 2 * Math.PI * random(), 2 * Math.PI * random());
      twig.scale.setScalar(0.7 + 0.6 * random());
      twig.updateMatrix();
      crowns.setMatrixAt(tree * EACH + i, twig.matrix);
      crowns.setColorAt(tree * EACH + i, tint.clone().multiplyScalar(0.85 + 0.25 * up + 0.15 * random()));
    }
  });
  return all;
}

/// What else stands on the pavement: a lamp when it is high, a box when it is not.
export function pole({length, width, height, at: [x, y, z, heading]}) {
  const iron = matt(0x3c4246, 0.5, {metalness: 0.5});
  const group = new THREE.Group();
  group.position.set(x, y, z);
  group.rotation.z = heading;
  if (height > 3) {
    for (const [top, bottom, high] of [[0.05, 0.075, height], [0.1, 0.12, 0.9]]) {
      const part = mesh(new THREE.CylinderGeometry(top, bottom, high, 14), iron, 0, 0, high / 2);
      part.rotation.x = Math.PI / 2;
      group.add(part);
    }
    group.add(box(0.1, 1.3, 0.06, iron, 0, 0.6, height - 0.05), box(0.24, 0.6, 0.1, matt(0xc9ced2, 0.35), 0, 1.2, height - 0.09));
  } else {
    group.add(box(length, width, height - 0.06, matt(0x7f8a80, 0.6), 0, 0, height / 2), box(length + 0.05, width + 0.05, 0.05, matt(0x6a746b, 0.6), 0, 0, height));
  }
  return group;
}
