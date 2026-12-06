const WIDTH = 140
const HEIGHT = 100
const RESOLUTION = 0.1
const ORIGIN = { x: -7, y: -5 }

const restaurant = {
  id: 'Restaurant Ground Floor',
  rooms: [
    { id: 'ENTRANCE', label: 'Entrance', x: -5.35, y: -3.75, width: 1.8, length: 1.1 },
    { id: 'RECEPTION', label: 'Reception', x: -4.5, y: 2.9, width: 2.8, length: 1.8 },
    { id: 'DINING_AREA', label: 'Dining Area', x: 3.1, y: 2.55, width: 5.6, length: 3.4 },
    { id: 'KITCHEN', label: 'Kitchen', x: 3.65, y: -2.35, width: 4.7, length: 3.0 },
    { id: 'SERVICE_COUNTER', label: 'Service Counter', x: 0.9, y: -2.1, width: 1.6, length: 3.3 },
    { id: 'STORAGE', label: 'Storage Room', x: -4.5, y: -2.5, width: 2.8, length: 2.8 },
  ],
  walls: [
    { axis: 'x', at: 0, from: -4.5, to: 4.5, openings: [[-0.1, 0.9]] },
    { axis: 'y', at: 0.65, from: -6.5, to: 6.5, openings: [[-0.2, 0.9], [2.4, 3.2]] },
    { axis: 'y', at: -1.05, from: 0.1, to: 6.5, openings: [[1.8, 2.7]] },
    { axis: 'x', at: -2.9, from: -4.5, to: -0.5, openings: [[-3.1, -2.2]] },
  ],
  obstacles: [
    ...[
      [1.65, 1.65], [3.25, 1.65], [4.85, 1.65], [1.65, 3.35],
      [3.25, 3.35], [4.85, 3.35], [2.45, 2.5], [4.05, 2.5],
    ].map(([x, y]) => ({ x, y, width: 0.72, length: 0.62, kind: 'table' })),
    { x: 4.95, y: -2.7, width: 1.4, length: 2.5, kind: 'equipment' },
    { x: -4.75, y: -2.55, width: 1.15, length: 1.2, kind: 'shelf' },
    { x: 1.05, y: -2.55, width: 0.55, length: 2.1, kind: 'counter' },
  ],
  checkpoints: [
    ['ENTRANCE', 'Entrance', 'Entrance', -5.15, -3.2],
    ['RECEPTION', 'Reception', 'Custom', -4.35, 2.2],
    ...[
      [1.65, 1.2], [3.25, 1.2], [4.85, 1.2], [1.65, 2.9],
      [3.25, 2.9], [4.85, 2.9], [2.45, 2.0], [4.05, 2.0],
    ].map(([x, y], i) => [`TABLE_${String(i + 1).padStart(2, '0')}`, `Table ${i + 1}`, 'Table', x, y]),
    ['KITCHEN', 'Kitchen', 'Kitchen', 3.2, -2.5],
    ['SERVICE_COUNTER', 'Service Counter', 'Pickup Point', 0.8, -1.75],
    ['CHARGING_STATION', 'Charging Station', 'Charging Station', -4.15, -0.8],
  ],
  route: [[-4.35, 2.2], [-1.4, 2.2], [0.6, 1.2], [1.65, 1.2], [3.25, 1.2], [4.85, 1.2], [4.2, -0.5], [3.2, -2.5], [0.8, -1.75], [-1.4, -0.7], [-4.15, -0.8]],
}

const office = {
  id: 'Office Floor',
  rooms: [
    { id: 'RECEPTION', label: 'Reception', x: -4.8, y: 3.0, width: 2.8, length: 1.6 },
    { id: 'MEETING_ROOM', label: 'Meeting Room', x: 4.3, y: 3.0, width: 3.0, length: 2.0 },
    { id: 'WORKSPACE', label: 'Workspace', x: 0.5, y: 0.0, width: 8.0, length: 2.1 },
    { id: 'MANAGER_CABIN', label: 'Manager Cabin', x: 4.5, y: -3.1, width: 2.6, length: 1.7 },
    { id: 'PANTRY', label: 'Pantry', x: -4.7, y: -2.8, width: 2.2, length: 1.8 },
    { id: 'STORAGE', label: 'Storage Room', x: -1.2, y: -3.2, width: 2.0, length: 1.2 },
  ],
  walls: [
    { axis: 'y', at: 1.8, from: -6.5, to: 6.5, openings: [[-1.6, -0.5], [2.5, 3.4]] },
    { axis: 'y', at: -1.8, from: -6.5, to: 6.5, openings: [[-1.6, -0.5], [2.5, 3.4]] },
    { axis: 'x', at: -2.7, from: -4.5, to: 4.5, openings: [[-0.5, 0.5]] },
    { axis: 'x', at: 2.7, from: -4.5, to: 4.5, openings: [[2.3, 3.3], [-3.6, -2.6]] },
  ],
  obstacles: [
    ...[-1.8, -0.4, 1.0, 2.4].flatMap((x) => [-0.5, 0.7].map((y) => ({
      x, y, width: 0.9, length: 0.55, kind: 'desk',
    }))),
    { x: 4.4, y: 3.0, width: 1.8, length: 0.7, kind: 'meeting-table' },
    { x: -4.8, y: -2.8, width: 1.2, length: 0.6, kind: 'pantry-counter' },
    { x: 4.8, y: -3.0, width: 1.2, length: 0.7, kind: 'cabinet' },
  ],
  checkpoints: [
    ['RECEPTION', 'Reception', 'Entrance', -4.8, 2.5],
    ['MEETING_ROOM', 'Meeting Room', 'Custom', 4.3, 2.35],
    ['WORKSPACE_A', 'Workspace A', 'Custom', -1.8, 1.0],
    ['WORKSPACE_B', 'Workspace B', 'Custom', 1.0, -0.9],
    ['MANAGER_CABIN', 'Manager Cabin', 'Custom', 4.5, -2.35],
    ['PANTRY', 'Pantry', 'Custom', -4.7, -2.25],
    ['CHARGING_STATION', 'Charging Station', 'Charging Station', -5.4, 0.0],
  ],
  route: [[-4.8, 2.5], [-2.0, 2.5], [-1.0, 1.2], [1.0, -0.9], [3.3, 1.0], [4.3, 2.35], [4.5, -2.35], [-1.0, -2.8], [-4.7, -2.25], [-5.4, 0]],
}

const warehouse = {
  id: 'Warehouse',
  rooms: [
    { id: 'LOADING_AREA', label: 'Loading Area', x: -5.1, y: 3.2, width: 2.4, length: 1.5 },
    { id: 'INVENTORY_AISLES', label: 'Inventory Aisles', x: 0.0, y: 0.0, width: 8.8, length: 7.0 },
    { id: 'PACKING_STATION', label: 'Packing Station', x: 4.7, y: -3.8, width: 2.4, length: 1.2 },
    { id: 'DISPATCH_AREA', label: 'Dispatch Area', x: -4.8, y: -3.5, width: 2.4, length: 1.5 },
    { id: 'CHARGING_AREA', label: 'Charging Area', x: -5.1, y: 0.0, width: 1.8, length: 1.5 },
  ],
  walls: [
    { axis: 'y', at: 2.1, from: -6.5, to: 6.5, openings: [[-4.2, -3.2], [3.8, 4.8]] },
    { axis: 'y', at: -2.1, from: -6.5, to: 6.5, openings: [[-4.2, -3.2], [3.8, 4.8]] },
    { axis: 'x', at: -2.8, from: -4.5, to: 4.5, openings: [[-0.5, 0.5]] },
  ],
  obstacles: [
    ...[-1.8, 0.0, 1.8].flatMap((x) => [-1.2, 0.0, 1.2].map((y) => ({
      x, y, width: 0.72, length: 2.8, kind: 'storage-rack',
    }))),
    { x: 4.7, y: -3.8, width: 1.2, length: 0.7, kind: 'packing-equipment' },
    { x: -5.1, y: 3.1, width: 1.1, length: 0.6, kind: 'loading-pallet' },
  ],
  checkpoints: [
    ['LOADING_POINT', 'Loading Point', 'Pickup Point', -5.0, 2.45],
    ['RACK_A', 'Rack A', 'Custom', -1.8, 1.85],
    ['RACK_B', 'Rack B', 'Custom', 0.0, 1.85],
    ['RACK_C', 'Rack C', 'Custom', 1.8, 1.85],
    ['PACKING_STATION', 'Packing Station', 'Custom', 4.5, -3.0],
    ['DISPATCH_POINT', 'Dispatch Point', 'Delivery Point', -4.8, -2.45],
    ['CHARGING_STATION', 'Charging Station', 'Charging Station', -5.2, -0.6],
  ],
  route: [[-5.0, 2.45], [-3.2, 1.0], [-1.8, 1.85], [0.0, 1.85], [1.8, 1.85], [3.1, 0], [4.5, -3.0], [0.0, -3.1], [-4.8, -2.45], [-5.2, -0.6]],
}

function cellIndex(x, y) {
  const cellX = Math.floor((x - ORIGIN.x) / RESOLUTION)
  const cellY = Math.floor((y - ORIGIN.y) / RESOLUTION)
  if (cellX < 0 || cellX >= WIDTH || cellY < 0 || cellY >= HEIGHT) return -1
  return cellY * WIDTH + cellX
}

function fillRect(data, { x, y, width, length }, value) {
  const xStart = x - width / 2
  const xEnd = x + width / 2
  const yStart = y - length / 2
  const yEnd = y + length / 2
  for (let py = yStart; py < yEnd; py += RESOLUTION / 2) {
    for (let px = xStart; px < xEnd; px += RESOLUTION / 2) {
      const index = cellIndex(px, py)
      if (index >= 0) data[index] = value
    }
  }
}

function isOpening(coordinate, openings = []) {
  return openings.some(([start, end]) => coordinate >= start && coordinate <= end)
}

function fillWall(data, wall) {
  for (let along = wall.from; along <= wall.to; along += RESOLUTION / 2) {
    if (isOpening(along, wall.openings)) continue
    const rect = wall.axis === 'x'
      ? { x: wall.at, y: along, width: 0.12, length: 0.12 }
      : { x: along, y: wall.at, width: 0.12, length: 0.12 }
    fillRect(data, rect, 100)
  }
}

function createMapData(spec) {
  const data = new Array(WIDTH * HEIGHT).fill(-1)
  fillRect(data, { x: 0, y: 0, width: 13, length: 9 }, 0)
  for (const wall of spec.walls) fillWall(data, wall)
  for (const obstacle of spec.obstacles) {
    fillRect(data, obstacle, 100)
  }

  const now = Date.now()
  return {
    header: { frame_id: 'map', stamp: { sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1e6 } },
    info: {
      map_load_time: { sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1e6 },
      resolution: RESOLUTION,
      width: WIDTH,
      height: HEIGHT,
      origin: {
        position: { x: ORIGIN.x, y: ORIGIN.y, z: 0 },
        orientation: { x: 0, y: 0, z: 0, w: 1 },
      },
    },
    data,
  }
}

function createSemanticMap(spec) {
  return {
    version: 1,
    frame: 'map',
    areas: spec.rooms.map((room) => ({ ...room, kind: 'room', type: 'Room', yaw: 0 })),
    tables: spec.obstacles.filter((item) => item.kind === 'table').map((table, index) => ({
      id: `TABLE_${String(index + 1).padStart(2, '0')}`,
      label: `Table ${index + 1}`,
      x: table.x,
      y: table.y,
      width: table.width,
      length: table.length,
      yaw: 0,
      chairs: [],
      chairCount: 0,
      occupancy: index < 5 ? 'OCCUPIED' : 'EMPTY',
    })),
    chairs: [],
  }
}

function createCheckpoints(spec) {
  return spec.checkpoints.map(([id, name, category, x, y]) => ({
    mapId: spec.id,
    id,
    name,
    category,
    x,
    y,
    yaw: 0,
    createdAt: '2026-01-01T00:00:00.000Z',
  }))
}

export function createDemoMap(spec) {
  return {
    id: spec.id,
    name: spec.id,
    map: createMapData(spec),
    semanticMap: createSemanticMap(spec),
    checkpoints: createCheckpoints(spec),
    route: spec.route.map(([x, y]) => ({ x, y, yaw: 0 })),
    rooms: spec.rooms,
  }
}

export const BUILT_IN_DEMO_MAPS = [restaurant, office, warehouse].map(createDemoMap)
export const DEMO_MAP_STORAGE_KEY = 'pengro_demo_maps'
export const DEMO_CHECKPOINT_STORAGE_KEY = 'pengro_demo_checkpoints'
export const DEMO_WORKFLOW_STORAGE_KEY = 'pengro_demo_workflows'
export const DEMO_SETTINGS_STORAGE_KEY = 'pengro_demo_settings'

export function readDemoMaps() {
  if (typeof localStorage === 'undefined') return BUILT_IN_DEMO_MAPS
  const stored = localStorage.getItem(DEMO_MAP_STORAGE_KEY)
  if (!stored) return BUILT_IN_DEMO_MAPS
  const parsed = JSON.parse(stored)
  if (!Array.isArray(parsed) || parsed.some((item) => (
    typeof item?.name !== 'string'
    || !item.map?.info
    || item.map.data?.length !== item.map.info.width * item.map.info.height
  ))) {
    throw new Error('Stored demo map data has an invalid OccupancyGrid structure.')
  }
  return parsed.length ? parsed : BUILT_IN_DEMO_MAPS
}

export function writeDemoMaps(maps) {
  if (typeof localStorage === 'undefined') {
    throw new Error('Demo map storage is unavailable in this environment.')
  }
  if (!Array.isArray(maps) || maps.some((item) => (
    typeof item?.name !== 'string'
    || !item.map?.info
    || item.map.data?.length !== item.map.info.width * item.map.info.height
  ))) {
    throw new Error('Demo map data is invalid.')
  }
  localStorage.setItem(DEMO_MAP_STORAGE_KEY, JSON.stringify(maps))
}

export function createDemoCameraImages() {
  const rgbSvg = `<svg xmlns="http://www.w3.org/2000/svg" width="1280" height="720" viewBox="0 0 1280 720"><defs><linearGradient id="w" y2="1"><stop stop-color="#b9d1e4"/><stop offset="1" stop-color="#f2e7d6"/></linearGradient><linearGradient id="f" y2="1"><stop stop-color="#bdcbd3"/><stop offset="1" stop-color="#697a80"/></linearGradient></defs><rect width="1280" height="720" fill="url(#w)"/><path d="M0 130 300 210v315L0 650zm1280 0-300 80v315l300 125z" fill="#e9e3da"/><path d="M280 0h720v360H280z" fill="#dbe5e9"/><path d="M305 35h280v230H305zm390 0h280v230H695z" fill="#8bb4ca"/><path d="M0 420 640 300l640 120v300H0z" fill="url(#f)"/><path d="M0 600 640 400l640 200" fill="none" stroke="#d7dee0" stroke-width="8"/><g fill="#765e4d"><path d="M180 420h220v20H180zm18 20v135h16V440zm185 0v135h16V440z"/><path d="M830 410h220v20H830zm18 20v135h16V430zm185 0v135h16V430z"/></g><g fill="#394951"><circle cx="640" cy="505" r="44"/><path d="M610 550h60v110h-60z"/></g><g fill="#e5c27a"><circle cx="280" cy="480" r="24"/><circle cx="995" cy="470" r="24"/></g><text x="34" y="58" fill="#182e3c" font-family="sans-serif" font-size="24">DEMO CAMERA · RESTAURANT FLOOR</text></svg>`
  const depthSvg = `<svg xmlns="http://www.w3.org/2000/svg" width="1280" height="720" viewBox="0 0 1280 720"><defs><linearGradient id="d" x2="0" y2="1"><stop stop-color="#133c8b"/><stop offset=".45" stop-color="#08a5dc"/><stop offset=".7" stop-color="#55d16b"/><stop offset="1" stop-color="#f5da42"/></linearGradient></defs><rect width="1280" height="720" fill="url(#d)"/><path d="M0 420 640 280l640 140v300H0z" fill="#efcf36" opacity=".7"/><path d="M0 150 310 215v290L0 620zm1280 0-310 65v290l310 125z" fill="#1779d2" opacity=".8"/><path d="M310 80h660v240H310z" fill="#165cb6" opacity=".75"/><rect x="500" y="370" width="280" height="140" rx="18" fill="#f3a528" opacity=".9"/><text x="36" y="58" fill="#fff" font-family="sans-serif" font-size="24">SIMULATED DEPTH · NEAR TO FAR</text></svg>`
  return {
    rgb: `data:image/svg+xml,${encodeURIComponent(rgbSvg)}`,
    depth: `data:image/svg+xml,${encodeURIComponent(depthSvg)}`,
  }
}
