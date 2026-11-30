import assert from 'node:assert/strict'
import test from 'node:test'
import {
  DEFAULT_COMPLETED_MAP_COLOR,
  drawMapGeometry,
  drawOccupancyMap,
  getOccupancyPalette,
  getObservedMapBounds,
  OCCUPANCY_PALETTES,
} from './OccupancyLayer.js'

function createContext() {
  const fills = []
  const lines = []
  const transforms = []
  const images = []
  let currentLine = null
  return {
    fills,
    lines,
    transforms,
    images,
    context: {
      save() {},
      restore() {},
      translate(x, y) { transforms.push(['translate', x, y]) },
      rotate(yaw) { transforms.push(['rotate', yaw]) },
      scale(x, y) { transforms.push(['scale', x, y]) },
      drawImage(...args) { images.push(args) },
      fillRect(x, y, width, height) {
        fills.push({ color: this.fillStyle, x, y, width, height })
      },
      beginPath() {},
      moveTo(x, y) { currentLine = { start: [x, y], end: null }; lines.push(currentLine) },
      lineTo(x, y) { currentLine.end = [x, y] },
      stroke() {},
    },
  }
}

test('draws observed free and occupied cells without filling unknown map space', () => {
  const { context, fills, lines } = createContext()
  drawOccupancyMap(context, {
    info: {
      width: 2,
      height: 2,
      resolution: 0.5,
      origin: {
        position: { x: 1, y: -2 },
        orientation: { x: 0, y: 0, z: 0, w: 1 },
      },
    },
    data: [0, 100, -1, 25],
  })

  assert.equal(fills.length, 3)
  assert.deepEqual(fills[0], {
    color: '#353a3d',
    x: 0,
    y: 0,
    width: 0.5,
    height: 0.5,
  })
  assert.equal(fills[1].color, '#dce4e5')
  assert.equal(lines.length, 0)
})

test('uses distinct live and completed floorplan palettes for the same occupancy cells', () => {
  const map = {
    info: {
      width: 5,
      height: 1,
      resolution: 0.1,
      origin: {
        position: { x: 0, y: 0 },
        orientation: { x: 0, y: 0, z: 0, w: 1 },
      },
    },
    data: [-1, 0, 100, 100, 100],
  }
  const live = createContext()
  drawOccupancyMap(live.context, map, 'live')
  assert.deepEqual(live.fills.map(({ color }) => color), [
    '#4ba8dc',
    '#172c3a',
    '#172c3a',
    '#172c3a',
  ])

  const completed = createContext()
  drawOccupancyMap(completed.context, map, 'completed')
  assert.deepEqual(completed.fills.map(({ color }) => color), [
    '#708986',
    '#ffffff',
    '#203b44',
    '#203b44',
    '#203b44',
  ])
})

test('keeps the existing completed-map palette as the default color', () => {
  assert.equal(DEFAULT_COMPLETED_MAP_COLOR, '#203b44')
  assert.deepEqual(OCCUPANCY_PALETTES.completed.rgb, {
    free: [255, 255, 255],
    occupied: [32, 59, 68],
    unknown: [112, 137, 134],
  })
  assert.strictEqual(
    getOccupancyPalette('completed', DEFAULT_COMPLETED_MAP_COLOR),
    OCCUPANCY_PALETTES.completed,
  )
})

test('renders completed maps with the saved-map trinary thresholds', () => {
  const originalDocument = globalThis.document
  let rasterImage
  globalThis.document = {
    createElement() {
      return {
        width: 0,
        height: 0,
        getContext() {
          return {
            createImageData(width, height) {
              return { data: new Uint8ClampedArray(width * height * 4) }
            },
            putImageData(image) {
              rasterImage = image
            },
          }
        },
      }
    },
  }

  try {
    const map = {
      info: {
        width: 8,
        height: 1,
        resolution: 0.1,
        origin: {
          position: { x: 0, y: 0 },
          orientation: { x: 0, y: 0, z: 0, w: 1 },
        },
      },
      data: [-1, 0, 25, 26, 64, 65, 100, 100],
    }
    drawOccupancyMap(createContext().context, map, 'completed')

    assert.deepEqual([...rasterImage.data.slice(0, 32)], [
      112, 137, 134, 255,
      255, 255, 255, 255,
      255, 255, 255, 255,
      112, 137, 134, 255,
      112, 137, 134, 255,
      32, 59, 68, 255,
      32, 59, 68, 255,
      32, 59, 68, 255,
    ])
  } finally {
    if (originalDocument === undefined) delete globalThis.document
    else globalThis.document = originalDocument
  }
})

test('keeps occupied pixels without inventing contours and leaves map data unchanged', () => {
  const originalDocument = globalThis.document
  let rasterImage
  globalThis.document = {
    createElement() {
      return {
        width: 0,
        height: 0,
        getContext() {
          return {
            createImageData(width, height) {
              return { data: new Uint8ClampedArray(width * height * 4) }
            },
            putImageData(image) {
              rasterImage = image
            },
          }
        },
      }
    },
  }

  try {
    const data = [100, 100, 100, -1, 100, -1, 100, 100]
    const map = {
      info: {
        width: data.length,
        height: 1,
        resolution: 0.1,
        origin: {
          position: { x: 0, y: 0 },
          orientation: { x: 0, y: 0, z: 0, w: 1 },
        },
      },
      data,
    }
    const completed = createContext()
    drawOccupancyMap(completed.context, map, 'completed')
    const palette = getOccupancyPalette('completed')
    const pixelForCell = (x) => [...rasterImage.data.slice(x * 4, x * 4 + 4)]
    for (const x of [0, 1, 2]) {
      assert.deepEqual(pixelForCell(x), [...palette.rgb.occupied, 255])
    }
    assert.deepEqual(pixelForCell(4), [...palette.rgb.occupied, 255])
    for (const x of [6, 7]) {
      assert.deepEqual(pixelForCell(x), [...palette.rgb.occupied, 255])
    }
    assert.equal(completed.images.length, 1)
    assert.equal(completed.lines.length, 0)
    assert.deepEqual(map.data, data)

    drawOccupancyMap(createContext().context, map, 'live')
    assert.deepEqual(pixelForCell(4), [...OCCUPANCY_PALETTES.live.rgb.occupied, 255])
  } finally {
    if (originalDocument === undefined) delete globalThis.document
    else globalThis.document = originalDocument
  }
})

test('preserves isolated occupied cells in completed maps', () => {
  const originalDocument = globalThis.document
  let rasterImage
  globalThis.document = {
    createElement() {
      return {
        width: 0,
        height: 0,
        getContext() {
          return {
            createImageData(width, height) {
              return { data: new Uint8ClampedArray(width * height * 4) }
            },
            putImageData(image) {
              rasterImage = image
            },
          }
        },
      }
    },
  }

  try {
    const width = 13
    const height = 13
    const data = new Array(width * height).fill(-1)
    for (let y = 4; y <= 8; y += 1) {
      for (let x = 4; x <= 8; x += 1) data[y * width + x] = 0
      data[y * width + 3] = 100
    }
    data[4 * width + 2] = 100
    data[6 * width + 6] = 100
    data[1 * width + 1] = 100
    data[9 * width + 1] = 100
    data[11 * width + 1] = 50
    data[10 * width + 10] = 100
    data[11 * width + 10] = 100
    const map = {
      info: {
        width,
        height,
        resolution: 0.1,
        origin: {
          position: { x: 0, y: 0 },
          orientation: { x: 0, y: 0, z: 0, w: 1 },
        },
      },
      data,
    }
    drawOccupancyMap(createContext().context, map, 'completed')

    const palette = getOccupancyPalette('completed')
    const pixelForCell = (x, y) => {
      const pixel = ((map.info.height - 1 - y) * map.info.width + x) * 4
      return [...rasterImage.data.slice(pixel, pixel + 4)]
    }
    assert.deepEqual(pixelForCell(1, 1), [...palette.rgb.occupied, 255])
    assert.deepEqual(pixelForCell(1, 9), [...palette.rgb.occupied, 255])
    assert.deepEqual(pixelForCell(1, 11), [...palette.rgb.unknown, 255])
    assert.deepEqual(pixelForCell(6, 6), [...palette.rgb.occupied, 255])
    assert.deepEqual(pixelForCell(3, 6), [...palette.rgb.occupied, 255])
    assert.deepEqual(pixelForCell(2, 4), [...palette.rgb.occupied, 255])
    assert.deepEqual(pixelForCell(10, 10), [...palette.rgb.occupied, 255])
    assert.deepEqual(pixelForCell(0, 0), [...palette.rgb.unknown, 255])
    assert.deepEqual(map.data, data)

    drawOccupancyMap(createContext().context, map, 'live')
    assert.deepEqual(
      pixelForCell(1, 1),
      [...OCCUPANCY_PALETTES.live.rgb.occupied, 255],
    )
  } finally {
    if (originalDocument === undefined) delete globalThis.document
    else globalThis.document = originalDocument
  }
})

test('draws wall boundaries only along occupied cells beside known free space', () => {
  const { context, lines, fills } = createContext()
  const map = {
    info: {
      width: 3,
      height: 3,
      resolution: 0.1,
      origin: {
        position: { x: 0, y: 0 },
        orientation: { x: 0, y: 0, z: 0, w: 1 },
      },
    },
    data: [0, 100, -1, 0, 100, -1, 0, 100, -1],
  }

  drawOccupancyMap(context, map, 'completed')

  assert.equal(lines.length, 3)
  assert.ok(lines.every(({ start, end }) => start[0] === 0.1 && end[0] === 0.1))
  assert.equal(fills.length, 9)
  assert.deepEqual(map.data, [0, 100, -1, 0, 100, -1, 0, 100, -1])
})

test('recolors completed-map cells immediately and keeps unexplored cells neutral', () => {
  const originalDocument = globalThis.document
  const rasters = []
  globalThis.document = {
    createElement() {
      return {
        width: 0,
        height: 0,
        getContext() {
          return {
            createImageData(width, height) {
              return { data: new Uint8ClampedArray(width * height * 4) }
            },
            putImageData(image) {
              rasters.push([...image.data])
            },
          }
        },
      }
    },
  }

  try {
    const map = {
      info: {
        width: 7,
        height: 1,
        resolution: 0.1,
        origin: {
          position: { x: 0, y: 0 },
          orientation: { x: 0, y: 0, z: 0, w: 1 },
        },
      },
      data: [-1, 0, 25, 26, 65, 100, 100],
    }
    const pixel = (raster, index) => raster.slice(index * 4, index * 4 + 4)
    const redPalette = getOccupancyPalette('completed', '#e54635')
    const bluePalette = getOccupancyPalette('completed', '#3546e5')

    assert.equal(redPalette.occupied, '#e54635')
    assert.equal(bluePalette.occupied, '#3546e5')
    assert.notEqual(redPalette.boundary, redPalette.occupied)
    assert.notEqual(bluePalette.boundary, bluePalette.occupied)
    drawOccupancyMap(createContext().context, map, 'completed', '#e54635')
    drawOccupancyMap(createContext().context, map, 'completed', '#3546e5')

    assert.equal(rasters.length, 2)
    assert.deepEqual(pixel(rasters[0], 0), [...redPalette.rgb.unknown, 255])
    assert.deepEqual(pixel(rasters[1], 0), [...bluePalette.rgb.unknown, 255])
    assert.deepEqual(pixel(rasters[0], 1), [...redPalette.rgb.free, 255])
    assert.deepEqual(pixel(rasters[0], 2), [...redPalette.rgb.free, 255])
    assert.deepEqual(pixel(rasters[0], 3), [...redPalette.rgb.unknown, 255])
    assert.deepEqual(pixel(rasters[0], 4), [...redPalette.rgb.occupied, 255])
    assert.deepEqual(pixel(rasters[0], 5), [...redPalette.rgb.occupied, 255])
    assert.deepEqual(pixel(rasters[0], 6), [...redPalette.rgb.occupied, 255])
    assert.notDeepEqual(pixel(rasters[0], 4), pixel(rasters[1], 4))
  } finally {
    if (originalDocument === undefined) delete globalThis.document
    else globalThis.document = originalDocument
  }
})

test('rasterizes OccupancyGrid rows with the ROS bottom-up row order preserved', () => {
  const originalDocument = globalThis.document
  let rasterImage
  globalThis.document = {
    createElement() {
      return {
        width: 0,
        height: 0,
        getContext() {
          return {
            createImageData(width, height) {
              return { data: new Uint8ClampedArray(width * height * 4) }
            },
            putImageData(image) {
              rasterImage = image
            },
          }
        },
      }
    },
  }

  try {
    const map = {
      info: {
        width: 1,
        height: 2,
        resolution: 0.1,
        origin: {
          position: { x: 0, y: 0 },
          orientation: { x: 0, y: 0, z: 0, w: 1 },
        },
      },
      data: [0, 100],
    }
    const { context, images, transforms } = createContext()
    drawOccupancyMap(context, map, 'live')

    assert.deepEqual([...rasterImage.data.slice(0, 4)], [23, 44, 58, 255])
    assert.deepEqual([...rasterImage.data.slice(4, 8)], [75, 168, 220, 255])
    assert.deepEqual(transforms.slice(2), [['translate', 0, 0.2], ['scale', 1, -1]])
    assert.equal(images.length, 1)
  } finally {
    if (originalDocument === undefined) delete globalThis.document
    else globalThis.document = originalDocument
  }
})

test('draws the extracted explored boundary and occupied-region contours in map coordinates', () => {
  const { context, lines } = createContext()
  drawMapGeometry(context, {
    environmentBoundary: [[{ x: 1, y: 2 }, { x: 1.5, y: 2 }]],
    regions: [{
      classification: 'Possible Table',
      contourSegments: [[{ x: 3, y: 4 }, { x: 3.5, y: 4 }]],
    }],
  })

  assert.equal(lines.length, 2)
  assert.deepEqual(lines[0], { start: [1, 2], end: [1.5, 2] })
  assert.ok(lines.some(({ start, end }) => (
    start[0] === 3 && start[1] === 4 && end[0] === 3.5 && end[1] === 4
  )))
})

test('applies the OccupancyGrid origin position and orientation to its cells', () => {
  const { context, transforms } = createContext()
  drawOccupancyMap(context, {
    info: {
      width: 1,
      height: 1,
      resolution: 0.25,
      origin: {
        position: { x: 2, y: -1 },
        orientation: { x: 0, y: 0, z: Math.SQRT1_2, w: Math.SQRT1_2 },
      },
    },
    data: [100],
  })

  assert.deepEqual(transforms[0], ['translate', 2, -1])
  assert.ok(Math.abs(transforms[1][1] - Math.PI / 2) < 1e-10)
})

test('fits the live view to known OccupancyGrid cells in the rotated map frame', () => {
  const bounds = getObservedMapBounds({
    info: {
      width: 3,
      height: 2,
      resolution: 0.5,
      origin: {
        position: { x: 1, y: -2 },
        orientation: { x: 0, y: 0, z: Math.SQRT1_2, w: Math.SQRT1_2 },
      },
    },
    data: [-1, 0, -1, -1, 100, -1],
  })

  assert.ok(Math.abs(bounds.x - 0) < 1e-10)
  assert.ok(Math.abs(bounds.y + 1.5) < 1e-10)
  assert.ok(Math.abs(bounds.width - 1) < 1e-10)
  assert.ok(Math.abs(bounds.height - 0.5) < 1e-10)
  assert.ok(Math.abs(bounds.centerX - 0.5) < 1e-10)
  assert.ok(Math.abs(bounds.centerY + 1.25) < 1e-10)
})

test('returns no observed bounds when the entire OccupancyGrid is unknown', () => {
  assert.equal(getObservedMapBounds({
    info: { width: 2, height: 2, resolution: 0.1 },
    data: [-1, -1, -1, -1],
  }), null)
})
