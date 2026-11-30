import assert from 'node:assert/strict'
import test from 'node:test'
import {
  drawDetectedObjectFills,
  drawDetectedObjects,
  hitTestDetectedObject,
} from './DetectionLayer.js'

function contextWithCapturedLabels() {
  const labels = []
  const strokes = []
  const translations = []
  let fills = 0
  let closedPaths = 0
  let filledClosedPaths = 0
  let strokedClosedPaths = 0
  let currentPathClosed = false
  let currentPath = null
  const paths = []
  const context = {
    save() {},
    restore() {},
    beginPath() {
      currentPathClosed = false
      currentPath = { points: [], closed: false, filled: false, stroked: false }
      paths.push(currentPath)
    },
    moveTo(x, y) {
      currentPath?.points.push({ x, y })
    },
    lineTo(x, y) {
      currentPath?.points.push({ x, y })
    },
    closePath() {
      currentPathClosed = true
      closedPaths += 1
      if (currentPath) currentPath.closed = true
    },
    setLineDash(dash) {
      if (currentPath) currentPath.dash = [...dash]
    },
    fill() {
      fills += 1
      if (currentPathClosed) filledClosedPaths += 1
      if (currentPath) currentPath.filled = true
    },
    stroke() {
      if (currentPathClosed) strokedClosedPaths += 1
      if (currentPath) currentPath.stroked = true
    },
    translate(x, y) {
      translations.push({ x, y })
    },
    scale() {},
    fillText(label) {
      labels.push(label)
    },
  }
  Object.defineProperty(context, 'strokeStyle', {
    set(value) {
      strokes.push(value)
    },
  })
  return {
    context,
    labels,
    strokes,
    fills: () => fills,
    closedPaths: () => closedPaths,
    filledClosedPaths: () => filledClosedPaths,
    strokedClosedPaths: () => strokedClosedPaths,
    paths,
    translations,
  }
}

test('renders ROS object identity, dimensions, perimeter, and classification', () => {
  const { context, labels } = contextWithCapturedLabels()
  drawDetectedObjects(context, [{
    id: 'object_000001',
    classification: 'Possible Table',
    x: 1.25,
    y: -0.5,
    length: 1.2,
    width: 0.75,
    perimeter: 3.9,
    orientation: Math.PI / 4,
    rectangleValid: true,
    geometryStatus: 'FULLY_VALIDATED',
    boundaryClosed: true,
    boundary: [
      { x: 0, y: 0 },
      { x: 1, y: 0 },
      { x: 1, y: 1 },
      { x: 0, y: 1 },
    ],
  }], null, { pixelScale: 80, referencePoint: { x: 0, y: 0 } })

  assert.ok(labels.includes('TABLE · object_000001 · Possible Table'))
  assert.ok(labels.includes('L 1.20 m · W 0.75 m · P 3.90 m'))
})

test('uses distinct styles for possible tables and generic rectangles', () => {
  const { context, strokes } = contextWithCapturedLabels()
  const boundary = [
    { x: 0, y: 0 },
    { x: 1, y: 0 },
    { x: 1, y: 1 },
  ]
  const object = {
    id: 'object_1',
    x: 0.5,
    y: 0.5,
    length: 1,
    width: 0.5,
    perimeter: 3,
    orientation: 0,
    rectangleValid: true,
    boundary,
  }
  drawDetectedObjects(context, [
    { ...object, classification: 'Possible Table' },
    { ...object, classification: 'Rectangular Object' },
  ])

  assert.deepEqual(strokes, [
    '#42f078',
    '#42f078',
    '#65c8d8',
    '#65c8d8',
  ])
})

test('draws a validated rectangle with optional dimensions missing', () => {
  const { context, labels, strokes } = contextWithCapturedLabels()
  drawDetectedObjects(context, [{
    id: 'object_3',
    classification: 'Unclassified',
    x: 0.5,
    y: 0.5,
    length: null,
    width: null,
    perimeter: null,
    orientation: null,
    rectangleValid: true,
    boundary: [
      { x: 0, y: 0 },
      { x: 1, y: 0 },
    ],
  }])

  assert.deepEqual(strokes, ['#65c8d8'])
  assert.ok(labels.includes('object_3 · Unclassified'))
  assert.ok(labels.some((label) => /L — · W — · P —/.test(label)))
})

test('shows robot distance for Possible Table only when its pose is known', () => {
  const { context, labels } = contextWithCapturedLabels()
  const detection = {
    id: 'table_1',
    classification: 'Possible Table',
    x: 1,
    y: 1,
    length: 1.2,
    width: 0.7,
    perimeter: 3.8,
    orientation: 0,
    rectangleValid: true,
    distanceMeters: 1.41,
    boundary: [
      { x: 0, y: 0 },
      { x: 1, y: 0 },
      { x: 1, y: 1 },
    ],
  }

  drawDetectedObjects(context, [detection])

  assert.ok(labels.includes('D 1.41 m'))
})

test('closes and fills a complete validated boundary without requiring a repeated first point', () => {
  const { context, fills } = contextWithCapturedLabels()
  const boundary = [
    { x: 0, y: 0 },
    { x: 1, y: 0 },
    { x: 1, y: 1 },
    { x: 0, y: 1 },
  ]
  drawDetectedObjectFills(context, [
    { rectangleValid: true, classification: 'Rectangular Object', boundary: boundary.slice(0, 3), boundaryClosed: false },
    {
      rectangleValid: true,
      classification: 'Rectangular Object',
      boundary,
      boundaryClosed: false,
    },
    {
      rectangleValid: true,
      classification: 'Possible Table',
      boundary: [...boundary, boundary[0]],
      boundaryClosed: true,
    },
  ])

  assert.equal(fills(), 1)
})

test('draws a closed rectangular footprint at the measured position and dimensions', () => {
  const {
    context,
    filledClosedPaths,
    paths,
    strokedClosedPaths,
  } = contextWithCapturedLabels()
  const detection = {
    id: 'object_measured',
    classification: 'Rectangular Object',
    rectangleValid: true,
    x: 1,
    y: 2,
    length: 2,
    width: 1,
    orientation: 0,
    boundary: [
      { x: 0, y: 1.5 },
      { x: 2, y: 1.5 },
      { x: 2, y: 2.5 },
      { x: 0, y: 2.5 },
    ],
  }

  drawDetectedObjectFills(context, [detection])
  drawDetectedObjects(context, [detection])

  assert.equal(filledClosedPaths(), 1)
  assert.equal(strokedClosedPaths(), 1)
  assert.deepEqual(paths[0].points, detection.boundary)
  assert.equal(paths[0].closed, true)
  assert.equal(Math.max(...paths[0].points.map(({ x }) => x))
    - Math.min(...paths[0].points.map(({ x }) => x)), 2)
  assert.equal(Math.max(...paths[0].points.map(({ y }) => y))
    - Math.min(...paths[0].points.map(({ y }) => y)), 1)
})

test('renders every valid object in the detection array', () => {
  const { context, filledClosedPaths, strokedClosedPaths } = contextWithCapturedLabels()
  const boundary = [
    { x: -0.5, y: -0.25 },
    { x: 0.5, y: -0.25 },
    { x: 0.5, y: 0.25 },
    { x: -0.5, y: 0.25 },
  ]
  const detections = [
    {
      id: 'object_one',
      classification: 'Rectangular Object',
      rectangleValid: true,
      boundary,
    },
    {
      id: 'object_two',
      classification: 'Rectangular Object',
      rectangleValid: true,
      boundary: boundary.map(({ x, y }) => ({ x: x + 2, y: y + 1 })),
    },
  ]

  drawDetectedObjectFills(context, detections)
  drawDetectedObjects(context, detections)

  assert.equal(filledClosedPaths(), 2)
  assert.equal(strokedClosedPaths(), 2)
})

test('uses a dashed rotated footprint for incomplete validated geometry', () => {
  const { context, paths } = contextWithCapturedLabels()
  const detection = {
    id: 'object_partial',
    classification: 'Rectangular Object',
    rectangleValid: true,
    x: 2,
    y: -1,
    length: 2,
    width: 1,
    orientation: Math.PI / 2,
    geometryStatus: 'PARTIALLY_VALIDATED',
    boundary: [
      { x: 2, y: -1 },
      { x: 2.4, y: -1 },
      { x: 2.4, y: -0.7 },
    ],
  }

  drawDetectedObjectFills(context, [detection])
  drawDetectedObjects(context, [detection])

  const footprint = paths[0]
  assert.equal(footprint.closed, true)
  assert.equal(footprint.points.length, 4)
  assert.ok(paths[1].dash.length > 0)
  assert.equal(Math.max(...footprint.points.map(({ x }) => x))
    - Math.min(...footprint.points.map(({ x }) => x)), 1)
  assert.equal(Math.max(...footprint.points.map(({ y }) => y))
    - Math.min(...footprint.points.map(({ y }) => y)), 2)
  assert.deepEqual(paths[2].points, detection.boundary)
})

test('does not render a detection unless rectangle_valid was true', () => {
  const { context, fills, paths } = contextWithCapturedLabels()
  const detection = {
    id: 'not_valid',
    classification: 'Rectangular Object',
    rectangleValid: false,
    x: 0,
    y: 0,
    length: 1,
    width: 1,
    orientation: 0,
    boundary: [
      { x: -0.5, y: -0.5 },
      { x: 0.5, y: -0.5 },
      { x: 0.5, y: 0.5 },
      { x: -0.5, y: 0.5 },
    ],
  }

  drawDetectedObjectFills(context, [detection])
  drawDetectedObjects(context, [detection])

  assert.equal(fills(), 0)
  assert.equal(paths.length, 0)
})

test('keeps possible-table surfaces out of the generic canvas fill layer', () => {
  const { context, fills } = contextWithCapturedLabels()
  const table = {
    id: 'table_confirmed',
    classification: 'Possible Table',
    x: 0,
    y: 0,
    length: 1.2,
    width: 0.8,
    orientation: 0,
    rectangleValid: true,
    geometryStatus: 'FULLY_VALIDATED',
    boundaryClosed: true,
    boundary: [
      { x: -0.6, y: -0.4 },
      { x: 0.6, y: -0.4 },
      { x: 0.6, y: 0.4 },
      { x: -0.6, y: 0.4 },
      { x: -0.6, y: -0.4 },
    ],
  }

  drawDetectedObjectFills(context, [table])

  assert.equal(fills(), 0)
})

test('places labels outside measured boundaries and marks partially estimated geometry', () => {
  const { context, labels } = contextWithCapturedLabels()
  const translations = []
  context.translate = (x, y) => translations.push({ x, y })
  const detection = {
    id: 'object_partial',
    classification: 'Rectangular Object',
    x: 0.1,
    y: 0.5,
    length: 0.5,
    width: 0.3,
    perimeter: 1.6,
    orientation: 0,
    rectangleValid: true,
    dimensionsEstimated: true,
    geometryStatus: 'PARTIALLY_VALIDATED',
    geometryConfidence: 0.53,
    boundary: [
      { x: -0.2, y: 0.4 },
      { x: 0.2, y: 0.4 },
      { x: 0.2, y: 0.7 },
    ],
  }

  drawDetectedObjects(context, [detection], null, {
    pixelScale: 80,
    referencePoint: { x: 0, y: 0 },
  })

  assert.ok(labels.includes('PARTIAL · ESTIMATED FOOTPRINT'))
  assert.ok(labels.includes('CONF 0.53'))
  assert.ok(translations[0].y > 0.7)
})

test('selects only points inside or close to the observed ROS boundary', () => {
  const detection = {
    id: 'table_1',
    rectangleValid: true,
    boundaryClosed: true,
    boundary: [
      { x: 0, y: 0 },
      { x: 1, y: 0 },
      { x: 1, y: 1 },
      { x: 0, y: 1 },
    ],
  }

  assert.equal(hitTestDetectedObject({ x: 0.5, y: 0.5 }, [detection]), detection)
  assert.equal(hitTestDetectedObject({ x: 1.04, y: 0.5 }, [detection], 0.05), detection)
  assert.equal(hitTestDetectedObject({ x: 1.2, y: 0.5 }, [detection], 0.05), null)
})

test('selects inside a backend-classified tabletop using its rotated metric footprint', () => {
  const table = {
    id: 'table_2',
    classification: 'Possible Table',
    rectangleValid: true,
    x: 1,
    y: 2,
    length: 2,
    width: 1,
    orientation: Math.PI / 2,
    boundary: [
      { x: 10, y: 10 },
      { x: 11, y: 10 },
    ],
  }
  const rectangularObject = { ...table, classification: 'Rectangular Object' }

  assert.equal(hitTestDetectedObject({ x: 1, y: 2.75 }, [table]), table)
  assert.equal(
    hitTestDetectedObject({ x: 1, y: 2.75 }, [rectangularObject]),
    rectangularObject,
  )
})
