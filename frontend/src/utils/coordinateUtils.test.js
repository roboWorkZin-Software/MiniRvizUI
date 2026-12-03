import assert from 'node:assert/strict'
import test from 'node:test'
import {
  buildTransformGraph,
  lookupTransform,
  normalizeMap,
  transformPoint,
  worldPoseToScreenMatrix,
  initialPoseMessage,
} from './coordinateUtils.js'

function transform(parent, child, x, y, yaw) {
  return {
    header: { frame_id: parent },
    child_frame_id: child,
    transform: {
      translation: { x, y, z: 0 },
      rotation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) },
    },
  }
}

test('looks up source-to-target transforms across a TF chain', () => {
  const tfMessage = {
    transforms: [
      transform('base_link', 'laser_frame', 0.25, -0.1, Math.PI / 2),
      transform('odom', 'base_link', 1, 2, 0.5),
      transform('map', 'odom', 5, -2, -0.2),
    ],
  }
  const point = { x: 1, y: 0 }
  const expected = [
    transformPoint(point, { x: 0.25, y: -0.1, yaw: Math.PI / 2 }),
    transformPoint(
      transformPoint(point, { x: 0.25, y: -0.1, yaw: Math.PI / 2 }),
      { x: 1, y: 2, yaw: 0.5 },
    ),
  ]
  const expectedInMap = transformPoint(
    expected[1],
    { x: 5, y: -2, yaw: -0.2 },
  )
  const transformToMap = lookupTransform(buildTransformGraph(tfMessage), 'laser_frame', 'map')
  const actual = transformPoint(point, transformToMap)

  assert.ok(Math.abs(actual.x - expectedInMap.x) < 1e-10)
  assert.ok(Math.abs(actual.y - expectedInMap.y) < 1e-10)
})

test('does not treat incomplete or zero-quaternion TF data as an identity edge', () => {
  const graph = buildTransformGraph({
    transforms: [
      transform('map', 'laser_frame', 0, 0, 0),
      {
        header: { frame_id: 'map' },
        child_frame_id: 'invalid_frame',
        transform: {
          translation: { x: Number.NaN, y: 0, z: 0 },
          rotation: { x: 0, y: 0, z: 0, w: 0 },
        },
      },
    ],
  })

  assert.equal(lookupTransform(graph, 'laser_frame', 'map')?.yaw, 0)
  assert.equal(lookupTransform(graph, 'invalid_frame', 'map'), null)
})

test('maps pose and local tabletop axes into top-view screen coordinates', () => {
  const matrix = worldPoseToScreenMatrix(
    { x: 1, y: 2, yaw: Math.PI / 2 },
    {
      width: 200,
      height: 100,
      scale: 10,
      centerX: 0,
      centerY: 0,
    },
  )

  assert.ok(matrix)
  const [a, b, c, d, e, f] = matrix
  const screenPoint = (x, y) => ({
    x: a * x + c * y + e,
    y: b * x + d * y + f,
  })

  assert.deepEqual(screenPoint(0, 0), { x: 110, y: 30 })
  const lengthAxis = screenPoint(1, 0)
  assert.ok(Math.abs(lengthAxis.x - 110) < 1e-10)
  assert.ok(Math.abs(lengthAxis.y - 20) < 1e-10)
  const widthAxis = screenPoint(0, 1)
  assert.ok(Math.abs(widthAxis.x - 100) < 1e-10)
  assert.ok(Math.abs(widthAxis.y - 30) < 1e-10)
})

test('rejects invalid pose or view values instead of fabricating screen coordinates', () => {
  assert.equal(worldPoseToScreenMatrix(
    { x: 1, y: 2, yaw: Number.NaN },
    {
      width: 200,
      height: 100,
      scale: 10,
      centerX: 0,
      centerY: 0,
    },
  ), null)
})

test('builds an /initialpose-compatible map-frame message with yaw heading', () => {
  const message = initialPoseMessage({ x: 1.25, y: -0.5, yaw: Math.PI / 2 }, 'map')
  assert.equal(message.header.frame_id, 'map')
  assert.deepEqual(message.header.stamp, { sec: 0, nanosec: 0 })
  assert.deepEqual(message.pose.pose.position, { x: 1.25, y: -0.5, z: 0 })
  assert.equal(message.pose.covariance.length, 36)
  assert.ok(Math.abs(message.pose.pose.orientation.z - Math.SQRT1_2) < 1e-10)
  assert.ok(Math.abs(message.pose.pose.orientation.w - Math.SQRT1_2) < 1e-10)
  assert.equal(initialPoseMessage({ x: 1, y: 2, yaw: Number.NaN }), null)
})

function occupancyGridFixture() {
  return {
    header: {
      frame_id: 'map',
      stamp: { sec: 12, nanosec: 345 },
    },
    info: {
      map_load_time: { sec: 8, nanosec: 910 },
      width: 2,
      height: 2,
      resolution: 0.05,
      origin: {
        position: { x: 1, y: -2, z: 0 },
        orientation: { x: 0, y: 0, z: 0, w: 1 },
      },
    },
    data: [0, 100, -1, 50],
  }
}

test('normalizes an OccupancyGrid fixture without changing metadata or cells', () => {
  const message = occupancyGridFixture()

  assert.deepEqual(normalizeMap(message, 'map'), {
    info: message.info,
    data: message.data,
    frame: 'map',
    stamp: message.header.stamp,
  })
})

test('rejects OccupancyGrid fixtures with invalid dimensions, timestamps or frames', () => {
  const invalidLength = occupancyGridFixture()
  invalidLength.data.pop()
  assert.equal(normalizeMap(invalidLength), null)

  const invalidWidth = occupancyGridFixture()
  invalidWidth.info.width = 0
  assert.equal(normalizeMap(invalidWidth), null)

  const invalidResolution = occupancyGridFixture()
  invalidResolution.info.resolution = 0
  assert.equal(normalizeMap(invalidResolution), null)

  const invalidTimestamp = occupancyGridFixture()
  invalidTimestamp.header.stamp.nanosec = 1_000_000_000
  assert.equal(normalizeMap(invalidTimestamp), null)

  const zeroLiveTimestamp = occupancyGridFixture()
  zeroLiveTimestamp.header.stamp = { sec: 0, nanosec: 0 }
  assert.ok(normalizeMap(zeroLiveTimestamp))
  assert.equal(normalizeMap(zeroLiveTimestamp, 'map', true), null)

  const wrongFrame = occupancyGridFixture()
  wrongFrame.header.frame_id = 'odom'
  assert.equal(normalizeMap(wrongFrame, 'map'), null)

  const missingFrame = occupancyGridFixture()
  delete missingFrame.header.frame_id
  assert.equal(normalizeMap(missingFrame), null)
})

test('accepts unknown cells and rejects invalid occupancy values and origins', () => {
  const valid = occupancyGridFixture()
  assert.deepEqual(normalizeMap(valid)?.data, [0, 100, -1, 50])

  const invalidOccupancy = occupancyGridFixture()
  invalidOccupancy.data[0] = 101
  assert.equal(normalizeMap(invalidOccupancy), null)

  const invalidOrigin = occupancyGridFixture()
  invalidOrigin.info.origin.position.z = Number.NaN
  assert.equal(normalizeMap(invalidOrigin), null)

  const invalidMapLoadTime = occupancyGridFixture()
  invalidMapLoadTime.info.map_load_time.nanosec = -1
  assert.equal(normalizeMap(invalidMapLoadTime), null)

  const zeroQuaternion = occupancyGridFixture()
  zeroQuaternion.info.origin.orientation = { x: 0, y: 0, z: 0, w: 0 }
  assert.equal(normalizeMap(zeroQuaternion), null)
})
