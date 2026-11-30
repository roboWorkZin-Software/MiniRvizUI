import assert from 'node:assert/strict'
import test from 'node:test'
import {
  applyDetectionMarkerArray,
  annotateDetectionBoundaries,
  filterDetectionsByMarkers,
  isDetectionMessageFresh,
  normalizeDetectionArray,
  transformDetectionArray,
} from './RosMessages.js'
import { ROS_SERVICES, ROS_TOPICS } from './RosTopics.js'

function detection(overrides = {}) {
  return {
    header: { frame_id: 'laser_frame', stamp: { sec: 10, nanosec: 25 } },
    object_id: 'cluster_1',
    classification: 'Possible Table',
    position_x: 1,
    position_y: 2,
    length: 1.2,
    width: 0.75,
    perimeter: 3.9,
    orientation: 0.2,
    rectangle_valid: true,
    boundary: [
      { x: 0.4, y: 1.5 },
      { x: 1.6, y: 1.5 },
      { x: 1.6, y: 2.5 },
      { x: 0.4, y: 2.5 },
    ],
    ...overrides,
  }
}

function detectionMessage(detections = [detection()]) {
  return {
    header: { frame_id: 'laser_frame', stamp: { sec: 10, nanosec: 25 } },
    detections,
  }
}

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

test('normalizes detection metadata and actual boundary points', () => {
  const parsed = normalizeDetectionArray(detectionMessage())

  assert.equal(parsed.frameId, 'laser_frame')
  assert.equal(parsed.stamp, 10.000000025)
  assert.equal(parsed.invalidCount, 0)
  assert.deepEqual(parsed.detections[0], {
    id: 'cluster_1',
    classification: 'Possible Table',
    x: 1,
    y: 2,
    length: 1.2,
    width: 0.75,
    perimeter: 3.9,
    orientation: 0.2,
    positionEstimated: false,
    rectangleValid: true,
    boundary: [
      { x: 0.4, y: 1.5 },
      { x: 1.6, y: 1.5 },
      { x: 1.6, y: 2.5 },
      { x: 0.4, y: 2.5 },
    ],
    frameId: 'laser_frame',
    stamp: 10.000000025,
    sourceIndex: 0,
  })
})

test('configures both detection topics with their ROS message types', () => {
  assert.deepEqual(ROS_TOPICS.detections, {
    name: '/pengro/detections',
    messageType: 'pengro_interfaces/msg/ObjectDetectionArray',
  })
  assert.deepEqual(ROS_TOPICS.detectionMarkers, {
    name: '/pengro/detections/markers',
    messageType: 'visualization_msgs/msg/MarkerArray',
  })
  assert.deepEqual(ROS_SERVICES.publishers, {
    name: '/rosapi/publishers',
    serviceType: 'rosapi_msgs/srv/Publishers',
  })
  assert.deepEqual(ROS_SERVICES.slamReset, {
    name: '/slam_toolbox/reset',
    serviceType: 'slam_toolbox/srv/Reset',
  })
  assert.deepEqual(ROS_SERVICES.slamPause, {
    name: '/slam_toolbox/pause_new_measurements',
    serviceType: 'slam_toolbox/srv/Pause',
  })
  assert.deepEqual(ROS_SERVICES.slamSaveMap, {
    name: '/slam_toolbox/save_map',
    serviceType: 'slam_toolbox/srv/SaveMap',
  })
  assert.deepEqual(ROS_SERVICES.slamSerializeMap, {
    name: '/slam_toolbox/serialize_map',
    serviceType: 'slam_toolbox/srv/SerializePoseGraph',
  })
  assert.deepEqual(ROS_SERVICES.slamDeserializeMap, {
    name: '/slam_toolbox/deserialize_map',
    serviceType: 'slam_toolbox/srv/DeserializePoseGraph',
  })
  assert.deepEqual(ROS_SERVICES.mapStorage, {
    name: '/pengro/map_storage',
    serviceType: 'pengro_interfaces/srv/ManageOccupancyMap',
  })
  assert.deepEqual(ROS_SERVICES.exploration, {
    name: '/pengro/exploration',
    serviceType: 'pengro_interfaces/srv/ManageExploration',
  })
  assert.deepEqual(ROS_SERVICES.serviceDiscovery, {
    name: '/rosapi/services',
    serviceType: 'rosapi_msgs/srv/Services',
  })
})

test('rejects malformed arrays and filters invalid objects safely', () => {
  assert.equal(normalizeDetectionArray({ detections: {} }), null)
  const missingFrame = normalizeDetectionArray({
    header: { frame_id: 42 },
    detections: [detection({ header: { frame_id: 42 } })],
  })
  assert.equal(missingFrame.frameId, '')
  assert.equal(missingFrame.invalidCount, 1)
  const parsed = normalizeDetectionArray(detectionMessage([
    detection({ rectangle_valid: false }),
    detection({ classification: 'Unknown' }),
    detection({ boundary: [{ x: 0, y: Number.NaN }] }),
    detection({ object_id: '' }),
  ]))

  assert.equal(parsed.detections.length, 1)
  assert.equal(parsed.detections[0].classification, 'Unknown')
  assert.equal(parsed.invalidCount, 3)
})

test('keeps validated rectangles with unknown classification and absent optional geometry fields', () => {
  const parsed = normalizeDetectionArray(detectionMessage([
    detection({
      classification: 'Rectangle',
      position_x: undefined,
      position_y: undefined,
      length: undefined,
      width: undefined,
      perimeter: undefined,
      orientation: undefined,
    }),
  ]))

  assert.equal(parsed.invalidCount, 0)
  assert.equal(parsed.detections.length, 1)
  assert.equal(parsed.detections[0].classification, 'Rectangle')
  assert.equal(parsed.detections[0].positionEstimated, true)
  assert.equal(parsed.detections[0].length, null)
  assert.equal(parsed.detections[0].width, null)
  assert.equal(parsed.detections[0].perimeter, null)
  assert.equal(parsed.detections[0].orientation, null)
  assert.deepEqual(parsed.detections[0].boundary, detection().boundary)
})

test('empty detection arrays remain valid and do not invent objects', () => {
  const parsed = normalizeDetectionArray(detectionMessage([]))

  assert.deepEqual(parsed.detections, [])
  assert.equal(parsed.invalidCount, 0)
  assert.deepEqual(normalizeDetectionArray({ detections: [] }).detections, [])
})

test('transforms center and every boundary point only through a valid TF chain', () => {
  const parsed = normalizeDetectionArray(detectionMessage())
  const result = transformDetectionArray(parsed.detections, 'map', {
    transforms: [transform('map', 'laser_frame', 1, 2, Math.PI / 2)],
  })

  assert.equal(result.waitingForTransform, 0)
  assert.equal(result.detections[0].frameId, 'map')
  assert.ok(Math.abs(result.detections[0].x + 1) < 1e-10)
  assert.ok(Math.abs(result.detections[0].y - 3) < 1e-10)
  assert.ok(Math.abs(result.detections[0].orientation - (0.2 + Math.PI / 2)) < 1e-10)
  assert.ok(Math.abs(result.detections[0].boundary[0].x - (-0.5)) < 1e-10)
  assert.ok(Math.abs(result.detections[0].boundary[0].y - 2.4) < 1e-10)
})

test('leaves detections undrawn while their source-to-map transform is missing', () => {
  const parsed = normalizeDetectionArray(detectionMessage())
  const result = transformDetectionArray(parsed.detections, 'map', { transforms: [] })

  assert.deepEqual(result.detections, [])
  assert.equal(result.waitingForTransform, 1)
})

test('uses identity only when detection and target frame names match', () => {
  const parsed = normalizeDetectionArray(detectionMessage())
  const result = transformDetectionArray(parsed.detections, 'laser_frame', null)

  assert.equal(result.waitingForTransform, 0)
  assert.equal(result.detections[0].x, 1)
  assert.equal(result.detections[0].y, 2)
})

test('applies marker ADD, DELETE, and DELETEALL actions to detection IDs', () => {
  const first = normalizeDetectionArray(detectionMessage([
    detection({ object_id: 'cluster_1' }),
    detection({ object_id: 'cluster_2' }),
  ])).detections
  const withMarkers = applyDetectionMarkerArray(new Map(), {
    markers: [
      { ns: 'pengro_detections', id: 0, type: 4, action: 0 },
      { ns: 'pengro_detections', id: 2, type: 4, action: 0 },
      { ns: 'pengro_detections', id: 1, type: 9, action: 0 },
    ],
  })

  assert.deepEqual(filterDetectionsByMarkers(first, withMarkers), first)
  const afterDelete = applyDetectionMarkerArray(withMarkers, {
    markers: [{ ns: 'pengro_detections', id: 0, type: 4, action: 2 }],
  })
  assert.deepEqual(filterDetectionsByMarkers(first, afterDelete), [first[1]])
  const afterDeleteAll = applyDetectionMarkerArray(afterDelete, {
    markers: [{ ns: '', id: 0, type: 0, action: 3 }],
  })
  assert.deepEqual(filterDetectionsByMarkers(first, afterDeleteAll), [])
  assert.equal(applyDetectionMarkerArray(new Map(), {}), null)
})

test('preserves open partial boundaries and closes only complete marker loops', () => {
  const detections = normalizeDetectionArray(detectionMessage([
    detection({ object_id: 'object_1' }),
    detection({ object_id: 'object_2' }),
  ])).detections
  const markers = applyDetectionMarkerArray(new Map(), {
    markers: [
      {
        ns: 'pengro_detections',
        id: 0,
        type: 4,
        action: 0,
        points: [
          { x: 0, y: 0 },
          { x: 1, y: 0 },
          { x: 1, y: 1 },
          { x: 0, y: 1 },
          { x: 0, y: 0 },
        ],
      },
      {
        ns: 'pengro_detections',
        id: 2,
        type: 4,
        action: 0,
        points: [
          { x: 0, y: 0 },
          { x: 1, y: 0 },
          { x: 1, y: 1 },
          { x: 2, y: 1 },
        ],
      },
    ],
  })

  assert.deepEqual(
    filterDetectionsByMarkers(detections, markers)
      .map(({ boundaryClosed }) => boundaryClosed),
    [true, false],
  )
})

test('reads geometry confidence and estimated dimensions from backend marker metadata', () => {
  const detections = normalizeDetectionArray(detectionMessage([
    detection({
      classification: 'Rectangular Object',
      boundary: [
        { x: 0, y: 0 },
        { x: 1, y: 0 },
        { x: 1, y: 1 },
      ],
    }),
  ])).detections
  const markers = applyDetectionMarkerArray(new Map(), {
    markers: [
      {
        ns: 'pengro_detections',
        id: 0,
        type: 4,
        action: 0,
        points: [
          { x: 0, y: 0 },
          { x: 1, y: 0 },
          { x: 1, y: 1 },
        ],
      },
      {
        ns: 'pengro_detections',
        id: 1,
        type: 9,
        action: 0,
        text: 'PARTIALLY_VALIDATED confidence=0.53 | dimensions=ESTIMATED_FROM_VISIBLE_SIDES | position=ESTIMATED | perimeter=ESTIMATED',
      },
    ],
  })
  const [annotated] = annotateDetectionBoundaries(detections, markers)

  assert.equal(annotated.geometryStatus, 'PARTIALLY_VALIDATED')
  assert.equal(annotated.geometryConfidence, 0.53)
  assert.equal(annotated.dimensionsEstimated, true)
  assert.equal(annotated.positionEstimated, true)
  assert.equal(annotated.perimeterEstimated, true)
  assert.equal(annotated.boundaryClosed, false)
})

test('keeps transformed detection boundaries instead of replacing them with source-frame marker points', () => {
  const detections = normalizeDetectionArray(detectionMessage()).detections
  const transformed = transformDetectionArray(
    detections,
    'base_link',
    { transforms: [transform('base_link', 'laser_frame', 4, -2, Math.PI / 2)] },
  ).detections
  const sourceBoundary = detections[0].boundary
  const markers = applyDetectionMarkerArray(new Map(), {
    markers: [{
      ns: 'pengro_detections',
      id: 0,
      type: 4,
      action: 0,
      points: [...sourceBoundary, sourceBoundary[0]],
    }],
  })

  const [annotated] = annotateDetectionBoundaries(transformed, markers)

  assert.deepEqual(annotated.boundary, transformed[0].boundary)
  assert.notDeepEqual(annotated.boundary, sourceBoundary)
  assert.equal(annotated.boundaryClosed, true)
})

test('marker absence never filters a validated detection from its own boundary message', () => {
  const detections = normalizeDetectionArray(detectionMessage()).detections

  assert.deepEqual(annotateDetectionBoundaries(detections, new Map()), [
    { ...detections[0], boundaryClosed: false },
  ])
})

test('marks messages stale after the receipt-time freshness window', () => {
  assert.equal(isDetectionMessageFresh(1000, 2499), true)
  assert.equal(isDetectionMessageFresh(1000, 2501), false)
  assert.equal(isDetectionMessageFresh(null, 1200), false)
})
