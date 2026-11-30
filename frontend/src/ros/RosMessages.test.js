import assert from 'node:assert/strict'
import test from 'node:test'
import {
  frameOriginInMap,
  scanToFramePoints,
  scanToMapPoints,
  scanToSensorPoints,
} from './RosMessages.js'

test('projects only finite, in-range LaserScan measurements into sensor coordinates', () => {
  const scan = {
    header: { frame_id: 'laser_frame' },
    ranges: [1, Infinity, NaN, 0.05, 12.1, 2, 12],
    range_min: 0.1,
    range_max: 12,
    angle_min: 0,
    angle_increment: Math.PI / 2,
  }

  const points = scanToSensorPoints(scan)
  assert.equal(points.length, 3)
  assert.ok(Math.abs(points[0].x - 1) < 1e-10)
  assert.ok(Math.abs(points[0].y) < 1e-10)
  assert.ok(Math.abs(points[1].x) < 1e-10)
  assert.ok(Math.abs(points[1].y - 2) < 1e-10)
  assert.ok(Math.abs(points[2].x + 12) < 1e-10)
  assert.ok(Math.abs(points[2].y) < 1e-10)
})

test('rejects zero range when the configured minimum is zero', () => {
  const points = scanToSensorPoints({
    ranges: [0],
    range_min: 0,
    range_max: 12,
    angle_min: 0,
    angle_increment: 0.1,
  })

  assert.deepEqual(points, [])
})

test('transforms scan points from laser coordinates into the map frame', () => {
  const scan = {
    header: { frame_id: 'laser_frame' },
    ranges: [1],
    range_min: 0.1,
    range_max: 12,
    angle_min: 0,
    angle_increment: 0.1,
  }
  const tfMessage = {
    transforms: [{
      header: { frame_id: 'base_link' },
      child_frame_id: 'laser_frame',
      transform: {
        translation: { x: 1, y: 2, z: 0 },
        rotation: { x: 0, y: 0, z: Math.sin(Math.PI / 4), w: Math.cos(Math.PI / 4) },
      },
    }],
  }

  const [point] = scanToMapPoints(scan, 'base_link', tfMessage)
  assert.ok(Math.abs(point.x - 1) < 1e-10)
  assert.ok(Math.abs(point.y - 3) < 1e-10)
})

test('transforms scan points into the actual robot base frame when TF is available', () => {
  const scan = {
    header: { frame_id: 'laser_frame' },
    ranges: [1],
    range_min: 0.1,
    range_max: 12,
    angle_min: 0,
    angle_increment: 0.1,
  }
  const tfMessage = {
    transforms: [{
      header: { frame_id: 'base_link' },
      child_frame_id: 'laser_frame',
      transform: {
        translation: { x: 0.2, y: 0.1, z: 0 },
        rotation: { x: 0, y: 0, z: 0, w: 1 },
      },
    }],
  }

  const [point] = scanToFramePoints(scan, 'base_link', tfMessage)
  assert.ok(Math.abs(point.x - 1.2) < 1e-10)
  assert.ok(Math.abs(point.y - 0.1) < 1e-10)
})

test('resolves the robot and laser origins through the same map TF chain', () => {
  const tfMessage = {
    transforms: [
      {
        header: { frame_id: 'map' },
        child_frame_id: 'odom',
        transform: {
          translation: { x: 3, y: -2, z: 0 },
          rotation: { x: 0, y: 0, z: Math.sin(Math.PI / 4), w: Math.cos(Math.PI / 4) },
        },
      },
      {
        header: { frame_id: 'odom' },
        child_frame_id: 'base_link',
        transform: {
          translation: { x: 1, y: 0, z: 0 },
          rotation: { x: 0, y: 0, z: Math.sin(Math.PI / 8), w: Math.cos(Math.PI / 8) },
        },
      },
      {
        header: { frame_id: 'base_link' },
        child_frame_id: 'laser_frame',
        transform: {
          translation: { x: 0, y: 0, z: 0 },
          rotation: { x: 0, y: 0, z: 0, w: 1 },
        },
      },
    ],
  }

  const basePose = frameOriginInMap('base_link', 'map', tfMessage)
  const laserPose = frameOriginInMap('laser_frame', 'map', tfMessage)

  assert.ok(basePose)
  assert.ok(laserPose)
  assert.ok(Math.abs(basePose.x - 3) < 1e-10)
  assert.ok(Math.abs(basePose.y + 1) < 1e-10)
  assert.ok(Math.abs(basePose.yaw - 3 * Math.PI / 4) < 1e-10)
  assert.ok(Math.abs(laserPose.x - basePose.x) < 1e-10)
  assert.ok(Math.abs(laserPose.y - basePose.y) < 1e-10)
  assert.ok(Math.abs(laserPose.yaw - basePose.yaw) < 1e-10)
})
