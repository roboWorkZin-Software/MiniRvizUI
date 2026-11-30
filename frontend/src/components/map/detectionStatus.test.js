import assert from 'node:assert/strict'
import test from 'node:test'
import { getDetectionStatusPresentation } from './detectionStatus.js'

test('reports bridge disconnection separately from detection-topic waiting', () => {
  const disconnected = getDetectionStatusPresentation({
    bridgeConnected: false,
    detectionStatus: { state: 'waiting', topicConnected: false },
    mapReady: true,
  })
  const waiting = getDetectionStatusPresentation({
    bridgeConnected: true,
    detectionStatus: { state: 'waiting', topicConnected: false },
    mapReady: true,
  })

  assert.equal(disconnected.label, 'ROS BRIDGE DISCONNECTED')
  assert.match(waiting.label, /WAITING FOR \/pengro\/detections/)
  assert.notEqual(waiting.className, 'detection-disconnected')
})

test('distinguishes an unavailable topic from an available topic with no message yet', () => {
  const unavailable = getDetectionStatusPresentation({
    bridgeConnected: true,
    detectionStatus: { state: 'waiting', topicConnected: false, topicAvailable: false },
    mapReady: true,
  })
  const available = getDetectionStatusPresentation({
    bridgeConnected: true,
    detectionStatus: { state: 'waiting', topicConnected: false, topicAvailable: true },
    mapReady: true,
  })

  assert.match(unavailable.label, /TOPIC UNAVAILABLE/)
  assert.match(available.label, /WAITING FOR FIRST MESSAGE/)
})

test('reports an empty live array as no tables rather than a disconnected topic', () => {
  const status = getDetectionStatusPresentation({
    bridgeConnected: true,
    detectionStatus: {
      state: 'live',
      topicConnected: true,
      markerTopicConnected: true,
      receivedObjectCount: 0,
      invalidCount: 0,
    },
    detections: [],
    mapReady: true,
  })

  assert.equal(status.className, 'detection-live')
  assert.match(status.label, /NO TABLES DETECTED/)
  assert.match(status.label, /\/pengro\/detections LIVE/)
})

test('uses the ROS classification and identifies sensor-frame display', () => {
  const status = getDetectionStatusPresentation({
    bridgeConnected: true,
    detectionStatus: {
      state: 'live',
      topicConnected: true,
      markerTopicConnected: false,
      receivedObjectCount: 1,
      invalidCount: 0,
    },
    detections: [{ classification: 'Possible Table' }],
    mapReady: false,
    sensorFrame: 'laser_frame',
  })

  assert.match(status.label, /POSSIBLE TABLES DETECTED · 1/)
  assert.match(status.label, /SENSOR FRAME laser_frame/)
  assert.match(status.label, /USING DETECTION BOUNDARIES/)
})

test('does not claim a table for rectangular-object classifications', () => {
  const status = getDetectionStatusPresentation({
    bridgeConnected: true,
    detectionStatus: {
      state: 'live',
      topicConnected: true,
      markerTopicConnected: true,
      receivedObjectCount: 1,
      invalidCount: 0,
    },
    detections: [{ classification: 'Rectangular Object' }],
    mapReady: true,
  })

  assert.match(status.label, /RECTANGULAR OBJECTS DETECTED · 1/)
  assert.match(status.label, /NO TABLES/)
})
