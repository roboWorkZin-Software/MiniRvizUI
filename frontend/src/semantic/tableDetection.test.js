import assert from 'node:assert/strict'
import test from 'node:test'
import { detectTableCandidates } from './tableDetection.js'

function occupancyMap() {
  const width = 12
  const height = 12
  const data = new Int8Array(width * height)
  for (let y = 3; y < 7; y += 1) {
    for (let x = 2; x < 8; x += 1) data[y * width + x] = 100
  }
  return {
    info: {
      width,
      height,
      resolution: 0.1,
      origin: {
        position: { x: 1, y: 2 },
        orientation: { x: 0, y: 0, z: 0, w: 1 },
      },
    },
    data,
    frame: 'map',
  }
}

test('finds size-filtered candidates and maps their centers to the map origin', () => {
  const [candidate] = detectTableCandidates(occupancyMap(), { minSize: 0.35, maxSize: 1 })

  assert.ok(Math.abs(candidate.width - 0.6) < 1e-10)
  assert.ok(Math.abs(candidate.length - 0.4) < 1e-10)
  assert.ok(Math.abs(candidate.x - 1.5) < 1e-10)
  assert.ok(Math.abs(candidate.y - 2.5) < 1e-10)
  assert.equal(candidate.confirmationStatus, 'unconfirmed')
})

test('excludes candidates outside the configured size range and existing annotations', () => {
  const map = occupancyMap()
  assert.deepEqual(detectTableCandidates(map, { minSize: 0.7, maxSize: 1 }), [])
  assert.deepEqual(detectTableCandidates(map, {
    minSize: 0.35,
    maxSize: 1,
    existingTables: [{ x: 1.5, y: 2.5, width: 0.6, length: 0.4, yaw: 0 }],
  }), [])
})
