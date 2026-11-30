import assert from 'node:assert/strict'
import test from 'node:test'
import { createTable, mapGridSignature, parseSemanticMap } from './semanticMap.js'

test('migrates existing table annotations with chair IDs and confirmation metadata', () => {
  const parsed = parseSemanticMap({
    version: 1,
    frame: 'map',
    areas: [],
    tables: [{
      id: 'table_01',
      x: 1,
      y: 2,
      width: 1,
      length: 0.6,
      yaw: 0,
      chairs: [{ x: 1, y: 1.5 }],
    }],
    chairs: [],
  })

  assert.equal(parsed.tables[0].id, 'TABLE_01')
  assert.equal(parsed.tables[0].chairs[0].id, 'TABLE_01_CHAIR_01')
  assert.equal(parsed.tables[0].chairCount, 1)
  assert.equal(parsed.tables[0].detectionStatus, 'manual')
  assert.equal(parsed.tables[0].confirmationStatus, 'confirmed')
})

test('keeps map annotation identity stable as the OccupancyGrid expands', () => {
  const first = {
    info: {
      width: 40,
      height: 30,
      resolution: 0.05,
      origin: { position: { x: 0, y: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
    },
  }
  const expanded = {
    info: {
      width: 120,
      height: 100,
      resolution: 0.05,
      origin: { position: { x: -2, y: -3 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
    },
  }

  assert.equal(mapGridSignature(first, 'map'), mapGridSignature(expanded, 'map'))
  assert.notEqual(mapGridSignature(expanded, 'map'), mapGridSignature(expanded, 'odom'))
})

test('preserves observed map geometry with a manually assigned table ID', () => {
  const table = createTable({
    id: 'TABLE_01',
    x: 1.2,
    y: -0.5,
    width: 1,
    length: 0.8,
    mapGeometry: {
      source: 'occupancy_grid',
      observedArea: 0.8,
      observedPerimeter: 3.6,
      footprintArea: 0.8,
      rectangularity: 1,
      boundaryCoverage: 1,
      observedBoundaryCoverage: 1,
      confidence: 1,
      occupiedCellCount: 160,
    },
  })
  const parsed = parseSemanticMap({
    version: 1,
    frame: 'map',
    areas: [],
    tables: [table],
    chairs: [],
  })

  assert.equal(parsed.tables[0].id, 'TABLE_01')
  assert.equal(parsed.tables[0].mapGeometry.observedArea, 0.8)
  assert.equal(parsed.tables[0].mapGeometry.observedPerimeter, 3.6)
})
