import assert from 'node:assert/strict'
import test from 'node:test'
import {
  hasDuplicateCheckpointId,
  isCheckpoint,
  loadAllCheckpoints,
  loadCheckpoints,
  saveCheckpoints,
  suggestCheckpointId,
} from './checkpointStore.js'

test('accepts complete map-scoped checkpoint records', () => {
  assert.equal(isCheckpoint({
    mapId: 'warehouse',
    id: 'TABLE_01',
    name: 'Table Space 01',
    category: 'Table',
    x: 1.25,
    y: -0.75,
    yaw: 0.4,
    createdAt: '2026-12-01T12:00:00.000Z',
  }), true)
})

test('rejects duplicate checkpoint IDs while allowing an edited checkpoint to keep its ID', () => {
  const checkpoints = [
    { id: 'TABLE_01' },
    { id: 'KITCHEN' },
  ]
  assert.equal(hasDuplicateCheckpointId(checkpoints, 'table_01'), true)
  assert.equal(hasDuplicateCheckpointId(checkpoints, 'TABLE_01', 'TABLE_01'), false)
  assert.equal(hasDuplicateCheckpointId(checkpoints, 'KITCHEN_02'), false)
})

test('suggests the first unused ID for the selected checkpoint category', () => {
  const checkpoints = [
    { id: 'TABLE_01' },
    { id: 'TABLE_03' },
    { id: 'DOCK_01' },
  ]
  assert.equal(suggestCheckpointId(checkpoints, 'Table'), 'TABLE_02')
  assert.equal(suggestCheckpointId(checkpoints, 'Docking Station'), 'DOCK_02')
  assert.equal(suggestCheckpointId(checkpoints, 'Kitchen'), 'KITCHEN_01')
})

test('persists checkpoints separately for each saved map', () => {
  const originalStorage = Object.getOwnPropertyDescriptor(globalThis, 'localStorage')
  const records = new Map()
  const storage = {
    getItem: (key) => records.get(key) ?? null,
    setItem: (key, value) => records.set(key, value),
    key: (index) => [...records.keys()][index] ?? null,
    get length() { return records.size },
  }
  Object.defineProperty(globalThis, 'localStorage', {
    configurable: true,
    value: storage,
  })
  try {
    const checkpoint = {
      mapId: 'warehouse',
      id: 'TABLE_01',
      name: 'Table 01',
      category: 'Table',
      x: 1,
      y: 2,
      yaw: 0,
      createdAt: '2026-12-01T12:00:00.000Z',
    }
    saveCheckpoints('warehouse', [checkpoint])
    const officeCheckpoint = { ...checkpoint, mapId: 'office', id: 'KITCHEN_01' }
    saveCheckpoints('office', [officeCheckpoint])
    assert.deepEqual(loadCheckpoints('warehouse'), [checkpoint])
    assert.deepEqual(loadCheckpoints('office'), [officeCheckpoint])
    assert.deepEqual(loadAllCheckpoints(), [checkpoint, officeCheckpoint])
    assert.throws(() => saveCheckpoints('warehouse', [
      checkpoint,
      { ...checkpoint, id: 'table_01' },
    ]), /unique/)
  } finally {
    if (originalStorage) Object.defineProperty(globalThis, 'localStorage', originalStorage)
    else delete globalThis.localStorage
  }
})
