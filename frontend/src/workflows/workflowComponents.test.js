import assert from 'node:assert/strict'
import test from 'node:test'
import {
  createWorkflowNode,
  getMissingCheckpointReferences,
  getWorkflowComponentGroups,
  getWorkflowSavedMapGroups,
} from './workflowComponents.js'

test('builds sidebar components only from saved map annotations and checkpoints', () => {
  const groups = getWorkflowComponentGroups({
    areas: [
      { id: 'DINING_AREA', label: 'Dining Area', type: 'dining', x: 1, y: 2 },
      { id: 'ENTRANCE_01', label: 'Entrance', type: 'entrance', kind: 'marker', x: 0, y: 0 },
    ],
    tables: [{ id: 'TABLE_02', x: 3, y: 4, yaw: 0.2 }],
  }, [{
    id: 'DOCK_01',
    name: 'Robot Dock',
    category: 'Docking Station',
    mapId: 'warehouse',
    x: 0.5,
    y: 1.5,
    yaw: 0,
  }], 'warehouse')

  assert.deepEqual(groups[0].components.map(({ label }) => label), ['Dining Area'])
  assert.deepEqual(groups[1].components.map(({ id }) => id), ['ENTRANCE_01', 'TABLE_02'])
  assert.deepEqual(groups.find(({ id }) => id === 'checkpoints-docking-station')
    .components.map(({ id }) => id), ['DOCK_01'])
  assert.equal(getWorkflowComponentGroups({ areas: [], tables: [] }, [], '')[0].components.length, 0)
})

test('exposes no built-in physical locations or return-to-dock action without saved data', () => {
  const groups = getWorkflowComponentGroups(null, [], '')
  const components = groups.flatMap(({ components: groupComponents }) => groupComponents)

  assert.deepEqual(groups.find(({ id }) => id === 'rooms').components, [])
  assert.deepEqual(groups.find(({ id }) => id === 'locations').components, [])
  assert.deepEqual(groups.find(({ id }) => id === 'checkpoints').components, [])
  assert.deepEqual(groups.map(({ id }) => id), ['rooms', 'locations', 'checkpoints', 'opencv'])
  assert.deepEqual(components.map(({ type }) => type), ['opencv'])
})

test('groups saved rooms and checkpoints under their own maps with map references intact', () => {
  const savedMaps = getWorkflowSavedMapGroups(
    ['restaurant', 'kitchen'],
    new Map([['restaurant', {
      areas: [{ id: 'DINING_AREA', label: 'Dining Area', x: 1, y: 2 }],
      tables: [{ id: 'TABLE_01', x: 3, y: 4, yaw: 0 }],
    }]]),
    [
      {
        id: 'DOCK_01',
        name: 'Robot Dock',
        category: 'Docking Station',
        mapId: 'restaurant',
        x: 0,
        y: 1,
        yaw: 0,
      },
      {
        id: 'KITCHEN_01',
        name: 'Kitchen',
        category: 'Kitchen',
        mapId: 'kitchen',
        x: 5,
        y: 6,
        yaw: 0,
      },
    ],
  )

  assert.deepEqual(savedMaps.map(({ mapId }) => mapId), ['restaurant', 'kitchen'])
  const restaurantLocations = savedMaps[0].groups.flatMap(({ components }) => components)
  const kitchenLocations = savedMaps[1].groups.flatMap(({ components }) => components)
  assert.deepEqual(restaurantLocations.map(({ id, mapId }) => [id, mapId]), [
    ['DINING_AREA', 'restaurant'],
    ['TABLE_01', 'restaurant'],
    ['DOCK_01', 'restaurant'],
  ])
  assert.deepEqual(kitchenLocations.map(({ id, mapId }) => [id, mapId]), [
    ['KITCHEN_01', 'kitchen'],
  ])
})

test('creates saved-location and OpenCV nodes and reports missing checkpoint references', () => {
  const checkpoint = createWorkflowNode(
    {
      id: 'TABLE_01',
      type: 'checkpoint',
      label: 'Table 01',
      category: 'Table',
      referenceId: 'TABLE_01',
      mapId: 'warehouse',
      target: { x: 1, y: 2, yaw: 0 },
    },
    { x: 100, y: 200 },
  )
  const opencv = createWorkflowNode(
    { type: 'opencv', label: 'OpenCV', category: 'Vision placeholder' },
    { x: 400, y: 200 },
  )
  const workflow = {
    mapId: 'warehouse',
    nodes: [checkpoint, opencv],
  }

  assert.deepEqual(getMissingCheckpointReferences(workflow, new Map([
    ['warehouse', [{ id: 'TABLE_01' }]],
  ])), [])
  assert.deepEqual(getMissingCheckpointReferences(workflow, new Map([
    ['warehouse', []],
  ])), [{ id: 'TABLE_01', mapId: 'warehouse' }])
  assert.equal(opencv.config.displayName, 'OpenCV')
})
