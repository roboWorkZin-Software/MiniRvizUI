import assert from 'node:assert/strict'
import test from 'node:test'
import {
  createWorkflowDraft,
  getWorkflowConnectionError,
  loadWorkflows,
  migrateWorkflowMapId,
  removeWorkflow,
  saveWorkflows,
  storeWorkflow,
  WORKFLOW_STORAGE_KEY,
} from './workflowStore.js'

function withLocalStorage(run) {
  const originalStorage = Object.getOwnPropertyDescriptor(globalThis, 'localStorage')
  const values = new Map()
  Object.defineProperty(globalThis, 'localStorage', {
    configurable: true,
    value: {
      getItem: (key) => values.get(key) ?? null,
      setItem: (key, value) => values.set(key, value),
    },
  })
  try {
    return run(values)
  } finally {
    if (originalStorage) Object.defineProperty(globalThis, 'localStorage', originalStorage)
    else delete globalThis.localStorage
  }
}

test('stores, reloads, renames map references, and deletes multiple workflows', () => {
  withLocalStorage((values) => {
    const workflow = createWorkflowDraft('Morning Run', 'warehouse')
    workflow.nodes.push({
      id: 'node-1',
      type: 'checkpoint',
      label: 'Table 01',
      category: 'Table',
      referenceId: 'TABLE_01',
      mapId: 'warehouse',
      position: { x: 120, y: 180 },
      config: { target: { x: 1.25, y: -0.75, yaw: 0 } },
    })
    workflow.connections = []
    const second = createWorkflowDraft('Kitchen Route', 'warehouse')
    storeWorkflow(workflow)
    storeWorkflow(second)

    assert.deepEqual(loadWorkflows().map(({ name }) => name), ['Morning Run', 'Kitchen Route'])
    assert.equal(JSON.parse(values.get(WORKFLOW_STORAGE_KEY)).length, 2)

    const renamed = migrateWorkflowMapId('warehouse', 'warehouse-renamed')
    const migrated = renamed.find(({ id }) => id === workflow.id)
    assert.equal(migrated.mapId, 'warehouse-renamed')
    assert.equal(migrated.nodes[0].mapId, 'warehouse-renamed')

    assert.deepEqual(removeWorkflow(workflow.id).map(({ id }) => id), [second.id])
  })
})

test('keeps demo workflows in their own storage namespace', () => {
  withLocalStorage((values) => {
    const demoKey = 'pengro_demo_workflows'
    const workflow = createWorkflowDraft('Demo Route', 'restaurant')
    storeWorkflow(workflow, demoKey)

    assert.deepEqual(loadWorkflows().map(({ name }) => name), [])
    assert.deepEqual(loadWorkflows(demoKey).map(({ name }) => name), ['Demo Route'])

    const migrated = migrateWorkflowMapId('restaurant', 'restaurant-renamed', demoKey)
    assert.equal(migrated[0].mapId, 'restaurant-renamed')
    assert.deepEqual(loadWorkflows(), [])
    assert.deepEqual(removeWorkflow(workflow.id, demoKey), [])
    assert.equal(values.has(demoKey), true)
  })
})

test('rejects invalid connections and malformed persisted workflow records', () => {
  withLocalStorage((values) => {
    const workflow = createWorkflowDraft()
    workflow.nodes = [{
      id: 'node-1',
      type: 'wait',
      label: 'Wait',
      category: 'Action',
      position: { x: 1, y: 2 },
      config: { durationSeconds: 30 },
    }]
    workflow.connections = [{
      id: 'edge-1',
      from: 'node-1',
      to: 'missing-node',
    }]
    assert.throws(() => saveWorkflows([workflow]), /invalid/)

    values.set(WORKFLOW_STORAGE_KEY, '{"bad":true}')
    assert.throws(() => loadWorkflows(), /invalid structure/)
  })
})

test('migrates checkpoint map references when the workflow itself has no map ID', () => {
  withLocalStorage(() => {
    const workflow = createWorkflowDraft('Cross-map route')
    workflow.nodes.push({
      id: 'node-1',
      type: 'checkpoint',
      label: 'Table 01',
      category: 'Table',
      referenceId: 'TABLE_01',
      mapId: 'warehouse',
      position: { x: 120, y: 180 },
      config: { checkpointMapId: 'warehouse' },
    })
    storeWorkflow(workflow)

    const migrated = migrateWorkflowMapId('warehouse', 'warehouse-renamed')[0]
    assert.equal(migrated.mapId, '')
    assert.equal(migrated.nodes[0].mapId, 'warehouse-renamed')
    assert.equal(migrated.nodes[0].config.checkpointMapId, 'warehouse-renamed')
  })
})

test('preserves cross-map location references and connections after saving and loading', () => {
  withLocalStorage(() => {
    const workflow = createWorkflowDraft('Cross-map workflow')
    workflow.nodes = [
      {
        id: 'room-node',
        type: 'room',
        label: 'Dining Area',
        category: 'Room',
        referenceId: 'DINING_AREA',
        mapId: 'restaurant',
        position: { x: 100, y: 120 },
        config: { target: { x: 1, y: 2, yaw: 0 } },
      },
      {
        id: 'checkpoint-node',
        type: 'checkpoint',
        label: 'Kitchen 01',
        category: 'Kitchen',
        referenceId: 'KITCHEN_01',
        mapId: 'kitchen',
        position: { x: 400, y: 120 },
        config: { target: { x: 5, y: 6, yaw: 0.5 } },
      },
    ]
    workflow.connections = [{
      id: 'cross-map-edge',
      from: 'room-node',
      to: 'checkpoint-node',
    }]

    storeWorkflow(workflow)
    const [reloaded] = loadWorkflows()
    assert.deepEqual(reloaded.nodes.map(({ mapId, referenceId }) => [mapId, referenceId]), [
      ['restaurant', 'DINING_AREA'],
      ['kitchen', 'KITCHEN_01'],
    ])
    assert.deepEqual(reloaded.connections, workflow.connections)
    assert.deepEqual(reloaded.nodes.map(({ config }) => config.target), [
      { x: 1, y: 2, yaw: 0 },
      { x: 5, y: 6, yaw: 0.5 },
    ])
  })
})

test('stores linear connections and rejects branching, merging, and cycles', () => {
  withLocalStorage(() => {
    const workflow = createWorkflowDraft('Linear route')
    workflow.nodes = ['dock', 'table-1', 'table-2'].map((id) => ({
      id,
      type: 'wait',
      label: id,
      category: 'Action',
      position: { x: 0, y: 0 },
      config: { durationSeconds: 30 },
    }))
    workflow.connections = [
      { id: 'edge-1', from: 'dock', to: 'table-1' },
      { id: 'edge-2', from: 'table-1', to: 'table-2' },
    ]

    assert.equal(getWorkflowConnectionError(workflow, 'table-2', 'dock'), 'This connection would create a cycle.')
    assert.equal(
      getWorkflowConnectionError(workflow, 'dock', 'table-2'),
      'Each workflow block can have only one outgoing connection.',
    )
    assert.equal(
      getWorkflowConnectionError(workflow, 'table-2', 'table-1'),
      'Each workflow block can have only one incoming connection.',
    )
    assert.equal(
      getWorkflowConnectionError(workflow, 'dock', 'dock'),
      'A workflow block cannot connect to itself.',
    )
    storeWorkflow(workflow)
    assert.deepEqual(loadWorkflows()[0].connections, workflow.connections)

    const branch = {
      ...workflow,
      id: 'branch',
      connections: [
        { id: 'edge-1', from: 'dock', to: 'table-1' },
        { id: 'edge-2', from: 'dock', to: 'table-2' },
      ],
    }
    assert.throws(() => saveWorkflows([branch]), /invalid/)

    const cycle = {
      ...workflow,
      id: 'cycle',
      connections: [
        { id: 'edge-1', from: 'dock', to: 'table-1' },
        { id: 'edge-2', from: 'table-1', to: 'table-2' },
        { id: 'edge-3', from: 'table-2', to: 'dock' },
      ],
    }
    assert.throws(() => saveWorkflows([cycle]), /invalid/)
  })
})
