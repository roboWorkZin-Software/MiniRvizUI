export const WORKFLOW_STORAGE_KEY = 'pengro-workflows-v1'

export const WORKFLOW_NODE_TYPES = [
  'room',
  'savedLocation',
  'table',
  'checkpoint',
  'moveTo',
  'wait',
  'loop',
  'returnToDock',
  'opencv',
]

export function getWorkflowConnectionError(workflow, fromNodeId, toNodeId) {
  const nodeIds = new Set(workflow.nodes.map(({ id }) => id))
  if (!nodeIds.has(fromNodeId) || !nodeIds.has(toNodeId)) {
    return 'Both connection handles must belong to workflow blocks.'
  }
  if (fromNodeId === toNodeId) return 'A workflow block cannot connect to itself.'
  if (workflow.connections.some(({ from, to }) => from === fromNodeId && to === toNodeId)) {
    return 'These workflow blocks are already connected.'
  }
  if (workflow.connections.some(({ from }) => from === fromNodeId)) {
    return 'Each workflow block can have only one outgoing connection.'
  }
  if (workflow.connections.some(({ to }) => to === toNodeId)) {
    return 'Each workflow block can have only one incoming connection.'
  }

  const outgoing = new Map()
  workflow.connections.forEach(({ from, to }) => {
    const destinations = outgoing.get(from) || []
    destinations.push(to)
    outgoing.set(from, destinations)
  })
  const pending = [toNodeId]
  const visited = new Set()
  while (pending.length) {
    const current = pending.pop()
    if (current === fromNodeId) return 'This connection would create a cycle.'
    if (visited.has(current)) continue
    visited.add(current)
    pending.push(...(outgoing.get(current) || []))
  }

  return ''
}

function isWorkflowNode(node) {
  return node
    && typeof node.id === 'string'
    && WORKFLOW_NODE_TYPES.includes(node.type)
    && typeof node.label === 'string'
    && typeof node.category === 'string'
    && Number.isFinite(node.position?.x)
    && Number.isFinite(node.position?.y)
    && node.config
    && typeof node.config === 'object'
    && !Array.isArray(node.config)
    && (node.referenceId === undefined || typeof node.referenceId === 'string')
    && (node.mapId === undefined || typeof node.mapId === 'string')
}

export function isWorkflow(value) {
  if (!value || typeof value.id !== 'string' || typeof value.name !== 'string'
    || !value.name.trim() || typeof value.mapId !== 'string'
    || !Array.isArray(value.nodes) || !Array.isArray(value.connections)
    || !value.schedule || typeof value.schedule.enabled !== 'boolean'
    || typeof value.schedule.repeatDaily !== 'boolean'
    || !/^([01]\d|2[0-3]):[0-5]\d$/.test(value.schedule.startTime)
    || !Number.isFinite(value.schedule.durationMinutes)
    || value.schedule.durationMinutes <= 0
    || typeof value.createdAt !== 'string' || typeof value.updatedAt !== 'string'
    || value.nodes.some((node) => !isWorkflowNode(node))) return false

  const nodeIds = new Set(value.nodes.map((node) => node.id))
  if (nodeIds.size !== value.nodes.length) return false
  const connectionIds = new Set()
  const acceptedConnections = []
  for (const connection of value.connections) {
    if (!connection || typeof connection.id !== 'string'
      || !nodeIds.has(connection.from) || !nodeIds.has(connection.to)
      || connectionIds.has(connection.id)
      || getWorkflowConnectionError(
        { nodes: value.nodes, connections: acceptedConnections },
        connection.from,
        connection.to,
      )) return false
    connectionIds.add(connection.id)
    acceptedConnections.push(connection)
  }
  return true
}

export function loadWorkflows(storageKey = WORKFLOW_STORAGE_KEY) {
  if (typeof localStorage === 'undefined') {
    throw new Error('Workflow storage is unavailable in this environment.')
  }
  try {
    const stored = localStorage.getItem(storageKey)
    if (!stored) return []
    const workflows = JSON.parse(stored)
    if (!Array.isArray(workflows) || workflows.some((workflow) => !isWorkflow(workflow))) {
      throw new Error('Saved workflow data has an invalid structure.')
    }
    return workflows
  } catch (error) {
    throw new Error(`Could not load saved workflows: ${error.message}`, { cause: error })
  }
}

export function saveWorkflows(workflows, storageKey = WORKFLOW_STORAGE_KEY) {
  if (typeof localStorage === 'undefined') {
    throw new Error('Workflow storage is unavailable in this environment.')
  }
  if (!Array.isArray(workflows) || workflows.some((workflow) => !isWorkflow(workflow))
    || new Set(workflows.map((workflow) => workflow.id)).size !== workflows.length) {
    throw new Error('Workflow data is invalid or contains duplicate workflow IDs.')
  }
  try {
    localStorage.setItem(storageKey, JSON.stringify(workflows))
  } catch (error) {
    throw new Error(`Could not save workflows: ${error.message}`, { cause: error })
  }
}

export function storeWorkflow(workflow, storageKey = WORKFLOW_STORAGE_KEY) {
  if (!isWorkflow(workflow)) throw new Error('Workflow data is incomplete or invalid.')
  const workflows = loadWorkflows(storageKey)
  const existing = workflows.findIndex(({ id }) => id === workflow.id)
  const next = existing === -1
    ? [...workflows, workflow]
    : workflows.map((item, index) => index === existing ? workflow : item)
  saveWorkflows(next, storageKey)
  return next
}

export function removeWorkflow(workflowId, storageKey = WORKFLOW_STORAGE_KEY) {
  const next = loadWorkflows(storageKey).filter(({ id }) => id !== workflowId)
  saveWorkflows(next, storageKey)
  return next
}

export function migrateWorkflowMapId(
  oldMapId,
  newMapId,
  storageKey = WORKFLOW_STORAGE_KEY,
) {
  if (!oldMapId || !newMapId || oldMapId === newMapId) return loadWorkflows(storageKey)
  const workflows = loadWorkflows(storageKey)
  const next = workflows.map((workflow) => {
    const usesOldMap = workflow.mapId === oldMapId
      || workflow.nodes.some((node) => (
        node.mapId === oldMapId || node.config.checkpointMapId === oldMapId
      ))
    if (!usesOldMap) return workflow
    return {
      ...workflow,
      ...(workflow.mapId === oldMapId ? { mapId: newMapId } : {}),
      nodes: workflow.nodes.map((node) => {
        if (node.mapId !== oldMapId && node.config.checkpointMapId !== oldMapId) return node
        return {
          ...node,
          ...(node.mapId === oldMapId ? { mapId: newMapId } : {}),
          config: node.config.checkpointMapId === oldMapId
            ? { ...node.config, checkpointMapId: newMapId }
            : node.config,
        }
      }),
      updatedAt: new Date().toISOString(),
    }
  })
  saveWorkflows(next, storageKey)
  return next
}

export function createWorkflowId() {
  return `workflow-${globalThis.crypto?.randomUUID?.() || `${Date.now()}-${Math.random().toString(36).slice(2)}`}`
}

export function createWorkflowDraft(name = 'New Workflow', mapId = '') {
  const now = new Date().toISOString()
  return {
    id: createWorkflowId(),
    name,
    mapId,
    nodes: [],
    connections: [],
    schedule: {
      enabled: false,
      startTime: '08:00',
      repeatDaily: true,
      durationMinutes: 5,
    },
    createdAt: now,
    updatedAt: now,
  }
}
