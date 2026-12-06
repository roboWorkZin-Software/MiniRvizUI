import { useCallback, useEffect, useMemo, useRef, useState } from 'react'
import {
  ArrowLeft,
  ArrowRight,
  Play,
  Plus,
  RotateCcw,
  Save,
  Square,
  Trash2,
  ZoomIn,
  ZoomOut,
} from 'lucide-react'
import { loadAllCheckpoints } from '../checkpoints/checkpointStore.js'
import {
  createWorkflowNode,
  getMissingCheckpointReferences,
  getWorkflowComponentGroups,
  getWorkflowSavedMapGroups,
} from '../workflows/workflowComponents.js'
import {
  createWorkflowDraft,
  getWorkflowConnectionError,
  loadWorkflows,
  removeWorkflow,
  storeWorkflow,
} from '../workflows/workflowStore.js'

const COMPONENT_TRANSFER_TYPE = 'application/x-pengro-workflow-component'
const CANVAS_WIDTH = 3000
const CANVAS_HEIGHT = 1800
const NODE_WIDTH = 224

function cloneWorkflow(workflow) {
  return {
    ...workflow,
    nodes: workflow.nodes.map((node) => ({
      ...node,
      position: { ...node.position },
      config: { ...node.config },
    })),
    connections: workflow.connections.map((connection) => ({ ...connection })),
    schedule: { ...workflow.schedule },
  }
}

function checkpointOptionValue(checkpoint) {
  return checkpoint
    ? `${encodeURIComponent(checkpoint.mapId)}:${encodeURIComponent(checkpoint.id)}`
    : ''
}

function connectionId() {
  return `edge-${Date.now()}-${Math.random().toString(36).slice(2)}`
}

function connectorPath(startX, startY, endX, endY) {
  const horizontalDistance = endX - startX
  const direction = horizontalDistance < 0 ? -1 : 1
  const curve = Math.min(80, Math.abs(horizontalDistance) * 0.45)
  return `M ${startX} ${startY} C ${startX + curve * direction} ${startY}, ${endX - curve * direction} ${endY}, ${endX} ${endY}`
}

function getNodeCheckpointId(node) {
  if (node.type === 'checkpoint') return node.referenceId
  if (node.type === 'moveTo' || node.type === 'returnToDock') {
    return node.config.checkpointId
  }
  return ''
}

function createDemoWorkflow(mapId, checkpoints) {
  const preferredCategories = ['Entrance', 'Table', 'Pickup Point', 'Charging Station']
  const route = preferredCategories
    .map((category) => checkpoints.find((checkpoint) => checkpoint.category === category))
    .filter(Boolean)
  const uniqueRoute = [...new Map(
    [...route, ...checkpoints].map((checkpoint) => [`${checkpoint.mapId}:${checkpoint.id}`, checkpoint]),
  ).values()].slice(0, 4)
  const workflow = createWorkflowDraft(
    'Demo Service Route',
    mapId || uniqueRoute[0]?.mapId || '',
  )
  workflow.nodes = uniqueRoute.map((checkpoint, index) => createWorkflowNode({
    id: checkpoint.id,
    type: 'checkpoint',
    label: checkpoint.name,
    category: checkpoint.category,
    referenceId: checkpoint.id,
    mapId: checkpoint.mapId,
    target: { x: checkpoint.x, y: checkpoint.y, yaw: checkpoint.yaw },
  }, { x: 80 + index * 290, y: 180 }))
  workflow.connections = workflow.nodes.slice(1).map((node, index) => ({
    id: connectionId(),
    from: workflow.nodes[index].id,
    to: node.id,
  }))
  return workflow
}

function WorkflowNodeCard({
  node,
  selected,
  validInputTarget,
  hasOutgoingConnection,
  checkpointMissing,
  onPointerDown,
  onClick,
  onStartConnection,
}) {
  return (
    <article
      className={`workflow-node ${selected ? 'selected' : ''}`}
      style={{ left: node.position.x, top: node.position.y, width: NODE_WIDTH }}
      data-node-id={node.id}
      role="group"
      tabIndex={0}
      aria-label={`${node.label}, ${node.category}`}
      onPointerDown={(event) => onPointerDown(event, node)}
      onClick={(event) => onClick(event, node)}
      onKeyDown={(event) => {
        if (event.key === 'Enter' || event.key === ' ') {
          event.preventDefault()
          onClick(event, node)
        }
      }}
    >
      <span
        className={`workflow-node-kind workflow-node-kind-${node.type.toLowerCase()}`}
        data-category={node.category}
      >
        {node.category}
      </span>
      <strong>{node.label}</strong>
      {node.referenceId && (
        <span className="workflow-node-reference">
          {node.referenceId}{checkpointMissing ? ' · missing checkpoint' : ''}
        </span>
      )}
      {node.type === 'opencv' && (
        <span className="workflow-node-placeholder">Vision Integration — Coming Soon</span>
      )}
      {node.type === 'wait' && (
        <span className="workflow-node-reference">
          {node.config.durationSeconds || 30} seconds
        </span>
      )}
      {node.type === 'loop' && (
        <span className="workflow-node-reference">
          Repeat {node.config.repeatCount || 2} times
        </span>
      )}
      <button
        type="button"
        className={`workflow-node-port workflow-node-port-in ${validInputTarget ? 'valid-target' : ''}`}
        aria-label={`Input connection handle for ${node.label}`}
        title={`Input · ${node.label}`}
        onPointerDown={(event) => event.stopPropagation()}
        onClick={(event) => event.stopPropagation()}
      />
      <button
        type="button"
        className={`workflow-node-port workflow-node-port-out ${hasOutgoingConnection ? 'connected' : ''}`}
        aria-label={`Output connection handle for ${node.label}`}
        aria-disabled={hasOutgoingConnection}
        title={hasOutgoingConnection
          ? 'This block already has an outgoing connection'
          : `Drag to connect from ${node.label}`}
        onPointerDown={(event) => onStartConnection(event, node)}
        onClick={(event) => event.stopPropagation()}
      />
    </article>
  )
}

export default function WorkflowBuilder({
  semanticMap,
  checkpoints = [],
  allCheckpoints = checkpoints,
  mapSemantics = [],
  mapId = '',
  initialSavedMapNames = [],
  listStoredMaps,
  rosConnected = false,
  demoMode = false,
  storageKey,
}) {
  const [initialWorkflowData] = useState(() => {
    try {
      return { workflows: loadWorkflows(storageKey), error: '' }
    } catch (error) {
      return { workflows: [], error: error.message }
    }
  })
  const [workflows, setWorkflows] = useState(initialWorkflowData.workflows)
  const [workflow, setWorkflow] = useState(() => (
    initialWorkflowData.workflows.length
      ? cloneWorkflow(initialWorkflowData.workflows[0])
      : demoMode ? createDemoWorkflow(mapId, checkpoints) : createWorkflowDraft('New Workflow', mapId)
  ))
  const [selectedNodeId, setSelectedNodeId] = useState('')
  const [selectedConnectionId, setSelectedConnectionId] = useState('')
  const [connectorDraft, setConnectorDraft] = useState(null)
  const [zoom, setZoom] = useState(1)
  const [pan, setPan] = useState({ x: 0, y: 0 })
  const [message, setMessage] = useState(null)
  const [storageError, setStorageError] = useState(initialWorkflowData.error)
  const [mapInventory, setMapInventory] = useState({
    names: initialSavedMapNames,
    loading: false,
    error: '',
  })
  const canvasRef = useRef(null)
  const pointerRef = useRef(null)

  const refreshSavedMaps = useCallback(async () => {
    if (demoMode) {
      setMapInventory({ names: initialSavedMapNames, loading: false, error: '' })
      return
    }
    if (!rosConnected) {
      setMapInventory((current) => ({
        ...current,
        loading: false,
        error: 'Connect to ROS 2 to retrieve saved maps.',
      }))
      return
    }
    if (typeof listStoredMaps !== 'function') {
      setMapInventory((current) => ({
        ...current,
        loading: false,
        error: 'Saved map listing is unavailable.',
      }))
      return
    }

    setMapInventory((current) => ({ ...current, loading: true, error: '' }))
    try {
      const names = await listStoredMaps()
      if (!Array.isArray(names)) throw new Error('Map storage returned an invalid map list.')
      setMapInventory({
        names: [...new Set(names
          .filter((name) => typeof name === 'string' && name.trim())
          .map((name) => name.trim()))],
        loading: false,
        error: '',
      })
    } catch (error) {
      setMapInventory((current) => ({
        ...current,
        loading: false,
        error: `Could not retrieve saved maps: ${error.message}`,
      }))
    }
  }, [demoMode, initialSavedMapNames, listStoredMaps, rosConnected])

  useEffect(() => {
    refreshSavedMaps()
  }, [refreshSavedMaps])

  const checkpointStorage = useMemo(() => {
    if (demoMode) return { checkpoints: allCheckpoints, error: '' }
    try {
      const all = loadAllCheckpoints()
      const byMapAndId = new Map(all.map((checkpoint) => [
        `${checkpoint.mapId}:${checkpoint.id.toUpperCase()}`,
        checkpoint,
      ]))
      checkpoints.forEach((checkpoint) => {
        byMapAndId.set(`${checkpoint.mapId}:${checkpoint.id.toUpperCase()}`, checkpoint)
      })
      return { checkpoints: [...byMapAndId.values()], error: '' }
    } catch (error) {
      return { checkpoints, error: error.message }
    }
  }, [allCheckpoints, checkpoints, demoMode])
  const availableCheckpoints = checkpointStorage.checkpoints

  const semanticMapsByMap = useMemo(
    () => new Map([
      ...mapSemantics,
      ...(mapId ? [[mapId, semanticMap]] : []),
    ]),
    [mapId, mapSemantics, semanticMap],
  )
  const savedMapGroups = useMemo(
    () => getWorkflowSavedMapGroups(
      mapInventory.names,
      semanticMapsByMap,
      availableCheckpoints,
    ),
    [availableCheckpoints, mapInventory.names, semanticMapsByMap],
  )
  const opencvGroup = useMemo(
    () => getWorkflowComponentGroups(null, [], '').find(({ id }) => id === 'opencv'),
    [],
  )
  const componentGroups = useMemo(() => [
    ...savedMapGroups.flatMap(({ groups }) => groups),
    opencvGroup,
  ], [opencvGroup, savedMapGroups])
  const nodes = workflow.nodes
  const selectedNode = nodes.find((node) => node.id === selectedNodeId)
  const selectedConnection = workflow.connections.find(
    (connection) => connection.id === selectedConnectionId,
  )
  const checkpointMapById = useMemo(() => {
    const map = new Map()
    const referencedMapIds = new Set(workflow.nodes.flatMap((node) => (
      ['checkpoint', 'moveTo', 'returnToDock'].includes(node.type)
        ? [node.mapId || node.config.checkpointMapId || workflow.mapId].filter(Boolean)
        : []
    )))
    for (const referenceMapId of referencedMapIds) {
      map.set(referenceMapId, availableCheckpoints
        .filter((checkpoint) => checkpoint.mapId === referenceMapId))
    }
    return map
  }, [workflow, availableCheckpoints])
  const missingCheckpointReferences = useMemo(
    () => getMissingCheckpointReferences(workflow, checkpointMapById),
    [workflow, checkpointMapById],
  )
  const missingReferenceKeys = useMemo(() => new Set(
    missingCheckpointReferences.map(({ mapId: referenceMapId, id }) => (
      `${referenceMapId}:${id}`.toUpperCase()
    )),
  ), [missingCheckpointReferences])
  const dockCheckpoints = availableCheckpoints.filter((checkpoint) => (
    checkpoint.category === 'Docking Station' || checkpoint.id.toUpperCase().startsWith('DOCK_')
  ))
  const getCurrentCheckpoint = (node) => availableCheckpoints.find((checkpoint) => (
    checkpoint.id === node.config.checkpointId
    && checkpoint.mapId === (node.config.checkpointMapId || node.mapId || workflow.mapId)
  ))
  const selectedNodeCheckpoint = selectedNode ? getCurrentCheckpoint(selectedNode) : null
  const setWorkflowField = (field, value) => {
    setWorkflow((current) => ({ ...current, [field]: value }))
  }

  const updateSchedule = (field, value) => {
    setWorkflow((current) => ({
      ...current,
      schedule: { ...current.schedule, [field]: value },
    }))
  }

  const updateNode = (nodeId, updates) => {
    setWorkflow((current) => ({
      ...current,
      nodes: current.nodes.map((node) => node.id === nodeId
        ? { ...node, ...updates }
        : node),
    }))
  }

  const updateNodeConfig = (nodeId, updates) => {
    setWorkflow((current) => ({
      ...current,
      nodes: current.nodes.map((node) => node.id === nodeId
        ? { ...node, config: { ...node.config, ...updates } }
        : node),
    }))
  }

  const screenToWorld = (clientX, clientY) => {
    const bounds = canvasRef.current?.getBoundingClientRect()
    if (!bounds) return { x: 0, y: 0 }
    return {
      x: (clientX - bounds.left - pan.x) / zoom,
      y: (clientY - bounds.top - pan.y) / zoom,
    }
  }

  const findInputTarget = (clientX, clientY, fromNodeId) => {
    const bounds = canvasRef.current?.getBoundingClientRect()
    if (!bounds) return null
    const candidates = nodes.map((node) => {
      const handleX = bounds.left + pan.x + node.position.x * zoom
      const handleY = bounds.top + pan.y + (node.position.y + 52) * zoom
      return {
        node,
        distance: Math.hypot(clientX - handleX, clientY - handleY),
      }
    }).filter(({ distance }) => distance <= 28)
      .sort((a, b) => a.distance - b.distance)
    if (!candidates.length) return null
    const { node } = candidates[0]
    return {
      node,
      error: getWorkflowConnectionError(workflow, fromNodeId, node.id),
    }
  }

  const startConnection = (event, node) => {
    if (event.pointerType === 'mouse' && event.button !== 0) return
    if (workflow.connections.some(({ from }) => from === node.id)) {
      setMessage({ kind: 'error', text: 'Each workflow block can have only one outgoing connection.' })
      return
    }
    event.preventDefault()
    event.stopPropagation()
    event.currentTarget.setPointerCapture(event.pointerId)
    pointerRef.current = {
      mode: 'connector',
      pointerId: event.pointerId,
      nodeId: node.id,
    }
    setConnectorDraft({
      fromNodeId: node.id,
      pointer: screenToWorld(event.clientX, event.clientY),
      targetNodeId: '',
    })
    setSelectedNodeId(node.id)
    setSelectedConnectionId('')
    setMessage(null)
  }

  const handleNodePointerDown = (event, node) => {
    if (event.button !== 0 || event.target.closest('button, input, select')) return
    event.stopPropagation()
    event.currentTarget.setPointerCapture(event.pointerId)
    pointerRef.current = {
      mode: 'node',
      pointerId: event.pointerId,
      nodeId: node.id,
      startX: event.clientX,
      startY: event.clientY,
      nodeX: node.position.x,
      nodeY: node.position.y,
    }
  }

  const handleCanvasPointerDown = (event) => {
    if (event.button !== 0
      || event.target.closest('.workflow-canvas-toolbar')
      || event.target.closest('.workflow-edge-hit')) return
    pointerRef.current = {
      mode: 'pan',
      pointerId: event.pointerId,
      startX: event.clientX,
      startY: event.clientY,
      panX: pan.x,
      panY: pan.y,
    }
    event.currentTarget.setPointerCapture(event.pointerId)
  }

  const handleCanvasPointerMove = (event) => {
    const pointer = pointerRef.current
    if (!pointer || pointer.pointerId !== event.pointerId) return
    if (pointer.mode === 'connector') {
      const target = findInputTarget(event.clientX, event.clientY, pointer.nodeId)
      setConnectorDraft({
        fromNodeId: pointer.nodeId,
        pointer: screenToWorld(event.clientX, event.clientY),
        targetNodeId: target && !target.error ? target.node.id : '',
      })
      return
    }
    const dx = event.clientX - pointer.startX
    const dy = event.clientY - pointer.startY
    if (pointer.mode === 'pan') {
      setPan({ x: pointer.panX + dx, y: pointer.panY + dy })
      return
    }
    setWorkflow((current) => ({
      ...current,
      nodes: current.nodes.map((node) => node.id === pointer.nodeId
        ? {
          ...node,
          position: {
            x: Math.max(12, pointer.nodeX + dx / zoom),
            y: Math.max(12, pointer.nodeY + dy / zoom),
          },
        }
        : node),
    }))
  }

  const handleCanvasPointerUp = (event) => {
    const pointer = pointerRef.current
    if (pointer?.pointerId !== event.pointerId) return
    pointerRef.current = null
    if (event.type === 'pointercancel') {
      setConnectorDraft(null)
      return
    }
    if (pointer.mode !== 'connector') return

    const target = findInputTarget(event.clientX, event.clientY, pointer.nodeId)
    setConnectorDraft(null)
    if (!target || target.error) {
      setMessage({
        kind: 'error',
        text: target?.error || 'Release on an available input handle to connect workflow blocks.',
      })
      return
    }

    setWorkflow((current) => ({
      ...current,
      connections: [...current.connections, {
        id: connectionId(),
        from: pointer.nodeId,
        to: target.node.id,
      }],
    }))
    setSelectedNodeId(target.node.id)
    setMessage({ kind: 'success', text: `Connected to "${target.node.label}".` })
  }

  const insertComponent = (component, clientX, clientY) => {
    const bounds = canvasRef.current?.getBoundingClientRect()
    if (!bounds) return
    const position = {
      x: Math.max(12, (clientX - bounds.left - pan.x) / zoom - NODE_WIDTH / 2),
      y: Math.max(12, (clientY - bounds.top - pan.y) / zoom - 52),
    }
    const node = createWorkflowNode(component, position)
    setWorkflow((current) => ({ ...current, nodes: [...current.nodes, node] }))
    setSelectedNodeId(node.id)
    setSelectedConnectionId('')
    setMessage(null)
  }

  const renderComponentGroup = (group, keyPrefix = '') => (
    <details className="workflow-component-group" key={`${keyPrefix}${group.id}`} open>
      <summary>
        <span>{group.label}</span>
        <span className="workflow-group-count">{group.components.length}</span>
      </summary>
      {group.components.length ? (
        <div className="workflow-component-list">
          {group.components.map((component) => (
            <button
              type="button"
              key={`${component.type}:${component.mapId || ''}:${component.id}`}
              className={`workflow-component workflow-component-${component.type.toLowerCase()}`}
              draggable
              onDragStart={(event) => {
                event.dataTransfer.effectAllowed = 'copy'
                const transferData = JSON.stringify(component)
                event.dataTransfer.setData(COMPONENT_TRANSFER_TYPE, transferData)
                event.dataTransfer.setData('text/plain', transferData)
              }}
              onClick={() => {
                const bounds = canvasRef.current?.getBoundingClientRect()
                if (bounds) {
                  insertComponent(
                    component,
                    bounds.left + bounds.width / 2,
                    bounds.top + bounds.height / 2,
                  )
                }
              }}
              title="Drag to add to the workflow canvas"
            >
              <strong>{component.label}</strong>
              <span>
                {component.id} · {component.category}
                {component.mapId ? ` · ${component.mapId}` : ''}
              </span>
            </button>
          ))}
        </div>
      ) : (
        <p className="workflow-empty-state">No {group.label.toLowerCase()} are available.</p>
      )}
    </details>
  )

  const handleDrop = (event) => {
    event.preventDefault()
    try {
      const transferData = event.dataTransfer.getData(COMPONENT_TRANSFER_TYPE)
        || event.dataTransfer.getData('text/plain')
      const component = JSON.parse(transferData)
      const validComponent = componentGroups
        .flatMap((group) => group.components)
        .find((item) => item.id === component.id
          && item.type === component.type
          && item.mapId === component.mapId)
      if (!validComponent) throw new Error('That workflow component is no longer available.')
      insertComponent(validComponent, event.clientX, event.clientY)
    } catch (error) {
      setMessage({ kind: 'error', text: `Could not add workflow block: ${error.message}` })
    }
  }

  const handleNodeClick = (event, node) => {
    event.stopPropagation()
    setSelectedNodeId(node.id)
    setSelectedConnectionId('')
  }

  const disconnectConnection = (connectionIdToRemove) => {
    setWorkflow((current) => ({
      ...current,
      connections: current.connections.filter(({ id }) => id !== connectionIdToRemove),
    }))
    setSelectedConnectionId('')
    setMessage({ kind: 'success', text: 'Workflow connection removed.' })
  }

  const deleteSelectedNode = () => {
    if (!selectedNode) return
    setWorkflow((current) => ({
      ...current,
      nodes: current.nodes.filter(({ id }) => id !== selectedNode.id),
      connections: current.connections.filter((connection) => (
        connection.from !== selectedNode.id && connection.to !== selectedNode.id
      )),
    }))
    setSelectedNodeId('')
    setConnectorDraft(null)
    setMessage({ kind: 'success', text: `Removed "${selectedNode.label}" from the workflow.` })
  }

  const reorderSelectedNode = (direction) => {
    if (!selectedNode) return
    const ordered = [...nodes].sort((a, b) => a.position.x - b.position.x)
    const index = ordered.findIndex(({ id }) => id === selectedNode.id)
    const neighbor = ordered[index + direction]
    if (!neighbor) return
    setWorkflow((current) => ({
      ...current,
      nodes: current.nodes.map((node) => {
        if (node.id === selectedNode.id) {
          return { ...node, position: { ...node.position, x: neighbor.position.x } }
        }
        if (node.id === neighbor.id) {
          return { ...node, position: { ...node.position, x: selectedNode.position.x } }
        }
        return node
      }),
    }))
  }

  const chooseCheckpoint = (node, checkpointId) => {
    const checkpoint = availableCheckpoints.find(
      (item) => checkpointOptionValue(item) === checkpointId,
    )
    if (!checkpoint) {
      updateNodeConfig(node.id, { checkpointId: '', checkpointMapId: '', target: null })
      updateNode(node.id, { referenceId: undefined, mapId: undefined })
      return
    }
    updateNodeConfig(node.id, {
      checkpointId: checkpoint.id,
      checkpointMapId: checkpoint.mapId,
      target: { x: checkpoint.x, y: checkpoint.y, yaw: checkpoint.yaw },
    })
    updateNode(node.id, { referenceId: checkpoint.id, mapId: checkpoint.mapId })
  }

  const saveCurrentWorkflow = (rename = false) => {
    const name = workflow.name.trim()
    if (!name) {
      setMessage({ kind: 'error', text: 'Enter a workflow name before saving.' })
      return
    }
    if (rename && !workflows.some(({ id }) => id === workflow.id)) {
      setMessage({ kind: 'error', text: 'Save this workflow before renaming it.' })
      return
    }
    const nextWorkflow = {
      ...workflow,
      name,
      updatedAt: new Date().toISOString(),
    }
    try {
      const saved = storeWorkflow(nextWorkflow, storageKey)
      setWorkflow(nextWorkflow)
      setWorkflows(saved)
      setStorageError('')
      setMessage({
        kind: 'success',
        text: rename ? `Workflow renamed to "${name}".` : `Workflow "${name}" saved in this browser.`,
      })
    } catch (error) {
      setMessage({ kind: 'error', text: error.message })
    }
  }

  const loadWorkflow = (workflowId) => {
    const saved = workflows.find(({ id }) => id === workflowId)
    if (!saved) return
    setWorkflow(cloneWorkflow(saved))
    setSelectedNodeId('')
    setSelectedConnectionId('')
    setConnectorDraft(null)
    setMessage({ kind: 'success', text: `Loaded workflow "${saved.name}".` })
  }

  const startNewWorkflow = () => {
    setWorkflow(createWorkflowDraft('New Workflow', mapId))
    setSelectedNodeId('')
    setSelectedConnectionId('')
    setConnectorDraft(null)
    setMessage(null)
  }

  const deleteCurrentWorkflow = () => {
    if (!workflows.some(({ id }) => id === workflow.id)) {
      startNewWorkflow()
      return
    }
    if (!window.confirm(`Delete workflow "${workflow.name}"?`)) return
    try {
      const remaining = removeWorkflow(workflow.id, storageKey)
      setWorkflows(remaining)
      if (remaining.length) loadWorkflow(remaining[0].id)
      else startNewWorkflow()
      setMessage({ kind: 'success', text: `Deleted workflow "${workflow.name}".` })
    } catch (error) {
      setMessage({ kind: 'error', text: error.message })
    }
  }

  const startWorkflow = () => {
    setMessage({
      kind: 'error',
      text: 'Workflow execution is unavailable: Mini-RViz has no Nav2 action client configured. The workflow was not started.',
    })
  }

  const edgeNodes = (connection) => ({
    from: nodes.find(({ id }) => id === connection.from),
    to: nodes.find(({ id }) => id === connection.to),
  })

  const selectedNodeEdges = selectedNode
    ? workflow.connections.filter((connection) => (
      connection.from === selectedNode.id || connection.to === selectedNode.id
    ))
    : []
  const selectedCheckpointId = selectedNode ? getNodeCheckpointId(selectedNode) : ''
  const selectedCheckpointMissing = selectedNode
    && missingReferenceKeys.has(
      `${selectedNode.mapId || selectedNode.config.checkpointMapId || workflow.mapId}:${selectedCheckpointId}`.toUpperCase(),
    )
  const checkpointOptions = selectedNode?.type === 'returnToDock'
    ? dockCheckpoints
    : availableCheckpoints
  const selectedCheckpointOption = selectedNodeCheckpoint
    ? checkpointOptionValue(selectedNodeCheckpoint)
    : ''

  return (
    <section className="workflow-builder-page">
      <header className="workflow-page-heading">
        <div>
          <span className="eyebrow">VISUAL AUTOMATION</span>
          <h1>Robot Workflow Builder</h1>
          <p>Choose saved locations from any map, then connect them into a workflow.</p>
        </div>
      </header>
      <div className="workflow-save-controls" role="group" aria-label="Saved workflow actions">
        <label className="workflow-load-field">
          <span>Saved workflows</span>
          <select
            aria-label="Load saved workflow"
            value={workflows.some(({ id }) => id === workflow.id) ? workflow.id : ''}
            onChange={(event) => loadWorkflow(event.target.value)}
          >
            <option value="">Select workflow</option>
            {workflows.map((saved) => (
              <option key={saved.id} value={saved.id}>{saved.name}</option>
            ))}
          </select>
        </label>
        <button type="button" className="workflow-control-button secondary" onClick={startNewWorkflow}>
          <Plus size={14} /> New
        </button>
        <button type="button" className="workflow-control-button" onClick={() => saveCurrentWorkflow()}>
          <Save size={14} /> Save
        </button>
        <button
          type="button"
          className="workflow-control-button secondary"
          onClick={() => saveCurrentWorkflow(true)}
          disabled={!workflows.some(({ id }) => id === workflow.id)}
        >
          Rename
        </button>
        <button type="button" className="workflow-control-button secondary danger" onClick={deleteCurrentWorkflow}>
          <Trash2 size={14} /> Delete
        </button>
      </div>

      {storageError && <p className="workflow-alert error" role="alert">{storageError}</p>}
      {checkpointStorage.error && (
        <p className="workflow-alert error" role="alert">{checkpointStorage.error}</p>
      )}
      {missingCheckpointReferences.length > 0 && (
        <div className="workflow-alert warning" role="status">
          Missing saved checkpoint references: {missingCheckpointReferences
            .map(({ id, mapId: sourceMap }) => `${id} (${sourceMap || 'unknown map'})`)
            .join(', ')}. These blocks cannot be used for navigation.
        </div>
      )}

      <div className="workflow-builder-layout">
        <aside className="workflow-sidebar workflow-components-sidebar" aria-label="Available workflow components">
          <div className="workflow-panel-heading">
            <h2>Components</h2>
            <span>Drag onto canvas</span>
          </div>
          <div className="workflow-component-groups">
            <details className="workflow-component-group workflow-saved-maps" open>
              <summary>
                <span>Saved Maps</span>
                <span className="workflow-group-count">{mapInventory.names.length}</span>
              </summary>
              {mapInventory.loading && (
                <p className="workflow-empty-state" role="status">Loading saved maps…</p>
              )}
              {mapInventory.error && (
                <p className="workflow-empty-state workflow-map-inventory-error" role="alert">
                  {mapInventory.error}
                </p>
              )}
              {savedMapGroups.map(({ mapId: savedMapId, groups }) => {
                const locationCount = groups.reduce(
                  (count, group) => count + group.components.length,
                  0,
                )
                return (
                  <details className="workflow-saved-map" key={savedMapId}>
                    <summary>
                      <strong>{savedMapId}</strong>
                      <span className="workflow-group-count">{locationCount}</span>
                    </summary>
                    <div className="workflow-saved-map-groups">
                      {groups.map((group) => renderComponentGroup(
                        group,
                        `${savedMapId}:`,
                      ))}
                    </div>
                  </details>
                )
              })}
              {!mapInventory.loading && mapInventory.names.length === 0 && (
                <p className="workflow-empty-state">No saved maps are available.</p>
              )}
            </details>
            <button
              type="button"
              className="workflow-map-refresh"
              onClick={refreshSavedMaps}
              disabled={mapInventory.loading}
            >
              Refresh saved maps
            </button>
            {renderComponentGroup(opencvGroup)}
          </div>
          {mapId && <p className="workflow-map-context">Map: <strong>{mapId}</strong></p>}
          {!mapId && (
            <p className="workflow-map-context">
              Locations retain their saved map IDs and coordinates in this workflow.
            </p>
          )}
        </aside>

        <section className="workflow-canvas-column" aria-label="Workflow canvas">
          <div
            className={`workflow-canvas ${connectorDraft ? 'connecting' : ''}`}
            ref={canvasRef}
            onPointerDown={handleCanvasPointerDown}
            onPointerMove={handleCanvasPointerMove}
            onPointerUp={handleCanvasPointerUp}
            onPointerCancel={handleCanvasPointerUp}
            onDragOver={(event) => {
              event.preventDefault()
              event.dataTransfer.dropEffect = 'copy'
            }}
            onDrop={handleDrop}
          >
            <div className="workflow-canvas-toolbar" onPointerDown={(event) => event.stopPropagation()}>
              <span>{workflow.nodes.length} blocks · {workflow.connections.length} connections</span>
              <button type="button" aria-label="Zoom out" title="Zoom out" onClick={() => setZoom((value) => Math.max(0.5, value - 0.1))}><ZoomOut size={15} /></button>
              <span className="workflow-zoom-value">{Math.round(zoom * 100)}%</span>
              <button type="button" aria-label="Zoom in" title="Zoom in" onClick={() => setZoom((value) => Math.min(1.7, value + 0.1))}><ZoomIn size={15} /></button>
              <button type="button" aria-label="Reset canvas view" title="Reset canvas view" onClick={() => { setZoom(1); setPan({ x: 0, y: 0 }) }}><RotateCcw size={14} /></button>
            </div>
            <div
              className="workflow-canvas-world"
              style={{
                width: CANVAS_WIDTH,
                height: CANVAS_HEIGHT,
                transform: `translate(${pan.x}px, ${pan.y}px) scale(${zoom})`,
              }}
            >
              <svg
                className="workflow-edges"
                width={CANVAS_WIDTH}
                height={CANVAS_HEIGHT}
                aria-label="Workflow connections"
              >
                <defs>
                  <marker id="workflow-arrowhead" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto">
                    <path d="M 0 0 L 8 4 L 0 8 z" fill="#67C8E8" />
                  </marker>
                </defs>
                {workflow.connections.map((connection) => {
                  const { from, to } = edgeNodes(connection)
                  if (!from || !to) return null
                  const startX = from.position.x + NODE_WIDTH
                  const startY = from.position.y + 52
                  const endX = to.position.x
                  const endY = to.position.y + 52
                  const path = connectorPath(startX, startY, endX, endY)
                  const selected = selectedConnectionId === connection.id
                  return (
                    <g key={connection.id}>
                      <path
                        className={`workflow-edge ${selected ? 'selected' : ''}`}
                        d={path}
                        markerEnd="url(#workflow-arrowhead)"
                      />
                      <path
                        className="workflow-edge-hit"
                        d={path}
                        role="button"
                        tabIndex={selected ? 0 : -1}
                        aria-label={`Connection from ${from.label} to ${to.label}`}
                        onClick={(event) => {
                          event.stopPropagation()
                          setSelectedConnectionId(connection.id)
                          setSelectedNodeId('')
                          event.currentTarget.focus()
                        }}
                        onKeyDown={(event) => {
                          if (event.key === 'Delete' || event.key === 'Backspace') {
                            event.preventDefault()
                            disconnectConnection(connection.id)
                          }
                        }}
                      />
                    </g>
                  )
                })}
                {connectorDraft && (() => {
                  const source = nodes.find(({ id }) => id === connectorDraft.fromNodeId)
                  if (!source) return null
                  const startX = source.position.x + NODE_WIDTH
                  const startY = source.position.y + 52
                  const { x: endX, y: endY } = connectorDraft.pointer
                  return (
                    <path
                      className="workflow-edge-preview"
                      d={connectorPath(startX, startY, endX, endY)}
                      markerEnd="url(#workflow-arrowhead)"
                    />
                  )
                })()}
              </svg>
              {nodes.map((node) => {
                const refId = getNodeCheckpointId(node)
                const missing = refId && missingReferenceKeys.has(
                  `${node.mapId || node.config.checkpointMapId || workflow.mapId}:${refId}`.toUpperCase(),
                )
                return (
                  <WorkflowNodeCard
                    key={node.id}
                    node={node}
                    selected={node.id === selectedNodeId}
                    validInputTarget={connectorDraft?.targetNodeId === node.id}
                    hasOutgoingConnection={workflow.connections.some(({ from }) => from === node.id)}
                    checkpointMissing={Boolean(missing)}
                    onPointerDown={handleNodePointerDown}
                    onClick={handleNodeClick}
                    onStartConnection={startConnection}
                  />
                )
              })}
            </div>
            {nodes.length === 0 && (
              <div className="workflow-canvas-empty">
                <strong>Start building a workflow</strong>
                <span>Drag a saved room, checkpoint, or OpenCV placeholder here.</span>
              </div>
            )}
          </div>
          {message && (
            <p className={`workflow-message ${message.kind}`} role="status" aria-live="polite">
              {message.text}
            </p>
          )}
        </section>

        <aside className="workflow-sidebar workflow-properties-sidebar" aria-label="Workflow and block properties">
          <section className="workflow-properties-section">
            <div className="workflow-panel-heading">
              <h2>Properties</h2>
              {selectedNode && <span>{selectedNode.category}</span>}
            </div>
            <label className="workflow-field">
              Workflow Name
              <input
                value={workflow.name}
                onChange={(event) => setWorkflowField('name', event.target.value)}
                maxLength={80}
              />
            </label>
            {selectedConnection ? (
              <div className="workflow-selected-properties">
                <strong>Connection</strong>
                <p>
                  {nodes.find(({ id }) => id === selectedConnection.from)?.label || 'Block'}
                  {' → '}
                  {nodes.find(({ id }) => id === selectedConnection.to)?.label || 'Block'}
                </p>
                <button type="button" className="workflow-control-button secondary danger" onClick={() => disconnectConnection(selectedConnection.id)}>
                  <Trash2 size={14} /> Delete connection
                </button>
              </div>
            ) : selectedNode ? (
              <div className="workflow-selected-properties">
                <label className="workflow-field">
                  Block Name
                  <input
                    value={selectedNode.type === 'opencv'
                      ? selectedNode.config.displayName || selectedNode.label
                      : selectedNode.label}
                    onChange={(event) => {
                      if (selectedNode.type === 'opencv') {
                        updateNode(selectedNode.id, {
                          label: event.target.value,
                          config: { ...selectedNode.config, displayName: event.target.value },
                        })
                      } else {
                        updateNode(selectedNode.id, { label: event.target.value })
                      }
                    }}
                  />
                </label>
                <div className="workflow-readonly-field">
                  <span>Block ID</span><strong>{selectedNode.referenceId || selectedNode.id}</strong>
                </div>
                <div className="workflow-readonly-field">
                  <span>Category</span><strong>{selectedNode.category}</strong>
                </div>

                {(selectedNode.type === 'checkpoint'
                  || selectedNode.type === 'room'
                  || selectedNode.type === 'savedLocation'
                  || selectedNode.type === 'table') && (
                  <div className="workflow-readonly-field">
                    <span>Map coordinates</span>
                    <strong>
                      {selectedNode.config.target
                        ? `${selectedNode.config.target.x.toFixed(2)}, ${selectedNode.config.target.y.toFixed(2)} m`
                        : 'Not available'}
                    </strong>
                  </div>
                )}

                {(selectedNode.type === 'moveTo' || selectedNode.type === 'returnToDock') && (
                  <>
                    <label className="workflow-field">
                      {selectedNode.type === 'returnToDock' ? 'Dock checkpoint' : 'Destination checkpoint'}
                      <select
                        value={selectedCheckpointOption}
                        onChange={(event) => chooseCheckpoint(selectedNode, event.target.value)}
                      >
                        <option value="">Select saved checkpoint</option>
                        {checkpointOptions.map((checkpoint) => (
                          <option key={checkpointOptionValue(checkpoint)} value={checkpointOptionValue(checkpoint)}>
                            {checkpoint.id} · {checkpoint.name} · {checkpoint.mapId}
                          </option>
                        ))}
                      </select>
                    </label>
                    {selectedCheckpointMissing && (
                      <p className="workflow-property-warning" role="alert">
                        This checkpoint is no longer saved for its map.
                      </p>
                    )}
                  </>
                )}

                {selectedNode.type === 'wait' && (
                  <label className="workflow-field">
                    Wait duration (seconds)
                    <input
                      type="number"
                      min="1"
                      max="86400"
                      value={selectedNode.config.durationSeconds || 30}
                      onChange={(event) => updateNodeConfig(selectedNode.id, {
                        durationSeconds: Math.max(1, Number(event.target.value) || 1),
                      })}
                    />
                  </label>
                )}

                {selectedNode.type === 'loop' && (
                  <>
                    <label className="workflow-field">
                      Repeat count
                      <input
                        type="number"
                        min="1"
                        max="100"
                        value={selectedNode.config.repeatCount || 2}
                        onChange={(event) => updateNodeConfig(selectedNode.id, {
                          repeatCount: Math.max(1, Math.min(100, Number(event.target.value) || 1)),
                        })}
                      />
                    </label>
                    <label className="workflow-field">
                      Repeat from block
                      <select
                        value={selectedNode.config.startNodeId || ''}
                        onChange={(event) => updateNodeConfig(selectedNode.id, { startNodeId: event.target.value })}
                      >
                        <option value="">Choose start block</option>
                        {nodes.filter(({ id }) => id !== selectedNode.id).map((node) => (
                          <option key={node.id} value={node.id}>{node.label}</option>
                        ))}
                      </select>
                    </label>
                    <label className="workflow-field">
                      Through block
                      <select
                        value={selectedNode.config.endNodeId || ''}
                        onChange={(event) => updateNodeConfig(selectedNode.id, { endNodeId: event.target.value })}
                      >
                        <option value="">Choose end block</option>
                        {nodes.filter(({ id }) => id !== selectedNode.id).map((node) => (
                          <option key={node.id} value={node.id}>{node.label}</option>
                        ))}
                      </select>
                    </label>
                  </>
                )}

                {selectedNode.type === 'opencv' && (
                  <p className="workflow-property-warning">
                    Vision Integration — Coming Soon. This block is visual only; no camera or OpenCV code is connected.
                  </p>
                )}

                <div className="workflow-node-actions">
                  <button type="button" className="workflow-control-button secondary" aria-label="Move block earlier" onClick={() => reorderSelectedNode(-1)}>
                    <ArrowLeft size={14} /> Earlier
                  </button>
                  <button type="button" className="workflow-control-button secondary" aria-label="Move block later" onClick={() => reorderSelectedNode(1)}>
                    Later <ArrowRight size={14} />
                  </button>
                </div>
                {selectedNodeEdges.length > 0 && (
                  <div className="workflow-connection-list">
                    <strong>Connections</strong>
                    {selectedNodeEdges.map((connection) => {
                      const otherId = connection.from === selectedNode.id
                        ? connection.to
                        : connection.from
                      const other = nodes.find(({ id }) => id === otherId)
                      return (
                        <div className="workflow-connection-row" key={connection.id}>
                          <span>{connection.from === selectedNode.id ? 'To' : 'From'} {other?.label}</span>
                          <button
                            type="button"
                            aria-label="Delete workflow connection"
                            onClick={() => disconnectConnection(connection.id)}
                          >
                            <Trash2 size={13} />
                          </button>
                        </div>
                      )
                    })}
                  </div>
                )}
                <button type="button" className="workflow-control-button secondary danger" onClick={deleteSelectedNode}>
                  <Trash2 size={14} /> Delete block
                </button>
              </div>
            ) : (
              <p className="workflow-empty-state">
                Select a block on the canvas to edit it. Workflow name and schedule settings are available here.
              </p>
            )}
          </section>

          <section className="workflow-properties-section workflow-schedule-section">
            <div className="workflow-panel-heading">
              <h2>Daily schedule</h2>
              <span>Optional</span>
            </div>
            <label className="workflow-toggle-field">
              <input
                type="checkbox"
                checked={workflow.schedule.enabled}
                onChange={(event) => updateSchedule('enabled', event.target.checked)}
              />
              Enable daily schedule configuration
            </label>
            <label className="workflow-field">
              Start time
              <input
                type="time"
                value={workflow.schedule.startTime}
                onChange={(event) => updateSchedule('startTime', event.target.value)}
                disabled={!workflow.schedule.enabled}
              />
            </label>
            <label className="workflow-toggle-field">
              <input
                type="checkbox"
                checked={workflow.schedule.repeatDaily}
                onChange={(event) => updateSchedule('repeatDaily', event.target.checked)}
                disabled={!workflow.schedule.enabled}
              />
              Repeat daily
            </label>
            <label className="workflow-field">
              Execution duration (minutes)
              <input
                type="number"
                min="1"
                max="1440"
                value={workflow.schedule.durationMinutes}
                onChange={(event) => updateSchedule(
                  'durationMinutes',
                  Math.max(1, Math.min(1440, Number(event.target.value) || 1)),
                )}
                disabled={!workflow.schedule.enabled}
              />
            </label>
            <p className="workflow-schedule-note">
              Schedule settings are saved only. No background scheduler is connected, and saving never starts the robot.
            </p>
          </section>

          <section className="workflow-execution-controls">
            <div className="workflow-panel-heading">
              <h2>Execution</h2>
              <span className="workflow-unavailable-state">Not connected</span>
            </div>
            <p>Nav2 action execution is unavailable in this frontend. No goals are sent from this builder.</p>
            <div className="workflow-execution-buttons">
              <button type="button" className="workflow-control-button" onClick={startWorkflow}>
                <Play size={14} /> Start Workflow
              </button>
              <button type="button" className="workflow-control-button secondary" disabled title="No workflow execution is active.">
                <Square size={13} /> Stop Workflow
              </button>
            </div>
          </section>
        </aside>
      </div>
    </section>
  )
}
