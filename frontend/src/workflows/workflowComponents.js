import { createWorkflowId } from './workflowStore.js'

const OPENCV_COMPONENT = {
  id: 'ACTION_OPENCV',
  type: 'opencv',
  label: 'OpenCV',
  category: 'Vision placeholder',
}

function readableLabel(value) {
  return value
    .replaceAll('_', ' ')
    .toLowerCase()
    .replace(/\b\w/g, (letter) => letter.toUpperCase())
}

function savedRoom(area, mapId) {
  return {
    id: area.id,
    type: 'room',
    label: area.label?.trim() || readableLabel(area.id),
    category: area.type || 'Room',
    referenceId: area.id,
    mapId,
    target: { x: area.x, y: area.y, yaw: area.yaw || 0 },
  }
}

export function getWorkflowComponentGroups(semanticMap, checkpoints = [], mapId = '') {
  const areas = Array.isArray(semanticMap?.areas) ? semanticMap.areas : []
  const tables = Array.isArray(semanticMap?.tables) ? semanticMap.tables : []
  const rooms = areas
    .filter((area) => area.kind !== 'marker')
    .map((area) => savedRoom(area, mapId))
  const locations = [
    ...areas
      .filter((area) => area.kind === 'marker')
      .map((area) => ({
        ...savedRoom(area, mapId),
        type: 'savedLocation',
        category: area.type || 'Saved location',
      })),
    ...tables.map((table) => ({
      id: table.id,
      type: 'table',
      label: table.label?.trim() || table.id,
      category: 'Table',
      referenceId: table.id,
      mapId,
      target: { x: table.x, y: table.y, yaw: table.yaw || 0 },
    })),
  ]
  const checkpointGroups = [...new Set(checkpoints.map(({ category }) => category))]
    .map((category) => ({
      id: `checkpoints-${category.toLowerCase().replaceAll(/[^a-z0-9]+/g, '-')}`,
      label: `${category} Checkpoints`,
      components: checkpoints.filter((checkpoint) => checkpoint.category === category)
        .map((checkpoint) => ({
          id: checkpoint.id,
          type: 'checkpoint',
          label: checkpoint.name,
          category: checkpoint.category,
          referenceId: checkpoint.id,
          mapId: checkpoint.mapId,
          target: { x: checkpoint.x, y: checkpoint.y, yaw: checkpoint.yaw },
        })),
    }))

  return [
    { id: 'rooms', label: 'Rooms & Areas', components: rooms },
    { id: 'locations', label: 'Saved Locations', components: locations },
    ...(checkpointGroups.length
      ? checkpointGroups
      : [{ id: 'checkpoints', label: 'Checkpoints', components: [] }]),
    { id: 'opencv', label: 'OpenCV', components: [OPENCV_COMPONENT] },
  ]
}

export function getWorkflowSavedMapGroups(mapNames, semanticMapsByMap, checkpoints = []) {
  return mapNames.map((mapId) => ({
    id: mapId,
    mapId,
    groups: getWorkflowComponentGroups(
      semanticMapsByMap.get(mapId) || null,
      checkpoints.filter((checkpoint) => checkpoint.mapId === mapId),
      mapId,
    ).filter((group) => group.id !== 'opencv'),
  }))
}

export function createWorkflowNode(component, position) {
  const defaults = {
    moveTo: { checkpointId: '', checkpointMapId: '' },
    wait: { durationSeconds: 30 },
    loop: { repeatCount: 2, startNodeId: '', endNodeId: '' },
    returnToDock: { checkpointId: '' },
    opencv: { displayName: component.label },
  }
  const node = {
    id: `node-${createWorkflowId().slice('workflow-'.length)}`,
    type: component.type,
    label: component.label,
    category: component.category,
    position,
    config: { ...(defaults[component.type] || {}) },
  }
  if (component.referenceId) node.referenceId = component.referenceId
  if (component.mapId) node.mapId = component.mapId
  if (component.target) node.config.target = component.target

  return node
}

export function getMissingCheckpointReferences(workflow, checkpointsByMap) {
  const references = workflow.nodes.flatMap((node) => {
    if (node.type === 'checkpoint') {
      return [{ id: node.referenceId, mapId: node.mapId || workflow.mapId }]
    }
    if (node.type === 'moveTo' || node.type === 'returnToDock') {
      return [{
        id: node.config.checkpointId,
        mapId: node.config.checkpointMapId || node.mapId || workflow.mapId,
      }]
    }
    return []
  }).filter(({ id }) => id)

  return [...new Map(references.map((reference) => [
    `${reference.mapId}:${reference.id}`,
    reference,
  ])).values()].filter(({ id, mapId }) => (
    !mapId
    || !checkpointsByMap.get(mapId)?.some((checkpoint) => (
      checkpoint.id.toUpperCase() === id.toUpperCase()
    ))
  ))
}
