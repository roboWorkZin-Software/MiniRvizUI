import { quaternionToYaw } from '../../utils/coordinateUtils.js'
import {
  COMPLETED_FREE_THRESHOLD,
  COMPLETED_OCCUPIED_THRESHOLD,
} from './OccupancyLayer.js'

export function worldToGridCell(map, point) {
  const { width, height, resolution } = map?.info || {}
  const origin = map?.info?.origin
  if (!Number.isInteger(width) || !Number.isInteger(height)
    || !Number.isFinite(resolution) || resolution <= 0
    || !Number.isFinite(point?.x) || !Number.isFinite(point?.y)
    || !Number.isFinite(origin?.position?.x) || !Number.isFinite(origin?.position?.y)) {
    return null
  }
  const yaw = quaternionToYaw(origin.orientation)
  if (!Number.isFinite(yaw)) return null
  const dx = point.x - origin.position.x
  const dy = point.y - origin.position.y
  const x = Math.floor((dx * Math.cos(yaw) + dy * Math.sin(yaw)) / resolution)
  const y = Math.floor((-dx * Math.sin(yaw) + dy * Math.cos(yaw)) / resolution)
  return x >= 0 && x < width && y >= 0 && y < height ? { x, y } : null
}

export function gridCellToWorld(map, cell) {
  const { width, height, resolution } = map?.info || {}
  const origin = map?.info?.origin
  if (!Number.isInteger(width) || !Number.isInteger(height)
    || !Number.isFinite(resolution) || resolution <= 0
    || !Number.isInteger(cell?.x) || !Number.isInteger(cell?.y)
    || cell.x < 0 || cell.x >= width || cell.y < 0 || cell.y >= height
    || !Number.isFinite(origin?.position?.x) || !Number.isFinite(origin?.position?.y)) {
    return null
  }
  const yaw = quaternionToYaw(origin.orientation)
  if (!Number.isFinite(yaw)) return null
  const localX = (cell.x + 0.5) * resolution
  const localY = (cell.y + 0.5) * resolution
  return {
    x: origin.position.x + localX * Math.cos(yaw) - localY * Math.sin(yaw),
    y: origin.position.y + localX * Math.sin(yaw) + localY * Math.cos(yaw),
  }
}

export function inspectOccupancyCell(map, point) {
  const { width, height } = map?.info || {}
  if ((!Array.isArray(map?.data) && !ArrayBuffer.isView(map?.data))
    || map.data.length !== width * height) {
    return { kind: 'invalid', cell: null, value: null, point: null }
  }
  const cell = worldToGridCell(map, point)
  if (!cell) return { kind: 'outside', cell: null, value: null, point: null }
  const value = Number(map.data[cell.y * width + cell.x])
  if (!Number.isInteger(value) || value < -1 || value > 100) {
    return { kind: 'invalid', cell, value, point: null }
  }
  const kind = value >= COMPLETED_OCCUPIED_THRESHOLD
    ? 'occupied'
    : value < 0 || value > COMPLETED_FREE_THRESHOLD
      ? 'unknown'
      : 'free'
  return {
    kind,
    cell,
    value,
    point: kind === 'occupied' ? gridCellToWorld(map, cell) : null,
  }
}

export function gridLineCells(start, end) {
  if (!start || !end) return []
  let x = start.x
  let y = start.y
  const dx = Math.abs(end.x - start.x)
  const dy = Math.abs(end.y - start.y)
  const sx = start.x < end.x ? 1 : -1
  const sy = start.y < end.y ? 1 : -1
  let error = dx - dy
  const cells = []
  while (true) {
    cells.push({ x, y })
    if (x === end.x && y === end.y) break
    const doubledError = 2 * error
    if (doubledError > -dy) {
      error -= dy
      x += sx
    }
    if (doubledError < dx) {
      error += dx
      y += sy
    }
  }
  return cells
}

function editedMap(map, edits, value) {
  if (!map?.info || !Array.isArray(map.data) && !ArrayBuffer.isView(map.data)
    || !Number.isInteger(value) || value < -1 || value > 100) return null
  const { width, height } = map.info
  const data = Array.from(map.data, Number)
  let changed = false
  for (const { x, y } of edits) {
    if (x < 0 || y < 0 || x >= width || y >= height) continue
    const index = y * width + x
    if (data[index] !== value) {
      data[index] = value
      changed = true
    }
  }
  return changed ? { ...map, data } : map
}

export function paintGridStroke(map, start, end, value) {
  return editedMap(map, gridLineCells(start, end), value)
}

export function paintGridRegion(map, region, value) {
  if (!region || !Number.isInteger(region.minX) || !Number.isInteger(region.maxX)
    || !Number.isInteger(region.minY) || !Number.isInteger(region.maxY)) return null
  const edits = []
  for (let y = region.minY; y <= region.maxY; y += 1) {
    for (let x = region.minX; x <= region.maxX; x += 1) edits.push({ x, y })
  }
  return editedMap(map, edits, value)
}
