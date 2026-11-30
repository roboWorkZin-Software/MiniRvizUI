import { drawLabel } from './drawingUtils.js'

const occupancyColors = {
  EMPTY: '#66d58c',
  OCCUPIED: '#ed7474',
  UNKNOWN: '#929da2',
}

function drawRect(ctx, object, { fill, stroke, dashed = false }) {
  ctx.save()
  ctx.translate(object.x, object.y)
  ctx.rotate(object.yaw || 0)
  ctx.fillStyle = fill
  ctx.strokeStyle = stroke
  ctx.lineWidth = 0.035
  if (dashed) ctx.setLineDash([0.12, 0.08])
  ctx.beginPath()
  ctx.rect(-object.width / 2, -object.length / 2, object.width, object.length)
  ctx.fill()
  ctx.stroke()
  ctx.restore()
}

function drawChair(ctx, chair, color = '#91a5a9') {
  ctx.save()
  ctx.translate(chair.x, chair.y)
  ctx.rotate(chair.yaw || 0)
  ctx.fillStyle = '#1c3035'
  ctx.strokeStyle = color
  ctx.lineWidth = 0.025
  ctx.beginPath()
  const width = chair.width || 0.3
  const length = chair.length || 0.3
  ctx.roundRect(-width / 2, -length / 2, width, length, 0.035)
  ctx.fill()
  ctx.stroke()
  ctx.restore()
}

function drawTable(ctx, table, selected) {
  const color = occupancyColors[table.occupancy] || occupancyColors.UNKNOWN
  table.chairs?.forEach((chair) => drawChair(ctx, chair, color))
  ctx.save()
  ctx.translate(table.x, table.y)
  ctx.rotate(table.yaw || 0)
  ctx.fillStyle = '#9b7c54'
  ctx.strokeStyle = color
  ctx.lineWidth = 0.035
  ctx.beginPath()
  ctx.rect(-table.width / 2, -table.length / 2, table.width, table.length)
  ctx.fill()
  ctx.stroke()
  ctx.strokeStyle = '#ead6b2a8'
  ctx.lineWidth = 0.012
  ctx.beginPath()
  ctx.rect(
    -table.width / 2 + 0.045,
    -table.length / 2 + 0.045,
    table.width - 0.09,
    table.length - 0.09,
  )
  ctx.stroke()
  for (const xSign of [-1, 1]) {
    for (const ySign of [-1, 1]) {
      ctx.fillStyle = '#514431'
      ctx.strokeStyle = '#d7c09d'
      ctx.fillRect(xSign * (table.width / 2 - 0.07) - 0.035, ySign * (table.length / 2 - 0.07) - 0.035, 0.07, 0.07)
      ctx.strokeRect(xSign * (table.width / 2 - 0.07) - 0.035, ySign * (table.length / 2 - 0.07) - 0.035, 0.07, 0.07)
    }
  }
  drawLabel(ctx, table.id, 0, -0.06, { color: '#edf2f2', fontSize: 0.14, weight: 700 })
  drawLabel(ctx, table.occupancy || 'UNKNOWN', 0, 0.13, { color, fontSize: 0.105, weight: 700 })
  drawLabel(
    ctx,
    `${table.width.toFixed(2)} x ${table.length.toFixed(2)} m`,
    0,
    table.length / 2 + 0.12,
    { color: '#aebabc', fontSize: 0.1 },
  )
  ctx.restore()
  if (selected) drawRect(ctx, table, { fill: '#9de2b008', stroke: '#9de2b0' , dashed: true })
}

function drawArea(ctx, area, selected) {
  const palette = area.type === 'obstacle'
    ? ['#ed747424', '#ed7474']
    : area.type === 'kitchen'
    ? ['#d3a35b18', '#d3a35b']
    : area.type === 'dining'
      ? ['#76be8e17', '#76be8e']
      : area.type === 'corridor'
        ? ['#74a7c018', '#74a7c0']
        : ['#a0b0b51a', '#a0b0b5']
  drawRect(ctx, area, { fill: palette[0], stroke: selected ? '#9de2b0' : palette[1], dashed: selected })
  drawLabel(ctx, area.label || area.type.toUpperCase(), area.x, area.y, {
    color: '#e4eeed',
    fontSize: Math.min(0.18, Math.max(0.11, area.width / 15)),
    weight: 700,
  })
}

function drawMarker(ctx, marker, selected) {
  const colors = {
    entrance: '#64c6a1',
    exit: '#ed8d76',
    charging: '#78aef2',
    obstacle: '#ed7474',
  }
  const color = colors[marker.type] || '#c3cdd0'
  ctx.save()
  ctx.translate(marker.x, marker.y)
  ctx.rotate(marker.yaw || 0)
  ctx.fillStyle = `${color}33`
  ctx.strokeStyle = selected ? '#ffffff' : color
  ctx.lineWidth = 0.035
  ctx.beginPath()
  if (marker.type === 'obstacle') {
    ctx.rect(-0.2, -0.2, 0.4, 0.4)
  } else {
    ctx.arc(0, 0, 0.2, 0, Math.PI * 2)
  }
  ctx.fill()
  ctx.stroke()
  ctx.restore()
  drawLabel(ctx, marker.label, marker.x, marker.y + 0.34, { color, fontSize: 0.13, weight: 700 })
}

export function drawSemanticMap(ctx, semanticMap, { selectedObject } = {}) {
  if (!semanticMap) return
  for (const area of semanticMap.areas) {
    if (area.kind === 'marker') continue
    drawArea(ctx, area, selectedObject?.type === 'area' && selectedObject.id === area.id)
  }
  semanticMap.chairs.forEach((chair) => drawChair(ctx, chair))
  for (const table of semanticMap.tables) {
    drawTable(ctx, table, selectedObject?.type === 'table' && selectedObject.id === table.id)
  }
  for (const area of semanticMap.areas) {
    if (area.kind === 'marker') {
      drawMarker(ctx, area, selectedObject?.type === 'area' && selectedObject.id === area.id)
    }
  }
}

export function drawAnnotationSelection(ctx, object) {
  if (!object || object.kind === 'marker') return
  const top = object.length / 2
  const right = object.width / 2
  ctx.save()
  ctx.translate(object.x, object.y)
  ctx.rotate(object.yaw || 0)
  ctx.strokeStyle = '#a8e7b6'
  ctx.fillStyle = '#10191d'
  ctx.lineWidth = 0.025
  ctx.setLineDash([0.08, 0.06])
  ctx.strokeRect(-right, -top, object.width, object.length)
  ctx.setLineDash([])
  ctx.beginPath()
  ctx.arc(right, -top, 0.08, 0, Math.PI * 2)
  ctx.fill()
  ctx.stroke()
  ctx.beginPath()
  ctx.moveTo(0, -top)
  ctx.lineTo(0, -top - 0.3)
  ctx.stroke()
  ctx.beginPath()
  ctx.arc(0, -top - 0.3, 0.075, 0, Math.PI * 2)
  ctx.fill()
  ctx.stroke()
  ctx.restore()
}
