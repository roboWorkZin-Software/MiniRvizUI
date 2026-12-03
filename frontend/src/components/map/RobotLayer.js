import { drawLabel } from './drawingUtils.js'

const CHECKPOINT_STYLES = {
  Table: { color: '#58c7b1', icon: 'T' },
  Kitchen: { color: '#efa85a', icon: 'K' },
  'Charging Station': { color: '#e8d05f', icon: 'C' },
  'Docking Station': { color: '#9e8cf0', icon: 'D' },
  Entrance: { color: '#70a8f5', icon: 'E' },
  'Pickup Point': { color: '#ed8cc1', icon: 'P' },
  'Delivery Point': { color: '#f07f71', icon: 'V' },
  Custom: { color: '#b2c0c5', icon: 'X' },
}

export function drawPlannedPath(ctx, points) {
  if (!points || points.length < 2) return
  ctx.save()
  ctx.strokeStyle = '#72a9ed'
  ctx.lineWidth = 0.045
  ctx.lineCap = 'round'
  ctx.lineJoin = 'round'
  ctx.setLineDash([0.13, 0.12])
  ctx.beginPath()
  points.forEach((point, index) => {
    if (index === 0) ctx.moveTo(point.x, point.y)
    else ctx.lineTo(point.x, point.y)
  })
  ctx.stroke()
  ctx.restore()
}

export function drawRobot(ctx, pose, label = 'Pengro') {
  if (!pose) return
  ctx.save()
  ctx.translate(pose.x, pose.y)
  ctx.rotate(pose.yaw || 0)
  ctx.shadowColor = '#87e0a455'
  ctx.shadowBlur = 0.25
  ctx.fillStyle = '#b5efc2'
  ctx.strokeStyle = '#e0f8e5'
  ctx.lineWidth = 0.04
  ctx.beginPath()
  ctx.arc(0, 0, 0.24, 0, Math.PI * 2)
  ctx.fill()
  ctx.stroke()
  ctx.shadowBlur = 0
  ctx.fillStyle = '#335b41'
  ctx.beginPath()
  ctx.moveTo(0.32, 0)
  ctx.lineTo(0.08, 0.105)
  ctx.lineTo(0.08, -0.105)
  ctx.closePath()
  ctx.fill()
  ctx.restore()
  drawLabel(ctx, label, pose.x, pose.y + 0.39, { color: '#b5efc2', fontSize: 0.14 })
}

export function drawTrackedPeople(ctx, people = []) {
  for (const person of people) {
    ctx.save()
    ctx.fillStyle = '#db91e8'
    ctx.strokeStyle = '#f2d5f7'
    ctx.lineWidth = 0.035
    ctx.beginPath()
    ctx.arc(person.x, person.y, 0.16, 0, Math.PI * 2)
    ctx.fill()
    ctx.stroke()
    ctx.restore()
    const association = person.tableId || person.interactionState || person.posture
    drawLabel(ctx, association ? `${person.id} · ${association}` : person.id, person.x, person.y + 0.25, {
      color: '#efc8f4',
      fontSize: 0.1,
      weight: 700,
    })
  }
}

export function drawNavigationGoal(ctx, goal, label) {
  if (!goal) return
  ctx.save()
  ctx.strokeStyle = '#73aaf2'
  ctx.lineWidth = 0.04
  ctx.setLineDash([0.08, 0.07])
  ctx.beginPath()
  ctx.arc(goal.x, goal.y, 0.26, 0, Math.PI * 2)
  ctx.stroke()
  ctx.setLineDash([])
  ctx.fillStyle = '#73aaf2'
  ctx.beginPath()
  ctx.arc(goal.x, goal.y, 0.065, 0, Math.PI * 2)
  ctx.fill()
  ctx.restore()
  if (label) drawLabel(ctx, label, goal.x, goal.y + 0.38, { color: '#a9c9f1', fontSize: 0.13 })
}

export function drawInitialPosePreview(ctx, pose) {
  if (!pose) return
  ctx.save()
  ctx.translate(pose.x, pose.y)
  ctx.rotate(pose.yaw || 0)
  ctx.strokeStyle = '#f2c66d'
  ctx.fillStyle = '#f2c66d'
  ctx.lineWidth = 0.045
  ctx.setLineDash([0.12, 0.09])
  ctx.beginPath()
  ctx.arc(0, 0, 0.26, 0, Math.PI * 2)
  ctx.stroke()
  ctx.setLineDash([])
  ctx.beginPath()
  ctx.moveTo(0.36, 0)
  ctx.lineTo(0.11, 0.12)
  ctx.lineTo(0.11, -0.12)
  ctx.closePath()
  ctx.fill()
  ctx.restore()
  drawLabel(ctx, 'Selected initial pose', pose.x, pose.y + 0.42, {
    color: '#f5d58f',
    fontSize: 0.14,
    weight: 700,
  })
}

export function drawCheckpoints(ctx, checkpoints = [], selectedId = '') {
  for (const checkpoint of checkpoints) {
    const style = CHECKPOINT_STYLES[checkpoint.category] || CHECKPOINT_STYLES.Custom
    ctx.save()
    ctx.translate(checkpoint.x, checkpoint.y)
    ctx.fillStyle = selectedId === checkpoint.id ? '#f5d58f' : style.color
    ctx.strokeStyle = '#f1f7f8'
    ctx.lineWidth = 0.035
    ctx.beginPath()
    ctx.arc(0, 0, selectedId === checkpoint.id ? 0.18 : 0.14, 0, Math.PI * 2)
    ctx.fill()
    ctx.stroke()
    ctx.fillStyle = '#142126'
    ctx.font = 'bold 0.16px sans-serif'
    ctx.textAlign = 'center'
    ctx.textBaseline = 'middle'
    ctx.fillText(style.icon, 0, 0.005)
    ctx.restore()
    drawLabel(ctx, `${checkpoint.id} · ${checkpoint.name}`, checkpoint.x, checkpoint.y + 0.28, {
      color: '#dceef5',
      fontSize: 0.11,
      weight: 700,
    })
  }
}

export function drawSelectedObstacle(ctx, point, resolution) {
  if (!point || !Number.isFinite(resolution) || resolution <= 0) return
  const radius = Math.max(resolution * 0.72, 0.1)
  ctx.save()
  ctx.fillStyle = '#f4c95d55'
  ctx.strokeStyle = '#ffe08a'
  ctx.lineWidth = Math.max(resolution * 0.12, 0.025)
  ctx.beginPath()
  ctx.arc(point.x, point.y, radius, 0, Math.PI * 2)
  ctx.fill()
  ctx.stroke()
  ctx.restore()
}
