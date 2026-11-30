export function drawLidarPoints(ctx, points) {
  if (!points?.length) return
  ctx.save()
  ctx.fillStyle = '#21a8ff'
  ctx.shadowColor = '#21a8ff66'
  ctx.shadowBlur = 0.08
  for (const point of points) {
    ctx.beginPath()
    ctx.arc(point.x, point.y, 0.035, 0, Math.PI * 2)
    ctx.fill()
  }
  ctx.restore()
}
