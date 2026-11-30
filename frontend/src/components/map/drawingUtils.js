export function drawLabel(ctx, label, x, y, {
  color = '#b7c3c4',
  fontSize = 0.16,
  align = 'center',
  weight = 600,
} = {}) {
  ctx.save()
  ctx.translate(x, y)
  ctx.scale(1, -1)
  ctx.fillStyle = color
  ctx.font = `${weight} ${fontSize}px ui-sans-serif, system-ui, sans-serif`
  ctx.textAlign = align
  ctx.textBaseline = 'middle'
  ctx.fillText(label, 0, 0)
  ctx.restore()
}
