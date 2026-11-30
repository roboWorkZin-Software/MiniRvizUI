export function mapClickToDepthPixel(event, width, height) {
  const image = event?.currentTarget
  const rect = image?.getBoundingClientRect?.()
  const imageWidth = image?.naturalWidth || width
  const imageHeight = image?.naturalHeight || height
  if (
    !rect
    || !Number.isFinite(imageWidth) || imageWidth <= 0
    || !Number.isFinite(imageHeight) || imageHeight <= 0
    || !Number.isFinite(rect.width) || rect.width <= 0
    || !Number.isFinite(rect.height) || rect.height <= 0
  ) return null

  const imageAspect = imageWidth / imageHeight
  const boxAspect = rect.width / rect.height
  const renderedWidth = boxAspect > imageAspect
    ? rect.height * imageAspect
    : rect.width
  const renderedHeight = boxAspect > imageAspect
    ? rect.height
    : rect.width / imageAspect
  const offsetX = (rect.width - renderedWidth) / 2
  const offsetY = (rect.height - renderedHeight) / 2
  const x = event.clientX - rect.left - offsetX
  const y = event.clientY - rect.top - offsetY
  if (x < 0 || y < 0 || x > renderedWidth || y > renderedHeight) return null

  return {
    u: Math.min(imageWidth - 1, Math.floor((x / renderedWidth) * imageWidth)),
    v: Math.min(imageHeight - 1, Math.floor((y / renderedHeight) * imageHeight)),
  }
}
