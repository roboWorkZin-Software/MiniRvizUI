import { quaternionToYaw } from '../../utils/coordinateUtils.js'

export const OCCUPANCY_PALETTES = {
  classic: {
    free: '#353a3d',
    occupied: '#dce4e5',
    unknown: '#292b2d',
  },
  live: {
    free: '#4ba8dc',
    occupied: '#172c3a',
    unknown: '#d9e0e4',
    rgb: {
      free: [75, 168, 220],
      occupied: [23, 44, 58],
      unknown: [217, 224, 228],
    },
  },
  completed: {
    free: '#ffffff',
    occupied: '#203b44',
    unknown: '#708986',
    rgb: {
      free: [255, 255, 255],
      occupied: [32, 59, 68],
      unknown: [112, 137, 134],
    },
  },
}

const rasterCache = new WeakMap()
export const COMPLETED_FREE_THRESHOLD = 25
export const COMPLETED_OCCUPIED_THRESHOLD = 65

export const DEFAULT_COMPLETED_MAP_COLOR = OCCUPANCY_PALETTES.completed.occupied

function colorToRgb(color) {
  if (!/^#[0-9a-f]{6}$/i.test(color)) return null
  return [
    Number.parseInt(color.slice(1, 3), 16),
    Number.parseInt(color.slice(3, 5), 16),
    Number.parseInt(color.slice(5, 7), 16),
  ]
}

function rgbToHex([red, green, blue]) {
  return `#${[red, green, blue]
    .map((channel) => channel.toString(16).padStart(2, '0'))
    .join('')}`
}

function mixColors(first, second, amount) {
  return first.map((channel, index) => Math.round(
    channel * (1 - amount) + second[index] * amount,
  ))
}

export function getOccupancyPalette(
  presentation,
  completedMapColor = DEFAULT_COMPLETED_MAP_COLOR,
) {
  const palette = OCCUPANCY_PALETTES[presentation] || OCCUPANCY_PALETTES.classic
  const selectedColor = colorToRgb(completedMapColor)
  if (
    presentation !== 'completed'
    || !selectedColor
    || completedMapColor.toLowerCase() === DEFAULT_COMPLETED_MAP_COLOR
  ) return palette

  const free = mixColors(palette.rgb.free, selectedColor, 0.14)
  const boundary = rgbToHex(mixColors(selectedColor, [0, 0, 0], 0.45))
  const rgb = {
    ...palette.rgb,
    free,
    occupied: selectedColor,
  }

  return {
    ...palette,
    free: rgbToHex(free),
    occupied: completedMapColor,
    boundary,
    rgb,
  }
}

export function getObservedMapBounds(map) {
  const { width, height, resolution } = map?.info || {}
  if (!Number.isInteger(width) || !Number.isInteger(height)
    || !Number.isFinite(resolution) || resolution <= 0
    || !map.data || map.data.length !== width * height) return null

  let minX = width
  let minY = height
  let maxX = -1
  let maxY = -1
  for (let index = 0; index < map.data.length; index += 1) {
    if (Number(map.data[index]) < 0) continue
    const x = index % width
    const y = Math.floor(index / width)
    minX = Math.min(minX, x)
    minY = Math.min(minY, y)
    maxX = Math.max(maxX, x)
    maxY = Math.max(maxY, y)
  }
  if (maxX < minX || maxY < minY) return null

  const position = map.info.origin?.position || { x: 0, y: 0 }
  const yaw = quaternionToYaw(map.info.origin?.orientation)
  const cosine = Math.cos(yaw)
  const sine = Math.sin(yaw)
  const corners = [
    [minX, minY],
    [maxX + 1, minY],
    [minX, maxY + 1],
    [maxX + 1, maxY + 1],
  ].map(([x, y]) => ({
    x: position.x + (x * resolution) * cosine - (y * resolution) * sine,
    y: position.y + (x * resolution) * sine + (y * resolution) * cosine,
  }))
  const minWorldX = Math.min(...corners.map(({ x }) => x))
  const maxWorldX = Math.max(...corners.map(({ x }) => x))
  const minWorldY = Math.min(...corners.map(({ y }) => y))
  const maxWorldY = Math.max(...corners.map(({ y }) => y))
  return {
    x: minWorldX,
    y: minWorldY,
    width: maxWorldX - minWorldX,
    height: maxWorldY - minWorldY,
    centerX: (minWorldX + maxWorldX) / 2,
    centerY: (minWorldY + maxWorldY) / 2,
  }
}

function occupancyRaster(map, presentation, palette, completedMapColor) {
  if (typeof document === 'undefined') return null
  let variants = rasterCache.get(map)
  if (!variants) {
    variants = new Map()
    rasterCache.set(map, variants)
  }
  const variant = presentation === 'completed'
    ? `${presentation}:${completedMapColor.toLowerCase()}`
    : presentation
  if (variants.has(variant)) return variants.get(variant)
  if (presentation === 'completed') {
    for (const key of variants.keys()) {
      if (key.startsWith('completed:')) variants.delete(key)
    }
  }

  const { width, height } = map.info
  const canvas = document.createElement('canvas')
  canvas.width = width
  canvas.height = height
  const rasterContext = canvas.getContext('2d')
  if (!rasterContext) return null

  const image = rasterContext.createImageData(width, height)
  for (let y = 0; y < height; y += 1) {
    for (let x = 0; x < width; x += 1) {
      const index = y * width + x
      const value = Number(map.data[index])
      let color
      if (presentation === 'completed'
        && (value < 0
          || value > COMPLETED_FREE_THRESHOLD && value < COMPLETED_OCCUPIED_THRESHOLD)) {
        color = palette.rgb.unknown
      } else if (value < 0) {
        color = palette.rgb.unknown
      } else if (value >= (
        presentation === 'completed' ? COMPLETED_OCCUPIED_THRESHOLD : 50
      )) {
        color = palette.rgb.occupied
      } else {
        color = palette.rgb.free
      }
      const pixel = ((height - 1 - y) * width + x) * 4
      image.data[pixel] = color[0]
      image.data[pixel + 1] = color[1]
      image.data[pixel + 2] = color[2]
      image.data[pixel + 3] = 255
    }
  }
  rasterContext.putImageData(image, 0, 0)
  variants.set(variant, canvas)
  return canvas
}

function drawCompletedWallBoundaries(ctx, map, palette) {
  const { width, height, resolution } = map.info
  const origin = map.info.origin?.position || { x: 0, y: 0 }
  const yaw = quaternionToYaw(map.info.origin?.orientation)
  const isFree = (index) => {
    const value = Number(map.data[index])
    return value >= 0 && value <= COMPLETED_FREE_THRESHOLD
  }

  ctx.save()
  ctx.translate(origin.x, origin.y)
  ctx.rotate(yaw)
  ctx.beginPath()
  for (let y = 0; y < height; y += 1) {
    for (let x = 0; x < width; x += 1) {
      const cell = y * width + x
      if (Number(map.data[cell]) < COMPLETED_OCCUPIED_THRESHOLD) continue
      if (y > 0 && isFree(cell - width)) {
        ctx.moveTo(x * resolution, y * resolution)
        ctx.lineTo((x + 1) * resolution, y * resolution)
      }
      if (x + 1 < width && isFree(cell + 1)) {
        ctx.moveTo((x + 1) * resolution, y * resolution)
        ctx.lineTo((x + 1) * resolution, (y + 1) * resolution)
      }
      if (y + 1 < height && isFree(cell + width)) {
        ctx.moveTo((x + 1) * resolution, (y + 1) * resolution)
        ctx.lineTo(x * resolution, (y + 1) * resolution)
      }
      if (x > 0 && isFree(cell - 1)) {
        ctx.moveTo(x * resolution, (y + 1) * resolution)
        ctx.lineTo(x * resolution, y * resolution)
      }
    }
  }
  ctx.strokeStyle = palette.boundary || palette.occupied
  ctx.lineWidth = Math.max(resolution * 0.16, 0.006)
  ctx.lineCap = 'butt'
  ctx.lineJoin = 'round'
  ctx.stroke()
  ctx.restore()
}

export function drawOccupancyMap(
  ctx,
  map,
  presentation = 'classic',
  completedMapColor = DEFAULT_COMPLETED_MAP_COLOR,
) {
  const { width, height, resolution } = map.info
  const origin = map.info.origin?.position || { x: 0, y: 0 }
  const yaw = quaternionToYaw(map.info.origin?.orientation)
  const palette = getOccupancyPalette(presentation, completedMapColor)
  const raster = palette.rgb
    ? occupancyRaster(map, presentation, palette, completedMapColor)
    : null

  ctx.save()
  ctx.translate(origin.x, origin.y)
  ctx.rotate(yaw)

  if (raster && typeof ctx.drawImage === 'function') {
    ctx.translate(0, height * resolution)
    ctx.scale(1, -1)
    ctx.imageSmoothingEnabled = false
    ctx.drawImage(raster, 0, 0, width * resolution, height * resolution)
  } else {
    for (let y = 0; y < height; y += 1) {
      for (let x = 0; x < width; x += 1) {
        const occupancy = Number(map.data[y * width + x])
        if (occupancy < 0 && presentation !== 'completed') continue
        if (occupancy < 0
          || presentation === 'completed'
          && occupancy > COMPLETED_FREE_THRESHOLD
          && occupancy < COMPLETED_OCCUPIED_THRESHOLD) {
          ctx.fillStyle = palette.unknown
          ctx.fillRect(x * resolution, y * resolution, resolution, resolution)
          continue
        }
        ctx.fillStyle = occupancy >= (
          presentation === 'completed' ? COMPLETED_OCCUPIED_THRESHOLD : 50
        )
          ? palette.occupied
          : palette.free
        ctx.fillRect(x * resolution, y * resolution, resolution, resolution)
      }
    }
  }

  ctx.restore()
  if (presentation === 'completed') drawCompletedWallBoundaries(ctx, map, palette)
}

export function drawMapGeometry(ctx, geometry) {
  if (!geometry) return

  ctx.save()
  ctx.lineWidth = 0.012
  ctx.strokeStyle = '#929da0'
  ctx.beginPath()
  for (const [start, end] of geometry.environmentBoundary) {
    ctx.moveTo(start.x, start.y)
    ctx.lineTo(end.x, end.y)
  }
  ctx.stroke()

  for (const region of geometry.regions) {
    ctx.beginPath()
    ctx.strokeStyle = region.classification === 'Possible Table' ? '#d6b66e' : '#c1cbce'
    ctx.lineWidth = region.classification === 'Possible Table' ? 0.018 : 0.009
    for (const [start, end] of region.contourSegments) {
      ctx.moveTo(start.x, start.y)
      ctx.lineTo(end.x, end.y)
    }
    ctx.stroke()
  }
  ctx.restore()
}
