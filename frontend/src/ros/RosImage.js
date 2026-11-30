const COLOR_ENCODINGS = {
  rgb8: { channels: 3, order: [0, 1, 2] },
  bgr8: { channels: 3, order: [2, 1, 0] },
  rgba8: { channels: 4, order: [0, 1, 2, 3] },
  bgra8: { channels: 4, order: [2, 1, 0, 3] },
  mono8: { channels: 1, order: [0, 0, 0] },
}

function imageBytes(data) {
  if (data instanceof ArrayBuffer) return new Uint8Array(data)
  if (ArrayBuffer.isView(data)) {
    return new Uint8Array(data.buffer, data.byteOffset, data.byteLength)
  }
  if (Array.isArray(data)) return Uint8Array.from(data)
  if (typeof data === 'string') {
    try {
      const binary = atob(data)
      return Uint8Array.from(binary, (character) => character.charCodeAt(0))
    } catch {
      return null
    }
  }
  return null
}

export function decodeRosCompressedImage(message) {
  const format = typeof message?.format === 'string'
    ? message.format.split(';', 1)[0].trim().toLowerCase()
    : ''
  if (format !== 'jpeg' && format !== 'jpg') {
    return { error: `Compressed RGB format "${format || 'unknown'}" is unsupported.` }
  }

  const { data } = message
  if (typeof data !== 'string' || !data
    || data.length % 4 !== 0
    || !/^[A-Za-z0-9+/]*={0,2}$/.test(data)) {
    return { error: 'Compressed RGB image data is invalid.' }
  }

  return { src: `data:image/jpeg;base64,${data}` }
}

export function decodeRosRgbImage(message) {
  const { width, height, encoding } = message || {}
  if (!Number.isInteger(width) || width <= 0
    || !Number.isInteger(height) || height <= 0) {
    return { error: 'RGB image has invalid dimensions.' }
  }

  const format = COLOR_ENCODINGS[encoding]
  if (!format) {
    return { error: `RGB image encoding "${encoding || 'unknown'}" is unsupported.` }
  }

  const rowBytes = width * format.channels
  const step = message.step
  if (!Number.isInteger(step) || step < rowBytes) {
    return { error: 'RGB image has an invalid row stride.' }
  }
  const bytes = imageBytes(message.data)
  if (!bytes || bytes.length < step * height) {
    return { error: 'RGB image data is missing or shorter than its dimensions.' }
  }

  const pixels = new Uint8ClampedArray(width * height * 4)
  for (let y = 0; y < height; y += 1) {
    const sourceRow = y * step
    const targetRow = y * width * 4
    for (let x = 0; x < width; x += 1) {
      const sourcePixel = sourceRow + x * format.channels
      const targetPixel = targetRow + x * 4
      pixels[targetPixel] = bytes[sourcePixel + format.order[0]]
      pixels[targetPixel + 1] = bytes[sourcePixel + format.order[1]]
      pixels[targetPixel + 2] = bytes[sourcePixel + format.order[2]]
      pixels[targetPixel + 3] = format.channels === 4
        ? bytes[sourcePixel + format.order[3]]
        : 255
    }
  }

  return { width, height, pixels }
}
