import assert from 'node:assert/strict'
import test from 'node:test'
import { decodeRosCompressedImage, decodeRosRgbImage } from './RosImage.js'

test('creates a data URL from the compressed JPEG camera transport', () => {
  assert.deepEqual(decodeRosCompressedImage({
    format: 'jpeg',
    data: 'AA==',
  }), {
    src: 'data:image/jpeg;base64,AA==',
  })
})

test('rejects unsupported compressed image formats and invalid payloads', () => {
  assert.match(decodeRosCompressedImage({
    format: 'png',
    data: 'AA==',
  }).error, /unsupported/)
  assert.match(decodeRosCompressedImage({
    format: 'jpeg',
    data: 'not-base64',
  }).error, /invalid/)
})

test('decodes RGB rows while respecting ROS image row padding', () => {
  const decoded = decodeRosRgbImage({
    width: 2,
    height: 1,
    encoding: 'rgb8',
    step: 8,
    data: [255, 0, 0, 0, 255, 0, 9, 9],
  })

  assert.deepEqual([...decoded.pixels], [
    255, 0, 0, 255,
    0, 255, 0, 255,
  ])
})

test('converts BGR and monochrome images into RGB canvas pixels', () => {
  assert.deepEqual([...decodeRosRgbImage({
    width: 1,
    height: 1,
    encoding: 'bgr8',
    step: 3,
    data: [10, 20, 30],
  }).pixels], [30, 20, 10, 255])
  assert.deepEqual([...decodeRosRgbImage({
    width: 1,
    height: 1,
    encoding: 'mono8',
    step: 1,
    data: [80],
  }).pixels], [80, 80, 80, 255])
})

test('reports unsupported encodings and truncated image data', () => {
  assert.match(decodeRosRgbImage({
    width: 1,
    height: 1,
    encoding: '16UC1',
    data: [0, 1],
  }).error, /unsupported/)
  assert.match(decodeRosRgbImage({
    width: 2,
    height: 1,
    encoding: 'rgb8',
    step: 6,
    data: [1, 2, 3],
  }).error, /shorter/)
  assert.match(decodeRosRgbImage({
    width: 2,
    height: 1,
    encoding: 'rgb8',
    step: 5,
    data: [1, 2, 3, 4, 5, 6],
  }).error, /stride/)
})
