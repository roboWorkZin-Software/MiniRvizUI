import assert from 'node:assert/strict'
import test from 'node:test'
import { mapClickToDepthPixel } from './cameraDepth.js'

function clickAt(clientX, clientY, rect, naturalWidth = 1280, naturalHeight = 720) {
  return mapClickToDepthPixel({
    clientX,
    clientY,
    currentTarget: {
      naturalWidth,
      naturalHeight,
      getBoundingClientRect: () => rect,
    },
  }, naturalWidth, naturalHeight)
}

test('maps clicks on a displayed depth image to source-resolution pixels', () => {
  assert.deepEqual(clickAt(320, 180, {
    left: 0,
    top: 0,
    width: 640,
    height: 360,
  }), { u: 640, v: 360 })
})

test('accounts for letterboxing and rejects clicks outside the image content', () => {
  const squareBox = { left: 10, top: 20, width: 400, height: 400 }
  assert.deepEqual(clickAt(210, 220, squareBox), { u: 640, v: 360 })
  assert.equal(clickAt(210, 50, squareBox), null)
})

test('maps image corners to valid source pixels', () => {
  assert.deepEqual(clickAt(0, 0, {
    left: 0,
    top: 0,
    width: 640,
    height: 360,
  }), { u: 0, v: 0 })
  assert.deepEqual(clickAt(640, 360, {
    left: 0,
    top: 0,
    width: 640,
    height: 360,
  }), { u: 1279, v: 719 })
})
