import assert from 'node:assert/strict'
import test from 'node:test'
import {
  finishMappingWorkflow,
  ensureMappingStack,
  loadStoredOccupancyMap,
  saveMapWorkflow,
  saveStoredOccupancyMap,
  startMappingWorkflow,
} from './MappingWorkflow.js'
import { ROS_SERVICES } from './RosTopics.js'

function occupancyGridFixture(data = new Int8Array([0, 100])) {
  return {
    frame: 'map',
    stamp: { sec: 12, nanosec: 345 },
    info: {
      map_load_time: { sec: 8, nanosec: 910 },
      width: 2,
      height: 1,
      resolution: 0.05,
      origin: {
        position: { x: -1, y: 2, z: 0 },
        orientation: { x: 0, y: 0, z: 0, w: 1 },
      },
    },
    data,
  }
}

test('Start Mapping checks readiness before resetting SLAM', async () => {
  const calls = []
  const readiness = await startMappingWorkflow(async (service, request) => {
    calls.push([service, request])
    return service === 'slamReadiness'
      ? { success: true, message: 'Mapping profile baseline is ready.' }
      : { result: 0 }
  })

  assert.deepEqual(calls, [
    ['slamReadiness', {}],
    ['slamReset', { pause_new_measurements: false }],
  ])
  assert.deepEqual(readiness, {
    success: true,
    message: 'Mapping profile baseline is ready.',
  })
})

test('Start Mapping starts ROS components before checking readiness', async () => {
  const calls = []
  await startMappingWorkflow(
    async (service, request) => {
      calls.push([service, request])
      return service === 'slamReadiness' ? { success: true } : { result: 0 }
    },
    undefined,
    async () => calls.push('start ROS components'),
  )

  assert.deepEqual(calls, [
    'start ROS components',
    ['slamReadiness', {}],
    ['slamReset', { pause_new_measurements: false }],
  ])
})

test('Start Mapping reports a process-manager startup error without calling ROS services', async () => {
  const calls = []
  await assert.rejects(
    startMappingWorkflow(
      async (...args) => calls.push(args),
      undefined,
      async () => { throw new Error('Gemini driver failed to start.') },
    ),
    /Gemini driver failed to start/,
  )
  assert.deepEqual(calls, [])
})

test('process-manager API propagates backend startup errors', async () => {
  await assert.rejects(
    ensureMappingStack(async () => ({
      ok: false,
      status: 503,
      json: async () => ({
        success: false,
        message: 'YDLIDAR X2 parameters are missing.',
      }),
    })),
    /YDLIDAR X2 parameters are missing/,
  )
})

test('Start Mapping does not reset SLAM when readiness fails', async () => {
  const calls = []
  await assert.rejects(
    startMappingWorkflow(async (service, request) => {
      calls.push([service, request])
      return { success: false, message: 'TF is not ready.' }
    }),
    /TF is not ready/,
  )
  assert.deepEqual(calls, [['slamReadiness', {}]])
})

test('Start Mapping requires a fresh map update and a second readiness check', async () => {
  const calls = []
  await startMappingWorkflow(
    async (service, request) => {
      calls.push([service, request])
      return service === 'slamReset'
        ? { result: 0 }
        : { success: true }
    },
    async () => calls.push('fresh /map update'),
  )

  assert.deepEqual(calls, [
    ['slamReadiness', {}],
    ['slamReset', { pause_new_measurements: false }],
    'fresh /map update',
    ['slamReadiness', {}],
  ])
})

test('Start Mapping returns the post-map readiness profile for the UI', async () => {
  const result = await startMappingWorkflow(
    async (service) => service === 'slamReset'
      ? { result: 0 }
      : {
        success: true,
        message: 'Mapping profile shadow is ready; RF2O owns odom -> base_link.',
      },
    async () => {},
  )

  assert.equal(result.message, 'Mapping profile shadow is ready; RF2O owns odom -> base_link.')
})

test('Start Mapping does not report success when the post-reset map update times out', async () => {
  const calls = []
  await assert.rejects(
    startMappingWorkflow(
      async (service, request) => {
        calls.push([service, request])
        return service === 'slamReadiness'
          ? { success: true }
          : { result: 0 }
      },
      async () => { throw new Error('No new OccupancyGrid arrived.') },
    ),
    /No new OccupancyGrid arrived/,
  )
  assert.deepEqual(calls, [
    ['slamReadiness', {}],
    ['slamReset', { pause_new_measurements: false }],
  ])
})

test('concurrent Start Mapping requests issue only one reset', async () => {
  const calls = []
  let releaseReadiness
  const readinessGate = new Promise((resolve) => {
    releaseReadiness = resolve
  })
  const callMappingService = async (service, request) => {
    calls.push([service, request])
    if (service === 'slamReadiness') {
      await readinessGate
      return { success: true }
    }
    return { result: 0 }
  }

  const firstStart = startMappingWorkflow(callMappingService)
  const secondStart = startMappingWorkflow(callMappingService)
  releaseReadiness()
  await Promise.all([firstStart, secondStart])

  assert.deepEqual(calls, [
    ['slamReadiness', {}],
    ['slamReset', { pause_new_measurements: false }],
  ])
})

test('Finish Mapping completes exploration before pausing SLAM', async () => {
  assert.deepEqual(ROS_SERVICES.slamPause, {
    name: '/slam_toolbox/pause_new_measurements',
    serviceType: 'slam_toolbox/srv/Pause',
  })
  const calls = []
  const result = await finishMappingWorkflow(
    async () => {
      calls.push('finish exploration')
      return { success: true, message: 'Exploration finished.', state: 'completed' }
    },
    async () => {
      calls.push('pause SLAM')
      return { status: true }
    },
  )
  assert.deepEqual(calls, ['finish exploration', 'pause SLAM'])
  assert.deepEqual(result, {
    exploration: {
      success: true,
      message: 'Exploration finished.',
      state: 'completed',
    },
    pause: { status: true },
  })
})

test('Finish Mapping propagates a failed SLAM pause without stopping ROS nodes', async () => {
  const calls = []
  await assert.rejects(
    finishMappingWorkflow(
      async () => {
        calls.push('finish exploration')
        return { success: true }
      },
      async () => {
        calls.push('pause SLAM')
        return { status: false }
      },
    ),
    /did not confirm that new measurements were paused/,
  )
  assert.deepEqual(calls, ['finish exploration', 'pause SLAM'])
})

test('Finish Mapping does not pause SLAM if exploration did not confirm completion', async () => {
  const calls = []
  await assert.rejects(
    finishMappingWorkflow(
      async () => {
        calls.push('finish exploration')
        return { success: false, message: 'Explorer is unavailable.' }
      },
      async () => {
        calls.push('pause SLAM')
        return { status: true }
      },
    ),
    /Explorer is unavailable/,
  )
  assert.deepEqual(calls, ['finish exploration'])
})

test('Save Map refreshes names and confirms before replacing an existing map', async () => {
  const calls = []
  const result = await saveMapWorkflow({
    listStoredMaps: async () => {
      calls.push('list')
      return ['Office']
    },
    confirmReplace: (name) => {
      calls.push(`confirm:${name}`)
      return false
    },
    saveMap: async () => {
      calls.push('save')
    },
    name: 'Office',
  })

  assert.deepEqual(calls, ['list', 'confirm:Office'])
  assert.deepEqual(result, { cancelled: true, mapNames: ['Office'] })
})

test('Save Map saves a new name after refreshing the stored-map list', async () => {
  const calls = []
  const result = await saveMapWorkflow({
    listStoredMaps: async () => {
      calls.push('list')
      return []
    },
    confirmReplace: () => {
      calls.push('confirm')
      return true
    },
    saveMap: async () => {
      calls.push('save')
      return { mapNames: ['Office'] }
    },
    name: 'Office',
  })

  assert.deepEqual(calls, ['list', 'save'])
  assert.equal(result.cancelled, false)
  assert.deepEqual(result.result, { mapNames: ['Office'] })
})

test('map save uses the existing map-storage contract and preserves grid data', async () => {
  assert.deepEqual(ROS_SERVICES.mapStorage, {
    name: '/pengro/map_storage',
    serviceType: 'pengro_interfaces/srv/ManageOccupancyMap',
  })
  let request
  const result = await saveStoredOccupancyMap(
    async (value) => {
      request = value
      return {
        success: true,
        occupancy_grid: value.occupancy_grid,
        map_names: ['Office'],
      }
    },
    'Office',
    occupancyGridFixture(),
    '#123abc',
  )

  assert.equal(request.operation, 'save')
  assert.equal(request.name, 'Office')
  assert.equal(request.display_color, '#123abc')
  assert.equal(request.occupancy_grid.header.frame_id, 'map')
  assert.deepEqual(request.occupancy_grid.header.stamp, { sec: 12, nanosec: 345 })
  assert.deepEqual(
    request.occupancy_grid.info.map_load_time,
    { sec: 8, nanosec: 910 },
  )
  assert.deepEqual(request.occupancy_grid.data, [0, 100])
  assert.equal(request.occupancy_grid.info.width, 2)
  assert.equal(request.occupancy_grid.info.height, 1)
  assert.equal(request.occupancy_grid.info.resolution, 0.05)
  assert.deepEqual(
    request.occupancy_grid.info.origin,
    occupancyGridFixture().info.origin,
  )
  assert.deepEqual(result.mapNames, ['Office'])
  assert.deepEqual(Array.from(result.map.data), [0, 100])
})

test('map save rejects invalid grids and failed service responses', async () => {
  let serviceCalled = false
  const invalidGrid = occupancyGridFixture([0])
  await assert.rejects(
    saveStoredOccupancyMap(
      async () => { serviceCalled = true },
      'Invalid',
      invalidGrid,
      '#123abc',
    ),
    /valid OccupancyGrid/,
  )
  assert.equal(serviceCalled, false)

  await assert.rejects(
    saveStoredOccupancyMap(
      async () => ({ success: false, message: 'Disk is full.' }),
      'Office',
      occupancyGridFixture(),
      '#123abc',
    ),
    /Disk is full/,
  )
})

test('map load returns the stored OccupancyGrid for display without changing its cells', async () => {
  const stored = occupancyGridFixture([100, -1])
  let request
  const result = await loadStoredOccupancyMap(
    async (value) => {
      request = value
      return {
        success: true,
        occupancy_grid: {
          header: {
            frame_id: 'map',
            stamp: { sec: 12, nanosec: 345 },
          },
          info: stored.info,
          data: stored.data,
        },
        map_names: ['Office'],
        display_color: '#abcdef',
      }
    },
    'Office',
  )

  assert.deepEqual(request, { operation: 'load', name: 'Office' })
  assert.deepEqual(result.map.stamp, stored.stamp)
  assert.deepEqual(
    result.map.info.map_load_time,
    stored.info.map_load_time,
  )
  assert.deepEqual(Array.from(result.map.data), [100, -1])
  assert.deepEqual(result.mapNames, ['Office'])
  assert.equal(result.mapColor, '#abcdef')
})

test('map load reports failed service responses clearly', async () => {
  await assert.rejects(
    loadStoredOccupancyMap(
      async () => ({ success: false, message: 'Map file is corrupt.' }),
      'Office',
    ),
    /Map file is corrupt/,
  )
})
