import { getMapData } from './RosMessages.js'

const inFlightStarts = new WeakMap()

export async function startMappingWorkflow(
  callMappingService,
  waitForMapUpdate,
  ensureMappingStack = async () => {},
) {
  const existingStart = inFlightStarts.get(callMappingService)
  if (existingStart) return existingStart

  const start = runStartMappingWorkflow(
    callMappingService,
    waitForMapUpdate,
    ensureMappingStack,
  )
  inFlightStarts.set(callMappingService, start)
  start.then(
    () => {
      if (inFlightStarts.get(callMappingService) === start) {
        inFlightStarts.delete(callMappingService)
      }
    },
    () => {
      if (inFlightStarts.get(callMappingService) === start) {
        inFlightStarts.delete(callMappingService)
      }
    },
  )
  return start
}

async function runStartMappingWorkflow(
  callMappingService,
  waitForMapUpdate,
  ensureMappingStack,
) {
  await ensureMappingStack()
  const readiness = await callMappingService('slamReadiness', {})
  if (readiness?.success !== true) {
    throw new Error(
      readiness?.message
      || 'The selected sensor and TF chain is not ready for mapping.',
    )
  }

  const response = await callMappingService(
    'slamReset',
    { pause_new_measurements: false },
  )
  if (response?.result !== 0) {
    throw new Error(
      `SLAM Toolbox reset failed with result ${response?.result ?? 'unknown'}.`,
    )
  }
  let activeReadiness = readiness
  if (waitForMapUpdate) {
    await waitForMapUpdate()
    activeReadiness = await callMappingService('slamReadiness', {})
    if (activeReadiness?.success !== true) {
      throw new Error(
        activeReadiness?.message
        || 'The mapping pipeline did not remain ready after the new map update.',
      )
    }
  }
  return activeReadiness
}

export async function ensureMappingStack(fetcher = globalThis.fetch) {
  if (typeof fetcher !== 'function') {
    throw new Error('The local mapping process manager is unavailable.')
  }
  const response = await fetcher('/api/mapping/start', { method: 'POST' })
  let result
  try {
    result = await response.json()
  } catch {
    throw new Error('The mapping process manager returned an invalid response.')
  }
  if (!response.ok || result?.success !== true) {
    throw new Error(
      result?.message || `Mapping component startup failed (${response.status}).`,
    )
  }
  return result
}

export async function finishMappingWorkflow(finishExploration, finishMapping) {
  const explorationResponse = await finishExploration()
  if (explorationResponse?.success !== true) {
    throw new Error(
      explorationResponse?.message
      || 'Exploration did not confirm that finishing succeeded.',
    )
  }
  const pauseResponse = await finishMapping()
  if (pauseResponse?.status !== true) {
    throw new Error('SLAM Toolbox did not confirm that new measurements were paused.')
  }
  return {
    exploration: explorationResponse,
    pause: pauseResponse,
  }
}

export async function saveMapWorkflow({
  listStoredMaps,
  confirmReplace,
  saveMap,
  name,
}) {
  const mapNames = await listStoredMaps()
  if (mapNames.includes(name) && !confirmReplace(name)) {
    return { cancelled: true, mapNames }
  }
  return {
    cancelled: false,
    mapNames,
    result: await saveMap(),
  }
}

export async function saveStoredOccupancyMap(
  callMapStorage,
  name,
  map,
  displayColor,
) {
  if (!map?.info || !Array.isArray(map.data) && !ArrayBuffer.isView(map.data)) {
    throw new Error('There is no valid OccupancyGrid to save.')
  }

  const occupancyGrid = {
    header: { frame_id: map.frame, stamp: map.stamp },
    info: {
      map_load_time: map.info.map_load_time,
      resolution: map.info.resolution,
      width: map.info.width,
      height: map.info.height,
      origin: map.info.origin,
    },
    data: Array.from(map.data),
  }
  if (!getMapData(occupancyGrid)) {
    throw new Error('There is no valid OccupancyGrid to save.')
  }

  const response = await callMapStorage({
    operation: 'save',
    name,
    display_color: displayColor,
    occupancy_grid: occupancyGrid,
  })
  if (response?.success !== true) {
    throw new Error(response?.message || 'Map storage did not confirm the save.')
  }
  const savedMap = getMapData(response.occupancy_grid)
  if (!savedMap) {
    throw new Error('Map storage did not return the saved OccupancyGrid.')
  }
  return {
    map: savedMap,
    mapNames: response.map_names || [],
  }
}

export async function loadStoredOccupancyMap(callMapStorage, name) {
  const response = await callMapStorage({ operation: 'load', name })
  if (response?.success !== true) {
    throw new Error(response?.message || 'Map storage did not confirm the load.')
  }
  const map = getMapData(response.occupancy_grid)
  if (!map) throw new Error('The saved map contains an invalid OccupancyGrid.')
  return {
    map,
    mapNames: response.map_names || [],
    mapColor: response.display_color,
  }
}
