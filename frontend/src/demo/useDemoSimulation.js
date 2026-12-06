import { useCallback, useEffect, useMemo, useRef, useState } from 'react'
import {
  BUILT_IN_DEMO_MAPS,
  createDemoCameraImages,
  DEMO_CHECKPOINT_STORAGE_KEY,
  DEMO_SETTINGS_STORAGE_KEY,
  readDemoMaps,
  writeDemoMaps,
} from './demoMaps.js'

const initialPose = { x: -4.35, y: 2.2, yaw: 0 }
const DEMO_SCAN_COUNT = 180
const DEMO_MAX_RANGE = 8
const DEMO_TICK_MS = 180
const CAMERA_IMAGES = createDemoCameraImages()

function clone(value) {
  return structuredClone(value)
}

function gridCell(map, point) {
  const { width, height, resolution, origin } = map.info
  const cellX = Math.floor((point.x - origin.position.x) / resolution)
  const cellY = Math.floor((point.y - origin.position.y) / resolution)
  if (cellX < 0 || cellX >= width || cellY < 0 || cellY >= height) return null
  return { x: cellX, y: cellY, index: cellY * width + cellX }
}

function cellWorld(map, x, y) {
  const { resolution, origin } = map.info
  return {
    x: origin.position.x + (x + 0.5) * resolution,
    y: origin.position.y + (y + 0.5) * resolution,
  }
}

function nearestFreeCell(map, point) {
  const start = gridCell(map, point)
  if (!start) return null
  if (map.data[start.index] >= 0 && map.data[start.index] < 65) return start
  const { width, height } = map.info
  for (let radius = 1; radius <= 12; radius += 1) {
    for (let y = Math.max(0, start.y - radius); y <= Math.min(height - 1, start.y + radius); y += 1) {
      for (let x = Math.max(0, start.x - radius); x <= Math.min(width - 1, start.x + radius); x += 1) {
        if (Math.max(Math.abs(x - start.x), Math.abs(y - start.y)) !== radius) continue
        const index = y * width + x
        if (map.data[index] >= 0 && map.data[index] < 65) return { x, y, index }
      }
    }
  }
  return null
}

function findPath(map, startPoint, goalPoint) {
  const start = nearestFreeCell(map, startPoint)
  const goal = nearestFreeCell(map, goalPoint)
  if (!start || !goal) throw new Error('The simulated route has no navigable start or destination cell.')
  const { width, height } = map.info
  const startIndex = start.index
  const goalIndex = goal.index
  const previous = new Int32Array(width * height).fill(-1)
  const queue = new Int32Array(width * height)
  let head = 0
  let tail = 0
  queue[tail++] = startIndex
  previous[startIndex] = startIndex
  const directions = [[1, 0], [-1, 0], [0, 1], [0, -1]]

  while (head < tail && previous[goalIndex] === -1) {
    const current = queue[head++]
    const x = current % width
    const y = Math.floor(current / width)
    for (const [dx, dy] of directions) {
      const nextX = x + dx
      const nextY = y + dy
      if (nextX < 0 || nextX >= width || nextY < 0 || nextY >= height) continue
      const next = nextY * width + nextX
      if (previous[next] !== -1 || map.data[next] < 0 || map.data[next] >= 65) continue
      previous[next] = current
      queue[tail++] = next
      if (next === goalIndex) break
    }
  }

  if (previous[goalIndex] === -1) throw new Error('No safe simulated route connects the robot to that destination.')
  const cells = []
  for (let cursor = goalIndex; cursor !== startIndex; cursor = previous[cursor]) {
    cells.push({ x: cursor % width, y: Math.floor(cursor / width) })
  }
  cells.push({ x: start.x, y: start.y })
  cells.reverse()
  const points = cells.map(({ x, y }) => cellWorld(map, x, y))
  return points.filter((point, index) => (
    index === 0 || Math.hypot(point.x - points[index - 1].x, point.y - points[index - 1].y) >= 0.14
  )).concat(points.at(-1))
}

function pointAtDistance(points, distance) {
  if (!points?.length) return initialPose
  let remaining = distance
  for (let index = 1; index < points.length; index += 1) {
    const start = points[index - 1]
    const end = points[index]
    const length = Math.hypot(end.x - start.x, end.y - start.y)
    if (remaining <= length) {
      const ratio = length ? remaining / length : 1
      return {
        x: start.x + (end.x - start.x) * ratio,
        y: start.y + (end.y - start.y) * ratio,
        yaw: Math.atan2(end.y - start.y, end.x - start.x),
      }
    }
    remaining -= length
  }
  const end = points.at(-1)
  const before = points.at(-2) || end
  return { ...end, yaw: Math.atan2(end.y - before.y, end.x - before.x) }
}

function pathLength(points = []) {
  return points.slice(1).reduce((total, point, index) => (
    total + Math.hypot(point.x - points[index].x, point.y - points[index].y)
  ), 0)
}

function raycast(map, pose, angle) {
  const { resolution } = map.info
  const direction = angle + pose.yaw
  for (let range = 0.08; range <= DEMO_MAX_RANGE; range += Math.max(resolution * 0.7, 0.06)) {
    const point = {
      x: pose.x + Math.cos(direction) * range,
      y: pose.y + Math.sin(direction) * range,
    }
    const cell = gridCell(map, point)
    if (!cell) return range
    if (map.data[cell.index] >= 65) return range
  }
  return DEMO_MAX_RANGE
}

function createScan(map, pose, time) {
  const angleMin = -Math.PI
  const angleIncrement = (Math.PI * 2) / DEMO_SCAN_COUNT
  const ranges = Array.from({ length: DEMO_SCAN_COUNT }, (_, index) => {
    const angle = angleMin + index * angleIncrement
    const base = raycast(map, pose, angle)
    const variation = Math.sin(time * 2.1 + index * 0.41) * 0.008
    return Math.max(0.08, Math.min(DEMO_MAX_RANGE, base + variation))
  })
  const sensorScanPoints = ranges.map((range, index) => {
    const angle = angleMin + index * angleIncrement
    return { x: range * Math.cos(angle), y: range * Math.sin(angle) }
  })
  const cosine = Math.cos(pose.yaw)
  const sine = Math.sin(pose.yaw)
  const scanPoints = sensorScanPoints.map((point) => ({
    x: pose.x + point.x * cosine - point.y * sine,
    y: pose.y + point.x * sine + point.y * cosine,
  }))
  return {
    scanInfo: {
      angleMin,
      angleMax: Math.PI,
      angleIncrement,
      rangeMin: 0.12,
      rangeMax: DEMO_MAX_RANGE,
      measurementCount: ranges.length,
      frameId: 'demo_laser',
      ranges,
    },
    scanPoints,
    sensorScanPoints,
  }
}

function mapForMapping(map, route, pose, progress) {
  const data = map.data.map(() => -1)
  const totalLength = pathLength(route)
  const limit = totalLength * progress
  const revealCenters = []
  let traveled = 0
  for (let index = 1; index < route.length; index += 1) {
    const start = route[index - 1]
    const end = route[index]
    const segmentLength = Math.hypot(end.x - start.x, end.y - start.y)
    if (traveled >= limit) break
    const visibleLength = Math.min(segmentLength, limit - traveled)
    const samples = Math.max(1, Math.ceil(visibleLength / 0.3))
    for (let sample = 0; sample <= samples; sample += 1) {
      const ratio = samples ? Math.min(1, sample / samples) * visibleLength / segmentLength : 0
      revealCenters.push({
        x: start.x + (end.x - start.x) * ratio,
        y: start.y + (end.y - start.y) * ratio,
      })
    }
    traveled += segmentLength
  }
  revealCenters.push(pose)
  const { width, height, resolution } = map.info
  const radius = Math.ceil(1.65 / resolution)
  for (const center of revealCenters) {
    const cell = gridCell(map, center)
    if (!cell) continue
    for (let y = Math.max(0, cell.y - radius); y <= Math.min(height - 1, cell.y + radius); y += 1) {
      for (let x = Math.max(0, cell.x - radius); x <= Math.min(width - 1, cell.x + radius); x += 1) {
        const index = y * width + x
        if (map.data[index] < 0 || data[index] !== -1) continue
        const point = cellWorld(map, x, y)
        if (Math.hypot(center.x - point.x, center.y - point.y) < 1.65) {
          data[index] = map.data[index]
        }
      }
    }
  }
  return { ...map, data }
}

function initialCheckpoints(maps) {
  const stored = typeof localStorage === 'undefined'
    ? null
    : localStorage.getItem(DEMO_CHECKPOINT_STORAGE_KEY)
  if (!stored) return Object.fromEntries(maps.map((map) => [map.id, map.checkpoints]))
  const parsed = JSON.parse(stored)
  if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) {
    throw new Error('Stored demo checkpoint data is invalid.')
  }
  return Object.fromEntries(maps.map((map) => [
    map.id,
    Array.isArray(parsed[map.id]) ? parsed[map.id] : map.checkpoints,
  ]))
}

function makeRobot(pose, timestamp) {
  return {
    mapPose: { ...pose, frame: 'map' },
    odom: { ...pose, frame: 'odom' },
    linearVelocity: 0,
    angularVelocity: 0,
    linearVelocityAvailable: true,
    angularVelocityAvailable: true,
    odomFrame: 'odom',
    baseFrame: 'base_link',
    stamp: timestamp,
  }
}

function createSensorPerception(checkpoints, time) {
  const tables = checkpoints.filter(({ category }) => category === 'Table')
  const tableOccupancy = Object.fromEntries(tables.map((checkpoint, index) => [
    checkpoint.id,
    {
      state: index < 5 ? 'OCCUPIED' : 'EMPTY',
      confidence: 0.91,
      timestampMs: time * 1000,
    },
  ]))
  return {
    tableOccupancy,
    trackedPeople: [
      { id: 'DEMO_CUSTOMER_01', x: -3.4 + Math.sin(time * 0.3) * 0.08, y: 2.2, tableId: 'TABLE_02', posture: 'SEATED', interactionState: 'SEATED', confidence: 0.94 },
      { id: 'DEMO_CUSTOMER_02', x: 2.7, y: 2.3 + Math.cos(time * 0.24) * 0.06, tableId: 'TABLE_05', posture: 'SEATED', interactionState: 'SEATED', confidence: 0.89 },
    ],
  }
}

export default function useDemoSimulation(enabled = true) {
  const [maps, setMaps] = useState(() => readDemoMaps())
  const [selectedMapId, setSelectedMapId] = useState(() => {
    const stored = typeof localStorage === 'undefined'
      ? null
      : localStorage.getItem(DEMO_SETTINGS_STORAGE_KEY)
    return stored && mapsContainId(readDemoMaps(), stored) ? stored : BUILT_IN_DEMO_MAPS[0].id
  })
  const [checkpointsByMap, setCheckpointsByMap] = useState(() => initialCheckpoints(readDemoMaps()))
  const [robotPose, setRobotPose] = useState(initialPose)
  const [mappingProgress, setMappingProgress] = useState(0)
  const [mappingRoute, setMappingRoute] = useState([])
  const [scanTime, setScanTime] = useState(() => Date.now())
  const motionRef = useRef(null)
  const robotPoseRef = useRef(initialPose)

  const selectedMap = maps.find(({ id }) => id === selectedMapId) || maps[0] || BUILT_IN_DEMO_MAPS[0]
  const checkpoints = checkpointsByMap[selectedMap.id] || selectedMap.checkpoints
  const allCheckpoints = Object.values(checkpointsByMap).flat()
  const [simulationState, setSimulationState] = useState({
    mappingActive: false,
    mappingStatus: `${selectedMap.name} demo map available`,
    navigationStatus: 'Ready for Navigation',
    navigationError: '',
    goal: null,
    destination: '',
    path: [],
  })

  useEffect(() => {
    robotPoseRef.current = robotPose
  }, [robotPose])

  useEffect(() => {
    if (!enabled) return undefined
    const scanTimer = window.setInterval(() => setScanTime(Date.now()), 500)
    const timer = window.setInterval(() => {
      const active = motionRef.current
      if (!active || active.paused) return
      const nextProgress = Math.min(active.total, active.progress + (active.mode === 'mapping' ? 0.12 : 0.055))
      const nextPose = pointAtDistance(active.points, nextProgress)
      robotPoseRef.current = nextPose
      setRobotPose(nextPose)
      if (active.mode === 'mapping') {
        const ratio = active.total ? nextProgress / active.total : 1
        setMappingProgress(Math.min(100, Math.round(ratio * 100)))
      }
      if (nextProgress >= active.total) {
        motionRef.current = null
        if (active.mode === 'mapping') {
          setMappingProgress(100)
          setSimulationState((current) => ({ ...current, mappingActive: false, mappingStatus: 'Demo map complete' }))
        } else {
          setSimulationState((current) => ({
            ...current,
            navigationStatus: 'Destination reached',
            navigationError: '',
          }))
        }
      } else {
        const updated = { ...active, progress: nextProgress }
        motionRef.current = updated
      }
    }, DEMO_TICK_MS)
    return () => {
      window.clearInterval(timer)
      window.clearInterval(scanTimer)
    }
  }, [enabled, selectedMap])

  const selectMap = useCallback((name) => {
    const map = maps.find((entry) => entry.name === name || entry.id === name)
    if (!map) throw new Error(`Demo map "${name}" was not found.`)
    setSelectedMapId(map.id)
    setRobotPose(map.route[0] || initialPose)
    robotPoseRef.current = map.route[0] || initialPose
    setMappingProgress(0)
    setMappingRoute([])
    setSimulationState({
      mappingActive: false,
      mappingStatus: `${map.name} demo map available`,
      navigationStatus: 'Ready for Navigation',
      navigationError: '',
      goal: null,
      destination: '',
      path: [],
    })
    motionRef.current = null
    if (typeof localStorage !== 'undefined') localStorage.setItem(DEMO_SETTINGS_STORAGE_KEY, map.id)
  }, [maps])

  const startMapping = useCallback(() => {
    const route = selectedMap.route || []
    const points = route.slice(1).reduce((path, target) => {
      const segment = findPath(selectedMap.map, path.at(-1), target)
      return [...path, ...segment.slice(1)]
    }, [robotPoseRef.current])
    if (!points.length) points.push(robotPoseRef.current)
    const total = pathLength(points)
    setMappingRoute(points)
    const active = { mode: 'mapping', points, total, progress: 0 }
    motionRef.current = active
    setRobotPose(points[0])
    robotPoseRef.current = points[0]
    setMappingProgress(0)
    setSimulationState((current) => ({
      ...current,
      mappingActive: true,
      mappingStatus: 'Simulated SLAM mapping in progress',
      navigationStatus: 'Ready for Navigation',
      goal: null,
      destination: '',
      path: [],
    }))
  }, [selectedMap])

  const pauseMapping = useCallback(() => {
    if (motionRef.current?.mode === 'mapping') {
      motionRef.current = { ...motionRef.current, paused: true }
    }
  }, [])

  const resumeMapping = useCallback(() => {
    if (motionRef.current?.mode === 'mapping') {
      motionRef.current = { ...motionRef.current, paused: false }
    }
  }, [])

  const stopExploration = useCallback(() => {
    if (motionRef.current?.mode === 'mapping') {
      motionRef.current = { ...motionRef.current, paused: true }
    }
    setSimulationState((current) => ({
      ...current,
      navigationStatus: 'Exploration stopped (simulated)',
    }))
  }, [])

  const finishMapping = useCallback(() => {
    if (motionRef.current?.mode === 'mapping') {
      motionRef.current = null
    }
    setMappingProgress(100)
    setSimulationState((current) => ({
      ...current,
      mappingActive: false,
      mappingStatus: 'Demo map complete',
    }))
  }, [])

  const navigateToCheckpoint = useCallback((checkpointId) => {
    const target = checkpoints.find(({ id }) => id === checkpointId)
    if (!target) throw new Error('Select a checkpoint on the active demo map.')
    const points = findPath(selectedMap.map, robotPoseRef.current, target)
    const total = pathLength(points)
    const active = { mode: 'navigation', points, total, progress: 0 }
    motionRef.current = active
    setSimulationState((current) => ({
      ...current,
      navigationStatus: 'Navigating (simulated)',
      navigationError: '',
      destination: target.name,
      goal: { x: target.x, y: target.y, yaw: target.yaw, frame: 'map' },
      path: points.map((point) => ({ ...point, yaw: point.yaw || 0, frame: 'map' })),
    }))
  }, [checkpoints, selectedMap])

  const setRobotPosition = useCallback((pose) => {
    motionRef.current = null
    robotPoseRef.current = { x: pose.x, y: pose.y, yaw: pose.yaw || 0 }
    setRobotPose(robotPoseRef.current)
    setSimulationState((current) => ({
      ...current,
      navigationStatus: 'Ready for Navigation',
      goal: null,
      path: [],
    }))
  }, [])

  const stopNavigation = useCallback(() => {
    if (motionRef.current?.mode === 'navigation') {
      motionRef.current = null
    }
    setSimulationState((current) => ({
      ...current,
      navigationStatus: 'Navigation stopped (simulated)',
      goal: null,
      path: [],
    }))
  }, [])

  const saveMap = useCallback((name, map) => {
    const trimmed = name.trim()
    if (!trimmed) throw new Error('Enter a name for this demo map.')
    if (maps.some((item) => item.name === trimmed && item.id !== selectedMap.id)) {
      throw new Error(`A demo map named "${trimmed}" already exists.`)
    }
    const saved = {
      ...selectedMap,
      id: trimmed,
      name: trimmed,
      map: clone(map),
      checkpoints: (checkpointsByMap[selectedMap.id] || selectedMap.checkpoints).map((checkpoint) => ({
        ...checkpoint,
        mapId: trimmed,
      })),
    }
    const next = maps.some(({ id }) => id === selectedMap.id)
      ? maps.map((item) => item.id === selectedMap.id ? saved : item)
      : [...maps, saved]
    writeDemoMaps(next)
    setMaps(next)
    if (trimmed !== selectedMap.id) {
      setCheckpointsByMap((current) => {
        const updated = { ...current, [trimmed]: saved.checkpoints }
        delete updated[selectedMap.id]
        localStorage.setItem(DEMO_CHECKPOINT_STORAGE_KEY, JSON.stringify(updated))
        return updated
      })
    }
    setSelectedMapId(trimmed)
    return next.map(({ name: mapName }) => mapName)
  }, [checkpointsByMap, maps, selectedMap])

  const loadMap = useCallback((name) => {
    const map = maps.find((item) => item.name === name || item.id === name)
    if (!map) throw new Error(`Demo map "${name}" was not found.`)
    selectMap(map.id)
    return { map: map.map, mapColor: map.mapColor || null, mapNames: maps.map(({ name: mapName }) => mapName) }
  }, [maps, selectMap])

  const renameMap = useCallback((oldName, newName) => {
    const name = newName.trim()
    if (!name) throw new Error('Enter a name for the demo map.')
    if (maps.some((item) => item.name === name && item.name !== oldName)) {
      throw new Error(`A demo map named "${name}" already exists.`)
    }
    const next = maps.map((item) => item.name === oldName
      ? { ...item, id: name, name, checkpoints: item.checkpoints.map((checkpoint) => ({ ...checkpoint, mapId: name })) }
      : item)
    const oldPoints = checkpointsByMap[oldName] || next.find(({ id }) => id === name)?.checkpoints || []
    const checkpointValues = { ...checkpointsByMap, [name]: oldPoints.map((checkpoint) => ({ ...checkpoint, mapId: name })) }
    delete checkpointValues[oldName]
    writeDemoMaps(next)
    localStorage.setItem(DEMO_CHECKPOINT_STORAGE_KEY, JSON.stringify(checkpointValues))
    setMaps(next)
    setCheckpointsByMap(checkpointValues)
    if (selectedMap.id === oldName) setSelectedMapId(name)
    return next.map(({ name: mapName }) => mapName)
  }, [checkpointsByMap, maps, selectedMap.id])

  const deleteMap = useCallback((name) => {
    if (maps.length <= 1) throw new Error('At least one demo map must remain.')
    const next = maps.filter((item) => item.name !== name && item.id !== name)
    const checkpointValues = { ...checkpointsByMap }
    delete checkpointValues[name]
    writeDemoMaps(next)
    localStorage.setItem(DEMO_CHECKPOINT_STORAGE_KEY, JSON.stringify(checkpointValues))
    setMaps(next)
    setCheckpointsByMap(checkpointValues)
    if (selectedMap.name === name || selectedMap.id === name) {
      selectMap(next[0].id)
    }
    return next.map(({ name: mapName }) => mapName)
  }, [checkpointsByMap, maps, selectMap, selectedMap.id, selectedMap.name])

  const saveCheckpoints = useCallback((mapId, next) => {
    const checkpointValues = { ...checkpointsByMap, [mapId]: next }
    try {
      localStorage.setItem(DEMO_CHECKPOINT_STORAGE_KEY, JSON.stringify(checkpointValues))
    } catch (error) {
      throw new Error(`Could not save demo checkpoints: ${error.message}`, { cause: error })
    }
    setCheckpointsByMap(checkpointValues)
  }, [checkpointsByMap])

  const map = useMemo(
    () => simulationState.mappingActive
      ? mapForMapping(selectedMap.map, mappingRoute, robotPose, mappingProgress / 100)
      : selectedMap.map,
    [mappingProgress, mappingRoute, robotPose, selectedMap, simulationState.mappingActive],
  )

  const data = useMemo(() => {
    const time = scanTime / 1000
    const pose = { ...robotPose, frame: 'map' }
    const scan = createScan(selectedMap.map, robotPose, time)
    const sensors = createSensorPerception(checkpoints, time)
    const robot = makeRobot(pose, time)
    const cameraStatus = (frameId) => ({
      connected: true,
      width: 1280,
      height: 720,
      encoding: 'simulated',
      frameId,
      receivedAt: scanTime,
      frameMessage: null,
    })
    return {
      map,
      mapFrame: 'map',
      mapStatus: simulationState.mappingActive
        ? `Simulated mapping · ${mappingProgress}% complete`
        : simulationState.mappingStatus,
      robot,
      path: simulationState.path,
      goal: simulationState.goal,
      scanPoints: scan.scanPoints,
      sensorScanPoints: scan.sensorScanPoints,
      localScanPoints: scan.sensorScanPoints,
      localDetectedObjects: [],
      localFrameId: 'demo_laser',
      localFrameIsRobot: true,
      scanOriginMap: pose,
      scanInfo: scan.scanInfo,
      detectedObjects: [],
      sensorDetectedObjects: [],
      detectionStatus: {
        state: 'unavailable',
        subscriptionCreated: false,
        topicConnected: false,
        topicAvailable: false,
        markerTopicConnected: false,
        waitingForTransform: false,
        waitingForMarkers: false,
        sourceFrame: 'map',
        targetFrame: 'map',
        receivedAt: scanTime,
        invalidCount: 0,
        receivedObjectCount: 0,
        possibleTableCount: 0,
        visibleCount: 0,
      },
      robotReceivedAt: scanTime,
      camera: {
        deviceConnected: true,
        connectionType: 'DEMO',
        deviceStatusReceivedAt: scanTime,
        rgb: cameraStatus('demo_rgb_optical_frame'),
        depth: cameraStatus('demo_depth_optical_frame'),
      },
      lidarStatus: { connected: true, status: 'Demo scan receiving', frequencyHz: 7, mapTransformAvailable: true },
      destination: simulationState.destination || 'No destination selected',
      navigationStatus: simulationState.navigationStatus,
      navigationError: simulationState.navigationError,
      navigationStatusReceivedAt: scanTime,
      distance: simulationState.goal
        ? Math.hypot(simulationState.goal.x - robotPose.x, simulationState.goal.y - robotPose.y)
        : null,
      tableOccupancy: sensors.tableOccupancy,
      trackedPeople: sensors.trackedPeople,
      perception: {
        rgbConnected: true,
        depthConnected: true,
        detectorReady: true,
        occupancyConnected: true,
        trackingConnected: true,
        statusMessage: 'Demonstration perception data · not connected to a physical camera.',
        statusReceivedAt: scanTime,
        occupancyReceivedAt: scanTime,
        trackingReceivedAt: scanTime,
      },
      semanticMapSyncError: '',
      demoCameraImages: CAMERA_IMAGES,
      demoMode: true,
      batteryPercent: 87,
    }
  }, [
    checkpoints,
    map,
    mappingProgress,
    robotPose,
    scanTime,
    selectedMap.map,
    simulationState,
  ])

  return {
    maps,
    savedMaps: maps.map(({ name }) => name),
    selectedMap,
    checkpoints,
    allCheckpoints,
    data,
    mappingActive: simulationState.mappingActive,
    mappingProgress,
    pauseMapping,
    resumeMapping,
    stopExploration,
    selectMap,
    startMapping,
    finishMapping,
    navigateToCheckpoint,
    setRobotPosition,
    stopNavigation,
    saveMap,
    loadMap,
    renameMap,
    deleteMap,
    saveCheckpoints,
  }
}

function mapsContainId(maps, id) {
  return maps.some((map) => map.id === id)
}
