import { useEffect, useMemo, useState } from 'react'
import {
  Activity,
  Bot,
  Camera,
  Compass,
  FolderOpen,
  Map,
  Pencil,
  Play,
  Radio,
  RefreshCw,
  ScanLine,
  Settings,
  Table2,
  Trash2,
  UsersRound,
} from 'lucide-react'
import Sidebar from './components/Sidebar.jsx'
import AuroraBackground from './components/ui/aurora-background.jsx'
import RobotMap from './components/RobotMap.jsx'
import LidarScanChart from './components/LidarScanChart.jsx'
import CameraImagePreview from './components/CameraImagePreview.jsx'
import DepthCameraPreview from './components/DepthCameraPreview.jsx'
import WorkflowBuilder from './components/WorkflowBuilder.jsx'
import { useRos } from './hooks/useRos.js'
import {
  finishMappingWorkflow,
  saveMapWorkflow,
} from './ros/MappingWorkflow.js'
import { useSemanticMap } from './hooks/useSemanticMap.js'
import { mapGridSignature } from './semantic/semanticMap.js'
import { analyzeOccupancyMap, DEFAULT_TABLE_SIZE_RANGE } from './semantic/mapGeometry.js'
import { DEFAULT_COMPLETED_MAP_COLOR } from './components/map/OccupancyLayer.js'
import { paintGridRegion, paintGridStroke } from './components/map/mapEditing.js'
import {
  CHECKPOINT_CATEGORIES,
  hasDuplicateCheckpointId,
  loadCheckpoints,
  migrateCheckpoints,
  saveCheckpoints,
  suggestCheckpointId,
} from './checkpoints/checkpointStore.js'
import { migrateWorkflowMapId } from './workflows/workflowStore.js'
import useDemoSimulation from './demo/useDemoSimulation.js'
import {
  DEMO_WORKFLOW_STORAGE_KEY,
} from './demo/demoMaps.js'
import './App.css'

const DEFAULT_URL = 'ws://localhost:9090'
const COMPLETED_MAP_COLOR_STORAGE_KEY = 'pengro-completed-map-color'
const STATUS_CARD_PRESENTATION = {
  'ROS 2 bridge': { icon: Radio, tone: 'bridge' },
  'LiDAR · /scan': { icon: ScanLine, tone: 'lidar' },
  'RGB camera': { icon: Camera, tone: 'camera' },
  'Depth camera': { icon: Camera, tone: 'camera' },
  'SLAM map · /map': { icon: Map, tone: 'map' },
  Robot: { icon: Bot, tone: 'robot' },
  Navigation: { icon: Compass, tone: 'navigation' },
  'Table occupancy': { icon: Table2, tone: 'occupancy' },
}
const EMPTY_MAP_ANALYSIS = {
  environmentBoundary: [],
  regions: [],
  candidates: [],
  statistics: { regionCount: 0, candidateCount: 0, rejectedCount: 0, noiseRegionCount: 0 },
  error: '',
}

function StatusCard({ label, value, detail, connected }) {
  const { icon: Icon = Activity, tone = 'default' } = STATUS_CARD_PRESENTATION[label] || {}

  return (
    <article className={`status-card dashboard-glass-card status-card-${tone}`}>
      <div className="dashboard-card-top">
        <div className="status-card-heading">
          <span>{label}</span>
          <span className={`sensor-dot ${connected === true ? 'ok' : connected === false ? 'off' : ''}`} />
        </div>
        <span className="status-card-icon" aria-hidden="true"><Icon size={22} strokeWidth={1.8} /></span>
      </div>
      <div className="glass-content-panel">
        <strong>{value}</strong>
        {detail && <span className="status-card-detail">{detail}</span>}
      </div>
    </article>
  )
}

function PageHeading({ eyebrow, title, description, className = '' }) {
  return (
    <div className={`page-heading ${title === 'Overview' ? 'dashboard-heading' : ''} ${className}`.trim()}>
      <div>
        <span className="eyebrow">{eyebrow}</span>
        <h1>{title}</h1>
        {description && <p>{description}</p>}
      </div>
    </div>
  )
}

function cameraStatus(camera, rosConnected) {
  if (camera.connected) return 'Connected'
  if (!rosConnected) return 'Waiting for ROS 2 bridge'
  return camera.receivedAt ? 'Disconnected' : 'Waiting for camera stream'
}

function getSensorStatusTone(status, connected, simulated) {
  if (/\bactive\b/i.test(status)) return 'active'
  if (/disconnected|unavailable|failed/i.test(status)) return 'disconnected'
  if (connected || (simulated && /\bconnected\b/i.test(status))) return 'connected'
  if (simulated) return 'simulated'
  return 'waiting'
}

function App() {
  const [url, setUrl] = useState(() => localStorage.getItem('pengro-ros-url') || DEFAULT_URL)
  const ros = useRos(url)
  const demo = useDemoSimulation(!ros.connected)
  const isDemoMode = !ros.connected
  const [previousDemoMode, setPreviousDemoMode] = useState(isDemoMode)
  const [activeSection, setActiveSection] = useState('Dashboard')
  const [darkMode] = useState(() => localStorage.getItem('pengro-color-mode') === 'dark')
  const [mapControlsTarget, setMapControlsTarget] = useState(null)
  const [navigationControlsTarget, setNavigationControlsTarget] = useState(null)
  const [settingsOpen, setSettingsOpen] = useState(false)
  const [draftUrl, setDraftUrl] = useState(url)
  const [urlError, setUrlError] = useState('')
  const [mappingState, setMappingState] = useState(isDemoMode ? 'completed' : 'ready')
  const [mappingBusy, setMappingBusy] = useState('')
  const [mappingMessage, setMappingMessage] = useState(null)
  const [mapName, setMapName] = useState(isDemoMode ? demo.selectedMap.name : '')
  const [savedMaps, setSavedMaps] = useState(isDemoMode ? demo.savedMaps : [])
  const [selectedSavedMap, setSelectedSavedMap] = useState(isDemoMode ? demo.selectedMap.id : '')
  const [loadedMap, setLoadedMap] = useState(isDemoMode
    ? { name: demo.selectedMap.name, map: demo.data.map }
    : null)
  const [initialPoseMode, setInitialPoseMode] = useState(false)
  const [initialPosePreview, setInitialPosePreview] = useState(null)
  const [checkpoints, setCheckpoints] = useState(isDemoMode ? demo.checkpoints : [])
  const [navigationCheckpointId, setNavigationCheckpointId] = useState('')
  const [navigationMessage, setNavigationMessage] = useState('')
  const [checkpointMenu, setCheckpointMenu] = useState(null)
  const [completedMapColor, setCompletedMapColor] = useState(() => {
    const savedColor = localStorage.getItem(COMPLETED_MAP_COLOR_STORAGE_KEY)
    return /^#[0-9a-f]{6}$/i.test(savedColor || '')
      ? savedColor
      : DEFAULT_COMPLETED_MAP_COLOR
  })
  const [editorMap, setEditorMap] = useState(null)
  const [editTool, setEditTool] = useState('select')
  const [editSelection, setEditSelection] = useState(null)
  const [undoStack, setUndoStack] = useState([])
  const [redoStack, setRedoStack] = useState([])
  if (previousDemoMode !== isDemoMode) {
    setPreviousDemoMode(isDemoMode)
    setEditorMap(null)
    setEditSelection(null)
    setUndoStack([])
    setRedoStack([])
    setLoadedMap(isDemoMode
      ? { name: demo.selectedMap.name, map: demo.data.map }
      : null)
    setCheckpoints(isDemoMode ? demo.checkpoints : [])
    setSavedMaps(isDemoMode ? demo.savedMaps : [])
    setSelectedSavedMap(isDemoMode ? demo.selectedMap.id : '')
    setMapName(isDemoMode ? demo.selectedMap.name : '')
    setInitialPoseMode(false)
    setInitialPosePreview(null)
    setMappingState(isDemoMode
      ? demo.mappingActive ? 'live' : 'completed'
      : ros.data.map?.info ? 'completed' : 'ready')
    setMappingBusy('')
    setMappingMessage(null)
  }
  const displayData = isDemoMode ? demo.data : ros.data
  const connectionLabel = ros.status === 'connected'
    ? 'ROS connected'
    : ros.status === 'connecting'
      ? 'Connecting'
      : 'ROS disconnected'
  const listStoredMaps = ros.listStoredMaps
  const map = displayData.map
  const mapFrame = displayData.mapFrame || 'map'
  const activeLoadedMap = isDemoMode
    ? { name: demo.selectedMap.name, map: demo.data.map }
    : loadedMap
  const activeMappingState = isDemoMode
    ? demo.mappingActive ? 'live' : 'completed'
    : mappingState
  const navigationDestinationId = demo.checkpoints.some(
    (checkpoint) => checkpoint.id === navigationCheckpointId,
  ) ? navigationCheckpointId : demo.checkpoints[0]?.id || ''
  const mapForView = editorMap || activeLoadedMap?.map || map
  const mapForViewFrame = mapForView?.frame || mapFrame
  const mapForViewReady = Boolean(mapForView?.info)
  const mapSignature = mapGridSignature(map, mapFrame)
  const { semanticMap: liveSemanticMap } = useSemanticMap(mapFrame, mapSignature)
  const semanticMap = isDemoMode ? demo.selectedMap.semanticMap : liveSemanticMap
  const rosConnected = ros.connected
  const publishSemanticMap = ros.publishSemanticMap
  const mapReady = Boolean(map?.info)
  const mapGeometry = useMemo(() => activeSection === 'Navigation'
    ? analyzeOccupancyMap(map, {
      ...DEFAULT_TABLE_SIZE_RANGE,
      existingTables: semanticMap.tables,
    })
    : EMPTY_MAP_ANALYSIS, [activeSection, map, semanticMap.tables])
  const tableCandidates = mapGeometry.candidates
  const displaySemanticMap = {
    ...semanticMap,
    tables: semanticMap.tables.map((table) => ({
      ...table,
      occupancy: displayData.tableOccupancy[table.id]?.state || table.occupancy || 'UNKNOWN',
    })),
  }

  useEffect(() => {
    if (!isDemoMode && rosConnected && mapSignature) {
      publishSemanticMap({ ...semanticMap, mapSignature })
    }
  }, [isDemoMode, mapSignature, publishSemanticMap, rosConnected, semanticMap])

  useEffect(() => {
    if (isDemoMode || activeSection !== 'Map' || !rosConnected) return undefined
    let active = true
    listStoredMaps()
      .then((names) => {
        if (active) setSavedMaps(names)
      })
      .catch((error) => {
        if (active) {
          setMappingMessage({
            kind: 'error',
            text: `Map storage is unavailable: ${error.message}`,
          })
        }
      })
    return () => { active = false }
  }, [activeSection, isDemoMode, listStoredMaps, rosConnected])

  function openSettings() {
    setDraftUrl(url)
    setSettingsOpen(true)
  }

  function saveSettings(event) {
    event.preventDefault()
    const nextUrl = draftUrl.trim()
    if (!/^wss?:\/\/\S+$/i.test(nextUrl)) {
      setUrlError('Enter a valid ws:// or wss:// WebSocket address.')
      return
    }
    setUrlError('')
    localStorage.setItem('pengro-ros-url', nextUrl)
    setUrl(nextUrl)
    setSettingsOpen(false)
  }

  function updateCompletedMapColor(color) {
    setCompletedMapColor(color)
    localStorage.setItem(COMPLETED_MAP_COLOR_STORAGE_KEY, color)
  }

  const camera = displayData.camera
  const rgbStatus = isDemoMode ? 'Simulated · Connected' : cameraStatus(camera.rgb, ros.connected)
  const depthStatus = isDemoMode ? 'Simulated · Connected' : cameraStatus(camera.depth, ros.connected)
  const cameraOverallStatus = isDemoMode
    ? 'Demo camera feeds · simulated'
    : !ros.connected
    ? 'Waiting for ROS 2 bridge'
    : camera.deviceConnected === false
      ? 'Disconnected'
      : camera.deviceConnected === true
        ? camera.rgb.connected && camera.depth.connected
          ? 'Connected'
          : 'Connected · waiting for streams'
        : camera.rgb.connected && camera.depth.connected
          ? 'Connected'
          : camera.rgb.connected || camera.depth.connected
            ? 'Partially connected'
            : 'Waiting for camera status'
  const robotConnected = Boolean(displayData.robot)
  const perceptionReady = displayData.perception.detectorReady === true
    && displayData.perception.rgbConnected === true
    && displayData.perception.depthConnected === true
  const occupancyAvailable = perceptionReady && displayData.perception.occupancyConnected
  const lidarStatus = isDemoMode
    ? 'Simulated · Active'
    : displayData.lidarStatus.connected
    ? 'Connected'
    : displayData.lidarStatus.status === 'Disconnected' ? 'Disconnected' : 'Waiting for LiDAR connection.'
  const robotStatus = robotConnected
    ? isDemoMode ? 'Simulated robot ready' : 'Connected'
    : displayData.robotReceivedAt ? 'Disconnected' : 'Waiting for robot data'

  async function startMapping() {
    setMappingBusy('start')
    setMappingMessage(null)
    if (isDemoMode) {
      try {
        demo.startMapping()
        setLoadedMap(null)
        setMappingState('live')
        setMappingMessage({ kind: 'success', text: 'Simulated mapping started. No ROS command was sent.' })
      } catch (error) {
        setMappingMessage({ kind: 'error', text: `Could not start simulated mapping: ${error.message}` })
      } finally {
        setMappingBusy('')
      }
      return
    }
    try {
      const readiness = await ros.startMapping()
      setLoadedMap(null)
      setInitialPoseMode(false)
      setInitialPosePreview(null)
      setCheckpointMenu(null)
      setCheckpoints([])
      setEditorMap(null)
      setEditSelection(null)
      setUndoStack([])
      setRedoStack([])
      setMappingState('live')
      setMappingMessage({
        kind: 'success',
        text: [
          'SLAM reset succeeded and a fresh /map update was received.',
          readiness?.message,
        ].filter(Boolean).join(' '),
      })
    } catch (error) {
      setMappingMessage({ kind: 'error', text: `Could not start mapping: ${error.message}` })
    } finally {
      setMappingBusy('')
    }
  }

  async function finishMapping() {
    setMappingBusy('finish')
    setMappingMessage(null)
    if (isDemoMode) {
      demo.finishMapping()
      setMappingState('completed')
      setMappingMessage({ kind: 'success', text: 'Simulated mapping completed. No ROS command was sent.' })
      setMappingBusy('')
      return
    }
    try {
      const result = await finishMappingWorkflow(
        ros.finishExploration,
        ros.finishMapping,
      )
      const finalMap = ros.data.map
      if (
        !finalMap?.info
        || finalMap.info.width <= 0
        || finalMap.info.height <= 0
        || finalMap.data?.length !== finalMap.info.width * finalMap.info.height
      ) {
        throw new Error(
          'SLAM paused, but no valid final OccupancyGrid is available to save.',
        )
      }
      setMappingState('completed')
      const explorationMessage = result.exploration.message
      setMappingMessage({
        kind: 'success',
        text: [
          'SLAM confirmed that new measurements are paused.',
          explorationMessage,
          'The final OccupancyGrid is available to save.',
        ].filter(Boolean).join(' '),
      })
    } catch (error) {
      setMappingMessage({ kind: 'error', text: `Could not finish mapping: ${error.message}` })
    } finally {
      setMappingBusy('')
    }
  }

  async function pauseExploration() {
    if (isDemoMode) {
      demo.pauseMapping()
      setMappingMessage({ kind: 'success', text: 'Simulated mapping paused.' })
      return
    }
    try {
      await ros.pauseExploration()
      setMappingMessage({ kind: 'success', text: 'Autonomous exploration paused.' })
    } catch (error) {
      setMappingMessage({ kind: 'error', text: `Could not pause exploration: ${error.message}` })
    }
  }

  async function resumeExploration() {
    if (isDemoMode) {
      demo.resumeMapping()
      setMappingMessage({ kind: 'success', text: 'Simulated mapping resumed.' })
      return
    }
    try {
      await ros.resumeExploration()
      setMappingMessage({ kind: 'success', text: 'Autonomous exploration resumed.' })
    } catch (error) {
      setMappingMessage({ kind: 'error', text: `Could not resume exploration: ${error.message}` })
    }
  }

  async function stopExploration() {
    if (isDemoMode) {
      demo.stopExploration()
      setMappingMessage({ kind: 'success', text: 'Simulated exploration stopped; the current map remains available.' })
      return
    }
    try {
      await ros.stopExploration()
      setMappingMessage({ kind: 'success', text: 'Autonomous exploration stopped; SLAM remains active.' })
    } catch (error) {
      setMappingMessage({ kind: 'error', text: `Could not stop exploration: ${error.message}` })
    }
  }

  function navigateToDemoCheckpoint() {
    try {
      demo.navigateToCheckpoint(navigationDestinationId)
      setNavigationMessage('')
    } catch (error) {
      setNavigationMessage(`Could not start simulated navigation: ${error.message}`)
    }
  }

  function stopDemoNavigation() {
    demo.stopNavigation()
    setNavigationMessage('Simulated navigation stopped. No ROS command was sent.')
  }

  function startInitialPoseMode() {
    if (!activeLoadedMap?.name || !mapForViewReady) {
      setMappingMessage({ kind: 'error', text: 'Load a saved map before setting its initial pose.' })
      return
    }
    setInitialPoseMode(true)
    setInitialPosePreview(null)
    setMappingMessage({ kind: 'success', text: 'Click a map position, then move and click to set heading.' })
  }

  function cancelInitialPose() {
    setInitialPoseMode(false)
    setInitialPosePreview(null)
  }

  function confirmInitialPose() {
    if (!initialPosePreview) return
    try {
      if (isDemoMode) demo.setRobotPosition(initialPosePreview)
      else ros.publishInitialPose(initialPosePreview, mapForViewFrame || 'map')
      setMappingMessage({
        kind: 'success',
        text: isDemoMode
          ? `Updated the simulated robot position to x ${initialPosePreview.x.toFixed(3)}, y ${initialPosePreview.y.toFixed(3)} m. No ROS command was sent.`
          : `Published initial pose at x ${initialPosePreview.x.toFixed(3)}, y ${initialPosePreview.y.toFixed(3)} m in ${mapForViewFrame || 'map'}.`,
      })
      setInitialPoseMode(false)
      setInitialPosePreview(null)
    } catch (error) {
      setMappingMessage({ kind: 'error', text: error.message })
    }
  }

  function openCheckpointCreate(point) {
    if (!activeLoadedMap?.name || activeMappingState !== 'completed' || editorMap) {
      setMappingMessage({
        kind: 'error',
        text: 'Load a saved map before creating obstacle checkpoints.',
      })
      return
    }
    setCheckpointMenu({
      mode: 'create',
      mapId: activeLoadedMap.name,
      point,
      id: suggestCheckpointId(checkpoints, 'Table'),
      name: '',
      category: 'Table',
      yaw: 0,
      autoId: true,
    })
  }

  function changeCheckpointCategory(category) {
    setCheckpointMenu((current) => {
      if (!current) return current
      return {
        ...current,
        category,
        id: current.autoId
          ? suggestCheckpointId(checkpoints, category)
          : current.id,
      }
    })
  }

  function openCheckpointEdit(checkpoint) {
    setCheckpointMenu({
      mode: 'edit',
      checkpoint,
      mapId: checkpoint.mapId,
      point: { x: checkpoint.x, y: checkpoint.y },
      id: checkpoint.id,
      name: checkpoint.name,
      category: checkpoint.category,
      yaw: checkpoint.yaw,
    })
  }

  function saveCheckpoint() {
    if (!checkpointMenu) return
    const id = checkpointMenu.id.trim()
    const name = checkpointMenu.name.trim()
    if (!id || !name) {
      setMappingMessage({ kind: 'error', text: 'Enter both a checkpoint ID and name.' })
      return
    }
    if (hasDuplicateCheckpointId(
      checkpoints,
      id,
      checkpointMenu.mode === 'edit' ? checkpointMenu.checkpoint.id : '',
    )) {
      setMappingMessage({ kind: 'error', text: `Checkpoint ID "${id}" already exists on this map.` })
      return
    }
    const mapId = activeLoadedMap?.name || checkpointMenu.mapId
    if (!mapId) return
    let next
    if (checkpointMenu.mode === 'edit') {
      next = checkpoints.map((checkpoint) => checkpoint.id === checkpointMenu.checkpoint.id
        ? {
          ...checkpoint,
          id,
          name,
          category: checkpointMenu.category,
          x: checkpointMenu.point.x,
          y: checkpointMenu.point.y,
          yaw: checkpointMenu.yaw,
        }
        : checkpoint)
    } else {
      next = [...checkpoints, {
        mapId,
        id,
        name,
        category: checkpointMenu.category,
        x: checkpointMenu.point.x,
        y: checkpointMenu.point.y,
        yaw: checkpointMenu.yaw,
        createdAt: new Date().toISOString(),
      }]
    }
    try {
      if (isDemoMode) demo.saveCheckpoints(mapId, next)
      else saveCheckpoints(mapId, next)
    } catch (error) {
      setMappingMessage({ kind: 'error', text: error.message })
      return
    }
    setCheckpoints(next)
    setCheckpointMenu(null)
    setMappingMessage({ kind: 'success', text: `${checkpointMenu.mode === 'edit' ? 'Updated' : 'Saved'} checkpoint "${id}".` })
  }

  function deleteCheckpoint() {
    if (!checkpointMenu?.checkpoint) return
    if (!window.confirm(`Delete checkpoint "${checkpointMenu.checkpoint.id}"?`)) return
    const next = checkpoints.filter((checkpoint) => checkpoint.id !== checkpointMenu.checkpoint.id)
    const mapId = activeLoadedMap?.name || checkpointMenu.mapId
    try {
      if (isDemoMode) demo.saveCheckpoints(mapId, next)
      else saveCheckpoints(mapId, next)
    } catch (error) {
      setMappingMessage({ kind: 'error', text: error.message })
      return
    }
    setCheckpoints(next)
    setCheckpointMenu(null)
    setMappingMessage({ kind: 'success', text: `Deleted checkpoint "${checkpointMenu.checkpoint.id}".` })
  }

  async function saveMap() {
    const name = mapName.trim()
    if (!name) {
      setMappingMessage({ kind: 'error', text: 'Enter a name for this map.' })
      return
    }
    if (!mapForViewReady) {
      setMappingMessage({ kind: 'error', text: 'There is no valid OccupancyGrid to save.' })
      return
    }
    setMappingBusy('save')
    setMappingMessage(null)
    if (isDemoMode) {
      try {
        const mapNames = demo.saveMap(name, mapForView)
        const savedMap = { ...mapForView }
        setSavedMaps(mapNames)
        setSelectedSavedMap(name)
        setLoadedMap({ name, map: savedMap })
        setMapName(name)
        setCheckpoints(demo.checkpoints.map((checkpoint) => ({ ...checkpoint, mapId: name })))
        setMappingState('completed')
        setMappingMessage({ kind: 'success', text: `Saved demo map "${name}" in browser-only demo storage.` })
      } catch (error) {
        setMappingMessage({ kind: 'error', text: `Could not save demo map: ${error.message}` })
      } finally {
        setMappingBusy('')
      }
      return
    }
    try {
      const workflow = await saveMapWorkflow({
        listStoredMaps: ros.listStoredMaps,
        confirmReplace: (mapName) => window.confirm(
          `Replace saved map "${mapName}" with the current OccupancyGrid?`,
        ),
        saveMap: () => ros.saveStoredMap(
          name, mapForView, completedMapColor,
        ),
        name,
      })
      setSavedMaps(workflow.mapNames)
      if (workflow.cancelled) return
      const { map: savedMap, mapNames } = workflow.result
      let savedMapCheckpoints = []
      let checkpointStorageError = null
      try {
        savedMapCheckpoints = loadCheckpoints(name)
      } catch (error) {
        checkpointStorageError = error
      }
      setSavedMaps(mapNames)
      setSelectedSavedMap(name)
      setLoadedMap({ name, map: savedMap })
      setInitialPoseMode(false)
      setInitialPosePreview(null)
      setCheckpointMenu(null)
      setCheckpoints(savedMapCheckpoints)
      setMappingMessage(checkpointStorageError
        ? {
          kind: 'error',
          text: `Saved "${name}", but could not load its checkpoints: ${checkpointStorageError.message}`,
        }
        : { kind: 'success', text: `Saved "${name}" as a ROS-compatible YAML/PGM map.` })
    } catch (error) {
      setMappingMessage({ kind: 'error', text: `Could not save map: ${error.message}` })
    } finally {
      setMappingBusy('')
    }
  }

  async function loadSavedMap() {
    if (!selectedSavedMap) {
      setMappingMessage({ kind: 'error', text: 'Select a saved map to load.' })
      return
    }
    setMappingBusy('load')
    setMappingMessage(null)
    if (isDemoMode) {
      try {
        const { map: storedMap, mapNames, mapColor } = demo.loadMap(selectedSavedMap)
        const loadedCheckpoints = demo.allCheckpoints.filter(({ mapId }) => mapId === selectedSavedMap)
        setSavedMaps(mapNames)
        setLoadedMap({ name: selectedSavedMap, map: storedMap })
        setCheckpoints(loadedCheckpoints)
        setInitialPoseMode(false)
        setInitialPosePreview(null)
        setCheckpointMenu(null)
        setMapName(selectedSavedMap)
        setEditorMap(null)
        setEditSelection(null)
        setUndoStack([])
        setRedoStack([])
        setMappingState('completed')
        if (/^#[0-9a-f]{6}$/i.test(mapColor || '')) setCompletedMapColor(mapColor)
        setMappingMessage({ kind: 'success', text: `Loaded demo map "${selectedSavedMap}". All changes remain in demo storage; no ROS command was sent.` })
      } catch (error) {
        setMappingMessage({ kind: 'error', text: `Could not load demo map: ${error.message}` })
      } finally {
        setMappingBusy('')
      }
      return
    }
    try {
      const {
        map: storedMap,
        mapNames,
        mapColor,
      } = await ros.loadStoredMap(selectedSavedMap)
      let loadedCheckpoints = []
      let checkpointStorageError = null
      try {
        loadedCheckpoints = loadCheckpoints(selectedSavedMap)
      } catch (error) {
        checkpointStorageError = error
      }
      setSavedMaps(mapNames)
      setLoadedMap({ name: selectedSavedMap, map: storedMap })
      setInitialPoseMode(false)
      setInitialPosePreview(null)
      setCheckpointMenu(null)
      setCheckpoints(loadedCheckpoints)
      const restoredMapColor = /^#[0-9a-f]{6}$/i.test(mapColor || '')
        ? mapColor
        : completedMapColor
      setCompletedMapColor(restoredMapColor)
      localStorage.setItem(COMPLETED_MAP_COLOR_STORAGE_KEY, restoredMapColor)
      setEditorMap(null)
      setEditSelection(null)
      setMapName(selectedSavedMap)
      setUndoStack([])
      setRedoStack([])
      setMappingState('completed')
      setMappingMessage(checkpointStorageError
        ? {
          kind: 'error',
          text: `Loaded "${selectedSavedMap}", but could not load its checkpoints: ${checkpointStorageError.message}`,
        }
        : {
          kind: 'success',
          text: `Loaded saved map "${selectedSavedMap}" for display. Click or long-press a black occupied cell to create a checkpoint. SLAM localization was not resumed.`,
        })
    } catch (error) {
      setMappingMessage({ kind: 'error', text: `Could not load map: ${error.message}` })
    } finally {
      setMappingBusy('')
    }
  }

  async function refreshSavedMaps() {
    if (isDemoMode) {
      setSavedMaps(demo.savedMaps)
      setMappingMessage({ kind: 'success', text: 'Refreshed browser-only demo maps.' })
      return
    }
    try {
      setSavedMaps(await ros.listStoredMaps())
    } catch (error) {
      setMappingMessage({ kind: 'error', text: `Could not refresh saved maps: ${error.message}` })
    }
  }

  async function renameSavedMap() {
    const newName = mapName.trim()
    if (!selectedSavedMap || !newName) {
      setMappingMessage({ kind: 'error', text: 'Select a map and enter its new name.' })
      return
    }
    if (newName === selectedSavedMap) return
    setMappingBusy('rename')
    setMappingMessage(null)
    if (isDemoMode) {
      try {
        const names = demo.renameMap(selectedSavedMap, newName)
        setSavedMaps(names)
        setSelectedSavedMap(newName)
        setMapName(newName)
        setLoadedMap((current) => current?.name === selectedSavedMap
          ? { ...current, name: newName }
          : current)
        setCheckpoints(demo.allCheckpoints
          .filter(({ mapId }) => mapId === newName)
          .map((checkpoint) => ({ ...checkpoint, mapId: newName })))
        let workflowMigrationError = null
        try {
          migrateWorkflowMapId(selectedSavedMap, newName, DEMO_WORKFLOW_STORAGE_KEY)
        } catch (error) {
          workflowMigrationError = error
        }
        setMappingMessage(workflowMigrationError
          ? { kind: 'error', text: `Renamed the demo map, but could not update its workflow references: ${workflowMigrationError.message}` }
          : { kind: 'success', text: `Renamed demo map to "${newName}".` })
      } catch (error) {
        setMappingMessage({ kind: 'error', text: `Could not rename demo map: ${error.message}` })
      } finally {
        setMappingBusy('')
      }
      return
    }
    try {
      const names = await ros.renameStoredMap(selectedSavedMap, newName)
      setSavedMaps(names)
      setSelectedSavedMap(newName)
      setMapName(newName)
      setLoadedMap((current) => current?.name === selectedSavedMap
        ? { ...current, name: newName }
        : current)
      let checkpointStorageError = null
      let renamedCheckpoints = []
      try {
        migrateCheckpoints(selectedSavedMap, newName)
        renamedCheckpoints = loadCheckpoints(newName)
      } catch (error) {
        checkpointStorageError = error
      }
      let workflowStorageError = null
      try {
        migrateWorkflowMapId(selectedSavedMap, newName)
      } catch (error) {
        workflowStorageError = error
      }
      setCheckpoints(renamedCheckpoints)
      setMappingMessage(checkpointStorageError || workflowStorageError
        ? {
          kind: 'error',
          text: `Renamed the map, but saved location references could not be migrated: ${(checkpointStorageError || workflowStorageError).message}`,
        }
        : { kind: 'success', text: `Renamed map to "${newName}".` })
    } catch (error) {
      setMappingMessage({ kind: 'error', text: `Could not rename map: ${error.message}` })
    } finally {
      setMappingBusy('')
    }
  }

  async function deleteSavedMap() {
    if (!selectedSavedMap) {
      setMappingMessage({ kind: 'error', text: 'Select a saved map to delete.' })
      return
    }
    if (!window.confirm(`Permanently delete saved map "${selectedSavedMap}"?`)) return
    setMappingBusy('delete')
    setMappingMessage(null)
    if (isDemoMode) {
      try {
        const deletedName = selectedSavedMap
        const names = demo.deleteMap(deletedName)
        setSavedMaps(names)
        setSelectedSavedMap('')
        setMapName('')
        setLoadedMap((current) => current?.name === deletedName ? null : current)
        if (activeLoadedMap?.name === deletedName) setCheckpoints([])
        setMappingMessage({ kind: 'success', text: `Deleted demo map "${deletedName}" from browser-only storage.` })
      } catch (error) {
        setMappingMessage({ kind: 'error', text: `Could not delete demo map: ${error.message}` })
      } finally {
        setMappingBusy('')
      }
      return
    }
    try {
      const deletedName = selectedSavedMap
      const names = await ros.deleteStoredMap(deletedName)
      let checkpointStorageError = null
      try {
        saveCheckpoints(deletedName, [])
      } catch (error) {
        checkpointStorageError = error
      }
      setSavedMaps(names)
      setSelectedSavedMap(names[0] || '')
      setMapName(names[0] || '')
      setLoadedMap((current) => current?.name === deletedName ? null : current)
      if (activeLoadedMap?.name === deletedName) setCheckpoints([])
      setMappingMessage(checkpointStorageError
        ? {
          kind: 'error',
          text: `Deleted map "${deletedName}", but could not clear its checkpoints: ${checkpointStorageError.message}`,
        }
        : { kind: 'success', text: `Deleted map "${deletedName}".` })
    } catch (error) {
      setMappingMessage({ kind: 'error', text: `Could not delete map: ${error.message}` })
    } finally {
      setMappingBusy('')
    }
  }

  function startEditingMap() {
    if (!mapForViewReady) {
      setMappingMessage({ kind: 'error', text: 'There is no valid OccupancyGrid to edit.' })
      return
    }
    setEditorMap({ ...mapForView, data: Array.from(mapForView.data, Number) })
    setMapName(activeLoadedMap?.name || selectedSavedMap || '')
    setEditTool('select')
    setEditSelection(null)
    setUndoStack([])
    setRedoStack([])
    setMappingMessage(null)
  }

  function commitMapEdit(nextMap) {
    if (!nextMap || nextMap === editorMap) return
    setUndoStack((past) => [...past, editorMap])
    setRedoStack([])
    setEditorMap(nextMap)
  }

  function editMapStroke(start, end, tool) {
    const value = tool === 'wall' ? 100 : tool === 'floor' ? 0 : -1
    commitMapEdit(paintGridStroke(editorMap, start, end, value))
  }

  function applyEditSelection(value) {
    commitMapEdit(paintGridRegion(editorMap, editSelection, value))
    setEditSelection(null)
  }

  function undoMapEdit() {
    if (!undoStack.length) return
    setRedoStack((future) => [...future, editorMap])
    setEditorMap(undoStack.at(-1))
    setUndoStack((past) => past.slice(0, -1))
  }

  function redoMapEdit() {
    if (!redoStack.length) return
    setUndoStack((past) => [...past, editorMap])
    setEditorMap(redoStack.at(-1))
    setRedoStack((future) => future.slice(0, -1))
  }

  function cancelMapEdit() {
    setEditorMap(null)
    setEditSelection(null)
    setUndoStack([])
    setRedoStack([])
    setMappingMessage({ kind: 'success', text: 'Map edits canceled; the original map is unchanged.' })
  }

  async function saveMapEdits() {
    const name = mapName.trim()
    if (!name) {
      setMappingMessage({ kind: 'error', text: 'Enter a map name before saving edits.' })
      return
    }
    if (savedMaps.includes(name)
      && !window.confirm(`Replace saved map "${name}" with these edits?`)) return
    setMappingBusy('save')
    setMappingMessage(null)
    if (isDemoMode) {
      try {
        const mapNames = demo.saveMap(name, editorMap)
        const savedMap = { ...editorMap }
        setSavedMaps(mapNames)
        setSelectedSavedMap(name)
        setLoadedMap({ name, map: savedMap })
        setEditorMap(null)
        setEditSelection(null)
        setUndoStack([])
        setRedoStack([])
        setMappingMessage({ kind: 'success', text: `Saved edited demo map "${name}" to browser-only storage.` })
      } catch (error) {
        setMappingMessage({ kind: 'error', text: `Could not save edited demo map: ${error.message}` })
      } finally {
        setMappingBusy('')
      }
      return
    }
    try {
      const { map: savedMap, mapNames } = await ros.saveStoredMap(
        name, editorMap, completedMapColor,
      )
      setSavedMaps(mapNames)
      setSelectedSavedMap(name)
      setLoadedMap({ name, map: savedMap })
      setEditorMap(null)
      setEditSelection(null)
      setUndoStack([])
      setRedoStack([])
      setMappingMessage({ kind: 'success', text: `Saved edited map "${name}" as a ROS-compatible YAML/PGM map.` })
    } catch (error) {
      setMappingMessage({ kind: 'error', text: `Could not save map edits: ${error.message}` })
    } finally {
      setMappingBusy('')
    }
  }

  return (
    <div className={`app-shell pengro-app ${activeSection === 'Dashboard' ? 'dashboard-shell' : ''} ${darkMode ? 'dark-mode' : ''}`}>
      <AuroraBackground className="liquid-background" ariaLabel="Liquid glass background" />
      <header className="pengro-brand-header">
        <div className="brand-lockup">
          <img className="brand-mark" src="/pengro-robot-icon.png" alt="" />
          <div className="brand-copy">
            <div className="brand-title">Pengro Mini-RViz</div>
            <div className="brand-caption">ROS 2 Visualization</div>
          </div>
        </div>
        <div className="pengro-header-controls">
          {isDemoMode && (
            <div className="demo-mode-badge pengro-header-badge" role="status" aria-label="Demo Mode — Simulated Data">
              <span>Demo Mode · Simulated Data</span>
            </div>
          )}
          <div
            className={`connection-badge pengro-header-badge ${ros.status === 'connected' ? 'is-connected' : ros.status === 'error' ? 'is-error' : ''}`}
            role="status"
            aria-live="polite"
          >
            <span className={`status-dot ${ros.status === 'connected' ? 'connected' : ros.status === 'error' ? 'error' : ''}`} />
            <span>{connectionLabel}</span>
          </div>
          <button
            type="button"
            className="navbar-settings pengro-header-settings"
            aria-label="Connection settings"
            title="Connection settings"
            onClick={openSettings}
          >
            <Settings size={19} strokeWidth={1.8} />
          </button>
        </div>
      </header>
      <div className="pengro-workspace">
        <Sidebar
          activeSection={activeSection}
          onNavigate={setActiveSection}
        />
        <main className={`main-shell page-content pengro-page-content ${activeSection === 'Dashboard' ? 'dashboard-main-shell dashboard-page-content' : ''} ${activeSection === 'Map' ? 'map-page-content' : ''}`}>
          {activeSection === 'Dashboard' && (
            <>
              <PageHeading eyebrow="ROBOT OVERVIEW" title="Overview" description={isDemoMode ? 'Interactive demonstration data · no physical robot is connected.' : 'Live system status from connected ROS 2 topics.'} />
              <div className="dashboard-workspace">
                <section className="dashboard-glass-container" aria-label="Robot system dashboard">
                  <div className="dashboard-card-grid">
                    <StatusCard label="ROS 2 bridge" value={ros.status === 'connected' ? 'Connected' : ros.status === 'connecting' ? 'Connecting' : isDemoMode ? 'Demo Mode Active' : 'Disconnected'} detail={ros.status === 'connected' ? url : isDemoMode ? 'Actual ROS bridge disconnected · simulation only' : ros.error || 'Waiting for rosbridge connection'} connected={ros.status === 'connected'} />
                    <StatusCard label="LiDAR · /scan" value={lidarStatus} detail={displayData.lidarStatus.frequencyHz > 0 ? `${displayData.lidarStatus.frequencyHz.toFixed(1)} Hz ${isDemoMode ? 'simulated ' : ''}scan rate` : displayData.lidarStatus.status} connected={displayData.lidarStatus.connected} />
                    <StatusCard label="RGB camera" value={rgbStatus} detail={isDemoMode ? 'Synthetic demo scene · 1280 × 720' : camera.rgb.encoding ? `${camera.rgb.width} × ${camera.rgb.height} · ${camera.rgb.encoding}` : 'Waiting for RGB image data'} connected={camera.rgb.connected} />
                    <StatusCard label="Depth camera" value={depthStatus} detail={isDemoMode ? 'Synthetic depth visualization · 1280 × 720' : camera.depth.encoding ? `${camera.depth.width} × ${camera.depth.height} · ${camera.depth.encoding}` : 'Waiting for depth visualization data'} connected={camera.depth.connected} />
                    <StatusCard label="SLAM map · /map" value={mapReady ? 'Available' : 'Map not available'} detail={mapReady ? `${map.info.width} × ${map.info.height} · ${map.info.resolution} m/cell` : 'Waiting for SLAM map data.'} connected={mapReady} />
                    <StatusCard label="Robot" value={robotStatus} detail={robotConnected ? isDemoMode ? 'Simulated position · no physical robot connected' : 'Position received from ROS 2' : 'Waiting for odometry / localization'} connected={robotConnected} />
                    <StatusCard label="Navigation" value={displayData.navigationStatus} detail={isDemoMode ? `${displayData.destination} · simulation only` : displayData.destination} connected={Boolean(displayData.goal)} />
                    <StatusCard label="Table occupancy" value={occupancyAvailable ? isDemoMode ? 'Simulated perception' : 'Perception connected' : 'Occupancy information unavailable.'} detail={occupancyAvailable ? `${Object.keys(displayData.tableOccupancy).length} ${isDemoMode ? 'simulated ' : ''}table observations` : 'Waiting for camera and perception data'} connected={occupancyAvailable} />
                    <section className="panel-card perception-card dashboard-glass-card">
                      <div className="dashboard-card-top">
                        <h2 className="status-card-heading">
                          <span>Customer and table perception</span>
                          <span className={`sensor-dot ${occupancyAvailable ? 'ok' : 'off'}`} />
                        </h2>
                        <span className="status-card-icon" aria-hidden="true">
                          <UsersRound size={22} strokeWidth={1.8} />
                        </span>
                      </div>
                      <div className="glass-content-panel perception-content-panel">
                        {!occupancyAvailable ? (
                          <p className="sensor-empty">Occupancy information unavailable.</p>
                        ) : (
                          <div className="perception-live-grid">
                              <div>
                                <h3>Table occupancy</h3>
                                {Object.keys(displayData.tableOccupancy).length ? (
                                  <div className="perception-table-list">
                                    {Object.entries(displayData.tableOccupancy).map(([id, observation]) => (
                                      <div className="table-occupancy-row" key={id}>
                                        <strong>{id}</strong><span className={`occupancy-badge status-badge occupancy-${observation.state.toLowerCase()}`}>{observation.state}</span>
                                      </div>
                                    ))}
                                  </div>
                                ) : <p className="sensor-empty">No table occupancy observations received.</p>}
                              </div>
                              <div>
                                <h3>Tracked customers</h3>
                                {displayData.perception.trackingConnected && displayData.trackedPeople.length ? (
                                  <div className="perception-table-list">
                                    {displayData.trackedPeople.map((person) => (
                                      <div className="table-occupancy-row" key={person.id}>
                                        <strong>{person.id}</strong><span className={`customer-table-badge status-badge ${person.tableId ? 'status-assigned' : 'status-waiting'}`}>{person.tableId || person.interactionState || person.posture || 'Tracked'}</span>
                                      </div>
                                    ))}
                                  </div>
                                ) : <p className="sensor-empty">{displayData.perception.trackingConnected ? 'No people detected.' : 'Waiting for camera perception data.'}</p>}
                              </div>
                          </div>
                        )}
                      </div>
                    </section>
                  </div>
                </section>
              </div>
            </>
          )}

          {activeSection === 'Map' && (
            <>
              <PageHeading
                eyebrow={isDemoMode ? 'SIMULATED MAP' : 'SLAM VISUALIZATION'}
                title="Mapping"
                description={editorMap
                  ? `Editing a working copy of the ${isDemoMode ? 'simulated' : 'real'} OccupancyGrid in ${mapForViewFrame}. The saved original is unchanged until you save.`
                  : activeMappingState === 'ready'
                  ? isDemoMode
                    ? 'Start an interactive simulated mapping session. No ROS command is sent.'
                    : 'Start a fresh real SLAM mapping session. Starting resets the current SLAM pose graph; it does not move the robot.'
                  : activeMappingState === 'live'
                    ? isDemoMode
                      ? `Simulated mapping in ${mapForViewFrame}. The robot follows a safe route through the demo map.`
                      : `Live OccupancyGrid from SLAM Toolbox in ${mapForViewFrame}. Drive the robot to explore; SLAM updates the map.`
                    : `Completed ${isDemoMode ? 'simulated' : 'real'} floorplan in ${mapForViewFrame}.`}
              />
              <div className="map-glass-workspace map-workspace">
                <aside className="map-controls-panel" aria-label="Mapping controls">
                  <section className="map-control-section map-control-mapping" aria-labelledby="map-mapping-controls-heading">
                    <h2 id="map-mapping-controls-heading">MAPPING CONTROLS</h2>
                    <div className="map-workflow-actions">
                  {activeMappingState === 'live' ? (
                    <>
                      <div className="map-button-row">
                        <button type="button" className="map-workflow-button map-workflow-secondary" onClick={pauseExploration} disabled={!isDemoMode && !rosConnected}>Pause Exploration</button>
                        <button type="button" className="map-workflow-button map-workflow-secondary" onClick={resumeExploration} disabled={!isDemoMode && !rosConnected}>Resume Exploration</button>
                      </div>
                      <div className="map-button-row">
                        <button type="button" className="map-workflow-button map-workflow-secondary" onClick={stopExploration} disabled={!isDemoMode && !rosConnected}>Stop Exploration</button>
                        <button
                          type="button"
                          className="map-workflow-button map-workflow-finish"
                          onClick={finishMapping}
                          disabled={Boolean(mappingBusy) || (!isDemoMode && !rosConnected)}
                        >
                          {mappingBusy === 'finish' ? 'Finishing…' : 'Finish Mapping'}
                        </button>
                      </div>
                    </>
                  ) : !editorMap && (
                    <button
                      type="button"
                      className="map-workflow-button map-start-button"
                      onClick={startMapping}
                      disabled={Boolean(mappingBusy) || (!isDemoMode && !rosConnected)}
                    >
                      <Play size={17} aria-hidden="true" />
                      {mappingBusy === 'start'
                        ? 'Starting…'
                        : activeMappingState === 'completed' ? 'Start New Mapping' : 'Start Mapping'}
                    </button>
                  )}
                  {activeMappingState === 'completed' && mapForViewReady && (
                    <>
                      <label className="map-workflow-path">
                        Map name
                        <input
                          type="text"
                          value={mapName}
                          onChange={(event) => setMapName(event.target.value)}
                          placeholder="living-room"
                          aria-label="Saved map name"
                          disabled={Boolean(mappingBusy)}
                        />
                      </label>
                      {!editorMap ? (
                        <>
                          <div className="map-button-row">
                            <button
                              type="button"
                              className="map-workflow-button map-workflow-secondary map-save-button"
                              onClick={saveMap}
                              disabled={Boolean(mappingBusy) || (!isDemoMode && !rosConnected)}
                            >
                              {mappingBusy === 'save' ? 'Saving…' : 'Save Map'}
                            </button>
                            <button
                              type="button"
                              className="map-workflow-button map-workflow-secondary map-edit-button"
                              onClick={startEditingMap}
                              disabled={Boolean(mappingBusy)}
                            >
                              Edit Map
                            </button>
                          </div>
                        </>
                      ) : (
                        <>
                          <div className="map-button-row map-editor-tools">
                          {[
                            ['pan', 'Pan'],
                            ['select', 'Select area'],
                            ['wall', 'Draw wall'],
                            ['floor', 'Mark floor'],
                            ['erase', 'Erase'],
                          ].map(([tool, label]) => (
                            <button
                              key={tool}
                              type="button"
                              className={`map-workflow-button map-editor-tool ${editTool === tool ? 'selected' : ''}`}
                              aria-pressed={editTool === tool}
                              onClick={() => setEditTool(tool)}
                            >
                              {label}
                            </button>
                          ))}
                          </div>
                          {editSelection && (
                            <div className="map-editor-selection-actions">
                              <span>Selected region</span>
                              <div className="map-button-row">
                                <button type="button" className="map-workflow-button map-workflow-secondary" onClick={() => applyEditSelection(0)}>Set floor</button>
                                <button type="button" className="map-workflow-button map-workflow-secondary" onClick={() => applyEditSelection(100)}>Add wall</button>
                                <button type="button" className="map-workflow-button map-workflow-secondary" onClick={() => applyEditSelection(-1)}>Erase</button>
                                <button type="button" className="map-workflow-button map-workflow-secondary" onClick={() => setEditSelection(null)}>Clear selection</button>
                              </div>
                            </div>
                          )}
                          <div className="map-button-row">
                            <button type="button" className="map-workflow-button map-workflow-secondary" onClick={undoMapEdit} disabled={!undoStack.length}>Undo</button>
                            <button type="button" className="map-workflow-button map-workflow-secondary" onClick={redoMapEdit} disabled={!redoStack.length}>Redo</button>
                            <button type="button" className="map-workflow-button map-workflow-secondary" onClick={cancelMapEdit}>Cancel</button>
                            <button type="button" className="map-workflow-button" onClick={saveMapEdits} disabled={Boolean(mappingBusy) || (!isDemoMode && !rosConnected)}>
                              {mappingBusy === 'save' ? 'Saving…' : 'Save Edited Map'}
                            </button>
                          </div>
                        </>
                      )}
                    </>
                  )}
                    </div>
                    {mappingMessage && (
                      <p className={`map-workflow-message ${mappingMessage.kind}`} role="status" aria-live="polite">
                        {mappingMessage.text}
                      </p>
                    )}
                  </section>
                  {!editorMap && activeMappingState !== 'live' && (
                    <section className="map-control-section map-control-saved" aria-labelledby="map-saved-maps-heading">
                      <h2 id="map-saved-maps-heading">SAVED MAPS</h2>
                      <div className="map-management-panel">
                      <select
                        value={selectedSavedMap}
                        aria-label="Select a saved map"
                        onChange={(event) => {
                          setSelectedSavedMap(event.target.value)
                          setMapName(event.target.value)
                        }}
                      >
                        <option value="">Select a saved map</option>
                        {savedMaps.map((name) => <option key={name} value={name}>{name}</option>)}
                      </select>
                      <div className="map-button-row">
                        <button
                          type="button"
                          className="map-workflow-button map-workflow-secondary map-manage-load"
                          onClick={loadSavedMap}
                          disabled={Boolean(mappingBusy) || (!isDemoMode && !rosConnected) || !selectedSavedMap}
                        >
                          <FolderOpen size={16} aria-hidden="true" />
                          {mappingBusy === 'load' ? 'Loading…' : 'Load'}
                        </button>
                        <button
                          type="button"
                          className="map-workflow-button map-workflow-secondary map-manage-rename"
                          onClick={renameSavedMap}
                          disabled={Boolean(mappingBusy) || (!isDemoMode && !rosConnected) || !selectedSavedMap || !mapName.trim() || mapName.trim() === selectedSavedMap}
                        >
                          <Pencil size={16} aria-hidden="true" />
                          {mappingBusy === 'rename' ? 'Renaming…' : 'Rename'}
                        </button>
                      </div>
                      <div className="map-button-row">
                        <button
                          type="button"
                          className="map-workflow-button map-workflow-secondary map-manage-delete"
                          onClick={deleteSavedMap}
                          disabled={Boolean(mappingBusy) || (!isDemoMode && !rosConnected) || !selectedSavedMap}
                        >
                          <Trash2 size={16} aria-hidden="true" />
                          {mappingBusy === 'delete' ? 'Deleting…' : 'Delete'}
                        </button>
                        <button
                          type="button"
                          className="map-workflow-button map-workflow-secondary map-manage-refresh"
                          onClick={refreshSavedMaps}
                          disabled={Boolean(mappingBusy) || (!isDemoMode && !rosConnected)}
                        >
                          <RefreshCw size={16} aria-hidden="true" />
                          Refresh
                        </button>
                      </div>
                      {activeLoadedMap?.name && mapForViewReady && (
                        <button
                          type="button"
                          className="map-workflow-button map-set-position-button"
                          onClick={initialPoseMode ? cancelInitialPose : startInitialPoseMode}
                          disabled={Boolean(mappingBusy) || (!isDemoMode && !rosConnected) || Boolean(editorMap)}
                        >
                          {initialPoseMode ? 'Cancel Initial Pose' : 'Set Robot Position'}
                        </button>
                      )}
                      {initialPoseMode && initialPosePreview && (
                        <div className="initial-pose-controls">
                          <strong>
                            Initial pose: x {initialPosePreview.x.toFixed(3)} · y {initialPosePreview.y.toFixed(3)} m
                          </strong>
                          <label>
                            Heading
                            <input
                              type="range"
                              min="-180"
                              max="180"
                              step="1"
                              value={Math.round(initialPosePreview.yaw * 180 / Math.PI)}
                              onChange={(event) => setInitialPosePreview((current) => (
                                current
                                  ? { ...current, yaw: Number(event.target.value) * Math.PI / 180 }
                                  : current
                              ))}
                            />
                            <span>{Math.round(initialPosePreview.yaw * 180 / Math.PI)}°</span>
                          </label>
                          <button type="button" className="map-workflow-button" onClick={confirmInitialPose}>Confirm</button>
                          <button type="button" className="map-workflow-button map-workflow-secondary" onClick={cancelInitialPose}>Cancel</button>
                        </div>
                      )}
                    </div>
                    </section>
                  )}
                  <section className="map-control-section map-control-appearance" aria-labelledby="map-appearance-heading">
                    <h2 id="map-appearance-heading">MAP APPEARANCE</h2>
                    <div className="map-appearance-controls" ref={setMapControlsTarget} />
                  </section>
                </aside>
                <section className="map-visualization-panel" aria-label="Map visualization">
              {checkpointMenu && (
                <div className="checkpoint-dialog" role="dialog" aria-modal="true" aria-label="Checkpoint details">
                  <div className="checkpoint-dialog-heading">
                    <strong>{checkpointMenu.mode === 'edit' ? 'Checkpoint Details' : 'Create Checkpoint'}</strong>
                    <button type="button" className="panel-action" onClick={() => setCheckpointMenu(null)}>Close</button>
                  </div>
                  <label className="semantic-field">
                    Checkpoint Name
                    <input
                      type="text"
                      value={checkpointMenu.name}
                      placeholder="Table Space 01"
                      onChange={(event) => setCheckpointMenu((current) => ({ ...current, name: event.target.value }))}
                    />
                  </label>
                  <label className="semantic-field">
                    Checkpoint ID
                    <input
                      type="text"
                      value={checkpointMenu.id}
                      placeholder="TABLE_01"
                      onChange={(event) => setCheckpointMenu((current) => ({
                        ...current,
                        id: event.target.value,
                        autoId: false,
                      }))}
                    />
                  </label>
                  <label className="semantic-field">
                    Checkpoint Category
                    <select
                      value={checkpointMenu.category}
                      onChange={(event) => changeCheckpointCategory(event.target.value)}
                    >
                      {CHECKPOINT_CATEGORIES.map((category) => (
                        <option key={category} value={category}>{category}</option>
                      ))}
                    </select>
                  </label>
                  <label className="semantic-field">
                    Orientation
                    <input
                      type="range"
                      min="-180"
                      max="180"
                      step="1"
                      value={Math.round(checkpointMenu.yaw * 180 / Math.PI)}
                      onChange={(event) => setCheckpointMenu((current) => ({
                        ...current,
                        yaw: Number(event.target.value) * Math.PI / 180,
                      }))}
                    />
                  </label>
                  <div className="checkpoint-coordinates">
                    {checkpointMenu.point.x.toFixed(3)} m, {checkpointMenu.point.y.toFixed(3)} m · {checkpointMenu.mapId}
                  </div>
                  <div className="checkpoint-dialog-actions">
                    {checkpointMenu.mode === 'edit' && (
                      <button type="button" className="map-workflow-button map-workflow-secondary danger-action" onClick={deleteCheckpoint}>Delete</button>
                    )}
                    <button type="button" className="map-workflow-button" onClick={saveCheckpoint}>
                      {checkpointMenu.mode === 'edit' ? 'Save Changes' : 'Save Checkpoint'}
                    </button>
                  </div>
                </div>
              )}
              <div className={`visualization-layout mapping-workflow-layout ${activeMappingState !== 'ready' ? 'mapping-session-active' : ''}`}>
                <section className="map-column" aria-label="SLAM occupancy map">
                  <RobotMap
                    map={mapForView}
                    mapFrame={mapForViewFrame}
                    completedMapColor={completedMapColor}
                    onCompletedMapColorChange={updateCompletedMapColor}
                    robot={displayData.robot}
                    path={[]}
                    goal={null}
                    scanPoints={displayData.scanPoints}
                    localScanPoints={displayData.localScanPoints}
                    localDetectedObjects={displayData.localDetectedObjects}
                    localFrameId={displayData.localFrameId}
                    localFrameIsRobot={displayData.localFrameIsRobot}
                    scanOriginMap={displayData.scanOriginMap}
                    scanInfo={displayData.scanInfo}
                    detectedObjects={displayData.detectedObjects}
                    sensorDetectedObjects={displayData.sensorDetectedObjects}
                    detectionStatus={displayData.detectionStatus}
                    rosConnected={ros.connected}
                    demoMode={isDemoMode}
                    mapStatus={displayData.mapStatus}
                    lidarStatus={displayData.lidarStatus}
                    mappingMode
                    mappingState={activeMappingState}
                    editMode={Boolean(editorMap)}
                    editTool={editTool}
                    editSelection={editSelection}
                    onEditStroke={editMapStroke}
                    onEditRegion={setEditSelection}
                    trackedPeople={displayData.trackedPeople}
                    onMousePosition={ros.setMousePosition}
                    mousePosition={ros.mousePosition}
                    initialPoseMode={initialPoseMode}
                    initialPosePreview={initialPosePreview}
                    onInitialPosePosition={(point) => setInitialPosePreview({ ...point, yaw: 0 })}
                    onInitialPoseHeading={(yaw) => setInitialPosePreview((current) => (
                      current ? { ...current, yaw } : current
                    ))}
                    checkpoints={checkpoints}
                    controlsTarget={mapControlsTarget}
                    selectedCheckpointId={checkpointMenu?.checkpoint?.id || ''}
                    selectedObstaclePoint={checkpointMenu?.mode === 'create' ? checkpointMenu.point : null}
                    checkpointSelectionEnabled={Boolean(
                      activeLoadedMap?.name
                      && activeMappingState === 'completed'
                      && !editorMap
                      && !initialPoseMode,
                    )}
                    onCreateCheckpoint={openCheckpointCreate}
                    onInvalidCheckpointSelection={(kind) => {
                      const message = {
                        free: 'That cell is free space. Select a black occupied cell to create a checkpoint.',
                        unknown: 'That cell is unknown. Checkpoints can only be created on black occupied cells.',
                        outside: 'That position is outside the loaded OccupancyGrid.',
                        invalid: 'The loaded OccupancyGrid is invalid; checkpoint selection is unavailable.',
                      }[kind] || 'That cell is not a valid occupied cell.'
                      setMappingMessage({ kind: 'error', text: message })
                    }}
                    onSelectCheckpoint={openCheckpointEdit}
                  />
                </section>
              </div>
                </section>
              </div>
            </>
          )}

          {activeSection === 'Sensors' && (
            <>
              <PageHeading eyebrow={isDemoMode ? 'SIMULATED SENSOR DATA' : 'ROS SENSOR TOPICS'} title="Sensors" className="sensor-page-heading" description={`Orbbec Gemini 2 camera: ${cameraOverallStatus}. RGB stream: ${rgbStatus}. Depth stream: ${depthStatus}.${isDemoMode ? ' All readings and camera imagery are simulated.' : ''}`} />
              <div className="sensor-page-grid">
                <section className="panel-card sensor-detail-card">
                  <h2>LiDAR · /scan</h2>
                  <div className={`sensor-live-state sensor-status-badge is-${getSensorStatusTone(lidarStatus, displayData.lidarStatus.connected, isDemoMode)}`} role="status">
                    <span className="sensor-dot" aria-hidden="true" />
                    <span>{lidarStatus}</span>
                  </div>
                  <dl className="detail-list">
                    <div><dt>Update frequency</dt><dd>{displayData.lidarStatus.frequencyHz > 0 ? `${displayData.lidarStatus.frequencyHz.toFixed(1)} Hz` : 'Unavailable'}</dd></div>
                    <div><dt>Measurements in latest scan</dt><dd>{displayData.scanInfo?.measurementCount ?? 'Unavailable'}</dd></div>
                    <div><dt>Frame</dt><dd>{displayData.scanInfo?.frameId || 'Unavailable'}</dd></div>
                    <div><dt>Angle range</dt><dd>{displayData.scanInfo ? `${displayData.scanInfo.angleMin.toFixed(3)} to ${displayData.scanInfo.angleMax.toFixed(3)} rad` : 'Unavailable'}</dd></div>
                    <div><dt>Valid range</dt><dd>{displayData.scanInfo ? `${displayData.scanInfo.rangeMin} to ${displayData.scanInfo.rangeMax} m` : 'Unavailable'}</dd></div>
                  </dl>
                  <LidarScanChart
                    scan={displayData.scanInfo}
                    label={isDemoMode ? 'Simulated LiDAR ranges plotted by scan index' : undefined}
                  />
                </section>
                {[['RGB camera', camera.rgb, rgbStatus], ['Depth camera', camera.depth, depthStatus]].map(([label, image, status]) => (
                  <section className="panel-card sensor-detail-card" key={label}>
                    <h2>{label}</h2>
                    <div className={`sensor-live-state sensor-status-badge is-${getSensorStatusTone(status, image.connected, isDemoMode)}`} role="status">
                      <span className="sensor-dot" aria-hidden="true" />
                      <span>{status}</span>
                    </div>
                    {image.connected ? (
                      <>
                        <dl className="detail-list">
                          <div><dt>Image size</dt><dd>{image.width} × {image.height}</dd></div>
                          <div><dt>Encoding</dt><dd>{image.encoding || 'Unavailable'}</dd></div>
                          <div><dt>Frame</dt><dd>{image.frameId || 'Unavailable'}</dd></div>
                          <div><dt>Last image</dt><dd>{image.receivedAt ? new Date(image.receivedAt).toLocaleTimeString() : 'Unavailable'}</dd></div>
                        </dl>
                        {label === 'RGB camera' && (isDemoMode ? (
                          <div className="camera-image-preview">
                            <img className="camera-image-source" src={displayData.demoCameraImages.rgb} alt="Simulated RGB camera view of a restaurant floor" />
                          </div>
                        ) : (
                          <CameraImagePreview image={image.frameMessage} />
                        ))}
                        {label === 'Depth camera' && (isDemoMode ? (
                          <div className="camera-image-preview">
                            <img className="camera-image-source" src={displayData.demoCameraImages.depth} alt="Simulated colorized depth camera view" />
                          </div>
                        ) : (
                          <DepthCameraPreview
                            image={image.frameMessage}
                            width={image.width}
                            height={image.height}
                            onMeasure={ros.measureDepthAtPixel}
                          />
                        ))}
                      </>
                    ) : <p className="sensor-empty">{status === 'Disconnected' ? 'Camera disconnected.' : status === 'Connected · waiting for image' ? 'Waiting for image data.' : 'Waiting for camera connection.'}</p>}
                  </section>
                ))}
                <section className="panel-card sensor-detail-card">
                  <h2>Customer and occupancy perception</h2>
                  <p className="sensor-empty">{occupancyAvailable ? displayData.perception.statusMessage || 'Perception system connected.' : 'Occupancy information unavailable.'}</p>
                </section>
              </div>
            </>
          )}

          {activeSection === 'Navigation' && (
            <>
              <PageHeading eyebrow={isDemoMode ? 'SIMULATED NAVIGATION' : 'ROS 2 NAVIGATION'} title="Navigation" className="navigation-page-heading" description={isDemoMode ? 'Choose a saved destination to see the robot follow a safe simulated route. No physical navigation command is sent.' : 'Goal, planned path, and status are shown only when received from ROS 2.'} />
              <div className="visualization-layout navigation-layout navigation-workspace">
                <section className="navigation-map-panel" aria-label="Navigation map and visualization controls">
                  <section className="map-column" aria-label="Navigation map">
                    <RobotMap
                      map={map}
                      mapGeometry={mapGeometry}
                      robot={displayData.robot}
                      path={displayData.path}
                      goal={displayData.goal}
                      goalLabel={displayData.destination}
                      scanPoints={displayData.scanPoints}
                      localScanPoints={displayData.localScanPoints}
                      localDetectedObjects={displayData.localDetectedObjects}
                      localFrameId={displayData.localFrameId}
                      localFrameIsRobot={displayData.localFrameIsRobot}
                      scanOriginMap={displayData.scanOriginMap}
                      scanInfo={displayData.scanInfo}
                      detectedObjects={displayData.detectedObjects}
                      sensorDetectedObjects={displayData.sensorDetectedObjects}
                      detectionStatus={displayData.detectionStatus}
                      rosConnected={ros.connected}
                      mapStatus={displayData.mapStatus}
                      lidarStatus={displayData.lidarStatus}
                      demoMode={isDemoMode}
                      dottedBackground
                      semanticMap={displaySemanticMap}
                      tableCandidates={tableCandidates}
                      trackedPeople={displayData.trackedPeople}
                      annotationMode={false}
                      activeTool="select"
                      controlsTarget={navigationControlsTarget}
                      controlsLayout="horizontal"
                    />
                  </section>
                  <div className="navigation-toolbar" ref={setNavigationControlsTarget} aria-label="Map appearance controls" />
                </section>
                <aside className="navigation-details navigation-controls" aria-label="Navigation controls">
                  {isDemoMode && (
                    <section className="panel-card navigation-card navigation-destination-card">
                      <h2>Destination</h2>
                      <div className="demo-navigation-controls">
                        <label>
                          Demo destination
                          <select
                            value={navigationDestinationId}
                            onChange={(event) => setNavigationCheckpointId(event.target.value)}
                          >
                            {demo.checkpoints.map((checkpoint) => (
                              <option key={checkpoint.id} value={checkpoint.id}>{checkpoint.name}</option>
                            ))}
                          </select>
                        </label>
                        <div className="navigation-button-row">
                          <button
                            type="button"
                            className="map-workflow-button navigation-start-button"
                            onClick={navigateToDemoCheckpoint}
                            disabled={!demo.checkpoints.length || displayData.navigationStatus === 'Navigating (simulated)'}
                          >
                            Start Demo Route
                          </button>
                          <button
                            type="button"
                            className="map-workflow-button navigation-stop-button"
                            onClick={stopDemoNavigation}
                            disabled={!displayData.goal}
                          >
                            Stop
                          </button>
                        </div>
                      </div>
                    </section>
                  )}
                  <section className="panel-card navigation-card navigation-status-card">
                    <h2>Navigation Status</h2>
                    {navigationMessage && <p className="map-workflow-message error" role="status">{navigationMessage}</p>}
                    <div
                      className={`navigation-status-content ${
                        displayData.navigationError || /error|unavailable|failed|disconnected/i.test(displayData.navigationStatus)
                          ? 'is-unavailable'
                          : displayData.goal || /ready|active|navigat/i.test(displayData.navigationStatus)
                            ? 'is-ready'
                            : 'is-waiting'
                      }`}
                      role="status"
                    >
                      <span className="navigation-status-dot" aria-hidden="true" />
                      <strong>{displayData.navigationStatus}</strong>
                    </div>
                    <p className="navigation-status-description">
                      {isDemoMode ? 'Simulated navigation · No ROS action sent' : displayData.navigationError || 'Navigation errors unavailable'}
                    </p>
                    {displayData.navigationError && <p className="connection-error" role="status">{displayData.navigationError}</p>}
                  </section>
                  <section className="panel-card navigation-card">
                    <h2>Current Goal</h2>
                    <p>{displayData.goal ? displayData.destination : isDemoMode ? 'No demo destination selected.' : 'Navigation data unavailable.'}</p>
                    {displayData.goal && <p className="navigation-coordinates">X {displayData.goal.x.toFixed(2)} m · Y {displayData.goal.y.toFixed(2)} m</p>}
                  </section>
                  <section className="panel-card navigation-card">
                    <h2>Planned Path</h2>
                    <p>{displayData.path.length ? `${displayData.path.length} ${isDemoMode ? 'simulated route points' : 'poses received from /plan'}` : isDemoMode ? 'No active demo route.' : 'Navigation data unavailable.'}</p>
                    {displayData.distance !== null && <p className="navigation-coordinates">{displayData.distance.toFixed(2)} m to goal</p>}
                  </section>
                  <section className="panel-card navigation-card">
                    <h2>Robot Position</h2>
                    <p>{displayData.robot?.mapPose ? `${displayData.robot.mapPose.x.toFixed(2)} m, ${displayData.robot.mapPose.y.toFixed(2)} m` : 'Robot position unavailable.'}</p>
                  </section>
                </aside>
              </div>
            </>
          )}
          {activeSection === 'Robot Workflow Builder' && (
            <WorkflowBuilder
              key={isDemoMode ? 'demo-workflow-builder' : 'live-workflow-builder'}
              semanticMap={semanticMap}
              checkpoints={checkpoints}
              mapId={activeLoadedMap?.name || ''}
              initialSavedMapNames={savedMaps}
              listStoredMaps={ros.listStoredMaps}
              rosConnected={ros.connected}
              demoMode={isDemoMode}
              storageKey={isDemoMode ? DEMO_WORKFLOW_STORAGE_KEY : undefined}
              mapSemantics={isDemoMode ? demo.maps.map((item) => [item.id, item.semanticMap]) : []}
              allCheckpoints={demo.allCheckpoints}
            />
          )}
        </main>
      </div>
      {settingsOpen && (
        <div className="modal-backdrop" role="presentation" onMouseDown={(event) => {
          if (event.target === event.currentTarget) setSettingsOpen(false)
        }}>
          <form className="settings-dialog" onSubmit={saveSettings}>
            <div className="dialog-heading">
              <div><span className="eyebrow">ROS 2 JAZZY</span><h2>rosbridge connection</h2></div>
              <button type="button" className="icon-button" aria-label="Close settings" onClick={() => setSettingsOpen(false)}>×</button>
            </div>
            <label htmlFor="ros-url">WebSocket address</label>
            <input id="ros-url" value={draftUrl} onChange={(event) => {
              setDraftUrl(event.target.value)
              setUrlError('')
            }} placeholder="ws://localhost:9090" autoFocus aria-invalid={Boolean(urlError)} aria-describedby="ros-url-help" />
            <p className="dialog-help" id="ros-url-help">Connects the UI to rosbridge_suite. Until connected, the interface uses isolated simulated demo data and sends no ROS commands.</p>
            {urlError && <p className="connection-error" role="alert">{urlError}</p>}
            {ros.error && <p className="connection-error" role="alert">{ros.error}</p>}
            <div className="dialog-actions">
              <button type="button" className="button-secondary" onClick={() => setSettingsOpen(false)}>Cancel</button>
              <button type="submit" className="button-primary">Connect</button>
            </div>
          </form>
        </div>
      )}
    </div>
  )
}

export default App
