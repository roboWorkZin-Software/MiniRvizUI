import { useEffect, useMemo, useState } from 'react'
import Sidebar from './components/Sidebar.jsx'
import TopBar from './components/TopBar.jsx'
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
import './App.css'

const DEFAULT_URL = 'ws://localhost:9090'
const COMPLETED_MAP_COLOR_STORAGE_KEY = 'pengro-completed-map-color'
const EMPTY_MAP_ANALYSIS = {
  environmentBoundary: [],
  regions: [],
  candidates: [],
  statistics: { regionCount: 0, candidateCount: 0, rejectedCount: 0, noiseRegionCount: 0 },
  error: '',
}

function StatusCard({ label, value, detail, connected }) {
  return (
    <article className="status-card">
      <div className="status-card-heading">
        <span className={`sensor-dot ${connected === true ? 'ok' : connected === false ? 'off' : ''}`} />
        <span>{label}</span>
      </div>
      <strong>{value}</strong>
      {detail && <span className="status-card-detail">{detail}</span>}
    </article>
  )
}

function PageHeading({ eyebrow, title, description }) {
  return (
    <div className="page-heading">
      <span className="eyebrow">{eyebrow}</span>
      <h1>{title}</h1>
      {description && <p>{description}</p>}
    </div>
  )
}

function cameraStatus(camera, rosConnected) {
  if (camera.connected) return 'Connected'
  if (!rosConnected) return 'Waiting for ROS 2 bridge'
  return camera.receivedAt ? 'Disconnected' : 'Waiting for camera stream'
}

function App() {
  const [url, setUrl] = useState(() => localStorage.getItem('pengro-ros-url') || DEFAULT_URL)
  const [activeSection, setActiveSection] = useState('Dashboard')
  const [settingsOpen, setSettingsOpen] = useState(false)
  const [draftUrl, setDraftUrl] = useState(url)
  const [urlError, setUrlError] = useState('')
  const [mappingState, setMappingState] = useState('ready')
  const [mappingBusy, setMappingBusy] = useState('')
  const [mappingMessage, setMappingMessage] = useState(null)
  const [mapName, setMapName] = useState('')
  const [savedMaps, setSavedMaps] = useState([])
  const [selectedSavedMap, setSelectedSavedMap] = useState('')
  const [loadedMap, setLoadedMap] = useState(null)
  const [initialPoseMode, setInitialPoseMode] = useState(false)
  const [initialPosePreview, setInitialPosePreview] = useState(null)
  const [checkpoints, setCheckpoints] = useState([])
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
  const ros = useRos(url)
  const listStoredMaps = ros.listStoredMaps
  const map = ros.data.map
  const mapFrame = ros.data.mapFrame || 'map'
  const mapForView = editorMap || loadedMap?.map || map
  const mapForViewFrame = mapForView?.frame || mapFrame
  const mapForViewReady = Boolean(mapForView?.info)
  const mapSignature = mapGridSignature(map, mapFrame)
  const { semanticMap } = useSemanticMap(mapFrame, mapSignature)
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
      occupancy: ros.data.tableOccupancy[table.id]?.state || 'UNKNOWN',
    })),
  }

  useEffect(() => {
    if (rosConnected && mapSignature) {
      publishSemanticMap({ ...semanticMap, mapSignature })
    }
  }, [mapSignature, publishSemanticMap, rosConnected, semanticMap])

  useEffect(() => {
    if (activeSection !== 'Map' || !rosConnected) return undefined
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
  }, [activeSection, listStoredMaps, rosConnected])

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

  const camera = ros.data.camera
  const rgbStatus = cameraStatus(camera.rgb, ros.connected)
  const depthStatus = cameraStatus(camera.depth, ros.connected)
  const cameraOverallStatus = !ros.connected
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
  const robotConnected = Boolean(ros.data.robot)
  const perceptionReady = ros.data.perception.detectorReady === true
    && ros.data.perception.rgbConnected === true
    && ros.data.perception.depthConnected === true
  const occupancyAvailable = perceptionReady && ros.data.perception.occupancyConnected
  const lidarStatus = ros.data.lidarStatus.connected
    ? 'Connected'
    : ros.data.lidarStatus.status === 'Disconnected' ? 'Disconnected' : 'Waiting for LiDAR connection.'
  const robotStatus = robotConnected
    ? 'Connected'
    : ros.data.robotReceivedAt ? 'Disconnected' : 'Waiting for robot data'

  async function startMapping() {
    setMappingBusy('start')
    setMappingMessage(null)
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
    try {
      await ros.pauseExploration()
      setMappingMessage({ kind: 'success', text: 'Autonomous exploration paused.' })
    } catch (error) {
      setMappingMessage({ kind: 'error', text: `Could not pause exploration: ${error.message}` })
    }
  }

  async function resumeExploration() {
    try {
      await ros.resumeExploration()
      setMappingMessage({ kind: 'success', text: 'Autonomous exploration resumed.' })
    } catch (error) {
      setMappingMessage({ kind: 'error', text: `Could not resume exploration: ${error.message}` })
    }
  }

  async function stopExploration() {
    try {
      await ros.stopExploration()
      setMappingMessage({ kind: 'success', text: 'Autonomous exploration stopped; SLAM remains active.' })
    } catch (error) {
      setMappingMessage({ kind: 'error', text: `Could not stop exploration: ${error.message}` })
    }
  }

  function startInitialPoseMode() {
    if (!loadedMap?.name || !mapForViewReady) {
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
      ros.publishInitialPose(initialPosePreview, mapForViewFrame || 'map')
      setMappingMessage({
        kind: 'success',
        text: `Published initial pose at x ${initialPosePreview.x.toFixed(3)}, y ${initialPosePreview.y.toFixed(3)} m in ${mapForViewFrame || 'map'}.`,
      })
      setInitialPoseMode(false)
      setInitialPosePreview(null)
    } catch (error) {
      setMappingMessage({ kind: 'error', text: error.message })
    }
  }

  function openCheckpointCreate(point) {
    if (!loadedMap?.name || mappingState !== 'completed' || editorMap) {
      setMappingMessage({
        kind: 'error',
        text: 'Load a saved map before creating obstacle checkpoints.',
      })
      return
    }
    setCheckpointMenu({
      mode: 'create',
      mapId: loadedMap.name,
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
    const mapId = loadedMap?.name || checkpointMenu.mapId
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
      saveCheckpoints(mapId, next)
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
    const mapId = loadedMap?.name || checkpointMenu.mapId
    try {
      saveCheckpoints(mapId, next)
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
      if (loadedMap?.name === deletedName) setCheckpoints([])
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
    setMapName(loadedMap?.name || selectedSavedMap || '')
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
    <div className="app-shell">
      <Sidebar activeSection={activeSection} onNavigate={setActiveSection} onSettings={openSettings} />
      <main className="main-shell">
        <TopBar connectionState={ros.status} activeSection={activeSection} onSettings={openSettings} />
        <div className="page-content">
          {activeSection === 'Dashboard' && (
            <>
              <PageHeading eyebrow="ROBOT OVERVIEW" title="Dashboard" description="Live system status from connected ROS 2 topics." />
              <div className="status-grid">
                <StatusCard label="ROS 2 bridge" value={ros.status === 'connected' ? 'Connected' : ros.status === 'connecting' ? 'Connecting' : 'Disconnected'} detail={ros.status === 'connected' ? url : ros.error || 'Waiting for rosbridge connection'} connected={ros.status === 'connected'} />
                <StatusCard label="LiDAR · /scan" value={lidarStatus} detail={ros.data.lidarStatus.frequencyHz > 0 ? `${ros.data.lidarStatus.frequencyHz.toFixed(1)} Hz scan rate` : ros.data.lidarStatus.status} connected={ros.data.lidarStatus.connected} />
                <StatusCard label="RGB camera" value={rgbStatus} detail={camera.rgb.encoding ? `${camera.rgb.width} × ${camera.rgb.height} · ${camera.rgb.encoding}` : 'Waiting for RGB image data'} connected={camera.rgb.connected} />
                <StatusCard label="Depth camera" value={depthStatus} detail={camera.depth.encoding ? `${camera.depth.width} × ${camera.depth.height} · ${camera.depth.encoding}` : 'Waiting for depth visualization data'} connected={camera.depth.connected} />
                <StatusCard label="SLAM map · /map" value={mapReady ? 'Available' : 'Map not available'} detail={mapReady ? `${map.info.width} × ${map.info.height} · ${map.info.resolution} m/cell` : 'Waiting for SLAM map data.'} connected={mapReady} />
                <StatusCard label="Robot" value={robotStatus} detail={robotConnected ? 'Position received from ROS 2' : 'Waiting for odometry / localization'} connected={robotConnected} />
                <StatusCard label="Navigation" value={ros.data.navigationStatus} detail={ros.data.destination} connected={Boolean(ros.data.goal)} />
                <StatusCard label="Table occupancy" value={occupancyAvailable ? 'Perception connected' : 'Occupancy information unavailable.'} detail={occupancyAvailable ? `${Object.keys(ros.data.tableOccupancy).length} table observations` : 'Waiting for camera and perception data'} connected={occupancyAvailable} />
              </div>
              <section className="panel-card perception-card">
                <h2>Customer and table perception</h2>
                {!occupancyAvailable ? (
                  <p className="sensor-empty">Occupancy information unavailable.</p>
                ) : (
                  <div className="perception-live-grid">
                    <div>
                      <h3>Table occupancy</h3>
                      {Object.keys(ros.data.tableOccupancy).length ? (
                        <div className="perception-table-list">
                          {Object.entries(ros.data.tableOccupancy).map(([id, observation]) => (
                            <div className="table-occupancy-row" key={id}>
                              <strong>{id}</strong><span className={`occupancy-badge occupancy-${observation.state.toLowerCase()}`}>{observation.state}</span>
                            </div>
                          ))}
                        </div>
                      ) : <p className="sensor-empty">No table occupancy observations received.</p>}
                    </div>
                    <div>
                      <h3>Tracked customers</h3>
                      {ros.data.perception.trackingConnected && ros.data.trackedPeople.length ? (
                        <div className="perception-table-list">
                          {ros.data.trackedPeople.map((person) => (
                            <div className="table-occupancy-row" key={person.id}>
                              <strong>{person.id}</strong><span>{person.tableId || person.interactionState || person.posture || 'Tracked'}</span>
                            </div>
                          ))}
                        </div>
                      ) : <p className="sensor-empty">{ros.data.perception.trackingConnected ? 'No people detected.' : 'Waiting for camera perception data.'}</p>}
                    </div>
                  </div>
                )}
              </section>
            </>
          )}

          {activeSection === 'Map' && (
            <>
              <PageHeading
                eyebrow="SLAM VISUALIZATION"
                title="Map"
                description={editorMap
                  ? `Editing a working copy of the real OccupancyGrid in ${mapForViewFrame}. The saved original is unchanged until you save.`
                  : mappingState === 'ready'
                  ? 'Start a fresh real SLAM mapping session. Starting resets the current SLAM pose graph; it does not move the robot.'
                  : mappingState === 'live'
                    ? `Live OccupancyGrid from SLAM Toolbox in ${mapForViewFrame}. Drive the robot to explore; SLAM updates the map.`
                    : `Completed floorplan from the real OccupancyGrid in ${mapForViewFrame}.`}
              />
              <div className="map-workflow-bar">
                <div className="map-workflow-actions">
                  {mappingState === 'live' ? (
                    <>
                      <button type="button" className="map-workflow-button map-workflow-secondary" onClick={pauseExploration} disabled={!rosConnected}>Pause Exploration</button>
                      <button type="button" className="map-workflow-button map-workflow-secondary" onClick={resumeExploration} disabled={!rosConnected}>Resume Exploration</button>
                      <button type="button" className="map-workflow-button map-workflow-secondary" onClick={stopExploration} disabled={!rosConnected}>Stop Exploration</button>
                      <button
                        type="button"
                        className="map-workflow-button map-workflow-finish"
                        onClick={finishMapping}
                        disabled={Boolean(mappingBusy) || !rosConnected}
                      >
                        {mappingBusy === 'finish' ? 'Finishing…' : 'Finish Mapping'}
                      </button>
                    </>
                  ) : !editorMap && (
                    <button
                      type="button"
                      className="map-workflow-button"
                      onClick={startMapping}
                      disabled={Boolean(mappingBusy) || !rosConnected}
                    >
                      {mappingBusy === 'start'
                        ? 'Starting…'
                        : mappingState === 'completed' ? 'Start New Mapping' : 'Start Mapping'}
                    </button>
                  )}
                  {mappingState === 'completed' && mapForViewReady && (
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
                          <button
                            type="button"
                            className="map-workflow-button map-workflow-secondary"
                            onClick={saveMap}
                            disabled={Boolean(mappingBusy) || !rosConnected}
                          >
                            {mappingBusy === 'save' ? 'Saving…' : 'Save Map'}
                          </button>
                          <button
                            type="button"
                            className="map-workflow-button map-workflow-secondary"
                            onClick={startEditingMap}
                            disabled={Boolean(mappingBusy)}
                          >
                            Edit Map
                          </button>
                        </>
                      ) : (
                        <>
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
                          {editSelection && (
                            <div className="map-editor-selection-actions">
                              <span>Selected region</span>
                              <button type="button" className="map-workflow-button map-workflow-secondary" onClick={() => applyEditSelection(0)}>Set floor</button>
                              <button type="button" className="map-workflow-button map-workflow-secondary" onClick={() => applyEditSelection(100)}>Add wall</button>
                              <button type="button" className="map-workflow-button map-workflow-secondary" onClick={() => applyEditSelection(-1)}>Erase</button>
                              <button type="button" className="map-workflow-button map-workflow-secondary" onClick={() => setEditSelection(null)}>Clear selection</button>
                            </div>
                          )}
                          <button type="button" className="map-workflow-button map-workflow-secondary" onClick={undoMapEdit} disabled={!undoStack.length}>Undo</button>
                          <button type="button" className="map-workflow-button map-workflow-secondary" onClick={redoMapEdit} disabled={!redoStack.length}>Redo</button>
                          <button type="button" className="map-workflow-button map-workflow-secondary" onClick={cancelMapEdit}>Cancel</button>
                          <button type="button" className="map-workflow-button" onClick={saveMapEdits} disabled={Boolean(mappingBusy) || !rosConnected}>
                            {mappingBusy === 'save' ? 'Saving…' : 'Save Edited Map'}
                          </button>
                        </>
                      )}
                    </>
                  )}
                  {!editorMap && mappingState !== 'live' && (
                    <section className="map-management-panel" aria-label="Saved maps">
                      <strong>Saved maps</strong>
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
                      <button
                        type="button"
                        className="map-workflow-button map-workflow-secondary"
                        onClick={loadSavedMap}
                        disabled={Boolean(mappingBusy) || !rosConnected || !selectedSavedMap}
                      >
                        {mappingBusy === 'load' ? 'Loading…' : 'Load'}
                      </button>
                      <button
                        type="button"
                        className="map-workflow-button map-workflow-secondary"
                        onClick={renameSavedMap}
                        disabled={Boolean(mappingBusy) || !rosConnected || !selectedSavedMap || !mapName.trim() || mapName.trim() === selectedSavedMap}
                      >
                        {mappingBusy === 'rename' ? 'Renaming…' : 'Rename'}
                      </button>
                      <button
                        type="button"
                        className="map-workflow-button map-workflow-secondary"
                        onClick={deleteSavedMap}
                        disabled={Boolean(mappingBusy) || !rosConnected || !selectedSavedMap}
                      >
                        {mappingBusy === 'delete' ? 'Deleting…' : 'Delete'}
                      </button>
                      <button
                        type="button"
                        className="map-workflow-button map-workflow-secondary"
                        onClick={refreshSavedMaps}
                        disabled={Boolean(mappingBusy) || !rosConnected}
                      >
                        Refresh
                      </button>
                      {loadedMap?.name && mapForViewReady && (
                        <button
                          type="button"
                          className="map-workflow-button"
                          onClick={initialPoseMode ? cancelInitialPose : startInitialPoseMode}
                          disabled={Boolean(mappingBusy) || !rosConnected || Boolean(editorMap)}
                        >
                          {initialPoseMode ? 'Cancel Initial Pose' : 'Set Robot Position'}
                        </button>
                      )}
                    </section>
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
                {mappingMessage && (
                  <p className={`map-workflow-message ${mappingMessage.kind}`} role="status" aria-live="polite">
                    {mappingMessage.text}
                  </p>
                )}
              </div>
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
              <div className={`visualization-layout mapping-workflow-layout ${mappingState !== 'ready' ? 'mapping-session-active' : ''}`}>
                <section className="map-column" aria-label="SLAM occupancy map">
                  <RobotMap
                    map={mapForView}
                    mapFrame={mapForViewFrame}
                    completedMapColor={completedMapColor}
                    onCompletedMapColorChange={updateCompletedMapColor}
                    robot={ros.data.robot}
                    path={[]}
                    goal={null}
                    scanPoints={ros.data.scanPoints}
                    localScanPoints={ros.data.localScanPoints}
                    localDetectedObjects={ros.data.localDetectedObjects}
                    localFrameId={ros.data.localFrameId}
                    localFrameIsRobot={ros.data.localFrameIsRobot}
                    scanOriginMap={ros.data.scanOriginMap}
                    scanInfo={ros.data.scanInfo}
                    detectedObjects={ros.data.detectedObjects}
                    sensorDetectedObjects={ros.data.sensorDetectedObjects}
                    detectionStatus={ros.data.detectionStatus}
                    rosConnected={ros.connected}
                    mapStatus={ros.data.mapStatus}
                    lidarStatus={ros.data.lidarStatus}
                    mappingMode
                    mappingState={mappingState}
                    editMode={Boolean(editorMap)}
                    editTool={editTool}
                    editSelection={editSelection}
                    onEditStroke={editMapStroke}
                    onEditRegion={setEditSelection}
                    trackedPeople={ros.data.trackedPeople}
                    onMousePosition={ros.setMousePosition}
                    mousePosition={ros.mousePosition}
                    initialPoseMode={initialPoseMode}
                    initialPosePreview={initialPosePreview}
                    onInitialPosePosition={(point) => setInitialPosePreview({ ...point, yaw: 0 })}
                    onInitialPoseHeading={(yaw) => setInitialPosePreview((current) => (
                      current ? { ...current, yaw } : current
                    ))}
                    checkpoints={checkpoints}
                    selectedCheckpointId={checkpointMenu?.checkpoint?.id || ''}
                    selectedObstaclePoint={checkpointMenu?.mode === 'create' ? checkpointMenu.point : null}
                    checkpointSelectionEnabled={Boolean(
                      loadedMap?.name
                      && mappingState === 'completed'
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
            </>
          )}

          {activeSection === 'Sensors' && (
            <>
              <PageHeading eyebrow="ROS SENSOR TOPICS" title="Sensors" description={`Orbbec Gemini 2 camera: ${cameraOverallStatus}. RGB stream: ${rgbStatus}. Depth stream: ${depthStatus}.`} />
              <div className="sensor-page-grid">
                <section className="panel-card sensor-detail-card">
                  <h2>LiDAR · /scan</h2>
                  <div className="sensor-live-state"><span className={`sensor-dot ${ros.data.lidarStatus.connected ? 'ok' : 'off'}`} />{lidarStatus}</div>
                  <dl className="detail-list">
                    <div><dt>Update frequency</dt><dd>{ros.data.lidarStatus.frequencyHz > 0 ? `${ros.data.lidarStatus.frequencyHz.toFixed(1)} Hz` : 'Unavailable'}</dd></div>
                    <div><dt>Measurements in latest scan</dt><dd>{ros.data.scanInfo?.measurementCount ?? 'Unavailable'}</dd></div>
                    <div><dt>Frame</dt><dd>{ros.data.scanInfo?.frameId || 'Unavailable'}</dd></div>
                    <div><dt>Angle range</dt><dd>{ros.data.scanInfo ? `${ros.data.scanInfo.angleMin.toFixed(3)} to ${ros.data.scanInfo.angleMax.toFixed(3)} rad` : 'Unavailable'}</dd></div>
                    <div><dt>Valid range</dt><dd>{ros.data.scanInfo ? `${ros.data.scanInfo.rangeMin} to ${ros.data.scanInfo.rangeMax} m` : 'Unavailable'}</dd></div>
                  </dl>
                  <LidarScanChart scan={ros.data.scanInfo} />
                </section>
                {[['RGB camera', camera.rgb, rgbStatus], ['Depth camera', camera.depth, depthStatus]].map(([label, image, status]) => (
                  <section className="panel-card sensor-detail-card" key={label}>
                    <h2>{label}</h2>
                    <div className="sensor-live-state"><span className={`sensor-dot ${image.connected ? 'ok' : 'off'}`} />{status}</div>
                    {image.connected ? (
                      <>
                        <dl className="detail-list">
                          <div><dt>Image size</dt><dd>{image.width} × {image.height}</dd></div>
                          <div><dt>Encoding</dt><dd>{image.encoding || 'Unavailable'}</dd></div>
                          <div><dt>Frame</dt><dd>{image.frameId || 'Unavailable'}</dd></div>
                          <div><dt>Last image</dt><dd>{image.receivedAt ? new Date(image.receivedAt).toLocaleTimeString() : 'Unavailable'}</dd></div>
                        </dl>
                        {label === 'RGB camera' && (
                          <>
                            <CameraImagePreview
                              image={image.frameMessage}
                            />
                          </>
                        )}
                        {label === 'Depth camera' && (
                          <DepthCameraPreview
                            image={image.frameMessage}
                            width={image.width}
                            height={image.height}
                            onMeasure={ros.measureDepthAtPixel}
                          />
                        )}
                      </>
                    ) : <p className="sensor-empty">{status === 'Disconnected' ? 'Camera disconnected.' : status === 'Connected · waiting for image' ? 'Waiting for image data.' : 'Waiting for camera connection.'}</p>}
                  </section>
                ))}
                <section className="panel-card sensor-detail-card">
                  <h2>Customer and occupancy perception</h2>
                  <p className="sensor-empty">{occupancyAvailable ? ros.data.perception.statusMessage || 'Perception system connected.' : 'Occupancy information unavailable.'}</p>
                </section>
              </div>
            </>
          )}

          {activeSection === 'Navigation' && (
            <>
              <PageHeading eyebrow="ROS 2 NAVIGATION" title="Navigation" description="Goal, planned path, and status are shown only when received from ROS 2." />
              <div className="visualization-layout navigation-layout">
                <section className="map-column" aria-label="Navigation map">
                  <RobotMap
                    map={map}
                    mapGeometry={mapGeometry}
                    robot={ros.data.robot}
                    path={ros.data.path}
                    goal={ros.data.goal}
                    goalLabel={ros.data.destination}
                    scanPoints={ros.data.scanPoints}
                    sensorScanPoints={ros.data.sensorScanPoints}
                    scanInfo={ros.data.scanInfo}
                    mapStatus={ros.data.mapStatus}
                    lidarStatus={ros.data.lidarStatus}
                    semanticMap={displaySemanticMap}
                    tableCandidates={tableCandidates}
                    annotationMode={false}
                    activeTool="select"
                  />
                </section>
                <aside className="navigation-details">
                  <section className="panel-card">
                    <h2>Navigation status</h2>
                    <StatusCard label="Nav2" value={ros.data.navigationStatus} detail={ros.data.navigationError || 'Navigation errors unavailable'} connected={Boolean(ros.data.goal)} />
                    {ros.data.navigationError && <p className="connection-error" role="status">{ros.data.navigationError}</p>}
                  </section>
                  <section className="panel-card">
                    <h2>Current goal</h2>
                    <p>{ros.data.goal ? ros.data.destination : 'Navigation data unavailable.'}</p>
                    {ros.data.goal && <p className="navigation-coordinates">X {ros.data.goal.x.toFixed(2)} m · Y {ros.data.goal.y.toFixed(2)} m</p>}
                  </section>
                  <section className="panel-card">
                    <h2>Planned path</h2>
                    <p>{ros.data.path.length ? `${ros.data.path.length} poses received from /plan` : 'Navigation data unavailable.'}</p>
                    {ros.data.distance !== null && <p className="navigation-coordinates">{ros.data.distance.toFixed(2)} m to goal</p>}
                  </section>
                  <section className="panel-card">
                    <h2>Robot position</h2>
                    <p>{ros.data.robot?.mapPose ? `${ros.data.robot.mapPose.x.toFixed(2)} m, ${ros.data.robot.mapPose.y.toFixed(2)} m` : 'Robot position unavailable.'}</p>
                  </section>
                </aside>
              </div>
            </>
          )}
          {activeSection === 'Robot Workflow Builder' && (
            <WorkflowBuilder
              semanticMap={semanticMap}
              checkpoints={checkpoints}
              mapId={loadedMap?.name || ''}
              initialSavedMapNames={savedMaps}
              listStoredMaps={ros.listStoredMaps}
              rosConnected={ros.connected}
            />
          )}
        </div>
      </main>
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
            <p className="dialog-help" id="ros-url-help">Connects the UI to rosbridge_suite. No sample data is displayed when ROS topics are unavailable.</p>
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
