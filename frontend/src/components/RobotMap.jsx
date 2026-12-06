import { useCallback, useEffect, useMemo, useRef, useState } from 'react'
import { createPortal } from 'react-dom'
import { Grid2X2, Minus, Plus, RotateCcw } from 'lucide-react'
import { quaternionToYaw } from '../utils/coordinateUtils.js'
import { drawLabel } from './map/drawingUtils.js'
import { inspectOccupancyCell, worldToGridCell } from './map/mapEditing.js'
import { drawLidarPoints } from './map/LidarLayer.js'
import {
  drawMapGeometry,
  drawOccupancyMap,
  DEFAULT_COMPLETED_MAP_COLOR,
  getOccupancyPalette,
  getObservedMapBounds,
} from './map/OccupancyLayer.js'
import {
  drawDetectedObjectFills,
  drawDetectedObjects,
  hitTestDetectedObject,
} from './map/DetectionLayer.js'
import TableTopView from './map/TableTopView.jsx'
import { getDetectionStatusPresentation } from './map/detectionStatus.js'
import {
  drawCheckpoints,
  drawInitialPosePreview,
  drawSelectedObstacle,
  drawNavigationGoal,
  drawPlannedPath,
  drawRobot,
  drawTrackedPeople,
} from './map/RobotLayer.js'
import { drawAnnotationSelection, drawSemanticMap } from './map/SemanticLayer.js'
import '../styles/map.css'

const COLORS = {
  background: '#292b2d',
  grid: '#72767955',
}

function getBounds(map) {
  const info = map?.info
  if (!info?.width || !info?.height || !(info.resolution > 0)) return null
  const resolution = info.resolution
  const width = info.width * resolution
  const height = info.height * resolution
  const origin = info?.origin?.position || { x: 0, y: 0 }
  const yaw = quaternionToYaw(info?.origin?.orientation)
  const rotate = (x, y) => ({
    x: origin.x + x * Math.cos(yaw) - y * Math.sin(yaw),
    y: origin.y + x * Math.sin(yaw) + y * Math.cos(yaw),
  })
  const corners = [rotate(0, 0), rotate(width, 0), rotate(0, height), rotate(width, height)]
  const xs = corners.map((corner) => corner.x)
  const ys = corners.map((corner) => corner.y)
  const x = Math.min(...xs)
  const y = Math.min(...ys)
  const maxX = Math.max(...xs)
  const maxY = Math.max(...ys)
  return {
    x, y, width: maxX - x, height: maxY - y,
    centerX: (x + maxX) / 2, centerY: (y + maxY) / 2,
    originX: origin.x, originY: origin.y, mapWidth: width, mapHeight: height, yaw,
  }
}

function drawCoordinateGrid(
  ctx,
  width,
  height,
  centerX,
  centerY,
  scale,
  spacing,
  panX,
  panY,
) {
  const horizontalRange = width / (2 * scale) + Math.abs(panX) / scale + spacing
  const verticalRange = height / (2 * scale) + Math.abs(panY) / scale + spacing
  const left = centerX - horizontalRange
  const right = centerX + horizontalRange
  const bottom = centerY - verticalRange
  const top = centerY + verticalRange
  const firstX = Math.floor(left / spacing) * spacing
  const firstY = Math.floor(bottom / spacing) * spacing

  ctx.save()
  ctx.strokeStyle = COLORS.grid
  ctx.lineWidth = 1 / scale
  ctx.beginPath()
  for (let x = firstX; x <= right; x += spacing) {
    ctx.moveTo(x, bottom)
    ctx.lineTo(x, top)
  }
  for (let y = firstY; y <= top; y += spacing) {
    ctx.moveTo(left, y)
    ctx.lineTo(right, y)
  }
  ctx.stroke()
  ctx.restore()

  ctx.save()
  ctx.strokeStyle = '#a4abad88'
  ctx.lineWidth = 1.5 / scale
  ctx.beginPath()
  ctx.moveTo(left, centerY)
  ctx.lineTo(right, centerY)
  ctx.moveTo(centerX, bottom)
  ctx.lineTo(centerX, top)
  ctx.stroke()
  ctx.restore()
  drawLabel(ctx, 'X', right - spacing / 2, centerY + spacing / 2, {
    color: '#bdc4c6',
    fontSize: Math.min(0.18, spacing * 0.45),
    weight: 700,
  })
  drawLabel(ctx, 'Y', centerX + spacing / 2, top - spacing / 2, {
    color: '#bdc4c6',
    fontSize: Math.min(0.18, spacing * 0.45),
    weight: 700,
  })
}

function drawLocalOrigin(ctx, x = 0, y = 0) {
  ctx.save()
  ctx.translate(x, y)
  ctx.strokeStyle = '#7bd7f2'
  ctx.fillStyle = '#7bd7f2'
  ctx.lineWidth = 0.025
  ctx.beginPath()
  ctx.arc(0, 0, 0.075, 0, Math.PI * 2)
  ctx.moveTo(-0.15, 0)
  ctx.lineTo(0.15, 0)
  ctx.moveTo(0, -0.15)
  ctx.lineTo(0, 0.15)
  ctx.stroke()
  ctx.fill()
  ctx.restore()
  drawLabel(ctx, 'LiDAR origin', 0, 0.24, {
    color: '#a4ddeb',
    fontSize: 0.12,
    weight: 700,
  })
}

function drawScaleIndicator(ctx, ratio, width, height, scale) {
  ctx.save()
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0)
  const left = 18
  const bottom = height - 23
  const length = Math.max(24, scale)
  ctx.strokeStyle = '#d1d7d8'
  ctx.fillStyle = '#c4ccce'
  ctx.lineWidth = 1
  ctx.beginPath()
  ctx.moveTo(left, bottom)
  ctx.lineTo(left + length, bottom)
  ctx.moveTo(left, bottom - 4)
  ctx.lineTo(left, bottom + 2)
  ctx.moveTo(left + length, bottom - 4)
  ctx.lineTo(left + length, bottom + 2)
  ctx.stroke()
  ctx.font = '10px ui-monospace, monospace'
  ctx.textAlign = 'left'
  ctx.textBaseline = 'bottom'
  ctx.fillText('1 m', left, bottom - 5)
  ctx.restore()
}

function formatDetectionMeasurement(value, estimated = false) {
  return Number.isFinite(value) ? `${estimated ? '~' : ''}${value.toFixed(2)} m` : '—'
}

export default function RobotMap({
  map, mapFrame = 'map', mapGeometry, robot, path, goal, goalLabel,
  scanPoints = [], localScanPoints = [], localDetectedObjects = [],
  localFrameId = '', localFrameIsRobot = false, scanOriginMap,
  scanInfo, detectedObjects = [],
  detectionStatus, rosConnected = false, mapStatus, lidarStatus,
  demoMode = false,
  mappingMode = false, mappingState = 'live', dottedBackground = false,
  controlsTarget = null,
  controlsLayout = 'panel',
  completedMapColor = DEFAULT_COMPLETED_MAP_COLOR,
  onCompletedMapColorChange = () => {},
  editMode = false, editTool = 'select', editSelection = null,
  onEditStroke = () => {}, onEditRegion = () => {},
  onMousePosition = () => {}, mousePosition, semanticMap, annotationMode, activeTool, onCreateAnnotation,
  selectedObject, onSelectObject, onObjectChange, onDeleteObject, trackedPeople = [],
  tableCandidates = [], selectedCandidateId, onSelectCandidate = () => {},
  initialPoseMode = false, initialPosePreview = null,
  onInitialPosePosition = () => {}, onInitialPoseHeading = () => {},
  checkpoints = [], selectedCheckpointId = '',
  checkpointSelectionEnabled = false, selectedObstaclePoint = null,
  onCreateCheckpoint = () => {}, onInvalidCheckpointSelection = () => {},
  onSelectCheckpoint = () => {},
}) {
  const canvasRef = useRef(null)
  const overlayCanvasRef = useRef(null)
  const dragRef = useRef(null)
  const longPressTimerRef = useRef(null)
  const checkpointPressRef = useRef(null)
  const lastDetectionRenderDiagnostic = useRef('')
  const autoFitMapFrame = useRef('')
  const userAdjustedView = useRef(false)
  const [dimensions, setDimensions] = useState({ width: 0, height: 0 })
  const [view, setView] = useState({ zoom: 1, panX: 0, panY: 0 })
  const [displayRange, setDisplayRange] = useState(3)
  const [gridSpacing, setGridSpacing] = useState(1)
  const [showGrid, setShowGrid] = useState(!mappingMode && !dottedBackground)
  const [showOccupancy, setShowOccupancy] = useState(true)
  const [showScan, setShowScan] = useState(!mappingMode)
  const [showCandidates, setShowCandidates] = useState(true)
  const [selectedDetectionId, setSelectedDetectionId] = useState(null)
  const [editorDrag, setEditorDrag] = useState(null)
  const bounds = useMemo(() => getBounds(map), [map])
  const mapReady = Boolean(bounds)
  const observedBounds = useMemo(
    () => mappingMode ? getObservedMapBounds(map) : null,
    [map, mappingMode],
  )
  const mapIsVisible = !mappingMode || mappingState === 'live' || mappingState === 'completed'
  const occupancyPresentation = mappingMode
    ? mappingState === 'completed' ? 'completed' : 'live'
    : 'classic'

  useEffect(() => () => {
    window.clearTimeout(longPressTimerRef.current)
  }, [])
  const occupancyPalette = useMemo(
    () => getOccupancyPalette(occupancyPresentation, completedMapColor),
    [completedMapColor, occupancyPresentation],
  )
  const showScanLayer = showScan && (!mappingMode || mappingState === 'live')
  const viewCenterX = mapReady
    ? mappingState === 'completed' && observedBounds
      ? observedBounds.centerX
      : robot?.mapPose?.x ?? scanOriginMap?.x ?? bounds.centerX
    : 0
  const viewCenterY = mapReady
    ? mappingState === 'completed' && observedBounds
      ? observedBounds.centerY
      : robot?.mapPose?.y ?? scanOriginMap?.y ?? bounds.centerY
    : 0
  const mapExtentRange = useMemo(() => {
    const segments = mapGeometry?.environmentBoundary || []
    const fitBounds = mappingMode ? observedBounds : null
    const corners = fitBounds || bounds
      ? [
        { x: (fitBounds || bounds).x, y: (fitBounds || bounds).y },
        { x: (fitBounds || bounds).x + (fitBounds || bounds).width, y: (fitBounds || bounds).y },
        { x: (fitBounds || bounds).x, y: (fitBounds || bounds).y + (fitBounds || bounds).height },
        { x: (fitBounds || bounds).x + (fitBounds || bounds).width, y: (fitBounds || bounds).y + (fitBounds || bounds).height },
      ]
      : []
    const points = !mappingMode && segments.length
      ? segments.flatMap(([start, end]) => [start, end])
      : corners
    let range = 2
    for (const point of points) {
      range = Math.max(
        range,
        Math.abs(point.x - viewCenterX),
        Math.abs(point.y - viewCenterY),
      )
    }
    return Math.max(2, Math.ceil(range * 1.12))
  }, [bounds, mapGeometry, mappingMode, observedBounds, viewCenterX, viewCenterY])
  const scale = dimensions.width && dimensions.height
    ? Math.min(
      (dimensions.width - 56) / (displayRange * 2),
      (dimensions.height - 56) / (displayRange * 2),
    ) * view.zoom
    : 1
  const visibleDetections = mapReady ? detectedObjects : localDetectedObjects
  const renderDetections = useMemo(
    () => visibleDetections.map((detection) => {
      const distanceMeters = mapReady && robot?.mapPose
        ? Math.hypot(detection.x - robot.mapPose.x, detection.y - robot.mapPose.y)
        : !mapReady && localFrameIsRobot
          ? Math.hypot(detection.x, detection.y)
          : null
      return { ...detection, distanceMeters }
    }),
    [localFrameIsRobot, mapReady, robot, visibleDetections],
  )
  useEffect(() => {
    if (!detectionStatus?.topicConnected) return
    const received = detectionStatus.receivedObjectCount || 0
    const rendered = renderDetections.length
    const waitingForTransform = Boolean(detectionStatus.waitingForTransform)
    const signature = `${received}:${rendered}:${waitingForTransform}`
    if (lastDetectionRenderDiagnostic.current === signature) return
    lastDetectionRenderDiagnostic.current = signature
    console.info('[Pengro Map] detection objects rendered', {
      received,
      rendered,
      waitingForTransform,
    })
  }, [
    detectionStatus?.receivedObjectCount,
    detectionStatus?.topicConnected,
    detectionStatus?.waitingForTransform,
    renderDetections.length,
  ])
  const detectionPresentation = getDetectionStatusPresentation({
    bridgeConnected: rosConnected,
    detectionStatus,
    detections: renderDetections,
    mapReady,
    sensorFrame: localFrameId || scanInfo?.frameId || detectionStatus?.sourceFrame,
  })
  const detectionCount = detectionStatus?.topicConnected
    ? detectionStatus.receivedObjectCount || 0
    : 0
  const possibleTableCount = detectionStatus?.topicConnected
    ? detectionStatus.possibleTableCount || 0
    : 0
  const selectedDetection = renderDetections.find(
    (detection) => detection.id === selectedDetectionId,
  )
  const frameLabel = mappingMode
    ? mappingState === 'ready'
      ? 'SLAM · READY TO START'
      : `${mappingState.toUpperCase()} · ${mapFrame}`
    : mapReady
    ? `MAP · ${mapFrame}${robot?.mapPose ? '' : ' · ROBOT POSE UNAVAILABLE'}`
    : localFrameIsRobot
      ? `LOCAL ROBOT VIEW · ${localFrameId}`
      : `LOCAL LIDAR VIEW · ${localFrameId || 'WAITING FOR SCAN'}`
  const viewFrameKey = mappingMode ? `${mappingState}:${mapFrame}` : mapFrame
  const labelReferencePoint = useMemo(
    () => mapReady ? robot?.mapPose || scanOriginMap || null : { x: 0, y: 0 },
    [mapReady, robot?.mapPose, scanOriginMap],
  )

  useEffect(() => {
    if (!mapReady || !dimensions.width || !dimensions.height) return
    if (autoFitMapFrame.current !== viewFrameKey) {
      autoFitMapFrame.current = viewFrameKey
      userAdjustedView.current = false
      setView({ zoom: 1, panX: 0, panY: 0 })
      setDisplayRange(mapExtentRange)
    } else if (!userAdjustedView.current) {
      setDisplayRange(mapExtentRange)
    }
  }, [
    dimensions.height,
    dimensions.width,
    mapExtentRange,
    mapReady,
    viewFrameKey,
  ])

  const screenToWorld = useCallback((event) => {
    const rect = canvasRef.current.getBoundingClientRect()
    return {
      x: viewCenterX + (event.clientX - rect.left - dimensions.width / 2 - view.panX) / scale,
      y: viewCenterY - (event.clientY - rect.top - dimensions.height / 2 - view.panY) / scale,
    }
  }, [dimensions.height, dimensions.width, scale, view.panX, view.panY, viewCenterX, viewCenterY])

  useEffect(() => {
    const canvas = canvasRef.current
    const overlayCanvas = overlayCanvasRef.current
    if (!canvas || !overlayCanvas) return undefined
    const observer = new ResizeObserver(([entry]) => {
      const { width, height } = entry.contentRect
      setDimensions({ width, height })
      const ratio = window.devicePixelRatio || 1
      for (const target of [canvas, overlayCanvas]) {
        target.width = Math.round(width * ratio)
        target.height = Math.round(height * ratio)
      }
    })
    observer.observe(canvas)
    return () => observer.disconnect()
  }, [])

  useEffect(() => {
    const canvas = canvasRef.current
    if (!canvas || !dimensions.width || !dimensions.height) return
    const ratio = window.devicePixelRatio || 1
    const ctx = canvas.getContext('2d')
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0)
    ctx.clearRect(0, 0, dimensions.width, dimensions.height)
    ctx.fillStyle = mappingMode || dottedBackground
      ? '#111827'
      : occupancyPresentation === 'completed'
        && completedMapColor.toLowerCase() !== DEFAULT_COMPLETED_MAP_COLOR
        ? COLORS.background
        : occupancyPalette.unknown || COLORS.background
    ctx.fillRect(0, 0, dimensions.width, dimensions.height)
    if (mappingMode || dottedBackground) {
      const dotTile = document.createElement('canvas')
      dotTile.width = 20
      dotTile.height = 20
      const dotContext = dotTile.getContext('2d')
      if (dotContext) {
        dotContext.fillStyle = '#334155'
        dotContext.beginPath()
        dotContext.arc(0.8, 0.8, 0.8, 0, Math.PI * 2)
        dotContext.fill()
        const dotPattern = ctx.createPattern(dotTile, 'repeat')
        if (dotPattern) {
          ctx.fillStyle = dotPattern
          ctx.fillRect(0, 0, dimensions.width, dimensions.height)
        }
      }
    }
    ctx.save()
    ctx.translate(dimensions.width / 2 + view.panX, dimensions.height / 2 + view.panY)
    ctx.scale(scale, -scale)
    ctx.translate(-viewCenterX, -viewCenterY)

    if (mapReady && mapIsVisible && showOccupancy) {
      drawOccupancyMap(ctx, map, occupancyPresentation, completedMapColor)
      if (!mappingMode) drawMapGeometry(ctx, mapGeometry)
    }
    if (showGrid) {
      drawCoordinateGrid(
        ctx,
        dimensions.width,
        dimensions.height,
        viewCenterX,
        viewCenterY,
        scale,
        gridSpacing,
        view.panX,
        view.panY,
      )
    }

    if (mapReady && !mappingMode) {
      drawSemanticMap(ctx, semanticMap, { selectedObject })
      if (annotationMode && selectedObject) {
        const selected = selectedObject.type === 'table'
          ? semanticMap.tables.find(({ id }) => id === selectedObject.id)
          : selectedObject.type === 'chair'
            ? semanticMap.chairs.find(({ id }) => id === selectedObject.id)
            : semanticMap.areas.find(({ id }) => id === selectedObject.id)
        if (selected) drawAnnotationSelection(ctx, selected)
      }
      if (path?.length) drawPlannedPath(ctx, path)
    }
    if (!mappingMode) drawDetectedObjectFills(ctx, renderDetections)
    ctx.restore()
    drawScaleIndicator(ctx, ratio, dimensions.width, dimensions.height, scale)
  }, [
    annotationMode,
    dimensions,
    completedMapColor,
    gridSpacing,
    map,
    mapGeometry,
    mapIsVisible,
    mapReady,
    mappingMode,
    mappingState,
    dottedBackground,
    occupancyPalette,
    occupancyPresentation,
    path,
    renderDetections,
    scale,
    selectedCandidateId,
    selectedObject,
    semanticMap,
    showCandidates,
    showGrid,
    showOccupancy,
    tableCandidates,
    view,
    viewCenterX,
    viewCenterY,
  ])

  useEffect(() => {
    const canvas = overlayCanvasRef.current
    if (!canvas || !dimensions.width || !dimensions.height) return
    const ratio = window.devicePixelRatio || 1
    const ctx = canvas.getContext('2d')
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0)
    ctx.clearRect(0, 0, dimensions.width, dimensions.height)
    ctx.save()
    ctx.translate(dimensions.width / 2 + view.panX, dimensions.height / 2 + view.panY)
    ctx.scale(scale, -scale)
    ctx.translate(-viewCenterX, -viewCenterY)

    if (showScanLayer) drawLidarPoints(ctx, mapReady ? scanPoints : localScanPoints)
    if (!mappingMode) {
      drawDetectedObjects(ctx, renderDetections, selectedDetectionId, {
        pixelScale: scale,
        referencePoint: labelReferencePoint,
      })
    }
    if (mapReady && mappingMode && mappingState === 'live') {
      if (robot?.mapPose) drawRobot(ctx, robot.mapPose)
      else if (scanOriginMap) drawLocalOrigin(ctx, scanOriginMap.x, scanOriginMap.y)
    } else if (mapReady && !mappingMode) {
      drawTrackedPeople(ctx, trackedPeople)
      drawNavigationGoal(ctx, goal, goalLabel)
      if (robot?.mapPose) drawRobot(ctx, robot.mapPose)
      else if (scanOriginMap) drawLocalOrigin(ctx, scanOriginMap.x, scanOriginMap.y)
    } else if (!mappingMode && localFrameIsRobot && scanInfo) {
      drawRobot(ctx, { x: 0, y: 0, yaw: 0 }, 'Robot')
    } else if (!mappingMode && scanInfo) {
      drawLocalOrigin(ctx)
    }

    if (mappingMode && editMode && mapReady) {
      ctx.save()
      ctx.translate(map.info.origin.position.x, map.info.origin.position.y)
      ctx.rotate(quaternionToYaw(map.info.origin.orientation))
      const { resolution } = map.info
      const drawRegion = (region, fillStyle) => {
        const x = region.minX * resolution
        const y = region.minY * resolution
        const width = (region.maxX - region.minX + 1) * resolution
        const height = (region.maxY - region.minY + 1) * resolution
        ctx.fillStyle = fillStyle
        ctx.strokeStyle = '#42bda0'
        ctx.lineWidth = Math.max(resolution * 0.08, 0.008)
        ctx.fillRect(x, y, width, height)
        ctx.strokeRect(x, y, width, height)
      }
      if (editSelection) drawRegion(editSelection, 'rgba(86, 190, 161, 0.22)')
      if (editorDrag?.mode === 'select-region') {
        drawRegion({
          minX: Math.min(editorDrag.start.x, editorDrag.end.x),
          maxX: Math.max(editorDrag.start.x, editorDrag.end.x),
          minY: Math.min(editorDrag.start.y, editorDrag.end.y),
          maxY: Math.max(editorDrag.start.y, editorDrag.end.y),
        }, 'rgba(86, 190, 161, 0.18)')
      } else if (editorDrag?.mode === 'edit-stroke') {
        ctx.strokeStyle = editTool === 'wall' ? '#1c2730' : editTool === 'floor' ? '#4eb99a' : '#a9b5b8'
        ctx.lineWidth = resolution
        ctx.lineCap = 'round'
        ctx.beginPath()
        ctx.moveTo((editorDrag.start.x + 0.5) * resolution, (editorDrag.start.y + 0.5) * resolution)
        ctx.lineTo((editorDrag.end.x + 0.5) * resolution, (editorDrag.end.y + 0.5) * resolution)
        ctx.stroke()
      }
      ctx.restore()
    }

    if (mapReady) {
      drawCheckpoints(ctx, checkpoints, selectedCheckpointId)
      if (initialPosePreview) drawInitialPosePreview(ctx, initialPosePreview)
      if (selectedObstaclePoint) {
        drawSelectedObstacle(ctx, selectedObstaclePoint, map.info.resolution)
      }
    }

    ctx.restore()
    drawScaleIndicator(ctx, ratio, dimensions.width, dimensions.height, scale)
  }, [
    dimensions,
    checkpoints,
    initialPosePreview,
    selectedObstaclePoint,
    editMode,
    editSelection,
    editTool,
    editorDrag,
    goal,
    goalLabel,
    labelReferencePoint,
    localFrameIsRobot,
    localScanPoints,
    map,
    mapReady,
    mappingMode,
    mappingState,
    renderDetections,
    robot,
    scale,
    scanInfo,
    scanOriginMap,
    scanPoints,
    selectedDetectionId,
    selectedCheckpointId,
    showScanLayer,
    trackedPeople,
    view.panX,
    view.panY,
    viewCenterX,
    viewCenterY,
  ])

  const cursorPosition = useCallback((event) => {
    onMousePosition(screenToWorld(event))
  }, [onMousePosition, screenToWorld])

  const findAnnotation = (point) => {
    const distance = 0.22
    for (const chair of [...semanticMap.chairs].reverse()) {
      const dx = point.x - chair.x
      const dy = point.y - chair.y
      const localX = dx * Math.cos(chair.yaw || 0) + dy * Math.sin(chair.yaw || 0)
      const localY = -dx * Math.sin(chair.yaw || 0) + dy * Math.cos(chair.yaw || 0)
      if (Math.abs(localX) <= (chair.width || 0.3) / 2 + 0.1
        && Math.abs(localY) <= (chair.length || 0.3) / 2 + 0.1) {
        return { type: 'chair', id: chair.id }
      }
    }
    for (const table of [...semanticMap.tables].reverse()) {
      const dx = point.x - table.x
      const dy = point.y - table.y
      const localX = dx * Math.cos(table.yaw || 0) + dy * Math.sin(table.yaw || 0)
      const localY = -dx * Math.sin(table.yaw || 0) + dy * Math.cos(table.yaw || 0)
      if (Math.abs(localX) <= table.width / 2 + distance && Math.abs(localY) <= table.length / 2 + distance) {
        return { type: 'table', id: table.id }
      }
    }
    for (const area of [...semanticMap.areas].reverse()) {
      if (area.kind === 'marker') {
        if (Math.hypot(point.x - area.x, point.y - area.y) <= 0.35) return { type: 'area', id: area.id }
        continue
      }
      const dx = point.x - area.x
      const dy = point.y - area.y
      const localX = dx * Math.cos(area.yaw || 0) + dy * Math.sin(area.yaw || 0)
      const localY = -dx * Math.sin(area.yaw || 0) + dy * Math.cos(area.yaw || 0)
      if (Math.abs(localX) <= area.width / 2 && Math.abs(localY) <= area.length / 2) {
        return { type: 'area', id: area.id }
      }
    }
    return null
  }

  const findTableCandidate = (point) => {
    for (const candidate of [...tableCandidates].reverse()) {
      const dx = point.x - candidate.x
      const dy = point.y - candidate.y
      const localX = dx * Math.cos(candidate.yaw) + dy * Math.sin(candidate.yaw)
      const localY = -dx * Math.sin(candidate.yaw) + dy * Math.cos(candidate.yaw)
      if (Math.abs(localX) <= candidate.width / 2 && Math.abs(localY) <= candidate.length / 2) {
        return candidate
      }
    }
    return null
  }

  const handlePointerDown = (event) => {
    const point = screenToWorld(event)
    cursorPosition(event)
    event.currentTarget.focus()
    event.currentTarget.setPointerCapture(event.pointerId)

    if (initialPoseMode && mapReady) {
      if (initialPosePreview) {
        onInitialPoseHeading(Math.atan2(
          point.y - initialPosePreview.y,
          point.x - initialPosePreview.x,
        ))
      } else {
        onInitialPosePosition(point)
      }
      dragRef.current = { mode: 'initial-pose', pointerId: event.pointerId }
      return
    }

    if (mapReady && checkpoints.length) {
      const hit = [...checkpoints].reverse().find((checkpoint) =>
        Math.hypot(point.x - checkpoint.x, point.y - checkpoint.y) <= 0.28)
      if (hit) {
        onSelectCheckpoint(hit)
        dragRef.current = { mode: 'checkpoint', pointerId: event.pointerId }
        return
      }
    }

    if (mapReady && checkpointSelectionEnabled && !editMode) {
      window.clearTimeout(longPressTimerRef.current)
      checkpointPressRef.current = {
        pointerId: event.pointerId,
        clientX: event.clientX,
        clientY: event.clientY,
        point,
        longPressed: false,
      }
      longPressTimerRef.current = window.setTimeout(() => {
        const press = checkpointPressRef.current
        if (press?.pointerId !== event.pointerId) return
        press.longPressed = true
        dragRef.current = { mode: 'checkpoint-selection', pointerId: event.pointerId }
        const selection = inspectOccupancyCell(map, press.point)
        if (selection.kind === 'occupied') onCreateCheckpoint(selection.point)
        else onInvalidCheckpointSelection(selection.kind)
      }, 550)
    }

    if (mappingMode && editMode && mapReady) {
      if (editTool === 'pan') {
        dragRef.current = {
          mode: 'pan',
          x: event.clientX,
          y: event.clientY,
          panX: view.panX,
          panY: view.panY,
          pointerId: event.pointerId,
        }
        return
      }
      const cell = worldToGridCell(map, point)
      if (!cell) return
      dragRef.current = {
        mode: editTool === 'select' ? 'select-region' : 'edit-stroke',
        start: cell,
        end: cell,
        pointerId: event.pointerId,
      }
      setEditorDrag(dragRef.current)
      return
    }

    if (!mappingMode) {
      const detection = hitTestDetectedObject(
        point,
        renderDetections,
        8 / scale,
      )
      if (detection) {
        setSelectedDetectionId(detection.id)
        return
      }
      setSelectedDetectionId(null)
    }

    if (annotationMode && mapReady && !mappingMode) {
      const selected = selectedObject
        ? selectedObject.type === 'table'
          ? semanticMap.tables.find(({ id }) => id === selectedObject.id)
          : selectedObject.type === 'chair'
            ? semanticMap.chairs.find(({ id }) => id === selectedObject.id)
            : semanticMap.areas.find(({ id }) => id === selectedObject.id)
        : null
      if (selected && selected.kind !== 'marker') {
        const dx = point.x - selected.x
        const dy = point.y - selected.y
        const localX = dx * Math.cos(selected.yaw || 0) + dy * Math.sin(selected.yaw || 0)
        const localY = -dx * Math.sin(selected.yaw || 0) + dy * Math.cos(selected.yaw || 0)
        if (Math.hypot(localX, localY + selected.length / 2 + 0.3) < 0.16) {
          dragRef.current = { mode: 'rotate', start: point, initial: selected, pointerId: event.pointerId }
          return
        }
        if (Math.abs(localX - selected.width / 2) < 0.16 && Math.abs(localY + selected.length / 2) < 0.16) {
          dragRef.current = { mode: 'resize', start: point, initial: selected, pointerId: event.pointerId }
          return
        }
      }
      if (activeTool !== 'select') {
        dragRef.current = { mode: activeTool === 'chair' || ['entrance', 'exit', 'charging'].includes(activeTool) ? 'place-point' : 'place-rect', start: point, pointerId: event.pointerId }
        if (dragRef.current.mode === 'place-point') {
          onCreateAnnotation(activeTool, { x: point.x, y: point.y, width: 0.4, length: 0.4 })
          dragRef.current = { mode: 'placed', pointerId: event.pointerId }
        }
        return
      }
      const candidate = !mappingMode && showCandidates ? findTableCandidate(point) : null
      if (candidate) {
        onSelectCandidate(candidate.id)
        return
      }
      const hit = findAnnotation(point)
      onSelectObject(hit)
      if (hit) {
        const object = hit.type === 'table'
          ? semanticMap.tables.find(({ id }) => id === hit.id)
          : hit.type === 'chair'
            ? semanticMap.chairs.find(({ id }) => id === hit.id)
            : semanticMap.areas.find(({ id }) => id === hit.id)
        dragRef.current = { mode: 'move', start: point, initial: object, reference: hit, pointerId: event.pointerId }
        return
      }
    }

    dragRef.current = { mode: 'pan', x: event.clientX, y: event.clientY, panX: view.panX, panY: view.panY, pointerId: event.pointerId }
  }

  const handlePointerMove = (event) => {
    cursorPosition(event)
    const checkpointPress = checkpointPressRef.current
    if (checkpointPress?.pointerId === event.pointerId
      && Math.hypot(
        event.clientX - checkpointPress.clientX,
        event.clientY - checkpointPress.clientY,
      ) > 8) {
      window.clearTimeout(longPressTimerRef.current)
      checkpointPressRef.current = null
    }
    const drag = dragRef.current
    if (!drag || drag.pointerId !== event.pointerId) return
    const point = screenToWorld(event)
    if (drag.mode === 'initial-pose' && initialPosePreview) {
      onInitialPoseHeading(Math.atan2(
        point.y - initialPosePreview.y,
        point.x - initialPosePreview.x,
      ))
    } else if (drag.mode === 'select-region' || drag.mode === 'edit-stroke') {
      const cell = worldToGridCell(map, point)
      if (cell) {
        const nextDrag = { ...drag, end: cell }
        dragRef.current = nextDrag
        setEditorDrag(nextDrag)
      }
    } else if (drag.mode === 'pan') {
      userAdjustedView.current = true
      setView((current) => ({
        ...current,
        panX: drag.panX + event.clientX - drag.x,
        panY: drag.panY + event.clientY - drag.y,
      }))
    } else if (drag.mode === 'place-rect') {
      dragRef.current = { ...drag, current: point }
    } else if (drag.mode === 'move') {
      onObjectChange(drag.reference, { x: drag.initial.x + point.x - drag.start.x, y: drag.initial.y + point.y - drag.start.y })
    } else if (drag.mode === 'resize') {
      const dx = point.x - drag.initial.x
      const dy = point.y - drag.initial.y
      const localX = dx * Math.cos(drag.initial.yaw || 0) + dy * Math.sin(drag.initial.yaw || 0)
      const localY = -dx * Math.sin(drag.initial.yaw || 0) + dy * Math.cos(drag.initial.yaw || 0)
      onObjectChange(selectedObject, {
        width: Math.max(0.35, Math.abs(localX) * 2),
        length: Math.max(0.35, Math.abs(localY) * 2),
      })
    } else if (drag.mode === 'rotate') {
      onObjectChange(selectedObject, { yaw: Math.atan2(point.y - drag.initial.y, point.x - drag.initial.x) + Math.PI / 2 })
    }
  }

  const handlePointerUp = (event) => {
    window.clearTimeout(longPressTimerRef.current)
    const checkpointPress = checkpointPressRef.current
    checkpointPressRef.current = null
    if (checkpointPress?.pointerId === event.pointerId && !checkpointPress.longPressed
      && Math.hypot(
        event.clientX - checkpointPress.clientX,
        event.clientY - checkpointPress.clientY,
      ) <= 8) {
      const selection = inspectOccupancyCell(map, checkpointPress.point)
      if (selection.kind === 'occupied') onCreateCheckpoint(selection.point)
      else onInvalidCheckpointSelection(selection.kind)
    }
    const drag = dragRef.current
    if (drag?.pointerId !== event.pointerId) return
    if (drag.mode === 'select-region') {
      onEditRegion({
        minX: Math.min(drag.start.x, drag.end.x),
        maxX: Math.max(drag.start.x, drag.end.x),
        minY: Math.min(drag.start.y, drag.end.y),
        maxY: Math.max(drag.start.y, drag.end.y),
      })
    } else if (drag.mode === 'edit-stroke') {
      onEditStroke(drag.start, drag.end, editTool)
    } else if (drag.mode === 'place-rect') {
      const end = drag.current || screenToWorld(event)
      const width = Math.max(0.35, Math.abs(end.x - drag.start.x))
      const length = Math.max(0.35, Math.abs(end.y - drag.start.y))
      onCreateAnnotation(activeTool, {
        x: (end.x + drag.start.x) / 2,
        y: (end.y + drag.start.y) / 2,
        width,
        length,
      })
    }
    dragRef.current = null
    setEditorDrag(null)
  }

  const changeZoom = (factor) => {
    userAdjustedView.current = true
    setView((current) => ({ ...current, zoom: Math.min(4, Math.max(0.5, current.zoom * factor)) }))
  }
  const handleWheel = useCallback((event) => {
    event.preventDefault()
    userAdjustedView.current = true
    setView((current) => ({
      ...current,
      zoom: Math.min(4, Math.max(0.5, current.zoom * (event.deltaY < 0 ? 1.12 : 0.89))),
    }))
  }, [])
  const reset = () => {
    userAdjustedView.current = false
    setView({ zoom: 1, panX: 0, panY: 0 })
    if (mapReady) setDisplayRange(mapExtentRange)
  }

  useEffect(() => {
    const canvas = canvasRef.current
    if (!canvas) return undefined
    canvas.addEventListener('wheel', handleWheel, { passive: false })
    return () => canvas.removeEventListener('wheel', handleWheel)
  }, [handleWheel])

  const mapControls = (
    <div className={`map-tools${controlsTarget ? ' map-tools-panel' : ''}${controlsLayout === 'horizontal' ? ' map-tools-horizontal' : ''}`} aria-label="Visualization controls">
      <button
        type="button"
        className={`map-tool map-grid-toggle ${showGrid ? 'selected' : ''}`}
        aria-label={controlsLayout === 'horizontal' ? 'Show Grid' : controlsTarget ? 'Show Grid' : 'Toggle coordinate grid'}
        aria-pressed={controlsLayout === 'horizontal' || controlsTarget ? undefined : showGrid}
        role={controlsLayout === 'horizontal' || controlsTarget ? 'switch' : undefined}
        aria-checked={controlsLayout === 'horizontal' || controlsTarget ? showGrid : undefined}
        title={controlsLayout === 'horizontal' || controlsTarget ? 'Show Grid' : 'Toggle coordinate grid'}
        onClick={() => setShowGrid((value) => !value)}
      >
        <Grid2X2 size={16} />
        <span>{controlsLayout === 'horizontal' || controlsTarget ? 'Show Grid' : 'Show grid'}</span>
        {(controlsLayout === 'horizontal' || controlsTarget) && <span className="map-toggle-track" aria-hidden="true"><span /></span>}
      </button>
      {mapReady && !mappingMode && (
        <>
          <button
            type="button"
            className={`map-tool map-tool-label${controlsLayout === 'horizontal' ? ' navigation-map-toggle' : ''} ${showOccupancy ? 'selected' : ''}`}
            aria-pressed={controlsLayout === 'horizontal' ? undefined : showOccupancy}
            role={controlsLayout === 'horizontal' ? 'switch' : undefined}
            aria-checked={controlsLayout === 'horizontal' ? showOccupancy : undefined}
            onClick={() => setShowOccupancy((value) => !value)}
          >
            <span>SLAM</span>
            {controlsLayout === 'horizontal' && <span className="map-toggle-track" aria-hidden="true"><span /></span>}
          </button>
          <button
            type="button"
            className={`map-tool map-tool-label${controlsLayout === 'horizontal' ? ' navigation-map-toggle' : ''} ${showCandidates ? 'selected' : ''}`}
            aria-pressed={controlsLayout === 'horizontal' ? undefined : showCandidates}
            role={controlsLayout === 'horizontal' ? 'switch' : undefined}
            aria-checked={controlsLayout === 'horizontal' ? showCandidates : undefined}
            onClick={() => setShowCandidates((value) => !value)}
          >
            <span>Candidates</span>
            {controlsLayout === 'horizontal' && <span className="map-toggle-track" aria-hidden="true"><span /></span>}
          </button>
        </>
      )}
      {mappingMode && mappingState === 'live' && (
        <button
          type="button"
          className={`map-tool map-tool-label ${showScan ? 'selected' : ''}`}
          aria-pressed={showScan}
          onClick={() => setShowScan((value) => !value)}
        >
          SCAN
        </button>
      )}
      {mappingMode && mappingState === 'completed' && mapReady && (
        <label className="map-color-control" title={`Map color ${completedMapColor}`}>
          <span className="map-control-label">{controlsTarget ? 'Map Color' : 'MAP COLOR'}</span>
          <span className="map-color-value">
            <input
              type="color"
              value={completedMapColor}
              aria-label="Completed map color"
              onChange={(event) => onCompletedMapColorChange(event.target.value)}
            />
            <span>{completedMapColor.toUpperCase()}</span>
          </span>
        </label>
      )}
      <span className="map-tool-divider" />
      <div className="map-zoom-controls" aria-label="Map zoom controls">
        <button type="button" className="map-tool" aria-label="Zoom out" title="Zoom out" onClick={() => changeZoom(0.82)}><Minus size={controlsTarget ? 18 : 15} /></button>
        <button type="button" className="map-tool" aria-label="Zoom in" title="Zoom in" onClick={() => changeZoom(1.22)}><Plus size={controlsTarget ? 18 : 15} /></button>
        <button type="button" className="map-tool" aria-label="Reset view" title="Reset view" onClick={reset}><RotateCcw size={controlsTarget ? 18 : 14} /></button>
      </div>
      <label className="map-range-control">
        {controlsTarget ? (
          <span className="map-range-heading">
            <span>Range</span>
            <span>±{displayRange} m</span>
          </span>
        ) : `RANGE ±${displayRange} m`}
        <input
          type="range"
          min="2"
          step="1"
          value={displayRange}
          aria-label="Visualization range in metres"
          max={Math.max(20, mapExtentRange)}
          onChange={(event) => {
            userAdjustedView.current = true
            setDisplayRange(Number(event.target.value))
          }}
        />
      </label>
      <label className="map-grid-control">
        <span className="map-control-label">{controlsTarget ? 'Grid Size' : 'GRID'}</span>
        <select
          value={gridSpacing}
          aria-label="Grid spacing in metres"
          onChange={(event) => setGridSpacing(Number(event.target.value))}
        >
          <option value="0.5">0.5 m</option>
          <option value="1">1 m</option>
          <option value="2">2 m</option>
        </select>
      </label>
    </div>
  )

  return (
    <div className={`map-card ${mappingMode ? 'map-workflow-canvas' : ''}`}>
      <canvas
        ref={canvasRef}
        className="map-canvas"
        aria-label={mapReady ? 'Top-view ROS 2 map visualization' : 'Local ROS 2 LiDAR visualization'}
        tabIndex={0}
        onKeyDown={(event) => {
          if (annotationMode && (event.key === 'Delete' || event.key === 'Backspace') && selectedObject) {
            event.preventDefault()
              onDeleteObject(selectedObject)
          }
        }}
        onPointerDown={handlePointerDown}
        onPointerMove={handlePointerMove}
        onPointerUp={handlePointerUp}
        onPointerCancel={() => {
          window.clearTimeout(longPressTimerRef.current)
          checkpointPressRef.current = null
          dragRef.current = null
        }}
        onPointerLeave={() => onMousePosition(null)}
      />
      {!mappingMode && <svg
        className="map-table-layer"
        viewBox={`0 0 ${Math.max(dimensions.width, 1)} ${Math.max(dimensions.height, 1)}`}
        preserveAspectRatio="none"
        aria-hidden="true"
      >
        {renderDetections
          .filter((detection) => detection.classification === 'Possible Table')
          .map((detection) => (
            <TableTopView
              key={detection.id}
              detection={detection}
              selected={detection.id === selectedDetectionId}
              viewport={{
                width: dimensions.width,
                height: dimensions.height,
                scale,
                centerX: viewCenterX,
                centerY: viewCenterY,
                panX: view.panX,
                panY: view.panY,
              }}
            />
          ))}
        {showCandidates && tableCandidates.map((candidate) => (
          <TableTopView
            key={candidate.id}
            detection={{
              ...candidate,
              classification: 'Possible Table',
              orientation: candidate.yaw,
            }}
            selected={candidate.id === selectedCandidateId}
            viewport={{
              width: dimensions.width,
              height: dimensions.height,
              scale,
              centerX: viewCenterX,
              centerY: viewCenterY,
              panX: view.panX,
              panY: view.panY,
            }}
          />
        ))}
      </svg>}
      <canvas
        ref={overlayCanvasRef}
        className="map-overlay-canvas"
        aria-hidden="true"
      />
      <div className={`map-frame-label${mappingMode && mappingState === 'ready' ? ' map-ready-frame-label' : ''}`}>
        {frameLabel}
      </div>
      <div
        className={`map-live-status${mappingMode && mappingState === 'ready' ? ' map-ready-live-status' : ''}${controlsLayout === 'horizontal' ? ' navigation-map-status' : ''}`}
        role="status"
        aria-live="polite"
      >
        <span className={rosConnected ? 'live' : 'offline'}>ROS {rosConnected ? 'CONNECTED' : 'DISCONNECTED'}</span>
        {demoMode && <span className={controlsLayout === 'horizontal' ? 'simulated navigation-status-demo' : 'waiting simulated'}>DEMO SIMULATION</span>}
        {mappingMode ? (
          <>
            <span
              className={mappingState === 'ready' ? 'waiting' : mapReady ? 'live' : 'waiting'}
              title={mapStatus || 'Waiting for SLAM map data.'}
            >
              MAP {mappingState === 'ready'
                ? 'READY'
                : mappingState === 'completed' ? 'COMPLETE' : mapReady
                  ? mapStatus === 'Receiving map' ? 'LIVE' : 'LAST MAP'
                  : 'WAITING'}
            </span>
            {mappingState === 'live' && (
              <span className={demoMode ? 'waiting' : lidarStatus?.connected ? 'live' : 'offline'}>
                LiDAR {demoMode ? 'SIMULATED' : lidarStatus?.connected ? 'LIVE' : 'WAITING'}
              </span>
            )}
            {mapReady && mapIsVisible && (
              <span>
                {map.info.width} × {map.info.height} · {map.info.resolution} m/cell
              </span>
            )}
          </>
        ) : (
          <>
            {demoMode ? (
              <>
                <span className={controlsLayout === 'horizontal' ? 'simulated navigation-status-lidar' : 'waiting'}>LiDAR SIMULATED</span>
                <span className={controlsLayout === 'horizontal' ? 'unavailable' : 'waiting'}>LIVE DETECTIONS UNAVAILABLE</span>
              </>
            ) : (
              <>
                <span className={lidarStatus?.connected ? 'live' : 'offline'}>
                  LiDAR {lidarStatus?.connected ? 'LIVE' : 'WAITING'}
                </span>
                <span className={detectionStatus?.topicConnected
              ? 'live'
              : detectionStatus?.topicAvailable === false
                ? controlsLayout === 'horizontal' ? 'unavailable' : 'offline'
                : 'waiting'}>
                  DETECTIONS {detectionStatus?.topicConnected
                    ? 'LIVE'
                    : detectionStatus?.topicAvailable === false ? 'UNAVAILABLE' : 'WAITING'}
                </span>
                <span className={detectionStatus?.topicConnected ? 'live' : 'waiting'}>
                  DETECTION SUB {detectionStatus?.topicConnected
                    ? 'ACTIVE'
                    : detectionStatus?.subscriptionCreated ? 'REQUESTED' : 'NOT CREATED'}
                </span>
              </>
            )}
            <span>OBJECTS {detectionCount} · TABLES {possibleTableCount}</span>
          </>
        )}
      </div>
      {!mappingMode && !demoMode && <div
        className={`detection-map-status ${detectionPresentation.className}`}
        role="status"
        aria-live="polite"
      >
        {detectionPresentation.label}
      </div>}
      {scanInfo && showScanLayer && (
        <div className="lidar-scan-meta">
          Frame {scanInfo.frameId || 'unavailable'} · {scanInfo.measurementCount} measurements · Range {scanInfo.rangeMin.toFixed(2)} to {scanInfo.rangeMax.toFixed(2)} m
        </div>
      )}
      {controlsTarget ? createPortal(mapControls, controlsTarget) : mapControls}
      {mappingMode && mapReady && mapIsVisible && (
        <div className="map-legend" aria-label="Occupancy map legend">
          <span className="map-legend-item map-legend-item-occupied"><i style={{ backgroundColor: occupancyPalette.occupied }} />Occupied</span>
          <span className="map-legend-item map-legend-item-free"><i style={{ backgroundColor: occupancyPalette.free }} />Free</span>
          <span className="map-legend-item map-legend-item-unknown"><i style={{ backgroundColor: occupancyPalette.unknown }} />Unknown</span>
        </div>
      )}
      {!mappingMode && selectedDetection && (
        <div className="map-detection-selection" role="status">
          <strong>{selectedDetection.id}</strong>
          <span>{selectedDetection.classification}</span>
          <span>
            L {formatDetectionMeasurement(
              selectedDetection.length,
              selectedDetection.dimensionsEstimated
                || (selectedDetection.classification === 'Possible Table'
                  && selectedDetection.geometryStatus !== 'FULLY_VALIDATED'),
            )}
            {' · '}W {formatDetectionMeasurement(
              selectedDetection.width,
              selectedDetection.dimensionsEstimated
                || (selectedDetection.classification === 'Possible Table'
                  && selectedDetection.geometryStatus !== 'FULLY_VALIDATED'),
            )}
            {' · '}P {formatDetectionMeasurement(
              selectedDetection.perimeter,
              selectedDetection.perimeterEstimated
                || selectedDetection.dimensionsEstimated
                || (selectedDetection.classification === 'Possible Table'
                  && selectedDetection.geometryStatus !== 'FULLY_VALIDATED'),
            )}
          </span>
          <span>
            {selectedDetection.positionEstimated
              || (selectedDetection.classification === 'Possible Table'
                && selectedDetection.geometryStatus !== 'FULLY_VALIDATED')
              ? 'Estimated boundary center'
              : 'Position'}:
            {' '}x {selectedDetection.x.toFixed(2)} · y {selectedDetection.y.toFixed(2)} m
          </span>
          <span>
            Orientation {Number.isFinite(selectedDetection.orientation) ? (Math.atan2(
              Math.sin(selectedDetection.orientation),
              Math.cos(selectedDetection.orientation),
            ) * 180 / Math.PI).toFixed(1) : '—'}°
          </span>
          {selectedDetection.geometryStatus
            && <span>{selectedDetection.geometryStatus.replaceAll('_', ' ')}</span>}
          {Number.isFinite(selectedDetection.geometryConfidence)
            && <span>Geometry confidence {selectedDetection.geometryConfidence.toFixed(2)}</span>}
          {selectedDetection.classification === 'Possible Table'
            && (Number.isFinite(selectedDetection.distanceMeters)
              ? <span>Distance from robot {selectedDetection.distanceMeters.toFixed(2)} m</span>
              : <span>Robot distance unavailable · pose/TF unavailable</span>)}
        </div>
      )}
      <div className="map-world-label">
        {`${mapReady ? mapFrame : localFrameId || 'local'} · x ${mousePosition ? mousePosition.x.toFixed(2) : '—'} · y ${mousePosition ? mousePosition.y.toFixed(2) : '—'} m`}
      </div>
      {mappingMode && mappingState === 'ready' && (
        <div className="map-empty-state map-ready-empty-state">
          <div className="map-ready-panel">
            <span className="map-ready-icon" aria-hidden="true"><Grid2X2 size={21} /></span>
            <span className="map-ready-copy">
              <strong>Ready to build your map</strong>
              <span>Select Start Mapping to reset SLAM and begin a fresh map from live sensor data.</span>
            </span>
          </div>
        </div>
      )}
      {mappingMode && mappingState === 'live' && !mapReady && (
        <div className="map-empty-state">Waiting for the first real SLAM OccupancyGrid on /map.</div>
      )}
      {mappingMode && mappingState === 'completed' && !mapReady && (
        <div className="map-empty-state">No real OccupancyGrid is currently available to display.</div>
      )}
      {!mappingMode && !lidarStatus?.connected && (
        <div className="map-empty-state">
          {mapStatus === 'Invalid /map message'
            ? 'Invalid ROS map message · waiting for live /scan data'
            : 'Waiting for live /scan data.'}
        </div>
      )}
    </div>
  )
}
