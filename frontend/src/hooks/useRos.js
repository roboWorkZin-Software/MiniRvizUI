import { useCallback, useEffect, useRef, useState } from 'react'
import { Ros, Service, Topic } from 'roslib'
import {
  configureTopicSubscriptionQos,
  ROS_SERVICES,
  ROS_TOPICS,
} from '../ros/RosTopics.js'
import {
  ensureMappingStack,
  loadStoredOccupancyMap,
  saveStoredOccupancyMap,
  startMappingWorkflow,
} from '../ros/MappingWorkflow.js'
import {
  buildTransformGraph,
  interpolateTransformMessage,
  lookupTransform,
  poseTo2D,
  stampToSeconds,
  initialPoseMessage,
} from '../utils/coordinateUtils.js'
import {
  getMapData,
  goalFromMessage,
  frameOriginInMap,
  mapPoseFromLocalization,
  pathFromMessage,
  poseInMap,
  robotFromOdometry,
  scanToFramePoints,
  scanToMapPoints,
  scanToSensorPoints,
  applyDetectionMarkerArray,
  annotateDetectionBoundaries,
  isDetectionMessageFresh,
  normalizeDetectionArray,
  transformDetectionArray,
} from '../ros/RosMessages.js'
import { normalizePerceptionStatus, normalizeTableOccupancyMessage, normalizeTrackedPeopleMessage } from '../semantic/cameraPerception.js'
import { createOccupancyEvidence } from '../semantic/occupancyClassifier.js'

const initialData = {
  map: null,
  mapFrame: 'map',
  mapStatus: 'Waiting for SLAM map data.',
  robot: null,
  path: [],
  goal: null,
  scanPoints: [],
  sensorScanPoints: [],
  localScanPoints: [],
  localDetectedObjects: [],
  localFrameId: '',
  localFrameIsRobot: false,
  scanOriginMap: null,
  scanInfo: null,
  detectedObjects: [],
  detectionStatus: {
    state: 'waiting',
    subscriptionCreated: false,
    topicConnected: false,
    topicAvailable: null,
    markerTopicConnected: false,
    waitingForTransform: false,
    waitingForMarkers: false,
    sourceFrame: '',
    targetFrame: 'map',
    receivedAt: null,
    invalidCount: 0,
    receivedObjectCount: 0,
    possibleTableCount: 0,
    visibleCount: 0,
  },
  robotReceivedAt: null,
  camera: {
    deviceConnected: null,
    connectionType: '',
    deviceStatusReceivedAt: null,
    rgb: { connected: false, width: null, height: null, encoding: '', frameId: '', receivedAt: null, frameMessage: null },
    depth: { connected: false, width: null, height: null, encoding: '', frameId: '', receivedAt: null, frameMessage: null },
  },
  lidarStatus: { connected: false, status: 'Waiting for connection', frequencyHz: 0, mapTransformAvailable: false },
  destination: 'Navigation data unavailable.',
  navigationStatus: 'Navigation data unavailable.',
  navigationError: '',
  navigationStatusReceivedAt: null,
  distance: null,
  tableOccupancy: {},
  trackedPeople: [],
  perception: {
    rgbConnected: null,
    depthConnected: null,
    detectorReady: null,
    occupancyConnected: false,
    trackingConnected: false,
    statusMessage: '',
    statusReceivedAt: null,
    occupancyReceivedAt: null,
    trackingReceivedAt: null,
  },
  semanticMapSyncError: '',
}

export function useRos(url) {
  const [connection, setConnection] = useState({ url: null, status: 'connecting', error: '' })
  const [data, setData] = useState(initialData)
  const [mousePosition, setMousePosition] = useState(null)
  const semanticMapPublisherRef = useRef(null)
  const initialPosePublisherRef = useRef(null)
  const mappingServicesRef = useRef(null)
  const depthMeasurementServiceRef = useRef(null)
  const mapUpdateWaitersRef = useRef(new Set())
  const mapStampHighWaterRef = useRef(null)

  useEffect(() => {
    let active = true
    const mapUpdateWaiters = mapUpdateWaitersRef.current
    mapStampHighWaterRef.current = null
    const ros = new Ros({ url })
    let mapFrame = 'map'
    let robotBaseFrame = ''
    let localViewFrame = ''
    let localViewUsesRobotFrame = false
    let pendingScan = null
    let pendingPath = null
    let pendingGoal = null
    let pendingLocalization = null
    let pendingTrackedPeople = null
    let pendingDetectionMessage = null
    let lastLocalizationSample = null
    let lastDetectionStamp = null
    let lastDetectionReceivedAt = null
    let lastDetectionMarkersReceivedAt = null
    let detectionFreshnessNotified = false
    let markerFreshnessNotified = false
    let detectionMessageInvalid = false
    let detectionMarkersInvalid = false
    let detectionTopicAvailable = null
    let detectionAvailabilityInterval = null
    let detectionAvailabilityRequestPending = false
    let detectionAvailabilityErrorLogged = false
    let detectionSubscriptionCreated = false
    let lastDetectionDiagnosticAt = 0
    let activeDetectionMarkers = new Map()
    let scanTimes = []
    let mapTimeout = null
    let scanTimeout = null
    let perceptionTimeout = null
    let rgbTimeout = null
    let depthTimeout = null
    let cameraDeviceTimeout = null
    let navigationTimeout = null
    let detectionTimeout = null
    const occupancyEvidence = createOccupancyEvidence()
    const dynamicTransformsByChild = new Map()
    const staticTransformsByChild = new Map()
    const subscriptions = []
    const semanticMapPublisher = new Topic({
      ros,
      name: ROS_TOPICS.semanticMap.name,
      messageType: ROS_TOPICS.semanticMap.messageType,
      queue_length: 1,
    })
    const initialPosePublisher = new Topic({
      ros,
      name: ROS_TOPICS.initialPose.name,
      messageType: ROS_TOPICS.initialPose.messageType,
      queue_length: 1,
    })
    const detectionPublishersService = new Service({
      ros,
      name: ROS_SERVICES.publishers.name,
      serviceType: ROS_SERVICES.publishers.serviceType,
    })
    mappingServicesRef.current = Object.fromEntries(
      Object.entries(ROS_SERVICES)
        .filter(([key]) => key.startsWith('slam')
          || key === 'mapStorage'
          || key === 'exploration'
          || key === 'serviceDiscovery')
        .map(([key, definition]) => [key, new Service({
          ros,
          name: definition.name,
          serviceType: definition.serviceType,
        })]),
    )
    depthMeasurementServiceRef.current = new Service({
        ros,
        name: ROS_SERVICES.measureDepth.name,
        serviceType: ROS_SERVICES.measureDepth.serviceType,
    })
    semanticMapPublisherRef.current = semanticMapPublisher
    initialPosePublisherRef.current = initialPosePublisher

    const resetRosData = () => {
      mapFrame = 'map'
      robotBaseFrame = ''
      localViewFrame = ''
      localViewUsesRobotFrame = false
      pendingScan = null
      pendingPath = null
      pendingGoal = null
      pendingLocalization = null
      pendingTrackedPeople = null
      pendingDetectionMessage = null
      lastLocalizationSample = null
      lastDetectionStamp = null
      lastDetectionReceivedAt = null
      lastDetectionMarkersReceivedAt = null
      detectionFreshnessNotified = false
      markerFreshnessNotified = false
      detectionMessageInvalid = false
      detectionMarkersInvalid = false
      detectionTopicAvailable = null
      detectionAvailabilityRequestPending = false
      detectionAvailabilityErrorLogged = false
      lastDetectionDiagnosticAt = 0
      activeDetectionMarkers = new Map()
      scanTimes = []
      dynamicTransformsByChild.clear()
      staticTransformsByChild.clear()
    }

    const refreshDetectionAvailability = () => {
      if (!active || detectionAvailabilityRequestPending) return
      detectionAvailabilityRequestPending = true
      detectionPublishersService.callService(
        { topic: ROS_TOPICS.detections.name },
        (response) => {
          detectionAvailabilityRequestPending = false
          if (!active || !Array.isArray(response?.publishers)) return
          const available = response.publishers.length > 0
          detectionAvailabilityErrorLogged = false
          if (detectionTopicAvailable !== available) {
            console.info(
              `[Pengro detections] publisher ${available ? 'available' : 'unavailable'}`,
              { topic: ROS_TOPICS.detections.name, publishers: response.publishers },
            )
          }
          detectionTopicAvailable = available
          setData((current) => ({
            ...current,
            detectionStatus: {
              ...current.detectionStatus,
              topicAvailable: available,
            },
          }))
        },
        (error) => {
          detectionAvailabilityRequestPending = false
          if (!active) return
          detectionTopicAvailable = null
          setData((current) => ({
            ...current,
            detectionStatus: {
              ...current.detectionStatus,
              topicAvailable: null,
            },
          }))
          if (!detectionAvailabilityErrorLogged) {
            detectionAvailabilityErrorLogged = true
            console.warn(
              '[Pengro detections] unable to query ROS publisher status',
              error,
            )
          }
        },
        2,
      )
    }

    ros.on('connection', () => {
      if (!active) return
      console.info('[Pengro ROS] WebSocket connected', { url })
      setData({
        ...initialData,
        detectionStatus: {
          ...initialData.detectionStatus,
          subscriptionCreated: detectionSubscriptionCreated,
        },
      })
      setConnection({ url, status: 'connected', error: '' })
      semanticMapPublisher.advertise()
      initialPosePublisher.advertise()
      window.clearInterval(detectionAvailabilityInterval)
      refreshDetectionAvailability()
      detectionAvailabilityInterval = window.setInterval(
        refreshDetectionAvailability,
        2000,
      )
    })
    ros.on('error', (event) => {
      if (!active) return
      setConnection({ url, status: 'error', error: event?.message || `Unable to connect to ${url}` })
      window.clearTimeout(mapTimeout)
      window.clearTimeout(scanTimeout)
      window.clearInterval(perceptionTimeout)
      window.clearTimeout(rgbTimeout)
      window.clearTimeout(depthTimeout)
      window.clearTimeout(cameraDeviceTimeout)
      window.clearTimeout(navigationTimeout)
      window.clearInterval(detectionTimeout)
      window.clearInterval(detectionAvailabilityInterval)
      for (const waiter of mapUpdateWaiters) {
        window.clearTimeout(waiter.timeout)
        waiter.reject(new Error('ROS connection closed while waiting for a fresh /map update.'))
      }
      mapUpdateWaiters.clear()
      occupancyEvidence.clearAll()
      resetRosData()
      setData(initialData)
    })
    ros.on('close', () => {
      if (!active) return
      setConnection((current) => ({ url, status: 'disconnected', error: current.url === url ? current.error : '' }))
      window.clearTimeout(mapTimeout)
      window.clearTimeout(scanTimeout)
      window.clearInterval(perceptionTimeout)
      window.clearTimeout(rgbTimeout)
      window.clearTimeout(depthTimeout)
      window.clearTimeout(cameraDeviceTimeout)
      window.clearTimeout(navigationTimeout)
      window.clearInterval(detectionTimeout)
      window.clearInterval(detectionAvailabilityInterval)
      for (const waiter of mapUpdateWaiters) {
        window.clearTimeout(waiter.timeout)
        waiter.reject(new Error('ROS connection closed while waiting for a fresh /map update.'))
      }
      mapUpdateWaiters.clear()
      occupancyEvidence.clearAll()
      resetRosData()
      setData(initialData)
    })

    const subscribe = (key, callback, throttleRate = 0) => {
      const definition = ROS_TOPICS[key]
      const topic = new Topic({
        ros,
        name: definition.name,
        messageType: definition.messageType,
        throttle_rate: throttleRate,
        queue_length: definition.subscriptionQueueLength ?? 1,
      })
      if (definition.subscriptionQos) {
        configureTopicSubscriptionQos(topic, definition.subscriptionQos)
      }
      topic.subscribe((message) => {
        if (!active) return
        callback(message)
      })
      subscriptions.push(topic)
      if (key === 'detections') {
        detectionSubscriptionCreated = true
        console.info('[Pengro ROS] detection subscription created', {
          topic: definition.name,
          messageType: definition.messageType,
          url,
        })
        setData((current) => ({
          ...current,
          detectionStatus: {
            ...current.detectionStatus,
            subscriptionCreated: true,
          },
        }))
      }
    }

    const transformsAtTime = (targetTime) => {
      const transforms = [...staticTransformsByChild.values()]
      for (const history of dynamicTransformsByChild.values()) {
        if (!history.length) continue
        const timedHistory = history
          .filter((entry) => entry.time !== null)
          .sort((first, second) => first.time - second.time)
        if (targetTime === null) {
          const latest = timedHistory.at(-1) || history.at(-1)
          if (Date.now() - latest.receivedAt <= 3000) {
            transforms.push(latest.message)
          }
          continue
        }
        if (!timedHistory.length) {
          transforms.push(history.at(-1).message)
          continue
        }
        let before = null
        let after = null
        for (const entry of timedHistory) {
          if (entry.time <= targetTime) before = entry
          else {
            after = entry
            break
          }
        }
        if (before && after && after.time > before.time) {
          const ratio = (targetTime - before.time) / (after.time - before.time)
          transforms.push(interpolateTransformMessage(before.message, after.message, ratio))
        } else if (before && targetTime - before.time <= 0.5) {
          transforms.push(before.message)
        } else if (after && after.time - targetTime <= 0.1) {
          transforms.push(after.message)
        }
      }
      return { transforms }
    }
    const updateDetectionDisplay = () => {
      if (lastDetectionReceivedAt === null) return
      const now = Date.now()
      const targetFrame = mapFrame || 'map'
      const sourceFrame = pendingDetectionMessage?.frameId || ''
      const baseStatus = {
        sourceFrame,
        targetFrame,
        receivedAt: lastDetectionReceivedAt,
        topicConnected: isDetectionMessageFresh(lastDetectionReceivedAt, now),
        topicAvailable: detectionTopicAvailable
          ?? (lastDetectionReceivedAt !== null),
        markerTopicConnected: !detectionMarkersInvalid
          && isDetectionMessageFresh(lastDetectionMarkersReceivedAt, now),
        invalidCount: pendingDetectionMessage?.invalidCount || 0,
        receivedObjectCount: pendingDetectionMessage?.detections.length || 0,
        possibleTableCount: pendingDetectionMessage?.detections.filter(
          (detection) => detection.classification === 'Possible Table',
        ).length || 0,
      }

      if (!isDetectionMessageFresh(lastDetectionReceivedAt, now)) {
        setData((current) => ({
          ...current,
          detectedObjects: [],
          localDetectedObjects: [],
          detectionStatus: {
            ...baseStatus,
            state: 'stale',
            waitingForTransform: false,
            waitingForMarkers: false,
            visibleCount: 0,
            localVisibleCount: 0,
          },
        }))
        return
      }

      if (detectionMessageInvalid) {
        setData((current) => ({
          ...current,
          detectedObjects: [],
          localDetectedObjects: [],
          detectionStatus: {
            ...baseStatus,
            state: 'invalid',
            waitingForTransform: false,
            waitingForMarkers: false,
            visibleCount: 0,
            localVisibleCount: 0,
          },
        }))
        return
      }

      if (!pendingDetectionMessage) return
      if (pendingDetectionMessage.detections.length === 0) {
        setData((current) => ({
          ...current,
          detectedObjects: [],
          localDetectedObjects: [],
          detectionStatus: {
            ...baseStatus,
            state: 'live',
            waitingForTransform: false,
            waitingForMarkers: false,
            waitingForFrames: [],
            visibleCount: 0,
            localVisibleCount: 0,
          },
        }))
        return
      }

      const transformed = transformDetectionArray(
        pendingDetectionMessage.detections,
        targetFrame,
        transformsAtTime(pendingDetectionMessage.stamp),
      )
      const waitingForTransform = transformed.waitingForTransform > 0
      const sensorTransformed = localViewFrame
        ? transformDetectionArray(
          pendingDetectionMessage.detections,
          localViewFrame,
          transformsAtTime(pendingDetectionMessage.stamp),
        )
        : { detections: [], waitingForTransform: 0, waitingForFrames: [] }
      const withBoundaryStatus = (detections) => annotateDetectionBoundaries(
        detections,
        baseStatus.markerTopicConnected ? activeDetectionMarkers : new Map(),
      )
      const localDetectedObjects = withBoundaryStatus(
        sensorTransformed.detections,
      )

      if (waitingForTransform) {
        setData((current) => ({
          ...current,
          detectedObjects: [],
          localDetectedObjects,
          detectionStatus: {
            ...baseStatus,
            state: 'waiting_for_transform',
            waitingForTransform,
            waitingForMarkers: false,
            waitingForFrames: transformed.waitingForFrames,
            visibleCount: 0,
            localVisibleCount: localDetectedObjects.length,
          },
        }))
        return
      }

      const detectedObjects = withBoundaryStatus(transformed.detections)

      setData((current) => ({
        ...current,
        detectedObjects,
        localDetectedObjects,
        detectionStatus: {
          ...baseStatus,
          state: 'live',
          waitingForTransform: false,
          waitingForMarkers: false,
          waitingForFrames: transformed.waitingForFrames,
          visibleCount: detectedObjects.length,
          localVisibleCount: localDetectedObjects.length,
        },
      }))
    }

    subscribe('map', (message) => {
      const map = getMapData(message, 'map', true)
      if (!map) {
        window.clearTimeout(mapTimeout)
        mapTimeout = null
        setData((current) => ({
          ...current,
          mapStatus: 'Invalid /map message',
        }))
        updateDetectionDisplay()
        return
      }
      window.clearTimeout(mapTimeout)
      mapTimeout = window.setTimeout(() => {
        if (!active) return
        setData((current) => ({
          ...current,
          mapStatus: 'Map stream paused; showing the last received map.',
        }))
      }, 5000)
      mapFrame = map.frame
      const stamp = map.stamp
      const stampNanoseconds = (
        Number.isSafeInteger(stamp?.sec)
        && Number.isInteger(stamp?.nanosec)
        && stamp.nanosec >= 0
        && stamp.nanosec < 1_000_000_000
      )
        ? stamp.sec * 1_000_000_000 + stamp.nanosec
        : null
      const timestampAdvanced = stampNanoseconds !== null
        && (
          mapStampHighWaterRef.current === null
          || stampNanoseconds > mapStampHighWaterRef.current
        )
      if (timestampAdvanced) {
        mapStampHighWaterRef.current = stampNanoseconds
        for (const waiter of [...mapUpdateWaiters]) {
          window.clearTimeout(waiter.timeout)
          mapUpdateWaiters.delete(waiter)
          waiter.resolve(map)
        }
      }
      setData((current) => ({ ...current, map, mapFrame, mapStatus: 'Receiving map' }))
      if (pendingScan) updateScan(pendingScan)
      updateDetectionDisplay()
      updatePath()
      updateGoal()
      updateLocalization()
      updateTrackedPeople()
    }, 500)
    const updateCameraInfo = (key, message) => {
      if (!Number.isInteger(message?.width) || message.width <= 0
        || !Number.isInteger(message?.height) || message.height <= 0) return
      setData((current) => ({
        ...current,
        camera: {
          ...current.camera,
          [key]: {
            ...current.camera[key],
            width: message.width,
            height: message.height,
            frameId: message.header?.frame_id || current.camera[key].frameId,
          },
        },
      }))
    }
    const updateCameraDeviceStatus = (message) => {
      if (typeof message?.device_online !== 'boolean') return
      window.clearTimeout(cameraDeviceTimeout)
      const receivedAt = Date.now()
      cameraDeviceTimeout = window.setTimeout(() => {
        if (!active) return
        setData((current) => ({
          ...current,
          camera: {
            ...current.camera,
            deviceConnected: null,
            connectionType: '',
          },
        }))
      }, 5000)
      setData((current) => ({
        ...current,
        camera: {
          ...current.camera,
          deviceConnected: message.device_online,
          connectionType: message.connection_type || '',
          deviceStatusReceivedAt: receivedAt,
        },
      }))
    }
    const updateCameraImage = (key, message) => {
      const validCompressedImage = typeof message?.format === 'string'
        && typeof message?.data === 'string'
        && message.data.length > 0
      if (!validCompressedImage) return
      const receivedAt = Date.now()
      const topic = key === 'rgb' ? 'rgbTimeout' : 'depthTimeout'
      const timeout = key === 'rgb' ? rgbTimeout : depthTimeout
      window.clearTimeout(timeout)
      const nextTimeout = window.setTimeout(() => {
        if (!active) return
        setData((current) => ({
          ...current,
          camera: {
            ...current.camera,
            [key]: {
              ...current.camera[key],
              connected: false,
              frameMessage: null,
            },
          },
        }))
      }, 5000)
      if (topic === 'rgbTimeout') rgbTimeout = nextTimeout
      else depthTimeout = nextTimeout
      setData((current) => ({
        ...current,
        camera: {
          ...current.camera,
          [key]: {
            ...current.camera[key],
            connected: true,
            encoding: key === 'depth'
              ? message.format.split(';').slice(1).map((part) => part.trim()).filter(Boolean).join(' · ')
              : message.format,
            frameId: message.header?.frame_id || '',
            receivedAt,
            frameMessage: message,
          },
        },
      }))
    }
    subscribe('rgbImage', (message) => updateCameraImage('rgb', message), 250)
    subscribe('depthVisualization', (message) => updateCameraImage('depth', message), 200)
    subscribe('rgbCameraInfo', (message) => updateCameraInfo('rgb', message), 500)
    subscribe('depthCameraInfo', (message) => updateCameraInfo('depth', message), 500)
    subscribe('cameraDeviceStatus', updateCameraDeviceStatus, 1000)
    const updatePath = () => {
      if (!pendingPath) return
      const poses = pathFromMessage(pendingPath)
      const mappedPath = poses
        .map((pose) => poseInMap(pose, mapFrame, transformsAtTime(pose.stamp)))
        .filter(Boolean)
      setData((current) => ({
        ...current,
        path: mappedPath,
        navigationStatus: current.navigationStatusReceivedAt
          && Date.now() - current.navigationStatusReceivedAt <= 5000
          ? current.navigationStatus
          : mappedPath.length ? 'Path received' : poses.length ? 'Waiting for path TF' : 'No path received',
      }))
    }
    const updateGoal = () => {
      if (!pendingGoal) return
      const pose = goalFromMessage(pendingGoal)
      if (!pose) return
      const mappedGoal = poseInMap(pose, mapFrame, transformsAtTime(pose.stamp))
      setData((current) => ({
        ...current,
        goal: mappedGoal,
        destination: mappedGoal ? `${mappedGoal.x.toFixed(2)}, ${mappedGoal.y.toFixed(2)} m` : 'Goal frame unavailable',
        navigationStatus: current.navigationStatusReceivedAt
          && Date.now() - current.navigationStatusReceivedAt <= 5000
          ? current.navigationStatus
          : mappedGoal ? 'Goal received' : 'Waiting for goal TF',
      }))
    }
    const updateTrackedPeople = () => {
      if (!pendingTrackedPeople) return
      const { message, receivedAt } = pendingTrackedPeople
      const people = normalizeTrackedPeopleMessage(message).flatMap((person) => {
        const pose = poseTo2D(person.pose)
        if (!pose) return []
        const frame = person.frame.replace(/^\/+/, '')
        if (frame !== mapFrame) return []
        return [{ ...person, x: pose.x, y: pose.y, yaw: pose.yaw }]
      })
      setData((current) => ({
        ...current,
        trackedPeople: people,
        perception: {
          ...current.perception,
          trackingConnected: true,
          trackingReceivedAt: receivedAt,
        },
      }))
    }
    const updateLocalization = (isNewMessage = false) => {
      if (!pendingLocalization) return
      const localized = mapPoseFromLocalization(pendingLocalization)
      if (!localized) return
      const mappedPose = poseInMap(localized, mapFrame, transformsAtTime(localized.stamp))
      const messageTime = localized.stamp ?? Date.now() / 1000
      const previous = isNewMessage ? lastLocalizationSample : null
      const elapsed = previous ? messageTime - previous.time : 0
      const displacement = previous && mappedPose
        ? Math.hypot(mappedPose.x - previous.pose.x, mappedPose.y - previous.pose.y)
        : 0
      const yawDelta = previous && mappedPose
        ? Math.atan2(
          Math.sin(mappedPose.yaw - previous.pose.yaw),
          Math.cos(mappedPose.yaw - previous.pose.yaw),
        )
        : 0
      const derivedLinear = elapsed > 0 && displacement >= 0.01 ? displacement / elapsed : 0
      const derivedAngular = elapsed > 0 && Math.abs(yawDelta) >= 0.01 ? yawDelta / elapsed : 0
      if (isNewMessage && mappedPose) lastLocalizationSample = { pose: mappedPose, time: messageTime }
      setData((current) => ({
        ...current,
        robot: current.robot ? {
          ...current.robot,
          localization: mappedPose,
          mapPose: robotBaseFrame
            ? frameOriginInMap(robotBaseFrame, mapFrame, transformsAtTime(null))
            : null,
          linearVelocity: current.robot.linearVelocityAvailable
            ? current.robot.linearVelocity
            : isNewMessage ? derivedLinear : current.robot.linearVelocity ?? derivedLinear,
          angularVelocity: current.robot.angularVelocityAvailable
            ? current.robot.angularVelocity
            : isNewMessage ? derivedAngular : current.robot.angularVelocity ?? derivedAngular,
        } : {
          localization: mappedPose,
          mapPose: robotBaseFrame
            ? frameOriginInMap(robotBaseFrame, mapFrame, transformsAtTime(null))
            : null,
          linearVelocity: derivedLinear,
          angularVelocity: derivedAngular,
        },
        robotReceivedAt: isNewMessage && robotBaseFrame
          ? Date.now()
          : current.robotReceivedAt,
      }))
    }
    const receiveTf = (message, isStatic = false) => {
      if (!Array.isArray(message?.transforms)) return
      for (const transform of message.transforms) {
        const child = typeof transform?.child_frame_id === 'string'
          ? transform.child_frame_id.replace(/^\/+/, '')
          : ''
        if (!child) continue
        if (!buildTransformGraph({ transforms: [transform] }).size) continue
        if (isStatic) {
          staticTransformsByChild.set(child, transform)
        } else {
          const history = dynamicTransformsByChild.get(child) || []
          history.push({
            message: transform,
            time: stampToSeconds(transform.header?.stamp),
            receivedAt: Date.now(),
          })
          const timedEntries = history.filter((entry) => entry.time !== null)
          const newestTime = timedEntries.length ? Math.max(...timedEntries.map((entry) => entry.time)) : null
          const retained = newestTime === null
            ? history.slice(-600)
            : history.filter((entry) => entry.time === null || newestTime - entry.time <= 10).slice(-600)
          dynamicTransformsByChild.set(child, retained)
        }
      }
      if (pendingScan) updateScan(pendingScan)
      updateDetectionDisplay()
      updatePath()
      updateGoal()
      updateLocalization()
      updateTrackedPeople()
      const tfPose = robotBaseFrame
        ? frameOriginInMap(robotBaseFrame, mapFrame, transformsAtTime(null))
        : null
      setData((current) => {
        if (!current.robot) return current
        return {
          ...current,
          robot: { ...current.robot, mapPose: tfPose },
          robotReceivedAt: tfPose ? Date.now() : current.robotReceivedAt,
        }
      })
    }
    subscribe('tf', (message) => receiveTf(message))
    subscribe('tfStatic', (message) => receiveTf(message, true))
    const updateScan = (scan) => {
      const tfAtScan = transformsAtTime(stampToSeconds(scan.header?.stamp))
      const sourceFrame = scan.header?.frame_id || 'laser'
      const scanToMap = lookupTransform(
        buildTransformGraph(tfAtScan),
        sourceFrame,
        mapFrame,
      )
      const points = scanToMapPoints(
        scan,
        mapFrame,
        tfAtScan,
      )
      const scanPose = scanToMap
        ? { ...scanToMap, frame: mapFrame, stamp: stampToSeconds(scan.header?.stamp) }
        : null
      const robotFramePoints = robotBaseFrame
        ? scanToFramePoints(scan, robotBaseFrame, tfAtScan)
        : null
      localViewFrame = robotFramePoints
        ? robotBaseFrame
        : scan.header?.frame_id || 'laser'
      localViewUsesRobotFrame = Boolean(robotFramePoints)
      setData((current) => ({
        ...current,
        scanPoints: points || [],
        localScanPoints: robotFramePoints || scanToSensorPoints(scan),
        localFrameId: localViewFrame,
        localFrameIsRobot: localViewUsesRobotFrame,
        scanOriginMap: scanPose ? { x: scanPose.x, y: scanPose.y } : null,
        robot: current.robot
          ? { ...current.robot, mapPose: scanPose }
          : current.robot,
        robotReceivedAt: scanPose ? Date.now() : current.robotReceivedAt,
        lidarStatus: {
          ...current.lidarStatus,
          connected: true,
          status: 'Live',
          mapTransformAvailable: Boolean(points),
        },
      }))
    }
    subscribe('scan', (message) => {
      pendingScan = message
      const sensorScanPoints = scanToSensorPoints(message)
      setData((current) => ({
        ...current,
        sensorScanPoints,
        scanInfo: {
          measurementCount: message.ranges?.length || 0,
          ranges: Array.from(message.ranges || []),
          frameId: message.header?.frame_id || '',
          angleMin: Number.isFinite(message.angle_min) ? message.angle_min : 0,
          angleMax: Number.isFinite(message.angle_max) ? message.angle_max : 0,
          rangeMin: Number.isFinite(message.range_min) ? message.range_min : 0,
          rangeMax: Number.isFinite(message.range_max) ? message.range_max : 0,
        },
      }))
      const now = Date.now()
      scanTimes = [...scanTimes, now].slice(-12)
      const elapsed = scanTimes.at(-1) - scanTimes[0]
      const frequencyHz = scanTimes.length > 1 && elapsed > 0
        ? (scanTimes.length - 1) * 1000 / elapsed
        : 0
      updateScan(message)
      setData((current) => ({
        ...current,
        lidarStatus: { ...current.lidarStatus, frequencyHz },
      }))
      window.clearTimeout(scanTimeout)
      scanTimeout = window.setTimeout(() => {
        if (!active) return
        scanTimes = []
        pendingScan = null
        localViewFrame = ''
        localViewUsesRobotFrame = false
        setData((current) => ({
          ...current,
          scanPoints: [],
          sensorScanPoints: [],
          localScanPoints: [],
          localDetectedObjects: [],
          localFrameId: '',
          localFrameIsRobot: false,
          scanOriginMap: null,
          scanInfo: null,
          lidarStatus: {
            ...current.lidarStatus,
            connected: false,
            status: 'Disconnected',
            frequencyHz: 0,
            mapTransformAvailable: false,
          },
        }))
      }, Math.max(2000, frequencyHz > 0 ? 3000 / frequencyHz : 2000))
    })
    subscribe('detections', (message) => {
      const normalized = normalizeDetectionArray(message)
      const receivedAt = Date.now()
      if (normalized?.stamp !== null && normalized?.stamp !== undefined
        && lastDetectionStamp !== null && normalized.stamp < lastDetectionStamp) return
      lastDetectionReceivedAt = receivedAt
      detectionTopicAvailable = true
      detectionFreshnessNotified = false
      const receivedCount = Array.isArray(message?.detections)
        ? message.detections.length
        : 0
      const validCount = normalized?.detections.length || 0
      const possibleTableCount = normalized?.detections.filter(
        (detection) => detection.classification === 'Possible Table',
      ).length || 0
      const rejectedCount = normalized
        ? normalized.invalidCount
        : Math.max(1, receivedCount)
      if (lastDetectionDiagnosticAt === 0
        || receivedAt - lastDetectionDiagnosticAt >= 1000) {
        console.info('[Pengro detections] message received', {
          received: receivedCount,
          validRectangularObjects: validCount,
          possibleTables: possibleTableCount,
          rejectedByFrontendValidation: rejectedCount,
        })
        lastDetectionDiagnosticAt = receivedAt
      }
      if (!normalized) {
        pendingDetectionMessage = null
        detectionMessageInvalid = true
        updateDetectionDisplay()
        return
      }
      if (normalized.stamp !== null) lastDetectionStamp = normalized.stamp
      pendingDetectionMessage = normalized
      detectionMessageInvalid = false
      updateDetectionDisplay()
    })
    subscribe('detectionMarkers', (message) => {
      const receivedAt = Date.now()
      const markers = applyDetectionMarkerArray(activeDetectionMarkers, message)
      lastDetectionMarkersReceivedAt = receivedAt
      markerFreshnessNotified = false
      if (!markers) {
        detectionMarkersInvalid = true
        updateDetectionDisplay()
        return
      }
      activeDetectionMarkers = markers
      detectionMarkersInvalid = false
      updateDetectionDisplay()
    })
    subscribe('odom', (message) => {
      const odometry = robotFromOdometry(message)
      if (!odometry) return
      robotBaseFrame = odometry.baseFrame
      if (pendingScan) updateScan(pendingScan)
      setData((current) => {
        const mapPose = frameOriginInMap(
          odometry.baseFrame,
          current.mapFrame,
          transformsAtTime(null),
        )
        return {
          ...current,
          robot: {
            ...odometry,
            localization: current.robot?.localization || null,
            mapPose,
          },
          robotReceivedAt: mapPose ? Date.now() : current.robotReceivedAt,
        }
      })
    })
    subscribe('amclPose', (message) => {
      pendingLocalization = message
      updateLocalization(true)
    })
    subscribe('path', (message) => {
      pendingPath = message
      updatePath()
    })
    subscribe('goal', (message) => {
      pendingGoal = message
      updateGoal()
    })
    subscribe('navigationStatus', (message) => {
      const statuses = message.status_list || []
      const status = statuses.at(-1)?.status
      const statusLabels = {
        0: 'Unknown',
        1: 'Accepted',
        2: 'Executing',
        3: 'Canceling',
        4: 'Succeeded',
        5: 'Canceled',
        6: 'Aborted',
      }
      window.clearTimeout(navigationTimeout)
      navigationTimeout = window.setTimeout(() => {
        if (!active) return
        setData((current) => ({
          ...current,
          navigationStatus: 'Navigation data unavailable.',
          navigationError: '',
          navigationStatusReceivedAt: null,
        }))
      }, 5000)
      setData((current) => ({
        ...current,
        navigationStatus: Number.isInteger(status) ? statusLabels[status] || `Status ${status}` : 'Idle',
        navigationError: status === 6 ? 'Nav2 reported an aborted navigation goal.' : '',
        navigationStatusReceivedAt: Date.now(),
      }))
    })
    subscribe('perceptionStatus', (message) => {
      const status = normalizePerceptionStatus(message)
      if (!status) return
      setData((current) => ({
        ...current,
        perception: {
          ...current.perception,
          ...status,
          statusMessage: status.message,
          statusReceivedAt: Date.now(),
        },
      }))
    })
    subscribe('tableOccupancy', (message) => {
      const receivedAt = Date.now()
      const rows = normalizeTableOccupancyMessage(message, receivedAt)
      setData((current) => {
        const tableOccupancy = { ...current.tableOccupancy }
        for (const row of rows) {
          const state = occupancyEvidence.observe(row.tableId, {
            state: row.state,
            confidence: row.confidence,
            timestampMs: row.timestampMs,
          })
          tableOccupancy[row.tableId] = {
            state,
            confidence: row.confidence,
            updatedAt: receivedAt,
          }
        }
        return {
          ...current,
          tableOccupancy,
          perception: {
            ...current.perception,
            occupancyConnected: true,
            occupancyReceivedAt: receivedAt,
          },
        }
      })
    })
    subscribe('trackedPeople', (message) => {
      pendingTrackedPeople = { message, receivedAt: Date.now() }
      updateTrackedPeople()
    })
    detectionTimeout = window.setInterval(() => {
      if (lastDetectionReceivedAt === null) return
      const now = Date.now()
      let shouldRefresh = false
      if (!isDetectionMessageFresh(lastDetectionReceivedAt, now) && !detectionFreshnessNotified) {
        detectionFreshnessNotified = true
        shouldRefresh = true
      }
      if (!isDetectionMessageFresh(lastDetectionMarkersReceivedAt, now) && !markerFreshnessNotified) {
        markerFreshnessNotified = true
        activeDetectionMarkers = new Map()
        shouldRefresh = true
      }
      if (shouldRefresh) updateDetectionDisplay()
    }, 250)
    perceptionTimeout = window.setInterval(() => {
      const now = Date.now()
      setData((current) => {
        let changed = false
        const tableOccupancy = { ...current.tableOccupancy }
        for (const [tableId, evidence] of Object.entries(tableOccupancy)) {
          if (now - evidence.updatedAt <= 3000 || evidence.state === 'UNKNOWN') continue
          occupancyEvidence.clear(tableId)
          tableOccupancy[tableId] = { state: 'UNKNOWN', confidence: null, updatedAt: evidence.updatedAt }
          changed = true
        }
        const trackingConnected = current.perception.trackingReceivedAt !== null
          && now - current.perception.trackingReceivedAt <= 3000
        const occupancyConnected = current.perception.occupancyReceivedAt !== null
          && now - current.perception.occupancyReceivedAt <= 3000
        const statusFresh = current.perception.statusReceivedAt !== null
          && now - current.perception.statusReceivedAt <= 3000
        const robotFresh = current.robotReceivedAt !== null
          && now - current.robotReceivedAt <= 3000
        const clearRobot = !robotFresh && current.robot !== null
        const hasStatus = current.perception.rgbConnected !== null
          || current.perception.depthConnected !== null
          || current.perception.detectorReady !== null
          || Boolean(current.perception.statusMessage)
        const trackedPeople = trackingConnected ? current.trackedPeople : []
        if (trackingConnected !== current.perception.trackingConnected
          || occupancyConnected !== current.perception.occupancyConnected
          || !trackingConnected && current.trackedPeople.length
          || !statusFresh && hasStatus
          || clearRobot
          || changed) {
          return {
            ...current,
            robot: robotFresh ? current.robot : null,
            tableOccupancy,
            trackedPeople,
            perception: {
              ...current.perception,
              trackingConnected,
              occupancyConnected,
              rgbConnected: statusFresh ? current.perception.rgbConnected : null,
              depthConnected: statusFresh ? current.perception.depthConnected : null,
              detectorReady: statusFresh ? current.perception.detectorReady : null,
              statusMessage: statusFresh ? current.perception.statusMessage : '',
            },
          }
        }
        return current
      })
    }, 1000)

    return () => {
      active = false
      window.clearTimeout(mapTimeout)
      window.clearTimeout(scanTimeout)
      window.clearInterval(perceptionTimeout)
      window.clearTimeout(rgbTimeout)
      window.clearTimeout(depthTimeout)
      window.clearTimeout(cameraDeviceTimeout)
      window.clearTimeout(navigationTimeout)
      window.clearInterval(detectionTimeout)
      window.clearInterval(detectionAvailabilityInterval)
      for (const waiter of mapUpdateWaiters) {
        window.clearTimeout(waiter.timeout)
        waiter.reject(new Error('ROS connection closed while waiting for a fresh /map update.'))
      }
      mapUpdateWaiters.clear()
      subscriptions.forEach((topic) => topic.unsubscribe())
      semanticMapPublisher.unadvertise()
      initialPosePublisher.unadvertise()
      semanticMapPublisherRef.current = null
      initialPosePublisherRef.current = null
      mappingServicesRef.current = null
      depthMeasurementServiceRef.current = null
      ros.close()
    }
  }, [url])

  const connectionState = connection.url === url ? connection : { url, status: 'connecting', error: '' }
  const currentData = connection.url === url ? data : initialData
  const waitForMapUpdate = useCallback(() => new Promise((resolve, reject) => {
    const waiter = {
      resolve,
      reject,
      timeout: null,
    }
    waiter.timeout = window.setTimeout(() => {
      mapUpdateWaitersRef.current.delete(waiter)
      reject(new Error(
        'No new valid OccupancyGrid arrived on /map after the SLAM reset.',
      ))
    }, 10000)
    mapUpdateWaitersRef.current.add(waiter)
  }), [])
  const callMappingService = useCallback(async (key, request) => {
    if (connectionState.status !== 'connected') {
      throw new Error('Connect to the ROS bridge before using SLAM services.')
    }
    const service = mappingServicesRef.current?.[key]
    if (!service) {
      throw new Error(`SLAM service client ${key} is unavailable.`)
    }
    return new Promise((resolve, reject) => {
      service.callService(
        request,
        resolve,
        (error) => reject(new Error(
          (typeof error === 'string' ? error : error?.message)
          || `SLAM service ${key} failed.`,
        )),
        30,
      )
    })
  }, [connectionState.status])
  const measureDepthAtPixel = useCallback((request) => {
    if (connectionState.status !== 'connected') {
      return Promise.reject(new Error('Connect to the ROS bridge before measuring camera depth.'))
    }
    const service = depthMeasurementServiceRef.current
    if (!service) {
      return Promise.reject(new Error('The camera depth-measurement service is unavailable.'))
    }
    return new Promise((resolve, reject) => {
      service.callService(
        request,
        (response) => {
          if (response?.success !== true) {
            reject(new Error(response?.message || 'The depth point could not be measured.'))
            return
          }
          resolve(response)
        },
        (error) => reject(new Error(
          (typeof error === 'string' ? error : error?.message)
          || 'Camera depth-measurement service call failed.',
        )),
        5,
      )
    })
  }, [connectionState.status])
  const callMapStorage = useCallback(async (request) => {
    const response = await callMappingService('mapStorage', request)
    if (response?.success !== true) {
      throw new Error(response?.message || 'Map storage service failed.')
    }
    return response
  }, [callMappingService])
  const listStoredMaps = useCallback(async () => {
    const response = await callMapStorage({ operation: 'list' })
    return response.map_names || []
  }, [callMapStorage])
  const saveStoredMap = useCallback(async (name, map, displayColor) => {
    return saveStoredOccupancyMap(callMapStorage, name, map, displayColor)
  }, [callMapStorage])
  const loadStoredMap = useCallback(async (name) => {
    return loadStoredOccupancyMap(callMapStorage, name)
  }, [callMapStorage])
  const renameStoredMap = useCallback(async (name, newName) => {
    const response = await callMapStorage({ operation: 'rename', name, new_name: newName })
    return response.map_names || []
  }, [callMapStorage])
  const deleteStoredMap = useCallback(async (name) => {
    const response = await callMapStorage({ operation: 'delete', name })
    return response.map_names || []
  }, [callMapStorage])
  const startMapping = useCallback(async () => {
    return startMappingWorkflow(
      callMappingService,
      waitForMapUpdate,
      ensureMappingStack,
    )
  }, [callMappingService, waitForMapUpdate])
  const finishMapping = useCallback(
    () => callMappingService('slamPause', {}),
    [callMappingService],
  )
  const controlExploration = useCallback(async (operation) => {
    const response = await callMappingService('exploration', { operation })
    if (response?.success !== true) {
      throw new Error(response?.message || `Could not ${operation} exploration.`)
    }
    return response
  }, [callMappingService])
  const startExploration = useCallback(() => controlExploration('start'), [controlExploration])
  const checkExplorationReady = useCallback(
    () => controlExploration('check'),
    [controlExploration],
  )
  const pauseExploration = useCallback(() => controlExploration('pause'), [controlExploration])
  const resumeExploration = useCallback(() => controlExploration('resume'), [controlExploration])
  const stopExploration = useCallback(() => controlExploration('stop'), [controlExploration])
  const finishExploration = useCallback(() => controlExploration('finish'), [controlExploration])
  const explorationStatus = useCallback(() => controlExploration('status'), [controlExploration])
  const saveMapping = useCallback(async (filename) => {
    const mapResponse = await callMappingService('slamSaveMap', {
      name: { data: filename },
    })
    if (mapResponse?.result !== 0) {
      throw new Error(`Occupancy map save failed with result ${mapResponse?.result ?? 'unknown'}.`)
    }
    const graphResponse = await callMappingService('slamSerializeMap', { filename })
    if (graphResponse?.result !== 0) {
      throw new Error(`Occupancy map was saved, but SLAM pose-graph save failed with result ${graphResponse?.result ?? 'unknown'}.`)
    }
  }, [callMappingService])
  const loadMapping = useCallback(async (filename) => {
    const resetResponse = await callMappingService('slamReset', { pause_new_measurements: true })
    if (resetResponse?.result !== 0) {
      throw new Error(`Could not prepare SLAM Toolbox for restore; reset returned ${resetResponse?.result ?? 'unknown'}.`)
    }
    setData((current) => ({
      ...current,
      map: null,
      mapStatus: 'Waiting for the restored SLAM OccupancyGrid.',
    }))
    const response = await callMappingService('slamDeserializeMap', {
      filename,
      match_type: 1,
      initial_pose: { x: 0, y: 0, theta: 0 },
    })
    if (response?.result !== 0) {
      throw new Error(`SLAM was reset and paused, but pose-graph restore failed with result ${response?.result ?? 'unknown'}.`)
    }
  }, [callMappingService])
  const robot = currentData.robot
  const distance = robot?.mapPose && currentData.goal
    ? Math.hypot(currentData.goal.x - robot.mapPose.x, currentData.goal.y - robot.mapPose.y)
    : null
  const publishSemanticMap = useCallback((semanticMap) => {
    if (connectionState.status !== 'connected' || !semanticMapPublisherRef.current) {
      setData((current) => ({
        ...current,
        semanticMapSyncError: 'Connect to ROS before synchronizing table annotations.',
      }))
      return
    }
    const message = {
      frame_id: semanticMap.frame || 'map',
      map_signature: semanticMap.mapSignature || '',
      tables: semanticMap.tables.map((table) => ({
        table_id: table.id,
        x: table.x,
        y: table.y,
        width: table.width,
        length: table.length,
        yaw: table.yaw || 0,
        detection_status: table.detectionStatus || 'manual',
        confirmation_status: table.confirmationStatus || 'confirmed',
        chairs: (table.chairs || []).map(({ id, x, y, yaw }) => ({
          chair_id: id,
          x,
          y,
          yaw: yaw || 0,
        })),
      })),
    }
    try {
      semanticMapPublisherRef.current.publish({ data: JSON.stringify(message) })
      setData((current) => ({ ...current, semanticMapSyncError: '' }))
    } catch (error) {
      setData((current) => ({
        ...current,
        semanticMapSyncError: `Unable to synchronize table annotations: ${error.message}`,
      }))
    }
  }, [connectionState.status])
  const publishInitialPose = useCallback((pose, frameId = 'map') => {
    if (connectionState.status !== 'connected' || !initialPosePublisherRef.current) {
      throw new Error('Connect to ROS before publishing an initial pose.')
    }
    if (!Number.isFinite(pose?.x) || !Number.isFinite(pose?.y)
      || !Number.isFinite(pose?.yaw)) {
      throw new Error('The initial pose position or heading is invalid.')
    }
    const message = initialPoseMessage(pose, frameId)
    if (!message) throw new Error('The initial pose position or heading is invalid.')
    initialPosePublisherRef.current.publish(message)
  }, [connectionState.status])

  return {
    status: connectionState.status,
    connected: connectionState.status === 'connected',
    error: connectionState.error,
    data: { ...currentData, distance },
    semanticMapSyncError: currentData.semanticMapSyncError,
    publishSemanticMap,
    publishInitialPose,
    startMapping,
    finishMapping,
    startExploration,
    checkExplorationReady,
    pauseExploration,
    resumeExploration,
    stopExploration,
    finishExploration,
    explorationStatus,
    saveMapping,
    loadMapping,
    listStoredMaps,
    saveStoredMap,
    loadStoredMap,
    renameStoredMap,
    deleteStoredMap,
    measureDepthAtPixel,
    mousePosition,
    setMousePosition,
  }
}
