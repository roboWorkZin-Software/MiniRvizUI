export function getDetectionStatusPresentation({
  bridgeConnected,
  detectionStatus,
  detections = [],
  mapReady,
  sensorFrame = '',
}) {
  if (!bridgeConnected) {
    return { className: 'detection-disconnected', label: 'ROS BRIDGE DISCONNECTED' }
  }

  if (detectionStatus?.state === 'invalid') {
    return { className: 'detection-invalid', label: 'INVALID /pengro/detections MESSAGE' }
  }
  if (detectionStatus?.state === 'stale') {
    return { className: 'detection-stale', label: '/pengro/detections STALE' }
  }
  if (detectionStatus?.state === 'waiting_for_transform'
    && (mapReady || detections.length === 0)) {
    const sourceFrame = detectionStatus.waitingForFrames?.join(', ')
      || detectionStatus.sourceFrame
    return {
      className: 'detection-waiting_for_transform',
      label: `WAITING FOR TF · ${sourceFrame} -> ${detectionStatus.targetFrame}`,
    }
  }
  if (!detectionStatus?.topicConnected) {
    if (detectionStatus?.topicAvailable === false) {
      return {
        className: 'detection-waiting',
        label: 'DETECTION TOPIC UNAVAILABLE · NO /pengro/detections PUBLISHER',
      }
    }
    if (detectionStatus?.topicAvailable === true) {
      return {
        className: 'detection-waiting',
        label: 'DETECTION TOPIC AVAILABLE · WAITING FOR FIRST MESSAGE',
      }
    }
    return {
      className: 'detection-waiting',
      label: 'ROS BRIDGE CONNECTED · WAITING FOR /pengro/detections',
    }
  }
  if (!mapReady && detections.length === 0
    && detectionStatus?.receivedObjectCount > 0) {
    return {
      className: 'detection-waiting_for_map',
      label: 'DETECTIONS LIVE · WAITING FOR MAP OR SENSOR-FRAME TF',
    }
  }
  if (detectionStatus?.invalidCount > 0
    && detectionStatus?.receivedObjectCount === 0) {
    return {
      className: 'detection-invalid',
      label: `NO VALID DETECTIONS · ${detectionStatus.invalidCount} INVALID`,
    }
  }

  const tableCount = detections.filter(
    (detection) => detection.classification === 'Possible Table',
  ).length
  const rectangularCount = detections.filter(
    (detection) => detection.classification !== 'Possible Table',
  ).length
  let label
  if (tableCount > 0) {
    label = `POSSIBLE TABLES DETECTED · ${tableCount}`
    if (rectangularCount > 0) label += ` · OTHER RECTANGLES ${rectangularCount}`
  } else if (rectangularCount > 0) {
    label = `RECTANGULAR OBJECTS DETECTED · ${rectangularCount} · NO TABLES`
  } else {
    label = 'NO TABLES DETECTED · /pengro/detections LIVE'
  }

  if (!mapReady) {
    label += ` · SENSOR FRAME${sensorFrame ? ` ${sensorFrame}` : ''}`
  }
  if (!detectionStatus.markerTopicConnected && detections.length > 0) {
    label += ' · MARKERS WAITING; USING DETECTION BOUNDARIES'
  }
  if ((detectionStatus?.invalidCount || 0) > 0) {
    label += ` · FRONTEND REJECTED ${detectionStatus.invalidCount}`
  }
  return { className: 'detection-live', label }
}
