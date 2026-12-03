export const ROS_TOPICS = {
  map: { name: '/map', messageType: 'nav_msgs/msg/OccupancyGrid' },
  scan: { name: '/scan', messageType: 'sensor_msgs/msg/LaserScan' },
  rgbImage: { name: '/camera/color/image_raw/compressed', messageType: 'sensor_msgs/msg/CompressedImage' },
  rgbCameraInfo: { name: '/camera/color/camera_info', messageType: 'sensor_msgs/msg/CameraInfo' },
  depthImage: { name: '/camera/depth/image_raw', messageType: 'sensor_msgs/msg/Image' },
  depthVisualization: { name: '/camera/depth/visualization/compressed', messageType: 'sensor_msgs/msg/CompressedImage' },
  depthCameraInfo: { name: '/camera/depth/camera_info', messageType: 'sensor_msgs/msg/CameraInfo' },
  cameraDeviceStatus: { name: '/camera/device_status', messageType: 'orbbec_camera_msgs/msg/DeviceStatus' },
  odom: { name: '/odom', messageType: 'nav_msgs/msg/Odometry' },
  tf: { name: '/tf', messageType: 'tf2_msgs/msg/TFMessage' },
  tfStatic: {
    name: '/tf_static',
    messageType: 'tf2_msgs/msg/TFMessage',
    subscriptionQueueLength: 100,
    subscriptionQos: {
      history: 'keep_last',
      depth: 100,
      reliability: 'reliable',
      durability: 'transient_local',
    },
  },
  amclPose: { name: '/amcl_pose', messageType: 'geometry_msgs/msg/PoseWithCovarianceStamped' },
  initialPose: { name: '/initialpose', messageType: 'geometry_msgs/msg/PoseWithCovarianceStamped' },
  path: { name: '/plan', messageType: 'nav_msgs/msg/Path' },
  goal: { name: '/goal_pose', messageType: 'geometry_msgs/msg/PoseStamped' },
  navigationStatus: { name: '/navigate_to_pose/_action/status', messageType: 'action_msgs/msg/GoalStatusArray' },
  perceptionStatus: { name: '/pengro/perception/status', messageType: 'pengro_perception_msgs/msg/PerceptionStatus' },
  tableOccupancy: { name: '/pengro/perception/table_occupancy', messageType: 'pengro_perception_msgs/msg/TableOccupancyArray' },
  trackedPeople: { name: '/pengro/perception/tracked_people', messageType: 'pengro_perception_msgs/msg/TrackedPersonArray' },
  detections: { name: '/pengro/detections', messageType: 'pengro_interfaces/msg/ObjectDetectionArray' },
  detectionMarkers: { name: '/pengro/detections/markers', messageType: 'visualization_msgs/msg/MarkerArray' },
  semanticMap: { name: '/pengro/semantic_map', messageType: 'std_msgs/msg/String' },
}

export function configureTopicSubscriptionQos(topic, qos) {
  const sendSubscribe = topic.callForSubscribeAndAdvertise
  topic.callForSubscribeAndAdvertise = (message) => sendSubscribe({ ...message, qos })
}

export const ROS_SERVICES = {
  publishers: {
    name: '/rosapi/publishers',
    serviceType: 'rosapi_msgs/srv/Publishers',
  },
  slamReset: {
    name: '/slam_toolbox/reset',
    serviceType: 'slam_toolbox/srv/Reset',
  },
  slamPause: {
    name: '/slam_toolbox/pause_new_measurements',
    serviceType: 'slam_toolbox/srv/Pause',
  },
  slamSaveMap: {
    name: '/slam_toolbox/save_map',
    serviceType: 'slam_toolbox/srv/SaveMap',
  },
  slamSerializeMap: {
    name: '/slam_toolbox/serialize_map',
    serviceType: 'slam_toolbox/srv/SerializePoseGraph',
  },
  slamDeserializeMap: {
    name: '/slam_toolbox/deserialize_map',
    serviceType: 'slam_toolbox/srv/DeserializePoseGraph',
  },
  slamReadiness: {
    name: '/pengro/slam/readiness',
    serviceType: 'std_srvs/srv/Trigger',
  },
  mapStorage: {
    name: '/pengro/map_storage',
    serviceType: 'pengro_interfaces/srv/ManageOccupancyMap',
  },
  measureDepth: {
    name: '/pengro/camera/measure_depth',
    serviceType: 'pengro_interfaces/srv/MeasureDepth',
  },
  exploration: {
    name: '/pengro/exploration',
    serviceType: 'pengro_interfaces/srv/ManageExploration',
  },
  serviceDiscovery: {
    name: '/rosapi/services',
    serviceType: 'rosapi_msgs/srv/Services',
  },
}
