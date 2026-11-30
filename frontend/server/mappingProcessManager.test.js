import assert from 'node:assert/strict'
import test from 'node:test'
import { createMappingProcessManager } from './mappingProcessManager.js'

const PATHS = {
  ydlidarParameters: '/robot/ydlidar/X2.yaml',
  gyroCalibration: '/robot/gyro.json',
  sensorExtrinsics: '/robot/extrinsics.yaml',
}

function createHarness(
  initialNodes = [],
  { bridgeReady = false, readinessServiceAvailable = false } = {},
) {
  const nodes = new Set(initialNodes)
  const starts = []
  const calls = []
  let rosbridgeReady = bridgeReady
  let readinessAvailable = readinessServiceAvailable
  const manager = createMappingProcessManager({
    paths: PATHS,
    sleep: async () => {},
    pathExists: () => true,
    rosbridgeProbe: async () => rosbridgeReady,
    startupTimeoutMs: 10,
    run: async (args) => {
      calls.push(args)
      if (args[0] === 'node') return [...nodes].join('\n')
      if (args[0] === 'topic' && args[1] === 'info') {
        const topic = args.at(-1)
        const present = topic === '/scan'
          ? nodes.has('/ydlidar_ros2_driver_node')
          : nodes.has('/camera/camera')
        if (!present) throw new Error(`Unknown topic '${topic}'`)
        return `Publisher count: ${present ? 1 : 0}`
      }
      if (args[0] === 'topic' && args[1] === 'echo') return 'message received'
      if (args[0] === 'service' && args[1] === 'list') {
        return readinessAvailable || nodes.has('/pengro_slam_readiness')
          ? '/pengro/slam/readiness'
          : ''
      }
      if (args[0] === 'service' && args[1] === 'call') {
        return 'Trigger_Response(success=True, message=\'ready\')'
      }
      throw new Error(`Unexpected ROS command: ${args.join(' ')}`)
    },
    spawnProcess: async (name, args) => {
      starts.push({ name, args })
      if (name === 'ydlidar') nodes.add('/ydlidar_ros2_driver_node')
      if (name === 'gemini2') nodes.add('/camera/camera')
      if (name === 'conditioner') nodes.add('/gemini_imu_conditioner')
      if (name === 'rosbridge') rosbridgeReady = true
      if (name === 'fusion') {
        readinessAvailable = true
        for (const node of [
          '/CLaserOdometry2DNode',
          '/gemini_imu_conditioner',
          '/ekf_filter_node',
          '/slam_toolbox',
          '/pengro_slam_readiness',
          '/pengro_map_storage',
          '/pengro_explorer',
        ]) nodes.add(node)
      }
      return { child: { exitCode: null, signalCode: null }, logPath: '' }
    },
  })
  return { manager, nodes, starts, calls }
}

test('Vite startup starts rosbridge when its WebSocket endpoint is unavailable', async () => {
  const { manager, starts } = createHarness()

  await manager.ensureRosbridgeStack()

  assert.deepEqual(starts, [{
    name: 'rosbridge',
    args: ['launch', 'rosbridge_server', 'rosbridge_websocket_launch.xml'],
  }])
})

test('Vite startup adopts an existing rosbridge endpoint without duplication', async () => {
  const { manager, starts } = createHarness([], { bridgeReady: true })

  await manager.ensureRosbridgeStack()

  assert.deepEqual(starts, [])
})

test('Start Mapping starts missing sensors before the fixed fusion profile', async () => {
  const { manager, starts } = createHarness()
  const result = await manager.ensureMappingStack()

  assert.deepEqual(starts.map(({ name }) => name), [
    'ydlidar',
    'gemini2',
    'fusion',
  ])
  assert.deepEqual(result, { success: true, message: 'ready' })
  assert.equal(starts[0].args[1], 'ydlidar_ros2_driver')
  assert.ok(starts[1].args.includes('enable_gyro:=true'))
  assert.ok(starts[2].args.includes('mapping_profile:=fusion'))
  assert.ok(starts[2].args.includes('launch_gemini2:=false'))
})

test('Start Mapping adopts existing sensors and does not launch duplicates', async () => {
  const { manager, starts } = createHarness([
    '/ydlidar_ros2_driver_node',
    '/camera/camera',
  ])

  await manager.ensureMappingStack()

  assert.deepEqual(starts.map(({ name }) => name), ['fusion'])
})

test('Start Mapping adopts a healthy existing fusion stack without launching', async () => {
  const { manager, starts } = createHarness([
    '/ydlidar_ros2_driver_node',
    '/camera/camera',
    '/CLaserOdometry2DNode',
    '/gemini_imu_conditioner',
    '/ekf_filter_node',
    '/slam_toolbox',
    '/pengro_slam_readiness',
    '/pengro_map_storage',
    '/pengro_explorer',
  ])

  await manager.ensureMappingStack()

  assert.deepEqual(starts, [])
})

test('Start Mapping trusts successful readiness when the ROS graph omits core node names', async () => {
  const { manager, starts, calls } = createHarness([
    '/ydlidar_ros2_driver_node',
    '/camera/camera',
    '/gemini_imu_conditioner',
    '/ekf_filter_node',
    '/pengro_map_storage',
    '/pengro_explorer',
  ], { readinessServiceAvailable: true })

  const result = await manager.ensureMappingStack()

  assert.deepEqual(result, { success: true, message: 'ready' })
  assert.deepEqual(starts, [])
  assert.ok(calls.some((args) => (
    args[0] === 'service' && args[1] === 'call'
  )))
})

test('Start Mapping restores only a missing conditioner in an existing fusion stack', async () => {
  const { manager, starts } = createHarness([
    '/ydlidar_ros2_driver_node',
    '/camera/camera',
    '/CLaserOdometry2DNode',
    '/ekf_filter_node',
    '/slam_toolbox',
    '/pengro_slam_readiness',
    '/pengro_map_storage',
    '/pengro_explorer',
  ])

  await manager.ensureMappingStack()

  assert.deepEqual(starts.map(({ name }) => name), ['conditioner'])
  assert.ok(starts[0].args.includes('imu_conditioner'))
})

test('Start Mapping does not start duplicate mapping nodes when a stack is partial', async () => {
  const { manager, starts } = createHarness([
    '/ydlidar_ros2_driver_node',
    '/camera/camera',
    '/slam_toolbox',
  ])

  await assert.rejects(manager.ensureMappingStack(), /Fusion mapping did not become ready/)
  assert.deepEqual(starts, [])
})

test('concurrent process-manager requests share one startup sequence', async () => {
  const { manager, starts } = createHarness()
  const first = manager.ensureMappingStack()
  const second = manager.ensureMappingStack()

  await Promise.all([first, second])

  assert.deepEqual(starts.map(({ name }) => name), [
    'ydlidar',
    'gemini2',
    'fusion',
  ])
})
