import { execFile, spawn } from 'node:child_process'
import { Buffer } from 'node:buffer'
import { createConnection } from 'node:net'
import {
  closeSync,
  existsSync,
  fstatSync,
  mkdirSync,
  openSync,
  readSync,
} from 'node:fs'
import { homedir } from 'node:os'
import { dirname, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'
import process from 'node:process'

const FRONTEND_DIR = dirname(fileURLToPath(import.meta.url))
const REPOSITORY_DIR = resolve(FRONTEND_DIR, '../..')
const STARTUP_TIMEOUT_MS = 90_000
const POLL_INTERVAL_MS = 1_000
const ROSBRIDGE_URL = 'ws://localhost:9090'

function isRosbridgeListening() {
  return new Promise((resolvePromise) => {
    let settled = false
    const socket = createConnection({ host: '127.0.0.1', port: 9090 })
    const finish = (listening) => {
      if (settled) return
      settled = true
      clearTimeout(timeout)
      socket.destroy()
      resolvePromise(listening)
    }
    const timeout = setTimeout(() => finish(false), 500)
    socket.once('connect', () => finish(true))
    socket.once('error', () => finish(false))
  })
}

function shellQuote(value) {
  return `'${String(value).replaceAll("'", "'\\''")}'`
}

function createPaths(home = homedir()) {
  return {
    rosSetup: '/opt/ros/jazzy/setup.bash',
    ydlidarSetup: resolve(home, 'ydlidar_ros2_ws/install/setup.bash'),
    workspaceSetup: resolve(REPOSITORY_DIR, 'ros2/install/setup.bash'),
    ydlidarParameters: resolve(
      home,
      'ydlidar_ros2_ws/src/ydlidar_ros2_driver/params/X2.yaml',
    ),
    gyroCalibration: resolve(
      REPOSITORY_DIR,
      'ros2/pengro_slam/calibration_reports/gemini2_stationary_gyro_20261128_verified.json',
    ),
    sensorExtrinsics: resolve(
      REPOSITORY_DIR,
      'ros2/pengro_slam/config/sensor_extrinsics_pending.yaml',
    ),
    logDirectory: resolve(home, '.local/state/pengro-mini-rviz/mapping'),
  }
}

function runRos(args, { timeoutMs = 15_000, paths } = {}) {
  const sources = [
    paths.rosSetup,
    paths.ydlidarSetup,
    paths.workspaceSetup,
  ].map((path) => `source ${shellQuote(path)}`).join(' && ')
  const command = `${sources} && exec ros2 ${args.map(shellQuote).join(' ')}`

  return new Promise((resolvePromise, reject) => {
    execFile(
      '/bin/bash',
      ['--noprofile', '--norc', '-c', command],
      { timeout: timeoutMs, maxBuffer: 2 * 1024 * 1024 },
      (error, stdout, stderr) => {
        if (error) {
          error.stdout = stdout
          error.stderr = stderr
          reject(error)
          return
        }
        resolvePromise(`${stdout}${stderr}`)
      },
    )
  })
}

function startManagedRosProcess(name, args, paths) {
  for (const path of [
    paths.rosSetup,
    paths.ydlidarSetup,
    paths.workspaceSetup,
  ]) {
    if (!existsSync(path)) {
      throw new Error(`ROS setup file is missing: ${path}`)
    }
  }
  mkdirSync(paths.logDirectory, { recursive: true })
  const logPath = resolve(paths.logDirectory, `${name}.log`)
  const logFd = openSync(logPath, 'a')
  const sources = [
    paths.rosSetup,
    paths.ydlidarSetup,
    paths.workspaceSetup,
  ].map((path) => `source ${shellQuote(path)}`).join(' && ')
  const command = `${sources} && exec ros2 ${args.map(shellQuote).join(' ')}`
  let child
  try {
    child = spawn(
      '/bin/bash',
      ['--noprofile', '--norc', '-c', command],
      {
        detached: true,
        stdio: ['ignore', logFd, logFd],
        env: process.env,
      },
    )
  } finally {
    closeSync(logFd)
  }
  child.unref()
  return { child, logPath }
}

function readLogTail(path, maxBytes = 4_096) {
  try {
    const fd = openSync(path, 'r')
    try {
      const size = fstatSync(fd).size
      const buffer = Buffer.alloc(Math.min(size, maxBytes))
      readSync(fd, buffer, 0, buffer.length, Math.max(0, size - buffer.length))
      return buffer.toString('utf8').trim()
    } finally {
      closeSync(fd)
    }
  } catch {
    return ''
  }
}

function nodeNames(output) {
  return new Set(
    output
      .split(/\r?\n/)
      .map((line) => line.trim())
      .filter((line) => /^\/[a-zA-Z0-9_./-]+$/.test(line)),
  )
}

function hasPublisher(output) {
  const match = output.match(/Publisher count:\s*(\d+)/i)
  return Boolean(match && Number(match[1]) > 0)
}

async function topicHasPublisher(topic, run) {
  try {
    return hasPublisher(await run(['topic', 'info', '--verbose', topic]))
  } catch (error) {
    const message = `${error?.stderr ?? ''}\n${error?.message ?? String(error)}`
    if (message.includes(`Unknown topic '${topic}'`)) return false
    throw error
  }
}

function hasAny(nodes, candidates) {
  return candidates.some((candidate) => nodes.has(candidate))
}

function parseReadiness(output) {
  const success = /success\s*=\s*True/i.test(output)
  const message = output.match(/message\s*=\s*'((?:\\.|[^'])*)'/i)?.[1]
  return { success, message: message?.replaceAll("\\'", "'") || '' }
}

export function createMappingProcessManager({
  paths = createPaths(),
  run = (args, options = {}) => runRos(args, { ...options, paths }),
  spawnProcess = (name, args) => startManagedRosProcess(name, args, paths),
  pathExists = existsSync,
  sleep = (milliseconds) => new Promise((resolvePromise) => {
    setTimeout(resolvePromise, milliseconds)
  }),
  rosbridgeProbe = isRosbridgeListening,
  startupTimeoutMs = STARTUP_TIMEOUT_MS,
} = {}) {
  const managedProcesses = new Map()
  let startInFlight
  let rosbridgeStartInFlight

  async function getNodes() {
    return nodeNames(await run(['node', 'list']))
  }

  function processFailure(name) {
    const managed = managedProcesses.get(name)
    if (!managed) return ''
    const { child, logPath } = managed
    if (managed.error) return `${name} could not start: ${managed.error}`
    if (child.exitCode === null && child.signalCode === null && !managed.error) {
      return ''
    }
    const logTail = readLogTail(logPath)
    return `${name} exited before readiness.${logTail ? ` Recent log: ${logTail}` : ''}`
  }

  async function start(name, args) {
    const existing = managedProcesses.get(name)
    if (existing && !processFailure(name)) return
    try {
      const handle = await spawnProcess(name, args)
      managedProcesses.set(name, handle)
      handle.child?.once?.('error', (error) => {
        handle.error = error.message
      })
    } catch (error) {
      throw new Error(`Could not start ${name}: ${error.message}`, { cause: error })
    }
  }

  async function waitForSensor(name, nodeIdentity, topic) {
    const deadline = Date.now() + startupTimeoutMs
    let nodePresent = false
    let publisherPresent = false
    let lastError = ''

    while (Date.now() < deadline) {
      const processError = processFailure(name)
      if (processError) throw new Error(processError)
      try {
        const nodes = await getNodes()
        nodePresent = nodes.has(nodeIdentity)
        publisherPresent = hasPublisher(
          await run(['topic', 'info', '--verbose', topic]),
        )
        if (nodePresent && publisherPresent) break
      } catch (error) {
        lastError = error.message
      }
      await sleep(POLL_INTERVAL_MS)
    }
    if (!nodePresent || !publisherPresent) {
      throw new Error(
        `${name} did not become ready: ${topic} publisher or ${nodeIdentity} `
        + `node is missing.${lastError ? ` ${lastError}` : ''}`,
      )
    }
    try {
      await run(
        ['topic', 'echo', '--once', '--qos-reliability', 'best_effort', topic],
        { timeoutMs: startupTimeoutMs },
      )
    } catch (error) {
      throw new Error(
        `${name} is present but ${topic} has no live messages: ${error.message}`,
        { cause: error },
      )
    }
  }

  function ydlidarCommand(nodes) {
    const hasLaserTransform = hasAny(nodes, [
      '/static_tf_pub_laser',
      '/static_tf_pub_laser_corrected',
    ])
    const hasCameraTransform = hasAny(nodes, [
      '/static_tf_pub_camera',
      '/static_tf_pub_camera_measured',
    ])
    if (!hasLaserTransform && !hasCameraTransform) {
      return [
        'launch',
        'ydlidar_ros2_driver',
        'ydlidar_launch.py',
        `params_file:=${paths.ydlidarParameters}`,
      ]
    }
    return [
      'run',
      'ydlidar_ros2_driver',
      'ydlidar_ros2_driver_node',
      '--ros-args',
      '--params-file',
      paths.ydlidarParameters,
    ]
  }

  async function ensureYdlidar(nodes) {
    let running = nodes.has('/ydlidar_ros2_driver_node')
    if (!running) {
      running = await topicHasPublisher('/scan', run)
    }
    if (!running) {
      if (!pathExists(paths.ydlidarParameters)) {
        throw new Error(`YDLIDAR X2 parameters are missing: ${paths.ydlidarParameters}`)
      }
      await start('ydlidar', ydlidarCommand(nodes))
    }
    await waitForSensor('ydlidar', '/ydlidar_ros2_driver_node', '/scan')
  }

  async function ensureGemini(nodes) {
    let running = nodes.has('/camera/camera')
    if (!running) {
      running = await topicHasPublisher('/camera/gyro/sample', run)
    }
    if (!running) {
      await start('gemini2', [
        'launch',
        'orbbec_camera',
        'gemini2.launch.py',
        'enable_accel:=true',
        'enable_gyro:=true',
        'accel_rate:=100hz',
        'gyro_rate:=100hz',
        'enable_sync_output_accel_gyro:=false',
        'enable_point_cloud:=false',
      ])
    }
    await waitForSensor('gemini2', '/camera/camera', '/camera/gyro/sample')
  }

  async function ensureRosbridge() {
    if (await rosbridgeProbe()) return
    const nodes = await getNodes()
    if (nodes.has('/rosbridge_websocket')) {
      throw new Error(
        `${ROSBRIDGE_URL} is unavailable while /rosbridge_websocket exists; `
        + 'refusing to start a duplicate bridge.',
      )
    }
    await start('rosbridge', [
      'launch',
      'rosbridge_server',
      'rosbridge_websocket_launch.xml',
    ])
    const deadline = Date.now() + startupTimeoutMs
    while (Date.now() < deadline) {
      const processError = processFailure('rosbridge')
      if (processError) throw new Error(processError)
      if (await rosbridgeProbe()) return
      await sleep(POLL_INTERVAL_MS)
    }
    throw new Error(`rosbridge did not become available at ${ROSBRIDGE_URL}`)
  }

  function ensureRosbridgeStack() {
    if (rosbridgeStartInFlight) return rosbridgeStartInFlight
    rosbridgeStartInFlight = ensureRosbridge()
    rosbridgeStartInFlight.then(() => {
      rosbridgeStartInFlight = undefined
    }, () => {
      rosbridgeStartInFlight = undefined
    })
    return rosbridgeStartInFlight
  }

  async function ensureFusionLaunch(nodes) {
    const fusionNodes = [
      '/CLaserOdometry2DNode',
      '/gemini_imu_conditioner',
      '/ekf_filter_node',
      '/slam_toolbox',
      '/pengro_slam_readiness',
      '/pengro_map_storage',
      '/pengro_explorer',
    ]
    const readinessIndependentNodes = [
      '/pengro_map_storage',
      '/pengro_explorer',
    ]
    const anyMappingNodes = fusionNodes.some((identity) => nodes.has(identity))
    if (!anyMappingNodes) {
      await start('fusion', [
        'launch',
        'pengro_slam',
        'pengro_slam.launch.py',
        'mapping_profile:=fusion',
        'ekf_inputs_validated:=true',
        'tf_geometry_validated:=true',
        'require_gemini_imu:=true',
        'gemini_imu_validated:=true',
        'gyro_axis_validated:=true',
        'fusion_activation_approved:=true',
        'imu_topic:=/camera/gyro/sample',
        'expected_imu_frame_id:=camera_gyro_optical_frame',
        `imu_calibration_file:=${paths.gyroCalibration}`,
        `sensor_extrinsics_file:=${paths.sensorExtrinsics}`,
        'launch_gemini2:=false',
        'launch_rviz:=false',
      ])
    } else {
      const missing = fusionNodes.filter((identity) => !nodes.has(identity))
      if (missing.length === 1 && missing[0] === '/gemini_imu_conditioner') {
        await start('conditioner', [
          'run',
          'pengro_slam',
          'imu_conditioner',
          '--ros-args',
          '-p',
          'input_topic:=/camera/gyro/sample',
          '-p',
          'output_topic:=/camera/gyro/calibrated',
          '-p',
          `calibration_file:=${paths.gyroCalibration}`,
          '-p',
          `sensor_extrinsics_file:=${paths.sensorExtrinsics}`,
          '-p',
          'expected_frame_id:=camera_gyro_optical_frame',
        ])
      }
    }
    const deadline = Date.now() + startupTimeoutMs
    let lastStatus = 'Fusion readiness service is not available yet.'
    while (Date.now() < deadline) {
      const processError = processFailure('fusion') || processFailure('conditioner')
      if (processError) throw new Error(processError)
      try {
        const currentNodes = await getNodes()
        const missing = fusionNodes.filter((identity) => !currentNodes.has(identity))
        const services = await run(['service', 'list'])
        if (services.split(/\r?\n/).some((line) => (
          line.trim() === '/pengro/slam/readiness'
        ))) {
          const response = parseReadiness(
            await run([
              'service',
              'call',
              '/pengro/slam/readiness',
              'std_srvs/srv/Trigger',
              '{}',
            ]),
          )
          const missingIndependent = readinessIndependentNodes.filter(
            (identity) => !currentNodes.has(identity),
          )
          if (response.success && !missingIndependent.length) return response
          if (response.success) {
            lastStatus = `Waiting for ROS nodes: ${missingIndependent.join(', ')}.`
          } else {
            lastStatus = response.message || 'SLAM readiness returned success=False.'
          }
        } else if (missing.length) {
          lastStatus = `Waiting for ROS nodes: ${missing.join(', ')}.`
        }
      } catch (error) {
        lastStatus = error.message
      }
      await sleep(POLL_INTERVAL_MS)
    }
    throw new Error(`Fusion mapping did not become ready: ${lastStatus}`)
  }

  async function ensure() {
    const nodes = await getNodes()
    await ensureYdlidar(nodes)
    const afterLidar = await getNodes()
    await ensureGemini(afterLidar)
    const afterSensors = await getNodes()
    return ensureFusionLaunch(afterSensors)
  }

  function ensureMappingStack() {
    if (startInFlight) return startInFlight
    startInFlight = ensure()
    startInFlight.then(() => {
      startInFlight = undefined
    }, () => {
      startInFlight = undefined
    })
    return startInFlight
  }

  return { ensureMappingStack, ensureRosbridgeStack }
}

function attachMappingApi(server, manager) {
  server.middlewares.use('/api/mapping/start', (request, response) => {
    if (request.method !== 'POST') {
      response.statusCode = 405
      response.setHeader('Allow', 'POST')
      response.end()
      return
    }
    const origin = request.headers.origin
    if (origin) {
      try {
        if (new URL(origin).host !== request.headers.host) {
          response.statusCode = 403
          response.end()
          return
        }
      } catch {
        response.statusCode = 403
        response.end()
        return
      }
    }
    manager.ensureMappingStack().then(
      (result) => {
        response.statusCode = 200
        response.setHeader('Content-Type', 'application/json')
        response.end(JSON.stringify({ success: true, ...result }))
      },
      (error) => {
        console.error(`[mapping process manager] ${error.message}`)
        response.statusCode = 503
        response.setHeader('Content-Type', 'application/json')
        response.end(JSON.stringify({ success: false, message: error.message }))
      },
    )
  })
}

export function mappingProcessManagerPlugin() {
  const manager = createMappingProcessManager()
  function configure(server) {
    attachMappingApi(server, manager)
    return manager.ensureRosbridgeStack().catch((error) => {
      console.error(`[mapping process manager] ${error.message}`)
    })
  }
  return {
    name: 'pengro-mapping-process-manager',
    configureServer(server) {
      return configure(server)
    },
    configurePreviewServer(server) {
      return configure(server)
    },
  }
}
