import { useRef } from 'react'
import { useFrame } from '@react-three/fiber'
import * as THREE from 'three'
import type { Ref } from 'react'

export type PenguinDeliveryRobotProps = {
  isWaving: boolean
  traysExtended: boolean
  isHappy: boolean
  ledColor: string
}

function Foot({ x, rotation }: { x: number; rotation: number }) {
  return (
    <mesh
      position={[x, 0.11, 0.68]}
      rotation={[0, rotation, 0]}
      scale={[1.3, 0.45, 0.9]}
      castShadow
    >
      <sphereGeometry args={[0.14, 24, 16]} />
      <meshPhysicalMaterial color="#ffc400" roughness={0.25} clearcoat={0.6} />
    </mesh>
  )
}

function Flipper({
  side,
  pivotRef,
}: {
  side: number
  pivotRef: Ref<THREE.Group>
}) {
  return (
    <group ref={pivotRef} position={[side * 0.66, 1.78, 0.05]}>
      <mesh
        position={[side * 0.14, -0.36, 0.05]}
        rotation={[0, 0, side * 0.36]}
        scale={[0.45, 3.1, 0.85]}
        castShadow
      >
        <sphereGeometry args={[0.16, 24, 24]} />
        <meshPhysicalMaterial color="#141416" roughness={0.15} metalness={0.15} clearcoat={0.9} />
      </mesh>
      <mesh
        position={[side * 0.15, -0.36, 0.12]}
        rotation={[0, 0, side * 0.36]}
        scale={[0.32, 3.05, 0.4]}
      >
        <sphereGeometry args={[0.155, 24, 24]} />
        <meshPhysicalMaterial color="#ffc400" roughness={0.25} clearcoat={0.6} />
      </mesh>
    </group>
  )
}

function FoodPlate({ x }: { x: number }) {
  return (
    <group position={[x, 0.02, 0.04]}>
      <mesh position={[0, 0.02, 0]} castShadow>
        <cylinderGeometry args={[0.18, 0.12, 0.03, 28]} />
        <meshPhysicalMaterial color="#ffffff" roughness={0.1} clearcoat={1} />
      </mesh>
      <mesh position={[0, 0.05, 0]} scale={[1.1, 0.45, 1.1]}>
        <sphereGeometry args={[0.12, 16, 12]} />
        <meshStandardMaterial color="#c67d3b" roughness={0.8} />
      </mesh>
      <mesh position={[0, 0.09, 0]}>
        <sphereGeometry args={[0.035, 12, 10]} />
        <meshStandardMaterial color="#3b8c3b" roughness={0.7} />
      </mesh>
    </group>
  )
}

function Tray({ y, foodCount }: { y: number; foodCount: number }) {
  const platePositions = foodCount === 2 ? [-0.18, 0.18] : foodCount === 1 ? [0] : []

  return (
    <group position={[0, y, 0.54]}>
      <mesh scale={[1.05, 1, 0.85]} castShadow>
        <cylinderGeometry args={[0.46, 0.44, 0.04, 32]} />
        <meshPhysicalMaterial color="#141416" roughness={0.15} metalness={0.15} clearcoat={0.9} />
      </mesh>
      {platePositions.map((x) => <FoodPlate key={x} x={x} />)}
    </group>
  )
}

export default function PenguinDeliveryRobot({
  isWaving,
  traysExtended,
  isHappy,
  ledColor,
}: PenguinDeliveryRobotProps) {
  const robotRef = useRef<THREE.Group | null>(null)
  const leftFlipperRef = useRef<THREE.Group | null>(null)
  const rightFlipperRef = useRef<THREE.Group | null>(null)
  const traysRef = useRef<THREE.Group | null>(null)
  const leftEyeRef = useRef<THREE.Group | null>(null)
  const rightEyeRef = useRef<THREE.Group | null>(null)

  useFrame(({ clock }, delta) => {
    const time = clock.getElapsedTime()
    const damp = THREE.MathUtils.damp

    if (robotRef.current) {
      robotRef.current.position.y = Math.sin(time * 2) * 0.015
    }

    if (leftFlipperRef.current && rightFlipperRef.current) {
      const leftTarget = isWaving ? Math.sin(time * 6) * 0.45 - 0.3 : 0
      const rightTarget = isWaving ? -Math.sin(time * 6) * 0.45 + 0.3 : 0
      leftFlipperRef.current.rotation.z = damp(leftFlipperRef.current.rotation.z, leftTarget, 8, delta)
      rightFlipperRef.current.rotation.z = damp(rightFlipperRef.current.rotation.z, rightTarget, 8, delta)
    }

    if (traysRef.current) {
      const target = traysExtended ? 0.24 : 0
      traysRef.current.position.z = damp(traysRef.current.position.z, target, 8, delta)
    }

    const blinking = time % 3.6 < 0.14
    const eyeTarget = isHappy ? 0.45 : blinking ? 0.08 : 1
    for (const eye of [leftEyeRef.current, rightEyeRef.current]) {
      if (eye) eye.scale.y = damp(eye.scale.y, eyeTarget, 18, delta)
    }
  })

  return (
    <group ref={robotRef}>
      <mesh position={[0, 0.14, 0]} castShadow>
        <cylinderGeometry args={[0.76, 0.72, 0.24, 48]} />
        <meshPhysicalMaterial color="#141416" roughness={0.15} metalness={0.15} clearcoat={0.9} />
      </mesh>

      <mesh position={[0, 0.24, 0]} rotation={[Math.PI / 2, 0, 0]}>
        <torusGeometry args={[0.755, 0.022, 16, 64]} />
        <meshStandardMaterial color={ledColor} emissive={ledColor} emissiveIntensity={2.2} roughness={0.2} />
      </mesh>

      <Foot x={-0.26} rotation={0.2} />
      <Foot x={0.26} rotation={-0.2} />

      <mesh position={[0, 1.23, 0]} castShadow>
        <cylinderGeometry args={[0.54, 0.76, 1.95, 48]} />
        <meshPhysicalMaterial color="#f8f9fa" roughness={0.18} metalness={0.05} clearcoat={0.8} />
      </mesh>

      <mesh position={[0, 1.24, 0]} rotation={[0, Math.PI, 0]} castShadow>
        <cylinderGeometry args={[0.55, 0.77, 1.88, 48, 1, false, Math.PI * 0.72, Math.PI * 1.56]} />
        <meshPhysicalMaterial color="#141416" roughness={0.15} metalness={0.15} clearcoat={0.9} />
      </mesh>

      <mesh position={[0, 1.15, 0.36]}>
        <boxGeometry args={[0.86, 1.38, 0.55]} />
        <meshStandardMaterial color="#0d0d0f" roughness={0.6} metalness={0.1} />
      </mesh>

      <mesh position={[0, 2.34, 0.02]} scale={[1.02, 0.85, 0.95]} castShadow>
        <sphereGeometry args={[0.54, 48, 32]} />
        <meshPhysicalMaterial color="#f8f9fa" roughness={0.18} metalness={0.05} clearcoat={0.8} />
      </mesh>

      <mesh position={[0, 2.35, 0.33]} scale={[0.95, 0.68, 0.55]}>
        <sphereGeometry args={[0.46, 36, 24]} />
        <meshPhysicalMaterial color="#141416" roughness={0.15} metalness={0.15} clearcoat={0.9} />
      </mesh>

      <group position={[0, 2.37, 0.58]}>
        {[-0.15, 0.15].map((x, index) => (
          <group
            key={x}
            ref={index === 0 ? leftEyeRef : rightEyeRef}
            position={[x, 0.02, 0]}
          >
            <mesh>
              <torusGeometry args={[0.068, 0.024, 16, 32]} />
              <meshStandardMaterial color="#ffffff" emissive="#dbeafe" emissiveIntensity={1.2} />
            </mesh>
            <mesh position={[0, 0, 0.005]}>
              <circleGeometry args={[0.05, 24]} />
              <meshPhysicalMaterial color="#141416" roughness={0.15} metalness={0.15} clearcoat={0.9} />
            </mesh>
          </group>
        ))}
        <mesh position={[0, -0.06, 0.01]} scale={[1.2, 0.75, 0.7]}>
          <sphereGeometry args={[0.055, 20, 16]} />
          <meshPhysicalMaterial color="#ffc400" roughness={0.25} clearcoat={0.6} />
        </mesh>
      </group>

      <Flipper side={-1} pivotRef={leftFlipperRef} />
      <Flipper side={1} pivotRef={rightFlipperRef} />

      <group ref={traysRef}>
        <Tray y={1.52} foodCount={2} />
        <Tray y={1.12} foodCount={1} />
        <Tray y={0.72} foodCount={0} />
      </group>
    </group>
  )
}
