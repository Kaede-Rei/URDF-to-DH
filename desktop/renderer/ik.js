import { Matrix3, Matrix4, Vector3 } from 'three'

const transform = rows => new Matrix4().set(...rows.flat())
const clamp = (v, joint) => Math.max(joint.low, Math.min(joint.high, v))

function jointData(entry, axis) {
  const linear = entry.joint_type === 'prismatic'
  const continuous = entry.joint_type === 'continuous'
  return {
    origin: transform(entry.origin),
    axis: new Vector3(...entry.axis).normalize(),
    linear,
    // Scale linear and rotary steps to comparable fractions of travel
    scale: linear ? 0.15 : 1,
    low: continuous ? -Infinity : (axis?.limit?.lower ?? entry.q_min ?? -Infinity),
    high: continuous ? Infinity : (axis?.limit?.upper ?? entry.q_max ?? Infinity)
  }
}

// Joint origins and axes are expressed in the selected base before each joint moves
function forward(chain, q, jacobian = false) {
  const frame = chain.base.clone()
  const motion = new Matrix4()
  const columns = []
  const origins = []
  chain.joints.forEach((j, i) => {
    frame.multiply(j.origin)
    if (jacobian) {
      columns.push(j.axis.clone().transformDirection(frame).multiplyScalar(j.scale))
      origins.push(new Vector3().setFromMatrixPosition(frame))
    }
    if (j.linear) motion.makeTranslation(j.axis.clone().multiplyScalar(q[i]))
    else motion.makeRotationAxis(j.axis, q[i])
    frame.multiply(motion)
  })
  const tcp = new Vector3().setFromMatrixPosition(frame.multiply(chain.tool))
  columns.forEach((column, i) => {
    if (!chain.joints[i].linear) column.cross(tcp.clone().sub(origins[i]))
  })
  return { tcp, columns }
}

// Damped right inverse Jᵀ (J Jᵀ + λ² I)⁻¹ with an active set at the travel limits
function step(joints, q, columns, error) {
  const blocked = new Set()
  for (;;) {
    let xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0
    columns.forEach(({ x, y, z }, i) => {
      if (blocked.has(i)) return
      xx += x * x
      xy += x * y
      xz += x * z
      yy += y * y
      yz += y * z
      zz += z * z
    })
    const damping = Math.max(1e-16, (xx + yy + zz) * 1e-6)
    const inverse = new Matrix3().set(
      xx + damping, xy, xz,
      xy, yy + damping, yz,
      xz, yz, zz + damping
    ).invert()
    const correction = error.clone().applyMatrix3(inverse)
    const count = blocked.size
    let peak = 0
    const dq = columns.map((column, i) => {
      if (blocked.has(i)) return 0
      const d = column.dot(correction)
      const j = joints[i]
      if ((q[i] <= j.low && d < 0) || (q[i] >= j.high && d > 0)) blocked.add(i)
      if (!j.linear) peak = Math.max(peak, Math.abs(d))
      return d * j.scale
    })
    if (count === blocked.size) return dq.map(d => d * Math.min(1, 0.32 / peak))
  }
}

// Translation in base coordinates, metres, with free orientation and no hardware output
export function solvePosition(nativeModel, axes, startQ, delta) {
  const chain = {
    base: transform(nativeModel.model_base_transform),
    tool: transform(nativeModel.model_tool_transform),
    joints: nativeModel.entries.map((entry, i) => jointData(entry, axes[i]))
  }
  const { joints } = chain
  let q = joints.map((j, i) => clamp(Number.isFinite(startQ[i]) ? startQ[i] : 0, j))
  const offset = delta?.isVector3 ? delta : new Vector3().fromArray(delta)
  if (!Number.isFinite(offset.lengthSq()) || offset.lengthSq() === 0) return q
  const target = forward(chain, q).tcp.add(offset)
  let distance = offset.length()
  const improve = seed => {
    const { tcp, columns } = forward(chain, seed, true)
    const dq = step(joints, seed, columns, target.clone().sub(tcp))
    for (let fraction = 1; fraction >= 1 / 64; fraction /= 2) {
      const next = seed.map((v, i) => clamp(v + fraction * dq[i], joints[i]))
      const residual = forward(chain, next).tcp.distanceTo(target)
      if (residual < distance) {
        q = next
        distance = residual
        return true
      }
    }
    return false
  }
  let triedBend = false
  for (let iteration = 0; iteration < 32 && distance > 1e-7; iteration++) {
    const before = distance
    if (improve(q) && before - distance > before * 1e-10) continue
    // At full extension an inward displacement may be perpendicular to every column
    // Probe a small bend, accepting it only if the resulting step improves the TCP
    if (triedBend) break
    triedBend = true
    let moved = false
    for (let i = 0; i < joints.length && !moved; i++) {
      if (joints[i].linear) continue
      for (const sign of [1, -1]) {
        const seed = q.slice()
        seed[i] = clamp(q[i] + sign * 0.04, joints[i])
        if (seed[i] !== q[i] && improve(seed)) {
          moved = true
          break
        }
      }
    }
    if (!moved) break
  }
  return q
}
