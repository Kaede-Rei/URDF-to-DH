import { MathUtils, Quaternion, Spherical, Vector3 } from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { prefersReducedMotion } from './motion.js'

const { clamp } = MathUtils

// 与 SerialArm-Core 相机相同的弹簧，质量 1、刚度 480、阻尼 44
// 特征根为 −20 和 −24，用解析解保持不同帧间隔下的位置与速度连续
function advance(axis, dt) {
  const offset = axis.value - axis.goal
  const slow = (axis.velocity + 24 * offset) / 4
  const a = slow * Math.exp(-20 * dt)
  const b = (offset - slow) * Math.exp(-24 * dt)
  axis.value = axis.goal + a + b
  axis.velocity = -20 * a - 24 * b
  return Math.abs(a + b) < 1e-5 && Math.abs(axis.velocity) < 1e-4
}

const axis = value => ({ value, goal: value, velocity: 0 })

export class CameraMotion {
  constructor(camera, element, redraw, onInput) {
    this.camera = camera
    this.redraw = redraw
    this.onInput = onInput
    this.up = new Quaternion().setFromUnitVectors(camera.up, new Vector3(0, 1, 0))
    this.inverse = this.up.clone().invert()
    const controls = this.controls = new OrbitControls(camera, element)
    controls.dampingFactor = .09
    controls.enableDamping = !prefersReducedMotion()
    controls.screenSpacePanning = true
    controls.zoomToCursor = true
    controls.minPolarAngle = .001
    controls.maxPolarAngle = Math.PI - .001
    controls.mouseButtons.MIDDLE = controls.mouseButtons.RIGHT
    controls.addEventListener('start', () => {
      this.dragging = true
      this.flight = this.zoom = null
    })
    controls.addEventListener('end', () => { this.dragging = false })
    controls.addEventListener('change', () => {
      if (this.syncing) return
      this.coasting = controls.enableDamping
      if (this.dragging) onInput()
      redraw()
    })
    // 拖动位移可能小于 OrbitControls 的世界坐标阈值，细微输入也要唤醒下一帧
    this.pointer = () => {
      if (!this.dragging) return
      this.coasting = controls.enableDamping
      onInput()
      redraw()
    }
    this.lastPosition = new Vector3()
    this.lastTarget = new Vector3()
    element.addEventListener('pointermove', this.pointer)
    this.wheel = event => this.onWheel(event)
    element.addEventListener('wheel', this.wheel, { capture: true, passive: false })
    this.system = matchMedia('(prefers-reduced-motion: reduce)')
    this.preference = () => {
      const damping = !prefersReducedMotion()
      if (controls.enableDamping === damping) return
      if (!damping) {
        if (this.flight || this.zoom) this.finish()
        this.stop()
      }
      controls.enableDamping = damping
      redraw()
    }
    this.system.addEventListener('change', this.preference)
    this.observer = new MutationObserver(this.preference)
    this.observer.observe(document.documentElement, { attributes: true, attributeFilter: ['class'] })
  }

  // 清掉 OrbitControls 的剩余惯性，保留用户正在看的那一帧
  stop() {
    this.flight = this.zoom = null
    const { camera, controls } = this
    const position = camera.position.clone(), target = controls.target.clone()
    this.syncing = true
    controls.enableDamping = false
    controls.update()
    camera.position.copy(position)
    controls.target.copy(target)
    controls.update()
    controls.enableDamping = !prefersReducedMotion()
    this.syncing = this.coasting = false
    camera.updateMatrixWorld()
  }

  move(direction, distance, target, immediate = false) {
    const { camera, controls } = this
    if (!this.flight) {
      this.stop()
      const current = new Spherical().setFromVector3(camera.position.clone().sub(controls.target).applyQuaternion(this.up))
      this.flight = [current.theta, current.phi, Math.log(Math.max(current.radius, 1e-6)), ...controls.target.toArray()].map(axis)
    }
    // 方位角走最短弧，距离在对数空间内插，切换到背面时不会穿过实体
    const next = new Spherical().setFromVector3(direction.clone().applyQuaternion(this.up))
    const start = this.flight[0].value
    const turn = next.theta - start
    const goals = [
      start + Math.atan2(Math.sin(turn), Math.cos(turn)),
      clamp(next.phi, controls.minPolarAngle, controls.maxPolarAngle),
      Math.log(clamp(distance, controls.minDistance, controls.maxDistance)),
      ...target.toArray(),
    ]
    this.flight.forEach((a, i) => { a.goal = goals[i] })
    if (immediate || prefersReducedMotion()) this.finish()
    this.redraw()
  }

  onWheel(event) {
    const { controls, camera } = this
    if (!controls.enabled || !controls.enableZoom) return
    event.preventDefault()
    event.stopImmediatePropagation()
    if (this.dragging) return
    const rect = controls.domElement.getBoundingClientRect()
    const unit = event.deltaMode === 1 ? 16 : event.deltaMode === 2 ? rect.height : 1
    const delta = event.deltaY * unit
    if (!Number.isFinite(delta) || !delta || !rect.width || !rect.height) return
    if (!this.zoom) {
      this.stop()
      this.zoom = axis(Math.log(camera.position.distanceTo(controls.target)))
    }
    this.onInput()
    this.zoom.goal = clamp(this.zoom.goal + clamp(delta, -150, 150) * .0025 * controls.zoomSpeed,
      Math.log(controls.minDistance), Math.log(controls.maxDistance))
    // 将光标射线归一到目标平面的深度，缩放时锁住光标下的点
    this.forward = camera.getWorldDirection(new Vector3())
    this.ray = new Vector3((event.clientX - rect.left) * 2 / rect.width - 1,
      1 - (event.clientY - rect.top) * 2 / rect.height, .5).unproject(camera).sub(camera.position)
    this.ray.divideScalar(this.forward.dot(this.ray))
    if (prefersReducedMotion()) this.finish()
    this.redraw()
  }

  apply() {
    const { controls, camera } = this
    if (this.zoom) {
      const distance = clamp(Math.exp(this.zoom.value), controls.minDistance, controls.maxDistance)
      const previous = camera.position.distanceTo(controls.target)
      camera.position.addScaledVector(this.ray, previous - distance)
      controls.target.copy(camera.position).addScaledVector(this.forward, distance)
    } else {
      const [theta, phi, radius, x, y, z] = this.flight.map(a => a.value)
      controls.target.set(x, y, z)
      camera.position.setFromSphericalCoords(clamp(Math.exp(radius), controls.minDistance, controls.maxDistance),
        clamp(phi, controls.minPolarAngle, controls.maxPolarAngle), theta)
        .applyQuaternion(this.inverse).add(controls.target)
      camera.lookAt(controls.target)
    }
    camera.updateMatrixWorld()
  }

  finish() {
    for (const a of this.flight || [this.zoom]) a.value = a.goal
    this.apply()
    this.flight = this.zoom = null
  }

  get active() { return !!(this.coasting || this.flight || this.zoom) }

  update(seconds, height) {
    if (!this.active || !this.controls.enabled) return false
    if (this.coasting) {
      // 原生拖动事件本身已推进一次阻尼，松手后按实际帧间隔衰减
      const { camera, controls } = this
      this.lastTarget.copy(controls.target)
      this.lastPosition.copy(camera.position)
      if (!this.dragging) controls.dampingFactor = 1 - .91 ** (seconds * 120)
      controls.update(seconds)
      controls.dampingFactor = .09
      // 收敛阈值按视野中每像素的物理长度计算，避免在小型机械臂上提前截断平移
      const pixel = 2 * camera.position.distanceTo(controls.target) *
        Math.tan(MathUtils.degToRad(camera.fov / 2)) / height
      this.coasting = Math.max(this.lastTarget.distanceToSquared(controls.target),
        this.lastPosition.distanceToSquared(camera.position)) > (pixel * .012) ** 2
      return true
    }
    let settled = true
    for (const a of this.flight || [this.zoom]) {
      if (!advance(a, seconds)) settled = false
    }
    if (settled) this.finish()
    else this.apply()
    return true
  }

  dispose() {
    this.observer.disconnect()
    this.system.removeEventListener('change', this.preference)
    this.controls.domElement.removeEventListener('wheel', this.wheel, true)
    this.controls.domElement.removeEventListener('pointermove', this.pointer)
    this.controls.dispose()
  }
}
