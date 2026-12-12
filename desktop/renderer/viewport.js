import * as THREE from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js'
import { STLLoader } from 'three/addons/loaders/STLLoader.js'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'

const vec = (x, y, z) => new THREE.Vector3(x, y, z)
const matrix = values => new THREE.Matrix4().set(...values.flat())
const position = frame => vec().setFromMatrixPosition(matrix(frame))
const clamp = THREE.MathUtils.clamp
const axes = [vec(1, 0, 0), vec(0, 1, 0), vec(0, 0, 1)]
const colors = ['#cd463a', '#008858', '#315fc8']
const selected = '#df6119'
const neutral = '#526b7e'

function release(root) {
  const resources = new Set()
  root.traverse(node => {
    if (node.geometry) resources.add(node.geometry)
    if (node.shadow) resources.add(node.shadow)
    for (const material of [node.material].flat()) {
      if (!material || resources.has(material)) continue
      resources.add(material)
      for (const value of Object.values(material)) if (value?.isTexture) resources.add(value)
    }
  })
  for (const resource of resources) {
    if (resource.isTexture) resource.image?.close?.()
    resource.dispose()
  }
  root.clear()
}

function finish(m, sample) {
  if (!sample || !m.isMeshStandardMaterial || m.map) return
  const [roughness, metalness, tint] = m.color.r > .7 ? [.42, .59, 0xdbeaf6]
    : m.color.r > .25 ? [.32, .72, 0xb5d4ed] : [.48, .52, 0x839cb1]
  m.roughness = roughness
  m.metalness = metalness
  m.color.multiply(new THREE.Color(tint))
}

async function loadShape(item, getBytes) {
  const collision = item.layer === 'collision'
  const material = () => {
    if (collision) return new THREE.MeshBasicMaterial({
      color: 0x2b94bb, transparent: true, opacity: .25, depthWrite: false, depthTest: false,
    })
    const [r, g, b, opacity = 1] = item.rgba || [.51, .61, .68]
    return new THREE.MeshStandardMaterial({
      color: new THREE.Color(r, g, b), opacity, transparent: opacity < 1, metalness: .22, roughness: .5,
    })
  }
  let shape
  if (item.type === 'mesh') {
    const bytes = await getBytes()
    if (!bytes?.byteLength) throw new Error('缺少网格文件')
    const data = bytes instanceof ArrayBuffer ? bytes :
      bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength)
    if (/\.glb$/i.test(item.filename)) {
      const manager = new THREE.LoadingManager()
      manager.setURLModifier(url => {
        if (!/^(blob:|data:)/.test(url)) throw new Error('禁止加载外部资源')
        return url
      })
      // 完整保留 glTF 的场景层级，节点自身可能携带装配旋转
      shape = (await new GLTFLoader(manager).parseAsync(data, '')).scene
      const sample = item.filename.startsWith('package://dm_arm_hardware_interface/')
      const seen = new Set()
      shape.traverse(node => {
        if (node.isLight) node.visible = false
        if (!node.isMesh) return
        if (collision) {
          for (const source of [node.material].flat()) {
            if (seen.has(source)) continue
            for (const texture of Object.values(source)) if (texture?.isTexture) {
              texture.image?.close?.()
              texture.dispose()
            }
            source.dispose()
            seen.add(source)
          }
          node.material = material()
        } else {
          for (const m of [node.material].flat()) if (!seen.has(m)) {
            finish(m, sample)
            seen.add(m)
          }
        }
      })
    } else if (/\.stl$/i.test(item.filename)) {
      shape = new THREE.Mesh(new STLLoader().parse(data), material())
    } else throw new Error('仅支持 GLB 和 STL 网格')
  } else if (item.type === 'box') {
    shape = new THREE.Mesh(new THREE.BoxGeometry(...item.size), material())
  } else if (item.type === 'sphere') {
    shape = new THREE.Mesh(new THREE.SphereGeometry(item.radius, 36, 24), material())
  } else if (item.type === 'cylinder') {
    const geometry = new THREE.CylinderGeometry(item.radius, item.radius, item.length, 48)
    shape = new THREE.Mesh(geometry.rotateX(Math.PI / 2), material())
  } else throw new Error('不支持的几何类型')

  const group = new THREE.Group()
  group.matrixAutoUpdate = false
  if (item.origin) group.matrix.copy(matrix(item.origin))
  if (item.scale) group.matrix.scale(vec(...item.scale))
  group.add(shape)
  group.traverse(node => {
    if (node.isMesh) node.castShadow = node.receiveShadow = !collision
    node.userData.link = item.link
  })
  const bounds = new THREE.Box3().setFromObject(group)
  if (bounds.isEmpty() || !Number.isFinite(bounds.max.length() + bounds.min.length())) {
    release(group)
    throw new Error('无有效顶点')
  }
  return { group, bounds }
}

function setupStage(scene, renderer) {
  renderer.shadowMap.enabled = true
  renderer.shadowMap.type = THREE.PCFShadowMap
  renderer.toneMapping = THREE.ACESFilmicToneMapping
  renderer.toneMappingExposure = .86
  const pmrem = new THREE.PMREMGenerator(renderer)
  const room = new RoomEnvironment()
  const environment = pmrem.fromScene(room, .04)
  scene.environment = environment.texture
  scene.environmentIntensity = .95
  room.dispose()
  pmrem.dispose()

  const key = new THREE.DirectionalLight(0xfff9ee, 2.08)
  key.castShadow = true
  key.shadow.mapSize.set(1024, 1024)
  key.shadow.bias = -.00032
  const rim = new THREE.DirectionalLight(0xe0f3ff, 2.05)
  rim.position.set(.35, .25, .35)
  const front = new THREE.DirectionalLight(0xffffff, .56)
  front.position.set(.65, -.25, .05)
  const grid = new THREE.GridHelper(80, 80, 0xc6d0d6, 0xcbd4da)
  grid.rotation.x = Math.PI / 2
  grid.material.transparent = true
  grid.material.opacity = .55
  grid.material.toneMapped = false
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(6, 6), new THREE.ShadowMaterial({ opacity: .09 }))
  ground.receiveShadow = true
  const canvas = document.createElement('canvas')
  canvas.width = canvas.height = 96
  const ctx = canvas.getContext('2d')
  const fade = ctx.createRadialGradient(48, 48, 0, 48, 48, 48)
  fade.addColorStop(0, '#20374566')
  fade.addColorStop(1, '#20374500')
  ctx.fillStyle = fade
  ctx.fillRect(0, 0, 96, 96)
  const contact = new THREE.Mesh(new THREE.PlaneGeometry(), new THREE.MeshBasicMaterial({
    map: new THREE.CanvasTexture(canvas), transparent: true, depthWrite: false,
  }))
  scene.add(key, key.target, rim, front, grid, ground, contact, new THREE.HemisphereLight(0xf3fbff, 0xa3baca, 1.9))
  return { key, grid, ground, contact, environment }
}

// 根据投影后的相邻轴线求向外的标注方向，再避开已放置的标注
function tagPosition(point, index, points, used, width, height, half) {
  const prev = points[index - 1], next = points[index + 1]
  let direction = index === 0 ? 2.65 : -.85
  if (point.joint && prev && next) {
    const a = point.xy.clone().sub(prev.xy).normalize()
    const b = point.xy.clone().sub(next.xy).normalize()
    const outward = a.clone().add(b)
    direction = outward.lengthSq() < .12 ? a.angle() - Math.PI / 2 : outward.angle()
  } else if (!point.joint && !next) direction = .97
  const r = clamp(width * .11, 50, 86) * (point.joint ? 1 : 1.15)
  let best = null
  for (let i = 0; i < 24; i++) {
    const angle = direction + Math.ceil(i / 2) * Math.PI / 12 * (i % 2 ? -1 : 1)
    const x = clamp(point.xy.x + r * Math.cos(angle), half + 6, width - half - 6)
    const y = clamp(point.xy.y + r * Math.sin(angle), 74, Math.max(74, height - 78))
    let score = i
    for (const box of used) {
      if (Math.abs(box.x - x) < box.half + half + 5 && Math.abs(box.y - y) < 32) score += 100
    }
    for (const item of points) {
      const d = Math.hypot(item.xy.x - x, item.xy.y - y)
      score += Math.max(0, 53 + half - d)
    }
    // 避免标签挡住投影后较长的连杆
    for (let k = 1; k < points.length; k++) {
      const a = points[k - 1].xy, b = points[k].xy
      const dx = b.x - a.x, dy = b.y - a.y
      const t = clamp(((x - a.x) * dx + (y - a.y) * dy) / (dx * dx + dy * dy || 1), 0, 1)
      score += Math.max(0, 47 - Math.hypot(x - a.x - t * dx, y - a.y - t * dy))
    }
    if (!best || score < best.score) best = { x, y, half, score }
  }
  used.push(best)
  return best
}

export class Viewport {
  constructor(container, onSelect) {
    this.onSelect = onSelect
    this.stage = document.createElement('div')
    this.stage.className = 'uv-stage'
    container.prepend(this.stage)
    this.scene = new THREE.Scene()
    this.camera = new THREE.OrthographicCamera(-1, 1, 1, -1, .001, 100)
    this.camera.up.set(0, 0, 1)
    this.camera.position.set(.596, -1.31, .68)
    this.controls = new OrbitControls(this.camera, this.stage)
    this.controls.minZoom = .08
    this.controls.maxZoom = 80
    this.controls.addEventListener('change', () => this.requestRender())
    this.mode = 'solid'
    this.layers = { collision: false, labels: true, dh: false }
    this.parts = new THREE.Group()
    this.scene.add(this.parts)
    this.tags = []
    this.generation = 0
    this.selected = -1
    this.points = []
    this.span = .8
    this.width = this.height = 1
    this.ready = false
    this.missing = new Set()
    this.alert = document.createElement('div')
    this.alert.className = 'uv-alert'
    this.overlay = document.createElement('canvas')
    this.ctx = this.overlay.getContext('2d')
    this.font = getComputedStyle(container).fontFamily
    this.stage.append(this.overlay, this.alert)
    try {
      const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true })
      this.renderer = renderer
      this.lighting = setupStage(this.scene, renderer)
      this.stage.prepend(renderer.domElement)
      renderer.domElement.addEventListener('webglcontextlost', () => {
        this.contextLost = true
        this.requestRender()
      })
      renderer.domElement.addEventListener('webglcontextrestored', () => {
        this.contextLost = false
        this.requestRender()
      })
    } catch {
      this.renderer?.dispose()
      this.renderer = null
    }
    this.observer = new ResizeObserver(() => this.resize())
    this.observer.observe(this.stage)
    this.resize()
    this.stage.addEventListener('pointerdown', e => { this.down = [e.clientX, e.clientY] })
    this.stage.addEventListener('click', e => {
      if (!this.down || !this.pose || e.target.closest('button')) return
      if (Math.hypot(e.clientX - this.down[0], e.clientY - this.down[1]) > 4) return
      this.pick(e)
    })
    this.stage.addEventListener('dblclick', e => { if (!e.target.closest('button')) this.setView('home') })
  }

  async load(geometry, readMesh) {
    const generation = ++this.generation
    const result = { total: 0, loaded: 0, errors: [] }
    release(this.parts)
    this.missing.clear()
    this.ready = false
    this.requestRender()
    for (const [index, item] of geometry.entries()) {
      const visual = item.layer !== 'collision'
      if (visual) result.total++
      try {
        const { group, bounds } = await loadShape(item, () => readMesh(index))
        if (generation !== this.generation) {
          release(group)
          return result
        }
        const frame = new THREE.Group()
        frame.add(group)
        frame.matrixAutoUpdate = false
        frame.userData = { link: item.link, visual, bounds }
        this.parts.add(frame)
        if (visual) result.loaded++
      } catch (error) {
        if (generation !== this.generation) return result
        if (visual) this.missing.add(item.link)
        result.errors.push(`${item.link} · ${visual ? '实体' : '碰撞'} · ${error.message}`)
      }
    }
    this.ready = result.loaded > 0
    this.updateParts()
    this.setView('home')
    return result
  }

  setPose(pose) {
    const reset = !this.pose || this.pose.base !== pose?.base || this.pose.tip !== pose?.tip
    this.pose = pose && { chain: [], base: Object.keys(pose.frames)[0], ...pose }
    this.updateParts()
    if (reset) this.setView('home')
    this.requestRender()
  }

  updateParts() {
    for (const part of this.parts.children) {
      const { visual, link } = part.userData
      const frame = this.pose?.frames?.[link]
      part.visible = !!frame && (visual ? this.mode !== 'skeleton' : this.layers.collision)
      if (frame) {
        part.matrix.copy(matrix(frame))
        part.matrixWorldNeedsUpdate = true
      }
    }
    this.parts.updateMatrixWorld(true)
  }

  select(index) {
    this.selected = index
    this.requestRender()
  }

  setMode(mode) {
    this.mode = mode
    this.updateParts()
    this.requestRender()
  }

  setLayers(options) {
    Object.assign(this.layers, options)
    this.updateParts()
    this.requestRender()
  }

  setView(view) {
    if (!this.pose || !Object.keys(this.pose.frames).length) return
    const box = new THREE.Box3()
    for (const frame of Object.values(this.pose.frames)) box.expandByPoint(position(frame))
    for (const part of this.parts.children) {
      if (part.userData.visual && this.pose.frames[part.userData.link]) {
        box.union(part.userData.bounds.clone().applyMatrix4(part.matrix))
      }
    }
    const size = box.getSize(vec())
    const span = this.span = Math.max(size.x, size.y, size.z) || .2
    const target = box.getCenter(vec())
    const home = vec(.596, -1.31, .68)
    const direction = ({ front: vec(0, -1, 0), top: vec(0, -.00001, 1), side: vec(1, 0, 0) })[view] || home
    if (direction === home) target.z += .035 * span
    this.controls.target.copy(target)
    this.camera.position.copy(target).addScaledVector(direction.normalize(), span * 4)
    this.camera.zoom = 1
    this.camera.near = span * .001
    this.camera.far = span * 100
    this.controls.update()
    this.camera.updateMatrixWorld()
    const projection = box.clone().applyMatrix4(this.camera.matrixWorldInverse).getSize(vec())
    this.fitWidth = Math.max(span * .5, projection.x * 1.19)
    this.fitHeight = Math.max(span * .5, projection.y * 1.16)
    this.resize()

    if (!this.lighting) return
    const { ground, grid, key, contact } = this.lighting
    const base = position(this.pose.frames[this.pose.base] || Object.values(this.pose.frames)[0])
    const floor = Math.min(base.z, box.min.z)
    const unit = 10 ** Math.floor(Math.log10(span / 10))
    const step = unit * (span < unit * 20 ? 1 : span < unit * 45 ? 2 : 5)
    grid.scale.setScalar(step)
    grid.position.set(base.x, base.y, floor - span * .0002)
    contact.position.set(base.x, base.y, floor)
    contact.scale.setScalar(.34 * span)
    ground.scale.setScalar(span)
    ground.position.set(target.x, target.y, floor - span * .001)
    key.target.position.copy(ground.position)
    key.position.copy(ground.position).addScaledVector(vec(-.22, -.56, 1.94), span)
    key.shadow.normalBias = .00056 * span
    Object.assign(key.shadow.camera, {
      left: -span * 1.5, right: span * 1.5, top: span * 1.5, bottom: -span * 1.5,
      near: .01 * span, far: 4 * span,
    })
    key.shadow.camera.updateProjectionMatrix()
  }

  resize() {
    const w = this.width = this.stage.clientWidth
    const h = this.height = this.stage.clientHeight
    if (!w || !h) return
    const dpr = clamp(devicePixelRatio || 1, 1.5, 2)
    this.renderer?.setPixelRatio(dpr)
    this.renderer?.setSize(w, h, false)
    this.overlay.width = w * dpr
    this.overlay.height = h * dpr
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0)
    const sw = Math.max(this.fitWidth || 1, (this.fitHeight || 1) * w / h)
    const sh = sw * h / w
    Object.assign(this.camera, { left: -sw/2, right: sw/2, bottom: -sh/2, top: sh/2 })
    this.camera.updateProjectionMatrix()
    this.requestRender()
  }

  requestRender() {
    if (this.raf || this.disposed) return
    this.raf = requestAnimationFrame(() => {
      this.raf = 0
      if (!this.width || !this.height) return
      this.camera.updateMatrixWorld()
      const canRender = this.renderer && !this.contextLost
      if (canRender) {
        this.lighting.contact.visible = this.ready && this.mode !== 'skeleton'
        this.renderer.render(this.scene, this.camera)
      }
      this.alert.textContent = canRender ? '' : '三维加速不可用，当前为骨架预览'
      this.ctx.clearRect(0, 0, this.width, this.height)
      this.drawCompass()
      this.points = this.pose ? this.markers() : []
      if (this.pose) {
        if (this.mode !== 'solid' || !this.ready || !canRender) this.drawSkeleton()
        if (this.layers.dh) this.drawDh()
        if (this.ready && this.mode !== 'skeleton' && canRender) this.drawMissing()
      }
      this.drawTags()
    })
  }

  project(p) {
    const ndc = p.clone().project(this.camera)
    return new THREE.Vector2((ndc.x + 1) * this.width / 2, (1 - ndc.y) * this.height / 2)
  }

  markers() {
    const { frames, chain, tip, compare } = this.pose
    const result = []
    if (!tip) return result
    for (const joint of chain) {
      if (joint.mimic || !frames[joint.child] ||
          !['revolute', 'continuous', 'prismatic'].includes(joint.joint_type)) continue
      const transform = matrix(frames[joint.child])
      const center = vec().setFromMatrixPosition(transform)
      const axis = vec(...joint.axis).transformDirection(transform)
      const anchor = center.clone()
      // 在可见的轴端标注转轴，轴线和真实关节原点保持不变
      if (this.renderer && !this.contextLost && this.ready && this.mode === 'solid' && joint.joint_type !== 'prismatic') {
        const local = vec(...joint.axis).normalize()
        const side = this.camera.position.clone().sub(center).dot(axis) > 0 ? 1 : -1
        const bounds = this.parts.children.find(part =>
          part.userData.link === joint.child && part.userData.visual)?.userData.bounds
        if (bounds) {
          const unit = local.multiplyScalar(side)
          const end = bounds.getCenter(vec()).dot(unit) + .5 * bounds.getSize(vec()).dot(vec(
            Math.abs(unit.x), Math.abs(unit.y), Math.abs(unit.z)))
          if (end > 0 && end < this.span * .08) anchor.addScaledVector(axis, end * side)
        }
      }
      result.push({ joint, center, axis, anchor, xy: this.project(anchor), text: 'J' + (result.length + 1) })
    }
    for (const name of [tip, compare]) {
      if (!name || !frames[name]) continue
      const center = position(frames[name])
      result.push({ center, xy: this.project(center), text: name })
    }
    return result
  }

  pick(e) {
    const rect = this.stage.getBoundingClientRect()
    const mouse = new THREE.Vector2(e.clientX - rect.left, e.clientY - rect.top)
    const marker = this.points.findIndex(p => p.joint && p.xy.distanceTo(mouse) < 15)
    if (marker >= 0) return this.onSelect(marker)
    const raycaster = new THREE.Raycaster()
    raycaster.setFromCamera({ x: mouse.x * 2 / this.width - 1, y: 1 - mouse.y * 2 / this.height }, this.camera)
    const hits = raycaster.intersectObjects(this.parts.children.filter(part => part.visible), true)
    if (!hits.length) return
    const index = this.points.findIndex(p => p.joint && p.joint.child === hits[0].object.userData.link)
    if (index >= 0) this.onSelect(index)
  }

  line(a, b, color, width = 1) {
    const ctx = this.ctx
    ctx.beginPath()
    ctx.moveTo(a.x, a.y)
    ctx.lineTo(b.x, b.y)
    ctx.strokeStyle = color
    ctx.lineWidth = width
    ctx.stroke()
  }

  dot(p, color, radius) {
    const ctx = this.ctx
    ctx.beginPath()
    ctx.arc(p.x, p.y, radius, 0, Math.PI * 2)
    ctx.fillStyle = color
    ctx.fill()
    ctx.strokeStyle = '#fff'
    ctx.lineWidth = 1
    ctx.stroke()
  }

  drawCompass() {
    const origin = new THREE.Vector2(this.width - 52, this.height - 53)
    this.ctx.font = '600 11px ' + this.font
    this.ctx.textAlign = 'center'
    axes.forEach((axis, i) => {
      const v = axis.clone().transformDirection(this.camera.matrixWorldInverse)
      const delta = new THREE.Vector2(v.x, -v.y)
      this.line(origin, origin.clone().addScaledVector(delta, 30), colors[i], 1.8)
      if (delta.length() > .2) {
        this.ctx.fillStyle = colors[i]
        this.ctx.fillText('XYZ'[i], origin.x + delta.x * 39, origin.y + delta.y * 39 + 4)
      }
    })
    this.dot(origin, '#778795', 4)
  }

  drawSkeleton() {
    const { frames, chain } = this.pose
    this.ctx.lineCap = 'round'
    for (const joint of chain) {
      if (!frames[joint.parent] || !frames[joint.child]) continue
      const a = this.project(position(frames[joint.parent]))
      const b = this.project(position(frames[joint.child]))
      this.line(a, b, '#ffffffcf', 7)
      this.line(a, b, joint.joint_type === 'fixed' ? neutral : '#008579', 3)
    }
    this.points.forEach(({ joint, center, axis }, i) => {
      if (!joint) return
      const start = this.project(center.clone().addScaledVector(axis, -this.span * .06))
      const end = this.project(center.clone().addScaledVector(axis, this.span * .06))
      const color = this.selected === i ? selected : '#196594'
      this.line(start, end, '#fff', 5)
      this.line(start, end, color, 2.5)
      this.dot(end, color, 3.5)
      this.dot(this.project(center), color, 6)
    })
  }

  drawDh() {
    for (const frame of this.pose.dhFrames || []) {
      const t = matrix(frame)
      const p = vec().setFromMatrixPosition(t)
      const center = this.project(p)
      axes.forEach((axis, i) => {
        const end = this.project(p.clone().addScaledVector(axis.clone().transformDirection(t), .06 * this.span))
        this.line(center, end, '#fff', 4)
        this.line(center, end, colors[i], 2.5)
        this.dot(end, colors[i], 3)
      })
      this.dot(center, neutral, 3.5)
    }
  }

  drawMissing() {
    for (const link of this.missing) {
      const frame = this.pose.frames[link]
      if (!frame) continue
      const center = this.project(position(frame))
      center.y -= 16
      this.dot(center, '#af5a0d', 8)
      this.ctx.fillStyle = 'white'
      this.ctx.fillText('!', center.x, center.y + 4)
    }
  }

  drawRing({ axis, anchor }) {
    const ctx = this.ctx
    const a = axis.clone().cross(Math.abs(axis.z) > .9 ? axes[0] : axes[2]).normalize()
    const b = axis.clone().cross(a)
    const radius = .033 * this.span
    ctx.beginPath()
    for (let i = 0; i < 64; i++) {
      const angle = i * Math.PI / 32
      const p = this.project(anchor.clone().addScaledVector(a, radius * Math.cos(angle))
        .addScaledVector(b, radius * Math.sin(angle)))
      ctx.lineTo(p.x, p.y)
    }
    ctx.closePath()
    ctx.lineWidth = 2
    ctx.strokeStyle = selected
    ctx.fillStyle = '#ff902a25'
    ctx.fill()
    ctx.stroke()
  }

  drawTags() {
    const used = []
    const { points, ctx, tags, width, height } = this
    if (points.length >= 2 && !points.at(-2).joint) {
      const a = points.at(-2).xy, b = points.at(-1).xy
      this.line(a, b, '#ffffffcc', 3.5)
      ctx.setLineDash([4, 4])
      this.line(a, b, '#22627d', 1.5)
      ctx.setLineDash([])
    }
    while (tags.length > points.length) tags.pop().remove()
    ctx.font = '600 13px ' + this.font
    points.forEach((point, i) => {
      const { joint, xy, text } = point
      let tag = tags[i]
      if (!tag || (tag.tagName === 'BUTTON') !== !!joint) {
        tag?.remove()
        tag = document.createElement(joint ? 'button' : 'span')
        tag.className = 'uv-tag'
        tags[i] = tag
        if (joint) {
          tag.type = 'button'
          tag.addEventListener('pointerdown', e => e.stopPropagation())
          tag.addEventListener('click', () => this.onSelect(i))
        }
        this.stage.append(tag)
      }
      const active = !!joint && this.selected === i
      if (active) this.drawRing(point)
      tag.hidden = !this.layers.labels || height < 180 || width < 145 ||
        xy.x < 0 || xy.y < 0 || xy.x > width || xy.y > height
      if (tag.hidden) return
      tag.textContent = text
      tag.title = joint?.name || text
      if (joint) tag.setAttribute('aria-pressed', String(active))
      const half = clamp(ctx.measureText(text).width * .5 + 9, 19, 73)
      const pos = tagPosition(point, i, points, used, width, height, half)
      tag.style.left = pos.x + 'px'
      tag.style.top = pos.y + 'px'
      this.line(xy, pos, active ? '#dc621cce' : '#4a657aac')
      this.dot(xy, active ? selected : neutral, joint ? 3.5 : 4)
    })
  }

  dispose() {
    this.disposed = true
    ++this.generation
    cancelAnimationFrame(this.raf)
    this.observer.disconnect()
    this.controls.dispose()
    this.lighting?.environment.dispose()
    release(this.scene)
    this.renderer?.dispose()
    this.stage.remove()
  }
}
