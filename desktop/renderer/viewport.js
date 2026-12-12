import * as THREE from 'three'
import { CameraMotion } from './camera.js'
import { batchStaticMeshes } from './mesh-batch.js'
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js'
import { STLLoader } from 'three/addons/loaders/STLLoader.js'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'

const vec = (x, y, z) => new THREE.Vector3(x, y, z)
const matrix = values => new THREE.Matrix4().set(...values.flat())
const position = frame => vec().setFromMatrixPosition(matrix(frame))
const clamp = THREE.MathUtils.clamp
const axes = [vec(1, 0, 0), vec(0, 1, 0), vec(0, 0, 1)]
const colors = ['#e75962', '#28ab79', '#4078ef']
const selected = '#9a526b'
const originalColors = new WeakMap()
// 默认方位角 31°，仰角 20°
const home = vec(.484, -.806, .342).normalize()
const views = {
  home, front: vec(0, -1, 0), top: vec(0, -.00001, 1), side: vec(1, 0, 0), back: vec(0, 1, 0),
}
const isActive = joint => !joint.mimic && ['revolute', 'continuous', 'prismatic'].includes(joint.joint_type)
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
  const [roughness, metalness, tint] = m.color.r > .7 ? [.25, .87, 0xfafafa]
    : m.color.r > .25 ? [.32, .72, 0xd0d1d3] : [.38, .55, 0x909aa5]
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
      const gltf = await new GLTFLoader(manager).parseAsync(data, '')
      const sample = item.filename.startsWith('package://dm_arm_hardware_interface/')
      shape = sample && !collision && !gltf.animations.length ? batchStaticMeshes(gltf.scene) : gltf.scene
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
  // 阴影按灯光与实体位姿更新，相机旋转、平移和缩放共用同一张贴图
  renderer.shadowMap.autoUpdate = false
  renderer.shadowMap.needsUpdate = true
  renderer.shadowMap.type = THREE.VSMShadowMap
  renderer.toneMapping = THREE.ACESFilmicToneMapping
  renderer.toneMappingExposure = .82
  const pmrem = new THREE.PMREMGenerator(renderer)
  const room = new RoomEnvironment()
  const environment = pmrem.fromScene(room, .04)
  scene.environment = environment.texture
  scene.environmentIntensity = .95
  room.dispose()
  pmrem.dispose()

  const key = new THREE.DirectionalLight(0xfffaf4, 3.75)
  key.castShadow = true
  key.shadow.mapSize.set(512, 512)
  key.shadow.bias = -.00032
  key.shadow.radius = 15
  key.shadow.blurSamples = 15
  const rim = new THREE.DirectionalLight(0xe9f1ff, 1.1)
  rim.position.set(.35, .25, .35)
  const front = new THREE.DirectionalLight(0xffffff, .56)
  front.position.set(.65, -.25, .05)
  // 以米为单位在安装平面绘制网格，按屏幕像素平滑细线并在远处渐隐
  const grid = new THREE.Mesh(new THREE.PlaneGeometry(160, 160), new THREE.ShaderMaterial({
    transparent: true, depthWrite: false, side: THREE.DoubleSide,
    uniforms: { dark: { value: false } },
    vertexShader: `
      varying vec2 cell;
      varying float height;
      void main() {
        cell = position.xy;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.);
        height = gl_Position.y;
      }`,
    fragmentShader: `
      uniform bool dark;
      varying vec2 cell;
      varying float height;
      float grid(float size) {
        vec2 d = fwidth(cell / size);
        vec2 edge = abs(fract(cell / size + .5) - .5) / max(d, vec2(.00001));
        vec2 line = (1. - smoothstep(vec2(.15), vec2(.95), edge)) * (1. - smoothstep(vec2(.1), vec2(.6), d));
        return max(line.x, line.y);
      }
      void main() {
        float y = .5 - height * gl_FragCoord.w * .5;
        float strength = (.134 * grid(1.) + .06 * grid(5.)) * smoothstep(.18, .65, y);
        strength *= 1. - smoothstep(45., 80., max(abs(cell.x), abs(cell.y)));
        gl_FragColor = dark ? vec4(.75,.81,.88, strength*.77) : vec4(.45,.51,.57, strength);
      }`,
  }))
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(6, 6), new THREE.ShadowMaterial({ opacity: .085 }))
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
  scene.add(key, key.target, rim, front, grid, ground, contact, new THREE.HemisphereLight(0xf7faff, 0xaab1bc, 1.25))
  return { key, grid, ground, contact, environment }
}

// 仅替换当前选中连杆的材质色，保留网格、纹理、明暗和原文件材质
function tint(root, active) {
  if (root.userData.highlight === active) return
  root.userData.highlight = active
  root.traverse(node => {
    if (!node.isMesh) return
    for (const material of [node.material].flat()) {
      if (!material.color) continue
      if (active) {
        if (originalColors.has(material)) continue
        originalColors.set(material, { color: material.color.clone(), emissive: material.emissive?.clone() })
        material.color.multiply(new THREE.Color(.92, .34, .52))
        material.emissive?.add(new THREE.Color(.053, .005, .018))
      } else if (originalColors.has(material)) {
        const original = originalColors.get(material)
        material.color.copy(original.color)
        material.emissive?.copy(original.emissive)
        originalColors.delete(material)
      }
    }
  })
}

export class Viewport {
  constructor(container, onSelect) {
    this.onSelect = onSelect
    this.onDragTCP = null
    this.view = 'home'
    this.follow = true
    this.stage = document.createElement('div')
    this.stage.className = 'uv-stage'
    container.prepend(this.stage)
    this.scene = new THREE.Scene()
    this.camera = new THREE.PerspectiveCamera(23.5, 1, .001, 100)
    this.camera.up.set(0, 0, 1)
    this.camera.position.copy(home)
    this.motion = new CameraMotion(this.camera, this.stage, () => this.requestRender(), () => { this.follow = false })
    this.controls = this.motion.controls
    this.mode = 'solid'
    this.layers = { collision: false, labels: true, dh: false, grid: true, joints: false, tool: true }
    this.ghost = new THREE.Group()
    this.ghostMaterial = new THREE.MeshBasicMaterial({
      color: 0x08ba86, opacity: .21, transparent: true, depthWrite: false, toneMapped: false,
    })
    this.scene.add(this.ghost)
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
    this.modelName = document.createElement('span')
    this.modelName.className = 'uv-model'
    this.stage.append(this.overlay, this.alert, this.modelName)
    this.themeObserver = new MutationObserver(() => this.requestRender())
    this.themeObserver.observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] })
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
        renderer.shadowMap.autoUpdate = false
        renderer.shadowMap.needsUpdate = true
        this.requestRender()
      })
    } catch {
      this.renderer?.dispose()
      this.renderer = null
    }
    this.visibilityChanged = () => {
      if (document.hidden) this.suspend()
      else this.requestRender()
    }
    document.addEventListener('visibilitychange', this.visibilityChanged)
    this.observer = new ResizeObserver(() => this.resize())
    this.observer.observe(this.stage)
    this.resize()
    this.stage.addEventListener('pointerdown', event => this.beginDrag(event), true)
    this.stage.addEventListener('pointermove', event => {
      if (this.down && Math.hypot(event.clientX - this.down.x, event.clientY - this.down.y) > 4) this.down = null
      if (this.drag) this.moveDrag(event)
      else this.setHot(!event.buttons && !!this.hitTCP(event))
    })
    this.stage.addEventListener('pointerleave', () => this.setHot(false))
    this.stage.addEventListener('pointerup', event => this.moveDrag(event, true))
    for (const type of ['pointercancel', 'lostpointercapture']) {
      this.stage.addEventListener(type, event => {
        if (this.drag?.pointerId === event.pointerId) this.endDrag('cancel')
      })
    }
    this.stage.addEventListener('click', e => {
      if (!this.down || !this.pose || !e.detail) return
      if (Math.hypot(e.clientX - this.down.x, e.clientY - this.down.y) > 4) return
      if (this.down.index >= 0) this.onSelect(this.down.index)
      else this.pick(e)
    })
    this.stage.addEventListener('dblclick', e => { if (this.down && !e.target.closest('button')) this.setView('home') })
  }

  setHot(hot) {
    if (this.hot === hot) return
    this.hot = hot
    this.stage.classList.toggle('uv-hot', hot)
    this.requestRender(false)
  }

  hitTCP(event) {
    if (!this.onDragTCP || !this.layers.labels || !this.layers.tool || event.target.closest('button')) return
    const point = this.points.find(p => p.name && p.name === this.pose?.tip)
    if (!point) return
    const { left, top } = this.stage.getBoundingClientRect()
    if (Math.hypot(point.xy.x + left - event.clientX, point.xy.y + top - event.clientY) < 18) return point
  }

  beginDrag(event) {
    if (this.drag) return event.stopImmediatePropagation()
    this.down = { x: event.clientX, y: event.clientY, index: this.tags.indexOf(event.target) }
    const point = this.hitTCP(event)
    const base = this.pose?.frames[this.pose.base]
    if (!point || !base || !event.isPrimary || event.button !== 0) return

    // 锁定按下时的视平面和基座朝向，避免试调反馈改变下一次位移的参照系
    const rotation = new THREE.Matrix3().setFromMatrix4(matrix(base)).transpose()
    const ndc = point.center.clone().project(this.camera)
    const step = (x, y) => ndc.clone().add(vec(x, y, 0)).unproject(this.camera)
      .sub(point.center).applyMatrix3(rotation)
    const callback = this.onDragTCP
    if (callback([0, 0, 0], 'start') === false) return
    event.stopImmediatePropagation()
    event.preventDefault()
    const controller = new AbortController()
    this.drag = {
      callback, controller, pointerId: event.pointerId, x: event.clientX, y: event.clientY,
      right: step(2 / this.width, 0), down: step(0, -2 / this.height),
      start: point.xy.clone(), target: point.xy.clone(), delta: [0, 0, 0],
    }
    this.down = null
    this.motion.stop()
    this.controls.enabled = false
    this.stage.setPointerCapture(event.pointerId)
    this.stage.classList.add('uv-drag')
    const { signal } = controller
    window.addEventListener('blur', () => this.endDrag('cancel'), { signal })
    window.addEventListener('keydown', e => {
      if (e.key !== 'Escape') return
      e.preventDefault()
      e.stopPropagation()
      this.endDrag('cancel')
    }, { signal, capture: true })
    this.requestRender(false)
  }

  moveDrag(event, end = false) {
    const drag = this.drag
    if (!drag || drag.pointerId !== event.pointerId) return
    const dx = event.clientX - drag.x, dy = event.clientY - drag.y
    drag.target.set(drag.start.x + dx, drag.start.y + dy)
    drag.delta = drag.right.clone().multiplyScalar(dx).addScaledVector(drag.down, dy).toArray()
    if (end) this.endDrag('end')
    else drag.pending = true
    this.requestRender(false)
  }

  endDrag(phase) {
    const drag = this.drag
    if (!drag) return
    this.drag = null
    drag.controller.abort()
    this.controls.enabled = true
    if (this.stage.hasPointerCapture(drag.pointerId)) this.stage.releasePointerCapture(drag.pointerId)
    this.stage.classList.remove('uv-drag')
    this.setHot(false)
    drag.callback(phase === 'cancel' ? [0, 0, 0] : drag.delta, phase)
    if (phase === 'end' && drag.target.distanceTo(drag.start) > 1) this.follow = false
    if (this.follow) this.fit()
    this.requestRender()
  }

  async load(geometry, readMesh) {
    this.endDrag('cancel')
    const generation = ++this.generation
    const result = { total: 0, loaded: 0, errors: [] }
    this.ghost.clear()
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
    this.setView('home', true)
    return result
  }

  setPose(pose) {
    const reset = !this.pose || this.pose.base !== pose?.base || this.pose.tip !== pose?.tip
    if (reset) this.endDrag('cancel')
    this.pose = pose && { chain: [], base: Object.keys(pose.frames)[0], ...pose }
    this.updateParts()
    if (reset) this.setView('home', true)
    else if (this.follow) this.fit()
    this.requestRender()
  }

  setModelName(name) {
    this.modelName.textContent = name || ''
    this.modelName.title = name || ''
  }

  setReference(pose) {
    this.reference = pose?.frames ? pose : null
    this.updateParts()
    if (this.follow) this.fit()
    this.requestRender()
  }

  updateParts() {
    if (this.renderer) this.renderer.shadowMap.needsUpdate = true
    const current = this.pose?.chain.filter(isActive)[this.selected]?.child
    for (const part of this.parts.children) {
      const { visual, link } = part.userData
      const frame = this.pose?.frames?.[link]
      if (visual) tint(part, link === current)
      part.visible = !!frame && (visual ? this.mode !== 'skeleton' : this.layers.collision)
      if (frame) {
        part.matrix.copy(matrix(frame))
        part.matrixWorldNeedsUpdate = true
      }
    }
    this.parts.updateMatrixWorld(true)
    // 参考姿态复用几何数据，隐藏参考时无需重新读取或销毁 GLB
    this.ghost.visible = this.ready && !!this.pose && !!this.reference && this.mode !== 'skeleton'
    if (!this.ghost.visible) return
    if (!this.ghost.children.length) {
      for (const part of this.parts.children) {
        if (!part.userData.visual) continue
        const copy = part.clone()
        copy.traverse(node => {
          if (!node.isMesh) return
          node.castShadow = node.receiveShadow = false
          node.material = this.ghostMaterial
        })
        this.ghost.add(copy)
      }
    }
    for (const part of this.ghost.children) {
      const frame = this.reference.frames[part.userData.link]
      part.visible = !!frame && part.userData.link !== this.pose?.base
      if (!part.visible) continue
      part.matrix.copy(matrix(frame))
      part.matrixWorldNeedsUpdate = true
    }
  }

  select(index) {
    this.selected = index
    this.updateParts()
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

  getCameraState() {
    return {
      view: this.view, follow: this.follow, position: this.camera.position.toArray(),
      target: this.controls.target.toArray(),
    }
  }

  setCameraState(state) {
    if (!state || !Object.hasOwn(views, state.view)) return
    if (state.follow) return this.setView(state.view)
    const valid = v => Array.isArray(v) && v.length === 3 && v.every(Number.isFinite)
    if (!valid(state.position) || !valid(state.target)) return
    this.view = state.view
    this.follow = false
    const target = vec().fromArray(state.target)
    const direction = vec().fromArray(state.position).sub(target)
    this.motion.move(direction, direction.length(), target)
  }

  setView(view, immediate = false) {
    this.view = Object.hasOwn(views, view) ? view : 'home'
    this.follow = true
    this.fit(immediate)
    this.requestRender()
  }

  fit(immediate = false) {
    if (this.drag || !this.pose || !Object.keys(this.pose.frames).length || !this.width || !this.height) return
    const direction = views[this.view]
    const right = vec().crossVectors(this.camera.up, direction).normalize()
    const up = vec().crossVectors(direction, right)
    const basis = new THREE.Matrix4().makeBasis(right, up, direction)
    const inverse = basis.clone().transpose()
    const box = new THREE.Box3()
    const projection = new THREE.Box3()
    const joints = new THREE.Box3()
    // 按视图方向分别投影每个连杆，避免整个包围盒旋转后产生大量空白
    for (const pose of [this.pose, this.reference]) {
      if (!pose) continue
      for (const frame of Object.values(pose.frames)) {
        const p = position(frame)
        box.expandByPoint(p)
        joints.expandByPoint(p.applyMatrix4(inverse))
      }
      for (const part of this.parts.children) {
        const { visual, link, bounds } = part.userData
        if (!visual || !pose.frames[link]) continue
        const transform = matrix(pose.frames[link])
        box.union(bounds.clone().applyMatrix4(transform))
        projection.union(bounds.clone().applyMatrix4(transform.premultiply(inverse)))
      }
    }
    projection.union(joints)
    const size = box.getSize(vec())
    const span = this.span = Math.max(size.x, size.y, size.z) || .2
    const target = joints.getCenter(vec()).lerp(projection.getCenter(vec()), .5).applyMatrix4(basis)
    const extent = projection.getSize(vec())
    const reach = joints.getSize(vec())
    const aspect = this.camera.aspect
    const height = Math.max(span * .63, reach.y * 1.60, reach.x * 1.81 / aspect,
      extent.y * 1.19, extent.x * 1.21 / aspect)
    const distance = height / (2 * Math.tan(THREE.MathUtils.degToRad(this.camera.fov / 2)))
    this.camera.near = span * .001
    this.camera.far = span * 140
    this.controls.minDistance = span * .2
    this.controls.maxDistance = span * 100
    this.camera.updateProjectionMatrix()
    this.motion.move(direction, distance, target, immediate)
    if (!this.lighting) return
    this.renderer.shadowMap.needsUpdate = true
    const { ground, grid, key, contact } = this.lighting
    const base = position(this.pose.frames[this.pose.base] || Object.values(this.pose.frames)[0])
    const floor = Math.min(base.z, box.min.z)
    const unit = 10 ** Math.floor(Math.log10(span / 10))
    const step = unit * (span < unit * 18 ? 1 : span < unit * 37 ? 2 : span < unit * 78 ? 5 : 10)
    grid.scale.setScalar(step)
    grid.position.set(base.x, base.y, floor - span * .0002)
    contact.position.set(base.x, base.y, floor)
    contact.scale.setScalar(.34 * span)
    ground.scale.setScalar(span)
    ground.position.set(target.x, target.y, floor - span * .001)
    key.target.position.copy(ground.position)
    key.position.copy(ground.position).addScaledVector(vec(-.53, -.65, 2.59), span)
    key.shadow.normalBias = .00056 * span
    Object.assign(key.shadow.camera, {
      left: -span * 1.5, right: span * 1.5, top: span * 1.5, bottom: -span * 1.5,
      near: .01 * span, far: 4 * span,
    })
    key.shadow.camera.updateProjectionMatrix()
  }

  resize() {
    const initial = !this.width || !this.height
    const w = this.width = this.stage.clientWidth
    const h = this.height = this.stage.clientHeight
    if (!w || !h) return this.suspend()
    const dpr = clamp(devicePixelRatio || 1, 1.5, 2)
    this.renderer?.setDrawingBufferSize(w, h, dpr)
    this.overlay.width = w * dpr
    this.overlay.height = h * dpr
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0)
    this.camera.setViewOffset(w, h, 0, -h * .02, w, h)
    if (this.follow) this.fit(initial || !this.motion.flight)
    else if (this.motion.zoom) this.motion.stop()
    this.requestRender()
  }

  suspend() {
    cancelAnimationFrame(this.raf)
    this.raf = this.lastFrame = 0
    if (this.motion.active) this.motion.stop()
  }

  requestRender(sceneChanged = true) {
    this.sceneDirty ||= sceneChanged
    if (this.raf || this.disposed || document.hidden || !this.width || !this.height) return
    this.raf = requestAnimationFrame(time => {
      const seconds = this.lastFrame ? clamp((time - this.lastFrame) / 1000, .001, .04) : 1 / 60
      this.lastFrame = time
      if (this.drag?.pending) {
        this.drag.pending = false
        this.drag.callback(this.drag.delta, 'move')
      }
      if (this.motion.update(seconds, this.height)) this.sceneDirty = true
      this.camera.updateMatrixWorld()
      this.dark = document.documentElement.dataset.theme === 'dark'
      const canRender = this.renderer && !this.contextLost
      if (canRender && this.sceneDirty) {
        this.sceneDirty = false
        this.lighting.grid.material.uniforms.dark.value = this.dark
        this.lighting.grid.visible = this.layers.grid
        this.lighting.contact.visible = this.ready && this.mode !== 'skeleton'
        this.renderer.render(this.scene, this.camera)
      }
      const alert = canRender ? '' : '三维加速不可用，当前为骨架预览'
      if (this.alert.textContent !== alert) this.alert.textContent = alert
      this.ctx.clearRect(0, 0, this.width, this.height)
      this.drawCompass()
      this.points = this.pose ? this.markers() : []
      if (this.pose) {
        if (this.mode !== 'solid' || !this.ready || !canRender) this.drawSkeleton()
        if (this.layers.dh) this.drawDh()
        if (this.ready && this.mode !== 'skeleton' && canRender) this.drawMissing()
      }
      this.drawTags()
      this.raf = 0
      if (this.motion.active) this.requestRender(false)
      else this.lastFrame = 0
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
      if (!isActive(joint) || !frames[joint.child]) continue
      const transform = matrix(frames[joint.child])
      const center = vec().setFromMatrixPosition(transform)
      const axis = vec(...joint.axis).transformDirection(transform)
      result.push({ joint, center, axis, xy: this.project(center), text: 'J' + (result.length + 1) })
    }
    for (const name of new Set([tip, compare])) {
      if (!name || !frames[name]) continue
      const center = position(frames[name])
      result.push({ center, xy: this.project(center), name, text: name === tip ? 'TCP' : name })
    }
    return result
  }

  pick(e) {
    const rect = this.stage.getBoundingClientRect()
    const mouse = new THREE.Vector2(e.clientX - rect.left, e.clientY - rect.top)
    const skeleton = this.mode !== 'solid' || !this.ready || !this.renderer || this.contextLost
    const marker = this.points.findIndex((p, i) =>
      p.joint && (skeleton || !this.tags[i]?.hidden) && p.xy.distanceTo(mouse) < 15)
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

  dot(p, color, radius, border = 1, stroke = '#fff') {
    const ctx = this.ctx
    ctx.beginPath()
    ctx.arc(p.x, p.y, radius, 0, Math.PI * 2)
    ctx.fillStyle = color
    ctx.fill()
    if (!border) return
    ctx.strokeStyle = stroke
    ctx.lineWidth = border
    ctx.stroke()
  }

  drawCompass() {
    const origin = new THREE.Vector2(41, this.height - 40)
    const ctx = this.ctx
    ctx.font = '600 11px ' + this.font
    ctx.textAlign = 'center'
    const ends = axes.flatMap((axis, i) => [1, -1].map(sign => {
      const v = axis.clone().multiplyScalar(sign).transformDirection(this.camera.matrixWorldInverse)
      const xy = origin.clone().addScaledVector(new THREE.Vector2(v.x, -v.y), 20.4)
      return { xy, z: v.z, i, sign }
    }))
    for (const { xy, i, sign } of ends.sort((a, b) => a.z - b.z)) {
      this.line(origin, xy, colors[i] + (sign < 0 ? '77' : 'ff'), 1.6)
      this.dot(xy, colors[i] + (sign < 0 ? '99' : 'ff'), sign < 0 ? 3.2 : 8.5, 0)
      if (sign > 0) {
        ctx.fillStyle = '#fff'
        ctx.fillText('XYZ'[i], xy.x, xy.y + 4)
      }
    }
    if (!ends.some(p => p.sign > 0 && p.xy.distanceTo(origin) < 9)) {
      this.dot(origin, this.dark ? '#bcd0e4' : '#8693a6', 3.5, 0)
    }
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

  // 轴线重叠时将编号移到相邻空位，细线仍指向真实关节原点
  jointLabel(xy, occupied) {
    const free = p => p.x > 14 && p.x < this.width - 14 && p.y > 14 && p.y < this.height - 14
      && occupied.every(other => p.distanceTo(other) > 28)
    if (free(xy)) return xy
    for (const radius of [32, 54, 76]) {
      for (let k = 0; k < 12; k++) {
        const angle = k * Math.PI / 6
        const p = xy.clone().add(new THREE.Vector2(Math.cos(angle), Math.sin(angle)).multiplyScalar(radius))
        if (free(p) && this.points.every(point => point.xy.distanceTo(p) > 28)) {
          this.line(xy, p, this.dark ? '#f2bed2' : '#965a70')
          this.dot(xy, selected, 3)
          return p
        }
      }
    }
    return xy
  }

  drawTags() {
    const { points, ctx, tags, width, height } = this
    const color = this.dark ? '#f2bed2' : '#965a70'
    if (this.layers.labels && this.layers.tool && points.length >= 2 && !points.at(-2).joint) {
      const a = points.at(-2).xy, b = points.at(-1).xy
      ctx.setLineDash([4, 4])
      this.line(a, b, color, 1.5)
      ctx.setLineDash([])
    }
    while (tags.length > points.length) tags.pop().remove()
    ctx.font = '600 12px ' + this.font
    if (this.drag) {
      const { start, target, delta } = this.drag
      ctx.setLineDash([3, 3])
      this.line(start, target, color, 1.4)
      ctx.setLineDash([])
      this.dot(start, '#fff', 4, 1.5, color)
      this.dot(target, color + '12', 9, 1.5, color)
      const distance = Math.hypot(...delta) * 1000
      if (distance > 3) {
        const label = distance.toFixed(1) + ' mm'
        const x = clamp(target.x, 44, width - 44)
        const y = clamp(target.y - 32, 14, height - 14)
        ctx.fillStyle = this.dark ? '#2e2027ef' : '#fffffff0'
        ctx.beginPath()
        ctx.roundRect(x - 38, y - 11, 76, 22, 5)
        ctx.fill()
        ctx.fillStyle = color
        ctx.fillText(label, x, y + 4)
      }
    }
    const occupied = this.layers.tool ? points.filter(p => !p.joint).map(p => p.xy) : []
    let previous
    points.forEach(({ joint, xy, name, text }, i) => {
      let tag = tags[i]
      if (!tag || (tag.tagName === 'BUTTON') !== !!joint) {
        tag?.remove()
        tag = document.createElement(joint ? 'button' : 'span')
        tag.className = 'uv-tag'
        tags[i] = tag
        if (joint) {
          tag.type = 'button'
          // 指针在编号上也能开始旋转，键盘激活仍直接选中关节
          tag.addEventListener('click', e => { if (!e.detail) this.onSelect(i) })
        }
        this.stage.append(tag)
      }
      const active = !!joint && this.selected === i
      const hidden = !this.layers.labels || (joint ? !active && !this.layers.joints : !this.layers.tool)
        || xy.x < 0 || xy.y < 0 || xy.x > width || xy.y > height
      if (tag.hidden !== hidden) tag.hidden = hidden
      if (hidden) return
      if (tag.textContent !== text) tag.textContent = text
      if (tag.title !== (joint?.name || name)) tag.title = joint?.name || name
      let { x, y } = xy
      if (joint) {
        if (tag.ariaPressed !== String(active)) tag.ariaPressed = String(active)
        const label = this.jointLabel(xy, occupied)
        occupied.push(label)
        x = label.x
        y = label.y
      } else {
        const primary = name === this.pose.tip
        const half = primary ? 21 : clamp(ctx.measureText(text).width / 2 + 9, 21, 73)
        const side = x > width - 65 - half ? -1 : 1
        x = clamp(x + side * (37 + half), half + 8, width - half - 8)
        const dy = (y < 95 || width < 535 && y < height - 110) ? 42 : -42
        const choices = [dy, -dy, dy * 1.8, -dy * 1.8].map(offset => clamp(y + offset, 14, height - 14))
        y = choices.find(top =>
          !(previous && Math.abs(top - previous.y) < 28 && Math.abs(x - previous.x) < half + 26)
          && occupied.every(p => Math.abs(p.x - x) > half + 15 || Math.abs(p.y - top) > 26)) ?? choices[0]
        previous = { x, y }
        const elbow = { x: x - side * (half + 7), y }
        const ink = primary ? color : this.dark ? '#a5cee0' : '#426d7f'
        tag.classList.toggle('uv-compare', !primary)
        this.line(xy, elbow, ink, 1.3)
        this.line(elbow, previous, ink, 1.3)
        if (primary && (this.drag || this.hot)) this.dot(xy, ink + '15', 22, 1, ink + '66')
        if (primary) this.dot(xy, ink + '1a', 13, 1.3, ink)
        this.dot(xy, ink, primary ? 6 : 4, 2)
      }
      tag.style.translate = `${x}px ${y}px`
    })
  }

  dispose() {
    this.disposed = true
    this.endDrag('cancel')
    ++this.generation
    cancelAnimationFrame(this.raf)
    this.observer.disconnect()
    this.themeObserver.disconnect()
    this.ghost.clear()
    this.ghostMaterial.dispose()
    document.removeEventListener('visibilitychange', this.visibilityChanged)
    this.motion.dispose()
    this.lighting?.environment.dispose()
    release(this.scene)
    this.renderer?.dispose()
    this.stage.remove()
  }
}
