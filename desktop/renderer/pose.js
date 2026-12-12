import { icon } from './icons.js'
import { highlight } from './motion.js'

const demoHash = 'e79edf3d80b0f56ed56d70154edaea0436da0899e5ebf863c69763767beb5257'
const demoNames = ['基座旋转', '肩部俯仰', '肘部俯仰', '腕部俯仰', '腕部偏转', '腕部旋转']
const demoPoses = [
  ['准备位', [12, 57, 49, -42, -12, 36]],
  ['俯拾位', [-15, 84, 54, -51, 0, 16]],
  ['举升位', [-8, 86, 120, -43, 18, 22]],
  ['伸展位', [18, 118, 108, -5, 0, 32]],
  ['收拢位', [0, 43, 38, -82, 0, 18]]
]
const same = (a, b) => a.length === b.length && a.every((v, i) => v === b[i])
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v))
const fixed = (v, n) => v.toFixed(n).replace(/^-0(?=\.0+$)/, '0')
const xyz = pose => pose.tcp.slice(0, 3).map(row => row[3])

// Sampling bounds provide slider travel only, including for continuous and one-sided joints
function limits(axis) {
  if (axis.joint_type === 'continuous') return [-Infinity, Infinity]
  return [axis.limit?.lower ?? -Infinity, axis.limit?.upper ?? Infinity]
}

function presets(selection, axes, demo) {
  const initial = selection.initial
  const list = [{ name: initial.every(v => v === 0) ? '零位' : '初始位', q: initial }]
  const middle = axes.map((axis, i) => {
    const [lo, hi] = limits(axis)
    return Number.isFinite(lo) && Number.isFinite(hi) ? lo / 2 + hi / 2 : initial[i]
  })
  if (!same(initial, middle)) list.push({ name: '中位', q: middle })
  if (demo && axes.length === 6 && axes.every((axis, i) => axis.name === 'joint' + (i + 1))) {
    for (const [name, values] of demoPoses) list.push({ name, q: values.map(v => v * Math.PI / 180) })
  }
  return list
}

export class PosePanel {
  constructor(container, { onSelect, onPose, onReference, notify }) {
    Object.assign(this, { container, onSelect, onPose, onReference, notify })
    container.innerHTML = `
      <div class="pose-meta"><span id="poseState"></span>
        <button id="posePin" class="ghost" title="固定当前姿态为叠影"></button>
      </div>
      <div class="pose-axes" role="group" aria-label="关节试调"></div>
      <div class="pose-tcp"><b>TCP</b>
        ${['X', 'Y', 'Z'].map(axis => `<span><b>${axis}</b><output></output></span>`).join('')}
        <span id="poseLength"></span>
      </div>
      <div class="pose-editor">
        <div><label for="poseValue"></label><div class="pose-value">
          <input id="poseValue" type="number" step="any"><span></span>
        </div></div>
        <input id="poseRange" type="range" step="any">
      </div>
      <button id="poseDelta" class="ghost"></button>
      <div class="pose-actions">
        <button id="poseOpen">${icon('bookmark')}姿态库</button>
        <button id="poseUndo" class="ghost">${icon('undo-2')}还原</button>
        <button id="poseApply" class="primary" title="将试调姿态设为当前模型姿态">${icon('check')}应用姿态</button>
      </div>`
    const get = selector => container.querySelector(selector)
    this.axesBar = get('.pose-axes')
    this.axesBar.onkeydown = event => {
      if (event.key !== 'ArrowLeft' && event.key !== 'ArrowRight') return
      const i = this.buttons.indexOf(event.target) + (event.key === 'ArrowLeft' ? -1 : 1)
      if (!this.buttons[i]) return
      event.preventDefault()
      this.buttons[i].focus({ preventScroll: true })
      this.buttons[i].click()
    }
    this.label = get('label')
    this.value = get('#poseValue')
    this.unit = get('.pose-value span')
    this.range = get('#poseRange')
    this.state = get('#poseState')
    this.pin = get('#posePin')
    this.delta = get('#poseDelta')
    this.undo = get('#poseUndo')
    this.apply = get('#poseApply')
    this.coords = container.querySelectorAll('.pose-tcp output')
    this.length = get('#poseLength')
    this.library = new PoseLibrary(notify, q => this.trial(q))
    get('#poseOpen').onclick = () => this.library.open(this.q, (v, i) => this.format(v, i))
    this.pin.onclick = () => {
      this.reference = this.reference ? null : this.pose
      this.showReference = true
      this.onReference(this.reference)
      this.renderTCP()
    }
    this.delta.onclick = () => {
      this.showReference = !this.showReference
      this.onReference(this.showReference ? this.reference : null)
      this.renderTCP()
    }
    this.undo.onclick = () => this.trial(this.applied)
    this.apply.onclick = () => {
      this.applied = this.q.slice()
      this.renderState()
      this.notify('已应用到当前模型')
    }
    this.value.onchange = () => this.edit(this.value.valueAsNumber / this.scale(this.selected))
    this.value.onkeydown = event => {
      if (event.key === 'Escape') this.renderEditor()
      if (event.key === 'Enter' || event.key === 'Escape') this.value.blur()
    }
    this.range.oninput = () => this.edit(this.range.valueAsNumber)
    this.clear()
  }

  clear() {
    this.container.hidden = true
    this.axes = []
    this.pose = null
    if (this.reference) this.onReference(null)
    this.reference = null
    this.library.dialog.close()
  }

  load({ model, selection, axes, q, selected = 0, si = false }) {
    this.clear()
    if (!axes.length) return
    this.selection = selection
    this.axes = axes
    this.si = si
    this.applied = q.slice()
    this.q = q.slice()
    const demo = model.sha === demoHash
    this.library.load(model, selection, axes, demo)
    this.names = axes.map(axis => demo && /^joint[1-6]$/.test(axis.name)
      ? demoNames[Number(axis.name.slice(-1)) - 1] : axis.name)
    this.buttons = axes.map((axis, i) => {
      const button = document.createElement('button')
      button.className = 'ghost'
      button.innerHTML = `<b>J${i + 1}</b><span></span>`
      button.title = axis.name
      button.onclick = () => this.onSelect(i)
      return button
    })
    this.axesBar.replaceChildren(...this.buttons)
    this.axesBar.style.setProperty('--axes', Math.min(6, axes.length))
    this.container.hidden = false
    this.renderState()
    this.select(selected)
    this.renderTCP()
  }

  select(index) {
    if (!this.axes.length) return
    const old = this.axesBar.querySelector('.spring-marker') || this.axesBar.querySelector('[aria-pressed=true]')
    const changed = this.selected !== index
    const before = changed && old?.getBoundingClientRect()
    this.selected = this.axes[index] ? index : 0
    this.buttons.forEach((button, i) => button.setAttribute('aria-pressed', String(i === this.selected)))
    const button = this.buttons[this.selected].getBoundingClientRect()
    const bar = this.axesBar.getBoundingClientRect()
    this.axesBar.scrollLeft += Math.min(0, button.left - bar.left) + Math.max(0, button.right - bar.right)
    if (before) highlight(this.axesBar, this.buttons[this.selected], before)
    this.renderEditor()
  }

  setUnits(si) {
    this.si = si
    if (!this.axes.length) return
    this.renderState()
    this.select(this.selected)
    this.renderTCP()
  }

  setBusy(busy) {
    this.container.inert = busy
    if (busy) this.library.dialog.close()
  }

  update(q, pose) {
    if (!this.axes.length || !same(q, this.q)) return
    this.pose = pose
    this.renderTCP()
    this.renderState()
  }

  trial(q) {
    if (!this.axes.length || q.length !== this.axes.length || !q.every(Number.isFinite)) return
    this.q = q.map((v, i) => clamp(v, ...limits(this.axes[i])))
    this.pose = null
    this.renderState()
    this.renderEditor()
    this.renderTCP()
    this.onPose(this.q.slice())
  }

  reset() {
    if (this.axes.length) this.trial(this.selection.initial)
  }

  edit(value) {
    if (!Number.isFinite(value)) {
      this.renderEditor()
      this.notify('请输入有效的关节量')
      return
    }
    const q = this.q.slice()
    q[this.selected] = value
    this.trial(q)
    if (Math.abs(value - this.q[this.selected]) > 1e-12) this.notify('已调整到 URDF 关节限位')
  }

  linear(i) { return this.axes[i].joint_type === 'prismatic' }
  scale(i) { return this.si ? 1 : this.linear(i) ? 1000 : 180 / Math.PI }
  suffix(i) { return this.linear(i) ? (this.si ? 'm' : 'mm') : (this.si ? 'rad' : '°') }
  format(value, i) { return fixed(value * this.scale(i), this.si ? 3 : 1) + this.suffix(i) }

  renderState() {
    const draft = !same(this.applied, this.q)
    this.state.textContent = draft ? '试调中 · 尚未应用' : '当前姿态'
    this.undo.disabled = !draft
    this.apply.disabled = !draft || !this.pose
    this.buttons.forEach((button, i) => {
      const unit = this.suffix(i)
      button.firstElementChild.textContent = 'J' + (i + 1) + (this.si ? ' ' + unit : '')
      button.lastElementChild.textContent = this.si ? fixed(this.q[i], 3) : this.format(this.q[i], i)
    })
  }

  renderEditor() {
    const i = this.selected
    const v = this.q[i]
    const scale = this.scale(i)
    const [lo, hi] = limits(this.axes[i])
    const [a, b] = this.selection.bounds[i]
    const min = Math.min(a, v)
    const max = Math.max(b, v)
    this.label.textContent = `J${i + 1}　${this.names[i]}`
    this.label.title = this.axes[i].name
    this.unit.textContent = this.suffix(i)
    this.value.min = Number.isFinite(lo) ? String(lo * scale) : ''
    this.value.max = Number.isFinite(hi) ? String(hi * scale) : ''
    this.value.value = fixed(v * scale, this.si ? 6 : this.linear(i) ? 3 : 1)
    if (!this.value.validity.valid) this.value.value = v * scale
    this.value.disabled = this.range.disabled = lo === hi
    this.range.setAttribute('aria-label', this.label.textContent + ' 滑块')
    this.range.setAttribute('aria-valuetext', this.format(v, i))
    this.range.min = min
    this.range.max = max
    this.range.value = v
    const percent = n => max === min ? '50%' : clamp((n - min) / (max - min), 0, 1) * 100 + '%'
    this.range.style.setProperty('--start', percent(Math.min(0, v)))
    this.range.style.setProperty('--end', percent(Math.max(0, v)))
    this.range.style.setProperty('--zero', percent(0))
  }

  renderTCP() {
    this.length.textContent = this.si ? 'm' : 'mm'
    const format = v => this.si ? fixed(v, 5) : fixed(v * 1000, 1)
    const point = this.pose && xyz(this.pose)
    this.coords.forEach((output, i) => { output.value = point ? format(point[i]) : '—' })
    const pinned = Boolean(this.reference)
    this.pin.disabled = !pinned && !this.pose
    if (this.pin.getAttribute('aria-pressed') !== String(pinned)) {
      this.pin.setAttribute('aria-pressed', String(pinned))
      this.pin.innerHTML = pinned ? icon('pin-off') + '解除参考' : icon('pin') + '固定参考'
      this.pin.title = pinned ? '解除固定参考' : '固定当前姿态为叠影'
    }
    this.delta.hidden = !pinned
    if (pinned) {
      const delta = point && Math.hypot(...xyz(this.reference).map((v, i) => v - point[i]))
      this.delta.title = this.showReference ? '隐藏参考叠影' : '显示参考叠影'
      this.delta.setAttribute('aria-pressed', String(this.showReference))
      this.delta.innerHTML = icon(this.showReference ? 'eye' : 'eye-off')
      this.delta.append(`固定参考 · Δ ${point ? format(delta) : '—'} ${this.length.textContent}`)
    }
  }
}

class PoseLibrary {
  constructor(notify, preview) {
    this.notify = notify
    this.preview = preview
    this.dialog = document.createElement('dialog')
    this.dialog.className = 'pose-library'
    this.dialog.setAttribute('aria-labelledby', 'poseLibraryTitle')
    this.dialog.innerHTML = `
      <header><strong id="poseLibraryTitle">姿态库</strong>
        <button class="ghost" aria-label="关闭姿态库">${icon('x')}</button></header>
      <div class="pose-list"></div>
      <form><input maxlength="36" placeholder="输入姿态名称" aria-label="姿态名称" required>
        <button class="primary">${icon('bookmark-plus')}保存当前姿态</button></form>
      <small role="status">姿态仅保存在本机，按模型与运动链区分</small>`
    document.body.append(this.dialog)
    this.dialog.querySelector('header button').onclick = () => this.dialog.close()
    this.list = this.dialog.querySelector('.pose-list')
    this.name = this.dialog.querySelector('input')
    this.status = this.dialog.querySelector('small')
    this.dialog.querySelector('form').onsubmit = event => {
      event.preventDefault()
      const name = this.name.value.trim()
      if (!name || [...this.builtIn, ...this.saved].some(item => item.name === name)) {
        this.status.textContent = name ? '名称已存在，请更换名称' : '请输入姿态名称'
        this.name.select()
        return
      }
      if (this.persist([{ name, q: this.q.slice() }, ...this.saved], '已保存 ' + name)) {
        this.list.scrollTop = 0
        this.name.value = ''
      }
    }
  }

  load(model, selection, axes, demo) {
    this.key = 'urdf-to-dh:poses:' + JSON.stringify([model.sha, selection.base, selection.tip])
    this.builtIn = presets(selection, axes, demo)
    this.saved = []
    try {
      const stored = JSON.parse(localStorage.getItem(this.key) || '[]')
      this.saved = stored.filter(item => typeof item?.name === 'string'
        && Array.isArray(item.q) && item.q.length === axes.length
        && item.q.every((v, i) => Number.isFinite(v) && clamp(v, ...limits(axes[i])) === v))
    } catch {
      this.notify('无法读取本机姿态库')
    }
  }

  open(q, format) {
    this.q = q
    this.format = format
    this.name.value = ''
    this.status.textContent = '姿态仅保存在本机，按模型与运动链区分'
    this.render()
    this.dialog.showModal()
    this.list.scrollTop = 0
  }

  persist(items, message) {
    try {
      localStorage.setItem(this.key, JSON.stringify(items))
    } catch {
      this.status.textContent = '本机存储不可用，姿态库未更改'
      return false
    }
    this.saved = items
    this.render()
    this.status.textContent = message
    return true
  }

  render() {
    this.list.replaceChildren()
    for (const item of [...this.saved, ...this.builtIn]) {
      const row = document.createElement('div')
      const choose = document.createElement('button')
      choose.className = 'ghost'
      choose.innerHTML = '<span></span><small></small>'
      choose.firstElementChild.textContent = item.name
      choose.lastElementChild.textContent = item.q.map(this.format).join('  ')
      choose.setAttribute('aria-pressed', String(same(item.q, this.q)))
      choose.title = '试调 ' + item.name
      choose.onclick = () => {
        this.dialog.close()
        this.preview(item.q)
      }
      row.append(choose)
      if (this.saved.includes(item)) {
        const remove = document.createElement('button')
        remove.className = 'ghost'
        remove.innerHTML = icon('trash-2')
        remove.setAttribute('aria-label', '删除 ' + item.name)
        remove.onclick = () => {
          remove.textContent = '确认删除'
          remove.onclick = () => this.persist(this.saved.filter(entry => entry !== item), '已删除 ' + item.name)
        }
        row.append(remove)
      }
      this.list.append(row)
    }
  }
}
