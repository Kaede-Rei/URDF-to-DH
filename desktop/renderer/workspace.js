import { $, all, html, icon, escape } from './icons.js'
import { changeLayout, enterPage, fold, highlight } from './motion.js'

const pages = {
  files: ['模型文件', 'boxes', '打开 URDF 或复验导出的 ZIP'],
  chain: ['运动链选择', 'list-checks', '选择基座与工具中心点，检查关节顺序'],
  layers: ['模型资源', 'layers', '查看实体与碰撞网格，定位资源目录'],
  convert: ['运动学转换', 'box'],
  params: ['运动学参数', 'sliders-horizontal', '切换标准 DH、Craig MDH 和 URDF 原生链', 'convert'],
  frames: ['坐标变换', 'axis-3d', '查看基座补偿、工具补偿和关节原点', 'convert'],
  accuracy: ['精度验证', 'activity', '对照正运动学矩阵，回放最大误差姿态', 'convert'],
  mcu: ['MCU 集成', 'cpu'],
  device: ['执行器配置', 'settings-2', '校验标定映射，设置单精度误差预算', 'mcu'],
  delivery: ['模型导出', 'package-open', '检查导出内容，生成 C99 模型包', 'mcu'],
  settings: ['应用设置', 'settings-2', '主题、单位、动效与布局']
}
const children = key => Object.keys(pages).filter(id => pages[id][3] === key)
const title = key => pages[key][0]
const parent = key => pages[key][3]
const link = key => `<button class="ghost" data-page="${key}">${title(key)}</button>`
const doc = document.documentElement
const system = matchMedia('(prefers-color-scheme: dark)')
const prefsKey = 'studio.layout.v2'
const clamp = (n, min, max) => Math.max(min, Math.min(max, n))

export function directory(key) {
  const items = children(key)
  if (!items.length) return ''
  return `<h1>${title(key)}</h1><div class="caption">${key === 'mcu' ? '固件接入' : '模型与验证'}</div>` +
    items.map(id => `<button class="directory ghost" data-page="${id}">${icon(pages[id][1], 19)}
      <span><strong>${title(id)}</strong><small>${pages[id][2]}</small></span>${icon('arrow-right')}</button>`).join('')
}

export function menu(anchor, content) {
  const popup = $('#menu')
  html('#menu', content)
  popup.showPopover({ source: anchor })
  const r = anchor.getBoundingClientRect()
  const x = r.left > innerWidth / 2 ? r.right - popup.offsetWidth : r.left
  const y = r.bottom + 6
  const left = clamp(x, 8, innerWidth - popup.offsetWidth - 8)
  const top = y + popup.offsetHeight > innerHeight - 8 && r.top > popup.offsetHeight + 14
    ? r.top - popup.offsetHeight - 6 : clamp(y, 8, innerHeight - popup.offsetHeight - 8)
  popup.style.left = left + 'px'
  popup.style.top = top + 'px'
  popup.style.transformOrigin = `${clamp(r.left+r.width/2-left, 0, popup.offsetWidth)}px ${top < r.top ? 'bottom' : 'top'}`
  popup.querySelector('button:not(:disabled)')?.focus({ preventScroll: true })
}

export function panel(name, markup) {
  $('#dialogTitle').textContent = name
  html('#content', markup)
  if (!$('#panel').open) $('#panel').showModal()
}

export class Workspace {
  constructor(viewport, render, getAxes, select) {
    this.viewport = viewport
    this.render = render
    this.getAxes = getAxes
    this.select = select
    this.prefs = { theme: 'light', side: 'right', visible: {}, expanded: ['convert', 'mcu'] }
    try { Object.assign(this.prefs, JSON.parse(localStorage.getItem(prefsKey))) } catch {}
    this.history = []
    this.cursor = -1
    this.cameras = new Map()
    this.drawer = false
    this.bind()
    this.applyTheme()
    this.layout()
  }

  save() { localStorage.setItem(prefsKey, JSON.stringify(this.prefs)) }

  applyTheme() {
    const { theme, reduced } = this.prefs
    const dark = theme === 'dark' || (theme === 'system' && system.matches)
    doc.dataset.theme = dark ? 'dark' : 'light'
    doc.classList.toggle('reduced', !!reduced)
    html('#theme', icon(dark ? 'sun' : 'moon', 17))
    this.save()
  }

  bind() {
    all('[data-icon]').forEach(el => { el.outerHTML = icon(el.dataset.icon) })
    html('#railToggle', icon('panel-left', 18))
    $('#railToggle').onclick = () => {
      if (this.narrow) this.drawer = !this.drawer
      else this.prefs.collapsed = !this.prefs.collapsed
      this.layout(true)
      this.save()
    }
    $('#shade').onclick = () => { this.drawer = false; this.layout(true) }
    $('#close').onclick = () => $('#panel').close()
    $('#panel').onclick = e => {
      if (e.target !== $('#panel')) return
      const r = e.target.getBoundingClientRect()
      if (e.clientX < r.left || e.clientX > r.right || e.clientY < r.top || e.clientY > r.bottom) e.target.close()
    }
    $('#theme').onclick = () => {
      this.prefs.theme = doc.dataset.theme === 'dark' ? 'light' : 'dark'
      this.applyTheme()
      if (this.current === 'settings') this.render()
    }
    system.onchange = () => this.applyTheme()
    $('#search').onclick = () => this.search()
    document.addEventListener('pointerdown', () => doc.classList.remove('keyboard'), true)
    document.addEventListener('keydown', () => doc.classList.add('keyboard'), true)
    $('#menu').onkeydown = e => {
      if (!['ArrowUp','ArrowDown'].includes(e.key)) return
      e.preventDefault()
      const controls = all('#menu :is(button,input):enabled')
      const offset = e.key === 'ArrowDown' ? 1 : -1
      controls.at((controls.indexOf(e.target) + offset) % controls.length)?.focus()
    }
    $('#back').onclick = () => this.travel(-1)
    $('#forward').onclick = () => this.travel(1)
    $('#compare').onclick = () => this.showDock($('#refDock').hidden)
    $('#hideDock').onclick = () => this.showDock(false)
    $('#dockSide').onclick = () => {
      this.prefs.side = this.bottom ? 'right' : 'bottom'
      this.full = false
      this.layout(true)
      this.save()
    }
    $('#expand').onclick = () => { this.full = !this.full; this.layout(true) }
    document.addEventListener('click', e => {
      const button = e.target.closest('button')
      if (!button || button.disabled) return
      if (button.closest('#menu')) $('#menu').hidePopover()
      const { page, fold } = button.dataset
      if (page) this.go(page)
      if (fold) {
        const list = this.prefs.expanded
        this.prefs.expanded = list.includes(fold) ? list.filter(item => item !== fold) : [...list, fold]
        this.nav()
        this.save()
      }
    })
    window.addEventListener('keydown', e => {
      if (document.querySelector('dialog[open]')) return
      if (e.key === 'Escape') {
        if ($('#menu').matches(':popover-open')) return
        if (this.drawer) $('#shade').click()
        else if (this.full) $('#expand').click()
        return
      }
      const action = (e.ctrlKey || e.metaKey) && e.key === 'k' ? () => this.search()
        : e.altKey && { ArrowLeft: () => this.travel(-1), ArrowRight: () => this.travel(1),
          ArrowUp: () => this.go(parent(this.current)) }[e.key]
      if (action) { e.preventDefault(); action() }
    })
    window.addEventListener('resize', () => { $('#menu').hidePopover(); this.layout() })
    this.grip($('#railGrip'), () => 'rail')
    this.grip($('#dockGrip'), () => this.bottom ? 'height' : 'width')
  }

  grip(el, dimension) {
    el.ondblclick = () => { delete this.prefs[dimension()]; this.layout(true); this.save() }
    el.onpointerdown = e => {
      if (e.button !== 0 || !e.isPrimary) return
      const key = dimension()
      const size = el.parentElement.getBoundingClientRect()[key === 'height' ? 'height' : 'width']
      el.setPointerCapture(e.pointerId)
      el.onpointermove = m => {
        if (m.pointerId !== e.pointerId) return
        const delta = key === 'height' ? e.clientY - m.clientY : key === 'rail' ? m.clientX - e.clientX : e.clientX - m.clientX
        this.prefs[key] = size + delta
        this.layout()
      }
      el.onlostpointercapture = () => { el.onpointermove = null; this.save() }
    }
  }

  reset() {
    for (const key of ['height','width','rail','collapsed']) delete this.prefs[key]
    Object.assign(this.prefs, { visible: {}, side: 'right', expanded: ['convert','mcu'] })
    this.cameras.clear()
    this.viewport.setView('home')
    this.nav()
    this.layout(true)
    this.save()
  }

  showDock(visible) {
    this.prefs.visible[this.current] = visible
    this.full = false
    this.layout(true)
    this.save()
    if (visible && this.phone) $('#stage').scrollTop = 0
  }

  layout(animate = false) {
    changeLayout(animate, () => this.updateLayout())
  }

  updateLayout() {
    const p = this.prefs
    this.narrow = innerWidth < 1100
    if (!this.narrow) this.drawer = false
    this.phone = innerWidth < 760
    $('#rail').hidden = this.narrow ? !this.drawer : !!p.collapsed
    $('#shade').hidden = !this.drawer
    $('#railToggle').setAttribute('aria-expanded', !$('#rail').hidden)
    doc.style.setProperty('--rail-size', clamp(p.rail ?? 210, 176, Math.min(300, innerWidth * .65)) + 'px')
    const width = $('#stage').clientWidth
    const auto = width < 860
    this.bottom = p.side === 'bottom' || auto
    const visible = p.visible[this.current] ?? (!this.phone && this.current !== 'settings')
    $('#refDock').hidden = !visible
    $('#compare').setAttribute('aria-pressed', visible)
    const panelIcon = this.bottom && !this.phone ? 'panel-bottom' : 'panel-right'
    if ($('#compare').dataset.icon !== panelIcon) {
      $('#compare svg').outerHTML = icon(panelIcon,16)
      $('#compare').dataset.icon = panelIcon
    }
    $('#stage').classList.toggle('bottom', this.bottom)
    $('#stage').classList.toggle('full', visible && !!this.full)
    doc.style.setProperty('--dock-w', clamp(p.width ?? width * .34, 355, width - 480) + 'px')
    doc.style.setProperty('--dock-h', clamp(p.height ?? innerHeight * .39, 306, innerHeight - 295) + 'px')
    $('#dockSide').hidden = auto || !!this.full
    $('#dockGrip').hidden = this.full || this.phone
    const setButton = (id, label, name) => {
      const el = $(id)
      if (el.title === label) return
      el.setAttribute('aria-label', label)
      el.title = label
      el.innerHTML = icon(name, 15)
    }
    setButton('#dockSide', this.bottom ? '停靠右侧' : '停靠底部', this.bottom ? 'panel-right' : 'panel-bottom')
    setButton('#expand', this.full ? '还原对照' : '放大对照', this.full ? 'minimize' : 'maximize')
  }

  buildNav() {
    const item = key => {
      const kids = children(key)
      const row = `<div class="navrow">
        <button class="ghost" data-page="${key}">${parent(key) ? '' : icon(pages[key][1],17)}${title(key)}</button>
        ${kids.length ? `<button class="ghost square" data-fold="${key}" aria-label="展开或收起${title(key)}">${icon('chevron-right',13)}</button>` : ''}</div>`
      return row + (kids.length ? `<div class="fold"><div class="sub">${kids.map(item).join('')}</div></div>` : '')
    }
    html('#navigation', `<div class="rail-label">模型</div>${['files','chain','layers'].map(item).join('')}
      <div class="rail-label">工作区</div>${item('convert')}${item('mcu')}`)
  }

  nav() {
    const group = $('#navigation')
    const initial = !group.childElementCount
    if (initial) this.buildNav()
    const old = group.querySelector('.spring-marker') || group.querySelector('.active')
    const before = old?.getBoundingClientRect()
    for (const button of group.querySelectorAll('[data-fold]')) {
      fold(button, this.prefs.expanded.includes(button.dataset.fold), initial)
    }
    for (const button of group.querySelectorAll('[data-page]')) {
      const active = button.dataset.page === this.current
      button.parentElement.classList.toggle('active', active)
      if (active) button.setAttribute('aria-current','page')
      else button.removeAttribute('aria-current')
    }
    const active = group.querySelector('.active')
    if (active !== old) highlight(group, active?.closest('[inert]') ? null : active, before)
    $('#railfoot button').classList.toggle('active', this.current === 'settings')
    $('#back').disabled = this.cursor <= 0
    $('#forward').disabled = this.cursor === this.history.length - 1
    const up = parent(this.current)
    html('#crumbs', (up ? link(up) + icon('chevron-right',13) : '') +
      `<button id="siblings" class="ghost">${title(this.current)}${icon('chevron-down',12)}</button>`)
    $('#siblings').onclick = e => menu(e.currentTarget,
      (up ? children(up) : children(undefined)).map(link).join(''))
  }

  travel(step) {
    const key = this.history[this.cursor + step]
    if (key) { this.cursor += step; this.go(key, true) }
  }

  go(key, history = false) {
    if (!pages[key]) return
    $('#menu').hidePopover()
    this.drawer = false
    this.full = false
    if (this.current && this.current !== key) this.cameras.set(this.current, this.viewport.getCameraState())
    if (!history && this.current !== key) {
      this.history.splice(++this.cursor, Infinity, key)
    }
    const up = parent(key)
    if (up && !this.prefs.expanded.includes(up)) this.prefs.expanded.push(up)
    const changed = this.current !== key
    this.current = key
    this.nav()
    this.layout(true)
    if (changed && this.cameras.get(key)) this.viewport.setCameraState(this.cameras.get(key))
    this.render()
    if (changed && document.body.classList.contains('loaded')) enterPage($('#desk .inner'))
    $('#desk').scrollTop = $('#stage').scrollTop = 0
  }

  search() {
    $('#menu').hidePopover()
    const list = Object.entries(pages).map(([id, [name, symbol, hint]]) =>
      ({ name, symbol, hint: hint || '工作区', run: () => this.go(id) }))
    this.getAxes().forEach((joint,i) => list.push({
      name: 'J' + (i+1) + '　' + joint.name, symbol: 'focus', hint: joint.child,
      run: () => {
        this.go('params')
        this.select(i)
        if (this.phone) $('#page [aria-selected=true]')?.scrollIntoView({ block: 'nearest' })
      }
    }))
    panel('搜索功能', `<input id="query" placeholder="输入功能、关节或连杆名称" aria-label="搜索功能与关节" autofocus><div id="results"></div>`)
    const input = $('#query')
    let current, results
    function highlight(i) {
      current = i
      const buttons = all('#results button')
      buttons.forEach((button,j) => button.classList.toggle('active', j === i))
      buttons[i]?.scrollIntoView({ block: 'nearest' })
    }
    input.oninput = () => {
      const query = input.value.trim().toLowerCase().split(/\s+/)
      results = list.filter(item => query.every(s => (item.name + item.hint).toLowerCase().includes(s)))
      html('#results', results.map(item => `<button class="ghost">${icon(item.symbol)}<span>${escape(item.name)}</span><small>${escape(item.hint)}</small></button>`).join('') || '<p>没有匹配的功能或关节</p>')
      all('#results button').forEach((el,i) => {
        el.onclick = () => { $('#panel').close(); results[i].run() }
      })
      highlight(0)
    }
    input.onkeydown = e => {
      if (e.isComposing || !results.length) return
      if (e.key === 'Enter') { e.preventDefault(); all('#results button')[current].click() }
      if (!['ArrowDown','ArrowUp'].includes(e.key)) return
      e.preventDefault()
      highlight((current + results.length + (e.key === 'ArrowDown' ? 1 : -1)) % results.length)
    }
    input.oninput()
  }
}
