import { icon, escape as esc, messageOf } from './icons.js'

const fields = {
  actuator_id: '电机 ID', actuator_slot: '槽位', direction: '方向', actuator_unit: '电机单位', wrap: '多圈',
  reduction: '传动比', joint_zero: '关节零点', actuator_zero: '电机零点',
  joint_min: '关节下限', joint_max: '关节上限', actuator_min: '电机下限', actuator_max: '电机上限',
  position_m: '最大位置差', rotation_rad: '最大姿态差'
}
const groups = {
  mapping: {
    name: '执行器映射', keys: ['actuator_id', 'actuator_slot', 'direction', 'actuator_unit', 'wrap'],
    note: '电机 ID 和槽位各自唯一，槽位从 0 开始，连续关节使用累计多圈位置'
  },
  zero: {
    name: '比例与零点', keys: ['reduction', 'joint_zero', 'actuator_zero'],
    note: '电机位置 = 电机零点 + 方向 × 传动比 × (关节量 − 关节零点)'
  },
  limits: {
    name: '双端限位', keys: ['joint_min', 'joint_max', 'actuator_min', 'actuator_max'],
    note: '关节行程须在 URDF 限位内，电机行程须覆盖映射后的整个区间'
  },
  budget: {
    name: '精度预算', keys: ['position_m', 'rotation_rad'],
    note: '填写两项非负误差上限，或全部留空仅测量误差'
  }
}
// 仅在失焦时缩短非整数的显示值，预览和导出始终使用原始数值
const short = n => n == null ? '' : String(Number.isInteger(n) ? n : Number(n.toPrecision(6)))
const decimal = /^\+?(?:\d+(?:\.\d*)?|\.\d+)(?:e[+-]?\d+)?$/i
const blank = { position_m: '', rotation_rad: '' }
const budgetIds = { position_m: 'posBudget', rotation_rad: 'rotBudget' }
const groupOptions = Object.entries(groups).map(([id, g]) => `<option value="${id}">${g.name}</option>`).join('')

export class DevicePage {
  constructor(container, { onSelect, onChange, notify }) {
    this.root = container
    this.onSelect = onSelect
    this.onChange = onChange
    this.notify = notify
    this.find = selector => container.querySelector(selector)
    this.token = 0
    this.budget = { ...blank }
    this.confirmed = false
    this.busy = false
    this.group = 'mapping'
    const groupButton = id => `<button class="ghost" data-group="${id}">${groups[id].name}<span></span></button>`
    container.innerHTML = `
      <h1>执行器配置</h1>
      <div class="mc-tools">
        <label class="mc-search">${icon('search')}<input type="search" placeholder="搜索参数" aria-label="搜索参数"></label>
        <button class="ghost" id="resetMapping" title="还原全部配置" aria-label="还原全部配置">${icon('rotate-ccw')}<span>还原</span></button>
        <button class="primary" data-review="all"></button>
      </div>
      <div class="mc-layout">
        <nav aria-label="配置分组">
          <p>执行器</p>${groupButton('mapping')}${groupButton('zero')}${groupButton('limits')}
          <p>导出</p>${groupButton('budget')}
        </nav>
        <div class="mc-main">
          <div class="mc-head">
            <select aria-label="配置分组" class="mc-picker">${groupOptions}</select>
            <h2></h2>
            <div class="mc-mode"><button class="ghost" data-mc-mode="all">全部</button><button class="ghost" data-mc-mode="one">单轴</button></div>
            <button class="ghost mc-back">${icon('arrow-left')}返回配置</button>
          </div>
          <p class="mc-note"></p>
          <div id="mapping"></div>
          <button data-review="group"></button>
          <div class="mc-confirm">
            <label><input id="confirmed" type="checkbox">我已按实物标定并核对全部映射，导出时包含双向换算</label>
            <p></p>
          </div>
          <div class="mc-run">
            <button id="checkMapping">${icon('list-checks')}检查导出配置</button>
            <span aria-live="polite"></span>
          </div>
          <div id="preview" role="status"></div>
        </div>
      </div>`
    container.addEventListener('click', e => this.click(e.target.closest('button')))
    container.addEventListener('input', e => this.edit(e.target))
    container.addEventListener('focusin', ({ target }) => {
      if (!target.hasAttribute('data-i')) return
      this.pick(Number(target.dataset.i))
      if (target.type === 'number') {
        target.value = this.rows[this.selected][target.dataset.field] ?? ''
        target.select()
      }
    })
    container.addEventListener('focusout', ({ target }) => {
      if (target.type !== 'number' || !target.hasAttribute('data-i')) return
      const { i, field } = target.dataset
      const value = this.rows[i][field]
      target.value = short(value)
      target.title = this.rows[i].joint_name + ' · ' + (value ?? '待填写')
    })
  }

  load({ selection, axes, convention, selected }, restore = false) {
    this.revision = selection.revision
    this.convention = convention
    this.axes = axes
    this.selected = Math.max(0, Math.min(selected ?? 0, axes.length - 1))
    this.defaults = selection.mapping.map((r, i) => ({
      ...r, actuator_min: r.joint_min, actuator_max: r.joint_max,
      actuator_unit: axes[i].joint_type === 'prismatic' ? 'm' : 'rad'
    }))
    const same = this.rows?.length === axes.length && axes.every((ax, i) => this.rows[i].joint_name === ax.name)
    if (!restore || !same) {
      this.rows = structuredClone(this.defaults)
      this.budget = { ...blank }
      this.group = 'mapping'
      this.single = false
    }
    this.confirmed = false
    this.open(this.group)
    this.invalidate()
  }

  setBusy(bool) {
    this.busy = bool
    this.root.inert = bool
  }

  setConvention(key) {
    if (key === this.convention) return
    this.convention = key
    if (this.rows) this.invalidate()
  }

  select(i) {
    if (this.selected === i || !this.rows?.[i]) return
    this.selected = i
    if (this.single && !this.review && !this.search && this.group !== 'budget') this.render()
    else for (const row of this.root.querySelectorAll('.mc-axis')) {
      row.classList.toggle('mc-active', Number(row.dataset.axis) === i)
    }
  }

  pick(i) {
    if (this.selected === i) return
    this.select(i)
    this.onSelect(i)
  }

  budgetError() {
    const values = Object.values(this.budget)
    return values.some(v => v !== '') && values.some(v => !decimal.test(v.trim()) || !Number.isFinite(Number(v)))
  }

  options() {
    if (this.budgetError()) throw new Error('请同时填写两个非负误差预算，或全部留空')
    const { position_m, rotation_rad } = this.budget
    const budget = position_m === '' ? null : { position_m: Number(position_m), rotation_rad: Number(rotation_rad) }
    return { confirmed: this.confirmed, mapping: this.rows, budget }
  }

  status() {
    const float32 = this.validation?.float32 ?? null
    const blocked = this.budgetError() || Boolean(this.error || this.checking) || float32?.passed === false
    return { confirmed: this.confirmed, blocked, checked: Boolean(float32), float32, exported: this.exported }
  }

  recordExport(result) {
    this.exported = result
    this.validation = result.validation
    this.feedback()
  }

  invalidate() {
    this.token++
    this.exported = null
    this.validation = null
    this.error = ''
    this.checking = false
    this.feedback()
  }

  async check() {
    if (!this.rows || this.checking || this.busy) return
    const request = ++this.token
    this.error = ''
    this.validation = null
    this.checking = true
    this.feedback()
    try {
      const result = await window.workbench.preview({
        revision: this.revision, convention: this.convention, ...this.options()
      })
      if (request === this.token) this.validation = result.validation
    } catch (e) {
      if (request !== this.token) return
      this.error = messageOf(e)
      this.notify(this.error)
    } finally {
      if (request === this.token) {
        this.checking = false
        this.feedback()
        if (!this.root.hidden) this.find('#preview').scrollIntoView({ block: 'nearest' })
      }
    }
  }

  feedback() {
    this.find('#confirmed').checked = this.confirmed
    this.find('#resetMapping').disabled = this.find('[data-review=all]').disabled && !this.confirmed
    this.find('.mc-confirm p').textContent = this.confirmed
      ? '导出前将复核双向映射与关节行程' : '仅导出几何模型，未确认的映射不会写入固件'
    this.find('#checkMapping').disabled = this.checking
    const { blocked, float32: r } = this.status()
    const status = this.find('.mc-run span')
    status.className = this.checking ? '' : blocked ? 'mc-error' : r ? 'mc-ok' : ''
    status.textContent = this.checking ? '正在模拟单精度运算' : this.error ? '检查失败'
      : this.budgetError() ? '请同时填写两个非负误差预算，或全部留空'
      : !r ? '' : blocked ? '超过预算，请检查模型与阈值'
      : [this.confirmed ? '映射已校验' : '仅几何模型', r.passed ? '符合预算' : '未指定预算'].join(' · ')
    const metrics = (label, row) => `<tr><th>${label}</th><td>${row.max_position_error_m.toExponential(4)}</td>
      <td>${row.max_rotation_error_rad.toExponential(4)}</td></tr>`
    this.find('#preview').innerHTML = r ? `
      <h3>主机单精度仿真 · ${r.sample_count} 个样本</h3>
      <table><thead><tr><th>误差来源</th><th>最大位置差 · m</th><th>最大姿态差 · rad</th></tr></thead>
      <tbody>${metrics('总误差', r)}${metrics('输入量化', this.validation.input_rounding)}
      ${metrics('相同输入', this.validation.float32_same_input)}</tbody></table>
      <p>目标板的耗时、内存和精度仍需实测</p>` : `<p class="mc-error">${esc(this.error)}</p>`
    this.onChange()
  }

  open(group, review = '') {
    this.group = group
    this.review = review
    this.search = ''
    this.find('.mc-search input').value = ''
    this.render()
  }

  click(button) {
    if (!button || !this.rows) return
    const { group, review, mcMode, axis, go, revert } = button.dataset
    if (button.id === 'checkMapping') return this.check()
    if (button.id === 'resetMapping') {
      this.rows = structuredClone(this.defaults)
      this.budget = { ...blank }
      this.confirmed = false
      this.open(this.group)
      return this.invalidate()
    }
    if (group || review || button.matches('.mc-back')) return this.open(group || this.group, review)
    if (mcMode) {
      this.single = mcMode === 'one'
      this.render()
    }
    if (axis !== undefined) this.pick(Number(axis))
    if (go !== undefined) {
      const { id, i, key } = this.entries[go]
      if (i != null) this.pick(i)
      this.open(id)
      const selector = i == null ? '#' + budgetIds[key] : `[data-i="${i}"][data-field="${key}"]`
      this.find(selector)?.focus()
    }
    if (revert !== undefined) {
      const { key, i, original } = this.entries[revert]
      if (i == null) this.budget[key] = original
      else {
        this.rows[i][key] = original
        this.confirmed = false
      }
      this.render()
      this.invalidate()
    }
  }

  edit(el) {
    if (el.type === 'search') {
      this.search = el.value.trim().toLowerCase()
      this.review = ''
      return this.render()
    }
    if (el.matches('.mc-picker')) return this.open(el.value)
    const { field, i } = el.dataset
    if (el.id === 'confirmed') this.confirmed = el.checked
    else if (field in budgetIds) this.budget[field] = el.value
    else if (field) {
      this.rows[i][field] = ['wrap', 'actuator_unit'].includes(field) ? el.value
        : el.value === '' ? null : Number(el.value)
      this.confirmed = false
    } else return
    this.refresh()
    this.invalidate()
  }

  keys(id) {
    return groups[id].keys.filter(k => k !== 'wrap' || this.axes.some(ax => ax.joint_type === 'continuous'))
  }

  unit(key, i) {
    if (key === 'position_m') return 'm'
    if (key === 'rotation_rad') return 'rad'
    const joint = this.axes[i].joint_type === 'prismatic' ? 'm' : 'rad'
    const motor = this.rows[i].actuator_unit
    if (key === 'reduction') return motor + '/' + joint
    if (key.startsWith('joint_')) return joint
    return ['actuator_min', 'actuator_max', 'actuator_zero'].includes(key) ? motor : ''
  }

  field(key, i) {
    const title = fields[key]
    const unit = this.unit(key, i)
    const label = `<span>${title}<small>${unit}</small></span>`
    if (i == null) return `<label>${label}<input id="${budgetIds[key]}" inputmode="decimal" data-field="${key}"
      value="${esc(this.budget[key])}" placeholder="留空仅测量" autocomplete="off"></label>`
    const row = this.rows[i]
    const attr = `aria-label="J${i + 1} ${title}" title="${esc(row.joint_name)} · ${esc(row[key] ?? '待填写')}" data-i="${i}" data-field="${key}"`
    const type = this.axes[i].joint_type
    if (key === 'wrap' && type !== 'continuous') return `<label>${label}<small>不适用</small></label>`
    const choices = {
      direction: [[1, '+1'], [-1, '−1']],
      actuator_unit: type === 'prismatic' ? [['m', 'm'], ['rad', 'rad']] : [['rad', 'rad']],
      wrap: [['', '待选'], ['unwrapped', '累计']]
    }[key]
    const control = choices
      ? `<select ${attr}>${choices.map(([v, name]) => `<option value="${v}" ${v === row[key] ? 'selected' : ''}>${name}</option>`).join('')}</select>`
      : `<input type="number" step="any" ${attr} value="${short(row[key])}" placeholder="待填写">`
    return `<label>${label}${control}</label>`
  }

  render() {
    const id = this.group
    const listing = this.review || this.search
    const shared = id === 'budget'
    this.find('.mc-picker').value = id
    this.find('.mc-picker').hidden = Boolean(listing)
    this.find('.mc-head h2').textContent = this.search ? '搜索结果' : this.review ? '审阅改动' : groups[id].name
    this.find('.mc-mode').hidden = shared || Boolean(listing)
    this.find('.mc-back').hidden = !listing
    this.find('[data-mc-mode=all]').setAttribute('aria-pressed', !this.single)
    this.find('[data-mc-mode=one]').setAttribute('aria-pressed', this.single)
    this.find('.mc-note').textContent = this.search ? '选择参数跳转到对应字段' : this.review
      ? '对照初始草稿逐项核对，修改映射后需重新确认标定' : groups[id].note
    for (const button of this.root.querySelectorAll('[data-group]')) {
      button.setAttribute('aria-pressed', !listing && button.dataset.group === id)
    }
    const pane = this.find('#mapping')
    const keys = this.keys(id)
    if (listing) pane.innerHTML = this.list()
    else if (shared) pane.innerHTML = `<div class="mc-form budgets">${keys.map(k => this.field(k, null)).join('')}</div>`
    else if (this.single) {
      pane.innerHTML = `<div class="mc-strip">${this.rows.map((r, i) =>
        `<button class="ghost" data-axis="${i}" title="${esc(r.joint_name)}" aria-pressed="${i === this.selected}">J${i + 1}</button>`
      ).join('')}</div>
        <div class="mc-label">J${this.selected + 1} <small>${esc(this.rows[this.selected].joint_name)}</small></div>
        <div class="mc-form">${keys.map(k => this.field(k, this.selected)).join('')}</div>`
    } else {
      let mixed = false
      const titles = keys.map(key => {
        const units = [...new Set(this.rows.map((_, i) => this.unit(key, i)))]
        if (units.length > 1) mixed = true
        return `<span>${fields[key]}<small>${units.length > 1 ? '见各轴' : units[0]}</small></span>`
      })
      const rows = this.rows.map((row, i) => `
        <div class="mc-axis ${i === this.selected ? 'mc-active' : ''}" data-axis="${i}">
          <button class="mc-label ghost" data-axis="${i}" title="${esc(row.joint_name)}">J${i + 1}<small>${esc(row.joint_name)}</small></button>
          ${keys.map(k => this.field(k, i)).join('')}
        </div>`)
      pane.innerHTML = `<div class="mc-sheet cols-${keys.length} ${mixed ? 'mixed' : ''}">
        <div class="mc-legend"><span>关节</span>${titles.join('')}</div>${rows.join('')}</div>`
    }
    this.refresh()
  }

  entriesFor(id) {
    if (id === 'budget') return groups.budget.keys.map(key => ({ id, key, i: null, value: this.budget[key], original: '' }))
    const keys = this.keys(id)
    return this.rows.flatMap((row, i) => keys
      .filter(k => k !== 'wrap' || this.axes[i].joint_type === 'continuous')
      .map(key => ({ id, i, key, value: row[key], original: this.defaults[i][key] })))
  }

  list() {
    const entries = this.review === 'group' ? this.entriesFor(this.group) : Object.keys(groups).flatMap(id => this.entriesFor(id))
    this.entries = entries.filter(({ id, key, i, value, original }) => {
      if (this.review) return value !== original
      const joint = i == null ? '' : `J${i + 1} ${this.rows[i].joint_name}`
      return [joint, groups[id].name, fields[key], key].join(' ').toLowerCase().includes(this.search)
    })
    if (!this.entries.length) return `<p class="mc-empty">${this.review ? '暂无改动' : '没有匹配的参数'}</p>`
    const format = value => value === 'unwrapped' ? '累计' : value === '' || value == null ? '未填' : esc(value)
    return this.entries.map(({ id, key, i, value, original }, index) => `
      <div class="mc-diff">
        <button class="ghost" data-go="${index}">
          <span>${i == null ? '' : 'J' + (i + 1) + ' · '}${fields[key]}
            <small>${groups[id].name} ${i == null ? '' : esc(this.rows[i].joint_name)}</small></span>
          <span>${this.review ? format(original) + icon('arrow-right') : ''}
            <strong>${format(value)} ${this.unit(key, i)}</strong></span>
        </button>
        ${this.review ? `<button class="ghost" data-revert="${index}">${icon('rotate-ccw')}还原</button>` : ''}
      </div>`).join('')
  }

  refresh() {
    let count = 0
    const editedAxes = new Set()
    for (const id of Object.keys(groups)) {
      const edits = this.entriesFor(id).filter(item => item.value !== item.original)
      count += edits.length
      this.find(`[data-group="${id}"] span`).textContent = edits.length || ''
      if (id === this.group) {
        for (const item of edits) editedAxes.add(item.i)
        const button = this.find('[data-review=group]')
        button.hidden = Boolean(this.review || this.search || !edits.length)
        button.innerHTML = icon('arrow-right') + '仅审阅本组 ' + edits.length
      }
    }
    for (const el of this.root.querySelectorAll('[data-field]')) {
      const { i, field } = el.dataset
      const changed = i == null ? this.budget[field] !== '' : this.rows[i][field] !== this.defaults[i][field]
      el.classList.toggle('mc-edited', changed)
    }
    for (const el of this.root.querySelectorAll('.mc-strip button')) {
      el.classList.toggle('mc-edited', editedAxes.has(Number(el.dataset.axis)))
    }
    const review = this.find('[data-review=all]')
    review.textContent = '审阅改动 ' + count
    review.disabled = count === 0
  }
}
