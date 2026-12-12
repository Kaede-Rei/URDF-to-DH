import { Viewport } from './viewport.js'
import { drawIcons, icon } from './icons.js'

const api = window.workbench
const $ = selector => document.querySelector(selector)
const all = selector => [...document.querySelectorAll(selector)]
const text = (selector, value) => { $(selector).textContent = value }
const html = (selector, value) => { $(selector).innerHTML = value }
const escape = value => String(value).replace(/[&<>"']/g, s => ({
  '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'
})[s])
const conventions = { standard: '标准 DH', modified: 'Craig MDH', native: 'URDF 原生链' }
const kind = { revolute: '旋转', continuous: '连续', prismatic: '移动', fixed: '固定' }
const si = () => $('#units').value === 'si'
const length = () => si() ? 'm' : 'mm'
const angle = () => si() ? 'rad' : '°'
const scale = linear => si() ? 1 : linear ? 1000 : 180 / Math.PI
const fixed = (value, digits = 3) => Number(value.toFixed(digits)).toFixed(digits)
const magnitude = value => value === 0 ? '0' : value.toExponential(3)
const stat = (name, value) => `<div class="stat between"><span>${escape(name)}</span><b>${escape(value)}</b></div>`
const matrix = rows => `<pre>${rows.map(row => row.map(x => fixed(x, 6).padStart(10)).join(' ')).join('\n')}</pre>`
const sampleSha = 'e79edf3d80b0f56ed56d70154edaea0436da0899e5ebf863c69763767beb5257'

let model, selection, axes = [], q = [], pose, selected = 0, convention = 'standard'
let validation, loading = false, validating = false, saving = false, disconnected = false
let previewId = 0, previewFailed = false
let mapping = [], preview, currentTab = 'model', poseVersion = 0, job = 0, meshJob = 0
let meshes = { loaded: 0, total: 0, errors: [] }
const layers = { collision: false, labels: true, dh: false }
const viewport = new Viewport($('#viewport'), selectAxis)
drawIcons()

let noticeTimer
function notice(message, duration = 6000) {
  clearTimeout(noticeTimer)
  text('#toast span', message)
  $('#toast').hidden = false
  if (duration) noticeTimer = setTimeout(() => { $('#toast').hidden = true }, duration)
}

function fail(error) {
  const message = String(error.message || error).replace(/^Error invoking remote method '[^']+': (?:Error: )?/, '')
  if (message.includes('URDF 源文件') && selection) {
    validation = null
    showValidation()
  }
  notice(message, 10000)
}
window.addEventListener('unhandledrejection', e => { e.preventDefault(); fail(e.reason) })
$('#toast button').onclick = () => { $('#toast').hidden = true }

function panel(title, content) {
  text('#panel h2', title)
  html('#content', content)
  if (!$('#panel').open) $('#panel').showModal()
}
const close = () => $('#panel').close()
$('#close').onclick = close
$('#panel').onclick = e => {
  if (e.target === $('#panel')) {
    const { left, right, top, bottom } = $('#panel').getBoundingClientRect()
    if (e.clientX < left || e.clientX > right || e.clientY < top || e.clientY > bottom) close()
  }
}

function controls() {
  const busy = loading || saving
  const empty = !selection || disconnected
  all('#mapping input, #mapping select, #resetMapping, #confirmed, .budgets input').forEach(e => {
    e.disabled = busy || empty
  })
  for (const name of ['#base','#tip','#open','#settings']) $(name).disabled = busy
  for (const name of ['#zero','#details','#configure','#rerun','#checkMapping']) $(name).disabled = busy || empty
  all('[data-tab]').forEach(b => { b.disabled = b.dataset.tab !== 'model' && (empty || busy) })
  all('[data-type]').forEach(b => { b.disabled = busy || empty || !selection?.models[b.dataset.type] })
  $('#export').disabled = busy || empty || !validation?.passed || validating || previewFailed || preview?.float32.passed === false
  text('#status', disconnected ? '计算服务已退出' : saving ? '正在写入并复算' : loading ? '加载模型' : '本地模式')
}

async function loadMeshes() {
  const token = ++meshJob, current = model
  text('#meshes', '加载中')
  const result = await viewport.load(current.geometry, i => api.readMesh(i, current.sha))
  if (token !== meshJob) return
  meshes = result
  text('#meshes', `网格 ${result.loaded} / ${result.total}`)
  setMode(result.loaded ? 'solid' : 'skeleton')
  if (result.errors.length) notice('部分网格缺失，点击左下角的显示图层定位资源目录')
}

function setMode(mode) {
  viewport.setMode(mode)
  all('[data-mode]').forEach(el => el.classList.toggle('active', el.dataset.mode === mode))
}

function options(target, items, value) {
  target.replaceChildren(...items.map(name => new Option(name, name)))
  target.value = value
}
function tips(base, choice = '') {
  const reachable = new Set([base])
  const edges = new Map()
  for (const j of model.joints) {
    if (!edges.has(j.parent)) edges.set(j.parent, [])
    edges.get(j.parent).push(j.child)
  }
  for (const link of reachable) for (const item of edges.get(link) || []) reachable.add(item)
  const links = [...model.leaves, ...model.links.filter(l => !model.leaves.includes(l))]
    .filter(link => link !== base && reachable.has(link))
  options($('#tip'), links, choice)
  $('#tip').prepend(new Option('选择末端', ''))
  $('#tip').value = links.includes(choice) ? choice : ''
  return links.filter(name => model.leaves.includes(name))
}

async function openModel(request, restore = false) {
  if (loading || saving) return
  close()
  loading = true
  controls()
  try {
    const next = await request()
    if (!next) return
    if (next.bundle) return showBundle(next)
    const keep = restore && model?.sha === next.sha && selection
    const previous = keep ? { base: selection.base, tip: selection.tip, q, mapping, convention } : null
    model = next
    disconnected = false
    $('#toast').hidden = true
    resetSelection()
    text('#filename', model.file)
    text('#modelName', model.robot)
    text('#hash', 'SHA-256  ' + model.sha.slice(0, 8))
    $('#hash').title = model.sha
    const base = previous?.base || model.roots[0]
    options($('#base'), [...new Set([base, ...model.joints.map(j => j.parent)])], base)
    const leaves = tips(base)
    const demo = model.sha === sampleSha && !previous
    const tip = previous?.tip || (demo ? 'link_tcp' : leaves.length === 1 ? leaves[0] : '')
    viewport.setPose({ frames: model.frames, base, chain: model.joints, tip })
    const geometry = loadMeshes()
    if (tip) {
      $('#tip').value = tip
      await choose(base, tip, previous || (demo ? { q: [0,112,70,42,0,0].map(v => v * Math.PI / 180), selected: 2 } : null))
    } else renderTree()
    await geometry
  } finally {
    loading = false
    controls()
  }
}

function resetSelection() {
  ++job
  ++poseVersion
  ++previewId
  selection = pose = validation = preview = null
  q = []; axes = []; mapping = []; validating = false
  $('#confirmed').checked = false
  for (const id of ['#tcp','#sliders','#parameters','#transforms','#chain','#mapStatus','#stats','#mapping','#preview']) html(id, '')
  text('#dof', '未选链')
  text('#delta', '选择一个工具中心点以生成参数')
  text('#quality', '待选链')
  $('#quality').className = 'badge'
  text('#mapHint', '先选择运动链')
  tab('model')
}

async function choose(base, tip, previous = null) {
  if (!tip || saving || !model) return
  const wasLoading = loading
  const ticket = ++job
  ++poseVersion
  const savedQ = new Map(axes.map((ax, i) => [ax.name, q[i]]))
  validating = false
  loading = true
  controls()
  try {
    const next = await api.select({ base, tip, revision: model.revision })
    if (job !== ticket) return
    model.revision = next.revision
    selection = next
    pose = validation = preview = null
    $('#confirmed').checked = false
    html('#preview', '')
    axes = next.chain.filter(j => j.joint_type !== 'fixed')
    selected = previous?.selected ?? Math.min(selected, axes.length - 1)
    convention = previous?.convention || convention
    if (!next.models[convention]) convention = 'native'
    q = previous?.q || axes.map((ax, i) => savedQ.get(ax.name) ?? next.initial[i])
    if (previous?.mapping) mapping = previous.mapping
    else resetDraft()
    tips(base, tip)
    text('#dof', axes.length + ' 自由度')
    text('#chain', base + '  →  ' + tip)
    renderTree()
    renderParameters()
    renderSliders()
    renderMapping()
    selectAxis(selected)
    tab(currentTab)
    if (next.diagnostic) notice(next.diagnostic)
    else if (next.models.standard?.note?.includes('近似平行')) notice(next.models.standard.note)
    await updatePose()
    if (ticket === job) runCheck()
  } catch (error) {
    $('#base').value = selection?.base || model.roots[0]
    tips($('#base').value, selection?.tip)
    renderTree()
    if (selection && !validation) runCheck()
    fail(error)
  } finally {
    loading = wasLoading
    controls()
  }
}

function baseChanged() {
  const base = $('#base').value
  const leaves = tips(base, selection?.tip)
  const tip = $('#tip').value || (leaves.length === 1 ? leaves[0] : null)
  if (tip) return choose(base, tip)
  resetSelection()
  renderTree()
  viewport.setPose({ frames: model.frames, base, chain: model.joints })
  controls()
}

function compareTip() {
  if (!selection) return null
  const end = selection.chain.at(-1)
  if (end.joint_type !== 'fixed') return null
  return model.joints.find(j => j.parent === end.parent && j.child !== end.child &&
    j.joint_type === 'fixed' && j.origin_rpy.every((v,i) => Math.abs(v-end.origin_rpy[i]) < 1e-8))
}

function renderTree() {
  const base = $('#base').value
  const tip = selection?.tip
  const compare = compareTip()
  if (compare) {
    const end = selection.chain.at(-1)
    const diff = Math.hypot(...compare.origin_xyz.map((v,i) => v - end.origin_xyz[i]))
    html('#delta', `与 <strong>${escape(compare.child)}</strong> 相距 <strong style="white-space:nowrap">${+fixed(diff * scale(true), 6)} ${length()}</strong>`)
  } else if (selection) {
    text('#delta', selection.diagnostic || '参数按所选基座与工具中心点生成')
  }
  const entry = (name, symbol, type, attrs = '', n = '') =>
    `<button class="text entry ${type}" ${attrs}>${n}${icon(symbol)}<span class="name" title="${escape(name)}">${escape(name)}</span>${type === 'tip' ? '<span class="muted">末端</span>' : ''}</button>`
  let rows = entry(base, 'cube', 'root', 'data-focus="base"')
  if (selection) {
    for (const j of selection.chain) {
      const i = axes.indexOf(j)
      if (i < 0) continue
      rows += `<button class="text entry" data-index="${i}"><span class="num">${String(i+1).padStart(2,'0')}</span>${icon('joint')}<span class="name" title="${escape(j.name)}">${escape(j.name)}</span><span class="muted">${kind[j.joint_type]}</span></button>`
    }
    rows += entry(tip, 'focus', 'tip', 'data-focus="tip"', '<span class="num"></span>')
  }
  html('#joints', rows)
  const others = [...$('#tip').options].map(o => o.value).filter(x => x && x !== tip && model.leaves.includes(x))
  text('#others summary', (tip ? '其他末端' : '可选末端') + ' · ' + others.length)
  $('#others').hidden = !others.length
  $('#others').open = !tip
  html('#others div', others.map(name => `<button class="text" data-tip="${escape(name)}">${escape(name)}</button>`).join(''))
}

function selectAxis(index) {
  if (!selection || !axes[index]) return
  selected = index
  all('[data-index]').forEach(e => {
    const on = Number(e.dataset.index) === index
    e.classList.toggle(e.classList.contains('poseitem') ? 'active' : 'chosen', on)
  })
  viewport.select(index)
}

function renderParameters() {
  if (!selection) return
  all('[data-type]').forEach(b => b.classList.toggle('active', b.dataset.type === convention))
  const data = selection.models[convention]
  const native = convention === 'native'
  const index = convention === 'modified' ? 'ᵢ₋₁' : ''
  const desc = native ? [`原点 XYZ · ${length()}`, '局部单位轴'] :
    [`a${index} <small>${length()}</small>`, `α${index} <small>${angle()}</small>`,
      `d <small>${length()}</small>`, `θ₀ <small>${angle()}</small>`]
  const rows = data.entries.map((item, i) => {
    const nums = native ? [item.origin.slice(0,3).map(r => +fixed(r[3] * scale(true), 6)).join(' '),
      item.axis.map(x => +fixed(x, 5)).join(' ')] :
      [item.a, item.alpha, item.d, item.theta].map((v, k) => fixed(v * scale(k%2 === 0), si() ? 5 : 3))
    return `<tr tabindex="0" data-index="${i}"><td>J${i+1}</td>${nums.map(n => `<td>${n}</td>`).join('')}</tr>`
  })
  html('#parameters', `<table><thead><tr>${['轴',...desc].map(h => `<th>${h}</th>`).join('')}</tr></thead><tbody>${rows.join('')}</tbody></table>`)
  const transforms = [['基座补偿', data.model_base_transform], ['工具补偿', data.model_tool_transform]]
  if (native) transforms.push(...data.entries.map((item, i) => ['J'+(i+1)+' 原点', item.origin]))
  html('#transforms', transforms.map(([name, mat]) => {
    const xyz = mat.slice(0,3).map((r, i) => Math.abs(r[3]) > 1e-12 ?
      'XYZ'[i] + ' ' + (r[3] > 0 ? '+' : '') + fixed(r[3] * scale(true), si() ? 5 : 3) : '').filter(Boolean)
    const rotation = mat.slice(0,3).some((r,i) => Math.abs(r[i] - 1) > 1e-10)
    const label = xyz.length === 1 && !rotation ? xyz[0] + ' ' + length() : rotation || xyz.length ? '查看矩阵' : '单位矩阵'
    return `<details><summary>${name}<span>${label}　›</span></summary>${matrix(mat)}<p class="note">平移分量单位为 m</p></details>`
  }).join(''))
  text('#unitStatus', si() ? '弧度显示' : '角度显示')
  selectAxis(selected)
}

function limits(i) {
  const [lo, hi] = selection.bounds[i]
  return [Math.min(lo, q[i]), Math.max(hi, q[i])]
}

function syncSlider(i) {
  const el = $('#sliders').children[i]
  const linear = axes[i].joint_type === 'prismatic'
  const [a, b] = limits(i)
  const display = el.querySelector('input[type=number]')
  const slider = el.querySelector('input[type=range]')
  display.value = fixed(q[i] * scale(linear), si() ? 6 : linear ? 3 : 1)
  slider.min = a
  slider.max = b
  slider.value = q[i]
  const pc = x => Math.max(0, Math.min(100, 100*(x-a)/(b-a || 1)))
  slider.style.setProperty('--a', Math.min(pc(q[i]), pc(0)) + '%')
  slider.style.setProperty('--b', Math.max(pc(q[i]), pc(0)) + '%')
}

function renderSliders() {
  html('#sliders', axes.map((ax, i) =>
    `<div class="poseitem" data-index="${i}"><label class="between">J${i+1}<span><input type="number" aria-label="J${i+1} 关节量" step="any">${ax.joint_type === 'prismatic' ? length() : angle()}</span></label><input type="range" aria-label="J${i+1} 滑块" step="any" min="0" max="1"></div>`
  ).join(''))
  axes.forEach((ax, i) => {
    syncSlider(i)
    const el = $('#sliders').children[i]
    const num = el.querySelector('input[type=number]')
    const slider = el.querySelector('input[type=range]')
    el.onfocusin = () => selectAxis(i)
    num.onkeydown = e => { if (e.key === 'Enter') num.blur() }
    num.onchange = () => {
      const next = num.valueAsNumber / scale(ax.joint_type === 'prismatic')
      const a = ax.limit.lower ?? -Infinity, b = ax.limit.upper ?? Infinity
      if (!Number.isFinite(next)) notice('请输入有效关节量')
      else if (ax.joint_type !== 'continuous' && (next < a || next > b)) {
        q[i] = Math.max(a, Math.min(b,next))
        notice('数值已限制在关节行程内')
      } else q[i] = next
      syncSlider(i)
      updatePose()
    }
    slider.oninput = () => {
      q[i] = slider.valueAsNumber
      syncSlider(i)
      updatePose()
    }
  })
  selectAxis(selected)
}

let poseBusy = false
async function updatePose() {
  ++poseVersion
  if (poseBusy) return
  poseBusy = true
  try {
    while (selection && !disconnected) {
      const version = poseVersion
      let result
      try {
        result = await api.pose({revision: model.revision, convention, q: [...q]})
      } catch (error) {
        if (version !== poseVersion) continue
        throw error
      }
      if (version !== poseVersion) continue
      pose = result
      viewport.setPose({ ...result, ...selection, compare: compareTip()?.child })
      html('#tcp', '<strong>TCP</strong><div class="divider"></div>' +
        result.tcp.slice(0,3).map((r,i) => `<span><b style="color:${['#ca463b','#12835a','#365ec0'][i]}">${'XYZ'[i]}</b>${fixed(r[3]*scale(true), si()?5:3)}</span>`).join('') +
        `<small>${length()}</small>`)
      if (currentTab === 'accuracy') renderMatrices()
      break
    }
  } finally { poseBusy = false }
}

function headerLabel() {
  return `${model.robot}　 /　${selection.base} → ${selection.tip}　 /　${conventions[convention]}`
}
function metrics(result) {
  return stat('样本数', result.sample_count.toLocaleString('en-US')) +
    stat('最大位置差', magnitude(result.max_position_error_m) + ' m') +
    stat('最大姿态差', magnitude(result.max_rotation_error_rad) + ' rad')
}

function showValidation() {
  const r = validation
  const label = validating ? '验证中' : !r ? '待验证' : r.passed ? '双精度通过' : '误差超限'
  const klass = r ? (r.passed ? 'good' : 'bad') : ''
  text('#quality', label)
  $('#quality').className = 'badge ' + klass
  html('#stats', r ? metrics(r) : `<p>${validating ? '正在比对源模型与所选约定' : '验证通过后可导出模型'}</p>`)
  if (selection) {
    text('#accuracyTitle', headerLabel())
    text('#rerun', validating ? '取消验证' : '重新验证')
    html('#summary', `<section>
      <div class="between"><h2>双精度正运动学</h2><span class="badge ${klass}">${label}</span></div>
      ${r ? metrics(r) + `<p>${r.sample_count - r.boundary_count} 组基准姿态与 ${r.boundary_count} 组边界姿态，种子 ${r.seed}，阈值 ${r.position_tolerance_m} m / ${r.rotation_tolerance_rad} rad</p>
      <div class="row"><button data-replay="max_position_q">回放最大位置差</button><button data-replay="max_rotation_q">回放最大姿态差</button></div>` : '<p>可随时取消或重新运行</p>'}
      </section>`)
    renderMatrices()
  }
  controls()
}

function renderMatrices() {
  if (!pose) return html('#matrices','')
  html('#matrices', `<div class="cards">
    <div class="card"><h3>原始 URDF</h3>${matrix(pose.tcp)}</div>
    <div class="card"><h3>${conventions[convention]}</h3>${matrix(pose.candidate)}</div></div>
    <section><h3>当前姿态</h3><p>q　${q.map(v => fixed(v,6)).join('　')}　·　m / rad</p>
    ${stat('位置差', magnitude(pose.position)+' m')}${stat('姿态差', magnitude(pose.rotation)+' rad')}</section>`)
}

async function runCheck() {
  if (!selection) return
  const ticket = ++job
  validation = null
  validating = true
  showValidation()
  try {
    const result = await api.validate({revision: model.revision, convention})
    if (ticket === job) validation = result
  } catch (e) {
    if (ticket === job) fail(e)
  } finally {
    if (ticket === job) {
      validating = false
      showValidation()
    }
  }
}

function tab(name) {
  if (name !== 'model' && !selection) return
  currentTab = name
  for (const key of ['center','right','accuracy','mcu']) {
    $('#' + key).hidden = (key === 'center' || key === 'right' ? 'model' : key) !== name
  }
  all('[data-tab]').forEach(el => el.classList.toggle('active', el.dataset.tab === name))
  if (name === 'accuracy') showValidation()
  if (name === 'mcu') text('#mcuTitle', headerLabel())
}

function resetDraft() {
  mapping = selection.mapping.map((r,i) => {
    const lo = r.joint_min, hi = r.joint_max
    return { ...r, actuator_min: lo, actuator_max: hi,
      joint_min: lo, joint_max: hi,
      actuator_unit: axes[i].joint_type === 'prismatic' ? 'm' : 'rad' }
  })
  $('#confirmed').checked = false
}

function resetPreview() {
  ++previewId
  previewFailed = false
  preview = null
  html('#preview','')
  text('#mapStatus', $('#confirmed').checked ? '已声明标定' : '待配置')
  text('#mapHint', $('#confirmed').checked ? '导出前将复核双向映射与关节行程' : '执行器方向和零位未确认，可导出几何模型')
  controls()
}

function renderMapping() {
  const fields = {
    actuator_id: '电机 ID', actuator_slot: '槽位', direction: '方向', reduction: '比例',
    joint_zero: '关节零点', actuator_zero: '电机零点', joint_min: '关节下限', joint_max: '关节上限',
    actuator_min: '电机下限', actuator_max: '电机上限', actuator_unit: '电机单位'
  }
  if (axes.some(j => j.joint_type === 'continuous')) fields.wrap = '多圈'
  html('#mapping', `<table><thead><tr><th>轴</th>${Object.values(fields).map(title => `<th>${title}</th>`).join('')}</tr></thead>
    <tbody>${mapping.map((row, i) => `<tr><td title="${escape(row.joint_name)}">J${i+1}</td>${Object.entries(fields).map(([key,title]) => {
      let choices
      if (key === 'direction') choices = [[1,'+1'],[-1,'−1']]
      if (key === 'actuator_unit') choices = axes[i].joint_type === 'prismatic' ? [['rad','rad'],['m','m']] : [['rad','rad']]
      if (key === 'wrap') {
        if (axes[i].joint_type !== 'continuous') return '<td>—</td>'
        choices = [['','待选'],['unwrapped','累计']]
      }
      const attrs = `aria-label="J${i+1} ${title}" title="${escape(row.joint_name)} · ${title}" data-i="${i}" data-field="${key}"`
      return '<td>' + (choices
        ? `<select ${attrs}>${choices.map(([v,n]) => `<option value="${v}" ${v === row[key]?'selected':''}>${n}</option>`).join('')}</select>`
        : `<input type="number" step="any" ${attrs} value="${row[key] ?? ''}">`) + '</td>'
    }).join('')}</tr>`).join('')}</tbody></table>`)
  // 保留原始精度，失焦时只缩短显示值
  all('#mapping input').forEach(input => {
    const raw = () => mapping[+input.dataset.i][input.dataset.field]
    input.onfocus = () => { input.value = raw() ?? ''; input.select() }
    input.onblur = () => {
      const value = raw()
      input.value = value == null ? '' : String(+value.toPrecision(6))
      input.title = axes[+input.dataset.i].name + ' · ' + (value ?? '待填写')
    }
    input.onblur()
  })
  resetPreview()
}

function exportOptions() {
  const a = $('#posBudget'), b = $('#rotBudget')
  const budget = a.value || b.value ? {position_m:a.valueAsNumber, rotation_rad:b.valueAsNumber} : null
  if (!a.validity.valid || !b.validity.valid || budget && !Object.values(budget).every(n => Number.isFinite(n) && n >= 0)) {
    throw new Error('请同时填写两个非负误差预算，或全部留空')
  }
  return { revision:model.revision, convention, confirmed:$('#confirmed').checked, mapping, budget }
}

async function checkConfig() {
  const data = exportOptions(), token = ++previewId
  $('#checkMapping').disabled = true
  text('#preview', '正在模拟单精度运算')
  try {
    const result = await api.preview(data)
    if (token !== previewId) return
    previewFailed = false
    preview = result.validation
    const r = preview.float32
    const label = r.passed == null ? '未指定预算' : r.passed ? '符合预算' : '超过预算，请检查模型与阈值'
    html('#preview', `<h3>主机单精度仿真 · ${label}</h3>${metrics(r)}
      <p>仅输入量化引入的最大位置差 ${magnitude(preview.input_rounding.max_position_error_m)} m，最大姿态差 ${magnitude(preview.input_rounding.max_rotation_error_rad)} rad</p>`)
    if (data.confirmed) text('#mapStatus', '映射已校验')
  } catch (e) {
    if (token !== previewId) return
    previewFailed = true
    text('#preview', '检查失败，请根据提示修正配置')
    fail(e)
  } finally { controls() }
}

function showBundle({file, bundle}, exported = false) {
  const m = bundle.manifest, v = bundle.validation
  const reason = exported ? '已回读文件并复算' : bundle.sourceChecked ? '包内样本与当前 URDF 一致' : '已核对摘要并复算包内样本，当前没有匹配的源 URDF'
  panel(exported ? '模型已导出' : '模型包复验', `<p>${escape(file)}</p>
    <span class="badge good">${reason}</span>
    <p>${escape(m.robot_name)}　·　${conventions[m.convention]}　·　${m.dof} 轴<br>${escape(m.base_link)} → ${escape(m.tcp_link)}</p>
    <code>SHA-256　${escape(m.source_sha256)}</code>
    <p>${m.confirmed ? '包含执行器双向映射' : '仅含几何模型'}，可将 arm_model.c 和 arm_model.h 加入固件工程，调用 arm_fk 复算</p>
    <h3>主机单精度仿真</h3>${metrics(v.float32)}
    <p>板端耗时、占用和精度待验证</p>`)
}

async function save() {
  const opts = exportOptions()
  saving = true
  controls()
  try {
    const result = await api.save(opts)
    if (result) showBundle({file: result.file, bundle: result}, true)
  } finally {
    saving = false
    controls()
  }
}

function showLayers() {
  if (!model) return
  const labels = { labels:'关节与末端标签', dh:'DH 行坐标系', collision:'碰撞网格' }
  const prefixes = new Set()
  for (const {filename: uri} of model.geometry) {
    if (!uri) continue
    if (uri.startsWith('package://')) prefixes.add(uri.slice(0, uri.indexOf('/', 10) + 1))
    const start = uri.lastIndexOf('meshes/')
    if (start >= 0) prefixes.add(uri.slice(0, start+7))
    else prefixes.add(uri.slice(0, uri.lastIndexOf('/')+1))
  }
  prefixes.delete('')
  panel('显示图层', Object.entries(labels).map(([key,name]) =>
    `<label class="confirm"><input type="checkbox" data-layer="${key}" ${layers[key]?'checked':''}>${name}</label>`
  ).join('') + `<h3>实体资源　${meshes.loaded} / ${meshes.total}</h3>
    <p>选择与下列前缀对应的目录，映射仅在本机保存</p>
    ${[...prefixes].map(p => `<code>${escape(p)}</code><button class="link" data-map="${escape(p)}">定位目录</button>`).join('')}
    <details><summary>资源清单</summary>${model.geometry.map(g => `<p class="note">${escape(g.link)} · ${g.layer === 'visual' ? '实体' : '碰撞'}<code>${escape(g.filename || g.type)}</code></p>`).join('')}</details>
    ${meshes.errors.map(e => `<p class="note warn">${escape(e)}</p>`).join('')}
    <div class="row"><button id="retry">重新加载网格</button></div>`)
  all('[data-layer]').forEach(input => { input.onchange = () => {
    layers[input.dataset.layer] = input.checked
    viewport.setLayers(layers)
  } })
  $('#retry').onclick = () => { close(); loadMeshes() }
  all('[data-map]').forEach(btn => { btn.onclick = async () => {
    if (await api.map(btn.dataset.map)) {
      close()
      await loadMeshes()
      showLayers()
    }
  } })
}

$('#settings').onclick = () => {
  panel('工作台设置', `<p>打开或拖入 URDF 来转换模型，拖入导出的 ZIP 可复验包内数据</p>
    <div class="row"><button id="reload">重新载入当前文件</button><button id="sample">打开 DM-Arm 样例</button></div>
    <p>滚轮缩放，左键旋转，右键平移，双击复位视角</p>
    <p class="note">Ctrl + O 打开模型　·　Ctrl + S 导出模型</p>
    <p class="note">URDF to DH 1.0　·　离线运行，不连接驱动器</p>`)
  $('#reload').onclick = () => { close(); openModel(api.reload, true) }
  $('#sample').onclick = () => { close(); openModel(api.sample) }
}
$('#open').onclick = () => openModel(api.open)
$('#layers').onclick = showLayers
$('#treeToggle').onclick = () => { $('#others').open = !$('#others').open }
$('#base').onchange = baseChanged
$('#tip').onchange = () => {
  if ($('#tip').value) choose($('#base').value, $('#tip').value)
  else {
    api.cancel()
    resetSelection()
    renderTree()
    viewport.setPose({ frames: model.frames, chain: model.joints, base: $('#base').value })
    controls()
  }
}
$('#units').onchange = () => {
  if (!selection) return
  renderParameters()
  renderTree()
  renderSliders()
  updatePose()
}
$('#view').onchange = () => viewport.setView($('#view').value)
$('#fit').onclick = () => { $('#view').value = 'home'; viewport.setView('home') }
$('#zero').onclick = () => {
  q = [...selection.initial]
  renderSliders()
  updatePose()
  if (q.some(v => v !== 0)) notice('零位超出行程的关节已回到合法中位')
}
$('#details').onclick = () => tab('accuracy')
$('#back').onclick = () => tab('model')
$('#configure').onclick = () => tab('mcu')
$('#rerun').onclick = () => {
  if (!validating) return runCheck()
  ++job
  validating = false
  api.cancel()
  showValidation()
}
$('#mapping').oninput = e => {
  const el = e.target
  const key = el.dataset.field
  if (!key) return
  mapping = mapping.map((row,i) => i !== +el.dataset.i ? row : { ...row,
    [key]: ['wrap','actuator_unit'].includes(key) ? el.value : el.value === '' ? null : Number(el.value)
  })
  $('#confirmed').checked = false
  resetPreview()
}
$('#resetMapping').onclick = () => { resetDraft(); renderMapping() }
for (const id of ['#confirmed','#rotBudget','#posBudget']) $(id).oninput = resetPreview
$('#checkMapping').onclick = checkConfig
$('#export').onclick = save
document.addEventListener('click', event => {
  const el = event.target.closest('button,[data-index]')
  if (!el || el.disabled) return
  const data = el.dataset
  if (data.index != null) selectAxis(+data.index)
  if (data.focus) $('#' + data.focus).focus()
  if (data.tab) tab(data.tab)
  if (data.mode) setMode(data.mode)
  if (data.tip && !loading) choose($('#base').value, data.tip)
  if (data.replay && validation) {
    q = [...validation[data.replay]]
    renderSliders()
    tab('model')
    updatePose()
    notice(data.replay === 'max_position_q' ? '已回放最大位置差姿态' : '已回放最大姿态差姿态')
  }
  if (data.type && convention !== data.type) {
    convention = data.type
    renderParameters()
    resetPreview()
    updatePose()
    runCheck()
  }
})
window.addEventListener('keydown', e => {
  if ($('#panel').open) return
  if (e.target.matches('tr[data-index]') && ['Enter',' '].includes(e.key)) {
    e.preventDefault()
    selectAxis(+e.target.dataset.index)
  }
  if (!e.ctrlKey || !['o','s'].includes(e.key)) return
  e.preventDefault()
  $(e.key === 'o' ? '#open' : '#export').click()
})
api.onLost(reason => {
  ++job
  disconnected = true
  validating = false
  validation = null
  showValidation()
  notice(reason + '，点击右上角设置可恢复配置', 0)
})
api.onDrop(openModel)
window.addEventListener('beforeunload', () => viewport.dispose())
openModel(api.sample)
