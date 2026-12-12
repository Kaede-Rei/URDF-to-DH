import { Viewport } from './viewport.js'
import { PosePanel } from './pose.js'
import { DevicePage } from './device.js'
import { solvePosition } from './ik.js'
import { Workspace, menu, panel, directory } from './workspace.js'
import { $, all, html, icon, escape, messageOf } from './icons.js'
import * as pages from './pages.js'

const api = window.workbench
const sample = 'e79edf3d80b0f56ed56d70154edaea0436da0899e5ebf863c69763767beb5257'
const state = {
  model: null, selection: null, axes: [], selected: 0, q: [], pose: null, convention: 'standard',
  validation: null, validating: false, loading: false, saving: false, lost: false,
  layers: { collision: false, labels: true, dh: false, grid: true, joints: false, tool: true },
  mode: 'solid'
}
const busy = () => state.loading || state.saving
const viewport = new Viewport($('#viewport'), selectAxis)
const poses = new PosePanel($('#posePanel'), {
  onSelect: selectAxis, onPose: q => { state.q = q; updatePose() },
  onReference: pose => viewport.setReference(pose), notify
})
const device = new DevicePage($('#devicePage'), {
  onSelect: selectAxis, notify,
  onChange: () => {
    if (workspace.current === 'delivery') render()
    else controls()
  }
})
const workspace = new Workspace(viewport, render, () => state.axes, selectAxis)
state.si = !!workspace.prefs.si
let timer, validationId = 0, poseId = 0, poseBusy = false, drag

function notify(message, duration = 4500) {
  clearTimeout(timer)
  $('#toast span').textContent = message
  $('#toast').hidden = false
  if (duration) timer = setTimeout(() => { $('#toast').hidden = true }, duration)
}
function fail(error) {
  const message = messageOf(error)
  if (message.includes('URDF 源文件') && state.selection) {
    state.validation = null
    updateValidation()
  }
  notify(message, 10000)
}
window.addEventListener('unhandledrejection', e => { e.preventDefault(); fail(e.reason) })
$('#toast button').onclick = () => { $('#toast').hidden = true }

function exportBlock() {
  if (busy()) return '请等待当前操作完成'
  if (state.lost) return '计算服务已退出，请重新载入'
  if (!state.selection) return '请先选择运动链'
  if (!state.validation?.passed || state.validating) return '请等待双精度验证通过'
  if (device.status().blocked) return '请先检查执行器配置和单精度预算'
  return ''
}

function controls() {
  const locked = busy() || state.lost
  device.setBusy(locked)
  poses.setBusy(locked)
  for (const el of all('[data-file],#retry,[data-map]')) el.disabled = busy()
  for (const el of all('#base,#tip,[data-tip],#rerun,[data-replay]')) el.disabled = locked
  for (const el of all('[data-type]')) el.disabled = locked || !state.selection?.models[el.dataset.type]
  const button = $('#export')
  if (button) {
    const reason = exportBlock()
    button.disabled = !!reason
    button.title = reason || '保存模型包 · Ctrl+S'
    button.lastChild.nodeValue = state.saving ? '导出中' : '导出模型'
  }
  $('#status span').textContent = state.lost ? '服务已退出' : state.saving ? '写入复算' : state.loading ? '加载中' : '离线计算'
  $('#status').classList.toggle('error',state.lost)
  $('#view span').textContent = pages.views[viewport.view]
  if ($('#quality')) {
    html('#quality',icon(state.validation?.passed ? 'circle-check' : 'activity',15) + pages.quality(state) + icon('chevron-right',14))
    $('#quality').classList.toggle('bad',state.validation?.passed === false)
  }
}

function render() {
  const key = workspace.current
  const dir = directory(key)
  const isDevice = key === 'device' && !!state.selection
  $('#devicePage').hidden = !isDevice
  $('#page').hidden = isDevice
  let markup = ''
  if (dir) markup = dir
  else if (key === 'settings') markup = pages.settings(workspace.prefs)
  else if (!state.model && key !== 'files') markup = '<h1>运动学参数</h1><p>正在载入模型</p>'
  else if (key === 'files') markup = pages.files(state.model)
  else if (key === 'layers') markup = pages.resources(state)
  else if (key === 'chain' || !state.selection) markup = pages.chainPage(state)
  else if (key === 'params') markup = pages.params(state)
  else if (key === 'frames') markup = pages.frames(state)
  else if (key === 'accuracy') markup = pages.accuracy(state)
  else if (key === 'delivery') markup = pages.delivery(state,device.status())
  html('#page',markup)
  controls()
}

function selectAxis(i) {
  if (!state.axes[i]) return
  state.selected = i
  viewport.select(i)
  poses.select(i)
  device.select(i)
  for (const el of all('[data-axis-id]')) el.setAttribute('aria-selected',+el.dataset.axisId === i)
  if ($('#limits')) html('#limits',pages.range(state,i))
  const row = $('#page tr[aria-selected=true]')
  if (row && !workspace.phone) row.scrollIntoView({block:'nearest'})
}

async function loadMeshes() {
  const {model} = state
  const result = await viewport.load(model.geometry, i => api.readMesh(i,model.sha))
  if (model !== state.model) return
  state.meshes = result
  state.mode = result.loaded ? 'solid' : 'skeleton'
  viewport.setMode(state.mode)
  if (workspace.current === 'layers') render()
  if (result.errors.length) notify('部分网格未载入，请在模型资源中定位目录')
}

function invalidateSelection(base) {
  ++validationId
  ++poseId
  drag = null
  Object.assign(state,{ base, selection: null, selected: 0, axes: [], q: [], pose: null, validation: null, validating: false })
  poses.clear()
  viewport.setPose({ frames: state.model.frames, chain: state.model.joints, base })
}

async function openModel(request,restore = false) {
  if (busy()) return
  $('#panel').close()
  $('#menu').hidePopover()
  state.loading = true
  controls()
  try {
    const model = await request()
    if (!model) return
    if (model.bundle) return panel('模型包复验',pages.bundleInfo(model,false))
    const previous = restore && model.sha === state.model?.sha && state.selection ?
      { ...state.selection, q: state.q, selected: state.selected } : null
    state.model = model
    state.meshes = null
    state.lost = false
    $('#robot').textContent = model.robot
    $('#toast').hidden = true
    viewport.setModelName(model.robot)
    workspace.cameras.clear()
    const base = previous?.base || model.roots[0]
    invalidateSelection(base)
    const leaves = pages.tips(model,base).filter(l => model.leaves.includes(l))
    const demo = model.sha === sample
    const tip = previous?.tip || (demo ? 'link_tcp' : leaves.length === 1 ? leaves[0] : '')
    const geometry = loadMeshes()
    if (tip) await choose(base,tip,previous || (demo ? {
      selected: 2, q: [12,57,49,-42,-12,36].map(x => x*Math.PI/180)
    } : null),!!previous)
    workspace.go(!state.selection ? 'chain' : previous ? workspace.current : 'params')
    await geometry
    document.body.classList.add('loaded')
  } catch (error) {
    if (!state.model) workspace.go('files')
    throw error
  } finally { state.loading = false; controls() }
}

async function choose(base,tip,initial = null,restore = false) {
  const {model,loading} = state
  if (!model || state.saving || state.lost) return
  if (!tip) {
    invalidateSelection(base)
    api.cancel()
    return workspace.go('chain')
  }
  if (state.selection?.base === base && state.selection.tip === tip) return
  if (state.validating) {
    ++validationId
    state.validating = false
  }
  const current = new Map(state.axes.map((ax,i) => [ax.name,state.q[i]]))
  state.loading = true
  controls()
  try {
    const selection = await api.select({base,tip,revision:model.revision})
    model.revision = selection.revision
    ++validationId
    ++poseId
    drag = null
    const axes = selection.chain.filter(ax => ax.joint_type !== 'fixed')
    const selected = initial?.selected ?? Math.min(state.selected,axes.length-1)
    const q = initial?.q || axes.map((ax,i) => current.get(ax.name) ?? selection.initial[i])
    Object.assign(state,{selection,base,axes,selected,q,pose:null,validation:null,validating:false})
    if (!selection.models[state.convention]) state.convention = 'native'
    workspace.cameras.clear()
    poses.load(state)
    device.load(state,restore)
    selectAxis(selected)
    render()
    if (selection.diagnostic) notify(selection.diagnostic)
    else if (selection.models.standard?.note?.includes('近似平行')) notify(selection.models.standard.note)
    await updatePose()
    if (!state.lost) validate()
  } catch (error) {
    render()
    fail(error)
    if (state.selection && !state.validation && !state.lost) validate()
  } finally { state.loading = loading; controls() }
}

// 合并连续拖动请求，旧姿态的计算结果不能覆盖新链或新约定
async function updatePose() {
  ++poseId
  if (poseBusy) return
  poseBusy = true
  try {
    while (state.selection && !state.lost) {
      const ticket = poseId
      const {q,model,selection,convention} = state
      let pose
      try { pose = await api.pose({ revision:model.revision, convention, q }) }
      catch (error) {
        if (ticket !== poseId) continue
        throw error
      }
      if (ticket !== poseId) continue
      state.pose = pose
      viewport.setPose({ ...pose,...selection, compare:pages.compareTip(state)?.child })
      poses.update(q,pose)
      if ($('#matrices')) html('#matrices',pages.matrices(state))
      break
    }
  } finally { poseBusy = false }
}

viewport.onDragTCP = (delta,phase) => {
  if (!state.selection || busy() || state.lost) return false
  if (phase === 'start') {
    if (!state.pose || poseBusy) return false
    drag = state.q.slice()
    return
  }
  if (!drag) return
  poses.trial(phase === 'cancel' ? drag : solvePosition(state.selection.models.native,state.axes,drag,delta))
  if (phase !== 'move') drag = null
}

function updateValidation() {
  if (['accuracy','delivery'].includes(workspace.current)) render()
  else controls()
}

async function validate() {
  if (!state.selection || state.lost) return
  const ticket = ++validationId
  state.validation = null
  state.validating = true
  updateValidation()
  try {
    const result = await api.validate({ revision:state.model.revision, convention:state.convention })
    if (ticket === validationId) state.validation = result
  } catch (e) {
    if (ticket === validationId) fail(e)
  } finally {
    if (ticket === validationId) {
      state.validating = false
      updateValidation()
    }
  }
}

async function save() {
  const reason = exportBlock()
  if (reason) return notify(reason)
  const options = device.options()
  state.saving = true
  controls()
  try {
    const result = await api.save({ revision:state.model.revision,convention:state.convention,...options })
    if (result) {
      device.recordExport(result)
      panel('模型已导出',pages.bundleInfo({file:result.file,bundle:result},true))
    }
  } finally { state.saving = false; controls() }
}

$('#open').onclick = e => {
  menu(e.currentTarget, `<small>${escape(state.model?.file || '模型文件')}</small>${pages.fileActions()}`)
  controls()
}
$('#status').onclick = e => {
  menu(e.currentTarget, `<small>本地计算服务　·　${state.lost?'已退出':'离线运行'}</small>
    <button class="ghost" data-page="files">${icon('file-text')}${escape(state.model?.file || '模型文件')}</button>
    <button class="ghost" data-file="reload">${icon('refresh-cw')}重新载入当前文件</button>`)
  controls()
}
$('#view').onclick = e => menu(e.currentTarget, Object.entries(pages.views).map(([id,title]) =>
  `<button class="ghost" data-view="${id}">${title}${viewport.view === id ? icon('check') : ''}</button>`).join(''))
$('#fit').onclick = () => { viewport.setView('home'); controls() }
$('#viewport').addEventListener('dblclick',controls)
$('#layers').onclick = e => menu(e.currentTarget,pages.layerOptions(state) +
  `<button class="ghost" data-page="layers">${icon('layers')}模型资源${icon('arrow-right')}</button>`)

document.addEventListener('change',e => {
  const el = e.target
  if (el.id === 'base') {
    const links = pages.tips(state.model,el.value)
    const leaves = links.filter(l => state.model.leaves.includes(l))
    const tip = links.includes(state.selection?.tip) ? state.selection.tip : leaves.length === 1 ? leaves[0] : ''
    choose(el.value,tip)
  } else if (el.id === 'tip') choose(state.base,el.value)
  else if (el.id === 'units') {
    state.si = workspace.prefs.si = el.value === 'si'
    workspace.save()
    poses.setUnits(state.si)
    render()
  } else if (el.id === 'reduced') {
    workspace.prefs.reduced = el.checked
    workspace.applyTheme()
  } else if (el.dataset.layer) {
    const key = el.dataset.layer
    state.layers[key] = el.checked
    if ((key === 'tool' || key === 'joints') && el.checked) state.layers.labels = true
    viewport.setLayers(state.layers)
    all('[data-layer]').forEach(input => { input.checked = state.layers[input.dataset.layer] })
  }
})

document.addEventListener('click',async e => {
  const el = e.target.closest('button,[data-axis-id]')
  if (!el || el.disabled) return
  const data = el.dataset
  if (data.file) return openModel(api[data.file],data.file === 'reload')
  if (el.id === 'export') return save()
  if (el.id === 'report') {
    const bundle = device.status().exported
    if (bundle) panel('最近导出结果',pages.bundleInfo({file:bundle.file,bundle},true))
  }
  if (data.axisId != null) selectAxis(+data.axisId)
  if (data.tip) return choose(state.base,data.tip)
  if (data.theme) {
    workspace.prefs.theme = data.theme
    workspace.applyTheme()
    render()
  }
  if (el.id === 'resetLayout') { workspace.reset(); notify('已恢复默认布局') }
  if (data.view) { viewport.setView(data.view); controls() }
  if (data.mode) {
    viewport.setMode(data.mode)
    state.mode = data.mode
    if (workspace.current === 'layers') render()
  }
  if (el.id === 'retry' || data.map) {
    if (busy()) return
    state.loading = true
    controls()
    try {
      if (!data.map || await api.map(data.map)) await loadMeshes()
    } finally { state.loading = false; controls() }
  }
  if (el.id === 'rerun') {
    if (!state.validating) return validate()
    ++validationId
    state.validating = false
    api.cancel()
    updateValidation()
  }
  if (data.replay && state.validation) {
    workspace.showDock(true)
    poses.trial(state.validation[data.replay])
    notify(data.replay === 'max_position_q' ? '已回放最大位置差姿态' : '已回放最大姿态差姿态')
  }
  if (data.type && data.type !== state.convention) {
    state.convention = data.type
    state.validation = state.pose = null
    device.setConvention(data.type)
    render()
    updatePose()
    validate()
  }
})

window.addEventListener('keydown', e => {
  if (document.querySelector('dialog[open]')) return
  if (e.target.matches('[data-axis-id]') && ['Enter',' '].includes(e.key)) {
    e.preventDefault()
    selectAxis(+e.target.dataset.axisId)
  }
  if (!(e.ctrlKey || e.metaKey) || !['o','s'].includes(e.key)) return
  e.preventDefault()
  $('#menu').hidePopover()
  if (e.key === 'o') openModel(api.open)
  else save()
})
api.onLost(reason => {
  ++validationId
  ++poseId
  state.lost = true
  state.validating = false
  state.validation = null
  updateValidation()
  notify(reason + '，可从顶部模型菜单重新载入',0)
})
api.onDrop(openModel)
window.addEventListener('beforeunload', () => viewport.dispose())
workspace.go('params')
openModel(api.sample)
