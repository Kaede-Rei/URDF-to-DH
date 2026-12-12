import { escape as esc, icon } from './icons.js'

export const conventions = { standard: '标准 DH', modified: 'Craig MDH', native: 'URDF 原生链' }
export const views = { home: '透视图', front: '正视图', side: '侧视图', top: '俯视图', back: '后视图' }
const kind = { revolute: '旋转', continuous: '连续', prismatic: '移动', fixed: '固定' }
const num = (v, digits = 3) => Number(v.toFixed(digits)).toFixed(digits)
const scientific = v => v === 0 ? '0' : v.toExponential(3)
const matrix = rows => `<pre>${rows.map(row => row.map(x => num(x,6).padStart(10)).join(' ')).join('\n')}</pre>`
const stat = (name,value) => `<div class="stat between"><span>${name}</span><code>${esc(value)}</code></div>`
const go = (key, label) => `<button data-page="${key}" class="ghost jump">${label}${icon('arrow-right',15)}</button>`
const heading = (name, tools = '') => `<div class="heading between"><h1>${name}</h1>${tools}</div>`
const save = `<button class="primary" id="export" title="保存模型包 · Ctrl+S">${icon('download')}导出模型</button>`
const selector = (id, label, values, current) => `<select id="${id}" aria-label="${label}">${values.map(([key,name]) =>
  `<option value="${esc(key)}" ${key === current ? 'selected' : ''}>${esc(name)}</option>`).join('')}</select>`
const units = si => selector('units', '显示单位', [['human','mm / °'],['si','m / rad']], si ? 'si' : 'human')
const segment = (name, choices, current, allowed = choices) =>
  `<div class="segment">${Object.entries(choices).map(([key,label]) =>
    `<button class="ghost" data-${name}="${key}" aria-pressed="${current === key}" ${allowed[key] ? '' : 'disabled'}>${label}</button>`).join('')}</div>`
const check = (label, attr, on) => `<label class="check"><input type="checkbox" ${attr} ${on ? 'checked' : ''}>${label}</label>`
const table = (head, rows) => `<div class="scroll-table"><table><thead><tr>${head.map(h => `<th>${h}</th>`).join('')}</tr></thead><tbody>${rows.join('')}</tbody></table></div>`
const cells = values => values.map(v => `<td>${esc(v)}</td>`).join('')
const axisName = (axis,i) => `<td class="axisName">J${i+1}<small title="${esc(axis.name)}">${esc(axis.name)}</small></td>`
const row = (i, selected, content) => `<tr tabindex="0" data-axis-id="${i}" aria-selected="${selected === i}">${content}</tr>`

export function settings(prefs) {
  return heading('应用设置') + `
    <div class="stat between">外观主题${segment('theme', {light:'浅色',dark:'深色',system:'跟随系统'},prefs.theme)}</div>
    <div class="stat between">显示单位${units(prefs.si)}</div>
    <div class="stat between">动效${check('减少动态效果','id="reduced"',prefs.reduced)}</div>
    <div class="stat between">导航与模型对照<button id="resetLayout">${icon('rotate-ccw')}恢复布局</button></div>
    <h2>快捷操作</h2>` + [
      ['打开模型或复验 ZIP','Ctrl O'],['搜索功能与关节','Ctrl K'],['导出模型','Ctrl S'],
      ['后退与前进','Alt ← / →'],['返回上级','Alt ↑'],['退出放大或取消拖动','Esc']
    ].map(([k,v]) => `<div class="stat between">${k}<kbd>${v}</kbd></div>`).join('') +
    '<p>左键旋转，右键或中键平移，滚轮以光标为中心缩放，双击复位视角<br>拖动 TCP 圆点可在视平面内试调位置，求解受关节行程约束，末端朝向随姿态变化</p><p>URDF to DH Studio　·　2.1　·　离线运行</p>'
}

export function fileActions() {
  return `<button class="ghost" data-file="open">${icon('folder-open')}打开模型或 ZIP<kbd>Ctrl O</kbd></button>
    <button class="ghost" data-file="reload">${icon('refresh-cw')}重新载入当前文件</button>
    <button class="ghost" data-file="sample">${icon('box')}打开 DM-Arm 样例</button>`
}

export function files(model) {
  return heading('模型文件', `<button class="primary" data-file="open">${icon('folder-open')}打开文件</button>`) +
    '<p>拖入 URDF 或 XML 开始转换，拖入已导出的 ZIP 复验模型包</p>' +
    (model ? stat('当前文件',model.file) + stat('机械臂',model.robot) + stat('连杆与关节',model.links.length + ' / ' + model.joints.length) +
      stat('SHA-256',model.sha) + `<div class="between actions"><button data-file="reload">${icon('refresh-cw')}重新载入</button>${go('chain','运动链选择')}</div>` : '') +
    `<h2>内置样例</h2><button class="directory ghost" data-file="sample">${icon('box',19)}<span><strong>DM-Arm</strong><small>六轴机械臂与夹爪　·　GLB 实体与 STL 碰撞网格</small></span>${icon('arrow-right')}</button>`
}

export function tips(model,base) {
  const edges = new Map()
  for (const j of model.joints) {
    if (!edges.has(j.parent)) edges.set(j.parent,[])
    edges.get(j.parent).push(j.child)
  }
  const reachable = new Set([base])
  for (const name of reachable) for (const link of edges.get(name) || []) reachable.add(link)
  return [...new Set([...model.leaves,...model.links])].filter(link => link !== base && reachable.has(link))
}

export function compareTip({model,selection}) {
  const end = selection?.chain.at(-1)
  if (end?.joint_type !== 'fixed') return
  return model.joints.find(j => j.parent === end.parent && j.child !== end.child && j.joint_type === 'fixed' &&
    j.origin_rpy.every((v,i) => Math.abs(v-end.origin_rpy[i]) < 1e-8))
}

export function chainPage(s) {
  const {model,selection,base,selected,axes,si} = s
  const bases = [...new Set([...model.roots,...model.joints.map(j => j.parent)])]
  const links = tips(model,base)
  const options = list => list.map(v => [v,v])
  const sibling = compareTip(s)
  const gap = sibling && Math.hypot(...sibling.origin_xyz.map((v,i) => v-selection.chain.at(-1).origin_xyz[i]))
  const head = heading('运动链选择',selection ? go('params','查看参数') : '') +
    `<div class="row chainSelect"><label>基座${selector('base','基座',options(bases),base)}</label>${icon('arrow-right')}
      <label>工具中心点${selector('tip','工具中心点',[['','选择末端'],...options(links)],selection?.tip || '')}</label></div>
      <p>${sibling ? `与 ${esc(sibling.child)} 相距 ${+num(gap*(si?1:1000),6)} ${si?'m':'mm'}` : selection ?
        esc(selection.diagnostic || axes.length + ' 个主动关节，固定变换随运动链导出') : '选择一个可达末端以生成参数'}</p>`
  const leaves = links.filter(link => model.leaves.includes(link) && link !== selection?.tip)
  const rows = selection?.chain.map(j => {
    const i = axes.indexOf(j)
    const content = (i < 0 ? `<td>${esc(j.name)}</td>` : axisName(j,i)) + cells([kind[j.joint_type],j.parent,j.child])
    return i < 0 ? `<tr>${content}</tr>` : row(i,selected,content)
  })
  return head + (selection ? table(['关节','类型','父连杆','子连杆'],rows) : '') +
    (leaves.length ? `<h2>${selection?'其他末端':'可选末端'}</h2><div class="row wrap">${leaves.map(name =>
      `<button data-tip="${esc(name)}">${icon('focus')}${esc(name)}</button>`).join('')}</div>` : '')
}

export function layerOptions({layers,mode}) {
  const labels = { grid:'地面网格',labels:'显示标签',joints:'全部关节编号',tool:'TCP 标记',dh:'DH 坐标系',collision:'碰撞网格' }
  return segment('mode',{solid:'实体',overlay:'叠加',skeleton:'骨架'},mode) +
    `<div class="layerOptions">${Object.entries(labels).map(([key,label]) =>
      check(label,`data-layer="${key}"`,layers[key])).join('')}</div>`
}

export function resources(s) {
  const {model,meshes} = s
  const prefixes = new Set()
  for (const {filename: uri} of model.geometry) {
    if (!uri) continue
    if (uri.startsWith('package://')) prefixes.add(uri.slice(0,uri.indexOf('/',10)+1))
    const n = uri.lastIndexOf('meshes/')
    prefixes.add(uri.slice(0,n >= 0 ? n+7 : uri.lastIndexOf('/')+1))
  }
  prefixes.delete('')
  return heading('模型资源', `<button id="retry">${icon('refresh-cw')}重新加载</button>`) +
    layerOptions(s) + `<h2>实体资源　${meshes ? meshes.loaded+' / '+meshes.total : '加载中'}</h2>` +
    (prefixes.size ? '<p>将 URI 前缀映射到本机目录，路径仅在当前设备保存</p>' : '') +
    [...prefixes].map(p => `<div class="stat between"><code>${esc(p)}</code><button data-map="${esc(p)}">${icon('folder-open')}定位目录</button></div>`).join('') +
    (meshes?.errors || []).map(e => `<p class="bad">${esc(e)}</p>`).join('') +
    `<h2>资源清单</h2>` + model.geometry.map(g => stat(esc(g.link) + ' · ' + (g.layer === 'visual'?'实体':'碰撞'),g.filename || g.type)).join('')
}

function conversionTools({si,convention,selection}) {
  return `<div class="between toolbar">${segment('type',conventions,convention,selection.models)}${units(si)}</div>`
}

export function range(s,i) {
  const ax = s.axes[i]
  const linear = ax.joint_type === 'prismatic'
  const scale = s.si ? 1 : linear ? 1000 : 180/Math.PI
  const unit = s.si ? (linear ? 'm' : 'rad') : (linear ? 'mm' : '°')
  const val = v => +num(v * scale, s.si ? 6 : 3)
  const { lower,upper } = ax.limit
  const a = s.selection.models[s.convention].entries[i]
  return `<div class="axis-detail"><strong>J${i+1}　${esc(ax.name)}</strong><span>${kind[ax.joint_type]}</span>
    <span>${ax.joint_type === 'continuous' ? '连续转动' : `${lower == null ? '−∞' : val(lower)} 至 ${upper == null ? '+∞' : val(upper)} ${unit}`}</span>
    ${s.convention === 'native' ? '' : `<span>方向 ${a.dh_sign > 0 ? '+1' : '−1'}</span><span>偏置 ${val(a.q_offset)} ${unit}</span>`}</div>`
}

export function params(s) {
  const {selection,convention,selected,axes,si} = s
  const native = convention === 'native'
  const sub = convention === 'modified' ? '<sub>i−1</sub>' : '<sub>i</sub>'
  const len = si ? 'm' : 'mm', ang = si ? 'rad' : '°'
  const cols = native ? ['原点 XYZ<small>'+len+'</small>', '局部单位轴<small>XYZ</small>'] :
    ['a'+sub,'α'+sub,'d<sub>i</sub>','θ₀'].map((k,j) => k + '<small>' + (j%2 ? ang : len) + '</small>')
  const rows = selection.models[convention].entries.map((a,i) => {
    const values = native ? [a.origin.slice(0,3).map(r => +num(r[3]*(si?1:1000),6)).join('　'),
      a.axis.map(x => +num(x,6)).join('　')] :
      [a.a,a.alpha,a.d,a.theta].map((v,k) => num(v * (si ? 1 : k%2 ? 180/Math.PI : 1000), si ? 6 : 3))
    return row(i,selected,axisName(axes[i],i) + cells(values))
  })
  return heading('运动学参数',save) + conversionTools(s) +
    `<div class="between context"><button class="ghost" data-page="chain" title="选择运动链">${esc(selection.base)}　→　${esc(selection.tip)}${icon('chevron-down',13)}</button><button class="ghost" data-page="accuracy" id="quality"></button></div>
    ${table(['关节',...cols],rows)}
    <div id="limits">${range(s,selected)}</div>
    <div class="between actions"><button data-page="frames">${icon('axis-3d')}坐标变换</button>${go('device','执行器配置')}</div>`
}

export function frames(s) {
  const data = s.selection.models[s.convention]
  const transforms = [['基座补偿',data.model_base_transform],['工具补偿',data.model_tool_transform]]
  if (s.convention === 'native') data.entries.forEach((a,i) => transforms.push(['J'+(i+1)+' 原点',a.origin]))
  return heading('坐标变换',go('params','运动学参数')) + conversionTools(s) +
    '<p>按基座补偿、各关节变换、工具补偿的顺序连乘，矩阵最后一列的平移单位为 m</p>' +
    transforms.map(([label,mat],i) => {
      const xyz = mat.slice(0,3).map(r => +num(r[3] * (s.si ? 1 : 1000),6))
      return `<details ${i < 2 ? 'open' : ''}><summary>${label}<code>XYZ　${xyz.join('　')} ${s.si?'m':'mm'}</code></summary>${matrix(mat)}</details>`
    }).join('')
}

export const quality = s => s.validating ? '验证中' : !s.validation ? '待验证' : s.validation.passed ? '双精度通过' : '误差超限'
const metrics = r => stat('样本数',r.sample_count.toLocaleString('en-US')) +
  stat('最大位置差',scientific(r.max_position_error_m)+' m') + stat('最大姿态差',scientific(r.max_rotation_error_rad)+' rad')
export function matrices({pose,convention}) {
  if (!pose) return ''
  return `<h2>当前姿态</h2><div class="matrices"><div><h3>原始 URDF</h3>${matrix(pose.tcp)}</div>
    <div><h3>${conventions[convention]}</h3>${matrix(pose.candidate)}</div></div>` +
    stat('位置差',scientific(pose.position)+' m') + stat('姿态差',scientific(pose.rotation)+' rad')
}
export function accuracy(s) {
  const r = s.validation
  return heading('精度验证', `<button id="rerun">${icon(s.validating ? 'x' : 'refresh-cw')}${s.validating?'取消验证':'重新验证'}</button>`) +
    `<div class="between context">${go('params',conventions[s.convention])}<strong class="${r ? r.passed ? 'good' : 'bad' : ''}">${quality(s)}</strong></div>` +
    (r ? metrics(r) + `<p>${r.sample_count-r.boundary_count} 组基准姿态与 ${r.boundary_count} 组边界姿态，种子 ${r.seed}<br>双精度容差　${r.position_tolerance_m} m　/　${r.rotation_tolerance_rad} rad</p>
    <div class="row wrap"><button data-replay="max_position_q">${icon('rewind')}回放最大位置差</button><button data-replay="max_rotation_q">${icon('rewind')}回放最大姿态差</button></div>` :
    '<p>验证通过后可导出模型</p>') + `<div id="matrices">${matrices(s)}</div>`
}

export function delivery(s,status) {
  return heading('模型导出',save) + stat('源文件',s.model.file) +
    stat('运动链',s.selection.base+' → '+s.selection.tip) + stat('约定',conventions[s.convention]) +
    stat('验证状态',quality(s)) + stat('执行器映射',status.confirmed ? status.exported ? '已写入双向映射' : '导出时复核' : '仅导出几何模型') +
    stat('单精度检查',status.blocked ? '请检查执行器配置' : !status.checked ? '导出时检查' : status.float32.passed ? '符合预算' : '未设置预算') +
    (status.exported ? `<div class="between stat"><span>最近导出</span><button class="ghost" id="report">${icon('file-check')}查看复算结果${icon('chevron-right',15)}</button></div>` : '') +
    `<div class="between actions">${go('accuracy','精度验证')}${go('device','执行器配置')}</div>
      <h2>ZIP 内容</h2>` + stat('C99 正运动学','arm_model.h　arm_model.c') + stat('模型与文件摘要','model.json') +
    stat('误差与复算样本','validation.json') + '<p>按模型轴序传入 m 或 rad，调用 arm_fk 计算末端位姿，导出后可将 ZIP 拖入工作台复验</p>'
}

export function bundleInfo({file,bundle}, saved) {
  const m = bundle.manifest
  return `<p>${esc(file)}</p><strong class="good">${saved ? '已回读文件并复算' : bundle.sourceChecked ? '包内样本与当前 URDF 一致' : '已核对摘要并复算样本，当前没有匹配的源 URDF'}</strong>` +
    stat(esc(m.robot_name),conventions[m.convention]+'　·　'+m.dof+' 轴') +
    stat('运动链',m.base_link+' → '+m.tcp_link) + stat('SHA-256',m.source_sha256) +
    `<p>${m.confirmed ? '包含执行器双向映射' : '仅含几何模型'}，将 arm_model.c 和 arm_model.h 加入固件工程，调用 arm_fk 复算</p>
    <h2>主机单精度仿真</h2>${metrics(bundle.validation.float32)}
    <p>${m.budget ? `${bundle.validation.float32.passed ? '符合' : '超过'}单精度预算　${esc(m.budget.position_m)} m　/　${esc(m.budget.rotation_rad)} rad` :
      '未指定单精度预算，仅报告仿真误差'}<br>板端耗时、占用和精度待验证</p>`
}
