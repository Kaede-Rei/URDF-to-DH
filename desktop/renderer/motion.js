// Match SerialArm Studio's critically damped control and panel frequencies
const quick = Math.sqrt(900 / .7)
const panel = Math.sqrt(560)
const root = document.documentElement
const system = matchMedia('(prefers-reduced-motion: reduce)')
const motions = new Map()
let frame = 0

export function prefersReducedMotion() {
  return system.matches || root.classList.contains('reduced')
}

function immediate() {
  return prefersReducedMotion() || root.classList.contains('keyboard')
}

function finish(key) {
  const motion = motions.get(key)
  if (!motion) return
  motions.delete(key)
  motion.paint(...motion.goal)
  motion.done?.()
}

function tick(now) {
  for (const [key, motion] of motions) {
    const { node, value, speed, goal, frequency } = motion
    if (!node.isConnected) { motions.delete(key); continue }
    // Exact critical response, retaining each component's velocity on reversal
    const dt = Math.max(0, Math.min(.04, (now - motion.last) / 1000))
    motion.last = now
    const decay = Math.exp(-frequency * dt)
    let settled = true
    for (let i = 0; i < goal.length; i++) {
      const delta = value[i] - goal[i]
      const carry = speed[i] + frequency * delta
      value[i] = goal[i] + (delta + carry * dt) * decay
      speed[i] = (speed[i] - frequency * carry * dt) * decay
      if (Math.abs(value[i] - goal[i]) > .1 || Math.abs(speed[i]) > .5) settled = false
    }
    if (settled) finish(key)
    else motion.paint(...value)
  }
  frame = motions.size ? requestAnimationFrame(tick) : 0
}

// Positions are pixels, fades use percentages and scale uses thousandths
function move(node, from, goal, paint, done, frequency = quick, key = node) {
  const previous = motions.get(key)
  const speed = previous?.speed ?? goal.map(() => 0)
  const value = from || previous.value
  motions.set(key, { node, value, speed, goal, paint, done, frequency, last: performance.now() })
  if (immediate() || (value.every((x,i) => x === goal[i]) && speed.every(v => !v))) return finish(key)
  paint(...value)
  if (!frame) frame = requestAnimationFrame(tick)
}

function settleAll() {
  for (const key of motions.keys()) finish(key)
  cancelAnimationFrame(frame)
  frame = 0
}
system.addEventListener('change', settleAll)
new MutationObserver(() => {
  if (immediate()) settleAll()
}).observe(root, { attributes: true, attributeFilter: ['class'] })

function press(button, scale) {
  move(button, motions.has(button) ? null : [1000], [scale],
    value => { button.style.scale = Math.min(1,Math.max(.97,value/1000)) },
    () => { if (scale === 1000) button.style.removeProperty('scale') })
}

let held
function release() {
  if (held?.isConnected) press(held, 1000)
  held = null
}
document.addEventListener('pointerdown', event => {
  if (!event.isPrimary || event.button !== 0 || prefersReducedMotion()) return
  const button = event.target.closest('button:enabled')
  if (!button || button.closest('[inert],.navrow,.directory,.segment,.mc-mode,.uv-stage,.pose-axes') || button.offsetWidth > 220) return
  release()
  held = button
  press(button, button.offsetWidth > 160 ? 993 : 975)
})
document.addEventListener('pointerup', release, true)
document.addEventListener('pointercancel', release, true)
window.addEventListener('blur', release)

document.addEventListener('beforetoggle', event => {
  const node = event.target
  if (event.newState !== 'open' || !node.matches('dialog,#menu') || immediate()) return
  const rise = node.matches('dialog') ? 4 : -4
  move(node, [0], [100], p => {
    node.style.opacity = p/100
    node.style.translate = `0 ${rise * (1 - p/100)}px`
    node.style.scale = .97 + p * .0003
  }, () => {
    node.style.opacity = node.style.translate = node.style.scale = ''
  })
}, true)

export function enterPage(host) {
  if (immediate()) return
  const value = motions.get(host)?.value[0]
  move(host, value < 90 ? null : [0], [100],
    p => host.style.setProperty('--enter', p/100),
    () => host.style.removeProperty('--enter'), panel)
}

export function fold(button, expanded, initial) {
  const box = button.parentElement.nextElementSibling
  if (button.getAttribute('aria-expanded') === String(expanded) && !initial) return
  button.setAttribute('aria-expanded', expanded)
  box.inert = !expanded
  const done = () => {
    box.hidden = !expanded
    box.style.height = button.firstElementChild.style.rotate = ''
  }
  if (initial || immediate() || !button.offsetWidth) {
    motions.delete(box)
    return done()
  }
  const current = box.offsetHeight
  box.hidden = false
  const height = box.firstElementChild.getBoundingClientRect().height
  const paint = (p) => {
    box.style.height = p + 'px'
    button.firstElementChild.style.rotate = (90 * p / height) + 'deg'
  }
  move(box, motions.has(box) ? null : [current], [expanded ? height : 0], paint, done, panel)
}

// Highlight the layout box, keeping text unscaled even when buttons differ in width
export function highlight(group, active, previous, key = group) {
  if (!active || !previous?.width || !active.offsetWidth || immediate()) return finish(key)
  const last = active.getBoundingClientRect()
  const bounds = group.getBoundingClientRect()
  const geometry = rect => [rect.left - bounds.left + group.scrollLeft, rect.top - bounds.top + group.scrollTop, rect.width, rect.height]
  const from = geometry(previous), to = geometry(last)
  if (from.every((v,i) => Math.abs(v - to[i]) < .1)) return finish(key)
  let marker = group.querySelector('.spring-marker')
  if (!marker) {
    marker = document.createElement('span')
    marker.className = 'spring-marker'
    marker.ariaHidden = 'true'
    group.append(marker)
  }
  move(marker, from, to, (x,y,w,h) => {
    marker.style.translate = `${x}px ${y}px`
    marker.style.width = w + 'px'
    marker.style.height = h + 'px'
  }, () => marker.remove(), quick, key)
}

// Form renderers can replace the entire segment synchronously during the click
const segments = new WeakMap()
document.addEventListener('click', event => {
  const group = event.target.closest('#page .segment,.mc-mode')
  if (!group || immediate()) return
  const selector = group.matches('.mc-mode') ? '.mc-mode' : '#page .segment'
  const previous = group.querySelector('.spring-marker') || group.querySelector('[aria-pressed=true]')
  segments.set(event, { selector, before: previous?.getBoundingClientRect() })
}, true)
window.addEventListener('click', event => {
  const segment = segments.get(event)
  if (!segment) return
  const { selector, before } = segment
  const group = document.querySelector(selector)
  if (group) highlight(group, group.querySelector('[aria-pressed=true]'), before, selector)
})

// Leave keyboard activation native and expose the new disclosure state immediately
document.addEventListener('click', event => {
  const summary = event.target.closest('#page details > summary')
  if (!summary || immediate() || event.defaultPrevented) return
  event.preventDefault()
  const box = summary.parentElement
  const before = box.getBoundingClientRect().height
  box.open = !box.open
  box.dataset.folding = ''
  box.style.height = ''
  const target = box.open ? box.getBoundingClientRect().height : summary.getBoundingClientRect().height
  move(box, [before], [target], h => { box.style.height = h+'px' }, () => {
    box.style.height = ''
    delete box.dataset.folding
  }, panel)
})

const clamp = (n, limit) => Math.max(-limit, Math.min(limit,n))

function clearPanel(node) {
  delete node.dataset.exiting
  node.style.opacity = node.style.translate = ''
  for (const key of ['left','top','width','height']) node.style.removeProperty(key)
  node.inert = false
}

// Commit layout once, then move the dock as a composited surface. Keep the old
// rectangle out of flow on exit so WebGL never reallocates for spring frames
function transition(node, before, shiftX, shiftY) {
  const closing = node.hidden
  const last = motions.get(node)
  const fromOpacity = last?.value[2] ?? (before.width ? 100 : 0)
  if (closing && !before.width) return
  const prior = last?.value ?? [0,0,0]
  clearPanel(node)
  if (closing) {
    node.inert = true
    node.dataset.exiting = ''
    Object.assign(node.style, {
      width: before.width + 'px', height: before.height + 'px',
      left: before.left - prior[0] + 'px', top: before.top - prior[1] + 'px'
    })
  }
  const after = node.getBoundingClientRect()
  const dx = before.width ? clamp(before.left - after.left, Math.abs(shiftX) || 48) : shiftX
  const dy = before.height ? clamp(before.top - after.top, 38) : shiftY
  const change = before.width && !closing && !last && Math.abs(before.width-after.width) > 100
  const start = [dx, dy, change ? 28 : fromOpacity]
  const end = closing ? [shiftX,shiftY,0] : [0,0,100]
  move(node, start, end, (x,y,fade) => {
    node.style.translate = `${x}px ${y}px`
    node.style.opacity = fade/100
  }, () => clearPanel(node), panel)
}

export function changeLayout(animate, update) {
  const dock = document.querySelector('#refDock')
  const rail = document.querySelector('#rail')
  const stage = document.querySelector('#stage')
  const desk = document.querySelector('#desk')
  const tabs = document.querySelector('#tabs')
  if (!animate || immediate()) {
    for (const node of [rail,dock,desk,tabs,stage]) finish(node)
    return update()
  }
  const oldRail = rail.getBoundingClientRect()
  const oldDock = dock.getBoundingClientRect()
  const oldDesk = desk.getBoundingClientRect()
  const left = tabs.getBoundingClientRect().left
  const railHidden = rail.hidden
  const dockHidden = dock.hidden
  const dockClass = stage.className
  update()
  if (rail.hidden !== railHidden) {
    transition(rail, oldRail, -(oldRail.width || rail.offsetWidth), 0)
    if (innerWidth >= 1100) {
      const delta = left - tabs.offsetLeft
      for (const node of [tabs,desk]) {
        move(node, [delta], [0], x => { node.style.translate = x+'px' },
          () => { node.style.translate = '' }, panel)
      }
    }
  }
  if (dock.hidden !== dockHidden || stage.className !== dockClass) {
    const bottom = stage.classList.contains('bottom')
    transition(dock, oldDock, bottom ? 0 : 44, bottom ? 34 : 0)
    finish(stage)
    if (dock.hidden && !bottom && oldDesk.width) {
      const gain = desk.offsetWidth - oldDesk.width
      if (gain > 0) move(desk, [gain], [0], right => {
        desk.style.clipPath = 'inset(0 ' + right + 'px 0 0)'
      }, () => { desk.style.clipPath = '' }, panel, stage)
    }
  }
}
