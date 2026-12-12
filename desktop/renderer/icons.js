// 图标由随应用分发的 Lucide 提供，不从模型或网络加载 SVG
export function icon(name, size = 16) {
  const key = name.replace(/(?:^|-)([a-z\d])/g, (_, c) => c.toUpperCase())
  const paths = window.lucide.icons[key]
  if (!paths) throw new Error('找不到图标 ' + name)
  const svg = window.lucide.createElement(paths)
  svg.setAttribute('width', size)
  svg.setAttribute('height', size)
  svg.setAttribute('stroke-width', '1.7')
  svg.setAttribute('aria-hidden', 'true')
  return svg.outerHTML
}

export const escape = value => String(value).replace(/[&<>"']/g, s => ({
  '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'
})[s])
export const $ = selector => document.querySelector(selector)
export const all = selector => [...document.querySelectorAll(selector)]
export const html = (selector, markup) => { $(selector).innerHTML = markup }
export function tool(id, name, title) {
  return `<button id="${id}" class="ghost square" title="${title}" aria-label="${title}">${icon(name)}</button>`
}
