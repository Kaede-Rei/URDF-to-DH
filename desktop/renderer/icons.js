const paths = {
  folder: 'M3 7V4h6l2 3h9v3M3 7v12h17l2-9H6L3 19',
  down: 'M6 9l6 6 6-6', right: 'M9 6l6 6-6 6',
  settings: 'M10 2h4l1 3 3-1 3 4-2 3v2l2 3-3 4-3-1-1 3h-4l-1-3-3 1-3-4 2-3v-2L3 8l3-4 3 1z M16 12a4 4 0 1 1-8 0 4 4 0 1 1 8 0',
  download: 'M12 3v12m-5-5 5 5 5-5M3 15v5h18v-5',
  focus: 'M9 3H4v5m11-5h5v5M4 16v5h5m11-5v5h-5 M16 12a4 4 0 1 1-8 0 4 4 0 1 1 8 0',
  filter: 'M3 5h18M6 12h12M9 19h6',
  cube: 'M12 2 3 7v10l9 5 9-5V7zM3 7l9 5 9-5M12 12v10',
  layers: 'M2 8 12 3l10 5-10 5zM2 12l10 5 10-5M2 16l10 5 10-5',
  bones: 'M9 16l6-8M9 19a3 3 0 1 1-6 0 3 3 0 1 1 6 0M19 5a3 3 0 1 1-6 0 3 3 0 1 1 6 0M18 7l4 6',
  camera: 'M2 12Q12-3 22 12 12 27 2 12zM16 12a4 4 0 1 1-8 0 4 4 0 1 1 8 0',
  expand: 'M3 9V3h6m6 0h6v6m0 6v6h-6M3 15v6h6',
  reset: 'M4 10a8 8 0 1 1 1 7M4 4v6h6',
  sliders: 'M3 5h4m4 0h10M3 12h11m4 0h3M3 19h5m4 0h9M11 5a2 2 0 1 1-4 0 2 2 0 1 1 4 0M18 12a2 2 0 1 1-4 0 2 2 0 1 1 4 0M12 19a2 2 0 1 1-4 0 2 2 0 1 1 4 0',
  joint: 'M21 12a9 9 0 1 1-9-9c4 0 6 2 8 5m0-5v5h-5M15 12a3 3 0 1 1-6 0 3 3 0 1 1 6 0',
  close: 'M5 5l14 14M19 5L5 19'
}
export function icon(name) {
  return '<svg aria-hidden="true" width="17" height="17" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="' + paths[name] + '"/></svg>'
}
export function drawIcons() {
  for (const target of document.querySelectorAll('[data-icon]')) target.innerHTML = icon(target.dataset.icon)
}
