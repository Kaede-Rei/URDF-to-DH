const { contextBridge, ipcRenderer, webUtils } = require('electron')

function listen(event, fn) {
  ipcRenderer.on(event, (_event, data) => fn(data))
}

contextBridge.exposeInMainWorld('workbench', {
  sample: () => ipcRenderer.invoke('sample'),
  open: () => ipcRenderer.invoke('open'),
  reload: () => ipcRenderer.invoke('reload'),
  select: data => ipcRenderer.invoke('select', data),
  readMesh: (index, sha) => ipcRenderer.invoke('mesh', index, sha),
  map: prefix => ipcRenderer.invoke('map', prefix),
  pose: data => ipcRenderer.invoke('pose', data),
  validate: data => ipcRenderer.invoke('validate', data),
  cancel: () => ipcRenderer.invoke('cancel'),
  preview: data => ipcRenderer.invoke('preview', data),
  save: data => ipcRenderer.invoke('save', data),
  onLost: fn => listen('lost', fn),
  onDrop: fn => {
    window.addEventListener('dragover', event => event.preventDefault())
    window.addEventListener('drop', event => {
      event.preventDefault()
      const file = event.dataTransfer.files[0]
      if (!file) return
      const selected = webUtils.getPathForFile(file)
      if (selected) fn(() => ipcRenderer.invoke('dropped', selected))
    })
  }
})
