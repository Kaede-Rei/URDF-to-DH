const { app, BrowserWindow, dialog, ipcMain, Menu, session } = require('electron')
const path = require('node:path')
const fs = require('node:fs/promises')
const Backend = require('./backend.cjs')
const Resources = require('./resources.cjs')

let window
const backend = new Backend(app.isPackaged, reason => {
  if (window && !window.isDestroyed()) window.webContents.send('lost', reason)
})
const sample = path.join(backend.root, 'urdf', 'dm_arm.urdf')
const resources = new Resources(app.getPath('userData'), {
  dir: path.join(backend.root, 'urdf', 'meshes'),
  sha: 'e79edf3d80b0f56ed56d70154edaea0436da0899e5ebf863c69763767beb5257'
})
let current
let opening = false

async function openFile(file) {
  if (!file) return null
  if (opening) throw new Error('正在加载另一个模型')
  opening = true
  try {
    const info = await fs.stat(file)
    if (!info.isFile() || info.size > 32 * 1024 * 1024) throw new Error('请选择不超过 32 MiB 的模型文件')
    if (/\.zip$/i.test(file)) {
      const bundle = await backend.call('inspect', { path: file })
      return { bundle, file: path.basename(file) }
    }
    if (!/\.(urdf|xml)$/i.test(file)) throw new Error('支持 URDF、XML 或模型 ZIP')
    const model = await backend.call('open', { path: file })
    current = file
    await resources.reset(file, model)
    return model
  } finally {
    opening = false
  }
}

function handle(name, fn) {
  ipcMain.handle(name, (event, ...args) => {
    if (event.senderFrame !== window.webContents.mainFrame) throw new Error('无效窗口')
    return fn(...args)
  })
}

handle('sample', () => openFile(sample))
handle('dropped', openFile)
handle('reload', () => openFile(current || sample))
handle('open', async () => {
  const choice = await dialog.showOpenDialog(window, {
    properties: ['openFile'],
    filters: [{ name: 'URDF 或 MCU 模型包', extensions: ['urdf', 'xml', 'zip'] }]
  })
  return openFile(choice.filePaths[0])
})
handle('mesh', (index, hash) => resources.read(index, hash))
handle('map', async prefix => {
  const choice = await dialog.showOpenDialog(window, { title: '定位 ' + prefix, properties: ['openDirectory'] })
  if (choice.canceled) return false
  await resources.map(prefix, choice.filePaths[0])
  return true
})
for (const action of ['select', 'pose', 'cancel', 'validate', 'preview']) {
  handle(action, data => backend.call(action, data))
}
handle('save', async data => {
  const stem = path.parse(current).name
  const target = await dialog.showSaveDialog(window, {
    defaultPath: path.join(app.getPath('downloads'), stem + '_' + data.convention + '.zip'),
    filters: [{ name: 'MCU 模型包', extensions: ['zip'] }]
  })
  if (target.canceled) return null
  if (!/\.zip$/i.test(target.filePath)) throw new Error('请将模型包保存为 .zip 文件')
  let overwrite = false
  try {
    await fs.lstat(target.filePath)
    const choice = await dialog.showMessageBox(window, {
      type: 'question', buttons: ['取消', '替换模型包'], defaultId: 0, cancelId: 0,
      message: '已存在同名模型包', detail: target.filePath
    })
    if (choice.response !== 1) return null
    overwrite = true
  } catch (err) {
    if (err.code !== 'ENOENT') throw err
  }
  const result = await backend.call('export', { ...data, path: target.filePath, overwrite })
  return { ...result, file: target.filePath }
})

// 只加载应用自带资源，阻止模型引用远程纹理或新窗口
app.whenReady().then(() => {
  Menu.setApplicationMenu(null)
  session.defaultSession.setPermissionRequestHandler((_wc, _permission, callback) => callback(false))
  session.defaultSession.webRequest.onBeforeRequest({ urls: ['http://*/*', 'https://*/*'] },
    (_req, callback) => callback({ cancel: true }))
  window = new BrowserWindow({
    width: 1480, height: 934, minWidth: 390, minHeight: 560, useContentSize: true,
    show: false, backgroundColor: '#faf7f3', title: 'URDF to DH',
    icon: path.join(__dirname, '../renderer/icon.png'),
    webPreferences: {
      preload: path.join(__dirname, '../preload/index.cjs'),
      contextIsolation: true, sandbox: true, nodeIntegration: false, webviewTag: false
    }
  })
  window.webContents.setWindowOpenHandler(() => ({ action: 'deny' }))
  window.webContents.on('will-navigate', event => event.preventDefault())
  window.once('ready-to-show', () => window.show())
  window.loadFile(path.join(__dirname, '../renderer/index.html'))
})
app.on('window-all-closed', () => app.quit())
app.on('before-quit', () => backend.stop())
