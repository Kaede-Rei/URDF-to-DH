const { spawn } = require('node:child_process')
const path = require('node:path')
const fs = require('node:fs')
const readline = require('node:readline')

// 主进程只与本地子进程交换按行分隔的 JSON 消息
class Backend {
  constructor(packaged, onLost) {
    this.packaged = packaged
    this.root = packaged ? process.resourcesPath : path.resolve(__dirname, '../..')
    this.onLost = onLost
    this.pending = new Map()
    this.seq = 0
  }

  start() {
    const venv = path.join(this.root, '.venv/bin/python')
    const python = process.env.URDF_PYTHON || (fs.existsSync(venv) ? venv : 'python3')
    const exe = this.packaged ? path.join(this.root, 'backend/model_service') : python
    const args = this.packaged ? [] : ['-B', '-u', path.join(this.root, 'scripts/model_service.py')]
    const child = spawn(exe, args, {
      cwd: this.root, stdio: ['pipe', 'pipe', 'pipe'],
      env: { ...process.env, PYTHONNOUSERSITE: '1', PYTHONUTF8: '1', OPENBLAS_NUM_THREADS: '1' }
    })
    this.child = child
    let lastError = ''
    child.stderr.on('data', chunk => { lastError = (lastError + chunk).slice(-600) })
    const lost = err => {
      if (this.child !== child) return
      this.child = null
      const reason = '计算服务已退出，请重新载入模型' + (err ? ' · ' + err.message : '')
      if (lastError) console.error(lastError)
      for (const { reject } of this.pending.values()) reject(new Error(reason))
      this.pending.clear()
      this.onLost(reason)
    }
    child.on('error', lost)
    child.stdin.on('error', lost)
    child.on('close', () => lost())
    readline.createInterface({ input: child.stdout }).on('line', line => {
      if (this.child !== child) return
      try {
        const reply = JSON.parse(line)
        const task = this.pending.get(reply.id)
        if (!task) return
        this.pending.delete(reply.id)
        if (reply.error) task.reject(new Error(reply.error))
        else task.resolve(reply.result)
      } catch {
        child.kill()
        lost(new Error('无法解析服务响应'))
      }
    })
  }

  call(action, data = {}) {
    if (!this.child) {
      if (!['open', 'inspect'].includes(action)) throw new Error('请先重新打开 URDF')
      this.start()
    }
    const id = ++this.seq
    const message = JSON.stringify({ id, action, data })
    return new Promise((resolve, reject) => {
      this.pending.set(id, { resolve, reject })
      this.child.stdin.write(message + '\n')
    })
  }

  stop() {
    this.child?.kill()
    this.child = null
  }
}
module.exports = Backend
