const fs = require('node:fs/promises')
const path = require('node:path')

// 仅允许模型声明的本地几何资源，显式目录映射按模型哈希保存
class Resources {
  constructor(userData, sample) {
    this.userData = userData
    this.sample = sample
  }

  async reset(file, model) {
    this.root = path.dirname(file)
    this.model = model
    this.cache = path.join(this.userData, 'meshes-' + model.sha + '.json')
    try {
      const stored = JSON.parse(await fs.readFile(this.cache, 'utf8'))
      this.maps = new Map(stored)
    } catch {
      this.maps = new Map()
    }
    // 内置包只对随附的样例或其原样副本启用
    this.builtin = model.sha === this.sample.sha ? this.sample.dir : null
  }

  async map(prefix, folder) {
    if (!prefix || !this.model.geometry.some(g => g.filename?.startsWith(prefix))) {
      throw new Error('请选择模型已声明的资源前缀')
    }
    this.maps.set(prefix, await fs.realpath(folder))
    await fs.writeFile(this.cache, JSON.stringify([...this.maps]))
  }

  async read(index, sha) {
    if (!Number.isInteger(index) || !this.model || sha !== this.model.sha) throw new Error('模型已更换')
    const uri = this.model.geometry[index]?.filename
    if (!uri || !/\.(glb|stl)$/i.test(uri) || /[\\\0]/.test(uri)) throw new Error('仅支持本地 GLB 和 STL')
    const prefix = [...this.maps.keys()].sort((a, b) => b.length - a.length).find(p => uri.startsWith(p))
    const defaults = 'package://dm_arm_hardware_interface/description/meshes/'
    let dir = this.root
    let rel = uri
    if (prefix) {
      dir = this.maps.get(prefix)
      rel = uri.slice(prefix.length)
    } else if (this.builtin && uri.startsWith(defaults)) {
      dir = this.builtin
      rel = uri.slice(defaults.length)
    } else if (uri.startsWith('package://')) {
      rel = uri.slice('package://'.length)
    } else if (uri.includes('://')) {
      throw new Error('请定位本地网格目录')
    }
    const root = await fs.realpath(dir)
    const file = await fs.realpath(path.resolve(root, rel))
    const inside = path.relative(root, file)
    if (inside.startsWith('..' + path.sep) || path.isAbsolute(inside)) throw new Error('资源路径超出已选择目录')
    const info = await fs.stat(file)
    if (!info.isFile() || info.size > 128 * 1024 * 1024) throw new Error('请使用小于 128 MiB 的网格文件')
    return fs.readFile(file)
  }
}

module.exports = Resources
