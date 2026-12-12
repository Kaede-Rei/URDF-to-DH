const fs = require('node:fs')
const path = require('node:path')
const { execFileSync } = require('node:child_process')
const pkg = require('./package.json')

if (process.platform !== 'linux' || process.arch !== 'x64') {
  throw new Error('请在 Linux x86_64 上构建桌面包')
}

const root = path.resolve(__dirname, '..')
const dist = path.join(root, 'dist')
const name = 'URDF-to-DH'
const archive = name + '-linux-x64.tar.gz'
const checksums = 'SHA256SUMS'
const venv = path.join(root, '.venv/bin/python')
const python = process.env.URDF_PYTHON || (fs.existsSync(venv) ? venv : 'python3')
const modules = path.join(__dirname, 'node_modules')
const fromPackage = (dependency, file) => path.join(modules, dependency, file)
const deps = { ...pkg.dependencies, ...pkg.devDependencies }

function run(command, args) {
  execFileSync(command, args, {
    cwd: root, stdio: 'inherit', env: { ...process.env, PYTHONDONTWRITEBYTECODE: '1' }
  })
}

function copy(source, target, filenames) {
  for (const file of filenames) {
    fs.cpSync(path.join(source, file), path.join(target, file), {
      recursive: true, verbatimSymlinks: true
    })
  }
}

function assemble(work) {
  const product = path.join(work, name)
  const resources = path.join(product, 'resources')
  const app = path.join(resources, 'app')
  const libraries = path.join(app, 'node_modules')
  for (const [dependency, version] of Object.entries(deps)) {
    if (require(fromPackage(dependency, 'package.json')).version !== version) {
      throw new Error('依赖版本不一致，请在 desktop 中执行 npm ci')
    }
  }

  // Electron 的 npm 包会在首次读取可执行路径时准备运行时
  const runtime = path.dirname(require('electron'))
  fs.cpSync(runtime, product, { recursive: true })
  fs.renameSync(path.join(product, 'electron'), path.join(product, 'urdf-to-dh'))
  fs.rmSync(path.join(resources, 'default_app.asar'), { force: true })
  copy(__dirname, app, ['main', 'preload', 'renderer', 'package.json'])
  for (const file of ['renderer/index.html', 'renderer/app.js', 'renderer/viewport.js', 'preload/index.cjs', pkg.main]) {
    fs.accessSync(path.join(app, file), fs.constants.R_OK)
  }
  copy(modules, libraries, [
    'lucide/LICENSE', 'lucide/dist/umd/lucide.min.js',
    'three/LICENSE', 'three/build/three.module.js', 'three/build/three.core.js',
    ...['controls/OrbitControls', 'loaders/GLTFLoader', 'loaders/STLLoader',
      'environments/RoomEnvironment', 'utils/BufferGeometryUtils', 'utils/SkeletonUtils']
      .map(file => 'three/examples/jsm/' + file + '.js')
  ])
  const fonts = {
    '@fontsource-variable/inter': 'index.css',
    '@fontsource-variable/noto-sans-sc': 'index.css',
    '@fontsource/ibm-plex-mono': 'latin-500.css'
  }
  for (const [font, sheet] of Object.entries(fonts)) {
    const css = fs.readFileSync(fromPackage(font, sheet), 'utf8')
    const files = [...css.matchAll(/url\(\.\/(files\/[\w.-]+\.woff2?)\)/g)].map(match => match[1])
    if (!files.length) throw new Error('字体资源缺失 · ' + font)
    copy(path.join(modules, font), path.join(libraries, font), [sheet, 'LICENSE', ...files])
  }

  // 仅收录内置样例所用的已知资源，避免将其他模型一并打包
  const links = ['base_link', 'finger_left', 'finger_right', 'link1-2', 'link2-3',
    'link3-4', 'link4-5', 'link5-6', 'link6-7']
  copy(path.join(root, 'urdf'), path.join(resources, 'urdf'), [
    'dm_arm.urdf', 'meshes/SOURCE.md', 'meshes/COPYING',
    ...links.map(link => 'meshes/visual/' + link + '.glb'),
    ...links.map(link => 'meshes/collision/' + link + '.stl')
  ])

  run(python, ['-m', 'PyInstaller', '--log-level=WARN', '--distpath', resources,
    '--workpath', path.join(work, 'pyinstaller'), 'scripts/model_service.spec'])
  for (const binary of ['urdf-to-dh', 'resources/backend/model_service']) {
    fs.accessSync(path.join(product, binary), fs.constants.X_OK)
  }
  const versions = [
    pkg.productName + ' ' + pkg.version + ' · Linux x86_64',
    '解压后运行 urdf-to-dh，保留同目录中的库与资源', '',
    'Electron ' + deps.electron + ' · LICENSE 与 LICENSES.chromium.html',
    ...Object.entries(pkg.dependencies).map(([key, version]) =>
      key + ' ' + version + ' · resources/app/node_modules/' + key + '/LICENSE'),
    'Python、NumPy、SciPy、PyInstaller 与系统库 · resources/backend/_internal/licenses',
    '工作台标志与字体 · resources/app/renderer/fonts/NOTICE.txt',
    'DM-Arm 实体与碰撞网格 · resources/urdf/meshes/SOURCE.md 与 COPYING'
  ]
  fs.writeFileSync(path.join(product, 'NOTICE.txt'), versions.join('\n') + '\n')
  // 发布包不携带构建机的用户名、用户组和本地编号
  run('tar', ['--owner=0', '--group=0', '--numeric-owner', '-czf', path.join(work, archive), '-C', work, name])
  fs.writeFileSync(path.join(work, checksums), execFileSync('sha256sum', [archive], { cwd: work }))
}

fs.mkdirSync(dist, { recursive: true })
const product = path.join(dist, name)
const output = path.join(dist, archive)
const sums = path.join(dist, checksums)
if (fs.existsSync(sums) && fs.readFileSync(sums, 'utf8').match(/^[a-f0-9]{64}  (.+)\n$/)?.[1] !== archive) {
  throw new Error('校验文件包含其他内容，请检查 ' + sums)
}
if (fs.existsSync(product) || fs.existsSync(output)) {
  const manifest = path.join(product, 'resources/app/package.json')
  if (!fs.existsSync(manifest) || JSON.parse(fs.readFileSync(manifest, 'utf8')).name !== pkg.name) {
    throw new Error('目标位置已有其他文件，请检查 ' + dist)
  }
}
const work = fs.mkdtempSync(path.join(dist, '.package-'))
const previous = path.join(work, 'previous')
try {
  assemble(work)
  const files = [name, archive, checksums]
  const installed = []
  fs.mkdirSync(previous)
  try {
    for (const file of files) {
      const target = path.join(dist, file)
      if (fs.existsSync(target)) fs.renameSync(target, path.join(previous, file))
      fs.renameSync(path.join(work, file), target)
      installed.push(file)
    }
  } catch (error) {
    // 避免新归档与旧校验值混用，回滚时一起恢复三个产物
    for (const file of installed) fs.renameSync(path.join(dist, file), path.join(work, file))
    for (const file of fs.readdirSync(previous)) fs.renameSync(path.join(previous, file), path.join(dist, file))
    fs.rmdirSync(previous)
    throw error
  }
  console.log('已生成', product, output, sums)
  fs.rmSync(previous, { recursive: true })
} finally {
  if (!fs.existsSync(previous)) fs.rmSync(work, { recursive: true, force: true })
}
