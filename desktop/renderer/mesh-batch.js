import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js'

// 只处理样例使用的不透明、带索引的静态三角网格
function eligible(node) {
  if (!node.isMesh || node.isSkinnedMesh || node.isInstancedMesh || node.children.length || !node.visible) return false
  const { material, geometry } = node
  if (!material.isMeshStandardMaterial || material.transparent || material.transmission) return false
  if (!geometry.index || geometry.groups.length || geometry.drawRange.start || geometry.drawRange.count !== Infinity ||
      Object.keys(geometry.morphAttributes).length || geometry.morphTargetsRelative) return false
  const attrs = geometry.attributes
  return Object.keys(attrs).length === 2 && [attrs.position, attrs.normal].every(a =>
    a?.itemSize === 3 && !a.normalized && a.array instanceof Float32Array)
}

// 在上传 GPU 前合并同级、同材质、同变换的叶节点，保留装配层级与父节点旋转
export function batchStaticMeshes(root) {
  const batches = new Map()
  for (const node of root.children) {
    if (node.children.length) batchStaticMeshes(node)
    if (!eligible(node)) continue
    if (node.matrixAutoUpdate) node.updateMatrix()
    const key = [node.material.id, node.layers.mask, node.renderOrder, node.castShadow, node.receiveShadow,
      ...node.matrix.elements].join(',')
    if (!batches.has(key)) batches.set(key, [])
    batches.get(key).push(node)
  }
  for (const nodes of batches.values()) {
    if (nodes.length < 2) continue
    const merged = mergeGeometries(nodes.map(node => node.geometry))
    if (!merged) continue
    nodes[0].geometry = merged
    for (let i = 1; i < nodes.length; i++) root.remove(nodes[i])
  }
  return root
}
