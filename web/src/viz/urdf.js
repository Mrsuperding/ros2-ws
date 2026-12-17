// URDF 解析：把 <robot> 文档解析成 links / joints 数据，供 3D 模型构建使用。
// 只读取 visual 几何（box / cylinder / sphere）与 material 颜色；mesh 资源在浏览器端不可用时忽略。

function floats(s, def) {
  if (!s) return def
  const out = s.trim().split(/\s+/).map(Number)
  return out.length === def.length && out.every(Number.isFinite) ? out : def
}

function parseOrigin(el) {
  if (!el) return { xyz: [0, 0, 0], rpy: [0, 0, 0] }
  return { xyz: floats(el.getAttribute('xyz'), [0, 0, 0]), rpy: floats(el.getAttribute('rpy'), [0, 0, 0]) }
}

function parseColor(matEl) {
  if (!matEl) return null
  const c = matEl.querySelector(':scope > color')
  const rgba = c ? floats(c.getAttribute('rgba'), [0.5, 0.5, 0.5, 1]) : null
  return rgba ? { r: rgba[0], g: rgba[1], b: rgba[2], a: rgba[3] } : null
}

function parseGeometry(el) {
  if (!el) return null
  const box = el.querySelector(':scope > box')
  if (box) return { type: 'box', size: floats(box.getAttribute('size'), [0.1, 0.1, 0.1]) }
  const cyl = el.querySelector(':scope > cylinder')
  if (cyl) return { type: 'cylinder', radius: Number(cyl.getAttribute('radius')) || 0.05, length: Number(cyl.getAttribute('length')) || 0.1 }
  const sph = el.querySelector(':scope > sphere')
  if (sph) return { type: 'sphere', radius: Number(sph.getAttribute('radius')) || 0.05 }
  return { type: 'mesh' }
}

function parseLink(el, materials) {
  const visuals = []
  for (const v of el.querySelectorAll(':scope > visual')) {
    const geometry = parseGeometry(v.querySelector(':scope > geometry'))
    if (!geometry || geometry.type === 'mesh') continue
    const matEl = v.querySelector(':scope > material')
    const color = parseColor(matEl) || (matEl && materials[matEl.getAttribute('name')]) || { r: 0.6, g: 0.6, b: 0.6, a: 1 }
    visuals.push({ origin: parseOrigin(v.querySelector(':scope > origin')), geometry, color })
  }
  const collisions = []
  for (const c of el.querySelectorAll(':scope > collision')) {
    const geometry = parseGeometry(c.querySelector(':scope > geometry'))
    if (geometry && geometry.type !== 'mesh') collisions.push({ origin: parseOrigin(c.querySelector(':scope > origin')), geometry })
  }
  return { name: el.getAttribute('name'), visuals, collisions }
}

function parseJoint(el) {
  const parent = el.querySelector(':scope > parent')?.getAttribute('link')
  const child = el.querySelector(':scope > child')?.getAttribute('link')
  const axisEl = el.querySelector(':scope > axis')
  return {
    name: el.getAttribute('name'),
    type: el.getAttribute('type') || 'fixed',
    parent,
    child,
    origin: parseOrigin(el.querySelector(':scope > origin')),
    axis: axisEl ? floats(axisEl.getAttribute('xyz'), [1, 0, 0]) : [1, 0, 0],
  }
}

/**
 * 解析 URDF 文本。返回 {name, links:{[name]:{visuals,collisions}}, joints:[...], root}
 * root 为没有任何 joint 作为 child 的 link（通常是 base_footprint / base_link）。
 */
export function parseUrdf(text) {
  const doc = new DOMParser().parseFromString(text, 'application/xml')
  if (doc.querySelector('parsererror')) throw new Error('URDF 解析失败：不是合法 XML')
  const robot = doc.documentElement
  if (robot.tagName !== 'robot') throw new Error('URDF 解析失败：缺少 <robot> 根元素')
  const materials = {}
  for (const m of robot.children) if (m.tagName === 'material') {
    const c = parseColor(m)
    if (c) materials[m.getAttribute('name')] = c
  }
  const links = {}
  const joints = []
  for (const el of robot.children) {
    if (el.tagName === 'link') links[el.getAttribute('name')] = parseLink(el, materials)
    else if (el.tagName === 'joint') joints.push(parseJoint(el))
  }
  const childOf = new Set(joints.map((j) => j.child))
  const root = Object.keys(links).find((n) => !childOf.has(n)) || Object.keys(links)[0] || null
  return { name: robot.getAttribute('name') || 'robot', links, joints, root }
}
