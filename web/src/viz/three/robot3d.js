// 从解析后的 URDF 构建 THREE.Group 机器人模型，并支持关节运动。
// 坐标：ROS(x,y,z) -> Three(x, z, -y)；四元数用 quatRosToThree 转换。
import * as THREE from 'three'
import { rpyToQuat, quatRosToThree } from '../geom.js'

function originToThree(origin) {
  const [x, y, z] = origin.xyz
  const q = quatRosToThree(rpyToQuat(origin.rpy[0], origin.rpy[1], origin.rpy[2]))
  return { pos: new THREE.Vector3(x, z, -y), quat: new THREE.Quaternion(q.x, q.y, q.z, q.w) }
}

/**
 * URDF 几何 -> Three.js 几何。注意坐标约定：ROS(x,y,z) 对应 Three(x,z,-y)，
 * 因此盒子尺寸 (sx,sy,sz) 要换成 (sx,sz,sy)，圆柱轴（URDF 为 ROS z）正好是 Three 的 y 轴，无需旋转。
 */
function geometryFor(g) {
  switch (g.type) {
    case 'box':
      return new THREE.BoxGeometry(g.size[0], g.size[2], g.size[1])
    case 'cylinder':
      return new THREE.CylinderGeometry(g.radius, g.radius, g.length, 24)
    case 'sphere':
      return new THREE.SphereGeometry(g.radius, 20, 14)
    default:
      return null
  }
}

/**
 * @param {object} model parseUrdf() 的返回值
 * @returns {{group: THREE.Group, joints: Map<string,{axisGroup:THREE.Group, axis:THREE.Vector3, type:string}>, setJoint(name, pos), dispose()}}
 */
export function buildRobot(model) {
  const group = new THREE.Group()
  group.name = 'robot'
  const joints = new Map()
  const disposables = []
  const linkGroups = new Map()

  for (const [name, link] of Object.entries(model.links)) {
    const lg = new THREE.Group()
    lg.name = 'link:' + name
    for (const v of link.visuals) {
      const geo = geometryFor(v.geometry)
      if (!geo) continue
      const c = v.color
      const mat = new THREE.MeshStandardMaterial({
        color: new THREE.Color(c.r, c.g, c.b),
        roughness: 0.6,
        metalness: 0.1,
        transparent: c.a < 1,
        opacity: c.a,
      })
      const mesh = new THREE.Mesh(geo, mat)
      const o = originToThree(v.origin)
      mesh.position.copy(o.pos)
      mesh.quaternion.copy(o.quat)
      mesh.castShadow = true
      mesh.receiveShadow = true
      lg.add(mesh)
      disposables.push(geo, mat)
    }
    linkGroups.set(name, lg)
  }

  const childLinks = new Set()
  for (const j of model.joints) {
    if (!j.parent || !j.child || !linkGroups.has(j.parent) || !linkGroups.has(j.child)) continue
    const jointGroup = new THREE.Group()
    jointGroup.name = 'joint:' + j.name
    const o = originToThree(j.origin)
    jointGroup.position.copy(o.pos)
    jointGroup.quaternion.copy(o.quat)
    const axisGroup = new THREE.Group()
    jointGroup.add(axisGroup)
    axisGroup.add(linkGroups.get(j.child))
    linkGroups.get(j.parent).add(jointGroup)
    const [ax, ay, az] = j.axis
    const axis = new THREE.Vector3(ax, az, -ay).normalize()
    joints.set(j.name, { axisGroup, axis, type: j.type, origin: o })
    childLinks.add(j.child)
  }

  const rootName = model.root
  if (rootName && linkGroups.has(rootName)) group.add(linkGroups.get(rootName))
  else for (const lg of linkGroups.values()) if (!lg.parent) group.add(lg)

  const setJoint = (name, pos) => {
    const j = joints.get(name)
    if (!j) return false
    if (j.type === 'prismatic') j.axisGroup.position.copy(j.axis).multiplyScalar(pos)
    else j.axisGroup.quaternion.setFromAxisAngle(j.axis, pos)
    return true
  }

  const dispose = () => {
    for (const d of disposables) d.dispose && d.dispose()
    group.traverse((o) => {
      if (o.geometry) o.geometry.dispose()
      if (o.material) o.material.dispose()
    })
  }

  return { group, joints, setJoint, dispose, rootName, linkGroups }
}
