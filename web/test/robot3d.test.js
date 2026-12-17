// 机器人模型几何验证（Node 中直接用 three 构建模型，不依赖 DOM）：
// 用 maturo_sim URDF 的结构手写模型，断言坐标约定换算正确。
import { test } from 'node:test'
import assert from 'node:assert/strict'
import * as THREE from 'three'
import { buildRobot } from '../src/viz/three/robot3d.js'

// 与 src/assets/maturo_sim.urdf 一致的关键 link / joint
function maturoModel() {
  const gray = { r: 0.4, g: 0.4, b: 0.4, a: 1 }
  const dark = { r: 0.1, g: 0.1, b: 0.1, a: 1 }
  const I = { xyz: [0, 0, 0], rpy: [0, 0, 0] }
  const ROT90 = { xyz: [0, 0, 0], rpy: [Math.PI / 2, 0, 0] }
  return {
    name: 'maturo_sim',
    root: 'base_footprint',
    links: {
      base_footprint: { name: 'base_footprint', visuals: [], collisions: [] },
      base_link: { name: 'base_link', visuals: [{ origin: I, geometry: { type: 'box', size: [0.3, 0.24, 0.1] }, color: gray }], collisions: [] },
      wheel_left: { name: 'wheel_left', visuals: [{ origin: ROT90, geometry: { type: 'cylinder', radius: 0.05, length: 0.04 }, color: dark }], collisions: [] },
      wheel_right: { name: 'wheel_right', visuals: [{ origin: ROT90, geometry: { type: 'cylinder', radius: 0.05, length: 0.04 }, color: dark }], collisions: [] },
    },
    joints: [
      { name: 'base_joint', type: 'fixed', parent: 'base_footprint', child: 'base_link', origin: { xyz: [0, 0, 0.07], rpy: [0, 0, 0] }, axis: [1, 0, 0] },
      { name: 'wheel_left_joint', type: 'continuous', parent: 'base_link', child: 'wheel_left', origin: { xyz: [0, 0.14, 0], rpy: [0, 0, 0] }, axis: [0, 1, 0] },
      { name: 'wheel_right_joint', type: 'continuous', parent: 'base_link', child: 'wheel_right', origin: { xyz: [0, -0.14, 0], rpy: [0, 0, 0] }, axis: [0, 1, 0] },
    ],
  }
}

const nearVec = (v, e, eps = 1e-6) => {
  const a = v.isQuaternion ? [v.x, v.y, v.z, v.w] : v.toArray()
  for (let i = 0; i < e.length; i++) assert.ok(Math.abs(a[i] - e[i]) < eps, `${a} != ${e}`)
}

function meshOf(robot, linkName) {
  return robot.linkGroups.get(linkName).children.find((c) => c.isMesh)
}

test('URDF -> Three：车体尺寸按 ROS(x,y,z)->Three(x,z,-y) 换算', () => {
  const robot = buildRobot(maturoModel())
  robot.group.updateMatrixWorld(true)
  const box = new THREE.Box3().setFromObject(meshOf(robot, 'base_link'))
  const size = box.getSize(new THREE.Vector3()).toArray()
  nearVec(new THREE.Vector3(...size), [0.3, 0.1, 0.24])
})

test('URDF -> Three：轮子轴向为左右方向（Three z），轮心在车身两侧、离地 2 cm', () => {
  const robot = buildRobot(maturoModel())
  robot.group.updateMatrixWorld(true)
  const wl = meshOf(robot, 'wheel_left')
  const wr = meshOf(robot, 'wheel_right')
  // 圆柱几何本地轴为 y；经 visual origin rpy=(90,0,0) 后在世界坐标里应指向 Three z（= ROS -y）
  const axis = new THREE.Vector3(0, 1, 0).applyQuaternion(wl.getWorldQuaternion(new THREE.Quaternion()))
  assert.ok(Math.abs(Math.abs(axis.z) - 1) < 1e-6, `wheel axis ${axis.toArray()}`)
  const pl = wl.getWorldPosition(new THREE.Vector3())
  const pr = wr.getWorldPosition(new THREE.Vector3())
  nearVec(pl, [0, 0.07, -0.14]) // 左轮：ROS y=+0.14 -> Three z=-0.14
  nearVec(pr, [0, 0.07, 0.14])
  // 轮子最低点：轮心高度 0.07 - 半径 0.05 = 0.02（与 URDF 一致）
  const box = new THREE.Box3().setFromObject(wl)
  assert.ok(Math.abs(box.min.y - 0.02) < 1e-6, `wheel bottom ${box.min.y}`)
  // 轮子厚度 0.04 沿 Three z，直径 0.10 沿 x / y
  const s = box.getSize(new THREE.Vector3())
  nearVec(s, [0.1, 0.1, 0.04])
})

test('挂载到 TF 位姿（实车 base_link 在地面高度）：轮子贴地、不陷入地面', () => {
  const robot = buildRobot(maturoModel())
  // 实车场景：TF 只有 odom->base_link，视口把模型根挂到该位姿（视地面为 base_link 高度）
  robot.group.position.set(1, 0, 2)
  robot.group.updateMatrixWorld(true)
  const box = new THREE.Box3().setFromObject(robot.group)
  assert.ok(Math.abs(box.min.y - 0.02) < 1e-6, `robot bottom ${box.min.y}（轮子离地 2 cm，与 URDF 一致）`)
  assert.ok(Math.abs(box.max.y - 0.12) < 1e-6, `robot top ${box.max.y}（车体顶面 = base_link 0.07 + 半高 0.05）`)
  nearVec(robot.linkGroups.get('base_link').getWorldPosition(new THREE.Vector3()), [1, 0.07, 2])
})

test('轮子转动：前进时轮子绕左右轴旋转，轮心位置不变', () => {
  const robot = buildRobot(maturoModel())
  const wl = meshOf(robot, 'wheel_left')
  robot.group.updateMatrixWorld(true)
  const before = wl.getWorldPosition(new THREE.Vector3())
  assert.equal(robot.setJoint('wheel_left_joint', 1.234), true)
  robot.group.updateMatrixWorld(true)
  nearVec(wl.getWorldPosition(new THREE.Vector3()), before.toArray())
  const q = wl.getWorldQuaternion(new THREE.Quaternion())
  const axis = new THREE.Vector3(0, 1, 0).applyQuaternion(q)
  // 转了 1.234 rad 后，原来的轴向向量不再与 z 轴重合，但仍落在 x-z 平面内（绕 z 轴旋转）
  assert.ok(Math.abs(axis.y) < 1e-6, `axis ${axis.toArray()}`)
  assert.ok(Math.abs(axis.length() - 1) < 1e-6)
})
