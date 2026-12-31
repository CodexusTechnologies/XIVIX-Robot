// Draws recorded physics runs frame by frame with the real robot model. Driven by tools/film.py, never shipped.
import * as THREE from 'three'
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
type Cam = { az: number; el: number; d: number; up: number; spin?: number; ease?: number }
type Scene = { size: string; fps: number; frames: number[][]; tote?: number[][]; stands?: number[][]; cam: Cam }
type Def = { height: number; hip: number; joints: { name: string; parent: string; child: string; axis: number[]; origin: number[] }[] }
const gl = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true }), W = innerWidth, HH = innerHeight; gl.setPixelRatio(1); gl.setSize(W, HH); document.body.append(gl.domElement)
gl.shadowMap.enabled = true; gl.shadowMap.type = THREE.PCFSoftShadowMap; gl.toneMapping = THREE.ACESFilmicToneMapping; gl.toneMappingExposure = .95
let S: Scene, def: Def, scene: THREE.Scene, cam: THREE.PerspectiveCamera, root: THREE.Group, links: Record<string, THREE.Group>, key: THREE.DirectionalLight, tote: THREE.Group | null = null, aim = new THREE.Vector3(), k = 1
const box = (w: number, h: number, d: number, m: THREE.Material, x: number, y: number, z: number) => { const b = new THREE.Mesh(new THREE.BoxGeometry(w, d, h), m); b.position.set(x, y, z); b.castShadow = b.receiveShadow = true; return b }   // z up
async function load(s: Scene) {
  S = s; scene = new THREE.Scene(); scene.background = new THREE.Color('#07080c'); scene.environment = new THREE.PMREMGenerator(gl).fromScene(new RoomEnvironment(), .03).texture; scene.environmentIntensity = .38
  def = await (await fetch(`/models/xivix_${s.size}.json`)).json(); const g = await new GLTFLoader().loadAsync(`/models/xivix_${s.size}.glb`); k = def.hip / .84
  scene.fog = new THREE.Fog('#07080c', 6 * k, 13 * k); cam = new THREE.PerspectiveCamera(30, W / HH, .01, 100)
  const world = new THREE.Group(); world.rotation.x = -Math.PI / 2; scene.add(world); root = new THREE.Group(); world.add(root); links = {}
  const link = (n: string) => links[n] ??= new THREE.Group(); root.add(link('trunk')); for (const j of def.joints) { const c = link(j.child); c.position.fromArray(j.origin); link(j.parent).add(c) }
  g.scene.updateMatrixWorld(true); const ms: THREE.Mesh[] = []; g.scene.traverse(o => { if ((o as THREE.Mesh).isMesh) ms.push(o as THREE.Mesh) })
  for (const m of ms) { let o: THREE.Object3D | null = m; while (o && !o.userData.name?.includes('|')) o = o.parent; const [ln, col] = String(o?.userData.name).split('|')
    const x = new THREE.Mesh(m.geometry, new THREE.MeshPhysicalMaterial(col === 'white' ? { color: '#eceef4', roughness: .24, clearcoat: .8, clearcoatRoughness: .12 } : col === 'cyan' ? { color: '#04161c', emissive: '#00b4ff', emissiveIntensity: 2.2, roughness: .6 } : { color: '#0b0c10', roughness: .38, metalness: .25, clearcoat: .35 })); x.castShadow = x.receiveShadow = true; links[ln]?.add(x) }
  const cv = document.createElement('canvas'); cv.width = cv.height = 512; const c = cv.getContext('2d')!; c.fillStyle = '#10131a'; c.fillRect(0, 0, 512, 512); c.strokeStyle = '#44506a'; c.lineWidth = 5; c.strokeRect(0, 0, 512, 512)
  const t = new THREE.CanvasTexture(cv); t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(80, 80); t.anisotropy = 16; t.colorSpace = THREE.SRGBColorSpace
  const fl = new THREE.Mesh(new THREE.PlaneGeometry(40 * k, 40 * k), new THREE.MeshStandardMaterial({ map: t, roughness: .55, metalness: .1 })); fl.receiveShadow = true; world.add(fl)
  key = new THREE.DirectionalLight('#fff', 3.4); key.castShadow = true; key.shadow.mapSize.set(2048, 2048); key.shadow.radius = 5; key.shadow.bias = -.0004; key.shadow.normalBias = .003 * k; Object.assign(key.shadow.camera, { left: -1.7 * k, right: 1.7 * k, top: 1.7 * k, bottom: -1.7 * k, near: .01, far: 10 * k }); scene.add(key, key.target)
  const rim = new THREE.DirectionalLight('#dbe6ff', 1.1); rim.position.set(-2, 2, 3); scene.add(rim)
  const steel = new THREE.MeshStandardMaterial({ color: '#5a6373', roughness: .5, metalness: .5 }); for (const p of s.stands ?? []) world.add(box(.24 * k, .03 * k, .30 * k, steel, p[0], p[1], p[2] - .125 * k), box(.08 * k, p[2] - .14 * k, .20 * k, steel, p[0] + .06 * k, p[1], (p[2] - .14 * k) / 2))
  tote = null; if (s.tote) { tote = new THREE.Group(); const b = new THREE.MeshPhysicalMaterial({ color: '#1668c4', roughness: .45 }); for (const [w, h, d, x, y, z] of [[.30, .016, .40, 0, 0, -.102], [.30, .22, .012, 0, .194, 0], [.30, .22, .012, 0, -.194, 0], [.012, .22, .38, .144, 0, 0], [.012, .22, .38, -.144, 0, 0], [.30, .016, .05, 0, .218, .092], [.30, .016, .05, 0, -.218, .092]]) tote.add(box(w * k, h * k, d * k, b, x * k, y * k, z * k)); world.add(tote) }
  aim.set(s.frames[0][0], s.cam.up * k, -s.frames[0][1]); return s.frames.length
}
const ax = new THREE.Vector3()
function draw(i: number) {
  const f = S.frames[i], C = S.cam, e = C.ease ?? .1; root.position.set(f[0], f[1], f[2]); root.quaternion.set(f[4], f[5], f[6], f[3])
  def.joints.forEach((j, n) => links[j.child].quaternion.setFromAxisAngle(ax.fromArray(j.axis), f[7 + n]))
  if (tote && S.tote) { const b = S.tote[i]; tote.position.set(b[0], b[1], b[2]); tote.quaternion.set(b[4], b[5], b[6], b[3]) }
  aim.x += (f[0] - aim.x) * e; aim.z += (-f[1] - aim.z) * e; const a = C.az + (C.spin ?? 0) * i / S.fps, d = C.d * k
  cam.position.set(aim.x + d * Math.cos(C.el) * Math.cos(a), aim.y + d * Math.sin(C.el), aim.z - d * Math.cos(C.el) * Math.sin(a)); cam.lookAt(aim)
  key.target.position.set(aim.x, 0, aim.z); key.position.set(aim.x + 1.6 * k * Math.cos(a - .7), 3.2 * k, aim.z - 1.6 * k * Math.sin(a - .7)); gl.render(scene, cam); return gl.domElement.toDataURL('image/jpeg', .93)
}
Object.assign(window, { load, draw, ready: true })
