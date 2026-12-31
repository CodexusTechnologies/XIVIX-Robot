import { useEffect, useRef, useState } from 'react'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import type { Telemetry } from './api'
import { t } from './i18n'
type Def = { height: number; hip: number; joints: { name: string; parent: string; child: string; axis: number[]; origin: number[]; stall: number }[] }
const GR = 1.9                     // floor radius in body heights
const heat = new THREE.Color('#ff5a36'), white = new THREE.Color('#eceef4')

/** Live 3D twin: joint angles, body tilt and per-joint heat, all taken from telemetry. */
export function Twin({ size, get, onReady }: { size: string; get: () => Telemetry | null | undefined; onReady?: () => void }) {
  const box = useRef<HTMLDivElement>(null), src = useRef(get); src.current = get
  const [error, setError] = useState(''), [ready, setReady] = useState(false)
  useEffect(() => {
    const el = box.current!; let raf = 0, dead = false; setReady(false); setError('')
    let gl: THREE.WebGLRenderer
    try { gl = new THREE.WebGLRenderer({ antialias: true, alpha: true, powerPreference: 'high-performance' }) } catch { setError('This browser cannot show 3D graphics.'); return }
    gl.setPixelRatio(Math.min(devicePixelRatio, 2)); gl.shadowMap.enabled = true; gl.shadowMap.type = THREE.PCFSoftShadowMap; gl.toneMapping = THREE.ACESFilmicToneMapping; gl.toneMappingExposure = .82
    el.appendChild(gl.domElement)
    const scene = new THREE.Scene(), pm = new THREE.PMREMGenerator(gl); scene.environment = pm.fromScene(new RoomEnvironment(), .03).texture; scene.environmentIntensity = .32
    const cam = new THREE.PerspectiveCamera(26, 1, .01, 50), ctl = new OrbitControls(cam, gl.domElement); ctl.enableDamping = true; ctl.enablePan = false; ctl.maxPolarAngle = 1.62
    const root = new THREE.Group(); scene.add(root); root.rotation.x = -Math.PI / 2      // robot z-up to three.js y-up
    const links: Record<string, THREE.Group> = {}, mats: Record<string, THREE.MeshPhysicalMaterial> = {}; let tote: THREE.Group | null = null, def: Def, H = 1, grid: THREE.Texture | null = null
    const G = { a: 0, x: 0, y: 0 }, step = { foot: '', a: 0, x: 0, y: 0, yaw: 0, turn: 0, t: 0 }                // floor pose seen from the robot; last pose of the standing foot
    const moveGrid = () => { const c = Math.cos(G.a), s = Math.sin(G.a), k = 2 * GR * H / (H * .2), q = GR * H / (H * .2), u = 1 / (H * .2); grid!.matrix.set(c * k, s * k, -(c + s) * q - (c * G.x + s * G.y) * u, -s * k, c * k, (s - c) * q + (s * G.x - c * G.y) * u, 0, 0, 1) }
    const file = (e: string) => `/models/xivix_${size}.${e}`
    Promise.all([fetch(file('json')).then(r => r.json()), new GLTFLoader().loadAsync(file('glb'))]).then(([d, g]) => {
      if (dead) return
      def = d; H = d.height
      const link = (n: string) => links[n] ??= new THREE.Group()
      root.add(link('trunk'))
      for (const j of def.joints) { const c = link(j.child); c.position.fromArray(j.origin); link(j.parent).add(c) }
      g.scene.updateMatrixWorld(true)
      const meshes: THREE.Mesh[] = []; g.scene.traverse(o => { if ((o as THREE.Mesh).isMesh) meshes.push(o as THREE.Mesh) })
      for (const m of meshes) {
        let o: THREE.Object3D | null = m; while (o && !o.userData.name?.includes('|') && !/(white|black|cyan)/.test(o.name)) o = o.parent
        const [ln, col] = String(o?.userData.name ?? o?.name).split('|').length === 2 ? String(o?.userData.name ?? o?.name).split('|') : [String(o?.name).replace(/(white|black|cyan).*$/, ''), String(o?.name).match(/(white|black|cyan)/)?.[1] ?? 'white']
        const mat = new THREE.MeshPhysicalMaterial(col === 'white' ? { color: white, roughness: .24, clearcoat: .8, clearcoatRoughness: .12 } : col === 'cyan' ? { color: '#04161c', emissive: '#00b4ff', emissiveIntensity: 1.8, roughness: .6 } : { color: '#0b0c10', roughness: .38, metalness: .25, clearcoat: .35 })
        if (col === 'black') mats[ln] = mat
        const x = new THREE.Mesh(m.geometry, mat); x.castShadow = x.receiveShadow = true; links[ln]?.add(x)
      }
      root.position.y = def.hip
      const key = new THREE.DirectionalLight('#fff', 3.2); key.position.set(H * 1.1, H * 2.1, -H * 1.5); key.castShadow = true; key.shadow.mapSize.set(2048, 2048); key.shadow.radius = 5; key.shadow.bias = -.0004; key.shadow.normalBias = .002 * H
      Object.assign(key.shadow.camera, { left: -H, right: H, top: H, bottom: -H, near: .01, far: 6 * H }); scene.add(key)
      const rim = new THREE.DirectionalLight('#eef3ff', .8); rim.position.set(-H * 1.6, H * 1.3, H * 1.2); scene.add(rim)
      const floor = new THREE.Mesh(new THREE.CircleGeometry(H * 3, 64), new THREE.ShadowMaterial({ opacity: .55 })); floor.rotation.x = -Math.PI / 2; floor.receiveShadow = true; scene.add(floor)
      const ring = new THREE.Mesh(new THREE.RingGeometry(H * .40, H * .404, 128), new THREE.MeshBasicMaterial({ color: '#19d8ff', transparent: true, opacity: .45 })); ring.rotation.x = -Math.PI / 2; ring.position.y = .001 * H; scene.add(ring)
      // floor grid: its texture is moved so that the foot on the ground never slides
      const cv = document.createElement('canvas'); cv.width = cv.height = 256; const g2 = cv.getContext('2d')!; g2.strokeStyle = '#7f93a8'; g2.lineWidth = 3; g2.strokeRect(0, 0, 256, 256)
      const tex = new THREE.CanvasTexture(cv); tex.wrapS = tex.wrapT = THREE.RepeatWrapping; tex.matrixAutoUpdate = false; tex.anisotropy = 8; tex.colorSpace = THREE.SRGBColorSpace
      const geo = new THREE.CircleGeometry(GR * H, 64), cn = geo.attributes.position.count, col = new Float32Array(cn * 4).fill(1); for (let i = 1; i < cn; i++) col[i * 4 + 3] = 0
      geo.setAttribute('color', new THREE.BufferAttribute(col, 4))
      const gm = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ map: tex, transparent: true, vertexColors: true, opacity: .85, depthWrite: false, blending: THREE.AdditiveBlending })); gm.rotation.x = -Math.PI / 2; gm.position.y = -.001 * H; scene.add(gm); grid = tex; moveGrid()
      tote = new THREE.Group(); { const u = H / 1.7, blue = new THREE.MeshPhysicalMaterial({ color: '#1668c4', roughness: .5 }); for (const [w, h, d, x, y, z] of [[.30, .016, .40, 0, -.102, 0], [.30, .22, .012, 0, 0, .194], [.30, .22, .012, 0, 0, -.194], [.012, .22, .38, .144, 0, 0], [.012, .22, .38, -.144, 0, 0], [.30, .016, .05, 0, .092, .218], [.30, .016, .05, 0, .092, -.218]]) { const b = new THREE.Mesh(new THREE.BoxGeometry(w * u, h * u, d * u), blue); b.position.set(x * u, y * u, z * u); b.castShadow = b.receiveShadow = true; tote.add(b) } tote.visible = false; scene.add(tote) }
      cam.position.set(H * 2.42, H * .76, -H * .68); ctl.target.set(0, H * .49, 0); ctl.minDistance = H * .7; ctl.maxDistance = H * 5
      resize(); setReady(true); onReady?.()
    }).catch(() => !dead && setError('The 3D model could not be loaded.'))
    const resize = () => { const w = el.clientWidth, h = el.clientHeight; if (!w || !h) return; gl.setSize(w, h, false); cam.aspect = w / h; cam.fov = w / h < .75 ? 34 : 26; cam.updateProjectionMatrix() }
    const ro = new ResizeObserver(resize); ro.observe(el)
    const spin = (a: number) => { const c = Math.cos(a), s = Math.sin(a), x = G.x, y = G.y; G.a += a; G.x = c * x - s * y; G.y = s * x + c * y; if (grid) moveGrid() }      // turn the floor about the robot
    let alt = 0
    const axis = new THREE.Vector3(), q = new THREE.Quaternion(), now: number[] = []; let last = performance.now()
    const loop = () => {
      raf = requestAnimationFrame(loop); const n = performance.now(), dtm = Math.min(.1, (n - last) / 1000), k = 1 - Math.exp(-(n - last) / 55); last = n
      const d = src.current()
      if (def && d) {
        def.joints.forEach((j, i) => {                              // ease between 10 Hz frames
          now[i] = (now[i] ?? d.q[i]) + (d.q[i] - (now[i] ?? d.q[i])) * k
          links[j.child].quaternion.copy(q.setFromAxisAngle(axis.fromArray(j.axis), now[i]))
          const m = mats[j.child]; if (m) { const h = Math.min(1, Math.max(0, (d.temp[i] - 55) / 17)); m.emissive.copy(heat); m.emissiveIntensity = h * .8 }
        })
        const tr = links.trunk; 
        const air = d.state === 'jump', dy = Math.atan2(Math.sin(d.rpy[2] - step.yaw), Math.cos(d.rpy[2] - step.yaw)) * (step.t ? k : 1); step.yaw += dy      // eased heading
        if (air && step.t) step.turn += dy                                            // a turning jump turns the robot; afterwards the view swings round to face it again
        else if (step.turn) { step.turn = Math.atan2(Math.sin(step.turn), Math.cos(step.turn)); const b = step.turn * Math.min(1, dtm * 1.4); step.turn -= Math.abs(step.turn) < .002 ? step.turn : b; spin(-b) }
        tr.quaternion.slerp(q.setFromEuler(new THREE.Euler(d.rpy[0], d.rpy[1], step.turn, 'ZYX')), air ? 1 : k)
        tr.updateWorldMatrix(true, true)
        const lying = Math.acos(Math.cos(d.rpy[0]) * Math.cos(d.rpy[1])) > .6
        let low = Infinity                                          // rest the lower foot, or the whole body after a fall, on the floor
        if (lying) for (const n in links) for (const c of links[n].children) { const g = (c as THREE.Mesh).geometry; if (!g) continue; if (!g.boundingBox) g.computeBoundingBox(); const b = g.boundingBox!; for (let i = 0; i < 8; i++) low = Math.min(low, axis.set(i & 1 ? b.max.x : b.min.x, i & 2 ? b.max.y : b.min.y, i & 4 ? b.max.z : b.min.z).applyMatrix4(c.matrixWorld).y) }
        else { for (const s of ['l_foot', 'r_foot']) low = Math.min(low, links[s].getWorldPosition(axis).y); low -= footH(def) }
        alt += ((d.alt ?? 0) - alt) * Math.min(1, k * 1.6); if (alt < .001) alt = 0; root.position.y -= low - alt; ctl.target.y += (H * (lying ? .2 : .49) - ctl.target.y) * Math.min(1, k * .15)
        const foot = d.foot[0] >= d.foot[1] ? 'l_foot' : 'r_foot', e = links[foot].matrixWorld.elements, fx = e[12], fy = -e[14], fa = Math.atan2(-e[2], e[0])
        if (grid && d.state === 'run') { if (step.t) spin(-dy); G.x -= d.vx * dtm; moveGrid() } else if (grid && air) { if (alt > 0) { G.x -= d.vx * dtm * Math.cos(step.turn); G.y -= d.vx * dtm * Math.sin(step.turn); moveGrid() } } else if (grid && step.foot === foot && d.state === 'walk') { const da = Math.atan2(Math.sin(fa - step.a), Math.cos(fa - step.a)), c = Math.cos(da), s = Math.sin(da), x = G.x - step.x, y = G.y - step.y; G.a += da; G.x = fx + c * x - s * y; G.y = fy + s * x + c * y; moveGrid() }
        if (tote) { tote.visible = !!d.hold; if (d.hold) { const p = links.l_hand.localToWorld(axis.set(0, 0, -.09 * H / 1.7)).clone(); tote.position.copy(links.r_hand.localToWorld(axis.set(0, 0, -.09 * H / 1.7)).add(p).multiplyScalar(.5)) } }
        Object.assign(step, { t: 1, foot, a: fa, x: fx, y: fy })
      }
      ctl.update(); gl.render(scene, cam)
    }
    loop()
    return () => { dead = true; cancelAnimationFrame(raf); ro.disconnect(); ctl.dispose(); pm.dispose(); scene.traverse(o => { const m = o as THREE.Mesh; m.geometry?.dispose(); (m.material as THREE.Material | undefined)?.dispose?.() }); gl.dispose(); gl.domElement.remove() }
  }, [size])
  return <div className="twin" ref={box} role="img" aria-label={t('twin')}>{(error || !ready) && <p className="twin-note">{error || t('waiting')}</p>}</div>
}
/** Ankle height above the sole, from the straight-leg pose. */
function footH(d: Def) { let z = d.hip; for (const j of d.joints) if (j.name === 'l_knee' || j.name === 'l_ankle_pitch') z += j.origin[2]; return z }
