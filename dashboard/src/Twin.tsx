import { useEffect, useRef, useState } from 'react'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import type { Telemetry } from './api'
import { t } from './i18n'
type Def = { height: number; hip: number; joints: { name: string; parent: string; child: string; axis: number[]; origin: number[]; stall: number }[] }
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
    const links: Record<string, THREE.Group> = {}, mats: Record<string, THREE.MeshPhysicalMaterial> = {}; let def: Def, H = 1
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
        const mat = new THREE.MeshPhysicalMaterial(col === 'white' ? { color: white, roughness: .24, clearcoat: .8, clearcoatRoughness: .12 } : col === 'cyan' ? { color: '#04161c', emissive: '#00b4ff', emissiveIntensity: 1.15, roughness: .6 } : { color: '#0b0c10', roughness: .38, metalness: .25, clearcoat: .35 })
        if (col === 'black') mats[ln] = mat
        const x = new THREE.Mesh(m.geometry, mat); x.castShadow = x.receiveShadow = true; links[ln]?.add(x)
      }
      root.position.y = def.hip
      const key = new THREE.DirectionalLight('#fff', 3.2); key.position.set(H * 1.1, H * 2.1, -H * 1.5); key.castShadow = true; key.shadow.mapSize.set(2048, 2048); key.shadow.radius = 5; key.shadow.bias = -.0004; key.shadow.normalBias = .002 * H
      Object.assign(key.shadow.camera, { left: -H, right: H, top: H, bottom: -H, near: .01, far: 6 * H }); scene.add(key)
      const rim = new THREE.DirectionalLight('#9fdcff', 1.3); rim.position.set(-H * 1.6, H * 1.3, H * 1.2); scene.add(rim)
      const floor = new THREE.Mesh(new THREE.CircleGeometry(H * 3, 64), new THREE.ShadowMaterial({ opacity: .55 })); floor.rotation.x = -Math.PI / 2; floor.receiveShadow = true; scene.add(floor)
      const ring = new THREE.Mesh(new THREE.RingGeometry(H * .40, H * .404, 128), new THREE.MeshBasicMaterial({ color: '#19d8ff', transparent: true, opacity: .45 })); ring.rotation.x = -Math.PI / 2; ring.position.y = .001 * H; scene.add(ring)
      cam.position.set(H * 2.3, H * .78, -H * 1.0); ctl.target.set(0, H * .49, 0); ctl.minDistance = H * .7; ctl.maxDistance = H * 5
      resize(); setReady(true); onReady?.()
    }).catch(() => !dead && setError('The 3D model could not be loaded.'))
    const resize = () => { const w = el.clientWidth, h = el.clientHeight; if (!w || !h) return; gl.setSize(w, h, false); cam.aspect = w / h; cam.fov = w / h < .75 ? 34 : 26; cam.updateProjectionMatrix() }
    const ro = new ResizeObserver(resize); ro.observe(el)
    const axis = new THREE.Vector3(), q = new THREE.Quaternion(), now: number[] = []; let last = performance.now(), sink = 0
    const loop = () => {
      raf = requestAnimationFrame(loop); const n = performance.now(), k = 1 - Math.exp(-(n - last) / 55); last = n
      const d = src.current()
      if (def && d) {
        def.joints.forEach((j, i) => {                              // ease between 10 Hz frames
          now[i] = (now[i] ?? d.q[i]) + (d.q[i] - (now[i] ?? d.q[i])) * k
          links[j.child].quaternion.copy(q.setFromAxisAngle(axis.fromArray(j.axis), now[i]))
          const m = mats[j.child]; if (m) { const h = Math.min(1, Math.max(0, (d.temp[i] - 45) / 25)); m.emissive.copy(heat); m.emissiveIntensity = h * 1.4 }
        })
        const tr = links.trunk; tr.quaternion.slerp(q.setFromEuler(new THREE.Euler(d.rpy[0], d.rpy[1], 0, 'ZYX')), k)
        tr.updateWorldMatrix(true, true)                            // keep the lower foot on the floor
        let low = Infinity; for (const s of ['l_foot', 'r_foot']) low = Math.min(low, links[s].getWorldPosition(axis).y)
        const lying = Math.abs(d.rpy[0]) > .7 || Math.abs(d.rpy[1]) > .7
        sink += ((lying ? def.hip - H * .1 : low - (root.position.y - def.hip) - 0 - footH(def)) - sink) * (lying ? k : 1); root.position.y = def.hip - sink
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
