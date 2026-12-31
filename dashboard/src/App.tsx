import { FormEvent, useCallback, useEffect, useReducer, useRef, useState } from 'react'
import { Alert, Health, LiveMessage, Motion, Robot, Skills, Telemetry, User, api, hasToken, live, setToken, whenSignedOut } from './api'
import { Lang, getLang, joint, setLang, t } from './i18n'
import { Chart } from './Chart'
import { Twin } from './Twin'
type Page = 'twin' | 'fleet' | 'detail' | 'motions' | 'alerts' | 'maintenance' | 'settings'
const PAGES: Page[] = ['twin', 'fleet', 'detail', 'motions', 'alerts', 'maintenance', 'settings']
const BAD = ['falling', 'fallen', 'fault', 'estop']
const alertName = (c: string) => c.startsWith('wear:') ? `${t('a.wear')}: ${joint(c.slice(5))}` : t('a.' + c)
const JN = ['l', 'r'].flatMap(s => ['hip_yaw', 'hip_roll', 'hip_pitch', 'knee', 'ankle_pitch', 'ankle_roll'].map(j => `${s}_${j}`)).concat(['l', 'r'].flatMap(s => ['shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow'].map(j => `${s}_${j}`)), 'head_yaw', 'head_pitch', 'l_wrist', 'r_wrist')
const JUMPS = ['jump', 'leap', 'turn180', 'turn360', 'backflip'], cache: Record<string, Promise<Skills>> = {}
const lying = (n?: Telemetry | null) => !!n && Math.cos(n.rpy[0]) * Math.cos(n.rpy[1]) < .6
function useSkills(size?: string) { const [s, set] = useState<Skills>({ skills: [], run_vmax: 0 }); useEffect(() => { if (size) (cache[size] ??= fetch(`/models/xivix_${size}.json`).then(r => r.json())).then(set).catch(() => {}) }, [size]); return s }
const route = (): Page => { const h = location.hash.slice(2) as Page; return PAGES.includes(h) ? h : 'twin' }

export function App() {
  const [user, setUser] = useState<User | null>(null), [checked, setChecked] = useState(!hasToken()), [, redraw] = useReducer(n => n + 1, 0)
  useEffect(() => { whenSignedOut(() => setUser(null)); if (hasToken()) api<User>('/me').then(setUser).catch(() => {}).finally(() => setChecked(true)) }, [])
  if (!checked) return null
  return user ? <Shell user={user} relabel={redraw} out={() => { setToken(''); setUser(null) }} /> : <Login done={setUser} relabel={redraw} />
}
function Langs({ relabel }: { relabel: () => void }) {
  return <div className="langs" role="group" aria-label={t('language')}>{([['en', 'EN'], ['si', 'සිං'], ['ta', 'த']] as [Lang, string][]).map(([l, n]) => <button key={l} aria-pressed={getLang() === l} onClick={() => { setLang(l); relabel() }}>{n}</button>)}</div>
}
function Login({ done, relabel }: { done: (u: User) => void; relabel: () => void }) {
  const [err, setErr] = useState(''), [busy, setBusy] = useState(false)
  const go = async (e: FormEvent<HTMLFormElement>) => { e.preventDefault(); const f = new FormData(e.currentTarget); setBusy(true); setErr('')
    try { const r = await api<User & { token: string }>('/auth/login', 'POST', { email: f.get('email'), password: f.get('password') }); setToken(r.token); done(r) } catch (x) { setErr((x as Error).message) } finally { setBusy(false) } }
  return <main className="login"><Twin size="human" get={() => IDLE} /><form onSubmit={go}><h1 className="mark">XIVIX</h1><label>{t('email')}<input name="email" type="email" autoComplete="username" required /></label><label>{t('password')}<input name="password" type="password" autoComplete="current-password" required /></label>{err && <p className="error" role="alert">{err}</p>}<button className="primary" disabled={busy}>{t('signin')}</button><Langs relabel={relabel} /></form></main>
}
const IDLE: Telemetry = { ts: 0, state: 'stand', faults: 0, bat: 100, vbat: 0, ibat: 0, rpy: [0, 0, 0], foot: [0, 0], vx: 0, steps: 0, rssi: 0, q: Object.assign(Array(24).fill(0), { 1: .05, 5: -.05, 7: -.05, 11: .05, 13: .07, 15: -.2, 17: -.07, 19: -.2, 20: .15 }), load: Array(24).fill(0), temp: Array(24).fill(25) }

function Shell({ user, out, relabel }: { user: User; out: () => void; relabel: () => void }) {
  const [page, setPage] = useState<Page>(route), [robots, setRobots] = useState<Robot[] | null>(null), [sel, setSel] = useState(''), [up, setUp] = useState(false), [toast, setToast] = useState(''), [alerts, setAlerts] = useState<Alert[]>([])
  const [, tick] = useReducer(n => n + 1, 0), frames = useRef<Record<string, { d: Telemetry; at: number; lag: number }>>({})
  const load = useCallback(() => { api<Robot[]>('/robots').then(r => { setRobots(r); setSel(s => r.some(x => x.id === s) ? s : (r.find(x => x.online) ?? r[0])?.id ?? '') }).catch(() => {}); api<Alert[]>('/alerts').then(setAlerts).catch(() => {}) }, [])
  useEffect(() => { load(); const h = () => setPage(route()); addEventListener('hashchange', h); const iv = setInterval(tick, 250), slow = setInterval(load, 15000)
    const off = live((m: LiveMessage) => {
      if (m.kind === 'telemetry' && m.robot && m.data) frames.current[m.robot] = { d: m.data, at: Date.now(), lag: Math.max(0, (m.received ?? Date.now()) - m.data.ts) }
      else if (m.kind === 'health') setRobots(r => r && r.map(x => x.id === m.robot ? { ...x, health: m.health ?? null } : x))
      else load()
    }, setUp)
    return () => { removeEventListener('hashchange', h); clearInterval(iv); clearInterval(slow); off() } }, [load])
  const say = useCallback((m: string) => { setToast(m); setTimeout(() => setToast(x => x === m ? '' : x), 5000) }, [])
  const robot = robots?.find(r => r.id === sel), f = frames.current[sel], fresh = !!f && Date.now() - f.at < 3000, now = f?.d ?? robot?.last ?? null
  const send = useCallback(async (cmd: string, extra: object = {}) => { if (!sel) return false
    try { const r = await api<{ ok: boolean; reason: string }>(`/robots/${sel}/commands`, 'POST', { cmd, ...extra }); if (!r.ok) say(r.reason === 'refused' ? 'The robot refused: not possible in its current state.' : `Not done: ${r.reason}.`); return r.ok } catch (e) { say((e as Error).message); return false } }, [sel, say])
  const can = user.role !== 'viewer', openAlerts = alerts.filter(a => !a.closed)
  const body = () => {
    if (!robots) return null
    if (page === 'settings') return <Settings user={user} robots={robots} say={say} relabel={relabel} />
    if (page === 'fleet' || !robot) return <Fleet robots={robots} frames={frames.current} admin={user.role === 'admin'} pick={id => { setSel(id); location.hash = '#/twin' }} reload={load} say={say} />
    if (page === 'alerts') return <Alerts list={alerts} can={can} reload={load} say={say} />
    if (page === 'motions') return <Motions robot={robot} send={send} can={can && fresh} now={now} />
    if (page === 'maintenance') return <Maintenance health={robot.health} now={now} />
    if (page === 'detail') return <Detail robot={robot} now={now} />
    return <LiveTwin robot={robot} get={() => frames.current[sel]?.d ?? robot.last} now={now} fresh={fresh} lag={f?.lag} send={send} can={can} say={say} />
  }
  return <div className={`shell p-${page}`}>
    <header><a className="mark" href="#/twin">XIVIX</a>
      {!!robots?.length && <label className="pick"><span className="sr">Robot</span><select value={sel} onChange={e => setSel(e.target.value)}>{robots.map(r => <option key={r.id} value={r.id}>{r.name}</option>)}</select></label>}
      {robot && <span className={`dot ${fresh ? 'on' : ''}`}>{fresh ? t('live') : robot.online && !up ? '…' : t('offline')}</span>}
      <nav>{PAGES.map(p => <a key={p} href={`#/${p}`} aria-current={page === p ? 'page' : undefined}>{t(p)}{p === 'alerts' && openAlerts.length > 0 && <i>{openAlerts.length}</i>}</a>)}</nav>
      <button className="quiet" onClick={out}>{t('signout')}</button></header>
    <main>{body()}</main>
    {can && robot && <button className="estop" onClick={() => send('estop').then(ok => ok && say(`${robot.name}: ${t('estop')}`))}>{t('estop')}</button>}
    {toast && <div className="toast" role="status">{toast}</div>}
  </div>
}

function LiveTwin({ robot, get, now, fresh, lag, send, can, say }: { robot: Robot; get: () => Telemetry | null; now: Telemetry | null; fresh: boolean; lag?: number; send: (c: string, x?: object) => Promise<boolean>; can: boolean; say: (m: string) => void }) {
  const hot = now ? now.temp.indexOf(Math.max(...now.temp)) : 0, st = now?.state ?? ''
  const s = robot.size === 'mini' ? .25 : robot.size === 'junior' ? .5 : 1, vmax = .2 * s / (.8 * Math.sqrt(s)), [pace, setPace] = useState(.6), sk = useSkills(robot.size), has = (k: string) => sk.skills.includes(k), [fast, setFast] = useState(false), runs = fast && has('run'), top = runs ? sk.run_speed || sk.run_vmax : vmax
  useEffect(() => setFast(false), [robot.id])
  const hold = useRef<number>(0), stop = () => { if (hold.current) { clearInterval(hold.current); hold.current = 0; send('stop') } }
  const go = (x: number, y: number, w: number) => { stop(); const f = () => runs ? send('run', { vx: +(sk.run_vmax * (.7 + pace * .3)).toFixed(3), wz: +(w * .25 / Math.sqrt(s)).toFixed(3) }).then(ok => { if (!ok && hold.current) { clearInterval(hold.current); hold.current = 0 } }) : send('walk', { vx: +(x * vmax * pace).toFixed(3), vy: +(y * vmax * .25).toFixed(3), wz: +(w * .16 / (.8 * Math.sqrt(s))).toFixed(3) }).then(ok => { if (!ok && hold.current) { clearInterval(hold.current); hold.current = 0 } }); f(); hold.current = window.setInterval(f, 400) }
  useEffect(() => { const b = () => stop(); addEventListener('blur', b); return () => { removeEventListener('blur', b); stop() } }, [robot.id])
  const pad = (l: string, g: string, x: number, y: number, w: number) => <button className="pad" style={{ gridArea: g }} aria-label={l} disabled={!can || !fresh || !['stand', 'walk', 'run'].includes(st) || runs && !(x > 0)} onPointerDown={e => { e.currentTarget.setPointerCapture(e.pointerId); go(x, y, w) }} onPointerUp={stop} onPointerCancel={stop} onKeyDown={e => { if ((e.key === ' ' || e.key === 'Enter') && !e.repeat) { e.preventDefault(); go(x, y, w) } }} onKeyUp={stop} onContextMenu={e => e.preventDefault()}><svg viewBox="0 0 24 24" aria-hidden="true"><path d={ARROW[g]} /></svg></button>
  return <section className="live">
    <Twin size={robot.size} get={get} />
    <div className="hud">
      <h1>{t('t.' + (st || 'boot'))}</h1><p className="muted">{robot.name}{robot.site && `, ${robot.site}`}</p>
      {now && <dl><Stat k={t('battery')} v={now.bat} u="%" warn={now.bat < 20} /><Stat k={t('power')} v={(now.vbat * now.ibat).toFixed(1)} u="W" /><Stat k={t('speed')} v={(now.vx * 100).toFixed(1)} u="cm/s" /><Stat k={t('tilt')} v={(Math.acos(Math.cos(now.rpy[0]) * Math.cos(now.rpy[1])) * 57.3).toFixed(1)} u="°" /><Stat k={t('hottest')} v={now.temp[hot]} u="°C" sub={joint(JN[hot])} warn={now.temp[hot] >= 60} /><Stat k={t('weight')} v={`${now.foot[0].toFixed(1)} / ${now.foot[1].toFixed(1)}`} u="N" />{fresh && lag !== undefined && <Stat k={t('delay')} v={Math.round(lag)} u="ms" />}</dl>}
    </div>
    <div className="controls">
      <div className="row">{BAD.includes(st) ? <>{st === 'fallen' && has('getup') && <button className="primary" disabled={!can || !fresh} onClick={() => send('getup')}>{t('getup')}</button>}<button className={st === 'fallen' && has('getup') ? '' : 'primary'} disabled={!can || !fresh} onClick={() => send('clear')}>{t('clear')}</button></> : <><button className="primary" disabled={!can || !fresh || st !== 'ready'} onClick={() => send(lying(now) && has('getup') ? 'getup' : 'stand')}>{t(lying(now) && has('getup') ? 'getup' : 'stand')}</button><button disabled={!can || !fresh || st !== 'stand'} onClick={() => send('rest')}>{t('rest')}</button></>}<button disabled={!can || !fresh} onClick={() => send('stop')}>{t('stop')}</button></div>
      {has('run') && <div className="seg" role="group" aria-label={t('drive')}>{[false, true].map(m => <button key={String(m)} aria-pressed={fast === m} onClick={() => { stop(); setFast(m) }}>{t(m ? 'run' : 'walk')}</button>)}</div>}
      <div className="drive">{pad('Forward', 'f', 1, 0, 0)}{pad('Turn left', 'l', .3, 0, 1)}{pad('Turn right', 'r', .3, 0, -1)}{pad('Back', 'b', -.6, 0, 0)}{pad('Step left', 'sl', 0, 1, 0)}{pad('Step right', 'sr', 0, -1, 0)}</div>
      <label className="slide">{t(runs ? 'speed' : 'walkspeed')}<input type="range" min=".2" max="1" step=".1" value={pace} onChange={e => setPace(+e.target.value)} /><output>{(top * (runs ? .7 + pace * .3 : pace) * 100).toFixed(0)} cm/s</output></label><p className="muted">{t('drivehint')}</p>
      {JUMPS.some(has) && <div className="row quick">{JUMPS.filter(has).map(k => <button key={k} disabled={!can || !fresh || st !== 'stand' || !!now?.hold} onClick={() => send('jump', { name: k })}>{t('k.' + k)}</button>)}</div>}
      {sk.tote && <div className="row"><button disabled={!can || !fresh || st !== 'stand'} onClick={() => send(now?.hold ? 'place' : 'pick', sk.tote)}>{t(now?.hold ? 'k.place' : 'k.pick')}</button></div>}
    </div>
    <span hidden>{String(!!say)}</span>
  </section>
}
const ARROW: Record<string, string> = { f: 'M12 5l7 8h-4v6H9v-6H5z', b: 'M12 19l-7-8h4V5h6v6h4z', sl: 'M5 12l8-7v4h6v6h-6v4z', sr: 'M19 12l-8 7v-4H5V9h6V5z', l: 'M9 4v4h4a6 6 0 0 1 0 12H8v-3h5a3 3 0 0 0 0-6H9v4L3 9.500z', r: 'M15 4v4h-4a6 6 0 0 0 0 12h5v-3h-5a3 3 0 0 1 0-6h4v4l6-5.500z' }
function Stat({ k, v, u, sub, warn }: { k: string; v: number | string; u: string; sub?: string; warn?: boolean }) { return <div className={warn ? 'warn' : ''}><dt>{k}</dt><dd>{v}<small> {u}</small>{sub && <em>{sub}</em>}</dd></div> }

function Fleet({ robots, frames, admin, pick, reload, say }: { robots: Robot[]; frames: Record<string, { d: Telemetry; at: number }>; admin: boolean; pick: (id: string) => void; reload: () => void; say: (m: string) => void }) {
  const [adding, setAdding] = useState(false), [file, setFile] = useState<Record<string, string> | null>(null)
  const create = async (e: FormEvent<HTMLFormElement>) => { e.preventDefault(); const f = new FormData(e.currentTarget); try { setFile(await api('/robots', 'POST', { name: f.get('name'), site: f.get('site'), size: f.get('size') })); setAdding(false); reload() } catch (x) { say((x as Error).message) } }
  const save = () => { const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([JSON.stringify(file, null, 1)], { type: 'application/json' })); a.download = `${file!.robot_id}.json`; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 1000) }
  return <section><div className="head"><h1>{t('fleet')}</h1>{admin && <button className="primary" onClick={() => setAdding(true)}>{t('add')}</button>}</div>
    {adding && <form className="panel inline" onSubmit={create}><label>{t('name')}<input name="name" required maxLength={60} autoFocus /></label><label>{t('site')}<input name="site" maxLength={80} /></label><label>{t('size')}<select name="size"><option value="mini">Mini, 43 cm</option><option value="junior">Junior, 85 cm</option><option value="human">Human, 1.7 m</option></select></label><button className="primary">{t('create')}</button><button type="button" onClick={() => setAdding(false)}>{t('close')}</button></form>}
    {file && <div className="panel"><h2>{t('setupfile')}</h2><p>{t('setuphint')}</p><div className="row"><button className="primary" onClick={save}>{t('download')}</button><button onClick={() => setFile(null)}>{t('close')}</button></div></div>}
    {!robots.length ? <p className="muted">{t('empty')}</p> : <div className="scroll"><table><thead><tr><th>{t('name')}</th><th>{t('size')}</th><th>{t('state')}</th><th className="n">{t('battery')}</th><th className="n">{t('hottest')}</th><th>{t('firmware')}</th><th className="n">{t('alerts')}</th></tr></thead><tbody>{robots.map(r => { const f = frames[r.id], on = f && Date.now() - f.at < 3000, d = f?.d ?? r.last; return <tr key={r.id}><td><button className="link" onClick={() => pick(r.id)}>{r.name}</button><small>{r.site}</small></td><td>{r.size}</td><td><span className={`dot ${on ? 'on' : ''}`}>{on && d ? t('t.' + d.state) : t('offline')}</span></td><td className="n">{d ? `${d.bat} %` : '–'}</td><td className="n">{d ? `${Math.max(...d.temp)} °C` : '–'}</td><td>{r.fw ?? '–'}</td><td className="n">{r.open_alerts || '–'}</td></tr> })}</tbody></table></div>}
  </section>
}
type Point = { t: string; bat: number | null; vbat: number | null; ibat: number | null; vx: number | null; temp_max: number | null; load_max: number | null }
function Detail({ robot, now }: { robot: Robot; now: Telemetry | null }) {
  const [h, setH] = useState<Point[]>([]), [ev, setEv] = useState<{ id: number; ts: string; type: string; detail: string }[]>([])
  useEffect(() => { const g = () => { api<Point[]>(`/robots/${robot.id}/telemetry?minutes=60`).then(setH).catch(() => {}); api<typeof ev>(`/events?robot=${robot.id}`).then(setEv).catch(() => {}) }; g(); const i = setInterval(g, 10000); return () => clearInterval(i) }, [robot.id])
  const s = (f: (p: Point) => number | null) => h.map(p => ({ t: p.t, v: f(p) }))
  return <section><div className="head"><h1>{robot.name}</h1><p className="muted">{robot.id}</p></div>
    <h2>{t('lasthour')}</h2><div className="charts"><Chart title={t('battery')} unit="%" max={100} data={s(p => p.bat)} /><Chart title={t('power')} unit="W" digits={1} data={s(p => p.vbat !== null && p.ibat !== null ? p.vbat * p.ibat : null)} /><Chart title={t('temp')} unit="°C" max={70} data={s(p => p.temp_max)} /><Chart title={t('load')} unit="%" max={100} data={s(p => p.load_max !== null ? p.load_max * 100 : null)} /></div>
    <div className="two"><div><h2>{JN.length} joints</h2><table className="tight"><thead><tr><th /><th className="n">°</th><th className="n">%</th><th className="n">°C</th></tr></thead><tbody>{JN.map((n, i) => <tr key={n}><td>{joint(n)}</td><td className="n">{now ? (now.q[i] * 57.3).toFixed(1) : '–'}</td><td className="n">{now ? Math.abs(now.load[i] * 100).toFixed(0) : '–'}</td><td className="n">{now?.temp[i] ?? '–'}</td></tr>)}</tbody></table></div>
      <div><h2>{t('events')}</h2><ul className="events">{ev.slice(0, 24).map(e => <li key={e.id}><time>{new Date(e.ts).toLocaleTimeString()}</time>{e.type === 'state' ? t('t.' + e.detail.split(':')[0]) : `${e.type}: ${e.detail}`}</li>)}</ul></div></div>
  </section>
}
function Motions({ robot, send, can, now }: { robot: Robot; send: (c: string, x?: object) => Promise<boolean>; can: boolean; now: Telemetry | null }) {
  const [m, setM] = useState<Motion[]>([]), sk = useSkills(robot.size), state = now?.state; useEffect(() => { api<Motion[]>('/motions').then(setM).catch(() => {}) }, [])
  const ok = can && state === 'stand', card = (k: string, name: string, note: string, go: () => void, on = ok) => <li key={k}><button disabled={!on} onClick={go}><b>{name}</b><span>{note}</span></button></li>, has = (k: string) => sk.skills.includes(k)
  const work = [has('getup') && card('getup', t('getup'), t('d.getup'), () => send('getup'), can && (state === 'fallen' || state === 'ready' && lying(now))), sk.tote && card('pick', t('k.pick'), t('d.pick'), () => send('pick', sk.tote), ok && !now?.hold), sk.tote && card('place', t('k.place'), t('d.place'), () => send('place', sk.tote), ok && !!now?.hold)]
  return <section><div className="head"><h1>{t('motions')}</h1><p className="muted">{state && t('t.' + state)}</p></div>
    {JUMPS.some(has) && <><h2>{t('athletic')}</h2><ul className="motions">{JUMPS.filter(has).map(k => card(k, t('k.' + k), t('d.' + k), () => send('jump', { name: k }), ok && !now?.hold))}</ul></>}
    {work.some(Boolean) && <><h2>{t('work')}</h2><ul className="motions">{work}</ul></>}
    <h2>{t('gestures')}</h2><ul className="motions">{m.map(x => card(x.name, x.labels[getLang()] ?? x.name, `${x.seconds.toFixed(1)} s`, () => send('gesture', { name: x.name }), ok && !now?.hold))}</ul></section>
}
function Alerts({ list, can, reload, say }: { list: Alert[]; can: boolean; reload: () => void; say: (m: string) => void }) {
  const row = (a: Alert) => <li key={a.id} className={a.closed ? 'done' : a.severity}><div><b>{alertName(a.code)}</b><p>{a.name}{a.detail && `, ${a.detail}`}</p></div><time>{new Date(a.opened).toLocaleString([], { dateStyle: 'short', timeStyle: 'short' })}</time>{a.closed ? <span className="muted">{t('closed')}</span> : a.acked_by ? <span className="muted">{t('acked')} {a.acked_by}</span> : <button disabled={!can} onClick={() => api(`/alerts/${a.id}/ack`, 'POST').then(reload).catch(e => say(e.message))}>{t('ack')}</button>}</li>
  const open = list.filter(a => !a.closed), old = list.filter(a => a.closed)
  return <section><div className="head"><h1>{t('alerts')}</h1></div>{open.length ? <ul className="alerts">{open.map(row)}</ul> : <p className="muted">{t('none_alert')}</p>}{old.length > 0 && <><h2>{t('closed')}</h2><ul className="alerts">{old.slice(0, 40).map(row)}</ul></>}</section>
}
function Maintenance({ health, now }: { health: Health[] | null; now: Telemetry | null }) {
  return <section><div className="head"><h1>{t('maintenance')}</h1></div>{!health ? <p className="muted">{t('nodata')}</p> : <ul className="health">{health.map((h, i) => <li key={h.joint} className={h.status}><span>{joint(h.joint)}</span><meter min={0} max={100} low={50} value={h.status === 'learning' ? 0 : h.health} /><b>{h.status === 'learning' ? '…' : `${h.health} %`}</b><span className="muted">{t(h.status)}{h.minutes_left ? `, ~${h.minutes_left} min` : ''}</span><span className="n muted">{now ? `${now.temp[i]} °C` : ''}</span></li>)}</ul>}</section>
}
type Fw = { id: number; target: string; size: string; version: string; bytes: number; sha256: string }
function Settings({ user, robots, say, relabel }: { user: User; robots: Robot[]; say: (m: string) => void; relabel: () => void }) {
  const [people, setPeople] = useState<(User & { id: number })[]>([]), [fw, setFw] = useState<Fw[]>([]), admin = user.role === 'admin'
  const load = useCallback(() => { api<Fw[]>('/firmware').then(setFw).catch(() => {}); if (admin) api<typeof people>('/users').then(setPeople).catch(() => {}) }, [admin]); useEffect(load, [load])
  const run = (p: Promise<unknown>, ok: string) => p.then(() => { say(ok); load() }).catch(e => say(e.message))
  return <section><div className="head"><h1>{t('settings')}</h1></div><h2>{t('language')}</h2><Langs relabel={relabel} />
    {user.role !== 'viewer' && <ul className="list">{robots.map(r => <AfterFall key={r.id} r={r} run={run} />)}</ul>}
    <h2>{t('firmware')}</h2>{admin && <form className="panel inline" onSubmit={e => { e.preventDefault(); const f = e.currentTarget; run(api('/firmware', 'POST', new FormData(f)).then(() => f.reset()), 'Firmware stored.') }}><label>File<input type="file" name="file" accept=".bin" required /></label><label>Processor<select name="target"><option value="stm32">STM32 motion</option><option value="esp32">ESP32 network</option></select></label><label>{t('size')}<select name="size"><option>mini</option><option>junior</option><option>human</option><option>any</option></select></label><label>{t('version')}<input name="version" pattern="\d+\.\d+\.\d+" placeholder="1.0.1" required size={7} /></label><button className="primary">{t('upload')}</button></form>}
    <ul className="list">{fw.map(f => <li key={f.id}><b>{f.target} {f.version}</b><span className="muted">{f.size}, {(f.bytes / 1024).toFixed(0)} KB</span>{admin && <form onSubmit={e => { e.preventDefault(); run(api('/firmware/deploy', 'POST', { robot: new FormData(e.currentTarget).get('robot'), firmware: f.id }), 'Update sent.') }}><select name="robot" aria-label="Robot">{robots.map(r => <option key={r.id} value={r.id}>{r.name}</option>)}</select><button>{t('install')}</button></form>}</li>)}</ul>
    {admin && <><h2>{t('people')}</h2><form className="panel inline" onSubmit={e => { e.preventDefault(); const f = e.currentTarget, d = Object.fromEntries(new FormData(f)); run(api('/users', 'POST', d).then(() => f.reset()), 'Account created.') }}><label>{t('email')}<input name="email" type="email" required autoComplete="off" /></label><label>{t('password')}<input name="password" type="password" minLength={10} required autoComplete="new-password" /></label><label>{t('role')}<select name="role"><option>viewer</option><option>operator</option><option>admin</option></select></label><button className="primary">{t('create')}</button></form><ul className="list">{people.map(p => <li key={p.id}><b>{p.email}</b><span className="muted">{p.role}</span>{p.email !== user.email && <button onClick={() => run(api(`/users/${p.id}`, 'DELETE'), 'Account removed.')}>{t('close')}</button>}</li>)}</ul></>}
  </section>
}
function AfterFall({ r, run }: { r: Robot; run: (p: Promise<unknown>, ok: string) => unknown }) {
  if (!useSkills(r.size).skills.includes('getup')) return null
  return <li><b>{r.name}</b><span className="muted">{t('afterfall')}</span><div className="row" style={{ marginLeft: 'auto' }}>{[1, 0].map(on => <button key={on} disabled={!r.online} onClick={() => run(api(`/robots/${r.id}/commands`, 'POST', { cmd: 'autoup', on }), `${r.name}: ${t(on ? 'upself' : 'upwait')}`)}>{t(on ? 'upself' : 'upwait')}</button>)}</div></li>
}
