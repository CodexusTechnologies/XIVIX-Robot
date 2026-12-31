export type Telemetry = { ts: number; state: string; faults: number; bat: number; vbat: number; ibat: number; rpy: number[]; foot: number[]; vx: number; alt?: number; hold?: number; steps: number; rssi: number; q: number[]; load: number[]; temp: number[] }
export type Skills = { skills: string[]; run_vmax: number; run_speed?: number; tote?: { width: number; height: number } }
export type Health = { joint: string; health: number; status: 'learning' | 'ok' | 'wear' | 'replace'; score: number; minutes_left: number | null }
export type Robot = { id: string; name: string; size: 'mini' | 'junior' | 'human'; edition: string; site: string; online: boolean; last_seen: string | null; fw: string | null; last: Telemetry | null; health: Health[] | null; open_alerts?: number }
export type Alert = { id: number; robot: string; name: string; code: string; severity: string; detail: string; opened: string; closed: string | null; acked_by: string | null }
export type Motion = { name: string; category: string; seconds: number; labels: Record<string, string> }
export type User = { email: string; role: 'admin' | 'operator' | 'viewer' }
const B = '/api/v1'
let token = ''
try { token = sessionStorage.getItem('xivix-token') ?? '' } catch { /* memory only */ }
export const hasToken = () => !!token
export const setToken = (v: string) => { token = v; try { if (v) sessionStorage.setItem('xivix-token', v); else sessionStorage.removeItem('xivix-token') } catch { /* memory only */ } }
export let onSignedOut = () => {}
export const whenSignedOut = (f: () => void) => { onSignedOut = f }
export async function api<R>(path: string, method = 'GET', body?: unknown): Promise<R> {
  const form = body instanceof FormData
  const r = await fetch(B + path, { method, headers: { ...(token ? { Authorization: `Bearer ${token}` } : {}), ...(body && !form ? { 'Content-Type': 'application/json' } : {}) }, body: form ? body : body ? JSON.stringify(body) : undefined })
  if (r.status === 401 && path !== '/auth/login') { setToken(''); onSignedOut() }
  if (!r.ok) { let m = r.status >= 500 ? 'The server does not answer. Try again in a moment.' : `Request failed (${r.status}).`; try { const d = (await r.json()).detail; m = typeof d === 'string' ? d : d?.[0]?.msg ?? m } catch { /* keep */ } throw new Error(m) }
  return r.status === 204 ? (undefined as R) : r.json()
}
export type LiveMessage = { kind: string; robot?: string; data?: Telemetry; health?: Health[]; online?: boolean; received?: number; code?: string; severity?: string }
export function live(on: (m: LiveMessage) => void, status: (up: boolean) => void) {
  let ws: WebSocket | undefined, dead = false, wait = 500
  const open = () => {
    ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}${B}/live`)
    ws.onopen = () => ws!.send(JSON.stringify({ token }))
    ws.onmessage = e => { const m = JSON.parse(e.data); if (m.kind === 'ready') { wait = 500; status(true) } else on(m) }
    ws.onclose = () => { status(false); if (!dead && token) setTimeout(open, wait = Math.min(wait * 2, 10000)) }
  }
  open()
  return () => { dead = true; ws?.close() }
}
