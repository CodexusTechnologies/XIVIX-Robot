import { useState } from 'react'
import { t } from './i18n'
/** One quiet line per chart; hover or touch reads the exact value. */
export function Chart({ title, unit, data, max, digits = 0 }: { title: string; unit: string; data: { t: string; v: number | null }[]; max?: number; digits?: number }) {
  const [at, setAt] = useState<number | null>(null), W = 600, H = 120, pts = data.filter(d => d.v !== null) as { t: string; v: number }[]
  const hi = Math.max(max ?? 0, ...pts.map(p => p.v)) || 1, x = (i: number) => pts.length < 2 ? 0 : i / (pts.length - 1) * W, y = (v: number) => H - 4 - v / hi * (H - 10)
  const p = at !== null ? pts[at] : pts[pts.length - 1]
  return <figure className="chart">
    <figcaption><span>{title}</span><b>{p ? `${p.v.toFixed(digits)} ${unit}` : '–'}</b><time>{at !== null && p ? new Date(p.t).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' }) : ''}</time></figcaption>
    {pts.length < 2 ? <p className="muted">{t('charts_empty')}</p> :
      <svg viewBox={`0 0 ${W} ${H}`} preserveAspectRatio="none" onPointerMove={e => { const r = e.currentTarget.getBoundingClientRect(); setAt(Math.max(0, Math.min(pts.length - 1, Math.round((e.clientX - r.left) / r.width * (pts.length - 1))))) }} onPointerLeave={() => setAt(null)}>
        <line x1="0" x2={W} y1={H - 4} y2={H - 4} className="axis" /><path className="line" d={pts.map((q, i) => `${i ? 'L' : 'M'}${x(i).toFixed(1)} ${y(q.v).toFixed(1)}`).join('')} />
        {at !== null && p && <line x1={x(at)} x2={x(at)} y1="0" y2={H - 4} className="cursor" />}
      </svg>}
  </figure>
}
