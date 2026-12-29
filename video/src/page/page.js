// The compositor: draws one frame of the film from a plain description. No clocks, no CSS
// animation, so a frame depends only on its description.
import { diagram } from './diagram.js';

const esc = (s) => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/"/g, '&quot;');
const box = (r) => `left:${r.x}px;top:${r.y}px;width:${r.w}px;height:${r.h}px`;
const clamp = (v) => Math.max(0, Math.min(1, v));

function pane(p, full) {
  const marks = (p.boxes ?? [])
    .map((b) => {
      const xs = b.corners.map((c) => c[0]);
      const ys = b.corners.map((c) => c[1]);
      const x = Math.min(...xs);
      const y = Math.min(...ys);
      return `<polygon points="${b.corners.map((c) => c.join(',')).join(' ')}" fill="rgb(61 214 198 / 0.16)" stroke="#3dd6c6" stroke-width="3"/>
        <rect x="${x - 2}" y="${y - 30}" width="128" height="26" rx="4" fill="#3dd6c6"/>
        <text x="${x + 5}" y="${y - 11}" font-family="Inter Variable" font-weight="700" font-size="18" fill="#0a0e13">sign: area ${esc(b.label)}</text>`;
    })
    .join('');
  const zoom = p.zoom ? `style="transform:scale(${p.zoom})"` : '';
  const overlay = marks
    ? `<svg viewBox="0 0 ${p.size[0]} ${p.size[1]}" preserveAspectRatio="xMidYMid slice">${marks}</svg>`
    : '';
  const tag = p.tag ? `<div class="tag ${p.kind}${p.kind === 'console' ? ' floating' : ''}">${esc(p.tag)}</div>` : '';
  return `<div class="pane ${full ? '' : 'card'}" style="${box(p.rect)}"><img src="${p.src}" ${zoom}/>${overlay}${tag}</div>`;
}

function graphic(g) {
  const k = clamp(g.p / 0.5);
  if (g.type === 'diagram') {
    return `<div class="graphic"><div class="heading">How it works</div>${diagram(g.p)}</div>`;
  }
  if (g.type === 'results') {
    const cards = g.cards
      .map((c, i) => {
        const a = clamp((g.p - 0.25 - i * 0.35) / 0.5);
        return `<div class="result" style="opacity:${a};transform:translateY(${(1 - a) * 24}px)"><b>${esc(c.value)}</b><span>${esc(c.label)}</span></div>`;
      })
      .join('');
    return `<div class="graphic"><div class="heading">${esc(g.heading)}</div><div class="results">${cards}</div>
      <div class="source">Every number comes from a result file in the repository.</div></div>`;
  }
  const c = g.card;
  return `<div class="graphic"><div class="end" style="opacity:${k}"><h1>${esc(c.title)}</h1><h2>${esc(c.author)}</h2>
    <p>${esc(c.url)}</p><small>${esc(c.note)}</small></div></div>`;
}

window.draw = async (s) => {
  let html = s.panes.map((p) => pane(p, s.layout !== 'split')).join('');
  if (s.graphic) html += graphic(s.graphic);
  if (s.heading) html += `<div class="heading">${esc(s.heading)}</div>`;
  for (const l of s.labels ?? []) {
    html += `<div class="label" style="opacity:${l.a};transform:translateX(${(l.a - 1) * 24}px)"><b>${esc(l.text)}</b><span>${esc(l.detail ?? '')}</span></div>`;
  }
  if (s.chip) {
    html += `<div class="chip" style="opacity:${s.chip.a}"><b>${esc(s.chip.value)}</b><span>${esc(s.chip.text)}</span></div>`;
  }
  if (s.title) {
    html += `<div class="title" style="opacity:${s.title.a}"><h1>${esc(s.title.text)}</h1><p>${esc(s.title.note ?? '')}</p></div>`;
  }
  if (s.badge) {
    html += `<div class="badge"><b>${esc(s.badge)}×</b><span>speed</span></div>`;
  }
  if (s.caption) {
    html += `<div class="caption" style="opacity:${s.caption.a}"><div class="${s.caption.who}"><em>${s.caption.who}</em>${esc(s.caption.text)}</div></div>`;
  }
  if (s.fade > 0) html += `<div class="fade" style="opacity:${s.fade}"></div>`;
  if (s.watermark) {
    html += `<div class="watermark"><div>PLACEHOLDER</div><span>PLACEHOLDER · synthetic data · not a recorded run</span></div>`;
  }
  const stage = document.getElementById('stage');
  stage.dataset.layout = s.layout;
  stage.innerHTML = html;
  await Promise.all([...stage.querySelectorAll('img')].map((i) => i.decode()));
  await document.fonts.ready;
};
