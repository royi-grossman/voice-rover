// Draws what the robot knew at a given moment of the recorded run: its own map, plan, lidar, the
// places it has found and the people it tracks. The data (run/run.js, run/maps.png) come from the
// robot's own topics, see film/extract.py.

const COLOURS = {
  unknown: '#0c1018',
  floor: '#d6d9d3',
  plan: '#e8601c',
  driven: '#7f8aa3',
  robot: '#e8601c',
  scan: 'rgba(232, 96, 28, 0.55)',
  person: '#f2b90f',
  ink: '#16213a',
};
const PERSON_RADIUS = 0.3;
const TURNING = new Set(['driving', 'exploring', 'following', 'docking', 'undocking']);

/** Index of the last entry at or before t; entries start with their time. */
function lastBefore(entries, t, timeOf = (e) => e[0]) {
  let low = 0;
  let high = entries.length;
  while (low < high) {
    const middle = (low + high) >> 1;
    if (timeOf(entries[middle]) <= t) low = middle + 1;
    else high = middle;
  }
  return low - 1;
}

export class Replay {
  constructor(canvas, run, sheet) {
    this.canvas = canvas;
    this.context = canvas.getContext('2d');
    this.run = run;
    this.sheet = sheet;
  }

  /** The newest entry of one kind at time t, or null. */
  at(kind, t) {
    return this.run[kind][lastBefore(this.run[kind], t)] ?? null;
  }

  robotAt(t) {
    const { robot } = this.run;
    const i = Math.max(0, lastBefore(robot, t));
    const a = robot[i];
    const b = robot[Math.min(i + 1, robot.length - 1)];
    const k = b[0] > a[0] ? Math.min(1, Math.max(0, (t - a[0]) / (b[0] - a[0]))) : 0;
    const turn = Math.atan2(Math.sin(b[3] - a[3]), Math.cos(b[3] - a[3]));
    return [a[1] + (b[1] - a[1]) * k, a[2] + (b[2] - a[2]) * k, a[3] + turn * k];
  }

  areaAt(t) {
    const { map } = this.run;
    return map.area[lastBefore(map.times, t, (time) => time)] ?? 0;
  }

  draw(t) {
    const { canvas, context: c, run } = this;
    const { map } = run;
    const ratio = window.devicePixelRatio || 1;
    const width = Math.round(canvas.clientWidth * ratio);
    const height = Math.round(canvas.clientHeight * ratio);
    if (!width || !height) return;
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    const metres = [map.width * map.cell, map.height * map.cell];
    const scale = Math.min(width / metres[0], height / metres[1]);
    const left = (width - metres[0] * scale) / 2;
    const top = (height - metres[1] * scale) / 2;
    const X = (x) => left + (x - map.left) * scale;
    const Y = (y) => top + (metres[1] - (y - map.bottom)) * scale;
    const line = Math.max(1.5 * ratio, scale * 0.07);

    c.fillStyle = COLOURS.unknown;
    c.fillRect(0, 0, width, height);

    const n = lastBefore(map.times, t, (time) => time);
    if (n >= 0) {
      const column = n % map.columns;
      const row = Math.floor(n / map.columns);
      c.imageSmoothingEnabled = scale * map.cell < 1;
      c.drawImage(
        this.sheet,
        column * map.width, row * map.height, map.width, map.height,
        left, top, metres[0] * scale, metres[1] * scale,
      );
    }

    const [x, y, yaw] = this.robotAt(t);
    this.drawScan(t, X, Y, Math.max(1.5 * ratio, scale * 0.06));

    c.lineJoin = c.lineCap = 'round';
    c.strokeStyle = COLOURS.driven;
    c.lineWidth = line * 0.7;
    c.beginPath();
    for (const p of run.robot) {
      if (p[0] > t) break;
      c.lineTo(X(p[1]), Y(p[2]));
    }
    c.lineTo(X(x), Y(y));
    c.stroke();

    const plan = this.at('plans', t);
    const status = this.at('status', t);
    if (plan && status && TURNING.has(status[1])) {
      const points = this.aheadOf(plan[1], x, y);
      c.strokeStyle = COLOURS.plan;
      c.lineWidth = line;
      c.beginPath();
      c.moveTo(X(x), Y(y));
      for (const [px, py] of points) c.lineTo(X(px), Y(py));
      c.stroke();
    }

    this.drawPlaces(t, X, Y, scale, ratio, status?.[2]);
    this.drawPeople(t, X, Y, scale, ratio);
    this.drawRobot(X(x), Y(y), yaw, Math.max(scale * 0.42, 7 * ratio));
  }

  /** The rest of a plan from the point nearest to the robot on. */
  aheadOf(flat, x, y) {
    let nearest = 0;
    let best = Infinity;
    const points = [];
    for (let i = 0; i < flat.length; i += 2) {
      points.push([flat[i], flat[i + 1]]);
      const distance = Math.hypot(flat[i] - x, flat[i + 1] - y);
      if (distance < best) [best, nearest] = [distance, i / 2];
    }
    return points.slice(nearest + 1);
  }

  drawScan(t, X, Y, size) {
    const scan = this.at('scans', t);
    if (!scan || t - scan[0] > 1.5) return;
    const [x, y, yaw] = this.robotAt(scan[0]);
    const [first, step] = this.run.scan;
    this.context.fillStyle = COLOURS.scan;
    scan[1].forEach((range, i) => {
      if (!range) return;
      const angle = yaw + first + i * step;
      const r = range / 100;
      this.context.fillRect(
        X(x + r * Math.cos(angle)) - size / 2, Y(y + r * Math.sin(angle)) - size / 2, size, size,
      );
    });
  }

  drawPlaces(t, X, Y, scale, ratio, wanted) {
    const c = this.context;
    const places = this.at('places', t);
    if (!places) return;
    const text = Math.max(12 * ratio, scale * 0.6);
    c.font = `600 ${text}px "Barlow Condensed", sans-serif`;
    c.textAlign = 'center';
    c.textBaseline = 'middle';
    for (const [name, px, py, yaw, sign] of places[1]) {
      // A place with a sign is drawn where the sign is, any other where the robot stood.
      const sx = X(px + sign * Math.cos(yaw));
      const sy = Y(py + sign * Math.sin(yaw));
      const label = name.replace(/^area /i, '').toUpperCase();
      const short = name === 'charging station' ? 'CHG' : label;
      const half = Math.max(c.measureText(short).width / 2 + text * 0.35, text * 0.65);
      c.fillStyle = name.toLowerCase() === (wanted ?? '').toLowerCase() ? COLOURS.person : '#ffffff';
      c.strokeStyle = COLOURS.ink;
      c.lineWidth = 1.5 * ratio;
      c.beginPath();
      c.rect(sx - half, sy - text * 0.65, half * 2, text * 1.3);
      c.fill();
      c.stroke();
      c.fillStyle = COLOURS.ink;
      c.fillText(short, sx, sy + text * 0.05);
    }
  }

  drawPeople(t, X, Y, scale, ratio) {
    const c = this.context;
    const seen = this.at('people', t);
    if (!seen || t - seen[0] > 1) return;
    for (const [, px, py] of seen[1]) {
      c.fillStyle = COLOURS.person;
      c.strokeStyle = COLOURS.ink;
      c.lineWidth = 1.5 * ratio;
      c.beginPath();
      c.arc(X(px), Y(py), Math.max(scale * PERSON_RADIUS, 5 * ratio), 0, 2 * Math.PI);
      c.fill();
      c.stroke();
    }
  }

  drawRobot(px, py, yaw, size) {
    const c = this.context;
    c.save();
    c.translate(px, py);
    c.rotate(-yaw);
    c.fillStyle = COLOURS.robot;
    c.strokeStyle = '#ffffff';
    c.lineWidth = size * 0.16;
    c.lineJoin = 'round';
    c.beginPath();
    c.moveTo(size, 0);
    c.lineTo(-size * 0.75, size * 0.7);
    c.lineTo(-size * 0.4, 0);
    c.lineTo(-size * 0.75, -size * 0.7);
    c.closePath();
    c.stroke();
    c.fill();
    c.restore();
  }
}
