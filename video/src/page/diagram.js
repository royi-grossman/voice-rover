// How it works: boxes appear along the path a command takes. p is seconds into the shot.
const W = 320;
const H = 132;
const NODES = {
  voice: [96, 240, 'Your voice', 'push to talk', 'amber', 0.3],
  stt: [448, 240, 'Speech to text', 'Silero VAD · Parakeet', 'amber', 0.9],
  intent: [800, 240, 'Intent', 'Python parser', 'accent', 1.5],
  mission: [1152, 240, 'Mission', 'Python', 'accent', 2.1],
  nav: [1504, 240, 'Nav2', 'plans and avoids', 'accent', 2.7],
  drive: [1504, 510, 'Robot', 'Gazebo Harmonic', 'amber', 3.1],
  sensors: [96, 510, 'Sensors', 'lidar · IMU · wheels', 'violet', 3.6],
  slam: [448, 510, 'SLAM + EKF', 'slam_toolbox: the map', 'violet', 4.2],
  explore: [800, 510, 'Explorer', 'frontiers · C++', 'violet', 4.8],
  camera: [1152, 750, 'Depth camera', 'RGB and depth', 'violet', 5.4],
  places: [1152, 510, 'Places', 'AprilTag signs · C++', 'violet', 6.0],
  arm: [1504, 750, 'Arm', 'MoveIt 2 · gripper', 'amber', 6.3],
};
const EDGES = [
  ['voice', 'stt'], ['stt', 'intent'], ['intent', 'mission'], ['mission', 'nav'],
  ['nav', 'drive'], ['sensors', 'slam'], ['slam', 'explore'], ['mission', 'explore'],
  ['camera', 'places'], ['places', 'mission'], ['camera', 'arm'], ['mission', 'arm'],
];

const clamp = (v) => Math.max(0, Math.min(1, v));
const ease = (v) => 1 - (1 - clamp(v)) ** 3;

function route(a, b) {
  const [ax, ay] = NODES[a];
  const [bx, by] = NODES[b];
  if (ay === by) return `M${ax + W} ${ay + H / 2}H${bx - 8}`;
  if (b === 'arm' && a === 'mission') {
    // Between the columns, past the robot.
    return `M${ax + 270} ${ay + H}V424Q${ax + 270} 440 ${ax + 286} 440H1472Q1488 440 1488 456V680Q1488 696 1504 696H${bx + W / 2 - 16}Q${bx + W / 2} 696 ${bx + W / 2} 712V${by - 8}`;
  }
  if (a === 'mission') {
    // Down and across to the explorer.
    return `M${ax + 80} ${ay + H}V424Q${ax + 80} 440 ${ax + 64} 440H${bx + W / 2 + 16}Q${bx + W / 2} 440 ${bx + W / 2} 456V${by - 8}`;
  }
  const x = a === 'places' ? ax + 220 : ax + W / 2;
  return by > ay ? `M${x} ${ay + H}V${by - 8}` : `M${x} ${ay}V${by + H + 8}`;
}

export function diagram(p) {
  const edges = EDGES.map(([a, b]) => {
    const start = Math.max(NODES[a][5], NODES[b][5]) - 0.25;
    const k = ease((p - start) / 0.6);
    if (!k) return '';
    const d = route(a, b);
    const flow = p > 6.8 ? `<path d="${d}" pathLength="1000" fill="none" stroke="var(--accent)" stroke-width="5" stroke-linecap="round" stroke-dasharray="26 1000" stroke-dashoffset="${-(((p - 6.8) * 520) % 1026) + 26}"/>` : '';
    return `<path d="${d}" pathLength="1" fill="none" stroke="#56677a" stroke-width="3" stroke-dasharray="1" stroke-dashoffset="${1 - k}" ${k > 0.98 ? 'marker-end="url(#head)"' : ''}/>${k > 0.98 ? flow : ''}`;
  }).join('');
  const nodes = Object.values(NODES).map(([x, y, name, sub, colour, at]) => {
    const k = ease((p - at) / 0.5);
    return `<g opacity="${k}" transform="translate(${x} ${y + (1 - k) * 18})">
      <rect width="${W}" height="${H}" rx="14" fill="var(--panel)" stroke="var(--line-strong)" stroke-width="1.5"/>
      <rect x="22" y="24" width="44" height="6" rx="3" fill="var(--${colour})"/>
      <text x="22" y="76" font-size="36" font-weight="680">${name}</text>
      <text x="22" y="111" font-size="23" style="fill:#b4c0cc">${sub}</text></g>`;
  }).join('');
  const foot = ease((p - 6.4) / 0.6);
  return `<svg viewBox="0 0 1920 1080"><defs><marker id="head" viewBox="0 0 10 10" refX="3" refY="5" markerWidth="12" markerHeight="12" markerUnits="userSpaceOnUse" orient="auto"><path d="M0 0L10 5L0 10Z" fill="#8b9db1"/></marker></defs>${edges}${nodes}
    <g opacity="${foot}"><text x="96" y="946" font-size="34" font-weight="600">ROS 2 Jazzy</text>
    <text x="96" y="994" font-size="28" style="fill:var(--muted)">Spoken replies: Piper · Everything runs offline</text></g></svg>`;
}
