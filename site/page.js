// The film and the robot's own map run on the same clock: the film's.

const film = document.getElementById('film');
const talk = document.getElementById('talk');
const seek = document.getElementById('seek');
const clock = document.getElementById('clock');
const play = document.getElementById('play');
const { RUN: run, REPORT: report } = window;
const still = window.matchMedia('(prefers-reduced-motion: reduce)').matches;
const SPOKEN = { heard: 'You', robot: 'Robot' };
const TALK_SHOWN = 2.5; // seconds of the film a sentence stays bright

const minutes = (t) => `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, '0')}`;

const sheet = new Image();
sheet.src = 'run/maps.png';
const replay = new Replay(document.getElementById('known'), run, sheet);

/** Everything beside the film at t simulated seconds. */
function show(t) {
  replay.draw(t);
  document.getElementById('area').textContent = `${replay.areaAt(t)} m²`;
  const line = run.talk.findLast(([at]) => at <= t);
  const old = line && t - line[0] > TALK_SHOWN * run.speed;
  talk.className = line ? `talk ${line[1]}${old ? ' old' : ''}` : 'talk';
  talk.textContent = line ? line[2] : '';
  if (line) talk.dataset.who = SPOKEN[line[1]];
  seek.value = t;
  clock.textContent = minutes(t);
}
window.showAt = show; // for film/capture.mjs

let shown = -1;
function follow() {
  if (film.currentTime !== shown && !document.hidden) {
    shown = film.currentTime;
    show(Math.min(shown * run.speed, run.seconds));
  }
  requestAnimationFrame(follow);
}

function buildMarks() {
  seek.max = run.seconds;
  for (const [at, label] of run.marks) {
    const mark = document.createElement('button');
    mark.type = 'button';
    mark.textContent = label;
    mark.style.setProperty('--at', at / run.seconds);
    mark.addEventListener('click', () => (film.currentTime = at / run.speed));
    document.getElementById('marks').append(mark);
  }
}

function row(body, cells) {
  const line = body.insertRow();
  for (const cell of cells) line.insertCell().textContent = cell;
  return line;
}

function buildTables() {
  const heard = document.querySelector('#heard tbody');
  for (const u of report.voice.utterances) {
    row(heard, [u.said, u.heard.replace('<stop keyword>', 'the stop word') || 'nothing']).className = u.understood ? '' : 'wrong';
  }
  const steps = document.querySelector('#steps tbody');
  for (const s of report.steps) {
    const reaction = s.reaction_s ?? s.pause_reaction_s;
    const result = s.ok ? 'done' : `failed${s.why ? `: ${s.why}` : ''}`;
    row(steps, [
      s.step[0].toUpperCase() + s.step.slice(1),
      reaction == null ? result : `${result}, stood still after ${reaction.toFixed(1)} s`,
      s.error_m == null ? '' : `${s.error_m.toFixed(2)} m`,
      `${s.driven_m.toFixed(0)} m`,
      s.min_clearance_m == null ? '' : `${s.min_clearance_m.toFixed(2)} m`,
    ]).className = s.ok ? '' : 'wrong';
  }
}

function buildNotes() {
  const passed = `${report.steps_passed} of ${report.steps_total}`;
  const contacts = report.collisions.length || 'no';
  document.getElementById('honest').textContent =
    `One real run in the simulator, shown at ${run.speed} times its speed and without cuts. The film on ` +
    'the left was rendered afterwards from the recorded positions. The map on the right is what the ' +
    'robot itself published at that moment.';
  document.getElementById('verdict').textContent =
    `The run at the top of this page, judged by a program that knows the true positions: ${passed} steps ` +
    `done, ${report.driven_m.toFixed(0)} m driven, ${contacts} contact with anything. ` +
    'This is the second of two recorded runs. In the first, 5 of 6 steps were done: “go to area A” was ' +
    'misheard three times, so the robot asked and stayed where it was. After that the speech recogniser was ' +
    'improved, and the same scenario was run once more.';
}

film.addEventListener('play', () => (play.textContent = 'Pause'));
film.addEventListener('pause', () => (play.textContent = 'Play'));
play.addEventListener('click', () => (film.paused ? film.play() : film.pause()));
seek.addEventListener('input', () => (film.currentTime = seek.value / run.speed));

document.getElementById('speed').textContent = `${run.speed} times real speed`;
buildMarks();
buildTables();
buildNotes();
sheet.decode().then(() => document.fonts.ready).then(follow);

// Films play only while they are on the screen, and not at all for people who want no motion.
if (still) {
  for (const clip of document.querySelectorAll('video[data-auto]')) clip.controls = true;
} else {
  const watcher = new IntersectionObserver(
    (entries) => {
      for (const { target, isIntersecting } of entries) {
        if (isIntersecting) target.play().catch(() => {});
        else target.pause();
      }
    },
    { threshold: 0.35 },
  );
  for (const clip of document.querySelectorAll('video')) watcher.observe(clip);
}
