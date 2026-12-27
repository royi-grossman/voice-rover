import { quaternionFromYaw, compose, invert, normalizeAngle, type Pose2 } from '../model/tf';
import { emptyHeader } from '../model/session';
import type { ConnectionStatus, Transport } from '../ros/transport';
import {
  Action,
  MissionState,
  PlaceSource,
  PowerSupply,
  type Place,
  type TopicMap,
  type TopicName,
  type TransformStamped,
} from '../ros/types';
import { parseIntent } from './intent';
import { pathLength, planPath, type Waypoint } from './planner';
import { castRay, HOME, peopleAt, RESOLUTION, SIGNS, TOUR, WORLD } from './world';

const WIDTH = Math.round((WORLD.maxX - WORLD.minX) / RESOLUTION);
const HEIGHT = Math.round((WORLD.maxY - WORLD.minY) / RESOLUTION);
const STEP = 0.05;
const SPEED = 0.85;
const LIDAR_OFFSET = 0.1;
const LIDAR_RANGE = 8;
const SIGN_RANGE = 3.2;
const STATION = 'charging station';
/** Battery drain per second and charge per second at the station; fast, for a demo. */
const DRAIN = 1 / 3600;
const CHARGE = 1 / 60;
const PERSON_RANGE = 8;
/** Half the camera's field of view. */
const CAMERA_HALF = 0.96;
/** How close it follows, and for how long it waits for a person out of view. */
const FOLLOW_AT = 1.4;
const FOLLOW_WAIT = 4;
const MAP_ODOM: Pose2 = { x: 0.14, y: -0.09, yaw: 0.015 };
/** Phrases the fake speech recogniser cycles through. */
const PHRASES = ['go to area A', 'explore', 'go to area C', 'where are you', 'return home'];

export interface FrameSource {
  render(pose: Pose2, time: number): string;
}

export interface MockOptions {
  camera?: FrameSource;
  /** Seconds of exploring simulated before the console first shows anything. */
  prewarm?: number;
  /** Drive the simulation from a timer. Tests call `tick` themselves. */
  realtime?: boolean;
}

interface Goal {
  place: string;
  path: Waypoint[];
  /** Ends on the charger. */
  charge?: boolean;
}

/** A self-contained simulation speaking the same topics as the robot. No ROS involved. */
export class MockTransport implements Transport {
  private readonly handlers = new Map<TopicName, ((msg: never) => void)[]>();
  private readonly statusListeners: ((status: ConnectionStatus) => void)[] = [];
  private readonly cells = new Int8Array(WIDTH * HEIGHT).fill(-1);
  private readonly places: Place[] = [];
  private readonly queue: { at: number; run: () => void }[] = [];
  private readonly camera: FrameSource | undefined;
  private timer: ReturnType<typeof setInterval> | undefined;
  private ticks = 0;
  private time = 0;
  private pose: Pose2 = { ...HOME };
  private state: number = MissionState.IDLE;
  private resumeState: number = MissionState.IDLE;
  private goal: Goal | null = null;
  private exploring = false;
  private tourIndex = 0;
  private seeking = '';
  /** Stops after the current one; on a patrol each goes to the back once visited. */
  private ahead: string[] = [];
  private patrol = false;
  private person = 0;
  private lastSeen = 0;
  private detail = 'Ready';
  private battery = 0.86;
  private docked = false;
  private heardSamples = 0;
  private phrase = 0;
  private open = false;
  private booted = false;

  constructor(private readonly options: MockOptions = {}) {
    this.camera = options.camera;
  }

  subscribe<T extends TopicName>(topic: T, handler: (msg: TopicMap[T]) => void): () => void {
    this.handlers.set(topic, [...(this.handlers.get(topic) ?? []), handler]);
    return () => {
      const left = (this.handlers.get(topic) ?? []).filter((other) => other !== handler);
      this.handlers.set(topic, left);
    };
  }

  onStatus(listener: (status: ConnectionStatus) => void): void {
    this.statusListeners.push(listener);
  }

  connect(): void {
    this.open = true;
    for (const listener of this.statusListeners) listener({ state: 'open', attempts: 0 });
    if (!this.booted) this.boot();
    if (this.options.realtime !== false) {
      this.timer = setInterval(() => {
        this.tick();
      }, STEP * 1000);
    }
  }

  private boot(): void {
    this.booted = true;
    this.emit('/tf_static', {
      transforms: [transform('base_footprint', 'lidar_link', { x: LIDAR_OFFSET, y: 0, yaw: 0 })],
    });
    this.discover({ name: STATION, ...HOME }, PlaceSource.START);
    this.publishMap();
    this.status();
    const prewarm = this.options.prewarm ?? 0;
    if (prewarm > 0) {
      this.hear('explore the warehouse');
      this.advance(prewarm);
    }
  }

  close(): void {
    this.open = false;
    clearInterval(this.timer);
  }

  publish<T extends TopicName>(topic: T, msg: TopicMap[T]): boolean {
    if (!this.open) return false;
    if (topic === '/voice/text_in') {
      this.hear((msg as TopicMap['/voice/text_in']).data);
    } else if (topic === '/voice/command') {
      const command = msg as TopicMap['/voice/command'];
      this.emit('/voice/command', command);
      this.act(command.action, command.place, command.stops);
    } else if (topic === '/voice/audio_in') {
      this.listen(msg as TopicMap['/voice/audio_in']);
    }
    return true;
  }

  /** Runs the simulation for `seconds` of simulated time. */
  advance(seconds: number): void {
    for (let i = Math.round(seconds / STEP); i > 0; i--) this.tick(false);
  }

  /** One 50 ms step. */
  tick(render = true): void {
    this.ticks++;
    this.time += STEP;
    while (this.queue[0] && this.queue[0].at <= this.time) this.queue.shift()!.run();
    this.drive();
    this.publishTf();
    if (this.ticks % 2 === 0) this.publishScan();
    if (this.ticks % 4 === 0) this.watchPeople();
    if (this.ticks % 6 === 0) this.reveal();
    if (this.ticks % 10 === 0) {
      this.lookForSigns();
      if (this.goal || this.person) this.status();
      this.publishBattery(10 * STEP);
    }
    if (this.ticks % 20 === 0) this.publishMap();
    if (render && this.camera && this.ticks % 2 === 0) {
      this.emit('/camera/image_raw/compressed', {
        header: emptyHeader(),
        format: 'jpeg',
        data: this.camera.render(compose(this.pose, { x: LIDAR_OFFSET, y: 0, yaw: 0 }), this.time),
      });
    }
  }

  private emit<T extends TopicName>(topic: T, msg: TopicMap[T]): void {
    for (const handler of this.handlers.get(topic) ?? []) handler(msg as never);
  }

  private later(seconds: number, run: () => void): void {
    this.queue.push({ at: this.time + seconds, run });
    this.queue.sort((a, b) => a.at - b.at);
  }

  private say(text: string): void {
    this.emit('/voice/say', { data: text });
    this.emit('/voice/audio_out', {
      header: emptyHeader(),
      sample_rate: 22050,
      last: true,
      samples: chime(22050),
    });
  }

  private listen(chunk: TopicMap['/voice/audio_in']): void {
    this.heardSamples += chunk.samples.length;
    if (!chunk.last) return;
    const seconds = this.heardSamples / chunk.sample_rate;
    this.heardSamples = 0;
    if (seconds < 0.3) {
      this.later(0.3, () => {
        this.say('I did not catch that. Hold the button while you speak.');
      });
      return;
    }
    const phrase = PHRASES[this.phrase++ % PHRASES.length]!;
    this.later(0.6, () => {
      this.hear(phrase);
    });
  }

  private hear(text: string): void {
    const intent = parseIntent(text);
    this.emit('/voice/transcript', { data: text });
    this.emit('/voice/command', { header: emptyHeader(), transcript: text, ...intent });
    // Stop acts at once; everything else takes a moment, like the real pipeline.
    if (intent.action === Action.STOP) this.act(intent.action, intent.place);
    else {
      this.later(0.35, () => {
        this.act(intent.action, intent.place, intent.stops);
      });
    }
  }

  private act(action: number, place: string, stops: string[] = []): void {
    // A new destination ends following; asking something or pausing does not.
    const goes: number[] = [
      Action.GO_TO,
      Action.EXPLORE,
      Action.RETURN_HOME,
      Action.PATROL,
      Action.CHARGE,
    ];
    if (goes.includes(action)) this.person = 0;
    switch (action) {
      case Action.STOP:
        this.queue.length = 0;
        this.halt(MissionState.IDLE, 'Stopped by operator');
        this.say('Stopping.');
        break;
      case Action.PAUSE:
        if (!this.moving()) {
          this.say('There is nothing to pause.');
          return;
        }
        this.resumeState = this.state;
        this.state = MissionState.PAUSED;
        this.detail = 'Paused by operator';
        this.status();
        this.say('Pausing.');
        break;
      case Action.RESUME:
        if (this.state !== MissionState.PAUSED) {
          this.say('I am not paused.');
          return;
        }
        this.state = this.resumeState;
        this.detail = 'Resumed';
        this.status();
        this.say('Carrying on.');
        break;
      case Action.FOLLOW:
        this.follow();
        break;
      case Action.EXPLORE:
        this.seeking = '';
        this.ahead = [];
        this.explore();
        this.say('Starting to explore.');
        break;
      case Action.GO_TO:
        this.tour(stops.length > 0 ? stops : [place], false);
        break;
      case Action.PATROL:
        this.tour(stops.length > 0 ? stops : this.knownAreas(), true);
        break;
      case Action.CHARGE:
        if (this.docked) {
          this.say("I'm already on the charger.");
          return;
        }
        this.ahead = [];
        this.exploring = false;
        this.navigate(STATION, HOME, true);
        this.say('Going to charge.');
        break;
      case Action.RETURN_HOME:
        this.ahead = [];
        this.goTo('home');
        break;
      case Action.REMEMBER:
        this.discover({ name: place, ...this.pose }, PlaceSource.VOICE);
        this.say(`I will remember this as ${place}.`);
        break;
      case Action.STATUS:
        this.say(this.describe());
        break;
      case Action.LIST_PLACES:
        this.say(`I know ${this.places.map((p) => p.name).join(', ')}.`);
        break;
      default:
        this.say(
          stops.includes('charge')
            ? "I can't put charging and other orders in one trip. One at a time, please."
            : 'Sorry, could you say that again?',
        );
    }
  }

  private describe(): string {
    if (this.state === MissionState.EXPLORING) return 'I am exploring the warehouse.';
    if (this.goal && this.state === MissionState.NAVIGATING) {
      return `I am on my way to ${this.goal.place}.`;
    }
    if (this.state === MissionState.FOLLOWING) return 'I am following a person.';
    if (this.state === MissionState.PAUSED) return 'I am paused.';
    if (this.state === MissionState.DOCKING) return 'I am on my way to the charger.';
    if (this.docked) return 'I am charging.';
    return 'I am waiting for a command.';
  }

  private knownAreas(): string[] {
    return this.places
      .map((p) => p.name)
      .filter((name) => name.startsWith('area '))
      .sort();
  }

  private tour(stops: string[], patrol: boolean): void {
    if (patrol && new Set(stops).size < 2) {
      this.say('I need at least two places to patrol.');
      return;
    }
    const known = [...this.places, ...SIGNS, { name: 'home' }].map((p) => p.name.toLowerCase());
    const unknown = stops.find((name) => !known.includes(name.toLowerCase()));
    if (stops.length > 1 && unknown !== undefined) {
      this.say(`I do not know a place called ${unknown}.`);
      return;
    }
    this.ahead = stops.slice(1);
    this.patrol = patrol;
    this.goTo(stops[0]!);
  }

  private goTo(name: string): void {
    if (name === 'home') {
      this.exploring = false;
      this.navigate('home', HOME);
      this.say('Returning home.');
      return;
    }
    const place = this.places.find((p) => p.name.toLowerCase() === name.toLowerCase());
    if (place) {
      this.exploring = false;
      this.navigate(place.name, place.pose.position);
      this.say(`Going to ${place.name}.`);
      return;
    }
    const sign = SIGNS.find((s) => s.name.toLowerCase() === name.toLowerCase());
    if (!sign) {
      this.halt(MissionState.FAILED, `No sign or saved place called ${name}`);
      this.say(`I do not know a place called ${name}.`);
      return;
    }
    this.seeking = sign.name;
    this.explore();
    this.say(`I have not seen ${sign.name} yet. Exploring until I find it.`);
  }

  /** The people the camera sees, with the ids the tracker would give them. */
  private peopleInView() {
    const before = peopleAt(this.time - STEP);
    return peopleAt(this.time).flatMap(({ x, y, r }, i) => {
      const bearing = Math.atan2(y - this.pose.y, x - this.pose.x);
      const distance = Math.hypot(x - this.pose.x, y - this.pose.y);
      const hidden = castRay(this.pose.x, this.pose.y, bearing, distance - r) !== Infinity;
      const outside = Math.abs(normalizeAngle(bearing - this.pose.yaw)) > CAMERA_HALF;
      if (hidden || outside || distance > PERSON_RANGE) return [];
      const vx = (x - before[i]!.x) / STEP;
      const vy = (y - before[i]!.y) / STEP;
      return [{ id: i + 1, x, y, vx, vy, distance }];
    });
  }

  private follow(): void {
    const [person] = this.peopleInView().sort((a, b) => a.distance - b.distance);
    if (!person) {
      this.say("I don't see anybody in front of me.");
      return;
    }
    this.halt(MissionState.FOLLOWING, 'following the person');
    this.person = person.id;
    this.lastSeen = this.time;
    this.status();
    this.say(`Following the person ahead, ${person.distance.toFixed(0)} metres away.`);
  }

  private watchPeople(): void {
    const people = this.peopleInView();
    this.emit('/people/tracks', {
      header: { ...emptyHeader(), frame_id: 'map' },
      people: people.map(({ id, x, y, vx, vy }) => ({
        id,
        pose: { pose: { position: { x, y, z: 0 }, orientation: quaternionFromYaw(0) } },
        twist: { twist: { linear: { x: vx, y: vy, z: 0 } } },
        confidence: 0.8,
        unseen: 0,
      })),
    });
    if (this.state !== MissionState.FOLLOWING) return;
    const person = people.find((p) => p.id === this.person);
    if (person) {
      this.lastSeen = this.time;
      const path = person.distance > FOLLOW_AT ? planPath(this.pose, person) : null;
      this.goal = path && { place: '', path: path.slice(1) };
    } else if (this.time - this.lastSeen > FOLLOW_WAIT) {
      this.halt(MissionState.FAILED, 'lost the person');
      this.say("I can't find the person any more.");
    }
  }

  private moving(): boolean {
    const states: number[] = [
      MissionState.NAVIGATING,
      MissionState.EXPLORING,
      MissionState.DOCKING,
      MissionState.FOLLOWING,
    ];
    return states.includes(this.state);
  }

  private navigate(place: string, to: Waypoint, charge = false): void {
    const path = planPath(this.pose, to);
    if (!path) {
      this.halt(MissionState.FAILED, `No path to ${place}`);
      return;
    }
    this.goal = { place, path: path.slice(1), charge };
    this.state = charge ? MissionState.DOCKING : MissionState.NAVIGATING;
    this.detail = 'Following the planned path';
    this.status();
    this.publishPlan();
  }

  private explore(): void {
    this.exploring = true;
    this.state = MissionState.EXPLORING;
    this.detail = this.seeking ? `Looking for ${this.seeking}` : 'Mapping unknown space';
    this.nextFrontier();
  }

  private nextFrontier(): void {
    const target = TOUR[this.tourIndex % TOUR.length]!;
    const path = planPath(this.pose, target) ?? [this.pose, target];
    this.goal = { place: this.seeking, path: path.slice(1) };
    this.status();
    this.publishPlan();
  }

  private halt(state: number, detail: string): void {
    this.goal = null;
    this.person = 0;
    this.exploring = false;
    this.seeking = '';
    this.ahead = [];
    this.state = state;
    this.detail = detail;
    this.status();
  }

  private drive(): void {
    const { goal } = this;
    if (!goal || !this.moving()) return;
    this.docked = false;
    const next = goal.path[0];
    if (!next) {
      this.arrive(goal);
      return;
    }
    const dx = next.x - this.pose.x;
    const dy = next.y - this.pose.y;
    const distance = Math.hypot(dx, dy);
    if (distance < 0.06) {
      goal.path.shift();
      return;
    }
    const error = normalizeAngle(Math.atan2(dy, dx) - this.pose.yaw);
    const turn = Math.sign(error) * Math.min(Math.abs(error), 2.6 * STEP);
    const yaw = normalizeAngle(this.pose.yaw + turn);
    const advance = Math.abs(error) > 0.7 ? 0 : Math.min(distance, SPEED * STEP);
    // Move towards the waypoint itself so corners are not cut into shelving.
    this.pose = {
      x: this.pose.x + (dx / distance) * advance,
      y: this.pose.y + (dy / distance) * advance,
      yaw,
    };
  }

  private arrive(goal: Goal): void {
    if (this.state === MissionState.FOLLOWING) {
      this.goal = null;
      return;
    }
    if (this.state === MissionState.EXPLORING) {
      this.tourIndex++;
      if (this.tourIndex === TOUR.length) {
        this.halt(MissionState.SUCCEEDED, 'The whole building is mapped');
        this.say('I have finished exploring.');
      } else this.nextFrontier();
      return;
    }
    const next = this.ahead.shift();
    if (next !== undefined) {
      if (this.patrol) this.ahead.push(goal.place);
      this.say(`Arrived at ${goal.place}.`);
      this.goTo(next);
      return;
    }
    this.goal = null;
    if (goal.charge) {
      this.docked = true;
      this.state = MissionState.CHARGING;
      this.detail = 'On the charger';
      this.status(goal.place);
      this.say("I'm on the charger.");
      return;
    }
    this.state = MissionState.SUCCEEDED;
    this.detail = 'Goal reached';
    this.status(goal.place);
    this.say(`Arrived at ${goal.place}.`);
  }

  private status(place = this.goal?.place ?? this.seeking): void {
    const followed = peopleAt(this.time)[this.person - 1];
    const route = followed ? [this.pose, followed] : [this.pose, ...(this.goal?.path ?? [])];
    const remaining = this.exploring ? 0 : pathLength(route);
    this.emit('/mission/status', {
      header: emptyHeader(),
      state: this.state,
      place,
      distance_remaining: remaining,
      person: this.person,
      detail: this.detail,
      remaining: this.ahead,
    });
  }

  private publishPlan(): void {
    const points = [this.pose, ...(this.goal?.path ?? [])];
    this.emit('/plan', {
      header: { ...emptyHeader(), frame_id: 'map' },
      poses: points.map((p) => ({
        pose: { position: { x: p.x, y: p.y, z: 0 }, orientation: quaternionFromYaw(0) },
      })),
    });
  }

  private publishTf(): void {
    const odomBase = compose(invert(MAP_ODOM), this.pose);
    this.emit('/tf', {
      transforms: [
        transform('map', 'odom', MAP_ODOM),
        transform('odom', 'base_footprint', odomBase),
      ],
    });
    if (this.ticks % 4 === 0 && this.goal) this.publishPlan();
  }

  private lidar(): Pose2 {
    return compose(this.pose, { x: LIDAR_OFFSET, y: 0, yaw: 0 });
  }

  private publishScan(): void {
    const origin = this.lidar();
    const people = peopleAt(this.time);
    const beams = 360;
    const increment = (2 * Math.PI) / beams;
    const ranges = Array.from({ length: beams }, (_, i) => {
      const r = castRay(
        origin.x,
        origin.y,
        origin.yaw - Math.PI + i * increment,
        LIDAR_RANGE,
        people,
      );
      return r === Infinity ? null : r + 0.012 * Math.sin(i * 91.7 + this.ticks);
    });
    this.emit('/scan', {
      header: { ...emptyHeader(), frame_id: 'lidar_link' },
      angle_min: -Math.PI,
      angle_increment: increment,
      range_min: 0.12,
      range_max: LIDAR_RANGE,
      ranges,
    });
  }

  private publishBattery(seconds: number): void {
    const change = this.docked ? CHARGE : -DRAIN;
    this.battery = Math.min(1, Math.max(0, this.battery + change * seconds));
    const { CHARGING, DISCHARGING, FULL } = PowerSupply;
    this.emit('/battery_state', {
      percentage: this.battery,
      power_supply_status: !this.docked ? DISCHARGING : this.battery < 1 ? CHARGING : FULL,
    });
  }

  /** Adds what the lidar can currently see to the map, as SLAM would. */
  private reveal(): void {
    const origin = this.lidar();
    const beams = 900;
    const mark = (x: number, y: number, value: number) => {
      const col = Math.floor((x - WORLD.minX) / RESOLUTION);
      const row = Math.floor((y - WORLD.minY) / RESOLUTION);
      if (col < 0 || row < 0 || col >= WIDTH || row >= HEIGHT) return;
      const i = row * WIDTH + col;
      if (value > this.cells[i]!) this.cells[i] = value;
    };
    for (let b = 0; b < beams; b++) {
      const angle = (b / beams) * 2 * Math.PI;
      const hit = castRay(origin.x, origin.y, angle, LIDAR_RANGE);
      const reach = Math.min(hit, LIDAR_RANGE);
      const c = Math.cos(angle);
      const s = Math.sin(angle);
      for (let d = 0; d < reach - RESOLUTION; d += RESOLUTION * 0.7) {
        mark(origin.x + c * d, origin.y + s * d, 0);
      }
      // Nudge into the surface so the hit lands in the obstacle's own cell.
      if (hit < Infinity) mark(origin.x + c * (hit + 0.01), origin.y + s * (hit + 0.01), 100);
    }
  }

  private publishMap(): void {
    this.emit('/map', {
      header: { ...emptyHeader(), frame_id: 'map' },
      info: {
        resolution: RESOLUTION,
        width: WIDTH,
        height: HEIGHT,
        origin: {
          position: { x: WORLD.minX, y: WORLD.minY, z: 0 },
          orientation: quaternionFromYaw(0),
        },
      },
      data: this.cells as unknown as number[],
    });
  }

  private lookForSigns(): void {
    for (const sign of SIGNS) {
      if (this.places.some((p) => p.name === sign.name)) continue;
      const dx = sign.x - this.pose.x;
      const dy = sign.y - this.pose.y;
      const distance = Math.hypot(dx, dy);
      if (distance > SIGN_RANGE) continue;
      if (castRay(this.pose.x, this.pose.y, Math.atan2(dy, dx), distance - 0.25) !== Infinity) {
        continue;
      }
      this.discover({ name: sign.name, ...sign.stand }, PlaceSource.TAG);
      this.say(`I found ${sign.name}.`);
      if (this.seeking === sign.name) {
        this.seeking = '';
        this.exploring = false;
        this.navigate(sign.name, sign.stand);
        this.say(`Going to ${sign.name}.`);
      }
    }
  }

  private discover(place: { name: string } & Pose2, source: number): void {
    const entry: Place = {
      name: place.name,
      source,
      observations: source === PlaceSource.TAG ? 6 : 1,
      pose: {
        position: { x: place.x, y: place.y, z: 0 },
        orientation: quaternionFromYaw(place.yaw),
      },
    };
    const existing = this.places.findIndex((p) => p.name === place.name);
    if (existing >= 0) this.places[existing] = entry;
    else this.places.push(entry);
    this.emit('/places', { header: emptyHeader(), places: [...this.places] });
  }
}

function transform(parent: string, child: string, pose: Pose2): TransformStamped {
  return {
    header: { ...emptyHeader(), frame_id: parent },
    child_frame_id: child,
    transform: {
      translation: { x: pose.x, y: pose.y, z: 0 },
      rotation: quaternionFromYaw(pose.yaw),
    },
  };
}

/** A soft two-note chime standing in for synthesised speech. */
function chime(rate: number): number[] {
  const length = Math.round(rate * 0.24);
  return Array.from({ length }, (_, i) => {
    const t = i / rate;
    const frequency = t < 0.11 ? 660 : 880;
    const envelope = Math.sin((Math.PI * i) / length);
    return Math.round(2600 * envelope * Math.sin(2 * Math.PI * frequency * t));
  });
}
