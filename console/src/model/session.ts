import type { ConnectionStatus, Transport } from '../ros/transport';
import {
  Action,
  MissionState,
  type ArmState,
  type AudioChunk,
  type BatteryState,
  type BoxSpot,
  type BoxSpots,
  type CompressedImage,
  type Header,
  type MissionStatus,
  type Place,
  type PlaceVisit,
  type VoiceCommand,
  ZoneOp,
} from '../ros/types';
import { EngineeringFeed } from '../engineering/feed';
import { ArmFeed } from './arm';
import { applyGridUpdate, gridFromMessage, summarizeGrid, type Bounds, type Grid } from './grid';
import { Store } from './store';
import { parseHistory, type History } from '../history/history';
import { addRequest, toZones, type Zone, type ZoneKind } from '../zones/zones';
import { toItems, type Item } from '../inventory/inventory';
import { parseHealth, type Health } from '../diagnostics/health';
import { toThings, type Thing } from '../lookout/report';
import { decodeCloud } from '../map3d/cloud';
import { TfTree, type Pose2 } from './tf';

/** The battery reports twice a second; the last value says nothing about now after this. */
export const BATTERY_TIMEOUT_MS = 5000;
const MOVING: ReadonlySet<number> = new Set([
  MissionState.NAVIGATING,
  MissionState.EXPLORING,
  MissionState.DOCKING,
  MissionState.UNDOCKING,
  MissionState.FOLLOWING,
  MissionState.HANDLING,
]);
const TRAIL_STEP_M = 0.05;
const TRAIL_JUMP_M = 1.5;
const TRAIL_LIMIT = 4000;
const LOG_LIMIT = 100;
export const STOP_CONFIRM_MS = 2000;
/** People come five times a second; after this long without news nobody knows where they are. */
export const PEOPLE_KEEP_MS = 2000;

export interface Point2 {
  x: number;
  y: number;
}

export interface TrackedPerson extends Point2 {
  id: number;
  /** m/s along the axes of the map. */
  vx: number;
  vy: number;
  /** False while the robot only predicts where they are. */
  seen: boolean;
}

/** High-rate data, mutated in place and read by the map's render loop. */
export class World {
  readonly tf = new TfTree();
  grid: Grid | null = null;
  known: Bounds | null = null;
  /** Increments whenever grid cells change, so the renderer repaints its bitmap. */
  gridVersion = 0;
  /** Increments on any change the map view can show. */
  version = 0;
  scan: Point2[] = [];
  path: Point2[] = [];
  trail: (Point2 | null)[] = [];
  places: Place[] = [];
  /** Centres of the 3D map's voxels, x y z one after the other. */
  voxels: Float32Array = new Float32Array();
  items: Item[] = [];
  /** The item last asked for, pointed at on the map. */
  found = '';
  people: TrackedPerson[] = [];
  /** Where the robot has been and where things moved, 0 to 100 per cell. */
  heat: { robot: Grid | null; moving: Grid | null } = { robot: null, moving: null };
  zones: Zone[] = [];

  robot(): Pose2 | null {
    return this.tf.lookup('map', 'base_footprint');
  }

  reset(): void {
    this.tf.clear();
    this.grid = null;
    this.known = null;
    this.scan = [];
    this.path = [];
    this.trail = [];
    this.places = [];
    this.voxels = new Float32Array();
    this.items = [];
    this.found = '';
    this.people = [];
    this.heat = { robot: null, moving: null };
    this.zones = [];
    this.gridVersion++;
    this.version++;
  }
}

export type LogEntry = { id: number; time: number } & (
  | { kind: 'heard'; text: string }
  | { kind: 'said'; text: string }
  | { kind: 'understood'; action: number; place: string; confidence: number }
);

type LogContent = LogEntry extends infer E
  ? E extends LogEntry
    ? Omit<E, 'id' | 'time'>
    : never
  : never;

/** The robot's own camera, or the simulator's camera behind it when there is one. */
export type View = 'robot' | 'chase';

export interface Mission {
  state: number;
  place: string;
  /** The id of the person being followed, 0 for nobody. */
  person: number;
  distanceRemaining: number;
  detail: string;
  /** Stops after `place`, in order. */
  remaining: string[];
  /** Longest distance seen for the current goal, for the progress bar. */
  distanceTotal: number;
}

export interface Battery {
  /** 0 to 100, in whole percent. */
  percent: number;
  status: number;
}

/**
 * The operator's last Stop. failed: it was never sent. unconfirmed: it was sent, but the robot did
 * not react in time. idle: nothing outstanding, the robot has stopped or was never told to.
 */
export type StopState = 'idle' | 'pending' | 'failed' | 'unconfirmed';

export interface UiState {
  connection: ConnectionStatus;
  /** null: this robot has not reported one. unknown: it has stopped reporting. */
  battery: Battery | 'unknown' | null;
  stop: StopState;
  mission: Mission | null;
  /** The boxes on the pick-up table; null without an arm, or outside the simulator. */
  table: BoxSpots | null;
  /** null: this robot has no arm, or it has not reported yet. */
  arm: ArmState | null;
  log: LogEntry[];
  places: Place[];
  history: History | null;
  items: Item[];
  health: Health | null;
  visits: PlaceVisit[];
  things: Thing[];
  /** The run being recorded, empty when none is. */
  recording: string;
  map: { widthM: number; heightM: number; resolution: number; knownArea: number } | null;
}

export function nextMission(previous: Mission | null, msg: MissionStatus): Mission {
  const sameGoal =
    previous !== null &&
    previous.place === msg.place &&
    (previous.state === MissionState.NAVIGATING || previous.state === MissionState.PAUSED);
  const distance = Number.isFinite(msg.distance_remaining)
    ? Math.max(0, msg.distance_remaining)
    : 0;
  return {
    state: msg.state,
    place: msg.place,
    // A robot with older software does not send it.
    person: msg.person > 0 ? msg.person : 0,
    detail: msg.detail,
    remaining: msg.remaining ?? [],
    distanceRemaining: distance,
    distanceTotal: sameGoal ? Math.max(previous.distanceTotal, distance) : distance,
  };
}

export function batteryFrom({ percentage, power_supply_status }: BatteryState): Battery | null {
  if (percentage === null || !Number.isFinite(percentage)) return null;
  // Rounded down: 100 % means full.
  const percent = Math.floor(Math.min(1, Math.max(0, percentage)) * 100);
  return { percent, status: power_supply_status };
}

const isMoving = (mission: Mission | null): boolean => MOVING.has(mission?.state ?? -1);

export const emptyHeader = (): Header => ({ stamp: { sec: 0, nanosec: 0 }, frame_id: 'console' });

/** Connects a transport to the world model and the UI store. */
export class Session {
  readonly world = new World();
  readonly ui = new Store<UiState>({
    connection: { state: 'connecting', attempts: 0 },
    battery: null,
    stop: 'idle',
    mission: null,
    table: null,
    arm: null,
    log: [],
    places: [],
    history: null,
    items: [],
    health: null,
    visits: [],
    things: [],
    recording: '',
    map: null,
  });

  private nextId = 1;
  private batteryTimer: ReturnType<typeof setTimeout> | undefined;
  private stopTimer: ReturnType<typeof setTimeout> | undefined;
  private peopleTimer: ReturnType<typeof setTimeout> | undefined;
  private readonly imageListeners: Record<View, Set<(image: CompressedImage) => void>> = {
    robot: new Set(),
    chase: new Set(),
  };
  private readonly audioListeners = new Set<(chunk: AudioChunk) => void>();

  constructor(
    private readonly transport: Transport,
    private readonly now: () => number = Date.now,
  ) {
    transport.onStatus((connection) => {
      this.onStatus(connection);
    });
    transport.subscribe('/map', (msg) => {
      const grid = gridFromMessage(msg);
      if (!grid) return;
      this.world.grid = grid;
      this.gridChanged();
    });
    transport.subscribe('/map_updates', (msg) => {
      if (this.world.grid && applyGridUpdate(this.world.grid, msg)) this.gridChanged();
    });
    transport.subscribe('/heatmap/robot', (msg) => {
      this.world.heat.robot = gridFromMessage(msg);
      this.world.version++;
    });
    transport.subscribe('/heatmap/moving', (msg) => {
      this.world.heat.moving = gridFromMessage(msg);
      this.world.version++;
    });
    transport.subscribe('/zones/list', (msg) => {
      this.world.zones = toZones(msg);
      this.world.version++;
    });
    transport.subscribe('/history/list', (msg) => {
      this.ui.set({ history: parseHistory(msg.data) });
    });
    transport.subscribe('/inventory/list', (msg) => {
      this.world.items = toItems(msg);
      this.world.version++;
      this.ui.set({ items: this.world.items });
    });
    transport.subscribe('/inventory/found', (msg) => {
      this.world.found = msg.data;
      this.world.version++;
    });
    transport.subscribe('/diagnostics_agg', (msg) => {
      this.ui.set({ health: parseHealth(msg.status, this.now()) });
    });
    transport.subscribe('/octomap_point_cloud_centers', (msg) => {
      this.world.voxels = decodeCloud(msg);
    });
    transport.subscribe('/tf', (msg) => {
      this.world.tf.update(msg);
      this.extendTrail();
      this.world.version++;
    });
    transport.subscribe('/tf_static', (msg) => {
      this.world.tf.update(msg);
      this.world.version++;
    });
    transport.subscribe('/scan', (msg) => {
      // Without a transform for the lidar frame, assume it sits at the robot's centre.
      const pose = this.world.tf.lookup('map', msg.header.frame_id) ?? this.world.robot() ?? null;
      if (!pose) return;
      const points: Point2[] = [];
      msg.ranges.forEach((r, i) => {
        if (r === null || !(r >= msg.range_min && r <= msg.range_max)) return;
        const a = pose.yaw + msg.angle_min + i * msg.angle_increment;
        points.push({ x: pose.x + r * Math.cos(a), y: pose.y + r * Math.sin(a) });
      });
      this.world.scan = points;
      this.world.version++;
    });
    transport.subscribe('/plan', (msg) => {
      // Nav2 plans in the map frame; convert anyway if it ever does not.
      const frame = this.world.tf.lookup('map', msg.header.frame_id || 'map');
      const c = Math.cos(frame?.yaw ?? 0);
      const s = Math.sin(frame?.yaw ?? 0);
      this.world.path = msg.poses.map(({ pose }) => ({
        x: (frame?.x ?? 0) + c * pose.position.x - s * pose.position.y,
        y: (frame?.y ?? 0) + s * pose.position.x + c * pose.position.y,
      }));
      this.world.version++;
    });
    transport.subscribe('/night_patrol/report', (msg) => {
      this.ui.set({ visits: msg.visits });
    });
    transport.subscribe('/lookout/report', (msg) => {
      this.ui.set({ things: toThings(msg) });
    });
    transport.subscribe('/record/status', (msg) => {
      this.ui.set({ recording: msg.data });
    });
    transport.subscribe('/places', (msg) => {
      this.world.places = msg.places;
      this.world.version++;
      this.ui.set({ places: msg.places });
    });
    transport.subscribe('/people/tracks', (msg) => {
      this.showPeople(
        msg.people.map(({ id, pose, twist, unseen }) => ({
          id,
          x: pose.pose.position.x,
          y: pose.pose.position.y,
          vx: twist.twist.linear.x,
          vy: twist.twist.linear.y,
          seen: unseen === 0,
        })),
      );
      clearTimeout(this.peopleTimer);
      this.peopleTimer = setTimeout(() => {
        this.showPeople([]);
      }, PEOPLE_KEEP_MS);
    });
    transport.subscribe('/mission/status', (msg) => {
      const mission = nextMission(this.ui.get().mission, msg);
      // Nav2 never publishes an empty plan, so drop the old one when the robot stops heading there.
      if (!isMoving(mission)) {
        this.world.path = [];
        this.world.version++;
        this.clearStop();
      }
      this.ui.set({ mission });
    });
    transport.subscribe('/battery_state', (msg) => {
      const battery = batteryFrom(msg);
      clearTimeout(this.batteryTimer);
      this.batteryTimer = setTimeout(() => {
        if (this.ui.get().battery) this.ui.set({ battery: 'unknown' });
      }, BATTERY_TIMEOUT_MS);
      const last = this.ui.get().battery;
      const shown = last === 'unknown' ? null : last;
      // Twice a second, but it rarely changes: do not render for nothing.
      if (
        last === 'unknown' ||
        battery?.percent !== shown?.percent ||
        battery?.status !== shown?.status
      ) {
        this.ui.set({ battery });
      }
    });
    transport.subscribe('/sim/boxes', (table) => {
      this.ui.set({ table });
    });
    transport.subscribe('/arm/state', (arm) => {
      this.ui.set({ arm });
    });
    transport.subscribe('/voice/transcript', (msg) => {
      this.append({ kind: 'heard', text: msg.data });
    });
    transport.subscribe('/voice/command', (msg: VoiceCommand) => {
      // A robot known to be at rest has no new status to report, so there the echo has to do.
      const { mission } = this.ui.get();
      if (msg.action === Action.STOP && mission && !isMoving(mission)) this.clearStop();
      this.append({
        kind: 'understood',
        action: msg.action,
        place: msg.stops?.length ? msg.stops.join(', ') : msg.place,
        confidence: msg.confidence,
      });
    });
    transport.subscribe('/voice/say', (msg) => {
      this.append({ kind: 'said', text: msg.data });
    });
    // With a second language: the answer as it is said aloud.
    transport.subscribe('/voice/spoken', (msg) => {
      this.append({ kind: 'said', text: msg.data });
    });
    transport.subscribe('/camera/image_raw/compressed', (msg) => {
      for (const listener of this.imageListeners.robot) listener(msg);
    });
    transport.subscribe('/film/chase_view/compressed', (msg) => {
      for (const listener of this.imageListeners.chase) listener(msg);
    });
    transport.subscribe('/voice/audio_out', (msg) => {
      for (const listener of this.audioListeners) listener(msg);
    });
  }

  start(): void {
    this.transport.connect();
  }

  stop(): void {
    clearTimeout(this.stopTimer);
    clearTimeout(this.peopleTimer);
    clearTimeout(this.batteryTimer);
    this.transport.close();
  }

  /** Asks the simulator, not the robot, to put a box somewhere else on the table. */
  placeBox(spot: Omit<BoxSpot, 'on_table'>): boolean {
    return this.transport.publish('/sim/place_box', { ...spot, on_table: true });
  }

  sendText(text: string): boolean {
    const data = text.trim();
    return data !== '' && this.transport.publish('/voice/text_in', { data });
  }

  addZone(kind: ZoneKind, from: Point2, to: Point2): boolean {
    return this.transport.publish('/zones/request', addRequest({ kind, from, to }));
  }

  clearZones(): boolean {
    return this.transport.publish('/zones/request', { op: ZoneOp.CLEAR });
  }

  record(on: boolean): boolean {
    return this.transport.publish('/record/request', { data: on });
  }

  /** Forgets everything received, for a replay that jumps back in time. */
  rewind(): void {
    this.world.reset();
    clearTimeout(this.peopleTimer);
    this.ui.set({ map: null, places: [], mission: null, log: [] });
  }

  /** A wish for the velocity; the robot limits it and has the last word. */
  drive(linear: number, angular: number): boolean {
    return this.transport.publish('/teleop/wish', {
      linear: { x: linear, y: 0, z: 0 },
      angular: { x: 0, y: 0, z: angular },
    });
  }

  /** A command, not text: stopping must not depend on the speech subsystem running. */
  sendStop(): boolean {
    clearTimeout(this.stopTimer);
    // Set before sending, because the mock answers from within publish.
    this.ui.set({ stop: 'pending' });
    const sent = this.transport.publish('/voice/command', {
      header: emptyHeader(),
      transcript: 'stop',
      action: Action.STOP,
      place: '',
      confidence: 1,
    });
    if (!sent) this.ui.set({ stop: 'failed' });
    else if (this.ui.get().stop === 'pending') {
      this.stopTimer = setTimeout(() => {
        this.ui.set({ stop: 'unconfirmed' });
      }, STOP_CONFIRM_MS);
    }
    return sent;
  }

  /** The robot is known to have stopped, or the operator has dismissed the warning. */
  clearStop(): void {
    clearTimeout(this.stopTimer);
    this.ui.set({ stop: 'idle' });
  }

  sendAudio(samples: Int16Array, sampleRate: number, last: boolean): boolean {
    return this.transport.publish('/voice/audio_in', {
      header: emptyHeader(),
      sample_rate: sampleRate,
      last,
      samples: Array.from(samples),
    });
  }

  /** Costs the robot computing time: open it only to show it, and close it. */
  watchEngineering(): EngineeringFeed {
    return new EngineeringFeed(this.transport, () => this.ui.get().mission?.state ?? null);
  }

  /** The arm's view costs the robot computing time: open it only to show it, and close it. */
  watchArm(): ArmFeed {
    return new ArmFeed(this.transport);
  }

  onImage(view: View, listener: (image: CompressedImage) => void): () => void {
    this.imageListeners[view].add(listener);
    return () => this.imageListeners[view].delete(listener);
  }

  onAudio(listener: (chunk: AudioChunk) => void): () => void {
    this.audioListeners.add(listener);
    return () => this.audioListeners.delete(listener);
  }

  private onStatus(connection: ConnectionStatus): void {
    const previous = this.ui.get().connection.state;
    // A new connection may be a new robot run: forget the old map instead of mixing the two.
    if (connection.state === 'open' && previous !== 'open' && previous !== 'silent') {
      this.world.reset();
      clearTimeout(this.batteryTimer);
      this.ui.set({
        map: null,
        items: [],
        history: null,
        health: null,
        visits: [],
        recording: '',
        places: [],
        things: [],
        mission: null,
        battery: null,
        table: null,
        arm: null,
      });
    }
    this.ui.set({ connection });
  }

  private showPeople(people: TrackedPerson[]): void {
    this.world.people = people;
    this.world.version++;
  }

  private gridChanged(): void {
    const { grid } = this.world;
    if (!grid) return;
    const summary = summarizeGrid(grid);
    this.world.known = summary.known;
    this.world.gridVersion++;
    this.world.version++;
    this.ui.set({
      map: {
        widthM: grid.width * grid.resolution,
        heightM: grid.height * grid.resolution,
        resolution: grid.resolution,
        knownArea: summary.knownArea,
      },
    });
  }

  private extendTrail(): void {
    const pose = this.world.robot();
    if (!pose) return;
    const { trail } = this.world;
    const last = trail[trail.length - 1];
    if (last) {
      const d = Math.hypot(pose.x - last.x, pose.y - last.y);
      if (d < TRAIL_STEP_M) return;
      if (d > TRAIL_JUMP_M) trail.push(null);
    }
    trail.push({ x: pose.x, y: pose.y });
    if (trail.length > TRAIL_LIMIT) trail.splice(0, trail.length - TRAIL_LIMIT);
  }

  private append(content: LogContent): void {
    const entry: LogEntry = { ...content, id: this.nextId++, time: this.now() };
    this.ui.set({ log: [...this.ui.get().log.slice(-(LOG_LIMIT - 1)), entry] });
  }
}
