/** JSON shapes of the ROS messages the console uses, as rosbridge encodes them. */

export interface Time {
  sec: number;
  nanosec: number;
}

export interface Header {
  stamp: Time;
  frame_id: string;
}

export interface Vector3 {
  x: number;
  y: number;
  z: number;
}

export interface Quaternion {
  x: number;
  y: number;
  z: number;
  w: number;
}

export interface Pose {
  position: Vector3;
  orientation: Quaternion;
}

export interface OccupancyGrid {
  header: Header;
  info: { resolution: number; width: number; height: number; origin: Pose };
  data: number[];
}

export interface OccupancyGridUpdate {
  header: Header;
  x: number;
  y: number;
  width: number;
  height: number;
  data: number[];
}

export interface TransformStamped {
  header: Header;
  child_frame_id: string;
  transform: { translation: Vector3; rotation: Quaternion };
}

export interface TFMessage {
  transforms: TransformStamped[];
}

export interface LaserScan {
  header: Header;
  angle_min: number;
  angle_increment: number;
  range_min: number;
  range_max: number;
  /** rosbridge turns inf and nan into null. */
  ranges: (number | null)[];
}

export interface Path {
  header: Header;
  poses: { pose: Pose }[];
}

export interface CompressedImage {
  header: Header;
  format: string;
  /** Base64. */
  data: string;
}

export interface Place {
  name: string;
  pose: Pose;
  source: number;
  observations: number;
  sign_distance?: number;
}

export interface PlaceArray {
  header: Header;
  places: Place[];
}

/** Somebody the robot tracks. The twist is along the axes of the map. */
export interface Person {
  id: number;
  pose: { pose: Pose };
  twist: { twist: { linear: Vector3 } };
  confidence: number;
  /** Seconds since the camera last saw them; above 0 the position is a prediction. */
  unseen: number;
}

export interface PersonArray {
  header: Header;
  people: Person[];
}

export interface AudioChunk {
  header: Header;
  sample_rate: number;
  last: boolean;
  samples: number[];
}

export interface DiagnosticArray {
  header: Header;
  /** level: 0 fine, 1 warning, 2 error, 3 stale. */
  status: { level: number; name: string; message: string }[];
}

export interface PointCloud2 {
  header: Header;
  height: number;
  width: number;
  fields: { name: string; offset: number }[];
  point_step: number;
  /** Base64. */
  data: string;
}

export interface FallenThing {
  header: Header;
  id: number;
  pose: Pose;
  place: string;
  distance: number;
  /** data: base64, as rosbridge encodes bytes; empty without a photo. */
  photo: { format: string; data: string };
}

export interface FallenThingArray {
  header: Header;
  things: FallenThing[];
}

export enum ZoneKindCode {
  KEEPOUT = 0,
  SLOW = 1,
}

export interface ZoneMsg {
  kind: number;
  min: Vector3;
  max: Vector3;
}

export interface ZoneArray {
  header: Header;
  zones: ZoneMsg[];
}

export enum ZoneOp {
  ADD = 0,
  CLEAR = 1,
}

/** rosbridge fills in what is left out. */
export interface ZoneRequest {
  op: ZoneOp;
  zone?: ZoneMsg;
}

export interface InventoryItem {
  name: string;
  position: Vector3;
  where: string;
  seen: Time;
  sightings: number;
}

export interface InventoryItemArray {
  header: Header;
  items: InventoryItem[];
}

export interface PlaceVisit {
  place: string;
  visit: number;
  taken: Time;
  compared: boolean;
  appeared: Vector3[];
  gone: Vector3[];
  /** data: base64, as rosbridge encodes bytes. */
  photo: { format: string; data: string };
}

export interface PlaceVisitArray {
  header: Header;
  visits: PlaceVisit[];
}

export interface Twist {
  linear: { x: number; y: number; z: number };
  angular: { x: number; y: number; z: number };
}

export interface StringMsg {
  data: string;
}

export interface BoolMsg {
  data: boolean;
}

export interface VoiceCommand {
  header: Header;
  transcript: string;
  action: number;
  place: string;
  confidence: number;
  /** Every place in order when the command names several. */
  stops?: string[];
}

export interface MissionStatus {
  header: Header;
  state: number;
  place: string;
  /** While following: the distance to the person. */
  distance_remaining: number;
  /** The id of the person being followed, 0 for nobody. */
  person: number;
  detail: string;
  /** Stops after `place`, in order. */
  remaining?: string[];
}

/** Only the fields the console shows. */
export interface BatteryState {
  /** 0 to 1; rosbridge turns nan (not measured) into null. */
  percentage: number | null;
  power_supply_status: number;
}

/** What the robot considers right now and how fresh its inputs are (rover_engineering). */
export interface EngineeringView {
  header: Header;
  /** Points of each candidate; `candidates` and `chosen` hold x, y one after the other. */
  points: number;
  candidates: number[];
  chosen: number[];
  wanted_speed: number;
  wanted_turn: number;
  sent_speed: number;
  sent_turn: number;
  streams: string[];
  rates: number[];
  /** s; -1 before the first. */
  ages: number[];
  real_time_factor: number;
  /** 3x4, by rows: from a point in base_footprint to a pixel of the camera. */
  projection: number[];
}

/** Where a box stands on the pick-up table, as the simulator knows it. The robot is not told. */
export interface BoxSpot {
  item: string;
  on_table: boolean;
  /** m from the middle, to the right of somebody who faces the table. */
  along: number;
  /** m from the front edge. */
  inset: number;
  /** rad, counter-clockwise from above. */
  turn: number;
}

export interface BoxSpots {
  boxes: BoxSpot[];
  width: number;
  depth: number;
  box_size: number;
  along_max: number;
  inset_min: number;
  inset_max: number;
  /** Why the last wish was not followed; empty if it was. */
  refused: string;
}

/** The arm as it feels itself. A robot without one never sends it. */
export interface ArmState {
  stowed: boolean;
  holding: string;
}

/** What the arm is about to do; points in the robot's frame, metres. */
export interface ArmView {
  header: Header;
  stage: string;
  item: string;
  joints: Vector3[];
  path: Vector3[];
  /** None or one. */
  target: Vector3[];
  /** kPa in the suction cups, and above how much a box is on them. */
  vacuum: number;
  vacuum_held: number;
  box_width: number;
  box_height: number;
  /** The boxes it has recognised in this task, and where they were when it last looked. */
  box_names: string[];
  boxes: Pose[];
  /** 3x4, by rows: from a point to a pixel of the camera's image. */
  projection: number[];
  tag_ids: number[];
  tag_names: string[];
}

/** Only the fields the console shows. */
export interface TagDetections {
  detections: { id: number; corners: { x: number; y: number }[] }[];
}

export const PowerSupply = { UNKNOWN: 0, CHARGING: 1, DISCHARGING: 2, FULL: 4 } as const;

export const Action = {
  UNKNOWN: 0,
  GO_TO: 1,
  EXPLORE: 2,
  STOP: 3,
  PAUSE: 4,
  RESUME: 5,
  REMEMBER: 6,
  STATUS: 7,
  LIST_PLACES: 8,
  RETURN_HOME: 9,
  PATROL: 10,
  CHARGE: 11,
  FOLLOW: 12,
  WHERE: 13,
  SCHEDULE: 14,
  SWEEP: 16,
  DELIVER: 20,
} as const;

export const MissionState = {
  IDLE: 0,
  NAVIGATING: 1,
  EXPLORING: 2,
  PAUSED: 3,
  SUCCEEDED: 4,
  FAILED: 5,
  DOCKING: 6,
  CHARGING: 7,
  UNDOCKING: 8,
  FOLLOWING: 9,
  HANDLING: 20,
} as const;

export const PlaceSource = { TAG: 0, VOICE: 1, START: 2 } as const;

/** Every topic the console touches, with its type and subscription tuning. */
export interface TopicMap {
  '/map': OccupancyGrid;
  '/map_updates': OccupancyGridUpdate;
  '/tf': TFMessage;
  '/tf_static': TFMessage;
  '/scan': LaserScan;
  '/plan': Path;
  '/teleop/wish': Twist;
  '/record/request': BoolMsg;
  '/record/status': StringMsg;
  '/octomap_point_cloud_centers': PointCloud2;
  '/heatmap/robot': OccupancyGrid;
  '/heatmap/moving': OccupancyGrid;
  '/history/list': StringMsg;
  '/zones/request': ZoneRequest;
  '/zones/list': ZoneArray;
  '/inventory/list': InventoryItemArray;
  '/inventory/found': StringMsg;
  '/diagnostics_agg': DiagnosticArray;
  '/night_patrol/report': PlaceVisitArray;
  '/lookout/report': FallenThingArray;
  '/places': PlaceArray;
  '/people/tracks': PersonArray;
  '/camera/image_raw/compressed': CompressedImage;
  '/film/chase_view/compressed': CompressedImage;
  '/voice/audio_in': AudioChunk;
  '/voice/audio_out': AudioChunk;
  '/voice/text_in': StringMsg;
  '/voice/transcript': StringMsg;
  '/voice/command': VoiceCommand;
  '/voice/say': StringMsg;
  '/voice/spoken': StringMsg;
  '/mission/status': MissionStatus;
  '/battery_state': BatteryState;
  '/engineering/view': EngineeringView;
  '/local_costmap/costmap': OccupancyGrid;
  '/sim/boxes': BoxSpots;
  '/sim/place_box': BoxSpot;
  '/arm/state': ArmState;
  '/arm/view': ArmView;
  '/detections': TagDetections;
}

export type TopicName = keyof TopicMap;

export interface TopicSpec {
  type: string;
  throttleMs?: number;
  queueLength?: number;
}

export const TOPICS: Record<TopicName, TopicSpec> = {
  '/map': { type: 'nav_msgs/msg/OccupancyGrid', throttleMs: 500, queueLength: 1 },
  '/map_updates': { type: 'map_msgs/msg/OccupancyGridUpdate' },
  // Never throttle /tf: rosbridge throttles per topic, which would starve one of the publishers.
  '/tf': { type: 'tf2_msgs/msg/TFMessage' },
  '/tf_static': { type: 'tf2_msgs/msg/TFMessage' },
  '/scan': { type: 'sensor_msgs/msg/LaserScan', throttleMs: 100, queueLength: 1 },
  '/plan': { type: 'nav_msgs/msg/Path', throttleMs: 200, queueLength: 1 },
  '/record/request': { type: 'std_msgs/msg/Bool' },
  '/record/status': { type: 'std_msgs/msg/String', queueLength: 1 },
  '/heatmap/robot': { type: 'nav_msgs/msg/OccupancyGrid', queueLength: 1 },
  '/heatmap/moving': { type: 'nav_msgs/msg/OccupancyGrid', queueLength: 1 },
  '/history/list': { type: 'std_msgs/msg/String', queueLength: 1 },
  '/zones/request': { type: 'rover_interfaces/msg/ZoneRequest' },
  '/zones/list': { type: 'rover_interfaces/msg/ZoneArray' },
  '/inventory/found': { type: 'std_msgs/msg/String' },
  '/inventory/list': { type: 'rover_interfaces/msg/InventoryItemArray', queueLength: 1 },
  '/diagnostics_agg': { type: 'diagnostic_msgs/msg/DiagnosticArray' },
  '/night_patrol/report': { type: 'rover_interfaces/msg/PlaceVisitArray', queueLength: 1 },
  '/lookout/report': { type: 'rover_interfaces/msg/FallenThingArray', queueLength: 1 },
  '/octomap_point_cloud_centers': {
    type: 'sensor_msgs/msg/PointCloud2',
    throttleMs: 2000,
    queueLength: 1,
  },
  '/teleop/wish': { type: 'geometry_msgs/msg/Twist' },
  '/places': { type: 'rover_interfaces/msg/PlaceArray' },
  '/people/tracks': { type: 'rover_interfaces/msg/PersonArray', queueLength: 1 },
  '/camera/image_raw/compressed': {
    type: 'sensor_msgs/msg/CompressedImage',
    throttleMs: 100,
    queueLength: 1,
  },
  // Presentation only: the simulator's camera behind the robot, there with chase_view:=true.
  '/film/chase_view/compressed': {
    type: 'sensor_msgs/msg/CompressedImage',
    throttleMs: 100,
    queueLength: 1,
  },
  '/voice/audio_in': { type: 'rover_interfaces/msg/AudioChunk' },
  '/voice/audio_out': { type: 'rover_interfaces/msg/AudioChunk' },
  '/voice/text_in': { type: 'std_msgs/msg/String' },
  '/voice/transcript': { type: 'std_msgs/msg/String' },
  '/voice/command': { type: 'rover_interfaces/msg/VoiceCommand' },
  '/voice/say': { type: 'std_msgs/msg/String' },
  '/voice/spoken': { type: 'std_msgs/msg/String' },
  '/mission/status': { type: 'rover_interfaces/msg/MissionStatus' },
  '/battery_state': { type: 'sensor_msgs/msg/BatteryState', throttleMs: 500, queueLength: 1 },
  '/engineering/view': { type: 'rover_interfaces/msg/EngineeringView', queueLength: 1 },
  '/local_costmap/costmap': { type: 'nav_msgs/msg/OccupancyGrid', queueLength: 1 },
  '/sim/boxes': { type: 'rover_interfaces/msg/BoxSpots' },
  '/sim/place_box': { type: 'rover_interfaces/msg/BoxSpot' },
  '/arm/state': { type: 'rover_interfaces/msg/ArmState' },
  '/arm/view': { type: 'rover_interfaces/msg/ArmView', queueLength: 1 },
  '/detections': { type: 'apriltag_msgs/msg/AprilTagDetectionArray', queueLength: 1 },
};
