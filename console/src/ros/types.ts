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

export interface AudioChunk {
  header: Header;
  sample_rate: number;
  last: boolean;
  samples: number[];
}

export interface StringMsg {
  data: string;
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
  distance_remaining: number;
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
  gap: number;
  box_width: number;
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
  '/places': PlaceArray;
  '/camera/image_raw/compressed': CompressedImage;
  '/voice/audio_in': AudioChunk;
  '/voice/audio_out': AudioChunk;
  '/voice/text_in': StringMsg;
  '/voice/transcript': StringMsg;
  '/voice/command': VoiceCommand;
  '/voice/say': StringMsg;
  '/mission/status': MissionStatus;
  '/battery_state': BatteryState;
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
  '/places': { type: 'rover_interfaces/msg/PlaceArray' },
  '/camera/image_raw/compressed': {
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
  '/mission/status': { type: 'rover_interfaces/msg/MissionStatus' },
  '/battery_state': { type: 'sensor_msgs/msg/BatteryState', throttleMs: 500, queueLength: 1 },
  '/arm/state': { type: 'rover_interfaces/msg/ArmState' },
  '/arm/view': { type: 'rover_interfaces/msg/ArmView', queueLength: 1 },
  '/detections': { type: 'apriltag_msgs/msg/AprilTagDetectionArray', queueLength: 1 },
};
