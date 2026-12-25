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

export interface StringMsg {
  data: string;
}

export interface VoiceCommand {
  header: Header;
  transcript: string;
  action: number;
  place: string;
  confidence: number;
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
}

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
  FOLLOW: 12,
} as const;

export const MissionState = {
  IDLE: 0,
  NAVIGATING: 1,
  EXPLORING: 2,
  PAUSED: 3,
  SUCCEEDED: 4,
  FAILED: 5,
  FOLLOWING: 9,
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
  '/people/tracks': PersonArray;
  '/camera/image_raw/compressed': CompressedImage;
  '/voice/audio_in': AudioChunk;
  '/voice/audio_out': AudioChunk;
  '/voice/text_in': StringMsg;
  '/voice/transcript': StringMsg;
  '/voice/command': VoiceCommand;
  '/voice/say': StringMsg;
  '/mission/status': MissionStatus;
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
  '/people/tracks': { type: 'rover_interfaces/msg/PersonArray', queueLength: 1 },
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
};
