// The film: shots, sources, in/out moments of the run, speed, captions and labels. Times are never
// typed here; they are moments that py/extract.py finds in the recording.
import type { ShotSpec } from './src/timeline.ts';

const FULL = { x: 0, y: 0, w: 1920, h: 1080 };
const LEFT = { x: 48, y: 132, w: 1013, h: 760 };
const RIGHT = { x: 1085, y: 132, w: 787, h: 760 };

const split = (left: 'chase' | 'robot', tag: string) => [
  { source: left, rect: LEFT, tag },
  { source: 'map' as const, rect: RIGHT, tag: 'Operator console map · replayed from this run' },
];
const clip = (tag: string) => [{ source: 'clip' as const, rect: FULL, tag }];
const chase = [{ source: 'chase' as const, rect: FULL }];

export const SHOTS: ShotSpec[] = [
  {
    id: 'hook', layout: 'full', from: 'aisle.pass-1.5', to: 'aisle.pass+4', panes: chase,
    title: {
      text: 'This robot has never seen\nthis building.',
      note: 'Simulated in Gazebo. Operator voice is synthesised.',
    },
  },
  {
    id: 'command', layout: 'split', heading: 'A spoken command',
    from: 'go.speech_start-0.8', to: 'go.reply_audio_end+0.5',
    panes: split('chase', 'Chase camera'),
  },
  {
    id: 'explore', layout: 'split', heading: 'Looking for a place it has never seen',
    from: 'go.reply_audio_end+0.5', to: 'go.found-2.5', duration: 15,
    panes: split('chase', 'Chase camera'),
    labels: [
      { text: 'Lidar SLAM', detail: 'the map is built while it drives', from: 0.8, to: 7 },
      { text: 'Frontier exploration', detail: 'next stop: the edge of the unknown', from: 7.8, to: 14.2 },
    ],
  },
  {
    id: 'sign', layout: 'split', heading: 'It reads the sign',
    from: 'go.found-2.5', to: 'go.found+3.5',
    panes: split('robot', 'Robot camera'),
  },
  {
    id: 'arrive', layout: 'full', from: 'go.arrived-2.2', to: 'go.arrival_say_audio_end+0.4',
    panes: chase,
  },
  {
    id: 'pallet', layout: 'full', from: 'pallet.pass-3.5', to: 'pallet.pass+2.5', panes: chase,
    labels: [{ text: 'Depth camera', detail: 'this pallet is below the lidar’s scan plane', from: 0.5 }],
  },
  {
    id: 'person', layout: 'full', from: 'person.pass-3', to: 'person.pass+2.5', panes: chase,
    labels: [{ text: 'A person walking', detail: 'seen by lidar and depth camera', from: 0.5 }],
  },
  {
    id: 'stop', layout: 'split', heading: 'Stop means stop',
    from: 'stop.speech_start-2.6', to: 'stop.still+2.4',
    panes: split('chase', 'Chase camera'),
  },
  // From here on other recorded runs, each named as such.
  {
    id: 'order', layout: 'full', clip: 'delivery', from: 'delivery.order-0.4', to: 'delivery.order+5.5',
    panes: clip('Another run · filmed live in the simulator'),
  },
  {
    id: 'pick', layout: 'full', clip: 'delivery', from: 'delivery.lifted-16', to: 'delivery.lifted+4', duration: 10,
    panes: clip('Another run · filmed live in the simulator'),
    labels: [{ text: 'No codes on the boxes', detail: 'found by shape and by the colour of the tape', from: 0.8, to: 6 }],
  },
  {
    id: 'put', layout: 'full', clip: 'delivery', from: 'delivery.put_down-5', to: 'delivery.put_down+2.5',
    panes: clip('Another run · filmed live in the simulator'),
    labels: [{ text: 'MoveIt 2', detail: 'plans every movement of the arm', from: 0.5 }],
  },
  {
    id: 'follow', layout: 'full', clip: 'follow', from: 'follow.start', to: 'follow.end',
    panes: clip('Another run · “Follow me”'),
    labels: [{ text: 'Follows one person', detail: 'and is not confused by others', from: 0.4 }],
  },
  {
    id: 'fleet', layout: 'full', clip: 'fleet', from: 'fleet.start', to: 'fleet.end', duration: 9.33,
    panes: clip('Another run · two robots in the large hall'),
    labels: [{ text: 'One narrow aisle', detail: 'one robot waits until the other has left it', from: 0.6 }],
  },
  { id: 'diagram', layout: 'diagram', duration: 9.5 },
  { id: 'results', layout: 'results', duration: 6.5 },
  { id: 'end', layout: 'end', duration: 4.5 },
];

const RUN_REPORT = 'video/results/run-report.json';
const VOICE = 'src/rover_voice/evaluation/results/results.json';

/** Numbers on screen come only from committed result files ({0}, {1}: the pointed values). */
export const RESULTS = {
  heading: 'Measured, not claimed',
  cards: [
    {
      file: RUN_REPORT, pointers: ['/steps_passed', '/steps_total'], value: '{0}/{1}',
      label: 'scripted steps passed in this filmed run, judged against ground truth',
    },
    {
      file: RUN_REPORT, pointers: ['/collisions/length'], value: '{0}',
      label: 'collisions in this filmed run',
    },
    {
      // "75.0% (30/40)" in the committed evaluation: shown as counted.
      file: VOICE, pointers: ['/runs/0/by_snr/clean/heldout'], value: '{0}', counted: true,
      label: 'held-out spoken commands understood, clean synthetic speech',
    },
  ],
};

export const END_CARD = {
  title: 'Voice Rover',
  author: 'Royi Grossman',
  url: 'github.com/royi-grossman/voice-rover',
  note: 'Simulated in Gazebo. Operator voice is synthesised.',
};
