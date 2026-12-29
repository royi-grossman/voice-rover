import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  clipCaptions, planShots, resolve, schedule, simTime, sourceFrame, toSrt, type ShotSpec, type Utterance,
} from '../src/timeline.ts';

const anchors = { 'run.start': 0, 'run.end': 300, 'go.found': 120, 'go.speech_start': 10 };

test('anchor expressions', () => {
  assert.equal(resolve('go.found', anchors), 120);
  assert.equal(resolve('go.found - 2.5', anchors), 117.5);
  assert.equal(resolve('go.speech_start+1', anchors), 11);
  assert.throws(() => resolve('stop.still', anchors), /no moment "stop.still"/);
  assert.throws(() => resolve('12', anchors), /bad anchor/);
});

test('a long range is sped up by a whole factor and shots follow each other', () => {
  const [a, b] = planShots(
    [
      { id: 'a', layout: 'full', from: 'go.speech_start', to: 'go.speech_start+4' },
      { id: 'b', layout: 'split', from: 'go.speech_start+4', to: 'go.found', duration: 20 },
    ],
    anchors,
  );
  assert.deepEqual([a!.first, a!.frames, a!.speed], [0, 120, 1]);
  assert.equal(b!.first, 120);
  assert.equal(b!.speed, 5); // 106 s in 20 s
  assert.equal(b!.frames, Math.floor((106 / 5) * 30));
  assert.equal(simTime(b!, 30), 14 + 5);
});

test('a range barely longer than wanted keeps its end in real time', () => {
  const [s] = planShots(
    [{ id: 'a', layout: 'full', from: 'go.found-12', to: 'go.found', duration: 10 }],
    anchors,
  );
  assert.equal(s!.speed, 1);
  assert.equal(s!.simFrom, 110);
});

test('source frames are clamped and rounded', () => {
  assert.equal(sourceFrame(12.0, 10, 30, 100), 60);
  assert.equal(sourceFrame(9, 10, 30, 100), 0);
  assert.equal(sourceFrame(99, 10, 30, 100), 99);
  assert.equal(sourceFrame(10 + 7 * (8 / 30), 10, 30 / 8, 100), 7);
});

const say = (who: 'operator' | 'robot', start: number, end: number, seconds: number): Utterance => ({
  who, start, end, text: 'go to area c', wav: 'x.wav', wav_start_s: 0.2, wav_end_s: 0.2 + seconds,
});

test('operator speech is aligned by its end, robot speech by its start, without overlap', () => {
  const specs: ShotSpec[] = [{ id: 'a', layout: 'full', from: 'go.speech_start-2', to: 'go.speech_start+10' }];
  const shots = planShots(specs, anchors);
  const { audio, captions } = schedule(shots, [say('operator', 10, 11.2, 1.5), say('robot', 11.0, 14, 3)]);
  assert.ok(Math.abs(audio[0]!.at - (3.2 - 1.5)) < 1e-9);
  assert.ok(Math.abs(audio[1]!.at - 3.3) < 1e-9); // pushed after the operator
  assert.equal(captions[0]!.text, 'Go to area C.');
  assert.ok(captions[0]!.end <= captions[1]!.start);
  assert.match(toSrt(captions), /^1\n00:00:01,700 --> /);
});

test('sped up shots are silent and caption only the robot', () => {
  const shots = planShots(
    [{ id: 'a', layout: 'full', from: 'go.speech_start', to: 'go.found', duration: 11 }],
    anchors,
  );
  const { audio, captions } = schedule(shots, [say('operator', 20, 21, 1), say('robot', 60, 62, 2)]);
  assert.equal(audio.length, 0);
  assert.equal(captions.length, 1);
  assert.equal(captions[0]!.start, 5);
});

test('a shot of another film keeps to its own clock and captions', () => {
  const all = { ...anchors, 'delivery.start': 0, 'delivery.end': 90, 'delivery.order': 2, 'delivery.lifted': 62 };
  const [order, pick] = planShots(
    [
      { id: 'order', layout: 'full', clip: 'delivery', from: 'delivery.order', to: 'delivery.order+6' },
      { id: 'pick', layout: 'full', clip: 'delivery', from: 'delivery.order+6', to: 'delivery.lifted', duration: 9 },
    ],
    all,
  );
  const words: [number, string][] = [[2, 'Person: Bring the red box to area B.'], [30, 'Robot: Picking it up'], [31, 'Person: hm']];
  assert.deepEqual(clipCaptions(order!, words).map((c) => [c.who, c.text, c.start]), [['operator', 'Bring the red box to area B.', 0]]);
  assert.equal(pick!.speed, 6);
  assert.deepEqual(clipCaptions(pick!, words).map((c) => c.who), ['robot']);
  // Speech of the filmed run at the same number of seconds does not leak into it.
  const speech = [{ who: 'robot', wav: 'x', text: 'no', start: 4, end: 5, wav_start_s: 0, wav_end_s: 1 }] as Utterance[];
  assert.equal(schedule([order!], speech).audio.length, 0);
});
