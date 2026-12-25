import { readdirSync, readFileSync } from 'node:fs';
import { join } from 'node:path';
import { describe, expect, it } from 'vitest';
import { TOPICS } from '../src/ros/types';

const root = join(import.meta.dirname, '..');
const launch = readFileSync(join(root, '../src/rover_bringup/launch/rosbridge.launch.py'), 'utf8');

/** The console's own code; the mock stands in for the robot, so its topics do not count. */
const source = readdirSync(join(root, 'src'), { recursive: true, encoding: 'utf8' })
  .filter((file) => /\.tsx?$/.test(file) && !/^mock[\\/]/.test(file))
  .map((file) => readFileSync(join(root, 'src', file), 'utf8'))
  .join('\n');

const allowed = (list: string): string[] => {
  const body = new RegExp(`^${list} = \\[([^\\]]*)\\]`, 'm').exec(launch)?.[1] ?? '';
  return [...body.matchAll(/"([^"]+)"/g)].map((match) => match[1]!).sort();
};

const used = (method: string): string[] => {
  const calls = source.matchAll(new RegExp(`transport\\.${method}\\(\\s*'([^']+)'`, 'g'));
  return [...new Set([...calls].map((match) => match[1]!))].sort();
};

describe('what rosbridge allows', () => {
  it('is what the console publishes and subscribes to', () => {
    expect(allowed('PUBLISHED_TOPICS')).toEqual(used('publish'));
    expect(allowed('SUBSCRIBED_TOPICS')).toEqual(used('subscribe'));
  });

  it('covers every topic of the console', () => {
    const both = [...allowed('PUBLISHED_TOPICS'), ...allowed('SUBSCRIBED_TOPICS')];
    expect([...new Set(both)].sort()).toEqual(Object.keys(TOPICS).sort());
  });
});
