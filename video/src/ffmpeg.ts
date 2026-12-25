// ffmpeg from the voice-rover image (or FILM_FFMPEG=/path/to/ffmpeg). All paths are relative to
// video/, which is what the container sees.
import { spawnSync } from 'node:child_process';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

export const VIDEO = resolve(dirname(fileURLToPath(import.meta.url)), '..');

export function ffmpeg(args: string[]): string {
  const local = process.env['FILM_FFMPEG'];
  const [command, prefix] = local
    ? [local, []]
    : [
        'docker',
        ['run', '--rm', '--cpus', process.env['FILM_CPUS'] ?? '1.5', '--memory', '1g',
          '-v', `${VIDEO}:/v`, '-w', '/v', '--entrypoint', 'ffmpeg', 'voice-rover:jazzy'],
      ];
  const run = spawnSync(command, [...prefix, '-hide_banner', '-nostdin', '-y', ...args], {
    cwd: VIDEO,
    encoding: 'utf8',
    maxBuffer: 1 << 26,
  });
  if (run.status !== 0) {
    throw new Error(`ffmpeg failed:\n${(run.stderr ?? String(run.error)).slice(-2000)}`);
  }
  return run.stderr;
}
