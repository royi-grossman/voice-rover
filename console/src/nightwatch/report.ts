/** What rover_nightwatch publishes on /night_patrol/report: the latest visit of every place. */

import type { PlaceVisit } from '../ros/types';

/** Hours and minutes where the console is. */
export const timeOf = ({ taken }: PlaceVisit): string =>
  new Date(taken.sec * 1000).toTimeString().slice(0, 5);

export function summary({ visit, compared, appeared, gone }: PlaceVisit): string {
  if (!compared) return visit === 1 ? 'first visit' : 'seen from too differently to compare';
  if (appeared.length === 0 && gone.length === 0) return 'no change found';
  const parts = [];
  if (appeared.length > 0) parts.push(`${appeared.length} new`);
  if (gone.length > 0) parts.push(`${gone.length} gone`);
  return parts.join(', ');
}
