/** What rover_nightwatch publishes on /night_patrol/report: the latest visit of every place. */

export interface Visit {
  place: string;
  visit: number;
  time: string;
  /** False on a first visit, or when the robot stood too differently to compare. */
  compared: boolean;
  appeared: [number, number][];
  gone: [number, number][];
  /** Base64 JPEG. */
  photo: string;
}

export function parseReport(data: string): Visit[] {
  try {
    const { places } = JSON.parse(data) as { places?: Partial<Visit>[] };
    return (places ?? []).flatMap((v) =>
      typeof v.place === 'string' && typeof v.photo === 'string'
        ? [
            {
              place: v.place,
              visit: v.visit ?? 1,
              time: v.time ?? '',
              compared: v.compared ?? false,
              appeared: v.appeared ?? [],
              gone: v.gone ?? [],
              photo: v.photo,
            },
          ]
        : [],
    );
  } catch {
    return [];
  }
}

export function summary({ visit, compared, appeared, gone }: Visit): string {
  if (!compared) return visit === 1 ? 'first visit' : 'seen from too differently to compare';
  if (appeared.length === 0 && gone.length === 0) return 'no change found';
  const parts = [];
  if (appeared.length > 0) parts.push(`${appeared.length} new`);
  if (gone.length > 0) parts.push(`${gone.length} gone`);
  return parts.join(', ');
}
