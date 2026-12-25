import { Action } from '../ros/types';

export interface Intent {
  action: number;
  place: string;
  confidence: number;
  stops: string[];
}

const tidy = (name: string): string =>
  name
    .trim()
    .replace(/^the /, '')
    .replace(/^area ([a-z])$/, (_, letter: string) => `area ${letter.toUpperCase()}`)
    .replace(/^(charger|dock|charging)$/, 'charging station');

/** "areas A, B and then home" -> area A, area B, home */
const places = (text: string): string[] =>
  text
    .split(/(?:\s*(?:,|\b(?:and|then)\b))+\s*/)
    .map((item) => item.replace(/^(?:go )?(?:back )?(?:to )?/, '').replace(/^areas /, 'area '))
    .filter((item) => item !== '')
    .map((item) => tidy(/^[a-d]$/.test(item) ? `area ${item}` : item));

/** A small stand-in for the robot's intent parser, good enough to drive the simulation. */
export function parseIntent(text: string): Intent {
  const spoken = text.toLowerCase().replace(/[.!?]/g, '').trim();
  const t = spoken.replace(/,/g, '');
  const hit = (action: number, place = '', confidence = 0.96): Intent => ({
    action,
    place,
    confidence,
    stops: [],
  });
  // Stop wins over everything else in the sentence.
  if (/\b(stop|halt|cancel)\b/.test(t)) return hit(Action.STOP, '', 0.99);
  if (/\b(pause|wait|hold on)\b/.test(t)) return hit(Action.PAUSE);
  if (/\b(resume|continue|carry on)\b/.test(t)) return hit(Action.RESUME);
  // Charging and other places in one order: the robot says it cannot, and stays where it is.
  if (/\b(?:re)?charge\b/.test(t) && /\b(?:patrol|home|explore|area [a-z])\b/.test(t)) {
    return { ...hit(Action.UNKNOWN, '', 0.6), stops: ['charge'] };
  }
  const patrol = /^patrol(?: (?!(?:the|all)\b)(.+))?/.exec(spoken);
  if (patrol) {
    const stops = places(patrol[1] ?? '');
    return { ...hit(Action.PATROL, stops[0]), stops };
  }
  const tour = /\b(?:go|drive|move|head|take me|navigate) (?:back )?to (.+)$/.exec(spoken);
  const stops = tour ? places(tour[1]!) : [];
  if (stops.length > 1) return { ...hit(Action.GO_TO, stops[0], 0.93), stops };
  if (/\b(return|go|come) (back )?home\b/.test(t)) return hit(Action.RETURN_HOME);
  const remember = /\b(?:remember|save|call) (?:this|here)(?: place)?(?: as)? (.+)$/.exec(t);
  if (remember) return hit(Action.REMEMBER, tidy(remember[1]!), 0.91);
  if (/^(?:please )?(?:go )?(?:and )?(?:re)?charge(?: yourself| your battery)?$/.test(t)) {
    return hit(Action.CHARGE);
  }
  const goTo = /\b(?:go|drive|move|head|take me|navigate) (?:back )?to (.+)$/.exec(t);
  if (goTo) return hit(Action.GO_TO, tidy(goTo[1]!), 0.93);
  if (/\bfollow (me|him|her|them|(that|the|this) (person|man|woman))\b/.test(t)) {
    return hit(Action.FOLLOW);
  }
  if (/\bexplore\b/.test(t)) return hit(Action.EXPLORE);
  if (/\b(where are you|status|what are you doing)\b/.test(t)) return hit(Action.STATUS);
  if (/\b(places|what do you know|list)\b/.test(t)) return hit(Action.LIST_PLACES, '', 0.9);
  return hit(Action.UNKNOWN, '', 0.24);
}
