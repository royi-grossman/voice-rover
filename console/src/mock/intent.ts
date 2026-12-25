import { Action } from '../ros/types';

export interface Intent {
  action: number;
  place: string;
  confidence: number;
}

const tidy = (name: string): string =>
  name
    .trim()
    .replace(/^the /, '')
    .replace(/^area ([a-z])$/, (_, letter: string) => `area ${letter.toUpperCase()}`)
    .replace(/^(charger|dock|charging)$/, 'charging station');

/** A small stand-in for the robot's intent parser, good enough to drive the simulation. */
export function parseIntent(text: string): Intent {
  const t = text
    .toLowerCase()
    .replace(/[.!?,]/g, '')
    .trim();
  const hit = (action: number, place = '', confidence = 0.96): Intent => ({
    action,
    place,
    confidence,
  });
  // Stop wins over everything else in the sentence.
  if (/\b(stop|halt|cancel)\b/.test(t)) return hit(Action.STOP, '', 0.99);
  if (/\b(pause|wait|hold on)\b/.test(t)) return hit(Action.PAUSE);
  if (/\b(resume|continue|carry on)\b/.test(t)) return hit(Action.RESUME);
  if (/\b(return|go|come) (back )?home\b/.test(t)) return hit(Action.RETURN_HOME);
  const remember = /\b(?:remember|save|call) (?:this|here)(?: place)?(?: as)? (.+)$/.exec(t);
  if (remember) return hit(Action.REMEMBER, tidy(remember[1]!), 0.91);
  if (/^(?:please )?(?:go )?(?:and )?(?:re)?charge(?: yourself| your battery)?$/.test(t)) {
    return hit(Action.CHARGE);
  }
  const goTo = /\b(?:go|drive|move|head|take me|navigate) (?:back )?to (.+)$/.exec(t);
  if (goTo) return hit(Action.GO_TO, tidy(goTo[1]!), 0.93);
  if (/\bexplore\b/.test(t)) return hit(Action.EXPLORE);
  if (/\b(where are you|status|what are you doing)\b/.test(t)) return hit(Action.STATUS);
  if (/\b(places|what do you know|list)\b/.test(t)) return hit(Action.LIST_PLACES, '', 0.9);
  return hit(Action.UNKNOWN, '', 0.24);
}
