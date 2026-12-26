import { Action, MissionState, PowerSupply } from '../ros/types';
import type { Battery } from './session';

/** Below this the console warns; the robot has a limit of its own. */
const LOW_BATTERY = 20;

const ACTIONS: Record<number, string> = {
  [Action.UNKNOWN]: 'Not understood',
  [Action.GO_TO]: 'Go to',
  [Action.EXPLORE]: 'Explore',
  [Action.STOP]: 'Stop',
  [Action.PAUSE]: 'Pause',
  [Action.RESUME]: 'Resume',
  [Action.REMEMBER]: 'Remember',
  [Action.STATUS]: 'Status',
  [Action.LIST_PLACES]: 'List places',
  [Action.WHERE]: 'Where is',
  [Action.SCHEDULE]: 'Schedule',
  [Action.SWEEP]: 'Sweep',
  [Action.RETURN_HOME]: 'Return home',
  [Action.PATROL]: 'Patrol',
  [Action.CHARGE]: 'Charge',
  [Action.FOLLOW]: 'Follow',
  [Action.DELIVER]: 'Deliver a box',
};

const STATES: Record<number, { label: string; tone: string }> = {
  [MissionState.IDLE]: { label: 'Idle', tone: 'neutral' },
  [MissionState.NAVIGATING]: { label: 'Navigating', tone: 'active' },
  [MissionState.EXPLORING]: { label: 'Exploring', tone: 'explore' },
  [MissionState.HANDLING]: { label: 'Handling a box', tone: 'active' },
  [MissionState.PAUSED]: { label: 'Paused', tone: 'warn' },
  [MissionState.SUCCEEDED]: { label: 'Succeeded', tone: 'good' },
  [MissionState.FAILED]: { label: 'Failed', tone: 'bad' },
  [MissionState.DOCKING]: { label: 'Docking', tone: 'active' },
  [MissionState.CHARGING]: { label: 'Charging', tone: 'good' },
  [MissionState.UNDOCKING]: { label: 'Undocking', tone: 'active' },
  [MissionState.FOLLOWING]: { label: 'Following', tone: 'active' },
};

export const actionLabel = (action: number): string => ACTIONS[action] ?? `Action ${action}`;

export const missionState = (state: number): { label: string; tone: string } =>
  STATES[state] ?? { label: `State ${state}`, tone: 'neutral' };

export function batteryLabel({ percent, status }: Battery): { label: string; tone: string } {
  if (status === PowerSupply.CHARGING) return { label: 'Charging', tone: 'good' };
  if (status === PowerSupply.FULL) return { label: 'Full', tone: 'good' };
  return percent <= LOW_BATTERY
    ? { label: 'Low battery', tone: 'bad' }
    : { label: 'On battery', tone: 'neutral' };
}

export const clock = (time: number): string =>
  new Date(time).toLocaleTimeString('en-GB', { hour12: false });
