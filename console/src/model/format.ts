import { Action, MissionState } from '../ros/types';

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
  [Action.RETURN_HOME]: 'Return home',
  [Action.FOLLOW]: 'Follow',
};

const STATES: Record<number, { label: string; tone: string }> = {
  [MissionState.IDLE]: { label: 'Idle', tone: 'neutral' },
  [MissionState.NAVIGATING]: { label: 'Navigating', tone: 'active' },
  [MissionState.EXPLORING]: { label: 'Exploring', tone: 'explore' },
  [MissionState.PAUSED]: { label: 'Paused', tone: 'warn' },
  [MissionState.SUCCEEDED]: { label: 'Succeeded', tone: 'good' },
  [MissionState.FAILED]: { label: 'Failed', tone: 'bad' },
  [MissionState.FOLLOWING]: { label: 'Following', tone: 'active' },
};

export const actionLabel = (action: number): string => ACTIONS[action] ?? `Action ${action}`;

export const missionState = (state: number): { label: string; tone: string } =>
  STATES[state] ?? { label: `State ${state}`, tone: 'neutral' };

export const clock = (time: number): string =>
  new Date(time).toLocaleTimeString('en-GB', { hour12: false });
