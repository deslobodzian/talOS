// Channel-name helpers shared by panels that display telemetry channel names.
//
// Telemetry names a channel without its leading slash and joins nested fields
// with slashes: `<owner>/<role>/<leaf...>` (see data/discovery.ts). Two views
// of one name keep the same convention everywhere instead of each panel
// re-deriving it.

import type {ChannelInfo} from '../data/types';
import {ChannelKind} from '../generated/talos/telemetry/channel-kind';

export type ValueKind = 'boolean' | 'enum' | 'numeric';

// How to render one channel's reading. Enum channels declare labels. The
// declared kind decides between a flag and a number, so match number 1 is not
// "on"; a source that does not say falls back to a unitless exact 0 or 1.
export function valueKind(info: ChannelInfo, value: number|undefined): ValueKind {
  if (info.labels.length > 0) return 'enum';
  if (value !== 0 && value !== 1) return 'numeric';
  const flag = info.kind === undefined ? !info.unit : info.kind === ChannelKind.Bool;
  return flag ? 'boolean' : 'numeric';
}

export const isIntegerChannel = (info: ChannelInfo): boolean =>
    info.kind === ChannelKind.Int || info.kind === ChannelKind.UInt;

// The leaf: the last `/`-separated segment.
// `shooter/state/target_velocity_rps` -> `target_velocity_rps`.
export function channelLeaf(name: string): string {
  const slash = name.lastIndexOf('/');
  return slash === -1 ? name : name.slice(slash + 1);
}

// The display name: everything after the `owner/role` prefix.
// `shooter/state/flywheel_velocity_rps` -> `flywheel_velocity_rps`;
// `drivetrain/state/module0/distance_m` -> `module0/distance_m`.
export function channelDisplayName(name: string): string {
  const first = name.indexOf('/');
  if (first === -1) return name;
  const second = name.indexOf('/', first + 1);
  return second === -1 ? name.slice(first + 1) : name.slice(second + 1);
}
