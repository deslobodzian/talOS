import type {Snapshot} from '../core';
import type {PlaybackState} from './types';

// One batch in flight; the render cache and this staging ring share the same
// retention bound. History lost to a stalled UI is explicit, never queued forever.
export const UPDATE_CAPACITY = 30000;
export class WorkerUpdateStream {
  private frames: Snapshot[] = [];
  private columnar: {message: object; transfer?: Transferable[]}|null = null;
  private latest = new Map<string, object>();
  private reset = false;
  private inFlight = false;
  dropped = 0;
  coalesced = 0;

  constructor(private readonly send: (message: object, transfer?: Transferable[]) => void) {}

  push<T extends {type: string; frames?: Snapshot[]; reset?: boolean}>(
      message: T, transfer?: Transferable[]) {
    if (message.type === 'columnar') {
      this.frames = [];
      this.reset = false;
      this.columnar = {message, transfer};
    } else if (message.type === 'frames') {
      if (message.reset) {
        this.frames = [];
        this.columnar = null;
        this.reset = true;
      }
      this.frames.push(...message.frames!);
      if (this.frames.length > UPDATE_CAPACITY) {
        const excess = this.frames.length - UPDATE_CAPACITY;
        this.frames.splice(0, excess);
        this.dropped += excess;
      }
    } else {
      if (this.latest.has(message.type)) this.coalesced++;
      this.latest.set(message.type, message);
    }
  }

  ack() { this.inFlight = false; }

  flush() {
    if (this.inFlight ||
        (!this.columnar && !this.reset && !this.frames.length && !this.latest.size))
      return;
    const messages = [...this.latest.values()];
    this.latest.clear();
    let transfer: Transferable[]|undefined;
    let flushedFrames: Snapshot[]|null = null;
    if (this.columnar !== null) {
      messages.unshift(this.columnar.message);
      transfer = this.columnar.transfer;
      this.columnar = null;
    } else if (this.reset || this.frames.length) {
      flushedFrames = this.frames.splice(0, 2000);
      messages.unshift({type: 'frames', frames: flushedFrames, reset: this.reset});
      this.reset = false;
    }
    // Keep LIVE_STREAMING playback.cursor_ns monotonic with any newer frames
    // flushed in the same batch so a throttled playback update staged while a
    // prior batch was in flight never rewinds the main-thread store cursor.
    if (flushedFrames && flushedFrames.length > 0) {
      const newestTs = flushedFrames[flushedFrames.length - 1].timestamp_ns;
      const newestBig = BigInt(newestTs);
      for (let i = 1; i < messages.length; i++) {
        const msg = messages[i] as {type?: string; state?: PlaybackState};
        if (msg.type !== 'playback' || !msg.state || msg.state.mode !== 'LIVE_STREAMING') {
          continue;
        }
        const cur = msg.state.cursor_ns;
        if (cur === null || BigInt(cur) < newestBig) {
          const bounds = msg.state.bounds;
          const nextBounds = bounds ?
              (BigInt(bounds.end) < newestBig ? {...bounds, end: newestTs} : bounds) :
              {start: flushedFrames[0].timestamp_ns, end: newestTs};
          const clock = msg.state.clock_ns;
          const nextClock = clock !== null && clock !== undefined &&
                  BigInt(clock) < newestBig ?
              newestTs :
              clock;
          messages[i] = {
            ...msg,
            state: {
              ...msg.state,
              cursor_ns: newestTs,
              ...(nextClock !== undefined ? {clock_ns: nextClock} : {}),
              bounds: nextBounds
            }
          };
        }
      }
    }
    this.inFlight = true;
    try {
      this.send(
          {type: 'updates', messages, dropped: this.dropped, coalesced: this.coalesced},
          transfer);
    } catch (error) {
      this.inFlight = false;
      throw error;
    }
  }
}
