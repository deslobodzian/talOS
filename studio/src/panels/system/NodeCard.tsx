// A single node card: liveness, cadence, dispatch count, who drives its
// subsystem (and whether the devices flush is holding back outputs it set
// while nobody does), and what its wake channel lost (quiet at zero). Pure at
// render (data arrives as props), so react-dom/server can render it in tests.
// `stale`: the graph is last-known, so liveness is unknown.

import {nodeLiveness} from '../../data/freshness';
import {deliveryLoss, drivenByLine, isSubscriber, outputsHeld, rateKey,
        type DeliveryCounter, type SystemGraph, type SystemNode} from '../../system';
import {duration, hertz, integer, staleness} from '../../ui/formatters';
import {Badge, StatusDot} from '../../ui/primitives';

// Each delivery counter as the card names it: what a person would look for.
const DELIVERY_LABELS: Record<DeliveryCounter, string> = {
  wake_failures: 'LOST WAKES',
  stalled_arms: 'STALLED ARMS',
  wake_fallbacks: 'POLLING',
  requests_skipped: 'SKIPPED REQUESTS'
};

export function NodeCard(
    {graph, node, stale, rates, selected, onSelect}: {
      graph: SystemGraph; node: SystemNode; stale: boolean;
      rates: Record<string, number>;
      selected: boolean;
      onSelect: () => void;
    }) {
  const publishes = node.sources.filter(s => s.kind === 'SENDER');
  const subscribes = node.sources.filter(s => isSubscriber(s.kind));
  const timers = node.sources.filter(s => s.kind === 'TIMER');

  // The node's own cadence. A loop node's timers are the honest answer; the
  // hardware node has none -- it drives its own tick -- so fall back to the
  // fastest thing it publishes rather than reporting no rate for the one
  // process whose rate matters most.
  const busiest = (timers.length ? timers : node.sources)
                      .map(s => rates[rateKey(node.name, s.id)])
                      .filter((r): r is number => r !== undefined && Number.isFinite(r))
                      .sort((a, b) => b - a)[0];
  const lost = deliveryLoss(node);
  const liveness = nodeLiveness(node, {stale});
  const held = outputsHeld(node, liveness === 'live');
  const driver = drivenByLine(node, liveness === 'live');
  const age = staleness(graph, node);

  return <button
      className={'node-card' + (selected ? ' selected' : '') +
                 (liveness === 'stopped' ? ' dead' : '')}
      onClick={onSelect} aria-pressed={selected}>
    <div className="node-card-head">
      <StatusDot active={liveness === 'live'}/>
      <b>{node.name}</b>
      {node.simulation && <Badge tone="sim">SIM</Badge>}
      {node.replay && <Badge>REPLAY</Badge>}
      {liveness === 'stopped' && <Badge tone="dead">STALE</Badge>}
      {liveness === 'unknown' &&
       <Badge>{`UNKNOWN · last known ${node.alive ? 'alive' : 'stopped'}`}</Badge>}
      {lost.map(([key, count]) =>
           <Badge key={key} tone="loss">{`${DELIVERY_LABELS[key]} ${integer(count)}`}</Badge>)}
    </div>
    {selected && <code>{node.target || '—'}</code>}
    <dl>
      {selected && <>
        <div><dt>pid</dt><dd>{node.pid}</dd></div>
        <div><dt>pub / sub</dt><dd>{publishes.length} / {subscribes.length}</dd></div>
        <div><dt>dispatches</dt><dd>{integer(node.dispatch_count)}</dd></div>
      </>}
      <div><dt>loop</dt><dd>{hertz(busiest)}</dd></div>
      <div><dt>seen</dt><dd>{
          !Number.isFinite(age) ? '—' : age <= 0 ? 'now' : duration(age) + ' ago'
      }</dd></div>
      {driver !== null &&
       <div className="driven-by"><dt>driven by</dt><dd className={
           held ? 'held' :
           node.selections.some(s => s.selected !== null) ? 'driving' : 'idle'
       }>{driver}</dd></div>}
    </dl>
    {held &&
     <small className="warn">
       update() sets outputs in ticks with no live target, so each goes out
       neutral: publish a lane this mode's target policy lists, and set
       outputs from what this tick's get() returned.
     </small>}
    {node.declared_sources > node.sources.length &&
     <small className="warn">
       {node.declared_sources - node.sources.length} more sources than the
       registry slot holds
     </small>}
  </button>;
}
