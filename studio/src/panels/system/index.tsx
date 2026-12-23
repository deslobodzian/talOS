// The system panel: every node beside one node's wiring, with every topic
// underneath. The old SystemTab reading its data through useSystem().

import {useMemo, useState} from 'react';

import {useSystem} from '../../data/hooks';
import {liveNodeCount} from '../../data/freshness';
import {graphVersionMismatch, topicHealthOf} from '../../system';
import {EmptyState} from '../../ui/primitives';
import {GraphFreshnessNotice} from '../../ui/FreshnessNotice';
import type {PanelDefinition} from '../types';
import './system.css';
import {DeclaredPanel} from './DeclaredPanel';
import {GraphVersionNotice} from './GraphVersionNotice';
import {NodeCard} from './NodeCard';
import {TopicTable} from './TopicTable';
import {Wiring} from './Wiring';

export type SystemConfig = Record<string, never>;

const defaultConfig: SystemConfig = {};
const parseConfig = (_raw: unknown): SystemConfig => ({});

function NoSystem({error}: {error: string}) {
  if (graphVersionMismatch(error)) return <GraphVersionNotice/>;
  return <EmptyState>
    {error ? error :
             'No system graph yet. Connect to a robot bridge, or start demo data to explore the viewer.'}
  </EmptyState>;
}

function SystemPanel() {
  const system = useSystem();
  const [filter, setFilter] = useState('');
  const [picked, setPicked] = useState<string|null>(null);
  const graph = system.graph;

  const nodes = useMemo(() => {
    if (!graph) return [];
    const needle = filter.trim().toLowerCase();
    // Stopped nodes first: they are what someone opens this page for.
    return [...graph.nodes].sort((a, b) => Number(a.alive) - Number(b.alive)).filter(
        node => !needle || node.name.toLowerCase().includes(needle) ||
            node.target.toLowerCase().includes(needle) ||
            node.sources.some(s => s.name.toLowerCase().includes(needle)));
  }, [graph, filter]);

  const troubled = useMemo(() => {
    if (!graph) return 0;
    const health = topicHealthOf(graph);
    return graph.topics.filter(t => ['orphaned', 'lossy'].includes(health(t))).length;
  }, [graph]);

  if (!graph) return <div className="system"><NoSystem error={system.error}/></div>;

  const selected = (picked ? nodes.find(n => n.name === picked) : null) ??
      nodes[0] ?? null;

  return <div className="system">
    <div className="system-toolbar">
      <input aria-label="Filter nodes and topics" className="search"
             placeholder="Filter nodes, targets, topics…" value={filter}
             onChange={e => setFilter(e.target.value)}/>
      <div className="system-counts">
        <span className={system.stale ? 'text-warn' : undefined}>
          {liveNodeCount(system) ?? '?'}/{graph.nodes.length} nodes live
          {system.stale && ' · STALE'}
        </span>
        {system.declared &&
         <span>{system.declared.nodes.length} declared</span>}
        {!graph.registry.available &&
         <span className="text-warn">registry unavailable — no node has started</span>}
        {system.error && <span className="text-warn">{system.error}</span>}
        {system.declaredError &&
         <span className="text-warn">{system.declaredError}</span>}
      </div>
    </div>
    <GraphFreshnessNotice/>

    {system.declared &&
     <DeclaredPanel declared={system.declared} graph={graph}/>}

    <section className="panel nodes">
      <div className="panel-heading">
        <h2>Nodes</h2>
      </div>
      <div className="node-grid">
        {nodes.map(node => <NodeCard key={`${node.name}:${node.generation}`}
                                     graph={graph} node={node}
                                     stale={system.stale}
                                     rates={system.rates}
                                     selected={selected?.name === node.name}
                                     onSelect={() => setPicked(node.name)}/>)}
        {!nodes.length && <EmptyState>No node matches that filter.</EmptyState>}
      </div>
    </section>

    <section className="panel wiring-panel">
      <div className="panel-heading">
        <h2>Wiring{selected && <span className="handle"> · {selected.name}</span>}</h2>
      </div>
      {selected ? <Wiring graph={graph} node={selected} stale={system.stale}
                          rates={system.rates}/> :
                  <EmptyState>Select a node.</EmptyState>}
    </section>

    <details className="panel topics" open={filter.trim() !== '' || undefined}>
      <summary>All {graph.topics.length} topics{troubled > 0 &&
          <span className="text-warn"> · {troubled} with a problem</span>}</summary>
      <TopicTable graph={graph} rates={system.rates} filter={filter}
                  onPickNode={setPicked}/>
    </details>
  </div>;
}

export const systemPanel: PanelDefinition<SystemConfig> = {
  id: 'system',
  title: 'System',
  category: 'System',
  description: 'Nodes, wiring and topic health from the live registry.',
  defaultConfig,
  parseConfig,
  component: SystemPanel,
  recorded: false,
  liveOnlyReason: 'Live-only: System reads the live shared-memory registry (node heartbeats, wiring and topic rates), which is not stored in .tlog recordings. Use Session or Health for recorded process history and declared graphs.'
};

export {NodeCard, Wiring, TopicTable, DeclaredPanel, GraphVersionNotice};
