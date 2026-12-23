// Declared against actual.
//
// The live registry holds what did start, so a name's absence from it says
// nothing on its own: a node that crashed on the way up and a node that is not
// part of this session look the same from there. This panel is the difference:
// which node was supposed to be here, and then what the launcher itself said
// about the graph.

import {declaredStatus, type DeclaredGraph, type SystemGraph} from '../../system';

export function DeclaredPanel(
    {declared, graph}: {declared: DeclaredGraph; graph: SystemGraph|null}) {
  const status = declaredStatus(declared, graph);
  if (status && !status.missing.length && !status.undeclared.length &&
      !declared.diagnostics.length)
    return null;  // every declared node is here and the launcher had no complaint
  const complaints = declared.diagnostics.length;
  return <details className="panel declared">
    <summary>Launch check{!!status?.missing.length &&
        <span className="text-error"> · {status.missing.length} never started</span>}
      {complaints > 0 && ` · ${complaints} launcher message${complaints === 1 ? '' : 's'}`}
    </summary>
    {!status && <p className="declared-counts">No registry yet — nothing to compare against.</p>}
    <div className="declared-body">
      {!!status?.missing.length && <ul className="declared-nodes">
        {status.missing.map(node => <li key={node.name} className="warn">
          <b>{node.name}</b>
          <code>{node.target || '—'}</code>
          <span>declared, never registered — it crashed at startup, or its
            binary is missing</span>
        </li>)}
      </ul>}
      {!!status?.undeclared.length && <ul className="declared-nodes">
        {status.undeclared.map(node => <li key={node.name}>
          <b>{node.name}</b>
          <code>{node.target || '—'}</code>
          <span>running but not declared — started outside the launcher</span>
        </li>)}
      </ul>}
      {declared.diagnostics.length > 0 &&
       <ul className="diagnostics">{declared.diagnostics.map(
           (diagnostic, i) => <li key={i} className={diagnostic.severity}>
             <em>{diagnostic.severity}</em>
             <code>{diagnostic.subject}</code>
             <span>{diagnostic.message}</span>
           </li>)}</ul>}
    </div>
  </details>;
}
