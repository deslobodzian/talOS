// Top-level React ErrorBoundary for the Autonomous Path Builder so runtime
// rendering faults fail safely into a recoverable UI instead of a blank page.

import React from 'react';
import {IconChevronDown} from './Icons';

export interface ErrorBoundaryProps {
  children: React.ReactNode;
  onReload?: () => void;
}

interface ErrorBoundaryState {
  error: Error | null;
}

export class ErrorBoundary extends React.Component<
  ErrorBoundaryProps,
  ErrorBoundaryState
> {
  state: ErrorBoundaryState = {error: null};

  static getDerivedStateFromError(error: Error): ErrorBoundaryState {
    return {error};
  }

  componentDidCatch(error: Error): void {
    // Keep diagnostic trace in devtools without crashing error recovery.
    console.error('[AutoBuilder] Uncaught UI error:', error);
  }

  private handleReload = () => {
    if (this.props.onReload) {
      this.setState({error: null});
      this.props.onReload();
      return;
    }
    if (typeof window !== 'undefined' && window.location) {
      window.location.reload();
    }
  };

  render(): React.ReactNode {
    const {error} = this.state;
    if (!error) return this.props.children;

    return (
      <div
        className="error-boundary-shell"
        role="alert"
        data-testid="error-boundary-fallback"
      >
        <div className="error-boundary-card">
          <h1 className="error-boundary-title">
            Auto Builder ran into an unexpected error
          </h1>
          <p className="error-boundary-copy">
            Your saved files on disk were not modified. Reload Auto Builder to
            recover your workspace cleanly.
          </p>
          <details className="collapsible-box error-boundary-details">
            <summary className="collapsible-toggle">
              <span className="section-title">Error details</span>
              <IconChevronDown size={14} />
            </summary>
            <div className="collapsible-body">
              <pre className="code-block" tabIndex={0}>
                {error.message || String(error)}
              </pre>
            </div>
          </details>
          <div className="error-boundary-actions">
            <button
              type="button"
              className="btn btn-primary"
              onClick={this.handleReload}
              data-testid="error-boundary-reload"
            >
              Reload Auto Builder
            </button>
          </div>
        </div>
      </div>
    );
  }
}
