// Panel-to-shell navigation. A panel never imports the shell (that would be a
// cycle through the registry); instead the shell provides a small navigation
// context and panels consume it. The default is a no-op, so a panel renders
// fine standalone -- including under react-dom/server in tests.

import {createContext, useContext} from 'react';

import type {AddChannelToPlotStatus} from './tree';

export type PlotChannelStatus = AddChannelToPlotStatus;

export type PanelNavigation = {
  // Ensure a panel of this type is visible on the active page, adding it if
  // necessary.
  openPanel(panelId: string): void;
  // Add a channel to the active/first Plot panel on the current page (opening
  // a Plot panel if none exists) without duplicating it.
  plotChannel(channel: string): PlotChannelStatus;
  // Channels currently plotted on the active page, for live "In plot" states.
  plottedChannels: ReadonlySet<string>;
  // Focus/select a specific panel instance (used on narrow screens and keyboard flows).
  focusPanel?: (instanceId: string) => void;
};

const EMPTY_PLOTTED: ReadonlySet<string> = new Set<string>();

const PanelNavigationContext = createContext<PanelNavigation>({
  openPanel: () => {},
  plotChannel: () => 'added',
  plottedChannels: EMPTY_PLOTTED,
  focusPanel: () => {}
});

export const PanelNavigationProvider = PanelNavigationContext.Provider;

export function usePanelNavigation(): PanelNavigation {
  return useContext(PanelNavigationContext);
}
