// Dead ends found by driving Studio in a browser: an address that is refused or
// never answers, a reload, palette searches, and readings shown as the wrong
// type (REQ-OPS-23, REQ-OPS-37).

import assert from 'node:assert/strict';
import {test} from 'node:test';
import './dom_shim_preload';

import React, {act} from 'react';
import {createRoot} from 'react-dom/client';
import {renderToStaticMarkup} from 'react-dom/server';

import type {Snapshot} from '../src/core';
import {AlertLevel} from '../src/data/alerts';
import {deriveSourceState} from '../src/data/hooks';
import {parseChannels} from '../src/data/review';
import {TelemetryStore} from '../src/data/store';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import {NO_ANSWER_STATUS, viewerLimitStatus, type PlaybackState} from '../src/data/types';
import {ChannelKind} from '../src/generated/talos/telemetry/channel-kind';
import {subsystemsPanel} from '../src/panels/subsystems';
import {normalizeBridgeUrl} from '../src/shell/bridgeUrl';
import {channelCommands, filterCommands, layoutCommands, panelCommands} from '../src/shell/commands';
import {loadResume, RESUME_KEY, saveResume} from '../src/shell/resume';
import {Shell} from '../src/shell/Shell';
import {SourceChooser} from '../src/shell/SourceChooser';
import {StatusStrip} from '../src/shell/StatusStrip';
import {valueKind} from '../src/ui/channel';
import {copyText} from '../src/ui/clipboard';
import {installDomShim} from './dom_shim';

const noop = () => {};
const URL_A = 'ws://10.0.0.5:5800/telemetry';
const playback = (over: Partial<PlaybackState>): PlaybackState => ({
  ...createStaticStudio({}).source.playback, bounds: null, cursor_ns: null, ...over
});

function frame(channels: Record<string, number>, over: Partial<Snapshot>): Snapshot {
  return {
    stream_id: '1', sequence_id: '1', timestamp_ns: '1000000000', dictionary_id: 1,
    chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels, units: Object.fromEntries(Object.keys(channels).map(n => [n, ''])),
    labels: {}, ...over
  };
}

test('an address with characters no host has is refused by Studio, not left to the browser', () => {
  for (const bad of ['not a host!!', 'ws://ho!st:5800/telemetry', 'robot$', '-robot'])
    assert.equal(normalizeBridgeUrl(bad), null, bad);
  for (const good of ['10.0.0.5', 'robot.local', 'my_robot-2:5800', '[::1]:5800', 'localhost'])
    assert.notEqual(normalizeBridgeUrl(good), null, good);
});

test('a bridge that never answers says so and leaves the address correctable', () => {
  const render = (status: string, url: string, addressError = '') => renderToStaticMarkup(
      <SourceChooser source={deriveSourceState(playback({connection: 'connecting', status}), 'live')}
                     url={url} attemptedUrl={URL_A} addressError={addressError} review={false}
                     workspaceSummary="" onUrl={noop} onConnect={noop} onDemo={noop}
                     onReview={noop} onImportLogClick={noop} onViewWorkspace={noop}/>);
  const submit = (html: string) => /<button type="submit"[^>]*>[^<]*/.exec(html)![0];

  assert.match(submit(render('Connecting', URL_A)), /disabled.*Connecting…/);
  const unanswered = render(NO_ANSWER_STATUS, URL_A);
  assert.match(unanswered, /No answer from <code>ws:\/\/10\.0\.0\.5:5800/);
  assert.doesNotMatch(submit(unanswered), /disabled/);
  const full = render(viewerLimitStatus(2, 2), URL_A);
  assert.match(full, /Viewer limit reached: 2 of 2 connected/);
  assert.doesNotMatch(full, /No answer/);
  assert.doesNotMatch(submit(full), /disabled/);
  // Editing the address never renames what is being tried.
  const edited = render('Connecting', '10.0.0.6');
  assert.match(edited, /Connecting to <code>ws:\/\/10\.0\.0\.5:5800/);
  assert.doesNotMatch(submit(edited), /disabled/);
  assert.match(render('Connecting', 'x!', 'Enter a bridge address'),
               /role="alert"><span>Enter a bridge address/);
});

test('a palette search matches whole words across separators and drops scattered letters', () => {
  const commands = [
    ...panelCommands([
      {id: 'field', title: 'Field', category: 'Spatial', description: 'Under the robot on a round field.'},
      {id: 'system', title: 'System', category: 'System', description: 'Processes.'}
    ], noop),
    {id: 'page:s', title: 'Go to page System', run: noop},
    ...channelCommands([{name: 'derived/pose_error_m', unit: 'm'},
                        {name: 'hw/status/battery_v', unit: 'V'}], new Set(), noop)
  ];
  const ids = (query: string) => filterCommands(commands, query).map(c => c.id);
  assert.deepEqual(ids('pose error'), ['channel:derived/pose_error_m']);
  assert.deepEqual(ids('battery'), ['channel:hw/status/battery_v']);
  assert.equal(ids('system page')[0], 'page:s');
  // Letters in order still find a title when nothing matches by word.
  assert.ok(ids('gtps').includes('page:s'));
  // ... but never a channel, whose long names hold almost any letters.
  assert.deepEqual(ids('btv'), []);
});

test('page and panel actions are commands, and the last page cannot be closed', () => {
  const ran: string[] = [];
  const build = (canClosePage: boolean) => layoutCommands({
    pageTitle: 'Robot', canClosePage, panelTitle: 'Field',
    onRenamePage: () => ran.push('rename'), onDuplicatePage: () => ran.push('duplicate'),
    onClosePage: () => ran.push('close page'), onSplit: d => ran.push(`split ${d}`),
    onClosePanel: () => ran.push('close panel')
  });
  for (const query of ['split down', 'close panel', 'rename', 'duplicate', 'close page'])
    filterCommands(build(true), query)[0].run();
  assert.deepEqual(ran, ['split column', 'close panel', 'rename', 'duplicate', 'close page']);
  assert.ok(!build(false).some(c => c.id === 'page-close'));
});

test('the declared kind tells the number 1 from a flag, live and recorded', () => {
  const store = new TelemetryStore(() => {});
  store.ingest([frame({'hw/state/match_number': 1, 'hw/state/enabled': 1}, {
    kinds: {'hw/state/match_number': ChannelKind.UInt, 'hw/state/enabled': ChannelKind.Bool}
  })], true);
  const kinds = Object.fromEntries(store.dictionary().map(c => [c.name, valueKind(c, 1)]));
  assert.deepEqual(kinds, {'hw/state/match_number': 'numeric', 'hw/state/enabled': 'boolean'});

  const recorded = parseChannels({channels: [
    {name: 'n', unit: '', kind: 'uint'}, {name: 'b', unit: '', kind: 'bool'}, {name: 'old', unit: ''}
  ]});
  assert.deepEqual(recorded.map(c => valueKind(c, 1)), ['numeric', 'boolean', 'boolean']);
});

test('Subsystems shows integer channels whole', () => {
  const channels = {'gyro/state/sample_time_ns': 804131881169237, 'gyro/state/yaw_rad': 0.5};
  const studio = createStaticStudio({frames: [frame(channels, {
    kinds: {'gyro/state/sample_time_ns': ChannelKind.UInt, 'gyro/state/yaw_rad': ChannelKind.Double}
  })]});
  const Panel = subsystemsPanel.component;
  const html = renderToStaticMarkup(<StudioProvider studio={studio}>
    <Panel config={subsystemsPanel.defaultConfig} instanceId="s" setConfig={noop}/>
  </StudioProvider>);
  assert.match(html, /804,131,881,169,237/);
  assert.doesNotMatch(html, /804131881169237\.0000/);
  assert.match(html, /0\.5000/);
});

test('only warning and error alerts colour the status strip', () => {
  const toneOf = (level: AlertLevel) => {
    const name = 'auto/status/alert_x';
    const html = renderToStaticMarkup(<StudioProvider studio={createStaticStudio({
      frames: [frame({[name]: 1}, {alerts: {[name]: level}})],
      playback: {connection: 'live', mode: 'LIVE_STREAMING', status: '',
                 bounds: {start: '1000000000', end: '1000000000'}, cursor_ns: '1000000000'}
    })}><StatusStrip/></StudioProvider>);
    assert.match(html, /1 active/);
    return /item-alerts( warn| error)?/.exec(html)![1]?.trim();
  };
  assert.equal(toneOf(AlertLevel.Info), undefined);
  assert.equal(toneOf(AlertLevel.Warning), 'warn');
  assert.equal(toneOf(AlertLevel.Error), 'error');
});

test('a reload resumes the live source this tab was showing, and nothing else', () => {
  const dom = installDomShim();
  const connects: string[] = [];
  const mount = (connection: PlaybackState['connection']) => {
    const container = dom.document.createElement('div');
    dom.document.body.appendChild(container);
    const root = createRoot(container as unknown as Element);
    const studio = createStaticStudio({playback: {
      connection, mode: 'LIVE_STREAMING', status: '', bounds: null, cursor_ns: null}});
    studio.actions.connect = url => { connects.push(url); };
    act(() => root.render(<StudioProvider studio={studio}><Shell/></StudioProvider>));
    act(() => root.unmount());
  };
  try {
    mount('idle');
    assert.deepEqual(connects, [], 'a new tab starts at the chooser');
    saveResume({kind: 'live', url: URL_A});
    mount('live');
    assert.deepEqual(connects, [URL_A]);
    assert.deepEqual(loadResume(), {kind: 'live', url: URL_A});
    mount('replay');
    assert.equal(loadResume(), null, 'an imported log is not a source to resume');
    sessionStorage.setItem(RESUME_KEY, 'ftp://x');
    assert.equal(loadResume(), null);
  } finally {
    dom.cleanup();
  }
});

test('copyText reports failure where the browser offers no way to copy', async () => {
  const dom = installDomShim();
  const saved = Object.getOwnPropertyDescriptor(globalThis, 'navigator');
  try {
    Object.defineProperty(globalThis, 'navigator', {configurable: true, value: {}});
    assert.equal(await copyText('x'), false);
  } finally {
    if (saved) Object.defineProperty(globalThis, 'navigator', saved);
    dom.cleanup();
  }
});
