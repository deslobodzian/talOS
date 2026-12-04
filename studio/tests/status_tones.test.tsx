// The warning tones and per-reading STALE marks a person at the bench reads
// first: the status strip, and the Robot and Hardware panels' readings
// (ChannelStat, ChannelReading). Each threshold on both sides and at equality.

import assert from 'node:assert/strict';
import {test} from 'node:test';

import {renderToStaticMarkup} from 'react-dom/server';

import type {Snapshot} from '../src/core';
import {HARDWARE_STATE_AGE_WARN_US, LINK_AGE_WARN_US} from '../src/data/robot';
import {createStaticStudio, type Studio, StudioProvider} from '../src/data/studio';
import {hardwarePanel} from '../src/panels/hardware';
import {robotPanel} from '../src/panels/robot';
import {StatusStrip} from '../src/shell/StatusStrip';

const SAMPLE_NS = 5000000000n;

function studioOf(channels: Record<string, number>, clockNs = SAMPLE_NS): Studio {
  const frame: Snapshot = {
    stream_id: 'a', sequence_id: '0', timestamp_ns: SAMPLE_NS.toString(),
    dictionary_id: 1, chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels, units: {}, labels: {}
  };
  return createStaticStudio({
    frames: [frame],
    playback: {connection: 'live', mode: 'LIVE_STREAMING',
               cursor_ns: SAMPLE_NS.toString(), clock_ns: clockNs.toString()}
  });
}

// The strip's item for `label`: its classes and the text of its value.
function stripItem(studio: Studio, label: string) {
  const html = renderToStaticMarkup(<StudioProvider studio={studio}><StatusStrip/></StudioProvider>);
  const match = new RegExp(`class="([^"]*)"><small>${label}</small><b>(.*?)</b>`).exec(html);
  assert.ok(match, `no ${label} item`);
  return {classes: match[1].split(' '), text: match[2].replace(/<[^>]*>/g, '')};
}

// A panel's stat for `label`: its value's tone and text.
function panelStat(studio: Studio, panel: typeof robotPanel|typeof hardwarePanel,
                   label: string) {
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <panel.component config={panel.defaultConfig as never} setConfig={() => {}}
                         instanceId="test"/>
      </StudioProvider>);
  const match = new RegExp(`<dt>${label}</dt><dd(?: class="([^"]*)")?>(.*?)</dd>`).exec(html);
  assert.ok(match, `no ${label} stat`);
  return {tone: match[1] ?? '', text: match[2].replace(/<[^>]*>/g, '')};
}

test('the status strip warns on a battery below 11.5 V', () => {
  for (const [volts, warn] of [[11.49, true], [11.5, false], [11.51, false]] as const) {
    const item = stripItem(studioOf({'hw/status/battery_v': volts}), 'Battery');
    assert.equal(item.classes.includes('warn'), warn, `${volts} V`);
  }
});

// The strip and the Robot panel warn on a link age over LINK_AGE_WARN_US
// (200 ms); the Hardware panel's State age stat over HARDWARE_STATE_AGE_WARN_US
// (20 ms), for the same channel.
test('link age warns past its threshold in the strip, Robot and Hardware panels', () => {
  assert.equal(LINK_AGE_WARN_US, 200_000);
  assert.equal(HARDWARE_STATE_AGE_WARN_US, 20_000);
  const cases: [number, number, boolean][] = [];
  for (const limit of [LINK_AGE_WARN_US, HARDWARE_STATE_AGE_WARN_US])
    cases.push([limit, limit - 1, false], [limit, limit, false], [limit, limit + 1, true]);
  for (const [limit, ageUs, warn] of cases) {
    const studio = studioOf({'hw/status/state_age_us': ageUs});
    if (limit === LINK_AGE_WARN_US) {
      assert.equal(stripItem(studio, 'Link age').classes.includes('warn'), warn, `strip ${ageUs} us`);
      assert.equal(panelStat(studio, robotPanel, 'State age').tone, warn ? 'warn' : '',
                   `robot ${ageUs} us`);
    } else {
      assert.equal(panelStat(studio, hardwarePanel, 'State age').tone, warn ? 'warn' : '',
                   `hardware ${ageUs} us`);
    }
  }
});

// REQ-OPS-23: a reading whose sample is a second old is marked STALE where it
// is shown, so telemetry that stopped never leaves "Enabled yes" or a battery
// figure reading as current; at one nanosecond less it is unmarked.
test('a reading a second old is marked STALE where it is shown', () => {
  const channels = {'hw/state/driver_station/connected': 1,
                    'hw/state/driver_station/teleop': 1,
                    'hw/state/driver_station/enabled': 1, 'hw/status/battery_v': 12.4,
                    'hw/status/state_age_us': 5000};
  for (const [age, stale] of [[999999999n, false], [1000000000n, true]] as const) {
    const studio = studioOf(channels, SAMPLE_NS + age);
    for (const label of ['Enabled', 'Battery', 'Link age']) {
      const item = stripItem(studio, label);
      assert.equal(item.text.endsWith(' · STALE'), stale, `strip ${label} at ${age} ns`);
    }
    const enabledStrip = stripItem(studio, 'Enabled');
    assert.match(enabledStrip.text, /^yes/);
    assert.equal(enabledStrip.classes.includes('ok'), !stale,
                 `strip Enabled healthy green tone at ${age} ns`);
    assert.equal(enabledStrip.classes.includes('stale'), stale,
                 `strip Enabled stale tone at ${age} ns`);
    assert.equal(enabledStrip.classes.includes('warn'), false,
                 `strip Enabled keeps neutral stale tone at ${age} ns`);
    for (const label of ['Enabled', 'State age']) {
      const stat = panelStat(studio, robotPanel, label);
      assert.equal(stat.text.endsWith(' · STALE'), stale, `robot ${label} at ${age} ns`);
      if (stale) assert.equal(stat.tone, 'warn', `robot ${label} is not shown healthy`);
    }
    assert.equal(panelStat(studio, robotPanel, 'Enabled').tone, stale ? 'warn' : 'ok');
    // The Robot panel's battery figure is a ChannelReading.
    const html = renderToStaticMarkup(
        <StudioProvider studio={studio}>
          <robotPanel.component config={robotPanel.defaultConfig} setConfig={() => {}}
                                instanceId="test"/>
        </StudioProvider>);
    const battery = /<span class="battery-v">(.*?)<\/span><\/span>/.exec(html)![1];
    assert.equal(/12\.40 V<em> · STALE<\/em>/.test(battery), stale, `battery at ${age} ns`);
    assert.equal(battery.includes('class="text-warn"'), stale);
  }
});
