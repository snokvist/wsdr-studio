// SPDX-License-Identifier: GPL-2.0-only
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { assign, eitherOr, jobState, mates, watcher, scanSteps, type Adapter, type Job, type Want } from '../src/fleetjobs';

const bu = (stream: number, node = ''): Adapter => ({ stream, mac: `m${stream}`, node, bands: ['2.4', '5'], widest: 40e6, top: 6165e6 });
// a card that stops short of the top of the scan (a MediaTek card on mt-wifi-sdr before 0228e70: 5850 MHz)
const mt = (stream: number, node = 'n1'): Adapter => ({ ...bu(stream, node), top: 5850e6 });
const small = (stream: number, node = 'n2'): Adapter => ({ ...bu(stream, node), widest: 5e6 });
const want = (s: string): Want => ({ elrs: s.includes('e'), analog: s.includes('a'), low: s.includes('l') });
// each adapter's job by its stream: ELRS with its MHz, analog with its first-last MHz
const jobs = (all: Adapter[], w: string, set: Record<string, Job> = {}) =>
  [...assign(all, set, want(w))].map(([s, d]) => `${s}:${'centres' in d ? `${d.job} ${[...new Set([d.centres[0], d.centres.at(-1)!])].map((f) => f / 1e6).join('-')}` : d.job}`).join(' ');

test('ELRS alone: one in the middle, two over the whole band, a third between them, more show the spectrum', () => {
  assert.equal(jobs([bu(2)], 'e'), '2:elrs 2442');
  assert.equal(jobs([bu(2), bu(3)], 'e'), '2:elrs 2422 3:elrs 2462');
  assert.equal(jobs([bu(2), bu(3), bu(4), bu(5)], 'e'), '2:elrs 2422 3:elrs 2462 4:elrs 2442 5:spectrum');
});
test('analog alone: the steps shared out, the low ones to the card that does not reach the top', () => {
  assert.equal(jobs([bu(2)], 'a'), '2:analog 5645-5945');
  assert.equal(jobs([bu(2), bu(3), mt(16)], 'a'), '2:analog 5770-5845 3:analog 5870-5945 16:analog 5645-5745');
  assert.equal(jobs([mt(16)], 'a'), '16:analog 5645-5845');
  const steps = [...assign([bu(2), bu(3), mt(16)], {}, want('al')).values()].flatMap((d) => ('centres' in d ? d.centres : []));
  assert.deepEqual(steps.sort((a, b) => a - b), scanSteps(true)); // (every step once)
  assert.equal(scanSteps(true)[0], 5370e6);
});
test('both: the card that cannot scan to the top goes to ELRS, the scan keeps one that can', () => {
  assert.equal(jobs([bu(2), bu(3), mt(16)], 'ea'), '2:elrs 2462 3:analog 5645-5945 16:elrs 2422');
  assert.equal(jobs([bu(2), bu(3)], 'ea'), '2:elrs 2442 3:analog 5645-5945');
  assert.equal(jobs([bu(2), small(16)], 'ea'), '2:analog 5645-5945 16:elrs 2442');
  assert.equal(jobs([bu(2)], 'ea'), '2:elrs 2442');
});
test('a node searches with one adapter; a narrow one listens only where there is no wide one', () => {
  assert.equal(jobs([bu(16, 'n1'), mt(17)], 'e'), '16:spectrum 17:elrs 2442');
  assert.equal(jobs([bu(2), small(16)], 'e'), '2:elrs 2442 16:spectrum');
  assert.equal(jobs([small(16)], 'ea'), '16:elrs 2442');
});
test('a job set by hand holds, while its switch is on', () => {
  assert.equal(jobs([bu(2), bu(3)], 'ea', { m2: 'analog' }), '2:analog 5645-5945 3:elrs 2442');
  assert.equal(jobs([bu(2), bu(3)], 'e', { m2: 'spectrum', m3: 'off' }), '2:spectrum 3:off');
  assert.equal(jobs([bu(2), bu(3)], 'e', { m2: 'analog' }), '2:elrs 2422 3:elrs 2462');
  assert.equal(jobs([bu(16, 'n1'), mt(17)], 'e', { m16: 'elrs' }), '16:elrs 2442 17:spectrum');
});
test('what the switches say', () => {
  const say = (all: Adapter[], w: string, k: 'elrs' | 'analog', set: Record<string, Job> = {}) => jobState(all, set, want(w), assign(all, set, want(w)), k, 300);
  const all = [bu(2), bu(3), mt(16)];
  assert.equal(say(all, 'ea', 'elrs').text, '2 adapters · 78 of the 80 channels');
  assert.equal(say(all, 'ea', 'analog').text, '1 adapter · 5645–5945 MHz every 3.9 s');
  assert.match(say([bu(2)], 'ea', 'analog').why, /No adapter is free/);
  assert.match(say([bu(2)], '', 'analog', { m2: 'spectrum' }).why, /another job set/);
  assert.deepEqual([say([small(16)], '', 'analog').usable, say([], '', 'analog').usable, say(all, '', 'analog').why], [false, true, '']);
  assert.deepEqual([eitherOr([bu(2)], {}), eitherOr(all, {}), eitherOr([small(16)], {})], [true, false, false]);
});
test('watching: the adapter that scans stays on the transmitter, the others keep their jobs and take its steps', () => {
  const w = (all: Adapter[], s: string, hz: number, set: Record<string, Job> = {}) => {
    const a = watcher(all, set, want(s), hz);
    return a ? [...assign(all, set, want(s), { stream: a.stream, hz, with: [] })].map(([n, d]) => `${n}:${d.job}${'centres' in d ? ` ${d.centres[0] / 1e6}${d.centres.length > 1 ? `-${d.centres.at(-1)! / 1e6}` : ''}` : ''}`).join(' ') : 'none';
  };
  assert.equal(w([bu(2), bu(3), mt(16)], 'ea', 5806e6), '2:elrs 2462 3:watch 5805 16:elrs 2422');
  assert.equal(w([bu(2), bu(3), mt(16)], 'a', 5806e6), '2:watch 5805 3:analog 5820-5945 16:analog 5645-5795');
  assert.equal(w([bu(2), bu(3)], 'ea', 5806e6, { m2: 'elrs', m3: 'elrs' }), '2:watch 5805 3:elrs 2442'); // (only ELRS ones here)
  assert.equal(w([mt(16)], 'a', 5806e6), 'none'); // (a node sends no picture)
  assert.equal(w([mt(2, '')], 'a', 5806e6), '2:watch 5805');
  assert.equal(w([mt(2, '')], 'a', 5880e6), 'none'); // (out of its reach)
});
test('merged pictures: the other adapters that scan for analog video and can show it join the watcher, the rest keep their jobs', () => {
  const m = (all: Adapter[], s: string, hz: number, set: Record<string, Job> = {}) => {
    const a = watcher(all, set, want(s), hz)!;
    const w = mates(all, set, want(s), hz, a).map((x) => x.stream);
    return `${a.stream} with [${w}]: ${[...assign(all, set, want(s), { stream: a.stream, hz, with: w })].map(([n, d]) => `${n}:${d.job}`).join(' ')}`;
  };
  assert.equal(m([bu(2), bu(3), mt(16)], 'a', 5806e6), '2 with [3]: 2:watch 3:watch 16:analog'); // (a node's picture is not merged yet)
  assert.equal(m([bu(2), bu(3), bu(4)], 'ea', 5806e6), '4 with []: 2:elrs 3:elrs 4:watch'); // (ELRS keeps its own)
  assert.equal(m([bu(2), bu(3), bu(4)], 'ea', 5806e6, { m3: 'analog', m4: 'analog' }), '3 with [4]: 2:elrs 3:watch 4:watch');
  assert.equal(m([bu(2), { ...bu(3), top: 5850e6 }], 'a', 5880e6), '2 with []: 2:watch 3:analog'); // (out of its reach)
});
