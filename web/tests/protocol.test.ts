// SPDX-License-Identifier: GPL-2.0-only
import assert from 'node:assert/strict';
import { mock, test } from 'node:test';
import { Client, decodeRow } from '../src/protocol';

// The same frame tests/test_core.cpp encodes (test_row_golden): path B of view B, gapped and offset,
// run 7, seq 258, 4 bins. The two decoders read one wire format.
const GOLDEN =
  '57535257' + '0200' + 'c1' + '07' + '02010000' + '04000000' + '000000000000f83f' + '00000070084cf341' + '000000000040af40' +
  '000016c3' + '9a99193f' + '00001040fc54d941' + '0100' + '0300' + '02000000' + '00' + '53' + 'd9' + 'ff' + '01' + '54' + 'd9' + 'ff';
const bytes = (hex: string) => Uint8Array.from(hex.match(/../g)!.map((h) => parseInt(h, 16))).buffer;

test('the row decoder reads the backend’s frame (golden)', () => {
  const r = decodeRow(bytes(GOLDEN))!;
  assert.ok(r);
  assert.equal(r.slot, 1);
  assert.equal(r.path, 1);
  assert.equal(r.gapped, true);
  assert.equal(r.offset, true);
  assert.equal(r.gen, 7);
  assert.equal(r.seq, 258);
  assert.equal(r.bins, 4);
  assert.equal(r.t, 1.5);
  assert.equal(r.tUtc, 1700000000.25);
  assert.equal(r.slot, 1);
  assert.equal(r.step, 3);
  assert.equal(r.pass, 2);
  assert.equal(r.f0, 5180e6);
  assert.equal(r.df, 4000);
  const step = 0.6;
  for (const [i, db] of [-150, -100, -20, 3].entries()) assert.ok(Math.abs(r.avg[i] - db) <= step / 2 + 1e-3, `avg[${i}] ${r.avg[i]} ~ ${db}`);
  for (const [i, db] of [-149.4, -99.7, -19.9, 3].entries()) assert.ok(Math.abs(r.max[i] - db) <= step / 2 + 1e-3, `max[${i}] ${r.max[i]} ~ ${db} (10 dBFS clamps to the top)`);
});

test('a step row (bit 5) is told apart from the stream\u2019s rows', () => {
  assert.equal(decodeRow(bytes(GOLDEN))!.stepRow, false);
  const b = new Uint8Array(bytes(GOLDEN));
  b[6] |= 0x20;
  const r = decodeRow(b.buffer)!;
  assert.equal(r.stepRow, true);
  assert.equal(r.path, 1);
  assert.equal(r.gapped, true);
});

test('the row decoder refuses a short, a wrong-magic and a wrong-length frame', () => {
  assert.equal(decodeRow(bytes(GOLDEN).slice(0, 63)), null);
  assert.equal(decodeRow(bytes('00' + GOLDEN.slice(2))), null);
  assert.equal(decodeRow(bytes(GOLDEN + '00')), null);
});

// A socket that never opens (nobody listening): each one made, closed when the test says so.
class FakeSocket {
  static made: FakeSocket[] = [];
  static OPEN = 1;
  readyState = 0;
  binaryType = '';
  onopen: (() => void) | null = null;
  onclose: (() => void) | null = null;
  onmessage: ((m: unknown) => void) | null = null;
  url: string;
  constructor(url: string) {
    this.url = url;
    FakeSocket.made.push(this);
  }
  close() {
    this.onclose?.();
  }
}

test('Client: closed while a retry waits, it stays closed', () => {
  const real = globalThis.WebSocket;
  globalThis.WebSocket = FakeSocket as unknown as typeof WebSocket;
  mock.timers.enable({ apis: ['setTimeout'] });
  try {
    FakeSocket.made = [];
    const c = new Client('ws://x/ws/view', { giveUp: false, retryMs: 3000 });
    c.connect();
    FakeSocket.made[0].onclose!(); // (nobody listening: a retry waits)
    mock.timers.tick(3000);
    assert.equal(FakeSocket.made.length, 2); // (it retries while open)
    FakeSocket.made[1].onclose!();
    c.close(); // (the page stops it while the next retry waits)
    mock.timers.tick(60_000);
    assert.equal(FakeSocket.made.length, 2); // no socket after close
  } finally {
    mock.timers.reset();
    globalThis.WebSocket = real;
  }
});
