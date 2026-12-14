import assert from 'node:assert/strict';
import test from 'node:test';

import { parseVlp16Firings, SpinAssembler, type Spin } from '../src/spin-assembler.js';
import type { LaserCalibration } from '../src/vlp32-calibration.js';

function calibration(): LaserCalibration[] {
  return Array.from({ length: 16 }, (_, index) => ({ laserId: index, verticalDegrees: 0 }));
}

function packet(azimuthDegrees: number, timestampUs: number, distanceRaw = 500): Buffer {
  const data = Buffer.alloc(1206);
  for (let blockIndex = 0; blockIndex < 12; blockIndex += 1) {
    const offset = blockIndex * 100;
    data.writeUInt16LE(0xeeff, offset);
    const blockAzimuth = Math.trunc(((azimuthDegrees + blockIndex) % 360) * 100);
    data.writeUInt16LE(blockAzimuth, offset + 2);
    for (let channelIndex = 0; channelIndex < 32; channelIndex += 1) {
      const channelOffset = offset + 4 + channelIndex * 3;
      data.writeUInt16LE(distanceRaw, channelOffset);
      data[channelOffset + 2] = 64;
    }
  }
  data.writeUInt32LE(timestampUs, 1200);
  return data;
}

test('parseVlp16Firings produces points and monotonic timestamps', () => {
  const firings = parseVlp16Firings(packet(10, 1_000_000), calibration(), 0);
  assert.equal(firings.length, 24);
  const timestamps = firings.flatMap((firing) => Array.from(firing.timestampsUs));
  const pointCount = firings.reduce((total, firing) => total + firing.points.length / 3, 0);
  assert.equal(pointCount, 384);
  for (let i = 1; i < timestamps.length; i += 1) {
    assert.ok(timestamps[i] >= timestamps[i - 1], 'timestamps must be non-decreasing');
  }
  const first = firings[0];
  assert.ok(Math.abs(first.points[0] - Math.cos((10 * Math.PI) / 180)) < 1e-9);
  assert.ok(Math.abs(first.points[1] + Math.sin((10 * Math.PI) / 180)) < 1e-9);
});

test('the assembler discards the partial first spin, then emits complete spins', () => {
  const assembler = new SpinAssembler(calibration(), 100);
  const azimuths = [300, 340, 5, 80, 160, 240, 320, 5];
  const completed: Spin[] = [];
  azimuths.forEach((azimuth, index) => {
    completed.push(...assembler.addPacket(packet(azimuth, 1_000_000 + index * 1_500)));
  });
  assert.equal(completed.length, 1);
  const spin = completed[0];
  assert.ok(spin.points.length / 3 >= 100);
  const timestamps = Array.from(spin.timestamps);
  assert.ok(Math.min(...timestamps) >= 0);
  assert.ok(Math.max(...timestamps) <= 1);
});

test('a malformed packet does not corrupt rollover state', () => {
  const assembler = new SpinAssembler(calibration(), 100);
  assembler.addPacket(packet(10, 1_000_000));
  const before = (assembler as unknown as { timestampEpochUs: number }).timestampEpochUs;
  assert.throws(() => assembler.addPacket(Buffer.alloc(1000)));
  const after = (assembler as unknown as { timestampEpochUs: number }).timestampEpochUs;
  assert.equal(after, before, 'a rejected packet must not advance the rollover epoch');
});

test('the timestamp rollover across the top of the hour is corrected', () => {
  const assembler = new SpinAssembler(calibration(), 100);
  // Timestamp near the end of the hour, then one that has wrapped back near zero.
  assembler.addPacket(packet(10, 3_599_000_000));
  assembler.addPacket(packet(20, 5_000));
  const epoch = (assembler as unknown as { timestampEpochUs: number }).timestampEpochUs;
  assert.equal(epoch, 3_600_000_000);
});

test('a spin below minimumPoints is dropped, not emitted', () => {
  const assembler = new SpinAssembler(calibration(), 100_000);
  const azimuths = [300, 340, 5, 80, 160, 240, 320, 5];
  const completed: Spin[] = [];
  azimuths.forEach((azimuth, index) => {
    completed.push(...assembler.addPacket(packet(azimuth, 1_000_000 + index * 1_500)));
  });
  assert.equal(completed.length, 0);
});
