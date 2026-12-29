#!/usr/bin/env python3
"""
Receives the Teensy's 500 Hz recordings and saves them as CSV.

Feed it every serial line. It returns True for recorder lines, so callers can keep
the bulky sample data out of the normal robot log. The byte layout matches RecSample
in teensy_balance_cascaded/fast_recorder.h.
"""

import binascii
import csv
import os
import struct
from datetime import datetime

FORMAT_VERSION = 1
SAMPLE = struct.Struct('<I11h6B')
COLUMNS = (
    't_s', 'roll_deg', 'angle_in_deg', 'setpoint_deg', 'gyro_dps', 'yaw_deg',
    'cmd_left_a', 'cmd_right_a', 'meas_left_a', 'meas_right_a',
    'vel_left_mps', 'vel_right_mps',
    'rv_seq', 'gyro_seq', 'left_seq', 'right_seq',
    'armed', 'vel_loop', 'yaw_on', 'match_on', 'dither_on', 'notch_on', 'pos_hold_on', 'shake_on',
)
SCALES = (0.005, 0.005, 0.005, 0.1, 0.01, 0.001, 0.001, 0.001, 0.001, 0.001, 0.001)
INVALID = -32768


def decode_sample(raw, t0_us):
    fields = SAMPLE.unpack(raw)
    # micros() wraps every 71 minutes
    row = [round(((fields[0] - t0_us) & 0xFFFFFFFF) / 1e6, 6)]
    row += ['' if v == INVALID else round(v * s, 4) for v, s in zip(fields[1:12], SCALES)]
    row += fields[12:16]
    flags = fields[16]
    row += [(flags >> bit) & 1 for bit in range(8)]
    return row


class RecordingReceiver:
    def __init__(self, out_dir):
        self.out_dir = out_dir
        self.ready = False  # a finished run is waiting: the owner should send #REC_GET
        self.status = ''
        self.last_file = None
        self._reset()

    def _reset(self):
        self._samples = None
        self._expected = 0
        self._info = ''

    def _set_status(self, text):
        self.status = text

    def take_ready(self):
        """True once per finished run."""
        ready, self.ready = self.ready, False
        return ready

    def feed(self, line):
        """Return True if the line was bulk sample data that should not be logged."""
        if line.startswith('REC_D:'):
            self._data(line)
            return True
        if line.startswith('REC_BEGIN:'):
            self._begin(line)
        elif line.startswith('REC_END:'):
            self._end()
        elif line.startswith('REC: '):
            text = line[5:]
            if text.startswith('HELD'):
                text = 'kept the last 20 s; it saves after you disarm'
            self._set_status(text)
            if text.startswith('READY'):
                self.ready = True
        return False

    def _begin(self, line):
        self._reset()
        count, _, info = line[len('REC_BEGIN:'):].partition(',')
        try:
            self._expected = int(count.split('=', 1)[1])
        except (IndexError, ValueError):
            self._set_status('download failed: bad header')
            return
        settings = dict(p.split('=', 1) for p in info.split(',') if '=' in p)
        if settings.get('ver') != str(FORMAT_VERSION):
            self._set_status('download failed: firmware and GUI versions differ')
            return
        self._info = info
        self._samples = {}
        self._set_status(f'saving {self._expected / 500:.0f} s...')

    def _data(self, line):
        if self._samples is None:
            return
        try:
            index, crc, payload = line[len('REC_D:'):].split(',')
            raw = bytes.fromhex(payload)
            if not raw or len(raw) % SAMPLE.size or binascii.crc_hqx(raw, 0) != int(crc, 16):
                raise ValueError
            index = int(index)
        except ValueError:
            return  # counted as missing at the end
        for offset in range(0, len(raw), SAMPLE.size):
            self._samples[index + offset // SAMPLE.size] = raw[offset:offset + SAMPLE.size]

    def _end(self):
        if self._samples is None:
            return
        samples, expected, info = self._samples, self._expected, self._info
        self._reset()
        if not samples:
            self._set_status('download failed: no data arrived')
            return
        missing = expected - len(samples)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        path = os.path.join(self.out_dir, f'fast_{stamp}.csv')
        order = sorted(samples)
        t0_us = SAMPLE.unpack(samples[order[0]])[0]
        try:
            os.makedirs(self.out_dir, exist_ok=True)
            with open(path, 'w', newline='', encoding='utf-8') as f:
                f.write(f'# {info},samples={len(samples)},missing={missing}\n')
                writer = csv.writer(f)
                writer.writerow(COLUMNS)
                writer.writerows(decode_sample(samples[i], t0_us) for i in order)
        except OSError as e:
            self._set_status(f'could not save: {e}')
            return
        self.last_file = path
        note = f', {missing} samples missing: press Save again' if missing else ''
        self._set_status(f'saved {os.path.basename(path)} ({len(samples) / 500:.1f} s{note})')
