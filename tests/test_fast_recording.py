"""Tests for tuning_code/fast_recording.py, the host side of the 500 Hz recorder."""

import binascii
import csv
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tuning_code'))

import pytest
from fast_recording import SAMPLE, RecordingReceiver


def sample(t_us, roll=160, flags=1):
    return SAMPLE.pack(t_us & 0xFFFFFFFF, roll, roll, 160, -25, 9000, -500, 500, -480, 470,
                       120, -80, 1, 2, 3, 4, flags, 0)


def data_line(index, *samples):
    raw = b''.join(samples)
    return f'REC_D:{index},{binascii.crc_hqx(raw, 0):04X},{raw.hex()}'


def read_csv(path):
    with open(path) as f:
        header = f.readline()
        return header, list(csv.DictReader(f))


def test_layout_is_32_bytes():
    assert SAMPLE.size == 32


def test_saves_scaled_samples_across_timer_wrap(tmp_path):
    rx = RecordingReceiver(str(tmp_path))
    assert not rx.feed('REC: READY n=2')
    assert rx.take_ready() and not rx.take_ready()
    assert not rx.feed('REC_BEGIN:n=2,ver=1,hz=500,Kp=1.50')
    assert rx.feed(data_line(0, sample(2**32 - 1000), sample(1000, roll=-200, flags=0b11100011)))
    rx.feed('REC_END:n=2')
    header, rows = read_csv(rx.last_file)
    assert 'Kp=1.50' in header and 'missing=0' in header
    assert [float(r['t_s']) for r in rows] == [0.0, 0.002]
    assert float(rows[0]['roll_deg']) == pytest.approx(0.8)
    assert float(rows[0]['gyro_dps']) == pytest.approx(-2.5)
    assert float(rows[0]['yaw_deg']) == pytest.approx(90.0)
    assert float(rows[0]['cmd_right_a']) == pytest.approx(0.5)
    assert float(rows[0]['vel_right_mps']) == pytest.approx(-0.08)
    assert rows[1]['armed'] == '1' and rows[1]['vel_loop'] == '1' and rows[1]['yaw_on'] == '0'
    assert rows[0]['notch_on'] == '0' and rows[1]['notch_on'] == '1'
    assert rows[0]['pos_hold_on'] == '0' and rows[1]['pos_hold_on'] == '1'
    assert rows[0]['shake_on'] == '0' and rows[1]['shake_on'] == '1'


def test_corrupt_line_is_dropped_and_reported(tmp_path):
    rx = RecordingReceiver(str(tmp_path))
    rx.feed('REC_BEGIN:n=2,ver=1')
    rx.feed(data_line(0, sample(0)))
    rx.feed(data_line(1, sample(2000)).replace('REC_D:1,', 'REC_D:1,F'))
    rx.feed('REC_END:n=2')
    assert 'missing' in rx.status
    assert len(read_csv(rx.last_file)[1]) == 1


def test_other_lines_and_stray_data_are_ignored(tmp_path):
    rx = RecordingReceiver(str(tmp_path))
    assert not rx.feed('R:0.61,P:-2.85')
    assert rx.feed(data_line(0, sample(0)))
    rx.feed('REC_END:n=1')
    rx.feed('REC_BEGIN:n=1,ver=99')
    assert 'versions differ' in rx.status
    assert os.listdir(tmp_path) == []


@pytest.mark.skipif('REC_TRANSCRIPT' not in os.environ, reason='needs a firmware simulation transcript')
def test_decodes_real_firmware_output(tmp_path):
    rx = RecordingReceiver(str(tmp_path))
    with open(os.environ['REC_TRANSCRIPT']) as f:
        for line in f:
            rx.feed(line.strip())
    header, rows = read_csv(rx.last_file)
    assert 'missing=0' in header and len(rows) == 902
    assert abs(float(rows[300]['roll_deg'])) == pytest.approx(1.0)
    assert float(rows[301]['t_s']) - float(rows[300]['t_s']) == pytest.approx(0.002)
    assert rows[300]['armed'] == '1' and rows[-1]['armed'] == '0'
