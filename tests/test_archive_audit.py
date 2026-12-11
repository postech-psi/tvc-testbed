"""Checks for failure modes that could falsely certify a research archive."""
import importlib.util
from pathlib import Path
import struct
import json

import pytest

SPEC = importlib.util.spec_from_file_location('archive_audit', Path(__file__).resolve().parents[1] / 'tools/analysis/archive_audit.py')
audit = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(audit)


def test_truncated_mcap_is_not_certified(tmp_path):
    p=tmp_path/'partial.mcap'
    p.write_bytes(audit.MAGIC + struct.pack('<BQ', 6, 1000) + b'short' + audit.MAGIC)
    assert audit.mcap_check(p) == 'truncated record payload'


def test_missing_footer_is_not_certified(tmp_path):
    p=tmp_path/'missing.mcap'
    p.write_bytes(audit.MAGIC + audit.MAGIC)
    assert audit.mcap_check(p) == 'missing final footer/magic'


def test_two_armed_segments_do_not_include_disarmed_gap(tmp_path, monkeypatch):
    monkeypatch.setattr(audit,'ROOT',tmp_path)
    p=tmp_path/'controller.csv'
    p.write_text('t_s,armed,tilt_deg\n0,0,0\n1,1,2\n2,1,3\n3,0,0\n10,1,1\n11,1,4\n12,0,0\n')
    r=audit.metrics(p)
    assert r['armed_intervals']==2
    assert r['armed_observed_s']==2
    assert r['tilt_max_deg']==4
    assert r['battery_min_V']==''


def test_open_armed_record_is_flagged(tmp_path, monkeypatch):
    monkeypatch.setattr(audit,'ROOT',tmp_path)
    p=tmp_path/'controller.csv'
    p.write_text('t_s,armed\n0,0\n1,1\n2,1\n')
    assert audit.metrics(p)['armed_open_at_end']


@pytest.mark.parametrize('change',['modified','missing'])
def test_preservation_receipt_refuses_changed_or_missing_original(tmp_path, monkeypatch, change):
    monkeypatch.setattr(audit,'ROOT',tmp_path)
    monkeypatch.setattr(audit,'DEST',tmp_path)
    original=tmp_path/'received.ulg'
    original.write_bytes(b'original flight record')
    item=audit.preserved_file('received.ulg')
    receipt=tmp_path/'session_preservation_20261104.json'
    receipt.write_text(json.dumps({'files':[item]}),encoding='utf-8')
    receipt_before=receipt.read_bytes()
    if change=='modified':
        original.write_bytes(b'changed flight record')
        expected=ValueError
    else:
        original.unlink()
        expected=FileNotFoundError
    with pytest.raises(expected):
        audit.preserve_recent_session()
    assert receipt.read_bytes()==receipt_before
