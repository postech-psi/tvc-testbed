"""Guard final scoring against source/model leakage and global adapter leaks."""
import json

import pytest

from studies.attitude_learning.flight_domain import refinement as r


def test_factory_is_scoped_and_restored_on_exception(monkeypatch):
    factory,folder=r.controllers.make_controller,r.experiment.OUT
    sentinel=object()
    calls=[]
    def fake(*args,**kwargs):
        calls.append(kwargs);return sentinel
    monkeypatch.setattr(r,'make_controller',fake)
    with pytest.raises(ValueError):
        with r.research_factory(.5):
            assert r.controllers.make_controller(None,'dob',model_path='ignored',config={}) is sentinel
            assert r.experiment.OUT==r.OUT
            raise ValueError('failed simulation')
    assert r.controllers.make_controller is factory and r.experiment.OUT==folder
    assert calls[0]['model_path']==r.REPRESENTATION
    assert calls[0]['warmup_s']==.5
    assert calls[0]['reaction_feedforward'] is False
    assert calls[0]['reference_feedforward'] is True


def fake_files(tmp_path,monkeypatch):
    def temp_dump(path,value):
        path.parent.mkdir(parents=True,exist_ok=True)
        path.write_text(json.dumps(value),encoding='utf-8',newline='\n')
    monkeypatch.setattr(r,'dump',temp_dump)
    monkeypatch.setattr(r,'ROOT',tmp_path)
    monkeypatch.setattr(r,'OUT',tmp_path/'result')
    monkeypatch.setattr(r,'REPRESENTATION',tmp_path/'representation.json')
    r.REPRESENTATION.write_text('{}',encoding='utf-8')
    r.dump(r.OUT/'protocol.json',dict(protected_sha256={},representation_sha256=r.sha(r.REPRESENTATION)))
    r.dump(r.OUT/'source_lock.json',dict(sha256={}))
    r.dump(r.OUT/'development/metrics.csv',{'dev':'frozen'})
    return dict(protocol_sha256=r.sha(r.OUT/'protocol.json'),representation_sha256=r.sha(r.REPRESENTATION),
                metrics_sha256=r.sha(r.OUT/'development/metrics.csv'))


def test_final_guards_model_protocol_and_development_artifacts(tmp_path,monkeypatch):
    selection=fake_files(tmp_path,monkeypatch)
    r.check_frozen(selection)
    for key,message in [('protocol_sha256','protocol'),('representation_sha256','representation'),('metrics_sha256','development')]:
        changed=dict(selection,**{key:'incorrect'})
        with pytest.raises(RuntimeError,match=message):r.check_frozen(changed)


def test_source_and_production_guards_refuse_changed_file(tmp_path,monkeypatch):
    selection=fake_files(tmp_path,monkeypatch)
    source=tmp_path/'controller.py';source.write_text('original',encoding='utf-8')
    r.dump(r.OUT/'source_lock.json',dict(sha256={'controller.py':r.sha(source)}))
    source.write_text('changed',encoding='utf-8')
    with pytest.raises(RuntimeError,match='controller.py'):r.check_frozen(selection)
