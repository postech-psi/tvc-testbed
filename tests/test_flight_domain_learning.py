"""Matched filtering, analytic learning gradients and leakage boundaries."""
import copy
from types import SimpleNamespace
import numpy as np
import pandas as pd
import pytest

from studies.attitude_learning.flight_domain.learning import (
    FEATURE_DIM,FilterState,filter_series,filter_adjoint,_prepare,meta_objective,
    LearnedRepresentation,OnlineHead,train_representation)
from studies.attitude_learning.flight_domain.daiml import (
    init_network,episode_gradient,train_daiml)
from studies.attitude_learning.flight_domain.data import (
    TRAINING_WINDOWS,HELDOUT_PREFIX_START,training_segments,build_domain_record)
from tvc_control.control.lowpass import LowPass


def tasks():
    rng=np.random.default_rng(513);result=[]
    for i in range(2):
        x=rng.normal(size=(32,FEATURE_DIM));dt=rng.uniform(.008,.012,len(x))
        raw=np.column_stack((.4*x[:,0]+.2*np.sin(x[:,1]),-.3*x[:,2]))
        result.append(dict(id=f'train_{i}',split='training',X=x,Y=filter_series(raw,dt),dt=dt))
    return result


def test_vector_filter_matches_production_uneven_step_butterworth():
    rng=np.random.default_rng(5);x=rng.normal(size=(200,3));dt=rng.uniform(.005,.025,len(x))
    filters=[LowPass(5.) for _ in range(3)]
    reference=np.array([[f.update(v,h) for f,v in zip(filters,row)] for row,h in zip(x,dt)])
    assert np.allclose(filter_series(x,dt),reference,rtol=1e-12,atol=1e-12)


def test_nonlinear_basis_must_be_filtered_after_expansion():
    x=np.linspace(-2,2,50)[:,None];dt=np.full(len(x),.01)
    assert np.max(np.abs(filter_series(np.tanh(x),dt)-np.tanh(filter_series(x,dt))))>.01


def test_feature_filter_adjoint_matches_directional_finite_difference():
    rng=np.random.default_rng(10);x=rng.normal(size=(40,4));direction=rng.normal(size=x.shape)
    weight=rng.normal(size=x.shape);dt=rng.uniform(.007,.015,len(x));eps=1e-6
    numeric=np.sum(weight*(filter_series(x+eps*direction,dt)-filter_series(x-eps*direction,dt)))/(2*eps)
    analytic=np.sum(filter_adjoint(weight,dt)*direction)
    assert np.isclose(analytic,numeric,rtol=1e-7,atol=1e-8)


def test_ridge_meta_gradient_includes_support_solve_and_filter_history():
    prepared,mean,scale=_prepare(tasks());rng=np.random.default_rng(31);theta=rng.normal(0,.2,2*(FEATURE_DIM+1))
    value,gradient=meta_objective(theta,prepared,mean,scale,hidden=2)
    numerical=[];epsilon=1e-6
    for i in range(len(theta)):
        step=np.zeros_like(theta);step[i]=epsilon
        plus=meta_objective(theta+step,prepared,mean,scale,hidden=2)[0]
        minus=meta_objective(theta-step,prepared,mean,scale,hidden=2)[0]
        numerical.append((plus-minus)/(2*epsilon))
    assert value>=0
    assert np.allclose(gradient,numerical,rtol=2e-5,atol=2e-8)


@pytest.mark.parametrize('head_limit',[1e6,.05])
def test_daiml_gradient_includes_adversary_implicit_head_and_projection(head_limit):
    prepared,mean,scale=_prepare(tasks());rng=np.random.default_rng(21)
    encoder=init_network([FEATURE_DIM,5,3],rng);classifier=init_network([4,5,2],rng)
    task=prepared[0];support=np.arange(task['cut']);query=np.arange(task['cut'],len(task['X']))
    args=(classifier,task,mean,scale,0,support,query)
    value,gradient,diagnostic=episode_gradient(encoder,*args,head_limit=head_limit)
    directions=[{key:rng.normal(size=value.shape) for key,value in layer.items()} for layer in encoder]
    epsilon=1e-6;plus=copy.deepcopy(encoder);minus=copy.deepcopy(encoder)
    for p,m,d in zip(plus,minus,directions):
        for key in p:p[key]+=epsilon*d[key];m[key]-=epsilon*d[key]
    numerical=(episode_gradient(plus,*args,head_limit=head_limit)[0]-episode_gradient(minus,*args,head_limit=head_limit)[0])/(2*epsilon)
    analytic=sum(float(np.sum(g[key]*d[key])) for g,d in zip(gradient,directions) for key in g)
    assert np.isclose(analytic,numerical,rtol=3e-5,atol=3e-7)
    assert diagnostic['head_projected']==(head_limit==.05)


def test_support_only_normalizer_and_explicit_training_partition():
    original=tasks();prepared,mean,scale=_prepare(original);modified=copy.deepcopy(original)
    for task in modified:task['X'][int(.6*len(task['X'])):]+=1e6
    _,new_mean,new_scale=_prepare(modified)
    assert np.array_equal(mean,new_mean) and np.array_equal(scale,new_scale)
    modified[0]['split']='heldout'
    with pytest.raises(ValueError):_prepare(modified)


def test_lbfgs_artifact_is_frozen_and_learned_with_analytic_gradient(tmp_path):
    path=tmp_path/'ridge.json';document=train_representation(tasks(),path,iterations=3,hidden=2)
    assert document['final_training_query_objective']<=document['initial_training_query_objective']
    assert document['heldout_tasks_accessed'] is False
    representation=LearnedRepresentation.from_json(path)
    assert representation(np.zeros(FEATURE_DIM)).shape==(15,)
    with pytest.raises(FileExistsError):train_representation(tasks(),path,iterations=1)


def test_daiml_artifact_uses_official_architecture_and_domain_loss(tmp_path):
    path=tmp_path/'daiml.json';document=train_daiml(tasks(),path,epochs=1,seed=4)
    assert [len(layer['weight']) for layer in document['network_layers']]==[50,60,50,5]
    assert document['adversary_weight']==.01 and document['implicit_support_head_gradient']
    assert max(document['spectral_norms'])<=2.+1e-12
    representation=LearnedRepresentation.from_json(path)
    assert representation(np.zeros(FEATURE_DIM)).shape==(6,)
    assert representation.linear_features(np.zeros(FEATURE_DIM)).shape==(13,)
    assert representation(np.zeros(FEATURE_DIM))[-1]==1.


def test_composite_head_matches_continuous_paper_law_at_small_step():
    head=OnlineHead(2,process_noise=.1,measurement_noise=.3,leak_per_s=.02)
    head.weights[:]=[[.2,-.1],[.1,.3]]
    phi=np.array([1.,.4]);current=np.array([1.,.5]);y=np.array([.7,-.3]);error=np.array([.1,-.2]);dt=1e-6
    a=head.weights.copy();P=head.covariance.copy();v=P@phi
    expected_a=a+dt*(-.02*a+np.outer(v,y-phi@a)/.3-np.outer(P@current,error))
    expected_P=P+dt*(-.04*P+.1*np.eye(2)-np.outer(v,v)/.3)
    head.update(phi,y,dt,tracking_features=current,rate_error=error)
    assert np.allclose(head.weights,expected_a,rtol=0,atol=1e-14)
    assert np.allclose(head.covariance,expected_P,rtol=0,atol=1e-14)


def test_head_process_noise_preserves_adaptation_and_frozen_intervals_are_exact():
    head=OnlineHead(3,process_noise=.1)
    for _ in range(100):head.update(np.array([1.,.5,-.2]),np.array([1.,-.5]),.01)
    assert np.linalg.eigvalsh(head.covariance).min()>0
    assert head.predict(np.array([1.,.5,-.2]))[0]>0
    a=head.weights.copy();P=head.covariance.copy();updates=head.updates
    assert head.update(np.ones(3),np.zeros(2),.1,frozen=True) is False
    assert np.array_equal(a,head.weights) and np.array_equal(P,head.covariance) and head.updates==updates


def test_train_windows_end_before_every_heldout_observer_prefix():
    assert len(training_segments())==8
    for window in TRAINING_WINDOWS:assert window['end']<HELDOUT_PREFIX_START[window['run']]
    assert next(w['end'] for w in TRAINING_WINDOWS if w['run']=='U139')==83.25


def test_operating_domain_does_not_use_future_run_extrema(tmp_path):
    contexts={}
    for window in TRAINING_WINDOWS:
        times=np.arange(window['prefix_start']-1,100.,.02);n=len(times)
        d=pd.DataFrame(dict(arm_s=times,thrust_N=np.full(n,13.),battery_V=np.full(n,10.2),
            gimbal_inner_deg=np.zeros(n),gimbal_outer_deg=np.zeros(n)))
        d.loc[d.arm_s>window['end'],['thrust_N','battery_V']]=1e6
        x=np.zeros((n,13));x[:,6]=1.;source=tmp_path/f"{window['run']}.csv";source.write_text('placeholder')
        contexts[window['run']]=dict(d=d,x=x,p=SimpleNamespace(m=1.,g=10.),source=source)
    domain=build_domain_record(contexts)
    assert domain['observed_ranges']['thrust_N']==[13.,13.]
    assert domain['observed_ranges']['battery_V']==[10.2,10.2]
