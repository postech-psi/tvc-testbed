"""NumPy implementation of the published Neural-Fly DAIML training components.

Pinned reference: aerorobotics/neural-fly commit
0ed50246b1f1db194e8f0726749351636d3501bf, training-and-validation.ipynb/mlmodel.py.
Attribution: the algorithm and architecture are from the Neural-Fly authors.
This file is an independently written NumPy implementation; it does not copy
their PyTorch source. Upstream licensing is recorded in this study's method
audit and does not imply the authors validated this TVC adaptation.
Exact components: 50/60/50 ReLU encoder + linear latent and constant; implicit
support least-squares head (norm cap10); MSE-.01*domainCE; 20-unit adversary;
Adam5e-4; Bernoulli50% classifier updates; encoder spectral norm cap2.

Declared changes: raw12TVC features/support-only normalization, chronological
support/query partition, matched Butterworth-expanded features and residual,
ridge1e-3 in the head to handle rank deficiency, fixed smaller epoch budget.
This is a DAIML loss/architecture implementation adapted to TVC, not a numerical
reproduction of the original quadrotor wind experiments or its theorem.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import numpy as np
from .learning import FEATURE_DIM,FEATURE_NAMES,SCHEMA,_prepare,filter_series,filter_adjoint


def init_network(dimensions,rng):
    return [dict(weight=rng.uniform(-1/np.sqrt(a),1/np.sqrt(a),(b,a)),
                 bias=rng.uniform(-1/np.sqrt(a),1/np.sqrt(a),b)) for a,b in zip(dimensions[:-1],dimensions[1:])]


def forward(layers,x):
    value=np.asarray(x,dtype=float);cache=[]
    for i,layer in enumerate(layers):
        pre=value@layer['weight'].T+layer['bias'];cache.append((value,pre))
        value=np.maximum(pre,0.) if i<len(layers)-1 else pre
    return value,cache


def backward(layers,cache,gradient):
    gradient=np.asarray(gradient,dtype=float);result=[]
    for i in range(len(layers)-1,-1,-1):
        value,pre=cache[i]
        if i<len(layers)-1:gradient=gradient*(pre>0.)
        result.append(dict(weight=gradient.T@value,bias=gradient.sum(axis=0)))
        gradient=gradient@layers[i]['weight']
    return list(reversed(result)),gradient


def cross_entropy(layers,x,domain):
    logits,cache=forward(layers,x);shift=logits-logits.max(axis=1,keepdims=True)
    exp=np.exp(shift);prob=exp/exp.sum(axis=1,keepdims=True)
    loss=float(np.mean(np.log(exp.sum(axis=1))-shift[:,domain]))
    grad=prob.copy();grad[:,domain]-=1.;grad/=len(x)
    layers_gradient,input_gradient=backward(layers,cache,grad)
    accuracy=float(np.mean(np.argmax(logits,axis=1)==domain))
    return loss,layers_gradient,input_gradient,accuracy


def episode_gradient(encoder,classifier,task,mean,scale,domain,support_indices,query_indices,
                     cutoff_hz=5.,ridge=.001,head_limit=10.,adversary_weight=.01):
    """Full derivative through support solve, head projection and feature H."""
    z=np.clip((task['X']-mean)/scale,-8.,8.)
    latent,cache=forward(encoder,z);raw=np.column_stack((latent,np.ones(len(z))))
    phi=filter_series(raw,task['dt'],cutoff_hz)
    A=phi[support_indices];B=task['Y'][support_indices];C=phi[query_indices];D=task['Y'][query_indices]
    normal=A.T@A+ridge*np.eye(phi.shape[1]);unbounded=np.linalg.solve(normal,A.T@B)
    norm=float(np.linalg.norm(unbounded));factor=min(1.,head_limit/max(norm,1e-12));head=unbounded*factor
    error=C@head-D;force_loss=float(np.mean(error**2));d_error=2.*error/error.size
    d_head=C.T@d_error
    if factor<1.:
        d_head=factor*(d_head-unbounded*float(np.sum(d_head*unbounded))/(norm*norm))
    adjoint=np.linalg.solve(normal.T,d_head);d_phi=np.zeros_like(phi)
    # Rows in each set are unique; support/query sets never overlap.
    d_phi[support_indices]=(B-A@unbounded)@adjoint.T-(A@adjoint)@unbounded.T
    d_phi[query_indices]=d_error@head.T
    d_raw=filter_adjoint(d_phi,task['dt'],cutoff_hz)
    classification_loss,_,d_classification,accuracy=cross_entropy(classifier,raw[query_indices],domain)
    d_raw[query_indices]-=adversary_weight*d_classification
    gradients,_=backward(encoder,cache,d_raw[:,:-1])
    return force_loss-adversary_weight*classification_loss,gradients,dict(
        prediction_mse=force_loss,domain_ce=classification_loss,domain_accuracy=accuracy,
        head_unbounded_norm=norm,head_projected=factor<1.,support_condition=float(np.linalg.cond(normal)))


class Adam:
    def __init__(self,layers,learning_rate=5e-4):
        self.first=[{key:np.zeros_like(value) for key,value in layer.items()} for layer in layers]
        self.second=[{key:np.zeros_like(value) for key,value in layer.items()} for layer in layers]
        self.steps=0;self.learning_rate=learning_rate

    def update(self,layers,gradient):
        self.steps+=1
        for layer,grad,first,second in zip(layers,gradient,self.first,self.second):
            for key in ('weight','bias'):
                first[key]=.9*first[key]+.1*grad[key];second[key]=.999*second[key]+.001*grad[key]**2
                layer[key]-=self.learning_rate*(first[key]/(1-.9**self.steps))/(np.sqrt(second[key]/(1-.999**self.steps))+1e-8)


def train_daiml(tasks,path,seed=20261108,*,epochs=30,cutoff_hz=5.,ridge=.001,latent_dimension=6,
                support_shots=32,query_shots=256,adversary_weight=.01,classifier_frequency=2.,
                head_limit=10.,spectral_limit=2.,learning_rate=5e-4):
    path=Path(path)
    if path.exists():raise FileExistsError('Refuse to overwrite frozen DAIML representation')
    prepared,mean,scale=_prepare(tasks)
    if epochs<1 or latent_dimension<2:raise ValueError('Invalid fixed DAIML budget/dimension')
    domain_keys=[str(task['metadata'].get('domain_id',
        'real_'+task['metadata']['run'] if task['source']=='real_training_flight' and 'run' in task['metadata'] else task['id']))
        for task in prepared]
    domains=list(dict.fromkeys(domain_keys));domain_index=[domains.index(key) for key in domain_keys]
    rng=np.random.default_rng(seed);encoder=init_network([FEATURE_DIM,50,60,50,latent_dimension-1],rng)
    classifier=init_network([latent_dimension,20,len(domains)],rng)
    adam_phi=Adam(encoder,learning_rate);adam_h=Adam(classifier,learning_rate)
    history=[];classifier_updates=0;head_projections=0
    for epoch in range(epochs):
        records=[]
        for task_index in rng.permutation(len(prepared)):
            task=prepared[task_index];domain=domain_index[task_index];cut=task['cut']
            support=np.sort(rng.choice(cut,min(support_shots,cut),replace=False))
            query=np.sort(rng.choice(np.arange(cut,len(task['X'])),min(query_shots,len(task['X'])-cut),replace=False))
            objective,gradient,diagnostic=episode_gradient(encoder,classifier,task,mean,scale,int(domain),support,query,
                cutoff_hz,ridge,head_limit,adversary_weight)
            adam_phi.update(encoder,gradient)
            if rng.random()<=1./classifier_frequency:
                z=np.clip((task['X']-mean)/scale,-8.,8.);latent,_=forward(encoder,z)
                raw=np.column_stack((latent,np.ones(len(z))))
                _,gradient_h,_,_=cross_entropy(classifier,raw[query],int(domain));adam_h.update(classifier,gradient_h)
                classifier_updates+=1
            for layer in encoder:
                norm=float(np.linalg.norm(layer['weight'],2))
                if norm>spectral_limit:layer['weight']*=spectral_limit/norm
            head_projections+=int(diagnostic['head_projected']);records.append(diagnostic)
        history.append(dict(epoch=epoch+1,prediction_mse=float(np.mean([r['prediction_mse'] for r in records])),
            domain_ce=float(np.mean([r['domain_ce'] for r in records])),domain_accuracy=float(np.mean([r['domain_accuracy'] for r in records])),
            max_support_condition=max(r['support_condition'] for r in records)))
        if epoch==0 or (epoch+1)%5==0:
            print(f"DAIML epoch{epoch+1}/{epochs}: train query MSE{history[-1]['prediction_mse']:.5f}, domainCE{history[-1]['domain_ce']:.4f}",flush=True)
    task_records=[]
    for task in prepared:
        digest=hashlib.sha256(task['X'].astype('<f8').tobytes()+task['Y'].astype('<f8').tobytes()+task['dt'].astype('<f8').tobytes()).hexdigest()
        task_records.append(dict(id=task['id'],source=task['source'],rows=len(task['X']),support=[0,task['cut']],
            query=[task['cut'],len(task['X'])],sha256=digest,metadata=task['metadata']))
    document=dict(schema=SCHEMA,feature_names=list(FEATURE_NAMES),input_mean=mean.tolist(),input_scale=scale.tolist(),cutoff_hz=float(cutoff_hz),
        network_layers=[{key:value.tolist() for key,value in layer.items()} for layer in encoder],
        discriminator_layers=[{key:value.tolist() for key,value in layer.items()} for layer in classifier],
        method='DAIML official loss/architecture with explicit TVC matched-filter and chronological-split adaptations',
        source_commit='0ed50246b1f1db194e8f0726749351636d3501bf',
        source_url='https://github.com/aerorobotics/neural-fly/blob/0ed50246b1f1db194e8f0726749351636d3501bf/training-and-validation.ipynb',
        seed=int(seed),epochs=int(epochs),encoder_updates=adam_phi.steps,classifier_updates=classifier_updates,
        domains=domains,task_domain_mapping={task['id']:key for task,key in zip(prepared,domain_keys)},
        domain_definition='Each synthetic parameter trajectory is one condition; all real chunks of one flight share its condition label. Separate task heads still fit each chronological support segment.',
        learning_rate=float(learning_rate),support_shots=int(support_shots),query_shots=int(query_shots),
        adversary_weight=float(adversary_weight),classifier_update_probability=1./classifier_frequency,
        ridge=float(ridge),head_limit=float(head_limit),head_projection_count=head_projections,spectral_limit=float(spectral_limit),
        spectral_norms=[float(np.linalg.norm(layer['weight'],2)) for layer in encoder],
        original_epoch_budget=1000,epoch_budget_note='Fixed shorter exploratory budget; no claim of convergence to published result',
        implicit_support_head_gradient=True,head_projection_gradient=True,
        normalizer_fit='Training-task first60% support only',training_tasks=task_records,training_history=history,
        filter_contract='Support/query prediction uses H(phi(raw previous-interval X)) against H(raw residual), same5Hz2ndorderButterworth zero initialized per task. Domain classifier uses raw phi as original method.',
        deviations=['TVC12features with support-only normalization','Chronological support/query split instead of shuffled flight rows',
                    'Matched-filter regressor/label for gyro-derived residual','Ridge regularization1e-3 replaces unregularized inverse',
                    'Fixed smaller exploratory epoch budget','Two-output angular-acceleration proxy instead of measured3D translational residual'],
        heldout_tasks_accessed=False,production_changes=False)
    path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(document,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
    return document
