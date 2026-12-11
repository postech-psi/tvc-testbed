"""Matched-filter representation learning and composite adaptive head.

The encoder is trained with analytic derivatives through each task's support
ridge solve and the causal Butterworth feature filter. Its objective uses
H(phi(raw X)), never phi(H(X)), against the identically filtered residual proxy.
No true actuator state, plant external torque or heldout task is accepted.
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
from studies.attitude_learning.learning import FEATURE_NAMES,FEATURE_DIM

SCHEMA='flight_domain_matched_features_v2'


def _matrices(dt,cutoff_hz,damping=.7071):
    g=math.tan(min(math.pi*cutoff_hz*float(dt),1.5));a=1./(1.+g*(g+2*damping))
    return (np.array([[2*a-1.,-2*a*g],[2*a*g,1.-2*a*g*g]]),
            np.array([2*a*g,2*a*g*g]),np.array([a*g,1.-a*g*g]),a*g*g)


class FilterState:
    """Vector version of production LowPass, including unequal sample intervals."""
    def __init__(self,dimension,cutoff_hz=5.):
        self.dimension=int(dimension);self.cutoff_hz=float(cutoff_hz)
        if self.dimension<1 or not math.isfinite(self.cutoff_hz) or self.cutoff_hz<=0:
            raise ValueError('Positive dimension and cutoff required')
        self.reset()

    def reset(self):self.state=np.zeros((2,self.dimension))

    def update(self,x,dt):
        x=np.asarray(x,dtype=float)
        if x.shape!=(self.dimension,) or not np.isfinite(x).all() or not math.isfinite(dt) or dt<=0:
            raise ValueError('Finite vector and positive dt required')
        A,B,C,D=_matrices(dt,self.cutoff_hz)
        result=C@self.state+D*x
        self.state=A@self.state+B[:,None]*x
        return result


def filter_series(values,dt,cutoff_hz=5.):
    values=np.asarray(values,dtype=float);dt=np.asarray(dt,dtype=float)
    if values.ndim!=2 or dt.shape!=(len(values),):raise ValueError('Need matrix and one dt per row')
    filt=FilterState(values.shape[1],cutoff_hz)
    return np.asarray([filt.update(x,h) for x,h in zip(values,dt)])


def filter_adjoint(output_gradient,dt,cutoff_hz=5.):
    """Exact reverse derivative of the zero-initialized linear feature filter."""
    gradient=np.asarray(output_gradient,dtype=float);dt=np.asarray(dt,dtype=float)
    if gradient.ndim!=2 or dt.shape!=(len(gradient),):raise ValueError('Gradient/dt shape mismatch')
    incoming=np.zeros((2,gradient.shape[1]));result=np.zeros_like(gradient)
    for i in range(len(gradient)-1,-1,-1):
        A,B,C,D=_matrices(dt[i],cutoff_hz)
        result[i]=D*gradient[i]+B@incoming
        incoming=C[:,None]*gradient[i]+A.T@incoming
    return result


def _prepare(tasks):
    prepared=[];support=[];names=set()
    for task in tasks:
        name=str(task['id'])
        if name in names:raise ValueError('Duplicate training task')
        if task.get('split') not in ('train','training'):raise ValueError('Only explicitly training tasks may fit the encoder')
        x=np.asarray(task['X'],dtype=float);y=np.asarray(task['Y'],dtype=float)
        dt=np.asarray(task.get('dt'),dtype=float)
        if dt.ndim==0:dt=np.full(len(x),float(dt))
        if (x.ndim!=2 or x.shape[1]!=FEATURE_DIM or y.shape!=(len(x),2) or dt.shape!=(len(x),)
                or len(x)<10 or not all(np.isfinite(v).all() for v in (x,y,dt)) or np.any(dt<=0) or np.any(dt>.25)):
            raise ValueError('Each task requires >=10 finite chronological X[12], filteredY[2], positive dt<=.25')
        cut=int(.6*len(x));prepared.append(dict(id=name,X=x,Y=y,dt=dt,cut=cut,
            source=task.get('source','synthetic_training'),metadata=task.get('metadata',{})))
        support.append(x[:cut]);names.add(name)
    if len(prepared)<2:raise ValueError('At least two whole training tasks required')
    common=np.concatenate(support)
    return prepared,common.mean(axis=0),np.maximum(common.std(axis=0),.05)


def meta_objective(theta,tasks,mean,scale,hidden=6,ridge=4.,cutoff_hz=5.,regularization=1e-4):
    """Return task-query MSE and its analytic gradient, including ridge fit."""
    theta=np.asarray(theta,dtype=float);encoder=theta[:hidden*FEATURE_DIM].reshape(hidden,FEATURE_DIM)
    bias=theta[hidden*FEATURE_DIM:];loss=0.;gradient=np.zeros_like(theta)
    for task in tasks:
        z=np.clip((task['X']-mean)/scale,-8.,8.);h=np.tanh(z@encoder.T+bias)
        raw=np.column_stack((np.ones(len(z)),z,h));phi=filter_series(raw,task['dt'],cutoff_hz)
        cut=task['cut'];A=phi[:cut];B=task['Y'][:cut];C=phi[cut:];D=task['Y'][cut:]
        normal=A.T@A+ridge*np.eye(phi.shape[1]);head=np.linalg.solve(normal,A.T@B)
        error=C@head-D;loss+=float(np.mean(error**2))/len(tasks)
        derror=2.*error/(error.size*len(tasks))
        dhead=C.T@derror;adjoint=np.linalg.solve(normal.T,dhead)
        dphi=np.zeros_like(phi)
        dphi[:cut]=(B-A@head)@adjoint.T-(A@adjoint)@head.T
        dphi[cut:]=derror@head.T
        draw=filter_adjoint(dphi,task['dt'],cutoff_hz)
        dh=draw[:,1+FEATURE_DIM:]*(1.-h*h)
        gradient[:hidden*FEATURE_DIM]+=(dh.T@z).ravel();gradient[hidden*FEATURE_DIM:]+=dh.sum(axis=0)
    loss+=regularization*float(np.mean(theta**2));gradient+=2*regularization*theta/len(theta)
    return loss,gradient


class LearnedRepresentation:
    def __init__(self,document):
        if document.get('schema')!=SCHEMA or document.get('feature_names')!=list(FEATURE_NAMES):
            raise ValueError('Representation schema/feature mismatch')
        self.document=document;self.mean=np.asarray(document['input_mean'],dtype=float)
        self.scale=np.asarray(document['input_scale'],dtype=float);self.cutoff_hz=float(document['cutoff_hz'])
        self.network_layers=document.get('network_layers')
        self.encoder=np.asarray(document.get('encoder',np.zeros((1,FEATURE_DIM))),dtype=float)
        self.bias=np.asarray(document.get('encoder_bias',np.zeros(len(self.encoder))),dtype=float)
        if (self.mean.shape!=(FEATURE_DIM,) or self.scale.shape!=(FEATURE_DIM,) or np.any(self.scale<=0)
                or self.encoder.ndim!=2 or self.encoder.shape[1]!=FEATURE_DIM or self.bias.shape!=(len(self.encoder),)
                or not all(np.isfinite(v).all() for v in (self.mean,self.scale,self.encoder,self.bias))):
            raise ValueError('Invalid encoder parameters')
        if self.network_layers is not None:
            width=FEATURE_DIM
            for layer in self.network_layers:
                weight=np.asarray(layer['weight'],dtype=float);bias=np.asarray(layer['bias'],dtype=float)
                if weight.ndim!=2 or weight.shape[1]!=width or bias.shape!=(len(weight),) or not np.isfinite(weight).all() or not np.isfinite(bias).all():
                    raise ValueError('Invalid DAIML layer')
                width=len(weight)

    @classmethod
    def from_json(cls,path):return cls(json.loads(Path(path).read_text(encoding='utf-8')))

    def linear_features(self,x):
        x=np.asarray(x,dtype=float)
        if x.shape!=(FEATURE_DIM,) or not np.isfinite(x).all():raise ValueError('Expected finite raw12feature vector')
        return np.r_[1.,np.clip((x-self.mean)/self.scale,-8.,8.)]

    def constant_features(self,x):
        self.linear_features(x)
        return np.ones(1)

    def __call__(self,x):
        linear=self.linear_features(x)
        if self.network_layers is not None:
            value=linear[1:]
            for i,layer in enumerate(self.network_layers):
                value=np.asarray(layer['weight'])@value+np.asarray(layer['bias'])
                if i<len(self.network_layers)-1:value=np.maximum(value,0.)
            return np.r_[value,1.]
        return np.r_[linear,np.tanh(self.encoder@linear[1:]+self.bias)]


def train_daiml(*args,**kwargs):
    """Official-loss DAIML variant; see ``daiml.py`` for explicit adaptations."""
    from .daiml import train_daiml as train
    return train(*args,**kwargs)


def train_representation(tasks,path,seed=20261108,*,iterations=120,hidden=6,ridge=4.,cutoff_hz=5.,regularization=1e-4):
    """L-BFGS-B through support ridge and matched causal feature filters.

    The chronological query belongs to training tasks and selects the encoder;
    it is not reported as heldout evidence. Separate dev/final trajectories are
    never passed to this function. Existing models are never overwritten.
    """
    path=Path(path)
    if path.exists():raise FileExistsError('Refuse to overwrite frozen representation')
    prepared,mean,scale=_prepare(tasks)
    if iterations<1 or hidden<1 or ridge<=0:raise ValueError('Invalid optimizer dimensions')
    rng=np.random.default_rng(seed)
    initial=np.r_[rng.normal(0.,.25,(hidden,FEATURE_DIM)).ravel(),np.zeros(hidden)]
    history=[];best=[float('inf'),initial.copy()]
    def objective(theta):
        value,gradient=meta_objective(theta,prepared,mean,scale,hidden,ridge,cutoff_hz,regularization)
        history.append(dict(evaluation=len(history),training_query_objective=float(value),gradient_norm=float(np.linalg.norm(gradient))))
        if value<best[0]:best[:]=[value,theta.copy()]
        return value,gradient
    result=minimize(objective,initial,jac=True,method='L-BFGS-B',bounds=[(-3.,3.)]*len(initial),
        options=dict(maxiter=int(iterations),ftol=1e-10,gtol=1e-6,maxls=25))
    theta=best[1];records=[]
    for task in prepared:
        digest=hashlib.sha256(task['X'].astype('<f8').tobytes()+task['Y'].astype('<f8').tobytes()+task['dt'].astype('<f8').tobytes()).hexdigest()
        records.append(dict(id=task['id'],source=task['source'],rows=len(task['X']),support=[0,task['cut']],
            query=[task['cut'],len(task['X'])],sha256=digest,metadata=task['metadata']))
    document=dict(schema=SCHEMA,feature_names=list(FEATURE_NAMES),input_mean=mean.tolist(),input_scale=scale.tolist(),
        encoder=theta[:hidden*FEATURE_DIM].reshape(hidden,FEATURE_DIM).tolist(),encoder_bias=theta[hidden*FEATURE_DIM:].tolist(),
        initial_encoder=initial[:hidden*FEATURE_DIM].reshape(hidden,FEATURE_DIM).tolist(),initial_encoder_bias=initial[hidden*FEATURE_DIM:].tolist(),
        seed=int(seed),hidden=int(hidden),ridge=float(ridge),cutoff_hz=float(cutoff_hz),regularization=float(regularization),
        optimizer='scipy L-BFGS-B with analytic gradient through support ridge solve and causal2nd-orderButterworth adjoint',
        max_iterations=int(iterations),optimizer_iterations=int(result.nit),optimizer_evaluations=int(result.nfev),
        optimizer_success=bool(result.success),optimizer_message=str(result.message),
        initial_training_query_objective=history[0]['training_query_objective'],final_training_query_objective=float(best[0]),
        normalizer_fit='Training-task first60% support rows only',
        filter_contract='Y is H(raw residual proxy); training regressor is H(phi(raw previous-interval X)), same5Hz zero-initializedButterworth per task. Runtime output uses phi(current rawX).',
        training_tasks=records,training_history=history,heldout_tasks_accessed=False,production_changes=False)
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(document,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
    return document


class OnlineHead:
    """Projected continuous composite adaptation with Riccati process noise.

    a_dot=-lambda*a+P*phi_f*(y-phi_f*a)/R-P*phi_current*rate_error.
    P_dot=-2*lambda*P+Q*I-P*phi_f*phi_f.T*P/R.
    ``rate_error`` is desired minus measured rate, matching the subtraction of
    the predicted residual in the command. Frozen intervals stop all adaptation.
    Coefficient/output bounds are explicit practical additions to the paper law.
    """
    def __init__(self,dimension,ridge=4.,leak_per_s=.02,process_noise=.1,
                 measurement_noise=1.,tracking_gain=1.,weight_limit=12.,prediction_limit=6.):
        self.dimension=int(dimension);self.ridge=float(ridge);self.leak_per_s=float(leak_per_s)
        self.process_noise=float(process_noise);self.measurement_noise=float(measurement_noise)
        self.tracking_gain=float(tracking_gain);self.weight_limit=float(weight_limit);self.prediction_limit=float(prediction_limit)
        if (self.dimension<1 or self.ridge<=0 or self.process_noise<0 or self.measurement_noise<=0 or self.leak_per_s<0
                or self.weight_limit<=0 or self.prediction_limit<=0 or self.tracking_gain<0
                or not all(math.isfinite(x) for x in (ridge,leak_per_s,process_noise,measurement_noise,tracking_gain,weight_limit,prediction_limit))):
            raise ValueError('Invalid composite-head parameters')
        self.reset()

    def reset(self):
        self.weights=np.zeros((self.dimension,2));self.covariance=np.eye(self.dimension)/self.ridge
        self.updates=0;self.last={}

    def predict(self,features):
        features=np.asarray(features,dtype=float)
        if features.shape!=(self.dimension,) or not np.isfinite(features).all():raise ValueError('Invalid prediction feature')
        result=features@self.weights
        return result*min(1.,self.prediction_limit/max(float(np.linalg.norm(result)),1e-12))

    def update(self,features,label,dt,*,tracking_features=None,rate_error=None,frozen=False):
        if frozen:return False
        phi=np.asarray(features,dtype=float);y=np.asarray(label,dtype=float)
        current=phi if tracking_features is None else np.asarray(tracking_features,dtype=float)
        error=np.zeros(2) if rate_error is None else np.asarray(rate_error,dtype=float)
        if (phi.shape!=(self.dimension,) or current.shape!=phi.shape or y.shape!=(2,) or error.shape!=(2,)
                or not all(np.isfinite(v).all() for v in (phi,current,y,error)) or not math.isfinite(dt) or not 0<dt<=.25):
            raise ValueError('Invalid causal composite-adaptation sample')
        remaining=float(dt);steps=0;projected=False
        while remaining>1e-12:
            P=self.covariance;v=P@phi
            h=min(remaining,.002,.1/max(2*self.leak_per_s+float(phi@v)/self.measurement_noise,1e-9))
            innovation=y-phi@self.weights
            dw=(-self.leak_per_s*self.weights+np.outer(v,innovation)/self.measurement_noise
                -self.tracking_gain*np.outer(P@current,error))
            dP=-2*self.leak_per_s*P+self.process_noise*np.eye(self.dimension)-np.outer(v,v)/self.measurement_noise
            self.weights+=h*dw;self.covariance=P+h*dP
            self.covariance=.5*(self.covariance+self.covariance.T)
            norm=float(np.linalg.norm(self.weights))
            if norm>self.weight_limit:self.weights*=self.weight_limit/norm;projected=True
            remaining-=h;steps+=1
            if steps>10000:raise RuntimeError('Composite covariance integration exceeded step budget')
        self.updates+=1
        self.last=dict(substeps=steps,weight_projected=projected,innovation=y-phi@self.weights,
            covariance_trace=float(np.trace(self.covariance)))
        return True
