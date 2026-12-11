"""Separate point-mass original-equation guidance examples, not flown landings."""
import numpy as np
from .bootstrap import static_context
from .common import make_spec,dump,OUT
from .linsen import LinsenGuidance
from .spannagl import solve_guidance


def main():
    spec=make_spec(static_context());records=[]
    scenarios=[('transfer2m',[0.,0.,.8],[2.,0.,.8],'transfer'),
               ('descent',[0.,0.,2.],[.5,0.,.2],'descent')]
    for name,initial,target,phase in scenarios:
        first=LinsenGuidance(spec).plan(np.r_[initial,[0.,0.,0.]],target)
        second=solve_guidance(spec,initial,[0.,0.,0.],target,phase=phase)
        for method,result in [('Linsen',first),('Spannagl',second)]:
            record={key:value.tolist() if isinstance(value,np.ndarray) else value for key,value in result.items()}
            record.update(method=method,scenario=name,initial=initial,target=target)
            records.append(record)
            print(method,name,result['success'],result['constraint_violation'])
    dump(OUT/'guidance.json',records)


if __name__=='__main__':main()
