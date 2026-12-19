"""Offline, timestamp-correct comparison of velocity and attitude response.

Positive fitted lag means estimate(t) resembles truth(t-lag). A fitted lag is
a waveform description, not proof of a transport delay or a retiming command.
"""
from bisect import bisect_right
import math


def interpolate(samples,stamp,max_gap):
    times,values=samples
    i=bisect_right(times,stamp)-1
    if i<0 or i>=len(times): return None
    if times[i]==stamp: return tuple(values[i])
    if i+1==len(times) or times[i+1]-times[i]>max_gap: return None
    fraction=(stamp-times[i])/(times[i+1]-times[i])
    return tuple(a+(b-a)*fraction for a,b in zip(values[i],values[i+1],strict=True))


def normalized(q):
    norm=math.hypot(*q)
    if not math.isfinite(norm) or norm<1e-10: raise ValueError("invalid quaternion")
    return tuple(v/norm for v in q)


def quaternion_at(samples,stamp,max_gap):
    times,values=samples
    i=bisect_right(times,stamp)-1
    if i<0: return None
    a=normalized(values[i])
    if times[i]==stamp: return a
    if i+1==len(times) or times[i+1]-times[i]>max_gap: return None
    b=normalized(values[i+1])
    if sum(x*y for x,y in zip(a,b,strict=True))<0: b=tuple(-v for v in b)
    f=(stamp-times[i])/(times[i+1]-times[i])
    return normalized(tuple(x+(y-x)*f for x,y in zip(a,b,strict=True)))


def quaternion_error_deg(a,b):
    a,b=normalized(a),normalized(b)
    return math.degrees(2*math.acos(min(1.,abs(sum(x*y for x,y in zip(a,b,strict=True))))))


def tilt_error_deg(a,b):
    def up(q):
        w,x,y,z=normalized(q)
        return (2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y))
    return math.degrees(math.acos(max(-1.,min(1.,sum(x*y for x,y in zip(up(a),up(b),strict=True))))))


def rmse(pairs):
    if not pairs: raise ValueError("empty comparison")
    return math.sqrt(sum(sum((a-b)**2 for a,b in zip(x,y,strict=True)) for x,y in pairs)/len(pairs))


def fit_models(samples,reference,*,train=(.30,1.20),validation=(1.20,1.80),lag_limit=.25,lag_step=.002):
    train_rows=[(t,v) for t,v in samples if train[0]<=t<train[1]]
    test_rows=[(t,v) for t,v in samples if validation[0]<=t<validation[1]]
    if len(train_rows)<20 or len(test_rows)<20: raise ValueError("insufficient common-window samples")
    count=round(lag_limit/lag_step)
    lags=[i*lag_step for i in range(-count,count+1)]
    def pairs(rows,lag):
        result=[]
        for t,v in rows:
            expected=reference(t-lag)
            if expected is None or not all(math.isfinite(x) for x in (*v,*expected)):
                raise ValueError("reference does not cover the fixed comparison window")
            result.append((v,expected))
        return result
    training_errors=[rmse(pairs(train_rows,lag)) for lag in lags]
    best=min(range(len(lags)),key=lambda i:(training_errors[i],abs(lags[i])))
    train_zero=pairs(train_rows,0.)
    denominator=sum(sum(v*v for v in truth) for _,truth in train_zero)
    gain=sum(sum(a*b for a,b in zip(measured,truth,strict=True)) for measured,truth in train_zero)/denominator if denominator>1e-12 else None
    bias=tuple(sum(measured[k]-truth[k] for measured,truth in train_zero)/len(train_zero) for k in range(len(train_zero[0][0])))
    test_zero=pairs(test_rows,0.)
    return dict(train_samples=len(train_rows),validation_samples=len(test_rows),
        fitted_lag_s=lags[best],lag_at_search_boundary=best in (0,len(lags)-1),
        training_zero_lag_rmse=rmse(train_zero),training_lag_rmse=training_errors[best],
        validation_zero_lag_rmse=rmse(test_zero),validation_lag_rmse=rmse(pairs(test_rows,lags[best])),
        fitted_gain=gain,validation_gain_only_rmse=rmse([(v,tuple(gain*x for x in truth)) for v,truth in test_zero]) if gain is not None else None,
        fitted_bias=list(bias),validation_bias_only_rmse=rmse([(v,tuple(x+b for x,b in zip(truth,bias,strict=True))) for v,truth in test_zero]),
        train_interval_s=list(train),validation_interval_s=list(validation),lag_search_s=[-lag_limit,lag_limit],lag_step_s=lag_step)
