#!/usr/bin/env python3
"""Offline Srot PR #39 vs bounded oracles; never produces a physical slot map."""
import argparse
import hashlib
import json
from pathlib import Path
import runpy
import subprocess
import tempfile

import numpy as np
from scipy.optimize import linprog, lsq_linear
from scipy.spatial.transform import Rotation
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PIN = '7b445a011722534b7144a7f8731b8f2be2f224ee'
SITL_PIN = '18225f6d9c0164c4137ee4a1a754055162b4985a'
# FLU -> right/forward/up: same proper rotation for forces and moments.
RFU = np.array([[0,-1,0],[1,0,0],[0,0,1]])


def ray_lp(B, w, lo, hi, cap: float | None=1.):
    """Maximum attainable multiple of w, with all orthogonal components zero."""
    res = linprog([0.]*B.shape[1]+[-1.], A_eq=np.column_stack((B,-w)), b_eq=np.zeros(6),
                  bounds=[*zip(lo,hi),(0.,cap)], method='highs')
    if not res.success:
        raise RuntimeError(res.message)
    np.testing.assert_allclose(B@res.x[:-1], res.x[-1]*w, atol=1e-8)
    return res.x[-1]


def redistribute(u, null, lo, hi):
    """Simulation candidate: add one null vector to the unscaled native solution.

    Intersect the station intervals for the scalar null coefficient. Preserve the
    native minimum-norm solution if possible. Assumes zero lies inside all bounds.
    """
    assert np.all(lo<=0) and np.all(hi>=0)
    def fit(scale):
        left, right = -np.inf, np.inf
        for x,n,l,h in zip(scale*u,null,lo,hi):
            if abs(n)<1e-12:
                if not l-1e-12<=x<=h+1e-12: return None
            else:
                a,b=(l-x)/n,(h-x)/n
                left,right=max(left,min(a,b)),min(right,max(a,b))
        if left<=right: return scale*u + null*np.clip(0.,left,right)
        return None
    full=fit(1.)
    if full is not None: return 1.,full
    a,b=0.,1.
    for _ in range(36):
        mid=(a+b)/2
        if fit(mid) is None: b=mid
        else: a=mid
    outputs=fit(a)
    if outputs is None: raise RuntimeError('lost feasible null interval')
    return a,outputs


def native(repo, out, xyz, axes, demands, pin=PIN):
    # Read Git objects, not working files. Never build inside the source checkout.
    inc=out/'src/control'; inc.mkdir(parents=True)
    frames=inc/'frames.h'
    for name in ('allocator.cpp','allocator.h','frames.h'):
        (inc/name).write_bytes(subprocess.check_output(['git','-C',repo,'show',f'{pin}:src/control/{name}']))
    test=out/'native_test.cpp'
    test.write_bytes(subprocess.check_output(['git','-C',repo,'show',f'{pin}:test/native/test_allocator.cpp']))
    def build(src, exe):
        subprocess.run(['g++','-std=c++17','-O2','-ffp-contract=off','-I',inc.parent,
                        inc/'allocator.cpp',src,'-o',exe],check=True,timeout=60)
    build(test,out/'native_test')
    with (out/'upstream-tests.log').open('x') as f:
        subprocess.run([out/'native_test'],stdout=f,check=True)
    def vec(x): return '{'+','.join(f'{float(v):.12e}f' for v in RFU@x)+'}'
    entries=',\n'.join('{"station",'+vec(p)+','+vec(d)+'}' for p,d in zip(xyz,axes))
    original=frames.read_text(); marker='switch (cls) {'
    if original.count(marker)!=1: raise ValueError('unexpected frame lookup at pinned revision')
    frames.write_text(original.replace(marker,'static const Thruster stations[]={'+entries+'};\n'
                      'static const Frame sim={"sim_only",7,stations};\n'+marker+'case 77: return &sim;'))
    exe = out / ('probe' if pin == SITL_PIN else 'allocator_probe')
    build(HERE/'allocator_probe.cpp',exe)
    raw=subprocess.check_output([exe],text=True,input=''.join(
        ' '.join(map(str,np.r_[RFU@d[:3],RFU@d[3:]]))+'\n' for d in demands))
    (out/'native.txt').write_text(raw)
    auth,*rows=[np.fromstring(l,sep=' ') for l in raw.splitlines()]
    return np.abs(np.r_[RFU.T@auth[:3],RFU.T@auth[3:]]),rows


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('firmware_repo',type=Path)
    p.add_argument('--sitl',action='store_true',help='build the pinned candidate and verify its live-load oracle')
    args=p.parse_args()
    model=ROOT/'install/mongla_description/share/mongla_description/model'
    raw=(model/'vehicle.yaml').read_bytes(); cfg=yaml.safe_load(raw); names=list(cfg['stations'])
    cg=np.array(cfg['body']['cg']); stations=list(cfg['stations'].values()); assert len(stations)==7
    pos=np.array([s['xyz'] for s in stations]); axes=np.array([Rotation.from_euler('xyz',s['rpy']).apply([0,0,1]) for s in stations])
    wrench=runpy.run_path(str(model/'geometry.py'))['unit_wrench']
    B=np.array([wrench(x,d,cg) for x,d in zip(pos,axes)]).T
    # Divide moments by the nominal body length before conditioning or scoring residuals.
    W=np.diag([1.]*3+[1./cfg['body']['length']]*3); _,s,vh=np.linalg.svd(W@B)
    assert np.linalg.matrix_rank(W@B)==6
    lo,hi=-np.ones(7),np.ones(7); eye=np.eye(6)
    limits=[ray_lp(B,d,lo,hi,cap=None) for d in eye]; losses={}
    for j,name in enumerate(names):
        l,h=lo.copy(),hi.copy(); l[j]=h[j]=0.
        losses[name]={'rank':int(np.linalg.matrix_rank(np.delete(W@B,j,axis=1))),
                      'axis_authority':[ray_lp(B,d,l,h,cap=None) for d in eye]}
    rng=np.random.default_rng(39)
    mixed=np.array([0,0,-.55,.7,0,0]); demands=[*eye,*-eye,mixed,*rng.uniform(-1,1,(128,6))]
    out=Path(tempfile.mkdtemp(prefix='allocator.',dir=ROOT/'.local')); print('Evidence:',out,flush=True)
    source=args.firmware_repo.resolve(strict=True)
    if args.sitl and not source.is_relative_to(ROOT/'.local'):
        p.error('use an isolated allocator source under .local')
    pin=SITL_PIN if args.sitl else PIN
    auth,rows=native(source,out,pos-cg,axes,demands,pin)
    np.testing.assert_allclose(auth,1/np.abs(np.linalg.pinv(B)).max(axis=0),rtol=2e-6)
    if args.sitl:
        scale_error=[]
        for demand,row in zip(demands,rows,strict=True):
            wrench=auth*demand
            scale,stations=row[0],row[1:]
            target=ray_lp(B,wrench,lo,hi)
            np.testing.assert_allclose(B@stations,wrench*scale,atol=8e-7)
            np.testing.assert_allclose(scale,target,atol=2e-6)
            if max(abs(stations))>1+1e-7:
                raise ValueError('native station exceeded its symmetric capacity')
            scale_error.append(abs(scale-target))
        report={'pin':pin,'model_sha256':hashlib.sha256(raw).hexdigest(),'names':names,
                'candidate_executable_sha256':hashlib.sha256((out/'probe').read_bytes()).hexdigest(),
                'cases':len(demands),'max_scale_error':max(scale_error)}
        (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        print('PASS candidate:',out/'report.json',report['cases'],'cases')
        return
    gains=[]; scores={}; cases=0; example={}; octave_bounds=[]
    for i,(d,row) in enumerate(zip(demands,rows,strict=True)):
        w=auth*d; old,u=row[0],row[1:]; unscaled=u/old
        np.testing.assert_allclose(B@u,w*old,atol=6e-7); assert abs(u).max()<=1+1e-7
        for mode in ('nominal','derated','first_step_slew','port_out'):
            l,h=lo.copy(),hi.copy()
            if mode=='derated': l*=.65; h[2]=.45
            elif mode=='first_step_slew': l*=.2; h*=.2  # from zero only, not a dynamic rate test
            elif mode=='port_out': l[names.index('outboard_port')]=h[names.index('outboard_port')]=0
            scale,outputs=redistribute(unscaled,vh[-1],l,h); oracle=ray_lp(B,w,l,h)
            np.testing.assert_allclose(scale,oracle,atol=2e-6)
            np.testing.assert_allclose(B@outputs,w*scale,atol=8e-7)
            assert np.all(outputs>=l-1e-8) and np.all(outputs<=h+1e-8)
            clip=np.clip(unscaled,l,h); live=h>l
            ls=lsq_linear((W@B)[:,live],W@w,bounds=(l[live],h[live]),method='bvls'); assert ls.success
            residual=lambda x: float(np.linalg.norm(W@(B@x-w)))
            optimum=float(np.linalg.norm(ls.fun)); assert optimum<=min(residual(outputs),residual(clip))+1e-6
            if i==12:
                octave_bounds.append(np.r_[l,h,scale])
                scores[mode]={'direction_scale':scale,'oracle_scale':oracle,'clipped_residual':residual(clip),
                              'direction_residual':residual(outputs),'bounded_ls_residual':optimum}
                if mode=='nominal':
                    example={'requested':w.tolist(),'baseline_scale':old,'baseline_station_N':dict(zip(names,u)),
                             'candidate_station_N':dict(zip(names,outputs)),'achieved':(B@outputs).tolist()}
            if mode=='nominal': gains.append(scale-old)
            cases+=1
    assert scores['nominal']['direction_scale']==1 and example['baseline_scale']<.85
    result={'pin':PIN,'model_sha256':hashlib.sha256(raw).hexdigest(),'about':'proxy CG, FLU, N and N m',
            'bounds':'synthetic +/-1 N per station; normalized native output mapped linearly to test force only',
            'names':names,'B':B.tolist(),'condition_length_scaled':s[0]/s[-1], 'singular_values':s.tolist(),
            'axis_order':['surge','sway','heave','roll','pitch','yaw'],'native_authority':auth.tolist(),
            'bounded_authority':limits,'single_station_loss':losses,'cases':cases,'mixed':example,'scores':scores,
            'nominal_scale_improvements_over_1pct':sum(float(x)>.01 for x in gains)}
    np.savetxt(out/'ray.csv',np.column_stack((B,-auth*mixed)),delimiter=',')
    np.savetxt(out/'bounds.csv',octave_bounds,delimiter=',')
    (out/'report.json').write_text(json.dumps(result,indent=2)+'\n')
    print(f'PASS: {cases} bounded comparisons; mixed native {example["baseline_scale"]:.5f} vs feasible 1.00000; loss ranks { {n:v["rank"] for n,v in losses.items()} }')

if __name__=='__main__': main()
