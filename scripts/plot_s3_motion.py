#!/usr/bin/env python3
"""Plot recorded cb1/taper S3 speed samples; does not generate simulated motion."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace

from analyze_s3_motion import normalize,read_input


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--archive',type=Path,required=True)
    p.add_argument('--member',default='closed_s3_prop_cb1.csv')
    p.add_argument('--taper-csv',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():
        raise ValueError('OUTPUT_EXISTS')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    inputs=[('cb1','#3268a8',SimpleNamespace(archive=a.archive,member=a.member,csv=None,capture=None)),
            ('controller taper','#df7a23',SimpleNamespace(archive=None,csv=a.taper_csv,capture=None))]
    fig,axes=plt.subplots(1,2,figsize=(12,4.5),layout='constrained')
    provenance={}
    for label,color,spec in inputs:
        raw,source=read_input(spec);rows,_=normalize(raw)
        provenance[label]=source
        for axis,limits in zip(axes,((37.5,52.8),(52.9,61.))):
            part=[r for r in rows if limits[0]<=r['route_s']<=limits[1]]
            axis.plot([r['route_s'] for r in part],[r['speed'] for r in part],
                      color=color,label=label,linewidth=1.4)
        emergencies=[r for r in rows if 38<=r['route_s']<=52.6 and r['risk_emergency'] is True
                     and 'STOPPING_ENVELOPE_EXCEEDED' in r['risk_reason']]
        axes[0].scatter([r['route_s'] for r in emergencies],[r['speed'] for r in emergencies],
                        marker='x',color=color,s=35,zorder=3)
    axes[0].set_title('Approach: envelope emergency samples marked x')
    axes[1].set_title('Creep: repeated near-stops disappear in taper run')
    axes[1].plot([52.9,61],[1.,1.],color='#777777',linestyle='--',linewidth=1,label='1 m/s reference')
    axes[1].set_ylim(-.05,1.1)
    for axis in axes:
        axis.set_xlabel('Route s (m)');axis.set_ylabel('Recorded ego speed (m/s)')
        axis.grid(alpha=.2);axis.legend(fontsize=9)
    fig.suptitle('S3 recorded legacy runs: cb1 and controller taper',fontsize=14)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    fig.savefig(a.output,dpi=160)
    plt.close(fig)
    a.output.with_suffix('.sources.json').write_text(json.dumps(dict(
        sources=provenance,scope='Different legacy runs; preview/tolerance are not retested here.',
        timing_used=False),indent=2)+'\n')
    print(a.output)


if __name__=='__main__':
    main()
