#!/usr/bin/env python3
"""Export speed/position plots from hash-verified actual captures in a prepared batch."""
import argparse
import json
from pathlib import Path
from final_scenario_review import load_capture
from final_validation_core import sha
from run_final_matrix import load_batch

def plot(batch,output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    batch,manifest=load_batch(batch);output=Path(output)
    if output.exists():raise ValueError('PLOT_OUTPUT_EXISTS')
    groups={}
    for entry in manifest['entries']:
        folder=batch/'captures'/entry['name']
        if (folder/'evaluation/summary.json').exists():
            receipt,summary,scene,rows,_=load_capture(folder)
            if receipt.get('scenario_sha256')!=entry['scenario_sha256'] or receipt.get('method')!=entry['method']:
                raise ValueError('PLOT_CAPTURE_DOES_NOT_MATCH_BATCH')
            groups.setdefault((entry['label'],entry['seed'],entry['repeat']),[]).append((entry,rows))
    output.mkdir(parents=True);plots=[]
    for (label,seed,repeat),runs in groups.items():
        figure,axes=plt.subplots(figsize=(9,4))
        for entry,rows in runs:
            axes.plot([r['route_s'] for r in rows],[r['speed']*3.6 for r in rows],label=entry['method'])
        axes.set(xlabel='Route distance (m)',ylabel='Measured speed (km/h)',title=f'{label}, seed {seed}, repetition {repeat}')
        axes.axhline(30.,color='gray',linestyle='--',linewidth=.8);axes.legend();axes.grid(alpha=.2)
        figure.tight_layout();path=output/f'{label}_seed{seed}_rep{repeat}.png';figure.savefig(path,dpi=160);plt.close(figure)
        plots.append(dict(file=path.name,sha256=sha(path),source_runs=[r[0]['name'] for r in runs]))
    (output/'plots.json').write_text(json.dumps(dict(plots=plots,batch_sha256=sha(batch/'batch.json'),scenario_passed=None),indent=2)+'\n')
    return plots

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--batch',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args();print('PLOTS',len(plot(a.batch,a.output)))
