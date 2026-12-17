#!/usr/bin/env python3
"""Plot the 15 initial drives and the 15x14 directed place-to-place drives."""
import argparse
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap,BoundaryNorm
from matplotlib.font_manager import FontProperties
import numpy as np

ROOT=Path(__file__).resolve().parents[1]


def render(folder):
    summary=json.loads((folder/'summary.json').read_text())
    places=json.loads((ROOT/'recordings/saved_places.json').read_text())['places']
    font_file=Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    font=FontProperties(fname=font_file) if font_file.exists() else FontProperties()
    matrix=np.zeros((16,15))
    for i in range(15):matrix[i+1,i]=-1
    for case in summary['results']:
        matrix[case['source_index']+1,case['target_index']]=1 if case['passed'] else 2
    fig,ax=plt.subplots(figsize=(14,11))
    colors=ListedColormap(['white','#d9d9d9','#85cda2','#ee8080'])
    ax.imshow(matrix,cmap=colors,norm=BoundaryNorm([-1.5,-.5,.5,1.5,2.5],4),aspect='auto')
    ax.set_xticks(range(15),[p['name'] for p in places],rotation=55,ha='right',fontproperties=font)
    ax.set_yticks(range(16),['초기 위치']+[p['name'] for p in places],fontproperties=font)
    labels={-1:'—',0:'·',1:'○',2:'×'}
    for i in range(16):
        for j in range(15):ax.text(j,i,labels[int(matrix[i,j])],ha='center',va='center',fontproperties=font)
    ax.set_xticks(np.arange(-.5,15,1),minor=True);ax.set_yticks(np.arange(-.5,16,1),minor=True)
    ax.grid(which='minor',color='white',lw=1);ax.tick_params(which='minor',bottom=False,left=False)
    ax.set_title(f'225개 경로 제어 모형 검사: {summary["completed"]}/225 완료, {summary["passed"]} 성공, {summary["failed"]} 실패\n'
                 '실제 MORAI 노면·연석·충돌 검증 미포함',fontproperties=font,pad=18)
    ax.set_xlabel('도착지',fontproperties=font);ax.set_ylabel('출발지',fontproperties=font)
    fig.tight_layout();output=folder/'matrix.png';fig.savefig(output,dpi=150);plt.close(fig)
    return output


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--folder',type=Path,default=ROOT/'validation/matrix225')
    args=parser.parse_args();print(render(args.folder))
