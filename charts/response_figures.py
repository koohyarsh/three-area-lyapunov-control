"""Plot the matched one-step results. Run with the raw trajectories as argument 1."""
from pathlib import Path
import sys
import numpy as np
import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator,FuncFormatter

HERE=Path(__file__).resolve().parent
source=Path(sys.argv[1]) if len(sys.argv)>1 else HERE.parent/'sim'/'trajectories.npz'
z=np.load(source)
t=z['t']-2.0
colors=['#536273','#007E7A','#501E85']
linestyles=[(0,(4.6,2.4)),(0,(1.2,1.9)),'solid']
names=['Integral AGC','Filtered PID','Proposed cubic damping']
mpl.rcParams.update({'font.family':'DejaVu Sans','font.size':12,'pdf.fonttype':42,'axes.spines.right':False,'axes.spines.top':False,
 'axes.edgecolor':'#9B9EA3','xtick.color':'#44494E','ytick.color':'#44494E','axes.labelcolor':'#292D34','axes.unicode_minus':True,
 'lines.solid_capstyle':'round','savefig.transparent':False})

def tickfmt(x,pos):
    if abs(x)<1e-10:return '0'
    return ('%g'%x).replace('-','−')

def draw(key,ytitles,yp,filename):
    arr=z[key][:3]; amp=abs(arr[:,t>=0]).max()
    # Extend the window well beyond the last noticeable excursion from the zero line.
    rem=np.max(np.abs(arr),axis=(0,2))
    inds=np.where((rem>.011*amp)&(t>=0))[0]
    last=t[inds[-1]] if len(inds) else t[-1]
    window=30.0  # Same time scale for both panels; all three controls settle within it.
    window=min(window,t[-1])
    # Use a common horizontal range on both figures when supplied.
    if len(sys.argv)>2: window=min(float(sys.argv[2]),t[-1])
    pre=0.8 if window<=30 else 1.5
    use=(t>=-pre)&(t<=window+.001)
    lim=[arr[:,use].min(),arr[:,use].max()]
    span=lim[1]-lim[0]
    ylims=(lim[0]-.08*span,lim[1]+.11*span)
    fig,axs=plt.subplots(1,3,sharex=True,sharey=True,figsize=(11.4,3.3))
    fig.subplots_adjust(left=.079,right=.993,bottom=.215,top=.762,wspace=.17)
    for i,(ax,title) in enumerate(zip(axs,ytitles)):
        ax.set_axisbelow(True); ax.grid(axis='y',color='#E5E6E9',lw=.7)
        ax.axhline(0,color='#9B9EA3',lw=.95,zorder=1.4)
        # All curves are measured from the instant load is applied.
        for j in range(3):
            ax.plot(t[use],arr[j,use,i],color=colors[j],linestyle=linestyles[j],
                    linewidth=[1.55,1.78,1.82][j],label=names[j],zorder=3+j*.25)
        ax.set_xlim(-pre,window);ax.set_ylim(*ylims)
        ax.set_title(title,fontsize=13.7,fontweight='semibold',color='#262832',pad=4.4,loc='left')
        ax.tick_params(axis='both',length=3, width=.7, labelsize=10.5)
        ax.yaxis.set_major_locator(MaxNLocator(nbins=5,steps=[1,2,2.5,4,5,10],min_n_ticks=3))
        ax.xaxis.set_major_locator(MaxNLocator(nbins=5,steps=[1,2,2.5,5,10],integer=True))
        ax.xaxis.set_major_formatter(FuncFormatter(tickfmt));ax.yaxis.set_major_formatter(FuncFormatter(tickfmt))
    axs[0].set_ylabel(yp,fontsize=11.5,labelpad=5)
    fig.supxlabel('Time after load increase (s)',x=.53,y=.055,fontsize=12)
    handles,labels=axs[0].get_legend_handles_labels()
    fig.legend(handles,labels,loc='upper center',bbox_to_anchor=(.53,1.017),
               frameon=False,ncol=3,columnspacing=2.7,handlelength=2.8,handletextpad=.6,fontsize=12)
    fig.savefig(HERE/(filename+'.pdf'),facecolor='white', metadata={'Title':yp+' after the Area 1 load increase'})
    fig.savefig(HERE/(filename+'.png'),facecolor='white',dpi=135)
    plt.close(fig)
    print(filename, 'window_s',window,'last_1pct_s',last,'global_min_max',lim,'terminal_error',np.max(abs(arr[:,-1,:])))

draw('f_hz',['Area 1','Area 2','Area 3'],'Frequency deviation (Hz)','frequency')
draw('tie_mw',['Line 1 → 2','Line 1 → 3','Line 2 → 3'],'Tie-line deviation (MW)','tieline')
