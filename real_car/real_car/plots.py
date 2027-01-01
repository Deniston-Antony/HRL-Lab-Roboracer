"""One look for all our figures (report.py, plot_study.py): colours that also work for colour-blind readers."""
import matplotlib
matplotlib.use('Agg')                       # no screen needed, only files
import matplotlib.pyplot as plt             # noqa: E402
from matplotlib.colors import LinearSegmentedColormap   # noqa: E402

BLUE, ORANGE, AQUA = '#257de0', '#f47230', '#00b894'    # series 1, 2, 3
INK, GREY, LIGHT = '#191919', '#666666', '#d9d9d9'      # text, secondary text, everything in the background
BAD = '#dc3c3d'
SPEED = LinearSegmentedColormap.from_list('speed', ['#cce3fd', '#84b9f3', '#338ced', '#1b64be', '#0e3d7e'])     # slow -> fast

plt.rcParams.update({
    'font.size': 10, 'axes.titlesize': 11, 'axes.titleweight': 'bold', 'axes.titlelocation': 'left',
    'axes.labelcolor': GREY, 'axes.edgecolor': LIGHT, 'xtick.color': GREY, 'ytick.color': GREY, 'text.color': INK,
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True, 'grid.color': '#ececec', 'grid.linewidth': 0.8,
    'axes.axisbelow': True, 'lines.linewidth': 1.8, 'legend.frameon': False, 'figure.facecolor': 'white', 'savefig.dpi': 150})


def limit(ax, value, text, axis='y'):
    """Dashed line for a limit, with its name and number."""
    if axis == 'y':
        ax.axhline(value, color=GREY, lw=1.2, ls=(0, (6, 4)))
        ax.annotate(text, (1, value), xycoords=('axes fraction', 'data'), xytext=(-2, 3), textcoords='offset points',
                    ha='right', color=GREY, fontsize=9)
    else:
        ax.axvline(value, color=GREY, lw=1.2, ls=(0, (6, 4)))
        ax.annotate(text, (value, 1), xycoords=('data', 'axes fraction'), xytext=(4, -10), textcoords='offset points',
                    color=GREY, fontsize=9)


def tiles(fig, items, y=0.86, left=0.05, width=0.9):
    """Big numbers in a row: [(label, value), ...]"""
    for k, (label, value) in enumerate(items):
        x = left + width * k / len(items)
        fig.text(x, y + 0.035, label, color=GREY, fontsize=9)
        fig.text(x, y, value, fontsize=17, fontweight='bold')
