"""Regenerate the two figures from this fixed, ordered 2026-12-16 session."""
import csv, math
from pathlib import Path
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np
f = '/System/Library/Fonts/STHeiti Medium.ttc'
if Path(f).exists():
    font_manager.fontManager.addfont(f)
plt.rcParams.update({'font.family': font_manager.FontProperties(fname=f).get_name() if Path(f).exists() else 'sans-serif', 'axes.unicode_minus': False})
d = Path(__file__).resolve().parent
with (d / 'sweep.csv').open() as f:
    rows = list(csv.DictReader(f))

def series(key, ids):
    return np.array([float(rows[i][key]) for i in ids])
inc = range(10, 25)
# Descending reference combines the return above 70° and the later low-end sweep.
dec = [24, *range(25, 33), 34, 36, *range(43, 48)]
ink = '#183044'
mut = '#51687c'
teal = '#008879'
blue = '#345ec0'
rust = '#b64820'
fig = plt.figure(figsize=(13.4, 7.3), facecolor='#f7fafc')

def txt(x, y, s, size, c=ink):
    fig.text(x, y, s, fontsize=size, color=c)
txt(0.043, 0.91, 'F2   /   雲台活動範圍', 23)
txt(0.043, 0.852, '2026.12.16     •     兩軸分段測試     /     雷射斷電     /     各點釋放後拍攝', 12, mut)
ax = fig.add_axes([0.015, 0.125, 0.47, 0.68], aspect='equal')
ax.axis('off')
ax.set(xlim=(-1.19, 1.19), ylim=(-1.11, 1.24))
ax.add_patch(plt.Circle((0, 0), 1, fc='#edf3f8', ec='#93aabc'))

def proj(p, t):
    a, b = (np.deg2rad(np.array(p) - 90), np.deg2rad(t))
    e = math.radians(48)
    x, y, z = (np.cos(b) * np.cos(a), np.cos(b) * np.sin(a), np.sin(b))
    return (y, z * np.cos(e) - x * np.sin(e), x * np.cos(e) + z * np.sin(e))

def line(p, t, c, ls='-', lw=1):
    x, y, z = proj(p, t)
    ax.plot(np.where(z >= -0.01, x, np.nan), y, ls, color=c, lw=lw)
for t in range(-75, 90, 15):
    line(np.arange(-90, 271), t, '#c7d6e0' if t else '#829db1', lw=0.7 if t else 1.4)
for p in range(-90, 270, 30):
    line(p, np.arange(-90, 91), '#c7d6e0', lw=0.7)
for a, b, c, cap in [(60, 90, teal, 60), (90, 120, blue, 120)]:
    ps = np.arange(20, 161)
    x, y, z = proj(np.r_[ps, ps[::-1]], np.r_[np.full(141, a), np.full(141, b)])
    ax.fill(x, y, color=c, alpha=0.26)
    line(ps, cap, c, lw=2)
    for p in [20, 125, 160]:
        line(p, np.arange(a, b + 1), c, lw=1.3)
    xx, yy, _ = proj(np.arange(20, 161, 10), cap)
    ax.scatter(xx, yy, s=19, fc='white', ec=c, zorder=5)
for p in [20, 160]:
    x, y, _ = proj(p, 60)
    ax.text(x * 1.08, y - 0.08, str(p) + '°', ha='right' if p == 20 else 'left', color=teal, fontsize=11)
x, y, _ = proj(90, 90)
ax.plot([0, 0], [0, y], ':', color=ink)
ax.scatter([0, 0], [0, y], s=23, color=ink, zorder=6)
ax.text(0, -0.1, '雲台', ha='center', color=ink)
ax.text(0, 0.38, 'Tilt 90° 端', ha='center', color=teal, fontsize=11, bbox=dict(facecolor='#e5f6f3', edgecolor='none', pad=2))
ax.text(0, 1.105, 'Tilt 20° 端', ha='center', color=blue, fontsize=12)
ax.text(0.52, -0.69, '水平圈', ha='center', color=mut, fontsize=11)
ax.annotate('正上方', xy=(0, y), xytext=(0.63, 0.75), color=ink, arrowprops=dict(arrowstyle='-', color=mut))
txt(0.055, 0.118, '球面推估    /    Pan 20° 至 160°，圓點為兩端掃描取樣', 12)
txt(0.055, 0.066, '以畫面垂直為上方，Pan 採指令角。未校正車頭方位與地平線。', 10, mut)
ax = fig.add_axes([0.535, 0.285, 0.414, 0.46], facecolor='white')
txt(0.53, 0.794, 'Tilt 往返曲線    /    Pan 固定 125°', 15)
ax.axvspan(95, 160, color='#fae9dd')
ax.axhline(90, ls=':', c=mut)
ax.grid(axis='y', color='#dde5ec')
for ids, c, lab in [(inc, teal, '指令遞增'), (dec, blue, '遞減（合併兩段）')]:
    ax.plot(series('tilt_cmd', ids), series('side_deg', ids), marker='o', ms=5, lw=2.3, color=c, label=lab)
ax.text(126, 84, '釋放後位置趨同', color=rust, ha='center', fontsize=11)
ax.set(xticks=range(20, 161, 20), yticks=[60, 75, 90, 105, 120], xlim=(16, 164), ylim=(50, 127))
ax.set_xlabel('Tilt 指令（度）', color=ink, fontsize=11)
ax.set_ylabel('側拍投影方向（度）', color=ink, fontsize=11)
ax.spines[:].set_visible(False)
ax.tick_params(colors=mut, length=0, pad=7, labelsize=11)
ax.legend(frameon=False, loc='upper right', fontsize=11)
txt(0.53, 0.118, '投影方向 90° 表示朝畫面正上方，跨過後會轉向另一側。', 11)
txt(0.53, 0.066, '色塊內部由邊界推估。側拍投影角與實際機械角可能有差異。', 10, mut)
fig.savefig(d / 'sphere.png', dpi=150)
plt.close(fig)
from matplotlib.patches import Circle, FancyBboxPatch, Wedge, Arc, Ellipse
fig = plt.figure(figsize=(15, 8.9), facecolor='#fafbf9')
ax = fig.add_axes([0, 0, 1, 1], xlim=(0, 1500), ylim=(0, 890))
ax.axis('off')
navy = '#172f42'
grey = '#587080'
gold = '#efb431'
tyre = '#243442'
red = '#cf4931'
green = '#007e78'
deck = '#cfe1e8'

def text(x, y, s, n=14, c=navy, h='center', **kw):
    ax.text(x, y, s, ha=h, va='center', fontsize=n, color=c, **kw)

def box(x, y, w, h, c, k=0, ec='none', lw=1):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle=f'round,pad=0,rounding_size={k}', facecolor=c, edgecolor=ec, lw=lw))

def cir(x, y, r, c, ec='none', lw=1):
    ax.add_patch(Circle((x, y), r, color=None, fc=c, ec=ec, lw=lw))

def line(x, y, X, Y, c, w=1, ls='-'):
    ax.plot([x, X], [y, Y], ls, color=c, lw=w, solid_capstyle='round')

def arr(x, y, X, Y, c, w=2, sz=17):
    ax.annotate('', xy=(X, Y), xytext=(x, y), arrowprops={'arrowstyle': '-|>', 'lw': w, 'color': c, 'mutation_scale': sz, 'shrinkA': 0, 'shrinkB': 0}, zorder=2.1)

def at(x, y, r, a):
    return (x + r * math.cos(math.radians(a)), y + r * math.sin(math.radians(a)))

def fan(x, y, r, a, b, tint, c):
    ax.add_patch(Wedge((x, y), r, a, b, fc=tint))
    ax.add_patch(Arc((x, y), 2 * r, 2 * r, theta1=a, theta2=b, color=c, lw=2.2))
    for v in np.linspace(a, b, 7):
        line(*at(x, y, r - 9, v), *at(x, y, r, v), c, 1.3)

def wheel(x, y, r):
    for m, cl in [(1, tyre), (0.89, '#101d28'), (0.77, gold), (0.58, '#cc8e15'), (0.48, '#ffce55'), (0.19, tyre), (0.09, '#b5c3c9')]:
        cir(x, y, m * r, cl)
    for a in range(0, 360, 15):
        line(*at(x, y, r * 0.93, a), *at(x, y, r * 1.01, a), '#415160', 2)
    for a in range(0, 360, 60):
        cir(*at(x, y, r * 0.35, a), 0.078 * r, '#b27b20')

def side():
    ax.add_patch(Ellipse((471, 132), 490, 20, fc='#e1e7e8'))
    line(108, 133, 776, 133, '#c5d2d7', 1.3)
    for x in [257, 407, 543, 665]:
        box(x, 198, 8, 73, '#b29058', 2)
        box(x + 1, 199, 2, 72, '#efce8f')
    box(234, 186, 458, 15, deck, 7, '#8ca7b4')
    box(246, 262, 446, 12, deck, 6, '#8ca7b4')
    box(277, 202, 107, 12, '#ae3d33', 2)
    box(283, 214, 32, 27, '#1a72b0', 3)
    for x in range(324, 376, 8):
        box(x, 214, 6, 33, tyre, 1)
    box(417, 206, 107, 29, '#31588d', 3)
    for x in range(427, 518, 10):
        box(x, 234, 4, 6, '#c6a463')
    box(462, 276, 187, 43, '#344a59', 7)
    box(471, 283, 165, 5, '#638092', 2)
    box(452, 319, 207, 8, '#2c8466', 3)
    box(463, 327, 81, 12, '#243442', 2)
    for x in range(469, 544, 9):
        box(x, 339, 3, 8, '#b58b40')
    for x in [559, 603]:
        box(x, 327, 39, 29, '#99adb7', 3)
        box(x + 6, 330, 27, 8, '#405969', 1)
    text(556, 300, 'Raspberry Pi', 10, 'white')
    box(272, 274, 125, 10, navy, 4)
    box(302, 284, 64, 18, '#324b5b', 5)
    box(288, 302, 89, 49, tyre, 7)
    box(292, 316, 62, 27, '#455763', 3)
    for i, col in enumerate(['#b34e2b', '#fab943', '#253443']):
        ax.add_patch(Arc((414, 331 + i * 3), 89, 43, theta1=180, theta2=360, lw=1.7, color=col))
    for r, w, c in [(0, 20, tyre), (31, 17, '#475967'), (44, 11, '#d7a042'), (56, 11, '#ffe0a1')]:
        line(*at(331, 347, r, 120), *at(331, 347, r + 21 if r else 33, 120), c, w)
    cir(331, 347, 16, '#12232e')
    cir(331, 347, 8, '#a5bac3')
    cir(331, 347, 4, tyre)
    wheel(524, 196, 63)
    box(287, 161, 25, 25, grey, 3)
    cir(300, 151, 18, tyre)
    cir(300, 151, 9, '#abbcc4')
text(54, 831, 'F2 雲台轉動時，雷射會指向哪裡？', 26, navy, 'left')
text(55, 782, '依照目前安裝方向推估，雷射主要朝車頂上方，能越過正上方指向另一側。這次沒有測到水平朝前的姿態。', 15, grey, 'left')
line(54, 742, 1446, 742, '#cdd9dc')
line(846, 112, 846, 707, '#d5dee1')
text(55, 698, '側面看', 19, navy, 'left')
text(879, 698, '從上方看', 19, navy, 'left')
text(204, 696, 'Tilt 控制上下轉動', 13, grey, 'left')
text(1080, 696, 'Pan 改變水平朝向', 13, grey, 'left')
x, y = (331, 347)
fan(x, y, 275, 90, 120, '#fce4da', red)
fan(x, y, 275, 60, 90, '#c9eee7', green)
for a in [70, 80, 100, 110]:
    line(x, y, *at(x, y, 266, a), '#94bcb7' if a < 90 else '#e6aa94', 1.2, '--')
line(x, y, x, 639, grey, 1.3, '--')
text(x, 655, '正上方', 13)
for a, c in [(60, green), (120, red)]:
    arr(x, y, *at(x, y, 274, a), c, 3.5, 22)
text(173, 613, '往車尾上方', 16, red, 'right')
text(173, 581, 'Tilt 約 90°', 13, red, 'right')
text(493, 613, '往車頭上方', 16, green, 'left')
text(493, 581, 'Tilt 20°', 13, green, 'left')
text(544, 498, '側拍轉幅約 60°', 17)
text(544, 462, '兩側各約 30°', 13, grey)
line(260, 347, 102, 347, grey, 1.2, ':')
line(427, 347, 754, 347, grey, 1.2, ':')
text(748, 369, '水平', 12, grey, 'right')
side()
text(173, 241, '車尾', 16, grey)
arr(206, 216, 143, 216, grey, 2)
text(746, 241, '車頭', 16)
arr(712, 216, 774, 216, navy, 2.3)
text(135, 416, '雷射模組', 13)
line(133, 393, 279, 393, grey)
line(279, 393, 296, 404, grey)
x, y = (1120, 411)
for a, b, tint, c in [(110, 250, '#fce4da', red), (-70, 70, '#c9eee7', green)]:
    fan(x, y, 210, a, b, tint, c)
    for v in [a, b, (a + b) / 2]:
        arr(x, y, *at(x, y, 208, v), c, 2.1, 16)
    for v in np.arange(a + 20, b, 20):
        line(x, y, *at(x, y, 201, v), c, 0.8, ':')
for v in [0, 180]:
    line(*at(x, y, 220, v), *at(x, y, 245, v), navy, 1.8)
for v in [1, -1]:
    box(x + 33, y + v * 74 - 14, 62, 28, tyre, 5)
    for u in range(39, 95, 8):
        box(x + u, y + v * 74 - 14, 3, 28, '#485664')
box(x - 46, y - 63, 193, 126, deck, 32, '#819aa7')
box(x + 34, y - 48, 86, 96, '#2e795f', 5)
for dy in [-38, -7, 24]:
    box(x + 95, y + dy, 26, 22, '#b9cacf', 3)
box(x + 45, y - 15, 28, 30, navy, 3)
box(x - 32, y - 32, 64, 64, tyre, 6)
cir(x, y, 24, '#526472')
cir(x, y, 15, 'white')
cir(x, y, 8, red)
arr(x + 106, y, x + 208, y, green, 2.3)
text(1120, 650, 'Pan 指令跨度 140°', 15)
text(1120, 163, '越過正上方後，水平投影換到對側', 13, grey)
text(931, 589, '車尾側', 14, red)
text(1309, 589, '車頭側', 14, green)
text(887, 361, '車尾', 13, grey)
text(1364, 361, '車頭', 13, navy)
arr(1339, 411, 1394, 411, navy, 2.6)
line(54, 101, 1446, 101, '#cdd9dc')
text(55, 65, '示意以 Pan 90° 時朝車尾為基準。扇形表示不同時刻可指的方向，長度不代表射程。', 12, grey, 'left')
text(55, 33, '測試時雷射斷電，角度來自支架側拍與舵機指令。相機、車身水平和光軸尚未校正，色面內部為推估。', 12, grey, 'left')
fig.savefig(d / 'vehicle.png', dpi=144)
