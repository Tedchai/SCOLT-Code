"""
Generate IEEE-style figures for the paper: control flowchart and boiler structure.
Pure black and white, no grey fills. Font size consistent with typical paper body (e.g. 10pt).
"""
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle, Polygon, Circle
import os

# Ensure figures directory exists
os.makedirs(os.path.dirname(os.path.abspath(__file__)), exist_ok=True)

# 与参考图一致：衬线体，字体约 10pt，图 6×4
plt.rcParams['font.family'] = 'serif'
plt.rcParams['font.serif'] = ['Times New Roman', 'Times', 'DejaVu Serif', 'serif']
plt.rcParams['font.size'] = 10

BLACK = 'black'
WHITE = 'white'
LINEW = 1.0
PAPER_FONTSIZE = 10
FONTSIZE = PAPER_FONTSIZE
TITLE_FONTSIZE = PAPER_FONTSIZE
FIG_SIZE = (6, 4)


def draw_control_flowchart(savepath):
    """SCOLT-v4 method pipeline: Stage 1 -> Stage 2 -> Stage 3."""
    fig, ax = plt.subplots(1, 1, figsize=FIG_SIZE)
    ax.set_facecolor(WHITE)
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 3)
    ax.axis('off')

    # Stage boxes (outline only, no fill)
    stage1 = FancyBboxPatch((0.3, 1.0), 2.4, 1.2, boxstyle="round,pad=0.02",
                            linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
    stage2 = FancyBboxPatch((3.8, 1.0), 2.4, 1.2, boxstyle="round,pad=0.02",
                            linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
    stage3 = FancyBboxPatch((7.2, 1.0), 2.4, 1.2, boxstyle="round,pad=0.02",
                            linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
    ax.add_patch(stage1)
    ax.add_patch(stage2)
    ax.add_patch(stage3)

    # Stage labels
    ax.text(1.5, 1.9, 'Stage 1', ha='center', va='center', fontsize=FONTSIZE, fontweight='bold')
    ax.text(1.5, 1.45, 'Data processing\nand feature\nengineering', ha='center', va='center', fontsize=FONTSIZE)
    ax.text(5.0, 1.9, 'Stage 2', ha='center', va='center', fontsize=FONTSIZE, fontweight='bold')
    ax.text(5.0, 1.45, 'Offline policy\nlearning\n(raw actions)', ha='center', va='center', fontsize=FONTSIZE)
    ax.text(8.4, 1.9, 'Stage 3', ha='center', va='center', fontsize=FONTSIZE, fontweight='bold')
    ax.text(8.4, 1.45, 'Deployment-time\nconstraint layer\n(safe actions)', ha='center', va='center', fontsize=FONTSIZE)

    # Arrows between stages
    ax.annotate('', xy=(3.6, 1.6), xytext=(2.8, 1.6),
                arrowprops=dict(arrowstyle='->', color=BLACK, lw=LINEW))
    ax.annotate('', xy=(7.0, 1.6), xytext=(6.2, 1.6),
                arrowprops=dict(arrowstyle='->', color=BLACK, lw=LINEW))

    # Input/output labels
    ax.text(0.15, 1.6, 'Raw\nlogs', fontsize=FONTSIZE, ha='center', va='center')
    ax.text(9.85, 1.6, 'Edge/\ncloud', fontsize=FONTSIZE, ha='center', va='center')
    ax.plot([0.3, 0.5], [1.6, 1.6], 'k-', lw=LINEW)
    ax.plot([9.5, 9.7], [1.6, 1.6], 'k-', lw=LINEW)

    plt.tight_layout()
    plt.savefig(savepath, dpi=300, bbox_inches='tight', facecolor=WHITE, edgecolor='none')
    plt.close()
    print('Saved:', savepath)


def draw_boiler_structure(savepath):
    """Structural diagram of coal-fired boiler: furnace, superheaters, economizer, air preheater, steam drum, coal/feedwater."""
    fig, ax = plt.subplots(1, 1, figsize=FIG_SIZE)
    ax.set_facecolor(WHITE)
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 6)
    ax.axis('off')

    # Simple schematic: vertical flow from bottom (furnace) to top (steam output)
    # Furnace + water-cooled walls (bottom)
    furnace = FancyBboxPatch((2.5, 0.4), 5, 1.2, boxstyle="round,pad=0.02",
                             linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
    ax.add_patch(furnace)
    ax.text(5, 1.0, 'Furnace & water-cooled walls', ha='center', va='center', fontsize=FONTSIZE)

    # Steam drum (top vessel)
    drum = FancyBboxPatch((3.2, 4.2), 3.6, 0.8, boxstyle="round,pad=0.02",
                          linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
    ax.add_patch(drum)
    ax.text(5, 4.6, 'Steam drum', ha='center', va='center', fontsize=FONTSIZE)

    # Superheater sections (between furnace and drum)
    sh = FancyBboxPatch((3.0, 2.8), 4, 0.9, boxstyle="round,pad=0.02",
                        linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
    ax.add_patch(sh)
    ax.text(5, 3.25, 'Superheater sections', ha='center', va='center', fontsize=FONTSIZE)

    # Economizer
    econ = FancyBboxPatch((3.2, 1.9), 3.6, 0.6, boxstyle="round,pad=0.02",
                          linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
    ax.add_patch(econ)
    ax.text(5, 2.2, 'Economizer', ha='center', va='center', fontsize=FONTSIZE)

    # Air preheater (side)
    air = FancyBboxPatch((0.3, 1.2), 1.4, 1.4, boxstyle="round,pad=0.02",
                         linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
    ax.add_patch(air)
    ax.text(1.0, 1.9, 'Air\npreheater', ha='center', va='center', fontsize=FONTSIZE)

    # Coal feed
    coal = FancyBboxPatch((7.2, 0.2), 1.8, 0.6, boxstyle="round,pad=0.02",
                          linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
    ax.add_patch(coal)
    ax.text(8.1, 0.5, 'Coal feed', ha='center', va='center', fontsize=FONTSIZE)

    # Feedwater
    fw = FancyBboxPatch((0.2, 4.0), 1.4, 0.5, boxstyle="round,pad=0.02",
                        linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
    ax.add_patch(fw)
    ax.text(0.9, 4.25, 'Feedwater', ha='center', va='center', fontsize=FONTSIZE)

    # Flue gas / flow arrows (vertical)
    ax.annotate('', xy=(5, 2.75), xytext=(5, 1.65),
                arrowprops=dict(arrowstyle='->', color=BLACK, lw=LINEW))
    ax.annotate('', xy=(5, 4.15), xytext=(5, 3.75),
                arrowprops=dict(arrowstyle='->', color=BLACK, lw=LINEW))
    ax.text(5.5, 2.2, 'Flue gas', fontsize=FONTSIZE)
    ax.text(5.5, 3.9, 'Steam', fontsize=FONTSIZE)

    # Key variables callout
    ax.text(9.2, 3.5, 'Key variables:\n• Main steam pressure\n• Main steam temp.\n• Steam flow\n• Coal feeder speed', fontsize=FONTSIZE, va='top')

    # Supervisory control note
    ax.text(5, 5.4, 'SCOLT-v4 operates at supervisory layer (setpoints within safety limits)', ha='center', fontsize=FONTSIZE, style='italic')

    plt.tight_layout()
    plt.savefig(savepath, dpi=300, bbox_inches='tight', facecolor=WHITE, edgecolor='none')
    plt.close()
    print('Saved:', savepath)


def draw_scolt_algorithm_flowchart(savepath):
    """
    Detailed SCOLT algorithm flowchart with explicit computations and data flow.
    Larger fonts (12pt+) and full logic per stage for clarity.
    """
    # Use larger figure and font for readability
    BIG_FONT = 12
    MID_FONT = 11
    SMALL_FONT = 10
    FIG_W, FIG_H = 14, 16

    fig, ax = plt.subplots(1, 1, figsize=(FIG_W, FIG_H))
    ax.set_facecolor(WHITE)
    ax.set_xlim(0, FIG_W)
    ax.set_ylim(0, FIG_H)
    ax.axis('off')

    y = FIG_H - 0.8

    # Title
    ax.text(FIG_W / 2, y, 'SCOLT Algorithm Flowchart', ha='center', va='center',
            fontsize=BIG_FONT + 2, fontweight='bold')
    y -= 0.8

    # ========== Stage 1: State Encoding and Feature Construction ==========
    stage1 = FancyBboxPatch((0.5, y - 3.2), FIG_W - 1.0, 3.2, boxstyle="round,pad=0.02",
                            linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
    ax.add_patch(stage1)
    ax.text(FIG_W / 2, y - 0.35, 'Stage 1: State Encoding and Feature Construction',
            ha='center', va='center', fontsize=BIG_FONT, fontweight='bold')
    ax.text(FIG_W / 2, y - 0.85, 'Input: setpoint, process output, history from Physical Plant via State Abstraction',
            ha='center', va='center', fontsize=SMALL_FONT, style='italic')
    y -= 1.1

    # Three sub-loops: describe operations in natural language (no code)
    loop_data = [
        ('Feedwater Regulation',
         'Compute tracking error; analyze overshoot and drum level trend; encode error, gain history, and loop state into semantic description'),
        ('Furnace Pressure',
         'Compute pressure error; interpret fuzzy zone (overdraft/underdraft) and draft mode; incorporate actuator lag and pressure dynamics'),
        ('Coal Feed Rate',
         'Compute load tracking error; analyze transport delay and feeder lag; incorporate mill load error and thermal propagation'),
    ]
    for i, (name, comp) in enumerate(loop_data):
        ax.text(1.0, y - i * 0.65, f'• {name}:', fontsize=MID_FONT, fontweight='bold')
        ax.text(2.4, y - i * 0.65 - 0.3, comp, fontsize=SMALL_FONT, va='top')
    y -= 2.2

    # Arrow down
    ax.annotate('', xy=(FIG_W / 2, y - 0.5), xytext=(FIG_W / 2, y),
                arrowprops=dict(arrowstyle='->', color=BLACK, lw=LINEW))
    ax.text(FIG_W / 2 + 0.4, y - 0.25, 'encoded state', fontsize=SMALL_FONT, style='italic')
    y -= 0.7

    # ========== Stage 2: Policy Learning ==========
    stage2 = FancyBboxPatch((0.5, y - 2.8), FIG_W - 1.0, 2.8, boxstyle="round,pad=0.02",
                            linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
    ax.add_patch(stage2)
    ax.text(FIG_W / 2, y - 0.35, 'Stage 2: Policy Learning (LLM Semantic Reasoning)',
            ha='center', va='center', fontsize=BIG_FONT, fontweight='bold')
    ax.text(1.0, y - 0.85, '1. Construct natural-language prompt from encoded state and current gains',
            fontsize=MID_FONT, va='center')
    ax.text(1.0, y - 1.2, '2. LLM reasons over prompt and returns suggested PID gains with rationale',
            fontsize=MID_FONT, va='center')
    ax.text(1.0, y - 1.55, '3. Evaluate performance: efficiency, error trend, overshoot magnitude',
            fontsize=MID_FONT, va='center')
    ax.text(1.0, y - 1.9, '4. Reward R combines efficiency, emissions penalty, control effort, overshoot',
            fontsize=MID_FONT, va='center')
    ax.text(1.0, y - 2.25, '   Output: suggested gains (Kp, Ki, Kd)',
            fontsize=MID_FONT, va='center')
    y -= 3.1

    # Arrow down
    ax.annotate('', xy=(FIG_W / 2, y - 0.5), xytext=(FIG_W / 2, y),
                arrowprops=dict(arrowstyle='->', color=BLACK, lw=LINEW))
    ax.text(FIG_W / 2 + 0.4, y - 0.25, 'suggested gains', fontsize=SMALL_FONT, style='italic')
    y -= 0.7

    # ========== Stage 3: Constrained Parameter Update ==========
    stage3 = FancyBboxPatch((0.5, y - 3.5), FIG_W - 1.0, 3.5, boxstyle="round,pad=0.02",
                            linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
    ax.add_patch(stage3)
    ax.text(FIG_W / 2, y - 0.35, 'Stage 3: Constrained Parameter Update',
            ha='center', va='center', fontsize=BIG_FONT, fontweight='bold')
    ax.text(1.0, y - 0.8, '1. Validate suggested gains: Lyapunov stability check; ensure within approved bounds',
            fontsize=MID_FONT, va='center')
    ax.text(1.0, y - 1.15, '   If invalid: reject and retain current gains; log for operator review',
            fontsize=MID_FONT, va='center')
    ax.text(1.0, y - 1.5, '2. Constraint projection: restrict control output to allowable range',
            fontsize=MID_FONT, va='center')
    ax.text(1.0, y - 1.85, '3. Temporal filter: limit rate of change to prevent aggressive actuator moves',
            fontsize=MID_FONT, va='center')
    ax.text(1.0, y - 2.2, '4. Operator override: human authority takes precedence; PID fallback on failure',
            fontsize=MID_FONT, va='center')
    ax.text(1.0, y - 2.55, '5. Compute PID output and apply safe control signal to plant',
            fontsize=MID_FONT, va='center')
    ax.text(1.0, y - 2.9, '   Output: safe control signal u_safe',
            fontsize=MID_FONT, va='center')
    y -= 3.8

    # Arrow to Safety Filter
    ax.annotate('', xy=(FIG_W / 2, y - 0.5), xytext=(FIG_W / 2, y),
                arrowprops=dict(arrowstyle='->', color=BLACK, lw=LINEW))
    ax.text(FIG_W / 2 + 0.4, y - 0.25, 'safe control output', fontsize=SMALL_FONT, style='italic')
    y -= 0.6

    # Safety Filter and Industrial Controller (compact)
    safety = FancyBboxPatch((3.0, y - 1.0), FIG_W - 6.0, 1.0, boxstyle="round,pad=0.02",
                            linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
    ax.add_patch(safety)
    ax.text(FIG_W / 2, y - 0.35, 'Safety Filter: bounds + rate limit + overshoot protection',
            ha='center', va='center', fontsize=MID_FONT)
    ax.text(FIG_W / 2, y - 0.7, 'Industrial Controller: DCS/SCADA → actuators (valves, pumps, fans)',
            ha='center', va='center', fontsize=MID_FONT)
    y -= 1.3

    ax.annotate('', xy=(FIG_W / 2, y - 0.4), xytext=(FIG_W / 2, y),
                arrowprops=dict(arrowstyle='->', color=BLACK, lw=LINEW))
    ax.text(FIG_W / 2, y - 0.6, 'Physical Plant', ha='center', va='center', fontsize=MID_FONT)

    plt.tight_layout()
    plt.savefig(savepath, dpi=300, bbox_inches='tight', facecolor=WHITE, edgecolor='none')
    if savepath.endswith('.png'):
        pdfpath = savepath.replace('.png', '.pdf')
        plt.savefig(pdfpath, dpi=300, bbox_inches='tight', facecolor=WHITE, edgecolor='none')
        print('Saved:', pdfpath)
    plt.close()
    print('Saved:', savepath)


def draw_scolt_reproduction_flowchart(savepath):
    """
    Standard flowchart for SCOLT reproduction: key steps from reader's perspective.
    Uses standard symbols: rounded=start/end, rectangle=process, diamond=decision.
    """
    F = 11  # font size
    W, H = 8, 18  # figure size
    BW, BH = 2.2, 0.5  # box width, height
    DW, DH = 1.8, 0.7  # diamond size

    fig, ax = plt.subplots(1, 1, figsize=(W, H))
    ax.set_facecolor(WHITE)
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.axis('off')

    def rect(x, y, txt):
        p = FancyBboxPatch((x - BW/2, y - BH/2), BW, BH, boxstyle="round,pad=0.02",
                           linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
        ax.add_patch(p)
        ax.text(x, y, txt, ha='center', va='center', fontsize=F, wrap=True)

    def proc(x, y, txt):
        p = Rectangle((x - BW/2, y - BH/2), BW, BH, linewidth=LINEW,
                      edgecolor=BLACK, facecolor=WHITE)
        ax.add_patch(p)
        ax.text(x, y, txt, ha='center', va='center', fontsize=F, wrap=True)

    def diam(x, y, txt):
        d = Polygon([(x, y+DH/2), (x+DW/2, y), (x, y-DH/2), (x-DW/2, y)],
                    linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
        ax.add_patch(d)
        ax.text(x, y, txt, ha='center', va='center', fontsize=F-1, wrap=True)

    def startend(x, y, txt):
        p = FancyBboxPatch((x - BW/2, y - BH/2), BW, BH, boxstyle="round,pad=0.05,rounding_size=0.2",
                           linewidth=LINEW, edgecolor=BLACK, facecolor=WHITE)
        ax.add_patch(p)
        ax.text(x, y, txt, ha='center', va='center', fontsize=F, wrap=True)

    def arrow_down(x, y1, y2):
        ax.annotate('', xy=(x, y2 + BH/2 + 0.1), xytext=(x, y1 - BH/2 - 0.1),
                    arrowprops=dict(arrowstyle='->', color=BLACK, lw=LINEW))

    def arrow_side(x1, y1, x2, y2, label=''):
        ax.annotate('', xy=(x2 - BW/2 - 0.1, y2), xytext=(x1 + BW/2 + 0.1, y1),
                    arrowprops=dict(arrowstyle='->', color=BLACK, lw=LINEW))
        if label:
            mx, my = (x1 + x2) / 2, (y1 + y2) / 2
            ax.text(mx + 0.3, my, label, fontsize=F-2, style='italic')

    cx = W / 2
    y = H - 1.2

    # Title
    ax.text(cx, y, 'SCOLT Reproduction Flowchart (Key Steps)', ha='center', va='center',
            fontsize=F+2, fontweight='bold')
    y -= 0.9

    # 1. Start
    startend(cx, y, 'Start\n(sampling instant)')
    y -= 0.9

    # 2. Read data
    arrow_down(cx, y + 0.4, y - 0.4)
    proc(cx, y - 0.9, 'Read: setpoint, process\noutput, history')
    y -= 1.4

    # 3. Encode state
    arrow_down(cx, y + 0.5, y - 0.5)
    proc(cx, y - 0.9, 'Encode state: error e,\ntrend, loop features')
    y -= 1.4

    # 4. Construct prompt
    arrow_down(cx, y + 0.5, y - 0.5)
    proc(cx, y - 0.9, 'Construct natural-language\nprompt')
    y -= 1.4

    # 5. Query LLM
    arrow_down(cx, y + 0.5, y - 0.5)
    proc(cx, y - 0.9, 'Query LLM\n→ suggested (Kp, Ki, Kd)')
    y -= 1.4

    # 6. Decision: gains valid?
    arrow_down(cx, y + 0.5, y - 0.5)
    diam(cx, y - 0.9, 'Gains valid?\n(Lyapunov, bounds)')
    yd = y - 0.9
    y -= 1.6

    # Yes → down
    arrow_down(cx, yd - DH/2, y + 0.4)
    ax.text(cx + 0.6, yd - 0.5, 'Yes', fontsize=F-1)
    proc(cx, y - 0.5, 'Apply suggested gains')
    y -= 1.0

    # No → side (merge back)
    arrow_side(cx, yd, cx + 3.5, yd, 'No')
    proc(cx + 3.5, yd, 'Reject; retain\ncurrent gains')
    ax.annotate('', xy=(cx + 3.5, y - 0.2), xytext=(cx + 3.5, yd - 0.5),
                arrowprops=dict(arrowstyle='->', color=BLACK, lw=LINEW))
    ax.annotate('', xy=(cx + BW/2 + 0.1, y - 0.2), xytext=(cx + 3.5 - BW/2 - 0.1, y - 0.2),
                arrowprops=dict(arrowstyle='->', color=BLACK, lw=LINEW))

    # 7. Compute PID
    arrow_down(cx, y + 0.2, y - 0.5)
    proc(cx, y - 1.0, 'Compute PID output\nu = Kp·e + Ki·∫e + Kd·ė')
    y -= 1.5

    # 8. Constraint projection
    arrow_down(cx, y + 0.5, y - 0.5)
    proc(cx, y - 0.9, 'Constraint projection:\nrestrict u to range')
    y -= 1.4

    # 9. Rate limit
    arrow_down(cx, y + 0.5, y - 0.5)
    proc(cx, y - 0.9, 'Temporal filter:\nlimit |du/dt|')
    y -= 1.4

    # 10. Safety filter
    arrow_down(cx, y + 0.5, y - 0.5)
    proc(cx, y - 0.9, 'Safety filter:\nbounds, overshoot')
    y -= 1.4

    # 11. Output
    arrow_down(cx, y + 0.5, y - 0.5)
    proc(cx, y - 0.9, 'Output to actuators')
    y -= 1.4

    # 12. End
    arrow_down(cx, y + 0.5, y - 0.5)
    startend(cx, y - 0.7, 'End\n(next period)')

    plt.tight_layout()
    plt.savefig(savepath, dpi=300, bbox_inches='tight', facecolor=WHITE, edgecolor='none')
    if savepath.endswith('.png'):
        pdfpath = savepath.replace('.png', '.pdf')
        plt.savefig(pdfpath, dpi=300, bbox_inches='tight', facecolor=WHITE, edgecolor='none')
        print('Saved:', pdfpath)
    plt.close()
    print('Saved:', savepath)


if __name__ == '__main__':
    base = os.path.dirname(os.path.abspath(__file__))
    draw_control_flowchart(os.path.join(base, 'control_flowchart.png'))
    draw_boiler_structure(os.path.join(base, 'boiler design.png'))
    draw_scolt_algorithm_flowchart(os.path.join(base, 'scolt_algorithm_flowchart.png'))
    draw_scolt_reproduction_flowchart(os.path.join(base, 'scolt_reproduction_flowchart.png'))
