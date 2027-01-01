"""Builds the design ledger workbook from joint.yaml."""
import re, pathlib, sys
sys.path.insert(0, str(pathlib.Path(__file__).parent))
from review import *
from openpyxl import Workbook
from openpyxl.styles import Font, PatternFill, Alignment
from openpyxl.utils import get_column_letter as L
G, Y, B = PatternFill('solid', fgColor='DDEBE0'), PatternFill('solid', fgColor='FFF6D6'), Font(bold=True)
wb = Workbook(); wb.remove(wb.active); USD = '$#,##0.00;[Red]-$#,##0.00'; US0 = '$#,##0;[Red]-$#,##0'
def num(x):
    try: return float(x)
    except ValueError: return x
def sheet(name, title, note, heads, data, widths, top=4):
    w = wb.create_sheet(name); w['A1'] = title; w['A1'].font = Font(bold=True, size=14); w['A2'] = note
    for r, vals in enumerate([heads] + data, top):
        for c, v in enumerate(vals, 1):
            x = w.cell(r, c, num(v) if isinstance(v, str) and not v.startswith('=') else v)
            x.alignment = Alignment(wrap_text=True, vertical='top', horizontal='right' if r > top and not isinstance(x.value, str) else 'left')
            if r == top: x.font, x.fill = B, G
    for i, v in enumerate(widths, 1): w.column_dimensions[L(i)].width = v
    w.freeze_panes = w.cell(top + 1, 1); return w
# Inputs and summary
S = sheet('Summary', 'Aether joint design ledger', 'Change a yellow cell and everything recalculates. Times and costs are estimates until we time a real build.',
    ['Input', 'Value'], [['Turning, $ per minute', R['turn']], ['Milling, $ per minute', R['mill']], ['Assembly, $ per minute', R['assemble']],
    ['Joints built in five years', N], ['Direct cost before changes, at 3,000 a year', 1952]], [50, 16, 16, 16, 40])
for r in range(5, 10): S.cell(r, 2).fill = Y; S.cell(r, 2).number_format = '#,##0' if r == 8 else US0 if r == 9 else USD
# Requirements
up = {r[0]: r[1] for r in REQ}; feats = {}
for f in FEAT: feats.setdefault(f[2], []).append(f'{f[0]}: {f[1].lower()}')
n = 4 + len(FEAT)
sheet('Requirements', 'What each requirement costs to make', 'Minutes and dollars are for the parts we machine. Bought parts are on the Parts tab.',
    ['ID', 'Serves', 'Level', 'Requirement', 'Target', 'Proven by', 'Features that meet it', 'Machine minutes', 'Machining $'],
    [r[:6] + ['; '.join(feats.get(r[0], [])) or '', f"=SUMIF(Features!$C$5:$C${n},A{i},Features!$E$5:$E${n})", f"=SUMIF(Features!$C$5:$C${n},A{i},Features!$H$5:$H${n})"] for i, r in enumerate(REQ, 5)],
    [7, 8, 7, 46, 38, 10, 60, 12, 13])
for r in range(5, 5 + len(REQ)): wb['Requirements'].cell(r, 9).number_format = USD
P = sheet('Parts', 'Does each part need to exist?', 'A part earns its place if it moves, needs another material, or must come off for service.',
    ['Part', 'Name', 'Qty', 'Make or buy', 'Why it is separate', 'Requirement', '$ at 3,000 a year'], [[c if c != 'no' else 'No reason: merge' for c in p] for p in PART], [10, 42, 6, 12, 22, 13, 16])
for r in range(5, 5 + len(PART)): P.cell(r, 7).number_format = US0
P.cell(5 + len(PART), 1, 'Total').font = B; x = P.cell(5 + len(PART), 7, f'=SUM(G5:G{4+len(PART)})'); x.font, x.number_format = B, US0
F = sheet('Features', 'Every machined feature and what it costs', 'A dash under Requirement means nothing needs it. Operation is turn or mill.',
    ['Part', 'Feature', 'Requirement', 'Operation', 'Minutes', 'Tool or gauge', 'Decision', '$ per joint'],
    [f + [f'=E{i}*IF(D{i}="turn",Summary!$B$5,Summary!$B$6)'] for i, f in enumerate(FEAT, 5)], [10, 40, 13, 11, 10, 24, 40, 12])
for r in range(5, n + 1): F.cell(r, 5).fill = Y; F.cell(r, 8).number_format = USD
def steps(name, title, data):
    yn = lambda v: 'Yes' if v == '1' else 'No'
    w = sheet(name, title, 'A robot can do a step only if all four answers are yes.', ['Station', 'Step', 'Minutes', 'From above', 'Locates itself', 'Stiff part', 'No glue, wiring or skill', 'Robot-ready'],
        [s[:3] + [yn(v) for v in s[3:]] + [f'=IF(COUNTIF(D{i}:G{i},"Yes")=4,"Yes","No")'] for i, s in enumerate(data, 5)], [9, 46, 10, 11, 14, 11, 22, 13])
    e = 4 + len(data); w.cell(e+1, 2, 'Total minutes').font = B; w.cell(e+1, 3, f'=SUM(C5:C{e})'); w.cell(e+2, 2, 'Share robot-ready').font = B
    w.cell(e+2, 3, f'=SUMIF(H5:H{e},"Yes",C5:C{e})/C{e+1}').number_format = '0%'
    for r in range(5, e+1): w.cell(r, 3).fill = Y
    return e
ea = steps('Assembly now', 'Assembly of the current design', [s for s in STEP if s[0] != '7']); ec = steps('Assembly next', 'Assembly after the changes and the torque-sensor trial', STEPC)
kind = lambda d: 'Adopt' if d.startswith('adopt') else d.capitalize()
M = sheet('Design choices', 'What each design choice costs or saves', 'Negative numbers in the change columns are savings. Change the decision or any estimate to see the totals move.',
    ['ID', 'Choice', 'Parts $', 'Turning min', 'Milling min', 'Assembly min', 'One-time $', 'Equipment $', 'Weeks', 'Effect on performance', 'Decision', 'Saved per joint', 'Spent once', 'Five-year gain', 'Joints to pay back'],
    [m[:10] + [kind(m[10]), f'=-(C{i}+D{i}*Summary!$B$5+E{i}*Summary!$B$6+F{i}*Summary!$B$7)', f'=G{i}+H{i}', f'=L{i}*Summary!$B$8-M{i}', f'=IF(M{i}<=0,0,IF(L{i}<=0,"Never",M{i}/L{i}))'] for i, m in enumerate(MOVE, 5)],
    [6, 42, 10, 10, 10, 11, 12, 13, 8, 46, 11, 13, 13, 15, 13])
em = 4 + len(MOVE)
for r in range(5, em+1):
    for c in range(3, 10): M.cell(r, c).fill = Y
    M.cell(r, 11).fill = Y; M.cell(r, 12).number_format = USD
    for c in (7, 8, 13, 14): M.cell(r, c).number_format = US0
    M.cell(r, 15).number_format = '#,##0'
A_ = sheet('Arm options', 'How payload drives the joints and the factory', 'Loads come from a rough weight model, so treat them as plus or minus 15%.',
    ['Payload, kg', 'Reach, m', 'Gear sizes: shoulder, elbow, wrist', 'Shoulder load moving, N·m', 'Share of gear rating', 'Joint sizes to make', 'Arms that use 3,000 size-32 joints', 'What it means'], ARM, [11, 10, 24, 18, 14, 14, 22, 56])
for r in range(5, 5+len(ARM)): A_.cell(r, 5).number_format = '0%'; A_.cell(r, 2).number_format = '0.00'; A_.cell(r, 7).number_format = '#,##0'
chk, sec = [], ''
EV = yaml.safe_load((pathlib.Path(__file__).parent/'evidence.yaml').read_text())
for l in (pathlib.Path(__file__).parents[2]/'.claude/skills/verify-joint/SKILL.md').read_text().splitlines():
    if l.startswith('## '): sec = re.sub(r'^## \w\. |^## ', '', l)
    m = re.match(r'(\d+)\. (.*)', l)
    if m: chk.append([int(m[1]), sec, m[2].replace('`', ''), EV.get(int(m[1]), ['Not run'])[0], (EV.get(int(m[1]), ['', ''])[1])])
C = sheet('Checks', 'Checks before the design is final', 'Use Pass, Fail or Not run. Whoever checks must not be the designer.', ['No.', 'Group', 'Check', 'Result', 'Evidence'], chk, [6, 30, 90, 11, 40])
sheet('Learning loop', 'What each joint teaches the next design', 'Every joint carries a serial number, so a field failure traces back to one machine, batch and screw torque.',
    ['Signal', 'Where it comes from', 'What sets off a change', 'What we change'], [
    ['Screw torque and angle', 'Every driver, every joint', 'Any reading outside limits; drift over 30 joints', 'Hole depth, screw, driver setting'],
    ['Torque sensor error', 'Calibration rig', 'Worst joint in 50 over 1%', 'Spoke shape, gauge bonding'],
    ['Free-running current and vibration', 'Run-in', 'Outside three standard deviations', 'Bearing fit, gear alignment'],
    ['Brake holding torque', 'Proof test on every joint', 'Any slip: stop shipping', 'Brake, lock, surface'],
    ['Motor current rise at the same move', 'Joint in service', '15% above its own first week', 'Gear life, grease, seal'],
    ['Winding temperature', 'Joint in service', 'Over 110 °C in normal work', 'Heat path, motor, duty limit'],
    ['Encoder mismatch at rest', 'Joint in service', 'Gear play doubled since new', 'Gear size, grease interval'],
    ['Brake cycles and hold time', 'Joint in service', '80% of tested life', 'Service interval, brake'],
    ['Failures by part and hours run', 'Returns, with the serial number', 'Two of the same kind, or one that could hurt someone', 'Root cause, fix, retest, then update the life curve'],
    ['Minutes and rework by step', 'Each station', 'The slowest step, every month', 'The feature that causes it']], [36, 34, 46, 44])
for r, (a, f, nf) in enumerate([
    ('Results', None, None),
    ('Machining minutes now', f'=SUM(Features!E5:E{n})', '0'),
    ('Minutes spent on features nothing needs', f'=SUMIF(Features!C5:C{n},"-",Features!E5:E{n})', '0.0'),
    ('Saved per joint, adopted choices', f"=SUMIF('Design choices'!K5:K{em},\"Adopt\",'Design choices'!L5:L{em})", USD),
    ('Saved per joint if the trials work', f"=SUMIF('Design choices'!K5:K{em},\"Trial\",'Design choices'!L5:L{em})", USD),
    ('Direct cost after both', '=B9-B14-B15', US0),
    ('Spent once, adopted and trials', f"=SUMIF('Design choices'!K5:K{em},\"Adopt\",'Design choices'!M5:M{em})+SUMIF('Design choices'!K5:K{em},\"Trial\",'Design choices'!M5:M{em})", US0),
    ('Turning minutes, now', f"=SUMIF(Features!D5:D{n},\"turn\",Features!E5:E{n})", '0.0'),
    ('Milling minutes, now', f"=SUMIF(Features!D5:D{n},\"mill\",Features!E5:E{n})", '0.0'),
    ('Turning minutes, after both', f"=SUMIF(Features!D5:D{n},\"turn\",Features!E5:E{n})+SUMIF('Design choices'!K5:K{em},\"Adopt\",'Design choices'!D5:D{em})+SUMIF('Design choices'!K5:K{em},\"Trial\",'Design choices'!D5:D{em})", '0.0'),
    ('Milling minutes, after both', f"=SUMIF(Features!D5:D{n},\"mill\",Features!E5:E{n})+SUMIF('Design choices'!K5:K{em},\"Adopt\",'Design choices'!E5:E{em})+SUMIF('Design choices'!K5:K{em},\"Trial\",'Design choices'!E5:E{em})", '0.0'),
    ('Joints a year, one machine of each kind, now', '=16*60*250*0.85/MAX(B18,B19)', '#,##0'),
    ('Joints a year, one machine of each kind, after', '=16*60*250*0.85/MAX(B20,B21)', '#,##0'),
    ('Assembly minutes robot-ready, now', f"='Assembly now'!C{ea+2}", '0%'),
    ('Assembly minutes robot-ready, after', f"='Assembly next'!C{ec+2}", '0%')], 11):
    S.cell(r, 1, a).font = B if f is None else Font(); 
    if f: S.cell(r, 2, f).number_format = nf
wb.save(sys.argv[1])
