#!/usr/bin/env python3
"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

Generate doc/proper_wiring.svg (doc/specs/proper.md, Wiring): proper on perfboard, top view, as the operator places it
(2026-10-16), and on a second page the sense dividers and the pull-ups drawn out (2026-10-18).

Page 1: the cable header on top, the XIAO left (USB-C out of the left edge), the display in the centre, the KY-040
right, the INA226 at the bottom in the part's GND return. Wires that route without crossing are drawn; the rest meet
by net tags. Page 2: the battery sense (R6, R7, C5 to MTDI), the 5 V sense (R4, R5 to D2) and the test wires'
pull-ups (R1, R2, R3 from the wire to 3V3) as schematics.

    python3 tools/proper_wiring_svg.py
"""
import pathlib

W, H = 1320, 2060
PAGE_TWO = 1240
COLOURS = {
    'BAT': '#1f618d', 'BAT_SENSE': '#1f618d', '3V3': '#c0392b', 'GND': '#222222', '5V': '#b7950b', '5V_SW': '#b7950b',
    '5V_SENSE': '#7d6608', 'PGND': '#6e2c00',
    'ALERT': '#b03a8e', 'SDA_I': '#2471a3', 'SCL_I': '#1a5276', 'ENC': '#117a65', 'WIRE': '#1e8449',
}
out = []


def add(s):
    out.append(s)


def text(x, y, s, size=12, anchor='start', weight='normal', fill='#222', rotate=None):
    transform = f' transform="rotate({rotate} {x} {y})"' if rotate is not None else ''
    add(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" font-weight="{weight}" fill="{fill}"'
        f'{transform}>{s}</text>')


def box(x, y, w, h, fill='#f4f4f4', stroke='#444', rx=8, width=2, dash=None):
    dashing = f' stroke-dasharray="{dash}"' if dash else ''
    add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{fill}" stroke="{stroke}" '
        f'stroke-width="{width}"{dashing}/>')


def colour(net):
    return COLOURS.get(net.split()[0], COLOURS['WIRE'])


def tag(x, y, net, side, size=11, stub=14):
    """A net tag off a pin at (x, y): 'left', 'right', 'up' or 'down' of it, its stub `stub` long."""
    c = colour(net)
    w = 8 + 6.7 * len(net)
    if side == 'left':
        add(f'<line x1="{x}" y1="{y}" x2="{x - stub}" y2="{y}" stroke="{c}" stroke-width="2"/>')
        tx, ty = x - stub - w, y - 9
    elif side == 'right':
        add(f'<line x1="{x}" y1="{y}" x2="{x + stub}" y2="{y}" stroke="{c}" stroke-width="2"/>')
        tx, ty = x + stub, y - 9
    elif side == 'up':
        add(f'<line x1="{x}" y1="{y}" x2="{x}" y2="{y - stub}" stroke="{c}" stroke-width="2"/>')
        tx, ty = x - w / 2, y - stub - 18
    else:
        add(f'<line x1="{x}" y1="{y}" x2="{x}" y2="{y + stub}" stroke="{c}" stroke-width="2"/>')
        tx, ty = x - w / 2, y + stub
    add(f'<rect x="{tx:.1f}" y="{ty:.1f}" width="{w:.1f}" height="18" rx="9" fill="#ffffff" stroke="{c}" '
        f'stroke-width="1.8"/>')
    text(tx + w / 2, ty + 13, net, size, 'middle', 'bold', c)


def pad(x, y):
    add(f'<circle cx="{x}" cy="{y}" r="5" fill="#c8a400" stroke="#806800" stroke-width="1.2"/>')


def wire(points, net, width=2.6, dash=None):
    c = colour(net)
    path = ' '.join(f'{x},{y}' for x, y in points)
    dashing = f' stroke-dasharray="{dash}"' if dash else ''
    add(f'<polyline points="{path}" fill="none" stroke="{c}" stroke-width="{width}" stroke-linejoin="round"'
        f'{dashing}/>')


def resistor(x, y, vertical=True, c='#555'):
    """A small resistor glyph centred at (x, y) on a wire."""
    if vertical:
        add(f'<rect x="{x - 5}" y="{y - 11}" width="10" height="22" rx="2" fill="#fdf2e9" stroke="{c}" '
            'stroke-width="1.6"/>')
    else:
        add(f'<rect x="{x - 11}" y="{y - 5}" width="22" height="10" rx="2" fill="#fdf2e9" stroke="{c}" '
            'stroke-width="1.6"/>')



add(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
    'font-family="Helvetica, Arial, sans-serif">')
add('<!-- Coludo project, copyright under MIT license, Alexander Moiseichuk -->')
add('<!-- proper on perfboard, top view (doc/specs/proper.md, Wiring), 2026-10-16. Generated: drawn wires where they '
    'route without crossing, net tags for the rest; dashed = on the underside. -->')
add(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
text(W / 2, 30, 'proper: perfboard layout and wiring, top view (2026-10-16)', 19, 'middle', 'bold')
text(W / 2, 50, 'the cable on top · the XIAO left, USB-C out of the left edge · the display centre · '
     'the KY-040 right · the INA226 below, in the part\'s GND return', 12, 'middle', fill='#555')

# the perfboard
BX0, BY0, BX1, BY1 = 110, 240, 1250, 990
box(BX0, BY0, BX1 - BX0, BY1 - BY0, '#eef4e6', '#8aa070', 14, 2)
for gx in range(BX0 + 15, BX1, 25):
    for gy in range(BY0 + 15, BY1, 25):
        add(f'<circle cx="{gx}" cy="{gy}" r="1.5" fill="#cfdcc0"/>')

# J1: nine pins in the XIAO's order
J = [560 + 44 * i for i in range(9)]
JY = 240
box(535, 228, 402, 24, '#2c2c2c', '#111', 4, 1.5)
roles = [('1  5V (servos only)', '5V'), ('2  GND (the part\'s)', 'PGND'), ('3  3V3', '3V3'),
         ('4  SDA · MOSI · part RX', 'WIRE'),
         ('5  SCL · SCK · part TX', 'WIRE'), ('6  SDO · MISO · PPS', 'WIRE'), ('7  CS', 'WIRE'), ('8  INT', 'WIRE'),
         ('9  XSHUT · RST · servo', 'WIRE')]
for x, (role, net) in zip(J, roles):
    pad(x, JY)
    text(x + 4, 218, role, 12, 'start', 'bold', colour(net), rotate=-90)
for (a, b, caption) in [(0, 2, 'power'), (3, 6, 'I2C · SPI · UART'), (7, 8, 'aux, servo')]:
    x0, x1 = J[a] - 14, J[b] + 14
    add(f'<polyline points="{x0},{94} {x0},{86} {x1},{86} {x1},{94}" fill="none" stroke="#555" stroke-width="1.6"/>')
    text((x0 + x1) / 2, 78, caption, 12, 'middle', 'bold', '#444')
text(948, 246, 'J1: 1×9 female, 2.54 mm', 12, 'start', 'bold', '#333')
text(948, 262, 'pin 2 is the part\'s ground: it reaches GND', 10, 'start', 'bold', '#b03a2e')
text(948, 275, 'only through the INA226\'s shunt', 10, 'start', 'bold', '#b03a2e')
tag(J[1], JY + 12, 'PGND', 'down')
text(J[0] - 34, 200, 'at J1: C3 100 µF + C4 100 nF, pin 1 to GND', 10, 'end', fill=COLOURS['5V'])
text(J[0] - 34, 213, 'R4 10 kΩ, pin 1 to 5V_SENSE', 10, 'end', fill=COLOURS['5V'])
text(J[0] - 34, 226, 'C1 47 µF + C2 100 nF, pin 3 to GND', 10, 'end', fill=COLOURS['3V3'])
for i, label in [(3, 'R1'), (4, 'R2'), (6, 'R3')]:
    text(J[i] + 5, 296, label, 10, 'start', 'bold', COLOURS['3V3'])
    text(J[i] + 5, 308, 'to 3V3', 9, 'start', fill=COLOURS['3V3'])
text(948, 290, 'R1, R2, R3: pull-ups from the wire to 3V3,', 10, 'start', 'bold', '#b03a2e')
text(948, 303, 'never in series (drawn out on page 2)', 10, 'start', 'bold', '#b03a2e')

# the XIAO, rotated: USB-C out of the left edge; the top row faces the cable in its order
XL, XR, XT, XB = 130, 384, 420, 590
P = [150 + 36 * i for i in range(7)]
box(XL, XT, XR - XL, XB - XT, '#eef3fb', '#33507a', 10, 2.2)
box(90, 478, 46, 54, '#d9d9d9', '#444', 5, 1.6)
text(113, 509, 'USB-C', 10, 'middle', rotate=-90)
text(84, 470, 'USB cable', 11, 'end', 'bold', '#555')
text(84, 484, 'from the left', 11, 'end', fill='#555')
text((XL + XR) / 2 + 20, 492, 'Seeed XIAO ESP32-C6', 14, 'middle', 'bold')
text((XL + XR) / 2 + 20, 509, 'top view · USB-C left', 11, 'middle', fill='#555')
top = [('5V', '', '5V'), ('GND', '', 'GND'), ('3V3', '', '3V3'), ('D10', '18', 'WIRE'), ('D9', '20', 'WIRE'),
       ('D8', '19', 'WIRE'), ('D7', '17', 'WIRE')]
bottom = [('D0', '0', 'WIRE'), ('D1', '1', 'WIRE'), ('D2', '2', '5V_SENSE'), ('D3', '21', 'ENC'), ('D4', '22', 'ENC'),
          ('D5', '23', 'ENC'), ('D6', '16', '-')]
for x, (name, gpio, net) in zip(P, top):
    pad(x, XT)
    text(x, XT + 20, name, 11, 'middle', 'bold', colour(net))
    if gpio:
        text(x, XT + 33, gpio, 10, 'middle', fill='#666')
for x, (name, gpio, net) in zip(P, bottom):
    pad(x, XB)
    fill = '#999' if net == '-' else colour(net)
    text(x, XB - 26, name, 11, 'middle', 'bold', fill)
    if gpio:
        text(x, XB - 39, gpio, 10, 'middle', fill='#666')
text(P[6], XB + 18, 'nc', 10, 'middle', fill='#999')
tag(P[2], XB, '5V_SENSE', 'down')
tag(P[1], XT, 'GND', 'up')

# the supplies: 5V through SW1 to J1-1, 3V3 straight to J1-3 (above the fast group: no crossings)
wire([(P[0], XT), (P[0], 286), (J[0], 286), (J[0], JY)], '5V')
text(160, 262, '5 V is live on J1-1 whenever proper is on: 3.3 V parts go on pin 3', 10, 'start', 'bold', '#b03a2e')
wire([(P[2], XT), (P[2], 300), (J[2], 300), (J[2], JY)], '3V3')
text(380, 296, '3V3 → J1-3', 10, 'start', 'bold', COLOURS['3V3'])
text(380, 282, '5V → J1-1', 10, 'start', 'bold', COLOURS['5V'])

# the fast group: D10 D9 D8 D7 straight up to J1 4..7 (the rightmost pin turns lowest: no crossings)
for x, target, level in zip(P[3:], J[3:7], (328, 344, 360, 376)):
    wire([(x, XT), (x, level), (target, level), (target, JY)], 'WIRE')
for label, level in zip(('MOSI·SDA·part RX', 'SCK·SCL·part TX', 'MISO·SDO·PPS', 'CS'), (328, 344, 360, 376)):
    text(395, level - 3, label, 10, 'start', 'bold', COLOURS['WIRE'])
# the aux pair: D0, D1 under the XIAO (dashed) to a channel right of it, then up to J1 8, 9 below the fast group
wire([(P[0], XB), (P[0], 570), (400, 570)], 'WIRE', 2.2, '6 4')
wire([(400, 570), (400, 392), (J[7], 392), (J[7], JY)], 'WIRE')
wire([(P[1], XB), (P[1], 580), (414, 580)], 'WIRE', 2.2, '6 4')
wire([(414, 580), (414, 404), (J[8], 404), (J[8], JY)], 'WIRE')
text(560, 389, 'INT (D0)', 10, 'start', 'bold', COLOURS['WIRE'])
text(640, 401, 'XSHUT · RST · servo signal (D1)', 10, 'start', 'bold', COLOURS['WIRE'])

# the display
DX0, DY0, DX1, DY1 = 470, 446, 850, 700
box(DX0, DY0, DX1 - DX0, DY1 - DY0, '#f0f0f0', '#444', 10, 2)
box(DX0 + 70, DY0 + 26, 240, 190, '#101820', '#000', 4, 1.5)
for i, (line, weight) in enumerate([('proper  I2C · validate', 'bold'), ('ICP-10111  @0x63', 'normal'),
                                    ('id ok · OTP crc ok', 'normal'), ('100 reads · 0 crc', 'normal'),
                                    ('rest 1.82 mA · peak 3.1', 'normal'), ('PASS', 'bold')]):
    text(DX0 + 86, DY0 + 52 + i * 28, line, 13 if weight == 'bold' else 12, 'start', weight, '#9fe0ff')
text((DX0 + DX1) / 2, DY1 - 12, 'SH1107 OLED 128×128 · 0x3C', 12, 'middle', 'bold')
for x, (name, net) in zip((612, 660, 708, 756), (('VCC', '3V3'), ('GND', 'GND'), ('SCL', 'SCL_I'), ('SDA', 'SDA_I'))):
    pad(x, DY0)
    text(x, DY0 + 18, name, 10, 'middle', fill='#333')
    tag(x, DY0, net, 'up')

# the KY-040 (its header on its left edge, top to bottom GND + SW DT CLK)
KX0, KY0, KX1, KY1 = 1085, 440, 1215, 660
box(KX0, KY0, KX1 - KX0, KY1 - KY0, '#e8f6f3', '#117a65', 10, 2)
add(f'<circle cx="{(KX0 + KX1) / 2 + 12}" cy="{KY0 + 120}" r="34" fill="#d5dbdb" stroke="#555" stroke-width="2"/>')
add(f'<circle cx="{(KX0 + KX1) / 2 + 12}" cy="{KY0 + 120}" r="14" fill="#aab7b8" stroke="#555" stroke-width="1.5"/>')
text((KX0 + KX1) / 2 + 6, KY1 - 30, 'KY-040', 14, 'middle', 'bold')
text((KX0 + KX1) / 2 + 6, KY1 - 14, 'turn · push · hold', 10, 'middle', fill='#555')
kpins = {'GND': 470, '+': 495, 'SW': 520, 'DT': 545, 'CLK': 570}
for name, y in kpins.items():
    pad(KX0, y)
    text(KX0 + 10, y + 4, name, 11, 'start', 'bold', '#333')
tag(KX0, kpins['GND'], 'GND', 'left')
tag(KX0, kpins['+'], '3V3', 'left')
# D5 -> SW, D4 -> DT, D3 -> CLK: the leftmost pin drops deepest and climbs the rightmost channel
for x, level, channel, pin in ((P[5], 725, 1005, 'SW'), (P[4], 740, 1022, 'DT'), (P[3], 755, 1039, 'CLK')):
    wire([(x, XB), (x, level), (channel, level), (channel, kpins[pin]), (KX0, kpins[pin])], 'ENC')
text(420, 721, 'SW (D5) · DT (D4) · CLK (D3)', 10, 'start', 'bold', COLOURS['ENC'])

# the back pads (under the XIAO)
box(122, 640, 86, 176, '#fdf3e7', '#b9770e', 6, 1.6, '5 3')
text(165, 656, 'underside', 10, 'middle', 'bold', '#b9770e')
for i, (name, net) in enumerate((('MTMS 4', 'ALERT'), ('MTDI 5', 'BAT_SENSE'), ('MTCK 6', 'SDA_I'), ('MTDO 7', 'SCL_I'),
                                  ('BAT+', 'BAT'), ('BAT−', 'GND'))):
    y = 676 + i * 22
    pad(122, y)
    text(130, y + 4, name, 10, 'start', fill='#333')
    if net:
        tag(122, y, net, 'left')
    else:
        text(116, y + 4, 'nc', 9, 'end', fill='#999')
text(165, 830, 'the EN pad is next to them', 9, 'middle', 'bold', '#b03a2e')

# the battery: a 1S LiPo, SW1 in its plus lead, the divider to MTDI after SW1
box(150, 850, 270, 120, '#eaf2f8', '#1f618d', 8, 1.4)
text(285, 870, 'battery (GNSS outdoors)', 12, 'middle', 'bold', COLOURS['BAT'])
text(164, 892, 'LiPo + → SW1 → pad BAT+ (net BAT)', 11, 'start', fill='#333')
text(164, 909, 'BAT → R6 220 kΩ → BAT_SENSE → pad MTDI', 11, 'start', fill='#333')
text(164, 926, 'BAT_SENSE → R7 220 kΩ and C5 100 nF → GND', 11, 'start', fill='#333')
text(164, 950, 'LiPo − → pad BAT−; drawn out on page 2', 10, 'start', fill='#555')

# the INA226, in the part's GND return
IX0, IY0, IX1, IY1 = 480, 830, 820, 960
box(IX0, IY0, IX1 - IX0, IY1 - IY0, '#eef8f0', '#1e8449', 10, 2)
text((IX0 + IX1) / 2 + 20, 892, 'INA226 · 0x40 · R100', 14, 'middle', 'bold')
text((IX0 + IX1) / 2 + 20, 910, 'low side: J1-2 → IN+ → shunt → IN− → GND', 10, 'middle', fill='#555')
text((IX0 + IX1) / 2 + 20, 928, 'VBS to J1-3 (3V3), NEVER joined to IN− · A0 A1 to GND', 10, 'middle', 'bold',
     '#b03a2e')
for x, (name, net) in zip((520, 572, 624, 676, 728, 780), (('VCC', '3V3'), ('GND', 'GND'), ('SCL', 'SCL_I'),
                                                          ('SDA', 'SDA_I'), ('ALE', 'ALERT'), ('VBS', '3V3'))):
    pad(x, IY0)
    text(x, IY0 + 17, name, 10, 'middle', fill='#333')
    tag(x, IY0, net, 'up')
for y, name, net in ((870, 'IN+', 'PGND'), (920, 'IN−', 'GND')):
    pad(IX0, y)
    text(IX0 + 9, y + 4, name, 10, 'start', 'bold', '#333')
    tag(IX0, y, net, 'left')

# the 5 V divider, beside the INA226
box(880, 840, 300, 110, '#fbfaf2', '#b7950b', 8, 1.4)
text(1030, 862, '5 V sense: the USB 5 V on D2 (ADC)', 12, 'middle', 'bold', COLOURS['5V_SENSE'])
text(896, 886, 'J1-1 (5V) → R4 10 kΩ → 5V_SENSE → D2', 11, 'start', fill='#333')
text(896, 906, '5V_SENSE → R5 10 kΩ → GND', 11, 'start', fill='#333')
text(896, 930, 'D2 reads half the 5 V (0 V on the cell); page 2', 10, 'start', fill='#555')

# notes: the parts that sit on nets
note_x, note_y = 130, 1020
box(note_x - 10, note_y - 22, 1120, 112, '#ffffff', '#bbbbbb', 6, 1.2)
text(note_x, note_y - 4, 'On the nets (R / C as in the spec)', 12, 'start', 'bold')
left_notes = [
    '3V3: XIAO 3V3 · J1-3 · C1 47 µF + C2 100 nF · R1, R2 2.2 kΩ (J1-4, 5) · R3 47 kΩ (J1-7) · INA226 VCC, VBS · '
    'OLED · KY-040 +',
    '5V: XIAO 5V · J1-1 · C3 100 µF + C4 100 nF · R4 10 kΩ (to 5V_SENSE)',
    'PGND: J1-2 · INA226 IN+, nothing else. GND: XIAO GND · INA226 IN−, GND · C1..C5 · R5 · R7 · OLED · KY-040 · '
    'pad BAT−']
right_notes = [
    'ALERT: INA226 ALE · pad MTMS (the module\'s pull-up, or the C6\'s)',
    'SDA_I / SCL_I: pads MTCK / MTDO · OLED · INA226',
    '5V_SENSE: R4 / R5 midpoint · D2 (ADC)',
    'BAT_SENSE: R6 / R7 midpoint · C5 · pad MTDI (ADC)',
    'BAT: SW1 · pad BAT+ · R6 · not connected: XIAO D6']
for i, line in enumerate(left_notes):
    text(note_x, note_y + 16 + i * 15, line, 10.5, 'start', fill='#222')
for i, line in enumerate(right_notes):
    text(note_x + 790, note_y + 16 + i * 15, line, 10.5, 'start', fill='#222')

# legend
ly = 1150
text(BX0, ly - 8, 'Nets:', 12, 'start', 'bold')
legend = [('3V3', 'XIAO 3V3'), ('5V', 'XIAO 5V (USB VBUS)'), ('PGND', "the part's GND"), ('GND', 'ground'),
          ('ALERT', 'over current'), ('SDA_I', 'instrument bus'), ('WIRE', 'cable wires'), ('ENC', 'encoder'),
          ('5V_SENSE', '5 V on D2'), ('BAT', 'the cell after SW1'), ('BAT_SENSE', 'the cell on MTDI')]
for i, (net, about) in enumerate(legend):
    x = BX0 + 50 + (i % 5) * 230
    y = ly - 12 + (i // 5) * 26
    tag(x, y + 0, net, 'right')
    text(x + 14 + 8 + 6.7 * len(net) + 8, y + 4, about, 11)
add(f'<line x1="{BX0 - 60}" y1="{ly - 8}" x2="{BX0 - 20}" y2="{ly - 8}" stroke="#1e8449" stroke-width="2.2" '
    'stroke-dasharray="6 4"/>')
text(BX0 - 64, ly + 10, 'dashed: underside', 10)


# page 2: the two sense dividers, drawn out


def line(x1, y1, x2, y2, c='#222', width=2.5):
    add(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{c}" stroke-width="{width}"/>')


def node(x, y, c='#222', r=4.5):
    add(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{c}"/>')


def big_resistor(x, y_top, name, value, side):
    """A schematic resistor, 28 x 64, its top at (x, y_top), named on the left or the right side."""
    add(f'<rect x="{x - 14}" y="{y_top}" width="28" height="64" fill="#fdf2e9" stroke="#222" stroke-width="2.5"/>')
    tx, anchor = (x + 26, 'start') if side == 'right' else (x - 26, 'end')
    text(tx, y_top + 27, name, 14, anchor, 'bold')
    text(tx, y_top + 45, value, 13, anchor)


def capacitor(x, y_mid, name, value):
    """A schematic capacitor, its plates about (x, y_mid), named on the right."""
    line(x - 24, y_mid - 7, x + 24, y_mid - 7, width=4)
    line(x - 24, y_mid + 7, x + 24, y_mid + 7, width=4)
    text(x + 38, y_mid - 3, name, 14, 'start', 'bold')
    text(x + 38, y_mid + 15, value, 13, 'start')


def ground(x, y):
    """The ground symbol hanging from (x, y)."""
    line(x, y, x, y + 25)
    line(x - 24, y + 25, x + 24, y + 25, width=3)
    line(x - 16, y + 33, x + 16, y + 33, width=3)
    line(x - 8, y + 41, x + 8, y + 41, width=3)
    text(x + 36, y + 37, 'GND', 14, 'start', 'bold')


def terminal(x, y, name, about, c):
    """The divider's input, a ring at (x, y), named on the left."""
    add(f'<circle cx="{x}" cy="{y}" r="6" fill="#fff" stroke="{c}" stroke-width="2.5"/>')
    text(x - 15, y - 5, name, 14, 'end', 'bold', c)
    text(x - 15, y + 12, about, 11, 'end', fill='#555')


def divider(ox, oy, title, top, bottom, net, pin, pin_about, input_name, input_about, input_colour, notes,
            capacitor_value=None):
    """One divider: the input, the top resistor, the net (to the pin), the bottom resistor (and a capacitor), GND."""
    c = COLOURS[net]
    box(ox, oy, 560, 450, '#ffffff', '#bbbbbb', 8, 1.4)
    text(ox + 280, oy + 28, title, 15, 'middle', 'bold', c)
    x = ox + 190
    terminal(x, oy + 75, input_name, input_about, input_colour)
    line(x, oy + 81, x, oy + 105)
    big_resistor(x, oy + 105, *top, 'right')
    line(x, oy + 169, x, oy + 205)
    node(x, oy + 205, c, 5.5)
    line(x, oy + 205, ox + 395, oy + 205, c)
    text((x + ox + 395) / 2, oy + 197, net, 13, 'middle', 'bold', c)
    box(ox + 395, oy + 186, 150, 38, '#e8f1f8', c, 6, 2)
    text(ox + 470, oy + 202, pin, 13, 'middle', 'bold', c)
    text(ox + 470, oy + 218, pin_about, 11, 'middle', fill=c)
    branches = (x - 60, x + 60) if capacitor_value else (x, x)
    line(x, oy + 205, x, oy + 240)
    if capacitor_value:
        line(branches[0], oy + 240, branches[1], oy + 240)
        node(x, oy + 240)
    line(branches[0], oy + 240, branches[0], oy + 258)
    big_resistor(branches[0], oy + 258, *bottom, 'left')
    line(branches[0], oy + 322, branches[0], oy + 345)
    if capacitor_value:
        line(branches[1], oy + 240, branches[1], oy + 283)
        capacitor(branches[1], oy + 290, *capacitor_value)
        line(branches[1], oy + 297, branches[1], oy + 345)
        line(branches[0], oy + 345, branches[1], oy + 345)
        node(x, oy + 345)
    ground(x, oy + 345)
    for i, note in enumerate(notes):
        text(ox + 350, oy + 262 + i * 18, note, 12, 'start', fill='#333')


line(40, PAGE_TWO - 14, W - 40, PAGE_TWO - 14, '#999', 1.5)
text(W / 2, PAGE_TWO + 16, 'page 2: the sense dividers and the pull-ups drawn out (2026-10-18)', 19, 'middle', 'bold')
text(W / 2, PAGE_TWO + 36, 'each one halves its voltage onto an ADC pin: the cell on MTDI, the USB 5 V on D2', 12,
     'middle', fill='#555')
divider(80, PAGE_TWO + 60, 'battery sense: the cell on MTDI', ('R6', '220 kΩ'), ('R7', '220 kΩ'), 'BAT_SENSE',
        'XIAO pad MTDI', 'GPIO5 · ADC1 (back)', 'BAT', 'LiPo + after SW1 (pad BAT+)', COLOURS['BAT'],
        ['R6 = R7, any equal pair 100k-470k:', 'the pin reads half the cell,', '4.2 V full → 2.1 V, 3.3 V → 1.65 V',
         'draw: 4.2 V / 440 kΩ ≈ 9.5 µA,', 'only while SW1 is on', "C5: the ADC's charge (110 kΩ behind",
         'it, 11 ms): solder it at the pad'], ('C5', '100 nF'))
divider(680, PAGE_TWO + 60, '5 V sense: the USB 5 V on D2', ('R4', '10 kΩ'), ('R5', '10 kΩ'), '5V_SENSE',
        'XIAO D2', 'GPIO2 · ADC1', '5V', 'J1-1 · XIAO 5V (USB VBUS)', COLOURS['5V'],
        ['D2 reads half the 5 V:', 'USB 5.0 V → 2.5 V', '0 V on the cell (no USB):', 'proper knows it runs on',
         'the battery, servos need USB', 'draw: 5 V / 20 kΩ = 0.25 mA'])

def pull_ups(ox, oy):
    """The test wires' pull-ups: each J1 pin straight to its XIAO pin, a resistor from that wire up to 3V3."""
    c = COLOURS['3V3']
    box(ox, oy, 1160, 280, '#ffffff', '#bbbbbb', 8, 1.4)
    text(ox + 580, oy + 28, "the test wires' pull-ups: from the wire to 3V3, never in series", 15, 'middle', 'bold',
         c)
    line(ox + 60, oy + 70, ox + 1100, oy + 70, c, 3)
    text(ox + 50, oy + 75, '3V3', 14, 'end', 'bold', c)
    for column, (pin, xiao, name, value, why) in enumerate((
            ('J1-4', 'D10 (GPIO18)', 'R1', '2.2 kΩ', 'SDA · MOSI · part RX'),
            ('J1-5', 'D9 (GPIO20)', 'R2', '2.2 kΩ', 'SCL · SCK · part TX'),
            ('J1-7', 'D7 (GPIO17)', 'R3', '47 kΩ', 'CS: held high'))):
        x0 = ox + 40 + column * 380
        x = x0 + 160
        line(x, oy + 70, x, oy + 92)
        node(x, oy + 70, c)
        big_resistor(x, oy + 92, name, value, 'right')
        line(x, oy + 156, x, oy + 200)
        node(x, oy + 200, COLOURS['WIRE'], 5.5)
        line(x0, oy + 200, x0 + 330, oy + 200, COLOURS['WIRE'], 3)
        text(x0, oy + 190, pin, 13, 'start', 'bold', COLOURS['WIRE'])
        text(x0 + 330, oy + 190, xiao, 13, 'end', 'bold', COLOURS['WIRE'])
        text(x0 + 165, oy + 230, why + ': a plain wire J1 to the XIAO', 11, 'middle', fill='#555')
    text(ox + 580, oy + 262, 'I2C lines are open-drain: the parts only pull low, the pull-up brings the line back '
         'high. In series, 2.2 kΩ would slow every edge and give no pull-up.', 11, 'middle', fill='#555')


pull_ups(80, PAGE_TWO + 540)
add('</svg>')

target = pathlib.Path(__file__).resolve().parent.parent / 'doc' / 'proper_wiring.svg'
target.write_text('\n'.join(out) + '\n')
print(target)

