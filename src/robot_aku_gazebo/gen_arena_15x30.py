# Membuat tata letak ARENA UTS 150 x 300 cm (lebar x tinggi) dari tata letak
# lama 300 x 150 (v6). Gambar soal (arena kanan) sama, hanya skalanya:
#   lama: kiri-kanan 1 satuan = 10 cm, atas-bawah 1 satuan = 5 cm
#   baru: kiri-kanan 1 satuan =  5 cm, atas-bawah 1 satuan = 10 cm
# -> posisi: x (atas) dikali 2, y (kiri) dikali 0.5.
# Ukuran benda dan jarak bola hijau-merah (20 cm) TETAP (ukuran fisik).
import sys, re, math, importlib.util
OLD, OUT = sys.argv[1], sys.argv[2]
spec = importlib.util.spec_from_file_location('old', OLD); L = importlib.util.module_from_spec(spec); spec.loader.exec_module(L)
S = lambda x, y: (2.0 * x, 0.5 * y)
r3 = lambda v: round(v + 0.0, 3)
balls = {n: (x, y, c) for n, x, y, c in L.BALLS}
boxes = {b[0]: b for b in L.BOXES}
new_balls, gate_center = [], {}
# gerbang kanan: pusat pasangan diukur langsung dari sketsa soal
GERBANG_SKETSA = {'kanan1': (0.318, -0.522), 'kanan2': (-0.008, -0.595),
                  'kanan3': (-0.318, -0.606)}
# 1) pasangan gerbang: pusat pasangan diskalakan, offset 10 cm tetap
for p in ['kiri1', 'kiri2', 'kiri3', 'atas1', 'atas2', 'atas3', 'atas4', 'kanan1', 'kanan2', 'kanan3']:
    hx, hy, hc = balls[p + '_hijau']; mx, my, mc = balls[p + '_merah']
    cx, cy = (hx + mx) / 2, (hy + my) / 2
    ncx, ncy = S(cx, cy)
    if p in GERBANG_SKETSA: ncx, ncy = GERBANG_SKETSA[p]
    gate_center[p] = (r3(ncx), r3(ncy))
    new_balls.append((p + '_hijau', r3(ncx + hx - cx), r3(ncy + hy - cy), hc))
    new_balls.append((p + '_merah', r3(ncx + mx - cx), r3(ncy + my - cy), mc))
# 2) kelompok start: balok diskalakan, bola finish/start/finish-wp offset tetap
_, bx, by, bsx, bsy, bsz, bc = boxes['balok_start']
nbx, nby = S(bx, by)
for i in (1, 2, 3):
    x, y, c = balls[f'finish_biru{i}']
    new_balls.append((f'finish_biru{i}', r3(nbx + x - bx), r3(nby + y - by), c))
sx0, sy0, syaw = L.START
START = (r3(nbx + sx0 - bx), r3(nby + sy0 - by), syaw)
fin = [w for w in L.WAYPOINTS if w[0].startswith('FINISH')][0]
FIN = (fin[0], r3(nbx + fin[1] - bx), r3(nby + fin[2] - by))
# 3) kotak biru/hijau: posisi diukur langsung dari gambar soal
#    (biru di dalam lintasan, hijau di luar; robot lewat di antaranya)
KB = (-0.820, -0.420); KH = (-1.120, -0.300)
_, _, _, ksx, ksy, ksz, kbc = boxes['kotak_biru']; khc = boxes['kotak_hijau'][6]
new_boxes = [('balok_start', r3(nbx), r3(nby), bsx, bsy, bsz, bc),
             ('kotak_biru', KB[0], KB[1], ksx, ksy, ksz, kbc),
             ('kotak_hijau', KH[0], KH[1], ksx, ksy, ksz, khc)]
# lintasan di antara kedua kotak: x tengah antara kotak
x_lewat = r3((KB[0] + KH[0]) / 2)
WP = []
for n, x, y in L.WAYPOINTS:
    m = re.match(r'Gerbang (kiri|atas|kanan) (\d)', n)
    if m: WP.append((n, *gate_center[m.group(1) + m.group(2)])); continue
    if n == 'Lewat kotak biru': WP.append((n, x_lewat, -0.630)); continue
    if n == 'Lewat kotak hijau': WP.append((n, x_lewat, KH[1])); continue
    if n.startswith('FINISH'): WP.append(FIN); continue
    WP.append((n, *map(r3, S(x, y))))
KOTAK = {'biru': KB, 'hijau': KH}

def fmt(v): return f"{v:.3f}"
lay = ["# Dibuat oleh gen_arena_15x30.py bersama arena_uts.sdf. Dipakai uts_rviz_display.",
       "# ARENA 150 x 300 cm (lebar x tinggi di kamera atas). Koordinat DUNIA (x, y) meter:",
       "# x = arah atas, y = arah kiri.",
       "ARENA_U = 1.5   # lebar (arah y dunia)", "ARENA_V = 3.0   # tinggi (arah x dunia)",
       f"WALL_T = {L.WALL_T}", f"WALL_H = {L.WALL_H}", f"BALL_R = {L.BALL_R}",
       f"START = ({fmt(START[0])}, {fmt(START[1])}, {START[2]})",
       "BALLS = [   # nama, x, y, (r, g, b)"]
lay += [f"    ('{n}', {fmt(x)}, {fmt(y)}, {c})," for n, x, y, c in new_balls] + ["]"]
lay += ["BOXES = [   # nama, x, y, ukuran x, ukuran y, tinggi, (r, g, b)"]
lay += [f"    ('{n}', {fmt(x)}, {fmt(y)}, {sx}, {sy}, {sz}, {c})," for n, x, y, sx, sy, sz, c in new_boxes] + ["]"]
lay += ["WAYPOINTS = [   # nama, x, y"] + [f"    ('{n}', {fmt(x)}, {fmt(y)})," for n, x, y in WP] + ["]", ""]
open(OUT + '/uts_layout.py', 'w').write('\n'.join(lay))
wp = ["# Dibuat oleh gen_arena_15x30.py bersama arena_uts.sdf. Koordinat DUNIA (x, y) meter.",
      "# ARENA 150 x 300 cm: x = arah atas, y = arah kiri (kamera atas).",
      f"START = ({fmt(START[0])}, {fmt(START[1])}, {START[2]})   # x, y, yaw",
      "WAYPOINTS = ["] + [f"    ('{n}', {fmt(x)}, {fmt(y)})," for n, x, y in WP] + ["]",
      "# sumbu PANJANG kotak (robot lewat di samping kotak searah sumbu ini)",
      "SUMBU_KOTAK = 'y'", "# posisi kotak penanda (untuk LED)", "KOTAK = {"]
wp += [f"    '{k}': ({fmt(v[0])}, {fmt(v[1])})," for k, v in KOTAK.items()] + ["}", ""]
open(OUT + '/uts_waypoints.py', 'w').write('\n'.join(wp))
import json; json.dump({'balls': new_balls, 'boxes': new_boxes, 'start': START}, open(OUT + '/layout.json', 'w'))
print('ok', len(new_balls), 'bola', len(WP), 'titik')
