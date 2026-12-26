# Dibuat oleh gen_arena_15x30.py bersama arena_uts.sdf. Dipakai uts_rviz_display.
# ARENA 150 x 300 cm (lebar x tinggi di kamera atas). Koordinat DUNIA (x, y) meter:
# x = arah atas, y = arah kiri.
ARENA_U = 1.5   # lebar (arah y dunia)
ARENA_V = 3.0   # tinggi (arah x dunia)
WALL_T = 0.02
WALL_H = 0.05
BALL_R = 0.015
START = (-1.050, 0.522, 0.0)
BALLS = [   # nama, x, y, (r, g, b)
    ('kiri1_hijau', -0.530, 0.615, (0.0, 0.6, 0.0)),
    ('kiri1_merah', -0.530, 0.415, (0.85, 0.0, 0.0)),
    ('kiri2_hijau', -0.200, 0.565, (0.0, 0.6, 0.0)),
    ('kiri2_merah', -0.200, 0.365, (0.85, 0.0, 0.0)),
    ('kiri3_hijau', 0.100, 0.625, (0.0, 0.6, 0.0)),
    ('kiri3_merah', 0.100, 0.425, (0.85, 0.0, 0.0)),
    ('atas1_hijau', 0.900, 0.135, (0.0, 0.6, 0.0)),
    ('atas1_merah', 0.700, 0.135, (0.85, 0.0, 0.0)),
    ('atas2_hijau', 0.900, 0.045, (0.0, 0.6, 0.0)),
    ('atas2_merah', 0.700, 0.045, (0.85, 0.0, 0.0)),
    ('atas3_hijau', 0.900, -0.045, (0.0, 0.6, 0.0)),
    ('atas3_merah', 0.700, -0.045, (0.85, 0.0, 0.0)),
    ('atas4_hijau', 0.900, -0.135, (0.0, 0.6, 0.0)),
    ('atas4_merah', 0.700, -0.135, (0.85, 0.0, 0.0)),
    ('kanan1_hijau', 0.318, -0.622, (0.0, 0.6, 0.0)),
    ('kanan1_merah', 0.318, -0.422, (0.85, 0.0, 0.0)),
    ('kanan2_hijau', -0.008, -0.695, (0.0, 0.6, 0.0)),
    ('kanan2_merah', -0.008, -0.495, (0.85, 0.0, 0.0)),
    ('kanan3_hijau', -0.318, -0.706, (0.0, 0.6, 0.0)),
    ('kanan3_merah', -0.318, -0.506, (0.85, 0.0, 0.0)),
    ('finish_biru1', -1.310, 0.433, (0.1, 0.25, 0.95)),
    ('finish_biru2', -1.240, 0.433, (0.1, 0.25, 0.95)),
    ('finish_biru3', -1.170, 0.433, (0.1, 0.25, 0.95)),
]
BOXES = [   # nama, x, y, ukuran x, ukuran y, tinggi, (r, g, b)
    ('balok_start', -1.240, 0.522, 0.18, 0.15, 0.08, (0.12, 0.12, 0.12)),
    ('kotak_biru', -0.820, -0.420, 0.06, 0.15, 0.05, (0.1, 0.25, 0.95)),
    ('kotak_hijau', -1.120, -0.300, 0.06, 0.15, 0.05, (0.0, 0.6, 0.0)),
]
WAYPOINTS = [   # nama, x, y
    ('Gerbang kiri 1', -0.530, 0.515),
    ('Gerbang kiri 2', -0.200, 0.465),
    ('Gerbang kiri 3', 0.100, 0.525),
    ('Menuju deretan atas', 0.800, 0.210),
    ('Gerbang atas 1', 0.800, 0.135),
    ('Gerbang atas 2', 0.800, 0.045),
    ('Gerbang atas 3', 0.800, -0.045),
    ('Gerbang atas 4', 0.800, -0.135),
    ('Menuju sisi kanan', 0.660, -0.550),
    ('Gerbang kanan 1', 0.318, -0.522),
    ('Gerbang kanan 2', -0.008, -0.595),
    ('Gerbang kanan 3', -0.318, -0.606),
    ('Lewat kotak biru', -0.970, -0.630),
    ('Lewat kotak hijau', -0.970, -0.300),
    ('FINISH depan 3 bola biru', -1.240, 0.302),
]
