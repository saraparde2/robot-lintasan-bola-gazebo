# Dibuat oleh gen_arena_15x30.py bersama arena_uts.sdf. Koordinat DUNIA (x, y) meter.
# ARENA 150 x 300 cm: x = arah atas, y = arah kiri (kamera atas).
START = (-1.050, 0.522, 0.0)   # x, y, yaw
WAYPOINTS = [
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
# sumbu PANJANG kotak (robot lewat di samping kotak searah sumbu ini)
SUMBU_KOTAK = 'y'
# posisi kotak penanda (untuk LED)
KOTAK = {
    'biru': (-0.820, -0.420),
    'hijau': (-1.120, -0.300),
}
