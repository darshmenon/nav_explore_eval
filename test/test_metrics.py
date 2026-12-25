import json, os, subprocess, sys
import numpy as np
import pytest
ROOT = os.path.join(os.path.dirname(__file__), '..')
sys.path.insert(0, ROOT)
from nav_explore_eval.mapio import Grid, load_yaml_map
from nav_explore_eval.metrics import align, path_length, resample, score, time_to_percent


def room(n=60, res=0.1, ox=0.0, oy=0.0):
    d = np.zeros((n, n), dtype=np.int8)
    d[0, :] = d[-1, :] = d[:, 0] = d[:, -1] = 100
    d[20, 10:40] = 100; d[20:40, 40] = 100            # inner walls
    return Grid(d, res, ox, oy)


def unknown_like(g):
    return Grid(np.full_like(g.data, -1), g.resolution, g.ox, g.oy)


def test_perfect_score():
    g = room(); s = score(g, g)
    assert s['coverage_pct'] == 100 and s['wall_f1_pct'] == 100 and s['false_free_pct'] == 0


def test_empty_map_scores_zero():
    s = score(unknown_like(room()), room())
    assert s['coverage_pct'] == 0 and s['wall_recall_pct'] == 0


def test_half_explored_is_about_half():
    g = room(); h = Grid(g.data.copy(), g.resolution, g.ox, g.oy); h.data[:, 30:] = -1
    s = score(h, g)
    assert 40 < s['coverage_pct'] < 60


def test_false_free_detected():
    g = room(); h = Grid(g.data.copy(), g.resolution, g.ox, g.oy)
    h.data[20, 10:40] = 0; h.data[19, 10:40] = 0; h.data[21, 10:40] = 0     # inner wall erased
    assert score(h, g)['false_free_pct'] > 10


def test_spurious_walls_hurt_precision():
    g = room(); h = Grid(g.data.copy(), g.resolution, g.ox, g.oy); h.data[45:50, 5:50] = 100
    s = score(h, g)
    assert s['wall_precision_pct'] < 90 and s['wall_recall_pct'] > 95


def test_align_recovers_shift():
    t = room()
    live = Grid(t.data.copy(), t.resolution, t.ox + 0.7, t.oy - 0.4)      # same map, origin offset
    dx, dy = align(live, t)
    s = score(live, t, dx, dy)
    assert s['wall_f1_pct'] > 95 and s['coverage_pct'] > 95
    assert score(live, t)['wall_f1_pct'] < 60                             # un-aligned is clearly worse


def test_wall_tolerance_cliff():
    """With 0.05 m cells and the default 0.10 m wall tolerance, a map shifted by 1 or 2 cells still scores 100%,
    and 3 cells (0.15 m) no longer does. Pins the tolerance edge so a change to it shows up here."""
    r = room(n=100, res=0.05)
    t = Grid(np.pad(r.data, 10, constant_values=-1), r.resolution, r.ox, r.oy)    # unknown border: shifts never push a wall off the grid
    assert score(t, t)['wall_f1_pct'] == 100

    def shifted(cells):
        d = np.full_like(t.data, -1)
        d[:, cells:] = t.data[:, :-cells]
        return Grid(d, t.resolution, t.ox, t.oy)

    for cells in (1, 2):
        s = score(shifted(cells), t)
        assert s['wall_recall_pct'] == 100 and s['wall_precision_pct'] == 100 and s['wall_f1_pct'] == 100
    s3 = score(shifted(3), t)
    assert s3['wall_f1_pct'] < 100 and s3['wall_recall_pct'] < 100 and s3['wall_precision_pct'] < 100


def test_resample_different_resolution():
    t = room(); live = Grid(np.kron(t.data, np.ones((2, 2), dtype=np.int8)), 0.05, 0.0, 0.0)
    assert score(live, t)['wall_f1_pct'] > 99


def test_time_to_percent_interpolates():
    series = [(0, {'coverage_pct': 0}), (10, {'coverage_pct': 40}), (20, {'coverage_pct': 80})]
    tt = time_to_percent(series)
    assert tt['25'] == pytest.approx(6.25) and tt['50'] == pytest.approx(12.5) and tt['90'] is None


def test_path_length():
    assert path_length([(0, 0), (3, 4), (3, 8)]) == pytest.approx(9.0) and path_length([(1, 1)]) == 0


def write_map(tmp, name, g, flip=True):
    img = np.where(g.data == 100, 0, np.where(g.data == 0, 254, 205)).astype(np.uint8)[::-1]
    p = tmp / f'{name}.pgm'
    p.write_bytes(b'P5\n%d %d\n255\n' % (img.shape[1], img.shape[0]) + img.tobytes())
    y = tmp / f'{name}.yaml'
    y.write_text(f'image: {name}.pgm\nresolution: {g.resolution}\norigin: [{g.ox}, {g.oy}, 0.0]\n'
                 'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return str(y)


def test_pgm_roundtrip(tmp_path):
    g = room(); back = load_yaml_map(write_map(tmp_path, 'm', g))
    assert (back.data == g.data).all() and back.resolution == g.resolution


def test_cli_score_and_compare(tmp_path):
    g = room(); a = write_map(tmp_path, 'a', g)
    shifted = Grid(g.data, g.resolution, 0.5, 0.3); b = write_map(tmp_path, 'b', shifted)
    out = subprocess.run([sys.executable, '-m', 'nav_explore_eval.cli', 'score', b, a, '--align', '--json'],
                         capture_output=True, text=True, cwd=ROOT)
    assert out.returncode == 0 and json.loads(out.stdout)['wall_f1_pct'] > 95
    rep = {'label': 'x', 'final': score(g, g), 'time_to_pct_s': time_to_percent([(0, {'coverage_pct': 0}), (5, {'coverage_pct': 100})]),
           'path_length_m': 12.0, 'series': [{'t': 0, 'coverage_pct': 0}, {'t': 5, 'coverage_pct': 100}]}
    p = tmp_path / 'x.json'; p.write_text(json.dumps(rep))
    out = subprocess.run([sys.executable, '-m', 'nav_explore_eval.cli', 'compare', str(p)],
                         capture_output=True, text=True, cwd=ROOT)
    assert 'x' in out.stdout and '100.0' in out.stdout and out.returncode == 0


def test_version():
    out = subprocess.run([sys.executable, '-m', 'nav_explore_eval.cli', '--version'], capture_output=True, text=True, cwd=ROOT)
    assert out.stdout.startswith('nav_explore_eval ')


def test_versions_match():
    import re
    from nav_explore_eval import __version__
    pkg = re.search(r'<version>(.*?)</version>', open(os.path.join(ROOT, 'package.xml')).read()).group(1)
    setup = re.search(r"version='(.*?)'", open(os.path.join(ROOT, 'setup.py')).read()).group(1)
    assert __version__ == pkg == setup


def test_nav2_saver_grey_205_is_unknown_not_free(tmp_path):
    """Nav2 map_saver writes unknown as 205 with free_thresh 0.25; that must load as unknown (-1)."""
    import numpy as np
    pix = np.array([[254, 205], [0, 205]], dtype=np.uint8)
    (tmp_path / 'm.pgm').write_bytes(b'P5\n2 2\n255\n' + pix.tobytes())
    (tmp_path / 'm.yaml').write_text('image: m.pgm\nmode: trinary\nresolution: 0.05\norigin: [0, 0, 0]\n'
                                     'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    g = load_yaml_map(str(tmp_path / 'm.yaml'))
    assert (g.data == -1).sum() == 2 and (g.data == 0).sum() == 1 and (g.data == 100).sum() == 1


# ---- PGM and map YAML parsing

def _write(tmp_path, name, data):
    p = tmp_path / name
    p.write_bytes(data)
    return str(p)


def test_truncated_or_empty_pgm_raises_instead_of_hanging(tmp_path):
    import signal
    from nav_explore_eval.mapio import _read_pgm
    signal.alarm(10)                       # a hang would otherwise block the suite
    try:
        for data in (b'', b'P5', b'P5\n4 2\n255', b'P5\n4 4\n255\n\x00\x01', b'P2\n2 2\n255\n1 2'):
            with pytest.raises(ValueError):
                _read_pgm(_write(tmp_path, 'm.pgm', data))
    finally:
        signal.alarm(0)


def test_16_bit_pgm_is_read_big_endian(tmp_path):
    from nav_explore_eval.mapio import _read_pgm
    v = _read_pgm(_write(tmp_path, 'w.pgm', b'P5\n2 2\n65535\n' + b'\x00\x00\xff\xff\xff\xff\x00\x00'))
    assert v.tolist() == [[0.0, 1.0], [1.0, 0.0]]


def test_map_yaml_missing_keys_or_bad_resolution_is_a_valueerror(tmp_path):
    from nav_explore_eval.mapio import load_yaml_map
    _write(tmp_path, 'm.pgm', b'P5\n2 2\n255\n\x00\x00\x00\x00')
    for text in ('image: m.pgm\n', '- 1\n', 'image: m.pgm\nresolution: 0\norigin: [0, 0, 0]\n',
                 'image: m.pgm\nresolution: x\norigin: [0, 0, 0]\n'):
        with pytest.raises(ValueError):
            load_yaml_map(_write(tmp_path, 'm.yaml', text.encode()))


def test_coverage_auc_and_iou():
    import numpy as np
    from nav_explore_eval.metrics import coverage_auc_pct, score
    from nav_explore_eval.mapio import Grid
    series = [(0, {'coverage_pct': 0}), (10, {'coverage_pct': 100})]
    assert abs(coverage_auc_pct(series) - 50.0) < 1e-9
    slow = [(0, {'coverage_pct': 0}), (9, {'coverage_pct': 0}), (10, {'coverage_pct': 100})]
    assert coverage_auc_pct(slow) < coverage_auc_pct(series)
    d = np.zeros((10, 10), dtype=np.int8)
    d[0, :] = 100
    g = Grid(d, 0.1, 0.0, 0.0)
    r = score(g, g)
    assert abs(r['free_iou_pct'] - 100.0) < 1e-6 and abs(r['occ_iou_pct'] - 100.0) < 1e-6


def test_schema_3_adds_time_to_99():
    from nav_explore_eval.runreport import build_report, validate
    m = lambda c: {'coverage_pct': c, 'wall_recall_pct': 0, 'wall_precision_pct': 0, 'wall_f1_pct': 0,
                   'false_free_pct': 0, 'covered_area_m2': c}
    series = [(0, m(0.0)), (10, m(95.0)), (20, m(99.5))]
    r2 = build_report('x', 't.yaml', series, [(0, 0), (1, 0)])
    r3 = build_report('x', 't.yaml', series, [(0, 0), (1, 0)], schema=3)
    assert r2['schema'] == 2 and '99' not in r2['time_to_pct_s'] and not validate(r2)
    assert r3['schema'] == 3 and 10 < r3['time_to_pct_s']['99'] < 20 and not validate(r3)
    del r3['time_to_pct_s']['99']
    assert any('99' in e for e in validate(r3))


def test_wall_offset_sign_and_size():
    import numpy as np
    from nav_explore_eval.mapio import Grid
    from nav_explore_eval.metrics import wall_offset
    t = np.full((40, 40), -1, np.int8)
    t[:, 10:] = 0          # free room to the right of the wall
    t[:, 10] = 100         # true wall at column 10
    truth = Grid(t, 0.05, 0.0, 0.0)
    into_room = np.full((40, 40), -1, np.int8); into_room[:, 13] = 100     # 3 cells = 0.15 m into free space
    behind = np.full((40, 40), -1, np.int8); behind[:, 7] = 100            # 3 cells behind the wall
    a, b = wall_offset(into_room, truth), wall_offset(behind, truth)
    assert abs(a['wall_offset_mean_m'] - 0.15) < 1e-6 and abs(b['wall_offset_mean_m'] + 0.15) < 1e-6
    assert abs(a['wall_mad_m'] - 0.15) < 1e-6 and a['wall_stray_pct'] == 0.0
    exact = np.full((40, 40), -1, np.int8); exact[:, 10] = 100
    assert wall_offset(exact, truth)['wall_offset_mean_m'] == 0.0
