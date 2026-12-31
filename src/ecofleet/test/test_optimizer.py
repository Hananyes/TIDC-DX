import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))

from optimizer import Task, select_task, travel_distance  # noqa: E402

S = {'a': (-3.0, 4.0), 'b': (-3.0, 1.5), 'c': (-3.0, -1.0)}


def test_antar_lorong_lewat_penghubung():
    assert travel_distance(S['a'], S['b']) == 16.5


def test_satu_lorong_langsung():
    assert travel_distance((-3.0, 1.5), (1.0, 1.5)) == 4.0


def test_ecofleet_ambil_pickup_di_posisi_sekarang():
    queue = [Task(1, 'a', 'c'), Task(2, 'b', 'c')]
    assert select_task(queue, S['b'], S, 0.0).id == 2
    assert select_task(queue, S['b'], S, 0.0, 'baseline').id == 1


def test_prioritas_mengalahkan_jarak():
    queue = [Task(1, 'b', 'c'), Task(2, 'a', 'c', priority=2)]
    assert select_task(queue, S['b'], S, 0.0).id == 2


def test_antrean_kosong():
    assert select_task([], S['a'], S, 0.0) is None
