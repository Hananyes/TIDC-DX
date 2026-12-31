"""Logika pemilihan tugas, tanpa ROS supaya gampang dites."""
from dataclasses import dataclass

# Bonus jarak (meter) per tingkat prioritas dan per detik menunggu
PRIORITY_WEIGHT = 10.0
AGING_WEIGHT = 0.02


@dataclass
class Task:
    id: int
    pickup: str
    dropoff: str
    priority: int = 0
    created: float = 0.0
    attempts: int = 0


def travel_distance(a, b, connector_x=3.25, center_x=4.0):
    """Perkiraan jarak tempuh. Antar lorong harus lewat jalur penghubung."""
    same_aisle = abs(a[1] - b[1]) < 0.5
    if same_aisle or a[0] > connector_x or b[0] > connector_x:
        return abs(a[0] - b[0]) + abs(a[1] - b[1])
    return abs(center_x - a[0]) + abs(center_x - b[0]) + abs(a[1] - b[1])


def select_task(queue, position, stations, now, strategy='ecofleet',
                distance=travel_distance):
    """baseline = urut datang. ecofleet = pickup terdekat, dibobot prioritas."""
    if not queue:
        return None
    if strategy == 'baseline':
        return min(queue, key=lambda t: t.id)

    def cost(t):
        return (distance(position, stations[t.pickup])
                - PRIORITY_WEIGHT * t.priority
                - AGING_WEIGHT * (now - t.created))

    return min(queue, key=lambda t: (cost(t), t.id))
