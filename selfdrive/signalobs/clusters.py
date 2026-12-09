"""Signal-stop cluster table for signalobsd (phase 1: observation only).

Source: Mo's manual drives in mo-driving-model/dataset_v2.npz (the same corpus the
feasibility study used, SIGNAL-COUNTDOWN-STUDY.md section 3.4). Stop episodes were
extracted as vEgo < 0.5 m/s sustained >= 3 s with a valid GPS position (121 episodes),
then greedily clustered with an 80 m radius (centroid = median of member stops).
The study's headline clusters reproduce here: workplace-side approaches are ids 0 and 2
(15 stops combined, study said 14), home-side A is id 1 (7 stops, study said 6) and
home-side B is id 4 (5 stops, study said 5). All clusters with >= 2 recorded stops are
included (27 clusters, 86 stops); single-stop clusters are left out.

A cluster marks where the car *stopped*, i.e. somewhere in the queue behind the stop
line, not the signal position itself. The geofence radius in signalobsd accounts for
that offset.
"""
import math

# (id, latitude, longitude, recorded stop count in dataset_v2)
CLUSTERS = (
  (0, 35.51438, 139.42286, 9),
  (1, 35.36811, 139.28393, 7),
  (2, 35.51447, 139.42246, 6),
  (3, 35.51983, 139.42992, 5),
  (4, 35.36205, 139.30486, 5),
  (5, 35.30440, 139.27963, 5),
  (6, 35.35953, 139.29800, 4),
  (7, 35.36725, 139.29876, 4),
  (8, 35.51596, 139.42639, 3),
  (9, 35.51495, 139.42471, 3),
  (10, 35.51351, 139.46570, 3),
  (11, 35.47253, 139.44629, 2),
  (12, 35.47302, 139.44688, 2),
  (13, 35.51278, 139.47013, 2),
  (14, 35.51324, 139.46862, 2),
  (15, 35.52228, 139.45075, 2),
  (16, 35.52857, 139.44494, 2),
  (17, 35.52599, 139.43984, 2),
  (18, 35.52259, 139.43426, 2),
  (19, 35.52122, 139.43200, 2),
  (20, 35.51931, 139.42905, 2),
  (21, 35.52564, 139.44791, 2),
  (22, 35.52390, 139.44953, 2),
  (23, 35.51454, 139.45796, 2),
  (24, 35.51404, 139.46106, 2),
  (25, 35.31611, 139.27761, 2),
  (26, 35.46846, 139.44045, 2),
)


def haversine_m(lat1, lon1, lat2, lon2):
  r = 6371000.0
  p1, p2 = math.radians(lat1), math.radians(lat2)
  dp = math.radians(lat2 - lat1)
  dl = math.radians(lon2 - lon1)
  h = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
  return 2 * r * math.asin(math.sqrt(h))


def nearest_cluster(lat, lon):
  """Return (cluster_id, distance_m, stop_count) of the closest cluster."""
  best = (None, float("inf"), 0)
  for cid, clat, clon, n in CLUSTERS:
    d = haversine_m(lat, lon, clat, clon)
    if d < best[1]:
      best = (cid, d, n)
  return best
