"""Node-side lanelet lookups (ambulance_path_source: lanelet).

fromBinMsg(msg) takes only the message and returns the LaneletMap
(autoware_lanelet2_extension_python 0.10.0). The first sim run passed a
pre-built map as a second argument and every lanelet goal aborted (2026-12-03).
The test builds a small real lanelet2 map and stubs only the binary decoding."""
from types import SimpleNamespace as NS

import pytest

lanelet2 = pytest.importorskip('lanelet2')
utilities = pytest.importorskip('autoware_lanelet2_extension_python.utility.utilities')
server = pytest.importorskip('fake_srm_generator.fake_srm_action_server')


def two_lanelet_map():
    from lanelet2.core import AttributeMap, Lanelet, LaneletMap, LineString3d, Point3d, getId
    def ls(*xy):
        return LineString3d(getId(), [Point3d(getId(), x, y, 0.) for x, y in xy])
    left = [ls((0., 2.), (50., 2.)), ls((50., 2.), (100., 2.))]
    right = [ls((0., -2.), (50., -2.)), ls((50., -2.), (100., -2.))]
    # Share the boundary at x=50 so the routing graph connects the two lanelets.
    left[1] = LineString3d(getId(), [left[0][-1], Point3d(getId(), 100., 2., 0.)])
    right[1] = LineString3d(getId(), [right[0][-1], Point3d(getId(), 100., -2., 0.)])
    attrs = AttributeMap({'type': 'lanelet', 'subtype': 'road', 'location': 'urban',
                          'one_way': 'yes', 'participant:vehicle': 'yes'})
    a = Lanelet(getId(), left[0], right[0], attrs)
    b = Lanelet(getId(), left[1], right[1], attrs)
    m = LaneletMap()
    m.add(a)
    m.add(b)
    return m, a.id, b.id


def test_lookups_decode_the_map_with_the_single_argument_api(monkeypatch):
    m, first, second = two_lanelet_map()
    calls = []

    def from_bin_msg(msg):          # the installed signature: one argument
        calls.append(msg)
        return m
    monkeypatch.setattr(utilities, 'fromBinMsg', from_bin_msg)
    node = NS(_map_msg=object(), _ll_map=None, _ll_graph=None)
    centerline_of, predecessors_of = server.FakeSrmActionServer._lanelet_lookups(node)
    assert calls == [node._map_msg] and node._ll_map is m
    assert predecessors_of(second) == [first] and predecessors_of(first) == []
    xs = [x for x, _ in centerline_of(second)]
    assert min(xs) == pytest.approx(50.) and max(xs) == pytest.approx(100.)
    server.FakeSrmActionServer._lanelet_lookups(node)   # converted once
    assert len(calls) == 1
