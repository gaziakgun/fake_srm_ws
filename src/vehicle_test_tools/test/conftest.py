import math
import pytest
from fake_srm_generator.projection import TmercProjection
from cuip_v2x_emergency_yield.route_geometry import Lane, LaneGraph
from vehicle_test_tools.model import Ego, World


@pytest.fixture
def world():
    def lane(i, pts, pred=(), succ=(), subtype='road'):
        yaw = math.atan2(pts[-1][1]-pts[0][1], pts[-1][0]-pts[0][0])
        nx, ny = -math.sin(yaw)*1.5, math.cos(yaw)*1.5
        return Lane(i, pts, left=[(x+nx, y+ny) for x, y in pts],
                    right=[(x-nx, y-ny) for x, y in pts], pred=list(pred), succ=list(succ), subtype=subtype)
    graph = LaneGraph([lane(1, [(0., 0.), (1000., 0.)], pred=(2,)),
                       lane(2, [(-1000., 0.), (0., 0.)], succ=(1,)),
                       lane(3, [(1000., 6.), (0., 6.)]),
                       lane(4, [(300., -100.), (300., 100.)])])
    return World(graph, [1], TmercProjection('TransverseMercator', 'WGS84', 35., -85., 1.))


@pytest.fixture
def ego():
    return Ego(200., 0., 0., 0., 5., 10.)
