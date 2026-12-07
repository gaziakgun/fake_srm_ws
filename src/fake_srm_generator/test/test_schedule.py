from fake_srm_generator.schedule import cancel_srm_stream


def test_srm_only_cancellation_stops_only_an_active_stream_after_deadline():
    assert not cancel_srm_stream(True, 65., 64.99)
    assert cancel_srm_stream(True, 65., 65.)
    assert not cancel_srm_stream(False, 65., 80.)
    assert not cancel_srm_stream(True, 0., 80.)
