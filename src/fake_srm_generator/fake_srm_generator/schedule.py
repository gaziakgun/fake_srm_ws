"""Pure scheduling predicates shared by the fake SRM action and its tests."""


def cancel_srm_stream(send_srm, cancel_after_s, elapsed_s):
    """Whether an SRM-only cancellation should disable an active stream."""
    return bool(send_srm and cancel_after_s > 0 and elapsed_s >= cancel_after_s)
