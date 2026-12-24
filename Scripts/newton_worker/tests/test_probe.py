"""The probe's answer to "why is there no GPU?"."""

from newton_worker.probe import explain_no_cuda

RTX = ("NVIDIA GeForce RTX 5090", "576.88")


def test_a_driver_too_old_is_named_with_the_way_out():
    text = explain_no_cuda(RTX, "1.20.1", (13, 0), (12, 9))
    for part in ("Warp 1.20.1", "CUDA 13.0", "driver 576.88", "CUDA 12.9", "RTX 5090", "requirements.txt"):
        assert part in text


def test_other_reasons():
    assert "no NVIDIA GPU" in explain_no_cuda(None, "1.17.0", (12, 9), None)
    assert "built without CUDA" in explain_no_cuda(RTX, "1.17.0", None, None)
    assert "does not see" in explain_no_cuda(RTX, "1.17.0", (12, 9), (12, 9))
