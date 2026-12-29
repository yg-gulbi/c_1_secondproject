"""F24-1. 합성 높이와 점군. ROS와 로봇 연결 없음."""
import numpy as np
import pytest

from paving_flatten import rolling, sand_sim as sim, site
from paving_flatten.choose import cut_depth


ACT = np.array([20., 40., 260., 40., 0., 25., 25., 0.])
AREA = site.Area(304., 80., (152., 40.), 0.)


@pytest.mark.parametrize("dig", [0., 2.2, 3.4])
def test_f24_1_depth_and_existing_gap(dig):
    a = ACT.copy()
    a[4], a[6], a[7] = 12., 25.5, 1.
    middle, tip = rolling.track(a)
    before = tip + (2. if dig == 0 else -.5)
    after = np.where(middle, tip - dig, np.nan)
    assert cut_depth(before, after, a) == pytest.approx(max(0., dig - .5))
    assert rolling.fit(before, after, a, 3.8) == pytest.approx(dig)
    assert rolling.fit(before, before, a, 3.8) is None
    assert rolling.fit(np.full_like(before, np.nan), after, a, 3.8) is None


def test_f24_1_only_observed_track():
    predicted = np.full(sim.SHAPE, 22.)
    obs = np.full_like(predicted, np.nan)
    obs[130:] = 28.
    assert rolling.merge(predicted, obs, ACT) is None
    obs[32:42, 10:25] = 24.
    assert rolling.merge(predicted, obs, ACT) is None
    obs[42, 10] = 24.
    fused = rolling.merge(predicted, obs, ACT)
    assert fused[42, 10] == 24. and fused[50, 12] == 22.
    assert np.isnan(obs[50, 12])


@pytest.mark.parametrize("failure", ["none", "stale", "occluded", "early"])
def test_f24_1_camera_frame(tmp_path, monkeypatch, failure):
    now = [101.]
    monkeypatch.setattr(rolling.time, "time", lambda: now[0])
    z = np.full(sim.SHAPE, 26.)
    stages = [z, z-1., z-2.]
    live = rolling.RollingSweep(tmp_path, 1, AREA, dict(z_max=45.), z, ACT, sim.Params(), "",
                                [ACT[:2], ACT[2:4]], stages)
    live.folder.mkdir()
    pose = np.eye(4)
    pose[:2, 3] = [140., 40.]
    assert live.progress(pose[:3,3]) == 1
    cloud = np.repeat([[61., 31., 323.], [201., 31., 323.]], 3, axis=0)
    transform = np.eye(4)
    transform[2,3] = -300.
    live.update(cloud, transform, 100.95, pose)
    assert live.current[30,15] == 23. and live.current[100,15] == 25.
    live.update(cloud, transform, 100.90, pose)
    assert live.frames == 1
    live.raised = 100.96
    if failure != "early":
        if failure == "occluded":
            cloud[0,2] = 360.
        live.update(cloud, transform, 100.99, pose)
    if failure == "stale":
        now[0] += .31
    sample = live.finish()
    if failure == "none":
        assert sample[30,15] == sample[100,15] == 23.
        assert np.isfinite(sample).sum() == 2
    else:
        assert sample is None or not np.isfinite(sample).any()
