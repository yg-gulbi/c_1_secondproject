"""F17-2. 정지 깊이 지도의 벽은 색영상에서 안쪽 선을 찾는 기준으로만 사용한다."""
import numpy as np
import pytest

from paving_flatten.bed_reference import reference


def photo(**changes):
    # 길이 방향으로 1 mm, 폭 방향으로 앞쪽 반은 -1.5 mm, 뒤쪽 반은 0.5 mm.
    return dict(valid=True, plan_ready=True, placed_by="bed", T_color_cloud_from="카메라 공장 보정값",
                occluded=0., frames=10, stamp=[104., 104.3], size=[304.79, 80.21],
                center=[500., -120.], yaw=90., bed_faces=[[1.5, -.5], [-1., 2.], [1., 0.]],
                bed_shift=[1., -1.5, .5]) | changes


def test_f17_2_shift_is_local_and_does_not_rotate_the_bed():
    info = photo()
    area = reference(info)
    assert area.center == pytest.approx((500.5, -119.))
    assert area.yaw == info["yaw"] and [area.length, area.width] == info["size"]
    assert info == photo()


@pytest.mark.parametrize("changes", [
    dict(placed_by="site"), dict(T_color_cloud_from="TF"), dict(valid=False), dict(plan_ready=False),
    dict(occluded=.001), dict(frames=1), dict(stamp=[105., 105.]), dict(stamp=[105., 104.]),
    dict(stamp=[104., np.nan]), dict(stamp=[104.]), dict(center=[0., np.inf]), dict(yaw=np.nan),
    dict(size=[80.21, 304.79]), dict(size=[304.79, -80.21]), dict(size=[np.nan, 80.21]),
    dict(bed_faces=[[1., -1.]]), dict(bed_faces=[[1.5, -.5], [np.nan, 2.], [1., 0.]]),
    dict(bed_shift=[1., np.inf, .5]), dict(bed_shift=[1., -1.5]), dict(bed_shift=[1., -1.5, 0.]),
    dict(bed_faces=[[4., 2.], [-1., 2.], [1., 0.]]),                   # 길이 6 mm 부족
    dict(bed_faces=[[1., -1.], [-4.5, -1.5], [1., 0.]]),             # 로봇 쪽 폭 6 mm 초과
    dict(bed_faces=[[1., -1.], [-1., 2.], [3.5, 2.5]]),               # 먼 쪽 폭 6 mm 부족
    dict(bed_faces=[[4., -4.], [-4., 4.], [1., 0.]], bed_shift=[4., -4., .5]),
    dict(bed_faces=[[0., 0.], [-4., 4.], [4., -4.]], bed_shift=[0., -4., 4.]),
])
def test_f17_2_rejects_unusable_measurements(changes):
    with pytest.raises(ValueError):
        reference(photo(**changes))


def test_f17_2_no_default_for_a_missing_wall():
    info = photo()
    for key in info:
        with pytest.raises(ValueError):
            reference({k: v for k, v in info.items() if k != key})
