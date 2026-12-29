"""로그인 자동 로그아웃 (auth.idle_logout_due). 12-29 chan."""


def test_idle_logout_due():
    """12-29 chan: 로그인한 채 입력 없이 정한 분이 지나면 자동 로그아웃, 0 이면 끔."""
    from paving_hmi import auth as A
    assert A.idle_logout_due("operator", 601, 10)
    assert not A.idle_logout_due("operator", 599, 10)
    assert not A.idle_logout_due(None, 9999, 10)
    assert not A.idle_logout_due("admin", 9999, 0)


def test_default_one_hour():
    from paving_hmi import auth as A
    import os
    if "PAVING_IDLE_LOGOUT_MIN" not in os.environ:
        assert A.IDLE_LOGOUT_MIN == 60
