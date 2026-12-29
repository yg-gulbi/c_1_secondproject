"""HMI 로그인 계정 (2026-12-14, chan). ROS 없음.

역할
  admin    : 모든 기능
  operator : 자동 운전(시작·일시정지·재개·정지·비상정지 해제), 알람 선택, 두산 안전 정지 해제.
             시공 계획, 수동 조작(홈·그리퍼·재고 측정·단차 검사·속도), 안전 감시 설정·해제는 관리자만
  (로그인 안 함): 비상정지·정지만 (화면 보기는 됨)

계정 파일
  ~/.config/paving_hmi/users.json 이 있으면 그것을 쓰고, 없으면 기본 계정 admin 하나 (팀 결정 2026-12-14).
  비밀번호는 원문을 두지 않고 PBKDF2-SHA256 해시로만 둔다. 계정을 추가하려면:
    python3 -m paving_hmi.auth add <아이디> <admin|operator>     (비밀번호는 물어봄)
  형식: {"<아이디>": {"role": "admin"|"operator", "salt": hex, "hash": hex}}
"""
import getpass
import hashlib
import hmac
import json
import os
import secrets
import sys

USERS_FILE = os.path.expanduser("~/.config/paving_hmi/users.json")
ROLE_TEXT = {"admin": "관리자", "operator": "작업자"}
ITER = 100_000
# 12-29 chan (사용자 "평탄화 빼고 전부 반영"): 이 시간 동안 마우스·키보드·음성 입력이 없으면 자동 로그아웃 [분].
#   환경 변수 PAVING_IDLE_LOGOUT_MIN 으로 바꿈, 0 이면 끔. 로그아웃은 권한만 내려놓음 (로봇·작업은 그대로)
IDLE_LOGOUT_MIN = float(os.environ.get("PAVING_IDLE_LOGOUT_MIN", "60"))   # 12-29 사용자 "1시간으로"


def idle_logout_due(role, idle_s, limit_min=None):
    """로그인한 상태로 limit_min 분 넘게 입력이 없으면 True."""
    lim = IDLE_LOGOUT_MIN if limit_min is None else limit_min
    return bool(role) and lim > 0 and idle_s >= lim * 60.0

# 기본 계정: admin (관리자). 해시는 hash_pw(비밀번호, salt) 결과
DEFAULT_USERS = {
    "admin": {"role": "admin", "salt": "706176696e675f686d695f61646d696e",
              "hash": "604242645e2cfe3a90d0ea396c6b441057700afb1d1f229ca90bcbe994b0455b"},
}


def hash_pw(password, salt_hex):
    return hashlib.pbkdf2_hmac("sha256", password.encode("utf-8"), bytes.fromhex(salt_hex), ITER).hex()


def load_users(path=USERS_FILE):
    """계정 파일이 있으면 읽고, 없거나 깨졌으면 기본 계정."""
    try:
        with open(path, encoding="utf-8") as f:
            users = json.load(f)
        if isinstance(users, dict) and users:
            return users
    except (OSError, ValueError):
        pass
    return dict(DEFAULT_USERS)


def check(user_id, password, users=None):
    """맞으면 역할(admin|operator), 틀리면 None."""
    u = (users or load_users()).get(user_id.strip())
    if not u or u.get("role") not in ROLE_TEXT:
        return None
    return u["role"] if hmac.compare_digest(hash_pw(password, u["salt"]), u["hash"]) else None


def add_user(user_id, role, password, path=USERS_FILE):
    users = load_users(path)
    salt = secrets.token_hex(16)
    users[user_id] = {"role": role, "salt": salt, "hash": hash_pw(password, salt)}
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(users, f, ensure_ascii=False, indent=2)
    os.chmod(path, 0o600)
    return path


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "add" and sys.argv[3] in ROLE_TEXT:
        pw = getpass.getpass("비밀번호: ")
        if pw != getpass.getpass("비밀번호 확인: "):
            sys.exit("비밀번호가 다릅니다")
        print(f"저장: {add_user(sys.argv[2], sys.argv[3], pw)}")
    else:
        sys.exit("사용법: python3 -m paving_hmi.auth add <아이디> <admin|operator>")
