"""노란 판 위에 떨어져 놓인 블록을 색과 모양으로 찾는다 (ROS 의존 없음)."""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Detection:
    center: np.ndarray      # 픽셀 (u, v)
    half_axis: np.ndarray   # 중심에서 짧은 변 가운데까지 (픽셀 벡터, 긴 축 방향)
    box: np.ndarray         # 꼭짓점 4개
    defective: bool           # 빨간 표시가 있는 불량 블록


def board_mask(lab):
    """가장 큰 노란 영역(판)의 볼록 껍질. 없으면 None."""
    b = cv2.GaussianBlur(lab[..., 2], (9, 9), 0)
    rest = b[lab[..., 1] <= 140]         # 빨간 표시는 b 도 높아 기준을 흐리므로 뺌
    if rest.size < 0.5 * b.size or rest.std() < 2:       # 색 차이가 없는 화면
        return None
    # 고정값은 조명이 푸르면 어긋나므로 화면마다 자동으로 정함
    th = cv2.threshold(rest.reshape(-1, 1), 0, 1, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[0]
    yellow = (b > th).astype(np.uint8)
    yellow = cv2.morphologyEx(yellow, cv2.MORPH_OPEN, np.ones((15, 15)))
    contours = cv2.findContours(yellow, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    if not contours:
        return None
    c = max(contours, key=cv2.contourArea)
    if cv2.contourArea(c) < 0.15 * yellow.size:
        return None
    mask = np.zeros_like(yellow)
    cv2.fillConvexPoly(mask, cv2.convexHull(c), 1)
    return mask


def find_blocks(bgr):
    """영상 가장자리에 걸치지 않은 블록 목록. 판을 못 찾으면 빈 목록."""
    h, w = bgr.shape[:2]
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
    board = board_mask(lab)
    if board is None:
        return []
    a = cv2.GaussianBlur(lab[..., 1], (5, 5), 0)
    b = cv2.GaussianBlur(lab[..., 2], (5, 5), 0).astype(float)
    # 주변 판 색 대비 노란기가 빠진 곳(나무) 또는 붉은 곳(띠)
    local = cv2.medianBlur(cv2.resize(b, (w // 4, h // 4)).astype(np.uint8), 101)
    local = cv2.resize(local, (w, h)).astype(float)
    m = (((local - b > 7) | (a > 140)) & (board > 0)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9)))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((7, 7)))

    out = []
    for c in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        rect = cv2.minAreaRect(c)
        long, short = max(rect[1]), min(rect[1])
        if short < 20 or not 1.8 < long / short < 4.5:
            continue
        if cv2.contourArea(c) < 0.8 * long * short:      # 붙은 블록·불규칙한 모양 제외
            continue
        box = cv2.boxPoints(rect)
        if box.min() < 4 or box[:, 0].max() > w - 5 or box[:, 1].max() > h - 5:
            continue
        e1, e2 = box[1] - box[0], box[2] - box[1]
        axis = e1 if np.linalg.norm(e1) > np.linalg.norm(e2) else e2
        inside = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(inside, box.astype(int), 1)
        defective = float((a[inside > 0] > 145).mean()) > 0.15
        out.append(Detection(np.array(rect[0]), axis / 2, box, defective))
    return out
