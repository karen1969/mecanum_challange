import sys
import cv2
import numpy as np

W, H = 640, 480
# 640x480, 현재 카메라 각도 기준 (카메라가 바뀌면 다시 측정)
SRC = np.float32([[239, 280], [403, 280], [624, 470], [21, 470]])
DST = np.float32([[220, 0], [420, 0], [420, 480], [220, 480]])
M = cv2.getPerspectiveTransform(SRC, DST)

FRONT_MIN_W = 120   # 전방 가로선으로 볼 최소 폭(px)
TURN_Y = 330        # 가로선이 이 y보다 아래로 오면 회전 시작
CONFIRM = 3         # 연속 N프레임 확인 (노이즈 방지)


def red_mask(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    m = (cv2.inRange(hsv, (0, 100, 50), (10, 255, 255)) |
         cv2.inRange(hsv, (170, 100, 50), (180, 255, 255)))
    m[:250] = 0     # 지평선 위 제거
    return m


def find_front_line(bev):
    """차량 정면(중앙)을 가로막는 가로선 -> (y, 왼쪽끝, 오른쪽끝) 또는 None"""
    horiz = cv2.morphologyEx(bev, cv2.MORPH_OPEN,
                             cv2.getStructuringElement(cv2.MORPH_RECT, (61, 3)))
    n, _, stats, _ = cv2.connectedComponentsWithStats(horiz)
    best = None
    for x, y, w, h, _area in stats[1:]:
        crosses = x < W // 2 < x + w
        if crosses and w >= FRONT_MIN_W and w > 2 * h:
            cand = (y + h // 2, x, x + w)
            if best is None or cand[0] > best[0]:   # 가장 가까운 선
                best = cand
    return best


def lane_offset(bev):
    """하단 좌/우 선의 위치 -> 차선 중심 오차(px). 한쪽만 보여도 계산"""
    hist = np.count_nonzero(bev[320:], axis=0)
    xs = np.arange(W)
    centers = []
    for side, shift in ((xs < W // 2, 100), (xs >= W // 2, -100)):
        h = np.where(side, hist, 0)
        if h.max() > 40:
            centers.append(int(h.argmax()) + shift)
    if not centers:
        return None, 0
    return int(np.mean(centers)) - W // 2, len(centers)


class CornerFSM:
    def __init__(self):
        self.state, self.direction, self.count = "FOLLOW", None, 0

    def update(self, front, offset, n_lines):
        if self.state == "FOLLOW":
            self.count = self.count + 1 if front else 0
            if self.count >= CONFIRM:
                self.state, self.count = "APPROACH", 0
        if self.state == "APPROACH" and front:
            y, left, right = front
            # 바깥쪽 가로선이 뻗어 있는 쪽이 회전 방향
            bias = (left + right) / 2 - W / 2
            if abs(bias) > 30:
                self.direction = "RIGHT" if bias > 0 else "LEFT"
            if y >= TURN_Y and self.direction:
                self.state, self.count = "TURN", 0
        elif self.state == "TURN":
            aligned = (front is None or front[0] < 200) and \
                      n_lines == 2 and abs(offset) < 40
            self.count = self.count + 1 if aligned else 0
            if self.count >= CONFIRM:
                self.state, self.direction, self.count = "FOLLOW", None, 0
        return self.state, self.direction


def main(path, out="result.mp4"):
    cap = cv2.VideoCapture(path)
    writer = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"),
                             cap.get(cv2.CAP_PROP_FPS) or 30, (W * 2, H))
    fsm, last = CornerFSM(), None
    idx = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frame = cv2.resize(frame, (W, H))
        bev = cv2.warpPerspective(red_mask(frame), M, (W, H),
                                  flags=cv2.INTER_NEAREST)
        front = find_front_line(bev)
        offset, n_lines = lane_offset(bev)
        state, direction = fsm.update(front, offset, n_lines)
        if (state, direction) != last:
            print(idx, state, direction)
            last = (state, direction)

        view = cv2.cvtColor(bev, cv2.COLOR_GRAY2BGR)
        if front:
            cv2.line(view, (front[1], front[0]), (front[2], front[0]), (0, 255, 255), 3)
        cv2.line(view, (0, TURN_Y), (W, TURN_Y), (255, 0, 0), 1)
        cv2.putText(frame, f"{state} {direction or ''} off={offset}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        writer.write(np.hstack([frame, view]))
        idx += 1
    cap.release()
    writer.release()


if __name__ == "__main__":
    main(*sys.argv[1:] or ["red_lane_driving_test.mp4"])
