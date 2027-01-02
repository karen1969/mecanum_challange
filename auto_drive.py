"""BEV 차선 인식 -> 메카넘휠(MecanumControl2.ino) 자율주행. red_lane_corner.py와 같은 폴더에 둘 것"""
import argparse
from contextlib import ExitStack
import os
import time

import cv2
import numpy as np

from red_lane_corner import (W, H, M, TURN_Y, CornerFSM, red_mask,
                             find_front_line, lane_offset)

SPEED_FOLLOW = 2        # 1~5단 (PWM = 단 x 50)
SPEED_SLOW = 1          # 코너 접근, 회전, 차선 탐색
DEADBAND = 12           # 이 오차(px) 이내는 직진
PX_PER_LEVEL = 18       # 오차 18px당 커브 1단 (작을수록 민감)
FAR_WEIGHT = 0.6        # 먼 쪽 차선(커브 예측) 반영 비율
MAX_FOLLOW_LEVEL = 8    # 주행 중에는 안쪽 바퀴 역회전(9~12) 사용 안 함
EXTRA_FORWARD_SEC = 0.0  # 코너에서 회전 전 추가 직진 (실차에서 조정)
MIN_TURN_SEC = 0.5      # 회전 시작 후 최소 회전 시간
MAX_TURN_SEC = 5.0      # 넘으면 비상 정지
LOST_SEC = 0.3          # 선이 안 보이면 탐색 시작
SEARCH_SEC = 3.0        # 탐색 실패 시 정지


def track_centers(bev):
    """아래에서 위로 좌/우 선을 따라가며 {y: 차선 중심 x}. 사선 커브도 추적"""
    prev = [220, 420]
    centers = {}
    for y in range(460, 160, -20):
        cols = np.where(bev[y - 5:y + 5].any(axis=0))[0]
        if not len(cols):
            continue
        runs = np.split(cols, np.where(np.diff(cols) > 3)[0] + 1)
        xs = [int(r.mean()) for r in runs if len(r) < 60]   # 가로선 제외
        found = []
        for i, shift in enumerate((100, -100)):
            near = [x for x in xs if abs(x - prev[i]) < 60]
            if near:
                prev[i] = min(near, key=lambda x: abs(x - prev[i]))
                found.append(prev[i] + shift)
        if found:
            centers[y] = np.mean(found)
    return centers


def steering_error(bev, use_far=True):
    c = track_centers(bev)
    near = [x for y, x in c.items() if y >= 360]
    far = [x for y, x in c.items() if y <= 280]
    if not near:
        return None
    n = np.mean(near)
    f = np.mean(far) if far and use_far else n
    return float(n - W / 2 + FAR_WEIGHT * (f - n))


class Robot:
    def __init__(self, port=None):
        self.ser, self.speed, self.level = None, None, None
        if port:
            import serial   # pip install pyserial
            self.ser = serial.Serial(port, 9600, timeout=1)
            time.sleep(2)                    # 포트를 열면 Mega가 리셋됨
            self.ser.reset_input_buffer()
            self.ser.write(b"?")             # 제어 포트 등록
            reply = self.ser.readline().decode(errors="ignore").strip()
            if not reply.startswith("LANE"):
                raise RuntimeError(f"Mega 응답 없음: {reply!r}")

    def send(self, cmd, speed=SPEED_SLOW, level=None):
        msg = ""
        if cmd != "H":
            if speed != self.speed:
                msg += str(speed)
                self.speed = speed
            if level is not None and level != self.level:
                msg += f"R{level:02d}"
                self.level = level
        msg += cmd                           # 매 프레임 전송 = 타임아웃 방지
        if self.ser:
            self.ser.write(msg.encode())
            self.ser.reset_input_buffer()    # 응답은 버림


class Driver:
    def __init__(self, robot):
        self.robot, self.fsm = robot, CornerFSM()
        self.turn_start = self.lost_since = None
        self.level = 0                       # +좌회전, -우회전
        self.last_err = -1.0

    def step(self, bev, t):
        """한 프레임 처리 -> (상태, 명령 문자열)"""
        turning = self.fsm.state == "TURN"
        # 추가 직진 + 최소 회전 시간 동안은 상태를 바꾸지 않음
        if not (turning and t - self.turn_start < EXTRA_FORWARD_SEC + MIN_TURN_SEC):
            offset, n = lane_offset(bev)
            self.fsm.update(find_front_line(bev), offset, n)
        state, direction = self.fsm.state, self.fsm.direction

        if state == "TURN":
            if not turning:
                self.turn_start = t
            elapsed = t - self.turn_start
            if elapsed < EXTRA_FORWARD_SEC:
                return self._send(state, "Y")
            if elapsed > EXTRA_FORWARD_SEC + MAX_TURN_SEC:
                return self._send("FAIL", "H")
            self.level = 0
            return self._send(state, "F" if direction == "LEFT" else "K")

        err = steering_error(bev, use_far=(state == "FOLLOW"))
        if err is None:                      # 차선 상실
            self.lost_since = t if self.lost_since is None else self.lost_since
            lost = t - self.lost_since
            if lost < LOST_SEC:
                return self._send(state, "Y")
            if lost < LOST_SEC + SEARCH_SEC:
                return self._send("SEARCH", "F" if self.last_err < 0 else "K")
            return self._send("FAIL", "H")
        self.lost_since, self.last_err = None, err

        want = 0
        if abs(err) > DEADBAND:
            want = min(MAX_FOLLOW_LEVEL, round(abs(err) / PX_PER_LEVEL))
            want = want if err < 0 else -want
        self.level += int(np.clip(want - self.level, -2, 2))   # 급변 방지
        speed = SPEED_FOLLOW if state == "FOLLOW" else SPEED_SLOW
        if self.level == 0:
            return self._send(state, "Y", speed)
        return self._send(state, "Z" if self.level > 0 else "X",
                          speed, abs(self.level))

    def _send(self, state, cmd, speed=SPEED_SLOW, level=None):
        self.robot.send(cmd, speed, level)
        text = f"{speed}R{level:02d}{cmd}" if level else cmd
        return state, text


def draw_bev(frame, bev, scale=0.375):
    """frame 오른쪽 위에 BEV 삽입 (노랑: 전방 가로선, 초록: 차선 중심, 파랑: 회전 기준)"""
    view = cv2.cvtColor(bev, cv2.COLOR_GRAY2BGR)
    cv2.line(view, (W // 2, 0), (W // 2, H), (90, 90, 90), 2)   # 차량 중심
    cv2.line(view, (0, TURN_Y), (W, TURN_Y), (255, 0, 0), 3)
    front = find_front_line(bev)
    if front:
        y, left, right = front
        cv2.line(view, (left, y), (right, y), (0, 255, 255), 6)
    for y, x in track_centers(bev).items():
        cv2.circle(view, (int(x), y), 7, (0, 255, 0), -1)
    small = cv2.resize(view, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    h, w = small.shape[:2]
    frame[10:10 + h, -10 - w:-10] = small
    cv2.rectangle(frame, (W - 10 - w, 10), (W - 10, 10 + h), (255, 255, 255), 1)


def open_astra(stack, redist):
    from openni_compat import openni2, c_api

    openni2.initialize(redist)
    stack.callback(openni2.unload)
    device = openni2.Device.open_any()
    stack.callback(device.close)
    color = device.create_color_stream()
    color.set_video_mode(c_api.OniVideoMode(
        pixelFormat=c_api.OniPixelFormat.ONI_PIXEL_FORMAT_RGB888,
        resolutionX=W, resolutionY=H, fps=30))
    # 실제 주행 방향과 영상 좌우를 일치시킨다.
    color.set_mirroring_enabled(False)
    color.start()
    stack.callback(color.stop)

    def read():
        frame = color.read_frame()
        rgb = np.frombuffer(frame.get_buffer_as_uint8(), dtype=np.uint8)
        return True, cv2.cvtColor(rgb.reshape(H, W, 3), cv2.COLOR_RGB2BGR)

    return read


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("source", nargs="?", default="astra",
                    help="astra (기본값), 카메라 번호 또는 영상 파일")
    ap.add_argument("--redist", default=os.getenv("OPENNI2_REDIST") or (
        "C:/work_jackson/OpenNI_2.3.0.86/samples/bin" if os.name == "nt"
        else "/home/nvidia/OpenNI_2.3.0/samples/bin"), help="OpenNI2 라이브러리 폴더")
    ap.add_argument("--port", help="/dev/ttyACM0, COM3 등. 없으면 전송 안 함")
    ap.add_argument("--show", action="store_true", help="화면 표시 (q: 정지)")
    ap.add_argument("--bev", action="store_true",
                    help="--show 화면 오른쪽 위에 버드아이뷰 표시")
    a = ap.parse_args()

    with ExitStack() as stack:
        live = a.source == "astra" or a.source.isdigit()
        if a.source == "astra":
            read = open_astra(stack, a.redist)
            fps = 30
        else:
            cap = cv2.VideoCapture(int(a.source) if live else a.source)
            stack.callback(cap.release)
            read = cap.read
            fps = cap.get(cv2.CAP_PROP_FPS) or 30
        robot = Robot(a.port)
        if robot.ser:
            stack.callback(robot.ser.close)
        stack.callback(robot.send, "H")
        driver, idx, last = Driver(robot), 0, None
        while True:
            ok, frame = read()
            if not ok:
                break
            frame = cv2.resize(frame, (W, H))
            bev = cv2.warpPerspective(red_mask(frame), M, (W, H),
                                      flags=cv2.INTER_NEAREST)
            t = time.monotonic() if (live or a.port) else idx / fps
            state, cmd = driver.step(bev, t)
            if (state, cmd) != last:
                print(idx, state, cmd)
                last = (state, cmd)
            if a.show:
                if a.bev:
                    draw_bev(frame, bev)
                cv2.putText(frame, f"{state} {cmd}", (10, 30), 0, 0.8, (0, 255, 0), 2)
                cv2.imshow("drive", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            if state == "FAIL":
                break
            idx += 1


if __name__ == "__main__":
    main()
