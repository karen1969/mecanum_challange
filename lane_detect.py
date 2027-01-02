import cv2
import os
import numpy as np

TOP = 0.62
RED_S_MIN = 80
RED_V_MIN = 50


def red_mask(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    # OpenCV에서 빨간색은 색상(H) 범위의 양 끝에 걸쳐 있다.
    lower = cv2.inRange(hsv, (0, RED_S_MIN, RED_V_MIN), (10, 255, 255))
    upper = cv2.inRange(hsv, (170, RED_S_MIN, RED_V_MIN), (179, 255, 255))
    mask = cv2.bitwise_or(lower, upper)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))

def loadPoints():
    PTS = os.path.join(os.path.dirname(__file__), 'points.txt')
    if os.path.exists(PTS) :
        pts = np.loadtxt(PTS, delimiter=',', dtype=np.int32)
    return pts    

def region(edges, points=None):
    roi = np.array([loadPoints() if points is None else points], dtype=np.int32)


    # mask: 보고 싶은 영역만 뚫어 놓은 가림막( 연산 크기를 줄임)
    mask = np.zeros_like(edges)
    cv2.fillPoly(mask, roi, 255)
    masked = cv2.bitwise_and(edges, mask)   # mask를 원본 이미지에 적용. mask 영역만 보임
    return masked

def fit_line(points, h):
    if len(points) < 2:
        return None
    
    pts = np.array(points)
    a, b = np.polyfit(pts[:, 1], pts[:, 0], 1)
    y1, y2 = h, int(h*TOP)
    return (int(a * y1 + b), y1, int( a * y2 + b), y2)


def split_lanes(lines, w, h):
    left, right = [],[]
    for x1, y1, x2, y2 in lines.reshape(-1, 4):
        if x1 == x2:    # 가로선은 skip
            continue
        m = (y2 - y1) / (x2 - x1)   # 기울기
        if abs(m) < 0.5:
            continue
        if m <0 and max(x1, x2) < w * 0.55:
            left += [(x1, y1), (x2, y2)]
        elif m > 0 and min(x1, x2) > w * 0.45 :
            right += [(x1, y1), (x2, y2)]
    return fit_line(left, h), fit_line(right, h)


def detect(img, tracker=None):
    h, w = img.shape[:2]
    edges = cv2.Canny(red_mask(img), 50, 150)
    masked = region(edges, tracker.polygon(w, h) if tracker is not None else None)
    lines = cv2.HoughLinesP(
        masked,                      
        rho = 1,                      # 거리 간격 1픽셀 
        theta= np.pi / 180,           # 각도 간격 1도
        threshold=30,                 # 투표수가 30개 이상이면 직선
        minLineLength=40,             # 40픽셀보다 짧으면 버림
        maxLineGap=100                # 이내의 직선은 연결하여 하나의 직선으로 인식
    )
    left = right = None
    if lines is not None:
        left, right = split_lanes(lines, w, h)
    if tracker is not None:
        tracker.update(left, right, w, h)
    layer = np.zeros_like(img)
    if left is not None and right is not None:
        poly = np.array([
                [left[0], left[1]],
                [left[2], left[3]],
                [right[2], right[3]], 
                [right[0], right[1]]
                ], np.int32)
        cv2.fillPoly(layer, [poly], (0,160,0))
    
    for ln in (left, right):
        if ln is not None:
            cv2.line(layer, (ln[0], ln[1]), (ln[2], ln[3]), (255,255,0), 6)
    view = cv2.addWeighted(img, 1.0, layer , 0.6, 0)
    return view, left, right



if __name__ == '__main__':
    video = cv2.VideoCapture(os.path.join(os.path.dirname(__file__), 'red_lane_driving_test.mp4'))
    ok, img = video.read()
    video.release()
    if not ok:
        raise RuntimeError('빨간 차선 테스트 영상을 읽을 수 없습니다.')
    if img.shape[:2] != (480, 640):
        img = cv2.resize(img, (640, 480), interpolation=cv2.INTER_AREA)
    view, left, right = detect(img)
    print('왼쪽: ', left, '오른쪽: ', right)
    cv2.imshow('Red HSV mask', red_mask(img))
    cv2.imshow('6 lane', view)
    os.makedirs('results', exist_ok=True)
    cv2.imwrite('results/out_6_lane.jpg', view)
    cv2.waitKey(0)
    cv2.destroyAllWindows()
