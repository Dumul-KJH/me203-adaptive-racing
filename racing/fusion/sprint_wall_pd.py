"""One-second launch followed by ultrasonic wall PID."""
from dataclasses import replace
import sys

from racing.fusion.controller import FusionController, StepDebug
from racing.fusion.params import FusionParams, HardwareParams
from racing.interfaces import ControlCommand, RangeStatus, TrackState

# Tune the sprint profile here. Distances are metres and angles are radians.
LAUNCH_S = 1.0  # 늘리면 출발 직진이 길어짐
LAUNCH_PWM = 1.0  # 올리면 출발이 강해짐
NORMAL_PWM = 0.50  # 올리면 기본 주행이 빨라짐
NEAR_WALL_PWM = 0.35  # 올리면 벽 근처에서 덜 감속함
STRAIGHT_PWM = 1.0  # 올리면 정렬된 직선의 출력이 커짐

WALL_KP = 3.0  # 올리면 횡오차를 더 강하게 바로 보정함
WALL_KI = 0.8  # 올리면 지속된 편향을 더 빨리 보정함
WALL_KD = 0.25  # 올리면 오차 변화에 더 민감해짐
WALL_I_LIMIT_RAD = 0.06  # 올리면 누적 보정이 더 크게 남을 수 있음
MAX_INTEGRAL_DT_S = 0.25  # 늘리면 더 긴 제어 공백 뒤에도 적분을 유지함
WALL_D_FILTER_S = 0.05  # 늘리면 D항이 더 부드럽고 늦게 반응함
STEER_RATE_RAD_S = 8.0  # 올리면 바퀴가 목표각으로 더 빠르게 움직임

SIDE_NEAR_M = 0.08  # 늘리면 측면 회피와 감속이 일찍 시작됨
SIDE_AVOID_STEER_FRACTION = 0.65  # 올리면 가까운 벽에서 더 강하게 멀어짐
FRONT_SLOW_M = 0.60  # 늘리면 전방 감속을 더 일찍 시작함
FRONT_STOP_M = 0.20  # 늘리면 앞벽에서 더 멀리 정지함
I_FRONT_MIN_M = 0.45  # 늘리면 I항이 누적되는 전방 거리 조건이 엄격해짐
STRAIGHT_FRONT_MIN_M = 1.0  # 늘리면 직선 부스트에 더 긴 전방 여유가 필요함
STRAIGHT_OFFSET_MAX_M = 0.02  # 늘리면 중앙에서 더 치우쳐도 부스트가 켜질 수 있음
STRAIGHT_STEER_MAX_RAD = 0.10  # 늘리면 더 크게 꺾은 상태에서도 부스트가 켜질 수 있음
STRAIGHT_CONFIRM_SAMPLES = 2  # 늘리면 직선 부스트 확인이 늦어짐


CORNER_ENABLED = 1  # 0이면 기존 PID, 1이면 코너 기본 조향을 사용함
CORNER_FRONT_M = 0.85  # 늘리면 측면 열림이 있을 때 더 일찍 코너로 인정함
CORNER_OPEN_GAP_M = 0.08  # 늘리면 안쪽과 바깥쪽 측정값의 차이가 더 커야 함
CORNER_OUTER_MAX_M = 0.30  # 늘리면 멀리 읽힌 바깥 벽도 코너 근거로 사용함
CORNER_STEER_FRACTION = 0.85  # 올리면 코너 기본 조향각이 더 커짐
CORNER_OUTER_REF_M = 0.15  # 늘리면 바깥 벽에서 더 떨어지는 방향으로 보정함
CORNER_OUTER_KP = 1.0  # 올리면 코너에서 바깥 벽 거리 보정이 강해짐
CORNER_PWM = 0.35  # 올리면 코너 모터 출력 목표가 커짐
CORNER_EXIT_FRONT_M = 0.65  # 늘리면 회전을 풀기 전에 더 긴 전방 여유가 필요함
CORNER_EXIT_BALANCE_M = 0.08  # 늘리면 좌우 벽이 덜 균형적이어도 탈출을 인정함
CORNER_CONFIRM_SAMPLES = 2  # 늘리면 코너 진입·탈출이 늦지만 단발 튐에 덜 민감함
CORNER_HOLD_S = 0.25  # 늘리면 탈출 판정 전 회전 유지 시간이 길어짐


COURSE_REARM_S = 0.35  # 늘리면 같은 방향의 회전을 연속으로 세기 어려워짐
COURSE_MEMORY_ENABLED = 1  # 1이면 센서로 확인한 회전 순서를 사용함
C4_STEER_FRACTION = 0.85  # 올리면 S자 전반의 좌조향이 강해짐
C5_STEER_FRACTION = 1.0  # 올리면 S자 후반의 우조향이 강해짐
S_PWM = 0.30  # 올리면 S자 전환 구간에서 모터 출력이 커짐
S_FRONT_M = 0.55  # 늘리면 전방이 더 멀 때에도 C5 접근을 판단함
S_OUTER_MAX_M = 0.21  # 늘리면 더 멀리 읽힌 왼쪽 벽도 우회전 근거가 됨
S_OUTER_CLOSING_MPS = 0.15  # 늘리면 왼쪽 벽 접근이 더 빠를 때만 미리 우조향함
S_EXIT_STEER_FRACTION = 0.45  # 낮추면 S자 우회전 출구에서 조향을 더 빨리 풂
S_RIGHT_OPEN_M = 0.35  # 늘리면 오른쪽 열림의 거리 기준이 높아짐

# Per-corner overrides. Zero uses the shared setting.
C1_STEER_FRACTION = 0.0  # 코너 기본 조향 비율. 0이면 공통값.
C1_PWM = 0.0  # 코너 출력 상한. 0이면 공통값.
C1_FRONT_M = 0.0  # 측면 열림이 있을 때 진입을 허용하는 전방 거리. 0이면 공통값.
C1_EXIT_FRONT_M = 0.0  # 탈출에 필요한 전방 거리. 0이면 공통값.
C1_OUTER_REF_M = 0.0  # 바깥 벽 목표 거리. 0이면 공통값.
C2_STEER_FRACTION = 0.0  # 코너 기본 조향 비율. 0이면 공통값.
C2_PWM = 0.0  # 코너 출력 상한. 0이면 공통값.
C2_FRONT_M = 0.0  # 측면 열림이 있을 때 진입을 허용하는 전방 거리. 0이면 공통값.
C2_EXIT_FRONT_M = 0.0  # 탈출에 필요한 전방 거리. 0이면 공통값.
C2_OUTER_REF_M = 0.0  # 바깥 벽 목표 거리. 0이면 공통값.
C3_STEER_FRACTION = 0.0  # 코너 기본 조향 비율. 0이면 공통값.
C3_PWM = 0.0  # 코너 출력 상한. 0이면 공통값.
C3_FRONT_M = 0.0  # 측면 열림이 있을 때 진입을 허용하는 전방 거리. 0이면 공통값.
C3_EXIT_FRONT_M = 0.0  # 탈출에 필요한 전방 거리. 0이면 공통값.
C3_OUTER_REF_M = 0.0  # 바깥 벽 목표 거리. 0이면 공통값.
C4_PWM = 0.0  # 코너 출력 상한. 0이면 공통값.
C4_FRONT_M = 0.0  # 측면 열림이 있을 때 진입을 허용하는 전방 거리. 0이면 공통값.
C4_EXIT_FRONT_M = 0.0  # 탈출에 필요한 전방 거리. 0이면 공통값.
C4_OUTER_REF_M = 0.0  # 바깥 벽 목표 거리. 0이면 공통값.
C5_PWM = 0.0  # 코너 출력 상한. 0이면 공통값.
C5_FRONT_M = 0.0  # 측면 열림이 있을 때 진입을 허용하는 전방 거리. 0이면 공통값.
C5_EXIT_FRONT_M = 0.0  # 탈출에 필요한 전방 거리. 0이면 공통값.
C5_OUTER_REF_M = 0.0  # 바깥 벽 목표 거리. 0이면 공통값.
C6_STEER_FRACTION = 0.0  # 코너 기본 조향 비율. 0이면 공통값.
C6_PWM = 0.0  # 코너 출력 상한. 0이면 공통값.
C6_FRONT_M = 0.0  # 측면 열림이 있을 때 진입을 허용하는 전방 거리. 0이면 공통값.
C6_EXIT_FRONT_M = 0.0  # 탈출에 필요한 전방 거리. 0이면 공통값.
C6_OUTER_REF_M = 0.0  # 바깥 벽 목표 거리. 0이면 공통값.

COURSE_DIRECTIONS = (1, 1, 1, 1, -1, 1)


TUNING_HELP = {
    "C1_STEER_FRACTION": "코너 기본 조향 비율. 0이면 공통값.",
    "C1_PWM": "코너 출력 상한. 0이면 공통값.",
    "C1_FRONT_M": "측면 열림이 있을 때 진입을 허용하는 전방 거리. 0이면 공통값.",
    "C1_EXIT_FRONT_M": "탈출에 필요한 전방 거리. 0이면 공통값.",
    "C1_OUTER_REF_M": "바깥 벽 목표 거리. 0이면 공통값.",
    "C2_STEER_FRACTION": "코너 기본 조향 비율. 0이면 공통값.",
    "C2_PWM": "코너 출력 상한. 0이면 공통값.",
    "C2_FRONT_M": "측면 열림이 있을 때 진입을 허용하는 전방 거리. 0이면 공통값.",
    "C2_EXIT_FRONT_M": "탈출에 필요한 전방 거리. 0이면 공통값.",
    "C2_OUTER_REF_M": "바깥 벽 목표 거리. 0이면 공통값.",
    "C3_STEER_FRACTION": "코너 기본 조향 비율. 0이면 공통값.",
    "C3_PWM": "코너 출력 상한. 0이면 공통값.",
    "C3_FRONT_M": "측면 열림이 있을 때 진입을 허용하는 전방 거리. 0이면 공통값.",
    "C3_EXIT_FRONT_M": "탈출에 필요한 전방 거리. 0이면 공통값.",
    "C3_OUTER_REF_M": "바깥 벽 목표 거리. 0이면 공통값.",
    "C4_PWM": "코너 출력 상한. 0이면 공통값.",
    "C4_FRONT_M": "측면 열림이 있을 때 진입을 허용하는 전방 거리. 0이면 공통값.",
    "C4_EXIT_FRONT_M": "탈출에 필요한 전방 거리. 0이면 공통값.",
    "C4_OUTER_REF_M": "바깥 벽 목표 거리. 0이면 공통값.",
    "C5_PWM": "코너 출력 상한. 0이면 공통값.",
    "C5_FRONT_M": "측면 열림이 있을 때 진입을 허용하는 전방 거리. 0이면 공통값.",
    "C5_EXIT_FRONT_M": "탈출에 필요한 전방 거리. 0이면 공통값.",
    "C5_OUTER_REF_M": "바깥 벽 목표 거리. 0이면 공통값.",
    "C6_STEER_FRACTION": "코너 기본 조향 비율. 0이면 공통값.",
    "C6_PWM": "코너 출력 상한. 0이면 공통값.",
    "C6_FRONT_M": "측면 열림이 있을 때 진입을 허용하는 전방 거리. 0이면 공통값.",
    "C6_EXIT_FRONT_M": "탈출에 필요한 전방 거리. 0이면 공통값.",
    "C6_OUTER_REF_M": "바깥 벽 목표 거리. 0이면 공통값.",
    "COURSE_REARM_S": "늘리면 같은 방향의 회전을 연속으로 세기 어려워짐",
    "COURSE_MEMORY_ENABLED": "0은 공통 코너 제어, 1은 C1~C6 순서와 S자 설정 사용",
    "C4_STEER_FRACTION": "올리면 S자 전반의 좌조향이 강해짐",
    "C5_STEER_FRACTION": "올리면 S자 후반의 우조향이 강해짐",
    "S_PWM": "올리면 S자 전환 구간에서 모터 출력이 커짐",
    "S_FRONT_M": "늘리면 전방이 더 멀 때에도 C5 접근을 판단함",
    "S_OUTER_MAX_M": "늘리면 더 멀리 읽힌 왼쪽 벽도 우회전 근거가 됨",
    "S_OUTER_CLOSING_MPS": "늘리면 왼쪽 벽 접근이 더 빠를 때만 미리 우조향함",
    "S_EXIT_STEER_FRACTION": "낮추면 S자 우회전 출구에서 조향을 더 빨리 풂",
    "S_RIGHT_OPEN_M": "늘리면 오른쪽 열림의 거리 기준이 높아짐",
    "LAUNCH_S": "늘리면 출발 직진이 길어짐",
    "LAUNCH_PWM": "올리면 출발이 강해짐",
    "NORMAL_PWM": "올리면 기본 주행이 빨라짐",
    "NEAR_WALL_PWM": "올리면 벽 근처에서 덜 감속함",
    "STRAIGHT_PWM": "올리면 정렬된 직선의 출력이 커짐",
    "WALL_KP": "올리면 횡오차를 더 강하게 바로 보정함",
    "WALL_KI": "올리면 지속된 편향을 더 빨리 보정함",
    "WALL_KD": "올리면 오차 변화에 더 민감해짐",
    "WALL_I_LIMIT_RAD": "올리면 누적 보정이 더 크게 남을 수 있음",
    "MAX_INTEGRAL_DT_S": "늘리면 더 긴 제어 공백 뒤에도 적분을 유지함",
    "WALL_D_FILTER_S": "늘리면 D항이 더 부드럽고 늦게 반응함",
    "STEER_RATE_RAD_S": "올리면 바퀴가 목표각으로 더 빠르게 움직임",
    "SIDE_NEAR_M": "늘리면 측면 회피와 감속이 일찍 시작됨",
    "SIDE_AVOID_STEER_FRACTION": "올리면 가까운 벽에서 더 강하게 멀어짐",
    "FRONT_SLOW_M": "늘리면 전방 감속을 더 일찍 시작함",
    "FRONT_STOP_M": "늘리면 앞벽에서 더 멀리 정지함",
    "I_FRONT_MIN_M": "늘리면 I항이 누적되는 전방 거리 조건이 엄격해짐",
    "STRAIGHT_FRONT_MIN_M": "늘리면 직선 부스트에 더 긴 전방 여유가 필요함",
    "STRAIGHT_OFFSET_MAX_M": "늘리면 중앙에서 더 치우쳐도 부스트가 켜질 수 있음",
    "STRAIGHT_STEER_MAX_RAD": "늘리면 더 크게 꺾은 상태에서도 부스트가 켜질 수 있음",
    "STRAIGHT_CONFIRM_SAMPLES": "늘리면 직선 부스트 확인이 늦어짐",
    "CORNER_ENABLED": "0이면 기존 PID, 1이면 코너 기본 조향을 사용함",
    "CORNER_FRONT_M": "늘리면 측면 열림이 있을 때 더 일찍 코너로 인정함",
    "CORNER_OPEN_GAP_M": "늘리면 안쪽과 바깥쪽 측정값의 차이가 더 커야 함",
    "CORNER_OUTER_MAX_M": "늘리면 멀리 읽힌 바깥 벽도 코너 근거로 사용함",
    "CORNER_STEER_FRACTION": "올리면 코너 기본 조향각이 더 커짐",
    "CORNER_OUTER_REF_M": "늘리면 바깥 벽에서 더 떨어지는 방향으로 보정함",
    "CORNER_OUTER_KP": "올리면 코너에서 바깥 벽 거리 보정이 강해짐",
    "CORNER_PWM": "올리면 코너 모터 출력 목표가 커짐",
    "CORNER_EXIT_FRONT_M": "늘리면 회전을 풀기 전에 더 긴 전방 여유가 필요함",
    "CORNER_EXIT_BALANCE_M": "늘리면 좌우 벽이 덜 균형적이어도 탈출을 인정함",
    "CORNER_CONFIRM_SAMPLES": "늘리면 코너 진입·탈출이 늦지만 단발 튐에 덜 민감함",
    "CORNER_HOLD_S": "늘리면 탈출 판정 전 회전 유지 시간이 길어짐"
}

def corner_value(index, suffix, common):
    return globals()[f"C{index + 1}_{suffix}"] or common



def sprint_params():
    if not (0 <= NEAR_WALL_PWM <= NORMAL_PWM <= STRAIGHT_PWM <= 1
            and 0 < LAUNCH_PWM <= 1 and 0 < LAUNCH_S
            and 0 <= WALL_KP and 0 <= WALL_KI and 0 <= WALL_KD
            and 0 <= WALL_I_LIMIT_RAD and 0 < MAX_INTEGRAL_DT_S
            and 0 < FRONT_STOP_M < FRONT_SLOW_M <= STRAIGHT_FRONT_MIN_M
            and FRONT_STOP_M < I_FRONT_MIN_M
            and 0 < STRAIGHT_OFFSET_MAX_M and 0 < STRAIGHT_STEER_MAX_RAD
            and STRAIGHT_CONFIRM_SAMPLES >= 1):
        raise ValueError("Check PWM, PID gains and distance settings in sprint_wall_pd.py")
    if not (CORNER_ENABLED in (0, 1) and FRONT_STOP_M < CORNER_FRONT_M
            and 0 < CORNER_OPEN_GAP_M and SIDE_NEAR_M < CORNER_OUTER_MAX_M
            and 0 <= CORNER_STEER_FRACTION <= 1
            and SIDE_NEAR_M < CORNER_OUTER_REF_M <= CORNER_OUTER_MAX_M
            and 0 <= CORNER_OUTER_KP and 0 < CORNER_PWM <= NORMAL_PWM
            and FRONT_STOP_M < CORNER_EXIT_FRONT_M
            and 0 < CORNER_EXIT_BALANCE_M and CORNER_CONFIRM_SAMPLES >= 1
            and CORNER_HOLD_S >= 0):
        raise ValueError("Check the corner settings in sprint_wall_pd.py")
    if not (COURSE_MEMORY_ENABLED in (0, 1) and 0 < S_PWM <= NORMAL_PWM
            and 0 < C4_STEER_FRACTION <= 1 and 0 < C5_STEER_FRACTION <= 1
            and FRONT_STOP_M < S_FRONT_M and SIDE_NEAR_M < S_OUTER_MAX_M
            and S_OUTER_CLOSING_MPS > 0 and S_RIGHT_OPEN_M > S_OUTER_MAX_M
            and 0 < S_EXIT_STEER_FRACTION <= C5_STEER_FRACTION and COURSE_REARM_S >= 0):
        raise ValueError("Check the S-bend settings in sprint_wall_pd.py")
    for index in range(len(COURSE_DIRECTIONS)):
        if not (0 < corner_value(index, "STEER_FRACTION", CORNER_STEER_FRACTION) <= 1
                and 0 < corner_value(index, "PWM", CORNER_PWM) <= NORMAL_PWM
                and FRONT_STOP_M < corner_value(index, "FRONT_M", CORNER_FRONT_M)
                and FRONT_STOP_M < corner_value(index, "EXIT_FRONT_M", CORNER_EXIT_FRONT_M)
                and SIDE_NEAR_M < corner_value(index, "OUTER_REF_M", CORNER_OUTER_REF_M) <= CORNER_OUTER_MAX_M):
            raise ValueError(f"Invalid C{index + 1} override in sprint_wall_pd.py")
    base = FusionParams()
    return replace(
        base,
        steering=replace(base.steering, k_center=WALL_KP, k_center_d=WALL_KD,
                         rate_filter_s=WALL_D_FILTER_S, max_rate_rad_s=STEER_RATE_RAD_S),
        corner=replace(base.corner, side_near_m=SIDE_NEAR_M,
                       side_near_steer_frac=SIDE_AVOID_STEER_FRACTION),
        speed=replace(base.speed, front_slow_m=FRONT_SLOW_M, front_stop_m=FRONT_STOP_M),
    )


class SprintWallPD(FusionController):
    def reset(self):
        super().reset()
        self.launch_at = None
        self.launched = False
        self.wall_i_rad = 0.0
        self._last_wall_time = None
        self._straight_stamps = None
        self._straight_count = 0
        self._boost_active = False
        self._corner_evidence = 0
        self._corner_stamps = None
        self._corner_count = 0
        self._corner_pair_at = None
        self.corner_index = 0
        self.laps = 0
        self._last_exit_dir = 0
        self._last_exit_at = None
        self._left_history = None
        self._left_rate = 0.0

    def _confirm_corner(self, evidence, stamps):
        if not evidence or evidence != self._corner_evidence:
            self._corner_evidence, self._corner_stamps, self._corner_count = evidence, None, 0
        if evidence and (self._corner_stamps is None or all(
                a > b for a, b in zip(stamps, self._corner_stamps))):
            self._corner_stamps = stamps
            self._corner_count += 1
        return self._corner_count >= CORNER_CONFIRM_SAMPLES

    def _corner_value(self, suffix, common):
        return corner_value(self.corner_index, suffix, common) if COURSE_MEMORY_ENABLED else common

    def _corner_steer(self, now, front, left, right, opening):
        if not CORNER_ENABLED:
            return None
        left_sample = self._corner_samples.left
        old = self._left_history
        if left is None:
            self._left_history, self._left_rate = None, 0.0
        elif old is None or left_sample.captured_at_s > old[0]:
            dt = left_sample.captured_at_s - old[0] if old else 0.0
            self._left_rate = (left - old[1]) / dt if .025 <= dt <= .25 else 0.0
            self._left_history = (left_sample.captured_at_s, left)

        pair = opening == 0 and left is not None and right is not None
        if pair and abs(left - right) <= CORNER_EXIT_BALANCE_M:
            self._corner_pair_at = now
        stamps = (self._corner_samples.left.captured_at_s, self._corner_samples.right.captured_at_s)
        if left is None and right is None:
            self._turn_dir = 0
            self._confirm_corner(0, stamps)
            return None
        # A real right opening can hand off directly from C4 to C5.
        # After C4 exit, approaching the left outer wall can prepare the
        # right turn before the right ray has a view of the new corridor.
        s_ready = (COURSE_MEMORY_ENABLED and self.corner_index in (2, 3, 4)
                   and front is not None and self.p.speed.front_stop_m < front
                   and left is not None and SIDE_NEAR_M < left <= S_OUTER_MAX_M)
        right_open = (s_ready and right is not None and right >= S_RIGHT_OPEN_M
                      and (self.corner_index != 2 or front <= S_FRONT_M))
        right_approach = (s_ready and self.corner_index == 4 and not self._turn_dir
                          and front <= S_FRONT_M and self._left_rate < -S_OUTER_CLOSING_MPS
                          and right is not None)
        if ((right_open and (not self._turn_dir or (self._turn_dir == 1
                                                   and now - self._turn_started >= CORNER_HOLD_S)))
                or right_approach):
            self.corner_index = 4
            self._turn_dir, self._turn_started = -1, now
            self._confirm_corner(0, stamps)

        exit_ready = False
        if self._turn_dir:
            exit_ready = (pair and abs(left - right) <= CORNER_EXIT_BALANCE_M
                          and front is not None and front >= self._corner_value("EXIT_FRONT_M", CORNER_EXIT_FRONT_M)
                          and now - self._turn_started >= CORNER_HOLD_S)
            if self._confirm_corner(2 if exit_ready else 0, stamps):
                if COURSE_MEMORY_ENABLED and self._turn_dir == COURSE_DIRECTIONS[self.corner_index]:
                    self._last_exit_dir, self._last_exit_at = self._turn_dir, now
                    self.corner_index = (self.corner_index + 1) % len(COURSE_DIRECTIONS)
                    self.laps += int(self.corner_index == 0)
                self._turn_dir = 0
                self._confirm_corner(0, stamps)
                return None
        else:
            direction = 0
            if front is not None and self.p.speed.front_stop_m < front <= self._corner_value("FRONT_M", CORNER_FRONT_M):
                for sign, inner, outer, sample in (
                    (1, left, right, self._corner_samples.left),
                    (-1, right, left, self._corner_samples.right),
                ):
                    if COURSE_MEMORY_ENABLED and (
                            (self.corner_index == 4 and sign == 1)
                            or (sign == self._last_exit_dir and self._last_exit_at is not None
                                and now - self._last_exit_at < COURSE_REARM_S)):
                        continue
                    if outer is None or not SIDE_NEAR_M < outer <= CORNER_OUTER_MAX_M:
                        continue
                    missing_open = (sample.status == RangeStatus.TIMEOUT
                                    and 0 <= now - sample.captured_at_s <= self.p.ultrasonic.max_age_s
                                    and self._corner_pair_at is not None
                                    and now - self._corner_pair_at <= 0.35)
                    if (inner is not None and inner - outer >= CORNER_OPEN_GAP_M) or missing_open:
                        direction = sign
                        break
            if not self._confirm_corner(direction, stamps):
                return None
            if COURSE_MEMORY_ENABLED and direction == -1:
                self.corner_index = 4
            self._turn_dir, self._turn_started = direction, now
            self._confirm_corner(0, stamps)

        limit = self.p.vehicle.max_steering_rad
        outer = right if self._turn_dir > 0 else left
        correction = CORNER_OUTER_KP * (self._corner_value("OUTER_REF_M", CORNER_OUTER_REF_M) - outer) if outer is not None else 0.0
        fraction = self._corner_value("STEER_FRACTION", CORNER_STEER_FRACTION)
        if COURSE_MEMORY_ENABLED and self.corner_index == 4 and exit_ready:
            fraction = min(fraction, S_EXIT_STEER_FRACTION)
        return self._turn_dir * max(0.0, min(limit, fraction * limit + correction))

    def _ultrasonic_only_steer(self, now_s, front, left, right, offset, opening, us_steer):
        corner_steer = self._corner_steer(now_s, front, left, right, opening)
        if corner_steer is not None:
            self.wall_i_rad = 0.0
            self._last_wall_time = None
            return corner_steer
        near_m = self.p.corner.side_near_m
        straight = (opening == 0 and left is not None and right is not None
                    and min(left, right) > near_m and front is not None
                    and front > I_FRONT_MIN_M
                    and offset is not None and us_steer is not None)
        if not straight:
            self.wall_i_rad = 0.0
            self._last_wall_time = None
            return us_steer

        if self._last_wall_time is not None:
            dt = now_s - self._last_wall_time
            if 0 < dt <= MAX_INTEGRAL_DT_S:
                limit = min(WALL_I_LIMIT_RAD, self.p.vehicle.max_steering_rad)
                candidate = max(-limit, min(limit, self.wall_i_rad + WALL_KI * offset * dt))
                current = us_steer + self.wall_i_rad
                updated = us_steer + candidate
                if abs(updated) <= self.p.vehicle.max_steering_rad or abs(updated) < abs(current):
                    self.wall_i_rad = candidate
            elif dt > MAX_INTEGRAL_DT_S:
                self.wall_i_rad = 0.0
        self._last_wall_time = now_s
        return us_steer + self.wall_i_rad

    def _target_pwm(self, sensors, track, dbg, front, steer):
        target = super()._target_pwm(sensors, track, dbg, front, steer)
        near_wall = any(self._range_ok(sample, self._prev_now)
                        and sample.distance_m <= self.p.corner.side_near_m
                        for sample in (sensors.left, sensors.right))
        limited = near_wall or front is None or front < self.p.speed.front_slow_m
        in_s = (CORNER_ENABLED and COURSE_MEMORY_ENABLED and
                (self.corner_index == 4 or (self.corner_index == 3 and self._turn_dir)))
        if target is not None:
            target = NEAR_WALL_PWM if limited else NORMAL_PWM
            if in_s:
                target = min(target, S_PWM)
            if self._turn_dir:
                target = min(target, self._corner_value("PWM", CORNER_PWM))
            if limited or self._turn_dir or in_s:
                self._pwm = min(self._pwm, target)
        aligned = (target is not None and dbg.left_ok and dbg.right_ok
                   and not self._turn_dir and not in_s and not dbg.opening_side and not dbg.near_wall
                   and dbg.offset_m is not None and abs(dbg.offset_m) <= STRAIGHT_OFFSET_MAX_M
                   and front is not None and front >= STRAIGHT_FRONT_MIN_M
                   and abs(steer) <= STRAIGHT_STEER_MAX_RAD
                   and abs(self._steer) <= STRAIGHT_STEER_MAX_RAD)
        if not aligned:
            self._straight_stamps = None
            self._straight_count = 0
            if self._boost_active and target is not None:
                self._pwm = min(self._pwm, target)
            self._boost_active = False
            return target

        stamps = tuple(sample.captured_at_s for sample in
                       (sensors.left, sensors.front, sensors.right))
        if self._straight_stamps is None or all(
                new > old for new, old in zip(stamps, self._straight_stamps)):
            self._straight_stamps = stamps
            self._straight_count += 1
        self._boost_active = self._straight_count >= STRAIGHT_CONFIRM_SAMPLES
        return STRAIGHT_PWM if self._boost_active else target

    def step(self, sensors, track, now_s):
        if self.launch_at is None:
            self.launch_at = now_s
        if not self.launched:
            if now_s - self.launch_at < LAUNCH_S:
                self.debug = StepDebug(mode="LAUNCH", target_pwm=LAUNCH_PWM)
                return ControlCommand(LAUNCH_PWM, 0.0)
            self.launched = True
            self._pwm = NORMAL_PWM
        self._corner_samples = sensors
        command = super().step(sensors, TrackState(now_s), now_s)
        if self._boost_active:
            self.debug.mode += "+STRAIGHT_BOOST"
        if CORNER_ENABLED and COURSE_MEMORY_ENABLED:
            self.debug.mode += f"|L{self.laps + 1}:C{self.corner_index + 1}"
        return command


def main():
    from racing.fusion.run_course import main as run
    run(["--no-camera", "--record-every", "0", *sys.argv[1:]],
        fusion=sprint_params(), hw=replace(HardwareParams(), max_duty=100.0),
        controller_factory=SprintWallPD)


if __name__ == "__main__":
    main()
