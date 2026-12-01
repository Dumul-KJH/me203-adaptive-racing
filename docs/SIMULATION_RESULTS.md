# A2 시뮬레이션 관찰 결과와 개선 후보

가상 환경 13개 × 기존 A2 정책 3개 × seeds 7/19/41 = 117회. 실제 차량 결과가 아니다. A2 안전 조건과 fixture 파라미터는 변경하지 않았다.

| 방식 | 완주 | 충돌 주행 | 정지 명령 진입 | 재출발 |
|---|---:|---:|---:|---:|
| wall | 6/39 | 3 | 73 | 37 |
| pure_pursuit | 27/39 | 3 | 79 | 63 |
| pure_pursuit_fallback | 27/39 | 3 | 55 | 40 |

## 시나리오별 결과

| 시나리오 | PD 완주 | PP 완주 | PP+Fallback 완주 | 핵심 관찰 |
|---|---:|---:|---:|---|
| straight | 3/3 | 3/3 | 3/3 | PD 20.85s, PP 계열 8.65s. A2의 속도 정책도 다르므로 조향 성능만의 비교가 아님. |
| left_turn | 0/3 | 3/3 | 3/3 | PD는 카메라 코너 증거에 정지, PP 계열 7.15s 완주. |
| right_turn | 0/3 | 3/3 | 3/3 | 좌회전과 대칭 결과. |
| consecutive_corners | 0/3 | 3/3 | 3/3 | PD 정지, PP 계열 8.80s 완주. |
| closed_loop | 0/3 | 3/3 | 3/3 | PD 첫 코너에서 정지. PP 계열 한 바퀴 18.40s, 무충돌. |
| long_front_timeout | 0/3 | 0/3 | 0/3 | 최대 ray 거리 3m, 긴 직선 20m. 모두 front_unavailable로 정지. |
| side_failures | 0/3 | 3/3 | 3/3 | 좌 TIMEOUT/우 MISSING 주입. PP 계열 정지·재출발 후 11.25s 완주. |
| sharp_corner | 0/3 | 0/3 | 0/3 | 카메라 전체 경로의 x 단조성 검사에서 거부. 모두 미완주. |
| normal_corner_observation | 0/3 | 0/3 | 0/3 | 코너 직전에서 시작. 센서 실패 없이 wall error 1m vs camera near y=0, 모두 disagreement 정지. |
| camera_restarts | 3/3 | 3/3 | 3/3 | PP는 seed당 3번 정지/재출발. Fallback은 정지 없이 저속 PD로 전환. |
| initial_pose_error | 0/3 | 3/3 | 3/3 | 횡 0.12m, yaw 0.15rad. PP 계열 7.30s 완주, PD는 코너에서 정지. |
| delay_noise_drop | 0/3 | 3/3 | 3/3 | PP 7.40/9.50/7.45s, Fallback 7.35/8.40/7.35s. 두 방식 모두 잦은 명령 정지/복귀. |
| weak_deceleration | 0/3 | 0/3 | 0/3 | 가상 감속 0.03m/s². 모든 방식/seed에서 정지 명령 뒤 관성 이동으로 끝벽 충돌. |

## 실패 원인과 별도 개선 후보 — 이번 구현에는 적용하지 않음

1. **긴 직선의 정면 TIMEOUT:** 물리적으로 벽이 범위 밖이어도 RangeStatus는 TIMEOUT이므로 A2가 빈 공간으로 간주하지 않는다. 단순히 TIMEOUT을 무한 거리로 바꾸는 수정은 부적절하다. 실제 센서의 범위 밖/오류 구별 가능성을 실측하고, 대체 전방 안전 증거와 속도·제동 여유를 검증한 후 계약/정책을 논의해야 한다.
2. **코너 측면 오류:** invalid 한 채널이 모든 모드를 정지시킨다. 오류 시간창이 끝나면 재출발한다. 오류를 무시하기보다 장착/주기/간섭을 먼저 측정하고, 재개 조건과 독립적인 경계 증거의 충분성을 검토해야 한다.
3. **급코너 경로 거부:** 로그 진단은 `non-forward path: unsupported sharp turn`이다. 카메라가 본 먼 코너까지 검사하는 A2가 전체 centerline의 x 증가를 요구한다. 유효한 가까운 경로 prefix와 lookahead를 분리해 검사하는 개선 후보가 있으나, 이번에는 제어기를 수정하거나 카메라 입력을 의도적으로 잘라 통과시키지 않았다.
4. **정상 관측 불일치:** 90° 코너 직전의 noise-free 진단에서 좌 ray=2.32m, 우=0.32m이다. 각 ray는 실제 가상 벽까지의 정상 거리지만 평행벽 가정을 적용한 횡오차는 1m, 카메라 첫 점의 y는 0이다. 따라서 A2가 disagreement로 정지한다. 근거리/동일 단면/벽방향 가정의 성립을 먼저 판단하는 후보가 필요하다. disagreement 임계값을 임의 확대하지 않았다. 이 진단은 동일 트랙의 급코너 경로 거부보다 뒤쪽에서 시작해 불일치 조건을 독립 노출한다.
5. **명령 chatter:** delay/noise/drop 시험에서 PP는 seeds별 15/24/10회 정지 진입, fallback은 10/16/8회다. 일부 짧은 정지 명령은 차량이 실제 멈추기 전에 해제된다. 센서 timestamp 정합, 재개 hysteresis/최소 유효 관측 기간, 제어 상태 전환 기준을 후속 검토할 수 있지만 safety 완화나 시간 기반 주행 재생으로 해결하지 않는다.
6. **정지 명령 후 충돌:** weak_deceleration은 의도적으로 비관적인 가상 감속 조건이다. PD 23.50s, PP 계열 약 9.63s에 첫 충돌이 났다. 모두 마지막 명령 PWM=0인데 모형 속도는 양수다. 내일 실제 coast/brake 정지거리·지연을 측정하고 안전거리·속도 상한 및 adapter stop 의미를 검토해야 한다. 이 시험은 실제 모터 감속이 0.03m/s²라는 주장이 아니다.

## 해석과 재현

- 정지한 차량은 무충돌일 수 있으므로 충돌 수만으로 우수하다고 평가하지 않는다. 전체 117회 중 9회 충돌은 모두 weak_deceleration이다.
- 노이즈 없는 기본 시나리오의 seed 결과는 동일하다. 실제 환경의 성공 확률이나 통계적 신뢰도를 의미하지 않는다.
- A2 wall 모드도 카메라의 코너 증거를 참고하는 기존 안전 정책을 그대로 쓴다. 카메라를 제거한 순수 PD 대조 실험으로 해석하지 않는다.
- 3 seed 모두 동일한 A2 fixture를 사용했다. plant 조건은 시나리오별로 명시되며 같은 시나리오 내 세 방식에는 동일하게 적용한다.
- 로컬 Python 3.13.1에서 60개 unittest 통과. 실제 차량/영상 replay 검증은 미실행. CI 결과는 Draft PR에서 확인한다.
- 실행: `python3 -m racing.simulation --output logs/simulation --seeds 7 19 41`. 결과 `index.html`, `REPORT.md`, `summary.json`과 run별 CSV/config/events를 함께 검토한다. 원본 가상 로그는 git에 넣지 않는다.
- A2 Issue #2는 미완료, PR #11과 이번 시뮬레이터 PR은 Draft다. main 병합이나 실차 검증 완료를 수행하지 않는다.
