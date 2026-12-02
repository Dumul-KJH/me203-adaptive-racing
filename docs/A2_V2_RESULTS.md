# A2-V1 / V2 동일 조건 비교

## 최종 V2 (`6001013`, escalation hysteresis)

동일 suite/controller JSON hash, seed 7·19·41, 13 scenario × 3 mode = 117회. V1은 simulator 기준 `e103eae`에서 재실행했다. 기존 기록과 수치가 같은 것도 확인했다. V2 초안은 `b697f82`다.

| 방식 | 완주 V1 / 초안 / 최종 | 충돌 | 정지 V1 / 초안 / 최종 | 재출발 V1 / 초안 / 최종 | 공통 성공 평균시간(s) V1 / 초안 / 최종 |
|---|---:|---:|---:|---:|---:|
| wall | 6 / 20 / 20 | 3 / 3 / 3 | 73 / 96 / 84 | 37 / 73 / 62 | 20.850 / 20.850 / 20.850 (6 run) |
| pure_pursuit | 27 / 27 / 27 | 3 / 3 / 3 | 79 / 87 / 81 | 63 / 72 / 64 | 9.702 / 10.187 / 9.980 (27 run) |
| pure_pursuit_fallback | 27 / 27 / 27 | 3 / 3 / 3 | 55 / 76 / 67 | 40 / 60 / 50 | 9.600 / 10.061 / 9.900 (27 run) |

- 완주 상실과 충돌 증가는 V1 대비 0건, 초안 대비 0건이다.
- PP 정지 진입 원인(V1 / 초안 / 최종):
  - side_timestamp_skew 28 / 33 / 28
  - 카메라 상실 33 / 38 / 38. 직선 `camera_path_unavailable`과 코너 `corner_camera_unavailable`을 합한 값이다.
- delay_noise_drop의 PP 정지 합계는 49 / 54 / 48로 V1 이하가 됐다.
- fallback의 증가분은 `corner_camera_unavailable` 19회(초안 23회)다. V1은 코너에서 카메라를 잃으면 평행벽 가정이 깨진 wall PD로 계속 주행했다. V2는 이 경우 의도적으로 정지한다. 이 정지를 제외하면 fallback 정지는 55 → 48이다. 정지 조건을 완화해 줄이지 않았다.
- 초안에서 생긴 side_failures(+0.4s)·camera_restarts(+0.5s) 주행시간 증가와 side_failures의 최소 벽거리 악화(0.168→0.162m)는 최종에서 V1과 같아졌다.
- **남은 악화:** delay_noise_drop의 PP/fallback 6개 run은 V1보다 느리고 최소 벽거리도 작다.
  - PP seed7: 7.40 / 12.10 / 9.70s, 0.236 / 0.214 / 0.198m
  - PP seed19: 9.50 / 13.55 / 13.05s, 0.212 / 0.159 / 0.188m
  - PP seed41: 7.45 / 9.10 / 9.10s, 0.247 / 0.201 / 0.204m
  - fallback도 같은 경향이다.
  - seed7은 초안보다 2.4s 빠르지만 최소 벽거리는 0.016m 작다. 정지/재출발 동안의 속도 변화로 경로가 달라진 결과다.
- 이 수치는 가상 fault 모델 결과다. 실제 fault 분포에서 같은 효과가 난다는 주장이 아니다.

추가 9회 실패 스트레스 시험(seed 7, 정지/재출발, V1 / 초안 / 최종):
- corner_camera_loss: 1/0 / 2/1 / 2/1
- intermittent_front_fault wall: 4/4 / 1/1 / 2/2
- intermittent_front_fault PP·fallback: 4/4 / 1/1 / 1/1
- insufficient_camera_path: 1/0 / 1/0 / 1/0

모든 run은 8s 제한 안에 미완주다.

## V2 초안 (`b697f82`, 모든 fault에 0.1s/2샘플) — 기록 보존

| 방식 | 완주 V1→V2 | 충돌 V1→V2 | 정지 V1→V2 | 재출발 V1→V2 |
|---|---:|---:|---:|---:|
| wall | 6 → 20 | 3 → 3 | 73 → 96 | 37 → 73 |
| pure_pursuit | 27 → 27 | 3 → 3 | 79 → 87 | 63 → 72 |
| pure_pursuit_fallback | 27 → 27 | 3 → 3 | 55 → 76 | 40 → 60 |

완주 상실/충돌 증가 run: 0. 시간·최소 벽거리·사유별 모든 쌍은 comparison.csv/json에 기록한다.
완주 유지가 주행시간 또는 여유거리의 무악화를 뜻하지 않는다. 모든 값은 가상 모델 결과다.

## 실제 변경 및 남은 문제

wall은 V2에서 코너 카메라 보조를 사용하는 hybrid 정책이다. 이 의미 변화가 완주 증가에 포함된다. PP 완주율은 개선되지 않았다. 안전거리/PWM 제한/초음파 오류 정지 조건을 완화하지 않았다.

기존 성공 run만 쌍으로 비교한 평균 경과시간: wall 20.850→20.850s, PP 9.702→10.187s, fallback 9.600→10.061s. 따라서 완주/충돌 회귀 0이 모든 지표의 무악화라는 뜻은 아니다. 전체 최소 벽거리는 기존/신규 모두 충돌 run 때문에 0이며 run별 비교가 필요하다.

- 긴 직선 TIMEOUT: 모든 방식 미완주 유지. 정면 오류를 빈 공간으로 바꾸지 않았다.
- 급커브/정상 코너: 경로 prefix 거부와 잘못된 횡오차 비교를 개선했어도 이후 안전 gate/카메라 상실로 미완주가 남는다. 원인을 삭제하거나 timeout horizon을 늘리지 않았다.
- weak_deceleration: 세 방식 각각 3회 충돌 유지. 실제 제동값 없이 해결됐다고 주장하지 않는다.
- delay_noise_drop: 기존 PP/fallback 성공 유지. 그러나 재출발 대기와 코너 카메라 상실 정지가 총 주행시간·fault 노출을 늘려 정지 총횟수도 증가했다. 추가 최적화가 필요하다.

## 추가 9회 실패 스트레스 시험

모두 seed 7, 3개 시나리오 × 3개 모드, 각 8s 관측이다. 기존 117회와 별도 집계한다.

- corner_camera_loss: 모든 모드 8s 제한 미완주. 코너 카메라를 잃으면 즉시 정지하며 안전하지 않은 wall fallback을 금지한다. 다시 유효해진 후에도 camera unavailable이 재발하는 실패를 기록했다.
- intermittent_front_fault: 짧은 전방 fault 4개를 각 모드에서 1회 정지/1회 재출발로 묶었다. 별도 단위 테스트도 중간 짧은 정상 구간에서 주행 출력이 나오지 않음을 확인한다. 8s 안에는 완주하지 못했다.
- insufficient_camera_path: 모든 모드 정지, 재출발 없음. 부족한 경로를 외삽하지 않는다.

## 검증과 근거

초안 시점 69개, 최종 72개 unit test 통과. 최종에서 바뀐 기존 기대값은 hysteresis 테스트 3개다. 직전 재출발을 만든 뒤 escalated 경로를 검사하도록 바꿨다. 반복 샘플 거부, 짧은 정상 구간 무재출발, hold+샘플 동시 요구라는 원래 의도는 유지했다. 기존 기대값 변경은 전체 경로 단조성/코너 camera assist/정상 코너 불일치의 계약 변화에 한정한다. simulator engine, 기존 suite 및 controller fixture, interfaces, B 담당 파일은 e103eae와 동일하다.

초안 실험 소스 커밋은 b697f82, 최종 실험 소스 커밋은 6001013(clean)이며 summary.json에 전체 SHA 및 clean 상태, A2 소스 hash를 기록했다. 결과 문서 추가 커밋은 알고리즘을 바꾸지 않는다. 원본 117회는 기존 출력 폴더에 보존한다. 비교 도구는 동일 input hash/seed/environment/track/초기 pose를 확인한 뒤 실행한다.

내일 필요한 실측과 모델 한계는 A2_V2.md를 따른다. A2-V2는 전체 성능 개선 완료가 아닌 실차 미검증 Draft이다. Issue #2 종료/main 병합/하드웨어 구동 없음.
