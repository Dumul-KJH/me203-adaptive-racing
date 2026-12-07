# D1 초음파 실차 후보 — 아직 완주 미검증

기준: 원격 feat/segment-raceline-shadow HEAD 2aab9d987cc35f2aa7c43edcd7add7fe43669b49.
작업 브랜치 feat/d1-sonar-continuity. 기존 브랜치 및 기본 실행값 보존.

## 판단과 구현

후보 A 선택. 기존 진입/센서 안전/조향 경로를 보존하고 작은 실험을 먼저 전달한다.
독립 후보 B나 PF 재도입은 하지 않았다. 현재 모델에서 V6 구성도 완주하지 못하므로
모델에 맞춰 전면 재설계하거나 안전거리 조건을 삭제할 근거가 없다.

1. `angled_pace._phased_corner`: 전방 .55/.70m, 외벽 예측 .145m, 조향 70% 이상,
   distinct echo 2회, 최근 PWM 등의 조건이 중첩된다. `corner_uncertain`은 코너 식별이
   아니라 여러 불확실 상태의 합계다. 이 이유만으로 안전한 감속/낭비를 분리할 수 없다.
2. `segment_hybrid.limit_hybrid_pace`: 안쪽 가속 150%p/s 뒤에 100%p/s 제한을 다시 적용했다.
   D1 옵션에서 설정한 가속률을 두 계층에 일치시킨다. 정지와 감속은 즉시 적용한다.
3. `_segment_front_approach`: 같은 전방 echo를 재사용할 때 .18s 예측의 기준이 측정 시각에
   고정되어 있었다. D1은 echo age를 더해 다음 측정 전까지 접근 예측을 갱신한다.
   실제 거리 안전 게이트와 0.5초 최근 PWM 상한 이력은 유지한다.
4. 일반 코너 기존 relief .06~.12를 `--arc-relief`로 조절 가능하게 했다.
   외벽 .155m 이상, 전방 .70m 초과, 코너 .20s 경과 조건에서만 적용한다.
   외벽 가까움/긴급 회피/C6 로직은 유지한다. 조향 감소만으로 모든 좌회전 문제를
   해결할 수 없다: S-fast-02/03은 안쪽이 아니라 오른쪽 외벽 정지였다.
5. 기존 직선 recenter 가속과 15mm 오른쪽 목표는 이미 HEAD에 구현되어 있다.
   새로 구현했다고 주장하지 않는다. 50% 하한을 안전 조건 밖에서 강제하지 않는다.

`--d1`은 age 예측 및 가속 제한 일치 옵션이다. `--arc-relief .12`,
`--approach-horizon .18`, `--accel 150`은 기존 수치다. 조향 변화율 6rad/s 및
조향 상한은 보존했다. 진입 타이밍의 새 스위치는 전방 예측 시간이며, 코너 인식
임계값 전체를 바꾸는 스위치가 아니다. 실제 GPIO, 팀원 line/traffic 코드는 수정하지 않았다.

## 트랙·센서·안전 감사

- `measured_track.segments`: C4 왼쪽, C5 오른쪽, C6 일반 왼쪽. S 형상은 폐곡선 조건에서
  추정한 것으로 실측 확정 아님. 원본 도면 자체는 이번 작업에서 열어 확인하지 못했다.
- `_segment_c6`: 지속된 우회전 이후 4초 이내 좌회전을 C6로 추정한다. C5/C6를 S로
  배치한 모델은 아니지만, 실제 코너 번호를 인식하는 것도 아니다. 오인식 가능성 남음.
  C4→C5 복합 구간을 새 상태 머신으로 구현하지 않았다.
- C6 완화 latch는 turn_dir가 0이면 pace의 C6 분기에 들어가지 않는다. 일반 코너와
  별도 처리되지만, 센서 반환/새 코너에서 인식이 정확한지는 추가 실차 확인 필요.
- 순차 측정에서 distinct timestamp가 모두 증가해야 확인 횟수를 올린다. 같은 echo를
  여러 번 세지 않는 것은 필요한 조건이다. 최신 전방 값의 age는 별도로 보정했다.
- nominal_outer_clearance는 가정한 코너 반경/폭 기반 휴리스틱이다. 완전한 동적 swept
  envelope 보증은 아니다. 폐루프는 기존 차체 disk 근사를 재사용한다.
- 원본 config/field_measurements.json은 미완성. Downloads의 current 파일도 full-lock
  측정 누락으로 resolve_m1이 거절했다. PC 검증은 S-fast-05 config.json의 measurements 사용.
  30%=.317m/s는 해당 측정 설정, 80%=1.10 및 100%=1.45는 코드 추정이다.
  corrected_copy는 제동 관측값을 .00037m로 보정하고 원래 값을 출처 문자열에 남긴다.
  고속 제동·미끄럼·조향 동특성은 미검증이다.

## 원본 로그 재계산

각 control 행부터 다음 행까지 시간을 가중한다. 마지막 행 이후 시간은 제외한다.
PWM은 applied_duty가 있으면 그것을 사용한다. 랩/충돌 및 코너 번호 라벨은 없으므로
코너별 평균·불필요한 역조향·완주율을 수치로 꾸미지 않는다.

| 기록 | 기록 구간 s | 평균 PWM % | 50% 미만 % | 로그 종료 |
|---|---:|---:|---:|---|
| S-fast-02 | 14.56 | 44.45 | 71.8 | SIDE_CONTACT_RIGHT |
| S-fast-03 | 3.88 | 39.08 | 80.1 | SIDE_CONTACT_RIGHT |
| S-fast-04 | 27.59 | 37.63 | 84.3 | SIDE_CONTACT_LEFT |
| S-fast-05 | 15.44 | 38.41 | 77.9 | FRONT_CLEARANCE |
| V6 80/50 | 72.75 | 41.43 | 74.4 | ctrl-c |

S-fast-04: corner_uncertain 10.741s, corner_entry_limit 5.212s,
straight_boost 4.788s. S-fast-05 정지 전 left/front timeout, right .1537m.
S-fast-04 마지막 left .0653m, right .2742m, 오른쪽 회피 조향 -.2701rad.
V6의 3랩 완료는 사용자 관찰이며 로그는 ctrl-c 종료만 증명한다.
V6 실행 당시 commit ddafc546... + dirty=true: 해당 커밋만으로 실차 코드를 복원 불가.
Pi의 당시 성공 코드/설정 사본을 SAFE로 보존해야 한다.

## 검증 결과와 한계

- PC fake: --d1 80/60, 1s, 32 step, time_limit 정상 종료. 모터 구동 없음.
- 새 회귀 4개 통과: age 기반 cap, timeout 무추론, 정지/감속 즉시, 파라미터 거부.
- 전체 871개: 실패 2, skip 22. 기존 priority_race의 zero-fit 테스트는 기준 커밋에서도 실패.
  experiment 잠금 테스트는 전체 실행에서 실패했으나 현재/기준 버전 각각 46개 단독 실행은 통과.
  원인은 확정하지 않았으며 전체 성공으로 표시하지 않는다.
- 관련 angled/segment/D1 230개 실행, 실패 없음, 선택적 로그 테스트 1개 생략.
  compileall 및 git diff --check 통과.
- S-fast-05 open-loop: 최신/D1 모두 482행 처리 후 FRONT_CLEARANCE.
  compute 50ms 초과 없음. 원본 applied motion 사용; 개선 궤적/완주를 증명하지 않는다.
- 기존 트랙/레이/차체/속도 모델을 재사용한 폐루프: 32ms 순차 읽기(센서별 96ms),
  8ms 지연, 3mm 노이즈, 조향 제한, 0/5% dropout, 속도 배율 .85/1/1.15.
  신호등/진입은 제외. v6-config는 현재 구현의 V6 설정이지 dirty 실차 코드 복원본이 아니다.

| 구성 | 명목 진행 랩 | 명목 종료 시간 | 3개 조건 완주 |
|---|---:|---:|---:|
| V6 구성 | 1.087 | 38.11s | 0/3 |
| 최신 HEAD 구성 | .415 | 14.02s | 0/3 |
| D1 | 1.082 | 37.31s | 0/3 |

명목 모두 차체 경계 위반. 가장 빠른 실패는 V6 3.17s, 최신 3.04s, D1 3.87s.
D1 30초대/25초/실차 우월성은 입증되지 않았다. 이 결과로 속도 상향을 권장하지 않는다.

## 실차 명령 및 즉시 튜닝

Pi에서 실제 최신 측정 JSON이 config/field_measurements.json에 있다는 전제.
PC의 오래된 기본 JSON을 Pi 측정 파일 위에 덮어쓰지 않는다.

SAFE: **Pi에 보존된 실제 성공 V6 코드 폴더에서** 당시 기록된 명령을 사용한다.
이 브랜치에서 같은 명령을 실행해도 과거 dirty 소스와 동일함이 보장되지 않는다.
V6는 닫힌 트랙의 직선 시작용이며 신호등 진입 연동 검증과는 별개다.

```sh
OPENBLAS_NUM_THREADS=1 python3 -m racing.field.angled_pace \
  --drive --fast --early-turn --straight 80 --corner 50 \
  --accept-estimated --battery 11.9 --seconds 120 --label SAFE-V6
```

FAST: D1 첫 실차 후보(완주 미검증). 배터리/조립/출발 위치를 고정하여 비교한다.

```sh
OPENBLAS_NUM_THREADS=1 python3 -m racing.field.segment_hybrid_trial \
  --mode segment --d1 --drive --entry-cap 50 --straight 80 --corner 60 \
  --arc-relief .12 --approach-horizon .18 --accel 100 \
  --accept-estimated --seconds 120 --label D1-FAST
```

MAX: FAST가 실제 반복 완주한 뒤에만 비교할 실험 후보. 현재 성능 보장 없음.

```sh
OPENBLAS_NUM_THREADS=1 python3 -m racing.field.segment_hybrid_trial \
  --mode segment --d1 --drive --entry-cap 50 --straight 100 --corner 80 \
  --arc-relief .12 --approach-horizon .18 --accel 150 \
  --accept-estimated --seconds 120 --label D1-MAX
```

- 일반 좌회전 안쪽 접근, 외벽 여유 충분: arc-relief .12→.15 하나만 변경.
- 외벽 접근/회전 부족: .12→.09; contact veto를 낮추지 않는다.
- 고속 직선 끝 FRONT_CLEARANCE: approach-horizon .18→.22 먼저 비교.
- 가속 후 반복 감속: accel 150→100; 실패 전 1초 센서/이유를 함께 확인.
- C6 재과회전: arc-relief는 C6에 적용되지 않는다. SAFE 복귀 및 해당 로그 확보.
- Timeout 반복: 50% 하한 강제 금지; 센서 고정/배선/신선도 확인 후 재시도.
- 한 시도에서 한 수치만 변경. 동일 실패 반복 시 MAX 중단.

평가 3회: 1회 실제 검증 SAFE로 기록 확보 → 2회 오늘 완주한 FAST →
3회 FAST가 무충돌이고 MAX도 연습 완주했을 때만 MAX. 미검증 MAX는 평가에서 처음 쓰지 않는다.
line/traffic→race 전체 자동 연동은 이번 standalone 후보로 검증되지 않았다.
평가 시작 이후 외부 입력/수정 없이 진행하고 회차 사이 1분에는 검증 프로파일만 선택한다.
