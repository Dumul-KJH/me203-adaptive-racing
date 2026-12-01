# 평가 규정 및 출처

## 출처와 우선순위
1. 사용자 전달 TA 센서 제한 답변 (원문 아래): 오리엔테이션의 일반 센서 허용/추가 안내보다 엄격한 최신 조건.
2. 사용자 전달 추가 영문 공지 (원문 아래): 시도 횟수, 정지 조건 등 충돌 부분은 이 공지를 작업 기준으로 사용. 불명확한 세부 채점 방식은 TA 확인.
3. `MAE203_Mechatronics_Project orientation (1).pdf`, 9페이지, Fall 2026: 아래 요약. 원본은 KLMS/팀 내부 자료로 유지.

## 오리엔테이션 요약
- p2: ① Line-Tracing, ② Traffic-light, ③ Racing. 그림의 78cm/48cm 표시는 레이싱 트랙 전체 폭으로 가정하지 않는다.
- p3: 흰 선 2cm, 차량 body가 선을 1mm 초과하여 벗어나면 FAIL이라고 기술. 구체적 기하 판정은 그림/TA 확인. 3회, 속도 점수 없음, 1분 timeout.
- p4: 적색 정지, 녹색 시작, 차량 HEAD가 traffic sign starting line을 넘어가면 -10점. 최신 공지에서 차체/바퀴 기준 명시.
- p5: 3랩 최단시간, 벽 충돌 페널티, 원문 2회 기회(최신 공지 3회와 충돌), 5분 timeout, 미완주 랩당 +7점, TA 기본 레이싱 코드 튜닝/추가 코드 허용.
- p6: HW 20점, webcam 제외 센서 3개 초과 시 개당 -3점(최신 센서 제한 별도). Line/Traffic 30점, line 성공/정지 부적절 20점, 절반 통과 5점. Racing 최대 50점(3랩 30점, 미완주 +7/랩, 순위 20점), 충돌당 기록 +5초, 충돌 후 차량 정지 시 TA 중앙 복귀 최대 2회(외부 입력 금지 최신 공지와 관계 확인), 5분 timeout.
- p7: 데모 100점, 발표/보고서 50점. 방법, 결과, 데모 후 개선, 토의, 코멘트. PPTX와 소스 제출.
- p8: 부품/점퍼 고정, 충돌/쇼트 방지, 제어 루프 및 모델 크기 축소, PID 튜닝, 멀티모달, 조명 변화 데이터, 과적합 방지, 해상도/특징 선택, 다른 ML 모델, logging/analysis/debugging, 자동 데이터 수집/annotation, synthetic data.
- p9: Week13(11/24), Week14(12/1) 예약제 open lab(11/27 제외). 데모 2026-12-08 Tue 14:30–18:30 N7 Lobby, 팀당 5분(세부 추후 공지). Week15 개선 가능, Week16 시험 시간 발표 5분(미정), PPTX 및 소스 제출 발표일, 데모 후 개선 반영 가능.

## 센서 제한 (사용자 전달 원문)
> 초음파 센서(추가만 가능) + 카메라외 다른 센서는 타 조와의 형평성을 고려해 사용이 불가합니다.

IMU, Encoder, ToF, LiDAR, 기타 센서 추가 금지. 초음파 3개+기존 카메라 사용 계획. 카메라/렌즈 교체, 설치 위치 변경, 브래킷 허용 세부사항은 확인 필요. 개발 단계의 외부 스마트폰 촬영은 차량 탑재 센서가 아니며 공식 평가 입력으로 쓰지 않는다.

## 추가 평가 공지 (사용자 전달 영문 원문)
When your RC car starts evaluation(moving), you cannot modify or give external input.
Your code must be fully automatic (line-tracing, stopping in front of traffic light, driving)

You will be given 3 chances and if you want, 1 minute to modify your codes before your next trial. (Your best score will be considered)

### [Line-Tracing Course Guidelines]
For the line-tracing course, using approaches other than a CNN is allowed.
However, TAs will set up the white lines on the actual project track on the day of (or the day before) the project.
It will be similar to the current lab session track, but the lengths and angles may differ slightly.

+ For stopping in front of the traffic light, RC Car's front(wheels and body) must not cross the light region. Your cameras, sensors, brackets for sensors do not matter.
[aaa](https://klms.kaist.ac.kr/pluginfile.php/1885168/mod_courseboard/article/453615/image%20%283%29.png)

+ The traffic light is turned red when evaluation starts and will be blocked by a temporary wall (To forbid getting into driving course before green light is on). When your car stops, we will remove the temporary wall and turn the light to green.
+ Your car can move backwards before the stop in front of traffic light, The score will be based on the moment when your RC car stops. (However, you cannot hit the temporary wall = FAIL)
[aaa](https://klms.kaist.ac.kr/pluginfile.php/1885168/mod_courseboard/article/453615/image%20%284%29.png)

### [Driving Course Guidelines]
TAs will mark ending line, and you don't have to stop after ending line. TAs will record your evaluation from the start and measure the exact time your RC car has passed the line with video replay (VAR)

### [Motor Speed Issue]
When your RC car have problem with moving forward and backwards or speed is too low, please check your pinion gear connected to your DC motor.
The pinion gears connected to the motors were 3D-printed by the TAs.
If the fit between the pinion and the motor shaft becomes loose with use, please secure it using glue.
If you want a new pinion gear, please contact TA with email below.

[aaa](https://klms.kaist.ac.kr/pluginfile.php/1885168/mod_courseboard/article/453615/image%20%281%29.png)

### [Project Location]
Will be installed (day before evaluation) and evaluated in ME Lobby.
+You can practice and finetune it on the evaluation track before the evaluation.

[aaa](https://klms.kaist.ac.kr/pluginfile.php/1885168/mod_courseboard/article/453615/image%20%282%29.png)

If you have any questions, please contact TA Seongwon Jang
swjang@kaist.ac.kr

## 적용 및 확인 항목
- 공식 평가 3회, best score, 시도 사이 선택적 1분 수정. 세부 적용 범위(전체 코스/레이싱) 및 VAR 시간 기점은 TA 확인.
- 차량이 움직여 평가를 시작한 뒤 어떠한 수정/외부 입력도 금지. 외부 PC 분석은 평가 전 연습에서만 기본 사용. 시도 사이 이전 로그/PC 분석 허용 여부 명시적으로 확인 전 의존하지 않는다.
- 신호등 앞 중앙 및 방향 정렬은 최종 정지 전에 시행. 임시벽 충돌 금지; TA가 정지 즉시 벽을 제거/녹색으로 바꿀 수 있으므로 첫 정지 후 재정렬에 의존하지 않는다. 후진도 임시벽 및 뒤쪽 안전 조건 확인.
- 결승선 후 정지는 의무가 아니지만 충분한 통과 이후 안전 종료는 필요. 랩 수/결승선 자동 인식 가능성 검증. TA의 공식 VAR이 채점 기준이며 자체 로그는 보조.
- KLMS 이미지 링크는 로그인 필요할 수 있어 원본 이미지는 이 패키지에서 확인하지 않음. 공유 전 팀원도 원문 그림 확인.
