# ME203 — Adaptive Predictive Racing System

KAIST ME203 Mechatronics System Design, Fall 2026. 팀 내부용 비공개 프로젝트. 목표는 라인트레이싱 → 신호등 → 레이싱을 외부 입력 없이 수행하고 충돌 페널티를 포함한 최종 기록을 최소화하는 것이다.

**현재 상태: 협업용 초기 스켈레톤. 실제 차량 구동 코드/팀원의 기존 코드는 아직 미포함.** GPIO, PWM 변환, 카메라 API, 성능 파라미터는 미확인이다. 이 저장소를 그대로 차량에서 실행하지 않는다.

## 먼저 읽기
- [규정 및 출처](docs/RULES.md): 원래 오리엔테이션과 최신 추가 공지, 센서 제한, 미확인 사항
- [프로젝트 설계](docs/PROJECT.md): 하드웨어 및 알고리즘
- [개발 분담과 일정](docs/PLAN.md): 10–13시간 현장 일정, 각 담당의 기획 및 완료 기준
- [공통 인터페이스](docs/INTERFACE.md): 단위, 좌표계, 센서 오류, 모드 전환
- [시험/데이터 수집](docs/TESTING.md): 실측 및 성능 비교
- [협업 방법](CONTRIBUTING.md), [Codex 지침](AGENTS.md)

## 로컬 시작 (Python 3.9 이상, 표준 라이브러리)
```sh
python3 -m unittest discover -s tests -v
```
위 테스트는 PC에서 공통 인터페이스만 검증한다. 실제 하드웨어와 레이싱 성능을 검증하지 않는다. Pi의 기존 OS/Python/카메라 스택을 확인하기 전 변경하지 않는다.

## 담당
- A (사용자): racing control, planning, 시뮬레이션/파라미터 최적화, 차량 ID.
- B (팀원): 기존 line/traffic 코드, 카메라 perception, 공통 hardware adapter, logging/replay, main 통합.
- 공통: 인터페이스 변경 합의, 현장 테스트, 최종 평가 프로파일 승인.

새 저장소 생성은 `docs/SETUP.md` 참조. 원래 팀원 코드를 먼저 백업하고 별도 브랜치로 가져온다. `main`은 검증된 변경만 병합한다.
