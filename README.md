# ME203 — Adaptive Predictive Racing System

KAIST ME203 Mechatronics System Design, Fall 2026. 팀 내부용 비공개 프로젝트. 목표는 라인트레이싱 → 신호등 → 레이싱을 외부 입력 없이 수행하고 충돌 페널티를 포함한 최종 기록을 최소화하는 것이다.

**현재 상태 (2026-12-02): 오프라인 개발 완료 단계, 실차 검증 진행 전.** main의 실행 코드는 초기 스켈레톤이며, 실제 개발은 아래 브랜치에 있다. 현재 실차 실행을 승인하지 않는다.

| 작업 | 브랜치 / 근거 | 상태 |
|---|---|---|
| A2-V1 | [PR #11](https://github.com/Dumul-KJH/me203-adaptive-racing/pull/11) | 오프라인 35 tests 보고, 실차 미검증 |
| 2D simulator | [PR #12](https://github.com/Dumul-KJH/me203-adaptive-racing/pull/12) | 60 tests 및 117회 가상 비교 보고 |
| A2-V2 | [PR #13](https://github.com/Dumul-KJH/me203-adaptive-racing/pull/13) | 72 tests 보고, PP 완주 27/39 유지, hybrid wall 6→20/39, 실차 미검증 |
| B Fusion | [feat/b-fusion-racing](https://github.com/Dumul-KJH/me203-adaptive-racing/tree/feat/b-fusion-racing) | line/traffic, perception, fusion controller, runner, sim 구현; 실제 이미지/전체 실차 검증 필요 |
| A1 | [#1](https://github.com/Dumul-KJH/me203-adaptive-racing/issues/1) | 기본 기하 확보, 조향/속도/제동/센서 타이밍 미측정 |

PR #11→#12→#13은 의존하는 Draft PR이므로 비교 근거를 보존한다. B Fusion과 A2는 경쟁 후보이며 실측 조건을 통일해 검증한 뒤 통합한다. GPIO와 actuator 매핑은 B 코드에 설정되어 있으나 실제 배선/정지 확인 필요. [최신 5시간 현장 계획](docs/PLAN.md)과 [차량 형상/측정 상태](docs/PROJECT.md)를 우선 참고한다.

## 먼저 읽기
- [규정 및 출처](docs/RULES.md): 원래 오리엔테이션과 최신 추가 공지, 센서 제한, 미확인 사항
- [프로젝트 설계](docs/PROJECT.md): 하드웨어 및 알고리즘
- [개발 분담과 일정](docs/PLAN.md): 최신 5시간 현장 일정, 각 담당의 기획 및 완료 기준
- [공통 인터페이스](docs/INTERFACE.md): 단위, 좌표계, 센서 오류, 모드 전환
- [시험/데이터 수집](docs/TESTING.md): 실측 및 성능 비교
- [협업 방법](CONTRIBUTING.md), [Codex 지침](AGENTS.md)

## 로컬 시작 (Python 3.9 이상, 표준 라이브러리)
```sh
python3 -m unittest discover -s tests -v
```
위 테스트는 PC에서 공통 인터페이스만 검증한다. 현재 main에서의 테스트이며, 브랜치별 구현 테스트와 실제 하드웨어/레이싱 성능 검증은 별도다. Pi의 기존 OS/Python/카메라 스택을 확인하기 전 변경하지 않는다.

## 담당
- A (사용자): racing control, planning, 시뮬레이션/파라미터 최적화, 차량 ID.
- B (팀원): 기존 line/traffic 코드, 카메라 perception, 공통 hardware adapter, logging/replay, main 통합.
- 공통: 인터페이스 변경 합의, 현장 테스트, 최종 평가 프로파일 승인.

새 저장소 생성은 `docs/SETUP.md` 참조. 원래 팀원 코드를 먼저 백업하고 별도 브랜치로 가져온다. `main`은 검증된 변경만 병합한다.
