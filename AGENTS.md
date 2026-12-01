# Codex / 개발 에이전트 지침

- 작업 전 README, docs/RULES.md, docs/PROJECT.md, docs/PLAN.md, docs/INTERFACE.md, docs/TESTING.md를 읽는다.
- 한국어로 계획/결과/실험 근거 기록. 작은 task/PR 단위, 변경 이유와 검증 결과 명시. 기존 B 코드와 TA 코드 무단 재작성 금지.
- A: racing/control, planning, simulation, A 관련 config/tests. B: racing/perception, hardware, course, logging, integration. interfaces/config 공통 변경은 합의. 해당 브랜치에서만 수정; main 직접 push 금지(초기화 제외).
- P0 우선, 10–13시간 실제 현장 제한. 실제 GPIO/핀/라이브러리/측정값을 추측해 구동하지 않는다. 하드웨어 코드는 기존 코드를 확인하고 검증 후 작성.
- 평가 중 외부 입력/원격 제어/코드 수정 금지. 카메라와 초음파 이외 센서 금지. 복잡한 SLAM/MPC/RL은 필수 기능 성공 후 선택.
- tests는 기본적으로 PC에서 hardware-free. 실행 안 한 테스트, 현장 성능 또는 안전을 완료라 주장하지 않는다. mock/실측 결과 분리. 영상/로그/토큰/개인정보 커밋 금지.
- 작업 완료 전 `python3 -m unittest discover -s tests -v`, `git diff --check` 실행. 현장 테스트 결과와 미확인 사항을 PR에 기록. CI/실제 차량 성공은 별개.
