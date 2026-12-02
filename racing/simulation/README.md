# A2 경량 2D Racing Simulator

실제 `racing.control.controller.RacingController`를 수정/복제하지 않고 가상 센서를 입력하는 오프라인 실험 도구다. 가상 수치는 실제 차량 측정값이 아니다.

```sh
python3 -m unittest discover -s tests -v
python3 -m racing.simulation --output logs/simulation --seeds 7 19 41
```

새롭거나 빈 출력 폴더만 허용한다. `index.html`은 주행 경로, 비교표, CSV/이벤트/설정 링크를 제공한다. 표준 라이브러리만 사용하며 GPIO/카메라/모터 라이브러리가 없다.

- [모델·설정·재현 방법](../../docs/SIMULATION.md)
- [실패를 포함한 비교 결과와 개선 후보](../../docs/SIMULATION_RESULTS.md)
- 기본 가상 환경: `synthetic_suite.json`
- 기본 A2 가상 설정: `tests/fixtures/a2_simulation.json`

A2 실차 검증은 미완료이며 이 시뮬레이터는 A3/A4, SLAM, MPC, RL을 구현하지 않는다.
