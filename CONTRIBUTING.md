# 협업 절차

1. 각자 같은 private repo를 clone하고 `git switch main && git pull --ff-only`.
2. 이슈 단위로 브랜치 생성 (`git switch -c feat/a-baseline` 또는 `feat/b-perception`). 한 branch는 한 담당자. 독립 개발에는 서로 fixture/mock 사용.
3. 변경할 파일/인터페이스 합의. 기존 line/traffic 코드 import는 B 별도 브랜치에서 원본 보존. B가 기존 의존성/실행 명령을 기록.
4. `python3 -m unittest discover -s tests -v` 및 `git diff --check`. `git add <변경 파일>` 후 `git commit -m "feat: ..."`, `git push -u origin <branch>`.
5. PR 생성, 관련 issue/검증/남은 하드웨어 확인 기록. 상대방 리뷰 후 main 병합. 여러 사람의 변경 충돌 시 강제 push 대신 먼저 합의.
6. 병합 후 `git switch main && git pull --ff-only`하고 다음 작업. 현장 배포는 main의 검증 SHA/설정 파일 기준, 이전 안정 SHA 보존. 마지막 1시간 feature freeze.

GitHub 권한: private repo에서 Settings → Collaborators → Add people로 정확한 팀원 계정 초대. main PR 보호는 플랜이 지원하는 경우 설정하고, 아니면 팀 규칙으로 유지. 사용자/팀원 각자 자신의 인증 사용, 토큰 공유 금지. 큰 영상은 별도 공유. CI는 Python mock tests만 실행, GPIO/실제 차량 없음.
