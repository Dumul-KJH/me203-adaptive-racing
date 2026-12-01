# 실제 GitHub 초기화

이 ZIP은 로컬에서 검증한 starter이며 원격 저장소를 만들거나 push한 상태가 아니다. 사용자는 macOS에서 Git 및 GitHub CLI(`gh`)가 설치되어 있다는 전제로 실행한다. `gh auth status`, `gh api user --jq .login`으로 Dumul-KJH 확인. 필요 시 `gh auth login` 및 `gh auth setup-git`. Git 사용자 이름/이메일은 본인 환경의 기존 설정 사용.

압축 해제 후 이 디렉터리에서:
```sh
python3 -m unittest discover -s tests -v
bash scripts/bootstrap_github.sh
```
스크립트는 인증 계정이 Dumul-KJH가 아니면 중단하며, 같은 이름 저장소가 이미 있거나 기존 .git/상위 repo가 있으면 중단한다. 새 private repo `Dumul-KJH/me203-adaptive-racing` 생성 및 최초 main push만 수행한다. 저장소 생성 후 push가 실패하면 새로 생성하지 말고 `git remote -v`/GitHub에서 상태 확인. 같은 이름이 있으면 별도로 내용을 확인 후 안전하게 사용. GitHub/CLI 연결 권한과 인증이 있어야 한다.

그 후 원한다면 `bash scripts/create_issues.sh` (이슈 10개, 기존 이슈가 하나라도 있으면 중단; 부분 생성 실패는 GitHub에서 수동 확인). Collaborators에서 팀원 초대 및 수락 확인. GitHub App에서 새 repo 접근이 필요하면 GitHub App 설치 설정의 repository access에 새 repo 추가. 팀원은 clone 후 자기 branch에서 개발한다. 새 브랜치는 실제 작업 시작 시 만든다.

Codex 사용: 각자 clone 디렉터리를 열고 `AGENTS.md`와 담당 이슈를 읽힌 뒤 작은 작업으로 진행. 필요하면 각각 별도 브랜치/작업 디렉터리. 첫 작업은 A2/B1/B2 등 P0에서 시작. 실제 기존 소스를 가져오기 전 초기 scaffold를 완성된 제어기로 취급하지 않는다.
