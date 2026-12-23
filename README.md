# Go2 Hammer Sandbox

MuJoCo에서 Unitree Go2와 스캔된 망치의 충돌을 실험하는 3D 시뮬레이션입니다. 마우스로 망치를 잡아 휘두르거나 키를 눌러 타격할 수 있습니다. 충격이 설정된 기준을 넘으면 로봇의 13개 링크가 분리되어 각각 독립적인 강체로 움직입니다.

## 설치 및 실행

Python 3.12를 권장합니다. 64비트 Python 3.11.6과 MuJoCo 3.16.0에서 검사했습니다.

Windows PowerShell에서 이 저장소의 최상위 경로로 이동한 후 실행하세요.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe scripts/go2_hammer.py
```

macOS 또는 Linux에서 가상환경을 만든 뒤 `.venv/bin/python scripts/go2_hammer.py`로 실행할 수 있습니다.

## 조작

| 입력 | 동작 |
|---|---|
| 왼쪽 마우스 드래그 | 망치 잡기, 들어 올리기, 휘두르기 |
| Shift + 왼쪽 드래그 | 수평면에서 망치 이동 |
| 왼쪽 버튼 놓기 | 망치 놓기 |
| 오른쪽 마우스 드래그 / 휠 | 카메라 회전 / 확대·축소 |
| Enter | 자동 타격 |
| Backspace | 로봇과 망치 초기화 |
| Space | 일시정지·재개 |
| Esc | 창 닫기 |

## 검사

```powershell
.\.venv\Scripts\python.exe scripts/go2_hammer.py --check
```

검사 결과는 `outputs/go2_hammer.json`에 저장됩니다. 검사 항목은 망치 선택·들기·놓기, 접촉력, 13개 부품 분리, 초기 상태 복구입니다.

파손은 설정된 접촉력 기준과 독립 강체 분리를 이용한 시뮬레이션 효과입니다. 실제 재료의 파괴 강도나 보호 성능을 구하려면 재료별 모델과 실험 데이터가 필요합니다.

## 모델 출처와 라이선스

- [Unitree Go2 / MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/0b8773ab17a2472e819ac366cd9f73d4df352435/unitree_go2) — BSD-3-Clause. `robots/unitree_go2/LICENSE`의 고지를 참고하세요.
- [Cole Hardware Hammer Black / mujoco_scanned_objects](https://github.com/kevinzakka/mujoco_scanned_objects/tree/6ff8d275cebfd5b47e49685e3cfbe64b20e49a3c/models/Cole_Hardware_Hammer_Black) — Google Scanned Objects의 OBJ/PNG는 CC BY 4.0, Kevin Zakka의 MJCF는 MIT. `mujoco-sampler/README.md` 및 `mujoco-sampler/GSO-MJCF-LICENSE.txt`를 참고하세요.
- 장면 통합 및 변경 사항은 `robots/unitree_go2/SOURCE.md`에 기록했습니다.
