# MacGyvBot 시연과 실험 결과

| [![조작 화면과 로봇 동작을 함께 보여 주는 영상](https://i.ytimg.com/vi/WUHt9IWR7y8/mqdefault.jpg)](https://www.youtube.com/watch?v=WUHt9IWR7y8) | [![작업대에서 공구를 전달하는 현장 시연 영상](https://i.ytimg.com/vi/I71bG4NdnH0/mqdefault.jpg)](https://www.youtube.com/watch?v=I71bG4NdnH0) |
| :---: | :---: |
| [▶ 조작 화면과 로봇 동작](https://www.youtube.com/watch?v=WUHt9IWR7y8) | [▶ 현장 시연](https://www.youtube.com/watch?v=I71bG4NdnH0) |

아래 수치는 시연 영상과 별도로 진행한 실험 결과입니다.

## 시스템 구성

```mermaid
flowchart LR
    Voice["음성 명령"] --> Command["명령 해석"]
    Command --> Task["작업 큐와 단계 관리"]
    UI["조작 화면"] --> Task
    Camera["RGB-D 카메라"] --> Perception["공구 및 손 인식"]
    Perception -->|파지점·방향·수령 조건| Task
    Task -->|동작 요청| Motion["MoveIt · M0609 · RG2"]
    Motion -->|파지 결과·낙하 이벤트| Task
    Task -->|상태와 피드백| UI
```

기능 간 정보 흐름을 요약한 그림입니다. 상세 인터페이스는 [토픽 계약](architecture/topics.md)과 [패키지 설명](../EXPLAIN.md)을 참고하세요.

## 실험 결과

| 평가 | 결과 | 성공 기준과 범위 |
| --- | --- | --- |
| 전달 | 9/9 | 사람에게 인계하고 서랍을 닫은 뒤 복귀 |
| 반납 | 8/9 | 지정 서랍에 보관하고 서랍을 닫은 뒤 복귀. 플라이어 1회 실패 |
| 위치·방향 변경 | 52/64 | 파지와 인출만 평가. 렌치 17/21, 드라이버 19/22, 플라이어 16/21 |
| 수령 확인 | 수령 검출 8/10, 비수령 오검출 2/40 | 2초간 잡기와 주변 손동작 네 조건을 각 10회 평가 |
| 낙하 복구 | 로그로 복귀 확인 8건, 사용자 확인 2건, 실패 10건 | 복귀 시각이 기록된 8건의 평균은 33.45초 |

전달·반납은 지정 작업대에서 공구 3종을 각각 3회씩 시험했습니다. 배치 변경, 수령 판정, 낙하 복구는 서로 다른 시험이므로 합산하지 않습니다. 낙하 실패 10건 중 6건은 접근 불가, 2건은 재검출 실패, 나머지는 파지 실행 실패와 낙하 미검출 각 1건이었습니다. 이 결과만으로 다른 작업대나 공구에 대한 성공률을 추정할 수 없습니다.
