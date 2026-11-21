# 후크 손잡이 접촉 표시 보정

원인: 기존 trajectory_placement.evaluate의 초기 파지 오차가 CAD 손잡이 부피 중심을 사용했다. hook TCP의 올바른 목표는 손잡이 앞면에서 실제 후크 형상 범위와 2mm 여유를 뺀 calibrated contact anchor다. 기록 시작점은 이 anchor보다 약 14mm 안쪽에 있었다.

수정: door_definitions에 hook_anchor 명시, 접촉 추종과 배치 평가가 같은 기준 사용. 초기 파지 기준 오차 허용 30→10mm. latched DO7 ON 후크 구간에서만 5° 이내 접촉면 제약 적용. 제안된 문 각도가 후크보다 앞서 침투할 때 해당 프레임의 증가량을 제한하며, 이전 프레임 각도보다 닫히지 않는다. OFF/해제 구간에는 적용하지 않는다. 큰 불일치는 임의 각도 점프 대신 기존 배치 진단 대상이다.

최근 3회 접촉 시작점의 CAD-local 중앙값 보정: X -1.045mm, Y +13.983mm, Z +0.148mm. 시작점 잔차 0.048/2.607/0.285mm. 원본 기록과 사용자 설정 백업, 적용 대기 파일은 D:/reports/contact_alignment_20261114에 저장했다. 실제 후크-손잡이 전체 메시의 비관통 보증값은 아니다.

pending_hook_alignment.json을 통해 Python 재시작 시 설비 MAP 배치와 marker-reference 배치를 같은 CAD-local 오프셋으로 수정한다. 이후 마커 보정에도 유지된다. Isaac은 동일한 Python 문/설비 행렬을 수신한다. 실제 로봇·티칭·IO·안전 설정은 변경하지 않았다. 물리 힘/토크 기반 접촉 시뮬레이션을 새로 적용한 것은 아니다. 전체 실제 궤적의 비관통 여부는 다음 동작에서 추가 확인 필요.
