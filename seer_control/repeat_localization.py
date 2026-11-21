"""Actual AMR localization and unchanged MAP/LiDAR verification between runs."""
import json
import math
import threading
import queue
from concurrent.futures import Future


def alignment_checker(cloud,mounts):
    cell=.1
    cells={}
    for x,y in cloud:
        if math.isfinite(x) and math.isfinite(y):cells.setdefault((math.floor(x/cell),math.floor(y/cell)),[]).append((x,y))
    if len(cells)<30:raise ValueError('원본 지도 점 부족 · 지도 다운로드 후 실행하세요.')
    def check(state):
        from .live import extract_laser_scans
        scans=extract_laser_scans(state,pose=(state['x'],state['y'],state['angle']),mount_overrides=mounts)
        if not scans:raise ValueError('실제 라이다 점군 미수신 · 출발 차단')
        reports=[]
        for scan in scans:
            pts=scan.get('points',[]);pts=pts[::max(1,len(pts)//400)]
            if len(pts)<40:raise ValueError('라이다 유효 표본 부족 · 출발 차단')
            hits=0
            for x,y in pts:
                gx,gy=math.floor(x/cell),math.floor(y/cell)
                if any((px-x)**2+(py-y)**2<=.12**2 for dx in range(-2,3) for dy in range(-2,3) for px,py in cells.get((gx+dx,gy+dy),())):hits+=1
            ratio=hits/len(pts);reports.append(ratio)
            if ratio<.65:raise ValueError(f'지도/라이다 일치 부족 {ratio:.0%} < 65% · 자동 출발 차단')
        return reports
    return check


def start_localization(app,guard):
    # Snapshot Tk-owned settings on the UI thread. Only this worker sends the
    # already-authorized relocation/confirmation commands; never a drive command.
    host=app.host.get().strip();profile=json.loads(app.profile.read_text(encoding='utf-8-sig'))
    cloud=list(getattr(app.map,'cloud',[]));mounts=list(getattr(app,'lidar_mount_overrides',[]))
    expected=app.current_robot_map or app.map.name
    threshold=getattr(app,'_link_confidence_threshold',.79)
    future=Future();messages=queue.Queue()
    def work():
        from .live import SeerClient
        from .navigation_localization import prepare_navigation
        client=SeerClient(host,profile);client.timeout=3
        try:
            from .link_repeat import runtime_check
            if runtime_check(app).result(timeout=5) is not True:raise ValueError('로봇팔/AMR 작업 종료 확인 후 재추정하세요.')
            check=alignment_checker(cloud,mounts)
            def guarded_check(state):
                guard()
                if state.get('current_map')!=expected:raise ValueError('재추정 중 지도 불일치 · 출발 차단')
                return check(state)
            def refine(state):
                from .live import extract_laser_scans
                from .scan_relocalization import match_pose
                guard()
                if state.get('current_map')!=expected:raise ValueError('보정 후보 계산 중 지도 변경')
                scans=extract_laser_scans(state,pose=(state['x'],state['y'],state['angle']),mount_overrides=mounts)
                scan=[p for row in scans for p in row.get('points',[])]
                messages.put('원본 지도·실제 라이다로 위치/방향 보정값 계산 중')
                fit=match_pose(cloud,scan,(state['x'],state['y'],state['angle']))
                dx,dy,da=fit['delta']
                messages.put(f'실제 위치 재추정 후보 Δx={dx*1000:.1f}mm Δy={dy*1000:.1f}mm Δθ={math.degrees(da):.2f}° · 일치 {fit["coverage"]:.0%}')
                guard();return fit['pose']
            result=prepare_navigation(client,guard,messages.put,timeout=30.,alignment_check=guarded_check,minimum_confidence=threshold,seed_refiner=refine)
            future.set_result(result)
        except Exception as error:future.set_exception(error)
        finally:client.close()
    threading.Thread(target=work,daemon=True,name='repeat-localization').start()
    return future,messages
