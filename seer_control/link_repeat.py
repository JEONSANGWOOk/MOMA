"""Finite repetitions of the existing link; no motion-command retries."""
import math
import time
import threading
import json
import urllib.request
from concurrent.futures import Future



def runtime_finished(payload):
    from .departure_link import validate_runtime_status
    validate_runtime_status(payload)
    servo=payload['servo'];states=servo.get('state');tracking=servo.get('tracking');idling=servo.get('idling')
    if not all(isinstance(v,list) and len(v)==2 for v in (states,tracking,idling)):
        raise ValueError('제어기 종료 상태 필드 누락')
    if any(type(v) is not int for v in states) or any(type(v) is not bool for v in tracking+idling):
        raise ValueError('제어기 종료 상태 형식 오류')
    # SDK source: SV_ON=0, SV_PAUSE=1, SV_OFF=2, SV_ESTOP=6.
    # Idling is (state==SV_ON && CmdEmpty), so normal EndTracking/SV_OFF
    # reports false. Do not confuse normal OFF with pause/EStop/error.
    if any(v not in (0,1,2) for v in states):raise ValueError('제어기 비상정지/오류 상태 · 반복 차단')
    return all((state==0 and idle) or (state==2 and not track)
               for state,track,idle in zip(states,tracking,idling))


def runtime_check(app):
    future=Future()
    def work():
        try:
            from urllib.parse import urlsplit
            url=app.studio_config.get('viewer3d',{}).get('runtime_url','http://192.168.30.13:8000/runtime.html')
            p=urlsplit(url);op=urllib.request.build_opener(urllib.request.ProxyHandler({}))
            with op.open(p.scheme+'://'+p.netloc+'/api/moma_status',timeout=3) as response:d=json.load(response)
            future.set_result(runtime_finished(d))
        except Exception as error:future.set_exception(error)
    threading.Thread(target=work,daemon=True,name='repeat-status-check').start()
    return future


class LinkRepeat:
    def __init__(self,app):
        self.app=app;self.active=False;self.total=1;self.current=0;self.message='';self.link=None;self.epoch=0;self.cycle_started=None;self.cycle_elapsed=0.
    def start(self,count):
        if self.active:return
        if type(count) is not int or not 1<=count<=100:raise ValueError('반복 횟수는 1~100회입니다.')
        link=getattr(self.app,'_departure_link',None)
        if link and link.thread.is_alive():raise ValueError('기존 연동이 실행 중입니다.')
        self.total=count;self.current=0;self.active=True;self.epoch+=1;self.cycle_started=None;self.cycle_elapsed=0.
        self.context=self.snapshot()
        if self.app.real:self.prepare('start')
        else:self.next_cycle()
    def snapshot(self):
        a=self.app
        return (a.real,getattr(a,'generation',None),getattr(a,'current_robot_map',None),id(a.sim) if not a.real else None)
    def prepare(self,reason):
        from .repeat_localization import start_localization
        self.preparing=True;self.prepare_reason=reason;epoch=self.epoch
        self.message='출발 전 위치 재추정·라이다 정합' if reason=='start' else f'{self.current}/{self.total}회 · 복귀 후 위치 재추정·라이다 정합'
        self.app.log('REPEAT',self.message)
        def guard():
            a=self.app
            if not self.active or self.epoch!=epoch or self.snapshot()!=self.context or not a.connected or not a.control_enabled:
                raise ValueError('연결/지도/모드 변경 또는 반복 취소 · 재추정 중단')
            if not a.studio_arm_safe:raise ValueError('팔 안전 자세 확인 필요')
            if reason!='start' and (self.link.stop.is_set() or getattr(a,'_departure_link',None) is not self.link):
                raise ValueError('연동 취소/다른 작업 실행')
        self.localization,self.localization_messages=start_localization(self.app,guard)
        future=self.localization
        self.app.after(100,lambda:self.localization_tick() if self.active and self.localization is future else None)
    def localization_tick(self):
        if not self.active:return
        try:
            if self.snapshot()!=self.context or not self.app.connected:raise ValueError('재추정 중 연결/지도/모드 변경')
            while not self.localization_messages.empty():
                self.message=self.localization_messages.get_nowait();self.app.log('REPEAT',self.message)
            if not self.localization.done():
                future=self.localization
                self.app.after(100,lambda:self.localization_tick() if self.active and self.localization is future else None);return
            result=self.localization.result();self.preparing=False
            self.app.log('REPEAT',f"위치 확정 · 신뢰도 {result['confidence']:.1%} · 지도/라이다 검증 통과")
            if self.prepare_reason!='start' and self.current>=self.total:
                self.finish(f'{self.total}회 완료 · LM2 위치 재추정·정합 완료');return
            self.next_cycle()
        except Exception as error:self.finish('반복 중단: '+str(error))
    def elapsed(self):
        if self.active and self.cycle_started is not None:return max(0.,time.monotonic()-self.cycle_started)
        return self.cycle_elapsed
    def finish(self,message):
        self.cycle_elapsed=self.elapsed()
        self.active=False;self.epoch+=1;self.message=message;self.app.log('REPEAT',message)
    def cancel(self):
        self.finish('반복 중지 · 다음 회차 실행 안 함')
    def next_cycle(self):
        try:
            from .departure_link import show_departure_link
            old=getattr(self.app,'_departure_link',None)
            show_departure_link(self.app,autostart=True)
            self.link=getattr(self.app,'_departure_link',None)
            if self.link is None or self.link is old:raise ValueError('연동 시작 실패')
            self.current+=1;self.started=time.monotonic();self.cycle_started=self.started;self.cycle_elapsed=0.;self.arrived_since=None;self.check=None;self.next_due=None
            self.message=f'{self.current}/{self.total}회 진행';self.schedule_tick()
        except Exception as error:self.finish('반복 중단: '+str(error))
    def schedule_tick(self):
        link=self.link;epoch=self.epoch
        self.app.after(250,lambda:self.tick() if self.active and self.epoch==epoch and self.link is link else None)
    def tick(self):
        if not self.active:return
        try:
            a=self.app;l=self.link;now=time.monotonic()
            if self.snapshot()!=self.context or not a.connected:raise ValueError('연결/지도/모드 변경')
            if a.real and now-a.last_state>2:raise ValueError('실시간 상태 수신 지연')
            if getattr(a,'_departure_link',None) is not l or l.stop.is_set():raise ValueError('연동 취소/다른 작업 실행')
            state=a.current_state()
            if state.get('emergency') or state.get('stopped'):raise ValueError('정지 상태')
            if now-self.started>600:raise TimeoutError('회차 완료 대기 시간 초과')
            if not l.thread.is_alive():
                if not getattr(l,'success',False):raise ValueError('시나리오 실패 또는 취소')
                raw=getattr(a,'raw',{})
                row=next((r for r in [raw]+list(raw.values()) if isinstance(r,dict) and 'current_station' in r),state) if a.real else state
                station=row.get('current_station',row.get('last_node'))
                target=row.get('target_id',state.get('target'))
                speed=state.get('speed');task=row.get('task_status',state.get('task_status'))
                if task in (5,6):raise ValueError('LM2 복귀 실패/취소')
                if a.real:arrived=station=='LM2' and target=='LM2' and task==4
                else:arrived=station=='LM2' and not a.sim.route
                arrived=arrived and type(speed) in (int,float) and math.isfinite(speed) and abs(speed)<=.01
                self.message=f'{self.current}/{self.total}회 · LM2 복귀 확인 중'
                if arrived:
                    if a.real:
                        if self.check is None:self.check=runtime_check(a)
                        if not self.check.done():self.schedule_tick();return
                        idle=self.check.result();self.check=None
                        if not idle:
                            self.next_due=None
                            self.message=f'{self.current}/{self.total}회 · 제어기 작업 종료 대기'
                            self.schedule_tick();return
                    if a.real:
                        self.prepare('return');return
                    # SIM has no physical localization; never fake a raised
                    # confidence. Continue only on the simulator's arrival state.
                    if self.current>=self.total:self.finish(f'{self.total}회 완료 · LM2 도착');return
                    self.next_cycle();return
                else:
                    self.arrived_since=None;self.next_due=None;self.check=None

            self.schedule_tick()
        except Exception as error:self.finish('반복 중단: '+str(error))
