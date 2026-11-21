"""Explicit Viewer tracking controls. Never retry a toggle command."""
import json
import math
import time
import queue
import threading
import urllib.request
from urllib.parse import urlsplit


def base_url(url):
    p=urlsplit(url)
    if p.scheme not in ('http','https') or not p.hostname:raise ValueError('Runtime 주소를 확인하세요.')
    return p.scheme+'://'+p.netloc


def get_status(base,opener):
    with opener.open(base+'/api/connection_status',timeout=3) as response:
        if json.load(response).get('connected') is not True:raise ValueError('Runtime 로봇 연결이 필요합니다.')
    with opener.open(base+'/api/moma_status',timeout=3) as response:d=json.load(response)
    servo=d.get('servo',{});flags=servo.get('tracking')
    if not isinstance(flags,list) or len(flags)!=2 or any(type(x) is not bool for x in flags):raise ValueError('Tracking 상태 미수신')
    return d


def set_tracking(url,kind,desired,guard,opener=None):
    if kind not in ('robot','amr') or type(desired) is not bool:raise ValueError('Tracking 대상/상태 오류')
    from .link_repeat import runtime_finished
    base=base_url(url);opener=opener or urllib.request.build_opener(urllib.request.ProxyHandler({}))
    guard();before=get_status(base,opener)
    if before['servo']['tracking'][0 if kind=='robot' else 1]==desired:return before
    if not runtime_finished(before):raise ValueError('제어기 작업 완료 후 Tracking을 전환하세요.')
    guard()
    request=urllib.request.Request(base+'/api/switch_tracking',data=json.dumps({'type':kind}).encode(),headers={'Content-Type':'application/json'},method='POST')
    # The server supports toggle only. Never resend after timeout or uncertainty.
    with opener.open(request,timeout=5) as response:result=json.load(response)
    if result.get('status')!='success':raise ValueError('Tracking 전환 거부: '+str(result))
    guard();after=get_status(base,opener)
    if after['servo']['tracking'][0 if kind=='robot' else 1]!=desired:
        raise ValueError('요청 상태 미확인 · 재전송하지 않았습니다. Viewer 상태를 확인하세요.')
    return after


def show(app):
    import tkinter as tk
    from tkinter import ttk,messagebox
    old=getattr(app,'_tracking_window',None)
    if old is not None and old.winfo_exists():old.lift();return
    win=tk.Toplevel(app);app._tracking_window=win;win.title('MoMa Tracking');win.geometry('540x260')
    status=tk.StringVar(value='상태 조회 중…');ttk.Label(win,textvariable=status,wraplength=510).pack(padx=12,pady=12)
    ttk.Label(win,text='Viewer와 동일한 Tracking 제어 · 위치 재추정과 별개\n정지·작업 종료 후 전환하세요. 시나리오/반복 운전 중 전환 차단.',justify='left').pack(pady=5)
    results=queue.Queue();busy=False;buttons=[]
    def start(kind=None,desired=None):
        nonlocal busy
        if busy:return
        generation=app.generation
        def guard():
            if not app.real or not app.connected or not app.control_enabled or app.generation!=generation:raise ValueError('실기·제어 연결이 필요합니다.')
            if time.monotonic()-app.last_state>2:raise ValueError('실시간 상태 수신 지연')
            state=app.current_state();speed=state.get('speed')
            raw=getattr(app,'raw',{});rows=[raw]+[v for v in raw.values() if isinstance(v,dict)]
            if type(speed) not in (int,float) or not math.isfinite(speed) or abs(speed)>.01 or state.get('emergency'):raise ValueError('AMR 정지 후 전환하세요.')
            if any(abs(row.get('w',0))>.01 for row in rows if type(row.get('w',0)) in (int,float)):raise ValueError('AMR 회전 중에는 전환할 수 없습니다.')
            for key in ('_departure_link','_link_repeat'):
                task=getattr(app,key,None);thread=getattr(task,'thread',None)
                if getattr(task,'active',False) or thread and thread.is_alive():raise ValueError('연동/반복 종료 후 전환하세요.')
            manager=getattr(app,'_runtime_scenario',None)
            if manager and (manager.uncertain or manager.future and not manager.future.done()):raise ValueError('Runtime 시나리오 종료 확인이 필요합니다.')
            if app.task_running or getattr(app.studio_runner,'active',False):raise ValueError('작업 종료 후 전환하세요.')
        if kind is not None:
            try:guard()
            except Exception as error:messagebox.showerror('Tracking',str(error),parent=win);return
        url=app.studio_config.get('viewer3d',{}).get('runtime_url','http://192.168.30.13:8000/runtime.html')
        busy=True
        for b in buttons:b.configure(state='disabled')
        def work():
            try:
                if kind is None:d=get_status(base_url(url),urllib.request.build_opener(urllib.request.ProxyHandler({})))
                else:d=set_tracking(url,kind,desired,guard)
                results.put((True,d,kind,desired))
            except Exception as error:results.put((False,str(error),kind,desired))
        threading.Thread(target=work,daemon=True,name='viewer-tracking').start()
    row=ttk.Frame(win);row.pack(pady=12)
    for col,(kind,label) in enumerate((('robot','로봇팔'),('amr','AMR'))):
        group=ttk.LabelFrame(row,text=label);group.grid(row=0,column=col,padx=10)
        for desired in (True,False):
            button=ttk.Button(group,text='ON' if desired else 'OFF',command=lambda k=kind,v=desired:start(k,v));button.pack(side='left',padx=5,pady=8);buttons.append(button)
    ttk.Button(win,text='상태 새로고침',command=start).pack()
    def poll():
        nonlocal busy
        if not win.winfo_exists():return
        try:
            ok,data,kind,desired=results.get_nowait();busy=False
            for b in buttons:b.configure(state='normal')
            if ok:
                flags=data['servo']['tracking'];status.set('로봇팔 Tracking '+('ON' if flags[0] else 'OFF')+'   |   AMR Tracking '+('ON' if flags[1] else 'OFF'))
                if kind:app.log('TRACKING',kind+' → '+('ON' if desired else 'OFF')+' 상태 확인')
            else:
                status.set('상태 확인 실패: '+data)
                if kind:messagebox.showerror('Tracking 전환 결과 확인',data,parent=win)
        except queue.Empty:pass
        win.after(150,poll)
    win.after(150,poll);start()
