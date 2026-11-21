"""Floating one-touch launcher for the existing departure sequence."""
import math
import tkinter as tk


def link_busy(app):
    link=getattr(app,'_departure_link',None)
    thread=getattr(link,'thread',None)
    return bool(thread and thread.is_alive())


def show_start_popup(app):
    previous=getattr(app,'_link_start_popup',None)
    if previous is not None and previous.winfo_exists():
        previous.deiconify();previous.lift();return previous
    win=tk.Toplevel(app);app._link_start_popup=win
    transparent='#ff00fe'
    win.title('자동 연동 Start');win.geometry('260x250');win.resizable(False,False)
    win.overrideredirect(True)
    win.configure(bg=transparent);win.attributes('-topmost',True)
    # Windows colour-key transparency removes the rectangular window background.
    win.attributes('-transparentcolor',transparent)
    topmost=tk.BooleanVar(win,value=True)
    canvas=tk.Canvas(win,width=260,height=250,bg=transparent,highlightthickness=0,takefocus=True)
    canvas.pack(fill='both',expand=True)
    from .link_repeat import LinkRepeat
    repeat=getattr(app,'_link_repeat',None)
    if repeat is None:repeat=LinkRepeat(app);app._link_repeat=repeat
    repeats=tk.IntVar(win,value=getattr(app,'_link_repeat_count',1))
    pressed=False;launching=False;job=None;drag_start=None;dragged=False
    def paint(down=False):
        canvas.delete('all');busy=launching or repeat.active or link_busy(app)
        canvas.configure(cursor='arrow' if busy else 'hand2')
        canvas.create_oval(35,40,235,240,fill='#bac5d0',outline='')
        canvas.create_oval(30,24,230,224,fill='#123d27' if not busy else '#53616c',outline='#ffffff',width=3)
        offset=7 if down else 0
        for i in range(28):
            color=('#%02x%02x%02x'%(29+i//2,112+i*2,63+i)) if not busy else '#7b8b98'
            canvas.create_oval(35+i*.65,29+offset+i*.65,225-i*.65,213+offset-i*.65,
                               fill=color,outline='')
        canvas.create_arc(46,38+offset,214,201+offset,start=35,extent=110,style='arc',outline='#a6efba',width=3)
        canvas.create_text(130,115+offset,text='Start',fill='white',font=('Segoe UI',30,'bold'))
        caption=(f'{repeat.current}/{repeat.total}회 · 정합 중' if getattr(repeat,'preparing',False) else f'{repeat.current}/{repeat.total}회') if repeat.active else '중단 · 우클릭 상태 확인' if repeat.message.startswith('반복 중단') else f'{repeats.get()}회 반복'
        canvas.create_text(130,153+offset,text=caption,fill='white',font=('맑은 고딕',10,'bold'))
        elapsed=int(repeat.elapsed());minutes,seconds=divmod(elapsed,60)
        canvas.create_text(130,177+offset,text=f'{minutes:02d}:{seconds:02d}',fill='#e4ffed',font=('Consolas',14,'bold'))
    def inside(event):return math.hypot(event.x-130,event.y-124)<=96
    def launch():
        nonlocal launching
        if launching or repeat.active or link_busy(app):return
        launching=True;paint(True)
        try:
            app.guarded(lambda:repeat.start(repeats.get()))
        finally:
            launching=False
            if win.winfo_exists():paint()
    def press(event):
        nonlocal pressed,drag_start,dragged
        drag_start=(event.x_root,event.y_root,win.winfo_x(),win.winfo_y());dragged=False
        pressed=inside(event) and not repeat.active and not link_busy(app)
        if pressed:canvas.focus_set();paint(True)
    def release(event):
        nonlocal pressed
        run=pressed and inside(event) and not dragged;pressed=False;paint()
        if run:launch()
    def drag(event):
        nonlocal dragged
        if drag_start is None:return
        x,y,wx,wy=drag_start;dx,dy=event.x_root-x,event.y_root-y
        if dragged or math.hypot(dx,dy)>=6:
            dragged=True;win.geometry(f'{wx+dx:+d}{wy+dy:+d}')
    canvas.bind('<ButtonPress-1>',press);canvas.bind('<ButtonRelease-1>',release)
    canvas.bind('<B1-Motion>',drag)
    canvas.bind('<Return>',lambda event:launch());canvas.bind('<space>',lambda event:launch())
    def update():
        nonlocal job
        if not win.winfo_exists():return
        if not pressed:paint()
        job=win.after(250,update)
    def close():
        if job is not None:win.after_cancel(job)
        if repeat.active:repeat.cancel()
        app._link_start_popup=None;win.destroy()
    menu=tk.Menu(win,tearoff=False)
    menu.add_checkbutton(label='항상 위',variable=topmost,
                         command=lambda:win.attributes('-topmost',topmost.get()))
    choices=tk.Menu(menu,tearoff=False)
    def choose(value):
        if repeat.active:return
        repeats.set(value);app._link_repeat_count=value;paint()
    for count in (1,2,3,5,10,20):
        choices.add_radiobutton(label=f'{count}회',variable=repeats,value=count,command=lambda n=count:choose(n))
    def custom():
        if repeat.active:return
        from tkinter import simpledialog
        value=simpledialog.askinteger('반복 횟수','전체 동작 반복 횟수 (1~100회)',parent=win,minvalue=1,maxvalue=100,initialvalue=repeats.get())
        if value is not None:choose(value)
    choices.add_command(label='직접 입력…',command=custom)
    menu.add_cascade(label='반복 횟수',menu=choices)
    confidence=tk.IntVar(win,value=round(getattr(app,'_link_confidence_threshold',.79)*100))
    confidence_menu=tk.Menu(menu,tearoff=False)
    def choose_confidence(value):
        if repeat.active:
            from tkinter import messagebox
            messagebox.showinfo('출발 기준','진행 중인 반복을 중지한 뒤 기준을 변경하세요.',parent=win)
            confidence.set(round(getattr(app,'_link_confidence_threshold',.79)*100));return
        app._link_confidence_threshold=value/100
        app.log('REPEAT',f'사용자 출발 신뢰도 기준 선택: {value}% · 실제 재추정/라이다 정합 검증 유지')
    for value in (85,80,79,75):
        confidence_menu.add_radiobutton(label=f'{value}%',variable=confidence,value=value,command=lambda v=value:choose_confidence(v))
    menu.add_cascade(label='출발 신뢰도 기준 (기본 79%)',menu=confidence_menu)
    menu.add_command(label='반복 중지 (다음 회차 차단)',command=repeat.cancel)
    menu.add_command(label='상태 확인',command=lambda:__import__('tkinter.messagebox',fromlist=['showinfo']).showinfo('반복 상태',repeat.message or '대기 중',parent=win))
    menu.add_command(label='main3 후 main4 + LM2 복귀 병행',state='disabled')
    menu.add_command(label='드래그하여 이동 · 클릭하여 실행',state='disabled')
    menu.add_separator();menu.add_command(label='닫기',command=close)
    def context_menu(event):
        try:menu.tk_popup(event.x_root,event.y_root)
        finally:menu.grab_release()
    canvas.bind('<Button-3>',context_menu)
    win.protocol('WM_DELETE_WINDOW',close);update()
    return win
