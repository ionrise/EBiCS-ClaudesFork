"""Tk views for Lishui diagnostics. No hardware access on page entry."""
import math
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from pathlib import Path
import ion_lab as lab

BLUE, RED, GREEN = "#1f6feb", "#ba2833", "#14754b"
PALETTE = ("#4ce6db", "#ffae6b", "#aca8ff", "#ff7389", "#c9ef88")
MUTED = "#586a7d"


class Plot(tk.Canvas):
    def __init__(self, parent):
        super().__init__(parent, bg="#101c2b", highlightthickness=0, height=180, width=260)
        self.rows = []
        self.bind("<Configure>", self.draw)
        self.bind("<Motion>", self.cursor)
        self.bind("<Leave>", lambda e:self.delete("cursor"))
        self.bind("<MouseWheel>", self.zoom)
        self.bind("<Double-Button-1>", self.reset)

    def set(self, rows, panels):
        self.rows, self.panels = rows, panels
        self.reset()

    def reset(self, event=None):
        self.lo, self.hi = 0, len(self.rows)-1
        self.draw()

    def index(self, x):
        return min(self.hi,max(self.lo,round(self.lo+(self.hi-self.lo)*(x-self.left)/self.width)))

    def zoom(self, e):
        if len(self.rows)<3:
            return
        k = self.index(e.x)
        f = .6 if e.delta>0 else 1.7
        span = min(len(self.rows)-1,max(2, round((self.hi-self.lo)*f)))
        self.lo = min(len(self.rows)-1-span,max(0,k-round((k-self.lo)*f)))
        self.hi = self.lo+span
        self.draw()
        self.cursor(e)

    def draw(self, event=None):
        self.delete("all")
        if not self.rows:
            self.create_text(self.winfo_width()/2,self.winfo_height()/2,
                text="No trace loaded", fill="#9bafc3",font=("Segoe UI",12))
            return
        self.left = 65
        self.width = max(10,self.winfo_width()-100)
        self.bottom = max(100,self.winfo_height()-30)
        n = max(1,self.hi-self.lo)
        self.x = lambda k:self.left+(k-self.lo)*self.width/n
        self.ys = []
        for j,(unit,keys) in enumerate(self.panels):
            h = (self.bottom-22)/len(self.panels)
            top = 23+j*h+20
            bot = 23+(j+1)*h-8
            values = [r[key] for r in self.rows[self.lo:self.hi+1] for key in keys if r.get(key) is not None]
            low,high = min([0]+values),max([.01]+values)
            pad = (high-low)*.08
            low,high = low-pad,high+pad
            y = lambda v,a=low,b=high,t=top,u=bot:u-(v-a)*(u-t)/(b-a)
            self.ys.append(y)
            self.create_text(12,top-12,text=unit,anchor="w",fill="#b1c6df")
            for tick in range(5 if h>145 else 3):
                value = low+(high-low)*tick/(4 if h>145 else 2)
                self.create_line(self.left,y(value),self.left+self.width,y(value),fill="#24384e")
                self.create_text(self.left-7,y(value),text=f"{value:.2f}" if abs(value)<1 else f"{value:.1f}",anchor="e",fill="#abc0d5")
            self.create_line(self.left,y(0),self.left+self.width,y(0),fill="#47627f")
            for c,key in enumerate(keys):
                self.create_text(self.left+c*max(80,self.width/len(keys)),top-12,text=key,
                                 anchor="w",fill=PALETTE[c],font=("Segoe UI Semibold",9))
                pts = []
                for k in range(self.lo,self.hi+1):
                    v = self.rows[k].get(key)
                    if v is not None:
                        if pts and key in ("hall","mode"):
                            pts.extend((self.x(k),pts[-1]))
                        pts.extend((self.x(k),y(v)))
                if len(pts)>=4:
                    self.create_line(*pts,fill=PALETTE[c],width=1.6,dash=(5,4) if key.startswith(("Auto ", "After ")) else ())
                elif pts:
                    self.create_oval(pts[0]-2,pts[1]-2,pts[0]+2,pts[1]+2,fill=PALETTE[c])
        for tick in range(6):
            k = self.lo+round(tick*n/5)
            if k>self.hi:
                break
            self.create_line(self.x(k),38,self.x(k),self.bottom-7,dash=(1,6),fill="#40536a")
            if tick and k==self.lo+round((tick-1)*n/5):
                continue
            self.create_text(self.x(k),self.bottom+12,text=f"{self.rows[k]['ms']:.2f}",fill="#bbcbe2")
        self.create_text(14,self.bottom+12,text="ms",fill="#bbcbe2",anchor="w")
        zero = next((k for k in range(self.lo,self.hi+1) if abs(self.rows[k]['ms'])<1e-8),None)
        if zero is not None:
            self.create_line(self.x(zero),23,self.x(zero),self.bottom-6,dash=(4,3),fill="#ff7280")

    def cursor(self,e):
        if not self.rows:
            return
        k = self.index(e.x)
        row = self.rows[k]
        self.delete("cursor")
        self.create_line(self.x(k),24,self.x(k),self.bottom,fill="white",tags="cursor")
        parts = [f"{row['ms']:+.3f} ms"]
        for j,(_,keys) in enumerate(self.panels):
            for c,key in enumerate(keys):
                if row.get(key) is None:
                    continue
                x,y = self.x(k),self.ys[j](row[key])
                self.create_oval(x-3,y-3,x+3,y+3,fill=PALETTE[c],tags="cursor")
                parts.append(f"{key} {row[key]:.2f}")
        self.create_text(12,11,anchor="w",text="    ".join(parts),fill="white",tags="cursor",font=("Segoe UI",9))


class Base(ttk.Frame):
    def __init__(self, parent, app, title):
        super().__init__(parent,padding=(20,15))
        self.app = app
        self.rows = []
        self.busy = False
        bar = ttk.Frame(self)
        bar.pack(fill="x")
        ttk.Label(bar,text=title,style="H1.TLabel").pack(side="left")
        self.export = ttk.Button(bar,text="Export CSV",command=self.save,state="disabled")
        self.export.pack(side="right")
        ttk.Label(bar,text="Wheel to zoom   /   Double-click to reset",style="Muted.TLabel").pack(side="right",padx=12)
        self.note = ttk.Label(self,foreground=MUTED,wraplength=730)
        self.note.pack(anchor="w",pady=(3,8))

    def on_hide(self):
        pass

    def save(self):
        p = filedialog.asksaveasfilename(defaultextension=".csv",filetypes=[("CSV","*.csv")])
        if p:
            try:
                lab.save_csv(p,self.rows)
            except OSError as exc:
                messagebox.showerror("Export",str(exc))

    def work(self, job, done):
        if self.busy:
            return
        self.busy = True
        self.note.configure(text="Working ...",foreground=MUTED)
        for b in self.buttons:
            b.state(["disabled"])
        def finish(result):
            if not self.winfo_exists():
                return
            self.busy = False
            for b in self.buttons:
                b.state(["!disabled"])
            if isinstance(result,Exception):
                self.note.configure(text=str(result),foreground=RED)
            else:
                done(result)
        self.app.bg(job,finish)


class ScopePage(Base):
    def __init__(self,parent,app):
        super().__init__(parent,app,"Oscilloscope")
        self.note.configure(text="Read a controller or open a saved capture. Opening this page does not arm the scope.")
        self.buttons = []
        bar = ttk.Frame(self)
        bar.pack(fill="x")
        for text,cmd in [("Read",0),("Arm",1),("Trigger",2),("Open CSV",3),("Trip 1",4)]:
            b = ttk.Button(bar,text=text,style="Accent.TButton" if not cmd else "TButton",
                           command=lambda c=cmd:self.action(c),width=8)
            b.pack(side="left",padx=(0,4))
            self.buttons.append(b)
        self.rate = ttk.Combobox(bar,state="readonly",width=12,
            values=[f"{n}x   {n*256*lab.ms.TS*1000:.0f} ms" for n in (1,2,4,8,16,32,64)])
        self.rate.current(3)
        self.rate.pack(side="right")
        line = ttk.Frame(self)
        line.pack(fill="x",pady=(8,5))
        self.source = ttk.Label(line,text="No capture",foreground=MUTED)
        self.source.pack(side="left")
        self.view = ttk.Combobox(line,state="readonly",width=16,values=["Angle","Hall + mode","Observer %","Raw counts"])
        self.view.current(0)
        self.view.pack(side="right")
        self.view.bind("<<ComboboxSelected>>",lambda e:self.display())
        self.plot = Plot(self)
        self.plot.pack(fill="both",expand=True)
        self.info = ttk.Label(self,style="Muted.TLabel",wraplength=740)
        self.info.pack(anchor="w",pady=(6,0))
        self.info.configure(text="0 ms = trigger sample. Time is sampled PWM time and can skip coasting pauses.")

    def on_show(self):
        pass

    def action(self,cmd):
        rate = int(self.rate.get().split("x")[0])
        cal = lab.core.cal_i_ma(self.app.settings["cal_i"])
        if cmd>=3:
            demo = cmd==4
            path = Path(__file__).with_name("trip1.csv") if demo else filedialog.askopenfilename(filetypes=[("Scope CSV","*.csv")])
            if not path:
                return
            try:
                rows = lab.read_csv(path,8 if demo else rate,38 if demo else cal)
            except (OSError,ValueError,TypeError,lab.csv.Error) as e:
                messagebox.showerror("Capture",str(e))
                return
            self.note.configure(text="PI1   /   First overcurrent   /   Unloaded wheel" if demo else
                                "Offline CSV. Legacy files use the selected interval and profile current scale.",foreground=MUTED)
            self.info.configure(text="0 ms = trigger sample. PWM pauses may be missing. Iq and Id are filtered, not peak phase currents.")
            self.show_rows(rows,Path(path).name)
            return
        if cmd==1 and not messagebox.askyesno("Arm scope","Replace the capture in controller RAM? Export any needed trace first.",default="no"):
            return
        st = self.app.stlink
        def done(result):
            label,actual,rows,trips = result
            self.note.configure(text=label+"   /   Read again to refresh",foreground=GREEN)
            self.rate.set(f"{actual}x   {actual*256*lab.ms.TS*1000:.0f} ms")
            self.info.configure(text="\n".join(trips) or "No PI2 trip data. PWM pauses can be absent from the time axis.")
            if rows:
                self.show_rows(rows,"Controller")
            else:
                self.source.configure(text="No frozen trace")
                self.rows = []
                self.plot.set([],[])
                self.export.state(["disabled"])
        self.work(lambda:lab.acquire(st,cmd,rate,cal),done)

    def show_rows(self,rows,name):
        self.rows = rows
        self.source.configure(text=f"{name[:28]}   /   {len(rows)} samples   /   {rows[0]['decim']:g}x   /   {rows[0]['mA_count']:g} mA/count")
        self.export.state(["!disabled"])
        self.view.configure(values=(["Angle","Hall + mode","Observer %","Raw counts"] if "hall" in rows[0] else ["Angle","Uq","Raw counts"]))
        self.view.current(0)
        self.display()

    def display(self):
        if not self.rows:
            return
        v = self.view.get()
        lower = {"Hall + mode":("code",["hall","mode"]),"Observer %":("%",["weight_pct"]),
                 "Uq":("counts",["u_q"])}.get(v,("deg",["angle_deg"]))
        self.plot.set(self.rows,[("counts",["i_q","i_d"]) if v=="Raw counts" else ("A",["Iq","Id"]),lower])


class SimPage(Base):
    fields = [("R","R (mΩ)",55,1,2000),("L","L (µH)",71,1,10000),
              ("Flux","Flux (mWb)",10.46,.01,200),("V","Bus (V)",33.2,5,120),
              ("Hz","Speed (Hz el.)",120,0,500),("A","Step (A)",10,0,100),
              ("Ramp","Ramp (ms)",300,0,2000),("Angle","Angle (°)",0,-180,180),
              ("Kp","Kp",106,1,20000),("Ki","Ki",5,1,2000)]

    def __init__(self,parent,app):
        super().__init__(parent,app,"Motor simulator")
        self.vars = {}
        self.profile = None
        form = ttk.Frame(self)
        form.pack(fill="x")
        for j,(key,label,val,_,_) in enumerate(self.fields):
            col = j%5
            form.columnconfigure(col,weight=1)
            ttk.Label(form,text=label,foreground=MUTED).grid(row=(j//5)*2,column=col,sticky="w")
            v = self.vars[key] = tk.StringVar(value=str(val))
            ttk.Entry(form,textvariable=v,width=9).grid(row=(j//5)*2+1,column=col,sticky="ew",padx=(0,8),pady=(1,5))
        bar = ttk.Frame(self)
        bar.pack(fill="x",pady=(2,6))
        self.buttons = []
        for name,action in [("Compare PI",self.run),("PI2 example",self.example),("Angle +60°",self.jump),("95% Hz",self.headroom),("Trip 107/6",self.trip107)]:
            b = ttk.Button(bar,text=name,command=action,style="TButton" if self.buttons else "Accent.TButton")
            b.pack(side="left",padx=(0,6))
            self.buttons.append(b)
        cases = ttk.Frame(self)
        cases.pack(fill="x",pady=(0,4))
        ttk.Label(cases,text="Profile",foreground=MUTED).pack(side="left")
        for label,mode in [("Free wheel","free"),("Reapply","reapply"),("Forced 376 Hz","forced"),("Original 36 V","history")]:
            button = ttk.Button(cases,text=label,command=lambda m=mode:self.trip376(m))
            button.pack(side="left",padx=5)
            self.buttons.append(button)
        self.view = ttk.Combobox(bar,state="readonly",values=["Phase peaks","ADC peaks","Iq / Id","Battery","Duty %","Weakening"],width=14)
        self.view.pack(side="right")
        self.view.current(0)
        self.view.bind("<<ComboboxSelected>>",lambda e:self.display())
        self.stats = ttk.Label(self,foreground=MUTED)
        self.stats.pack(anchor="w",pady=(0,5))
        self.plot = Plot(self)
        self.plot.pack(fill="both",expand=True)
        ttk.Label(self,style="Muted.TLabel",wraplength=725,
          text="Compare PI uses ideal angle. Trip 107/6 replays estimated ripple. Free wheel and Reapply start at 80 Hz with estimated inertia. Forced speed uses an external ramp. Original 36 V uses the historical 28/18 A setup.").pack(anchor="w",pady=(5,0))

    def on_show(self):
        s = self.app.settings
        key = self.app.profiles.name,s['phase_current_a'],s['battery_current_a'],s['current_ramp_ms'],s['cal_i'],lab.core.battery_mv(s)[1]/1000,tuple(sorted((lab.board_options(s) or {}).items())),s.get('manual_current_pi'),s.get('p_iq'),s.get('i_iq'),s.get('gear_ratio')
        if self.profile != key:
            self.profile = key
            if lab.core.manual_pi(s):
                self.vars["Kp"].set(str(s["p_iq"]))
                self.vars["Ki"].set(str(s["i_iq"]))
            self.vars['Ramp'].set(str(key[3]))
            self.vars['A'].set(str(min(10,float(key[1]))))
            self.rows = []
            self.plot.set([],[])
            self.export.state(["disabled"])
            self.stats.configure(text="")
            self.note.configure(text=f"{key[0]}   /   {key[1]} A phase   /   {key[2]} A battery   /   PI2 example motor",foreground=MUTED)
            if not self.busy:
                self.run()

    def example(self):
        for k,_,v,_,_ in self.fields:
            self.vars[k].set(str(v))
        self.vars["Kp"].set("110")
        self.vars["Ki"].set("6")
        self.vars["A"].set(str(min(10,float(self.profile[1]))))
        self.run()

    def jump(self):
        self.vars["Angle"].set("60")
        self.run()

    def headroom(self):
        self.run(use_margin=True)

    def trip107(self):
        for k,val in lab.TRIP107.items():
            self.vars[k].set(str(val))
        self.run(replay=True)

    def trip376(self,mode):
        self.run(scenario=mode)

    def run(self,use_margin=False,replay=False,scenario=None):
        profile = self.profile
        settings = self.app.settings.copy()
        options=lab.board_options(settings)
        dynamic=scenario and scenario!="history"
        try:
            if dynamic and options is None:
                raise ValueError("Select an IONRISE Hall profile for this scenario.")
            if lab.core.cal_i_ma(profile[4]) != lab.ms.CAL_I:
                raise ValueError("This PI model requires the 38 mA/count calibration.")
            v = {}
            for k,label,_,lo,hi in self.fields:
                val = float(self.vars[k].get().strip().replace(",","."))
                if not lo<=val<=hi or (k in ("Kp","Ki","Ramp") and not val.is_integer()):
                    raise ValueError(f"{label} must be {lo} to {hi}. Use integers for PI and ramp.")
                v[k]=val
            if scenario=="history":
                v=dict(lab.TRIP376)
            needed,available,maxhz = lab.operating_point(v)
            if use_margin:
                if maxhz <= 0:
                    raise ValueError("Current request exceeds available voltage even at rest.")
                v["Hz"] = min(500,math.floor(maxhz*.95))
                self.vars["Hz"].set(str(v["Hz"]))
                needed,available,maxhz = lab.operating_point(v)
        except ValueError as exc:
            self.note.configure(text=str(exc),foreground=RED)
            return
        names = ["Before","After"] if replay or scenario else ["Manual","Auto"]
        def job():
            if dynamic:
                return [lab.run376(free=scenario!="forced",profile=settings,inputs=v,
                        reapply=scenario=="reapply",fw_settings=opts)
                        for opts in (dict(options,fw_current_max=0),options)]
            if scenario:
                return [lab.run376(free=False,guard=g) for g in (False,True)]
            if replay:
                return [lab.simulate(v,float(profile[1]),float(profile[2]),replay=True,legacy=old)
                        for old in (True,False)]
            return [lab.simulate(v,float(profile[1]),float(profile[2]),auto,profile[5],options=options) for auto in (False,True)]
        def done(pair):
            if profile != self.profile:
                self.run()
                return
            desc = []
            vector_limit=min(789*.038,float(profile[1])) if dynamic else 28
            for name,(rows,gains,trip) in zip(names,pair):
                if dynamic:
                    name="FW off" if name=="Before" else "Profile"
                cause=rows[-1].get("cause","")
                peak = max(x["phase"] for x in rows)
                if scenario:
                    vector = max(x["vector"] for x in rows)
                    hz = rows[-1]["Hz"]
                    status = f"TRIP {cause}" if trip is not None else ("over vector target" if vector>vector_limit+.01 else "no trip")
                    desc.append(f"{name}   {hz:.1f} Hz end   /   {peak:.2f} A phase peak   /   {vector:.2f} A vector   /   {status}")
                    continue
                if trip is not None and trip<0:
                    status = "TRIP before replay" if replay else f"TRIP before step ({trip+35:.3f} ms after start)"
                elif trip is not None:
                    status = f"TRIP {cause} {trip:.3f} ms"
                else:
                    status = "voltage limited" if needed>available else "no trip"
                desc.append(f"{name}   {gains[0]}/{gains[1]}    {peak:.2f} A peak    {status}")
            self.stats.configure(text="\n".join(desc),foreground=RED if any(x[2] is not None for x in pair) else GREEN)
            bus = max(v["V"],profile[5])
            excess = needed > available
            line = (f"{v['Hz']:g} Hz el.   /   {v['A']:g} A   /   Phase {needed:.2f} V required, {available:.2f} V available"
                    + ("   /   Estimated ripple, 33.8 V" if replay else f"   /   Auto PI at {bus:g} V"))
            line += (f"\n{'VOLTAGE LIMIT' if excess else 'Estimated ceiling'}   {maxhz:.1f} Hz at Id = 0. "
                     + ("PI cannot supply the missing voltage. Try 95% Hz." if excess else f"{profile[0]}   /   {v['Angle']:g}° error"))
            if scenario:
                line = ("Free wheel, estimated inertia" if scenario=="free" else "Forced speed, external drive to 376 Hz")
                if dynamic:
                    mode={"free":"Free wheel","reapply":"120 ms release, 1 A equivalent drag","forced":"External ramp to 376 Hz"}[scenario]
                    line=f"{mode} / {v['V']:g} V / {profile[0]} / {options['fw_erpm']} eRPM / {settings['fw_current_a']} A Id / battery ≤ {min(10,float(profile[2]),settings['fw_battery_a'] or 10):g} A during weakening"
                else:
                    line += " / Historical 36 V, 107/6, 28/18 A, weakening off."
                excess = pair[1][2] is not None or any(x["vector"]>vector_limit+.01 for x in pair[1][0])
                self.stats.configure(foreground=RED if excess else MUTED)
            if not scenario and not replay and options:
                line += f" / {options['fw_erpm']} eRPM / {settings['fw_current_a']} A Id"
            self.note.configure(text=line,foreground=RED if excess else MUTED)
            by_time = {}
            for name,(rows,_,_) in zip(names,pair):
                for r in rows:
                    x = by_time.setdefault(r["ms"],dict(ms=r["ms"],request=r["request"],limit=r["limit"]))
                    for k in ("phase","ADC","Iq","Id","battery","duty","Hz","vector","command","weakening","pair","cause"):
                        if k not in r:
                            continue
                        x[name+" "+k] = r[k]
            keys = list(dict.fromkeys(k for row in by_time.values() for k in row))
            if dynamic:
                for row in by_time.values():
                    for key in list(row):
                        if key.startswith(("Before ","After ")):
                            row[key.replace("Before ","Off ").replace("After ","Profile ")]=row.pop(key)
                keys=list(dict.fromkeys(k for row in by_time.values() for k in row))
            self.rows = [{k:by_time[t].get(k) for k in keys} for t in sorted(by_time)]
            self.export.state(["!disabled"])
            self.display()
        self.work(job,done)

    def display(self):
        if not self.rows:
            return
        view = self.view.get()
        keys = {"Phase peaks":["Manual phase","Auto phase","limit"],"ADC peaks":["Manual ADC","Auto ADC","limit"],"Weakening":["Manual weakening","Auto weakening"],"Iq / Id":["Manual Id","Auto Id"],
                "Battery":["Manual battery","Auto battery"],"Duty %":["Manual duty","Auto duty"]}[view]
        iq = ["Manual Iq","Auto Iq","request"]
        if "Off Iq" in self.rows[0]:
            iq,keys = ([k.replace("Manual ","Off ").replace("Auto ","Profile ") for k in group]
                       for group in (iq,keys))
        if "Before Iq" in self.rows[0]:
            iq,keys = ([k.replace("Manual ","Before ").replace("Auto ","After ") for k in group]
                       for group in (iq,keys))
        self.plot.set(self.rows,[("A",iq),("%" if view=="Duty %" else "A",keys)])
