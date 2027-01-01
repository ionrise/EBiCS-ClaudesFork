"""Lishui 1.8 offline checks. ADC envelope and averaged motor model, not a load test."""
import math,sys,csv,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"setup_app"))
import ion_lab as lab
ms=lab.ms
pi=math.pi

def sweep():
    # Physical phase current positive -> fewer counts. Delta is phase of voltage
    # minus phase of current. Use the actual sector/tie selection.
    f=lab.setup_model(973,18,36,{})
    for delta in range(0,181,5):
        worst=1e6
        margin=1e6
        for j in range(1440):
            x=2*pi*j/1440
            f.svpwm(round(1927*math.cos(x)),round(-1927*math.sin(x)))
            low,mid,hi=sorted(f.switchtime)
            assert low==0 and mid<=1770 and hi<=1926
            f.dyn_adc_state()
            pair=((0,1),(2,1),(0,2))[f.dyn_state-1]
            for ph in pair:
                c=math.cos(x-delta*pi/180-2*pi*ph/3)
                offset=lab.OFFSETS[ph]
                if abs(c)<1e-8:continue
                head=(offset-17 if c>0 else 4078-offset)
                worst=min(worst,head*.038/abs(c))
                margin=min(margin,(head-(39 if ph==1 else 6))*.038/abs(c))
        yield delta,round(worst,3),round(margin,3)

def dynamic(mode,hz,volts,amps,pi_gains,pct):
    # Positive rotation, angle known, 1 period delay. Hypothetical 10A return
    # bus allowance for regen only. Actual bike profile has regen disabled.
    fw=lab.setup_model(973,18,volts,dict(fw_current_max=315 if mode=="fw" else 0,
        fw_erpm=30000,fw_pct=pct,fw_battery_ma=10000,regen_max_ma=10000))
    fw.guard=fw.vector_aw=fw.tuned=True
    for p in (fw.pi_iq,fw.pi_id): p.gp,p.gi=pi_gains
    m=ms.Motor(.055,71e-6,.01106,w=2*pi*hz)
    fw.dth_acc=round(hz*ms.TS*2**32)
    fw.hall_rpm=hz*60
    start=min(fw.u_max,round(m.w*m.lam*3511/volts))
    fw.pi_iq.integral=fw.pi_iq.out=start<<10
    fw.u_q=fw.u_abs=start
    s,c=ms.sin_cos_q31(ms.wrap32(2**31+(fw.dth_acc>>2)))
    fw.svpwm(*ms.inv_park_q31(0,start,-s,c))
    fw.brake=int(mode=="regen")
    peak=0; weaken=0; cause="ok"; duty=0; held=[]
    for k in range(-400,11000):
        ia,ib,ic=m.phase_currents()
        a,b,rail,pair=lab.board_sample((ia,ib,ic),fw.switchtime)
        peak=max(peak,abs(ia),abs(ib),abs(ic))
        _,err=lab.oc_step(max(abs(a),abs(b),abs(a+b)),rail,973,0)
        if err:
            cause=err
            break
        fw.i_q_setpoint=(1-2*fw.brake)*max(0,min(round(amps/.038),973*k//4800))
        prev=fw.switchtime[:]
        fw.foc(a,b,ms.wrap32(int(m.theta/pi*2**31)+2**31))
        weaken=max(weaken,-fw.fw_id*.038)
        duty=max(duty,max(fw.switchtime)/ms.T_PWM)
        if k>=10000:held.append(m.iq)
        x,y,z=ms.leg_voltages(prev,volts)
        m.step((2*x-y-z)/3,(y-z)/math.sqrt(3),ms.TS)
    if not err and mode!="regen" and sum(held)<0: cause="uncommanded braking"
    if err and k<0: cause="imposed overspeed before command: "+cause
    return (mode,hz,volts,amps,*pi_gains,pct,cause,round(peak,2),round(weaken,2),
            round(sum(held)/len(held),2) if held and not err else "",round(k*ms.TS,4),round(duty,4))

def target_50_75(out):
    """Counterfactual steady current phasors, with the controller clamps removed in math only.
    Report clipping separately from voltage infeasibility and real power limits.
    """
    with (out/"DPWM-50-75.csv").open("w",newline="") as fp:
        w=csv.writer(fp)
        w.writerow("mode Hz peak_A Id_A Iq_A power_W req_V phase_shift_deg clipped_of_1440 voltage_limited_of_1440".split())
        for mode in ("drive","fw","regen"):
            for hz in (80,180,240,300,376,500):
                for peak in (30,50,75):
                    f=lab.setup_model(973,18,36,{})
                    d=-11.97 if mode=="fw" else 0
                    q=math.sqrt(peak**2-d**2)*(-1 if mode=="regen" else 1)
                    vd=.055*d-2*pi*hz*71e-6*q
                    vq=.055*q+2*pi*hz*(.01106+71e-6*d)
                    mag=math.hypot(vd,vq)
                    shift=math.atan2(vq,vd)-math.atan2(q,d)
                    clipped=limited=0
                    for j in range(1440):
                        x=2*pi*j/1440
                        u=min(1927,mag*3511/36)
                        f.svpwm(round(u*math.cos(x)),round(-u*math.sin(x)))
                        limited+=int(mag*3511/36>1927 or sorted(f.switchtime)[1]>=1769)
                        currents=[peak*math.cos(x-shift-2*pi*ph/3) for ph in range(3)]
                        clipped+=int(lab.board_sample(currents,f.switchtime)[2])
                    w.writerow([mode,hz,peak,d,round(q,3),round(1.5*(vd*d+vq*q),1),round(mag,3),
                                round(math.degrees(shift),2),clipped,limited])

if __name__=="__main__":
    out=Path(sys.argv[1])
    target_50_75(out)
    with (out/"DPWM-range.csv").open("w",newline="") as fp:
        w=csv.writer(fp);w.writerow(["voltage_minus_current_deg","adc_only_peak_A","with_idle_noise_allowance_A"])
        w.writerows(sweep())
    with (out/"DPWM-drive.csv").open("w",newline="") as fp:
        w=csv.writer(fp);w.writerow("mode Hz V request_A P I fw_pct status peak_A max_fw_A end_mean_iq_A elapsed_s max_duty".split())
        for gains,pct in [((102,5),75),((107,6),90)]:
            for mode in ["drive","fw","regen"]:
                for hz in [80,180,240,270,300,376,500]:
                    for amps in [10,30]:
                        w.writerow(dynamic(mode,hz,36,amps,gains,pct));fp.flush()

    with (out/"DPWM-wheel.csv").open("w",newline="") as fp:
        w=csv.writer(fp);w.writerow("V P I fw_pct fw_limit_A reapply peak_Hz max_phase_A max_fw_A max_battery_A trip_ms".split())
        for gains,pct in [((102,5),75),((107,6),90)]:
            for fw in (0,12):
                for release in (False,True):
                    for volts in (33,36,42):
                        pr=dict(lab.core.default_settings(),display="IONRISE",sensorless=False,
                            phase_current_a=36.974,battery_current_a=17.5 if pct==75 else 18,
                            fw_current_a=fw,fw_ramp_ms=500,fw_erpm=30000,fw_voltage_pct=pct,
                            fw_battery_a=10,abs_current_a=37.582)
                        inputs=dict(lab.TRIP376,V=volts,Kp=gains[0],Ki=gains[1],A=36.974,Ramp=200 if pct==75 else 300)
                        data,_,trip=lab.run376(True,profile=pr,inputs=inputs,reapply=release)
                        w.writerow([volts,*gains,pct,fw,int(release),
                            *[round(max(row[k] for row in data),3) for k in ("Hz","phase","weakening","battery")],trip])
                        fp.flush()
