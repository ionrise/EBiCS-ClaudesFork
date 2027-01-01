"""Offline traction sensitivity study only. No target access, no firmware outputs."""
import csv,math,sys
from pathlib import Path
from dpwm_bench import lab,ms,pi

def simulate(case,hz,weak,volts=36,angle=0,initial=0):
    # Measured 1.8 zero offsets. Compare with hypothetical analog front end.
    changed=case!="1.8"
    offsets=(2048,)*3 if case in ("centred","bias_test") else (1012,1041,1063)
    r=round(50/.038) if changed else 973
    trip=math.floor(75/.038) if changed else 989
    f=lab.setup_model(r,17.5,volts,dict(fw_current_max=315 if weak else 0,
            fw_battery_ma=10000,fw_erpm=30000,fw_pct=75))
    f.guard=f.vector_aw=f.tuned=True
    if changed: f.bench_vector_cap=r
    if case=="taper": f.bench_vector_cap=round(max(30,min(50,50-(hz-40)*.5))/.038)
    for p in (f.pi_iq,f.pi_id): p.gp,p.gi=102,5
    m=ms.Motor(.055,71e-6,.01106,w=2*pi*hz,theta=math.radians(initial))
    f.dth_acc=round(hz*ms.TS*2**32)
    f.hall_rpm=hz*60
    if case=="angle_scan": f.theta_old=ms.wrap32(2**31+round(initial*2**32/360)-f.dth_acc)
    f.u_q=f.u_abs=min(f.u_max,round(m.w*m.lam*3511/volts))
    f.pi_iq.integral=f.pi_iq.out=f.u_q<<10
    s,c=ms.sin_cos_q31(ms.wrap32(2**31+round(initial*2**32/360)+(f.dth_acc>>2)))
    f.svpwm(*ms.inv_park_q31(0,f.u_q,-s,c))
    held=[]; peak=0; weaken=0; minrail=4096; ramp=0
    status="complete"
    stress=case in ("taper","bias_test","angle_scan")
    for k in range(-400,5200 if stress else 12600):
        currents=m.phase_currents()
        a,b,rail,pair=lab.board_sample(currents,f.switchtime,offsets)
        for i in ((0,1),(2,1),(0,2))[pair-1]:
            raw=offsets[i]-round(currents[i]/.038)
            minrail=min(minrail,raw,4095-raw)
        peak=max(peak,max(map(abs,currents)))
        if rail or max(abs(a),abs(b),abs(a+b))>trip:
            status=("ADC rail" if rail else "peak trip")+(" on release" if k>=12000 else " before request" if k<0 else " during traction")
            break
        ramp=min(r<<16,ramp+((r<<16)//3200)) if 0<=k<12000 else 0
        f.i_q_setpoint=ramp>>16
        prev=f.switchtime[:]
        error=angle if k>=4200 else 0
        f.foc(a,b,ms.wrap32(int(m.theta/pi*2**31)+2**31+round(error*2**32/360)))
        if f.pi_iq.setpoint!=ramp>>16: ramp=f.pi_iq.setpoint<<16
        weaken=max(weaken,-f.fw_id*.038)
        if (not stress and 11000<=k<12000) or (stress and 3200<=k<4200):
            held.append((m.iq,math.hypot(m.iq,m.id),sum(i*s for i,s in zip(currents,prev))/ms.T_PWM))
        x,y,z=ms.leg_voltages(prev,volts)
        m.step((2*x-y-z)/3,(y-z)/math.sqrt(3),ms.TS)
    means=[round(sum(col)/len(col),2) for col in zip(*held)] if len(held)==1000 else [""]*3
    return [case,volts,hz,int(weak),angle,status,round(1000*k*ms.TS,2),*means,round(peak,2),round(weaken,2),minrail]

if __name__=="__main__" and "--angles" in sys.argv:
    with Path(sys.argv[1]).open("w",newline="") as fp:
        w=csv.writer(fp)
        w.writerow("rotor_start_deg case V Hz fw_enabled angle_step_deg result end_ms pre_step_Iq_A pre_step_vector_A pre_step_DC_A peak_phase_A max_Id_command_A min_rail_counts".split())
        for hz in (40,80,240):
            for initial in range(0,360,30):
                for step in (0,-15,15):
                    w.writerow([initial,*simulate("angle_scan",hz,hz==240,36,step,initial)]);fp.flush()
elif __name__=="__main__" and "--stress" in sys.argv:
    with Path(sys.argv[1]).open("w",newline="") as fp:
        w=csv.writer(fp)
        w.writerow("case V Hz fw_enabled angle_step_deg result end_ms pre_step_Iq_A pre_step_vector_A pre_step_DC_A peak_phase_A max_Id_command_A min_rail_counts".split())
        for case in ["taper","bias_test"]:
            for hz in [10,20,40,50,60,80,240]:
                for angle in [-30,-15,15,30]:
                    w.writerow(simulate(case,hz,hz==240,36,angle));fp.flush()
elif __name__=="__main__":
    with Path(sys.argv[1]).open("w",newline="") as fp:
        w=csv.writer(fp)
        w.writerow("case V Hz fw_enabled angle_step_deg result end_ms held_Iq_A held_vector_A held_DC_A peak_phase_A max_Id_command_A min_rail_counts".split())
        for case in ["candidate","1.8","centred"]:
            for weak in [False,True]:
                for hz in [10,40,60,80,100,180,240,270,300]:
                    w.writerow(simulate(case,hz,weak));fp.flush()
        for v in [33,36,42]:
            for hz in [40,80]:
                for angle in [-15,15]:
                    w.writerow(simulate("candidate",hz,False,v,angle));fp.flush()
