/*
 * FOC.c
 *
 *  Created on: 25.01.2019
 *      Author: Stancecoke
 */
#include "main.h"
#include "config.h"
#include "FOC.h"
#include "stm32f1xx_hal.h"
#include <arm_math.h>

extern int32_t i32_dtheta;   //electrical angle advance per FOC cycle (q31), main.c

#include "sensorless.h"

//q31_t	T_halfsample = 0.00003125;
//q31_t	counterfrequency = 64000000;
//q31_t	U_max = (1/_SQRT3)*_U_DC;
q31_t	temp1=0;
q31_t	temp2=0;
q31_t	temp3=0;
q31_t	temp4=0;
q31_t	temp5=0;
q31_t	temp6=0;

// sine and cosine of a q31 angle (-2^31 ... 2^31 = -180 ... +180 deg, like arm_sin_cos_q31), results q31.
// Quarter wave table (16 bit) with linear interpolation: error below 5e-5 (a PWM step is 5e-4), 258 bytes
// instead of the 2 KB q31 table and the 0.6 KB code of CMSIS arm_sin_cos_q31.
static const uint16_t sin_tab[129] = {   // sin(0 ... 90 deg) x 65535 in 128 steps
	0, 804, 1608, 2412, 3216, 4019, 4821, 5623, 6424, 7223, 8022, 8820, 9616, 10411, 11204, 11996,
	12785, 13573, 14359, 15142, 15924, 16703, 17479, 18253, 19024, 19792, 20557, 21319, 22078, 22834, 23586, 24334,
	25079, 25820, 26557, 27291, 28020, 28745, 29465, 30181, 30893, 31600, 32302, 32999, 33692, 34379, 35061, 35738,
	36409, 37075, 37736, 38390, 39039, 39682, 40319, 40950, 41575, 42194, 42806, 43411, 44011, 44603, 45189, 45768,
	46340, 46905, 47464, 48014, 48558, 49095, 49624, 50145, 50659, 51166, 51664, 52155, 52638, 53113, 53580, 54039,
	54490, 54933, 55367, 55794, 56211, 56620, 57021, 57413, 57797, 58171, 58537, 58895, 59243, 59582, 59913, 60234,
	60546, 60850, 61144, 61429, 61704, 61970, 62227, 62475, 62713, 62942, 63161, 63371, 63571, 63762, 63943, 64114,
	64276, 64428, 64570, 64703, 64826, 64939, 65042, 65136, 65219, 65293, 65357, 65412, 65456, 65491, 65515, 65530,
	65535,
};

static q31_t sin_u32(uint32_t a)
{
	uint32_t x = a & 0x3FFFFFFFu;                 // position inside the quadrant, 30 bits
	if (a & 0x40000000u) x = 0x40000000u - x;     // 2nd and 4th quadrant: mirrored
	uint32_t i = x >> 23;                         // 0 ... 128
	int32_t v = sin_tab[i];
	if (i < 128) v += ((int32_t) (sin_tab[i + 1] - v) * (int32_t) ((x >> 7) & 0xFFFFu)) >> 16;
	v <<= 15;                                     // 65535 -> 0x7FFF8000
	return (a & 0x80000000u) ? -v : v;
}

void sin_cos_q31(q31_t theta, q31_t *s, q31_t *c)
{
	*s = sin_u32((uint32_t) theta);
	*c = sin_u32((uint32_t) theta + 0x40000000u);
}

q31_t q31_i_q_fil = 0;
q31_t q31_i_d_fil = 0;

q31_t x1;
q31_t x2;
q31_t teta_obs;


q31_t z;
char Obs_flag=1;
uint8_t ui8_debug_state=0;

char PI_flag=0;

//const q31_t _T = 2048;

void FOC_calculation(int16_t int16_i_as, int16_t int16_i_bs, q31_t q31_teta, int16_t int16_i_q_target, MotorState_t* MS_FOC);
void svpwm(q31_t q31_u_alpha, q31_t q31_u_beta);

void FOC_calculation(int16_t int16_i_as, int16_t int16_i_bs, q31_t q31_teta, int16_t int16_i_q_target, MotorState_t* MS_FOC)
{

	 q31_t q31_i_alpha = 0;
	 q31_t q31_i_beta = 0;
	 q31_t q31_u_alpha = 0;
	 q31_t q31_u_beta = 0;
	 q31_t q31_i_d = 0;
	 q31_t q31_i_q = 0;

	 q31_t sinevalue=0, cosinevalue = 0;


	// temp5=(q31_t)int16_i_as;
	// temp6=(q31_t)int16_i_bs;

	// Clark transformation
	arm_clarke_q31((q31_t)int16_i_as, (q31_t)int16_i_bs, &q31_i_alpha, &q31_i_beta);

	sin_cos_q31(q31_teta, &sinevalue, &cosinevalue);
	if(sinevalue==-2147483648)sinevalue=-2147483647;
	if(cosinevalue==2147483648)cosinevalue=2147483647;


	// Park transformation
	arm_park_q31(q31_i_alpha, q31_i_beta, &q31_i_d, &q31_i_q, sinevalue, cosinevalue);


	q31_i_q_fil -= q31_i_q_fil>>4;
	q31_i_q_fil += q31_i_q;
	MS_FOC->i_q=q31_i_q_fil>>4;

	q31_i_d_fil -= q31_i_d_fil>>4;
	q31_i_d_fil += q31_i_d;
	MS_FOC->i_d=q31_i_d_fil>>4;

	//Control iq

	PI_flag=1;
//	if (MS_FOC->KV_detect_flag) {
//   	        MS_FOC->u_q=MS_FOC->KV_detect_flag;
//	        MS_FOC->u_d=0;
//	}
//	else runPIcontrol();

	runPIcontrol();
#ifdef SENSORLESS
	sensorless_startup(MS_FOC, int16_i_q_target); //open loop start until the observer takes over
#endif

	//inverse Park transformation. The new duty cycles act from the next PWM (half) period on, 1.0..1.5 FOC cycles after
	//the current sample: the voltage vector is turned ahead by 1.25 x the rotor travel per cycle (i32_dtheta, main.c).
	//Without it the voltage lagged by ~20 deg at full speed on a low inductance motor, the d controller had to make up
	//for it and the step response rang for > 40 ms (tools/current_tune_sim.py --mid)
	{
		q31_t q31_s, q31_c;
		sin_cos_q31((q31_t) ((uint32_t) q31_teta + (uint32_t) (i32_dtheta + (i32_dtheta >> 2))), &q31_s, &q31_c);
		if(q31_s==-2147483648)q31_s=-2147483647;
		arm_inv_park_q31(MS_FOC->u_d, MS_FOC->u_q, &q31_u_alpha, &q31_u_beta, -q31_s, q31_c);
	}
#ifdef SENSORLESS
	{	//the observer gets the voltage at the angle now: in steady state that is the vector applied at the sample time
		q31_t q31_ua, q31_ub;
		arm_inv_park_q31(MS_FOC->u_d, MS_FOC->u_q, &q31_ua, &q31_ub, -sinevalue, cosinevalue);
		sensorless_observe(q31_ua, q31_ub, q31_i_alpha, q31_i_beta, int16_i_q_target);
	}
#endif
	svpwm(q31_u_alpha, q31_u_beta);
#ifdef HYBRID
	{	//observer alongside the halls (main.c hybrid_angle), same input as in the sensorless build
		q31_t q31_ua, q31_ub;
		arm_inv_park_q31(MS_FOC->u_d, MS_FOC->u_q, &q31_ua, &q31_ub, -sinevalue, cosinevalue);
		hybrid_observe(q31_ua, q31_ub, q31_i_alpha, q31_i_beta, i32_dtheta);
	}
#endif




	//call SVPWM calculation

	//temp6=__HAL_TIM_GET_COUNTER(&htim1);

}
//PI Control for quadrature current iq (torque)
q31_t PI_control (PI_control_t* PI_c)
{

  q31_t q31_p; //proportional part
  q31_p = ((PI_c->setpoint - PI_c->recent_value)*PI_c->gain_p);
  PI_c->integral_part += ((PI_c->setpoint - PI_c->recent_value)*PI_c->gain_i);


  if (PI_c->integral_part > PI_c->limit_i << PI_c->shift) PI_c->integral_part = PI_c->limit_i << PI_c->shift;
  if (PI_c->integral_part < -(PI_c->limit_i << PI_c->shift)) PI_c->integral_part = -(PI_c->limit_i << PI_c->shift);
  if(!READ_BIT(TIM1->BDTR, TIM_BDTR_MOE))PI_c->integral_part = 0 ; //reset integral part if PWM is disabled

    //avoid too big steps in one loop run
  if (q31_p+PI_c->integral_part > PI_c->out+PI_c->max_step) PI_c->out+=PI_c->max_step;
  else if  (q31_p+PI_c->integral_part < PI_c->out-PI_c->max_step)PI_c->out-=PI_c->max_step;
  else PI_c->out=(q31_p+PI_c->integral_part);


  if (PI_c->out>PI_c->limit_output << PI_c->shift) PI_c->out = PI_c->limit_output<< PI_c->shift;
  if (PI_c->out<-(PI_c->limit_output << PI_c->shift)) PI_c->out = -(PI_c->limit_output<< PI_c->shift); // allow no negative voltage.
  if(!READ_BIT(TIM1->BDTR, TIM_BDTR_MOE))PI_c->out = 0 ; //reset output if PWM is disabled
  // anti windup (back calculation): when the step limit or the output limit cut the output, the integral follows
  // the output actually applied. It kept adding up the error behind the step limit (~5 voltage units per FOC cycle
  // for the current controllers: a 20 A step takes 5..10 ms) and overshot by 30..270 % (tools/current_tune_sim.py)
  else if (PI_c->out != q31_p + PI_c->integral_part) {
	  PI_c->integral_part = PI_c->out - q31_p;
	  if (PI_c->integral_part > PI_c->limit_i << PI_c->shift) PI_c->integral_part = PI_c->limit_i << PI_c->shift;
	  if (PI_c->integral_part < -(PI_c->limit_i << PI_c->shift)) PI_c->integral_part = -(PI_c->limit_i << PI_c->shift);
  }

  return (PI_c->out>>PI_c->shift);
}


#ifdef HALL_DPWMMIN
#include "hall_dpwm.h"
void hall_scale_voltage(uint32_t q15);
#endif
void svpwm(q31_t q31_u_alpha, q31_t q31_u_beta)	{

//SVPWM according to chapter 4.9 of UM1052


	q31_t q31_U_alpha = (_SQRT3 *_T * q31_u_alpha)>>4;
	q31_t q31_U_beta = -_T * q31_u_beta;
	q31_t X = q31_U_beta;
	q31_t Y = (q31_U_alpha+q31_U_beta)>>1;
	q31_t Z = (q31_U_beta-q31_U_alpha)>>1;

	//Sector 1 & 4
	if ((Y>=0 && Z<0 && X>0)||(Y < 0 && Z>=0 && X<=0)){
		switchtime[0] = ((_T+X-Z)>>12) + (_T>>1); //right shift 11 for dividing by peroid (=2^11), right shift 1 for dividing by 2
		switchtime[1] = switchtime[0] + (Z>>11);
		switchtime[2] = switchtime[1] - (X>>11);
		//temp4=1;
	}

	//Sector 2 & 5
	if ((Y>=0 && Z>=0) || (Y<0 && Z<0) ){
		switchtime[0] = ((_T+Y-Z)>>12) + (_T>>1);
		switchtime[1] = switchtime[0] + (Z>>11);
		switchtime[2] = switchtime[0] - (Y>>11);
		//temp4=2;
	}

	//Sector 3 & 6
	if ((Y<0 && Z>=0 && X>0)||(Y >= 0 && Z<0 && X<=0)){
		switchtime[0] = ((_T+Y-X)>>12) + (_T>>1);
		switchtime[2] = switchtime[0] - (Y>>11);
		switchtime[1] = switchtime[2] + (X>>11);
		//temp4=3;
	}


#ifdef HALL_DPWMMIN
    // Common-mode shift preserves line voltages. Keep zero voltage centred.
    unsigned scale=hall_dpwm(switchtime);
    if (scale<32768) hall_scale_voltage(scale);
#endif

}


