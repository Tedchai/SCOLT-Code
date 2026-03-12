#include "proj.h"
float pid(float kp,float ti,float td,float kz,float tk,float step,float sc,float kd,float de,
		  float *e,float *e_1,float *ud_1)
{
	float dup, dui, dud, ud, du, a, b;

    tk=max(1.0,tk);	
    ti=max(1.0,ti);	
	
	if(td>0.00001){
		a=kd * tk + td;
	    if(a<1.0)a=1.0;
	    a=td/a;
	    b=kp * kd;
	    ud=a * (*ud_1+b * (*e-*e_1));
	    dud=ud-*ud_1;
	}
	else{
	    dud=0.0;
		ud=0.0;
	}

	dup=kp * (*e-*e_1);

	a=*e;
	if(a>kz)a=kz;if(a<-kz)a=-kz;//积分限幅
//	dui=a * kp * tk/ti; 
	dui=a * kp/ti;//2012-12-08川维 

	a=10000.0 * dui * dup;
//	if(fabs(*e)>kz && fabs(*e-*e_1)>de && a>0.00000001)dui=0.0;//变化快且偏差大且p与i同向作用，取消积分
	if(fabs(*e)>kz && fabs(*e-*e_1)>de)dui=0.0;//变化快且偏差大，取消积分作用，2017-12-29

	du=dup + dui + dud;
	if(du<-step)du=-step;
	if(du> step)du= step;
	if(fabs(*e)<sc)du=0.0;//死区内不调节

	*ud_1=ud;
	*e_1=*e;
	return(du);
}


