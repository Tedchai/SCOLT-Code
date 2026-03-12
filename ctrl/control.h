/******************************** CONTROL.H ******************************/
#ifndef CONTROL_H
#define CONTROL_H

void control(void);
float pid(float kp,float ti,float td,float kz,float tk,float step,float sc,float kd,float de,
		  float *e,float *e_1,float *ud_1);
float fuzzy(short fzhl, float e, float de);
void loop1(short iloop,short nao_num);
void loop2(short iloop,short nao_num);
void con_cau(short iloop);
void con_jws2(short iloop,short nao_num);
void con_mgyl(const short iloop,const short nao_num);
void con_gf(short iloop,short nao_num);
void con_sf(short iloop,short nao_num);
void con_rjfm(short iloop,short nao_num);
void con_ecfm(short iloop,short nao_num);
void con_yf(short iloop,short nao_num);
void con_msf(short iloop,short nao_num);
void con_mgm(short iloop,short nao_num);
void con_pfj(short iloop,short nao_num);
void con_lsf(short iloop,short nao_num);
void con_tx(short iloop,short nao_num);
void con_dgs(const short iloop,const short nao_num);
void con_cysw(const short iloop,const short nao_num);
void con_msjw(const short iloop,const short nao_num);
void SetDO(unsigned short,unsigned short);
short  getfirstcall_con(void);
extern short first_call_con,first_call_con_1;
#endif
