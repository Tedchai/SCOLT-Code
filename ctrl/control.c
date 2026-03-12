/********************** control.c *************************************************/
//该程序根据回路组态类型完成各种控制回路程序的调用。
#include "proj.h"
short first_call_con=FIRST_CALL_CON_MAX,first_call_con_1;

void control()
{
	unsigned short i,loop_type;
	short nao_num;

	if(first_call_con) {first_call_con--;first_call_con_1=4; printf("\n first_call_con=%d ",first_call_con);aopoint[ao_num-1].av=0.0;auto_test_1=0;}
    if(first_call_con_1)first_call_con_1--;
	fsss=dipoint[di_num-1].dv;
	for(i=0;i<loop_num;i++){
		loop_type=loop[i].wLoopType;
		if(loop_type<=0){//0—不调用，1—单回路，2—双回路，3、4、5—复杂回路1—3
			loop[i].wCutWarn=0;
			ctrl_jc[i]=0;
			continue;
		}
		nao_num=loop[i].nAO_num;if(nao_num<0)continue;
		switch(loop_type){
				case Loop_cau:  //控制计算
					 con_cau(i);
					 break;
				case Loop_one:  //单回路控制
					 loop1(i,nao_num);
					 break;
				case Loop_two:  //双回路控制
					 loop2(i,nao_num);
					 break;
				case Loop_jws2: //二级减温水控制
					 con_jws2(i,nao_num);
					 break;

				case Loop_mgyl: //母管压力控制
					 con_mgyl(i,nao_num);
					 break;
				case Loop_gf:   //给粉控制
					 con_gf(i,nao_num);
					 break;
				case Loop_sf:   //送风控制
					 con_sf(i,nao_num);
					 break;
				case Loop_sf2:  //二次风控制
					 con_ecfm(i,nao_num);
					 break;
				case Loop_rjf:  //燃尽风控制
					 con_rjfm(i,nao_num);
					 break;
				case Loop_yf:   //引风门开度控制
					 con_yf(i,nao_num);
					 break;
				
				case Loop_lsf:   //流化床炉送风控制
					 con_lsf(i,nao_num);
					 break;
				
				case Loop_msf:  //磨给煤控制
					 con_msf(i,nao_num);
					 break;
				case Loop_mgm:  //磨给煤控制
					 con_mgm(i,nao_num);
					 break;
				case Loop_pfj:  //排粉机控制
					 con_pfj(i,nao_num);
					 break;

				case Loop_dgs:  //倒给水控制
					 con_dgs(i,nao_num);
					 break;
				case Loop_tx:   //脱硝控制
					 con_tx(i,nao_num);
					 break;
				case Loop_cysw: //除氧水位控制
					 con_cysw(i,nao_num);
					 break;
				case Loop_msjw: //面式减温
					 con_msjw(i,nao_num);
					 break;

				default: break;
		}
		if(first_call_con)loop[i].wCutWarn=0;
	}
	auto_test_1=auto_test;
	fsss_1=fsss;
//	con_ck();
	i=(short)aipoint[ai_num-1].fRunLow;if(i>99)i=99;
	aipoint[ai_num-1].av=ctrl_jc[i];
	aipoint[ai_num-1].nRet=0;
}

short getfirstcall_con(void)
{
	return first_call_con;
}

void SetDO(unsigned short do_adress,unsigned short do_value)
{
	if(do_adress<do_num && do_value<2){
		dopoint[do_adress].dv=do_value;
	    bOutputDO_by_ctrl[do_adress]=1;
	}
	return;
}
//printf("\n***********************    8     ************************\n");
