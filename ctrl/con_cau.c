// ************************************* con_cau.c *****************************************
//本程序为自动控制程序提供各种计算服务，占用控制回路序号0；
//zhifxt_qti[0-1]：>0启制粉；<0停制粉；=0稳态；<-200停给煤机。
//zhifxt_qt：      >0启或停制粉，=0稳态；
//gmj_dmi[0-3];    >0断煤，=0不断煤；<0启磨过程中。
//gmj_dm：         >0断煤，=0不断煤。
//cont_sfgz_gf1/2——送风外环补偿1、2有效标志，>0有效，=0无效。
//Ps_state、O2_state、P2_state分别为炉膛压力、烟气氧量、二次风压的状态，高高2、较高1、正常0、较低-1、低低-2；
//y0_l_top:送风到上限或二次风到下限时，风压最低限值。当y0<y0_l_top时，二次风门不再开大或送风门不再关小。
//ecfm_low_yd:二次风门下调节裕度,即AO到下限的距离，当ecfm_low_yd<xz时，风压略低，送风门不关。
//jws_fh：0—120，110:减温门3分钟内>90%或温度偏高下降慢；120:主汽温度超上限。sf_fh=0-100%,yf_fh=0-100%。
//zhifxt_qti>0,制粉系统启动过程；zhifxt_qti<0,制粉系统停止过程。
//zhifxt_type: 0——乏气送粉制粉系统；>=1,热风送粉制粉系统，==2，手动时二次风压下限跟踪实测值。
//本程序为自动控制程序提供各种计算服务，占用控制回路序号0；
//ids:[10-19]插值滤波；[0-7]铁法dpu站间数据传送；[4-6]大庆流化床炉的公用系统DPU减压阀控制（单回路）配合上传报警数据；[8]#1一次风压时间均值上传OPU显示；
//xz[1-10]:标识控制程序用于特殊场所，与ids配套。1—有效；其它—无效；
#include "proj.h"
void cau1(const short iloop);       //计算单炉燃烧自动所需的 DCS状态
void cau_lb1(const short iloop);    //AI采样数据野点虑除
void cau_tf(const short iloop);     //铁法dpu1-3之间数据传送。
void cau_jyf(const short iloop);    //大庆78炉减压阀负荷率计算。
void cau_jh7(const short iloop);    //吉化1-7炉给煤AO配合控制
void cau_dq5(const short iloop);    //大庆5炉制粉自动吸潮管控制，送2-3dpu之间通信控制

short gf_loop_auto,sf_loop_auto,sf2_loop_auto,yf_loop_auto,gf_control_mod;
short dcs_test_time=0,dcs_state=0,auto_test=0,auto_test_1,fsss,fsss_1;//DCS状态
short cont_wr=0,wr_dy_time=50,cont_cp=0,cont_sfgz_gf1=0,cont_sfgz_gf2=0,cont_dgs=0,cont_sfzn=0,sfdl_gz=0;
short zhifxt_type,zhifxt_num,zhifxt_run_num=0,zhifxt_qti[2],zhifxt_qt=0,gmj_dmi[4],gmj_dm=0,mo_dm_sfzt1;
short sf_p1_flag=0,yf_top_flag=0,sf_top_flag=0,sf2_top_flag=0,Ps_state=0,O2_state=0,P2_state=0,P1_state=0,zhixt_df_mod=0,stop_sf_fbto_yf;
short con_mgyl_call,con_gf_call,con_sf_call,con_yf_call,con_sf2_call,loop_call[loop_num],loop_call_1[loop_num];

float yf_fh,sf_fh,syj_fh,sf2_fh,jws_fh,du_sf2,ecfm_low_yd,ctrl_jc[100],pfjdl_his[2][o2_his_time],sp_ecfy;
float pz_time_aver,P2_l_top,sp_p2_m,xz1_1;

//制粉系统:nao_zfxt[0-9]：0磨入温、1磨入热、2磨入冷、3磨入再、4磨给煤、5排入乏气、6排入变频、7磨入混合
//磨送风、磨给煤nao[0-9]：同上
short con_msf_call[2],msf_loop_auto[2];
short pfj_df_ys[2],fqdwf_over[2],wfdfq_over[2],wfm_top[2],rfm_top[2],lfm_top[2],zxhm_top[2],prfqm_top[2],prwfm_top[2],mrhhm_top[2];
short myl_state[2],mwd_state[2],cfyl_state[2],pfj_run[2],msf_loop_mod[2],mgm_loop_mod[2],nao_zfxt[2][10],nai_gml[2];
short cont_mmj_run[2],cont_gmj_run[2],cont_msf_zt0[2],cont_msf_zt1[2],cont_close_rfm_when_stop[2],cont_self_opt[2],myl_fz_time[2];
short nai_gmjdl[2],nai_prkwd[2],ndo_hhfm[2];
float lf_yd[2],mwd_hh[2],mwd_h[2],mwd_m[2],mwd_l[2],mwd_ll[2],mwd_cut_l[2],mwd_cut_h[2],prkmao_his[2][300];
float sp_myl[2],myl_his[2][zhfxt_his_time],mwd_his[2][zhfxt_his_time],mdl_his[2][zhfxt_his_time],rfm_his[2][fw_his_time];
float mdl_aver_his[2][zhfxt_his_time];

//流化床炉
short cfb_gm_state[gfj_num],cfb_dm_flag,lcwd_state;


void con_cau(const short iloop)
{
	static float ao_his[ao_num][5],do_his[do_num][5];
	short   i,j,k,xz_xh,ids_xh;
	
	aipoint[ai_num-1].av=100.0*iloop;

	xz_xh=loop[iloop].nxz;   if(xz_xh<0  || xz_xh>=xz_num)  {loop[iloop].wCutWarn=10;return;}//校正参数数组序号
	ids_xh=loop[iloop].nids; if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=11;return;}//辅助io点数组序号

	jws_fh=0.0;
	
	if(con_mgyl_call>0)con_mgyl_call--;
	
	if(con_gf_call>0)con_gf_call--;
	else gf_loop_auto=manu_flag;

	if(con_sf_call>0)con_sf_call--;
	else sf_loop_auto=manu_flag;

	if(con_yf_call>0)con_yf_call--;
	else yf_loop_auto=manu_flag;

	if(con_sf2_call>0)con_sf2_call--;
	else{sf2_loop_auto=manu_flag; sf2_top_flag=0; sf2_fh=1.0;}

	for(i=0;i<2;i++){
		if(     con_msf_call[i]<0)con_msf_call[i]++;
		else if(con_msf_call[i]>0)con_msf_call[i]--;
		else 	                  msf_loop_auto[i]=manu_flag;
	    if(cont_mmj_run[i]>32000)cont_mmj_run[i]=32000;
	    if(cont_mmj_run[i]<0)    cont_mmj_run[i]=0;
		mwd_cut_l[i]=0.0; mwd_cut_h[i]=0.0; nai_gmjdl[i]=-1; ndo_hhfm[i]=-1;
	}

	//各个控制回路，初次调用，切手动并初始化
	for(i=0;i<loop_num;i++){
		if(loop_call[i]<0)loop_call[i]=0;
		loop_call_1[i]=loop_call[i];
		if(loop_call[i]>0)loop_call[i]--;
	}
   
    if(cont_dgs>0)cont_dgs--;
    if(stop_sf_fbto_yf>0)stop_sf_fbto_yf--;

	if(getfirstcall_con()){
		zhifxt_type=-1;
		yf_loop_auto =manu_flag;
		sf2_loop_auto=manu_flag;
		sf_loop_auto =manu_flag;
		gf_loop_auto =manu_flag;
		gf_control_mod=gf_zhuqyl_mod;
		yf_top_flag=0;
		sf_top_flag=0;
		du_sf2=0.0;
		sf2_top_flag=-1;
		ecfm_low_yd=50.0;
	    zhifxt_qt=0;
		gmj_dm=0;
		cont_dgs=0;
		cont_wr=0;
		cont_cp=0;
        cont_sfgz_gf1=0;
		cont_sfgz_gf2=0;
		cont_sfzn=0;
		sfdl_gz=0;

		yf_fh=50.0;sf_fh=50.0;syj_fh=50.0;sf2_fh=1.0;jws_fh=50.0;

		for(i=0;i<2;i++){
			zhifxt_qti[i]=0;fqdwf_over[i]=0;wfdfq_over[i]=0;cont_mmj_run[i]=0;myl_state[i]=0;mwd_state[i]=0;cfyl_state[i]=0;
			cont_close_rfm_when_stop[i]=0;pfj_run[i]=-1;cont_self_opt[i]=0;pfj_df_ys[i]=0;
			wfm_top[i]=0;rfm_top[i]=0;lfm_top[i]=0;zxhm_top[i]=0;
			msf_loop_mod[i]=0;mgm_loop_mod[i]=0;nai_gml[i]=-1;
			cont_msf_zt0[i]=0;cont_msf_zt1[i]=0;nai_gmjdl[i]=-1;
			for(j=0;j<10;j++)nao_zfxt[i][j]=-1;
			for(j=0;j<300;j++)prkmao_his[i][j]=prkmao_his[i][0];
		}
		for(i=0;i<4;i++)gmj_dmi[i]=0;
		
     	for(i=0;i<2;i++) for(j=0;j<10;j++)ProcessValue[i][j]=0.0;

     	for(i=0;i<100;i++)ctrl_jc[i]=0.0;

		for(j=0;j<5;j++){
			for(i=0;i<ao_num;i++)ao_his[i][j]=aopoint[i].av;
			for(i=0;i<do_num;i++)do_his[i][j]=dopoint[i].dv;
		}
	
		for(i=0;i<loop_num;i++)loop_call_1[i]=1;
			
		Ps_state=0;
	    O2_state=0;
	    P2_state=0;
		P1_state=0;
		
		aopoint[ao_num-1].av=0.0;
		auto_test=0;
		auto_test_1=0;

		for(i=0;i<gfj_num;i++)cfb_gm_state[i]=0;
		lcwd_state=0;
		stop_sf_fbto_yf=0;
		mo_dm_sfzt1=0;
	}
 
	cau_lb1(iloop);	//AI采样数据野点虑除
	cau1(iloop);	//计算单炉燃烧自动所需的 DCS状态


	//计算总制粉启停信号，送给粉、送风、减温水回路
	zhifxt_qt=0;
	for(i=0;i<2;i++){
		if(zhifxt_qti[i]>0)zhifxt_qti[i]--;
		if(zhifxt_qti[i]<0)zhifxt_qti[i]++;
		for(j=299;j>0;j--)prkmao_his[i][j]=prkmao_his[i][j-1];
	}
	if(zhifxt_qti[0]!=0 && zhifxt_qti[1]==0){//#1启停，#2稳态
		if(     zhifxt_qti[0]>0)               zhifxt_qt=max(0,(zhifxt_qti[0]-zhfxt_qt_time+zhfxt_stop_time));
		else if(zhifxt_qti[0]>-zhfxt_stop_time)zhifxt_qt=min(0, zhifxt_qti[0]);
	}
	if(zhifxt_qti[0]==0 && zhifxt_qti[1]!=0){//#1稳态，#2启停
		if(     zhifxt_qti[1]>0)               zhifxt_qt=max(0,(zhifxt_qti[1]-zhfxt_qt_time+zhfxt_stop_time));
		else if(zhifxt_qti[1]>-zhfxt_stop_time)zhifxt_qt=min(0, zhifxt_qti[1]);
	}
	if(zhifxt_qti[0]!=0 && zhifxt_qti[1]!=0){//#1、#2都启停
		for(i=0;i<2;i++){
			if(     zhifxt_qti[i]>0)               zhifxt_qt=zhifxt_qt+max(0,(zhifxt_qti[i]-zhfxt_qt_time+zhfxt_stop_time));
		    else if(zhifxt_qti[i]>-zhfxt_stop_time)zhifxt_qt=zhifxt_qt-min(0, zhifxt_qti[i]);
		}
	}

	//计算给煤机总断煤信号，送风接到该信号时，停止氧量控制
	gmj_dm=0;
	for(i=0;i<4;i++){
		if(gmj_dmi[i]>0){gmj_dmi[i]--; gmj_dm=gmj_dm+gmj_dmi[i];}//计算总断煤信号，送给粉、送风、减温水回路
		if(gmj_dmi[i]<0) gmj_dmi[i]++;
	}
    if(zhifxt_qt!=0)gmj_dm=0;//制粉系统启停过程，取消总断煤计算

	if(cont_sfgz_gf1>0)cont_sfgz_gf1--;
	if(cont_sfgz_gf1<0)cont_sfgz_gf1++;
	if(cont_sfgz_gf2>0)cont_sfgz_gf2--;
	if(cont_sfgz_gf2<0)cont_sfgz_gf2++;
	
	//模拟自动试验
	auto_test=(short)aopoint[ao_num-1].av;//=0,正常;  >0,自动模拟实验；  =2,給粉母管压力自动；3,单回路SP0不跟踪y0；10,母管压力自动模拟，fw不跟踪ao,各炉来的DCS状态自动赋值
	//阀位自动赋值
	if(auto_test_1<1 && auto_test>=1){//进入模拟
		for(i=0;i<ao_num;i++){
		    k=aopoint[i].nMAPacketOffset; if(k>=0 && k<ma_num)MA[k]=manu_flag;
		    j=aopoint[i].nAIID;           if(j>=0 && j<ai_num && auto_test!=10)aopoint[i].av=0.5*(aipoint[j].fRunHigh+aipoint[j].fRunLow);
		}
	}
	else if(auto_test_1>=1 && auto_test<1){//退出模拟
		for(i=0;i<ao_num;i++){
		    k=aopoint[i].nMAPacketOffset; if(k>=0 && k<ma_num)MA[k]=manu_flag;
		}
	}
	else if(auto_test>=1){//模拟状态(10-母管压力自动模拟)
		for(i=0;i<ao_num;i++){
			j=aopoint[i].nAIID;	
			if(j>=0 && j<ai_num){
				if(1==aipoint[j].wType && auto_test!=10){aipoint[j].av=ao_his[i][1]; aipoint[j].nRet=0;}
			}
		    for(j=4;j>0;j--)ao_his[i][j]=ao_his[i][j-1];
		    ao_his[i][0]=aopoint[i].av;
		}
	}

	//DI自动赋值
	if(auto_test>=1){
		for(i=0;i<do_num;i++){
			j=dopoint[i].nDIID;
			if(j>=0 && j<di_num){
				if(1==dipoint[j].wType && auto_test!=10){dipoint[j].dv=do_his[i][2]; dipoint[j].nRet=0;}
		    }
			for(j=4;j>0;j--)do_his[i][j]=do_his[i][j-1];
		    do_his[i][0]=dopoint[i].dv;
		}
	}

	switch((short)xz[xz_xh].xz[1]){
		case 1:  //铁法#4炉二次风自动传递du_sf2变量，2016-01-19，占用IDS[0-7]
			cau_tf(iloop);
			break;
		case 2:  //大庆78炉公用系统DCS的减压阀负荷率计算，送OPU显示，占用IDS[4-6]
			cau_jyf(iloop);
			break;
		case 3:  //吉化1-7炉给煤AO配合控制，占用IDS[0-5]
			cau_jh7(iloop);
			break;
		case 4:  //大庆#5炉#3dpu制粉自动吸潮管控制指令DI，送#2dpu，占用IDS[0-1]
			cau_dq5(iloop);
			break;
		default: break;
	}
	
	xz1_1=(short)xz[xz_xh].xz[1];
	
	
	j=ids[ids_xh].PointID[12];//记录主汽压力的时间均值
	 if(type_ai==ids[ids_xh].PointType[12] && j>=0 && j<ai_num){aipoint[j].av=pz_time_aver;aipoint[j].nRet=0;}
	
	j=ids[ids_xh].PointID[13];//记录总制粉系统启停zhifxt_qt值 
	if(type_ai==ids[ids_xh].PointType[13] && j>=0 && j<ai_num){aipoint[j].av=zhifxt_qt; aipoint[j].nRet=0;}
	j=ids[ids_xh].PointID[14];//记录总给煤机断煤gmj_dm值
	if(type_ai==ids[ids_xh].PointType[14] && j>=0 && j<ai_num){aipoint[j].av=gmj_dm;    aipoint[j].nRet=0;}

	//控制程序运行监视
	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;

	return;
}

void cau1(const short iloop)//计算单炉燃烧自动所需的 DCS状态
{
	static short cont_dcs_state=0;
	short   xz_xh,ids_xh,k;

	xz_xh=loop[iloop].nxz;   if(xz_xh<0  || xz_xh>=xz_num)  {loop[iloop].wCutWarn=10;return;}//校正参数数组序号
	ids_xh=loop[iloop].nids; if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=11;return;}//辅助io点数组序号

	//DCS状态计算
	if(0==(short)xz[xz_xh].xz[0]){//DCS_state的计算在控制站（0）完成，DAS站不计算；
		k=(short)max(xz[xz_xh].xz[29],10);
	    dcs_test_time=10*k;
	    if(cont_dcs_state)cont_dcs_state--;
		else{
			cont_dcs_state=k;
		    dcs_state=1-dcs_state;
		}
	}
}

void cau_lb1(const short iloop)//AI采样数据野点虑除
{
	static float his[ailb_num][ailb_time];
	static short ai_lb_1[ailb_num];
	float aa,bb[ailb_num][ailb_time];
	short i,j,k,xz_xh,ids_xh,ai_lb[ailb_num];

	xz_xh=loop[iloop].nxz;   if(xz_xh<0  || xz_xh>=xz_num)  {loop[iloop].wCutWarn=10;return;}//校正参数数组序号
	ids_xh=loop[iloop].nids; if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=11;return;}//辅助io点数组序号

	if(getfirstcall_con() || fabs(xz1_1-xz[xz_xh].xz[1])>0.0001) for(i=0;i<ailb_num;i++) for(j=ailb_time-1;j>0; j--)his[i][j]=his[i][0];
	else                                                         for(i=0;i<ailb_num;i++) for(j=ailb_time-1;j>0; j--)his[i][j]=his[i][j-1];
	
	for(i=0;i<ailb_num;i++){
		ai_lb[i]=-1;
		his[i][0]=0.0;
	    j=ids[ids_xh].PointID[15+i];
		if(j>=0 && j<ai_num && type_ai == ids[ids_xh].PointType[15+i]){
			ai_lb[i]=j;
			his[i][0]=aipoint[ai_lb[i]].av;
		}
		if(ai_lb_1[i]!=ai_lb[i])for(j=0;j<ailb_time;j++)his[i][j]=his[i][0];
		ai_lb_1[i]=ai_lb[i];
	}
	
    for(i=0;i<ailb_num;i++){
		for(j=0;j<ailb_time;j++){
			bb[i][j]=his[i][j];
		}
	}

    for(i=0;i<ailb_num;i++){
		for(k=ailb_time-1;k>0;k--){//冒泡程序
			for(j=0;j<k;j++){
				if(bb[i][j]>bb[i][j+1]){
					aa=bb[i][j+1];
				    bb[i][j+1]=bb[i][j];
				    bb[i][j]=aa;
				}
			}
		}
	}
	k=(short)((ailb_time+1)/2);
	for(i=0;i<ailb_num;i++)if(ai_lb[i]>=0 && ai_lb[i]<ai_num)aipoint[ai_lb[i]].av=bb[i][k];

	if(loop[iloop].nCutWarnxh==loop_display){ //显示过程变量
		i=(short)xz[xz_xh].xz[29]-1;
		if(i>=0 && i<ailb_num){
			if(ai_lb[i]>=0 && ai_lb[i]<ai_num){
				k=(short)min(10,ailb_time);
			    for(j=0;j<k;j++){
					ProcessValue[1][j]=his[i][j];
				    ProcessValue[0][j]=bb[i][j];
			    }
				j=(short)((ailb_time+1)/2);
			    ProcessValue[1][9]=bb[i][j];
			}
		}
		if(11==i){
			for(j=0;j<ailb_num;j++){
				ProcessValue[1][j]=ai_lb[j];
				ProcessValue[0][j]=ai_lb_1[j];
			}
		}
	}
/*
    for(i=0;i<ailb_num;i++){//打印测点排序
		printf("\n");
		for(j=0;j<ailb_time;j++)printf("bb[%d][%d] = %7.4f ",i,j,bb[i][j]);//3*5矩阵从小到大
	}
*/
}

void cau_tf(const short iloop) //铁法dpu1-3之间数据传送。
{
	static float du_sf2_1;
	short  i,j,ids_xh;
	
	if(getfirstcall_con())du_sf2_1=0.0;

	//#1dpu设置
	j=ids[ids_xh].PointID[0];if(j>=0 && j<ai_num && type_ai==ids[ids_xh].PointType[0]){                                  //送du_sf2至#3dpu。
		if(getfirstcall_con())aipoint[j].av=0.0;                 //此间，yf_loop_auto=0，#3站二次风切手动，二次风门AO保持
		else                  aipoint[j].av=aipoint[j].av+du_sf2;
	}
	j=ids[ids_xh].PointID[1];if(j>=0 && j<di_num && type_di==ids[ids_xh].PointType[1])dipoint[j].dv=yf_loop_auto;        //送yf_loop_auto至#3dpu。
	j=ids[ids_xh].PointID[2];if(j>=0 && j<di_num && type_di==ids[ids_xh].PointType[2])sf2_loop_auto=dipoint[j].dv;       //收sf2_loop_auto自#3dpu
	j=ids[ids_xh].PointID[7];if(j>=0 && j<ai_num && type_ai==ids[ids_xh].PointType[7])aipoint[j].av=sp_ecfy;             //送sp_ecfy至#3dpu
	
	//#3dpu设置
	j=ids[ids_xh].PointID[3];
	if(j>=0 && j<ai_num && type_ai==ids[ids_xh].PointType[3]){
		du_sf2=aipoint[j].av-du_sf2_1;     //收du_sf2自#1dpu
	    du_sf2_1=aipoint[j].av;
	}
	else du_sf2_1=0.0;
	j=ids[ids_xh].PointID[4];if(j>=0 && j<di_num && type_di==ids[ids_xh].PointType[4])yf_loop_auto=dipoint[j].dv;        //收yf_loop_auto自#1dpu
	j=ids[ids_xh].PointID[5];if(j>=0 && j<di_num && type_di==ids[ids_xh].PointType[5])dipoint[j].dv=sf2_loop_auto;       //送sf2_loop_auto至#1dpu
	j=ids[ids_xh].PointID[6];if(j>=0 && j<di_num && type_ai==ids[ids_xh].PointType[6]){                                  //con_ecfm.c中SP0跟踪y0
	    i=aipoint[j].nSPPacketOffset;if(i>=0 && i<sp_num)SP[i]=aipoint[j].av;
	}
}

void cau_jyf(const short iloop)//大庆78炉公用系统DCS的减压阀负荷率计算，送OPU显示。
{
	float  aa,bb;
	short  i,k,ids_xh,nao[2],nma[2],nfw[2],nai_jyf;

	ids_xh=loop[iloop].nids; if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=18;return;}//辅助io点数组序号
	
	for(i=0;i<2;i++){
		nao[i]=ids[ids_xh].PointID[4+i];        if(nao[i]<0 || nao[i]>=ao_num || type_ao != ids[ids_xh].PointType[4+i]){loop[iloop].wCutWarn=30+i;return;}
		nfw[i]=aopoint[nao[i]].nAIID;           if(nfw[i]<0 || nfw[i]>=ai_num)                                         {loop[iloop].wCutWarn=32+i;return;}
		nma[i]=aopoint[nao[i]].nMAPacketOffset; if(nma[i]<0 || nma[i]>=ma_num)                                         {loop[iloop].wCutWarn=34+i;return;}
	}
	nai_jyf=ids[ids_xh].PointID[6];             if(nai_jyf<0 || nai_jyf>=ai_num || type_ai != ids[ids_xh].PointType[6]){loop[iloop].wCutWarn=36;  return;}


	//减压阀负荷率计算
	aa=0.0;k=0;
	for(i=0;i<2;i++){
		if(auto_flag==MA[nma[i]])bb=max(1.0,aipoint[nfw[i]].fRunHigh);
		else                     bb=max(1.0,aipoint[nfw[i]].fLimitHigh);
        if(aipoint[nfw[i]].av>aipoint[nfw[i]].fCutLow){
			k++;
			aa=aa+min(1.0,aopoint[nao[i]].av/bb);
		}
	}
	if(k)aipoint[nai_jyf].av=100.0*aa/k;
	else aipoint[nai_jyf].av=0.0;
}

void cau_jh7(const short iloop)  //吉化1-7炉给煤AO配合控制，送OPU显示。
{
	//#7CFB锅炉容量220t/h，配置2个给煤机，每个给煤机后面又有2段输送带。
	//AO[i][j]：i=0、1，#1/2给煤输送带；j=0、1、2，给煤、刮板1、刮板2
	//不断煤：刮板1/2的ao与给煤量ao按比例输出；断煤期间总给煤量保持不变，不再参与负荷调节，刮板速度不变。
	static float ao_1[2];
	static short zd_num_1[2];
	float  aa,bb,alfa[2][3];
	short  i,j,k,zd_num[2],xz_xh,ids_xh,nao[2][3],nma[2][3],nfw[2][3],sd[2][3],nsp[2][3];

	xz_xh=loop[iloop].nxz;   if(xz_xh<0  || xz_xh>=xz_num)  {loop[iloop].wCutWarn=10;return;}//校正参数数组序号
	ids_xh=loop[iloop].nids; if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=18;return;}//辅助io点数组序号
	
	for(i=0;i<2;i++){
	    zd_num[i]=0;
		for(j=0;j<3;j++){
			k=3*i+j;
			nao[i][j]=ids[ids_xh].PointID[k];             if(nao[i][j]<0 || nao[i][j]>=ao_num || type_ao != ids[ids_xh].PointType[k]){loop[iloop].wCutWarn=40+k;return;}
		    nfw[i][j]=aopoint[nao[i][j]].nAIID;           if(nfw[i][j]<0 || nfw[i][j]>=ai_num)                                       {loop[iloop].wCutWarn=50+k;return;}
		    nma[i][j]=aopoint[nao[i][j]].nMAPacketOffset; if(nma[i][j]<0 || nma[i][j]>=ma_num)                                       {loop[iloop].wCutWarn=60+k;return;}
			nsp[i][j]=aipoint[nfw[i][j]].nSPPacketOffset; if(nsp[i][j]<0 || nsp[i][j]>=sp_num)                                   {loop[iloop].wCutWarn=70+k;return;}
		    alfa[i][j]=SP[nsp[i][j]];
		    sd[i][j]=MA[nma[i][j]];
			if(sd[i][j])zd_num[i]++;
		}
	}
	
	if(getfirstcall_con() || fabs(xz1_1-xz[xz_xh].xz[1])>0.0001){
		for(i=0;i<2;i++){
			ao_1[i]=aopoint[nao[i][0]].av;
			zd_num_1[i]=zd_num[i];
		}
		return;
	}

	//#1（或#2）给煤皮带及刮板同步投自动
	for(i=0;i<2;i++){
		//2或3段刮板停运，联锁整个输煤系统停运
		for(j=1;j<3;j++){
			if(sd[i][j] && aipoint[nfw[i][j]].av<min(aipoint[nfw[i][j]].fCutLow,ai_run_l[nfw[i][j]])){
				for(k=0;k<(j+1);k++){
					sd[0][0]=0;
					sd[1][0]=0;
					aopoint[nao[i][k]].av=0.0;
					loop[iloop].wCutWarn=80+i;
				}
			}
		}

		if(zd_num[i]>zd_num_1[i]) for(j=0;j<3;j++)sd[i][j]=1;
		if(zd_num[i]<zd_num_1[i]) for(j=0;j<3;j++)sd[i][j]=0;
        //手动时，计算刮板调节增量系数	
		if(0==zd_num[i]){
			for(j=1;j<3;j++){
				SP[nsp[i][j]]=aopoint[nao[i][j]].av/max(1.0,aopoint[nao[i][0]].av);
			}
		}
	}

	//正常供煤，刮板按给煤量的比例控制转速
	aa=(aopoint[nao[0][0]].av+aopoint[nao[1][0]].av)/2.0;
	aa=max(0.01,aa);
	bb=0.0;
	for(i=0;i<2;i++)bb=bb+(aopoint[nao[i][0]].av-ao_1[i]);
	if(6==(zd_num[0]+zd_num[1]) && 0==cfb_dm_flag){
		for(i=0;i<2;i++){
			for(j=1;j<3;j++){
				//回路初次投自动，均衡甲、乙给煤的刮板速度
				if((zd_num_1[0]+zd_num_1[1])<6)aopoint[nao[i][j]].av=(aopoint[nao[0][j]].av+aopoint[nao[1][j]].av)/2.0;
				else              			   aopoint[nao[i][j]].av=aopoint[nao[i][j]].av+alfa[i][j]*bb;
				aopoint[nao[i][j]].av=min(aopoint[nao[i][j]].av,ai_run_h[nfw[i][j]]);
				aopoint[nao[i][j]].av=max(aopoint[nao[i][j]].av,ai_run_l[nfw[i][j]]);
				if((zd_num_1[0]+zd_num_1[1])<6)SP[nsp[i][j]]=aopoint[nao[i][j]].av/aa;
			}
		}
	}
	
	if(loop[iloop].nCutWarnxh==loop_display){ //显示过程变量
		for(j=0;j<10;j++){ProcessValue[1][j]=0;	ProcessValue[0][j]=0;}
		for(j=0;j<3;j++){
			ProcessValue[1][j]=nao[1][j];
			ProcessValue[0][j]=nao[0][j];
		    ProcessValue[1][3+j]=alfa[1][j];
		    ProcessValue[0][3+j]=alfa[0][j];
		    ProcessValue[1][6]=ao_1[1];
		    ProcessValue[0][6]=ao_1[0];
		    ProcessValue[1][7]=aopoint[nao[1][0]].av;
		    ProcessValue[0][7]=aopoint[nao[0][0]].av;
		    ProcessValue[1][8]=zd_num[1];
		    ProcessValue[0][8]=zd_num[0];
		}
		ProcessValue[1][9]=zd_num_1[0]+zd_num_1[1];
		ProcessValue[0][9]=cfb_dm_flag;
	}
	for(i=0;i<2;i++){
		ao_1[i]=aopoint[nao[i][0]].av;
		zd_num_1[i]=zd_num[i];
		for(j=0;j<3;j++)MA[nma[i][j]]=sd[i][j];
	}
}

void cau_dq5(const short iloop) //大庆#5炉、川维#1-#2炉制粉自动，三次风和吸潮管控制，实现AO站间通信控制
{
	//nao[0][0-5]:#1制粉系统的 0-三次热风1、1-三次热风2、2-三次冷风1、3-三次冷风2、4-吸潮门1、5-吸潮门2；
	//nao[1][0-5]:#2制粉系统的 0-三次热风1、1-三次热风2、2-三次冷风1、3-三次冷风2、4-吸潮门1、5-吸潮门2；
	static short cont_mmj_qt_his[2][10];
	short  i,j,k,l,xz_xh,ids_xh,nao[2][10],nfw[2][10],kkk[2];

	xz_xh=loop[iloop].nxz;   if(xz_xh<0  || xz_xh>=xz_num)  {loop[iloop].wCutWarn=10;return;}//校正参数数组序号
	ids_xh=loop[iloop].nids; if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=11;return;}//辅助io点数组序号
	
	for(i=0;i<2;i++){
		for(j=0;j<10;j++)nao[i][j]=-1;
	}
	
	//计算I/O点
	for(i=0;i<2;i++){
		j=ids[ids_xh].PointID[0]+i;
		if(type_ai==ids[ids_xh].PointType[0] && ids[ids_xh].PointID[0]>=0 && j<ai_num){
			//模拟一键启停磨
			if(auto_test>=1){
				if(aipoint[j].av>0)aipoint[j].av=aipoint[j].av-1.0;
				if(aipoint[j].av<0)aipoint[j].av=aipoint[j].av+1.0;
				if(0==(short)xz[xz_xh].xz[2])aipoint[j].av=0;
				if(1==(short)xz[xz_xh].xz[2] && aipoint[j].av< 2)aipoint[j].av= 10;
				if(2==(short)xz[xz_xh].xz[2] && aipoint[j].av>-2)aipoint[j].av=-10;
				if(3==(short)xz[xz_xh].xz[2] && aipoint[j].av>-2)aipoint[j].av=-30;
			}
			cont_mmj_qt_his[i][0]=(short)aipoint[j].av;
		}
		else cont_mmj_qt_his[i][0]=0;
        
		//三次热、冷风门
		for(j=0;j<4;j++){
			k=4*i+j+1;
			l=ids[ids_xh].PointID[k]; 
			if(type_ao==ids[ids_xh].PointType[k] && l>=0 && l<ao_num){
				nao[i][j]=l;
				nfw[i][j]=aopoint[nao[i][j]].nAIID;	if(nfw[i][j]<0 || nfw[i][j]>=ai_num){loop[iloop].wCutWarn=100+k;return;}
			}
		}
		
		//吸潮门1
		j=4;
		k=9+i;
		l=ids[ids_xh].PointID[k];
		if(type_ao==ids[ids_xh].PointType[k] && l>=0 && l<ao_num){
			nao[i][j]=l;
			nfw[i][j]=aopoint[nao[i][j]].nAIID;	if(nfw[i][j]<0 || nfw[i][j]>=ai_num){loop[iloop].wCutWarn=100+k;return;}
		}
		
		//吸潮门2
		j=5;
		k=11+i;
		l=ids[ids_xh].PointID[k];
		if(type_ao==ids[ids_xh].PointType[k] && l>=0 && l<ao_num){
			nao[i][j]=l;
			nfw[i][j]=aopoint[nao[i][j]].nAIID;	if(nfw[i][j]<0 || nfw[i][j]>=ai_num){loop[iloop].wCutWarn=100+k;return;}
		}
	}

	//初始化
	if(getfirstcall_con() || fabs(xz1_1-xz[xz_xh].xz[1])>0.0001){
		for(i=0;i<2;i++){
			for(j=9;j>0;j--)cont_mmj_qt_his[i][j]=cont_mmj_qt_his[i][0];
		}
		return;
	}

	//计算AO输出
	for(i=0;i<2;i++){
		kkk[i]=0;
		for(j=0;j<9;j++){
			if(cont_mmj_qt_his[i][j]!=cont_mmj_qt_his[i][j+1] && fabs(cont_mmj_qt_his[i][j])>1 && fabs(cont_mmj_qt_his[i][j+1])>1)kkk[i]++;
		}

		if(kkk[i]>=5){
			if(cont_mmj_qt_his[i][0]>1){
				for(j=0;j<2;j++){
					k=2+j;
					if(nao[i][j]>=0)aopoint[nao[i][j]].av=aipoint[nfw[i][j]].fRunHigh;//开三次热风门
					if(nao[i][k]>=0)aopoint[nao[i][k]].av=aipoint[nfw[i][k]].fRunLow; //关三次冷风门
				}
                if(nao[i][4]>=0)aopoint[nao[i][4]].av=aipoint[nfw[i][4]].fRunHigh;    //开吸潮管
			}
			if(cont_mmj_qt_his[i][0]>-29 && cont_mmj_qt_his[i][0]<-11){
				for(j=0;j<2;j++){
					k=2+j;
					if(nao[i][j]>=0)aopoint[nao[i][j]].av=aipoint[nfw[i][j]].fRunLow; //关三次热风门
					if(nao[i][k]>=0)aopoint[nao[i][k]].av=aipoint[nfw[i][k]].fRunHigh;//开三次冷风门
				}
                if(nao[i][4]>=0)aopoint[nao[i][4]].av=aipoint[nfw[i][4]].fRunLow;     //关吸潮管
			}
		}
	}
	
	if(loop[iloop].nCutWarnxh==loop_display){ //显示过程变量
		for(j=0;j<10;j++){ProcessValue[1][j]=0;	ProcessValue[0][j]=0;}
		for(j=0;j<10;j++){
			ProcessValue[1][j]=cont_mmj_qt_his[1][j];
			ProcessValue[0][j]=cont_mmj_qt_his[0][j];
		    ProcessValue[1][9]=kkk[1];
		    ProcessValue[0][9]=kkk[0];
		}
		if(1==(short)xz[xz_xh].xz[29]){
			for(j=0;j<10;j++){
				ProcessValue[1][j]=nao[1][j];
			    ProcessValue[0][j]=nao[0][j];
		    }
		}
	}

	for(i=0;i<2;i++){
		for(j=9;j>0;j--)cont_mmj_qt_his[i][j]=cont_mmj_qt_his[i][j-1];
	}
}






