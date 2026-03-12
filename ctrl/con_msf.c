/******************************** con_msf.c **********************************/
/* 本程序通过调节温、热、冷、再风门开度，实现“磨煤机入口压力和出口温度”自动控制。
   nao[0-9]：0磨入温、1磨入热、2磨入冷、3磨入再、4磨给煤、5排入乏气、6排入变频、7磨入混合
   ndo_lfm—冷风电动门开，ndo_lfm+1—冷风电动门关。
   热风送粉：温热冷再都参与自动，共用一个MA。若没有温风门，则ids中的温风门AO序号填写再循环门的AO序号。
   乏气送粉：温热冷同时参与自动，共用一个MA。再循环单独设置一个MA。再循环门正常时手动，仅在倒风过程中由con_pfj.c程序对其投自动并执行自动关动作，倒风结束，再循环门切为手动。
   再循环门：独立温风门，一键启磨时不参与磨送风自动，由磨给煤回路控制开到上限。
   MOD：0——停止倒风；1——温风倒乏气，转制粉；2——乏气倒温风，停制粉。
   内环——入口负压，FUZZY0，PID0。
   外环——出口风温，FUZZY1，PID1。
   内环AO：“负压调节门”——热温风门的AO序号。 
   四个门配和：热风送粉——温、热、冷、再投自动，乏气送粉——温、热、冷投自动。以温度不超上限、尽量少开温风、不开冷风为原则。
               升温：关冷、温、再门，开热门；降温：关热门，开再、温、冷门。
   压力、温度配合原则：（1）压力暂态（超上限、启磨时温倒乏cont_msf_zt0>0，强制cont_msf_zt1=0）；（2）温度暂态（超上下限cont_msf_zt1≠0）；
                       （3）压力稳态；（4）温度稳态。
   一键启磨：倒风期间压力暂态；倒风结束后到加煤时刻，温度暂态。
   冷风门联锁lfm_ls：投入=1；未投入=0。一键启停磨或一键倒风期间，冷风门联锁不投入。
   lf_top：降温调节风门到限情况，1—上限，0—可调，-1—下限。
   压力暂态cont_msf_zt0：（1）启排后开排入口风门过程中；（2）打正压。
   温度暂态cont_msf_zt1：（1）启排后至启磨后的zhfxt_start_time秒内；（2）温度超运行上下限。
   yl_wd_ctrl=0，压力控制；=1，温度控制；
   xz[28]——参数整定，以热风门为基准，温风门修正系数执行。0-正常运行；1-内环pid整定；2-外环pid整定；
*/
#include "proj.h"
void con_msf(const short iloop,const short nao_num)
{
	static float e0_1[2],ud0_1[2],e1_1[2],ud1_1[2],fb0_1[2][2],fb1_1[2][2],sp0_1[2],y1_run_h_his[2][10],det_y1_h_start_1[2],fm_1[2][10];
	static float rfm_aver_his[2][fw_his_time],zxhm_run_h_1[2];
	static short cont0[2],cont_y0_h[2],y0_erro_cont[2],y1_erro_cont[2],cont_ao_l[2][10],cont_ao_h[2][10],sd_1[2][10],fm_top_1[2][10];
	static short cont1[2],cont_wt_tw[2],cont_msf_zt0_1[2],cont_msf_zt1_1[2],cont_zn[2],cont_lf_close[2];
    static short gmj_dmi_1[2],pfj_run_1[2],msf_loop_mod_1[2],mgm_loop_mod_1[2],cont_gm_fb[2],myl_state_1[2];
	float  e0=0,de0=0,du0_tmp=0,fb0=0,du[10],du_lf,du_rf,aa,bb,cc,fmsc[10],mwd_ls,det_y1_h_start;
	float  e1=0,de1=0,du1_tmp=0,fb1=0,zn_xs,mwd_mh,lf_yd1;
	short  ny0,ny1,nsp0,nsp1,pid_loop[4],fz_loop[2],fw_cycle,pid_test,lfm_ls,controler0,controler1;
	short  nfw[10],nma[10],nao[10],sd[10],zd_num,fm_top[10],fz0_time,fz1_time,fw_hgh_cs1,fw_low_cs1,fw_hgh_cs2,fw_low_cs2;
	short  xz_xh,ids_xh,zfxt_xh,i,j,k,Ti[2],lf_top,yl_wd_ctrl;
	short  ndo_lfm,nai_mrkwd;
	
	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;


	for(i=0;i<10;i++){nfw[i]=-1;nma[i]=-1;nao[i]=-1;sd[i]=0;fm_top[i]=0;du[i]=0.0;fmsc[i]=0.0;}
    
	//计算内、外环控制器、被控量AI点及其设定值等序号
	for(i=0;i<2;i++){ //0-磨入口压力暂态；1-磨出口温度暂态
		pid_loop[i]=loop[iloop].npidloop[i];
		fz_loop[i] =loop[iloop].nfzloop[i];     
		if(pid_loop[i]<0 || fz_loop[i]<0)                          {loop[iloop].wCutWarn=1+i;loop_call[iloop]=0;return;}//控制器
	}
	pid_loop[2]=loop[iloop].npidloop[2]; //2-启磨前，开排入风门过程中，磨送风压力暂态，Kp小；
	if(nao_num != 4)                                               {loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//AO点数量错错
	nao[1]=loop[iloop].nao;          if(nao[1]<0 || nao[1]>=ao_num){loop[iloop].wCutWarn=4;loop_call[iloop]=0;return;}//热风门AO点错
	ny0=loop[iloop].ny0;              if(ny0<0   || ny0>=ai_num)   {loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//内环被控量AI点序号
	ny1=loop[iloop].ny1;              if(ny1<0   || ny1>=ai_num)   {loop[iloop].wCutWarn=6;loop_call[iloop]=0;return;}//外环被控量AI点序号
	nsp0=aipoint[ny0].nSPPacketOffset;if(nsp0<0  || nsp0>=sp_num)  {loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;}//内环设定值数组序号
	nsp1=aipoint[ny1].nSPPacketOffset;if(nsp1<0  || nsp1>=sp_num)  {loop[iloop].wCutWarn=8;loop_call[iloop]=0;return;}//外环设定值数组序号
	xz_xh=loop[iloop].nxz;          if(xz_xh<0  ||  xz_xh>=xz_num){loop[iloop].wCutWarn=10;loop_call[iloop]=0;return;}//校正参数数组序号
	ids_xh=loop[iloop].nids;       if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=11;loop_call[iloop]=0;return;}//ids参数数组序号
	zfxt_xh=(short)xz[xz_xh].xz[0];     if(zfxt_xh<0 || zfxt_xh>1){loop[iloop].wCutWarn=14;loop_call[iloop]=0;return;}//磨煤机序号错

	//外环被控量AI点的切换下、上限
	mwd_cut_l[zfxt_xh]=aipoint[ny1].fCutLow;
	mwd_cut_h[zfxt_xh]=aipoint[ny1].fCutHigh;
	if(mwd_cut_l[zfxt_xh]<10.0)              {loop[iloop].wCutWarn=601; loop_call[iloop]=0; return;}//磨出口温度切换下限未设
	if(mwd_cut_h[zfxt_xh]<mwd_cut_l[zfxt_xh]){loop[iloop].wCutWarn=602; loop_call[iloop]=0; return;}//磨出口温度切换上限<切换下限
	if(mgm_loop_mod[zfxt_xh]<1 && mwd_cut_h[zfxt_xh]<(ai_run_h[ny1]+xz[xz_xh].xz[21]))loop[iloop].wCutWarn=603;//启磨时磨温度安全限制<运行上限


	sp_myl[zfxt_xh]=SP[nsp0];//送给com_mgm.c

	//冷风联锁计算
	lfm_ls=0;
	mwd_ls=xz[xz_xh].xz[13]; //冷风门联锁图动作值
	j=ids[ids_xh].PointID[5];//冷风门联锁DI点
	if(type_di==ids[ids_xh].PointType[5] && j>=0 && j<di_num){
		if(1==dipoint[j].dv && mgm_loop_mod[zfxt_xh]<1 && msf_loop_mod[zfxt_xh]<1)lfm_ls=1;
		else mwd_ls=10000.0;
	}
	else mwd_ls=10000.0;

	for(i=0;i<2;i++)Ti[i]=(short)max(1,pidloop[pid_loop[i]].pid[1]);
	fz0_time=(short)max(1,fzloop[fz_loop[0]].fzst[8]);
	fz1_time=(short)max(1,fzloop[fz_loop[1]].fzst[8]);
	myl_fz_time[zfxt_xh]=fz0_time;
    fw_cycle=(short)(2.2*Ti[0]);
    pid_test=(short)xz[xz_xh].xz[28];//测试pid参数运行,0-正常运行，1-内环pid暂态，2-外环pid暂态
	if(1==pid_test)fw_cycle=fz0_time;

	nao[0]=ids[ids_xh].PointID[0];
	nao[2]=ids[ids_xh].PointID[1];if(type_ao!=ids[ids_xh].PointType[1] || nao[2]<0 || nao[2]>=ao_num){loop[iloop].wCutWarn=101;loop_call[iloop]=0;return;}//冷风门AO点
	nao[3]=ids[ids_xh].PointID[2];if(type_ao!=ids[ids_xh].PointType[2] || nao[3]<0 || nao[3]>=ao_num){loop[iloop].wCutWarn=102;loop_call[iloop]=0;return;}//再循环门AO点

	//冷风电动门开DO点:ndo_lfm开do点，ndo_lfm+1关do点
	j=ids[ids_xh].PointID[3];
	if(type_do==ids[ids_xh].PointType[3] && j>=0 && (j+1)<do_num){
	    k=dopoint[j].nDIID; if(k<0 || k>=di_num){loop[iloop].wCutWarn=103;loop_call[iloop]=0;return;}
		ndo_lfm=j;
	}
	else ndo_lfm=-1;
	
	//磨入口混合风门AO或DO点
    ndo_hhfm[zfxt_xh]=-1;
	j=ids[ids_xh].PointID[8];
	if(type_ao==ids[ids_xh].PointType[8] && j>=0 && j<ao_num){//AO点
		k=aopoint[j].nAIID; if(k<0 || k>=ai_num){loop[iloop].wCutWarn=108;loop_call[iloop]=0;return;}
		nao[7]=j;
	}
	else if(type_do==ids[ids_xh].PointType[8] && j>=0 && j<do_num){//DO点
		k=dopoint[j].nDIID; if(k<0 || k>=di_num){loop[iloop].wCutWarn=108;loop_call[iloop]=0;return;}
		ndo_hhfm[zfxt_xh]=j;
	}

	j=ids[ids_xh].PointID[9];if(type_ai!=ids[ids_xh].PointType[9] || j<0 || j>=ai_num){loop[iloop].wCutWarn=109; loop_call[iloop]=0;return;}//排入口温度
	nai_prkwd[zfxt_xh]=j;	 if(aipoint[nai_prkwd[zfxt_xh]].fCutLow<10.0)             {loop[iloop].wCutWarn=1091;loop_call[iloop]=0;return;}//一键启磨条件未设

	//磨入口温度：温度>运行上限时，热风门不开
	nai_mrkwd=-1;
	j=ids[ids_xh].PointID[10];
	if(type_ai==ids[ids_xh].PointType[10] && j>=0 && j<ai_num){
		nai_mrkwd=j;
		if(aipoint[nai_mrkwd].fRunHigh<10.0){loop[iloop].wCutWarn=1101; loop_call[iloop]=0;return;}
	}

	//与con_mgm.c共享AO点，温0、热1、冷2、再3、磨入混7
    for(i=0;i<10;i++)nao_zfxt[zfxt_xh][i]=nao[i];


	//给煤机断煤，来自引风回路的计算AI点：>0,断煤;=0，不断煤；<0，制粉系统在启停过程中。
	if(0==con_yf_call){
		j=ids[ids_xh].PointID[6];if(type_ai!=ids[ids_xh].PointType[6] || j<0 || j>=ai_num){loop[iloop].wCutWarn=106;loop_call[iloop]=0;return;}
	    gmj_dmi[zfxt_xh]=(short)aipoint[j].av; 
	}
	
	//磨煤机电流AI点，判断磨煤机是否运行，送con_pfj，con_gm
    j=ids[ids_xh].PointID[18];if(type_ai!=ids[ids_xh].PointType[18] || j<0 || j>=ai_num){loop[iloop].wCutWarn=118;loop_call[iloop]=0;return;}
	mdl_his[zfxt_xh][0]=aipoint[j].av;
	
	if(mdl_his[zfxt_xh][0]>10.0)   cont_mmj_run[zfxt_xh]++;
	else                           cont_mmj_run[zfxt_xh]=0;
	if(cont_mmj_run[zfxt_xh]>32000)cont_mmj_run[zfxt_xh]=32000;
	
	//给煤量AI点
    j=ids[ids_xh].PointID[12];
	if(type_ai==ids[ids_xh].PointType[12] && j>=0 && j<ai_num)nai_gml[zfxt_xh]=j;
	else                                                      nai_gml[zfxt_xh]=-1;
	
	//给煤机电流
    j=ids[ids_xh].PointID[13];
	if(type_ai==ids[ids_xh].PointType[13] && j>=0 && j<ai_num){
		if(aipoint[j].fRunLow<0.1) {loop[iloop].wCutWarn=1131;loop_call[iloop]=0;return;}
		if(aipoint[j].fRunHigh<0.5){loop[iloop].wCutWarn=1132;loop_call[iloop]=0;return;}
		 nai_gmjdl[zfxt_xh]=j;
	}
	else nai_gmjdl[zfxt_xh]=-1;
	

	for(i=0;i<10;i++){
		if(nao[i]>=0){
			nfw[i]=aopoint[nao[i]].nAIID;          if(nfw[i]<0 || nfw[i]>=ai_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//AI点序号
		    nma[i]=aopoint[nao[i]].nMAPacketOffset;if(nma[i]<0 || nma[i]>=ma_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//AO对应MA数组序号
		    sd[i]=MA[nma[i]];
			if(0==loop_call_1[iloop])sd[i]=manu_flag;
		
		    aa=aipoint[nfw[i]].fLimitHigh-aipoint[nfw[i]].fLimitLow;
		    if(zxq->zxqdd[nao[i]]){aopoint[nao[i]].av=aipoint[nfw[i]].av;fmsc[i]=0.030*aa;}//执行器点动，  AO跟踪阀位
		    else                  {zxq->fdao[nao[i]]=0.0;                fmsc[i]=0.001*aa;}//执行器非点动，脉冲输出清零 
		    ai_run_h[nfw[i]]=max(ai_run_h[nfw[i]],(ai_run_l[nfw[i]]+5*fmsc[i]));

		    if(aopoint[nao[i]].av<(max(aopoint[nao[i]].fLimitLow, ai_run_l[nfw[i]])+fmsc[i]))fm_top[i]=-1;//下限
		    if(aopoint[nao[i]].av>(min(aopoint[nao[i]].fLimitHigh,ai_run_h[nfw[i]])-fmsc[i]))fm_top[i]= 1;//上限
		}
	}
	wfm_top[zfxt_xh]=fm_top[0];
	rfm_top[zfxt_xh]=fm_top[1];
	lfm_top[zfxt_xh]=fm_top[2];
	zxhm_top[zfxt_xh]=fm_top[3];
	mrhhm_top[zfxt_xh]=fm_top[7];
	
	//乏气送粉的制粉系统，再循环门MA序号不可与温热冷风门相同。
	if(0==zhifxt_type && nma[0]==nma[3]){loop[iloop].wCutWarn=1301;loop_call[iloop]=0;return;}

	//计算内环输出补偿
	fb0=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb0[i];
		if(j>=0 && j<ai_num){
			if(aipoint[j].nRet!=0)fb0_1[zfxt_xh][i]=aipoint[j].av;
			aa=aipoint[j].av-fb0_1[zfxt_xh][i];
		    if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*0.02 && 0==aipoint[j].nRet)fb0=fb0+aa*looppara[iloop].fb0[i];
		    fb0_1[zfxt_xh][i]=aipoint[j].av;
		}
		else fb0_1[zfxt_xh][i]=0.0;
	}
	
	//计算外环输出补偿:0——给煤量补偿；1——常规补偿
	cont_gm_fb[zfxt_xh]++;
    if(cont_gm_fb[zfxt_xh]>(short)xz[xz_xh].xz[23] || getfirstcall_con() || 0==loop_call_1[iloop])cont_gm_fb[zfxt_xh]=0;
	fb1=0.0;
	if(0==cont_gm_fb[zfxt_xh]){
		j=loop[iloop].nb1[0];
		if(j>=0 && j<ai_num){
			if(aipoint[j].nRet!=0)fb1_1[zfxt_xh][0]=aipoint[j].av;
			aa=aipoint[j].av-fb1_1[zfxt_xh][0];
			if(gmj_dmi[zfxt_xh]>0)aa=0.0;//断煤，取消前馈
			if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*0.5 && 0==aipoint[j].nRet)fb1=fb1+aa*looppara[iloop].fb1[0];
			fb1_1[zfxt_xh][0]=aipoint[j].av;
		}
		else fb1_1[zfxt_xh][0]=0.0;
	}
	j=loop[iloop].nb1[1];
	if(j>=0 && j<ai_num){
		if(aipoint[j].nRet!=0)fb1_1[zfxt_xh][1]=aipoint[j].av;
		aa=aipoint[j].av-fb1_1[zfxt_xh][1];
		if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*0.5 && 0==aipoint[j].nRet)fb1=fb1+aa*looppara[iloop].fb1[1];
		fb1_1[zfxt_xh][1]=aipoint[j].av;
	}
	else fb1_1[zfxt_xh][1]=0.0;
	

	if(cont0[zfxt_xh]>0)cont0[zfxt_xh]--;
	if(cont1[zfxt_xh]>0)cont1[zfxt_xh]--;
	if(cont_msf_zt0[zfxt_xh]>0)cont_msf_zt0[zfxt_xh]--;
	if(cont_msf_zt0[zfxt_xh]<0)cont_msf_zt0[zfxt_xh]++;
	if(cont_msf_zt1[zfxt_xh]>0)cont_msf_zt1[zfxt_xh]--;
	if(cont_msf_zt1[zfxt_xh]<0)cont_msf_zt1[zfxt_xh]++;
	if(cont_wt_tw[zfxt_xh]>0)cont_wt_tw[zfxt_xh]--;
	if(cont_wt_tw[zfxt_xh]<0)cont_wt_tw[zfxt_xh]++;
	if(fqdwf_over[zfxt_xh]>0)fqdwf_over[zfxt_xh]--;
	if(fqdwf_over[zfxt_xh]<0)fqdwf_over[zfxt_xh]++;
	if(wfdfq_over[zfxt_xh]>0)wfdfq_over[zfxt_xh]--;
	if(wfdfq_over[zfxt_xh]<0)wfdfq_over[zfxt_xh]++;
	if(cont_zn[zfxt_xh]>0)cont_zn[zfxt_xh]--;
	if(cont_zn[zfxt_xh]<0)cont_zn[zfxt_xh]++;
	if(cont_lf_close[zfxt_xh]>0)cont_lf_close[zfxt_xh]--;
	if(cont_lf_close[zfxt_xh]<0)cont_lf_close[zfxt_xh]++;

	//程序启动初始化
	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化
		e0_1[zfxt_xh]=SP[nsp0]-aipoint[ny0].av;
		ud0_1[zfxt_xh]=0.0;
		cont0[zfxt_xh]=fz0_time;
		cont_msf_zt0[zfxt_xh]=0;
	    

		e1_1[zfxt_xh]=SP[nsp1]-aipoint[ny1].av;
		ud1_1[zfxt_xh]=0.0;
		cont1[zfxt_xh]=30;
		cont_msf_zt1[zfxt_xh]=0;
		cont_wt_tw[zfxt_xh]=0;

		for(i=0;i<zhfxt_his_time;i++){
			myl_his[zfxt_xh][i]=aipoint[ny0].av;
			mwd_his[zfxt_xh][i]=aipoint[ny1].av;
		    mdl_his[zfxt_xh][i]=mdl_his[zfxt_xh][0];
		}

		for(i=0;i<fw_his_time;i++){
	        rfm_his[zfxt_xh][i]=aopoint[nao[1]].av;
	        rfm_aver_his[zfxt_xh][i]=rfm_his[zfxt_xh][0];
		}

		msf_loop_mod_1[zfxt_xh]=msf_loop_mod[zfxt_xh];
		cont_msf_zt1_1[zfxt_xh]=cont_msf_zt1[zfxt_xh];
		cont_msf_zt0_1[zfxt_xh]=cont_msf_zt0[zfxt_xh];
		fqdwf_over[zfxt_xh]=0;
	    y0_erro_cont[zfxt_xh]=0;
	    y1_erro_cont[zfxt_xh]=0;
		cont_lf_close[zfxt_xh]=0;

		for(i=0;i<10;i++){
			cont_ao_l[zfxt_xh][i]=0;
			cont_ao_h[zfxt_xh][i]=0;
		    sd_1[zfxt_xh][i]=sd[i];
			fm_top_1[zfxt_xh][i]=fm_top[i];
	    	if(nao[i]>=0)fm_1[zfxt_xh][i]=aipoint[nfw[i]].av;
			else         fm_1[zfxt_xh][i]=0.0;
		}
		for(i=0;i<10;i++)y1_run_h_his[zfxt_xh][i]=ai_run_h[ny1];
		
	
		gmj_dmi_1[zfxt_xh]=gmj_dmi[zfxt_xh];
		pfj_run_1[zfxt_xh]=pfj_run[zfxt_xh];
		mgm_loop_mod_1[zfxt_xh]=mgm_loop_mod[zfxt_xh];
		zxhm_run_h_1[zfxt_xh]=ai_run_h[nfw[3]];
		det_y1_h_start_1[zfxt_xh]=0;
		cont_gm_fb[zfxt_xh]=0;
        cont_y0_h[zfxt_xh]=0;
		sp0_1[zfxt_xh]=SP[nsp0];
		if(cont_mmj_run[zfxt_xh]>0)cont_mmj_run[zfxt_xh]=32000;
		con_msf_call[zfxt_xh]=2;
		myl_state_1[zfxt_xh]=myl_state[zfxt_xh];
		return;
	}

	//一键启磨（倒风）期间（20分钟内），提高磨温度上限，温度暂态，冷风门联锁保护不投入。
	aa=max(0.5,xz[xz_xh].xz[12]);
	if((1==mgm_loop_mod[zfxt_xh] || 1==msf_loop_mod[zfxt_xh] || cont_mmj_run[zfxt_xh]>0) && cont_mmj_run[zfxt_xh]<zhfxt_start_time){
	    ai_run_h[ny1]=y1_run_h_his[zfxt_xh][0];//启磨期间，司炉不允许修改磨温度运行上限值
		det_y1_h_start=max(0.001,xz[xz_xh].xz[21]);
		lfm_ls=0;
		mwd_ls=1000.0;
	}
	else det_y1_h_start=0.0;
	if(det_y1_h_start>det_y1_h_start_1[zfxt_xh])ai_run_h[ny1]=ai_run_h[ny1]+xz[xz_xh].xz[21];//启磨发生，提高温度上限
	if(det_y1_h_start<det_y1_h_start_1[zfxt_xh])ai_run_h[ny1]=ai_run_h[ny1]-xz[xz_xh].xz[21];//启磨完成，恢复温度上限

	//一键停磨，降低磨出口温度上限，防止超温
	if(2!=mgm_loop_mod_1[zfxt_xh] && 2==mgm_loop_mod[zfxt_xh])ai_run_h[ny1]=ai_run_h[ny1]+xz[xz_xh].xz[22];
	if(2==mgm_loop_mod_1[zfxt_xh] && 2!=mgm_loop_mod[zfxt_xh])ai_run_h[ny1]=ai_run_h[ny1]-xz[xz_xh].xz[22];

	ai_run_l[ny1]=ai_run_h[ny1]-xz[xz_xh].xz[5]-det_y1_h_start;

	
	
	//计算回路手自动
	if((0==msf_loop_mod_1[zfxt_xh] && msf_loop_mod[zfxt_xh]>0) || (0==mgm_loop_mod_1[zfxt_xh] && mgm_loop_mod[zfxt_xh]>0)){
		for(i=0;i<10;i++) if(nao[i]>=0)sd[i]=auto_flag;//一键启停或倒风操作，所有风门投自动
	}
	zd_num=0;
	
	if(0==zhifxt_type)k=3;//乏气送粉，温热冷  投自动
	else{                 //热风送粉，温热冷再投自动
		if(nao[0]>=0)k=4; //有温风门
		else         k=3; //无温风门
	}
	              
	for(i=0;i<4;i++){
		if(auto_flag==sd[i]){
			if(AOTYPE_PULSE==aopoint[nao[i]].wType)               zxq->zxqdd[nao[i]]=1;//执行器点动控制
			if(msf_loop_mod[zfxt_xh]>0 || mgm_loop_mod[zfxt_xh]>0)zxq->zxqdd[nao[i]]=0;//倒风或启停磨期间非点动控制，2018-04-16，天津

			if(y0_erro_cont[zfxt_xh]>10 || -56==aipoint[ny0].nRet){//内环y0故障
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=30;
			}
		    if(y1_erro_cont[zfxt_xh]>10 || -56==aipoint[ny1].nRet){//外环y1故障
			    sd[i]=manu_flag;
			    loop[iloop].wCutWarn=31;
		    }
		    j=ids[ids_xh].PointID[7];//电气联锁动作DI点
		    if(type_di==ids[ids_xh].PointType[7] && j>=0 && j<di_num){
				if(1==dipoint[j].dv){
					sd[i]=manu_flag;
			        loop[iloop].wCutWarn=49;
				}
			}
		}
		if(auto_flag==sd[i])zd_num++;
	}
	if(k==zd_num)msf_loop_auto[zfxt_xh]=auto_flag;
	else        {msf_loop_auto[zfxt_xh]=manu_flag; for(i=0;i<k;i++)sd[i]=manu_flag;}


	//计算lf_top：-1下限；1上限；
	i=0;j=0;k=0;lf_yd[zfxt_xh]=0.0;lf_yd1=0.0;lf_top=0;
	if(auto_flag==sd[0]){//温风门
		bb=1.0;//风门加权系数
		aa=max(0.0,bb*(aopoint[nao[0]].av-ai_run_l[nfw[0]]-fmsc[0]));
		i++;
		if(-1==fm_top[0]){j++;aa=0.0;}
		if( 1==fm_top[0])k++;
		lf_yd[zfxt_xh]=lf_yd[zfxt_xh]+bb*aa;
		lf_yd1=lf_yd1+aa/max(1.0,xz[xz_xh].xz[8]);
	}
	if(auto_flag==sd[2] && 0==lfm_ls){//冷风门
		bb=1.0;//风门加权系数
		aa=max(0.0,bb*(aopoint[nao[2]].av-ai_run_l[nfw[2]]-fmsc[2]));
		i++;
		if(-1==fm_top[2]){j++;aa=0.0;}
		if( 1==fm_top[2])k++;
		lf_yd[zfxt_xh]=lf_yd[zfxt_xh]+bb*aa;
		lf_yd1=lf_yd1+aa/max(1.0,xz[xz_xh].xz[10]);
	}
	if(auto_flag==sd[3]){//再循环门
		bb=1.0;//风门加权系数
		aa=max(0.0,(aopoint[nao[3]].av-ai_run_l[nfw[3]]-fmsc[3]));
		i++;
		if(-1==fm_top[3]){j++;aa=0.0;}
		if( 1==fm_top[3])k++;
		lf_yd[zfxt_xh]=lf_yd[zfxt_xh]+bb*aa;
		lf_yd1=lf_yd1+aa/max(1.0,xz[xz_xh].xz[9]);
	}
	if(i>0){
		if(     j==i)lf_top=-1;
		else if(k==i)lf_top= 1;
	}
	

	//计算y0、y1历史数据初值
	myl_his[zfxt_xh][0]=aipoint[ny0].av;
	mwd_his[zfxt_xh][0]=aipoint[ny1].av;
	
	j=min(5,(zhfxt_his_time-1));
	de0=myl_his[zfxt_xh][j]-myl_his[zfxt_xh][0];

	j=min(30,(zhfxt_his_time-1));
	de1=mwd_his[zfxt_xh][j]-mwd_his[zfxt_xh][0];
	
	if(0==pid_test && auto_flag==msf_loop_auto[zfxt_xh] && 0==auto_test){
		SP[nsp0]=max((sp0_1[zfxt_xh]-xz[xz_xh].xz[1]),SP[nsp0]);
		SP[nsp0]=min((sp0_1[zfxt_xh]+xz[xz_xh].xz[1]),SP[nsp0]);
	}

	e0=SP[nsp0]-aipoint[ny0].av;//磨压力偏值
	e1=SP[nsp1]-aipoint[ny1].av;//磨温度偏差

    //计算磨出口温度规范值：高高、高、中高、中、低、低低
	mwd_hh[zfxt_xh]=ai_run_h[ny1];
	mwd_h[zfxt_xh] =ai_run_h[ny1]-xz[xz_xh].xz[6];
    mwd_l[zfxt_xh] =ai_run_l[ny1]+xz[xz_xh].xz[6];
	mwd_ll[zfxt_xh]=ai_run_l[ny1];
	mwd_m[zfxt_xh] =(mwd_h[zfxt_xh]+mwd_l[zfxt_xh])/2.0;
	mwd_mh=mwd_h[zfxt_xh]-xz[xz_xh].xz[7];
	mwd_mh=max(mwd_mh,0.5*(mwd_m[zfxt_xh]+mwd_h[zfxt_xh]));

	//磨煤机出口温度状态
	if(     aipoint[ny1].av>mwd_ls)               mwd_state[zfxt_xh]= 5;//磨温度特高,联锁逻辑强制开冷风门
	else if(aipoint[ny1].av>mwd_hh[zfxt_xh]+3.0)  mwd_state[zfxt_xh]= 4;//磨温度特高,联锁逻辑强制开冷风门
	else if(aipoint[ny1].av>mwd_hh[zfxt_xh]+1.5)  mwd_state[zfxt_xh]= 3;//磨温度特高,联锁逻辑强制开冷风门
	else if(aipoint[ny1].av>mwd_hh[zfxt_xh])      mwd_state[zfxt_xh]= 2;//磨温度高高
	else if(aipoint[ny1].av>mwd_h[zfxt_xh])       mwd_state[zfxt_xh]= 1;//磨温度较高
	else if(aipoint[ny1].av>mwd_l[zfxt_xh])       mwd_state[zfxt_xh]= 0;//磨温度正常
	else if(aipoint[ny1].av>mwd_ll[zfxt_xh])      mwd_state[zfxt_xh]=-1;//磨温度较低
	else if(aipoint[ny1].av>(mwd_ll[zfxt_xh]-1.5))mwd_state[zfxt_xh]=-2;//磨温度低低,磨送风温度暂态cont1_zt
	else if(aipoint[ny1].av>(mwd_ll[zfxt_xh]-2.5))mwd_state[zfxt_xh]=-3;//磨温度特低,磨给煤温度暂态PID控制，快速减煤
	else if(aipoint[ny1].av>(mwd_ll[zfxt_xh]-4.0))mwd_state[zfxt_xh]=-4;//磨温度特低,磨给煤温度暂态PID控制，快速减煤
	else                                          mwd_state[zfxt_xh]=-5;//磨温度超低,磨给煤温度急停给煤机。

	//磨煤机入口压力状态信号送con_mgm.c 
	aa=0.5*(fzloop[fz_loop[0]].fzst[4]+fzloop[fz_loop[0]].fzst[3]);
	bb=2*fzloop[fz_loop[0]].fzst[4];
	cc=2.5*fzloop[fz_loop[0]].fzst[4];
    if(     e0<-fzloop[fz_loop[0]].fzst[4])     myl_state[zfxt_xh]= 5;//磨压力特高，PID快速控制磨入口压力；
    else if(e0<-fzloop[fz_loop[0]].fzst[3])     myl_state[zfxt_xh]= 4;//磨压力高高，PID快速控制磨入口压力；
    else if(e0<-fzloop[fz_loop[0]].fzst[2])     myl_state[zfxt_xh]= 3;//磨压力高高，PID快速控制磨入口压力；
    else if(e0<-fzloop[fz_loop[0]].fzst[1])     myl_state[zfxt_xh]= 2;//磨压力高高，PID快速控制磨入口压力；
    else if(e0<-fzloop[fz_loop[0]].fzst[0])     myl_state[zfxt_xh]= 1;//磨压力较高，计时延时启动PID快速控制磨入口压力；
    else if(e0< fzloop[fz_loop[0]].fzst[0])     myl_state[zfxt_xh]= 0;//磨压力适中，不调节
    else if(e0< fzloop[fz_loop[0]].fzst[1])     myl_state[zfxt_xh]=-1;//磨压力较低，FZ
    else if(e0< fzloop[fz_loop[0]].fzst[2])     myl_state[zfxt_xh]=-2;//磨压力较低，FZ
    else if(e0< fzloop[fz_loop[0]].fzst[3])     myl_state[zfxt_xh]=-3;//磨压力较低，FZ
    else if(e0< fzloop[fz_loop[0]].fzst[4])     myl_state[zfxt_xh]=-4;//磨压力较低，FZ
    else if(e0<(1.5*fzloop[fz_loop[0]].fzst[4]))myl_state[zfxt_xh]=-5;//磨压力较低，FZ
    else if(e0<(2.0*fzloop[fz_loop[0]].fzst[4]))myl_state[zfxt_xh]=-6;//磨压力较低，FZ
    else if(e0<(2.5*fzloop[fz_loop[0]].fzst[4]))myl_state[zfxt_xh]=-7;//磨压力较低，FZ
    else if(e0<(3.5*fzloop[fz_loop[0]].fzst[4]))myl_state[zfxt_xh]=-8;//磨压力较低，FZ
    else if(e0<(4.0*fzloop[fz_loop[0]].fzst[4]))myl_state[zfxt_xh]=-9;//磨压力较低，FZ
    else                                        myl_state[zfxt_xh]=-10;//磨压力低低，fz
	
	
	//计算历史数据初值
	rfm_his[zfxt_xh][0]=aopoint[nao[1]].av;
	aa=0.0;j=(short)min(fw_cycle,fw_his_time);
	for(i=0;i<j;i++)aa=aa+rfm_his[zfxt_xh][i];
	rfm_aver_his[zfxt_xh][0]=aa/(float)j;

	y1_run_h_his[zfxt_xh][0]=ai_run_h[ny1];

	//统计风门震荡次数
	aa=1.5;
	fw_hgh_cs2=0;fw_low_cs2=0;
	k=0;j=(short)min(10*fw_cycle,(fw_his_time-1));
	for(i=j;i>0;i--){
		if(k!= 1 && rfm_his[zfxt_xh][i]<(rfm_aver_his[zfxt_xh][i]+aa) && rfm_his[zfxt_xh][i-1]>(rfm_aver_his[zfxt_xh][i-1]+aa)){fw_hgh_cs2++;k= 1;}//越上限
		if(k!=-1 && rfm_his[zfxt_xh][i]>(rfm_aver_his[zfxt_xh][i]-aa) && rfm_his[zfxt_xh][i-1]<(rfm_aver_his[zfxt_xh][i-1]-aa)){fw_low_cs2++;k=-1;}//越下限
	}
	k=7;
	if(fw_hgh_cs2>=k && fw_low_cs2>=k && 0!=cont_msf_zt0[zfxt_xh] && 0==cont_zn[zfxt_xh])cont_zn[zfxt_xh]=6*(short)fw_cycle;
	
	if(pidloop[pid_loop[0]].pid[1]>9999.0 || pidloop[pid_loop[1]].pid[1]>9999.0 )cont_zn[zfxt_xh]=0;


	//统计y0、y1的故障次数
	if(aipoint[ny0].nRet!=0)y0_erro_cont[zfxt_xh]++;
	else                    y0_erro_cont[zfxt_xh]=0;
	if(y0_erro_cont[zfxt_xh]>100)y0_erro_cont[zfxt_xh]=100;

	if(aipoint[ny1].nRet!=0)y1_erro_cont[zfxt_xh]++;
	else                    y1_erro_cont[zfxt_xh]=0;
	if(y1_erro_cont[zfxt_xh]>100)y1_erro_cont[zfxt_xh]=100;


    //温度暂态计算：高高、低低有裕度
	if(mwd_state[zfxt_xh]>1 || (mwd_state[zfxt_xh]<-1 && (lf_yd[zfxt_xh]>10 || myl_state[zfxt_xh]<-2)))cont_msf_zt1[zfxt_xh]=2*Ti[1];//温度高高
	if(fabs(mwd_state[zfxt_xh])<1 && fabs(de1)<fzloop[fz_loop[1]].fzst[6])cont_msf_zt1[zfxt_xh]=0;//温度适中且变化平缓，取消暂态控制

//	if(2==mgm_loop_mod[zfxt_xh])cont_msf_zt1[zfxt_xh]=Ti[1];//一键停磨,2019-11-15取消

	//压力暂态暂态计算，磨压力长时间较高、磨压力高高
	j=6*fz0_time;
    if(myl_state[zfxt_xh]>0)cont_y0_h[zfxt_xh]=cont_y0_h[zfxt_xh]+1;
    if(myl_state[zfxt_xh]>1)cont_y0_h[zfxt_xh]=cont_y0_h[zfxt_xh]+1;
	if(myl_state[zfxt_xh]<1)cont_y0_h[zfxt_xh]=0;
	if(cont_y0_h[zfxt_xh]>j)cont_y0_h[zfxt_xh]=j+1;
	
//    if(cont_y0_h[zfxt_xh]>j || myl_state[zfxt_xh]>=3)       cont_msf_zt0[zfxt_xh]=2*Ti[0];//压力高高，进入暂态
    if((myl_state[zfxt_xh]>0 && de0>(2.0*fzloop[fz_loop[0]].fzst[3])) || myl_state[zfxt_xh]>=3)cont_msf_zt0[zfxt_xh]=2*Ti[0];//压力高高，进入暂态
	if(myl_state_1[zfxt_xh]>0 && myl_state[zfxt_xh]<1  &&   
	   msf_loop_mod[zfxt_xh]!=1 && mgm_loop_mod[zfxt_xh]!=1)cont_msf_zt0[zfxt_xh]=0;      //压力恢复，暂态停止

	//参数整定
	if(1==pid_test){cont_msf_zt0[zfxt_xh]=2;cont_msf_zt1[zfxt_xh]=0;SP[nsp1]=aipoint[ny1].av;cont1[zfxt_xh]=5;}
	if(2==pid_test){
        SP[nsp1]=mwd_m[zfxt_xh];
	    cont_msf_zt1[zfxt_xh]=3;
		cont_msf_zt0[zfxt_xh]=0;
		cont0[zfxt_xh]=5;
		myl_state[zfxt_xh]=0;
	}

	//计算压力温度控制模式：压力暂态(压力高)优先、温度暂态（高低温）次之、稳态压力（压力低或稳态调温）
	SP[nsp1]=aipoint[ny1].av;
	if(cont_msf_zt0[zfxt_xh]!=0 || (myl_state[zfxt_xh]<-4 && mgm_loop_mod[zfxt_xh]!=2)){//压力控制:正压PID，过低FUZZY
		yl_wd_ctrl=0;
		cont_msf_zt1[zfxt_xh]=0;
	}
	else{
		if(cont_msf_zt1[zfxt_xh]!=0){//温度控制：pid
			yl_wd_ctrl=1; 
			SP[nsp1]=mwd_m[zfxt_xh];
		}
		else yl_wd_ctrl=0;//压力控制
	}

	e1=SP[nsp1]-aipoint[ny1].av;//温度偏差
    
	//出口温度暂态调节，e1赋初值
	if(0==cont_msf_zt1_1[zfxt_xh] && 0!=cont_msf_zt1[zfxt_xh]){
		if(e1>1.0 && lf_yd[zfxt_xh]<10.0)e1_1[zfxt_xh]=e1;                        //温、再循环门没有关的余地，热风门不能快速打开。
		else                             e1_1[zfxt_xh]=xz[xz_xh].xz[2]*e1;        //温、再循环门  有关的余地，热风门可以快速打开。
		if(2==msf_loop_mod[zfxt_xh] || 2==mgm_loop_mod[zfxt_xh])e1_1[zfxt_xh]=0.0;//停磨期间热风门快速关闭
		cont1[zfxt_xh]=0;
	}

	//压力暂态，e0_1赋初值
	if(0==cont_msf_zt0_1[zfxt_xh] && 0!=cont_msf_zt0[zfxt_xh]){
		e0_1[zfxt_xh]=xz[xz_xh].xz[3]*e0;
		cont0[zfxt_xh]=0;
	}

	if(cont_zn[zfxt_xh]>0)zn_xs=0.3;
	else                  zn_xs=1.0;



	for(i=0;i<nao_num;i++)du[i]=0.0;
	du_lf=0.0;du_rf=0.0;

	//磨入口风压自动
	if((1==mgm_loop_mod[zfxt_xh] || 1==msf_loop_mod[zfxt_xh]) && pid_loop[2]>=0)controler0=pid_loop[2];//启磨采用小Kp
	else                                                                        controler0=pid_loop[0];
	if(auto_flag==msf_loop_auto[zfxt_xh]){
		if(cont0[zfxt_xh]>0)du0_tmp=0.0;
		else{
			if(0!=cont_msf_zt0[zfxt_xh]){//PID控制方式
				cont0[zfxt_xh]=(short)max(1,pidloop[controler0].pid[4]);
			    du0_tmp=pid(zn_xs*pidloop[controler0].pid[0],pidloop[controler0].pid[1],
				                  pidloop[controler0].pid[2],pidloop[controler0].pid[3],
				                  pidloop[controler0].pid[4],pidloop[controler0].pid[5],
				                  pidloop[controler0].pid[6],pidloop[controler0].pid[7],
				                  pidloop[controler0].pid[8],&e0, &e0_1[zfxt_xh], &ud0_1[zfxt_xh]);
			}
			else{// 稳态 Fuzzy 控制方式
				du0_tmp=fuzzy(fz_loop[0], e0, de0);
				if(myl_state[zfxt_xh]>0)du0_tmp=2.0*du0_tmp;   //正压，快速拉回负压区，2019-11-13
				if(     myl_state[zfxt_xh]<-9)du0_tmp=3.0*du0_tmp;
				else if(myl_state[zfxt_xh]<-8)du0_tmp=2.5*du0_tmp;
				else if(myl_state[zfxt_xh]<-7)du0_tmp=2.0*du0_tmp;
				else if(myl_state[zfxt_xh]<-5)du0_tmp=1.5*du0_tmp;
				
				if(fabs(du0_tmp)>0.001)cont0[zfxt_xh]=fz0_time;
				else                   cont0[zfxt_xh]=0;
			}
		}
		du0_tmp=du0_tmp+fb0;

        if(1==pid_test)du[1]=du0_tmp;//整定内环PID参数
	    else if(0==yl_wd_ctrl){//压力控制
			if(du0_tmp>0.000001){      //加风
				if(mwd_state[zfxt_xh]>=2){//温度高高-超上限
					if(lf_top<1)du_lf=du0_tmp; //温度高，加冷风                                               
					else{                      //冷风到上限，减热风
						if(     de1>fzloop[fz_loop[1]].fzst[7]) du_rf=-fzloop[fz_loop[1]].fz[0][3]*fzloop[fz_loop[1]].fzst[9];    //温度下降4，关热风1
						else if(de1>fzloop[fz_loop[1]].fzst[6]) du_rf=-fzloop[fz_loop[1]].fz[1][3]*fzloop[fz_loop[1]].fzst[9];    //温度下降3，关热风2
						else if(de1>fzloop[fz_loop[1]].fzst[5]) du_rf=-fzloop[fz_loop[1]].fz[2][3]*fzloop[fz_loop[1]].fzst[9];    //温度下降2，关热风3
						else if(de1>0)                          du_rf=-fzloop[fz_loop[1]].fz[3][3]*fzloop[fz_loop[1]].fzst[9];    //温度下降1，关热风4
						else if(de1>-fzloop[fz_loop[1]].fzst[5])du_rf=-fzloop[fz_loop[1]].fz[4][6]*fzloop[fz_loop[1]].fzst[9];    //温度升高1，关热风5
						else                                    du_rf=-fzloop[fz_loop[1]].fz[4][6]*fzloop[fz_loop[1]].fzst[9]*1.5;//温度升高2，关热风6
						if(0==cont_gmj_run[zfxt_xh])du_rf=2*du_rf;
					}
					if(de1>fzloop[fz_loop[1]].fzst[5] && lf_top<1 && fm_top[1]<1){//温降快，补热风；
						du_lf=0.7*du0_tmp;
					    du_rf=0.3*du0_tmp;
					}
				}
				else if(1==mwd_state[zfxt_xh]){//温度较高
					if(de1<0.0){//温不降，先加冷，后减热
						if(lf_top<1)du_lf=du0_tmp;
						else        du_rf=-fzloop[fz_loop[1]].fz[0][3]*fzloop[fz_loop[1]].fzst[9];
					}
					else{//温下降
						if(de1>fzloop[fz_loop[1]].fzst[7]){du_rf=1.5*du0_tmp;du_lf=-0.5*du0_tmp;}//温降快3，加热减冷；
						if(de1>fzloop[fz_loop[1]].fzst[6]){du_rf=0.7*du0_tmp;du_lf=0.3*du0_tmp;} //温降快2，加热加冷；
						if(de1>fzloop[fz_loop[1]].fzst[5]){du_rf=0.5*du0_tmp;du_lf=0.5*du0_tmp;} //温降快1，加热加冷；
						else                                                 du_lf=du0_tmp;      //温降慢，     加冷；
					}
				}
                //温度<中,非启停磨过程；或温度低，启停磨过程。2018-12-06一汽
				else if((0==(mgm_loop_mod[zfxt_xh]+msf_loop_mod[zfxt_xh]) && aipoint[ny1].av<mwd_m[zfxt_xh]) ||
					    (0!=(mgm_loop_mod[zfxt_xh]+msf_loop_mod[zfxt_xh]) && mwd_state[zfxt_xh]<=-1)){
					if(fm_top[1]<1){      //温度低，加热风
						du_rf=du0_tmp;
						if(fm_top[2]>-1){ //若冷风门开，同时关冷风门
							aa=min(aopoint[nao[2]].av/max(1.0,xz[xz_xh].xz[10]),du0_tmp);
						    du_rf=du_rf+aa;
						    du_lf=-aa;       
						}
					}
					else du_lf=-fzloop[fz_loop[1]].fz[0][3]*fzloop[fz_loop[1]].fzst[9];//温度低，热风已经全开，关冷风
					if(de1<-fzloop[fz_loop[1]].fzst[5] && lf_top<1 && fm_top[1]<1){    //温升快，加热风同时补冷风;
					    du_rf=0.7*du0_tmp;
						du_lf=0.3*du0_tmp;
					}
				}
				else {//中<温度<中上
					if(     de1<-fzloop[fz_loop[1]].fzst[6] && lf_top<1)   du_lf=du0_tmp; //温升快，加冷风
					else if(de1> fzloop[fz_loop[1]].fzst[6] && fm_top[1]<1)du_rf=du0_tmp; //温降快，加热风
					else{                                                                 //温度稳，
						if(lf_top<1 && fm_top[1]<1){du_lf=du0_tmp/2.0;du_rf=du0_tmp/2.0;} //温度稳，同加冷热风
						else{                                                             //温度稳，风门到限，微加冷或热风
							aa=min(du0_tmp,(fzloop[fz_loop[0]].fz[0][3]*fzloop[fz_loop[0]].fzst[9]));                   
							du_lf=aa;
						    du_rf=aa;
						}
					}
				}
				if(fabs(du_rf)<0.001 && fabs(du_lf)<0.001 && 1!=auto_test && 0==pid_test && 0==cont_msf_zt0[zfxt_xh])cont0[zfxt_xh]=0;
			}
			else if(du0_tmp<-0.000001){//减风
				if(mwd_state[zfxt_xh]>= 1){//温度高
					if(fm_top[1]>-1)du_rf=du0_tmp; //先减热风
					else            du_lf=du0_tmp; //后减冷风
					if(de1>fzloop[fz_loop[1]].fzst[5] && lf_top>-1 && fm_top[1]>-1){//温降快，补减冷风
						du_rf=0.7*du0_tmp;
					    du_lf=0.3*du0_tmp;
					}
				}
                //温度不高,非启停磨过程；或温度低，启停磨过程。2018-12-06一汽
				else if((0==(mgm_loop_mod[zfxt_xh]+msf_loop_mod[zfxt_xh]) && ((aipoint[ny1].av<mwd_mh && de1>0.01) || aipoint[ny1].av<mwd_m[zfxt_xh])) 
					 || (0!=(mgm_loop_mod[zfxt_xh]+msf_loop_mod[zfxt_xh]) && mwd_state[zfxt_xh]<0)){
					if(lf_top>-1){du_lf=du0_tmp; if(0==cont_msf_zt0[zfxt_xh])du_lf=2.0*du_lf;} //先减冷风
					else          du_rf=du0_tmp; //后减热风
					if(de1<-fzloop[fz_loop[1]].fzst[5] && lf_top>-1 && fm_top[1]>-1){//温升快，补减热风;
					    du_lf=0.7*du0_tmp;
						du_rf=0.3*du0_tmp;
					}
				}
				else{//温度中
					if(  de1<-fzloop[fz_loop[1]].fzst[6] && fm_top[1]>-1)du_rf=du0_tmp;     //温升快，减热风
					else if(de1> fzloop[fz_loop[1]].fzst[6] && lf_top>-1)du_lf=du0_tmp;     //温降快，减冷风
					else if(lf_top>-1 && fm_top[1]>-1){du_lf=du0_tmp/2.0;du_rf=du0_tmp/2.0;}//温度稳，同减冷热风
					else                              {du_lf=du0_tmp    ;du_rf=du0_tmp;}    
				}
				if(fabs(du_rf)<0.001 && fabs(du_lf)<0.001 && 1!=auto_test && 0==pid_test && 0==cont_msf_zt0[zfxt_xh])cont0[zfxt_xh]=0;
			}

			//压力温度均稳态，适当微调温度
			if(0==myl_state[zfxt_xh] && mgm_loop_mod[zfxt_xh]<1 && msf_loop_mod[zfxt_xh]<1){//2019-11-11川维
				du1_tmp=0;
				if(aipoint[ny1].av>mwd_h[zfxt_xh]){//温度较高，减热风，加冷风
					if(cont_wt_tw[zfxt_xh]>=0 && fm_top[1]>-1 && lf_top<1){
						e1=min((mwd_m[zfxt_xh]-aipoint[ny1].av),-(0.0001+fzloop[fz_loop[1]].fzst[0]));
					    du1_tmp=fuzzy(fz_loop[1], e1, de1);
					    du1_tmp=max(du1_tmp,-(fzloop[fz_loop[0]].fz[2][3]*fzloop[fz_loop[0]].fzst[9]));
						if(du1_tmp<-0.0001){
							du_rf= du1_tmp;   
							du_lf=-du1_tmp;
						    cont_wt_tw[zfxt_xh]=-fz1_time;
						}
					}
				}
				else if(aipoint[ny1].av<mwd_l[zfxt_xh]){//温度较低，加热风，减冷风
					if(cont_wt_tw[zfxt_xh]<=0 && fm_top[1]<1 && lf_top>-1){
						e1=max((mwd_mh-aipoint[ny1].av),(0.0001+fzloop[fz_loop[1]].fzst[0]));
					    du1_tmp=fuzzy(fz_loop[1], e1, de1);
						du1_tmp=min(du1_tmp,lf_yd1);
						if(du1_tmp>0.1){
							du_rf= du1_tmp; 
							du_lf=-du1_tmp;
							cont_wt_tw[zfxt_xh]=fz1_time;
						}
					}
				}
				else if(aipoint[ny1].av<mwd_mh){//温度略低，温冷再及热风门有开度，关冷开热
					if(cont_wt_tw[zfxt_xh]<=0 && fm_top[1]<1 && lf_top>-1){
						e1=max((mwd_mh-aipoint[ny1].av),(0.001+fzloop[fz_loop[1]].fzst[0]));
					    du1_tmp=fuzzy(fz_loop[1], e1, de1);
						du1_tmp=min(du1_tmp,lf_yd1);
					    if(du1_tmp>0.1){
							du_rf= 0.5*du1_tmp;
							du_lf=-0.5*du1_tmp;
							cont_wt_tw[zfxt_xh]=fz1_time;
						}
					}
    			}
			}
		}
	}
	else{ //回路为手动控制状态
		e0_1[zfxt_xh]=e0;
		ud0_1[zfxt_xh]=0.0;
		cont0[zfxt_xh]=0;
		cont_msf_zt0[zfxt_xh]=0;

		e1_1[zfxt_xh]=e1;
		ud1_1[zfxt_xh]=0.0;
		cont1[zfxt_xh]=0;
		cont_msf_zt1[zfxt_xh]=0;
		cont_wt_tw[zfxt_xh]=0;
        cont_y0_h[zfxt_xh]=0;
		cont_lf_close[zfxt_xh]=0;
	}
	

	//磨出口温度暂态控制
	controler1=pid_loop[1];
	if(1==yl_wd_ctrl && auto_flag==msf_loop_auto[zfxt_xh]){//温度暂态
		cont0[zfxt_xh]=2;
		if(cont1[zfxt_xh]>0)du1_tmp=0.0;
		else{
			cont1[zfxt_xh]=(short)max(1,pidloop[controler1].pid[4]);
			du1_tmp=pid(pidloop[controler1].pid[0],pidloop[controler1].pid[1],
				        pidloop[controler1].pid[2],pidloop[controler1].pid[3],
				        pidloop[controler1].pid[4],pidloop[controler1].pid[5],
				        pidloop[controler1].pid[6],pidloop[controler1].pid[7],
				        pidloop[controler1].pid[8],&e1, &e1_1[zfxt_xh], &ud1_1[zfxt_xh]);

		}

		//计算冷、热风控制逻辑
		if(2==pid_test){//整定外环pid参数
		    cont0[zfxt_xh]=5;
			du[1]=du1_tmp;
			du_lf=-du1_tmp;
			fb1=0.0;
			fb0=0.0;
		}
		else{                                      //正常运行
			for(i=0;i<6;i++)if(fabs(y1_run_h_his[zfxt_xh][i]-y1_run_h_his[zfxt_xh][0])>0.01)du1_tmp=0.0;//调整温度上限，暂停调节

			if(du1_tmp>0){//加温——减冷、加热
				if(myl_state[zfxt_xh]>=0){//压力不低——减冷风
                    du_lf=-du1_tmp;
				    if(lf_top<0 && myl_state[zfxt_xh]>0 && fm_top[1]>-1){//冷全关、打正压，减热风
						du_rf=-fzloop[fz_loop[0]].fz[1][3]*fzloop[fz_loop[0]].fzst[9];
                        cont_msf_zt0[zfxt_xh]=2*Ti[0];
					}
				}
				else{//压力低——加热风
					if(fm_top[1]<1)du_rf= du1_tmp; //先加热风                         
					else           du_lf=-du1_tmp; //后减冷风

					//非起停磨过程，根据压力限制冷热风调节速度，防止打正压
					if(msf_loop_mod[zfxt_xh]<1 && mgm_loop_mod[zfxt_xh]<1 && lf_top>-1 && fm_top[1]<1){
						if(     myl_state[zfxt_xh]>=-2)                                   {du_rf=0.0;        du_lf=-1.0*du1_tmp;}//不加热、快减冷
						else if(myl_state[zfxt_xh]>=-4 || -de0>fzloop[fz_loop[0]].fzst[5]){du_rf=0.5*du1_tmp;du_lf=-0.5*du1_tmp;}//中加热、中减冷
						else if(-de0>(0.2*fzloop[fz_loop[0]].fzst[5]))                    {du_rf=0.7*du1_tmp;du_lf=-0.3*du1_tmp;}//快加热、慢减冷
					}
				}
			}
			else{//减温，du1_tmp<0，减热、加冷
				if(2==mgm_loop_mod[zfxt_xh])du_rf=2.0*du_rf;//停磨时加速降温，2019-11-21川维
				if(myl_state[zfxt_xh]>=-2){//压力不低——减热风
					du_rf=du1_tmp;                 
					if(fm_top[1]<0 && myl_state[zfxt_xh]>0 && lf_top>-1){//热全关、打正压，减冷风
						du_lf=-fzloop[fz_loop[0]].fz[1][3]*fzloop[fz_loop[0]].fzst[9];
                        cont_msf_zt0[zfxt_xh]=2*Ti[0];
					}
				    if(2==mgm_loop_mod[zfxt_xh])du_rf=min(-0.5,du_rf);//一键停制粉，快关热风门，2019-11-21川维
				}
				else{//压力低——加冷风
					if(lf_top<1)du_lf=-du1_tmp;  //先加冷风
					else        du_rf= du1_tmp;  //后减热风
					
					//非起停磨过程，根据压力限制冷热风调节速度，防止打正压
					if(msf_loop_mod[zfxt_xh]<1 && mgm_loop_mod[zfxt_xh]<1 && fm_top[1]>-1 && lf_top<1){//断煤发生，快减热风
						if(     myl_state[zfxt_xh]>=-3)                                   {du_rf=0.7*du1_tmp;du_lf=-0.3*du1_tmp;}//快减热、慢加冷
						else if(myl_state[zfxt_xh]>=-4 || -de0>fzloop[fz_loop[0]].fzst[5]){du_rf=0.5*du1_tmp;du_lf=-0.5*du1_tmp;}//中减热、中加冷
						else if(-de0>(0.5*fzloop[fz_loop[0]].fzst[5]))                    {du_rf=0.3*du1_tmp;du_lf=-0.7*du1_tmp;}//慢减热、快加冷
					}
				}
			}
		}
	}

	//冷风裕度大，快速减冷风，提高磨温度,2019-11-14川维，启磨后温、再风关的慢。
	if(auto_flag==msf_loop_auto[zfxt_xh] && lf_yd[zfxt_xh]>0.1 && mwd_state[zfxt_xh]<2 && cfyl_state[zfxt_xh]>1
		&& 0==cont_lf_close[zfxt_xh] && mgm_loop_mod[zfxt_xh]<1 && cont_mmj_run[zfxt_xh]>60){
		//根据温度，计算关冷风量
		aa=0.0;
		if(aipoint[ny1].av>mwd_h[zfxt_xh]){//较高
			if(de1>fzloop[fz_loop[1]].fzst[7])aa=min(100.0,lf_yd[zfxt_xh]);//下降快快
			else if(de1>fzloop[fz_loop[1]].fzst[5] && cont_mmj_run[zfxt_xh]<300)aa=min(50.0,lf_yd[zfxt_xh]);//启磨初期，快关冷风
		}
		else if(aipoint[ny1].av>mwd_m[zfxt_xh] && de1>fzloop[fz_loop[1]].fzst[6])aa=min(50.0,lf_yd[zfxt_xh]);//中上，下降快
		else if(aipoint[ny1].av>mwd_l[zfxt_xh] && de1>-0.001)                    aa=min(50.0,lf_yd[zfxt_xh]);//中下，不升
		else if(de1>-fzloop[fz_loop[1]].fzst[6])                                 aa=min(50.0,lf_yd[zfxt_xh]);//下，上升慢
		
		if(fabs(aa)>0.01)cont_lf_close[zfxt_xh]=fz0_time; 
		if(cont_mmj_run[zfxt_xh]<600)cont_lf_close[zfxt_xh]=cont_lf_close[zfxt_xh]/2;

		cc=0.0;//热风门AO增量
		if(aa>0.01){
		    //关冷风
			if(1==sd[2]){
				if(aopoint[nao[2]].av>0.1){
					if(aa>aopoint[nao[2]].av)aa=aa-aopoint[nao[2]].av;
			        else                     aa=0.0;
			        cc=cc+aopoint[nao[2]].av/max(1.0,xz[xz_xh].xz[10]);
                    aopoint[nao[2]].av=0.0;
			        fm_top[2]=-1;
				}
		    }
		    //关温风
			if(1==sd[0]){
				if(aopoint[nao[0]].av>0.1){
					if(aa>aopoint[nao[0]].av)aa=aa-aopoint[nao[0]].av;
			        else                     aa=0.0;
			        cc=cc+aopoint[nao[0]].av/max(1.0,xz[xz_xh].xz[8]);
			        aopoint[nao[0]].av=0.0;
			        fm_top[0]=-1;
				}
		    }
		    
			//关再循环门
			aa=aa/max(1.0,xz[xz_xh].xz[9]);
		    du_lf=du_lf-aa;//关冷风
            cc=cc+aa;      //开热风			
		}

		//开热风的补偿系数
		if(     myl_state[zfxt_xh]<-6)bb=1.0;
		else if(myl_state[zfxt_xh]<-5)bb=0.9;
		else if(myl_state[zfxt_xh]<-4)bb=0.8;
		else if(myl_state[zfxt_xh]<-3)bb=0.7;
		else if(myl_state[zfxt_xh]<-2)bb=0.6;
		else if(myl_state[zfxt_xh]<-1)bb=0.5;
		else if(myl_state[zfxt_xh]<0 )bb=0.4;
		else if(myl_state[zfxt_xh]<1 )bb=0.3;
		else                          bb=0.0;
		du_rf=du_rf+bb*cc;
	}
	
	//给煤量前馈：为防止打正压，加煤时关冷风，减煤时关热风。
	if(mgm_loop_mod[zfxt_xh]>0 || msf_loop_mod[zfxt_xh]>0 || cont_gmj_run[zfxt_xh]<zhfxt_start_time)fb1=0.0;
    if(mwd_state[zfxt_xh]>0)fb1=min(0.0,fb1);
    if(mwd_state[zfxt_xh]<0)fb1=max(0.0,fb1);
	if(fb1> 1.5) du_lf=du_lf-fb1;                  //加煤，关冷
	if(fb1<-1.5){du_rf=du_rf+fb1;du_lf=du_lf-fb1;} //减煤，关热、开冷
	
	//发生断煤，快关热风、快开冷风
	if(0==gmj_dmi_1[zfxt_xh] && gmj_dmi[zfxt_xh]>0){du_rf=du_rf+xz[xz_xh].xz[15]; du_lf=du_lf-xz[xz_xh].xz[15];}

    //冷风裕度小、磨入口压力高，热风不开19-11-14 川维
	if(lf_yd[zfxt_xh]<10.0 && du_rf>0.0 && mgm_loop_mod[zfxt_xh]<1 && msf_loop_mod[zfxt_xh]<1){
		if(     myl_state[zfxt_xh]>-2){du_rf=min(du_rf,0.0); if(0==cont_msf_zt0[zfxt_xh] && 0==cont_msf_zt1[zfxt_xh])du_lf=-lf_yd[zfxt_xh];}
		else if(myl_state[zfxt_xh]>-3) du_rf=min(du_rf,fzloop[fz_loop[0]].fz[0][3]*fzloop[fz_loop[0]].fzst[9]);
		else if(myl_state[zfxt_xh]>-4) du_rf=min(du_rf,fzloop[fz_loop[0]].fz[1][3]*fzloop[fz_loop[0]].fzst[9]);
		else if(myl_state[zfxt_xh]>-5) du_rf=min(du_rf,fzloop[fz_loop[0]].fz[2][3]*fzloop[fz_loop[0]].fzst[9]);
		else if(myl_state[zfxt_xh]>-6) du_rf=min(du_rf,fzloop[fz_loop[0]].fz[3][3]*fzloop[fz_loop[0]].fzst[9]);
		else if(myl_state[zfxt_xh]>-7) du_rf=min(du_rf,fzloop[fz_loop[0]].fz[4][3]*fzloop[fz_loop[0]].fzst[9]);
		else                           du_rf=min(du_rf,1.5*fzloop[fz_loop[0]].fz[4][3]*fzloop[fz_loop[0]].fzst[9]);
	}

	if(2==msf_loop_mod[zfxt_xh] || 2==mgm_loop_mod[zfxt_xh]){//停磨期间
		if(mwd_state[zfxt_xh]>0)du_rf=min(0.0,du_rf);                                        //温度高        ，热风不开
		if(mwd_state[zfxt_xh]>0 && myl_state[zfxt_xh]<0 && fm_top[1]>-1)du_lf=max(0.0,du_lf);//温度高、压力低，冷风不关
	}
	
	//一键停制粉过程、磨电流（工作在左侧）下降，关热，开冷、温、再。
	if(cont_close_rfm_when_stop[zfxt_xh]>0 && (mdl_aver_his[zfxt_xh][0]-mdl_aver_his[zfxt_xh][60])<-0.001){
		if(195==cont_close_rfm_when_stop[zfxt_xh])aa=5.0;//给煤减到一半时，快关热风
		else                                      aa=0.0;
		if(fm_top[1]>-1){
			du_rf=du_rf-xz[xz_xh].xz[17]-aa;
		    if(myl_state[zfxt_xh]<2)du_lf=du_lf+xz[xz_xh].xz[17]+aa;
		}
	}
	
	//温、热、冷、再风门的调节顺序
	if(0==pid_test){
		du[1]=du_rf;
		//一键启磨：若温度具备启磨条件，开热风时也开冷风
		if((1==mgm_loop_mod[zfxt_xh] || 1==msf_loop_mod[zfxt_xh]) &&  mwd_his[zfxt_xh][0]>mwd_cut_l[zfxt_xh] && du_rf>0.0 && de1>0.0 && lf_top<1){
			du[1]=0.5*du_rf;
			du_lf=du_lf+0.5*du_rf;
		}
		//磨入口温度高，热风门不开。2019-09-28天津一键停磨时爆炸
		if(nai_mrkwd>=0){
			if(aipoint[nai_mrkwd].av>aipoint[nai_mrkwd].fRunHigh && 2==mgm_loop_mod[zfxt_xh])du[1]=min(0.0,du[1]);
		}
	}

	
    //乏气送粉再循环门的控制：为减小对排风机出口风压扰动，倒风前逐渐全关，然后倒风；正常运行时不参与自动。
	if(2==msf_loop_mod[zfxt_xh] && 1==sd[3]){//乏气倒温风
    	aopoint[nao[3]].av=aopoint[nao[3]].av-1.0;
		if(nao[3]>=0 && fm_top[3]>-1)pfj_df_ys[zfxt_xh]=16;
	}
	if(1==msf_loop_mod[zfxt_xh] && 1==sd[3]){//温风倒乏气
    	aopoint[nao[3]].av=aopoint[nao[3]].av-2.0;
		if(nao[3]>=0 && fm_top[3]>-1)pfj_df_ys[zfxt_xh]=15;
	}

	if(2==mgm_loop_mod[zfxt_xh]){//一键停磨
		if(0==mgm_loop_mod_1[zfxt_xh]){
			zxhm_run_h_1[zfxt_xh]=ai_run_h[nfw[3]];
		    ai_run_h[nfw[3]]=max(xz[xz_xh].xz[20],ai_run_h[nfw[3]]);
		}
		if(zhifxt_type>0){//热风送粉：磨运行时保持再循环门全开
		    if(cont_mmj_run[zfxt_xh]>0 && fm_top[3]<1 && auto_flag==sd[3]){
				if(myl_state[zfxt_xh]<3)aopoint[nao[3]].av=aopoint[nao[3]].av+1.0;//再循环门逐渐开大，减小对排风机出口风压扰动
				if(myl_state[zfxt_xh]>-3 && auto_flag==sd[1]){
					if(     aopoint[nao[3]].av<10.0)aopoint[nao[1]].av=aopoint[nao[1]].av-0.50; //同时关热风，维持磨压力
					else if(aopoint[nao[3]].av<20.0)aopoint[nao[1]].av=aopoint[nao[1]].av-0.45; //同时关热风，维持磨压力
					else if(aopoint[nao[3]].av<30.0)aopoint[nao[1]].av=aopoint[nao[1]].av-0.40; //同时关热风，维持磨压力 
					else if(aopoint[nao[3]].av<40.0)aopoint[nao[1]].av=aopoint[nao[1]].av-0.35; //同时关热风，维持磨压力 
					else if(aopoint[nao[3]].av<50.0)aopoint[nao[1]].av=aopoint[nao[1]].av-0.30; //同时关热风，维持磨压力 
					else if(aopoint[nao[3]].av<60.0)aopoint[nao[1]].av=aopoint[nao[1]].av-0.25; //同时关热风，维持磨压力 
					else if(aopoint[nao[3]].av<70.0)aopoint[nao[1]].av=aopoint[nao[1]].av-0.20; //同时关热风，维持磨压力 
					else if(aopoint[nao[3]].av<80.0)aopoint[nao[1]].av=aopoint[nao[1]].av-0.15; //同时关热风，维持磨压力 
					else if(aopoint[nao[3]].av<90.0)aopoint[nao[1]].av=aopoint[nao[1]].av-0.10; //同时关热风，维持磨压力 
				}
			}
		}
		else{             //乏气送粉：再循环门全关
			if(1==sd[3]) aopoint[nao[3]].av=aopoint[nao[3]].av-1.0;
		}

		if(du_lf>0.0001){ //加冷风
			if(     auto_flag==sd[0] && fm_top[0]<1)du[0]=du_lf; //开温风门
	        else if(auto_flag==sd[2] && fm_top[2]<1)du[2]=du_lf; //开冷风门
        }
	    if(du_lf<-0.0001){//减冷风
			if(     auto_flag==sd[2] && fm_top[2]>-1)du[2]=du_lf;//关冷风门
		    else if(auto_flag==sd[0] && fm_top[0]>-1)du[0]=du_lf;//关温风门
        }
		
		//乏气送粉：热风门已全关、温度高需要降温，关温风，2019-04-11，一汽
		if(zhifxt_type<1 && 3==(sd[0]+sd[1]+sd[2]) && fm_top[1]<0 && du_rf<0.001){
			if(fm_top[2]>0)du[0]=min(-fabs(du_lf),du_rf);//冷风门已全开，关温风门
			else{ 
				aa=min(du[0],du[2]);
				bb=max(du[0],du[2]);
				du[0]=aa;//关温风
				du[2]=bb;//开冷风
				if(du[1]<0.0 && du[2]<0.001 && du[0]>-0.001){
					if(myl_state[zfxt_xh]<0){du[2]=max(du_lf,-du_rf); du[0]=0.0;}//压力低，开冷门，温门不调
				    else                    {du[0]=min(-du_lf,du_rf); du[2]=0.0;}//压力高，关温门，冷门不调
				}
			}
            du[0]=min(0.0,du[0]);
            du[2]=max(0.0,du[2]);
		}
		
		//热温全关，冷全开，磨入口压力低，开再循环，2019-04-16一汽曹
		if((fm_top[1]*sd[1])<0 && (fm_top[0]*sd[0])<0 && (fm_top[2]*sd[2])>0 && myl_state[zfxt_xh]<=-2){
			if(du_rf<0.0)du[3]=max(du[3],-du_rf);
			if(du_lf>0.0)du[3]=max(du[3],du_lf);
		}
	}
	else if(1==mgm_loop_mod[zfxt_xh]){//一键启磨
		if(zhifxt_type>0){            //热风送粉——再循环门控制直接开到上限；
			if(0==mgm_loop_mod_1[zfxt_xh])sd[3]=auto_flag;
			if(auto_flag==sd[3])aopoint[nao[3]].av=ai_run_h[nfw[3]];//热风送粉，启磨过程中保持上限
		}
		else{                         //乏气送粉：再循环门全关
			if(1==sd[3]) aopoint[nao[3]].av=aopoint[nao[3]].av-1.0;
		}

		if(du_lf>0.0001){ //加冷风
			if(     auto_flag==sd[0] && fm_top[0]<1)du[0]=du_lf; //开温风门
	        else if(auto_flag==sd[2] && fm_top[2]<1)du[2]=du_lf; //开冷风门
        }
	    if(du_lf<-0.0001){//减冷风
			if(     auto_flag==sd[2] && fm_top[2]>-1)du[2]=du_lf;//关冷风门
		    else if(auto_flag==sd[0] && fm_top[0]>-1)du[0]=du_lf;//关温风门
        }
	}
	else{//正常运行
		if(du_lf>0.0001){      //加冷风
		    if(                       auto_flag==sd[3] && fm_top[3]<1)du[3]=du_lf;//开再循环
	        else if(                  auto_flag==sd[0] && fm_top[0]<1)du[0]=du_lf;//开温风门
	        else if(0==lfm_ls      && auto_flag==sd[2] && fm_top[2]<1)du[2]=du_lf;//开冷风门
			//温度不高高且下降，冷（温）不开，2019-11-18
			if(mwd_state[zfxt_xh]<2 && de1>fzloop[fz_loop[1]].fzst[5]){
				                  du[2]=min(du[2],0.0); //冷风不开
			    if(1==zhifxt_type)du[0]=min(du[0],0.0); //热风送粉，温风不开
			}
        }
	    else if(du_lf<-0.0001){//减冷风
		    if(0==lfm_ls && auto_flag==sd[2] && fm_top[2]>-1)du[2]=du_lf;//关冷风门
	        else if(        auto_flag==sd[0] && fm_top[0]>-1)du[0]=du_lf;//关温风门
		    else if(        auto_flag==sd[3] && fm_top[3]>-1)du[3]=du_lf;//关再循环
        }
		if(fabs(du_lf)<0.1){
			if(             2==(sd[0]+sd[3]) && fm_top[0]>-1 && fm_top[3]<1){du[0]=du[0]-0.5; du[3]=du[3]+0.5;}//关温开再
			if(0==lfm_ls && 2==(sd[0]+sd[2]) && fm_top[2]>-1 && fm_top[0]<1){du[2]=du[2]-0.5; du[0]=du[0]+0.5;}//关冷开温
		}
    }
	
	if(2==mgm_loop_mod_1[zfxt_xh] && 0==mgm_loop_mod[zfxt_xh])ai_run_h[nfw[3]]=zxhm_run_h_1[zfxt_xh];

    if(0==zhifxt_type && fm_top_1[zfxt_xh][3]>=0 && fm_top[3]<0)sd[3]=manu_flag; //乏气送粉，再循环门全关后切手动

	
	if(2==msf_loop_mod[zfxt_xh]){//乏气倒温风
		du[0]=min(-1.0,du[0]);//关温风
		du[1]=min(-1.0,du[1]);//关热风
		du[2]=5.0;            //开冷风
	}
	else if(2==mgm_loop_mod[zfxt_xh] && 0==cont_mmj_run[zfxt_xh])for(i=0;i<4;i++)du[i]=0.0;//热风送粉，一键停磨后，风门控制由给煤回路执行

    //磨停止，磨出口温度高，冷风门不关。2018-11-30一汽启磨时高温85°C时关冷风门，导致温度进一步升高
	if(0==cont_mmj_run[zfxt_xh] && mwd_state[zfxt_xh]>=2 && 0==lfm_ls)du[2]=max(0.0,du[2]); 

	du[0]=xz[xz_xh].xz[8] * du[0];//相对热风门增量的温风门  调节修正
	du[3]=xz[xz_xh].xz[9] * du[3];//相对热风门增量的再循环门调节修正
	du[2]=xz[xz_xh].xz[10] *du[2];//相对热风门增量的冷风门  调节修正


	//风门开度饱和非线性补偿,2016-04-23 川维
	for(i=0;i<4;i++){
		if(     aopoint[nao[i]].av>90.0)du[i]=du[i]*(1.50+0.015*(aopoint[nao[i]].av-90.0));
		else if(aopoint[nao[i]].av>80.0)du[i]=du[i]*(1.40+0.010*(aopoint[nao[i]].av-80.0));
		else if(aopoint[nao[i]].av>70.0)du[i]=du[i]*(1.30+0.010*(aopoint[nao[i]].av-70.0));
	}
    
	if(1==pid_test){du[0]=0.0;du[2]=0.0;du[3]=0.0;}//磨入口压力控制pid参数整定
	
	//计算控制输出增量
	for(i=0;i<10;i++){
		if(auto_flag==sd[i] && 0==first_call_con_1){
			aopoint[nao[i]].av=aopoint[nao[i]].av+du[i];
			aopoint[nao[i]].av=max(aopoint[nao[i]].av,max(aopoint[nao[i]].fLimitLow,aipoint[nfw[i]].fRunLow));
			aopoint[nao[i]].av=min(aopoint[nao[i]].av,min(aopoint[nao[i]].fLimitHigh,aipoint[nfw[i]].fRunHigh));

			if(zxq->zxqdd[nao[i]]){
				zxq->fdao[nao[i]]=zxq->fdao[nao[i]]+du[i];
			    if(aipoint[nfw[i]].av<(aipoint[nfw[i]].fRunLow +0.5) && zxq->fdao[nao[i]]<0.0)zxq->fdao[nao[i]]=0.0;
			    if(aipoint[nfw[i]].av>(aipoint[nfw[i]].fRunHigh-0.5) && zxq->fdao[nao[i]]>0.0)zxq->fdao[nao[i]]=0.0;
				if(aipoint[nfw[i]].av>(aipoint[nfw[i]].fRunHigh+fmsc[i]))zxq->fdao[nao[i]]=zxq->fdao[nao[i]]-0.10;//20140408仪征
				if(aipoint[nfw[i]].av<(aipoint[nfw[i]].fRunLow -fmsc[i]))zxq->fdao[nao[i]]=zxq->fdao[nao[i]]+0.10;//20140408仪征
			}
		}
	}

	//冷风门联锁控制
	if(auto_flag==sd[2] && 1==lfm_ls){
		if(aipoint[ny1].av>mwd_ls)aopoint[nao[2]].av=aipoint[nfw[2]].fRunHigh;
		else                      aopoint[nao[2]].av=aipoint[nfw[2]].fRunLow;
	}

    if(1==pfj_run_1[zfxt_xh] && 0==pfj_run[zfxt_xh] && 0==fqdwf_over[zfxt_xh])fqdwf_over[zfxt_xh]=60;//热风送粉的排风机停止，开冷关热

	//排粉机入口乏气倒温风结束，排粉机已经停止，温、热风门全关，冷风门全开。
	if(fqdwf_over[zfxt_xh]>0){
		aa=xz[xz_xh].xz[14]*95.0;
		if(nao[0]>=0){aopoint[nao[0]].av=0.0; zxq->fdao[nao[0]]=-100;} //关温风门
		aopoint[nao[1]].av=0.0; zxq->fdao[nao[1]]=-100; //关热风门
		aopoint[nao[2]].av=aa;  zxq->fdao[nao[2]]=aa;   //开(关)冷风门
		if(aipoint[nfw[0]].av<5.0 && aipoint[nfw[1]].av<5.0 && ((aipoint[nfw[2]].av>90 && 1==(short)xz[xz_xh].xz[14]) || (aipoint[nfw[2]].av<5 && 0==(short)xz[xz_xh].xz[14]))){
			if(fqdwf_over[zfxt_xh]>5)fqdwf_over[zfxt_xh]=5;
		}
	}
	if(1==fqdwf_over[zfxt_xh])for(i=0;i<nao_num;i++)sd[i]=manu_flag;

	//冷风门为电动门的特殊处理
	if(ndo_lfm>=0 && auto_flag==sd[2]){
		k=dopoint[ndo_lfm].nDIID;
		if(fm_top[2]>0 && dipoint[k].dv!=1){SetDO(ndo_lfm,1); SetDO((ndo_lfm+1),0);}//ao到上限，开冷风门
		if(fm_top[2]<0 && dipoint[k].dv!=0){SetDO(ndo_lfm,0); SetDO((ndo_lfm+1),1);}//ao到下限，关冷风门
	}

    
	j=ids[ids_xh].PointID[14];
	if(type_di==ids[ids_xh].PointType[14] && j>=0 && j<di_num){dipoint[j].dv=msf_loop_auto[zfxt_xh]; dipoint[j].nRet=0;}//送FIX解除冷风门连锁 ，2016-11-29扬子#1炉

    //记录温、热、风门开度均值
    j=ids[ids_xh].PointID[16];
	if(type_ai==ids[ids_xh].PointType[16] && j>=0 && j<ai_num){aipoint[j].av=rfm_aver_his[zfxt_xh][0]; aipoint[j].nRet=0;}
	

	//自动修正脉冲执行器的运行上下限
	for(i=0;i<10;i++){
		if(nao[i]>=0){
			if(auto_flag==sd_1[zfxt_xh][i] && manu_flag==sd[i] && AOTYPE_PULSE==aopoint[nao[i]].wType)zxq->zxqdd[nao[i]]=0;//执行器非点动控制
		    if(manu_flag==sd[i] && !zxq->zxqdd[nao[i]] && AOTYPE_PULSE==aopoint[nao[i]].wType && 0==fqdwf_over[zfxt_xh]){
				if(aopoint[nao[i]].av<0.05 && fabs(fm_1[zfxt_xh][i]-aipoint[nfw[i]].av)<0.1){//下限修正
					cont_ao_l[zfxt_xh][i]++;
				    if(cont_ao_l[zfxt_xh][i]>=5){
						cont_ao_l[zfxt_xh][i]=5;
					    ai_run_l[nfw[i]]=max(aipoint[nfw[i]].fRunLow,aipoint[nfw[i]].av);
				    }
			    }
			    else cont_ao_l[zfxt_xh][i]=0;
			
			    if(aopoint[nao[i]].av>99.95 && fabs(fm_1[zfxt_xh][i]-aipoint[nfw[i]].av)<0.1){//上限修正
					cont_ao_h[zfxt_xh][i]++;
				    if(cont_ao_h[zfxt_xh][i]>=5){
						cont_ao_h[zfxt_xh][i]=5;
					    ai_run_h[nfw[i]]=min(aipoint[nfw[i]].fRunHigh,aipoint[nfw[i]].av);
				    }
			    }
			    else cont_ao_h[zfxt_xh][i]=0;
		    }
		    else{
			    cont_ao_l[zfxt_xh][i]=0;
			    cont_ao_h[zfxt_xh][i]=0;
		    }
		}
	}
	
	for(i=0;i<10;i++){
		if(nao[i]>=0){
			MA[nma[i]]=sd[i];
		    fm_1[zfxt_xh][i]=aipoint[nfw[i]].av;
		}
		else fm_1[zfxt_xh][i]=0.0;
		sd_1[zfxt_xh][i]=sd[i];
		fm_top_1[zfxt_xh][i]=fm_top[i];
	}

    j=ids[ids_xh].PointID[17];
	if(type_ai==ids[ids_xh].PointType[17] && j>=0 && j<ai_num){aipoint[j].av=fqdwf_over[zfxt_xh]; aipoint[j].nRet=0;}//记录fqdwf_over[zfxt_xh]
	
	//断煤时磨送风暂态标志送DPU1，二次风自动暂停调节，2019-10-17
	j=ids[ids_xh].PointID[11];if(type_ai!=ids[ids_xh].PointType[11] || j<0 || j>=ai_num){loop[iloop].wCutWarn=111;loop_call[iloop]=0;return;}
	if(gmj_dmi[zfxt_xh]>0      && 0!=cont_msf_zt1[zfxt_xh])aipoint[j].av=cont_msf_zt1[zfxt_xh];
	if(fabs(aipoint[j].av)>0.5 && 0==cont_msf_zt1[zfxt_xh])aipoint[j].av=0.0;
	
	if(loop[iloop].nCutWarnxh==loop_display){//0—内环，1—外环
		for(i=0;i<10;i++){ProcessValue[1][i]=0.0; ProcessValue[0][i]=0.0;}
		ProcessValue[1][0]=e1;
	    ProcessValue[1][1]=de1;
		ProcessValue[1][2]=du1_tmp;
		ProcessValue[1][3]=du_rf;
		ProcessValue[1][4]=du[1];
		ProcessValue[1][5]=cont1[zfxt_xh];
		ProcessValue[1][6]=cont_msf_zt1[zfxt_xh];
		ProcessValue[1][7]=cont_wt_tw[zfxt_xh];
		ProcessValue[1][8]=mwd_h[zfxt_xh];
		ProcessValue[1][9]=mwd_state[zfxt_xh];

		ProcessValue[0][0]=e0;
		ProcessValue[0][1]=de0;
	    ProcessValue[0][2]=du0_tmp;
	    ProcessValue[0][3]=du_lf;
		ProcessValue[0][4]=cont_lf_close[zfxt_xh];//du[0];    
		ProcessValue[0][5]=cont0[zfxt_xh];
		ProcessValue[0][6]=cont_msf_zt0[zfxt_xh];
		ProcessValue[0][7]=mwd_mh;//fqdwf_over[zfxt_xh];                                        
		ProcessValue[0][8]=mwd_l[zfxt_xh];
		ProcessValue[0][9]=myl_state[zfxt_xh];
		
		if(1==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][7]=sd[2];
			ProcessValue[0][7]=aopoint[nao[2]].av;
			ProcessValue[1][8]=ndo_lfm;
			if(ndo_lfm>=0){
			    ProcessValue[0][8]=dopoint[ndo_lfm].nDIID;
			    ProcessValue[1][9]=dopoint[ndo_lfm].dv;
			    ProcessValue[0][9]=dopoint[ndo_lfm+1].dv;
			}
		}
		if(2==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){ProcessValue[1][i]=sd[i];	ProcessValue[0][i]=nao[i];}
		}	
		if(3==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				if(nao[i]>=0){ProcessValue[1][i]=sd[i]; ProcessValue[0][i]=aopoint[nao[i]].av;}
				else         {ProcessValue[1][i]=0.0;   ProcessValue[0][i]=0.0;}
			}
		}
		if(4==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				if(nao[i]>=0){ProcessValue[1][i]=sd[i]; ProcessValue[0][i]=du[i];}
				else         {ProcessValue[1][i]=0.0;   ProcessValue[0][i]=0.0;}
			}
		}
		if(5==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][0]=aipoint[ny1].av;
			ProcessValue[1][1]=lfm_ls;
			ProcessValue[1][2]=mwd_ls;
			ProcessValue[1][3]=mwd_hh[zfxt_xh];
			ProcessValue[1][4]=mwd_h[zfxt_xh];
			ProcessValue[1][5]=mwd_l[zfxt_xh];
			ProcessValue[1][6]=mwd_ll[zfxt_xh];
			ProcessValue[1][7]=mwd_ll[zfxt_xh]-1.5;
			ProcessValue[1][8]=mwd_ll[zfxt_xh]-3.0;
			ProcessValue[1][9]=mwd_state[zfxt_xh];
			
			ProcessValue[0][0]=aipoint[ny0].av;
			ProcessValue[0][1]=SP[nsp0]+fzloop[fz_loop[0]].fzst[2];
			ProcessValue[0][2]=SP[nsp0]+fzloop[fz_loop[0]].fzst[1];
			ProcessValue[0][3]=SP[nsp0]+fzloop[fz_loop[0]].fzst[0];
			ProcessValue[0][4]=SP[nsp0]-fzloop[fz_loop[0]].fzst[0];
			ProcessValue[0][5]=SP[nsp0]-fzloop[fz_loop[0]].fzst[2];
			ProcessValue[0][6]=SP[nsp0]-fzloop[fz_loop[0]].fzst[3];
			ProcessValue[0][7]=SP[nsp0]-fzloop[fz_loop[0]].fzst[4];
			ProcessValue[0][8]=myl_state[zfxt_xh];
			ProcessValue[0][9]=det_y1_h_start_1[zfxt_xh];
		}
		if(6==(short)xz[xz_xh].xz[29]){
			for(i=0;i<4;i++){
				if(nao[i]>=0){
					ProcessValue[1][5+i]=aopoint[nao[i]].av;
				    ProcessValue[0][5+i]=fm_top[i];
				}
			}
			ProcessValue[0][8]=lf_top;
		}
		if(7==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][5]=cont_ao_h[zfxt_xh][0];
			ProcessValue[1][6]=cont_ao_h[zfxt_xh][1];
			ProcessValue[1][7]=cont_ao_h[zfxt_xh][2];
			ProcessValue[1][8]=cont_ao_h[zfxt_xh][3];
			ProcessValue[0][5]=cont_ao_l[zfxt_xh][0];
			ProcessValue[0][6]=cont_ao_l[zfxt_xh][1];
			ProcessValue[0][7]=cont_ao_l[zfxt_xh][2];
			ProcessValue[0][8]=cont_ao_l[zfxt_xh][3];
		}
		if(8==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][9]=fb0;
			ProcessValue[0][7]=cont_gm_fb[zfxt_xh];ProcessValue[0][8]=fb1_1[zfxt_xh][0];ProcessValue[0][9]=fb1;
		}
		if(9==(short)xz[xz_xh].xz[29]){
			ProcessValue[0][8]=cont_y0_h[zfxt_xh];
		}

		if(10==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=mwd_his[zfxt_xh][3*i];
		        ProcessValue[0][i]=myl_his[zfxt_xh][3*i];
			}
		}
		if(12==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
		        ProcessValue[1][i]=rfm_his[zfxt_xh][3*i];
		        ProcessValue[0][i]=rfm_aver_his[zfxt_xh][3*i];
			}
		}
		if(13==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++)ProcessValue[0][i]=y1_run_h_his[zfxt_xh][i];
		}
		if(14==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][4]=cont_lf_close[zfxt_xh];
			ProcessValue[0][4]=lf_yd[zfxt_xh];
			ProcessValue[0][5]=yl_wd_ctrl;
			ProcessValue[0][6]=con_msf_call[zfxt_xh];
		}
		if(15==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][4]=cont_gmj_run[zfxt_xh];
			ProcessValue[1][5]=controler1;
			ProcessValue[0][5]=controler0;
			ProcessValue[1][6]=mgm_loop_mod[zfxt_xh];
			ProcessValue[0][6]=msf_loop_mod[zfxt_xh];
			ProcessValue[0][7]=msf_loop_mod_1[zfxt_xh];
			ProcessValue[0][8]=zd_num;
		}
		if(20==(short)xz[xz_xh].xz[29])ProcessValue[0][7]=fw_hgh_cs1+fw_low_cs1+fw_hgh_cs2+fw_low_cs2+cont_zn[zfxt_xh];
	}
	msf_loop_mod_1[zfxt_xh]=msf_loop_mod[zfxt_xh];
	cont_msf_zt1_1[zfxt_xh]=cont_msf_zt1[zfxt_xh];
	cont_msf_zt0_1[zfxt_xh]=cont_msf_zt0[zfxt_xh];
	
	//存储历史数据
	for(j=9;j>0;j--){
		y1_run_h_his[zfxt_xh][j]=y1_run_h_his[zfxt_xh][j-1];
	}

	for(i=zhfxt_his_time-1;i>0;i--){
		myl_his[zfxt_xh][i]=myl_his[zfxt_xh][i-1];
		mwd_his[zfxt_xh][i]=mwd_his[zfxt_xh][i-1];
		mdl_his[zfxt_xh][i]=mdl_his[zfxt_xh][i-1];
	}
	
	for(i=fw_his_time-1;i>0;i--){
		rfm_his[zfxt_xh][i]     =rfm_his[zfxt_xh][i-1];
	    rfm_aver_his[zfxt_xh][i]=rfm_aver_his[zfxt_xh][i-1];
	}
	
	gmj_dmi_1[zfxt_xh]=gmj_dmi[zfxt_xh];
	pfj_run_1[zfxt_xh]=pfj_run[zfxt_xh];
	mgm_loop_mod_1[zfxt_xh]=mgm_loop_mod[zfxt_xh];
	det_y1_h_start_1[zfxt_xh]=det_y1_h_start;
	sp0_1[zfxt_xh]=SP[nsp0];
	con_msf_call[zfxt_xh]=2;
	myl_state_1[zfxt_xh]=myl_state[zfxt_xh];

	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];
}



