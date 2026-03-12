/**************************** con_sf.c *********************************************/
/* 
   煤粉炉送风门（1-2个）的自动控制，根据氧量和风压的情况，调节送风门开度，控制烟气氧量或风压。
   该回路为2个并列单环系统，外环分为暂态—PID和稳态—FUZZY。正常时控制氧量，热风压力超限时控制热风压力
   外环--烟气氧量：fuzzy1，稳态时控制氧量的时间平均值；制粉系统启停及给粉暂态时控制氧量实时值。
   内环--热风压力：fuzzy0，sp_p1=f(p1,o2,p1_h,p1_l,△)，在O2和P1同时、同向越运行上（下）限时，送风门控制热风压力。
   
   (1)自动联锁： 二次风手动→ 送风手动。
   (2)热风压力限制：热风压力低→送风门不关；热风压力高→送风门不开;
   (3)引风机出力限制：引风门到上限，送风门不开。
   (4)给煤机断煤，送风停止调节；
   
   (5)前馈：内环补偿[0-1]—备用。
            外环补偿[0]—给粉机平均转速，给粉手动或压力模式自动且外扰；
			外环补偿[1]—锅炉负荷—主汽流量模式自动。   

	sf_p1_flag——送风门控制风压的延时时间；
    cont_sfp1_ys—燃料量对送风门前馈发生后，延时“cont_sfp1_ys”时间，送风门才允许进入“送风门—风压”控制逻辑。
	cont_zxq_ks[i]——#i执行器卡塞。
	syj_fh : 送风、引风、减温水负荷的最大值，0-120；
   本回路具有nao_num个执行器AO，这些AO点在IO点表中要连续排序，其对应的阀位反馈信号可以任意排序。
   本回路具有nao_num个送风机，每个送风机可配门AO和变频AO，门在前，公用控制器，利用xz参数修正风门与变频的增量；组态时AO填#1门AO，其余在ids中。
*/
#include "proj.h"
void con_sf(const short iloop,const short nao_num)
{
	static float fb0_1[2],fb1_1[2],spdq_his[dq_his_time],y0_his[100],du_out_1[4],ao_his[fw_his_time],ao_aver_his[fw_his_time];
    static float e1_1,ud1_1,fw_tmp_his[4][fw_his_time],ao_tmp_his[4][fw_his_time],o2_his[o2_his_time];
	static short zd_num_1,cont_sfgz_gf2_1,cont_set_auto,fw_erro_cont[4],y0_erro_cont,y1_erro_cont,dl_erro_cont[2];
	static short cont,cont_fm,sf_p1_flag_1,cont_zt,cont_zt_1,ifb0_1[2],ifb1_1[2],sd_tmp_1[4],cont_top[4];
	static short y1_low_cont,con_gf_call_1,cont_first_sp_y0,sf_loop_auto_1,sf_top_flag_1,cont_Ps_h;
	float  e[2],de[2],du,alfa[2],alfa0[2],fb[2],tmp1[2],aa,bb,cc,dd,ao_lc[2],ao_lc_tmp[4],du_fz;
	float  sp_y0_l,sp_y0_h,y0_ll,det_fmkd,zn_xs,det_ao_max,fw_cycle;
	short  i,j,k,l,zt_fj,ft_fj,AO_mod,fw_hgh_cs,fw_low_cs,pid_test;
	short  nao[2],nfw[2],nma[2],sd[2],ny[2],nsp[2],pid_loop,fz_loop[2],xz_xh,ids_xh,modxh,zd_num,sf_fz0_time,sf_fz1_time;
	short  fjdl_gz[2],fjdl_over[2],ao_top[2],AI_o2aver,sffw_gz,controler;
	short  nao_tmp[4],nfw_tmp[4],nma_tmp[4],sd_tmp[4],ao_top_tmp[4],cont_zxq_ks[4],cont_ao_ks[4];
	
	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;
	
	//初始化数组
	for(i=0;i<4;i++){
		ao_lc_tmp[i]=0.0;
		nao_tmp[i]=-1;nfw_tmp[i]=-1;nma_tmp[i]=-1;sd_tmp[i]=0;ao_top_tmp[i]=0;cont_zxq_ks[i]=0;cont_ao_ks[i]=0;
	}
	for(i=0;i<2;i++){
		nao[i]=-1;nfw[i]=-1;nma[i]=-1;sd[i]=0;fjdl_gz[i]=0;fjdl_over[i]=0;alfa[i]=0.0;alfa0[i]=1.0;
	}

	//计算内、外环控制器、被控量AI点及其设定值等序号
	for(i=0;i<2;i++)fz_loop[i]=loop[iloop].nfzloop[i];
	pid_loop=loop[iloop].npidloop[0]; 
	if(fz_loop[0]<0)                                                    {loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//内环无控制器
	if(pid_loop<0 || fz_loop[1]<0)                                      {loop[iloop].wCutWarn=2;loop_call[iloop]=0;return;}//外环无控制器
	nao[0]=loop[iloop].nao;             //if(nao[0]<0 || nao[0]>=ao_num){loop[iloop].wCutWarn=4;loop_call[iloop]=0;return;}//AO[0]点序号错
	ny[0]=loop[iloop].ny0;                if(ny[0]<0   || ny[0]>=ai_num){loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//内环被控量AI点序号
	ny[1]=loop[iloop].ny1;                if(ny[1]<0   || ny[1]>=ai_num){loop[iloop].wCutWarn=6;loop_call[iloop]=0;return;}//外环被控量AI点序号
	if(aipoint[ny[1]].fRunLow<0.1)                                      {loop[iloop].wCutWarn=1061;loop_call[iloop]=0;return;}//外环被控量AI点运行下限未设
	nsp[0]=aipoint[ny[0]].nSPPacketOffset;if(nsp[0]<0 || nsp[0]>=sp_num){loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;}//内环设定值数组序号
	nsp[1]=aipoint[ny[1]].nSPPacketOffset;if(nsp[1]<0 || nsp[1]>=sp_num){loop[iloop].wCutWarn=8;loop_call[iloop]=0;return;}//外环设定值数组序号
	modxh=loop[iloop].nModxh;             if(modxh<0  || modxh>=mod_num){loop[iloop].wCutWarn=9;loop_call[iloop]=0;return;}//控制模式数组序号
	xz_xh=loop[iloop].nxz;               if(xz_xh<0  ||   xz_xh>=xz_num){loop[iloop].wCutWarn=10;loop_call[iloop]=0;return;}//校正参数数组序号
	ids_xh=loop[iloop].nids;             if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=11;loop_call[iloop]=0;return;}//校正参数数组序号

	zhifxt_type=(short)xz[xz_xh].xz[14];if(zhifxt_type<0 || zhifxt_type>2)loop[iloop].wCutWarn=120;//0—乏气送粉；1或2—热风送粉;
    sf_fz0_time=(short)max(1.0,fzloop[fz_loop[0]].fzst[8]);
	sf_fz1_time=(short)max(1.0,fzloop[fz_loop[1]].fzst[8]);
	sf_fz1_time=(short)max(sf_fz1_time,xz[xz_xh].xz[9]);    //FUZZY控制周期大于氧量平均值时间

	//计算AO_mod
	AO_mod=MOD[modxh];if(AO_mod<0 || AO_mod>4)AO_mod=AO_kd_mod;//两个风门输出控制模式;
	
	//计算风机调节的AO量：nao[0-1],pid_controler,fz_controler,
	nao_tmp[0]=nao[0];if(nao_tmp[0]<0 || nao_tmp[0]>ao_num)nao_tmp[0]=-1;//AO点序号
	for(i=0;i<3;i++){
		k=1+i;
		j=ids[ids_xh].PointID[10+i];//AO点序号
		if(type_ao==ids[ids_xh].PointType[10+i] && j>=0 && j<ao_num)nao_tmp[k]=j;
		else nao_tmp[k]=-1;
	}
	k=0;
	for(i=0;i<2;i++) if(nao_tmp[i]!=-1 || nao_tmp[i+2]!=-1)k++;//AO点序号错
	if(k!=nao_num || nao_num>2 || nao_num<1){loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}

	//PID参数整定震荡实验，取消“消振”和“暂态”功能。
	if(pidloop[pid_loop].pid[1]>9999.0)pid_test=1;
	else                               pid_test=0;
    fw_cycle=(short)(2.4*pidloop[pid_loop].pid[1]);
	if(pid_test>0)fw_cycle=60;

	ao_his[0]=0.0;zd_num=0;
	for(i=0;i<4;i++){
		nma_tmp[i]=-1;
		nfw_tmp[i]=-1;
		sd_tmp[i]=0;
		ao_lc_tmp[i]=1.0;
		ao_tmp_his[i][0]=0.0;
		fw_tmp_his[i][0]=0.0;
		if(nao_tmp[i]>=0){
			nfw_tmp[i]=aopoint[nao_tmp[i]].nAIID; if(nfw_tmp[i]<0 || nfw_tmp[i]>=ai_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//AO对应阀位AI点序号
			aa=aipoint[nfw_tmp[i]].fLimitHigh-aopoint[nao_tmp[i]].fLimitHigh;   bb=aipoint[nfw_tmp[i]].fLimitLow-aopoint[nao_tmp[i]].fLimitLow;
			if(fabs(aa)>0.0001 || fabs(bb)>0.0001){loop[iloop].wCutWarn=4;loop_call[iloop]=0;return;}//AO、FW的量程不一致
			nma_tmp[i]=aopoint[nao_tmp[i]].nMAPacketOffset;if(nma_tmp[i]<0 || nma_tmp[i]>=ma_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//AO对应MA数组序号
			if(0==loop_call_1[iloop])MA[nma_tmp[i]]=manu_flag;//本控制回路初次调用，切手动并初始化
		    sd_tmp[i]=MA[nma_tmp[i]];
		    ao_lc_tmp[i]=0.01*(aipoint[nfw_tmp[i]].fLimitHigh-aipoint[nfw_tmp[i]].fLimitLow);if(ao_lc_tmp[i]<0.001){loop[iloop].wCutWarn=14+i;loop_call[iloop]=0;return;}
			ao_tmp_his[i][0]=aopoint[nao_tmp[i]].av;
            
			fw_tmp_his[i][0]=aipoint[nfw_tmp[i]].av;

			if(aipoint[nfw_tmp[i]].nRet!=0)fw_erro_cont[i]++;
		    else                           fw_erro_cont[i]=0;
		    if(fw_erro_cont[i]>100)        fw_erro_cont[i]=100;

		    ao_his[0]=ao_his[0]+aopoint[nao_tmp[i]].av/ao_lc_tmp[i];
		}
	    if(auto_flag==sd_tmp[i])zd_num++;
	}
	ao_aver_his[0]=ao_his[0];

	//判断风机电流信号是否正常
	sfdl_gz=0;
	for(i=0;i<nao_num;i++){
		alfa[i]=0.0;
		tmp1[i]=0.0;   //风机电流或风门开度
		fjdl_over[i]=0;
	    fjdl_gz[i]=0;
		j=ids[ids_xh].PointID[i];//#1、#2风机电流AI点序号
		if(type_ai == ids[ids_xh].PointType[i] && j>=0 && j<ai_num){
			if(0!=aipoint[j].nRet)dl_erro_cont[i]++;
			else                  dl_erro_cont[i]=0;
			if(aipoint[j].av>5.0 && dl_erro_cont[i]<10){
				tmp1[i]=aipoint[j].av;
			    if(aipoint[j].av>ai_run_h[j])fjdl_over[i]=1;
			}
			else fjdl_gz[i]=1;
		}
		else{fjdl_gz[i]=1;dl_erro_cont[i]=0;}
		if(dl_erro_cont[i]>100)dl_erro_cont[i]=100;
	    sfdl_gz=sfdl_gz+fjdl_gz[i];
	}
	

	AI_o2aver=ids[ids_xh].PointID[19];if(type_ai != ids[ids_xh].PointType[19] || AI_o2aver<0 || AI_o2aver>=ai_num){loop[iloop].wCutWarn=119;loop_call[iloop]=0;return;}

	if(aipoint[ny[0]].nRet!=0)y0_erro_cont++;
	else                      y0_erro_cont=0;
	if(y0_erro_cont>100)      y0_erro_cont=100;
	if(aipoint[ny[1]].nRet!=0)y1_erro_cont++;
	else                      y1_erro_cont=0;
	if(y1_erro_cont>100)      y1_erro_cont=100;

	if(aipoint[ny[1]].av<aipoint[ny[1]].fRunLow)y1_low_cont++;
	else                                        y1_low_cont=0;
	
	aipoint[AI_o2aver].nRet=aipoint[ny[1]].nRet;

	if(cont>0)   cont--;
	if(cont<0)   cont++;
	if(cont_zt>0)cont_zt--;
	if(cont_zt<0)cont_zt++;
	if(cont_sfzn>0)cont_sfzn--;
	if(sf_p1_flag>0)sf_p1_flag--;
	if(cont_set_auto>0)cont_set_auto--;
	if(cont_first_sp_y0>0)cont_first_sp_y0--;
	if(cont_first_sp_y0<0)cont_first_sp_y0++;
	if(cont_fm>0)cont_fm--;
	if(cont_fm<0)cont_fm++;

	//计算内环输出补偿
	fb[0]=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb0[i];
	    if(j>=0 && j<ai_num){
		    if(ifb0_1[i]!=j)fb0_1[i]=aipoint[j].av;//初次加入前馈，无扰
			aa=aipoint[j].av-fb0_1[i];
		    if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb)fb[0]=fb[0]+aa*looppara[iloop].fb0[i];                    
		    fb0_1[i]=aipoint[j].av;
		}
		else fb0_1[i]=0.0;
		ifb0_1[i]=j;
	}

	//计算外环输出补偿：0—给粉机平均转速，1—负荷给定
	fb[1]=0.0;
	j=loop[iloop].nb1[0];//给粉机平均转速 
	if(j>=0 && j<ai_num){
		if(ifb1_1[0]!=j)fb1_1[0]=aipoint[j].av;//初次加入前馈，无扰
		aa=aipoint[j].av-fb1_1[0];
		if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb && cont_sfgz_gf1!=0)fb[1]=fb[1]+aa*looppara[iloop].fb1[0];
		fb1_1[0]=aipoint[j].av;
	}
	else fb1_1[0]=0.0;
	ifb1_1[0]=j;

	j=loop[iloop].nb1[1];//负荷给定 
	if(j>=0 && j<ai_num){
		k=aipoint[j].nSPPacketOffset;
		if(k>=0 || k<sp_num)aa=SP[k];
		else                aa=aipoint[j].av;
		for(i=dq_his_time-1;i>0;i--){
			if(getfirstcall_con() || ifb1_1[1]!=k)spdq_his[i]=aa;
		    else                                  spdq_his[i]=spdq_his[i-1];
		}
		spdq_his[0]=aa;
		ifb1_1[1]=k;
		fb1_1[1]=spdq_his[0];

		if(1==(short)xz[xz_xh].xz[8] && auto_flag==gf_loop_auto)cont_sfgz_gf2=1;
		if(cont_sfgz_gf2>0){
			aa=spdq_his[0]-spdq_his[1];
			if(cont_sfgz_gf2_1==0 && cont_sfgz_gf2==wr_dy_time){
				i=(short)min(wr_dy_time,(dq_his_time-1));
			    aa=spdq_his[0]-spdq_his[i];
			}
		}
		else aa=0.0;
		fb[1]=fb[1]+looppara[iloop].fb1[1]*aa;
	}
	else ifb1_1[1]=-10;
	if(con_gf_call_1!=con_gf_call)fb[1]=0.0;//给粉回路初次调用，取消给粉转速和负荷给定前馈
    con_gf_call_1=con_gf_call;

	sp_ecfy=SP[nsp[0]];//2016-01-20铁法#4炉，二次风门在#3dpu
	
	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化
		for(i=0;i<100; i++)y0_his[i]=aipoint[ny[0]].av;
		for(i=0;i<o2_his_time;i++)o2_his[i]=aipoint[ny[1]].av;
		
		for(i=0;i<4;i++){
			cont_zxq_ks[i]=0;
			fw_erro_cont[i]=0;
			du_out_1[i]=0.0;
			if(nao_tmp[i]>=0)zxq->fdao[nao_tmp[i]]=0.0;
			for(j=0;j<fw_his_time;j++){
				fw_tmp_his[i][j]=fw_tmp_his[i][0];
			    ao_tmp_his[i][j]=ao_tmp_his[i][0];
			}
		    sd_tmp_1[i]=sd_tmp[i];
			cont_top[i]=0;
		}
        
		y0_erro_cont=0;
        y1_erro_cont=0;
		
		for(i=0;i<fw_his_time;i++){
			ao_his[i]=ao_his[0];
	        ao_aver_his[i]=ao_aver_his[0];
		}

		ud1_1=0.0;
		cont=sf_fz1_time;
		sf_p1_flag=0;
		sf_p1_flag_1=0;
		cont_zt=0;
		cont_zt_1=cont_zt;
		cont_sfzn=0;
		aipoint[AI_o2aver].av=aipoint[ny[1]].av;
		e1_1=SP[nsp[1]]-aipoint[ny[1]].av;
	    cont_sfgz_gf2_1=cont_sfgz_gf2;
		cont_set_auto=5;
		zd_num_1=zd_num;
		SP[nsp[0]]=aipoint[ny[0]].av;
		cont_first_sp_y0=5;
		for(i=0;i<2;i++)dl_erro_cont[i]=0;
        sf_loop_auto_1=sf_loop_auto;
		sf_top_flag_1=sf_top_flag;
		con_sf_call=2;
		cont_Ps_h=0;
		cont_fm=10;
	    return;
	}

	//计算AO时间平均值
	aa=0.0;j=(short)min(fw_cycle,fw_his_time);
	for(i=0;i<j;i++)aa=aa+ao_his[i];
	ao_aver_his[0]=aa/(float)j;

	//阀门震荡幅度
	j=(short)min(3*fw_cycle,fw_his_time);
	aa=0.0;bb=10000.0;
	for(i=0;i<j;i++){aa=max(aa,ao_his[i]);bb=min(bb,ao_his[i]);}
	det_ao_max=aa-bb;

	//阀门震荡次数
	aa=xz[xz_xh].xz[28];//振幅
	fw_hgh_cs=0;fw_low_cs=0;k=0;
	j=(short)min(10*fw_cycle,fw_his_time-1);
	for(i=j;i>0;i--){
		if(k!=1  && ao_his[i]<(ao_aver_his[i]+aa) && ao_his[i-1]>(ao_aver_his[i-1]+aa)){fw_hgh_cs++;k= 1;}//越上限
		if(k!=-1 && ao_his[i]>(ao_aver_his[i]-aa) && ao_his[i-1]<(ao_aver_his[i-1]-aa)){fw_low_cs++;k=-1;}//越下限
	}
	k=4;
	if(fw_hgh_cs>=k && fw_low_cs>=k && cont_zt>0 && 0==cont_sfzn)cont_sfzn=3*fw_cycle;

	//计算ao运行上、下限
	for(i=0;i<4;i++){
		if(nfw_tmp[i]>=0){
			aa=1.5*ao_lc_tmp[i];
			ai_run_h[nfw_tmp[i]]=min(ai_run_h[nfw_tmp[i]],(aipoint[nfw_tmp[i]].fLimitHigh-aa));
		    ai_run_l[nfw_tmp[i]]=max(ai_run_l[nfw_tmp[i]],(aipoint[nfw_tmp[i]].fLimitLow +aa));
		}
	}

	//计算送风到限标志
	sf_top_flag=0;
	for(i=0;i<2;i++){
		for(j=0;j<2;j++){
			l=i+2*j;
		    ao_top_tmp[l]=0;
			if(auto_flag==sd_tmp[l]){
				if(     aopoint[nao_tmp[l]].av>(ai_run_h[nfw_tmp[l]]-0.01*ao_lc_tmp[l]) ||  1==fjdl_over[i]){ao_top_tmp[l]= 1;sf_top_flag++;}
				else if(aopoint[nao_tmp[l]].av<(ai_run_l[nfw_tmp[l]]+0.01*ao_lc_tmp[l]) || -1==fjdl_over[i]){ao_top_tmp[l]=-1;sf_top_flag--;}
			}
		}
	}
	if(     sf_top_flag== zd_num && zd_num>0)sf_top_flag=1;
	else if(sf_top_flag==-zd_num && zd_num>0)sf_top_flag=-1;
	else                                     sf_top_flag=0;
	if(1==(short)xz[xz_xh].xz[6]){
	    if(-1!=sf_top_flag_1 && -1==sf_top_flag)loop[iloop].wCutWarn=27;//送风到下限，报警
		if( 1!=sf_top_flag_1 &&  1==sf_top_flag)loop[iloop].wCutWarn=28;//送风到上限，报警
	}

	//自动模拟实验，AO到限，改变SP值，重复运行
	if(1==auto_test){
	    aa=(fzloop[fz_loop[1]].fzst[0]+fzloop[fz_loop[1]].fzst[1])/2.0;
	    aa=min(aa,0.5*looppara[iloop].fDifferOuter);
			if(      1==sf_top_flag){SP[nsp[1]]=aipoint[ny[1]].av-aa; e[1]=-aa; e1_1=-aa;}
		else if(-1==sf_top_flag)    {SP[nsp[1]]=aipoint[ny[1]].av+aa; e[1]= aa; e1_1= aa;}
	}

	//计算热风压力运行上、下限
	if(zhifxt_type>0){//热风送粉，限制二次风压上下限。2手动时下限跟踪Y0
	    ai_run_h[ny[0]]=ai_run_l[ny[0]]+10*fzloop[fz_loop[0]].fzst[0];
        sp_p2_m=(ai_run_h[ny[0]]+ai_run_l[ny[0]])/2.0;//给定中间值
		bb=ai_run_h[ny[0]]-ai_run_l[ny[0]];
		sp_y0_h=sp_p2_m+0.35*bb;
		sp_y0_l=sp_p2_m-0.35*bb;
	    P2_l_top=sp_y0_l+0.05*bb;//送风到上限或二次风到下限时，风压最低限值
		y0_ll=ai_run_l[ny[0]]-0.2*bb;
	}
	else{                          //乏气送粉，放开二次风压上下限
	    ai_run_h[ny[0]]=aipoint[ny[0]].fLimitHigh;    
	    ai_run_l[ny[0]]=aipoint[ny[0]].fLimitLow;     
	    sp_y0_h=ai_run_h[ny[0]];
	    sp_y0_l=ai_run_l[ny[0]];
	    P2_l_top=ai_run_l[ny[0]];                             
		y0_ll=ai_run_l[ny[0]];
        sp_p2_m=ai_run_l[ny[0]];
	}
	P2_l_top=min(sp_p2_m,P2_l_top);
	
	y0_his[0]=aipoint[ny[0]].av;
	o2_his[0]=aipoint[ny[1]].av;

	//计算风压状态，送con_sf.c、con_sf2.c
	if(y0_his[0]>sp_y0_h)             P2_state= 1;//较高
	else if(y0_his[0]>sp_y0_l)        P2_state= 0;//合适
	else if(y0_his[0]>y0_ll)          P2_state=-1;//较低
	else                              P2_state=-2;//低低

	//计算氧量状态，送con_sf.c、con_gf.c
	e[1]=SP[nsp[1]]-aipoint[ny[1]].av;
	if(     e[1]<-(xz[xz_xh].xz[10]+0.5))    O2_state= 3;//过高
	if(     e[1]<-xz[xz_xh].xz[10])          O2_state= 2;//高高
	else if(e[1]<-fzloop[fz_loop[1]].fzst[0])O2_state= 1;//较高
	else if(e[1]< fzloop[fz_loop[1]].fzst[0])O2_state= 0;//合适
	else if(e[1]< xz[xz_xh].xz[11])          O2_state=-1;//较低
	else if(e[1]<(xz[xz_xh].xz[11]+0.5))     O2_state=-2;//低低
	else                                     O2_state=-3;//过低
	if(y1_low_cont>0)                        O2_state=-3;
		
	//计算氧量时间平均值
    j=(short)min(xz[xz_xh].xz[9],o2_his_time);j=max(1,j);
	aipoint[AI_o2aver].av=0.0;
	for(i=0;i<j;i++)aipoint[AI_o2aver].av=aipoint[AI_o2aver].av+o2_his[i];
	aipoint[AI_o2aver].av=aipoint[AI_o2aver].av/j;
	
	de[0]=-(y0_his[0]-y0_his[5]);
	de[1]=-(o2_his[0]-o2_his[30]);

	//压力低低，送风控制风压
	if(sf_top_flag<1 && 0==sf_p1_flag && P2_state<=-2 && zhifxt_type>0){//风压过低：快速开送风门，提高风压
		sf_p1_flag=(short)max(1,3*fzloop[fz_loop[0]].fzst[8]);
		if(O2_state>=1)SP[nsp[0]]=sp_y0_l+1.2*fzloop[fz_loop[0]].fzst[0];//氧量较高，
		else           SP[nsp[0]]=sp_y0_l+1.2*fzloop[fz_loop[0]].fzst[1];//氧量不高
	}
	//整定“送风门——热风压力”、“二次风门——热风压力”的FUZZY控制参数
	if(1==(short)xz[xz_xh].xz[1]){
		if(sf_loop_auto==auto_flag)sf_p1_flag=2;//“送风门——热风压力”FUZZY参数
		else                       sf_p1_flag=0;//“二次风门——热风压力”FUZZY参数
	}
	//送风门控制风压，前馈补偿取消
    if(sf_p1_flag){
		fb[0]=0.0;
		fb[1]=0.0;
		if(0==sf_p1_flag_1)cont=0;//初次进入风压控制，风门立即调节
	}
	else SP[nsp[0]]=aipoint[ny[0]].av; 
	
	//计算氧量暂态:氧量越限、制粉系统启停、外扰
	k=(short)max(1,pidloop[pid_loop].pid[1]);
	if(0==cont_zt){
		if((O2_state>= 2 && sf_top_flag>-1 && (aipoint[ny[0]].av>P2_l_top ||  ecfm_low_yd>10.0))          || //氧量高高，      快关
		   (O2_state<=-2 && sf_top_flag<1                           && max(sf_fh,yf_fh)<95.0)             || //氧量低低，      快开
		   (O2_state<=-1 && de[1]>xz[xz_xh].xz[12] && sf_top_flag<1 && max(sf_fh,yf_fh)<95.0))cont_zt=3*k;   //氧量较低下降快，快开,2013-07-10扬子#9炉氧量不稳，略低时经常进入暂态，调节不正常
	}
	if(1==(short)xz[xz_xh].xz[13] && zhifxt_qt!=0)cont_zt=2*k;//制粉启停，氧量暂态
	if(sf_p1_flag)cont_zt=0;

	//氧量稳定，取消暂态调节，2018-10-27齐鲁
	if(fabs(e[1])<(0.5*fzloop[fz_loop[1]].fzst[0]) && fabs(de[1])<(0.5*fzloop[fz_loop[1]].fzst[5]) && cont_zt>1)cont_zt=0;//-sf_fz1_time;
	
	//给煤机断煤期间取消氧量状态计算与暂态过程
	if(gmj_dm>0){O2_state=0; cont_zt=0;	}
    
    if(cont_zt>0){     //暂态，控制氧量瞬时值
		if(0==cont_zt_1){//氧量初次进入暂态，赋初值
			if(     cont>(short)(0.9*sf_fz1_time))bb=0.9;
			else if(cont>(short)(0.8*sf_fz1_time))bb=0.8;
			else if(cont>(short)(0.6*sf_fz1_time))bb=0.6;
			else if(cont>(short)(0.5*sf_fz1_time))bb=0.5;
			else if(cont>(short)(0.3*sf_fz1_time))bb=0.3;
			else if(cont>(short)(0.2*sf_fz1_time))bb=0.2;
			else                                  bb=0.0;
			e1_1=bb*e[1];
			cont=0;
		}
	}
	else{
		e1_1=e[1];
		cont_sfzn=0;
		e[1]=SP[nsp[1]]-aipoint[AI_o2aver].av;//稳态，控制氧量平均值
	}

//	if(1==cont_zt_1 && 0==cont_zt)cont=sf_fz1_time;//氧量暂态结束，氧量稳态延时,2018-10-27齐鲁

    SP[nsp[0]]=max(SP[nsp[0]],sp_y0_l);
    SP[nsp[0]]=min(SP[nsp[0]],sp_y0_h);
    if(cont_first_sp_y0)SP[nsp[0]]=aipoint[ny[0]].av;

	e[0]=SP[nsp[0]]-aipoint[ny[0]].av;

	//根据氧量状态，计算fb值
	if(((O2_state>= 3 && de[1]<-0.01) || (O2_state>= 1 && de[1]<-xz[xz_xh].xz[12])) && fb[1]> 0.001)fb[1]=0.0;//氧量高或氧量上升快，取消增负荷补偿
	if(((O2_state<=-3 && de[1]> 0.01) || (O2_state<=-1 && de[1]> xz[xz_xh].xz[12])) && fb[1]<-0.001)fb[1]=0.0;//氧量低或氧量下降快，取消减负荷补偿

	
	//计算回路手自动
	if(zd_num>zd_num_1)cont_set_auto=5;
	zd_num=0;
	for(i=0;i<4;i++){//程控切手动
		if(auto_flag==sd_tmp[i]){
			if(AOTYPE_PULSE==aopoint[nao_tmp[i]].wType){
				zxq->zxqdd[nao_tmp[i]]=1;//脉冲执行器，点动
				if(xz[xz_xh].xz[7]<0.01){//脉冲控制死区未设置，报警切手动
					sd_tmp[i]=manu_flag;
			        loop[iloop].wCutWarn=24;
				}
			}
			if(fw_erro_cont[i]>10){//阀位信号AI通信连续10次返回值≠0
				sd_tmp[i]=manu_flag;
			    loop[iloop].wCutWarn=20;
			}
			else if(0==cont_set_auto && fabs(fw_tmp_his[i][2]-fw_tmp_his[i][0])>(ao_lc_tmp[i]*looppara[iloop].fDifferFw)){ //阀位跳变
				sd_tmp[i]=manu_flag;
			    loop[iloop].wCutWarn=21;
			}
			else if(fabs(aopoint[nao_tmp[i]].av-aipoint[nfw_tmp[i]].av)>(ao_lc_tmp[i]*looppara[iloop].fDifferFw)){//|AO-FW|越限，切手动
				sd_tmp[i]=manu_flag;
		        loop[iloop].wCutWarn=22;
			}
			else if(i<2){//风机电流故障，切手动。
				if(fjdl_gz[i]>0){
					sd_tmp[i]=manu_flag;
				    sd_tmp[i+2]=manu_flag;
			        loop[iloop].wCutWarn=23;
				}
			}

			if((ai_run_h[nfw_tmp[i]]-ai_run_l[nfw_tmp[i]])<(5.0*ao_lc_tmp[i])){//阀位运行上限设置错误
				sd_tmp[i]=manu_flag;
			    loop[iloop].wCutWarn=29;
			}

			if(y0_erro_cont>4 || -56==aipoint[ny[0]].nRet){//内环信号y0故障
				sd_tmp[i]=manu_flag;
				loop[iloop].wCutWarn=30;
			}
			else if(fabs(e[0])>looppara[iloop].fDifferInner){//内环e0越限
				sd_tmp[i]=manu_flag;
				loop[iloop].wCutWarn=31;
			}

			if(y1_erro_cont>5 || -56==aipoint[ny[1]].nRet){//外环信号AI故障
				sd_tmp[i]=manu_flag;
				loop[iloop].wCutWarn=40;
				if(0==cont_set_auto)aopoint[nao_tmp[i]].av=ao_tmp_his[i][5];//2019-8-27
			}
			else{
				if(zhifxt_qti[0]>-2800 && zhifxt_qti[1]>-2800 && 0==gmj_dm){//制粉系统非停过程、断煤
					if(fabs(SP[nsp[1]]-aipoint[ny[1]].av)>looppara[iloop].fDifferOuter){//外环e1越限
						sd_tmp[i]=manu_flag;
				        loop[iloop].wCutWarn=41;
					}
				    else if(fabs(o2_his[0]-o2_his[2])>xz[xz_xh].xz[15]){//氧量变化快
						sd_tmp[i]=manu_flag;
				        loop[iloop].wCutWarn=42;
				    }
				    else if(y1_low_cont>(short)max(180,sf_fz1_time)){//氧量长时间低
					    sd_tmp[i]=manu_flag;
				        loop[iloop].wCutWarn=43;
				    }
				}
			}

			if(first_call_con_1<2){
				if(manu_flag==yf_loop_auto && (short)xz[xz_xh].xz[2]==1){//引风切手动
					sd_tmp[i]=manu_flag;
				    loop[iloop].wCutWarn=61;
			    }
			    else if(manu_flag==sf2_loop_auto && (short)xz[xz_xh].xz[3]==1){//二次风切手动
				    sd_tmp[i]=manu_flag;
				    loop[iloop].wCutWarn=62;
			    }
			}
			if(0==fsss_1 && 1==fsss){//灭火保护动作，切手动
				sd_tmp[i]=manu_flag;
				loop[iloop].wCutWarn=200;
			}
		}
		if(auto_flag==sd_tmp[i])zd_num++;
	}
    if(zd_num)sf_loop_auto=auto_flag;
	else      sf_loop_auto=manu_flag;

	controler=0;
	if((sd_tmp[0]+sd_tmp[1])>0){sd_tmp[2]=0;sd_tmp[3]=0;}
	if((sd_tmp[2]+sd_tmp[3])>0)controler=1;
	for(i=0;i<2;i++){            
		k=i+2*controler;
		nao[i]=nao_tmp[k];
        nfw[i]=nfw_tmp[k];
        nma[i]=nma_tmp[k];
        sd[i]=sd_tmp[k];
		ao_lc[i]=ao_lc_tmp[k];
		ao_top[i]=ao_top_tmp[k];
	}
	
	if(cont_sfzn>0)zn_xs=0.3;
	else           zn_xs=1.0;

	if(pid_test>0){fb[0]=0.0;fb[1]=0.0;cont_zt=fw_cycle;cont_sfzn=-10*fw_cycle;}

	//控制循环体
	du=0.0;du_sf2=0.0;du_fz=0.0;
	if(auto_flag==sf_loop_auto){//回路为自动状态
		if(sf_p1_flag){//送风控制风压
			if(0==sf_p1_flag_1){//首次进入风压控制，限制偏差，防止送风门调节过大
				e[0]=min(0.5*(fzloop[fz_loop[0]].fzst[1]+fzloop[fz_loop[0]].fzst[2]),e[0]);
				de[0]=0.0;
			}
			if(0==cont){
				du=fuzzy(fz_loop[0], e[0], de[0]);
				if(fabs(du)>0.001)cont=sf_fz0_time;
			}
		}
		else{//送风控制氧量
			if(cont_zt>0){//暂态过程，采用快速PID控制
				if(0==cont){
					cont=(short)max(1,pidloop[pid_loop].pid[4]);
			        du=pid(zn_xs*pidloop[pid_loop].pid[0],pidloop[pid_loop].pid[1],pidloop[pid_loop].pid[2],
						         pidloop[pid_loop].pid[3],pidloop[pid_loop].pid[4],pidloop[pid_loop].pid[5],
			                     pidloop[pid_loop].pid[6],pidloop[pid_loop].pid[7],pidloop[pid_loop].pid[8],&e[1], &e1_1, &ud1_1);
				}
			}
			else{         //稳态过程，采用模糊控制
				if(0==cont){
					du=fuzzy(fz_loop[1], e[1], de[1]);
				    if(du> 0.0001 && sf_top_flag>0 && 0==con_sf2_call)du=0.0;
				    if(du<-0.0001 && sf_top_flag<0 && 0==con_sf2_call)du=0.0;
					if(fabs(du)>0.001){cont=sf_fz1_time;du_fz=du;}
				}
            }
			//给煤机断煤，送风停止控制氧量			
			if(gmj_dm>0){  
				fb[1]=0.0;//燃料前馈作用取消
				du=0.0;   //送风停止控制氧量 
				cont=0;
			}
			du=du+fb[0]+fb[1];
		}
		
		//引风出力对送风的限制
		if(yf_fh>90.0)du=min(du,fzloop[fz_loop[1]].fz[0][3]*fzloop[fz_loop[1]].fzst[9]);
		if((yf_top_flag>0 || Ps_state>= 2 || yf_fh>95.0) && du>0.0001  && P2_state>-2)du=0.0;//引风到上限或炉膛压力高，送风不开
		if((yf_top_flag<0 || Ps_state<=-2)               && du<-0.0001               )du=0.0;//引风到下限或炉膛压力低，送风不关
		if(yf_top_flag>0){
			if(Ps_state>=1)cont_Ps_h=cont_Ps_h+1;
			if(Ps_state>=2)cont_Ps_h=cont_Ps_h+2;
			if(Ps_state>=3)cont_Ps_h=cont_Ps_h+3;
			if(Ps_state>=4)cont_Ps_h=cont_Ps_h+4;
			if(Ps_state>=5)cont_Ps_h=cont_Ps_h+5;
			if(Ps_state>=6)cont_Ps_h=cont_Ps_h+6;
		    if(Ps_state<=0)cont_Ps_h=0;
		}
		else               cont_Ps_h=0;
		if(cont_Ps_h>=900){//炉膛压力长时间持续高，减送风
			cont_Ps_h=900;
			if(0==y1_low_cont && aipoint[AI_o2aver].av>aipoint[ny[1]].fRunLow){//氧量安全
				if(zhifxt_qti[0]>0 || zhifxt_qti[1]>0)k=Ps_state;//启制粉时，加快送风关门速度
			    else                                  k=0;
			    k=(short)min(4.0,k);
			    k=(short)max(0.0,k);
			    du=min(du,-fzloop[fz_loop[1]].fz[k][3]*fzloop[fz_loop[1]].fzst[9]);
			    if(0==sf_p1_flag && 0==cont_zt)cont=sf_fz1_time;
			    stop_sf_fbto_yf=10;//取消送风对引风的前馈
			    cont_Ps_h=0;
			}
		}
		
		if(1==controler)du=du*xz[xz_xh].xz[17];//ao[2-3]自动，修正调节增量

		//与二次风门配合调节
		if(auto_flag==sf2_loop_auto && 0==mo_dm_sfzt1){//二次风门调节
			if(0==sf_p1_flag)du_sf2=du*max(0.0,xz[xz_xh].xz[16]);    //送风控制氧量，送风门AO对二次风门前馈
		
		    //风压对送风、二次风限制
		    if(P2_state<0){
				if(du_sf2>0.0001)du_sf2=0.0;//风压低，二次风门不开。                         
			    if(du<-0.0001){             //风压低，送风  门不关。
					du=0.0;    
				    if(sf2_top_flag<0 && 0==sf_p1_flag)cont=0;
			    }
		    }
		    if(aipoint[ny[0]].av<P2_l_top && du<-0.0001 && 0==sf_p1_flag){ //风压略低、关门限制
				if(ecfm_low_yd<max(0.0,xz[xz_xh].xz[0])){du=0.0;cont=0;}//二次风门接近下限，且风压略低，送风不关
				if(sf2_top_flag<0)                      {du=0.0;cont=0;}//二次风门全关，送风不关，fuzzy控制时刻准备（当风压过低时快速控制风压）
		    }
			if(ecfm_low_yd<5.0){
				aa=0.5*(sp_p2_m+ai_run_l[ny[0]]);
				if(     aipoint[ny[0]].av>sp_p2_m) du=max(du,-(fzloop[fz_loop[1]].fz[1][3]*fzloop[fz_loop[1]].fzst[9]));
				else if(aipoint[ny[0]].av>aa)      du=max(du,-(fzloop[fz_loop[1]].fz[0][3]*fzloop[fz_loop[0]].fzst[9]));
				else if(aipoint[ny[0]].av>P2_l_top)du=max(du,-(fzloop[fz_loop[0]].fz[0][3]*fzloop[fz_loop[0]].fzst[9]));
				else                               du=max(du,-0.01);
			}
            if(P2_state>0 && du>0.0001 && sf2_top_flag<1){//风压高，先开二次风门，后开送风门
				du_sf2=du * max(0.0,xz[xz_xh].xz[16]);
	            du=0.0;
		    }
		}
		else{            //二次风门不调节
			if(du> 0.0001 && P2_state>0)                          {du=0.0;  cont=0;}
			if(du<-0.0001 && P2_state<0)                          {du=0.0;  cont=0;}
			if(du<-5.0 && aipoint[ny[0]].av<sp_p2_m)              {du=-5.0; cont=(short)max(60,cont);}
			if(du<-3.0 && aipoint[ny[0]].av<(sp_p2_m+sp_y0_l)/2.0){du=-3.0; cont=(short)max(60,cont);}
		}
		
		//送风到上限，二次风没有调节余地，取消FUZZY控制等待
		if(sf_fz1_time==cont && (sf_top_flag>0 || yf_fh>95.0) && du_fz>0.0 && fabs(du_sf2)<0.0001)cont=0;
	}
	else{ //手动控制状态
		du=0.0;
		cont=0;
 		sf_p1_flag=0;
		cont_zt=0;
//		SP[nsp[1]]=aipoint[AI_o2aver].av;
		e1_1=SP[nsp[1]]-aipoint[ny[1]].av;
		ud1_1=0.0;
		cont_sfzn=0;
		cont_Ps_h=0;
        
		//热风送粉，手动时二次风下限跟踪y0
		if(2==zhifxt_type)ai_run_l[ny[0]]=aipoint[ny[0]].av-5.0*fzloop[fz_loop[0]].fzst[0];
	}
	
	
	if(1==nao_num){
		AO_mod=AO_tb_mod;
		det_fmkd=0.0;
	}
	else{
		if((fjdl_gz[0]+fjdl_gz[1])>0 && AO_mod==AO_dl_mod)AO_mod=AO_kd_mod;                                         //风机电流故障，若为电流平衡，则转化为开度平衡
	    if((fjdl_gz[0]+fjdl_gz[1])>0 || AO_mod<AO_dl_mod) for(i=0;i<nao_num;i++)tmp1[i]=aopoint[nao[i]].av/ao_lc[i];//风机电流故障，按开度AO控制
	    det_fmkd=ai_run_l[nfw[0]]/ao_lc[0]-ai_run_l[nfw[1]]/ao_lc[1];
	}
	
	ft_fj=-1;
	if(2==(sd[0]+sd[1])){
		if(AO_tb_mod==AO_mod){//同步调节，保持相对距离
			aa=aopoint[nao[0]].av/ao_lc[0]-aopoint[nao[1]].av/ao_lc[1];
			if(du>0.000001){
				if(aa>det_fmkd)alfa[1]=1.0;
				else           alfa[0]=1.0;
			}
			else{
				if(aa>det_fmkd)alfa[0]=1.0;
				else           alfa[1]=1.0;
			}
			if(fabs(du)>5.0 && fabs(aa-det_fmkd)<2.0){alfa[0]=0.5;alfa[1]=0.5;}
    	}
		else if(AO_mod==AO_dl_mod || AO_mod==AO_kd_mod){//分步调节，开度或电流平衡
			if(du>0.000001){
				if(tmp1[0]>tmp1[1])alfa[1]=1.0;
			    else               alfa[0]=1.0;
			}
			else{
			    if(tmp1[0]<tmp1[1])alfa[1]=1.0;
			    else               alfa[0]=1.0;
			}
			
			//调节量较大且两个AO接近，同时调节两个AO
			aa=1.0;bb=1.0;k=2*controler;
			if(aopoint[nao[0]].av>xz[xz_xh].xz[24+k])aa=xz[xz_xh].xz[20+k]*aopoint[nao[0]].av/xz[xz_xh].xz[24+k];
			if(aopoint[nao[1]].av>xz[xz_xh].xz[25+k])bb=xz[xz_xh].xz[21+k]*aopoint[nao[1]].av/xz[xz_xh].xz[25+k];
			cc=fabs(du)*(aa+bb)/2.0;
			bb=fabs(tmp1[0]-tmp1[1]);     //电流偏差或归一化的AO偏差
			if(AO_mod==AO_dl_mod && bb<3.0  && cc>5.0){alfa[0]=0.5;alfa[1]=0.5;}//电流平衡，电流差<3  ，同时调节 
			if(AO_mod==AO_kd_mod && bb<10.0 && cc>5.0){alfa[0]=0.5;alfa[1]=0.5;}//开度平衡，开度差<10 ，同时调节 
		}
		else if(AO_mod==AO_1m2s_mod || AO_mod==AO_2m1s_mod){//主、副调节
			if(AO_mod==AO_1m2s_mod)zt_fj=0;
			if(AO_mod==AO_2m1s_mod)zt_fj=1;
			ft_fj=1-zt_fj;
			if((fjdl_gz[0]+fjdl_gz[1])>0)aa=xz[xz_xh].xz[4];//开度限
			else                         aa=xz[xz_xh].xz[5];//电流限
			if(     tmp1[ft_fj]>(tmp1[zt_fj]+aa) && du<-0.001){alfa[ft_fj]=1.0;alfa[zt_fj]=0.0;}//副调大，关副调
			else if(tmp1[ft_fj]<(tmp1[zt_fj]-aa) && du> 0.001){alfa[ft_fj]=1.0;alfa[zt_fj]=0.0;}//副调小，开副调
			else                                              {alfa[zt_fj]=1.0;alfa[ft_fj]=0.0;}
		}

	    //2个AO之一到限，调节另外一个
		if(du>0.0001){
			if(alfa[0]>0.0001 && ao_top[0]>0){alfa[0]=0.0;if(ao_top[1]<1)alfa[1]=1.0;}
			if(alfa[1]>0.0001 && ao_top[1]>0){alfa[1]=0.0;if(ao_top[0]<1)alfa[0]=1.0;}
	    }
	    else{
			if(alfa[0]>0.0001 && ao_top[0]<0){alfa[0]=0.0;if(ao_top[1]>-1)alfa[1]=1.0;}
			if(alfa[1]>0.0001 && ao_top[1]<0){alfa[1]=0.0;if(ao_top[0]>-1)alfa[0]=1.0;}
	    }
	}
	else for(i=0;i<nao_num;i++)alfa[i]=1.0;

	for(i=0;i<nao_num;i++){
		if(ao_top[i]>0 && du> 0.0001)alfa[i]=0.0;
		if(ao_top[i]<0 && du<-0.0001)alfa[i]=0.0;
	}
	
	//计算控制输出增量
	for(i=0;i<nao_num;i++){
		alfa0[i]=1.0;
		if(auto_flag==sd[i] && 0==first_call_con_1){
		    //风门饱和非线性区加权计算
			aa=max(xz[xz_xh].xz[20+i+2*controler],1.0); //补偿系数                 
			cc=aopoint[nao[i]].av+alfa[i]*aa*du;        //ao位置
			bb=max(xz[xz_xh].xz[24+i+2*controler],40.0);//饱和非线性区
			bb=min(100.0,bb);
			if(aopoint[nao[i]].av>bb && cc>bb){
				//输出增量的限制放大系数
			    alfa0[i]=aa*(aopoint[nao[i]].av+aa*du)/bb;
				alfa0[i]=max(1.0,alfa0[i]);

				//输出增量的放大系数
				cc=bb+0.3*(100-bb);
				if(aopoint[nao[i]].av<cc && aa>1.0)aa=1.0+(aa-1.0)*(aopoint[nao[i]].av-bb)/max(1.0,(cc-bb));//补偿系数修正
				aa=aa*(aopoint[nao[i]].av+0.5*aa*alfa[i]*du)/bb;
				alfa[i]=alfa[i]*max(1.0,aa);
			}

			aa=du*alfa[i];
			
			//输出增量限制
			bb=xz[xz_xh].xz[18+controler]*alfa0[i]/max(0.001,ao_lc[i]);
			bb=min(bb,(looppara[iloop].fDifferFw-1.0));
			aa=max(aa,-bb);
			aa=min(aa, bb);
			aopoint[nao[i]].av=aopoint[nao[i]].av+aa*ao_lc[i];
		}
	}
			
	//AO保护：限幅、卡塞、算错
	for(i=0;i<4;i++){
		//AO保护
		cont_ao_ks[i]=0;
		if(auto_flag==sd_tmp[i] && 0==first_call_con_1){
			//输出限幅
			aopoint[nao_tmp[i]].av=max(ai_run_l[nfw_tmp[i]],aopoint[nao_tmp[i]].av);
	        aopoint[nao_tmp[i]].av=min(ai_run_h[nfw_tmp[i]],aopoint[nao_tmp[i]].av);

			//卡塞与算错：阀门卡塞计时:60秒内AO-FW的偏差单向超过死区，但阀位一直保持不动
	    	k=(short)min(60.0,(fw_his_time-1));
			aa=ao_lc_tmp[i]*5.0; bb=ao_lc_tmp[i]*1.5;
		    for(j=0;j<k;j++){
			   	if((ao_tmp_his[i][j]-fw_tmp_his[i][j])> aa && fabs(fw_tmp_his[i][j]-fw_tmp_his[i][k])<bb)cont_ao_ks[i]++; //开卡塞计时
				if((ao_tmp_his[i][j]-fw_tmp_his[i][j])<-aa && fabs(fw_tmp_his[i][j]-fw_tmp_his[i][k])<bb)cont_ao_ks[i]--; //关卡塞计时
		    }
			    
			if(k==cont_ao_ks[i] || -k==cont_ao_ks[i]){//阀门卡塞，切手动，AO跟踪阀位
				sd_tmp[i]=manu_flag;
		        loop[iloop].wCutWarn=25;
			    aopoint[nao_tmp[i]].av=aipoint[nfw_tmp[i]].av;
		    }
	        else if(fabs(aopoint[nao_tmp[i]].av-ao_tmp_his[i][0])>(ao_lc_tmp[i]*looppara[iloop].fDifferFw)){//AO算错，切手动，AO保持上次输出值
				sd_tmp[i]=manu_flag;
		        loop[iloop].wCutWarn=26;
			    aopoint[nao_tmp[i]].av=ao_tmp_his[i][0];
			}
	        else if(fabs(aopoint[nao_tmp[i]].av-ao_tmp_his[i][1])>(ao_lc_tmp[i]*looppara[iloop].fDifferFw)){//AO算错，切手动，AO保持上次输出值
				sd_tmp[i]=manu_flag;
		        loop[iloop].wCutWarn=26;
			    aopoint[nao_tmp[i]].av=ao_tmp_his[i][1];
			}
	        else if(fabs(aopoint[nao_tmp[i]].av-ao_tmp_his[i][2])>(ao_lc_tmp[i]*looppara[iloop].fDifferFw)){//AO算错，切手动，AO保持上次输出值
				sd_tmp[i]=manu_flag;
		        loop[iloop].wCutWarn=26;
			    aopoint[nao_tmp[i]].av=ao_tmp_his[i][2];
			}
	        else if(fabs(aopoint[nao_tmp[i]].av-ao_tmp_his[i][3])>(ao_lc_tmp[i]*looppara[iloop].fDifferFw)){//AO算错，切手动，AO保持上次输出值
				sd_tmp[i]=manu_flag;
		        loop[iloop].wCutWarn=26;
			    aopoint[nao_tmp[i]].av=ao_tmp_his[i][3];
			}
	        else if(fabs(aopoint[nao_tmp[i]].av-ao_tmp_his[i][4])>(ao_lc_tmp[i]*looppara[iloop].fDifferFw)){//AO算错，切手动，AO保持上次输出值
				sd_tmp[i]=manu_flag;
		        loop[iloop].wCutWarn=26;
			    aopoint[nao_tmp[i]].av=ao_tmp_his[i][4];
			}
		}
		
		//脉冲执行器控制输出
		if(1==zxq->zxqdd[nao_tmp[i]]){
			if(0==first_call_con_1 && auto_flag==sd_tmp[i] && 0==first_call_con_1){
				if(sf_fz0_time==cont || sf_fz1_time==cont || (0==cont_zt_1 && cont_zt>10))cont_fm=0;
			    bb=aopoint[nao_tmp[i]].av-aipoint[nfw_tmp[i]].av;
			    if(     fabs(bb)>15.0)aa=0.7*bb;
			    else if(fabs(bb)>10.0)aa=0.6*bb;
			    else if(fabs(bb)>5.0 )aa=0.5*bb;
			    else if(fabs(bb)>2.0 )aa=0.4*bb;
			    else if(fabs(bb)>1.5 )aa=0.3*bb;
			    else if(fabs(bb)>1.0 )aa=0.2*bb;
				else                  aa=0.1*bb;
	     	    aa=max(aa,-10.0); 
				aa=min(aa,10.0);
			    if(fabs(bb)>xz[xz_xh].xz[7] && 0==cont_fm){
					zxq->fdao[nao_tmp[i]]=zxq->fdao[nao_tmp[i]]+aa;
	                if(aipoint[nfw_tmp[i]].av<ai_run_l[nfw[i]] && zxq->fdao[nao_tmp[i]]<0.0)zxq->fdao[nao_tmp[i]]=0.0;
			        if(aipoint[nfw_tmp[i]].av>ai_run_h[nfw[i]] && zxq->fdao[nao_tmp[i]]>0.0)zxq->fdao[nao_tmp[i]]=0.0;
				}
			}

			//长时间超上限，不再发开脉冲；长时间超下限，不再发关脉冲；
		    if(auto_flag==sd_tmp[i]){
				k=300;
			    if(     ao_top_tmp[i]>0)cont_top[i]++;
			    else if(ao_top_tmp[i]<0)cont_top[i]--;
			    else                    cont_top[i]=0; 
			    if(cont_top[i]> k){cont_top[i]= k+1; zxq->fdao[nao_tmp[i]]=min(0.0,zxq->fdao[nao_tmp[i]]);}
			    if(cont_top[i]<-k){cont_top[i]=-k-1; zxq->fdao[nao_tmp[i]]=max(0.0,zxq->fdao[nao_tmp[i]]);}
		    }
			else cont_top[i]=0;
		}

		//手动跟踪
		if(nao_tmp[i]>=0){
		    if(0==zxq->zxqdd[nao[i]])zxq->fdao[nao[i]]=0.0;
		    else if(manu_flag==sd[i])aopoint[nao[i]].av=aipoint[nfw[i]].av;//脉冲执行器点动、手动，AO跟踪阀位
	        MA[nma_tmp[i]]=sd_tmp[i];
		}
		
		if(manu_flag==sd_tmp[i]){
			du_out_1[i]=0.0;
			cont_zxq_ks[i]=0;
		}
		sd_tmp_1[i]=sd_tmp[i];
	}
	
	MOD[modxh]=AO_mod;
	
	//送风对引风前馈补偿
	cc=0.0;sffw_gz=0;
	for(i=0;i<4;i++){
		if(nao_tmp[i]>=0){
			aa=aopoint[nao_tmp[i]].av/ao_lc_tmp[i];//非点动，AO作为引风前馈
			dd=max(40.0,xz[xz_xh].xz[24+i]);
			if(aa>dd)cc=cc+dd+(aa-dd)*dd/aa/max(1.0,xz[xz_xh].xz[20+i]);
		    else     cc=cc+aa;
		}
	}
	j=ids[ids_xh].PointID[17];if(type_ai != ids[ids_xh].PointType[17] || j<0 || j>=ai_num)loop[iloop].wCutWarn=117;
	aipoint[j].av=cc;//送风门ao送引风回路作为前馈，AI虚点。
	if(cont_sfzn!=0)sffw_gz=-3;//送风振荡，取消引风前馈
	aipoint[j].nRet=sffw_gz;
	
	//送风(手动)对二次风前馈补偿
	cc=0.0;
	for(i=0;i<4;i++){
		if(nao_tmp[i]>=0 && sd_tmp_1[i]==sd_tmp[i]){
			aa=(aopoint[nao_tmp[i]].av-ao_tmp_his[i][0])/ao_lc_tmp[i];
			dd=max(40.0,xz[xz_xh].xz[24+i]);//饱和非线性区
			if(aopoint[nao_tmp[i]].av>dd)cc=cc+aa*dd/aopoint[nao_tmp[i]].av/max(1.0,xz[xz_xh].xz[20+i]);//送风门AO饱和非线性
		    else                         cc=cc+aa;
		}
	}
	if(manu_flag==sf_loop_auto)du_sf2=cc*max(0.0,xz[xz_xh].xz[16]);
	if(sf_loop_auto_1!=sf_loop_auto)du_sf2=0.0;

	//送风系统负荷率计算
	//风负荷率计算：取最小者
	sf_fh=100.0;
	for(i=0;i<2;i++){
		for(j=0;j<2;j++){
			k=i+2*j;
			if(nao_tmp[k]>=0){
				if(0==fjdl_over[i])sf_fh=min(sf_fh,100.0*aopoint[nao_tmp[k]].av/max(0.1,aipoint[nfw_tmp[k]].fLimitHigh));
			}
		}
	}
	if(O2_state<=-3)sf_fh=130;

	sf_fh=sf_fh*sf2_fh;

	j=ids[ids_xh].PointID[15]; //减温水负荷率送OPU显示AI点
	if(type_ai==ids[ids_xh].PointType[15] && j>=0 && j<ai_num){aipoint[j].av=jws_fh;  aipoint[j].nRet=0;}
	
	j=ids[ids_xh].PointID[16];//送风负荷率送OPU显示AI点
	if(type_ai==ids[ids_xh].PointType[16] && j>=0 && j<ai_num){aipoint[j].av=sf_fh;   aipoint[j].nRet=0;}
	
	j=ids[ids_xh].PointID[18];//风温负荷率送协调站AO点
	if(type_ao==ids[ids_xh].PointType[18] && j>=0 && j<(ao_num-1))aopoint[j].av=syj_fh;
	
	j=ids[ids_xh].PointID[13];//禁止燃尽风开标志，送燃尽风回路（燃尽风AO不在#1dpu时）
	if(type_di==ids[ids_xh].PointType[13] && j>=0 && j<di_num){
		if(P2_state<0 || ecfm_low_yd<5.0 || yf_fh>95.0 || Ps_state>=3)dipoint[j].dv=1;
		else                                                          dipoint[j].dv=0;
		dipoint[j].nRet=0;
	}
	
	j=ids[ids_xh].PointID[8];//送风ao_his[0]显示
	if(type_ai==ids[ids_xh].PointType[8] && j>=0 && j<ai_num){aipoint[j].av=ao_his[0];     aipoint[j].nRet=0;}
	j=ids[ids_xh].PointID[9];//送风ao_aver_his[0]显示
	if(type_ai==ids[ids_xh].PointType[9] && j>=0 && j<ai_num){aipoint[j].av=ao_aver_his[0];aipoint[j].nRet=0;}

	if(loop[iloop].nCutWarnxh==loop_display){ //显示过程变量
		for(i=0;i<2;i++){for(j=0;j<10;j++) ProcessValue[i][j]=0.0;}
		ProcessValue[1][0]=e[1];
		ProcessValue[0][0]=e[0];
	    ProcessValue[1][1]=de[1];
	    ProcessValue[0][1]=de[0];
			
		if(0==sf_p1_flag){ProcessValue[1][2]=du; ProcessValue[0][2]=0.0;}
		else             {ProcessValue[1][2]=0.0;ProcessValue[0][2]=du;}
		
		if(zxq->zxqdd[nao[0]])ProcessValue[1][3]=zxq->fdao[nao[0]];
		else                  ProcessValue[1][3]=alfa[0];
		if(nao_num>1){
			if(zxq->zxqdd[nao[1]])ProcessValue[0][3]=zxq->fdao[nao[1]];
		    else                  ProcessValue[0][3]=alfa[1];
		}
		
		ProcessValue[1][4]=cont;
		ProcessValue[1][5]=O2_state;
		ProcessValue[1][6]=Ps_state+cont_Ps_h;
		ProcessValue[1][7]=gmj_dm;
		ProcessValue[1][8]=cont_sfgz_gf2;
		ProcessValue[1][9]=cont_sfgz_gf1;
		
		ProcessValue[0][4]=cont_zt;
		ProcessValue[0][5]=P2_state;
		ProcessValue[0][6]=sf_p1_flag;
		ProcessValue[0][7]=sf2_top_flag;
		k=0;
		for(i=0;i<4;i++){
			if(nao_tmp[i]>=0){
				if(AOTYPE_PULSE==aopoint[nao_tmp[i]].wType)k++;
			}
		}
		if(k)ProcessValue[0][8]=cont_fm;
		else ProcessValue[0][8]=det_ao_max;
		ProcessValue[0][9]=fb[0]+fb[1];
	    
		if(1==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][6]=cont_zxq_ks[0];
			ProcessValue[1][7]=cont_zxq_ks[1];
			ProcessValue[1][8]=cont_zxq_ks[2];
			ProcessValue[1][9]=cont_zxq_ks[3];
			if(nao_num>1)ProcessValue[1][4]=aopoint[nao[1]].av;
			else         ProcessValue[1][4]=0.0;
		    ProcessValue[0][4]=aopoint[nao[0]].av;
		}
		if(2==(short)xz[xz_xh].xz[29]){
			ProcessValue[0][6]=y0_ll;
		    ProcessValue[0][7]=ai_run_l[ny[0]];
		    ProcessValue[0][8]=sp_y0_l;
			ProcessValue[0][9]=P2_l_top;

		    ProcessValue[1][7]=ai_run_h[ny[0]];
			ProcessValue[1][8]=sp_y0_h;
			ProcessValue[1][9]=ecfm_low_yd;
		}
		if(3==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][7]=cont_sfzn;
			ProcessValue[1][8]=fw_hgh_cs;
			ProcessValue[0][8]=fw_low_cs;
			ProcessValue[1][9]=zn_xs;
			ProcessValue[0][9]=fjdl_gz[0]+fjdl_gz[1];
		}
		if(4==(short)xz[xz_xh].xz[29]){
			ProcessValue[0][0]=sf2_loop_auto;
			ProcessValue[0][1]=nao_tmp[0];
			ProcessValue[0][2]=nao_tmp[1];
			ProcessValue[0][3]=nao_tmp[2];
			ProcessValue[0][4]=nao_tmp[3];
			ProcessValue[0][5]=sd_tmp[0];
			ProcessValue[0][6]=sd_tmp[1];
			ProcessValue[0][7]=sd_tmp[2];
			ProcessValue[0][8]=sd_tmp[3];
			ProcessValue[0][9]=controler;

			ProcessValue[1][1]=cont_ao_ks[0];
			ProcessValue[1][2]=cont_ao_ks[1];
			ProcessValue[1][3]=cont_ao_ks[2];
			ProcessValue[1][4]=cont_ao_ks[3];
			ProcessValue[1][7]=ao_top[0];
			ProcessValue[1][8]=ao_top[1];
			ProcessValue[1][9]=sf_top_flag;
		}
		if(5==(short)xz[xz_xh].xz[29]){
			ProcessValue[0][0]=0;
			ProcessValue[0][1]=sd_tmp[0];
			ProcessValue[0][2]=sd_tmp[1];
			ProcessValue[0][3]=sd_tmp[2];
			ProcessValue[0][4]=sd_tmp[3];
			ProcessValue[0][5]=nao[0];
			ProcessValue[0][6]=nao[1];
			ProcessValue[0][8]=fw_tmp_his[0][2]-fw_tmp_his[0][0];
			ProcessValue[0][9]=fw_tmp_his[1][2]-fw_tmp_his[1][0];
		}
		if(6==(short)xz[xz_xh].xz[29]){
			ProcessValue[0][0]=0;
			ProcessValue[0][1]=sd_tmp[0];
			ProcessValue[0][2]=sd_tmp[1];
			ProcessValue[0][3]=sd_tmp[2];
			ProcessValue[0][4]=sd_tmp[3];
			ProcessValue[0][5]=fw_tmp_his[0][2];
			ProcessValue[0][6]=fw_tmp_his[1][2];
			ProcessValue[0][7]=fw_tmp_his[2][2];
			ProcessValue[0][8]=fw_tmp_his[3][2];
			ProcessValue[0][9]=zd_num;
		}
		if(7==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[0][i]=0;
				ProcessValue[1][i]=0;
			}
			for(i=0;i<4;i++)ProcessValue[1][i]=nao_tmp[i];
			for(i=0;i<2;i++)ProcessValue[0][i]=nao[i];
		}
		if(8==(short)xz[xz_xh].xz[29])ProcessValue[0][9]=det_fmkd;
		if(9==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][7]=fb1_1[1];
			ProcessValue[0][7]=fb1_1[0];
			ProcessValue[1][8]=ifb1_1[1];
			ProcessValue[0][8]=ifb1_1[0];
		}
		if(10==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=spdq_his[3*i];
			}
		}
		if(11==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=o2_his[3*i];
				ProcessValue[0][i]=y0_his[3*i];
			}
		}
		if(12==(short)xz[xz_xh].xz[29]){
			ProcessValue[0][0]=cont_ao_ks[0];
			ProcessValue[0][1]=cont_ao_ks[1];
			ProcessValue[0][2]=cont_ao_ks[2];
			ProcessValue[0][3]=cont_ao_ks[3];
			ProcessValue[1][0]=ao_lc_tmp[0];
			ProcessValue[1][1]=ao_lc_tmp[1];
			ProcessValue[1][2]=ao_lc_tmp[2];
			ProcessValue[1][3]=ao_lc_tmp[3];
			ProcessValue[1][5]=fw_tmp_his[0][0];
			ProcessValue[1][6]=fw_tmp_his[1][0];
			ProcessValue[1][7]=fw_tmp_his[2][0];
			ProcessValue[1][8]=fw_tmp_his[3][0];
			ProcessValue[0][5]=fw_tmp_his[0][1];
			ProcessValue[0][6]=fw_tmp_his[1][1];
			ProcessValue[0][7]=fw_tmp_his[2][1];
			ProcessValue[0][8]=fw_tmp_his[3][1];
		}
		if(121==(short)xz[xz_xh].xz[29]){
			j=(short)min(10,fw_his_time);
			for(i=0;i<j;i++){
				ProcessValue[1][i]=fw_tmp_his[1][i];
				ProcessValue[0][i]=fw_tmp_his[0][i];
			}
		}
		if(122==(short)xz[xz_xh].xz[29]){
			j=(short)min(10,fw_his_time);
			for(i=0;i<j;i++){
				ProcessValue[1][i]=fw_tmp_his[3][i];
				ProcessValue[0][i]=fw_tmp_his[2][i];
			}
		}
		if(13==(short)xz[xz_xh].xz[29]){
			for(i=0;i<4;i++){
				for(j=0;j<2;j++)ProcessValue[j][i]=0.0;
				if(nao_tmp[i]>=0){
					ProcessValue[1][i]=zxq->fdao[nao_tmp[i]];
					ProcessValue[0][i]=zxq->zxqdd[nao_tmp[i]];
					k=4+i;
					ProcessValue[1][k]=cont_top[i];
					ProcessValue[0][k]=aopoint[nao_tmp[i]].av;
				}
			}
		}
		if(14==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=ao_his[3*i];
				ProcessValue[0][i]=ao_aver_his[3*i];
			}
		}
		if(141==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=ao_his[3*i];
				ProcessValue[0][i]=ao_his[3*i]-ao_aver_his[3*i];
			}
		}
		if(15==(short)xz[xz_xh].xz[29])ProcessValue[0][5]=y1_low_cont;
		if(29==(short)xz[xz_xh].xz[29]){
			ProcessValue[0][2]=alfa0[1];
			ProcessValue[1][2]=alfa0[0];
		}
	}
	
	sf_p1_flag_1=sf_p1_flag;
	cont_zt_1=cont_zt;
	cont_sfgz_gf2_1=cont_sfgz_gf2;
	sf_top_flag_1=sf_top_flag;
	zd_num_1=zd_num;
    sf_loop_auto_1=sf_loop_auto;

	//阀位历史数据存储
	for(j=fw_his_time-1;j>0;j--){
		ao_his[j]=ao_his[j-1];
	    ao_aver_his[j]=ao_aver_his[j-1];
		for(i=0;i<4;i++){
			fw_tmp_his[i][j]=fw_tmp_his[i][j-1];
			ao_tmp_his[i][j]=ao_tmp_his[i][j-1];
		}
	}

	//存储y0、y1、fw历史数据
	for(j=99; j>0;j--)y0_his[j]=y0_his[j-1];
	for(j=o2_his_time-1;j>0;j--)o2_his[j]=o2_his[j-1];
	if(0==cont_fm)cont_fm=6;

    con_sf_call=2;
	
	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];
}

