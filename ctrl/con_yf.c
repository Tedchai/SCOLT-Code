/**************************** con_yf.c *********************************************/
/*
   本程序完成“煤粉炉/流化床炉”引风门（1-2个）的自动控制。该回路为单环系统，分为暂态和稳态；
   暂态：制粉启停（排粉机入口负压突变）、负荷外扰、偏差过大。暂态——PID控制，稳态——FUZZY控制；
   前馈：煤粉炉   内环补偿1——送风门开度，  内环补偿2——二次风门开度；
                  外环补偿1——#1排入口负压，外环补偿1——#2排入口负压；fb1[0]—1套运行前馈系数，fb1[1]—2套运行前馈系数;
				               若制粉系统个数>2，则排粉机入口负压AI测点应连续排列，第一套填在fb1[0]位置，fb1[1]不起作用。
							   对应的排粉机电流也要连续排列。
         流化床炉 内环补偿1——“一次总风门/风量”， 内环补偿2——“-1”；
  在校正参数表中需填写#1、#2风机电流AI序号，缺省填“-1”；
	cont_zxq_ks[i]——#i执行器卡塞。
  给煤机断煤判断：排粉机入口门、给煤机转速不调节情况下，排粉机电流突然增大。
  本回路具有nao_num个引风机，每个引风机可配门AO和变频AO，门在前，控制器为pid[0]和fz[0];变频在后，控制器为pid[1]和fz[1];组态时AO填#1门AO，其余在ids中。
*/
#include "proj.h"
void con_yf(const short iloop,const short nao_num)
{
	static float e_1=0.0,ud_1=0.0,du_1=0.0,ao_his[fw_his_time],ao_aver_his[fw_his_time],ao_tmp_his[4][fw_his_time];
	static float fb0_1[2],fb1_1[2],fb_his[100],fjdl_his[2][10],sp_1=0.0,zxq_his[4][fw_his_time],fw_tmp_his[4][fw_his_time];
	static float y0_aver_his[o2_his_time],y0_his[o2_his_time],pfjfm_his[2][o2_his_time],gmjzs_his[2][o2_his_time];
	static short cont=0,cont_zt,cont_zt_1=0,cont_zn=0,cont_y_h[10],fw_erro_cont[4],y0_erro_cont,zd_num_1=0,cont_set_auto;
	static short ifb0_1[2],ifb1_1[2],ifb0_ret_1[2],ifb1_ret_1[2],cont_fb0_delay[2],cont_fb1_delay[2];
	static short zhifxt_run_num_1=0,sfdl_gz_1,fjdl_gz_1[2],dl_erro_cont[2];
	static short cfb_chs,cfb_chs_1,con_sf_call_1,con_sf2_call_1;
	float  e,de[2],du,alfa[2],fb[2],alfa0[2],tmp1[2],tmp2[2],ao_lc[2],ao_lc_tmp[4],ao_top_sc[4],det_fb_max;
	float  aa,bb,cc,dd,xx1[4],xx2[4],zn_xs,det_fmkd,det_ao_max,fb_fwfk[4],det_pfjdl[2],det_pfjfm[2],det_gmjzs[2];
	short  i,j,k,m,l,zt_fj,ft_fj,AO_mod,AI_fyaver,fw_hgh_cs,fw_low_cs,yf_fz_time,fw_cycle;
	short  nao[2],nfw[2],nma[2],sd[2],zd_num,ny,nsp,controler,xz_xh,ids_xh,modxh,ao_top[2],pid_test;
    short  nao_tmp[4],nfw_tmp[4],nma_tmp[4],sd_tmp[4],pid_tmp[2],fz_tmp[2],ao_top_tmp[4],cont_zxq_ks[4],cont_ao_ks[4];
	short  fjdl_gz[2],fjdl_over[2],nai_gmjzs[2],nai_zfxtqt[2],nai_gmjdm[4];

	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;
	
	//初始化数组
	for(i=0;i<4;i++){
		ao_lc_tmp[i]=0.0;ao_top_sc[i]=0.0;xx1[i]=0.0; xx2[i]=0.0;nai_gmjdm[i]=-1;
		nao_tmp[i]=-1;nfw_tmp[i]=-1;nma_tmp[i]=-1;sd_tmp[i]=0;ao_top_tmp[i]=0;cont_zxq_ks[i]=0;cont_ao_ks[i]=0;fb_fwfk[i]=0.0;
	}
	for(i=0;i<2;i++){
		nao[i]=-1;nfw[i]=-1;nma[i]=-1;sd[i]=0;pid_tmp[i]=-1;fz_tmp[i]=-1;fjdl_gz[i]=0;fjdl_over[i]=0;alfa[i]=0.0;alfa0[i]=1.0;
		nai_gmjzs[i]=-1;det_pfjdl[i]=0.0;
	}
	
	//计算内、外环控制器、被控量AI点及其设定值等序号
	pid_tmp[0]=loop[iloop].npidloop[0];if(pid_tmp[0]<0){loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//引风门无pid控制器
	fz_tmp[0] =loop[iloop].nfzloop[0]; if(fz_tmp[0] <0){loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//引风门无fz控制器   
	if(nao_num>2 || nao_num<1)                                    {loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//AO个数为零（防止内存溢出）,引风机个数
	nao[0]=loop[iloop].nao;//         if(nao[0]<0 || nao[0]>=ao_num){loop[iloop].wCutWarn=4;loop_call[iloop]=0;return;}//AO[0]点序号
	ny=loop[iloop].ny0;                  if(ny<0    || ny>=ai_num){loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//内环被控量AI点序号
	AI_fyaver=loop[iloop].ny1;if(AI_fyaver<0 || AI_fyaver>=ai_num){loop[iloop].wCutWarn=6;loop_call[iloop]=0;return;}//外环-负压平均值AI点序号
	nsp=aipoint[ny].nSPPacketOffset;    if(nsp<0   || nsp>=sp_num){loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;}//内环SP数组序号
	modxh=loop[iloop].nModxh;       if(modxh<0  || modxh>=mod_num){loop[iloop].wCutWarn=9;loop_call[iloop]=0;return;}//控制模式数组序号
	xz_xh=loop[iloop].nxz;          if(xz_xh<0  || xz_xh>=xz_num){loop[iloop].wCutWarn=10;loop_call[iloop]=0;return;}//xz参数数组序号
	ids_xh=loop[iloop].nids;      if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=11;loop_call[iloop]=0;return;}//ids参数数组序号
	
    zhifxt_num=(short)xz[xz_xh].xz[15];if(zhifxt_num<0  || zhifxt_num>2){loop[iloop].wCutWarn=120;loop_call[iloop]=0;return;}//制粉系统个数0—2
	
	j=(short)max(xz[xz_xh].xz[12],1);j=(short)min(j,o2_his_time-1);
	yf_fz_time=(short)max(fzloop[fz_tmp[0]].fzst[8],j);//负压FUZZY控制周期限制 〉平均时间

	//计算AO_mod
	AO_mod=MOD[modxh];if(AO_mod<0 || AO_mod>4)AO_mod=AO_kd_mod;//两个风门输出控制模式;

	
	//计算风机调节的AO量：nao[0-1],controler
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
	

	if(nao_tmp[2]>=0 || nao_tmp[3]>=0){
		pid_tmp[1]=loop[iloop].npidloop[1];if(pid_tmp[1]<0){loop[iloop].wCutWarn=2;loop_call[iloop]=0;return;}//引风变频无pid控制器
	    fz_tmp[1] =loop[iloop].nfzloop[1]; if(fz_tmp[1] <0){loop[iloop].wCutWarn=2;loop_call[iloop]=0;return;}//引风变频无fz控制器   
	}

	//PID参数整定震荡实验，取消“消振”和“暂态”功能。
	pid_test=0;
	if(pid_tmp[0]>=0){
		if(pidloop[pid_tmp[0]].pid[1]>9999.0)pid_test=1;
    }
	if(pid_tmp[1]>=0){
		if(pidloop[pid_tmp[1]].pid[1]>9999.0)pid_test=2;
    }

    fw_cycle=(short)(3*pidloop[pid_tmp[0]].pid[1]);
	if(pid_test>0)fw_cycle=60;

	ao_his[0]=0.0;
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

			if(zxq->zxqdd[nao_tmp[i]]){
			    aopoint[nao_tmp[i]].av=aipoint[nfw_tmp[i]].av;//执行器点动，AO跟踪阀位，2015-01-08齐鲁
			  	ao_top_sc[i]=3.0*ao_lc_tmp[i]; //计算top时死区
			}
			else{
				zxq->fdao[nao_tmp[i]]=0.0;                   //执行器非点动，脉冲输出清零 
         		ao_top_sc[i]=1.0*ao_lc_tmp[i]; //计算top时死区
			}

			fw_tmp_his[i][0]=aipoint[nfw_tmp[i]].av;
		
			if(aipoint[nfw_tmp[i]].nRet!=0)fw_erro_cont[i]++;
		    else                           fw_erro_cont[i]=0;
		    if(fw_erro_cont[i]>100)        fw_erro_cont[i]=100;

		    ao_his[0]=ao_his[0]+aopoint[nao_tmp[i]].av/ao_lc_tmp[i];
		}
	}
	ao_aver_his[0]=ao_his[0];
	
	zd_num=0;
	for(i=0;i<4;i++)if(auto_flag==sd_tmp[i])zd_num++;
	
	//判断风机电流信号是否正常
	for(i=0;i<nao_num;i++){
		alfa[i]=0.0;
		tmp1[i]=0.0;   //风机电流或风门开度
		fjdl_over[i]=0;
	    fjdl_gz[i]=0;
		j=ids[ids_xh].PointID[i]; //#1、#2风机电流AI点序号
		if(type_ai == ids[ids_xh].PointType[i] && j>=0 && j<ai_num){
			fjdl_his[i][0]=aipoint[j].av;
			if(0!=aipoint[j].nRet)dl_erro_cont[i]++;
			else                  dl_erro_cont[i]=0;
			if(aipoint[j].av>5.0 && dl_erro_cont[i]<5){
				tmp1[i]=aipoint[j].av;
			    if(aipoint[j].av>ai_run_h[j])fjdl_over[i]=1;
			}
			else fjdl_gz[i]=1;
		}
		else{fjdl_gz[i]=1;dl_erro_cont[i]=0;fjdl_his[i][0]=0.0;}
		if(dl_erro_cont[i]>100)dl_erro_cont[i]=100;
		tmp2[i]=tmp1[i];//风机电流，风门变频主辅调节用
	}
	if((fjdl_gz[0]+fjdl_gz[1])>0){
	    for(i=0;i<nao_num;i++){
			if(nao_tmp[2+i]>=0)tmp2[i]=aopoint[nao_tmp[2+i]].av;
			else               tmp2[i]=0.0;
		}
	}
	
	if(aipoint[ny].nRet!=0)y0_erro_cont++;
	else                   y0_erro_cont=0;
	if(y0_erro_cont>100)   y0_erro_cont=100;
	aipoint[AI_fyaver].nRet=aipoint[ny].nRet;

	if(cont>0)cont--;
	if(cont_zt>0)cont_zt--;
	if(cont_zt<0)cont_zt++;
	if(cont_zn>0)cont_zn--;
	if(cont_zn<0)cont_zn++;
	if(cont_set_auto>0)cont_set_auto--;
	for(i=0;i<2;i++){
		if(cont_fb0_delay[i]>0)cont_fb0_delay[i]--;
		if(cont_fb0_delay[i]<0)cont_fb0_delay[i]++;
		if(cont_fb1_delay[i]>0)cont_fb1_delay[i]--;
		if(cont_fb1_delay[i]<0)cont_fb1_delay[i]++;
	}
	if(cfb_chs>0)cfb_chs--;
	if(cfb_chs<0)cfb_chs++;

	zhifxt_run_num=0;
	for(i=0;i<zhifxt_num;i++){
		j=ids[ids_xh].PointID[2]; if(type_ai!=ids[ids_xh].PointType[2] || j<0 || (j+zhifxt_num-1)>=ai_num){loop[iloop].wCutWarn=102;loop_call[iloop]=0;return;}//排粉机电流                                                       
		pfjdl_his[i][0]=aipoint[j+i].av;
		if(pfjdl_his[i][0]>5.0)zhifxt_run_num++;//制粉系统运行套数
		
		j=ids[ids_xh].PointID[3]; if(type_ai!=ids[ids_xh].PointType[3] || j<0 || (j+zhifxt_num-1)>=ai_num){loop[iloop].wCutWarn=103;loop_call[iloop]=0;return;}//磨煤机电流
        mdl_his[i][0]=aipoint[j+i].av;
		
		j=ids[ids_xh].PointID[4]; if(type_ai!=ids[ids_xh].PointType[4] || j<0 || (j+zhifxt_num-1)>=ai_num){loop[iloop].wCutWarn=104;loop_call[iloop]=0;return;}//排粉机风门                                                       
	    pfjfm_his[i][0]=aipoint[j+i].av;
		
		j=ids[ids_xh].PointID[5]; if(type_ai!=ids[ids_xh].PointType[5] || j<0 || (j+zhifxt_num-1)>=ai_num){loop[iloop].wCutWarn=105;loop_call[iloop]=0;return;}//给煤机转速
	    gmjzs_his[i][0]=aipoint[j+i].av;
		nai_gmjzs[i]=j+i;
		if(aipoint[nai_gmjzs[i]].fCutLow<(0.01*aipoint[nai_gmjzs[i]].fLimitHigh))                         {loop[iloop].wCutWarn=1051;loop_call[iloop]=0;return;}//给煤机转速切换下限设置错
		aa=0.1*(aipoint[nai_gmjzs[i]].fLimitHigh-aipoint[nai_gmjzs[i]].fLimitLow);
		if((aipoint[nai_gmjzs[i]].fRunLow-aipoint[nai_gmjzs[i]].fCutLow)<aa)                              {loop[iloop].wCutWarn=1052;loop_call[iloop]=0;return;}//给煤机转速运行下限设置错
		
		j=ids[ids_xh].PointID[6]; if(type_ai!=ids[ids_xh].PointType[6] || j<0 || (j+zhifxt_num-1)>=ai_num){loop[iloop].wCutWarn=106;loop_call[iloop]=0;return;}//制粉系统启停
		nai_zfxtqt[i]=j+i;
		
		j=ids[ids_xh].PointID[7]; if(type_ai!=ids[ids_xh].PointType[7] || j<0 || (j+zhifxt_num-1)>=ai_num){loop[iloop].wCutWarn=107;loop_call[iloop]=0;return;}//给煤机断煤
		nai_gmjdm[i]=j+i;
	}

	if(zhifxt_num<1){//CFB或风扇磨直吹锅炉，最多4台给煤机，设置4个断煤DI点
		j=ids[ids_xh].PointID[6]; if(type_ai!=ids[ids_xh].PointType[6] || j<0 || (j+4)>=ai_num){loop[iloop].wCutWarn=107;loop_call[iloop]=0;return;}//给煤机断煤
		for(i=0;i<4;i++)nai_gmjdm[i]=j+i;
	}
	
	//制粉系统启停过程计算
	for(i=0;i<zhifxt_num;i++){
		//启制粉过程判别：启排粉机、启磨前倒风。送风、引风、二次风、减温暂态前馈，脱硝脉冲加氨
		if(0==zhifxt_qti[i]){
			if(zhifxt_type>0  && mdl_his[i][0]<5.0 && pfjdl_his[i][2]<5.0 && pfjdl_his[i][0]>5.0)zhifxt_qti[i]=zhfxt_qt_time;//热风送粉，启排粉机
			if(0==zhifxt_type && mdl_his[i][0]<5.0 && (pfjfm_his[i][0]-pfjfm_his[i][10])>1.5)    zhifxt_qti[i]=zhfxt_qt_time;//乏气送粉，温风倒乏气
		}
		if(zhifxt_qti[i]>0 && gmjzs_his[i][0]>aipoint[nai_gmjzs[i]].fRunLow && mdl_his[i][0]>5 && pfjdl_his[i][0]>5.0)zhifxt_qti[i]=0;//启给煤机，制粉系统启动过程结束
		if(zhifxt_qti[i]>0 && gmjzs_his[i][0]<aipoint[nai_gmjzs[i]].fCutLow && mdl_his[i][0]<5 && pfjdl_his[i][0]<5.0)zhifxt_qti[i]=0;//停排粉机，制粉系统启动过程结束

		//停制粉过程判断：排粉机在运行，停给煤机，引风暂态，脱硝脉冲加氨；停磨后倒风、停排粉机，送风、引风、二次风、减温水暂态前馈。
		if(pfjdl_his[i][0]>5.0){
			//停给煤机（10分钟内，给煤转速从运行下限以上降至切换下限以下），脱硝加氨，引风进入暂态
		    aa=0.0;
			for(j=1;j<o2_his_time;j++)aa=max(aa,gmjzs_his[i][j]);//10分钟内给煤转速最大值
			if(aa>aipoint[nai_gmjzs[i]].fRunLow && gmjzs_his[i][0]<aipoint[nai_gmjzs[i]].fCutLow && zhifxt_qti[i]>=0){
				zhifxt_qti[i]=-zhfxt_qt_time;
				cont_zt=(short)max(0,xz[xz_xh].xz[2]);
			}
			
			//停磨后倒风：送风、引风、二次风、减温暂态前馈
			if(mdl_his[i][0]>5.0 && zhifxt_qti[i]<0) for(j=0;j<o2_his_time;j++)pfjfm_his[i][j]=pfjfm_his[i][0];//停磨前不可以倒风
		    aa=0.0;
            for(j=0;j<60;j++)aa=max(aa,pfjfm_his[i][j]);//1分钟内排入口门开度最大值
		    if(mdl_his[i][0]<5.0 && (aa-pfjfm_his[i][0])>1.5 && zhifxt_qti[i]<0)zhifxt_qti[i]=(short)max(-zhfxt_stop_time,zhifxt_qti[i]);
		}
		if(pfjdl_his[i][2]>5.0 && pfjdl_his[i][0]<5.0)zhifxt_qti[i]=-60;//停排粉机，送引风暂态，关减温门
		if(0==zhifxt_type && zhifxt_qti[i]<0 && gmjzs_his[i][0]<aipoint[nai_gmjzs[i]].fCutLow && mdl_his[i][0]<5 && pfjfm_his[i][0]<5.0)zhifxt_qti[i]=0;//乏气倒风后，制粉系统停止过程结束
		
		if(zhifxt_qti[i]!=0)gmj_dmi[i]=-1800;//启磨期间（30分钟以内）取消断煤计算

		//停制粉后，复位给煤机断煤标志gmj_dmi[i]
		if(zhifxt_type>0  && pfjdl_his[i][0]<5.0)                     gmj_dmi[i]=(short)max(-180,gmj_dmi[i]);//热风送粉，停排后
		if(0==zhifxt_type && mdl_his[i][0]<5.0 && pfjfm_his[i][0]<4.0)gmj_dmi[i]=(short)max(-180,gmj_dmi[i]);//乏气送粉，乏倒温后
	}

	
    //计算内环输出补偿：1—送风AO，2—二次风AO
	fb[0]=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb0[i];
		if(j>=0 && j<ai_num){
			if(ifb0_1[i]!=j || ifb0_ret_1[i]!=aipoint[j].nRet || con_sf2_call_1!=con_sf2_call || con_sf_call_1!=con_sf_call)cont_fb0_delay[i]=10;
			aa=aipoint[j].av-fb0_1[i];
			if(fabs(aa)<20.0 && 0==aipoint[j].nRet && 0==cont_fb0_delay[i] && 0==stop_sf_fbto_yf)fb[0]=fb[0]+aa*looppara[iloop].fb0[i];
			fb0_1[i]=aipoint[j].av;
			ifb0_ret_1[i]=aipoint[j].nRet;
		}
		else{
			fb0_1[i]=0.0;
			ifb0_ret_1[i]=0;
		}
		ifb0_1[i]=j;
	}
	con_sf2_call_1=con_sf2_call;
	con_sf_call_1=con_sf_call;

	//计算外环输出补偿：nb1[0-1]：#1、#2排入口门开度AO；
    fb[1]=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb1[i];
	    if(j>=0 && j<ai_num){
			if(ifb1_1[i]!=j || ifb1_ret_1[i]!=aipoint[j].nRet)cont_fb1_delay[i]=10;
			aa=0.0;
			cc=aipoint[j].av;
			dd=0.5;
			if(zhifxt_num>0){
				if(zhifxt_type>0){//钢球磨煤粉炉，热风送粉，启(停)磨时前馈补偿修正
					if(     aipoint[j].av>90.0)cc=72; 
				    else if(aipoint[j].av>80.0)cc=68+0.4*(aipoint[j].av-80); 
				    else if(aipoint[j].av>70.0)cc=63+0.5*(aipoint[j].av-70); 
				    else if(aipoint[j].av>60.0)cc=57+0.6*(aipoint[j].av-60); 
				    else if(aipoint[j].av>50.0)cc=50+0.7*(aipoint[j].av-50); 
				    else                       cc=aipoint[j].av;
					bb=looppara[iloop].fb1[i];
					
					//排入口门初始开度死区内，取消前馈
					cc=max(cc,aipoint[j].fCutLow);
                    fb1_1[i]=max(fb1_1[i],aipoint[j].fCutLow);
				
					if(pfjdl_his[i][0]>5.0)aa=cc-fb1_1[i];//排粉机运行，前馈补偿有效
			        else                   aa=0.0;        //排粉机停止，取消前馈补偿
			        if(0==zhifxt_qti[i] || zhifxt_qti[i]<-zhfxt_stop_time)aa=0.0;  //非启（停）磨倒风期间，前馈补偿取消
					if(pfjdl_his[i][1]>5.0 && pfjdl_his[i][0]<5.0){aa=-cc;dd=1.0;} //排粉机跳闸，全补偿，2019-04-09，公司
				}
			}
			else{
			    aa=cc-fb1_1[i];
				bb=looppara[iloop].fb1[i];
			}
		    if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*dd && 0==aipoint[j].nRet && 0==cont_fb1_delay[i])fb[1]=fb[1]+aa*bb;
		    fb1_1[i]=cc;
			ifb1_ret_1[i]=aipoint[j].nRet;
		}
		else{
			fb1_1[i]=0.0;
			ifb1_ret_1[i]=0;
		}
		ifb1_1[i]=j;
	}
	

	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化，2017-03-28
		for(i=0;i<2;i++){
			if(getfirstcall_con()>=3){
				for(j=o2_his_time-1;j>0;j--){
					pfjdl_his[i][j]=0.0;
		            pfjfm_his[i][j]=0.0;
		            gmjzs_his[i][j]=0.0;
			    }
			}
		}
		for(i=0;i<zhifxt_num;i++){
			for(j=0;j<o2_his_time;j++){
                pfjdl_his[i][j]=pfjdl_his[i][0];
	            pfjfm_his[i][j]=pfjfm_his[i][0];
	            gmjzs_his[i][j]=gmjzs_his[i][0];
			}
			zhifxt_qti[i]=0;
			gmj_dmi[i]=0;
		}
		
		for(i=0;i<o2_his_time;i++){y0_his[i]=aipoint[ny].av; y0_aver_his[i]=aipoint[ny].av;}
	    e_1=SP[nsp]-aipoint[ny].av;
		
		for(i=0;i<4;i++){
			cont_zxq_ks[i]=0;
			fw_erro_cont[i]=0;
		    zxq_his[i][0]=0.0;
			if(nao_tmp[i]>=0){
			    zxq->fdao[nao_tmp[i]]=0.0;
		        zxq_his[i][0]=zxq->fdao[nao_tmp[i]];
			}
			for(j=0;j<fw_his_time;j++){
				fw_tmp_his[i][j]=fw_tmp_his[i][0];
			    zxq_his[i][j]=zxq_his[i][0];
			    ao_tmp_his[i][j]=ao_tmp_his[i][0];
			}
		}
        
		y0_erro_cont=0;

		for(i=0;i<fw_his_time;i++){
			ao_his[i]=ao_his[0];
	        ao_aver_his[i]=ao_aver_his[0];
		}

		ud_1=0.0;
		cont=yf_fz_time;
	    cont_zt=0;
        cont_zt_1=0;
		zhifxt_run_num_1=zhifxt_run_num;
		sp_1=SP[nsp];
		aipoint[AI_fyaver].av=aipoint[ny].av;
		cont_zn=0;
		yf_top_flag=0;
		Ps_state=0;
		cont_set_auto=5;
		zd_num_1=zd_num;
		sfdl_gz_1=sfdl_gz;
		for(i=0;i<2;i++){
			cont_fb0_delay[i]=5;
			cont_fb1_delay[i]=5;
			fjdl_gz_1[i]=fjdl_gz[i];
			dl_erro_cont[i]=0;
			for(j=0;j<10;j++)fjdl_his[i][j]=fjdl_his[i][0];
		}
		cfb_chs=0;
		cfb_chs_1=cfb_chs;
	    du_1=0;
    	con_yf_call=2;
		for(j=0;j<100;j++)fb_his[j]=fb[0]+fb[1];
		for(i=0;i<10;i++)cont_y_h[i]=0;
		return;
	}
	
	//CFB(Circulating Fluidized Bed)循环流化床炉：炉膛尾部烟道吹灰清扫，停止调节
	j=ids[ids_xh].PointID[13];
	if(type_di==ids[ids_xh].PointType[13] && j>=0 && j<di_num){
		if(1==dipoint[j].dv)cfb_chs=(short)xz[xz_xh].xz[13];
	}
	
	//计算ao运行上、下限
	for(i=0;i<4;i++){
		if(nfw_tmp[i]>=0){
			aa=1.5*ao_lc_tmp[i];
			ai_run_h[nfw_tmp[i]]=min(ai_run_h[nfw_tmp[i]],(aipoint[nfw_tmp[i]].fLimitHigh-aa));
		    ai_run_l[nfw_tmp[i]]=max(ai_run_l[nfw_tmp[i]],(aipoint[nfw_tmp[i]].fLimitLow +aa));
		}
	}

	e=SP[nsp]-aipoint[ny].av;
	
	//计算AO时间平均值
	aa=0.0;j=(short)min(fw_cycle,fw_his_time);
	for(i=0;i<j;i++)aa=aa+ao_his[i];
	ao_aver_his[0]=aa/(float)j;

	//阀门震荡幅度
	j=(short)min(10*fw_cycle,fw_his_time);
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
	k=5;
	if(fw_hgh_cs>=k && fw_low_cs>=k && cont_zt>0 && 0==cont_zn)cont_zn=3*fw_cycle;

 
	//计算回路手自动
	if(zd_num>zd_num_1)cont_set_auto=5;
	zd_num=0;
	for(i=0;i<4;i++){//程控切手动
		if(auto_flag==sd_tmp[i]){
			if(0==con_sf_call){//送风回路不调用，联锁引风AO切手动。
				sd_tmp[i]=manu_flag;
    			loop[iloop].wCutWarn=50;
			}
			if(AOTYPE_PULSE==aopoint[nao_tmp[i]].wType)zxq->zxqdd[nao_tmp[i]]=1;
			if(fw_erro_cont[i]>10){//阀位信号AI通信连续10次返回值≠0
				sd_tmp[i]=manu_flag;
			    loop[iloop].wCutWarn=20;
			}
			else if(0==cont_set_auto && fabs(fw_tmp_his[i][2]-fw_tmp_his[i][0])>(ao_lc_tmp[i]*looppara[iloop].fDifferFw)){//阀位跳变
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
			
			//脉冲控制执行器卡塞:发出脉冲后，阀位在30秒内不动
			cont_zxq_ks[i]=0;
			j=(short)min(30,fw_his_time);
			if(zxq_his[i][j]>aopoint[nao_tmp[i]]. wStartTime && fabs(zxq_his[i][j-1])<aopoint[nao_tmp[i]]. wStartTime){//发出开脉冲
				for(k=0;k<j;k++){
					if(zxq_his[i][k]>-0.0001 && (fw_tmp_his[i][k]-fw_tmp_his[i][j])< 0.5)cont_zxq_ks[i]++;
				    else                                                                 cont_zxq_ks[i]=0;
				}
			}
			else if(zxq_his[i][j]<-aopoint[nao_tmp[i]]. wStartTime && fabs(zxq_his[i][j-1])<aopoint[nao_tmp[i]]. wStartTime){//发出关脉冲
				for(k=0;k<j;k++){
					if(zxq_his[i][k]< 0.0001 && (fw_tmp_his[i][k]-fw_tmp_his[i][j])>-0.5)cont_zxq_ks[i]++;
				    else                                                                 cont_zxq_ks[i]=0;
				}
			}
			if(cont_zxq_ks[i]>=(j-2) && zxq->zxqdd[nao_tmp[i]]){//执行器点动，阀门卡塞
				sd_tmp[i]=manu_flag;
                cont_zxq_ks[i]=0;
			    loop[iloop].wCutWarn=25;
			}
			
			if((ai_run_h[nfw_tmp[i]]-ai_run_l[nfw_tmp[i]])<(5.0*ao_lc_tmp[i])){//阀位运行上限设置错误
				sd_tmp[i]=manu_flag;
			    loop[iloop].wCutWarn=29;
			}

			if((y0_erro_cont>4 || -56==aipoint[ny].nRet) && 0==cfb_chs){//内环信号AI故障
				sd_tmp[i]=manu_flag;
				loop[iloop].wCutWarn=30;
				if(0==cont_set_auto)aopoint[nao_tmp[i]].av=ao_tmp_his[i][5];//2019-8-27
			}
			if(fabs(SP[nsp]-aipoint[ny].av)>looppara[iloop].fDifferInner && 0==cfb_chs){//偏差e越限
				sd_tmp[i]=manu_flag;
				loop[iloop].wCutWarn=31;
			}
			if(0==fsss_1 && 1==fsss){//灭火保护动作，切手动
				sd_tmp[i]=manu_flag;
				loop[iloop].wCutWarn=200;
			}
		}
        if(auto_flag==sd_tmp[i])zd_num++;
	}
    if(zd_num)yf_loop_auto=auto_flag;
	else      yf_loop_auto=manu_flag;

	if(auto_flag==yf_loop_auto){
		SP[nsp]=max(SP[nsp],sp_1-xz[xz_xh].xz[6]);
	    SP[nsp]=min(SP[nsp],sp_1+xz[xz_xh].xz[6]);
	}
	
	//计算引风到限标志
	k=0;yf_top_flag=0;
	for(i=0;i<2;i++){
		for(j=0;j<2;j++){
			l=i+2*j;
		    ao_top_tmp[l]=0;
			if(auto_flag==sd_tmp[l]){
				k++;
				if(     aopoint[nao_tmp[l]].av>(ai_run_h[nfw_tmp[l]]-ao_top_sc[l]) ||  1==fjdl_over[i]){ao_top_tmp[l]= 1;yf_top_flag++;}
				else if(aopoint[nao_tmp[l]].av<(ai_run_l[nfw_tmp[l]]+ao_top_sc[l]) || -1==fjdl_over[i]){ao_top_tmp[l]=-1;yf_top_flag--;}
			}
		}
	}
	if(     yf_top_flag== k && zd_num>0)yf_top_flag= 1;
	else if(yf_top_flag==-k && zd_num>0)yf_top_flag=-1;
	else                                yf_top_flag= 0;

	//计算控制器：ao[0-1]自动优先，采用控制器0；ao[2-3]次之，采用控制器1。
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
	if(1==controler){for(i=0;i<2;i++)fb[i]=fb[i]*xz[xz_xh].xz[17];} //ao[2-3]自动，修正前馈补偿

    //计算300秒内前馈补偿的变化
	aa=-10000.0;bb=10000.0;cc=0.0;
	for(j=0;j<60;j++){
		aa=max(aa,fb_his[j]);
		bb=min(bb,fb_his[j]);
		cc=cc+fb_his[j];
	}
	det_fb_max=max((aa-bb),fabs(cc));

	//计算AO反馈补偿——用于AO调节严重非线性情况，如液偶、风机过大等导致的AO调节时负压波动过大等问题，2018-08-29，吉化
	for(i=0;i<4;i++){
		if(auto_flag==sd_tmp[i]){
			j=aipoint[nfw_tmp[i]].nSPPacketOffset;
			if(j>=0 && j<sp_num){
				SP[j]=min(0.0,SP[j]);
				aa=-10000.0; bb=10000.0;
				for(k=0;k<30;k++){
					aa=max(aa,ao_tmp_his[i][k]);
					bb=min(bb,ao_tmp_his[i][k]);
				}
				if(0==i || 2==i)k=0;
				else            k=1;
				cc=fjdl_his[k][0]-fjdl_his[k][1];
				xx1[i]=aa-bb; //30秒内ao变化量
				bb=fabs(0.5*fzloop[fz_tmp[controler]].fz[0][3]*fzloop[fz_tmp[controler]].fzst[9]);
				xx2[i]=cc*(fw_tmp_his[i][0]-fw_tmp_his[i][30]);//ao、电流变化方向
                aa=ao_tmp_his[i][0]+SP[j]*cc;
				if(xx1[i]>bb && xx2[i]>0.000001 && 0==fjdl_gz[k] && ao_tmp_his[i][0]<xz[xz_xh].xz[24+i] && aa<xz[xz_xh].xz[24+i])fb_fwfk[i]=SP[j]*cc;
			}
		}
	    if(zhifxt_qt!=0)fb_fwfk[i]=0.0;//制粉启停过程中，取消AO反馈补偿，提高响应速度，2019-04-01，安庆
	    if(0==cont && 0==cont_zt && det_fb_max<0.5)fb_fwfk[i]=0.0;//非fuzzy控制的稳态过程，取消AO反馈补偿，防止振荡
	}
	
	j=(short)max(xz[xz_xh].xz[12],1);j=(short)min(j,o2_his_time-1);
	yf_fz_time=(short)max(fzloop[fz_tmp[controler]].fzst[8],j);//负压FUZZY控制周期限制 〉平均时间
	if(cfb_chs>0)yf_fz_time=(short)max(yf_fz_time,xz[xz_xh].xz[13]);//CFB锅炉吹扫，控制时间>吹扫周期

	//自动模拟实验，AO到限，改变SP值，重复运行
	aa=(fzloop[fz_tmp[controler]].fzst[0]+fzloop[fz_tmp[controler]].fzst[1])/2.0;
	aa=min(aa,0.5*looppara[iloop].fDifferInner);
	if(auto_test>=1 &&  1==yf_top_flag){SP[nsp]=aipoint[ny].av+aa;e= aa;e_1= aa;}
	if(auto_test>=1 && -1==yf_top_flag){SP[nsp]=aipoint[ny].av-aa;e=-aa;e_1=-aa;}

	//计算炉膛压力状态，送con_sf.c、con_gf.c
	aa=fzloop[fz_tmp[controler]].fzst[4]+0.5*(fzloop[fz_tmp[controler]].fzst[4]-fzloop[fz_tmp[controler]].fzst[3]);
	bb=fzloop[fz_tmp[controler]].fzst[4]+fzloop[fz_tmp[controler]].fzst[3];
	cc=2*fzloop[fz_tmp[controler]].fzst[4];
	dd=xz[xz_xh].xz[14]/2.0;//稳态时负压波动范围，用以消除旋转式空预器引起的负压波动
	if(     e<-(aa+dd))                               Ps_state= 6;//特高
	else if(e<-(fzloop[fz_tmp[controler]].fzst[4]+dd))Ps_state= 5;//特高
	else if(e<-(fzloop[fz_tmp[controler]].fzst[3]+dd))Ps_state= 4;//高高
	else if(e<-(fzloop[fz_tmp[controler]].fzst[2]+dd))Ps_state= 3;//高高
	else if(e<-(fzloop[fz_tmp[controler]].fzst[1]+dd))Ps_state= 2;//高高
	else if(e<-(fzloop[fz_tmp[controler]].fzst[0]+dd))Ps_state= 1;//较高
	else if(e< (fzloop[fz_tmp[controler]].fzst[1]+dd))Ps_state= 0;//合适
	else if(e< (aa+dd))                               Ps_state=-1;//较低
	else if(e< (bb+dd))                               Ps_state=-2;//低低
	else if(e< (cc+dd))                               Ps_state=-3;//低低
	else                                              Ps_state=-4;//特低


	//计算炉膛负压平均值
	j=(short)max(xz[xz_xh].xz[12],1);
	if(cfb_chs>0)j=(short)max(j,xz[xz_xh].xz[13]);//CFB锅炉吹扫，平均值时间>吹扫周期
	j=(short)min(j,(o2_his_time-1));
	aa=0.0;
	for(i=0;i<j;i++)aa=aa+y0_his[i];
	aipoint[AI_fyaver].av=aa/(float)j;


	//钢球磨煤粉锅炉给煤机断煤：排粉机入口门、给煤机转速不调节（给煤机运行）情况下，排粉机电流突然增大。
	for(i=0;i<zhifxt_num;i++){
		if(mdl_his[i][0]<5.0) for(j=0;j<o2_his_time;j++)gmjzs_his[i][j]=0.0;//磨煤机不运行，给煤机不转
	
		k=(short)min(180,o2_his_time);
		aa=-100000.0; bb=100000.0; det_pfjfm[i]=0.0;
		for(j=0;j<k;j++){aa=max(aa,pfjfm_his[i][j]);bb=min(bb,pfjfm_his[i][j]);}
		det_pfjfm[i]=aa-bb;
		
		aa=-100000.0;bb=100000.0;det_gmjzs[i]=0.0;
		for(j=0;j<k;j++){aa=max(aa,gmjzs_his[i][j]);bb=min(bb,gmjzs_his[i][j]);}
		det_gmjzs[i]=aa-bb;

		k=30; aa=-100000.0; bb=100000.0; cc=0.0;
		for(j=0;j<k;j++){
			if(aa<pfjdl_his[i][j]){aa=pfjdl_his[i][j];m=j;}//取最大
			if(bb>pfjdl_his[i][j]){bb=pfjdl_his[i][j];l=j;}//取最小
			cc=cc+pfjdl_his[i][j];
		}
		det_pfjdl[i]=aa-bb;
		cc=cc/(float)k;//排粉机电流平均值
		for(j=0;j<o2_his_time;j++) if(pfjdl_his[i][j]<5.0)cc=-1000.0;//启磨期间平均值置负，躲开“断煤”判断
		aa=0.1*(aipoint[nai_gmjzs[i]].fLimitHigh-aipoint[nai_gmjzs[i]].fLimitLow);//给煤量程
		if(det_pfjdl[i]>xz[xz_xh].xz[8] && l>m && cc>pfjdl_his[i][dq_his_time-2]  && //排电流升高
		   det_pfjfm[i]<xz[xz_xh].xz[9] && pfjfm_his[i][0]>20                     && //排风门不调、>20
		   det_gmjzs[i]<aa && gmjzs_his[i][0]>aipoint[nai_gmjzs[i]].fRunLow       && //给煤机不调、>运行下限
		   0==gmj_dmi[i])gmj_dmi[i]=(short)max(0,xz[xz_xh].xz[7]);          
	}


    //暂态过程计算:压力长时间较高、高高、排粉机电流变化大（断煤）、制粉系统启停
	//记录炉膛压力高状态持续时间cont_y_h[i]
	for(i=0;i<10;i++){
		if(Ps_state>=0){
			if(i==Ps_state)cont_y_h[i]++;
		    else           cont_y_h[i]=0;
		}
		else               cont_y_h[i]=0;
		if(cont_y_h[i]>10000)cont_y_h[i]=10000;
		if(cont_y_h[i]<0)    cont_y_h[i]=0;
	}
	cont_y_h[8]=0;            //炉膛压力高累计计时
	for(i=0;i<10;i++)cont_y_h[8]=cont_y_h[8]+i*cont_y_h[i];
	cont_y_h[9]=0;          //压力高标志
	aa=y0_his[0]-y0_his[10];//负压变化
	if(Ps_state>0){
		if(    cont_y_h[8]>(5*yf_fz_time)                                         
		    || (Ps_state>=1                 && aa>(2.0*fzloop[fz_tmp[0]].fzst[7]))      
		    || (Ps_state>=2                 && aa>(1.5*fzloop[fz_tmp[0]].fzst[7]))      
		    || (Ps_state>=3                 && aa>(1.0*fzloop[fz_tmp[0]].fzst[7]))      
		    || (cont_y_h[1]>(4*yf_fz_time)  && aa>fzloop[fz_tmp[0]].fzst[5])      
		    || (cont_y_h[1]>(3*yf_fz_time)  && aa>fzloop[fz_tmp[0]].fzst[6])      
		    || (cont_y_h[1]>(2*yf_fz_time)  && aa>fzloop[fz_tmp[0]].fzst[7])      
		    || (cont_y_h[2]>(2*yf_fz_time)  && aa>fzloop[fz_tmp[0]].fzst[5])      
		    || (cont_y_h[2]>(1*yf_fz_time)  && aa>fzloop[fz_tmp[0]].fzst[6])       
		    || (cont_y_h[3]>(1*yf_fz_time)  && aa> (0.5*fzloop[fz_tmp[0]].fzst[5]))
		    || (cont_y_h[4]>(0.5*yf_fz_time)&& aa> (0.5*fzloop[fz_tmp[0]].fzst[5]))
		    || (cont_y_h[5]>10              && aa>-(0.5*fzloop[fz_tmp[0]].fzst[5]))
		  )cont_y_h[9]=1;
	}

	//排粉机电流变化
	cc=0.0;
	for(i=0;i<zhifxt_num;i++){
		k=30; aa=-10000.0; bb=10000.0;
		for(j=0;j<k;j++){aa=max(aa,pfjdl_his[i][j]);bb=min(bb,pfjdl_his[i][j]);}
		cc=max(cc,(aa-bb));
	}
    if(auto_flag==yf_loop_auto){//压力高、压力低低、排粉机电流变化大，制粉系统启停过程，引风进入暂态   
		if((cont_y_h[9]>0 && yf_top_flag<1) || (Ps_state<=-2 && yf_top_flag>-1) || cc>xz[xz_xh].xz[8] || zhifxt_qt!=0)cont_zt=(short)max(0,xz[xz_xh].xz[2]);                                
	}

	if(0==cfb_chs_1 && cfb_chs>0)cont_zt=(short)max(0,xz[xz_xh].xz[2]);//CFB锅炉启动吹灰器反吹，引风进入暂态

	k=(short)min(30,(o2_his_time-1));
    aa=-100000.0;bb=100000.0;
	for(i=0;i<k;i++){
		aa=max(aa,y0_his[i]);
		bb=min(bb,y0_his[i]);
	}
	de[0]=aa-bb;
	de[1]=-(y0_aver_his[0]-y0_aver_his[30]);
	
	if(de[0]>xz[xz_xh].xz[1] && 0==cfb_chs)cont_zt=(short)max(0,xz[xz_xh].xz[2]);//负压变化率过大，引风进入暂态，20150320川维

	//液偶暂态控制——风机跳闸、制粉启停、负荷外扰、炉膛压力过高过低
	if(fjdl_gz[0]>fjdl_gz_1[0] || fjdl_gz[1]>fjdl_gz_1[1] || sfdl_gz>sfdl_gz_1){//引送风机跳闸，液偶快速控制
		cont_zt=(short)max(0,xz[xz_xh].xz[2]);
	}

	if(fabs(SP[nsp]-sp_1)>0.1 && fabs(du_1)<0.1)cont=1;//负压给定值变化，立即调节

	if(cont_zt){//暂态
		if(!cont_zt_1){//首次进入暂态，立即调节
			if(cont<(yf_fz_time/5)){aa=max(xz[xz_xh].xz[3],0.0);aa=min(aa,1.0);}//fuzzy调整结束，进入暂态设初值
			else                    aa=1.0;
			cont=0;
		    e_1=aa*e_1;
		}
//		for(i=0;i<4;i++)fb_fwfk[i]=0.0;
	}
	else{//稳态
		e_1=e;
		e=SP[nsp]-aipoint[AI_fyaver].av;
		cont_zn=0;
	    
		if(e<-fzloop[fz_tmp[controler]].fzst[0])    Ps_state=(short)max( 1.0,Ps_state);//较高
	    else if(e<fzloop[fz_tmp[controler]].fzst[0])Ps_state=0;                        //合适
	    else                                        Ps_state=(short)min(-1.0,Ps_state);//较低
	}

	if(yf_fh>95.0 && Ps_state>0 && fb[0]<0.0 && fb[0]>-5.0)fb[0]=0.0;//引风不够降负荷（给粉回路），送风补偿取消
	if(cont_zn>0)zn_xs=0.3;
	else         zn_xs=1.0;

	if(pid_test>0){fb[0]=0.0;fb[1]=0.0;cont_zt=fw_cycle;cont_zn=-10*fw_cycle;}


	//控制循环体
	if(auto_flag==yf_loop_auto){//回路为自动状态
		du=0.0;
		if(0==cont){
			if(cont_zt){  //暂态过程，采用快速PID控制
				cont=(short)max(1,pidloop[pid_tmp[controler]].pid[4]);
			    du=pid(zn_xs*pidloop[pid_tmp[controler]].pid[0],pidloop[pid_tmp[controler]].pid[1],pidloop[pid_tmp[controler]].pid[2],
					         pidloop[pid_tmp[controler]].pid[3],pidloop[pid_tmp[controler]].pid[4],pidloop[pid_tmp[controler]].pid[5],
			                 pidloop[pid_tmp[controler]].pid[6],pidloop[pid_tmp[controler]].pid[7],pidloop[pid_tmp[controler]].pid[8],&e, &e_1, &ud_1);
			}
			else{         //稳态过程，采用模糊控制
			    du=fuzzy(fz_tmp[controler], e, de[1]);
				if(du>0.000001){
					cont=yf_fz_time;
					if(1==yf_top_flag)cont=1;
				}
				if(du<-0.000001){
					cont=yf_fz_time;
					if(-1==yf_top_flag)cont=1;
				}
			}
		}
		du=du+fb[0]+fb[1];

		//排粉机启（停）时追加调节
	    if(zhifxt_run_num>zhifxt_run_num_1)du=du+max(0.0,xz[xz_xh].xz[11]);//启排粉机，开引风门，防止打正压
	}
	else{ //手动控制状态
		du=0.0;
		ud_1=0.0;
		cont=0;
		cont_zn=0;
		cont_zt=0;
		for(i=0;i<2;i++){gmj_dmi[i]=0;zhifxt_qti[i]=0;}
		cfb_chs=0;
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
			if(fabs(du)>3.0 && fabs(aa-det_fmkd)<1.5){alfa[0]=0.5;alfa[1]=0.5;}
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
		if(du>0.0){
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
		if(ao_top[i]>0 && du>0.0)alfa[i]=0.0;
		if(ao_top[i]<0 && du<0.0)alfa[i]=0.0;
	}

	//计算控制输出增量
	for(i=0;i<nao_num;i++){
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

			aopoint[nao[i]].av=aopoint[nao[i]].av+aa*ao_lc[i]+fb_fwfk[i+2*controler];
	     	if(zxq->zxqdd[nao[i]])zxq->fdao[nao[i]]=zxq->fdao[nao[i]]+aa*ao_lc[i];
		}
	}
	
	//AO运行保护：限幅、卡塞、算错
	for(i=0;i<4;i++){
		//AO限幅
		if(auto_flag==sd_tmp[i] && 0==first_call_con_1){
			if(zxq->zxqdd[nao_tmp[i]]){
				if(aipoint[nfw_tmp[i]].av<ai_run_l[nfw_tmp[i]] && zxq->fdao[nao_tmp[i]]<0.0)zxq->fdao[nao_tmp[i]]=0.0;
				if(aipoint[nfw_tmp[i]].av>ai_run_h[nfw_tmp[i]] && zxq->fdao[nao_tmp[i]]>0.0)zxq->fdao[nao_tmp[i]]=0.0;
			    if(aipoint[nfw_tmp[i]].av<(ai_run_l[nfw_tmp[i]]-ao_top_sc[i]))              zxq->fdao[nao_tmp[i]]=zxq->fdao[nao_tmp[i]]+0.050;
				if(aipoint[nfw_tmp[i]].av>(ai_run_h[nfw_tmp[i]]+ao_top_sc[i]))              zxq->fdao[nao_tmp[i]]=zxq->fdao[nao_tmp[i]]-0.050;
			}
		    else{
				aopoint[nao_tmp[i]].av=max(ai_run_l[nfw_tmp[i]],aopoint[nao_tmp[i]].av);
		        aopoint[nao_tmp[i]].av=min(ai_run_h[nfw_tmp[i]],aopoint[nao_tmp[i]].av);
			}
		}
		
		//AO卡塞、算错
		cont_ao_ks[i]=0;
		if(auto_flag==sd_tmp[i] && 0==first_call_con_1){
			//阀门卡塞计时:60秒内AO-FW的偏差单向超过死区，但阀位一直保持不动
	    	k=(short)min(61.0,fw_his_time)-1;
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
		
		//手动跟踪
		if(manu_flag==sd_tmp[i])cont_zxq_ks[i]=0;
		if(nao_tmp[i]>=0)zxq_his[i][0]=zxq->fdao[nao_tmp[i]];
		else     		zxq_his[i][0]=0.0;
	    
		if(nma_tmp[i]>=0)MA[nma_tmp[i]]=sd_tmp[i];
	}
	
	MOD[modxh]=AO_mod;
        
	//风负荷率计算：取最小者
	yf_fh=100.0;
	for(i=0;i<2;i++){
		for(j=0;j<2;j++){
			k=i+2*j;
			if(nao_tmp[k]>=0){
				if(0==fjdl_over[i])yf_fh=min(yf_fh,100.0*aopoint[nao_tmp[k]].av/max(0.1,aipoint[nfw_tmp[k]].fLimitHigh));
			}
		}
	}

	
	j=ids[ids_xh].PointID[14];//引风负荷率送opu显示
	if(type_ai==ids[ids_xh].PointType[14] && j>=0 && j<ai_num){aipoint[j].av=yf_fh;	aipoint[j].nRet=0;}

	
	//煤粉炉的磨煤机断煤：给煤机断煤计算AI点，送磨给煤和脱硝回路，指令给煤机控制转速不调节、脱硝控制增加氨流量
	for(i=0;i<zhifxt_num;i++){
		aipoint[nai_zfxtqt[i]].av=zhifxt_qti[i]; aipoint[nai_zfxtqt[i]].nRet=0;
		aipoint[nai_gmjdm[i]].av=gmj_dmi[i];     aipoint[nai_gmjdm[i]].nRet=0;
	}
	if(zhifxt_num<1){
		for(i=0;i<4;i++){aipoint[nai_gmjdm[i]].av=gmj_dmi[i];aipoint[nai_gmjdm[i]].nRet=0;}
	}

	
    //引风门开度之和的时间均值送point显示
	j=ids[ids_xh].PointID[18];
	if(type_ai==ids[ids_xh].PointType[18] && j>=0 && j<ai_num){aipoint[j].av=ao_his[0];	     aipoint[j].nRet=0;}
	j=ids[ids_xh].PointID[19];
	if(type_ai==ids[ids_xh].PointType[19] && j>=0 && j<ai_num){aipoint[j].av=ao_aver_his[0]; aipoint[j].nRet=0;}
	
	if(loop[iloop].nCutWarnxh==loop_display){ //显示过程变量
		for(i=0;i<2;i++){for(j=0;j<10;j++) ProcessValue[i][j]=0.0;}
		ProcessValue[1][0]=SP[nsp]-aipoint[AI_fyaver].av;
		ProcessValue[1][1]=de[1];
		if(!cont_zt){ProcessValue[1][2]=du;	ProcessValue[0][2]=0.0;}
		else        {ProcessValue[1][2]=0.0;ProcessValue[0][2]=du;}

		if(zxq->zxqdd[nao[0]])ProcessValue[1][3]=zxq->fdao[nao[0]];
		else                  ProcessValue[1][3]=alfa[0];
		if(nao_num>1){
			if(zxq->zxqdd[nao[1]])ProcessValue[0][3]=zxq->fdao[nao[1]];
		    else                  ProcessValue[0][3]=alfa[1];
		}

		ProcessValue[1][4]=aopoint[nao[0]].av;
		ProcessValue[1][5]=cont;
		ProcessValue[1][6]=cont_zn;
		ProcessValue[1][7]=max(det_pfjdl[0],det_pfjdl[1]);
		ProcessValue[1][8]=yf_fh;
		ProcessValue[1][9]=fw_low_cs+fw_hgh_cs;

		ProcessValue[0][0]=SP[nsp]-aipoint[ny].av;
		ProcessValue[0][1]=de[0];
		if(nao_num>1)ProcessValue[0][4]=aopoint[nao[1]].av;
		else         ProcessValue[0][4]=0.0;
		ProcessValue[0][5]=cont_zt;
		ProcessValue[0][6]=zhifxt_qt;
		ProcessValue[0][7]=cfb_chs+gmj_dm;

		ProcessValue[0][8]=det_ao_max;
		ProcessValue[0][9]=fb[0]+fb[1];
		for(i=0;i<4;i++){
			ProcessValue[0][8]=ProcessValue[0][8]+cont_ao_ks[i];
		    ProcessValue[0][9]=ProcessValue[0][9]+fb_fwfk[i];
		}

		if(1==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][9]=cont_zxq_ks[1];
		    ProcessValue[0][9]=cont_zxq_ks[0];
		}
		if(2==(short)xz[xz_xh].xz[29]){
			ProcessValue[0][0]=nao_tmp[0];
			ProcessValue[0][1]=nao_tmp[1];
			ProcessValue[0][2]=nao_tmp[2];
			ProcessValue[0][3]=nao_tmp[3];

			ProcessValue[0][5]=sd_tmp[0];
			ProcessValue[0][6]=sd_tmp[1];
			ProcessValue[0][7]=sd_tmp[2];
			ProcessValue[0][8]=sd_tmp[3];
			ProcessValue[0][9]=yf_top_flag;

			ProcessValue[1][0]=ao_top[0];
			ProcessValue[1][1]=ao_top[1];
			ProcessValue[1][2]=sd[0];
			ProcessValue[1][3]=sd[1];
			ProcessValue[1][5]=ao_top_tmp[0];
			ProcessValue[1][6]=ao_top_tmp[1];
			ProcessValue[1][7]=ao_top_tmp[2];
			ProcessValue[1][8]=ao_top_tmp[3];
			ProcessValue[1][9]=du_1;
		}
		if(3==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][0]=sd_tmp[0];
			ProcessValue[1][1]=sd_tmp[1];
			ProcessValue[1][2]=sd_tmp[2];
			ProcessValue[1][3]=sd_tmp[3];
			ProcessValue[1][4]=0;
			ProcessValue[1][5]=fjdl_gz[0];
			ProcessValue[1][6]=fjdl_gz[1];
			ProcessValue[1][7]=pid_tmp[controler];
			ProcessValue[1][8]=fz_tmp[controler];


		    ProcessValue[0][5]=cont_zt;
		    ProcessValue[0][6]=zhifxt_qt;
		    ProcessValue[0][7]=cont_wr;
			ProcessValue[0][8]=sfdl_gz;
			ProcessValue[0][9]=0;	

		}
		if(4==(short)xz[xz_xh].xz[29]){
			ProcessValue[0][0]=sd_tmp[0];
			ProcessValue[0][1]=sd_tmp[1];
			ProcessValue[0][2]=sd_tmp[2];
			ProcessValue[0][3]=sd_tmp[3];
			ProcessValue[1][0]=ao_top_sc[0];
			ProcessValue[1][1]=ao_top_sc[1];
			ProcessValue[1][2]=ao_top_sc[2];
			ProcessValue[1][3]=ao_top_sc[3];
			ProcessValue[1][5]=fw_tmp_his[0][0];
			ProcessValue[1][6]=fw_tmp_his[1][0];
			ProcessValue[1][7]=fw_tmp_his[2][0];
			ProcessValue[1][8]=fw_tmp_his[3][0];
			ProcessValue[0][5]=fw_tmp_his[0][1];
			ProcessValue[0][6]=fw_tmp_his[1][1];
			ProcessValue[0][7]=fw_tmp_his[2][1];
			ProcessValue[0][8]=fw_tmp_his[3][1];
		}
		if(5==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][7]=zn_xs;
			ProcessValue[0][8]=fzloop[fz_tmp[controler]].fz[4][3];
		}
		if(6==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][8]=zhifxt_qti[1];
			ProcessValue[0][8]=zhifxt_qti[0];
		}
		if(7==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][5]=ifb0_ret_1[0];
			ProcessValue[1][6]=ifb0_ret_1[1];
			ProcessValue[1][7]=ifb1_ret_1[0];
			ProcessValue[1][8]=ifb1_ret_1[1];
			ProcessValue[0][5]=cont_fb0_delay[0];
			ProcessValue[0][6]=cont_fb0_delay[1];
			ProcessValue[0][7]=cont_fb1_delay[0];
			ProcessValue[0][8]=cont_fb1_delay[1];
		}
		if(8==(short)xz[xz_xh].xz[29]){
			ProcessValue[0][0]=ao_lc[0];
			ProcessValue[0][1]=ao_lc[1];
			ProcessValue[0][2]=ao_lc_tmp[0];
			ProcessValue[0][3]=ao_lc_tmp[1];
			ProcessValue[0][4]=ao_lc_tmp[2];
			ProcessValue[0][5]=ao_lc_tmp[3];
			ProcessValue[0][9]=det_fmkd;
		}
		if(9==(short)xz[xz_xh].xz[29]){
			for(j=0;j<10;j++)ProcessValue[1][j]=cont_y_h[j];
		}
		if(10==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=ao_his[3*i];
			    ProcessValue[0][i]=ao_aver_his[3*i];
			}
		}
		if(101==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=ao_his[3*i];
			    ProcessValue[0][i]=ao_his[3*i]-ao_aver_his[3*i];
			}
		}
		if(11==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=y0_aver_his[6*i];
				ProcessValue[0][i]=y0_his[6*i];
			}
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
			j=(short)min(10,fw_his_time);
			for(i=0;i<j;i++){
				ProcessValue[1][i]=zxq_his[1][i];
				ProcessValue[0][i]=zxq_his[0][i];
			}
		}
		if(14==(short)xz[xz_xh].xz[29]){
			for(i=0;i<2;i++){
			    ProcessValue[i][2]=nai_gmjzs[i];
			    ProcessValue[i][3]=nai_zfxtqt[i];
			    ProcessValue[i][4]=nai_gmjdm[i];
			}
		}
		if(141==(short)xz[xz_xh].xz[29]){
			k=(short)(o2_his_time/10);
			for(i=0;i<10;i++){
				ProcessValue[1][i]=pfjdl_his[1][k*i];
				ProcessValue[0][i]=pfjdl_his[0][k*i];
			}
			ProcessValue[1][9]=pfjdl_his[1][o2_his_time-1];
			ProcessValue[0][9]=pfjdl_his[0][o2_his_time-1];
		}

		if(142==(short)xz[xz_xh].xz[29]){
			k=(short)(o2_his_time/10);
			for(i=0;i<10;i++){
				ProcessValue[1][i]=pfjfm_his[1][k*i];
				ProcessValue[0][i]=pfjfm_his[0][k*i];
			}
			ProcessValue[1][9]=pfjfm_his[1][o2_his_time-1];
			ProcessValue[0][9]=pfjfm_his[0][o2_his_time-1];
		}
		if(143==(short)xz[xz_xh].xz[29]){
			k=(short)(o2_his_time/10);
			for(i=0;i<10;i++){
				ProcessValue[1][i]=gmjzs_his[1][k*i];
				ProcessValue[0][i]=gmjzs_his[0][k*i];
			}
			ProcessValue[1][9]=gmjzs_his[1][o2_his_time-1];
			ProcessValue[0][9]=gmjzs_his[0][o2_his_time-1];
		}
		if(144==(short)xz[xz_xh].xz[29]){
			for(i=0;i<2;i++){
				ProcessValue[i][5]=aipoint[nai_gmjdm[i]].av;
				ProcessValue[i][6]=gmj_dmi[i];
				ProcessValue[i][7]=det_pfjdl[i];
				ProcessValue[i][8]=det_pfjfm[i];
				ProcessValue[i][9]=det_gmjzs[i];
			}
		}
		if(16==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=fjdl_his[1][i];
				ProcessValue[0][i]=fjdl_his[0][i];
			}
		}			

		if(20==(short)xz[xz_xh].xz[29]){
			for(i=0;i<2;i++){
				ProcessValue[1][5]=tmp1[1];ProcessValue[1][6]=tmp2[1];
				ProcessValue[0][5]=tmp1[0];ProcessValue[0][6]=tmp2[0];
			}
		}
		if(21==(short)xz[xz_xh].xz[29]){
			for(i=9;i>-1;i--){
				ProcessValue[1][i]=ao_tmp_his[1][i];
				ProcessValue[0][i]=ao_tmp_his[0][i];
			}
		}
		if(22==(short)xz[xz_xh].xz[29]){
			for(i=9;i>-1;i--){
				ProcessValue[1][i]=ao_tmp_his[3][i];
				ProcessValue[0][i]=ao_tmp_his[2][i];
			}
		}
		if(23==(short)xz[xz_xh].xz[29]){
    		for(i=0;i<4;i++)ProcessValue[1][6+i]=cont_ao_ks[i];
	    }
		if(24==(short)xz[xz_xh].xz[29]){
			for(i=0;i<4;i++){
				if(nao_tmp[i]>=0)ProcessValue[1][i]=zxq->zxqdd[nao_tmp[i]];
				ProcessValue[1][6+i]=zxq_his[i][5];
				ProcessValue[0][6+i]=zxq_his[i][0];
			}
	    }
		if(25==(short)xz[xz_xh].xz[29])ProcessValue[0][7]=pid_test;
		if(27==(short)xz[xz_xh].xz[29]){
			for(i=0;i<4;i++){
				ProcessValue[1][i+6]=xx1[i];
				ProcessValue[0][i+6]=fb_fwfk[i];
			}
		}
		if(28==(short)xz[xz_xh].xz[29]){
			for(i=0;i<4;i++){
				ProcessValue[1][i+6]=xx1[i];
				ProcessValue[0][i+6]=xx2[i];
			}
		}
		if(29==(short)xz[xz_xh].xz[29]){
			ProcessValue[0][2]=alfa0[1];
			ProcessValue[1][2]=alfa0[0];
		}
		if(30==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=fb_his[3*i+30];
			    ProcessValue[0][i]=fb_his[3*i];
			}
			ProcessValue[1][8]=fb_his[59];
			ProcessValue[1][9]=det_fb_max;
		}
	}
	
	sp_1=SP[nsp];
	cont_zt_1=cont_zt;
	zhifxt_run_num_1=zhifxt_run_num;
	zd_num_1=zd_num;
	sfdl_gz_1=sfdl_gz;
	for(i=0;i<2;i++){
		fjdl_gz_1[i]=fjdl_gz[i];
		for(j=9;j>0;j--)fjdl_his[i][j]=fjdl_his[i][j-1];
	}
	cfb_chs_1=cfb_chs;
	du_1=du;

	//存储历史数据
	for(j=fw_his_time-1;j>0;j--){
		ao_his[j]=ao_his[j-1];
	    ao_aver_his[j]=ao_aver_his[j-1];
		for(i=0;i<4;i++){
			zxq_his[i][j]=zxq_his[i][j-1];
			fw_tmp_his[i][j]=fw_tmp_his[i][j-1];
			ao_tmp_his[i][j]=ao_tmp_his[i][j-1];
		}
	}
	for(i=0;i<zhifxt_num;i++){
		for(j=o2_his_time-1;j>0;j--){
	        pfjdl_his[i][j]=pfjdl_his[i][j-1];
		    pfjfm_his[i][j]=pfjfm_his[i][j-1];
		    gmjzs_his[i][j]=gmjzs_his[i][j-1];
		}
	}
	
	for(j=o2_his_time-1;j>0;j--){y0_his[j]=y0_his[j-1]; y0_aver_his[j]=y0_aver_his[j-1];}
	y0_his[0]=aipoint[ny].av;
	y0_aver_his[0]=aipoint[AI_fyaver].av;
 		
	for(j=100;j>0;j--)fb_his[j]=fb_his[j-1];
	fb_his[0]=fb[0]+fb[1];
   
	con_yf_call=2;

	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];
}

