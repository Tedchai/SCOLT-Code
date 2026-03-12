/******************************** loop1.c **********************************/
/* 本程序完成单闭环回路的自动控制，调用序号iloop为回路组态的顺序号；
   变量iloop为控制回路被DPU调用的顺序号，该值为0——loop_num-1,若为负数，则该回路为备用状态；
   变量loop_type为控制回路类型，0—备用，1—单回路，2—双回路，3—复杂回路；
   本单回路具有nao_num个执行器AO，这些AO点在IO点表中要连续排列，其对应的阀位反馈信号可以任意排列。
   只要nao_num个执行器中的一个投自动，则该回路即为自动状态。
*/
#include "proj.h"
void loop1(const short iloop,const short nao_num)
{
	static float e0_1[loop_num],ud0_1[loop_num],fw_run_h_1[loop_num][10],fw_run_l_1[loop_num][10];
	static float fb0_1[loop_num][2],fb1_1[loop_num][2],ao_his[loop_num][fw_his_time],ao_aver_his[loop_num][fw_his_time],fwi_1[loop_num][10];
	static short cont0[loop_num],cont_zn[loop_num],cont_e[loop_num],fw_erro_cont[loop_num][10],dl_erro_cont[loop_num][10],y0_erro_cont[loop_num];
	static short zd_num_1[loop_num],cont_stop[loop_num],ifb0_1[loop_num][2],ifb1_1[loop_num][2],cont_aoks[loop_num][10],cont_top[loop_num],cont_fw_run_hl_change[loop_num];
	float  e0,de0,du0[10],alfa[10],ao_lc[10],du0_tmp,fb0,fb1,zn_xs,aa,bb,kp0,jwm_sc,jws_fh_i,det_fw_max,det_dl_max,aoi_1[10],aa_max,bb_min,det_fw_run_hl;
	short nao[10],nma[10],sd[10],nfw[10],ndl[10],pid_loop[10],ny0,nsp0,fz_loop0,xz_xh,ids_xh,display,ao_hgh_cs,ao_low_cs,jws_fhjs;
	short i,j,k,l,controler0,loop_auto,zd_num,zd_xh,fw_cycle,dl_max_xh,dl_min_xh,pid_test,ao_top,top_time,alfa_caculated;
	
	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;
	
	if(iloop>(loop_num-1))          {loop[iloop].wCutWarn=14;loop_call[iloop]=0;return;} //loop1组态序号超过10
	alfa_caculated=0;
	for(i=0;i<10;i++){du0[i]=0.0;alfa[i]=1.0/(float)nao_num;ao_lc[i]=0.0;nao[i]=-1;nma[i]=-1;sd[i]=0;nfw[i]=-1;ndl[i]=-1;pid_loop[i]=-1;aoi_1[i]=0.0;}
	fz_loop0 =loop[iloop].nfzloop[0];
	for(i=0;i<pid_state_num;i++)pid_loop[i]=loop[iloop].npidloop[i];
	for(i=1;i<10;i++) if(pid_loop[i]<0)pid_loop[i]=pid_loop[i-1];
	
	if(pid_loop[0]<0 && fz_loop0<0){loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//内环无控制器
	if(nao_num<1 || nao_num>10)                                             {loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//AO个数为1-20
	nao[0]=loop[iloop].nao;if(nao[0]<0 || (nao[0]+nao_num-1)>=ao_num)       {loop[iloop].wCutWarn=4;loop_call[iloop]=0;return;}//内环AO点序号
	ny0=loop[iloop].ny0;              if(ny0<0   || ny0>=ai_num)            {loop[iloop].wCutWarn=5; loop_call[iloop]=0;return;}//内环被控量AI点序号
	nsp0=aipoint[ny0].nSPPacketOffset; if(nsp0<0 || nsp0>=sp_num)           {loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;}//内环设定值数组序号
	xz_xh=loop[iloop].nxz; 
	ids_xh=loop[iloop].nids;  

	fw_cycle=60;kp0=10000.0;pid_test=0;
	if(xz_xh>=0 && xz_xh<xz_num)fw_cycle=(short)max(1.0,xz[xz_xh].xz[26]);
	else if(pid_loop[0]>=0){
		kp0=pidloop[pid_loop[0]].pid[0];
		for(i=0;i<5;i++)fw_cycle=(short)max(fw_cycle,pidloop[pid_loop[i]].pid[1]);
		if(fw_cycle>9999.0)fw_cycle=60;
		if(pidloop[pid_loop[0]].pid[1]>9999.0)pid_test=1;
	}
	if(fz_loop0>=0 && pid_loop[0]<0)kp0=fzloop[fz_loop0].fzst[9];
	top_time=10;//fw_cycle;

	zd_num=0;ao_his[iloop][0]=0.0;
	for(i=0;i<nao_num;i++){
		if(ids_xh>=0 && ids_xh<ids_num){
			if(i>0){
				nao[i]=ids[ids_xh].PointID[i-1];
				if(type_ao != ids[ids_xh].PointType[i-1] || nao[i]<0 || nao[i]>=ao_num){loop[iloop].wCutWarn=400+i;loop_call[iloop]=0;return;}//内环AO点序号
			}
			ndl[i]=ids[ids_xh].PointID[10+i];
			if(type_ai == ids[ids_xh].PointType[10] && ndl[0]>=0 && ndl[0]<ai_num){
				if(type_ai != ids[ids_xh].PointType[10+i] || ndl[i]<0 || ndl[i]>=ai_num){loop[iloop].wCutWarn=410+i;loop_call[iloop]=0;return;}//AO点的电流序号
			}
		}
		else nao[i]=nao[0]+i;
		nfw[i]=aopoint[nao[i]].nAIID;           if(nfw[i]<0 || nfw[i]>=ai_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//AO对应阀位AI点序号
		nma[i]=aopoint[nao[i]].nMAPacketOffset; if(nma[i]<0 || nma[i]>=ma_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//AO对应MA数组序号
		if(0==loop_call_1[iloop])MA[nma[i]]=manu_flag;//本控制回路初次调用，切手动并初始化

		sd[i]=MA[nma[i]];
		
		ao_lc[i]=0.01*(aopoint[nao[i]].fLimitHigh-aopoint[nao[i]].fLimitLow);if(ao_lc[i]<0.001){loop[iloop].wCutWarn=420+i;loop_call[iloop]=0;return;}
		if(auto_flag==sd[i]){
			ao_his[iloop][0]=ao_his[iloop][0]+aopoint[nao[i]].av/ao_lc[i];
			zd_num++;
		}
		
		aoi_1[i]=aopoint[nao[i]].av;
		
		if(zxq->zxqdd[nao[i]])aopoint[nao[i]].av=aipoint[nfw[i]].av;//执行器点动，  AO跟踪阀位
		else zxq->fdao[nao[i]]=0.0;                                //执行器非点动，脉冲输出清零 
		
		if(fabs(aopoint[nao[i]].av-aipoint[nfw[i]].av)>(0.5*ao_lc[i]*looppara[iloop].fDifferFw))cont_aoks[iloop][i]++;//ao卡塞计时
		else cont_aoks[iloop][i]=0;
        if(cont_aoks[iloop][i]>1000)cont_aoks[iloop][i]=1000;

		if(aipoint[nfw[i]].nRet!=0)   fw_erro_cont[iloop][i]++;
		else                          fw_erro_cont[iloop][i]=0;
		if(fw_erro_cont[iloop][i]>100)fw_erro_cont[iloop][i]=100;

		if(ndl[i]>=0){
			if(aipoint[ndl[i]].nRet!=0)   dl_erro_cont[iloop][i]++;
		    else                          dl_erro_cont[iloop][i]=0;
		    if(dl_erro_cont[iloop][i]>100)dl_erro_cont[iloop][i]=100;
		}
		else                              dl_erro_cont[iloop][i]=0;
	}
	if(zd_num>0)ao_his[iloop][0]=ao_his[iloop][0]/(float)zd_num;

	if(aipoint[ny0].nRet!=0)   y0_erro_cont[iloop]++;
	else                       y0_erro_cont[iloop]=0;
	if(y0_erro_cont[iloop]>100)y0_erro_cont[iloop]=100;

	if(cont0[iloop]>0)  cont0[iloop]--;
	if(cont_e[iloop]>0) cont_e[iloop]--;
	if(cont_zn[iloop]<0)cont_zn[iloop]++;
	if(cont_zn[iloop]>0)cont_zn[iloop]--;
	if(cont_fw_run_hl_change[iloop]>0)cont_fw_run_hl_change[iloop]--;
	if(cont_fw_run_hl_change[iloop]<0)cont_fw_run_hl_change[iloop]++;

	
	//计算内环输出补偿:内环补偿1——减温水流量补偿，消除街门特性区的振荡
	fb0=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb0[i];
		if(j>=0 && j<ai_num){
			if(ifb0_1[iloop][i]!=j)fb0_1[iloop][i]=aipoint[j].av;//初次加入前馈，无扰
			aa=aipoint[j].av-fb0_1[iloop][i];
			if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb && 0==aipoint[j].nRet)fb0=fb0+aa*looppara[iloop].fb0[i];
			fb0_1[iloop][i]=aipoint[j].av;
		}
		else fb0_1[iloop][i]=0.0;
		ifb0_1[iloop][i]=j;
	}
	fb1=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb1[i];
		if(j>=0 && j<ai_num){
			if(ifb1_1[iloop][i]!=j)fb1_1[iloop][i]=aipoint[j].av;//初次加入前馈，无扰
			aa=aipoint[j].av-fb1_1[iloop][i];
			if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb && 0==aipoint[j].nRet)fb1=fb1+aa*looppara[iloop].fb1[i];
			fb1_1[iloop][i]=aipoint[j].av;
		}
		else fb1_1[iloop][i]=0.0;
		ifb1_1[iloop][i]=j;
	}

    //计算控制器
	aopoint[nao[0]].av=max(aopoint[nao[0]].av,aipoint[nfw[0]].fLimitLow);
	aopoint[nao[0]].av=min(aopoint[nao[0]].av,aipoint[nfw[0]].fLimitHigh);
	if(xz_xh>=0 && xz_xh<xz_num){
		if(     aopoint[nao[0]].av<xz[xz_xh].xz[0])controler0=0;//1区,pid0
		else if(aopoint[nao[0]].av<xz[xz_xh].xz[1])controler0=2;//2区,pid2
		else if(aopoint[nao[0]].av<xz[xz_xh].xz[2])controler0=3;//3区,pid3
		else if(aopoint[nao[0]].av<xz[xz_xh].xz[3])controler0=4;//4区,pid4
		else                                       controler0=5;//100,pid5
		jws_fhjs=(short)xz[xz_xh].xz[28];
		jwm_sc=xz[xz_xh].xz[0];

		for(i=0;i<nao_num;i++){
			if(xz[xz_xh].xz[10+i]>0.0001){
				alfa[i]=xz[xz_xh].xz[10+i];
				alfa_caculated=1;
			}
		}
	}
	else{
		controler0=0;
		jws_fhjs=0;
		jwm_sc=0.0;
	}
	
	e0=SP[nsp0]-aipoint[ny0].av;
	de0=e0-e0_1[iloop];
	

	//程序启动初始化
	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化
	    for(i=0;i<nao_num;i++){
			zxq->fdao[nao[i]]=0.0;
			fwi_1[iloop][i]=aipoint[nfw[i]].av;
			cont_aoks[iloop][i]=0;
			fw_run_h_1[iloop][i]=ai_run_h[nfw[i]];
		    fw_run_l_1[iloop][i]=ai_run_l[nfw[i]];
		}
		for(j=0;j<fw_his_time;j++){
			ao_his[iloop][j]     =ao_his[iloop][0];
			ao_aver_his[iloop][j]=ao_his[iloop][0];
		}

		e0_1[iloop]=e0;
		ud0_1[iloop]=0.0;
		cont0[iloop]=1;

        y0_erro_cont[iloop]=0;

		cont_e[iloop]=1;
		cont_zn[iloop]=0;
		zd_num_1[iloop]=zd_num;
        cont_stop[iloop]=0;
		cont_fw_run_hl_change[iloop]=0;
		return;
	}
	
    //计算ao时间平均值
	aa=0.0;k=(short)min(2.5*fw_cycle,fw_his_time-1);
	for(j=0;j<k;j++)aa=aa+ao_his[iloop][j];
	ao_aver_his[iloop][0]=aa/(float)k;

	//计算阀位变化最大值
	k=(short)min(10*fw_cycle,fw_his_time-1);
	aa=0.0;bb=100000.0;
	for(j=0;j<k;j++){aa=max(aa,ao_his[iloop][j]);bb=min(bb,ao_his[iloop][j]);}
	det_fw_max=aa-bb;
	aa_max=aa;
	bb_min=bb;
	
	//统计阀门震荡次数
	if(xz_xh>=0 && xz_xh<xz_num)aa=xz[xz_xh].xz[27];
	else if(pid_loop[0]>=0)     aa=0.25*min(pidloop[pid_loop[controler0]].pid[5],det_fw_max);
	else if(fz_loop0>=0)        aa=fzloop[fz_loop0].fz[3][0];
	else                        aa=100.0;
	ao_hgh_cs=0;ao_low_cs=0;l=0;
	k=(short)min(10*fw_cycle,fw_his_time-1);
	for(j=k;j>0;j--){
		if(l!= 1 && ao_his[iloop][j]<(ao_aver_his[iloop][j]+aa) && ao_his[iloop][j-1]>(ao_aver_his[iloop][j-1]+aa)){ao_hgh_cs++;l= 1;}//越上限
		if(l!=-1 && ao_his[iloop][j]>(ao_aver_his[iloop][j]-aa) && ao_his[iloop][j-1]<(ao_aver_his[iloop][j-1]-aa)){ao_low_cs++;l=-1;}//越下限
	}
	//阀门消振
	k=6;
	if(ao_hgh_cs>=k && ao_low_cs>=k && 0==cont_zn[iloop])cont_zn[iloop]=3*fw_cycle;
	if(1==pid_test)                                      cont_zn[iloop]=0;//内环整定PID参数震荡实验，取消“消振”功能。
    
	//阻尼过程系数
	if(cont_zn[iloop]>0)zn_xs=0.3;
	else                zn_xs=1.0;
	
	//计算fw上下限的变化
	det_fw_run_hl=0.0;
	for(i=0;i<nao_num;i++){
		det_fw_run_hl=det_fw_run_hl+fabs(ai_run_h[nfw[i]]-fw_run_h_1[iloop][i])+fabs(ai_run_l[nfw[i]]-fw_run_l_1[iloop][i]);
	}

	//计算回路手自动
    zd_xh=0;zd_num=0;
	for(i=0;i<nao_num;i++){//程控切手动
		if(sd[i]==auto_flag){
			j=1;
			if(AOTYPE_PULSE==aopoint[nao[i]].wType)zxq->zxqdd[nao[i]]=1;//执行器点动控制
			if(fw_erro_cont[iloop][i]>10){//阀位信号故障
				sd[i]=manu_flag;                                   
			    loop[iloop].wCutWarn=20;
				j=0;
			}
			else if(0==cont_fw_run_hl_change[iloop]){//阀位信号正常
				if(fabs(aipoint[nfw[i]].av-fwi_1[iloop][i])>(ao_lc[i]*looppara[iloop].fDifferFw)){//阀位突变
					sd[i]=manu_flag;                                
				    loop[iloop].wCutWarn=21;
					j=0;
			    }
				if(fabs(aopoint[nao[i]].av-aipoint[nfw[i]].av)>(ao_lc[i]*looppara[iloop].fDifferFw)){//ao-fw偏差越限
			        sd[i]=manu_flag;
			        loop[iloop].wCutWarn=22;
				    if(1==j)aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
			    }
			    if(dl_erro_cont[iloop][i]>10){//电流信号故障
				    sd[i]=manu_flag;                                   
			        loop[iloop].wCutWarn=23;
				    if(1==j)aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
			    }
			    if(ndl[i]>=0){
					if(aipoint[ndl[i]].av<aipoint[ndl[i]].fCutLow || aipoint[ndl[i]].av>aipoint[ndl[i]].fCutHigh){//电流信号越限
						sd[i]=manu_flag;                                   
			            loop[iloop].wCutWarn=24;
				        if(1==j)aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
				    }
				}
			    if(cont_aoks[iloop][i]>=60){//ao卡塞60秒
				    sd[i]=manu_flag;
				    loop[iloop].wCutWarn=25;
				    if(1==j)aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
			    }
			}
			
			if((ai_run_h[nfw[i]]-ai_run_l[nfw[i]])<(5.0*ao_lc[i])){//阀位运行上限设置错误
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=29;
			}
			
			if(y0_erro_cont[iloop]>5 || -56==aipoint[ny0].nRet){//内环信号AI故障
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=30;
				if(1==j)aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
			}
			else if(fabs(e0)>looppara[iloop].fDifferInner){//内环偏差越限
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=31;
				if(1==j)aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
			}
		}
		if(auto_flag==sd[i]){zd_xh=i;zd_num++;}
	}
	if(zd_num<zd_num_1[iloop] && ndl[0]>=0){
		for(i=0;i<nao_num;i++)sd[i]=manu_flag;
		zd_num=0;
	}
	if(zd_num)loop_auto=auto_flag;
	else      loop_auto=manu_flag;

	if(zd_num!=zd_num_1[iloop]){
		for(j=0;j<fw_his_time;j++){
			ao_his[iloop][j]     =ao_his[iloop][0];
			ao_aver_his[iloop][j]=ao_aver_his[iloop][0];
		}
	}

	//计算ao_top
	ao_top=0;
	for(i=0;i<nao_num;i++){//程控切手动
		if(sd[i]==auto_flag){
			if(aopoint[nao[i]].av>(aipoint[nfw[i]].fRunHigh-0.01*ao_lc[i]))ao_top++;
			if(aopoint[nao[i]].av<(aipoint[nfw[i]].fRunLow +0.01*ao_lc[i]))ao_top--;
		}
	}
	if( zd_num==ao_top && zd_num>0)cont_top[iloop]++;
	if(-zd_num==ao_top && zd_num>0)cont_top[iloop]--;
	if(ao_top==0)cont_top[iloop]=0;
	if(cont_top[iloop]> top_time)cont_top[iloop]= top_time+1;
	if(cont_top[iloop]<-top_time)cont_top[iloop]=-top_time-1;


	//自动模拟实验，AO到限，改变SP值，重复运行
	if(fz_loop0>=0)aa=(fzloop[fz_loop0].fzst[0]+fzloop[fz_loop0].fzst[1])/2.0;
	else           aa=0.01*(ai_run_h[ny0]-ai_run_l[ny0]);
	aa=min(aa,0.5*looppara[iloop].fDifferInner);
	if(kp0<0.0)aa=-aa;
	if((1==auto_test || 2==auto_test) && cont_top[iloop]> top_time){SP[nsp0]=aipoint[ny0].av-aa;e0=-aa;e0_1[iloop]=-aa;}
   	if((1==auto_test || 2==auto_test) && cont_top[iloop]<-top_time){SP[nsp0]=aipoint[ny0].av+aa;e0= aa;e0_1[iloop]= aa;}

	//控制循环体
	du0_tmp=0.0;display=0;
	if(loop_auto==auto_flag){//回路为自动状态
		if(0==cont0[iloop]){
			display=1;
			if(pid_loop[0]>=0){//PID控制方式
				cont0[iloop]=(short)max(1,pidloop[pid_loop[controler0]].pid[4]);
			    du0_tmp=pid(
				       zn_xs*pidloop[pid_loop[controler0]].pid[0],pidloop[pid_loop[controler0]].pid[1],
				             pidloop[pid_loop[controler0]].pid[2],pidloop[pid_loop[controler0]].pid[3],
				             pidloop[pid_loop[controler0]].pid[4],pidloop[pid_loop[controler0]].pid[5],
				             pidloop[pid_loop[controler0]].pid[6],pidloop[pid_loop[controler0]].pid[7],
				             pidloop[pid_loop[controler0]].pid[8],&e0, &e0_1[iloop], &ud0_1[iloop]);
				}
			else{//Fuzzy 控制方式
				du0_tmp=fuzzy(fz_loop0, e0, de0);
				if(fabs(du0_tmp)>0.00001)cont0[iloop]=(short)max(0,fzloop[fz_loop0].fzst[8]);
				else                     cont0[iloop]=0;
			}
		}
		du0_tmp=du0_tmp+fb0+fb1;
		if(y0_erro_cont[iloop]!=0)du0_tmp=0.0;
        cont_stop[iloop]++;
	}
	else{ //回路为手动控制状态
		display=1;
	    SP[nsp0]=aipoint[ny0].av;//排渣自动投运时需要无扰跟踪，2018-09-28大庆
		e0_1[iloop]=e0;
		ud0_1[iloop]=0.0;
		cont0[iloop]=0;
		cont_zn[iloop]=-10*fw_cycle;
        cont_stop[iloop]=0;
	}
    if(cont_stop[iloop]>7201)cont_stop[iloop]=7201;


    //平衡各AO的电流
	dl_max_xh=-1;dl_min_xh=-1;det_dl_max=0.0;
	if(ndl[0]!=-1 && loop_auto==auto_flag && 0==pid_test && 0==ao_top){
		alfa_caculated=2;
		aa=-99999.0;bb=99999.0;
		for(i=0;i<nao_num;i++){
			if(aa<aipoint[ndl[i]].av && auto_flag==sd[i]){aa=aipoint[ndl[i]].av;dl_max_xh=i;}
			if(bb>aipoint[ndl[i]].av && auto_flag==sd[i]){bb=aipoint[ndl[i]].av;dl_min_xh=i;}
		}
		if(dl_max_xh>=0 && dl_min_xh>=0){
			if(fabs(du0_tmp)<min(ao_lc[dl_max_xh],ao_lc[dl_min_xh])){
				if(du0_tmp>0.0){alfa[dl_min_xh]=alfa[dl_min_xh]+alfa[dl_max_xh];alfa[dl_max_xh]=0.0;}//加电流小者
			    else           {alfa[dl_max_xh]=alfa[dl_min_xh]+alfa[dl_max_xh];alfa[dl_min_xh]=0.0;}//减电流大者
			}
			det_dl_max=aipoint[ndl[dl_max_xh]].av-aipoint[ndl[dl_min_xh]].av;
		}
	}

	if(100!=(short)pidloop[pid_loop[0]].pid[8]){
		if(     cont_stop[iloop]>4800)du0_tmp=max(0.0,20*du0_tmp);
		else if(cont_stop[iloop]>4200)du0_tmp=min(0.0,20*du0_tmp);
		else if(cont_stop[iloop]>3600)du0_tmp=max(0.0,10*du0_tmp);
		else if(cont_stop[iloop]>3000)du0_tmp=min(0.0,10*du0_tmp);
		else if(cont_stop[iloop]>2400)du0_tmp=max(0.0,   du0_tmp);
		else if(cont_stop[iloop]>1800)du0_tmp=min(0.0,   du0_tmp);
	}
	else cont_stop[iloop]=0;
	
	//计算AO增量系数alfa[i],与对应的运行上限成比例，初始化AO
	if(0==alfa_caculated){
		aa=0.0;
	    for(i=0;i<nao_num;i++) if(sd[i])aa=aa+(ai_run_h[nfw[i]]-ai_run_l[nfw[i]]);
	    aa=max(1.0,aa);
	    for(i=0;i<nao_num;i++) if(sd[i])alfa[i]=(ai_run_h[nfw[i]]-ai_run_l[nfw[i]])/aa;

	    aa=0.0;
	    for(i=0;i<nao_num;i++) if(sd[i])aa=aa+aopoint[nao[i]].av-ai_run_l[nfw[i]];
	    if(auto_flag==loop_auto){
			if(det_fw_run_hl>0.1 || zd_num>zd_num_1[iloop]){
			    cont_fw_run_hl_change[iloop]=10;
				for(i=0;i<nao_num;i++){
					if(sd[i])aopoint[nao[i]].av=ai_run_l[nfw[i]]+aa*alfa[i];
				}
		    }
		    aa=(float)(nao_num/zd_num);aa=min(aa,1.3);
	        for(i=0;i<nao_num;i++)alfa[i]=aa*zd_num*alfa[i];
	    }
	}
	
	//计算控制输出增量
	aa=0.0;
	for(i=0;i<nao_num;i++){
		du0[i]=du0_tmp;
		if(sd[i]==auto_flag && 0==first_call_con_1){
           //AO限幅
			if((aopoint[nao[i]].av-aipoint[nfw[i]].av)> (0.7*ao_lc[i]*looppara[iloop].fDifferFw) && du0[i]>0.0)du0[i]=0.0;
			if((aopoint[nao[i]].av-aipoint[nfw[i]].av)<-(0.7*ao_lc[i]*looppara[iloop].fDifferFw) && du0[i]<0.0)du0[i]=0.0;

			aopoint[nao[i]].av=aopoint[nao[i]].av+du0[i]*alfa[i]*ao_lc[i];
			
			aopoint[nao[i]].av=max(aopoint[nao[i]].av,ai_run_l[nfw[i]]);
			aopoint[nao[i]].av=min(aopoint[nao[i]].av,ai_run_h[nfw[i]]);

			if(fabs(aopoint[nao[i]].av-aoi_1[i])>(ao_lc[i]*looppara[iloop].fDifferFw) && 0==cont_fw_run_hl_change[iloop]){//ao算错
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=26;
				aopoint[nao[i]].av=aoi_1[i];
				du0[i]=0.0;
			}

			if(zxq->zxqdd[nao[i]]){
				zxq->fdao[nao[i]]=zxq->fdao[nao[i]]+du0[i]*ao_lc[i];
			    if(aipoint[nfw[i]].av<ai_run_l[nfw[i]] && zxq->fdao[nao[i]]<-0.000001)zxq->fdao[nao[i]]=0.0;
			    if(aipoint[nfw[i]].av>ai_run_h[nfw[i]] && zxq->fdao[nao[i]]> 0.000001)zxq->fdao[nao[i]]=0.0;
				if(aipoint[nfw[i]].av<(ai_run_l[nfw[i]]-3.0))zxq->fdao[nao[i]]=zxq->fdao[nao[i]]+0.05;
			    if(aipoint[nfw[i]].av>(ai_run_h[nfw[i]]+3.0))zxq->fdao[nao[i]]=zxq->fdao[nao[i]]-0.05;
			}

			if(ao_lc[i]>0.001)aa=aa+fabs(aopoint[nao[i]].av-aoi_1[i])/(zd_num*ao_lc[i]);

		}
		MA[nma[i]]=sd[i];
		cont_aoks[iloop][i]=0;
		fw_run_h_1[iloop][i]=ai_run_h[nfw[i]];
	    fw_run_l_1[iloop][i]=ai_run_l[nfw[i]];
	}
	if(aa>looppara[iloop].fDifferFw && loop_auto==auto_flag){//ao算错
		for(i=0;i<nao_num;i++){
			sd[i]=manu_flag;
		    loop[iloop].wCutWarn=26;
		    aopoint[nao[i]].av=aoi_1[i];
		}
	}
	
	//计算减温水负荷率jws_fh：
	jws_fh_i=0.0;
	if(kp0<-0.00001){
		if(auto_flag==sd[0]){
			aa=ai_run_h[nfw[0]];
			jws_fh_i=min(100,100*aopoint[nao[0]].av/aa);
			if(e0<0.0)jws_fh_i=jws_fh_i-3.0*e0;
			jws_fh_i=max(0.0,jws_fh_i);
			jws_fh_i=min(110.0,jws_fh_i);
		}
		if(aipoint[ny0].av>aipoint[ny0].fRunHigh)jws_fh_i=120.0;
		if(1==jws_fhjs)jws_fh=max(jws_fh,jws_fh_i);
	}
	jws_fh=min(120.0,jws_fh);


	if(loop[iloop].nCutWarnxh==loop_display){
		ProcessValue[1][0]=aipoint[ny0].nRet+cont_e[iloop];
		ProcessValue[0][0]=e0;
		
		ProcessValue[1][1]=cont_stop[iloop]+y0_erro_cont[iloop];
		ProcessValue[0][1]=de0;

		ProcessValue[1][2]=zd_num;
		ProcessValue[0][2]=zxq->fdao[nao[zd_xh]];
		
		ProcessValue[1][3]=0;
		for(i=0;i<nao_num;i++)ProcessValue[1][3]=ProcessValue[1][3]+cont_aoks[iloop][i];
		if(display)ProcessValue[0][3]=du0[zd_xh];

		ProcessValue[1][4]=fw_cycle;
		ProcessValue[0][4]=aopoint[nao[zd_xh]].av;

		ProcessValue[1][5]=det_dl_max;
		ProcessValue[0][5]=cont0[iloop];

		ProcessValue[1][6]=controler0;
		if(pid_loop[0]>=0)ProcessValue[0][6]=pidloop[pid_loop[controler0]].pid[0];
		else              ProcessValue[0][6]=0.0;

		ProcessValue[1][7]=cont_zn[iloop];
		ProcessValue[0][7]=zn_xs;

		ProcessValue[1][8]=det_fw_max;
		ProcessValue[0][8]=min(ao_low_cs,ao_hgh_cs);

		ProcessValue[1][9]=cont_top[iloop]; 
		ProcessValue[0][9]=fb1+fb0; 
		if(xz_xh>=0 && xz_xh<xz_num){
			if(1==(short)xz[xz_xh].xz[29]){
				for(i=0;i<10;i++){
					ProcessValue[1][i]=nao[i];
					ProcessValue[0][i]=ndl[i];
				}
				ProcessValue[0][4]=aa_max;
				ProcessValue[0][5]=bb_min;
				ProcessValue[0][6]=ao_lc[0];
				ProcessValue[0][7]=ao_lc[1];
				ProcessValue[0][8]=ao_lc[2];
				ProcessValue[0][9]=dl_min_xh;
				ProcessValue[1][6]=alfa[0];
				ProcessValue[1][7]=alfa[1];
				ProcessValue[1][8]=alfa[2];
				ProcessValue[1][9]=dl_max_xh;
			}
			if(2==(short)xz[xz_xh].xz[29]){
				for(i=0;i<10;i++){
					ProcessValue[1][i]=ao_his[iloop][3*i];
					ProcessValue[0][i]=ao_aver_his[iloop][3*i];
				}
			}
			if(3==(short)xz[xz_xh].xz[29]){
				for(i=0;i<10;i++){
					ProcessValue[1][i]=aoi_1[i];
					ProcessValue[0][i]=cont_aoks[iloop][i];
				}
			}
		}
	}
    
	zd_num_1[iloop]=zd_num;
	for(i=0;i<nao_num;i++)fwi_1[iloop][i]=aipoint[nfw[i]].av;
	
	//存储阀门历史数据
	for(j=fw_his_time-1;j>0;j--){
		ao_his[iloop][j]=ao_his[iloop][j-1];
	    ao_aver_his[iloop][j]=ao_aver_his[iloop][j-1];
	}

	if(0==cont_e[iloop]){
	    cont_e[iloop]=10;
		if(pid_loop[0]<0)e0_1[iloop]=e0;
	}
	
	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];
}
